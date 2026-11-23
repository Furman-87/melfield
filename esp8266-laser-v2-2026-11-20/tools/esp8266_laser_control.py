"""Persistent UART control for V2 firmware on an isolated or enclosed laser bench.

Replies describe firmware state, not measured voltage, duty or optical power.
Construction stays offline; connect disarms before enabling explicit pulses.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Callable, Iterator, Sequence
from threading import Event, RLock
from typing import Any, NoReturn

IDLE = "STATUS ESP8266_LASERCONTROL GPIO14=LOW ARMED=NO"
ARMED = "STATUS ESP8266_LASERCONTROL GPIO14=LOW ARMED=YES"
BUSY = "STATUS ESP8266_LASERCONTROL GPIO14=PWM ARMED=NO"
DONE = "PULSE DONE GPIO14=LOW ARMED=NO"
STOPPED = "STOPPED GPIO14=LOW ARMED=NO"
STATES = (IDLE, ARMED, BUSY)


class ControlError(RuntimeError):
    """A UART operation could not confirm the requested firmware state."""


class Cancelled(ControlError):
    """The pulse was cancelled and acknowledged STOP cleanup succeeded."""


def _validate_connection(port: str, timeout: float) -> None:
    if not isinstance(port, str) or not port.strip() or not port.isprintable():
        raise ValueError("port must be a nonblank printable device name")
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)):
        raise ValueError("timeout must be a finite number greater than 0 and at most 10")
    if not math.isfinite(timeout) or not 0 < timeout <= 10:
        raise ValueError("timeout must be finite and greater than 0 and at most 10")


def _validate_pulse(power: int, duration_ms: int) -> None:
    if type(power) is not int or not 1 <= power <= 100:
        raise ValueError("power must be an integer from 1 to 100; zero means OFF, not a pulse")
    if type(duration_ms) is not int or not 20 <= duration_ms <= 10000:
        raise ValueError("duration_ms must be an integer from 20 to 10000")


def _serial_factory() -> Callable[..., Any]:
    try:
        import serial
    except ImportError as error:
        raise ControlError(
            "pyserial is optional. Run: uv run --with pyserial python -m "
            "tools.esp8266_laser_control --port COM6"
        ) from error
    return serial.Serial


def _check_cancel(cancel: Callable[[], bool] | None) -> None:
    if cancel is not None and cancel():
        raise Cancelled("pulse cancelled")


class Session:
    """Keep one UART handle; serialize operations and prioritize STOP cancellation.

    STOP/close set a cancellation event before waiting for the operation lock.
    Reads poll at most every 50 ms. Failed protocol operations require an explicit
    connect before another pulse; successful cancellation leaves the session usable.
    Pulses accept 20 to 10000 ms. Only completion waits add the requested duration
    to the UART budget; handshakes retain their timeout and cleanup stays <=0.5 s.
    """

    def __init__(
        self,
        port: str,
        serial_factory: Callable[..., Any] | None = None,
        clock: Callable[[], float] = time.monotonic,
        timeout: float = 5.0,
    ) -> None:
        _validate_connection(port, timeout)
        self.port = port
        self.clock = clock
        self.timeout = timeout
        self._factory = serial_factory
        self._serial: Any = None
        self._ready = False
        self._inflight: tuple[str, ...] = ()
        self._lock = RLock()
        self._stop_requested = Event()

    def _available(self, *, for_pulse: bool = False) -> None:
        if self._serial is None or (for_pulse and not self._ready):
            raise ControlError("manual connect required before this operation")

    def _send(
        self, command: str, deadline: float, cancel: Callable[[], bool] | None = None
    ) -> None:
        _check_cancel(cancel)
        self._available()
        remaining = deadline - self.clock()
        if remaining <= 0:
            raise ControlError(f"timed out before sending {command}")
        payload = command.encode("ascii") + b"\n"
        self._serial.write_timeout = min(remaining, 0.05)
        if self._serial.write(payload) != len(payload):
            raise ControlError(f"incomplete serial {command} write")

    def _lines(self, deadline: float, cancel: Callable[[], bool] | None) -> Iterator[str]:
        buffered = b""
        discarding = False
        while (remaining := deadline - self.clock()) > 0:
            _check_cancel(cancel)
            self._available()
            self._serial.timeout = min(remaining, 0.05)
            fragment = self._serial.readline(256)
            _check_cancel(cancel)
            complete = fragment.endswith(b"\n")
            if discarding or len(buffered) + len(fragment) > 255:
                buffered = b""
                discarding = True
                if complete:
                    raise ControlError("oversized UART response")
                continue
            buffered += fragment
            if not complete:
                continue
            line, buffered = buffered, b""
            try:
                response = line.removesuffix(b"\n").removesuffix(b"\r").decode("ascii")
            except UnicodeDecodeError as error:
                raise ControlError("non-ASCII UART response") from error
            if self.clock() < deadline:
                yield response

    def _wait(
        self,
        expected: tuple[str, ...],
        deadline: float,
        cancel: Callable[[], bool] | None = None,
        *,
        boot_logs: bool = False,
        cleanup: bool = False,
    ) -> str:
        for response in self._lines(deadline, cancel):
            if response in expected:
                return response
            if boot_logs and not response.startswith(("STATUS", "ERR")):
                continue
            if cleanup and (response == DONE or response in self._inflight):
                continue
            raise ControlError(f"unexpected UART reply: {response}")
        raise ControlError(f"timed out awaiting {' or '.join(expected)}")

    def _stop_wire(self, deadline: float) -> str:
        self._send("STOP", deadline)
        return self._wait((STOPPED,), deadline, cleanup=True)

    def _disconnect(self, error: BaseException | None = None) -> None:
        connection, self._serial = self._serial, None
        self._ready = False
        if connection is not None:
            try:
                connection.close()
            except OSError as close_error:
                prefix = f"{error}; " if error is not None else ""
                raise ControlError(f"{prefix}serial close failed: {close_error}") from close_error
        if error is not None:
            if isinstance(error, (ControlError, KeyboardInterrupt)):
                raise error
            raise ControlError(str(error)) from error

    def _abort(self, error: BaseException, deadline: float) -> NoReturn:
        if not isinstance(error, Cancelled):
            self._ready = False
        try:
            self._stop_wire(min(deadline, self.clock() + 0.5))
        except (ControlError, OSError) as stop_error:
            self._ready = False
            raise ControlError(f"{error}; STOP cleanup failed: {stop_error}") from error
        if isinstance(error, (Cancelled, KeyboardInterrupt)):
            raise error
        raise ControlError(str(error)) from error

    def connect(self) -> str:
        with self._lock:
            if self._serial is not None:
                self.close()
            self._stop_requested.clear()
            deadline = self.clock() + self.timeout
            known = False
            try:
                factory = self._factory if self._factory is not None else _serial_factory()
                self._serial = factory(port=None, baudrate=115200, timeout=min(self.timeout, 0.05))
                self._serial.dtr = False
                self._serial.rts = False
                self._serial.port = self.port
                self._serial.open()
                self._send("STATUS", deadline)
                self._wait(STATES, deadline, boot_logs=True)
                known = True
                self._stop_wire(deadline)
                self._send("STATUS", deadline)
                result = self._wait((IDLE,), deadline)
                self._ready = True
                return result
            except (Exception, KeyboardInterrupt) as error:
                if known:
                    try:
                        self._abort(error, deadline)
                    except (ControlError, KeyboardInterrupt) as cleanup_error:
                        self._disconnect(cleanup_error)
                self._disconnect(error)
                raise

    def status(self) -> str:
        with self._lock:
            self._available()
            deadline = self.clock() + self.timeout
            try:
                self._send("STATUS", deadline)
                return self._wait(STATES, deadline)
            except (ControlError, OSError) as error:
                self._ready = False
                raise ControlError(str(error)) from error

    def pulse(
        self,
        power: int,
        duration_ms: int,
        *,
        cancel: Callable[[], bool] | None = None,
        on_started: Callable[[], None] | None = None,
    ) -> str:
        _validate_pulse(power, duration_ms)
        if (cancel is not None and not callable(cancel)) or (
            on_started is not None and not callable(on_started)
        ):
            raise ValueError("cancel and on_started must be callable or None")
        power, duration_ms = int(power), int(duration_ms)
        with self._lock:
            self._available(for_pulse=True)
            self._stop_requested.clear()
            deadline = self.clock() + self.timeout
            active_deadline = deadline - min(0.5, self.timeout / 5)

            def cancelled() -> bool:
                return self._stop_requested.is_set() or (cancel is not None and cancel())

            try:
                self._send("STATUS", active_deadline, cancelled)
                state = self._wait(STATES, active_deadline, cancelled)
                if state != IDLE:
                    raise ControlError("pulse requires idle LOW/unarmed firmware")
                spec = f"PWM=1000HZ DUTY={power}PCT LIMIT={duration_ms}MS"
                self._inflight = (f"ARMED {spec}", f"PULSE STARTED {spec}", DONE)
                self._send(f"ARM {power} {duration_ms}", active_deadline, cancelled)
                self._wait((f"ARMED {spec}",), active_deadline, cancelled)
                self._send("PULSE", active_deadline, cancelled)
                self._wait((f"PULSE STARTED {spec}",), active_deadline, cancelled)
                deadline += duration_ms / 1000
                active_deadline += duration_ms / 1000
                if on_started is not None:
                    on_started()
                return self._wait((DONE,), active_deadline, cancelled)
            except (Exception, KeyboardInterrupt) as error:
                self._abort(error, deadline)
            finally:
                self._inflight = ()

    def stop(self) -> str:
        self._stop_requested.set()
        with self._lock:
            self._available()
            try:
                return self._stop_wire(self.clock() + self.timeout)
            except (ControlError, OSError) as error:
                self._ready = False
                raise ControlError(str(error)) from error

    def close(self) -> None:
        self._stop_requested.set()
        with self._lock:
            if self._serial is None:
                return
            error: BaseException | None = None
            try:
                self._stop_wire(self.clock() + self.timeout)
            except (ControlError, OSError) as stop_error:
                error = stop_error
            self._disconnect(error)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--command", choices=("status", "pulse", "stop"), default="status")
    parser.add_argument("--power", type=int, default=50)
    parser.add_argument("--duration-ms", type=int, default=100)
    parser.add_argument("--timeout", type=float, default=5.0)
    args = parser.parse_args(argv)
    session = None
    result = 0
    try:
        session = Session(args.port, timeout=args.timeout)
        session.connect()
        if args.command == "pulse":
            response = session.pulse(args.power, args.duration_ms)
        else:
            response = session.status() if args.command == "status" else session.stop()
        print(response)
    except (ValueError, ControlError) as error:
        print(f"Laser control failed: {error}", file=sys.stderr)
        result = 1
    except KeyboardInterrupt:
        print("Laser control interrupted", file=sys.stderr)
        result = 130
    finally:
        if session is not None:
            try:
                session.close()
            except ControlError as error:
                print(f"Laser control close failed: {error}", file=sys.stderr)
                result = result or 1
    return result


if __name__ == "__main__":
    raise SystemExit(main())
