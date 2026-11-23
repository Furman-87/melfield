"""Single owner of a persistent bench session; no automatic connection or pulse."""

# ruff: noqa: RUF001 -- UI messages intentionally use Russian Cyrillic.

from __future__ import annotations

import re
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, replace
from typing import Any

from tools.esp8266_laser_control import Cancelled

REQUEST_LIMIT = 4096


class RequestError(ValueError):
    def __init__(self, message: str, status: int = 400):
        super().__init__(message)
        self.status = status


@dataclass(frozen=True)
class Pulse:
    power: int = 50
    duration_ms: int = 100


@dataclass(frozen=True)
class State:
    mode: str
    connected: bool = False
    port: str | None = None
    phase: str = "disconnected"
    message: str = "Отключено. Подключение только по кнопке."
    pulse: Pulse = Pulse()
    last_result: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SimulationCancelled(RuntimeError):
    pass


class SimulatorSession:
    """Software only; never imports serial or opens a physical port."""

    def __init__(self, port: str):
        if port != "SIMULATOR":
            raise ValueError("В симуляции доступен только порт SIMULATOR.")
        self.port = port

    def connect(self) -> str:
        return "STOPPED GPIO14=LOW ARMED=NO (SIMULATION)"

    def status(self) -> str:
        return "STATUS SIMULATION GPIO14=LOW ARMED=NO"

    def pulse(self, power: int, duration_ms: int, *, cancel=None, on_started=None) -> str:
        if cancel and cancel():
            raise SimulationCancelled("Отменено.")
        if on_started:
            on_started()
        deadline = time.monotonic() + duration_ms / 1000
        while time.monotonic() < deadline:
            if cancel and cancel():
                raise SimulationCancelled("Отменено.")
            time.sleep(min(0.01, max(0, deadline - time.monotonic())))
        if cancel and cancel():
            raise SimulationCancelled("Отменено.")
        return "PULSE DONE GPIO14=LOW ARMED=NO (SIMULATION)"

    def stop(self) -> str:
        return "STOPPED GPIO14=LOW ARMED=NO (SIMULATION)"

    def close(self) -> None:
        pass


def hardware_session(port: str):
    from tools.esp8266_laser_control import Session

    return Session(port)


class Controller:
    """UART calls run only on one worker, outside the short state lock."""

    def __init__(self, *, mode="hardware", session_factory=None):
        if mode not in {"hardware", "simulation"}:
            raise ValueError("Unknown mode")
        self._factory = session_factory or (
            SimulatorSession if mode == "simulation" else hardware_session
        )
        self._state = State(mode=mode)
        self._lock = threading.Condition()
        self._commands = deque()
        self._cancel = threading.Event()
        self._stop_pending = False
        self._closing = False
        self._session = None
        self._faulted = False
        self._request_ids: dict[str, Pulse] = {}
        self._worker = threading.Thread(target=self._run, name="laser-session", daemon=True)
        self._worker.start()

    def snapshot(self) -> State:
        with self._lock:
            return self._state

    @staticmethod
    def _confirmed(value):
        if value is not True:
            raise RequestError("Подтвердите отключение питания 24 В.")

    def connect(self, port: str, *, power_off_confirmed: bool) -> State:
        self._confirmed(power_off_confirmed)
        if not isinstance(port, str) or not re.fullmatch(r"[A-Za-z0-9_./:\\-]{1,128}", port):
            raise RequestError("Некорректное имя порта.")
        with self._lock:
            if self._closing or self._state.phase != "disconnected":
                raise RequestError("Сначала отключите текущую сессию.", 409)
            self._cancel.clear()
            self._faulted = False
            self._state = replace(
                self._state,
                port=port,
                phase="connecting",
                message="Проверка контроллера и STOP…",
                last_result=None,
            )
            self._commands.append(("connect", port))
            self._lock.notify()
            return self._state

    def disconnect(self, *, power_off_confirmed: bool) -> State:
        self._confirmed(power_off_confirmed)
        self._cancel.set()
        with self._lock:
            self._cancel.set()
            if self._state.phase == "disconnected":
                return self._state
            self._commands.clear()
            self._commands.append(("disconnect", None))
            self._stop_pending = True
            self._state = replace(self._state, phase="stopping", message="STOP и отключение…")
            self._lock.notify()
            return self._state

    def pulse(self, power, duration_ms, *, ready, request_id) -> State:
        if type(power) is not int or not 0 <= power <= 100:
            raise RequestError("Мощность: целое число от 0 до 100.")
        if type(duration_ms) is not int or not 20 <= duration_ms <= 10000:
            raise RequestError("Длительность: целое число от 20 до 10000 мс.")
        if ready is not True:
            raise RequestError("Подтвердите готовность закрытого стенда.")
        if not isinstance(request_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", request_id):
            raise RequestError("Некорректный идентификатор запроса.")
        config = Pulse(power, duration_ms)
        with self._lock:
            if request_id in self._request_ids:
                if self._request_ids[request_id] != config:
                    raise RequestError("Этот запрос уже использован с другими параметрами.", 409)
                return self._state
            if self._closing:
                raise RequestError("Сервер завершает работу.", 409)
            if power == 0:
                # OFF remains available even when the pulse deduplication budget is full.
                if len(self._request_ids) < REQUEST_LIMIT:
                    self._remember(request_id, config)
            else:
                if (
                    self._state.phase != "idle"
                    or not self._state.connected
                    or self._cancel.is_set()
                ):
                    raise RequestError("Контроллер не готов или уже выполняет команду.", 409)
                self._remember(request_id, config)
                self._state = replace(
                    self._state,
                    pulse=config,
                    phase="starting",
                    message="Запуск одного импульса…",
                    last_result=None,
                )
                self._commands.append(("pulse", config))
                self._lock.notify()
                return self._state
        return self.stop()

    def _remember(self, request_id: str, config: Pulse):
        if len(self._request_ids) >= REQUEST_LIMIT:
            raise RequestError(
                "Лимит запросов исчерпан. Перезапустите сервер при отключённых 24 В.", 409
            )
        self._request_ids = {**self._request_ids, request_id: config}

    def stop(self) -> State:
        self._cancel.set()  # Priority path never waits for a UART operation.
        with self._lock:
            self._cancel.set()  # A simultaneous connect must not clear the priority event.
            if self._state.phase == "disconnected":
                return self._state
            if self._state.phase == "stopping":
                return self._state
            self._commands = deque(
                item for item in self._commands if item[0] not in {"pulse", "connect"}
            )
            self._stop_pending = True
            self._state = replace(
                self._state, phase="stopping", message="Ожидание STOP…", last_result=None
            )
            self._lock.notify()
            return self._state

    def shutdown(self, timeout: float = 6) -> None:
        self._cancel.set()
        with self._lock:
            self._cancel.set()
            self._closing = True
            self._commands.clear()
            self._lock.notify()
        self._worker.join(timeout)

    def _update(self, **fields):
        with self._lock:
            self._state = replace(self._state, **fields)

    def _fault(self):
        with self._lock:
            self._faulted = True
            self._state = replace(
                self._state,
                phase="fault",
                last_result=None,
                message="Нет подтверждения безопасного состояния. Отключите 24 В.",
            )

    def _started(self):
        with self._lock:
            if not self._cancel.is_set():
                self._state = replace(self._state, phase="pulsing", message="Импульс выполняется.")

    def _completed(self, *, message, result, connected=None):
        with self._lock:
            fields = {"connected": connected} if connected is not None else {}
            if not self._cancel.is_set():
                fields = {**fields, "phase": "idle", "message": message, "last_result": result}
            self._state = replace(self._state, **fields)

    def _perform(self, command, argument):
        if command == "connect":
            self._session = self._factory(argument)
            result = self._session.connect()
            self._completed(connected=True, message="Готово. Выход LOW.", result=result)
        elif command == "pulse":
            result = self._session.pulse(
                argument.power,
                argument.duration_ms,
                cancel=self._cancel.is_set,
                on_started=self._started,
            )
            self._completed(message="Импульс завершён. Выход LOW.", result=result)
        elif command == "disconnect":
            if self._session:
                self._session.close()
            self._session = None
            self._faulted = False
            self._update(
                connected=False,
                port=None,
                phase="disconnected",
                message="Отключено.",
                last_result=None,
            )

    def _ack_stop(self):
        fields = {}
        acknowledged = False
        try:
            if self._session:
                result = self._session.stop()
                acknowledged = True
                fields = {
                    "phase": "idle",
                    "message": "STOP подтверждён. Выход LOW.",
                    "last_result": result,
                }
            else:
                fields = {
                    "connected": False,
                    "phase": "disconnected",
                    "port": None,
                    "message": "Отключено.",
                    "last_result": None,
                }
        except Exception:
            fields = {
                "phase": "fault",
                "last_result": None,
                "message": "Нет подтверждения безопасного состояния. Отключите 24 В.",
            }
        finally:
            with self._lock:
                if fields.get("phase") == "fault":
                    self._faulted = True
                if self._faulted or (self._session and not self._state.connected):
                    self._faulted = True
                    fields = {**fields, "phase": "fault"}
                    fields["message"] = (
                        "STOP подтверждён. Отключите и подключите контроллер для восстановления."
                        if acknowledged
                        else "Нет подтверждения безопасного состояния. Отключите 24 В."
                    )
                elif any(command[0] == "disconnect" for command in self._commands):
                    fields = {
                        **fields,
                        "phase": "stopping",
                        "message": "STOP подтверждён. Отключение…",
                    }
                self._state = replace(self._state, **fields)
                self._stop_pending = False
                self._cancel.clear()

    def _run(self):
        try:
            while True:
                with self._lock:
                    self._lock.wait_for(
                        lambda: self._closing or self._stop_pending or self._commands
                    )
                    if self._closing:
                        break
                    stopping = self._stop_pending
                    command = None if stopping else self._commands.popleft()
                if stopping:
                    self._ack_stop()
                    continue
                try:
                    self._perform(*command)
                except Exception as error:
                    if not isinstance(error, (Cancelled, SimulationCancelled)):
                        self._fault()
        finally:
            if self._session:
                try:
                    self._session.stop()
                except Exception:
                    self._fault()
                try:
                    self._session.close()
                except Exception:
                    self._fault()
