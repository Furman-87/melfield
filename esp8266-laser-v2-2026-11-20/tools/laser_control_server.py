"""Local browser control for a prepared enclosed civilian laser bench.

Run with ``python -m tools.laser_control_server --simulate`` for software-only use.
The server never connects until the browser explicitly requests a connection.
"""

# ruff: noqa: RUF001 -- UI messages intentionally use Russian Cyrillic.

from __future__ import annotations

import argparse
import hmac
import json
import secrets
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from tools.laser_control_state import Controller, RequestError

WEB_ROOT = Path(__file__).with_name("laser_control_web")
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}
SCHEMAS = {
    "/api/connect": {"port", "power_off_confirmed"},
    "/api/disconnect": {"power_off_confirmed"},
    "/api/pulse": {"power", "duration_ms", "ready", "request_id"},
    "/api/stop": set(),
}
CSP = (
    "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; "
    "frame-ancestors 'none'; base-uri 'none'; object-src 'none'; form-action 'none'"
)


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate key")
        result = {**result, key: value}
    return result


def list_ports(mode: str) -> list[str]:
    if mode == "simulation":
        return ["SIMULATOR"]
    try:
        from serial.tools import list_ports as serial_ports
    except ImportError:
        return []
    return sorted(port.device for port in serial_ports.comports())


class LaserServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, controller: Controller, *, port: int, web_root: Path):
        self.controller = controller
        self.session_token = secrets.token_hex(16)
        self.web_root = web_root
        super().__init__(("127.0.0.1", port), LaserHandler)
        self.expected_host = f"127.0.0.1:{self.server_address[1]}"
        self.expected_origin = f"http://{self.expected_host}"


class LaserHandler(BaseHTTPRequestHandler):
    server: LaserServer

    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def log_message(self, *_args):
        pass

    def _send(self, status, payload, content_type="application/json; charset=utf-8"):
        data = (
            payload
            if isinstance(payload, bytes)
            else json.dumps(payload, ensure_ascii=False).encode("utf-8")
        )
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Security-Policy", CSP)
        self.send_header("Referrer-Policy", "no-referrer")
        self.end_headers()
        self.wfile.write(data)

    def _error(self, status, message):
        self.close_connection = True
        self._send(status, {"ok": False, "error": message})
        self._drain_rejected_request()

    def _drain_rejected_request(self):
        """Deliver the error before closing over unread, possibly fragmented bytes.

        Windows may reset a socket closed with unread input and discard the error
        response. Half-close the response, then discard at most 4096 bytes for at
        most 50 ms. No rejected bytes are parsed or dispatched as a command.
        """
        deadline = time.monotonic() + 0.05
        remaining = 4096
        try:
            self.connection.shutdown(socket.SHUT_WR)
            while remaining:
                budget = deadline - time.monotonic()
                if budget <= 0:
                    break
                self.connection.settimeout(budget)
                data = self.rfile.read1(remaining)
                if not data:
                    break
                remaining -= len(data)
        except OSError:
            # A closed client or a drain timeout ends this rejected connection.
            return

    def _single_header(self, name):
        values = self.headers.get_all(name, [])
        return values[0] if len(values) == 1 else None

    def _host_allowed(self):
        if self._single_header("Host") != self.server.expected_host:
            self._error(403, "Доступ разрешён только через локальный адрес 127.0.0.1.")
            return False
        return True

    def do_GET(self):
        if not self._host_allowed():
            return
        if self.path == "/api/state":
            self._send(200, self.server.controller.snapshot().to_dict())
        elif self.path == "/api/ports":
            try:
                self._send(200, {"ports": list_ports(self.server.controller.snapshot().mode)})
            except Exception:
                self._error(500, "Не удалось получить список портов.")
        elif self.path in STATIC:
            filename, content_type = STATIC[self.path]
            try:
                content = (self.server.web_root / filename).read_bytes()
                if filename == "index.html":
                    content = content.replace(
                        b"{{SESSION_TOKEN}}", self.server.session_token.encode("ascii")
                    )
                self._send(200, content, content_type)
            except OSError:
                self._error(404, "Файл интерфейса недоступен.")
        else:
            self._error(404, "Адрес не найден.")

    def _authorized(self):
        if not self._host_allowed():
            return False
        origin = self._single_header("Origin")
        token = self._single_header("X-Laser-Token")
        content_type = self._single_header("Content-Type")
        valid_token = (
            isinstance(token, str)
            and token.isascii()
            and hmac.compare_digest(token, self.server.session_token)
        )
        if origin != self.server.expected_origin or not valid_token:
            self._error(403, "Запрос заблокирован: неверный источник или токен сессии.")
            return False
        if content_type != "application/json":
            self._error(403, "Команды принимаются только как application/json.")
            return False
        return True

    def _body(self):
        length = self._single_header("Content-Length")
        if self.headers.get_all("Transfer-Encoding") or length is None:
            raise RequestError("Некорректный формат запроса.")
        if (
            len(length) > 4
            or not length.isascii()
            or not length.isdigit()
            or not 1 <= int(length) <= 2048
        ):
            raise RequestError("Размер запроса должен быть от 1 до 2048 байт.")
        payload = self.rfile.read(int(length))
        if len(payload) != int(length):
            raise RequestError("Запрос не получен полностью.")
        try:
            body = json.loads(payload.decode("utf-8"), object_pairs_hook=_unique_object)
        except (ValueError, UnicodeError) as error:
            raise RequestError("Некорректный JSON.") from error
        if not isinstance(body, dict) or set(body) != SCHEMAS[self.path]:
            raise RequestError("Неверный состав параметров запроса.")
        return body

    def do_POST(self):
        if not self._authorized():
            return
        if self.path not in SCHEMAS:
            self._error(404, "Адрес не найден.")
            return
        try:
            body = self._body()
            controller = self.server.controller
            actions = {
                "/api/connect": controller.connect,
                "/api/disconnect": controller.disconnect,
                "/api/pulse": controller.pulse,
                "/api/stop": controller.stop,
            }
            state = actions[self.path](**body)
            self._send(202, {"ok": True, "state": state.to_dict()})
        except RequestError as error:
            self._error(error.status, str(error))
        except (TimeoutError, OSError):
            self._error(400, "Запрос не получен полностью.")
        except Exception:
            self._error(500, "Ошибка контроллера. Проверьте состояние и отключите 24 В.")


def create_server(controller: Controller, *, port: int = 8765, web_root=WEB_ROOT) -> LaserServer:
    if type(port) is not int or not 0 <= port <= 65535:
        raise ValueError("port must be between 0 and 65535")
    return LaserServer(controller, port=port, web_root=Path(web_root))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulate", action="store_true", help="Без физического оборудования")
    parser.add_argument("--port", type=int, default=8765, help="HTTP порт на 127.0.0.1")
    args = parser.parse_args(argv)
    controller = Controller(mode="simulation" if args.simulate else "hardware")
    try:
        server = create_server(controller, port=args.port)
    except (OSError, ValueError) as error:
        controller.shutdown()
        parser.exit(2, f"Не удалось запустить сервер: {error}\n")
    print(f"Режим: {controller.snapshot().mode}; {server.expected_origin}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        controller.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
