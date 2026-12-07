"""Веб-интерфейс станции роя (шаг 4).

Запуск:
  ~/.platformio/penv/bin/python -I tools/station_web.py /dev/cu.usbserial-11120
затем открыть http://localhost:8765 . Выход — Ctrl+C.

Сервер слушает только 127.0.0.1. Логика та же, что в station.py (реестр, повторы, ESTOP);
страница раз в 300 мс забирает /api/state и отправляет команды в /api/cmd.
"""
import http.server
import json
import os
import pathlib
import queue
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import serial  # noqa: E402

import stand  # noqa: E402
import station  # noqa: E402

HOST, PORT = "127.0.0.1", 8765
PAGE = pathlib.Path(__file__).resolve().parent / "web" / "index.html"
STAND_PAGE = pathlib.Path(__file__).resolve().parent / "web" / "stand.html"
lock = threading.Lock()
lines = queue.Queue()
info = {"gw_ok": False, "gw_id": None, "port_ok": False}


def snapshot(st):
    now = time.time()
    drones = []
    for node, d in sorted(st.drones.items()):
        drones.append(dict(id=node, status=d.compute_status(now), state=d.state, x=d.x, y=d.y, batt=d.batt,
                           shots=d.shots, hops=d.hops, age=round(now - d.last, 1), loss=round(100 * d.loss(now)),
                           blocked=node in st.blocked, path=d.path, nbrs=d.nbrs, scout=d.scout, fc=d.fc,
                           trim=st.trims.get(node, [0, 0])))
    e = st.estop
    estop = None
    if e:
        estop = dict(id=e["id"], expect=e["expect"], done="done" in e,
                     acked={k: round(1000 * v) for k, v in e["acked"].items()},
                     age=round(now - e["first"], 1))
    pending = [dict(id=i, node=p["node"], what=p["what"], tries=p["tries"]) for i, p in st.pending.items()]
    packets = [dict(p, ago=round(now - p["t"], 2)) for p in st.packets]
    for p in packets:
        del p["t"]
    return dict(gw_ok=info["gw_ok"], gw_id=info["gw_id"], port_ok=info["port_ok"], gw_nbrs=st.gw_nbrs, packets=packets, range=st.range, drones=drones, estop=estop, pending=pending,
                log=list(station.LOG)[-150:])


def serial_session(st, port):
    """Работает с открытым портом, пока он жив. Исключение — порт пропал."""
    alive = threading.Event()
    alive.set()
    why = []

    def reader():
        buf = b""
        while alive.is_set():
            try:
                buf += port.read(port.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError) as e:
                why.append(f"{type(e).__name__}: {e}")  # настоящая причина — в журнал
                alive.clear()
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("ascii", "replace").strip()
                if text and text.isprintable():
                    lines.put(("gw", text))

    threading.Thread(target=reader, daemon=True).start()
    last_gw_try = 0.0
    while alive.is_set():
        now = time.time()
        with lock:
            if not info["gw_ok"] and now - last_gw_try > 1:
                last_gw_try = now
                st.send("GW")
        try:
            src, text = lines.get(timeout=0.02)
        except queue.Empty:
            src = None
        with lock:
            if src == "op":
                st.command(text)
            elif src == "gw":
                if text.startswith("OK GW"):
                    if not info["gw_ok"]:
                        station.log(f"GATEWAY READY: {text}")
                        if st.range:
                            st.send(f"RANGE {st.range}")   # шлюз перезапустился — восстанавливаем радиус
                    info["gw_ok"], info["gw_id"] = True, text.split()[-1]
                elif text.startswith("READY MESH-LAB-04"):
                    info["gw_ok"] = False   # шлюз перезагрузился — снова назначаем роль
                    station.log(f"GW: {text}")
                else:
                    st.on_line(text)
            st.tick()
    raise serial.SerialException(f"port lost: {why[0] if why else '?'}; порт в системе: "
                                 f"{'есть' if os.path.exists(port.port) else 'НЕТ'}")


def serial_loop(st, port_name):
    """Держит связь со шлюзом: если USB пропал, ждёт и переоткрывает порт."""
    while True:
        try:
            with serial.Serial(port_name, 115200, timeout=0.05) as p:
                p.dtr = False
                p.rts = False
                with lock:
                    st.port = p
                    info["port_ok"] = True
                serial_session(st, p)
        except (serial.SerialException, OSError) as e:
            with lock:
                if info.get("port_ok", True):
                    station.log(f"ERR USB шлюза пропал ({e}); переподключаемся…")
                info["port_ok"] = False
                info["gw_ok"] = False
                st.port = None
            time.sleep(1)


def run_bench(sim, n_lasers, n_plants):
    try:
        result = stand.benchmark(n_lasers, n_plants, runs=40)
    except Exception as e:                       # noqa: BLE001 — показать на странице, а не уронить станцию
        result = {"running": False, "error": str(e), "rows": [], "n_lasers": n_lasers, "n_plants": n_plants, "runs": 0}
    with lock:
        sim.bench = result


def stand_loop(sim):
    """Симуляция стенда (stand.py) — 10 шагов в секунду, под тем же замком, что и станция."""
    last = time.time()
    while True:
        time.sleep(0.1)
        now = time.time()
        with lock:
            sim.tick(now - last)
        last = now


class Handler(http.server.BaseHTTPRequestHandler):
    st = None
    sim = None

    def log_message(self, *_):
        pass

    def reply(self, code, body, ctype):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.reply(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/stand":
            self.reply(200, STAND_PAGE.read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/api/stand":
            with lock:
                body = json.dumps(self.sim.snapshot())
            self.reply(200, body, "application/json")
        elif self.path == "/api/state":
            with lock:
                body = json.dumps(snapshot(self.st))
            self.reply(200, body, "application/json")
        else:
            self.reply(404, "not found", "text/plain")

    def do_POST(self):
        if self.path not in ("/api/cmd", "/api/stand"):
            return self.reply(404, "not found", "text/plain")
        length = min(int(self.headers.get("Content-Length", 0)), 200)
        try:
            cmd = str(json.loads(self.rfile.read(length))["cmd"])[:64]
        except (ValueError, KeyError, TypeError):
            return self.reply(400, "bad request", "text/plain")
        if not cmd.isprintable():
            return self.reply(400, "bad request", "text/plain")
        if self.path == "/api/stand" and cmd == "bench":   # сравнение алгоритмов — в фоне, без замка
            with lock:
                if not (self.sim.bench and self.sim.bench.get("running")):
                    self.sim.bench = {"running": True}
                    args = (self.sim.n_lasers, len(self.sim.plants))
                    threading.Thread(target=run_bench, args=(self.sim, *args), daemon=True).start()
        elif self.path == "/api/stand":             # симуляции шлюз не нужен — выполняем сразу
            with lock:
                self.sim.command(cmd.split())
        else:
            lines.put(("op", cmd))
        self.reply(200, "{}", "application/json")


def main():
    port_name = sys.argv[1]
    st = station.Station(None)
    Handler.st = st
    # Стенд в симуляции. Настоящий выстрел (если включён на странице стенда) — обычная команда fire станции.
    sim = stand.Stand()
    sim.fire_hook = lambda node, power, ms: st.start_cmd(node, "fire", power, ms, what=f"ОГОНЬ (стенд) {power}% {ms} мс")
    Handler.sim = sim
    threading.Thread(target=stand_loop, args=(sim,), daemon=True).start()
    # Мак не должен засыпать, пока работает станция: во сне macOS снимает питание с USB, шлюз пропадает,
    # USB будит Мак, через ~45 с он засыпает снова — обрывы каждые 47,7 с (найдено 2026-11-27).
    # Экран гаснуть может. Запрет снимается сам, когда станция закрывается.
    if sys.platform == "darwin":
        subprocess.Popen(["caffeinate", "-i", "-w", str(os.getpid())])
    threading.Thread(target=serial_loop, args=(st, port_name), daemon=True).start()
    server = http.server.ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"Станция: http://localhost:{PORT}  (Ctrl+C — выход)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
