"""Держит порт ESP открытым (без сброса) и шлёт PINTEST, когда появится файл-триггер. Выход через 15 мин."""
import os, sys, time, serial
port, trig = sys.argv[1], sys.argv[2]; cmd = sys.argv[3] if len(sys.argv) > 3 else "PINTEST"
with serial.Serial(port, 115200, timeout=0.05) as p:
    p.dtr = False; p.rts = False
    t0 = time.time(); sent = None
    while time.time() - t0 < 900:
        line = p.readline().decode("utf-8", "replace").strip()
        if line and ("PINTEST" in line or "LASER" in line or "READY" in line or sent):
            print(f"{time.time()-t0:7.2f}s  {line}", flush=True)
        if sent is None and os.path.exists(trig):
            os.remove(trig)
            p.write(cmd.encode() + b"\n"); sent = time.time()
            print(f"{time.time()-t0:7.2f}s  >>> {cmd}", flush=True)
        if sent and time.time() - sent > 2:
            break
