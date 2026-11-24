"""Сценарий: читает лог узла и в заданные секунды отправляет ему команды.

Запуск:
  ~/.platformio/penv/bin/python -I tools/serial_session.py <port> <seconds> "10:BLOCK 78" "25:UNBLOCK 78"
Каждый аргумент после длительности — «секунда:команда». Плата не перезагружается.
"""
import sys
import time

import serial

port, seconds = sys.argv[1], float(sys.argv[2])
plan = sorted((float(t), cmd) for t, cmd in (a.split(":", 1) for a in sys.argv[3:]))
with serial.Serial(port, 115200, timeout=0.05) as p:
    p.dtr = False
    p.rts = False
    start = time.time()
    buf = b""
    while time.time() - start < seconds:
        elapsed = time.time() - start
        while plan and plan[0][0] <= elapsed:
            _, cmd = plan.pop(0)
            print(f"{elapsed:6.2f}s  >>> {cmd}", flush=True)
            p.write(cmd.encode("ascii") + b"\n")
        buf += p.read(512)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("ascii", "replace").strip()
            if text and text.isprintable():
                print(f"{time.time() - start:6.2f}s  {text}", flush=True)
