"""Читает USB-лог NodeMCU и печатает строки с временем от старта.

Запуск: ~/.platformio/penv/bin/python -I tools/serial_log.py /dev/cu.usbserial-XXXX 20
(второй аргумент — сколько секунд слушать, по умолчанию 20).
Открытие порта может перезагрузить плату — питание лазера держать выключенным.
"""
import sys
import time

import serial

args = [a for a in sys.argv[1:] if a != "--reset"]
port = args[0]
seconds = float(args[1]) if len(args) > 1 else 20.0
with serial.Serial(port, 115200, timeout=0.1) as p:
    # Некоторые USB-платы (ESP32-CAM-MB) держат чип в сбросе, пока RTS/DTR активны.
    p.dtr = False
    p.rts = False
    if "--reset" in sys.argv:          # перезагрузка платы через RTS, как при прошивке
        p.dtr = False
        p.rts = True
        time.sleep(0.1)
        p.rts = False
    start = time.time()
    buf = b""
    while time.time() - start < seconds:
        buf += p.read(256)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("ascii", "replace").strip()
            if text and text.isprintable():
                print(f"{time.time() - start:6.2f}s  {text}", flush=True)
