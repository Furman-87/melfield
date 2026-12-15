"""Станция роя (шаг 4): реестр дронов, команды с подтверждением, ESTOP с повторами.

Запуск:
  ~/.platformio/penv/bin/python -I tools/station.py <port> <seconds> ["t:команда" ...]
  seconds = 0 — интерактивный режим, команды вводятся с клавиатуры, выход Ctrl+C.

Команды:
  goto <id> <x> <y>   лететь в точку (см)       fire <id>       «выстрел» (только в HOLD)
  resume <id|all>     выйти из ESTOP/FAILSAFE   estop           остановить всех
  block <id> / unblock <id> / routes            эмуляция расстояния на шлюзе
  range <см>          виртуальная дальность радио (0 — выключить)
  Разведчик (настоящий дрон):
  takeoff <id> [см]   взлёт на высоту (по умолчанию 100 см)
  hover <id>          висеть          land <id>    сесть (у земли — дизарм)
  nudge <id> <forward|back|left|right|yawl|yawr> [мс] [сила]   короткий наклон/поворот
  Лазерный дрон:
  laser_on <id> / laser_off <id>   разрешить / запретить лазер (запрет — и при потере связи со страницей)
  move <id> <вперёд см> <вправо см>  сдвинуться (по позиции Betaflight; до ±50 см по оси, только в висении)
  set_hover <id> <1100..1700>     записать ap_hover_throttle в полётник (без арма; по мешу)
  fire <id> <мощность %> <мс>      один выстрел (только если лазер разрешён; до 1000 мс)
  table               напечатать реестр
"""
import collections
import csv
import json
import pathlib
import queue
import sys
import threading
import time

import serial

ONLINE_S, LOST_S = 1.2, 3.0          # телеметрия идёт 2 раза в секунду (разведчик в полёте — 10)
LOSS_DEGRADED = 0.2
CMD_RETRY_S, CMD_TRIES = 0.3, 4
ESTOP_RETRY_S, ESTOP_TRIES = 0.2, 10
OPS = {"goto": 1, "fire": 2, "resume": 3, "takeoff": 4, "hover": 5, "land": 6, "nudge": 7, "arm": 8, "disarm": 9,
       "laser_on": 10, "laser_off": 11, "set_hover": 12, "hop": 13, "emland": 14, "move": 15}
# причина перезагрузки ESP8266 (rst_info.reason + 1)
BOOT_REASONS = ["?", "включение / провал питания", "аппаратный сторожевой таймер (зависла)", "СБОЙ ПРОГРАММЫ (исключение)",
                "программный сторожевой таймер (зависла)", "программный перезапуск", "выход из сна", "внешний сброс (кнопка / USB)"]
AP_PHASES = ["GROUND", "TAKEOFF", "HOVER", "NUDGE", "LAND", "OFF", "SPOOL", "CLIMB", "EMERG"]   # SPOOL — раскрутка до газа зависания перед ВЗЛЁТОМ
# причина последнего дизарма (старшие 4 бита фазы в телеметрии; 0 — не было с момента арма)
DISARM_REASONS = ["", "команда со страницы", "мёртвый выключатель (нет сигнала со страницы 0,7 с)", "ESTOP",
                  "посадка", "оценка высоты сошла с ума", "Betaflight выключился сам"]
# направление наклона -> (roll, pitch, yaw) в долях силы
NUDGE_DIRS = {"forward": (0, 1, 0), "back": (0, -1, 0), "left": (-1, 0, 0), "right": (1, 0, 0),
              "yawl": (0, 0, -1), "yawr": (0, 0, 1)}

FLIGHTS = pathlib.Path(__file__).resolve().parent.parent / "flights"   # mesh-lab/flights/*.csv
TRIMS = FLIGHTS / "trim.json"   # поправка наклона по дронам: {"02": [pitch, roll]}, единицы стика, +pitch вперёд, +roll вправо
FLIGHT_TAIL_S = 5.0                   # после дизарма пишем ещё столько секунд
FLIGHT_COLS = ["t", "node", "seq", "hops", "phase", "armed", "override", "alt_cm", "rel_cm", "vario_cms",
               "roll", "pitch", "yaw", "motors", "hover_motor", "vbat", "rssi", "disable",
               "baro_raw_cm", "baro_temp_c", "acc_z_g", "gas_level", "gas_cut", "laser_on", "odo_fwd_cm", "odo_right_cm"]
# 2026-12-15: состояние ядра автопилота на полётнике (Melfield v2, строка шлюза FCX), последнее перед строкой FC
CORE_PHASES = ["IDLE", "SPOOL", "LIFTOFF", "CLIMB", "HOVER", "MOVE", "LAND", "TOUCHDOWN", "EMERG_LAND"]
CORE_COLS = ["core_age_s", "core_phase", "pos_n_cm", "pos_e_cm", "vel_n_cms", "vel_e_cms", "vel_u_cms", "pos_err_cm",
             "pos_flags", "flow_q", "flow_dt_ms", "flow_rej", "rf_raw_cm", "preflight", "hover_thr",
             "bias_n", "bias_e", "bias_u"]
FLIGHT_COLS += CORE_COLS

start = time.time()

def core_row(core, now):
    if not core:
        return [""] * len(CORE_COLS)
    return [f"{now - core['t']:.2f}"] + [core[c] for c in CORE_COLS[1:]]
LOG = collections.deque(maxlen=300)   # последние события — для веб-интерфейса


# Причины «армиться нельзя» в Betaflight 4.3 (номер бита -> имя, как в CLI status).
ARMING_DISABLE = ["NOGYRO", "FAILSAFE", "RXLOSS", "BADRX", "BOXFAILSAFE", "RUNAWAY", "CRASH", "THROTTLE",
                  "ANGLE", "BOOTGRACE", "NOPREARM", "LOAD", "CALIB", "CLI", "CMS", "BST", "MSP", "PARALYZE",
                  "GPS", "RESCUE SW", "RPMFILTER", "REBOOT_REQD", "DSHOT_BBANG", "NO_ACC_CAL", "MOTOR_PROTO",
                  "ARMSWITCH"]


DSHOT_IDLE = 0.055   # dshot_idle_value 550 по умолчанию; моторы на нулевом газе крутятся на 5,5 %


def hover_throttle(motor):
    """Средний выход на моторы (1000..2000) → газ, который надо вписать в ap_hover_throttle.
    Betaflight кладёт газ поверх холостых оборотов: motor = idle + throttle·(1 − idle)."""
    if not motor:
        return 0
    thr = ((motor - 1000) / 1000 - DSHOT_IDLE) / (1 - DSHOT_IDLE)
    return round(1050 + 950 * max(0.0, thr))   # ALTHOLD BF: газ → моторы от min_check=1050


def arming_reasons(mask):
    return [name for bit, name in enumerate(ARMING_DISABLE) if mask >> bit & 1]


def ids(text):
    """«34>7C>78» или «78,7C» -> ['34', '7C', '78']; «-» -> []."""
    return [] if text == "-" else text.replace(">", ",").split(",")


def log(text):
    line = f"{time.time() - start:7.2f}s  {text}"
    LOG.append(line)
    print(line, flush=True)


class FlightLog:
    """Запись полёта разведчика: CSV с каждым пакетом телеметрии от арма до FLIGHT_TAIL_S после дизарма.
    rel_cm — высота над точкой взлёта (барометр в момент перехода в TAKEOFF), как её считает автопилот."""

    def __init__(self):
        self.file = self.writer = None
        self.base = None
        self.until = 0.0
        self.t0 = 0.0

    def feed(self, now, node, seq, hops, fc):
        if fc["armed"]:
            self.until = now + FLIGHT_TAIL_S
            if self.file is None:
                FLIGHTS.mkdir(exist_ok=True)
                name = FLIGHTS / time.strftime(f"%Y-%m-%d_%H%M%S_{node}.csv")
                self.file = open(name, "w", newline="")
                self.writer = csv.writer(self.file)
                self.writer.writerow(FLIGHT_COLS)
                self.t0, self.base = now, None
                log(f"SCOUT {node} запись полёта: {name.relative_to(FLIGHTS.parent)}")
        if self.file is None:
            return
        if fc["phase"] == "TAKEOFF" and self.base is None:
            self.base = fc["alt"]
        rel = fc["alt"] - self.base if self.base is not None else ""
        self.writer.writerow([f"{now - self.t0:.2f}", node, seq, hops, fc["phase"], int(fc["armed"]),
                              int(fc["override"]), fc["alt"], rel, fc["vario"], fc["roll"], fc["pitch"], fc["yaw"],
                              fc["motors"], fc["hover_motor"], fc["vbat"], fc["rssi"], "|".join(fc["disable"]),
                              fc["baro_raw"], fc["baro_temp"], fc["acc_z"], fc["gas_level"], int(fc["gas_cut"]),
                              int(fc["laser_on"]), fc.get("odo_f", ""), fc.get("odo_r", "")]
                             + core_row(fc.get("core"), now))
        if fc["phase"] == "GROUND" and not fc["armed"]:
            self.base = None
        if now > self.until:
            self.file.close()
            self.file = None
            log(f"SCOUT {node} запись полёта закрыта")
        else:
            self.file.flush()


class Drone:
    def __init__(self, node):
        self.node = node
        self.last = 0.0
        self.seen = []                 # (время, seq) за последние 10 с — для потерь
        self.state = "?"
        self.x = self.y = self.batt = self.shots = self.hops = 0
        self.status = "ONLINE"
        self.path = []                 # каким путём пришла последняя телеметрия
        self.nbrs = []                 # кого дрон слышит в обе стороны
        self.scout = False             # настоящий дрон (телеметрия из Betaflight)
        self.fc = {}

    def loss(self, now):
        self.seen = [(t, s) for t, s in self.seen if now - t < 10]
        if len(self.seen) < 2:
            return 0.0
        seqs = [s for _, s in self.seen]
        expected = max(seqs) - min(seqs) + 1
        return 1 - len(set(seqs)) / expected

    def compute_status(self, now):
        age = now - self.last
        if age > LOST_S:
            return "LOST"
        if age > ONLINE_S or self.loss(now) > LOSS_DEGRADED:
            return "DEGRADED"
        return "ONLINE"


class Station:
    def __init__(self, port):
        self.port = port
        self.drones = {}
        self.flight = FlightLog()
        self.core = {}   # node -> последнее состояние ядра автопилота (строка FCX)
        self.next_cmd = 1
        self.pending = {}              # cmd_id -> dict(node, line, tries, sent, first)
        self.next_estop = 1
        self.estop = None              # текущая рассылка ESTOP
        self.blocked = set()           # узлы, которые шлюз «не слышит» (BLOCK)
        self.gw_nbrs = []              # соседи шлюза
        self.range = 0                 # виртуальная дальность радио, см (0 — выключена)
        try:
            self.trims = {k: list(v) for k, v in json.loads(TRIMS.read_text()).items()}
        except Exception:
            self.trims = {}
        self.packets = collections.deque(maxlen=60)   # пройденные пути — для анимации
        self.next_pid = 1

    def packet(self, kind, node, out, back, **extra):
        self.packets.append(dict(pid=self.next_pid, t=time.time(), kind=kind, node=node, out=out, back=back, **extra))
        self.next_pid += 1

    def send(self, line):
        if self.port is None:          # USB шлюза сейчас отключён
            log(f"ERR нет связи со шлюзом, не отправлено: {line}")
            return
        try:
            self.port.write(line.encode("ascii") + b"\n")
        except (serial.SerialException, OSError):
            log(f"ERR запись в порт не удалась: {line}")

    # ----- входящие строки шлюза -----
    def on_line(self, text):
        now = time.time()
        parts = text.split()
        if parts[0] == "FC" and len(parts) in (17, 19, 23):
            node, seq, hops, state = parts[1], int(parts[2]), int(parts[3]), parts[4]
            roll, pitch, yaw, mv, flags, rssi = map(int, parts[5:11])
            boot = (yaw & 0xFFFF) >> 12 & 7          # причина последней перезагрузки ESP (0 — старая прошивка)
            yaw &= 0x1FF
            d = self.drones.get(node)
            rebooted = False
            if d is None:
                d = self.drones[node] = Drone(node)
                log(f"NEW SCOUT {node} (настоящий дрон)")
                rebooted = True
            if d.seen and seq < d.seen[-1][1]:
                d.seen = []
                rebooted = True
            if rebooted and boot:
                log(f"SCOUT {node} ESP СТАРТОВАЛА, причина перезагрузки: {BOOT_REASONS[boot]}")
            d.seen.append((now, seq))
            alt, vario, phase_raw = int(parts[12]), int(parts[13]), int(parts[14])
            phase, dr, gas_cut = phase_raw & 15, (phase_raw >> 4) & 7, bool(phase_raw & 0x80)
            fc = dict(armed=bool(flags & 1), link=bool(flags & 2), override=bool(flags & 4),
                      mac_arm=bool(flags & 8), hb=bool(flags & 16), gas=bool(flags & 32),
                      laser=bool(flags & 64), laser_on=bool(flags & 128), gas_cut=gas_cut,
                      roll=roll / 10, pitch=pitch / 10, yaw=yaw, vbat=mv / 1000, rssi=rssi,
                      disable=arming_reasons(int(parts[11], 16)), alt=alt, vario=vario,
                      phase=AP_PHASES[phase] if phase < len(AP_PHASES) else "?",
                      disarm_reason=DISARM_REASONS[dr] if dr < len(DISARM_REASONS) else f"код {dr}")
            # моторы (1000..2000) сейчас и в среднем за ровное висение; из второго — оценка ap_hover_throttle
            motors, hover = (int(parts[17]), int(parts[18])) if len(parts) >= 19 else (0, 0)
            fc.update(motors=motors, hover_motor=hover, hover_thr=hover_throttle(hover))
            # «лёгкий чёрный ящик»: сырой барометр (см), его температура (°C), ускорение z (g), уровень газа на земле
            if len(parts) == 23 and fc["laser"]:
                # лазерный: на месте барометра — позиция по оценке Betaflight, см от точки взлёта (вперёд, вправо)
                fc.update(odo_f=int(parts[19]), odo_r=int(parts[20]), baro_raw="", baro_temp="",
                          acc_z=round(int(parts[21]) / 2048, 3), gas_level=int(parts[22]))
            elif len(parts) == 23:
                fc.update(baro_raw=int(parts[19]), baro_temp=int(parts[20]) / 100, acc_z=round(int(parts[21]) / 2048, 3),
                          gas_level=int(parts[22]))
            else:
                fc.update(baro_raw="", baro_temp="", acc_z="", gas_level="")
            fc["core"] = self.core.get(node)
            old = d.fc
            self.flight.feed(now, node, seq, hops, fc)
            if old and old["armed"] != fc["armed"]:
                why = f" — причина: {fc['disarm_reason']}" if not fc["armed"] and fc["disarm_reason"] else ""
                log(f"SCOUT {node} {'ARMED' if fc['armed'] else 'DISARMED'}{why}")
            if old and fc["disarm_reason"] and old.get("disarm_reason") != fc["disarm_reason"] and old["armed"] == fc["armed"]:
                log(f"SCOUT {node} причина дизарма: {fc['disarm_reason']}")
            if old and old.get("phase") != fc["phase"]:
                pos = f", позиция вперёд {fc['odo_f']} вправо {fc['odo_r']} см" if "odo_f" in fc else ""
                log(f"SCOUT {node} фаза {old.get('phase')} -> {fc['phase']} (высота {alt} см{pos})")
            if old and fc["phase"] == "GROUND" and hover and old.get("hover_motor") != hover:
                log(f"SCOUT {node} ТЕСТ ОТРЫВА: оторвался на моторах {hover} → ap_hover_throttle ≈ {fc['hover_thr']}")
            if old and old.get("phase") == "HOVER" and fc["phase"] != "HOVER" and hover:
                log(f"SCOUT {node} газ зависания: моторы {hover} → ap_hover_throttle ≈ {fc['hover_thr']}")
            if old and old.get("override") != fc["override"]:
                log(f"SCOUT {node} удержание высоты (ALTHOLD): {'ВКЛ' if fc['override'] else 'ВЫКЛ'}")
            if old and old.get("hb") != fc["hb"]:
                log(f"SCOUT {node} сигнал «станция на связи»: {'есть' if fc['hb'] else 'НЕТ (мёртвый выключатель)'}")
            if old and old.get("gas") != fc["gas"]:
                log(f"SCOUT {node} газ на земле: {'ДАЁМ' if fc['gas'] else 'отпустили'}")
            if old and fc["gas_cut"] and not old.get("gas_cut"):
                log(f"SCOUT {node} ГАЗ СНЯТ защитой: дрон начал отрываться или заваливаться")
            if old and old.get("laser_on") != fc["laser_on"]:
                log(f"SCOUT {node} ЛАЗЕР: {'РАЗРЕШЁН' if fc['laser_on'] else 'запрещён'}")
            if old and old["link"] != fc["link"]:
                log(f"SCOUT {node} связь с полётным контроллером: {'есть' if fc['link'] else 'НЕТ'}")
            if state != d.state and d.state != "?":
                log(f"DRONE {node} state {d.state} -> {state}")
            d.scout, d.fc, d.last, d.state, d.hops, d.x, d.y, d.batt = True, fc, now, state, hops, 0, 0, mv
            d.path, d.nbrs = ids(parts[15]), ids(parts[16])
            self.packet("telem", node, out=[], back=d.path)
        elif parts[0] == "FCX" and len(parts) == 20:
            v = [int(x) for x in parts[3:]]
            ph = v[0]
            self.core[parts[1]] = dict(zip(CORE_COLS[1:], [CORE_PHASES[ph] if ph < len(CORE_PHASES) else ph] + v[1:7]
                                           + [f"0x{v[7]:02X}"] + v[8:12] + [f"0x{v[12]:02X}"] + v[13:]), t=now)
        elif parts[0] == "NBR" and len(parts) == 2:
            self.gw_nbrs = ids(parts[1])
        elif parts[0] == "TEL" and len(parts) == 11:
            node = parts[1]
            seq, hops, state, x, y, batt, shots = int(parts[2]), int(parts[3]), parts[4], *map(int, parts[5:9])
            d = self.drones.get(node)
            if d is None:
                d = self.drones[node] = Drone(node)
                log(f"NEW DRONE {node}")
            if d.seen and seq < d.seen[-1][1]:
                d.seen = []            # дрон перезагрузился
            d.seen.append((now, seq))
            if state != d.state and d.state != "?":
                log(f"DRONE {node} state {d.state} -> {state}")
            d.last, d.state, d.x, d.y, d.batt, d.shots, d.hops = now, state, x, y, batt, shots, hops
            d.path, d.nbrs = ids(parts[9]), ids(parts[10])
            self.packet("telem", node, out=[], back=d.path)
        elif parts[0] == "ACK" and len(parts) == 8:
            back, out = ids(parts[6]), ids(parts[7])
            if out and out[-1] != parts[1]:
                out.append(parts[1])   # путь команды записан до дрона — дописываем сам дрон
            self.on_ack(parts[1], int(parts[2]), parts[3], int(parts[4]), int(parts[5]), now, out, back)
        elif parts[0] in ("OK",) and len(parts) > 1 and parts[1] in ("CMD", "ESTOP"):
            pass                       # эхо отправки — не шумим
        elif parts[0] == "OK" and len(parts) == 3 and parts[1] in ("BLOCK", "UNBLOCK"):
            (self.blocked.add if parts[1] == "BLOCK" else self.blocked.discard)(parts[2])
            log(f"GW: {text}")
        else:
            log(f"GW: {text}")

    def on_ack(self, node, ident, result, extra, hops, now, out=(), back=()):
        route = f"  [{'>'.join(out)} | {'>'.join(back)}]" if out else ""
        if extra & 0x100:              # ответ на ESTOP
            e = self.estop
            if e and ident == e["id"] and node not in e["acked"]:
                e["acked"][node] = now - e["first"]
                ms = round(1000 * (now - e["first"]))
                log(f"ESTOP ack {node} after {ms} ms, try {extra & 0xFF}, hops {hops}{route}")
                self.packet("estop", node, out=list(out), back=list(back), what="ESTOP", result="OK", ms=ms)
            return
        p = self.pending.pop(ident, None)
        if p:
            ms = round(1000 * (now - p["first"]))
            log(f"ACK {node} cmd {ident} {p['what']}: {result} in {ms} ms, try {p['tries']}, hops {hops}{route}")
            self.packet("cmd", node, out=list(out), back=list(back), what=p["what"], result=result, ms=ms)

    # ----- команды оператора -----
    def command(self, text):
        w = text.split()
        if not w:
            return
        op = w[0].lower()
        if op in ("block", "unblock", "routes"):
            self.send(" ".join([op.upper()] + w[1:]))
        elif op == "range" and len(w) == 2 and w[1].isdigit():
            self.range = min(int(w[1]), 30000)
            log(f">>> радиус связи: {self.range} см" if self.range else ">>> радиус связи: выключен")
            self.send(f"RANGE {self.range}")
        elif op == "table":
            self.print_table()
        elif op == "hb" and len(w) == 3:
            # «станция на связи» для мёртвого выключателя: 10 раз в секунду, без журнала и без ответа
            level = int(w[2]) if w[2].isdigit() else 0          # газ на земле: 0 — нет, 1..4 — 10/15/20/25 %, 5 — тест отрыва
            self.send(f"HB {w[1]} {min(level, 5)}")
        elif op == "estop":
            self.start_estop()
        elif op == "takeoff" and len(w) >= 2:
            self.start_cmd(w[1], op, int(w[2]) if len(w) > 2 else 100, 0)
        elif op == "nudge" and len(w) >= 3 and w[2] in NUDGE_DIRS:
            ms = int(w[3]) if len(w) > 3 else 500
            force = int(w[4]) if len(w) > 4 else 80
            r, pt, yw = NUDGE_DIRS[w[2]]
            self.start_cmd(w[1], op, r * force, pt * force, ms, yw * force * 2, what=f"nudge {w[2]} {ms}мс")
        elif op == "move" and len(w) == 4:
            fwd, right = int(w[2]), int(w[3])
            self.start_cmd(w[1], op, right, fwd, what=f"move вперёд {fwd} вправо {right} см")
        elif op in ("fire", "laser_on") and len(w) >= 2 and w[1] == "all":
            log(f"ERR {op} — только для одного дрона, не all")
        elif op == "set_hover" and len(w) >= 3:
            v = int(w[2])
            if not 1100 <= v <= 1700:
                log("ERR set_hover: значение 1100..1700")
            else:
                self.start_cmd(w[1], op, v, 0, what=f"ЗАПИСАТЬ ap_hover_throttle = {v}")
        elif op == "trim" and len(w) >= 4:
            # поправка наклона для подскока (хранится на станции, уходит с каждой командой hop)
            pt, rl = max(-60, min(60, int(w[2]))), max(-60, min(60, int(w[3])))
            self.trims[w[1]] = [pt, rl]
            FLIGHTS.mkdir(exist_ok=True)
            TRIMS.write_text(json.dumps(self.trims))
            log(f">>> поправка наклона {w[1]}: pitch {pt:+d} (вперёд +), roll {rl:+d} (вправо +)")
        elif op == "hop" and len(w) >= 2:
            alt = int(w[2]) if len(w) > 2 else 60
            sec = float(w[3]) if len(w) > 3 else 4
            pt, rl = self.trims.get(w[1], [0, 0])
            self.start_cmd(w[1], op, alt, int(sec * 1000), rl + 500, pt,
                           what=f"ПОДСКОК {alt} см, висеть {sec:g} с, поправка pitch {pt:+d} roll {rl:+d}")
        elif op == "fire" and len(w) >= 4:
            power, ms = int(w[2]), int(w[3])
            self.start_cmd(w[1], op, power, ms, what=f"ОГОНЬ {power}% {ms} мс")
        elif op in OPS:
            targets = [n for n in self.drones] if len(w) > 1 and w[1] == "all" else w[1:2]
            if not targets:
                log("ERR нужен id дрона")
            x, y = (int(w[2]), int(w[3])) if op == "goto" and len(w) >= 4 else (0, 0)
            for node in targets:
                self.start_cmd(node, op, x, y)
        else:
            log(f"ERR неизвестная команда: {text}")

    def start_cmd(self, node, op, x, y, dur=0, yaw=0, what=None):
        ident = self.next_cmd
        self.next_cmd += 1
        line = f"CMD {node} {ident} {OPS[op]} {x} {y} {dur} {yaw}"
        now = time.time()
        what = what or (f"{op} {x} {y}" if op == "goto" else f"takeoff {x} см" if op == "takeoff" else op)
        self.pending[ident] = dict(node=node, line=line, tries=1, sent=now, first=now, what=what)
        log(f">>> {what} -> {node} (cmd {ident})")
        self.send(line)

    def start_estop(self):
        now = time.time()
        expect = sorted(self.drones)   # ждём всех известных, включая LOST: молчание — не подтверждение
        self.estop = dict(id=self.next_estop, tries=1, sent=now, first=now, acked={}, expect=expect)
        self.next_estop += 1
        log(f">>> ESTOP {self.estop['id']} -> all (ждём: {', '.join(expect) or 'никого'})")
        self.send(f"ESTOP {self.estop['id']} 0")

    # ----- таймеры -----
    def tick(self):
        now = time.time()
        for ident, p in list(self.pending.items()):
            if now - p["sent"] < CMD_RETRY_S:
                continue
            if p["tries"] >= CMD_TRIES:
                del self.pending[ident]
                log(f"NO ACK {p['node']} cmd {ident} {p['what']} after {p['tries']} tries")
                continue
            p["tries"] += 1
            p["sent"] = now
            self.send(p["line"])
        e = self.estop
        if e and "done" not in e:
            missing = [n for n in e["expect"] if n not in e["acked"]]
            if not missing:
                e["done"] = True
                log(f"ESTOP {e['id']} confirmed by all in {1000 * max(e['acked'].values(), default=0):.0f} ms")
            elif now - e["sent"] >= ESTOP_RETRY_S:
                if e["tries"] >= ESTOP_TRIES:
                    e["done"] = True
                    log(f"ESTOP {e['id']} NOT confirmed by {', '.join(missing)} — "
                        f"они уйдут в FAILSAFE сами, когда потеряют маршрут")
                else:
                    self.send(f"ESTOP {e['id']} {e['tries']}")
                    e["tries"] += 1
                    e["sent"] = now
        for d in self.drones.values():
            s = d.compute_status(now)
            if s != d.status:
                log(f"DRONE {d.node} {d.status} -> {s}")
                d.status = s

    def print_table(self):
        now = time.time()
        log("ID  STATUS    STATE     X     Y     BATT  SHOTS HOPS AGE   LOSS")
        for node, d in sorted(self.drones.items()):
            log(f"{node:3} {d.status:9} {d.state:8} {d.x:5} {d.y:5} {d.batt:6} {d.shots:5} {d.hops:4} "
                f"{now - d.last:4.1f}s {100 * d.loss(now):4.0f}%")


def main():
    port_name, seconds = sys.argv[1], float(sys.argv[2])
    plan = sorted((float(t), cmd) for t, cmd in (a.split(":", 1) for a in sys.argv[3:]))
    lines = queue.Queue()
    with serial.Serial(port_name, 115200, timeout=0.05) as p:
        p.dtr = False
        p.rts = False
        st = Station(p)

        def reader():
            buf = b""
            while True:
                try:
                    buf += p.read(p.in_waiting or 1)   # не ждём таймаут — иначе задержки завышены
                except (serial.SerialException, OSError, TypeError):
                    return                              # порт закрыт при выходе
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    text = raw.decode("ascii", "replace").strip()
                    if text and text.isprintable():
                        lines.put(("gw", text))

        threading.Thread(target=reader, daemon=True).start()
        if seconds == 0:
            def keyboard():
                for raw in sys.stdin:
                    lines.put(("op", raw.strip()))
            threading.Thread(target=keyboard, daemon=True).start()

        gw_ok = False
        last_gw_try = last_table = 0.0
        try:
            while seconds == 0 or time.time() - start < seconds:
                now = time.time()
                if not gw_ok and now - last_gw_try > 1:
                    last_gw_try = now
                    st.send("GW")
                elapsed = now - start
                while gw_ok and plan and plan[0][0] <= elapsed:
                    st.command(plan.pop(0)[1])
                try:
                    src, text = lines.get(timeout=0.02)
                    if src == "op":
                        st.command(text)
                    elif text.startswith("OK GW"):
                        if not gw_ok:
                            log(f"GATEWAY READY: {text}")
                        gw_ok = True
                    else:
                        st.on_line(text)
                except queue.Empty:
                    pass
                st.tick()
                if seconds and now - last_table >= 5:
                    last_table = now
                    st.print_table()
        except KeyboardInterrupt:
            pass
        st.print_table()


if __name__ == "__main__":
    main()
