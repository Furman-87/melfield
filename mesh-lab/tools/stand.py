"""Симуляция демонстрационного стенда: разведчик ищет растения, лазерные дроны их обрабатывают.

Всё в станции, без железа (кроме одного необязательного шага: настоящий выстрел лазером узла 02).

Сценарий:
  1. СКАН   — разведчик на 2 м проходит комнату «змейкой». Растение в пятне камеры с вероятностью DETECT_P
              за кадр (2 кадра/с) находит заглушка сервера Андрея и возвращает координату с ошибкой ~POS_NOISE.
              Повторные находки одного растения (ближе MERGE_CM) усредняются.
  2. РАЗДАЧА — по выбранному алгоритму (opts["assign"]):
              strips  — комната делится на вертикальные полосы, по одной на дрон;
              auction — каждая цель тому дрону, у кого после её дешёвой вставки в маршрут общее время
                        работы меньше всего (выравнивает нагрузку), потом перенос целей между дронами,
                        если это сокращает время самого загруженного.
              Порядок обхода — «ближайшая следующая», с opts["two_opt"] — доводка 2-opt (распутывает петли).
              opts["parallel"] — раздаём каждую цель сразу, как нашли: лазерные дроны работают во время скана.
  3. ОБРАБОТКА — взлёт, перелёт на 1 м, наведение, выстрел, следующая цель; домой, посадка, отчёт.

Разведение — на станции, у неё видны все:
  - перелёт режется на куски не длиннее LEG_CM; кусок начинается, только если весь он проходит не ближе SEP_CM
    от каждого висящего дрона и от кусков, по которым другие уже летят («бронь отрезка»); нельзя — висим, ждём;
  - все ждут дольше DEADLOCK_S и никто не летит — дрон с наименьшим приоритетом отходит в сторону на свободное
    место (EVADE); некуда — отдаёт свои цели соседям и уходит домой. Разведчик (приоритет 0) не уступает;
  - каждую итерацию считаем минимальное расстояние между дронами в воздухе — это и есть проверка.
Координаты — см, начало в левом нижнем углу. Расстояние — по горизонтали (худший случай: высота не спасает
от струи от винтов верхнего дрона).
"""
import math
import random

ROOM_W, ROOM_H = 700, 500
SEP_CM = 150                 # 10-дюймовые винты: ~60 см дрон + запас на снос без датчика положения
LEG_CM = 150                 # перелёт режется на куски — бронируем недалеко вперёд
SCOUT_ALT, LASER_ALT = 200, 100
SCOUT_SPEED, LASER_SPEED = 60, 80        # см/с
CAM_HALF_FOV = math.radians(31)
FRAME_S = 0.5
DETECT_P = 0.6
POS_NOISE = 8
MERGE_CM = 35
HIT_CM = 10
TAKEOFF_S, LAND_S, AIM_S, FIRE_S = 3.0, 3.0, 1.0, 0.5
DEADLOCK_S = 4.0
PLANT_MIN_GAP = 40
TRAIL_S = 0.25
MARGIN = 40                  # отход не ближе к стене

ASSIGN = {"strips": "полосы", "auction": "аукцион"}


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def seg_point(p, a, b):
    ax, ay, bx, by = *a, *b
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def seg_seg(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(seg_point(a, c, d), seg_point(b, c, d), seg_point(c, a, b), seg_point(d, a, b))


def chunk(a, b, max_len):
    L = dist(a, b)
    if L <= max_len:
        return b
    k = max_len / L
    return (a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k)


def tour_len(start, pts, end):
    total, cur = 0.0, start
    for p in pts:
        total += dist(cur, p)
        cur = p
    return total + dist(cur, end)


def two_opt(start, seq, end):
    """Доводка 2-opt: разворачиваем кусок маршрута, пока это укорачивает путь."""
    pts = list(seq)
    improved = True
    while improved:
        improved = False
        for i in range(len(pts) - 1):
            for j in range(i + 1, len(pts)):
                a = start if i == 0 else (pts[i - 1].x, pts[i - 1].y)
                b = (pts[i].x, pts[i].y)
                c = (pts[j].x, pts[j].y)
                e = end if j == len(pts) - 1 else (pts[j + 1].x, pts[j + 1].y)
                if dist(a, c) + dist(b, e) < dist(a, b) + dist(c, e) - 0.5:
                    pts[i:j + 1] = reversed(pts[i:j + 1])
                    improved = True
    return pts


class Plant:
    def __init__(self, pid, x, y):
        self.id, self.x, self.y = pid, x, y


class Target:
    def __init__(self, tid, x, y, plant):
        self.id, self.x, self.y, self.plant = tid, x, y, plant
        self.n = 1
        self.owner = None
        self.state = "found"               # found → assigned → hit / miss
        self.deferred = False


class Drone:
    def __init__(self, did, kind, pad, prio):
        self.id, self.kind, self.pad, self.prio = did, kind, pad, prio
        self.x, self.y = pad
        self.alt = 0.0
        self.state = "ground"
        self.timer = 0.0
        self.route = []                    # разведчик — точки змейки; лазерный — цели по порядку
        self.leg = None                    # забронированный кусок (откуда, куда)
        self.target = None                 # лазерный: текущая цель (летим к ней кусками)
        self.evade_to = None
        self.wait_s = 0.0
        self.wait_why = ""
        self.holding = False
        self.evade_count = 0
        self.shots = 0
        self.flown = 0.0
        self.trail = []
        self.trail_t = 0.0

    @property
    def pos(self):
        return (self.x, self.y)

    def airborne(self):
        return self.state not in ("ground", "done")

    def point(self):
        return (self.x, self.y)


class Stand:
    def __init__(self, n_lasers=3, n_plants=8, seed=None, real_node=None, opts=None):
        self.n_lasers, self.n_plants = n_lasers, n_plants
        self.opts = dict(assign="strips", two_opt=False, parallel=False)
        if opts:
            self.opts.update(opts)
        self.speed = 1.0
        self.real = dict(enabled=False, node=real_node or "02", drone="L1", power=10, ms=300)
        self.fire_hook = None
        self.seed = seed
        self.rng = random.Random(seed)
        self.bench = None
        self.new_plants()

    # ----- настройка -----
    def new_plants(self):
        self.plants = []
        tries = 0
        while len(self.plants) < self.n_plants and tries < 5000:
            tries += 1
            x, y = self.rng.uniform(120, ROOM_W - 60), self.rng.uniform(140, ROOM_H - 60)
            if all(dist((x, y), (p.x, p.y)) >= PLANT_MIN_GAP for p in self.plants):
                self.plants.append(Plant(len(self.plants) + 1, round(x), round(y)))
        self.reset()

    def reset(self):
        self.phase, self.paused = "idle", False
        self.t = 0.0
        self.targets = []
        self.events = []
        self.min_sep, self.min_sep_pair = None, ""
        self.holds = self.evades = self.handoffs = 0
        self.frame_t = 0.0
        self.footprint = None
        self.det_rng = random.Random((self.seed or 0) * 7919 + 1)   # находки повторяемы при одной раскладке
        self.scout = Drone("S", "scout", (60, ROOM_H - 60), 0)  # подальше от площадок лазерных (внизу)
        self.lasers = [Drone(f"L{i + 1}", "laser", (230 + 165 * i, 60), i + 1) for i in range(self.n_lasers)]
        self.event(f"Стенд: {len(self.plants)} растений, {self.n_lasers} лазерных дрона; раздача «{ASSIGN[self.opts['assign']]}»"
                   f"{', 2-opt' if self.opts['two_opt'] else ''}{', параллельно' if self.opts['parallel'] else ''}; "
                   f"разнос ≥ {SEP_CM} см")

    def all_drones(self):
        return [self.scout] + self.lasers

    def event(self, text):
        self.events.append(dict(t=round(self.t, 1), text=text))
        self.events = self.events[-300:]

    # ----- команды -----
    def command(self, words):
        op = words[0] if words else ""
        if op == "start" and self.phase in ("idle", "done"):
            if self.phase == "done":
                self.reset()
            self.start_scan()
        elif op == "pause":
            self.paused = not self.paused
            self.event("пауза" if self.paused else "продолжаем")
        elif op == "reset":
            self.reset()
        elif op == "plants":
            if len(words) > 1 and words[1].isdigit():
                self.n_plants = max(1, min(30, int(words[1])))
            self.rng = random.Random()
            self.seed = self.rng.randrange(1 << 30)
            self.rng = random.Random(self.seed)
            self.new_plants()
        elif op == "lasers" and len(words) > 1 and words[1] in ("1", "2", "3"):
            self.n_lasers = int(words[1])
            self.reset()
        elif op == "speed" and len(words) > 1:
            try:
                self.speed = max(0.25, min(8.0, float(words[1])))
            except ValueError:
                pass
        elif op == "assign" and len(words) > 1 and words[1] in ASSIGN and self.phase in ("idle", "done"):
            self.opts["assign"] = words[1]
            self.reset()
        elif op in ("two_opt", "parallel") and self.phase in ("idle", "done"):
            self.opts[op] = not self.opts[op]
            self.reset()
        elif op == "real" and len(words) > 1:
            self.real["enabled"] = words[1] == "on"
            if len(words) > 3:
                self.real["power"] = max(1, min(100, int(words[2])))
                self.real["ms"] = max(20, min(1000, int(words[3])))
            self.event(f"настоящий выстрел {'ВКЛ' if self.real['enabled'] else 'выкл'}: "
                       f"{self.real['drone']} → узел {self.real['node']}, {self.real['power']}% {self.real['ms']} мс")

    # ----- скан -----
    def start_scan(self):
        self.phase = "scan"
        s = self.scout
        half = SCOUT_ALT * math.tan(CAM_HALF_FOV) * 0.75
        pts, y, left = [], half, True
        while y < ROOM_H:
            row = [(half, y), (ROOM_W - half, y)]
            pts += row if left else row[::-1]
            left, y = not left, y + 2 * half
        s.route = pts + [s.pad]
        s.state, s.timer = "takeoff", TAKEOFF_S
        self.event(f"СКАН: разведчик взлетает на {SCOUT_ALT / 100:.0f} м, {len(pts) // 2} проходов")

    def detect(self):
        s = self.scout
        half = SCOUT_ALT * math.tan(CAM_HALF_FOV)
        self.footprint = (s.x - half, s.y - half, 2 * half)
        for p in self.plants:
            if abs(p.x - s.x) > half or abs(p.y - s.y) > half or self.det_rng.random() > DETECT_P:
                continue
            x, y = p.x + self.det_rng.gauss(0, POS_NOISE), p.y + self.det_rng.gauss(0, POS_NOISE)
            near = [t for t in self.targets if dist((t.x, t.y), (x, y)) < MERGE_CM]
            if near:
                t = near[0]
                t.x, t.y, t.n = (t.x * t.n + x) / (t.n + 1), (t.y * t.n + y) / (t.n + 1), t.n + 1
            else:
                t = Target(len(self.targets) + 1, x, y, p)
                self.targets.append(t)
                self.event(f"сервер: цель #{t.id} в ({x:.0f}, {y:.0f})")
                if self.opts["parallel"]:
                    self.insert_target(t)

    # ----- раздача -----
    def start_point(self, d):
        """Откуда считать маршрут дрона: из текущей точки, а если летит к цели — от неё."""
        if d.target:
            return (d.target.x, d.target.y)
        return d.point()

    def work_time(self, d, route=None):
        route = d.route if route is None else route
        pts = [(t.x, t.y) for t in route]
        fly = tour_len(self.start_point(d), pts, d.pad) / LASER_SPEED
        busy = len(route) * (AIM_S + FIRE_S)
        ground = 0 if d.airborne() else TAKEOFF_S
        return fly + busy + ground + LAND_S

    def best_insertion(self, d, t):
        best = None
        for i in range(len(d.route) + 1):
            r = d.route[:i] + [t] + d.route[i:]
            cost = self.work_time(d, r)
            if best is None or cost < best[0]:
                best = (cost, i)
        return best

    def strip_of(self, t):
        n = len(self.lasers)
        return self.lasers[min(n - 1, int(t.x / (ROOM_W / n)))]

    def insert_target(self, t):
        """Одна новая цель (параллельный режим): тому дрону, кому она обойдётся дешевле всего."""
        if self.opts["assign"] == "strips":
            d = self.strip_of(t)
            _, i = self.best_insertion(d, t)
        else:
            d, i = min(((d, *self.best_insertion(d, t)) for d in self.lasers), key=lambda x: x[1])[0::2]
        d.route.insert(i, t)
        if self.opts["two_opt"]:
            d.route = two_opt(self.start_point(d), d.route, d.pad)
        t.owner, t.state = d.id, "assigned"
        self.event(f"раздача: цель #{t.id} → {d.id} (в маршруте {len(d.route)})")

    def assign(self):
        self.phase = "assign"
        todo = [t for t in self.targets if t.owner is None]
        if self.opts["assign"] == "strips":
            for d in self.lasers:
                mine = [t for t in todo if self.strip_of(t) is d]
                cur, d.route = d.pad, []
                while mine:                                   # «ближайшая следующая»
                    nxt = min(mine, key=lambda t: dist(cur, (t.x, t.y)))
                    mine.remove(nxt)
                    d.route.append(nxt)
                    cur = (nxt.x, nxt.y)
        else:
            while todo:                                       # аукцион: минимизируем время самого загруженного
                best = None
                for t in todo:
                    for d in self.lasers:
                        cost, i = self.best_insertion(d, t)
                        key = (cost, cost - self.work_time(d))
                        if best is None or key < best[0]:
                            best = (key, t, d, i)
                _, t, d, i = best
                d.route.insert(i, t)
                todo.remove(t)
            self.relocate()
        if self.opts["two_opt"]:
            for d in self.lasers:
                d.route = two_opt(d.pad, d.route, d.pad)
        for d in self.lasers:
            for t in d.route:
                t.owner, t.state = d.id, "assigned"
            self.event(f"раздача: {d.id} — {len(d.route)} целей, ~{self.work_time(d):.0f} с "
                       f"({', '.join('#' + str(t.id) for t in d.route) or 'нет'})")
        self.phase = "engage"
        if not any(d.route for d in self.lasers):
            self.finish()

    def relocate(self):
        """Переносим цели от самого загруженного дрона к другим, пока это сокращает его время."""
        for _ in range(50):
            times = {d.id: self.work_time(d) for d in self.lasers}
            worst = max(self.lasers, key=lambda d: times[d.id])
            moved = False
            for t in list(worst.route):
                rest = [x for x in worst.route if x is not t]
                for d in self.lasers:
                    if d is worst:
                        continue
                    cost, i = self.best_insertion(d, t)
                    if max(cost, self.work_time(worst, rest)) < times[worst.id] - 0.5:
                        worst.route = rest
                        d.route.insert(i, t)
                        moved = True
                        break
                if moved:
                    break
            if not moved:
                return

    # ----- разведение -----
    def path_clear(self, d, dest):
        a = d.point()
        for o in self.all_drones():
            if o is d or not o.airborne():
                continue
            gap = seg_seg(a, dest, o.point(), o.leg[1]) if o.leg else seg_point(o.point(), a, dest)
            if gap < SEP_CM:
                return False, o.id
        return True, ""

    def start_leg(self, d, goal):
        dest = chunk(d.point(), goal, LEG_CM)
        ok, who = self.path_clear(d, dest)
        if ok:
            d.leg, d.state = (d.point(), dest), "move"
            d.wait_s, d.wait_why, d.holding = 0.0, "", False
            return True
        self.hold(d, who)
        return False

    def hold(self, d, who, state="wait"):
        if not d.holding:
            d.holding = True
            self.holds += 1
            self.event(f"{d.id} ждёт: {'площадка' if state == 'ground' else 'путь'} рядом с {who}")
        d.state = state
        d.wait_why = who

    def try_takeoff(self, d):
        """Взлёт — только если над площадкой и рядом никого (разведчик пролетает над площадками)."""
        ok, who = self.path_clear(d, d.pad)
        if ok:
            d.state, d.timer, d.holding, d.wait_why = "takeoff", TAKEOFF_S, False, ""
        else:
            self.hold(d, who, state="ground")

    def check_deadlock(self):
        """Кто-то ждёт дольше DEADLOCK_S — смотрим, кого именно. Блокирующий висит (не летит, не стреляет) —
        уступает тот из двоих, у кого ниже приоритет (разведчик не уступает никогда)."""
        by_id = {d.id: d for d in self.all_drones()}
        for a in sorted(self.all_drones(), key=lambda d: d.prio):
            if a.state != "wait" or a.wait_s <= DEADLOCK_S:
                continue
            b = by_id.get(a.wait_why)
            if not b or b.state != "wait":                   # блокирующий летит, наводится, садится — подождём
                continue
            loser, winner = (a, b) if a.prio > b.prio else (b, a)
            if loser.kind != "laser":
                continue
            self.resolve(loser, winner)
            return

    def goal_of(self, d):
        if d.kind == "scout":
            return d.route[0] if d.route else d.pad
        if d.target:
            return (d.target.x, d.target.y)
        return (d.route[0].x, d.route[0].y) if d.route else d.pad

    def resolve(self, loser, winner):
        # три отхода подряд без толку — отдаём цели (дальше — домой и сесть, на земле мы не мешаем)
        spot = None if loser.evade_count >= 3 else self.evade_spot(loser, (winner.point(), self.goal_of(winner)))
        if spot:
            loser.evade_count += 1
        if spot:
            self.evades += 1
            loser.evade_to = spot
            loser.leg, loser.state, loser.wait_s, loser.holding = (loser.point(), spot), "move", 0.0, False
            self.event(f"тупик: {loser.id} отходит в сторону в ({spot[0]:.0f}, {spot[1]:.0f})")
            return
        if loser.route or loser.target:
            give = ([loser.target] if loser.target else []) + loser.route
            others = [d for d in self.lasers if d is not loser]
            for t in give:
                t.deferred = True
                take = min(others, key=lambda o: dist(o.point(), (t.x, t.y))) if others else loser
                take.route.append(t)
                t.owner = take.id
            self.handoffs += 1
            self.event(f"тупик: {loser.id} отдаёт цели ({', '.join('#' + str(t.id) for t in give)}) и уходит домой")
            loser.route, loser.target = [], None
        elif not loser.target and not loser.route and loser.state == "wait":
            loser.state, loser.timer = "land", LAND_S        # домой не пройти — садимся где есть, на земле не мешаем
            self.event(f"тупик: {loser.id} садится на месте, чтобы освободить путь")
        loser.wait_s = 0.0
        loser.evade_count = 0

    def evade_spot(self, d, away=None):
        """Свободное место рядом: путь туда чистый, от всех в воздухе дальше SEP_CM и в стороне от пути того,
        кому уступаем (away — его отрезок «где он → куда ему надо»)."""
        best = None
        for r in (120, 180, 240):
            for k in range(16):
                ang = 2 * math.pi * k / 16
                p = (d.x + r * math.cos(ang), d.y + r * math.sin(ang))
                if not (MARGIN < p[0] < ROOM_W - MARGIN and MARGIN < p[1] < ROOM_H - MARGIN):
                    continue
                if not self.path_clear(d, p)[0]:
                    continue
                gap = min((dist(p, o.point()) for o in self.all_drones() if o is not d and o.airborne()), default=1e9)
                if away:
                    off = seg_point(p, *away)
                    if off < SEP_CM:
                        continue
                    gap = min(gap, off)
                if gap >= SEP_CM and (best is None or gap > best[0]):
                    best = (gap, p)
            if best:
                return best[1]
        return None

    # ----- шаг симуляции -----
    def tick(self, dt):
        if self.paused or self.phase in ("idle", "done"):
            return
        dt *= self.speed
        self.t += dt
        if self.phase == "scan":
            self.tick_scout(dt)
        if self.phase == "engage" or (self.phase == "scan" and self.opts["parallel"]):
            for d in self.lasers:
                if d.state == "ground" and (d.route or d.target):
                    self.try_takeoff(d)
                self.tick_laser(d, dt)
        for d in self.all_drones():
            if d.state == "wait":
                d.wait_s += dt
            d.trail_t += dt
            if d.airborne() and d.trail_t >= TRAIL_S:
                d.trail_t = 0.0
                if not d.trail or dist(d.trail[-1], d.point()) > 2:
                    d.trail.append((round(d.x), round(d.y)))
                    d.trail = d.trail[-800:]
        self.check_deadlock()
        self.measure()
        if self.phase == "engage" and self.lasers_idle():
            self.finish()

    def lasers_idle(self):
        return all(d.state == "ground" and not d.route and not d.target for d in self.lasers)

    def step(self, d, dest, speed, dt):
        dx, dy = dest[0] - d.x, dest[1] - d.y
        L = math.hypot(dx, dy)
        k = min(1.0, speed * dt / L) if L > 0 else 0
        d.x += dx * k
        d.y += dy * k
        d.flown += L * k

    def tick_scout(self, dt):
        s = self.scout
        if s.state == "takeoff":
            s.timer -= dt
            s.alt = SCOUT_ALT * (1 - max(0, s.timer) / TAKEOFF_S)
            if s.timer <= 0:
                s.state = "wait"
        elif s.state == "wait":
            if s.route:
                self.start_leg(s, s.route[0])
            else:
                s.state, s.timer = "land", LAND_S
        elif s.state == "move":
            self.step(s, s.leg[1], SCOUT_SPEED, dt)
            if dist(s.point(), s.leg[1]) < 1:
                s.leg = None
                if s.route and dist(s.point(), s.route[0]) < 1:
                    s.route.pop(0)
                    if not s.route:
                        self.footprint = None
                s.state = "wait"
            if len(s.route) > 1:                              # последний пункт — домой, там не снимаем
                self.frame_t += dt
                if self.frame_t >= FRAME_S:
                    self.frame_t = 0
                    self.detect()
        elif s.state == "land":
            s.timer -= dt
            s.alt = SCOUT_ALT * max(0, s.timer) / LAND_S
            if s.timer <= 0:
                s.state, s.alt = "ground", 0
                self.event(f"СКАН закончен: найдено {len(self.targets)} целей из {len(self.plants)} растений")
                if self.opts["parallel"]:
                    self.phase = "engage"
                    if self.lasers_idle():
                        self.finish()
                else:
                    self.assign()

    def tick_laser(self, d, dt):
        if d.state == "takeoff":
            d.timer -= dt
            d.alt = LASER_ALT * (1 - max(0, d.timer) / TAKEOFF_S)
            if d.timer <= 0:
                d.state = "wait"
        elif d.state == "wait":
            if not d.target and d.route:
                d.target = d.route.pop(0)                    # следующая по плану
            goal = (d.target.x, d.target.y) if d.target else d.pad
            if not d.target and dist(d.point(), d.pad) < 1:  # цели кончились, мы дома — садимся
                d.state, d.timer = "land", LAND_S        # (в параллельном режиме взлетим снова за новыми)
                return
            self.start_leg(d, goal)
        elif d.state == "move":
            dest = d.leg[1]
            self.step(d, dest, LASER_SPEED, dt)
            if dist(d.point(), dest) < 1:
                d.leg = None
                if d.evade_to:
                    d.evade_to = None
                    d.state = "wait"
                elif d.target and dist(d.point(), (d.target.x, d.target.y)) < 1:
                    d.state, d.timer, d.evade_count = "aim", AIM_S, 0
                elif not d.target and dist(d.point(), d.pad) < 1 and not d.route:
                    d.state, d.timer = "land", LAND_S
                else:
                    d.state = "wait"
        elif d.state == "aim":
            d.timer -= dt
            if d.timer <= 0:
                d.state, d.timer = "fire", FIRE_S
                self.fire(d)
        elif d.state == "fire":
            d.timer -= dt
            if d.timer <= 0:
                d.target, d.state = None, "wait"
        elif d.state == "land":
            d.timer -= dt
            d.alt = LASER_ALT * max(0, d.timer) / LAND_S
            if d.timer <= 0:
                d.alt, d.state = 0, "ground"
                self.event(f"{d.id} сел: выстрелов {d.shots}, налёт {d.flown / 100:.1f} м")

    def fire(self, d):
        t = d.target
        err = dist((t.x, t.y), (t.plant.x, t.plant.y))
        t.state = "hit" if err <= HIT_CM else "miss"
        d.shots += 1
        self.event(f"{d.id} ОГОНЬ по цели #{t.id}: {'попал' if t.state == 'hit' else 'МИМО'} (ошибка {err:.0f} см)")
        if self.real["enabled"] and d.id == self.real["drone"] and self.fire_hook:
            self.fire_hook(self.real["node"], self.real["power"], self.real["ms"])
            self.event(f"→ настоящий выстрел: узел {self.real['node']}, {self.real['power']}% {self.real['ms']} мс")

    def measure(self):
        air = [d for d in self.all_drones() if d.airborne()]
        for i in range(len(air)):
            for j in range(i + 1, len(air)):
                g = dist(air[i].point(), air[j].point())
                if self.min_sep is None or g < self.min_sep:
                    self.min_sep, self.min_sep_pair = g, f"{air[i].id}–{air[j].id}"

    def summary(self):
        return dict(t=round(self.t, 1), found=len(self.targets), plants=len(self.plants),
                    hit=sum(t.state == "hit" for t in self.targets), miss=sum(t.state == "miss" for t in self.targets),
                    flown=round(sum(d.flown for d in self.lasers) / 100, 1), holds=self.holds, evades=self.evades,
                    handoffs=self.handoffs, min_sep=round(self.min_sep) if self.min_sep is not None else None)

    def finish(self):
        self.phase = "done"
        s = self.summary()
        sep = f"{s['min_sep']} см ({self.min_sep_pair})" if s["min_sep"] is not None else "—"
        self.event(f"ГОТОВО за {s['t']:.0f} с: найдено {s['found']}/{s['plants']}, попаданий {s['hit']}, мимо {s['miss']}; "
                   f"налёт лазерных {s['flown']} м; мин. разнос {sep}; ожиданий {s['holds']}, отходов {s['evades']}, "
                   f"передач {s['handoffs']}")

    # ----- для страницы -----
    def plan(self, d):
        """Оставшийся путь: текущий кусок → цель → следующие цели → домой."""
        if not d.airborne() and not d.route and not d.target:
            return []
        pts = [d.point()]
        if d.kind == "scout":
            pts += list(d.route)
        else:
            if d.leg:
                pts.append(d.leg[1])
            if d.target:
                pts.append((d.target.x, d.target.y))
            pts += [(t.x, t.y) for t in d.route] + [d.pad]
        return [[round(x), round(y)] for x, y in pts]

    def snapshot(self):
        def drone(d):
            return dict(id=d.id, kind=d.kind, x=round(d.x), y=round(d.y), alt=round(d.alt), state=d.state,
                        pad=d.pad, leg=[list(map(round, d.leg[0])), list(map(round, d.leg[1]))] if d.leg else None,
                        target=d.target.id if d.target else None, left=len(d.route) + (1 if d.target else 0),
                        shots=d.shots, wait=round(d.wait_s, 1), why=d.wait_why, trail=d.trail, plan=self.plan(d),
                        flown=round(d.flown / 100, 1))
        return dict(
            room=[ROOM_W, ROOM_H], sep=SEP_CM, phase=self.phase, paused=self.paused, t=round(self.t, 1),
            speed=self.speed, n_lasers=self.n_lasers, real=self.real, opts=self.opts, summary=self.summary(),
            plants=[dict(id=p.id, x=p.x, y=p.y) for p in self.plants],
            targets=[dict(id=t.id, x=round(t.x), y=round(t.y), owner=t.owner, state=t.state, n=t.n,
                          deferred=t.deferred, plant=t.plant.id) for t in self.targets],
            drones=[drone(d) for d in self.all_drones()],
            footprint=[round(v) for v in self.footprint] if self.footprint else None,
            strips=[round(ROOM_W / self.n_lasers * i) for i in range(1, self.n_lasers)]
            if self.opts["assign"] == "strips" else [],
            min_sep=round(self.min_sep) if self.min_sep is not None else None, min_sep_pair=self.min_sep_pair,
            holds=self.holds, evades=self.evades, handoffs=self.handoffs, events=self.events[-80:], bench=self.bench)


VARIANTS = [
    ("полосы", dict(assign="strips", two_opt=False, parallel=False)),
    ("полосы + 2-opt", dict(assign="strips", two_opt=True, parallel=False)),
    ("аукцион + 2-opt", dict(assign="auction", two_opt=True, parallel=False)),
    ("полосы + 2-opt, параллельно", dict(assign="strips", two_opt=True, parallel=True)),
    ("аукцион + 2-opt, параллельно", dict(assign="auction", two_opt=True, parallel=True)),
]


def run_once(n_lasers, n_plants, seed, opts, limit_s=1800):
    st = Stand(n_lasers=n_lasers, n_plants=n_plants, seed=seed, opts=opts)
    st.command(["start"])
    while st.phase != "done" and st.t < limit_s:
        st.tick(0.1)
    s = st.summary()
    s["stuck"] = st.phase != "done"
    s["left"] = sum(len(d.route) + (1 if d.target else 0) for d in st.lasers)
    return s


def benchmark(n_lasers, n_plants, runs=40):
    """Все варианты на одних и тех же раскладках. Среднее время, налёт, ожидания; худший разнос."""
    rows = []
    for name, opts in VARIANTS:
        res = [run_once(n_lasers, n_plants, seed, opts) for seed in range(1, runs + 1)]
        avg = lambda k: round(sum(r[k] for r in res) / len(res), 1)
        seps = [r["min_sep"] for r in res if r["min_sep"] is not None]
        rows.append(dict(name=name, t=avg("t"), t_max=max(r["t"] for r in res), flown=avg("flown"),
                         holds=avg("holds"), evades=avg("evades"), handoffs=avg("handoffs"),
                         min_sep=min(seps) if seps else None, stuck=sum(r["stuck"] for r in res),
                         left=sum(r["left"] for r in res), hit=avg("hit"), found=avg("found")))
    return dict(n_lasers=n_lasers, n_plants=n_plants, runs=runs, rows=rows)


if __name__ == "__main__":                                   # python stand.py [лазеров] [растений] [прогонов]
    import sys
    a = [int(x) for x in sys.argv[1:]] + [3, 12, 40][len(sys.argv) - 1:]
    b = benchmark(*a[:3])
    print(f"{b['n_lasers']} лазерных, {b['n_plants']} растений, {b['runs']} раскладок")
    for r in b["rows"]:
        print(f"  {r['name']:32} время {r['t']:6.1f} с (макс {r['t_max']:6.1f})  налёт {r['flown']:5.1f} м  "
              f"ожиданий {r['holds']:4.1f}  отходов {r['evades']:4.1f}  передач {r['handoffs']:3.1f}  "
              f"мин.разнос {r['min_sep']}  зависло {r['stuck']}  не сделано {r['left']}")
