"""Симуляция демонстрационного стенда: разведчик ищет растения, лазерные дроны их обрабатывают.

Всё в станции, без железа (кроме одного необязательного шага: настоящий выстрел лазером узла 02).

Сценарий:
  1. СКАН   — разведчик взлетает на 2 м и проходит комнату «змейкой». Камера видит пятно под собой;
              растение в пятне с вероятностью DETECT_P за кадр (2 кадра/с) «находит» заглушка сервера
              Андрея и возвращает координату с ошибкой ~POS_NOISE (ошибка положения дрона + камеры).
              Повторные находки одного растения (ближе MERGE_CM) усредняются.
  2. РАЗДАЧА — станция делит комнату на полосы (по числу лазерных дронов), каждому дрону — цели в его
              полосе, порядок обхода — «ближайшая следующая».
  3. ОБРАБОТКА — дроны взлетают, летят к цели на 1 м, наводятся, стреляют, летят к следующей.
  4. ВОЗВРАТ — домой, посадка, отчёт.

Разведение (чтобы дроны не сталкивались) — на станции, у неё видны все:
  - дрон начинает перелёт, только если весь его отрезок пути проходит не ближе SEP_CM от каждого
    висящего дрона и от отрезков, по которым другие дроны уже летят («бронь отрезка»);
  - нельзя — ждёт на месте (висит), выбирает другую свою цель, если та доступна;
  - все ждут дольше DEADLOCK_S — дрон с меньшим приоритетом откладывает текущую цель и уходит домой,
    освобождая место; отложенные цели потом добирает первый освободившийся дрон;
  - каждую итерацию считаем минимальное расстояние между дронами в воздухе — это и есть проверка.
Координаты — сантиметры, начало в левом нижнем углу комнаты. Расстояние — по горизонтали
(все лазерные дроны летят на одной высоте — худший случай).
"""
import math
import random
import time

ROOM_W, ROOM_H = 700, 500
SEP_CM = 150                 # 10-дюймовые винты: ~60 см дрон + запас на снос без датчика положения
SCOUT_ALT, LASER_ALT = 200, 100
SCOUT_SPEED, LASER_SPEED = 60, 80        # см/с
CAM_HALF_FOV = math.radians(31)          # камера ~62° по диагонали
FRAME_S = 0.5                            # кадр на сервер раз в 0,5 с
DETECT_P = 0.6                           # вероятность найти растение в кадре
POS_NOISE = 8                            # см, ошибка координаты находки
MERGE_CM = 35
HIT_CM = 10                              # попали, если ошибка координаты меньше
TAKEOFF_S, LAND_S, AIM_S, FIRE_S = 3.0, 3.0, 1.0, 0.5
DEADLOCK_S = 5.0
PLANT_MIN_GAP = 40

PHASES = {"idle": "готов", "scan": "скан", "assign": "раздача", "engage": "обработка",
          "return": "возврат", "done": "готово", "paused": "пауза"}


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def seg_point(p, a, b):
    """Расстояние от точки p до отрезка ab."""
    ax, ay, bx, by = *a, *b
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def seg_seg(a, b, c, d):
    """Минимальное расстояние между отрезками ab и cd (пересекаются — 0)."""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(seg_point(a, c, d), seg_point(b, c, d), seg_point(c, a, b), seg_point(d, a, b))


class Plant:
    def __init__(self, pid, x, y):
        self.id, self.x, self.y = pid, x, y


class Target:
    """Находка сервера: где станция думает, что растение (с ошибкой)."""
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
        self.state = "ground"              # ground, takeoff, move, wait, aim, fire, land, done
        self.timer = 0.0
        self.route = []                    # точки (скан) или цели (лазер)
        self.leg = None                    # (откуда, куда) — забронированный отрезок
        self.target = None
        self.wait_s = 0.0
        self.wait_why = ""
        self.shots = 0
        self.flown = 0.0

    @property
    def pos(self):
        return (self.x, self.y)

    def airborne(self):
        return self.state not in ("ground", "done")


class Stand:
    def __init__(self, n_lasers=3, n_plants=8, seed=None, real_node=None):
        self.n_lasers, self.n_plants = n_lasers, n_plants
        self.speed = 1.0
        self.real = dict(enabled=False, node=real_node or "02", drone="L1", power=10, ms=300)
        self.fire_hook = None              # станция ставит: fire(node, power, ms)
        self.rng = random.Random(seed)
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
        self.min_sep = None                 # минимальное расстояние между дронами в воздухе
        self.min_sep_pair = ""
        self.holds = 0
        self.frame_t = 0.0
        self.footprint = None
        self.scout = Drone("S", "scout", (60, 60), 0)
        # площадки лазерных дронов — вдоль нижней стены, на расстоянии больше SEP_CM друг от друга
        self.lasers = [Drone(f"L{i + 1}", "laser", (230 + 165 * i, 60), i + 1) for i in range(self.n_lasers)]
        self.event(f"Стенд: {len(self.plants)} растений, {self.n_lasers} лазерных дрона, "
                   f"разнос не меньше {SEP_CM} см")

    def event(self, text):
        self.events.append(dict(t=round(self.t, 1), text=text))
        self.events = self.events[-200:]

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
            self.new_plants()
        elif op == "lasers" and len(words) > 1 and words[1] in ("1", "2", "3"):
            self.n_lasers = int(words[1])
            self.reset()
        elif op == "speed" and len(words) > 1:
            try:
                self.speed = max(0.25, min(8.0, float(words[1])))
            except ValueError:
                pass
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
        half = SCOUT_ALT * math.tan(CAM_HALF_FOV) * 0.75       # полоса с перекрытием
        lane = 2 * half
        pts, y, left = [], half, True
        while y < ROOM_H:
            row = [(half, y), (ROOM_W - half, y)]
            pts += row if left else row[::-1]
            left, y = not left, y + lane
        s.route = pts
        s.state, s.timer = "takeoff", TAKEOFF_S
        self.event(f"СКАН: разведчик взлетает на {SCOUT_ALT / 100:.0f} м, {len(pts) // 2} проходов")

    def detect(self):
        """Заглушка сервера Андрея: что нашлось на кадре под разведчиком."""
        s = self.scout
        half = SCOUT_ALT * math.tan(CAM_HALF_FOV)
        self.footprint = (s.x - half, s.y - half, 2 * half)
        for p in self.plants:
            if abs(p.x - s.x) > half or abs(p.y - s.y) > half or self.rng.random() > DETECT_P:
                continue
            x, y = p.x + self.rng.gauss(0, POS_NOISE), p.y + self.rng.gauss(0, POS_NOISE)
            near = [t for t in self.targets if dist((t.x, t.y), (x, y)) < MERGE_CM]
            if near:
                t = near[0]
                t.x, t.y, t.n = (t.x * t.n + x) / (t.n + 1), (t.y * t.n + y) / (t.n + 1), t.n + 1
            else:
                self.targets.append(Target(len(self.targets) + 1, x, y, p))
                self.event(f"сервер: цель #{len(self.targets)} в ({x:.0f}, {y:.0f})")

    # ----- раздача -----
    def assign(self):
        self.phase = "assign"
        n = len(self.lasers)
        for t in self.targets:
            strip = min(n - 1, int(t.x / (ROOM_W / n)))       # вертикальные полосы — по одной на дрон
            t.owner, t.state = self.lasers[strip].id, "assigned"
        for d in self.lasers:
            mine = [t for t in self.targets if t.owner == d.id]
            d.route = []
            cur = d.pad
            while mine:                                       # «ближайшая следующая»
                nxt = min(mine, key=lambda t: dist(cur, (t.x, t.y)))
                mine.remove(nxt)
                d.route.append(nxt)
                cur = (nxt.x, nxt.y)
            self.event(f"раздача: {d.id} — {len(d.route)} целей "
                       f"({', '.join('#' + str(t.id) for t in d.route) or 'нет'})")
        self.phase = "engage"
        for d in self.lasers:
            if d.route:
                d.state, d.timer = "takeoff", TAKEOFF_S
        if not any(d.route for d in self.lasers):
            self.finish()

    # ----- разведение -----
    def path_clear(self, d, dest):
        """Можно ли d лететь из текущей точки в dest, не сближаясь с другими ближе SEP_CM."""
        a = d.pos
        for o in self.lasers + [self.scout]:
            if o is d or not o.airborne():
                continue
            if o.leg:                                       # летит — сравниваем отрезки
                gap = seg_seg(a, dest, o.pos, o.leg[1])
            else:                                           # висит (или взлетает/садится) — точку
                gap = seg_point(o.pos, a, dest)
            if gap < SEP_CM:
                return False, o.id
        return True, ""

    def next_target(self, d):
        """Первая доступная цель из своего списка (сначала ближайшая)."""
        for t in sorted(d.route, key=lambda t: dist(d.pos, (t.x, t.y))):
            ok, who = self.path_clear(d, (t.x, t.y))
            if ok:
                return t, ""
            last = who
        return None, last if d.route else ""

    # ----- шаг симуляции -----
    def tick(self, dt):
        if self.paused or self.phase in ("idle", "done"):
            return
        dt *= self.speed
        self.t += dt
        if self.phase == "scan":
            self.tick_scout(dt)
        elif self.phase == "engage":
            for d in self.lasers:
                if d.state == "ground" and d.route:          # получил отложенные цели уже после посадки
                    d.state, d.timer = "takeoff", TAKEOFF_S
                self.tick_laser(d, dt)
            self.check_deadlock(dt)
            if all(d.state in ("ground", "done") for d in self.lasers) and not any(d.route for d in self.lasers):
                self.finish()
        self.measure()

    def tick_scout(self, dt):
        s = self.scout
        if s.state == "takeoff":
            s.timer -= dt
            s.alt = SCOUT_ALT * (1 - max(0, s.timer) / TAKEOFF_S)
            if s.timer <= 0:
                s.state = "move"
        elif s.state == "move":
            if not s.route:
                s.state, s.timer = "home", 0
                s.route = [s.pad]
                return
            self.step(s, s.route[0], SCOUT_SPEED, dt)
            if dist(s.pos, s.route[0]) < 1:
                s.route.pop(0)
            self.frame_t += dt
            if self.frame_t >= FRAME_S:
                self.frame_t = 0
                self.detect()
        elif s.state == "home":
            self.step(s, s.pad, SCOUT_SPEED, dt)
            self.footprint = None
            if dist(s.pos, s.pad) < 1:
                s.state, s.timer = "land", LAND_S
        elif s.state == "land":
            s.timer -= dt
            s.alt = SCOUT_ALT * max(0, s.timer) / LAND_S
            if s.timer <= 0:
                s.state, s.alt = "ground", 0
                self.event(f"СКАН закончен: найдено {len(self.targets)} целей из {len(self.plants)} растений")
                self.assign()

    def step(self, d, dest, speed, dt):
        dx, dy = dest[0] - d.x, dest[1] - d.y
        L = math.hypot(dx, dy)
        k = min(1.0, speed * dt / L) if L > 0 else 0
        d.x += dx * k
        d.y += dy * k
        d.flown += L * k

    def tick_laser(self, d, dt):
        if d.state == "takeoff":
            d.timer -= dt
            d.alt = LASER_ALT * (1 - max(0, d.timer) / TAKEOFF_S)
            if d.timer <= 0:
                d.state = "wait"
        elif d.state == "wait":                             # висит, выбирает следующий перелёт
            if not d.route:
                dest = d.pad
                ok, who = self.path_clear(d, dest)
                if ok:
                    d.leg, d.target, d.state, d.wait_s = (d.pos, dest), None, "move", 0
                else:
                    self.hold(d, who, dt)
                return
            t, who = self.next_target(d)
            if t:
                d.leg, d.target, d.state, d.wait_s = (d.pos, (t.x, t.y)), t, "move", 0
            else:
                self.hold(d, who, dt)
        elif d.state == "move":
            dest = d.leg[1]
            self.step(d, dest, LASER_SPEED, dt)
            if dist(d.pos, dest) < 1:
                d.leg = None
                if d.target:
                    d.state, d.timer = "aim", AIM_S
                else:
                    d.state, d.timer = "land", LAND_S
        elif d.state == "aim":
            d.timer -= dt
            if d.timer <= 0:
                d.state, d.timer = "fire", FIRE_S
                self.fire(d)
        elif d.state == "fire":
            d.timer -= dt
            if d.timer <= 0:
                d.route.remove(d.target)
                d.target, d.state = None, "wait"
        elif d.state == "land":
            d.timer -= dt
            d.alt = LASER_ALT * max(0, d.timer) / LAND_S
            if d.timer <= 0:
                d.alt = 0
                d.state = "ground" if not d.route else "takeoff"
                if d.route:
                    d.timer = TAKEOFF_S
                else:
                    self.event(f"{d.id} сел: выстрелов {d.shots}, налёт {d.flown / 100:.1f} м")

    def hold(self, d, who, dt):
        if d.wait_s == 0:
            self.holds += 1
            self.event(f"{d.id} ждёт: путь проходит рядом с {who}")
        d.wait_s += dt
        d.wait_why = who

    def check_deadlock(self, dt):
        waiting = [d for d in self.lasers if d.state == "wait" and d.wait_s > DEADLOCK_S]
        if not waiting:
            return
        if any(d.state == "move" for d in self.lasers):
            return                                          # кто-то летит — подождём
        loser = max(waiting, key=lambda d: d.prio)            # меньший приоритет уступает
        if loser.route:
            free = [d for d in self.lasers if d is not loser]
            for t in loser.route:                             # отложенные цели — тому, кто ближе
                t.deferred = True
                take = min(free, key=lambda o: dist(o.pos, (t.x, t.y))) if free else loser
                take.route.append(t)
                t.owner = take.id
            self.event(f"тупик: {loser.id} отдаёт цели ({', '.join('#' + str(t.id) for t in loser.route)}) "
                       f"и уходит домой")
            loser.route = []
        loser.wait_s = 0

    def fire(self, d):
        t = d.target
        err = dist((t.x, t.y), (t.plant.x, t.plant.y))
        t.state = "hit" if err <= HIT_CM else "miss"
        d.shots += 1
        self.event(f"{d.id} ОГОНЬ по цели #{t.id}: {'попал' if t.state == 'hit' else 'МИМО'} "
                   f"(ошибка {err:.0f} см)")
        if self.real["enabled"] and d.id == self.real["drone"] and self.fire_hook:
            self.fire_hook(self.real["node"], self.real["power"], self.real["ms"])
            self.event(f"→ настоящий выстрел: узел {self.real['node']}, {self.real['power']}% {self.real['ms']} мс")

    def measure(self):
        air = [d for d in self.lasers + [self.scout] if d.airborne()]
        for i in range(len(air)):
            for j in range(i + 1, len(air)):
                g = dist(air[i].pos, air[j].pos)
                if self.min_sep is None or g < self.min_sep:
                    self.min_sep, self.min_sep_pair = g, f"{air[i].id}–{air[j].id}"

    def finish(self):
        self.phase = "done"
        hit = sum(t.state == "hit" for t in self.targets)
        miss = sum(t.state == "miss" for t in self.targets)
        sep = f"{self.min_sep:.0f} см ({self.min_sep_pair})" if self.min_sep is not None else "—"
        self.event(f"ГОТОВО за {self.t:.0f} с: найдено {len(self.targets)}/{len(self.plants)}, попаданий {hit}, "
                   f"мимо {miss}; минимальный разнос {sep}, ожиданий {self.holds}")

    # ----- для страницы -----
    def snapshot(self):
        def drone(d):
            return dict(id=d.id, kind=d.kind, x=round(d.x), y=round(d.y), alt=round(d.alt), state=d.state,
                        pad=d.pad, leg=[list(map(round, d.leg[0])), list(map(round, d.leg[1]))] if d.leg else None,
                        target=d.target.id if d.target else None, left=len(d.route), shots=d.shots,
                        wait=round(d.wait_s, 1), why=d.wait_why)
        return dict(
            room=[ROOM_W, ROOM_H], sep=SEP_CM, phase=self.phase, paused=self.paused, t=round(self.t, 1),
            speed=self.speed, n_lasers=self.n_lasers, real=self.real,
            plants=[dict(id=p.id, x=p.x, y=p.y) for p in self.plants],
            targets=[dict(id=t.id, x=round(t.x), y=round(t.y), owner=t.owner, state=t.state, n=t.n,
                          deferred=t.deferred, plant=t.plant.id) for t in self.targets],
            drones=[drone(d) for d in [self.scout] + self.lasers],
            footprint=[round(v) for v in self.footprint] if self.footprint else None,
            strips=[round(ROOM_W / self.n_lasers * i) for i in range(1, self.n_lasers)],
            min_sep=round(self.min_sep) if self.min_sep is not None else None, min_sep_pair=self.min_sep_pair,
            holds=self.holds, events=self.events[-60:])


if __name__ == "__main__":                                   # прогон без страницы: python stand.py [сид]
    import sys
    st = Stand(seed=int(sys.argv[1]) if len(sys.argv) > 1 else 1)
    st.command(["start"])
    while st.phase != "done" and st.t < 3600:
        st.tick(0.1)
    for e in st.events:
        print(f"{e['t']:7.1f}  {e['text']}")
