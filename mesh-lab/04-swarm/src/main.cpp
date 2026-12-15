// Шаг 4: прототип модуля управления роем поверх меша из шага 3.
//
// Роли (одна прошивка):
//  - ШЛЮЗ — узел, подключённый к станции (Python на Маке). Становится шлюзом по команде GW.
//    Пересылает станции телеметрию и подтверждения, рассылает в меш команды и ESTOP.
//  - ДРОН — все остальные. Изображают дрон: позиция, батарея, состояние, «выстрел».
//
// Сообщения дрона и шлюза:
//  TELEM  дрон -> шлюз, 2 раза в секунду (seq, состояние, x, y, батарея, выстрелы);
//  CMD    шлюз -> дрон (GOTO x y | FIRE | RESUME), с id; дрон отвечает ACK с тем же id.
//         Повтор CMD с тем же id не выполняется второй раз — дрон только повторяет ответ.
//  ESTOP  шлюз -> все, рассылка «затоплением»: каждый узел пересылает копию один раз.
//
// Безопасность на самом дроне: нет маршрута до шлюза дольше kLinkLostMs — FAILSAFE
// (в реальном дроне: лазер заблокирован, посадка). Выход только по команде RESUME.
//
// Команды шлюзу по USB: GW | CMD <dst> <id> <op> <x> <y> | ESTOP <id> <attempt>
//                       | BLOCK <id> | UNBLOCK <id> | ROUTES   (id узлов — hex)
#include <Arduino.h>
#if defined(ESP8266)
// Лазерный дрон: NodeMCU (ESP8266). Другой API ESP-NOW, нет FreeRTOS — остальное общее.
#include <ESP8266WiFi.h>
#include <espnow.h>
#else
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#endif

#ifndef SCOUT
#define SCOUT 0                                     // 1 — настоящий дрон-разведчик: телеметрия из Betaflight по MSP
#endif
#if SCOUT
#if !defined(ESP8266)
#include <esp_task_wdt.h>
#endif
#include "scout_fc.h"
#include "autopilot.h"
#endif
#ifndef LASER
#define LASER 0                                     // 1 — лазерный дрон: ОГОНЬ по мешу (laser_link.h)
#endif
#if LASER
#include "laser_link.h"
#endif

#ifndef LED_PIN
#define LED_PIN 2
#endif
#ifndef LED_ACTIVE_LOW
#define LED_ACTIVE_LOW 0
#endif

namespace {
constexpr uint8_t kChannel = 1;
constexpr uint32_t kHelloPeriodMs = 200;
constexpr uint32_t kNeighborTimeoutMs = 700;
constexpr uint32_t kTelemPeriodMs = 500;
constexpr uint32_t kFlightTelemMs = 100;            // разведчик заармлен: 10 Гц, чтобы по записи разбирать полёт
constexpr uint32_t kLinkLostMs = 500;             // плюс 0,7 с, пока умрёт маршрут
constexpr uint8_t kMaxHops = 6;
constexpr int kMaxNodes = 8;
constexpr uint8_t kMagic = 0x53;                    // 'S' — отличаем от шагов 1–3
constexpr uint8_t kAll = 0xFF;
constexpr uint8_t kMaxPath = 6;
constexpr uint8_t kMaxNbr = 4;
constexpr uint32_t kNbrReportMs = 1000;
constexpr int16_t kGwX = -60, kGwY = 220;         // где стоит шлюз на поле (см) — так же рисует страница
constexpr float kSpeedCmS = 100.0f;
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum : uint8_t { kHello = 1, kData = 2 };
enum : uint8_t { kTelem = 1, kCmd = 2, kAck = 3, kEstop = 4, kFcTel = 5, kHb = 6, kFcCore = 7 };   // kHb — «станция на связи»
enum : uint8_t { kGoto = 1, kFire = 2, kResume = 3, kTakeoff = 4, kHoverCmd = 5, kLandCmd = 6, kNudge = 7,
                 kArm = 8, kDisarm = 9, kLaserOn = 10, kLaserOff = 11, kSetHover = 12, kHop = 13, kEmergLand = 14,
                 kMove = 15 };                     // MOVE: x — вправо, y — вперёд, см (лазерный, по оптическому потоку)
enum : uint8_t { kOk = 0, kRejected = 1 };
enum State : uint8_t { kNoGw = 0, kIdle, kMoving, kHold, kEstopped, kFailsafe };
const char* const kStateName[] = {"NOGW", "IDLE", "MOVING", "HOLD", "ESTOP", "FAILSAFE"};

struct __attribute__((packed)) AdvRoute { uint8_t dest, hops, next; };
struct __attribute__((packed)) Hello {
    uint8_t magic, type, src, gw, n_heard, n_routes;  // gw — какой шлюз знает отправитель (0 — никакой)
    int16_t x, y;                                   // где отправитель на поле — для виртуальной дальности радио
    uint16_t range_cm;                              // виртуальная дальность (0 — выключена), задаёт шлюз
    uint8_t range_ver;                              // версия настройки: берём более новую
    uint8_t heard[kMaxNodes];
    AdvRoute routes[kMaxNodes];
};
struct __attribute__((packed)) Data {
    uint8_t magic, type, src, dst, next, ttl, hops, kind;
    uint16_t id;                                    // seq телеметрии / id команды / id ESTOP
    uint8_t op;                                     // команда / результат / состояние / попытка ESTOP
    int16_t x, y;                                   // см
    uint16_t batt_mv, extra;                        // extra: выстрелы (TELEM) или попытка (ACK)
    uint8_t path_len, path[kMaxPath];               // кто передавал этот пакет, по порядку (начиная с src)
    uint8_t cpath_len, cpath[kMaxPath];             // ACK: каким путём пришла команда / ESTOP
    uint8_t nbr_n, nbr[kMaxNbr];                    // TELEM: кого дрон слышит в обе стороны
    int16_t alt_cm, vario_cms;                      // FC-телеметрия: высота и вертикальная скорость по барометру
    uint8_t ap_phase;                               // FC-телеметрия: фаза автопилота
    uint16_t motor_avg, hover_motor;                // FC-телеметрия: моторы сейчас и средние за ровное висение
    // «Лёгкий чёрный ящик» (2026-11-30): чтобы разбирать тесты по записи станции, без USB и blackbox.
    int16_t baro_cm, baro_temp;                     // сырой барометр (см) и его температура (0,01 °C), debug_mode = BARO
    int16_t acc_z;                                  // вертикальное ускорение платы, 2048 = 1 g
    uint8_t gas_level;                              // газ на земле: 0 — нет, 1..4 — 10/15/20/25 %
};

constexpr size_t kMaxFrame = sizeof(Hello) > sizeof(Data) ? sizeof(Hello) : sizeof(Data);
struct Frame { uint8_t from; uint8_t len; uint8_t bytes[kMaxFrame]; };
#if defined(ESP8266)
// ESP8266: колбэк ESP-NOW вызывается системой между итерациями loop(), а не из прерывания
// посреди нашего кода — простого кольца хватает.
constexpr uint8_t kRing = 16;
Frame ring[kRing];
uint8_t ring_head = 0, ring_tail = 0;
void pushFrame(const Frame& f) {
    const uint8_t n = (ring_head + 1) % kRing;
    if (n == ring_tail) return;                     // переполнено — кадр теряем, как и xQueueSend с таймаутом 0
    ring[ring_head] = f; ring_head = n;
}
bool popFrame(Frame& f) {
    if (ring_tail == ring_head) return false;
    f = ring[ring_tail]; ring_tail = (ring_tail + 1) % kRing;
    return true;
}
uint32_t hwRandom() { return os_random(); }
#else
QueueHandle_t frames;
void pushFrame(const Frame& f) { xQueueSend(frames, &f, 0); }
bool popFrame(Frame& f) { return xQueueReceive(frames, &f, 0) == pdTRUE; }
uint32_t hwRandom() { return esp_random(); }
#endif

struct Neighbor {
    bool used = false;
    uint8_t id = 0;
    uint32_t last_ms = 0;
    bool hears_me = false;
    bool has_pos = false;
    int16_t x = 0, y = 0;
    uint8_t n_routes = 0;
    AdvRoute routes[kMaxNodes];
};
struct Route { bool valid = false; uint8_t dest = 0, next = 0, hops = 0; };

Neighbor neighbors[kMaxNodes];
Route table[kMaxNodes];
bool blocked[256] = {};
uint8_t me = 0;
bool is_gw = false;
uint16_t range_cm = 0;                              // 0 — дальность не ограничена
uint8_t range_ver = 0;
uint8_t gw = 0;                                     // известный шлюз
uint32_t last_gw_route_ms = 0;

// Модель дрона
State state = kNoGw;
float pos_x = 0, pos_y = 0, target_x = 0, target_y = 0;
float batt_mv = 16800;
uint16_t shots = 0, telem_seq = 0;
uint16_t last_cmd_id = 0;                           // защита от повторного выполнения
uint8_t last_cmd_result = kOk;
bool have_cmd = false;
uint16_t last_estop_id = 0;
uint8_t last_estop_attempt = 0;
bool have_estop = false;

void led(bool on) { digitalWrite(LED_PIN, on != (LED_ACTIVE_LOW != 0) ? HIGH : LOW); }

float myX() { return is_gw ? kGwX : pos_x; }
float myY() { return is_gw ? kGwY : pos_y; }

// Виртуальное радио: соседа дальше range_cm «не слышно», как будто он за пределами дальности.
bool outOfRange(int16_t x, int16_t y) {
    if (!range_cm) return false;
    const float dx = x - myX(), dy = y - myY();
    return dx * dx + dy * dy > static_cast<float>(range_cm) * range_cm;
}

void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 2 || len > static_cast<int>(kMaxFrame) || data[0] != kMagic) return;
    Frame f;
    f.from = mac[5];
    f.len = static_cast<uint8_t>(len);
    memcpy(f.bytes, data, len);
    pushFrame(f);
}
#if defined(ESP8266)
void onReceive8266(uint8_t* mac, uint8_t* data, uint8_t len) { onReceive(mac, data, len); }
#endif

void sendRaw(const void* data, size_t len) {
#if defined(ESP8266)
    esp_now_send(const_cast<uint8_t*>(kBroadcast), static_cast<uint8_t*>(const_cast<void*>(data)), len);
#else
    esp_now_send(kBroadcast, static_cast<const uint8_t*>(data), len);
#endif
}

Neighbor* findNeighbor(uint8_t id, bool create) {
    for (auto& n : neighbors) if (n.used && n.id == id) return &n;
    if (!create) return nullptr;
    for (auto& n : neighbors) if (!n.used) { n = Neighbor{}; n.used = true; n.id = id; return &n; }
    return nullptr;
}
Route* findRoute(Route* t, uint8_t dest) {
    for (int i = 0; i < kMaxNodes; ++i) if (t[i].valid && t[i].dest == dest) return &t[i];
    return nullptr;
}
Route* freeRoute(Route* t) {
    for (int i = 0; i < kMaxNodes; ++i) if (!t[i].valid) return &t[i];
    return nullptr;
}

bool alive(const Neighbor& n, uint32_t now) {
    return n.used && !blocked[n.id] && now - n.last_ms < kNeighborTimeoutMs;
}
bool symmetric(const Neighbor& n, uint32_t now) { return alive(n, now) && n.hears_me; }

void describe(const Route* r) {
    if (!r) Serial.print("NONE");
    else if (r->next == r->dest) Serial.print("direct");
    else Serial.printf("via %02X", r->next);
}

void recompute(uint32_t now) {
    Route fresh[kMaxNodes];
    auto offer = [&](uint8_t dest, uint8_t next, uint8_t hops) {
        if (dest == me || hops > kMaxHops) return;
        Route* r = findRoute(fresh, dest);
        const Route* old = findRoute(table, dest);
        const bool keep_old_tie = r && hops == r->hops && old && old->next == next;
        if (!r) r = freeRoute(fresh);
        else if (hops > r->hops || (hops == r->hops && !keep_old_tie)) return;
        if (!r) return;
        r->valid = true; r->dest = dest; r->next = next; r->hops = hops;
    };
    for (const auto& n : neighbors)
        if (symmetric(n, now)) offer(n.id, n.id, 1);
    for (const auto& n : neighbors) {
        if (!symmetric(n, now)) continue;
        for (uint8_t i = 0; i < n.n_routes; ++i) {
            const AdvRoute& a = n.routes[i];
            if (a.next == me) continue;
            offer(a.dest, n.id, a.hops + 1);
        }
    }
    for (const auto& o : table) {
        if (!o.valid) continue;
        const Route* f = findRoute(fresh, o.dest);
        if (!f || f->next != o.next || f->hops != o.hops) {
            Serial.printf("ROUTE %02X: ", o.dest); describe(&o);
            Serial.print(" -> "); describe(f);
            Serial.println();
        }
    }
    for (const auto& f : fresh) {
        if (f.valid && !findRoute(table, f.dest)) {
            Serial.printf("ROUTE %02X: NONE -> ", f.dest); describe(&f);
            Serial.println();
        }
    }
    memcpy(table, fresh, sizeof(table));
}

void sendHello(uint32_t now) {
    Hello h{};
    h.magic = kMagic; h.type = kHello; h.src = me;
    h.gw = is_gw ? me : (gw && findRoute(table, gw) ? gw : 0);
    h.x = static_cast<int16_t>(myX()); h.y = static_cast<int16_t>(myY());
    h.range_cm = range_cm; h.range_ver = range_ver;
    for (const auto& n : neighbors)
        if (alive(n, now) && h.n_heard < kMaxNodes) h.heard[h.n_heard++] = n.id;
    for (const auto& r : table)
        if (r.valid && h.n_routes < kMaxNodes) h.routes[h.n_routes++] = AdvRoute{r.dest, r.hops, r.next};
    sendRaw(&h, sizeof(h));
}

void stamp(Data& d) { if (d.path_len < kMaxPath) d.path[d.path_len++] = me; }

bool forward(Data& d) {
    const Route* r = findRoute(table, d.dst);
    if (!r) return false;
    d.next = r->next;
    ++d.hops;
    stamp(d);
    sendRaw(&d, sizeof(d));
    return true;
}

Data makeData(uint8_t kind, uint8_t dst) {
    Data d{};
    d.magic = kMagic; d.type = kData; d.src = me; d.dst = dst; d.ttl = kMaxHops; d.kind = kind;
    return d;
}

void setState(State s) {
    if (s == state) return;
    Serial.printf("STATE %s -> %s\n", kStateName[state], kStateName[s]);
    state = s;
}

// Настройка дальности — служебный канал лаборатории: берём её только из HELLO самого шлюза
// (на столе его слышат все), даже если шлюз «далеко» — иначе отрезанный узел не узнал бы новый радиус.
// Соседям не верим: после перезапуска шлюза у них остаётся старое значение, и узлы перекидывались бы им.
void applyRange(const Hello& h) {
    if (is_gw || !gw || h.src != gw || h.range_ver == range_ver) return;
    range_cm = h.range_cm; range_ver = h.range_ver;
    Serial.printf("RANGE %u cm\n", range_cm);
}

void handleHello(uint8_t from, const Hello& h, uint32_t now) {
    if (h.src != from) return;
    Neighbor* n = findNeighbor(from, true);
    if (!n) return;
    n->last_ms = now;
    n->has_pos = true; n->x = h.x; n->y = h.y;
    n->hears_me = false;
    for (uint8_t i = 0; i < h.n_heard && i < kMaxNodes; ++i) if (h.heard[i] == me) n->hears_me = true;
    n->n_routes = h.n_routes > kMaxNodes ? kMaxNodes : h.n_routes;
    memcpy(n->routes, h.routes, n->n_routes * sizeof(AdvRoute));
    if (!is_gw && h.gw && h.gw != me && h.gw != gw) {
        gw = h.gw;
        last_gw_route_ms = now;                     // даём маршруту до шлюза время появиться
        Serial.printf("GATEWAY %02X\n", gw);
    }
    recompute(now);
}

// ----- Дрон -----

void sendAck(uint16_t id, uint8_t result, uint16_t attempt, const Data& cause) {
    Data a = makeData(kAck, gw);
    a.cpath_len = cause.path_len;                   // путь команды туда — чтобы станция показала оба направления
    memcpy(a.cpath, cause.path, sizeof(a.cpath));
    a.id = id; a.op = result; a.extra = attempt; a.x = static_cast<int16_t>(pos_x); a.y = static_cast<int16_t>(pos_y);
    forward(a);
}

#if LASER
// Лазер можно разрешать и держать разрешённым, только пока страница шлёт сигнал и шлюз на связи.
bool laserLinkOk(uint32_t now) { return ap::hbFresh(now) && state != kFailsafe && state != kNoGw; }
// Блокировки выстрела (интерлок): nullptr — можно, иначе причина. Подробности — laser_link.h.
constexpr int16_t kLaserMaxTilt = 120;              // 12° в единицах MSP_ATTITUDE (0,1°)
const char* laserInterlock(uint32_t now) {
    if (!fc::alive(now)) return "no FC link";
    if (!fc::tm.armed) return nullptr;              // на столе, моторы стоят
    if (ap::phase != ap::kHover) return "armed and not hovering";
    if (abs(fc::tm.roll) > kLaserMaxTilt || abs(fc::tm.pitch) > kLaserMaxTilt) return "tilt > 12 deg";
    return nullptr;
}
#endif

uint8_t execute(const Data& d) {
    switch (d.op) {
    case kGoto:
        if (SCOUT) return kRejected;                // у разведчика нет позиции (нет GPS) — «лети в точку» невозможно
        if (state == kEstopped || state == kFailsafe || state == kNoGw) return kRejected;
        target_x = d.x; target_y = d.y;
        setState(kMoving);
        return kOk;
    case kFire:
#if LASER
        // x — мощность %, y — длительность мс. После ESTOP — только после RESUME.
        if (state == kEstopped) return kRejected;
        return lz::fire(static_cast<unsigned>(d.x), static_cast<unsigned>(d.y), laserLinkOk(millis()),
                        laserInterlock(millis()), millis())
                   ? kOk : kRejected;
#endif
        if (SCOUT || state != kHold) return kRejected;      // стреляем только зависнув в точке
        ++shots;
        Serial.printf("FIRE shot=%u at %d,%d\n", shots, static_cast<int>(pos_x), static_cast<int>(pos_y));
        return kOk;
#if SCOUT
    case kTakeoff: return ap::takeoff(d.x, millis()) ? kOk : kRejected;
    case kHoverCmd: return ap::hover(millis()) ? kOk : kRejected;
    case kLandCmd: return ap::land(millis()) ? kOk : kRejected;
    case kArm: return ap::arm(millis()) ? kOk : kRejected;
    case kSetHover:                                 // x — новое ap_hover_throttle; только без арма
        return (ap::phase == ap::kGround || ap::phase == ap::kOff) && fc::setHover(static_cast<uint16_t>(d.x)) ? kOk : kRejected;
    case kDisarm: ap::disarm("command", ap::kDrCommand); return kOk;
    case kEmergLand: return ap::emergencyLand(millis()) ? kOk : kRejected;
    case kHop: {                                    // x — высота, y — висеть (мс), cpath — поправка pitch, batt_mv − 500 — roll
        int16_t pitch; memcpy(&pitch, d.cpath, 2);
        return ap::hop(d.x, static_cast<uint16_t>(d.y), pitch, static_cast<int16_t>(d.batt_mv) - 500, millis()) ? kOk : kRejected;
    }
#if LASER
    case kLaserOn:
        if (state == kEstopped) return kRejected;
        return lz::enable(laserLinkOk(millis())) ? kOk : kRejected;
    case kLaserOff: lz::safe("command"); return kOk;
#endif
    case kMove: return ap::move(d.y, d.x, millis()) ? kOk : kRejected;
    case kNudge: {
        int16_t yaw; memcpy(&yaw, d.cpath, 2);      // рысканье передаём в cpath (в CMD он не используется)
        return ap::nudge(d.x, d.y, yaw, d.batt_mv, millis()) ? kOk : kRejected;
    }
#endif
    case kResume:
#if SCOUT
        fc::release();                              // разведчик: снимаем запрет арма всегда (он мог остаться после перезагрузки ESP)
        if (state != kEstopped && state != kFailsafe) return kOk;
#endif
        if (state != kEstopped && state != kFailsafe) return kRejected;
        setState(kHold);
        target_x = pos_x; target_y = pos_y;
        return kOk;
    }
    return kRejected;
}

void droneData(const Data& d) {
#if SCOUT
    if (d.kind == kHb && d.src == gw) { ap::heartbeat(d.op, millis()); return; }
#endif
    if (d.kind == kCmd && d.src == gw) {
        if (have_cmd && d.id == last_cmd_id) {      // повтор: не выполняем снова, только отвечаем
            Serial.printf("CMD %u duplicate -> re-ack\n", d.id);
            sendAck(d.id, last_cmd_result, d.extra, d);
            return;
        }
        last_cmd_result = execute(d);
        last_cmd_id = d.id;
        have_cmd = true;
        Serial.printf("CMD %u op=%u -> %s\n", d.id, d.op, last_cmd_result == kOk ? "OK" : "REJECTED");
        sendAck(d.id, last_cmd_result, d.extra, d);
    }
}

void droneTick(uint32_t now, uint32_t dt_ms) {
    if (!gw) return;
    if (findRoute(table, gw)) last_gw_route_ms = now;
    if (state == kNoGw) {
        setState(SCOUT ? kHold : kIdle);
        pos_x = target_x = SCOUT ? 0 : (me % 16) * 20;   // разведчик без GPS: условная точка (0, 0)
        pos_y = target_y = 0;
    }
    if (state != kFailsafe && now - last_gw_route_ms > kLinkLostMs) {
        Serial.println(SCOUT ? "LINK LOST -> FAILSAFE (flag only: pilot keeps control, no disarm)"
                             : "LINK LOST -> FAILSAFE (laser locked, landing)");
        setState(kFailsafe);
    }
    const float dt = dt_ms / 1000.0f;
    if (state == kMoving) {                         // летим к точке со скоростью 50 см/с
        const float dx = target_x - pos_x, dy = target_y - pos_y, dist = sqrtf(dx * dx + dy * dy);
        const float step = kSpeedCmS * dt;
        if (dist <= step) { pos_x = target_x; pos_y = target_y; setState(kHold); }
        else { pos_x += dx / dist * step; pos_y += dy / dist * step; }
        batt_mv -= 5.0f * dt;
    } else {
        batt_mv -= 1.0f * dt;
    }
}

#if SCOUT
// Телеметрия настоящего дрона. Поля Data переиспользованы (cpath в телеметрии не нужен):
// x,y — roll,pitch (0,1°); extra — yaw (°); batt_mv — батарея; op — состояние узла;
// cpath[0] — флаги (бит0 armed, бит1 есть связь с ПК), cpath[1] — RSSI 0..100, cpath[2..5] — arming disable.
// Причина последней перезагрузки (2026-12-07, ESP перезагрузилась в полёте): ESP8266 rst_info.reason + 1.
// 1 — включение питания (в т. ч. провал питания), 2 — аппаратный сторожевой таймер, 3 — исключение (сбой программы),
// 4 — программный сторожевой таймер, 5 — программный перезапуск, 6 — выход из сна, 7 — внешний сброс (кнопка / USB).
uint8_t bootReason() {
#if defined(ESP8266)
    static const uint8_t r = static_cast<uint8_t>(ESP.getResetInfoPtr()->reason + 1);
    return r;
#else
    return 0;
#endif
}
void sendFcTelem(uint32_t now) {
    Data t = makeData(kFcTel, gw);
    t.id = ++telem_seq; t.op = state;
    // extra: курс (0..359, 9 бит) + в битах 12..14 причина последней перезагрузки ESP (+1; 0 — неизвестно).
    t.x = fc::tm.roll; t.y = fc::tm.pitch;
    t.extra = static_cast<uint16_t>((static_cast<uint16_t>(fc::tm.yaw) & 0x1FF) | (bootReason() & 7) << 12);
    t.batt_mv = fc::tm.vbat_mv;
    // флаги: 1 armed, 2 связь с FC, 4 ALTHOLD, 8 Мак просит арм, 16 станция на связи (HB), 32 газ на земле,
    //        64 на дроне есть лазер, 128 лазер разрешён
    t.cpath[0] = (fc::tm.armed ? 1 : 0) | (fc::alive(now) ? 2 : 0) | (fc::overrideSwitchOn() ? 4 : 0) |
                 (ap::want_arm ? 8 : 0) | (ap::hbFresh(now) ? 16 : 0) | (ap::hb_gas ? 32 : 0);
#if LASER
    t.cpath[0] |= 64 | (lz::enabled ? 128 : 0);
#endif
    t.alt_cm = static_cast<int16_t>(constrain(fc::tm.alt_cm, -32000L, 32000L));
    t.vario_cms = fc::tm.vario_cms;
    // биты 0–3 — фаза, 4–6 — причина последнего дизарма, 7 — газ на земле снят защитой от отрыва
    t.ap_phase = static_cast<uint8_t>(ap::phase | (ap::disarm_reason & 7) << 4 | (ap::gas_blocked ? 0x80 : 0));
    t.motor_avg = fc::tm.motor_avg;
    t.hover_motor = ap::hoverMotor();
#if RANGEFINDER_ALT
    // Лазерный: барометра в debug нет — на его месте позиция (по оценке Betaflight), см от точки взлёта
    // в осях взлёта: baro_cm — вперёд, baro_temp — вправо. Станция отличает лазерный по флагу 64.
    t.baro_cm = static_cast<int16_t>(lrintf(ap::posFwd()));
    t.baro_temp = static_cast<int16_t>(lrintf(ap::posRight()));
#else
    t.baro_cm = fc::tm.baro_cm;
    t.baro_temp = fc::tm.baro_temp;
#endif
    t.acc_z = fc::tm.acc[2];
    t.gas_level = ap::hb_gas;
    t.cpath[1] = static_cast<uint8_t>(fc::tm.rssi > 1023 ? 100 : fc::tm.rssi * 100 / 1023);
    memcpy(&t.cpath[2], &fc::tm.arming_disable, 4);
    for (const auto& n : neighbors)
        if (symmetric(n, now) && t.nbr_n < kMaxNbr) t.nbr[t.nbr_n++] = n.id;
    forward(t);
}
#endif

void sendTelem() {
    if (!gw) return;
#if SCOUT
    sendFcTelem(millis());
    return;
#endif
    Data t = makeData(kTelem, gw);
    t.id = ++telem_seq; t.op = state;
    t.x = static_cast<int16_t>(pos_x); t.y = static_cast<int16_t>(pos_y);
    t.batt_mv = static_cast<uint16_t>(batt_mv); t.extra = shots;
    const uint32_t now = millis();
    for (const auto& n : neighbors)
        if (symmetric(n, now) && t.nbr_n < kMaxNbr) t.nbr[t.nbr_n++] = n.id;
    forward(t);
}

// ----- Шлюз -----

// Путь в виде «34>7C>78»; пустой — «-».
void printIds(const uint8_t* ids, uint8_t n, char sep) {
    if (!n) { Serial.print('-'); return; }
    for (uint8_t i = 0; i < n && i < kMaxPath; ++i) { if (i) Serial.print(sep); Serial.printf("%02X", ids[i]); }
}

void gatewayData(Data d) {
    stamp(d);                                       // шлюз — последняя точка пути
    if (d.kind == kTelem) {
        Serial.printf("TEL %02X %u %u %s %d %d %u %u ", d.src, d.id, d.hops, d.op <= kFailsafe ? kStateName[d.op] : "?",
                      d.x, d.y, d.batt_mv, d.extra);
        printIds(d.path, d.path_len, '>'); Serial.print(' ');
        printIds(d.nbr, d.nbr_n > kMaxNbr ? kMaxNbr : d.nbr_n, ','); Serial.println();
    } else if (d.kind == kFcTel) {
        uint32_t adf; memcpy(&adf, &d.cpath[2], 4);
        Serial.printf("FC %02X %u %u %s %d %d %d %u %u %u %lX %d %d %u ", d.src, d.id, d.hops,
                      d.op <= kFailsafe ? kStateName[d.op] : "?", d.x, d.y, static_cast<int16_t>(d.extra),
                      d.batt_mv, d.cpath[0], d.cpath[1], static_cast<unsigned long>(adf),
                      d.alt_cm, d.vario_cms, d.ap_phase);
        printIds(d.path, d.path_len, '>'); Serial.print(' ');
        printIds(d.nbr, d.nbr_n > kMaxNbr ? kMaxNbr : d.nbr_n, ',');
        Serial.printf(" %u %u %d %d %d %u\n", d.motor_avg, d.hover_motor, d.baro_cm, d.baro_temp, d.acc_z, d.gas_level);
    } else if (d.kind == kFcCore) {
        // 2026-12-15: autopilot core state (Melfield v2): phase pos_n pos_e vel_n vel_e vel_u pos_err flags
        // flow_q flow_dt flow_rej rf_raw preflight hover_thr bias_n bias_e bias_u
        int16_t b[3];
        memcpy(b, d.cpath, sizeof(b));
        Serial.printf("FCX %02X %u %u %d %d %d %d %d %u %u %u %u %u %d %u %u %d %d %d\n", d.src, d.id, d.ap_phase,
                      d.baro_cm, d.baro_temp, d.x, d.y, d.vario_cms, d.batt_mv, d.gas_level,
                      static_cast<unsigned>(d.extra & 0xFF), static_cast<unsigned>(d.acc_z), d.motor_avg,
                      d.alt_cm, static_cast<unsigned>(d.extra >> 8), d.hover_motor, b[0], b[1], b[2]);
    } else if (d.kind == kAck) {
        Serial.printf("ACK %02X %u %s %u %u ", d.src, d.id, d.op == kOk ? "OK" : "REJECTED", d.extra, d.hops);
        printIds(d.path, d.path_len, '>'); Serial.print(' ');
        printIds(d.cpath, d.cpath_len, '>'); Serial.println();
    }
}

void gatewayNeighbors(uint32_t now) {
    uint8_t ids[kMaxNodes]; uint8_t n = 0;
    for (const auto& nb : neighbors) if (symmetric(nb, now)) ids[n++] = nb.id;
    Serial.print("NBR "); printIds(ids, n, ','); Serial.println();
}

// ----- Общее -----

void handleFlood(Data d) {
    if (d.kind != kEstop || d.src == me) return;
    if (have_estop && d.id == last_estop_id && d.op == last_estop_attempt) return;  // эту копию уже видели
    have_estop = true; last_estop_id = d.id; last_estop_attempt = d.op;
    stamp(d);                                                                       // путь копии — до этого узла
    if (d.ttl > 0) { --d.ttl; ++d.hops; sendRaw(&d, sizeof(d)); }                  // передаём дальше один раз
    if (is_gw || d.src != gw) return;
    if (state != kEstopped) { Serial.printf("ESTOP %u received (hops=%u)\n", d.id, d.hops); setState(kEstopped); }
#if SCOUT
    if (!fc::block_wanted) fc::estop();             // настоящий дрон: дизарм через Betaflight
    ap::disarm("ESTOP", ap::kDrEstop);
#endif
#if LASER
    lz::safe("ESTOP");
#endif
    sendAck(d.id, kOk, static_cast<uint16_t>(0x100 | d.op), d);                    // 0x100 — признак ответа на ESTOP
}

void handleData(Data d) {
    if (d.dst == kAll) { handleFlood(d); return; }
    if (d.next != me) return;
    if (d.dst != me) {
        if (d.ttl == 0) return;
        --d.ttl;
        forward(d);
        return;
    }
    led(true);
    if (is_gw) gatewayData(d); else droneData(d);
}

void handleCommand(const String& line, uint32_t now) {
    unsigned id = 0, dst = 0, op = 0, attempt = 0;
    int x = 0, y = 0;
    if (line == "GW") {
        if (!is_gw) { is_gw = true; gw = me; state = kNoGw; range_ver = static_cast<uint8_t>(hwRandom()); }
        Serial.printf("OK GW %02X\n", me);
    } else if (sscanf(line.c_str(), "CMD %x %u %u %d %d", &dst, &id, &op, &x, &y) == 5 && is_gw) {
        int dur = 0, yaw = 0;                       // необязательные: длительность (мс) и рысканье для NUDGE
        sscanf(line.c_str(), "CMD %*x %*u %*u %*d %*d %d %d", &dur, &yaw);
        Data c = makeData(kCmd, static_cast<uint8_t>(dst));
        c.id = static_cast<uint16_t>(id); c.op = static_cast<uint8_t>(op);
        c.x = static_cast<int16_t>(x); c.y = static_cast<int16_t>(y);
        c.batt_mv = static_cast<uint16_t>(constrain(dur, 0, 60000));
        const int16_t yaw16 = static_cast<int16_t>(constrain(yaw, -500, 500));
        memcpy(c.cpath, &yaw16, 2);
        Serial.printf(forward(c) ? "OK CMD %02X %u\n" : "ERR NO ROUTE %02X %u\n", dst, id);
    } else if (sscanf(line.c_str(), "HB %x %u", &dst, &op) == 2 && is_gw) {
        Data h = makeData(kHb, static_cast<uint8_t>(dst));     // без ответа и без печати: идёт 10 раз в секунду
        h.op = static_cast<uint8_t>(op);
        forward(h);
    } else if (sscanf(line.c_str(), "ESTOP %u %u", &id, &attempt) == 2 && is_gw) {
        Data e = makeData(kEstop, kAll);
        e.next = kAll; e.id = static_cast<uint16_t>(id); e.op = static_cast<uint8_t>(attempt);
        stamp(e);
        sendRaw(&e, sizeof(e));
        Serial.printf("OK ESTOP %u %u\n", id, attempt);
    } else if (sscanf(line.c_str(), "RANGE %u", &id) == 1 && is_gw && id <= 30000) {
        range_cm = static_cast<uint16_t>(id); ++range_ver;
        Serial.printf("OK RANGE %u\n", range_cm);
        sendHello(now);
    } else if (sscanf(line.c_str(), "BLOCK %x", &id) == 1 && id < 256) {
        blocked[id] = true;
        Serial.printf("OK BLOCK %02X\n", id);
        recompute(now);
    } else if (sscanf(line.c_str(), "UNBLOCK %x", &id) == 1 && id < 256) {
        blocked[id] = false;
        Serial.printf("OK UNBLOCK %02X\n", id);
        recompute(now);
#if LASER
    } else if (line == "PINTEST") {
        // Проверка выхода лазера (D1) без лазера (2026-12-01): 300 мс HIGH (100 %), только по USB и только когда полётника
        // нет на связи (батарея дрона отключена — значит, и питания лазера от неё нет). Мерить D1–G мультиметром.
        if (fc::alive(now) || lz::active) {
            Serial.println("PINTEST refused: FC is on (battery connected?)");
        } else {
            // 2026-12-01: генератор ШИМ дал «pin=0» и выстрела не было — теперь выход напрямую, с чтением посреди импульса.
            digitalWrite(laser_control::output_pin, HIGH);
            delay(50);
            // GPE — вывод настроен на выход, GPO — что ESP пытается выдать, GPI — что реально на ножке.
            Serial.printf("PINTEST D1 direct HIGH 300 ms, after 50 ms: out_enabled=%d drive=%d pin=%d\n",
                          (GPE >> laser_control::output_pin) & 1, (GPO >> laser_control::output_pin) & 1,
                          digitalRead(laser_control::output_pin));
            delay(250);
            laser_control::stopOutput();
            Serial.printf("PINTEST done, pin=%d\n", digitalRead(laser_control::output_pin));
        }
#endif
    } else if (line == "ROUTES") {
        Serial.printf("NODE %02X %s neighbors:", me, is_gw ? "GW" : kStateName[state]);
        for (const auto& n : neighbors)
            if (n.used) Serial.printf(" %02X(%s%s)", n.id, alive(n, now) ? (n.hears_me ? "both-ways" : "one-way") : "silent",
                                      blocked[n.id] ? ",BLOCKED" : "");
        Serial.println();
        for (const auto& r : table)
            if (r.valid) { Serial.printf("  %02X: ", r.dest); describe(&r); Serial.printf(" hops=%u\n", r.hops); }
    } else {
        Serial.println("ERR use: GW | CMD <dst> <id> <op> <x> <y> | ESTOP <id> <try> | RANGE <cm> | BLOCK|UNBLOCK <id> | ROUTES");
    }
}
}

void setup() {
#if LASER
    lz::begin();                                    // выход лазера (D1) — в LOW с первой строчки
#endif
    pinMode(LED_PIN, OUTPUT);
    led(false);
    Serial.begin(115200);
#if defined(ESP8266)
    Serial.printf("\nBOOT reason %u (%s)\n", bootReason(), ESP.getResetReason().c_str());
#endif

#if defined(ESP8266)
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    wifi_set_channel(kChannel);
    if (esp_now_init() != 0) {
        Serial.println("ERR ESP-NOW INIT");
        return;
    }
    esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
    esp_now_register_recv_cb(onReceive8266);
    esp_now_add_peer(const_cast<uint8_t*>(kBroadcast), ESP_NOW_ROLE_COMBO, kChannel, nullptr, 0);
#else
    frames = xQueueCreate(32, sizeof(Frame));
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(kChannel, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) {
        Serial.println("ERR ESP-NOW INIT");
        return;
    }
    esp_now_register_recv_cb(onReceive);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kBroadcast, 6);
    esp_now_add_peer(&peer);
#endif

    uint8_t mac[6];
    WiFi.macAddress(mac);
    me = mac[5];
    Serial.printf("READY MESH-LAB-04 NODE %02X CH %u%s\n", me, kChannel, SCOUT ? " SCOUT" : "");
#if SCOUT
    fc::begin();
#if !defined(ESP8266)
    // Сторожевой таймер: если loop() завис дольше 2 с — перезагрузка. После старта ESP сразу шлёт
    // нейтральные стики, а Betaflight 2026.6 и без нас вернёт каналы пульту через 300 мс тишины.
    // ESP8266: свой программный сторожевой таймер (~3 с) включён всегда.
    esp_task_wdt_init(2, true);
    esp_task_wdt_add(nullptr);
#endif
#endif
}

void loop() {
    static uint32_t last_hello = 0, last_telem = 0, last_check = 0, last_tick = 0, led_on = 0, last_nbr = 0;
    static String line;
    const uint32_t now = millis();

    Frame f;
    while (popFrame(f)) {
        if (blocked[f.from]) continue;
        if (f.bytes[1] == kHello && f.len == sizeof(Hello)) {
            Hello h; memcpy(&h, f.bytes, sizeof(h));
            applyRange(h);
            if (outOfRange(h.x, h.y)) continue;     // «далеко» — не слышим
            handleHello(f.from, h, now);
        } else if (f.bytes[1] == kData && f.len == sizeof(Data)) {
            const Neighbor* n = findNeighbor(f.from, false);
            if (n && n->has_pos && outOfRange(n->x, n->y)) continue;
            Data d; memcpy(&d, f.bytes, sizeof(d));
            handleData(d);
            if (d.dst == me) led_on = now;
        }
    }
    if (now - last_check >= 100) { last_check = now; recompute(now); }
    if (now - last_hello >= kHelloPeriodMs) { last_hello = now; sendHello(now); }
    if (!is_gw && now - last_tick >= 20) { droneTick(now, now - last_tick); last_tick = now; }
#if SCOUT
#if !defined(ESP8266)
    esp_task_wdt_reset();
#endif
    fc::poll(now);
    static uint32_t last_ap = 0;
    if (now - last_ap >= 20) {
        last_ap = now;
        ap::tick(millis(), gw && findRoute(table, gw));   // свежее время: команды и HB этого прохода уже со своими метками
    }
    fc::sendRc(now);
#if LASER
    lz::tick(millis(), laserLinkOk(millis()), laserInterlock(millis()));
#endif
    static uint8_t last_phase = 255;
    if (ap::phase != last_phase) { last_phase = ap::phase; sendTelem(); }   // смену фазы сообщаем сразу
    static uint32_t last_fc_log = 0;
    if (now - last_fc_log >= 2000) {                // локальный лог по USB — для проверки на столе
        last_fc_log = now;
        Serial.printf("FC %s answers=%u errors=%u armed=%d roll=%.1f pitch=%.1f yaw=%d vbat=%.2fV rssi=%u "
                      "disable=0x%lX alt=%ldcm vario=%d aux3=%u phase=%s motors=%u hover=%u\n",
                      fc::alive(now) ? "OK" : "NO-LINK", fc::tm.answers, fc::tm.errors, fc::tm.armed,
                      fc::tm.roll / 10.0, fc::tm.pitch / 10.0, fc::tm.yaw, fc::tm.vbat_mv / 1000.0, fc::tm.rssi,
                      static_cast<unsigned long>(fc::tm.arming_disable), static_cast<long>(fc::tm.alt_cm),
                      fc::tm.vario_cms, fc::tm.rc[6], ap::kPhaseName[ap::phase], fc::tm.motor_avg,
                      ap::hoverMotor());
    }
#endif
#if SCOUT
    const uint32_t telem_period = fc::tm.armed ? kFlightTelemMs : kTelemPeriodMs;   // в полёте — чаще, для записи
#else
    const uint32_t telem_period = kTelemPeriodMs;
#endif
    if (!is_gw && now - last_telem >= telem_period) { last_telem = now; sendTelem(); }
    if (is_gw && now - last_nbr >= kNbrReportMs) { last_nbr = now; gatewayNeighbors(now); }
    if (led_on && now - led_on > 20) { led(false); led_on = 0; }

    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n') { line.trim(); if (line.length()) handleCommand(line, now); line = ""; }
        else if (line.length() < 48) line += c;
    }
    delay(1);
}
