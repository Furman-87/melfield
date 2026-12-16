// Melfield Autopilot v2 — Companion Firmware (ESP8266 NodeMCU / ESP32)
// 100% ESP-NOW wire-compatible with VLishchenko/melfield mesh-lab/04-swarm!
#include <Arduino.h>
#if defined(ESP8266)
#include <ESP8266WiFi.h>
#include <espnow.h>
#else
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#endif

#ifndef SCOUT
#define SCOUT 0
#endif
#ifndef LASER
#define LASER 0
#endif
#ifndef LED_PIN
#define LED_PIN 2
#endif
#ifndef LED_ACTIVE_LOW
#define LED_ACTIVE_LOW 0
#endif

#if SCOUT
#if defined(MELFIELD_FC_ARDUPILOT)
#include "fc_mavlink.h"
#else
#include "fc_msp.h"
#endif
#include "autopilot_mission.h"
#endif
#if LASER
#include "laser_link.h"
#endif

namespace {
constexpr uint8_t kChannel = 1;
constexpr uint32_t kHelloPeriodMs = 200;
constexpr uint32_t kNeighborTimeoutMs = 700;
constexpr uint32_t kTelemPeriodMs = 500;
constexpr uint32_t kFlightTelemMs = 100;
constexpr uint32_t kLinkLostMs = 500;
constexpr uint8_t kMaxHops = 6;
constexpr int kMaxNodes = 8;
constexpr uint8_t kMagic = 0x53;  // 'S' — wire-compatible with 04-swarm
constexpr uint8_t kAll = 0xFF;
constexpr uint8_t kMaxPath = 6;
constexpr uint8_t kMaxNbr = 4;
constexpr uint32_t kNbrReportMs = 1000;
constexpr int16_t kGwX = -60, kGwY = 220;
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum : uint8_t { kHello = 1, kData = 2 };
enum : uint8_t { kTelem = 1, kCmd = 2, kAck = 3, kEstop = 4, kFcTel = 5, kHb = 6, kFcCore = 7 };
enum : uint8_t {
    kGoto = 1, kFire = 2, kResume = 3, kTakeoff = 4, kHoverCmd = 5, kLandCmd = 6, kNudge = 7,
    kArm = 8, kDisarm = 9, kLaserOn = 10, kLaserOff = 11, kSetHover = 12, kHop = 13, kEmergLand = 14,
    kMove = 15,
};
enum : uint8_t { kOk = 0, kRejected = 1 };
enum State : uint8_t { kNoGw = 0, kIdle, kMoving, kHold, kEstopped, kFailsafe };
const char* const kStateName[] = {"NOGW", "IDLE", "MOVING", "HOLD", "ESTOP", "FAILSAFE"};

struct __attribute__((packed)) AdvRoute { uint8_t dest, hops, next; };
struct __attribute__((packed)) Hello {
    uint8_t magic, type, src, gw, n_heard, n_routes;
    int16_t x, y;
    uint16_t range_cm;
    uint8_t range_ver;
    uint8_t heard[kMaxNodes];
    AdvRoute routes[kMaxNodes];
};
struct __attribute__((packed)) Data {
    uint8_t magic, type, src, dst, next, ttl, hops, kind;
    uint16_t id;
    uint8_t op;
    int16_t x, y;
    uint16_t batt_mv, extra;
    uint8_t path_len, path[kMaxPath];
    uint8_t cpath_len, cpath[kMaxPath];
    uint8_t nbr_n, nbr[kMaxNbr];
    int16_t alt_cm, vario_cms;
    uint8_t ap_phase;
    uint16_t motor_avg, hover_motor;
    int16_t baro_cm, baro_temp;
    int16_t acc_z;
    uint8_t gas_level;
};

constexpr size_t kMaxFrame = sizeof(Hello) > sizeof(Data) ? sizeof(Hello) : sizeof(Data);
struct Frame { uint8_t from; uint8_t len; uint8_t bytes[kMaxFrame]; };

#if defined(ESP8266)
constexpr uint8_t kRing = 16;
Frame ring[kRing];
uint8_t ring_head = 0, ring_tail = 0;
void pushFrame(const Frame& f) {
    const uint8_t n = static_cast<uint8_t>((ring_head + 1) % kRing);
    if (n == ring_tail) return;
    ring[ring_head] = f;
    ring_head = n;
}
bool popFrame(Frame& f) {
    if (ring_tail == ring_head) return false;
    f = ring[ring_tail];
    ring_tail = static_cast<uint8_t>((ring_tail + 1) % kRing);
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
uint16_t range_cm = 0;
uint8_t range_ver = 0;
uint8_t gw = 0;
uint32_t last_gw_route_ms = 0;

State state = kNoGw;
float pos_x = 0, pos_y = 0;
#if SCOUT
uint16_t telem_seq = 0;
#endif
uint16_t last_cmd_id = 0;
uint8_t last_cmd_result = kOk;
bool have_cmd = false;
uint16_t last_estop_id = 0;
uint8_t last_estop_attempt = 0;
bool have_estop = false;

#if SCOUT
mf_mission::Coordinator mission;

mf_mission::FcSnapshot snapshotFc(uint32_t now) {
    mf_mission::FcSnapshot s{};
    s.link_alive = fc::alive(now);
    s.armed = fc::tm.armed;
    s.arming_disable = fc::tm.arming_disable;
    s.roll_ddeg = fc::tm.roll;
    s.pitch_ddeg = fc::tm.pitch;
    s.yaw_deg = fc::tm.yaw;
    s.pos_n_cm = fc::tm.pos_n;
    s.pos_e_cm = fc::tm.pos_e;
    s.agl_cm = fc::tm.has_v2_pos ? fc::tm.agl_cm : static_cast<int16_t>(fc::tm.alt_cm);
    s.pos_flags = fc::tm.pos_flags;
    s.fc_phase = fc::tm.fc_phase;
    s.preflight_mask = fc::tm.preflight_mask;
    s.hover_thr_pwm = fc::tm.hover_thr_pwm;
    s.acc_z_raw = fc::tm.acc[2];
    s.acc_fresh = fc::tm.acc_ms != 0 && since(now, fc::tm.acc_ms) < 200U;
    return s;
}
#endif

void led(bool on) { digitalWrite(LED_PIN, (on != (LED_ACTIVE_LOW != 0)) ? HIGH : LOW); }
float myX() { return is_gw ? kGwX : pos_x; }
float myY() { return is_gw ? kGwY : pos_y; }

bool outOfRange(int16_t x, int16_t y) {
    if (!range_cm) return false;
    const float dx = x - myX(), dy = y - myY();
    return dx * dx + dy * dy > static_cast<float>(range_cm) * range_cm;
}

void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 2 || len > static_cast<int>(kMaxFrame) || data[0] != kMagic) return;
    Frame f{};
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
    return n.used && !blocked[n.id] && (now - n.last_ms < kNeighborTimeoutMs);
}
bool symmetric(const Neighbor& n, uint32_t now) { return alive(n, now) && n.hears_me; }

void recompute(uint32_t now) {
    Route fresh[kMaxNodes];
    auto offer = [&](uint8_t dest, uint8_t next, uint8_t hops) {
        if (dest == me || hops > kMaxHops) return;
        Route* r = findRoute(fresh, dest);
        const Route* old = findRoute(table, dest);
        const bool keep_old = r && hops == r->hops && old && old->next == next;
        if (!r) r = freeRoute(fresh);
        else if (hops > r->hops || (hops == r->hops && !keep_old)) return;
        if (!r) return;
        r->valid = true; r->dest = dest; r->next = next; r->hops = hops;
    };
    for (const auto& n : neighbors) if (symmetric(n, now)) offer(n.id, n.id, 1);
    for (const auto& n : neighbors) {
        if (!symmetric(n, now)) continue;
        for (uint8_t i = 0; i < n.n_routes; ++i) {
            const AdvRoute& a = n.routes[i];
            if (a.next == me) continue;
            offer(a.dest, n.id, static_cast<uint8_t>(a.hops + 1));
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

void handleHello(uint8_t from, const Hello& h, uint32_t now) {
    if (h.src != from) return;
    Neighbor* n = findNeighbor(from, true);
    if (!n) return;
    n->last_ms = now;
    n->has_pos = true; n->x = h.x; n->y = h.y;
    n->hears_me = false;
    for (uint8_t i = 0; i < h.n_heard && i < kMaxNodes; ++i)
        if (h.heard[i] == me) n->hears_me = true;
    n->n_routes = (h.n_routes > kMaxNodes) ? kMaxNodes : h.n_routes;
    memcpy(n->routes, h.routes, n->n_routes * sizeof(AdvRoute));
    if (!is_gw && h.gw && h.gw != me && h.gw != gw) {
        gw = h.gw;
        last_gw_route_ms = now;
        Serial.printf("GATEWAY %02X\n", gw);
    }
    recompute(now);
}

void sendAck(uint16_t id, uint8_t result, uint16_t attempt, const Data& cause) {
    Data a = makeData(kAck, gw);
    a.cpath_len = cause.path_len;
    memcpy(a.cpath, cause.path, sizeof(a.cpath));
    a.id = id; a.op = result; a.extra = attempt;
    a.x = static_cast<int16_t>(pos_x); a.y = static_cast<int16_t>(pos_y);
    forward(a);
}

#if LASER
bool laserLinkOk(uint32_t now) {
    return mission.hbFresh(now, mf_mission::kLaserHbTimeoutMs) && state != kFailsafe && state != kNoGw;
}
#endif

uint8_t execute(const Data& d) {
#if SCOUT || LASER
    const uint32_t now = millis();
#endif
#if SCOUT
    const auto snap = snapshotFc(now);
#endif
    switch (d.op) {
#if LASER
    case kFire:
        if (state == kEstopped) return kRejected;
        return lz::fire(static_cast<unsigned>(d.x), static_cast<unsigned>(d.y),
                        laserLinkOk(now), mission.checkLaserInterlock(snap), now)
                   ? kOk : kRejected;
    case kLaserOn:
        if (state == kEstopped) return kRejected;
        return lz::enable(laserLinkOk(now)) ? kOk : kRejected;
    case kLaserOff:
        lz::safe("command");
        return kOk;
#endif
#if SCOUT
    case kTakeoff: return mission.cmdTakeoff(d.x, snap, now) ? kOk : kRejected;
    case kHoverCmd: return mission.cmdHover(snap, now) ? kOk : kRejected;
    case kLandCmd: return mission.cmdLand(now) ? kOk : kRejected;
    case kArm: return mission.cmdArm(snap, now) ? kOk : kRejected;
    case kDisarm: mission.cmdDisarm(mf_mission::kDrCommand); return kOk;
    case kEmergLand: return mission.cmdEmergLand(now) ? kOk : kRejected;
    case kSetHover:
        return (mission.phase == mf_mission::kOff || mission.phase == mf_mission::kGround) &&
               fc::setHover(static_cast<uint16_t>(d.x)) ? kOk : kRejected;
    case kHop: return mission.cmdHop(d.x, static_cast<uint16_t>(d.y), snap, now) ? kOk : kRejected;
    case kMove: return mission.cmdMoveRel(d.y, d.x, snap, now) ? kOk : kRejected;
#endif
    case kResume:
#if SCOUT
        fc::release();
        if (state != kEstopped && state != kFailsafe) return kOk;
#endif
        if (state != kEstopped && state != kFailsafe) return kRejected;
        setState(kHold);
        return kOk;
    default:
        return kRejected;
    }
}

void droneData(const Data& d) {
#if SCOUT
    if (d.kind == kHb && d.src == gw) { mission.onHeartbeat(d.op, millis()); return; }
#endif
    if (d.kind == kCmd && d.src == gw) {
        if (have_cmd && d.id == last_cmd_id) {
            sendAck(d.id, last_cmd_result, d.extra, d);
            return;
        }
        last_cmd_result = execute(d);
        last_cmd_id = d.id;
        have_cmd = true;
        sendAck(d.id, last_cmd_result, d.extra, d);
    }
}

#if SCOUT
uint8_t bootReason() {
#if defined(ESP8266)
    static const uint8_t r = static_cast<uint8_t>(ESP.getResetInfoPtr()->reason + 1);
    return r;
#else
    return 0;
#endif
}

void sendFcTelem(uint32_t now) {
    const auto snap = snapshotFc(now);
    Data t = makeData(kFcTel, gw);
    t.id = ++telem_seq; t.op = state;
    t.x = fc::tm.roll; t.y = fc::tm.pitch;
    t.extra = static_cast<uint16_t>((static_cast<uint16_t>(fc::tm.yaw) & 0x1FF) | ((bootReason() & 7) << 12));
    t.batt_mv = fc::tm.vbat_mv;
    t.cpath[0] = (fc::tm.armed ? 1 : 0) | (fc::alive(now) ? 2 : 0) | (fc::overrideSwitchOn() ? 4 : 0) |
                 (mission.want_arm ? 8 : 0) | (mission.hbFresh(now) ? 16 : 0) | (mission.hb_gas ? 32 : 0);
#if LASER
    t.cpath[0] |= 64 | (lz::enabled ? 128 : 0);
#endif
    t.alt_cm = snap.agl_cm;
    t.vario_cms = fc::tm.vario_cms;
    t.ap_phase = static_cast<uint8_t>(mission.phase | ((mission.disarm_reason & 7) << 4) | (mission.gas_blocked ? 0x80 : 0));
    t.motor_avg = fc::tm.motor_avg;
    t.hover_motor = mission.hover_pwm_track;
    t.baro_cm = static_cast<int16_t>(lroundf(mission.posFwdCm(snap)));
    t.baro_temp = static_cast<int16_t>(lroundf(mission.posRightCm(snap)));
    t.acc_z = fc::tm.acc[2];
    t.gas_level = mission.hb_gas;
    t.cpath[1] = static_cast<uint8_t>(fc::tm.rssi > 1023 ? 100 : (fc::tm.rssi * 100 / 1023));
    memcpy(&t.cpath[2], &fc::tm.arming_disable, 4);
    for (const auto& n : neighbors)
        if (symmetric(n, now) && t.nbr_n < kMaxNbr) t.nbr[t.nbr_n++] = n.id;
    forward(t);
}

#if SCOUT
// 2026-12-15: second telemetry packet with the FC autopilot core state (MSP 199 + 198) for the station log.
void sendFcCore(uint32_t now) {
    (void)now;
    Data t = makeData(kFcCore, gw);
    t.id = telem_seq;
    t.ap_phase = fc::tm.fc_phase;
    t.baro_cm = fc::tm.pos_n;
    t.baro_temp = fc::tm.pos_e;
    t.x = fc::tm.vel_n;
    t.y = fc::tm.vel_e;
    t.vario_cms = fc::tm.vel_u_cms;
    t.batt_mv = static_cast<uint16_t>(fc::tm.pos_err_cm < 0 ? 0 : fc::tm.pos_err_cm);
    t.gas_level = fc::tm.pos_flags;
    t.extra = static_cast<uint16_t>(fc::tm.flow_quality | (fc::tm.preflight_mask << 8));
    t.acc_z = static_cast<int16_t>(fc::tm.flow_dt_ms);
    t.motor_avg = fc::tm.flow_reject_cnt;
    t.alt_cm = fc::tm.rf_raw_cm;
    t.hover_motor = fc::tm.hover_thr_pwm;
    const int16_t b[3] = {fc::tm.acc_bias_n, fc::tm.acc_bias_e, fc::tm.acc_bias_u};
    memcpy(t.cpath, b, sizeof(b));
    forward(t);
}
#endif
#endif

void printIds(const uint8_t* ids, uint8_t n, char sep) {
    if (!n) { Serial.print('-'); return; }
    for (uint8_t i = 0; i < n && i < kMaxPath; ++i) { if (i) Serial.print(sep); Serial.printf("%02X", ids[i]); }
}

void gatewayData(Data d) {
    stamp(d);
    if (d.kind == kFcTel) {
        uint32_t adf = 0;
        memcpy(&adf, &d.cpath[2], 4);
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

void handleFlood(Data d) {
    if (d.kind != kEstop || d.src == me) return;
    if (have_estop && d.id == last_estop_id && d.op == last_estop_attempt) return;
    have_estop = true; last_estop_id = d.id; last_estop_attempt = d.op;
    stamp(d);
    if (d.ttl > 0) { --d.ttl; ++d.hops; sendRaw(&d, sizeof(d)); }
    if (is_gw || d.src != gw) return;
    setState(kEstopped);
#if SCOUT
    if (!fc::block_wanted) fc::estop();
    mission.cmdDisarm(mf_mission::kDrEstop);
#endif
#if LASER
    lz::safe("ESTOP");
#endif
    sendAck(d.id, kOk, static_cast<uint16_t>(0x100 | d.op), d);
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
        int dur = 0, yaw = 0;
        sscanf(line.c_str(), "CMD %*x %*u %*u %*d %*d %d %d", &dur, &yaw);
        Data c = makeData(kCmd, static_cast<uint8_t>(dst));
        c.id = static_cast<uint16_t>(id); c.op = static_cast<uint8_t>(op);
        c.x = static_cast<int16_t>(x); c.y = static_cast<int16_t>(y);
        c.batt_mv = static_cast<uint16_t>(constrain(dur, 0, 60000));
        const int16_t yaw16 = static_cast<int16_t>(constrain(yaw, -500, 500));
        memcpy(c.cpath, &yaw16, 2);
        Serial.printf(forward(c) ? "OK CMD %02X %u\n" : "ERR NO ROUTE %02X %u\n", dst, id);
    } else if (sscanf(line.c_str(), "HB %x %u", &dst, &op) == 2 && is_gw) {
        Data h = makeData(kHb, static_cast<uint8_t>(dst));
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
    } else if (line == "DIAG") {
#if SCOUT
        Serial.printf("DIAG v2=%d fc_phase=%u agl=%d rf_raw=%d flow_q=%u flow_dt=%ums rej=%u "
                      "bias=(%d,%d,%d) err=%dcm pf=0x%02X flags=0x%02X hover=%u\n",
                      fc::tm.has_v2_pos ? 1 : 0, fc::tm.fc_phase, fc::tm.agl_cm, fc::tm.rf_raw_cm,
                      fc::tm.flow_quality, fc::tm.flow_dt_ms, fc::tm.flow_reject_cnt,
                      fc::tm.acc_bias_n, fc::tm.acc_bias_e, fc::tm.acc_bias_u,
                      fc::tm.pos_err_cm, fc::tm.preflight_mask, fc::tm.pos_flags, fc::tm.hover_thr_pwm);
#else
        Serial.println("DIAG N/A (not a drone node)");
#endif
    } else {
        Serial.println("ERR use: GW | CMD | HB | ESTOP | RANGE | DIAG");
    }
}
}  // namespace

void setup() {
#if LASER
    lz::begin();  // Laser GPIO forced LOW on line 1 of setup()
#endif
    pinMode(LED_PIN, OUTPUT);
    led(false);
    Serial.begin(115200);

#if defined(ESP8266)
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    wifi_set_channel(kChannel);
    if (esp_now_init() != 0) { Serial.println("ERR ESP-NOW INIT"); return; }
    esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
    esp_now_register_recv_cb(onReceive8266);
    esp_now_add_peer(const_cast<uint8_t*>(kBroadcast), ESP_NOW_ROLE_COMBO, kChannel, nullptr, 0);
#else
    frames = xQueueCreate(32, sizeof(Frame));
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(kChannel, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) { Serial.println("ERR ESP-NOW INIT"); return; }
    esp_now_register_recv_cb(onReceive);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kBroadcast, 6);
    esp_now_add_peer(&peer);
#endif

    uint8_t mac[6];
    WiFi.macAddress(mac);
    me = mac[5];
    Serial.printf("READY MELFIELD-AP-V2 NODE %02X CH %u%s\n", me, kChannel, SCOUT ? " SCOUT" : "");
#if SCOUT
    fc::begin();
#if !defined(ESP8266)
    esp_task_wdt_init(2, true);
    esp_task_wdt_add(nullptr);
#endif
#endif
}

void loop() {
    static uint32_t last_hello = 0, last_check = 0, led_on = 0, last_nbr = 0;
#if SCOUT
    static uint32_t last_telem = 0;
#endif
    static String line;
    const uint32_t now = millis();

    Frame f;
    while (popFrame(f)) {
        if (blocked[f.from]) continue;
        if (f.bytes[1] == kHello && f.len == sizeof(Hello)) {
            Hello h; memcpy(&h, f.bytes, sizeof(h));
            if (outOfRange(h.x, h.y)) continue;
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

    if (!is_gw && gw) {
        if (findRoute(table, gw)) last_gw_route_ms = now;
        if (state == kNoGw) setState(kHold);
        if (state != kFailsafe && now - last_gw_route_ms > kLinkLostMs) setState(kFailsafe);
    }

#if SCOUT
#if !defined(ESP8266)
    esp_task_wdt_reset();
#endif
    fc::poll(now);
    // 2026-12-15: after boot send no sticks until we know the FC state (max 3 s): a rebooted ESP
    // must not disarm a flying drone with AUX1=1000 - it takes over into a precision LAND instead.
    static bool boot_synced = false;
    if (!boot_synced && ((fc::alive(now) && fc::tm.has_v2_pos) || now > 3000U)) {
        boot_synced = true;
        mission.adoptAirborneFc(snapshotFc(millis()), millis());
    }
    static uint32_t last_ap = 0;
    if (boot_synced && now - last_ap >= 20) {
        last_ap = now;
        const uint32_t t_now = millis();
        const auto snap = snapshotFc(t_now);
        const bool route_ok = (gw && findRoute(table, gw) != nullptr);
        const auto rc = mission.tick(snap, route_ok, t_now);
        fc::out.roll = rc.roll;
        fc::out.pitch = rc.pitch;
        fc::out.throttle = rc.throttle;
        fc::out.yaw = rc.yaw;
        fc::out.aux1 = rc.aux1;
        fc::out.aux2 = rc.aux2;
        fc::out.aux3 = rc.aux3;
        fc::out.aux4 = rc.aux4;

        mf_msp_set_target_t msg{};
        if (mission.takePendingMsg(msg)) {
            fc::sendTarget(msg);
        }
    }
    if (boot_synced) fc::sendRc(now);
#if LASER
    {
        const uint32_t t_now = millis();
        const auto snap = snapshotFc(t_now);
        lz::tick(t_now, laserLinkOk(t_now), mission.checkLaserInterlock(snap));
    }
#endif
    static uint8_t last_phase = 255;
    if (mission.phase != last_phase && gw) { last_phase = mission.phase; sendFcTelem(now); sendFcCore(now); }
    const uint32_t telem_period = fc::tm.armed ? kFlightTelemMs : kTelemPeriodMs;
    if (!is_gw && gw && now - last_telem >= telem_period) { last_telem = now; sendFcTelem(now); sendFcCore(now); }
#endif

    if (is_gw && now - last_nbr >= kNbrReportMs) {
        last_nbr = now;
        uint8_t ids[kMaxNodes]; uint8_t n = 0;
        for (const auto& nb : neighbors) if (symmetric(nb, now)) ids[n++] = nb.id;
        Serial.print("NBR "); printIds(ids, n, ','); Serial.println();
    }
    if (led_on && now - led_on > 20) { led(false); led_on = 0; }

    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n') { line.trim(); if (line.length()) handleCommand(line, now); line = ""; }
        else if (line.length() < 48) line += c;
    }
    delay(1);
}
