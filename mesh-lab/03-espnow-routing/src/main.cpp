// Шаг 3: самоорганизующийся меш на ESP-NOW (учебный дистанционно-векторный протокол).
//
// Каждый узел:
//  - 5 раз в секунду рассылает HELLO: кого слышит и до кого умеет доставить (и за сколько прыжков);
//  - считает соседом только того, кто слышит его В ОТВЕТ (проверка двусторонней связи);
//  - выбирает маршрут с наименьшим числом прыжков; сосед молчит 0,7 с — маршруты через него умирают;
//  - пингует все известные узлы и печатает раз в 2 с маршрут, потери и задержку.
//
// Идентификатор узла — последний байт MAC (например, 34, 78, 7C).
// Команды по USB (115200): BLOCK <id> — «не слышать» узел (эмуляция расстояния),
// UNBLOCK <id>, ROUTES — напечатать соседей и маршруты.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#ifndef LED_PIN
#define LED_PIN 2
#endif
#ifndef LED_ACTIVE_LOW
#define LED_ACTIVE_LOW 0
#endif

namespace {
constexpr uint8_t kChannel = 1;
constexpr uint32_t kHelloPeriodMs = 200;
constexpr uint32_t kNeighborTimeoutMs = 700;      // ~3 пропущенных HELLO
constexpr uint32_t kPingPeriodMs = 200;
constexpr uint32_t kReportPeriodMs = 2000;
constexpr uint8_t kMaxHops = 6;
constexpr int kMaxNodes = 8;
constexpr uint8_t kMagic = 0x52;                    // 'R' — отличаем от шагов 1 и 2
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum : uint8_t { kHello = 1, kData = 2 };
enum : uint8_t { kPing = 1, kPong = 2 };

struct __attribute__((packed)) AdvRoute { uint8_t dest, hops, next; };
struct __attribute__((packed)) Hello {
    uint8_t magic, type, src, n_heard, n_routes;
    uint8_t heard[kMaxNodes];                       // кого отправитель слышит сейчас
    AdvRoute routes[kMaxNodes];                     // до кого умеет доставить
};
struct __attribute__((packed)) Data {
    uint8_t magic, type, src, dst, next, ttl, hops, kind;
    uint32_t seq, sent_us;
};

struct Frame { uint8_t from; uint8_t len; uint8_t bytes[sizeof(Hello)]; };
QueueHandle_t frames;

struct Neighbor {
    bool used = false;
    uint8_t id = 0;
    uint32_t last_ms = 0;
    bool hears_me = false;
    uint8_t n_routes = 0;
    AdvRoute routes[kMaxNodes];
};
struct Route { bool valid = false; uint8_t dest = 0, next = 0, hops = 0; };
struct Peer {
    bool used = false;
    uint8_t id = 0;
    uint32_t sent = 0, received = 0, rtt_min = UINT32_MAX, rtt_max = 0;
    uint64_t rtt_sum = 0;
    uint8_t legs = 0;                               // радиопередач туда+обратно у последнего ответа
};

Neighbor neighbors[kMaxNodes];
Route table[kMaxNodes];
Peer peers[kMaxNodes];
bool blocked[256] = {};
uint8_t me = 0;
uint32_t seq = 0, forwarded = 0, no_route = 0;

void led(bool on) { digitalWrite(LED_PIN, on != (LED_ACTIVE_LOW != 0) ? HIGH : LOW); }

void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 2 || len > static_cast<int>(sizeof(Hello)) || data[0] != kMagic) return;
    Frame f;
    f.from = mac[5];                                // кто передал физически (последний прыжок)
    f.len = static_cast<uint8_t>(len);
    memcpy(f.bytes, data, len);
    xQueueSend(frames, &f, 0);
}

void sendRaw(const void* data, size_t len) {
    esp_now_send(kBroadcast, static_cast<const uint8_t*>(data), len);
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
Peer* findPeer(uint8_t id, bool create) {
    for (auto& p : peers) if (p.used && p.id == id) return &p;
    if (!create) return nullptr;
    for (auto& p : peers) if (!p.used) { p = Peer{}; p.used = true; p.id = id; return &p; }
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

// Пересчёт таблицы маршрутов по последним HELLO соседей.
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
            if (a.next == me) continue;             // маршрут соседа идёт через меня — не берём (против петель)
            offer(a.dest, n.id, a.hops + 1);
        }
    }
    // Печатаем изменения — по ним видно, как быстро сеть перестраивается.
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
    for (const auto& r : table) if (r.valid) findPeer(r.dest, true);
}

void sendHello(uint32_t now) {
    Hello h{};
    h.magic = kMagic; h.type = kHello; h.src = me;
    for (const auto& n : neighbors)
        if (alive(n, now) && h.n_heard < kMaxNodes) h.heard[h.n_heard++] = n.id;
    for (const auto& r : table)
        if (r.valid && h.n_routes < kMaxNodes) h.routes[h.n_routes++] = AdvRoute{r.dest, r.hops, r.next};
    sendRaw(&h, sizeof(h));
}

bool forward(Data& d) {
    const Route* r = findRoute(table, d.dst);
    if (!r) { ++no_route; return false; }
    d.next = r->next;
    ++d.hops;
    sendRaw(&d, sizeof(d));
    return true;
}

void handleHello(uint8_t from, const Hello& h, uint32_t now) {
    if (h.src != from) return;
    Neighbor* n = findNeighbor(from, true);
    if (!n) return;
    n->last_ms = now;
    n->hears_me = false;
    for (uint8_t i = 0; i < h.n_heard && i < kMaxNodes; ++i) if (h.heard[i] == me) n->hears_me = true;
    n->n_routes = h.n_routes > kMaxNodes ? kMaxNodes : h.n_routes;
    memcpy(n->routes, h.routes, n->n_routes * sizeof(AdvRoute));
    recompute(now);
}

void handleData(Data d) {
    if (d.next != me) return;
    if (d.dst != me) {                              // транзит — пересылаем дальше
        if (d.ttl == 0) return;
        --d.ttl;
        if (forward(d)) ++forwarded;
        return;
    }
    if (d.kind == kPing) {                          // нам пинг — отвечаем тем же seq и временем
        Data p = d;
        p.kind = kPong; p.src = me; p.dst = d.src; p.ttl = kMaxHops;
        forward(p);
    } else if (d.kind == kPong) {
        Peer* p = findPeer(d.src, true);
        if (!p) return;
        const uint32_t rtt = micros() - d.sent_us;
        ++p->received;
        p->rtt_sum += rtt;
        if (rtt < p->rtt_min) p->rtt_min = rtt;
        if (rtt > p->rtt_max) p->rtt_max = rtt;
        p->legs = d.hops;
        led(true);
    }
}

void pingAll() {
    for (auto& p : peers) {
        if (!p.used) continue;
        Data d{kMagic, kData, me, p.id, 0, kMaxHops, 0, kPing, ++seq, micros()};
        ++p.sent;                                   // считаем и пинги без маршрута — это тоже потеря
        forward(d);
    }
}

void report() {
    for (auto& p : peers) {
        if (!p.used) continue;
        const float loss = p.sent ? 100.0f * (p.sent > p.received ? p.sent - p.received : 0) / p.sent : 0;
        Serial.printf("TO %02X ", p.id);
        describe(findRoute(table, p.id));
        Serial.printf("  sent=%u recv=%u loss=%.0f%%", p.sent, p.received, loss);
        if (p.received)
            Serial.printf("  rtt_ms avg=%.2f max=%.2f  legs=%u",
                          p.rtt_sum / 1000.0 / p.received, p.rtt_max / 1000.0, p.legs);
        Serial.println();
        const uint8_t id = p.id;
        p = Peer{}; p.used = true; p.id = id;
    }
    Serial.printf("NODE %02X forwarded=%u no_route=%u\n", me, forwarded, no_route);
    forwarded = no_route = 0;
}

void printRoutes(uint32_t now) {
    Serial.printf("NODE %02X neighbors:", me);
    for (const auto& n : neighbors)
        if (n.used) Serial.printf(" %02X(%s%s)", n.id, alive(n, now) ? (n.hears_me ? "both-ways" : "one-way") : "silent",
                                  blocked[n.id] ? ",BLOCKED" : "");
    Serial.println();
    for (const auto& r : table)
        if (r.valid) { Serial.printf("  %02X: ", r.dest); describe(&r); Serial.printf(" hops=%u\n", r.hops); }
}

void handleCommand(const String& line, uint32_t now) {
    unsigned id = 0;
    if (sscanf(line.c_str(), "BLOCK %x", &id) == 1 && id < 256) {
        blocked[id] = true;
        Serial.printf("OK BLOCK %02X\n", id);
    } else if (sscanf(line.c_str(), "UNBLOCK %x", &id) == 1 && id < 256) {
        blocked[id] = false;
        Serial.printf("OK UNBLOCK %02X\n", id);
    } else if (line == "ROUTES") {
        printRoutes(now);
        return;
    } else {
        Serial.println("ERR use: BLOCK <id> | UNBLOCK <id> | ROUTES");
        return;
    }
    recompute(now);
}
}

void setup() {
    pinMode(LED_PIN, OUTPUT);
    led(false);
    Serial.begin(115200);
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

    uint8_t mac[6];
    WiFi.macAddress(mac);
    me = mac[5];
    Serial.printf("READY MESH-LAB-03 NODE %02X CH %u\n", me, kChannel);
}

void loop() {
    static uint32_t last_hello = 0, last_ping = 100, last_report = 0, last_check = 0, led_on = 0;
    static String line;
    const uint32_t now = millis();

    Frame f;
    while (xQueueReceive(frames, &f, 0) == pdTRUE) {
        if (blocked[f.from]) continue;              // «не слышим» заблокированного соседа
        if (f.bytes[1] == kHello && f.len == sizeof(Hello)) {
            Hello h; memcpy(&h, f.bytes, sizeof(h)); handleHello(f.from, h, now);
        } else if (f.bytes[1] == kData && f.len == sizeof(Data)) {
            Data d; memcpy(&d, f.bytes, sizeof(d)); handleData(d);
            if (d.kind == kPong && d.dst == me) led_on = now;
        }
    }
    if (now - last_check >= 100) { last_check = now; recompute(now); }   // таймауты соседей
    if (now - last_hello >= kHelloPeriodMs) { last_hello = now; sendHello(now); }
    if (now - last_ping >= kPingPeriodMs) { last_ping = now; pingAll(); }
    if (now - last_report >= kReportPeriodMs) { last_report = now; report(); }
    if (led_on && now - led_on > 20) { led(false); led_on = 0; }

    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n') { line.trim(); if (line.length()) handleCommand(line, now); line = ""; }
        else if (line.length() < 32) line += c;
    }
    delay(1);
}
