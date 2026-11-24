// Шаг 2: прямой путь против пути через ретранслятор.
//
// Конечный узел (ESP32-CAM) пингует другой конечный узел двумя потоками:
//   DIRECT     — пакет адресован сразу конечному узлу;
//   VIA-RELAY  — пакет адресован ретранслятору, тот пересылает дальше (туда и обратно).
// Ретранслятор (WROVER, сборка с -DROLE_RELAY=1) пересылает всё, что адресовано ему.
//
// Все пакеты идут broadcast-ом; «кому дальше» записано в поле next. У broadcast в
// ESP-NOW нет повторов на уровне радио, поэтому потери видны как есть.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#ifndef ROLE_RELAY
#define ROLE_RELAY 0
#endif

namespace {
constexpr uint8_t kChannel = 1;
constexpr uint32_t kPingPeriodMs = 100;          // на каждый поток
constexpr uint32_t kReportPeriodMs = 5000;
constexpr int kLed = ROLE_RELAY ? 2 : 33;        // WROVER: синий на GPIO2; CAM: красный на GPIO33
constexpr bool kLedActiveLow = !ROLE_RELAY;
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum : uint8_t { kPing = 1, kPong = 2 };
enum : uint8_t { kEndpoint = 1, kRelay = 2 };    // значения поля next
enum : uint8_t { kDirect = 0, kViaRelay = 1 };   // поток
constexpr uint8_t kMagic = 0x4E;                  // 'N' — отличаем от пакетов шага 1

struct __attribute__((packed)) Msg {
    uint8_t magic;
    uint8_t type;
    uint8_t stream;
    uint8_t next;                                 // кому этот пакет: конечному узлу или ретранслятору
    uint8_t hops;                                 // сколько раз пакет пересылали
    uint8_t owner[6];                             // кто отправил PING (PONG несёт тот же owner)
    uint32_t seq;
    uint32_t sent_us;                             // время отправки PING по часам owner
};

struct Event { Msg msg; };
QueueHandle_t events;
uint8_t my_mac[6];

struct Stats {
    uint32_t sent = 0, received = 0, rtt_min = UINT32_MAX, rtt_max = 0;
    uint64_t rtt_sum = 0;
    uint8_t hops = 0;
} stats[2];
uint32_t answered = 0, forwarded = 0, seq = 0;

void led(bool on) { digitalWrite(kLed, on != kLedActiveLow ? HIGH : LOW); }

void onReceive(const uint8_t*, const uint8_t* data, int len) {
    if (len != sizeof(Msg)) return;
    Event e;
    memcpy(&e.msg, data, sizeof(Msg));
    if (e.msg.magic != kMagic) return;
    xQueueSend(events, &e, 0);
}

void send(const Msg& m) {
    esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&m), sizeof(m));
}

bool mine(const Msg& m) { return memcmp(m.owner, my_mac, 6) == 0; }

void handleRelay(Msg m) {
    if (m.next != kRelay) return;
    m.next = kEndpoint;
    ++m.hops;
    send(m);
    ++forwarded;
}

void handleEndpoint(Msg m) {
    if (m.next != kEndpoint) return;
    if (m.type == kPing && !mine(m)) {            // чужой пинг — отвечаем тем же путём
        m.type = kPong;
        m.next = m.stream == kViaRelay ? kRelay : kEndpoint;
        send(m);
        ++answered;
    } else if (m.type == kPong && mine(m) && m.stream <= kViaRelay) {
        Stats& s = stats[m.stream];
        const uint32_t rtt = micros() - m.sent_us;
        ++s.received;
        s.rtt_sum += rtt;
        if (rtt < s.rtt_min) s.rtt_min = rtt;
        if (rtt > s.rtt_max) s.rtt_max = rtt;
        s.hops = m.hops;
    }
}

void printStream(const char* name, Stats& s) {
    const float loss = s.sent ? 100.0f * (s.sent > s.received ? s.sent - s.received : 0) / s.sent : 0;
    Serial.printf("%-9s sent=%u recv=%u loss=%.1f%%", name, s.sent, s.received, loss);
    if (s.received)
        Serial.printf("  rtt_ms min=%.2f avg=%.2f max=%.2f  relayed=%u",
                      s.rtt_min / 1000.0, s.rtt_sum / 1000.0 / s.received, s.rtt_max / 1000.0, s.hops);
    Serial.println();
    s = Stats{};
}

void report() {
    if (ROLE_RELAY) {
        Serial.printf("RELAY forwarded=%u\n", forwarded);
    } else {
        printStream("DIRECT", stats[kDirect]);
        printStream("VIA-RELAY", stats[kViaRelay]);
        Serial.printf("answered=%u\n", answered);
    }
    forwarded = answered = 0;
}

void ping(uint8_t stream) {
    Msg m{};
    m.magic = kMagic;
    m.type = kPing;
    m.stream = stream;
    m.next = stream == kViaRelay ? kRelay : kEndpoint;
    memcpy(m.owner, my_mac, 6);
    m.seq = ++seq;
    m.sent_us = micros();
    send(m);
    ++stats[stream].sent;
}
}

void setup() {
    pinMode(kLed, OUTPUT);
    led(false);
    Serial.begin(115200);
    events = xQueueCreate(32, sizeof(Event));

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

    WiFi.macAddress(my_mac);
    Serial.printf("READY MESH-LAB-02 %s MAC %02X:%02X:%02X:%02X:%02X:%02X CH %u\n",
                  ROLE_RELAY ? "RELAY" : "ENDPOINT",
                  my_mac[0], my_mac[1], my_mac[2], my_mac[3], my_mac[4], my_mac[5], kChannel);
}

void loop() {
    static uint32_t last_direct = 0, last_relay = 50, last_report = 0, led_on = 0;
    const uint32_t now = millis();

    if (!ROLE_RELAY) {                             // два потока со сдвигом 50 мс, чтобы не сталкивались
        if (now - last_direct >= kPingPeriodMs) { last_direct = now; ping(kDirect); }
        if (now - last_relay >= kPingPeriodMs) { last_relay = now; ping(kViaRelay); }
    }

    Event e;
    while (xQueueReceive(events, &e, 0) == pdTRUE) {
        if (ROLE_RELAY) handleRelay(e.msg); else handleEndpoint(e.msg);
        if (ROLE_RELAY ? e.msg.next == kRelay : (e.msg.type == kPong && mine(e.msg))) {
            led(true);
            led_on = now;
        }
    }
    if (led_on && now - led_on > 20) { led(false); led_on = 0; }

    if (now - last_report >= kReportPeriodMs) {
        last_report = now;
        report();
    }
    delay(1);
}
