// Шаг 1: пинг по ESP-NOW между двумя ESP32.
// Каждый узел 10 раз в секунду рассылает PING (broadcast) и отвечает PONG (unicast)
// на чужие пинги. Раз в 5 секунд печатает: отправлено, получено, потери, задержку.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

namespace {
constexpr uint8_t kChannel = 1;                 // все узлы на одном канале Wi-Fi
constexpr uint32_t kPingPeriodMs = 100;
constexpr uint32_t kReportPeriodMs = 5000;
constexpr int kLed = 33;                        // красный светодиод ESP32-CAM, горит при LOW
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum : uint8_t { kPing = 1, kPong = 2 };
struct __attribute__((packed)) Msg {
    uint8_t magic;                               // отсекаем чужие ESP-NOW пакеты
    uint8_t type;
    uint32_t seq;
    uint32_t sent_us;                            // время отправки PING по часам отправителя
};
constexpr uint8_t kMagic = 0x4D;                 // 'M'

struct Event { uint8_t mac[6]; Msg msg; };
QueueHandle_t events;

// Статистика за текущее окно отчёта
uint32_t seq = 0, sent = 0, received = 0, answered = 0;
uint32_t rtt_min = UINT32_MAX, rtt_max = 0;
uint64_t rtt_sum = 0;
uint8_t last_peer[6] = {};
bool have_peer = false;

// Колбэк вызывается из задачи Wi-Fi: только кладём пакет в очередь.
void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
    if (len != sizeof(Msg)) return;
    Event e;
    memcpy(e.mac, mac, 6);
    memcpy(&e.msg, data, sizeof(Msg));
    if (e.msg.magic != kMagic) return;
    xQueueSend(events, &e, 0);
}

void ensurePeer(const uint8_t* mac) {
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;                            // текущий канал
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

void printMac(const uint8_t* mac) {
    Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void handle(const Event& e) {
    if (e.msg.type == kPing) {                   // чужой пинг — отвечаем тем же seq и временем
        ensurePeer(e.mac);
        Msg pong = e.msg;
        pong.type = kPong;
        esp_now_send(e.mac, reinterpret_cast<const uint8_t*>(&pong), sizeof(pong));
        ++answered;
    } else if (e.msg.type == kPong) {            // ответ на наш пинг — считаем задержку
        const uint32_t rtt = micros() - e.msg.sent_us;
        ++received;
        rtt_sum += rtt;
        if (rtt < rtt_min) rtt_min = rtt;
        if (rtt > rtt_max) rtt_max = rtt;
        memcpy(last_peer, e.mac, 6);
        have_peer = true;
        digitalWrite(kLed, LOW);                 // короткая вспышка на каждый ответ
    }
}

void report() {
    Serial.print("PEER ");
    if (have_peer) printMac(last_peer); else Serial.print("-");
    const float loss = sent ? 100.0f * (sent > received ? sent - received : 0) / sent : 0;
    Serial.printf("  sent=%u recv=%u loss=%.1f%%", sent, received, loss);
    if (received)
        Serial.printf("  rtt_ms min=%.2f avg=%.2f max=%.2f",
                      rtt_min / 1000.0, rtt_sum / 1000.0 / received, rtt_max / 1000.0);
    Serial.printf("  answered=%u\n", answered);
    sent = received = answered = 0;
    rtt_min = UINT32_MAX; rtt_max = 0; rtt_sum = 0;
}
}

void setup() {
    pinMode(kLed, OUTPUT);
    digitalWrite(kLed, HIGH);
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
    ensurePeer(kBroadcast);

    uint8_t mac[6];
    WiFi.macAddress(mac);
    Serial.print("READY MESH-LAB-01 MAC ");
    printMac(mac);
    Serial.printf(" CH %u\n", kChannel);
}

void loop() {
    static uint32_t last_ping = 0, last_report = 0, led_on = 0;
    const uint32_t now = millis();

    if (now - last_ping >= kPingPeriodMs) {
        last_ping = now;
        const Msg ping{kMagic, kPing, ++seq, micros()};
        if (esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&ping), sizeof(ping)) == ESP_OK)
            ++sent;
    }

    Event e;
    while (xQueueReceive(events, &e, 0) == pdTRUE) {
        handle(e);
        if (e.msg.type == kPong) led_on = now;
    }
    if (led_on && now - led_on > 20) { digitalWrite(kLed, HIGH); led_on = 0; }

    if (now - last_report >= kReportPeriodMs) {
        last_report = now;
        report();
    }
    delay(1);
}
