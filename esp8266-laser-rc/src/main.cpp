// ESP8266 Laser Control V2 (Андрей) + выстрел с пульта через Betaflight MSP.
// USB-протокол Андрея (PING/STATUS/STOP/ARM/PULSE) не изменён.
#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <SoftwareSerial.h>
#include "output.h"
#include "protocol.h"
#include "rc_link.h"

#ifndef RC_LOG
#define RC_LOG 0
#endif

RF_MODE(RF_DISABLED);
static_assert(D5 == laser_control::output_pin, "Wrong NodeMCU pin mapping");
static_assert(F_CPU == 80000000L, "Finite waveform assumes 80 MHz");

namespace {
using namespace laser_control;
Frame input_frame{};
State state = State::Idle;
laser_control::Config configuration{};
bool ready = false;
std::uint32_t armed_ms = 0;
std::uint32_t started_us = 0;

// --- пульт ---
constexpr int fc_rx_pin = D7;   // GPIO13 ← T1 полётного контроллера
constexpr int fc_tx_pin = D6;   // GPIO12 → R1 полётного контроллера
SoftwareSerial fc;
rc::Parser parser;
bool rc_have_frame = false;     // был хоть один целый кадр
bool rc_link = false;
// Выстрел разрешён, только если «огонь» был виден ВЫКЛЮЧЕННЫМ при ВКЛЮЧЁННОМ «разрешён».
// Failsafe Betaflight сбрасывает оба тумблера в 1000 одновременно, а при возврате связи
// оба сразу становятся 2000 — такой «фронт» выстрелом не считается.
bool rc_fire_ready = false;
bool rc_pulse = false;          // текущий импульс запущен с пульта
bool rc_has_shot = false;
std::uint32_t rc_last_frame_ms = 0, rc_last_request_ms = 0, rc_last_end_ms = 0;

void rcLog(const char* text) {
    if (RC_LOG) Serial.println(text);
}

bool stop() {
    state = State::Idle;
    configuration = {};
    const bool stopped = stopOutput();
    ready = ready && stopped;
    if (!stopped) Serial.println("ERR OUTPUT");
    return stopped;
}
void refresh() {
    if (state == State::Active && std::uint32_t(micros() - started_us) >= configuration.duration_ms * 1000U) {
        if (stop()) Serial.println("PULSE DONE GPIO14=LOW ARMED=NO");
    } else if (expireArm(state, std::uint32_t(millis() - armed_ms)) != state) {
        stop();
    }
}
void reportStatus() {
    if (state == State::Active) Serial.println("STATUS ESP8266_LASERCONTROL GPIO14=PWM ARMED=NO");
    else if (state == State::Armed) Serial.println("STATUS ESP8266_LASERCONTROL GPIO14=LOW ARMED=YES");
    else Serial.println("STATUS ESP8266_LASERCONTROL GPIO14=LOW ARMED=NO");
}
void reportConfig(const char* prefix) {
    Serial.printf("%s PWM=1000HZ DUTY=%uPCT LIMIT=%uMS\n", prefix,
                  configuration.power, configuration.duration_ms);
}
void arm(laser_control::Config requested) {
    if (!stopOutput()) {
        stop();
        ready = false;
        Serial.println("ERR OUTPUT");
        return;
    }
    configuration = requested;
    armed_ms = millis();
    reportConfig("ARMED");
}
void beginBurst() {
    started_us = micros();
    if (!startOutput(configuration)) {
        stop();
        ready = false;
        Serial.println("ERR OUTPUT");
    } else reportConfig("PULSE STARTED");
}
void dispatch(Request request) {
    if (!ready) {
        stop();
        Serial.println("ERR OUTPUT");
        return;
    }
    const auto next = decide(state, request.command);
    state = next.state;
    switch (next.action) {
        case Action::Pong: Serial.println("PONG"); break;
        case Action::Status: reportStatus(); break;
        case Action::Stop: if (stop()) Serial.println("STOPPED GPIO14=LOW ARMED=NO"); break;
        case Action::Arm: arm(request.config); break;
        case Action::Start: beginBurst(); break;
        case Action::Busy: Serial.println("ERR BUSY"); break;
        case Action::Unarmed: if (stop()) Serial.println("ERR UNARMED"); break;
        default: if (stop()) Serial.println("ERR UNSUPPORTED");
    }
}

// Выстрел с пульта: тот же путь, что ARM + PULSE по USB.
void rcShoot(unsigned power) {
    laser_control::Config config{power, rc::shot_ms};
    if (!valid(config)) return;
    auto next = decide(state, Command::Arm);
    if (next.action != Action::Arm) return;
    state = next.state;
    arm(config);
    if (!ready || state != State::Armed) return;
    next = decide(state, Command::Pulse);
    if (next.action != Action::Start) return;
    state = next.state;
    beginBurst();
    rc_pulse = state == State::Active;
    if (RC_LOG && rc_pulse) Serial.printf("RC SHOT POWER=%u\n", power);
}

void rcPoll(std::uint32_t now) {
    if (now - rc_last_request_ms >= rc::request_period_ms) {
        rc_last_request_ms = now;
        const auto request = rc::rcRequest();
        fc.write(request.bytes, sizeof(request.bytes));
    }
    for (unsigned i = 0; i < 128 && fc.available() > 0; ++i) {
        if (parser.feed(static_cast<std::uint8_t>(fc.read()))) {
            rc_have_frame = true;
            rc_last_frame_ms = now;
        }
    }
}

void rcUpdate(std::uint32_t now) {
    // Импульс с пульта закончился (по таймеру или STOP) — запоминаем время для паузы.
    if (rc_pulse && state != State::Active) {
        rc_pulse = false;
        rc_has_shot = true;
        rc_last_end_ms = now;
    }

    const bool link = rc_have_frame && now - rc_last_frame_ms < rc::link_timeout_ms;
    if (link != rc_link) {
        rc_link = link;
        rcLog(link ? "RC LINK UP" : "RC LINK LOST");
    }
    if (!link) {
        rc_fire_ready = false;                     // после возврата связи — сначала отпустить «огонь»
        if (rc_pulse && state == State::Active && stop()) rcLog("RC STOP LINK");
        return;
    }

    const bool enable = parser.channels[rc::ch_enable] > rc::switch_high_us;
    const bool fire = parser.channels[rc::ch_fire] > rc::switch_high_us;

    if (!enable) {
        rc_fire_ready = false;
        if (rc_pulse && state == State::Active && stop()) rcLog("RC STOP DISABLED");
        return;
    }
    if (!fire) {
        rc_fire_ready = true;                      // «огонь» отпущен при включённом «разрешён»
        return;
    }
    // «огонь» нажат: одно нажатие — максимум один выстрел. Нажатие во время паузы
    // сгорает, а не откладывается до её конца.
    const bool cooled = !rc_has_shot || now - rc_last_end_ms >= rc::cooldown_ms;
    const bool shoot = rc_fire_ready && ready && state == State::Idle && cooled;
    if (rc_fire_ready && !shoot) rcLog("RC FIRE IGNORED");
    rc_fire_ready = false;
    if (shoot) rcShoot(rc::powerFromUs(parser.channels[rc::ch_power]));
}
}

void setup() {
    ready = laser_control::initializeOutput();
    WiFi.persistent(false);
    WiFi.mode(WIFI_OFF);
    WiFi.forceSleepBegin();
    Serial.begin(115200);
    fc.begin(57600, SWSERIAL_8N1, fc_rx_pin, fc_tx_pin, false, 128);
    Serial.println(ready ? "READY RIY-ESP8266-LASERCONTROL 2" : "ERR OUTPUT");
}
void loop() {
    refresh();
    const std::uint32_t now = millis();
    rcPoll(now);
    rcUpdate(now);
    for (unsigned i = 0; i < 64 && Serial.available() > 0; ++i) {
        const auto result = laser_control::feed(input_frame, static_cast<char>(Serial.read()));
        input_frame = result.next;
        if (result.abort) { if (stop()) Serial.println("ERR INPUT"); }
        else if (result.complete) { refresh(); dispatch(result.request); }
    }
    delay(1);
}
