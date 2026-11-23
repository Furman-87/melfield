#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "output.h"
#include "protocol.h"

RF_MODE(RF_DISABLED);
static_assert(D5 == laser_control::output_pin, "Wrong NodeMCU pin mapping");
static_assert(F_CPU == 80000000L, "Finite waveform assumes 80 MHz");

namespace {
using namespace laser_control;
Frame input_frame{};
State state = State::Idle;
Config configuration{};
bool ready = false;
std::uint32_t armed_ms = 0;
std::uint32_t started_us = 0;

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
void arm(Config requested) {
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
}
void setup() {
    ready = laser_control::initializeOutput();
    WiFi.persistent(false);
    WiFi.mode(WIFI_OFF);
    WiFi.forceSleepBegin();
    Serial.begin(115200);
    Serial.println(ready ? "READY RIY-ESP8266-LASERCONTROL 2" : "ERR OUTPUT");
}
void loop() {
    refresh();
    for (unsigned i = 0; i < 64 && Serial.available() > 0; ++i) {
        const auto result = laser_control::feed(input_frame, static_cast<char>(Serial.read()));
        input_frame = result.next;
        if (result.abort) { if (stop()) Serial.println("ERR INPUT"); }
        else if (result.complete) { refresh(); dispatch(result.request); }
    }
    delay(1);
}
