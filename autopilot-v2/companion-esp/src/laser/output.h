#pragma once
#include <Arduino.h>
#if defined(ESP8266)
#include <core_esp8266_waveform.h>
#endif
#include "protocol.h"

namespace laser_control {

#if defined(ESP8266)
// Exact unmodified ESP8266 waveform implementation from VLishchenko/melfield
inline bool stopOutput() {
    GPOC = (1UL << output_pin);
    digitalWrite(output_pin, LOW);
    GPOC = (1UL << output_pin);
    return digitalRead(output_pin) == LOW;
}
inline bool initializeOutput() {
    digitalWrite(output_pin, LOW);
    pinMode(output_pin, OUTPUT);
    return stopOutput();
}
inline bool startOutput(Config config) {
    if (!valid(config)) return false;
    const auto wave = waveform(config);
    return startWaveform(output_pin, wave.high_us, wave.low_us, wave.duration_us) != 0;
}
#else
// ESP32 hardware LEDC 1 kHz PWM driver (safe LOW default on boot & stop)
constexpr uint8_t kLedcChannel = 0;
constexpr uint32_t kLedcFreqHz = 1000;
constexpr uint8_t kLedcResBits = 8;

inline bool stopOutput() {
    ledcDetachPin(output_pin);
    pinMode(output_pin, OUTPUT);
    digitalWrite(output_pin, LOW);
    return digitalRead(output_pin) == LOW;
}
inline bool initializeOutput() {
    pinMode(output_pin, OUTPUT);
    digitalWrite(output_pin, LOW);
    ledcSetup(kLedcChannel, kLedcFreqHz, kLedcResBits);
    return stopOutput();
}
inline bool startOutput(Config config) {
    if (!valid(config)) return false;
    if (config.power == 100) {
        ledcDetachPin(output_pin);
        pinMode(output_pin, OUTPUT);
        digitalWrite(output_pin, HIGH);
    } else {
        ledcAttachPin(output_pin, kLedcChannel);
        const uint32_t duty = (config.power * 255U) / 100U;
        ledcWrite(kLedcChannel, duty);
    }
    return true;
}
#endif

}  // namespace laser_control
