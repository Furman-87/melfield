#pragma once
#include <Arduino.h>
#include <core_esp8266_waveform.h>
#include "protocol.h"

namespace laser_control {
inline bool stopOutput() {
    // Clear before waiting for NMI teardown and again afterwards. A pending
    // NMI may still service an edge; independent 24 V cutoff remains essential.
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
}
