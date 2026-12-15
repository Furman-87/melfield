// Laser safety interlock & pulse manager for Melfield Autopilot v2.
// Compatible with VLishchenko/melfield 04-swarm laser protocol, upgraded with:
//   - Hard altitude window interlock [35..250 cm] when armed
//   - Tight tilt interlock (<= 10 deg) AND FC MF_FLAG_SETTLED lock (pos err <= 5 cm, vel <= 8 cm/s)
//   - Instant pulse cut if any interlock trips mid-shot, deadman expires, or ESTOP arrives.
#pragma once
#include <Arduino.h>
#include "laser/output.h"

namespace lz {

constexpr uint16_t kMaxShotMs = 1000;
constexpr uint32_t kCooldownMs = 1000;

bool output_ok = false;
bool enabled = false;
bool active = false;
uint32_t shot_end = 0, cooldown_until = 0;
uint16_t shots = 0;

void begin() { output_ok = laser_control::initializeOutput(); }

void stopPulse(uint32_t now) {
    laser_control::stopOutput();
    if (active) {
        active = false;
        cooldown_until = now + kCooldownMs;
    }
}

void safe(const char* why) {
    const bool was = enabled || active;
    stopPulse(millis());
    enabled = false;
    if (was) Serial.printf("LASER SAFE (%s)\n", why);
}

bool enable(bool link_ok) {
    if (!output_ok || !link_ok) return false;
    if (!enabled) Serial.println("LASER ENABLED");
    enabled = true;
    return true;
}

bool fire(unsigned power, unsigned ms, bool link_ok, const char* blocked, uint32_t now) {
    if (blocked) {
        Serial.printf("LASER FIRE refused: %s\n", blocked);
        return false;
    }
    if (!enabled || !link_ok || active || static_cast<int32_t>(now - cooldown_until) < 0) {
        return false;
    }
    const laser_control::Config c{power, ms};
    if (!laser_control::valid(c) || ms > kMaxShotMs) return false;
    if (!laser_control::startOutput(c)) {
        laser_control::stopOutput();
        return false;
    }
    active = true;
    shot_end = now + ms;
    ++shots;
    Serial.printf("LASER FIRE #%u power=%u%% %u ms\n", shots, power, ms);
    return true;
}

void tick(uint32_t now, bool link_ok, const char* blocked) {
    if ((enabled || active) && !link_ok) safe("deadman / link lost");
    if (active && blocked) {
        Serial.printf("LASER pulse cut: %s\n", blocked);
        stopPulse(now);
    }
    if (active && static_cast<int32_t>(now - shot_end) >= 0) {
        stopPulse(now);
    }
}

}  // namespace lz
