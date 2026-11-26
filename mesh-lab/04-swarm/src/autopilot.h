// Автопилот разведчика: взлёт, висение, короткие наклоны, посадка — поверх ALTHOLD Betaflight.
//
// Betaflight в режиме ALTHOLD сам держит высоту по барометру. Газом мы задаём не тягу, а скорость:
// газ в «полосе зависания» — держать высоту, выше — подниматься, ниже — снижаться.
// Полоса вокруг ap_hover_throttle (1275): от 1220 до 1420 при alt_hold_deadband = 20%.
// Скорость: alt_hold_climb_rate = 10 → не быстрее 1 м/с при газе «до упора».
//
// Всё, что касается безопасности, решается здесь, на борту, а не на Маке:
//  - пилот выключил тумблер AUX3 → фаза ЗЕМЛЯ (стики пульта снова главные; газ у пилота в нуле);
//  - пропал меш → 3 с висим, потом садимся;
//  - ESTOP → дизарм (scout_fc.h);
//  - пределы: высота ≤ 2,5 м, наклон ≤ ±120 из ±500, наклон ≤ 1 с.
#pragma once
#include <Arduino.h>
#include "scout_fc.h"

namespace ap {

enum Phase : uint8_t { kGround = 0, kTakeoff, kHover, kNudge, kLand, kOff };
const char* const kPhaseName[] = {"GROUND", "TAKEOFF", "HOVER", "NUDGE", "LAND", "OFF"};

constexpr uint16_t kHoverThr = 1300;                // внутри полосы зависания (1220..1420) — держать высоту
constexpr uint16_t kClimbThr = 1600;                // ≈ +0,3 м/с
constexpr uint16_t kDescendThr = 1150;              // ≈ −0,3 м/с; ниже 1050 Betaflight считает «газ в нуле» — туда не идём
constexpr uint16_t kIdleThr = 1000;                 // на земле
constexpr int32_t kMaxAltCm = 250;
constexpr int16_t kMaxTilt = 120;                   // в ANGLE ≈ 13°
constexpr int16_t kMaxYaw = 200;
constexpr uint16_t kMaxNudgeMs = 1000;
constexpr uint32_t kLinkLossHoverMs = 3000;         // столько висим без меша, потом садимся
constexpr int32_t kLandedAltCm = 30;                // «у земли»
constexpr int16_t kLandedVarioCms = 15;             // «высота не меняется»
constexpr uint32_t kLandedHoldMs = 1500;
constexpr uint32_t kLandTimeoutMs = 20000;          // садимся дольше — всё равно дизарм

Phase phase = kOff;
int32_t target_alt = 0;
int16_t nudge_roll = 0, nudge_pitch = 0, nudge_yaw = 0;
uint32_t nudge_until = 0, phase_since = 0, landed_since = 0, link_lost_since = 0;

void setPhase(Phase p, uint32_t now) {
    if (p == phase) return;
    Serial.printf("AP %s -> %s (alt=%ld cm)\n", kPhaseName[phase], kPhaseName[p], static_cast<long>(fc::tm.alt_cm));
    phase = p;
    phase_since = now;
    landed_since = 0;
}

// Можно ли управлять: связь с ПК есть, пилот включил тумблер, дрон заармлен.
bool canFly(uint32_t now) { return fc::alive(now) && fc::overrideSwitchOn() && fc::tm.armed; }

// Команды со станции. Возвращают true, если команда принята.
bool takeoff(int32_t alt_cm, uint32_t now) {
    if (!canFly(now) || (phase != kGround && phase != kHover)) return false;
    target_alt = constrain(alt_cm, 50, kMaxAltCm);
    setPhase(kTakeoff, now);
    return true;
}
bool hover(uint32_t now) {
    if (!canFly(now) || phase == kGround || phase == kOff) return false;
    setPhase(kHover, now);
    return true;
}
bool nudge(int16_t roll, int16_t pitch, int16_t yaw, uint16_t ms, uint32_t now) {
    if (!canFly(now) || (phase != kHover && phase != kNudge)) return false;
    nudge_roll = constrain(roll, -kMaxTilt, kMaxTilt);
    nudge_pitch = constrain(pitch, -kMaxTilt, kMaxTilt);
    nudge_yaw = constrain(yaw, -kMaxYaw, kMaxYaw);
    nudge_until = now + min<uint16_t>(ms, kMaxNudgeMs);
    setPhase(kNudge, now);
    return true;
}
bool land(uint32_t now) {
    if (!canFly(now) || phase == kGround || phase == kOff) return false;
    setPhase(kLand, now);
    return true;
}

// Вызывается каждые 20 мс. mesh_ok — есть маршрут до шлюза.
void tick(uint32_t now, bool mesh_ok) {
    // Тумблер выключен / не заармлены / нет связи с ПК — мы ничем не управляем.
    if (!fc::alive(now) || !fc::overrideSwitchOn()) setPhase(kOff, now);
    else if (!fc::tm.armed) setPhase(kGround, now);
    else if (phase == kOff) setPhase(kGround, now);

    // Потеря меша в воздухе: висим kLinkLossHoverMs, потом садимся. Решение на борту.
    if (!mesh_ok) {
        if (!link_lost_since) link_lost_since = now;
        if ((phase == kTakeoff || phase == kNudge) ) setPhase(kHover, now);
        if (phase == kHover && now - link_lost_since > kLinkLossHoverMs) {
            Serial.println("AP mesh lost -> LAND");
            setPhase(kLand, now);
        }
    } else {
        link_lost_since = 0;
    }

    fc::Sticks s;                                   // по умолчанию: стики в центре, газ в нуле
    switch (phase) {
    case kOff:
    case kGround:
        s.throttle = kIdleThr;
        break;
    case kTakeoff:
        s.throttle = kClimbThr;
        if (fc::tm.alt_cm >= target_alt || fc::tm.alt_cm >= kMaxAltCm) setPhase(kHover, now);
        break;
    case kHover:
        s.throttle = fc::tm.alt_cm > kMaxAltCm ? kDescendThr : kHoverThr;
        break;
    case kNudge:
        s.throttle = kHoverThr;
        s.roll = 1500 + nudge_roll;
        s.pitch = 1500 + nudge_pitch;
        s.yaw = 1500 + nudge_yaw;
        if (static_cast<int32_t>(now - nudge_until) >= 0) setPhase(kHover, now);
        break;
    case kLand: {
        s.throttle = kDescendThr;
        const bool low = fc::tm.alt_cm < kLandedAltCm && abs(fc::tm.vario_cms) < kLandedVarioCms;
        if (low) { if (!landed_since) landed_since = now; } else landed_since = 0;
        if ((landed_since && now - landed_since > kLandedHoldMs) || now - phase_since > kLandTimeoutMs) {
            Serial.println("AP landed -> disarm");
            fc::estop();                            // дизарм; повторный арм — после RESUME со станции
            setPhase(kGround, now);
        }
        break;
    }
    }
    fc::out = s;
}

}  // namespace ap
