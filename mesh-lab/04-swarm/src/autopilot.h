// Автопилот разведчика: взлёт, висение, короткие наклоны, посадка — поверх ALTHOLD Betaflight.
//
// Betaflight в режиме ALTHOLD сам держит высоту по барометру. Газом мы задаём не тягу, а скорость:
// газ в «полосе зависания» — держать высоту, выше — подниматься, ниже — снижаться.
// Полоса вокруг ap_hover_throttle (1275): от 1220 до 1420 при alt_hold_deadband = 20%.
// Скорость: alt_hold_climb_rate = 10 → не быстрее 1 м/с при газе «до упора».
//
// Всё, что касается безопасности, решается здесь, на борту, а не на Маке:
//  - пилот выключил тумблер AUX3 → фаза ЗЕМЛЯ (стики пульта снова главные; газ у пилота в нуле);
//  - пропал меш дольше 1 с → висим; дольше 3 с → садимся;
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
constexpr uint32_t kMeshGraceMs = 1000;             // обрыв меша короче — не считаем потерей связи
constexpr uint32_t kLinkLossHoverMs = 3000;         // столько без меша (от начала обрыва) — и садимся
constexpr int32_t kLandedAltCm = 30;                // «у земли»
constexpr int16_t kLandedVarioCms = 15;             // «высота не меняется»
constexpr uint32_t kLandedHoldMs = 1500;
constexpr uint32_t kLandTimeoutMs = 20000;          // садимся дольше — всё равно дизарм

// Газ зависания, измеренный в полёте: среднее по моторам, пока висим ровно (|vario| < 20 см/с,
// в фазе HOVER дольше 1,5 с). Сбрасывается на каждом взлёте. По нему уточняем ap_hover_throttle.
constexpr uint32_t kHoverSettleMs = 1500;
constexpr int16_t kHoverStillCms = 20;
uint32_t hover_sum = 0, hover_n = 0;
uint16_t hoverMotor() { return hover_n ? static_cast<uint16_t>(hover_sum / hover_n) : 0; }

Phase phase = kOff;
int32_t target_alt = 0;
int16_t nudge_roll = 0, nudge_pitch = 0, nudge_yaw = 0;
uint32_t nudge_until = 0, phase_since = 0, landed_since = 0, link_lost_since = 0;

void setPhase(Phase p, uint32_t now) {
    if (p == phase) return;
    Serial.printf("AP %s -> %s (alt=%ld cm, motors=%u, hover motors=%u n=%lu)\n", kPhaseName[phase], kPhaseName[p],
                  static_cast<long>(fc::tm.alt_cm), fc::tm.motor_avg, hoverMotor(), static_cast<unsigned long>(hover_n));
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
    if (phase == kGround) hover_sum = hover_n = 0;  // новый полёт — меряем заново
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
        // Короткие обрывы маршрута (доли секунды — помехи пульта на 2,4 ГГц) пропускаем: телеметрия при них
        // идёт, а взлёт или наклон, прерванный на полпути, только сбивает с толку.
        const uint32_t lost_ms = now - link_lost_since;
        if (lost_ms > kMeshGraceMs && (phase == kTakeoff || phase == kNudge)) {
            Serial.println("AP mesh lost -> HOVER");
            setPhase(kHover, now);
        }
        if (phase == kHover && lost_ms > kLinkLossHoverMs) {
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
        if (now - phase_since > kHoverSettleMs && abs(fc::tm.vario_cms) < kHoverStillCms && fc::tm.motor_avg) {
            static uint32_t last_sample = 0;        // ~ раз в 100 мс, чтобы не считать одно и то же значение много раз
            if (now - last_sample >= 100) { last_sample = now; hover_sum += fc::tm.motor_avg; ++hover_n; }
        }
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
