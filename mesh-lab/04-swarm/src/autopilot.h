// Автопилот разведчика: взлёт, висение, короткие наклоны, посадка — поверх ALTHOLD Betaflight.
//
// Betaflight в режиме ALTHOLD сам держит высоту по барометру. Газом мы задаём не тягу, а скорость:
// газ в «полосе зависания» — держать высоту, выше — подниматься, ниже — снижаться.
// Полоса вокруг ap_hover_throttle (1275): от 1220 до 1420 при alt_hold_deadband = 20%.
// Скорость: alt_hold_climb_rate = 10 → не быстрее 1 м/с при газе «до упора».
//
// Высоты считаем ОТ ТОЧКИ ВЗЛЁТА: base_alt — показание барометра в момент команды ВЗЛЁТ с земли.
// Ноль барометра Betaflight ставит при арме, и он уплывает (дрон переставили со стола на пол, плата
// нагрелась, поток от винтов) — в первом полёте 2026-11-27 из-за этого дрон взлетел на 2 м вместо 0,5.
//
// Всё, что касается безопасности, решается здесь, на борту, а не на Маке:
//  - пилот выключил тумблер AUX3 → фаза ЗЕМЛЯ (стики пульта снова главные; газ у пилота в нуле);
//  - пропал меш дольше 1 с → висим; дольше 3 с → садимся;
//  - ESTOP → дизарм (scout_fc.h);
//  - оценка вертикальной скорости > 3 м/с дольше 0,2 с → дизарм (оценке нельзя верить);
//  - пределы: высота ≤ 2,5 м, наклон ≤ ±120 из ±500, наклон ≤ 1 с (+ столько же торможение).
#pragma once
#include <Arduino.h>
#include "scout_fc.h"

namespace ap {

enum Phase : uint8_t { kGround = 0, kTakeoff, kHover, kNudge, kLand, kOff };
const char* const kPhaseName[] = {"GROUND", "TAKEOFF", "HOVER", "NUDGE", "LAND", "OFF"};

constexpr uint16_t kHoverThr = 1300;                // внутри полосы зависания (1220..1420) — держать высоту
constexpr uint16_t kClimbThr = 1520;                // ≈ +0,2 м/с по расчёту; в первом полёте 1600 дали ~1,7 м/с
constexpr uint16_t kDescendThr = 1150;              // ≈ −0,3 м/с; ниже 1050 Betaflight считает «газ в нуле» — туда не идём
constexpr uint16_t kIdleThr = 1000;                 // на земле
constexpr int32_t kMaxAltCm = 250;
constexpr int16_t kMaxTilt = 120;                   // в ANGLE ≈ 13°
constexpr int16_t kMaxYaw = 200;
constexpr uint16_t kMaxNudgeMs = 1000;
constexpr uint32_t kMeshGraceMs = 1000;             // обрыв меша короче — не считаем потерей связи
constexpr uint32_t kLinkLossHoverMs = 3000;         // столько без меша (от начала обрыва) — и садимся
constexpr int16_t kClimbTooFastCms = 60;            // поднимаемся быстрее — сразу висеть
constexpr uint32_t kTooFastHoldMs = 200;            // ...если это держится дольше (не один выброс барометра)
// Оценка высоты сошла с ума (поток от винтов на барометр): Betaflight по ней гонит газ, дрон не удержать.
// Во втором полёте 2026-11-27 оценка показывала −6 м/с, пока дрон на деле поднимался. Лучше упасть сразу.
constexpr int16_t kInsaneVarioCms = 300;
constexpr uint32_t kInsaneHoldMs = 200;
constexpr uint32_t kTakeoffBaseMs = 2000;           // взлёт не дольше 2 с + 40 мс на каждый сантиметр
constexpr uint32_t kTakeoffPerCmMs = 40;
constexpr int32_t kLandedAltCm = 30;                // «у земли» (от точки взлёта)
constexpr int16_t kLandedVarioCms = 15;             // «высота не меняется»
constexpr uint32_t kLandedHoldMs = 1500;
constexpr uint32_t kLandTimeoutMs = 20000;          // садимся дольше — всё равно дизарм

// Газ зависания, измеренный в полёте: среднее по моторам, пока висим ровно (|vario| < 20 см/с,
// в фазе HOVER дольше 1,5 с). Сбрасывается на каждом взлёте. По нему уточняем ap_hover_throttle.
constexpr uint32_t kHoverSettleMs = 1500;
constexpr int16_t kHoverStillCms = 20;
uint32_t hover_sum = 0, hover_n = 0;
uint16_t hoverMotor() { return hover_n ? static_cast<uint16_t>(hover_sum / hover_n) : 0; }

// ----- Управление без пульта: арм с Мака и «мёртвый выключатель» -----
// Страница станции, пока открыта, шлёт дрону HB 10 раз в секунду. Нет HB дольше kDeadmanMs —
// дизарм: закрылась вкладка, уснул Мак, пропал USB шлюза, меш, станция — неважно что.
// Газ на земле (проверка барометра) подаётся только пока в HB стоит флаг «газ» (кнопка зажата).
constexpr uint32_t kDeadmanMs = 700;
constexpr uint16_t kGroundGasThr = 1120;            // моторы ~300–350 из 2047 в тестах; взлёт начинался с ~400–600
constexpr uint32_t kArmTimeoutMs = 1500;            // Betaflight не заармился за это время — отказ
bool want_arm = false, hb_gas = false;
uint32_t last_hb = 0, arm_asked = 0;
bool hbFresh(uint32_t now) { return last_hb && now - last_hb < kDeadmanMs; }

Phase phase = kOff;
int32_t target_alt = 0;                             // от точки взлёта
int32_t base_alt = 0;                               // барометр в момент взлёта с земли
uint32_t fast_since = 0, insane_since = 0;
int32_t rel() { return fc::tm.alt_cm - base_alt; }  // высота над точкой взлёта
int16_t nudge_roll = 0, nudge_pitch = 0, nudge_yaw = 0;
uint32_t nudge_brake_at = 0, nudge_until = 0, phase_since = 0, landed_since = 0, link_lost_since = 0;

void setPhase(Phase p, uint32_t now) {
    if (p == phase) return;
    Serial.printf("AP %s -> %s (rel=%ld cm, alt=%ld cm, motors=%u, hover motors=%u n=%lu)\n", kPhaseName[phase], kPhaseName[p],
                  static_cast<long>(fc::tm.alt_cm - base_alt), static_cast<long>(fc::tm.alt_cm), fc::tm.motor_avg, hoverMotor(), static_cast<unsigned long>(hover_n));
    phase = p;
    phase_since = now;
    landed_since = 0;
}

// Можно ли управлять: связь с ПК есть, пилот включил тумблер, дрон заармлен.
bool canFly(uint32_t now) { return fc::alive(now) && fc::tm.armed && want_arm && hbFresh(now); }

void heartbeat(uint8_t flags, uint32_t now) { last_hb = now; hb_gas = flags & 1; }

void disarm(const char* why) {
    if (want_arm) Serial.printf("AP disarm (%s)\n", why);
    want_arm = false;
    hb_gas = false;
}

// Арм — только на земле, со связью, после RESUME (если был ESTOP).
bool arm(uint32_t now) {
    if (!fc::alive(now) || fc::tm.armed || !hbFresh(now) || fc::block_wanted) return false;
    want_arm = true;
    arm_asked = now;
    Serial.println("AP arm requested");
    return true;
}

// Команды со станции. Возвращают true, если команда принята.
bool takeoff(int32_t alt_cm, uint32_t now) {
    if (!canFly(now) || (phase != kGround && phase != kHover)) return false;
    target_alt = constrain(alt_cm, 50, kMaxAltCm);
    if (phase == kGround) { hover_sum = hover_n = 0; base_alt = fc::tm.alt_cm; }   // новый полёт
    fast_since = 0;
    Serial.printf("AP takeoff: base=%ld cm, target=+%ld cm\n", static_cast<long>(base_alt), static_cast<long>(target_alt));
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
    // Наклон, потом столько же встречный наклон — торможение. В ANGLE «ровно» значит «не разгоняться»,
    // а не «стоять»: без тормоза дрон катится дальше на 1–3 м. Поворот (yaw) тормозить не нужно.
    const uint16_t t = min<uint16_t>(ms, kMaxNudgeMs);
    nudge_brake_at = now + t;
    nudge_until = now + ((nudge_roll || nudge_pitch) ? 2 * t : t);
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
    // Мёртвый выключатель: нет сигнала со страницы — дизарм.
    if (want_arm && !hbFresh(now)) disarm("deadman: no heartbeat from station");
    if (want_arm && !fc::tm.armed && now - arm_asked > kArmTimeoutMs) {
        Serial.printf("AP arm refused by Betaflight (disable=0x%lX)\n", static_cast<unsigned long>(fc::tm.arming_disable));
        want_arm = false;
    }

    // Нет связи с полётником — ничем не управляем; не заармлены — на земле.
    if (!fc::alive(now)) setPhase(kOff, now);
    else if (!fc::tm.armed) setPhase(kGround, now);
    else if (phase == kOff) setPhase(kGround, now);

    // Потеря меша в воздухе: висим kLinkLossHoverMs, потом садимся. Решение на борту.
    if (!mesh_ok) {
        if (!link_lost_since) link_lost_since = now;
        // Короткие обрывы маршрута (доли секунды — помехи пульта на 2,4 ГГц) пропускаем: телеметрия при них
        // идёт, а взлёт или наклон, прерванный на полпути, только сбивает с толку.
        const uint32_t lost_ms = now - link_lost_since;
        // Наклон не прерываем: без торможения дрон укатится. Он сам закончится не позже чем через 2 с.
        if (lost_ms > kMeshGraceMs && phase == kTakeoff) {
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

    // Защита от сумасшедшей оценки высоты — в любой фазе полёта.
    const bool flying = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand;
    if (flying && abs(fc::tm.vario_cms) > kInsaneVarioCms) {
        if (!insane_since) insane_since = now;
        if (now - insane_since > kInsaneHoldMs) {
            Serial.printf("AP altitude estimate insane (vario %d cm/s) -> DISARM\n", fc::tm.vario_cms);
            fc::estop();                            // дизарм; повторный арм — после RESUME со станции
            disarm("altitude estimate insane");
            setPhase(kGround, now);
            insane_since = 0;
        }
    } else {
        insane_since = 0;
    }

    fc::Sticks s;                                   // по умолчанию: стики в центре, газ в нуле
    switch (phase) {
    case kOff:
    case kGround:
        // Газ на земле — только заармлены, связь есть и кнопка «газ» зажата на странице.
        s.throttle = (fc::tm.armed && want_arm && hb_gas && hbFresh(now)) ? kGroundGasThr : kIdleThr;
        break;
    case kTakeoff: {
        s.throttle = kClimbThr;
        const bool fast = fc::tm.vario_cms > kClimbTooFastCms;
        if (fast) { if (!fast_since) fast_since = now; } else fast_since = 0;
        if (rel() >= target_alt || rel() >= kMaxAltCm) setPhase(kHover, now);
        else if (fast_since && now - fast_since > kTooFastHoldMs) {
            Serial.printf("AP climb too fast (%d cm/s) -> HOVER\n", fc::tm.vario_cms);
            setPhase(kHover, now);
        } else if (now - phase_since > kTakeoffBaseMs + kTakeoffPerCmMs * static_cast<uint32_t>(target_alt)) {
            Serial.println("AP takeoff timeout -> HOVER");
            setPhase(kHover, now);
        }
        break;
    }
    case kHover:
        s.throttle = rel() > kMaxAltCm ? kDescendThr : kHoverThr;
        if (now - phase_since > kHoverSettleMs && abs(fc::tm.vario_cms) < kHoverStillCms && fc::tm.motor_avg) {
            static uint32_t last_sample = 0;        // ~ раз в 100 мс, чтобы не считать одно и то же значение много раз
            if (now - last_sample >= 100) { last_sample = now; hover_sum += fc::tm.motor_avg; ++hover_n; }
        }
        break;
    case kNudge:
        s.throttle = kHoverThr;
        if (static_cast<int32_t>(now - nudge_brake_at) < 0) {          // разгон
            s.roll = 1500 + nudge_roll;
            s.pitch = 1500 + nudge_pitch;
            s.yaw = 1500 + nudge_yaw;
        } else {                                                        // торможение
            s.roll = 1500 - nudge_roll;
            s.pitch = 1500 - nudge_pitch;
        }
        if (static_cast<int32_t>(now - nudge_until) >= 0) setPhase(kHover, now);
        break;
    case kLand: {
        s.throttle = kDescendThr;
        const bool low = rel() < kLandedAltCm && abs(fc::tm.vario_cms) < kLandedVarioCms;
        if (low) { if (!landed_since) landed_since = now; } else landed_since = 0;
        if ((landed_since && now - landed_since > kLandedHoldMs) || now - phase_since > kLandTimeoutMs) {
            Serial.println("AP landed -> disarm");
            disarm("landed");
            setPhase(kGround, now);
        }
        break;
    }
    }
    s.aux1 = want_arm ? 1800 : 1000;                // ARM
    s.aux2 = 1800;                                  // ANGLE всегда
    const bool air = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand;
    s.aux3 = air ? 1800 : 1000;                     // ALTHOLD — только в полёте под автопилотом
    s.aux4 = 1000;
    fc::out = s;
}

}  // namespace ap
