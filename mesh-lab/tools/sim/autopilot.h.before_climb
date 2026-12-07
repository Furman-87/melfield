// Автопилот разведчика: взлёт, висение, короткие наклоны, посадка — поверх ALTHOLD Betaflight.
//
// Betaflight в режиме ALTHOLD сам держит высоту по барометру. Газом мы задаём не тягу, а скорость:
// газ в «полосе зависания» — держать высоту, выше — подниматься, ниже — снижаться.
// Полоса (в единицах rcCommand) — вокруг ap_hover_throttle H: от H − 20%·(H − 1000) до H + 20%·(2000 − H)
// при alt_hold_deadband = 20 (alt_hold_multirotor.c). Наши «держать / вверх / вниз» считаются от H,
// который ESP читает из полётника (MSP 135): у каждого дрона свой. rcCommand = 1000 + (канал − 1050)·1000/950.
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

enum Phase : uint8_t { kGround = 0, kTakeoff, kHover, kNudge, kLand, kOff, kSpool };
const char* const kPhaseName[] = {"GROUND", "TAKEOFF", "HOVER", "NUDGE", "LAND", "OFF", "SPOOL"};

// РАСКРУТКА перед ВЗЛЁТОМ с земли (2026-11-30, лазерный дрон). Без неё ALTHOLD включался сразу на земле:
// с тягой барометр показывал +1 м, Betaflight считал, что уже летит, и 6–7 с держал газ ниже зависания —
// дрон елозил на ногах в ANGLE, копил перекос и при отрыве уходил вбок. Теперь ESP сама (ALTHOLD выключен,
// ANGLE включён) за kSpoolMs поднимает газ до газа зависания, держит kSpoolHoldMs, берёт ноль высоты
// (сдвиг барометра от потока уже в нём) и только тогда включает ALTHOLD с «вверх».
constexpr uint16_t kSpoolFromThr = 1100;            // ~10 % — с этого газа начинаем
constexpr uint32_t kSpoolMs = 800;
constexpr uint32_t kSpoolHoldMs = 200;

constexpr float kDeadband = 0.20f;                  // alt_hold_deadband = 20 на обоих дронах
// Доля хода стика выше полосы ≈ скорость подъёма в м/с (alt_hold_climb_rate = 10 → 1 м/с на упоре).
// 0,26 м/с не хватало: у земли сдвиг барометра от потока рос быстрее цели, Betaflight убирал газ ниже
// зависания и дрон 4–5 с мялся на ногах (2026-11-30, дрон 02). 0,6 м/с — цель обгоняет сдвиг.
constexpr float kClimbFrac = 0.6f;
constexpr float kDescendFrac = 0.25f;               // доля хода ниже полосы: ≈ −0,25 м/с
constexpr uint16_t kHoverCfgMin = 1100, kHoverCfgMax = 1700;   // как AP_HOVER_THROTTLE_CAPTURE_MIN/MAX в Betaflight
bool hoverKnown() { return fc::tm.hover_cfg >= kHoverCfgMin && fc::tm.hover_cfg <= kHoverCfgMax; }
uint16_t rawFromRc(float rc) { return static_cast<uint16_t>(lrintf(1050.0f + (rc - 1000.0f) * 0.95f)); }
float hoverRc() { return hoverKnown() ? fc::tm.hover_cfg : 1275.0f; }
uint16_t hoverThr() { return rawFromRc(hoverRc()); }                               // середина полосы
uint16_t climbThr() {
    const float hi = hoverRc() + kDeadband * (2000.0f - hoverRc());
    return rawFromRc(hi + kClimbFrac * (2000.0f - hi));
}
uint16_t descendThr() {
    const float lo = hoverRc() - kDeadband * (hoverRc() - 1000.0f);
    return max<uint16_t>(rawFromRc(lo - kDescendFrac * (lo - 1000.0f)), 1080);   // ниже 1050 — «газ в нуле»
}
constexpr uint16_t kIdleThr = 1000;                 // на земле
constexpr int32_t kMaxAltCm = 250;
constexpr int16_t kMaxTilt = 120;                   // в ANGLE ≈ 13°
constexpr int16_t kMaxYaw = 200;
constexpr uint16_t kMaxNudgeMs = 1000;
constexpr uint32_t kMeshGraceMs = 1000;             // обрыв меша короче — не считаем потерей связи
constexpr uint32_t kLinkLossHoverMs = 3000;         // столько без меша (от начала обрыва) — и садимся
constexpr int16_t kClimbTooFastCms = 100;           // поднимаемся быстрее (при цели 0,6 м/с) — сразу висеть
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
// Страница станции, пока открыта, шлёт дрону HB 10 раз в секунду. Пропал HB (закрылась вкладка, уснул Мак,
// пропал USB шлюза, меш, станция — неважно что):
//  - на земле: газ снимаем через kGasHbMs, дизарм через kDeadmanGroundMs (короткий обрыв радио не рвёт тест);
//  - в воздухе: НЕ дизарм (дрон упал бы) — как потеря меша: висим, через kLinkLossHoverMs садимся,
//    после посадки дизарм. Мгновенный стоп в воздухе — ESTOP (пробел) и ДИЗАРМ со страницы.
// 2026-11-30: при обрывах меша 0,7–1 с (дрон 02 на батарее) прежний дизарм через 0,7 с срабатывал на земле.
constexpr uint32_t kDeadmanMs = 700;                // «сигнал свежий»: арм, команды, лазер
constexpr uint32_t kGasHbMs = 300;                  // газ на земле — только при совсем свежем сигнале
constexpr uint32_t kDeadmanGroundMs = 1500;
// Газ на земле — уровень выбирают на странице (HB: 0 — нет, 1..4). Каналы газа -> моторы при dshot_idle 5,5 %,
// motor_output_limit 100: rcCommand = 1000 + (raw − 1050)·1000/950, мотор = 5,5 % + 94,5 %·(rcCommand − 1000)/1000.
constexpr uint8_t kGasLevels = 4;
constexpr uint16_t kGroundGasThr[kGasLevels + 1] = {1000, 1095, 1145, 1196, 1246};   // моторы ≈ 10 / 15 / 20 / 25 %
// Тест отрыва (HB уровень 5): газ плавно растёт с 20 % примерно на 1 % тяги в секунду, пока датчик не увидит
// ускорение вверх > 1,05 g — тогда газ снимается, а моторы в этот момент — это газ зависания (+ немного).
// Выше ~40 % не идём. Дрон на короткой привязи. Результат — в hover_motor телеметрии.
constexpr uint8_t kLiftTest = 5;
constexpr uint16_t kLiftStartThr = 1196;            // 20 %
constexpr uint16_t kLiftMaxThr = 1400;              // ~40 %
constexpr uint32_t kLiftRampMsPerStep = 100;        // +1 единица канала в 100 мс ≈ +1 % тяги в секунду
constexpr int16_t kLiftDetectAccZ = 2150;           // 1,05 g
uint32_t lift_t0 = 0;
// Защита от отрыва (2026-11-30, лазерный дрон без лазера легче): пока газ на земле, ESP читает ускорение
// 20 раз в секунду. Вертикальное > 1,15 g (дрон пошёл вверх) или наклон > ~20° (заваливается) два замера
// подряд — газ снимается и не вернётся, пока кнопку не отпустят. Нет свежих ускорений — газа нет.
// Единицы MSP_RAW_IMU в 2026.6: 2048 = 1 g (проверено на столе: z = 2045..2049).
constexpr int16_t kLiftAccZ = 2355;                 // 1,15 g
constexpr int32_t kTipAccXY2 = 700L * 700L;         // |a_xy| > 0,34 g ≈ 20°
constexpr uint32_t kAccFreshMs = 150;
bool gas_blocked = false;                           // защита сработала; сброс — когда отпустили кнопку
uint8_t gas_suspect = 0;
constexpr uint32_t kArmTimeoutMs = 1500;            // Betaflight не заармился за это время — отказ
bool want_arm = false;
uint8_t hb_gas = 0;                                 // уровень газа на земле из HB (0 — кнопка отпущена)
// Почему дрон последний раз дизармился — уходит в телеметрию (старшие 4 бита ap_phase), сбрасывается при арме.
enum DisarmReason : uint8_t { kDrNone = 0, kDrCommand, kDrDeadman, kDrEstop, kDrLanded, kDrInsane, kDrBetaflight };
uint8_t disarm_reason = kDrNone;
uint32_t last_hb = 0, arm_asked = 0;
bool hbFresh(uint32_t now) { return last_hb && since(now, last_hb) < kDeadmanMs; }
bool hbWithin(uint32_t now, uint32_t ms) { return last_hb && since(now, last_hb) < ms; }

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

void heartbeat(uint8_t flags, uint32_t now) {
    last_hb = now;
    const uint8_t g = flags & 7;
    hb_gas = g == kLiftTest ? kLiftTest : min<uint8_t>(g, kGasLevels);
}

void disarm(const char* why, uint8_t reason) {
    if (want_arm) { Serial.printf("AP disarm (%s)\n", why); disarm_reason = reason; }
    want_arm = false;
    hb_gas = 0;
}

// Арм — только на земле, со связью, после RESUME (если был ESTOP).
bool arm(uint32_t now) {
    if (!fc::alive(now) || fc::tm.armed || !hbFresh(now) || fc::block_wanted) return false;
    want_arm = true;
    arm_asked = now;
    disarm_reason = kDrNone;
    Serial.println("AP arm requested");
    return true;
}

// Команды со станции. Возвращают true, если команда принята.
bool takeoff(int32_t alt_cm, uint32_t now) {
    if (!canFly(now) || (phase != kGround && phase != kHover)) return false;
    if (!hoverKnown()) { Serial.println("AP takeoff refused: ap_hover_throttle not read from FC"); return false; }
    target_alt = constrain(alt_cm, 50, kMaxAltCm);
    fast_since = 0;
    if (phase == kGround) {                         // новый полёт: сначала раскрутка, ноль высоты — в её конце
        hover_sum = hover_n = 0;
        Serial.printf("AP takeoff: spool to hover, then climb to +%ld cm\n", static_cast<long>(target_alt));
        setPhase(kSpool, now);
    } else {
        Serial.printf("AP takeoff from hover: base=%ld cm, target=+%ld cm\n", static_cast<long>(base_alt), static_cast<long>(target_alt));
        setPhase(kTakeoff, now);
    }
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
    if (phase == kSpool) { Serial.println("AP land during spool -> GROUND"); setPhase(kGround, now); return true; }
    if (!canFly(now) || phase == kGround || phase == kOff) return false;
    setPhase(kLand, now);
    return true;
}

// Вызывается каждые 20 мс. mesh_ok — есть маршрут до шлюза.
void tick(uint32_t now, bool mesh_ok) {
    // Мёртвый выключатель: нет сигнала со страницы — дизарм.
    const bool airborne = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand;
    if (want_arm && !airborne && !hbWithin(now, kDeadmanGroundMs)) disarm("deadman: no heartbeat from station", kDrDeadman);
    // Betaflight дизармился сам (его failsafe, защита от самопроизвольного взлёта и т. п.), а мы всё ещё
    // держим ARM — опускаем тумблер, чтобы повторный арм был только по команде.
    static bool was_armed = false;
    if (was_armed && !fc::tm.armed && want_arm && fc::alive(now)) disarm("Betaflight disarmed by itself", kDrBetaflight);
    was_armed = fc::tm.armed;
    if (want_arm && !fc::tm.armed && since(now, arm_asked) > kArmTimeoutMs) {
        Serial.printf("AP arm refused by Betaflight (disable=0x%lX)\n", static_cast<unsigned long>(fc::tm.arming_disable));
        want_arm = false;
    }

    // Нет связи с полётником — ничем не управляем; не заармлены — на земле.
    if (!fc::alive(now)) setPhase(kOff, now);
    else if (!fc::tm.armed) setPhase(kGround, now);
    else if (phase == kOff) setPhase(kGround, now);

    // Потеря меша или сигнала со страницы в воздухе: висим kLinkLossHoverMs, потом садимся. Решение на борту.
    if (!mesh_ok || !hbFresh(now)) {
        if (!link_lost_since) link_lost_since = now;
        // Короткие обрывы маршрута (доли секунды — помехи пульта на 2,4 ГГц) пропускаем: телеметрия при них
        // идёт, а взлёт или наклон, прерванный на полпути, только сбивает с толку.
        const uint32_t lost_ms = since(now, link_lost_since);
        // Наклон не прерываем: без торможения дрон укатится. Он сам закончится не позже чем через 2 с.
        if (lost_ms > kMeshGraceMs && phase == kTakeoff) {
            Serial.println("AP link lost (mesh/heartbeat) -> HOVER");
            setPhase(kHover, now);
        }
        if (phase == kHover && lost_ms > kLinkLossHoverMs) {
            Serial.println("AP link lost (mesh/heartbeat) -> LAND");
            setPhase(kLand, now);
        }
    } else {
        link_lost_since = 0;
    }

    // Защита от сумасшедшей оценки высоты — в любой фазе полёта.
    const bool flying = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand;
    if (flying && abs(fc::tm.vario_cms) > kInsaneVarioCms) {
        if (!insane_since) insane_since = now;
        if (since(now, insane_since) > kInsaneHoldMs) {
            Serial.printf("AP altitude estimate insane (vario %d cm/s) -> DISARM\n", fc::tm.vario_cms);
            fc::estop();                            // дизарм; повторный арм — после RESUME со станции
            disarm("altitude estimate insane", kDrInsane);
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
    {
        const bool acc_ok = fc::tm.acc_ms && since(now, fc::tm.acc_ms) < kAccFreshMs;
        if (!hb_gas) { gas_blocked = false; gas_suspect = 0; lift_t0 = 0; }
        const bool lift = hb_gas == kLiftTest;
        const bool gas = fc::tm.armed && want_arm && hb_gas && !gas_blocked && acc_ok && hbWithin(now, kGasHbMs);
        if (gas) {
            static uint32_t last_acc_ms = 0;        // каждый замер считаем один раз
            if (fc::tm.acc_ms != last_acc_ms) {
                last_acc_ms = fc::tm.acc_ms;
                const int32_t ax = fc::tm.acc[0], ay = fc::tm.acc[1];
                const bool bad = fc::tm.acc[2] > (lift ? kLiftDetectAccZ : kLiftAccZ) || ax * ax + ay * ay > kTipAccXY2;
                gas_suspect = bad ? gas_suspect + 1 : 0;
                if (gas_suspect >= 2) {
                    gas_blocked = true;
                    Serial.printf("AP ground gas CUT: acc x=%d y=%d z=%d (2048 = 1 g)\n", fc::tm.acc[0], fc::tm.acc[1], fc::tm.acc[2]);
                    if (lift && fc::tm.acc[2] > kLiftDetectAccZ) {         // оторвался (а не завалился): запомнить газ
                        hover_sum = fc::tm.motor_avg; hover_n = 1;
                        Serial.printf("AP LIFTOFF at motors=%u\n", fc::tm.motor_avg);
                    }
                }
            }
        }
        uint16_t thr = kIdleThr;
        if (gas && !gas_blocked) {
            if (lift) {
                if (!lift_t0) lift_t0 = now;
                const uint32_t steps = since(now, lift_t0) / kLiftRampMsPerStep;
                thr = static_cast<uint16_t>(min<uint32_t>(kLiftStartThr + steps, kLiftMaxThr));
                if (thr == kLiftMaxThr && since(now, lift_t0) > (kLiftMaxThr - kLiftStartThr) * kLiftRampMsPerStep + 2000) {
                    gas_blocked = true;                 // до ~40 % не оторвался — дальше не идём
                    Serial.println("AP liftoff test: no liftoff up to ~40 % -> gas off");
                }
            } else {
                thr = kGroundGasThr[hb_gas];
            }
        }
        s.throttle = thr;
        break;
    }
    case kSpool: {
        if (!hbFresh(now) || !mesh_ok) {            // на земле — просто снимаем газ
            Serial.println("AP link lost during spool -> GROUND");
            setPhase(kGround, now);
            break;
        }
        const uint32_t t = since(now, phase_since);
        const uint16_t h = hoverThr();
        s.throttle = t >= kSpoolMs ? h : static_cast<uint16_t>(kSpoolFromThr + static_cast<int32_t>(h - kSpoolFromThr) * static_cast<int32_t>(t) / static_cast<int32_t>(kSpoolMs));
        if (t >= kSpoolMs + kSpoolHoldMs) {
            base_alt = fc::tm.alt_cm;               // сдвиг барометра от потока уже здесь
            Serial.printf("AP spool done: base=%ld cm, motors=%u -> TAKEOFF to +%ld cm\n", static_cast<long>(base_alt),
                          fc::tm.motor_avg, static_cast<long>(target_alt));
            setPhase(kTakeoff, now);
            s.throttle = climbThr();
        }
        break;
    }
    case kTakeoff: {
        s.throttle = climbThr();
        const bool fast = fc::tm.vario_cms > kClimbTooFastCms;
        if (fast) { if (!fast_since) fast_since = now; } else fast_since = 0;
        if (rel() >= target_alt || rel() >= kMaxAltCm) setPhase(kHover, now);
        else if (fast_since && since(now, fast_since) > kTooFastHoldMs) {
            Serial.printf("AP climb too fast (%d cm/s) -> HOVER\n", fc::tm.vario_cms);
            setPhase(kHover, now);
        } else if (since(now, phase_since) > kTakeoffBaseMs + kTakeoffPerCmMs * static_cast<uint32_t>(target_alt)) {
            Serial.println("AP takeoff timeout -> HOVER");
            setPhase(kHover, now);
        }
        break;
    }
    case kHover:
        s.throttle = rel() > kMaxAltCm ? descendThr() : hoverThr();
        if (since(now, phase_since) > kHoverSettleMs && abs(fc::tm.vario_cms) < kHoverStillCms && fc::tm.motor_avg) {
            static uint32_t last_sample = 0;        // ~ раз в 100 мс, чтобы не считать одно и то же значение много раз
            if (since(now, last_sample) >= 100) { last_sample = now; hover_sum += fc::tm.motor_avg; ++hover_n; }
        }
        break;
    case kNudge:
        s.throttle = hoverThr();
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
        s.throttle = descendThr();
        const bool low = rel() < kLandedAltCm && abs(fc::tm.vario_cms) < kLandedVarioCms;
        if (low) { if (!landed_since) landed_since = now; } else landed_since = 0;
        if ((landed_since && since(now, landed_since) > kLandedHoldMs) || since(now, phase_since) > kLandTimeoutMs) {
            Serial.println("AP landed -> disarm");
            disarm("landed", kDrLanded);
            setPhase(kGround, now);
        }
        break;
    }
    }
    s.aux1 = want_arm ? 1800 : 1000;                // ARM
    const bool air = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand;
    const bool level = air || phase == kSpool;      // ANGLE уже на раскрутке; ALTHOLD — только после неё
    // ANGLE — только в полёте. На земле дрон стоит на ногах и выровняться не может: в ANGLE регулятор
    // копит поправку на любой наклон пола (I до предела за ~7 с, один мотор в потолок, противоположный
    // на холостых — blackbox 2026-11-30). В ACRO он держит только скорость вращения, а она на земле ноль.
    s.aux2 = level ? 1800 : 1000;
    s.aux3 = air ? 1800 : 1000;                     // ALTHOLD — только в полёте под автопилотом
    s.aux4 = 1000;
    fc::out = s;
}

}  // namespace ap
