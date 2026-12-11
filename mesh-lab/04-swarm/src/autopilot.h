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

// Лазерный дрон (2026-12-11): дальномер Matek 3901-L0X — высота Betaflight у пола верная.
#ifndef RANGEFINDER_ALT
#define RANGEFINDER_ALT 0
#endif

namespace ap {

enum Phase : uint8_t { kGround = 0, kTakeoff, kHover, kNudge, kLand, kOff, kSpool, kClimb, kEmerg };
// Срочная посадка (2026-12-07, клавиша Enter на странице): без ALTHOLD и без барометра — только ANGLE и газ
// чуть ниже зависания, который дальше плавно убывает. Дрон опускается с нарастающей скоростью, но не падает.
// Касание пола — удар по ускорению (> 1,35 g) или 6 с — дизарм.
constexpr uint16_t kEmergBelow = 50;                // сразу ≈ −5 % от газа зависания
constexpr uint16_t kEmergRampPerS = 20;             // и ещё −2 % в секунду (если газ зависания завышен)
constexpr uint16_t kEmergMinThr = 1150;
constexpr int16_t kTouchAccZ = 2765;                // 1,35 g
constexpr uint32_t kEmergIgnoreMs = 500;            // в первые 0,5 с толчки от смены газа не считаем касанием
constexpr uint32_t kEmergMaxMs = 6000;
const char* const kPhaseName[] = {"GROUND", "TAKEOFF", "HOVER", "NUDGE", "LAND", "OFF", "SPOOL", "CLIMB", "EMERG"};
static_assert(sizeof(kPhaseName) / sizeof(kPhaseName[0]) == kEmerg + 1, "kPhaseName must name every Phase");

// РАСКРУТКА перед ВЗЛЁТОМ с земли (2026-11-30, лазерный дрон). Без неё ALTHOLD включался сразу на земле:
// с тягой барометр показывал +1 м, Betaflight считал, что уже летит, и 6–7 с держал газ ниже зависания —
// дрон елозил на ногах в ANGLE, копил перекос и при отрыве уходил вбок. Теперь ESP сама (ALTHOLD выключен,
// ANGLE включён) за kSpoolMs поднимает газ до газа зависания, держит kSpoolHoldMs, берёт ноль высоты
// (сдвиг барометра от потока уже в нём) и только тогда включает ALTHOLD с «вверх».
constexpr uint16_t kSpoolFromThr = 1100;            // ~10 % — с этого газа начинаем
constexpr uint32_t kSpoolMs = 800;
constexpr uint32_t kSpoolHoldMs = 300;              // за это время — ещё и «1 g» датчика (с вибрацией моторов)
constexpr uint16_t kSpoolBelowHover = 30;           // раскрутка — до газа чуть НИЖЕ зависания: дрон точно стоит

// ПОДЪЁМ БЕЗ ALTHOLD (2026-12-01). Все попытки 30.11 кончались одинаково: ALTHOLD включался у пола, барометр
// под тягой показывал +1 м, Betaflight держал газ на грани отрыва, дрон мялся в «подушке» и уходил вбок.
// В свободном воздухе (ручной полёт 27.11) барометр шумит лишь ±15 см и сдвиг от потока почти постоянный.
// Поэтому: ANGLE, ALTHOLD выключен, ESP сама ведёт газ по своей оценке скорости из акселерометра
// (держит ~0,2–0,6 м/с вверх), а на высоте цели включает ALTHOLD — Betaflight берёт текущую высоту за цель,
// постоянный сдвиг барометра вычитается сам. Ноль высоты (base_alt) — тоже в этот момент: base = baro − h.
// Оценка: ускорение (каждые 40 мс) интегрируем в скорость и высоту, а барометр (оценка Betaflight,
// 5 раз в секунду, относительно конца раскрутки — там газ уже почти как на подъёме) медленно подтягивает высоту,
// скорость и смещение акселерометра. Без барометра ошибка «1 g» в 1 % «поднимала» дрон, стоящий на полу (модель
// climb_sim, 2026-12-01). Газ — ПИ-регулятор скорости подъёма к kClimbVTarget.
constexpr float kCfH = 0.15f, kCfV = 0.10f, kCfBias = 0.10f;   // поправки на один замер барометра
constexpr float kClimbVTarget = 40.0f;              // см/с
constexpr float kClimbKp = 0.35f;                   // единиц канала на 1 см/с ошибки
constexpr float kClimbKi = 0.8f;                    // единиц канала в секунду на 1 см/с ошибки
constexpr uint16_t kClimbMinBelow = 40;             // газ подъёма: не ниже hoverThr − 40...
constexpr uint16_t kClimbMaxBoost = 90;             // ...и не выше hoverThr + 90 (≈ +9 % газа), +20 на P
constexpr float kClimbVAbort = 150.0f;              // быстрее — сразу ALTHOLD (он тормозит)
constexpr float kClimbLeadS = 0.4f;                 // включаем ALTHOLD чуть раньше цели: он ещё протянет вверх
constexpr uint32_t kClimbTimeoutMs = 6000;
constexpr float kClimbGroundCm = 30.0f;             // ниже — «ещё на земле»: при отказе просто снимаем газ

constexpr float kDeadband = 0.20f;                  // alt_hold_deadband = 20 на обоих дронах
// Доля хода стика выше полосы ≈ скорость подъёма в м/с (alt_hold_climb_rate = 10 → 1 м/с на упоре).
// 0,26 м/с не хватало: у земли сдвиг барометра от потока рос быстрее цели, Betaflight убирал газ ниже
// зависания и дрон 4–5 с мялся на ногах (2026-11-30, дрон 02). 0,6 м/с — цель обгоняет сдвиг.
constexpr float kClimbFrac = RANGEFINDER_ALT ? 1.0f : 0.6f;      // лазерный: alt_hold_climb_rate 3 → 0,3 м/с
constexpr float kDescendFrac = RANGEFINDER_ALT ? 0.6f : 0.25f;   // лазерный: ≈ −0,18 м/с               // доля хода ниже полосы: ≈ −0,25 м/с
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
constexpr int32_t kMaxAltCm = RANGEFINDER_ALT ? 100 : 250;   // Matek видит пол до ~1,2 м: выше нет ни высоты, ни потока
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
// Тест отрыва (HB уровень 5): газ плавно растёт с 30 % примерно на 1 % тяги в секунду, пока датчик не увидит
// ускорение вверх > 1,05 g — тогда газ снимается, а моторы в этот момент — это газ зависания (+ немного).
// Выше ~50 % не идём (2026-12-07: с лазером оторвался только на ~40 %, на 5 см). Дрон на короткой привязи. Результат — в hover_motor телеметрии.
constexpr uint8_t kLiftTest = 5;
constexpr uint16_t kLiftStartThr = 1300;            // 30 % (2026-12-07: до 1390 с лазером не отрывается)
constexpr uint16_t kLiftMaxThr = 1500;              // ~50 %
constexpr uint32_t kLiftRampMsPerStep = 100;        // +1 единица канала в 100 мс ≈ +1 % тяги в секунду
constexpr int16_t kLiftDetectAccZ = 2150;           // 1,05 g
constexpr uint32_t kLiftSoftMs = 1000;              // разгон с холостых до kLiftStartThr
constexpr uint32_t kLiftIgnoreMs = 1500;            // столько после старта не смотрим ускорение вверх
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
// Подскок (2026-12-07): взлёт → зависание hop_hold_ms → посадка сама, без кнопок в воздухе.
// Поправка наклона trim_* (единицы стика, +pitch = вперёд, +roll = вправо) приходит со станции с каждой
// командой подскока и действует только в воздухе — гасит постоянный снос (центр тяжести, ножки, калибровка).
constexpr int16_t kMaxTrim = 60;                    // ≈ ±7° при angle_limit 60
uint32_t hop_hold_ms = 0;
int16_t trim_roll = 0, trim_pitch = 0;
uint32_t nudge_brake_at = 0, nudge_until = 0, phase_since = 0, landed_since = 0, link_lost_since = 0;
// Оценка ESP на подъёме: высота и скорость из ускорения (без барометра). g_ref — «1 g» на земле при раскрутке.
float climb_h = 0, climb_v = 0, climb_thr = 0, climb_i = 0, climb_bias = 0, g_ref = 2048;
int32_t g_sum = 0; uint16_t g_n = 0;
uint32_t climb_acc_ms = 0, climb_alt_ms = 0, climb_tick_ms = 0, liftoff_thr = 0;

void setPhase(Phase p, uint32_t now) {
    if (p == kGround || p == kOff) { hop_hold_ms = 0; trim_roll = trim_pitch = 0; }
    if (p == phase) return;
    if (phase == kClimb && p != kGround) {          // ушли с подъёма в воздухе: ноль высоты — по оценке ESP
        base_alt = fc::tm.alt_cm - static_cast<int32_t>(lrintf(climb_h));
        Serial.printf("AP climb end: h=%.0f cm v=%.0f cm/s thr=%.0f liftoff_thr=%lu base=%ld\n", climb_h, climb_v, climb_thr,
                      static_cast<unsigned long>(liftoff_thr), static_cast<long>(base_alt));
    }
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
    hop_hold_ms = 0;
    if (phase == kGround) {                         // новый полёт: сначала раскрутка, ноль высоты — в её конце
        hover_sum = hover_n = 0;
        g_sum = 0; g_n = 0;
        Serial.printf(RANGEFINDER_ALT ? "AP takeoff: spool, then ALTHOLD climb to +%ld cm\n"
                                      : "AP takeoff: spool, climb without ALTHOLD to +%ld cm, then ALTHOLD\n", static_cast<long>(target_alt));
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
#if RANGEFINDER_ALT
    (void)roll; (void)pitch; (void)yaw; (void)ms; (void)now;
    Serial.println("AP nudge refused: under POS HOLD a stick is a velocity command (to be reworked)");
    return false;
#endif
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
    if (phase == kClimb && climb_h < kClimbGroundCm) { Serial.println("AP land during climb (low) -> GROUND"); setPhase(kGround, now); return true; }
    if (!canFly(now) || phase == kGround || phase == kOff) return false;
    setPhase(kLand, now);
    return true;
}

bool emergencyLand(uint32_t now) {
    if (phase == kSpool) { Serial.println("AP EMERGENCY during spool -> GROUND"); setPhase(kGround, now); return true; }
    if (phase == kEmerg) return true;
    if (phase != kClimb && phase != kTakeoff && phase != kHover && phase != kNudge && phase != kLand) return false;
    Serial.println("AP EMERGENCY LAND");
    hop_hold_ms = 0;
    setPhase(kEmerg, now);
    return true;
}

bool hop(int32_t alt_cm, uint32_t hold_ms, int16_t pitch_trim, int16_t roll_trim, uint32_t now) {
    if (phase != kGround) return false;             // подскок — только с земли
#if RANGEFINDER_ALT
    pitch_trim = roll_trim = 0;   // POS HOLD: отклонение стика = скорость (12 % стика ≈ 0,6 м/с) — подстройку не берём
#endif
    if (!takeoff(alt_cm, now)) return false;
    hop_hold_ms = constrain(hold_ms, 1000UL, 10000UL);
    trim_pitch = constrain(pitch_trim, -kMaxTrim, kMaxTrim);
    trim_roll = constrain(roll_trim, -kMaxTrim, kMaxTrim);
    Serial.printf("AP hop: +%ld cm, hold %lu ms, trim pitch %d roll %d\n", static_cast<long>(target_alt),
                  static_cast<unsigned long>(hop_hold_ms), trim_pitch, trim_roll);
    return true;
}

// Вызывается каждые 20 мс. mesh_ok — есть маршрут до шлюза.
void tick(uint32_t now, bool mesh_ok) {
    // Мёртвый выключатель: нет сигнала со страницы — дизарм.
    const bool airborne = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand || phase == kClimb || phase == kEmerg;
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
        if (lost_ms > kMeshGraceMs && phase == kClimb) {
            Serial.println("AP link lost during climb");
            setPhase(climb_h < kClimbGroundCm ? kGround : kHover, now);
        }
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
    const bool flying = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand || phase == kClimb;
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
                // тест отрыва: первые 1,5 с разгона ускорение вверх не смотрим — ложные срабатывания (2026-12-07)
                const bool settling = lift && lift_t0 && since(now, lift_t0) < kLiftIgnoreMs;
                const bool bad = (!settling && fc::tm.acc[2] > (lift ? kLiftDetectAccZ : kLiftAccZ)) || ax * ax + ay * ay > kTipAccXY2;
                gas_suspect = bad ? gas_suspect + 1 : 0;
                if (gas_suspect >= (lift ? 4 : 2)) {        // тест отрыва: 4 замера (160 мс) — 30.11 вибрация давала ложные 2×40 мс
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
                const uint32_t t = since(now, lift_t0);
                if (t < kLiftSoftMs) {                  // плавно с холостых до старта рампы, без рывка
                    thr = static_cast<uint16_t>(kGroundGasThr[1] + (kLiftStartThr - kGroundGasThr[1]) * t / kLiftSoftMs);
                } else {
                    const uint32_t steps = (t - kLiftSoftMs) / kLiftRampMsPerStep;
                    thr = static_cast<uint16_t>(min<uint32_t>(kLiftStartThr + steps, kLiftMaxThr));
                }
                if (thr == kLiftMaxThr && t > kLiftSoftMs + (kLiftMaxThr - kLiftStartThr) * kLiftRampMsPerStep + 2000) {
                    gas_blocked = true;                 // до ~50 % не оторвался — дальше не идём
                    Serial.println("AP liftoff test: no liftoff up to ~50 % -> gas off");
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
        const uint16_t h = hoverThr() - kSpoolBelowHover;
        s.throttle = t >= kSpoolMs ? h : static_cast<uint16_t>(kSpoolFromThr + static_cast<int32_t>(h - kSpoolFromThr) * static_cast<int32_t>(t) / static_cast<int32_t>(kSpoolMs));
        if (t >= kSpoolMs) {                        // держим: копим «1 g» датчика с вибрацией моторов
            static uint32_t last_g_ms = 0;
            if (fc::tm.acc_ms != last_g_ms) { last_g_ms = fc::tm.acc_ms; g_sum += fc::tm.acc[2]; ++g_n; }
        }
        if (t >= kSpoolMs + kSpoolHoldMs) {
            g_ref = g_n >= 3 ? static_cast<float>(g_sum) / g_n : 2048.0f;
            if (g_ref < 1900 || g_ref > 2200) g_ref = 2048.0f;    // стоял не ровно / оторвался — берём паспортное
            base_alt = fc::tm.alt_cm;               // временно; настоящий ноль — при включении ALTHOLD
            climb_h = climb_v = climb_bias = 0; climb_thr = climb_i = h; liftoff_thr = 0;
            climb_acc_ms = fc::tm.acc_ms; climb_alt_ms = fc::tm.alt_ms; climb_tick_ms = now;
            Serial.printf("AP spool done: motors=%u g_ref=%.0f (n=%u) -> CLIMB to +%ld cm\n", fc::tm.motor_avg, g_ref, g_n,
                          static_cast<long>(target_alt));
#if RANGEFINDER_ALT
            // Дальномер (2026-12-11): высота Betaflight у пола верная — подъём ведёт сам ALTHOLD (фаза TAKEOFF),
            // своя оценка по акселерометру (CLIMB) завышала скорость и останавливала подъём на ~5 см.
            setPhase(kTakeoff, now);
#else
            setPhase(kClimb, now);
#endif
            s.throttle = h;
        }
        break;
    }
    case kClimb: {
        // 1) оценка: ускорение — каждый замер один раз; барометр — мягкая поправка
        if (fc::tm.acc_ms != climb_acc_ms) {
            const float dt = min(since(fc::tm.acc_ms, climb_acc_ms), static_cast<uint32_t>(100)) / 1000.0f;
            climb_acc_ms = fc::tm.acc_ms;
            const float a = (fc::tm.acc[2] - g_ref) / g_ref * 981.0f - climb_bias;   // см/с²
            climb_v += a * dt;
            climb_h += climb_v * dt;
        }
        if (fc::tm.alt_ms != climb_alt_ms) {
            climb_alt_ms = fc::tm.alt_ms;
            const float e = static_cast<float>(rel()) - climb_h;
            climb_h += kCfH * e;
            climb_v += kCfV * e;
            climb_bias -= kCfBias * e;
        }
        if (climb_h <= 0) { climb_h = 0; if (climb_v < 0) climb_v = 0; }   // сквозь пол не уходим
        // 2) газ: ПИ по скорости подъёма
        const float dt = min(since(now, climb_tick_ms), static_cast<uint32_t>(100)) / 1000.0f;
        climb_tick_ms = now;
        const float err = kClimbVTarget - climb_v;
        const float lo = static_cast<float>(hoverThr() - kClimbMinBelow), hi = static_cast<float>(hoverThr() + kClimbMaxBoost);
        climb_i = constrain(climb_i + kClimbKi * err * dt, lo, hi);
        climb_thr = constrain(climb_i + kClimbKp * err, lo, hi + 20.0f);
        if (!liftoff_thr && climb_v > 20.0f && climb_h > 10.0f) liftoff_thr = lrintf(climb_i);   // пошёл вверх
        s.throttle = static_cast<uint16_t>(lrintf(climb_thr));
        // 3) переходы
        const bool acc_ok = fc::tm.acc_ms && since(now, fc::tm.acc_ms) < kAccFreshMs;
        if (!acc_ok) {
            Serial.println("AP climb: no fresh acc");
            setPhase(climb_h < kClimbGroundCm ? kGround : kHover, now);
        } else if (climb_h + max(climb_v, 0.0f) * kClimbLeadS >= target_alt) {
            setPhase(kHover, now);
        } else if (climb_v > kClimbVAbort) {
            Serial.printf("AP climb too fast (%.0f cm/s) -> HOVER\n", climb_v);
            setPhase(kHover, now);
        } else if (since(now, phase_since) > kClimbTimeoutMs) {
            Serial.println("AP climb timeout");
            setPhase(climb_h < kClimbGroundCm ? kGround : kHover, now);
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
        if (hop_hold_ms && since(now, phase_since) >= hop_hold_ms) {
            Serial.println("AP hop: hold done -> LAND");
            hop_hold_ms = 0;
            setPhase(kLand, now);
        }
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
    case kEmerg: {
        const uint32_t t = since(now, phase_since);
        const int32_t thr = static_cast<int32_t>(hoverThr()) - kEmergBelow - static_cast<int32_t>(kEmergRampPerS * t / 1000);
        s.throttle = static_cast<uint16_t>(max<int32_t>(thr, kEmergMinThr));
        const bool touch = t > kEmergIgnoreMs && fc::tm.acc[2] > kTouchAccZ;
        if (touch || t > kEmergMaxMs) {
            Serial.printf("AP emergency: %s -> disarm\n", touch ? "touchdown (acc)" : "timeout");
            disarm("emergency land", kDrLanded);
            setPhase(kGround, now);
        }
        break;
    }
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
    if (phase == kClimb || phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand || phase == kEmerg) {
        s.roll = static_cast<uint16_t>(s.roll + trim_roll);       // поправка наклона — только в воздухе
        s.pitch = static_cast<uint16_t>(s.pitch + trim_pitch);
    }
    s.aux1 = want_arm ? 1800 : 1000;                // ARM
    const bool air = phase == kTakeoff || phase == kHover || phase == kNudge || phase == kLand;
    const bool level = air || phase == kSpool || phase == kClimb || phase == kEmerg;   // ANGLE с раскрутки; ALTHOLD — только после подъёма
    // ANGLE — только в полёте. На земле дрон стоит на ногах и выровняться не может: в ANGLE регулятор
    // копит поправку на любой наклон пола (I до предела за ~7 с, один мотор в потолок, противоположный
    // на холостых — blackbox 2026-11-30). В ACRO он держит только скорость вращения, а она на земле ноль.
    s.aux2 = level ? 1800 : 1000;
    s.aux3 = air ? 1800 : 1000;                     // ALTHOLD — только в полёте под автопилотом
    s.aux4 = level ? 1800 : 1000;                   // POS HOLD — с раскрутки (вместе с ANGLE): снос гасится от самой земли
    fc::out = s;
}

}  // namespace ap
