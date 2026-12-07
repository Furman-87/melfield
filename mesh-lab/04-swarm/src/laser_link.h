// Лазер лазерного дрона по мешу — те же два шага, что на пульте:
//   РАЗРЕШИТЬ (как тумблер «лазер разрешён») и ОГОНЬ (как кнопка «огонь»).
//
// Правила (всё решается здесь, на борту):
//  - один выстрел на одну команду ОГОНЬ; повтор той же команды меш не выполняет второй раз (по id);
//  - мощность 1–100 %, длительность 20–kMaxShotMs мс, пауза kCooldownMs после выстрела;
//    нажатие во время паузы или импульса — отказ, а не очередь;
//  - разрешение снимается само: нет сигнала со страницы дольше 0,7 с (мёртвый выключатель),
//    ESTOP, потеря связи со шлюзом (FAILSAFE), команда ЗАПРЕТИТЬ. Идущий импульс при этом гаснет сразу;
//  - после старта ESP лазер запрещён, выход D1 в LOW с первой строчки setup();
//  - блокировки выстрела (полевая спецификация, интерлок): main.cpp → laserInterlock(). Дрон НЕ заармлен
//    (стоит на столе, моторы не крутятся) — можно: стрельба по картону. Заармлен — только в висении под
//    автопилотом (HOVER) и при наклоне не больше 12°. Нет связи с полётником — нельзя (не знаем, заармлен ли).
//    Окно высоты 0,4–2,5 м — добавим с дальномером. Условие нарушилось во время импульса — гасим сразу.
//
// Выход лазера — модули Андрея laser/output.h и laser/protocol.h (скопированы без изменений
// из esp8266-laser-rc). Программная защита не заменяет аппаратное отключение питания лазера.
#pragma once
#include <Arduino.h>
#include "laser/output.h"

namespace lz {

constexpr uint16_t kMaxShotMs = 1000;
constexpr uint32_t kCooldownMs = 1000;

bool output_ok = false;                             // выход удалось перевести в LOW при старте
bool enabled = false;                               // «лазер разрешён»
bool active = false;                                // импульс идёт
uint32_t shot_end = 0, cooldown_until = 0;
uint16_t shots = 0;

void begin() { output_ok = laser_control::initializeOutput(); }

void stopPulse(uint32_t now) {
    laser_control::stopOutput();
    if (active) { active = false; cooldown_until = now + kCooldownMs; }
}

// Запретить и погасить. Можно вызывать сколько угодно раз.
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
    if (blocked) { Serial.printf("LASER FIRE refused: %s\n", blocked); return false; }
    if (!enabled || !link_ok || active || static_cast<int32_t>(now - cooldown_until) < 0) return false;
    const laser_control::Config c{power, ms};
    if (!laser_control::valid(c) || ms > kMaxShotMs) return false;
    if (!laser_control::startOutput(c)) { laser_control::stopOutput(); return false; }
    active = true;
    shot_end = now + ms;
    ++shots;
    Serial.printf("LASER FIRE #%u power=%u%% %u ms\n", shots, power, ms);
    return true;
}

// Каждый проход loop(). link_ok — сигнал со страницы свежий и шлюз на связи.
void tick(uint32_t now, bool link_ok, const char* blocked) {
    if ((enabled || active) && !link_ok) safe("deadman / link lost");
    if (active && blocked) { Serial.printf("LASER pulse cut: %s\n", blocked); stopPulse(now); }
    if (active && static_cast<int32_t>(now - shot_end) >= 0) stopPulse(now);
}

}  // namespace lz
