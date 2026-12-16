# Melfield — Лазерный дрон (10") и Автопилот v2

Репозиторий платформы **Melfield** (10-дюймовый лазерный дрон на базе `DAKEFPVF722` + **Matek 3901-L0X** / опц. **MicoAir MTF-01** + **NodeMCU ESP8266** / **ESP32** + радиосеть `mesh-lab` ESP-NOW).

---

## Обновления ветки `feat/autopilot-v2` (`autopilot-v2/`)

Новая архитектура автопилота [**Melfield Autopilot v2**](autopilot-v2/README.md) разработана по результатам разбора декабрьских Blackbox-логов (`btfl_001..020.bbl`), проверена в 6-DOF симуляторе (100-тестовый Monte Carlo) и доведена на живом стенде и первом полёте `2026-12-15`.

### Что сделано (ПО и прошивка)
- **Портативное C11-ядро автопилота (`autopilot-v2/core/`):**
  - Точная **500 Гц оконная гиро-деротация** оптопотока за период `[t_prev, t_now]` (убрала 610 мс лаг кольцевого буфера Betaflight `gyroSampleDelay=7` на 10 Гц Matek 3901-L0X) и калиброванный масштаб `440 counts/rad`.
  - **Событийный 3-состоянный EKF (`[pos, vel, acc_bias]`, форма Джозефа)** с компенсацией фазового сдвига 50 мс и медианным фильтром лидара (5 точек).
  - **S-кривая 3D-траектория** с ограничением рывка и каскадный контроллер `P-pos → PI-vel → tilt` + нелинейная компенсация тяги и наклона.
  - **Анти-виндап взлёта:** фаза раскрутки `SPOOL` проходит в `ACRO` с `pidResetIterm()` (полностью убрала завал носом вперёд на неровных ногах).
  - Новый бинарный протокол **MSP `197` (`SET_TARGET`), `198` (`DIAG`), `199` (`POSITION` 18 Б)** — компаньон передаёт 3D-цели напрямую без «драки стиками» с Betaflight `POS HOLD`.
- **Прошивка полётного контроллера `DAKEFPVF722` (`autopilot-v2/fc-betaflight/`):**
  - 5 чистых git-патчей к `Betaflight 2026.6.2` (`patches/01..05`), готовые `.hex` в `build/` и 10" CLI-пресеты в `cli/`.
  - Актуальная прошивка (Matek 3901-L0X, после доводки полёта №1):
    `autopilot-v2/fc-betaflight/build/betaflight_2026.6.2_DAKEFPVF722_melfield_ap_v2_matek3901.hex`
    (`SHA256: fb8b7c808bd243ea88dd5730aea747875f73631b0f69c065a0d490da8ff361e6`).
- **Прошивка компаньона ESP (`autopilot-v2/companion-esp/`):**
  - Полная совместимость с протоколом `mesh-lab` (`04-swarm`, `station_web.py`).
  - Строгий preflight-контроль (`MSP 198 preflight_mask == 0`), защитные блокировки лазера по `MF_FLAG_SETTLED`, плавная посадка при потере связи.
- **6-DOF цифровой двойник и инструменты (`autopilot-v2/sim/`, `autopilot-v2/tools/`, `autopilot-v2/docs/`):**
  - Юнит-тесты C11 (`6/6 PASS`, ASan/UBSan), C++17 (`4/4 PASS`), 6-DOF SIL и 100-тестовый Monte Carlo.
  - Аудитор логов `blackbox_audit.py` и подробная инструкция испытаний [`autopilot-v2/docs/flight_test_playbook_ru.md`](autopilot-v2/docs/flight_test_playbook_ru.md).

---

## Журнал стендовых проверок, доработок железа и полёта №1 (`2026-12-15`)

### 1. Калибровка датчиков и стенд (`DAKEFPVF722` + Matek 3901-L0X + NodeMCU `02` + Шлюз `78`)
- **Калибровка 6S-батареи:** по замеру на ToolkitRC M7 (`24.29 В`, 6 банок `4.055–4.060 В`) откалиброван **`vbat_scale = 110`** (заводской дефолт `160` завышал до `35.27 В / 9S`, ломая `vbat_sag_compensation`).
- **Ручной тест Matek 3901-L0X (`MSP 198/199` + `DEBUG_OPTICALFLOW`):**
  - Подтверждены `preflight_mask = 0x00 (ALL_OK)`, период оптопотока `100 мс` (`10 Гц`), плавный лидар `24 → 79 см`, качество `45–57%`, `flow_rej = 0`.
  - Подтверждены верные знаки осей (`+Y` вперёд, `-X` вправо) и **83–95% компенсация гиро-деротации** на масштабе `440 counts/rad`.

### 2. Разбор полёта №1 (`mesh-lab/flights/2026-12-15_091151_02.csv`, взлёт 35 см) и внесённые исправления
- **Что подтвердилось:** анти-виндап раскрутка и отрыв прошли идеально ровно — наклон на отрыве **`0.1°–0.2°`**, смещение всего **`1 см`** (`alt 4–12 см`).
- **Что доработано перед полётом №2 (железо + патч `05-flight1-ekf-and-10in-gain-tuning.patch`):**
  1. **Демпфирование вибраций на железе:** **установлены резиновые демпферные резинки в крепление полётного контроллера (`DAKEFPVF722`)** для гашения вибраций 10-дюймовой рамы на MPU6500.
  2. **Фильтрация и защита акселерометра:** возвращён **`acc_lpf_hz = 10`** (при `100 Гц` вибрации проваливали `acc_z` до `0.341 g`; на `10 Гц` по логам 14.12 — стабильные `0.95–1.03 g`) + добавлено ограничение выбросов линейного ускорения `±350 см/с²` в `melfield_ekf.c`.
  3. **Защита от скачков позиции EKF (`K[0] ≤ 0.06 с`):** ограничен коэффициент коррекции позиции по скорости на оптопотоке без GPS (исключает однокадровые «телепорты» позиции на 15–20 см), обнулён вертикальный bias на земле.
  4. **Плавные 10" гейны и реальный газ висения:** `kp_pos = 1.05`, `kp_vel = 2.35`, `ki_vel = 0.75`, `max_tilt_deg = 8.0°` (Monte Carlo: `0/100` опрокидываний, медианный пиковый наклон `6.35°`, удержание `3.98 см`), **`ap_hover_throttle = 1425`** под просадку 6S; очищен Blackbox-флеш `16 МБ` (`used = 0`) для записи 2 кГц лога.
  5. **Фикс авто-арма в NodeMCU (`autopilot_mission.h`):** при прямом `takeoff` из `OFF` удерживает `throttle = 1000` и `AUX3 = 1000` до завершения арма FC (исключает `ARMING_DISABLED_THROTTLE`).

---

## Стек ArduPilot (`EKF3 + OptFlow + Guided`) на Matek H743-SLIM V4 / DAKEFPV H743

В папке [`autopilot-v2/ardupilot-h743/`](autopilot-v2/ardupilot-h743/WIRING_AND_SETUP_RU.md) подготовлен полный комплект перехода на промышленный **ArduCopter 4.5+ / 4.6+** с сохранением веб-станции `station_web.py`, радиосети `ESP-NOW`, `ESTOP` и лазера:
- Готовый пресет параметров для **Matek H743-SLIM V4** (`MatekH743`): [`matek_h743_slim_v4_10in_optflow.param`](autopilot-v2/ardupilot-h743/params/matek_h743_slim_v4_10in_optflow.param) (`SERIAL6 = TX4/RX4` Matek 3901-L0X MSP, `SERIAL2 = TX1/RX1` ESP MAVLink2, `EKF3` без GPS и компаса, Harmonic Notch 115 Гц, DShot300, MicroSD-логирование).
- Готовый пресет параметров для **DAKEFPV H743** (`DAKEFPVH743`): [`dakefpv_h743_10in_optflow.param`](autopilot-v2/ardupilot-h743/params/dakefpv_h743_10in_optflow.param).
- Прошивка компаньона **MAVLink v2** (`autopilot-v2/companion-esp/src/fc_mavlink.h`, сборки `nodemcu_ardupilot` и `esp32_ardupilot` проверены через PlatformIO): сама отправляет `SET_GPS_GLOBAL_ORIGIN`, управляет `GUIDED` (`TAKEOFF`, локальные сдвиги `SET_POSITION_TARGET_LOCAL_NED`, `LAND`), и мгновенно рубит моторы по `ESTOP` (`force-disarm 21196`).
- Пошаговая схема пайки, проверки порядка моторов ArduCopter Quad X и первого взлёта: [`WIRING_AND_SETUP_RU.md`](autopilot-v2/ardupilot-h743/WIRING_AND_SETUP_RU.md).

---

## Структура репозитория

- `autopilot-v2/` — полный комплект **Melfield Autopilot v2** (C11-ядро, патчи и `.hex` Betaflight 2026.6.2, CLI-пресеты, прошивка компаньона, 6-DOF симулятор, документация).
- `mesh-lab/` — радиосеть ESP-NOW, веб-станция (`tools/station_web.py`), логи полётов (`flights/`).
- `betaflight/` — исходные материалы и исторические настройки контроллера.
- `esp8266-laser-*` — ранние версии контроллера лазера.
- `site/` — веб-интерфейс и сайт проекта.
