# Сборка и настройка Melfield на **Matek H743-SLIM V4** / **DAKEFPV H743** + **ArduPilot (EKF3 + OptFlow + Guided)**

Эта инструкция позволяет за 30 минут перенести 10" лазерный дрон на **ArduCopter 4.5.x / 4.6.x** с сохранением твоей веб-станции **`station_web.py` (`http://localhost:8765`)**, радиосети **`ESP-NOW`** (`mesh-lab`), **`ESTOP`** и лазера!

---

## 1. Распиновка пайки (1-в-1 под наши `.param` пресеты)

### А. Основная плата — **Matek H743-SLIM V4** (таргет ArduPilot: `MatekH743`)
| Узел | Пин на узле | Площадка на **Matek H743-SLIM V4** | Порт ArduPilot | Примечание |
|---|---|---|---|---|
| **ESC 4-в-1** | `M1..M4`, `VBAT`, `GND`, `CURR` | Штатный 8-pin разъём `SH1.0` (`S1..S4`, `Vbat`, `G`, `Curr`) | `SERVO1..4` (DShot300) | **ВНИМАНИЕ!** Порядок моторов ArduCopter Quad X отличается от Betaflight — см. шаг 4! |
| **Matek 3901-L0X** *(или MTF-02P)* | `TX` → `RX4`, `RX` → `TX4`, `5V`, `GND` | **`RX4` / `TX4`** + `5V` + `G` | **`SERIAL6`** (`MSP`, `115200`) | Стрелка у линзы строго **вперёд (на нос)**! |
| **NodeMCU ESP8266** | `D7 (RX)` ← `TX1`, `D6 (TX)` → `RX1`, `5V`, `GND` | **`TX1` / `RX1`** + `5V` + `G` | **`SERIAL2`** (`MAVLink2`, `57600`) | Прошивка `pio run -e nodemcu_ardupilot -t upload` |
| **ESP32** *(если вместо NodeMCU)* | `GPIO26 (RX)` ← `TX1`, `GPIO27 (TX)` → `RX1`, `5V`, `GND` | **`TX1` / `RX1`** + `5V` + `G` | **`SERIAL2`** (`MAVLink2`, **`115200`**) | Прошивка `pio run -e esp32_ardupilot -t upload` + выставить `SERIAL2_BAUD = 115` |
| **MicroSD карта** | — | Слот на плате (FAT32, 8–32 ГБ, Class 10) | `LOG_BACKEND_TYPE = 1` | Пишет полные логи `EKF3` + вибрации + оптопоток |

### Б. Запасная плата — **DAKEFPV H743** (таргет ArduPilot: `DAKEFPVH743`)
| Узел | Площадка на **DAKEFPV H743** | Порт ArduPilot |
|---|---|---|
| **Matek 3901-L0X** | **`RX4` / `TX4`** + `5V` + `G` | **`SERIAL4`** (`MSP`, `115200`) |
| **NodeMCU / ESP32** | **`TX2` / `RX2`** + `5V` + `G` | **`SERIAL2`** (`MAVLink2`, `57600` / `115200`) |

> **Про компас (магнитометр):** ни на Matek H743-SLIM V4, ни на DAKEFPV H743 встроенного компаса нет. В пресетах уже настроен режим **`EK3_SRC1_YAW = 0` + `COMPASS_ENABLE = 0`** (ArduCopter 4.5/4.6 безопасно держит курс по гироскопу, а наша ESP автоматически шлёт `SET_GPS_GLOBAL_ORIGIN` при старте — вручную тыкать в Mission Planner не нужно!). Если позже захочешь 0° дрейфа на 10-минутных уличных полётах — подключи любой I2C-компас (`QMC5883L` / `RM3100`) на `DA1/CL1` и включи `COMPASS_ENABLE = 1`, `EK3_SRC1_YAW = 1`.

---

## 2. Прошивка полётника на ArduCopter (5 минут)

1. Установи **Mission Planner** (Windows).
2. Подключи `Matek H743-SLIM V4` по USB (при первом переходе с Betaflight — зажми кнопку `BOOT` на плате при подключении USB -> режим DFU, либо через `STM32CubeProgrammer` прошей `arducopter_with_bl.hex` для **`MatekH743`** с официального сервера https://firmware.ardupilot.org/Copter/stable/MatekH743/).
   - *Для DAKEFPV H743:* `https://firmware.ardupilot.org/Copter/stable/DAKEFPVH743/`.
3. После перезагрузки подключись в Mission Planner (COM-порт ArduPilot), зайди в **Config → Full Parameter List → Load from file**:
   - Для Matek: выбери [`params/matek_h743_slim_v4_10in_optflow.param`](params/matek_h743_slim_v4_10in_optflow.param) → **Write Params** → перезагрузи плату.
   - Для DAKEFPV: выбери [`params/dakefpv_h743_10in_optflow.param`](params/dakefpv_h743_10in_optflow.param) → **Write Params** → перезагрузи плату.
4. Пройди **Setup → Mandatory Hardware → Accel Calibration** (6 положений) и проверь напряжение батареи 6S по мультиметру (подстрой `BATT_VOLT_MULT`, если отличается на >0.1 В).

---

## 3. Прошивка ESP-компаньона на MAVLink (совместим с `station_web.py`!)

Из папки `companion-esp/`:
- Для **NodeMCU ESP8266**:
  ```powershell
  pio run -e nodemcu_ardupilot -t upload
  ```
- Для **ESP32**:
  ```powershell
  pio run -e esp32_ardupilot -t upload
  ```
*(После прошивки веб-станция `http://localhost:8765` работает **без единого изменения**: кнопки `АРМ`, `ДИЗАРМ`, `ВЗЛЁТ`, `вправо/влево`, `ПОСАДКА`, `ESTOP` и `ЛАЗЕР` теперь управляют ArduPilot в режиме `GUIDED`!)*

---

## 4. КРИТИЧНО: Порядок и вращение моторов (ВИНТЫ СНЯТЫ!)

В **ArduCopter Quad X** нумерация моторов отличается от Betaflight! Проверь через **Mission Planner → Setup → Optional Hardware → Motor Test** (5–8% газа, 2 сек, **ВИНТЫ СНЯТЫ**):

```text
   (M3: FL, CW  ↻)       (M1: FR, CCW ↺)
            \               /
             \    [НОС]    /
              \    ▲      /
               [  H743  ]
              /           \
             /             \
            /               \
   (M2: RL, CCW ↺)       (M4: RR, CW  ↻)
```

Если физические провода ESC подключены по распиновке Betaflight (`1=RR, 2=FR, 3=RL, 4=FL`), **НЕ нужно перепаивать провода** — просто переназначь выходы `SERVO1..4_FUNCTION` в параметрах ArduPilot:
- `SERVO1_FUNCTION = 36` (Motor 4 = Rear Right, если на `S1` висит задний правый)
- `SERVO2_FUNCTION = 33` (Motor 1 = Front Right)
- `SERVO3_FUNCTION = 34` (Motor 2 = Rear Left)
- `SERVO4_FUNCTION = 35` (Motor 3 = Front Left)

Проверь каждый мотор `A / B / C / D` в `Motor Test`, пока все 4 не совпадут 100% по позиции и направлению вращения!

---

## 5. Предполётная проверка датчиков и первый взлёт

1. **Проверка оптопотока и лидара (батарея подключена, винты сняты):**
   - В Mission Planner → **Flight Data → Status**:
     - `sonarrange` ≈ `0.24` м (растёт плавно при подъёме руками);
     - `opt_m_x`, `opt_m_y` живые при движении руками над полом;
     - `opt_qua` > `100` (из 255).
   - На `http://localhost:8765`: дрон `ONLINE`, `vbat ≈ 24.2 В`, `Готов к арму` (`disable = []`), `Связь со станцией: ЕСТЬ`.
2. **Первый привязной подлёт (винты затянуты, 24 В лазера ОТКЛЮЧЕНО, рука на `Пробел` = `ESTOP`):**
   - Взлёт на **`50 см`** → пауза 5 с (проверить, что висит «гвоздём» и `MOT_THST_HOVER` сам подстроился) → сдвиг `+20 см` вправо → `-20 см` влево → посадка!
3. **После первого висения:** вытащи MicroSD-карту из Matek H743-SLIM V4 — проверим `.bin` лог `VIBE` (уровень вибраций должен быть `< 15 м/с²`), `OF` (оптопоток), `CTUN` (высота и газ) и при необходимости дошлифуем `PSC_VELXY_*` и `INS_HNTCH_*`.
