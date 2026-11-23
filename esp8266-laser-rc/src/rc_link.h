#pragma once
// Чтение каналов пульта из Betaflight по MSP v1 и правила выстрела с пульта.
#include <cstddef>
#include <cstdint>

namespace rc {
// Индексы в ответе MSP_RC: 0 roll, 1 pitch, 2 yaw, 3 throttle, 4 AUX1 (CH5) ...
constexpr unsigned ch_enable = 6;           // AUX3 = CH7, тумблер «лазер разрешён»
constexpr unsigned ch_fire = 7;             // AUX4 = CH8, тумблер «огонь»
constexpr unsigned ch_power = 8;            // AUX5 = CH9, колёсико S1 — мощность
constexpr unsigned channels_needed = 9;
constexpr unsigned max_channels = 18;

constexpr std::uint16_t switch_high_us = 1700;
constexpr std::uint32_t request_period_ms = 20;   // опрос 50 Гц
constexpr std::uint32_t link_timeout_ms = 200;    // нет ответа FC 200 мс → связи нет
constexpr unsigned shot_ms = 500;                 // длительность выстрела
constexpr std::uint32_t cooldown_ms = 1000;       // пауза после конца выстрела
constexpr unsigned max_power = 100;               // потолок мощности, %

// 1000 мкс → 1 %, 2000 мкс → 100 %, с ограничением сверху max_power.
constexpr unsigned powerFromUs(std::uint16_t us) {
    if (us <= 1000) return 1;
    const unsigned raw = us >= 2000 ? 100U : 1U + ((us - 1000U) * 99U + 500U) / 1000U;
    return raw > max_power ? max_power : raw;
}

constexpr std::uint8_t msp_rc = 105;

// Запрос MSP v1: '$' 'M' '<' size cmd crc, где crc = size ^ cmd.
struct Request { std::uint8_t bytes[6]; };
constexpr Request rcRequest() {
    return Request{{'$', 'M', '<', 0, msp_rc, static_cast<std::uint8_t>(0 ^ msp_rc)}};
}

// Разбор ответа '$' 'M' '>' size cmd payload crc. Возвращает true, когда пришёл
// целый MSP_RC с верной контрольной суммой и нужным числом каналов.
struct Parser {
    std::uint8_t state = 0, size = 0, cmd = 0, crc = 0, index = 0;
    std::uint8_t payload[2 * max_channels]{};
    std::uint16_t channels[max_channels]{};
    unsigned count = 0;

    bool feed(std::uint8_t b) {
        switch (state) {
            case 0: state = (b == '$') ? 1 : 0; return false;
            case 1: state = (b == 'M') ? 2 : 0; return false;
            case 2: state = (b == '>') ? 3 : 0; return false;
            case 3:
                size = b; crc = b; index = 0;
                state = (size <= sizeof(payload)) ? 4 : 0;
                return false;
            case 4:
                cmd = b; crc ^= b;
                state = size ? 5 : 6;
                return false;
            case 5:
                payload[index++] = b; crc ^= b;
                if (index == size) state = 6;
                return false;
            default:
                state = 0;
                if (b != crc || cmd != msp_rc || size / 2 < channels_needed) return false;
                count = size / 2;
                for (unsigned i = 0; i < count; ++i)
                    channels[i] = static_cast<std::uint16_t>(payload[2 * i] | (payload[2 * i + 1] << 8));
                return true;
        }
    }
};
}
