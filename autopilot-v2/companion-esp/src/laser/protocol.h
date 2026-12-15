#pragma once
#include <cstddef>
#include <cstdint>

namespace laser_control {
// Default D1 (GPIO5) on NodeMCU ESP8266 (matches VLishchenko/melfield 2026-12-07 hardware).
// Override with -DLASER_OUTPUT_PIN=... on ESP32 builds.
#ifdef LASER_OUTPUT_PIN
constexpr unsigned output_pin = LASER_OUTPUT_PIN;
#else
constexpr unsigned output_pin = 5;
#endif
constexpr std::uint32_t arm_timeout_ms = 2000;
struct Config { unsigned power = 0; unsigned duration_ms = 0; };
constexpr bool valid(Config config) {
    return config.power >= 1 && config.power <= 100 &&
           config.duration_ms >= 20 && config.duration_ms <= 10000;
}
struct Waveform { std::uint32_t high_us; std::uint32_t low_us; std::uint32_t duration_us; };
constexpr Waveform waveform(Config config) {
    const auto duration = config.duration_ms * 1000U;
    // 100% is one finite HIGH phase, not PWM with periodic LOW glitches.
    return config.power == 100 ? Waveform{duration, 0, duration}
                              : Waveform{config.power * 10U, 1000U - config.power * 10U, duration};
}
enum class State { Idle, Armed, Active };
enum class Command { Ping, Status, Stop, Arm, Pulse, Unsupported };
enum class Action { Pong, Status, Stop, Arm, Start, Busy, Unarmed, Reject };
struct Transition { State state; Action action; };
constexpr Transition decide(State state, Command command) {
    switch (command) {
        case Command::Ping: return {state, Action::Pong};
        case Command::Status: return {state, Action::Status};
        case Command::Stop: return {State::Idle, Action::Stop};
        case Command::Arm:
            if (state == State::Idle) return {State::Armed, Action::Arm};
            if (state == State::Active) return {state, Action::Busy};
            return {State::Idle, Action::Reject};
        case Command::Pulse:
            if (state == State::Armed) return {State::Active, Action::Start};
            if (state == State::Active) return {state, Action::Busy};
            return {State::Idle, Action::Unarmed};
        default: return {State::Idle, Action::Reject};
    }
}
constexpr State expireArm(State state, std::uint32_t elapsed_ms) {
    return state == State::Armed && elapsed_ms >= arm_timeout_ms ? State::Idle : state;
}
constexpr bool matches(const char* text, std::size_t length, const char* expected,
                       std::size_t expected_length) {
    if (length != expected_length || text == nullptr) return false;
    for (std::size_t i = 0; i < length; ++i) if (text[i] != expected[i]) return false;
    return true;
}
struct Request { Command command = Command::Unsupported; Config config{}; };
struct Number { unsigned value; std::size_t next; bool valid; };
constexpr Number number(const char* text, std::size_t length, std::size_t start, unsigned maximum) {
    if (start >= length || text[start] < '1' || text[start] > '9') return {0, start, false};
    unsigned value = 0;
    std::size_t i = start;
    for (; i < length && text[i] >= '0' && text[i] <= '9'; ++i) {
        const unsigned digit = text[i] - '0';
        if (value > (maximum - digit) / 10) return {0, i, false};
        value = value * 10 + digit;
        if (value > maximum) return {0, i, false};
    }
    return {value, i, true};
}
constexpr Request parse(const char* text, std::size_t length) {
    if (matches(text, length, "PING", 4)) return {Command::Ping, {}};
    if (matches(text, length, "STATUS", 6)) return {Command::Status, {}};
    if (matches(text, length, "STOP", 4)) return {Command::Stop, {}};
    if (matches(text, length, "PULSE", 5)) return {Command::Pulse, {}};
    if (length < 8 || !matches(text, 4, "ARM ", 4)) return {};
    const auto power = number(text, length, 4, 100);
    if (!power.valid || power.next >= length || text[power.next] != ' ') return {};
    const auto duration = number(text, length, power.next + 1, 10000);
    const Config config{power.value, duration.value};
    return duration.valid && duration.next == length && valid(config)
               ? Request{Command::Arm, config} : Request{};
}
struct Frame { char text[32]{}; std::size_t length = 0; bool discard = false; };
struct InputResult { Frame next; bool complete; bool abort; Request request; };
constexpr InputResult feed(Frame input, char value) {
    if (value == '\n') {
        const auto length = input.length > 0 && input.text[input.length - 1] == '\r'
                                ? input.length - 1 : input.length;
        return {Frame{}, !input.discard, false, input.discard ? Request{} : parse(input.text, length)};
    }
    if (input.discard) return {input, false, false, {}};
    if (input.length == sizeof(input.text) || (value != '\r' && (value < ' ' || value > '~'))) {
        return {Frame{{}, 0, true}, false, true, {}};
    }
    input.text[input.length] = value;
    ++input.length;
    return {input, false, false, {}};
}
}  // namespace laser_control
