#include "protocol.h"
using namespace laser_control;
static_assert(parse("ARM 50 100", 10).config.power == 50);
static_assert(parse("ARM 50 100", 10).config.duration_ms == 100);
static_assert(parse("ARM 1 20", 8).command == Command::Arm);
static_assert(parse("ARM 100 10000", 13).command == Command::Arm);
static_assert(parse("ARM 0 100", 9).command == Command::Unsupported);
static_assert(parse("ARM 101 100", 11).command == Command::Unsupported);
static_assert(parse("ARM 50 19", 9).command == Command::Unsupported);
static_assert(parse("ARM 50 10001", 12).command == Command::Unsupported);
static_assert(parse("ARM 050 100", 11).command == Command::Unsupported);
static_assert(parse("ARM +50 100", 11).command == Command::Unsupported);
static_assert(parse("ARM 50 0100", 11).command == Command::Unsupported);
static_assert(parse("ARM 50 100 ", 11).command == Command::Unsupported);
static_assert(parse("ARM 50 100 PULSE", 16).command == Command::Unsupported);
static_assert(parse("ARM 50 100\r", 11).command == Command::Unsupported);
static_assert(parse("ARM 9999999999999999999 100", 27).command == Command::Unsupported);
static_assert(parse("PULSE", 5).command == Command::Pulse);
static_assert(parse("STOP", 4).command == Command::Stop);
static_assert(parse("STATUS", 6).command == Command::Status);
static_assert(parse("PING", 4).command == Command::Ping);
static_assert(decide(State::Idle, Command::Pulse).action == Action::Unarmed);
static_assert(decide(State::Armed, Command::Pulse).state == State::Active);
static_assert(decide(State::Active, Command::Arm).action == Action::Busy);
static_assert(decide(State::Active, Command::Pulse).action == Action::Busy);
static_assert(decide(State::Armed, Command::Arm).state == State::Idle);
static_assert(decide(State::Active, Command::Unsupported).state == State::Idle);
static_assert(decide(State::Active, Command::Stop).state == State::Idle);
static_assert(expireArm(State::Armed, 1999) == State::Armed);
static_assert(expireArm(State::Armed, 2000) == State::Idle);
static_assert(expireArm(State::Active, 3000) == State::Active);
static_assert(waveform({50, 100}).high_us == 500);
static_assert(waveform({50, 100}).low_us == 500);
static_assert(waveform({1, 20}).high_us == 10);
static_assert(waveform({100, 10000}).high_us == 10000000);
static_assert(waveform({100, 10000}).low_us == 0);
static_assert(waveform({100, 10000}).duration_us == 10000000);
static_assert(10000000ULL * 80 < 0x80000000ULL, "Runtime must fit signed cycle deadline");
constexpr bool framingChecks() {
    Frame frame{};
    const char command[] = "ARM 50 100\r\n";
    for (unsigned i = 0; i < sizeof(command)-1; ++i) {
        const auto result = feed(frame, command[i]);
        frame = result.next;
        if (result.abort) return false;
        if (result.complete && result.request.config.power != 50) return false;
    }
    for (unsigned i = 0; i < 32; ++i) frame = feed(frame, 'X').next;
    const auto overflow = feed(frame, 'X');
    if (!overflow.abort || !overflow.next.discard) return false;
    frame = overflow.next;
    for (const char value : "PULSE") frame = feed(frame, value).next;
    const auto newline = feed(frame, '\n');
    if (newline.complete || newline.next.discard) return false;
    return feed(Frame{}, '\0').abort && feed(Frame{}, '\t').abort;
}
static_assert(framingChecks());

// --- проверки выстрела с пульта ---
#include "rc_link.h"
static_assert(rc::powerFromUs(900) == 1);
static_assert(rc::powerFromUs(1000) == 1);
static_assert(rc::powerFromUs(1500) == 51);
static_assert(rc::powerFromUs(1999) == 100);
static_assert(rc::powerFromUs(2000) == 100);
static_assert(rc::powerFromUs(2100) == 100);
static_assert(valid(Config{rc::powerFromUs(1000), rc::shot_ms}));
static_assert(valid(Config{rc::powerFromUs(2000), rc::shot_ms}));
static_assert(rc::rcRequest().bytes[5] == 105);
