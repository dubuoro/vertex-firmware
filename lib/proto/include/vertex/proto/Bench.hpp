#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"
#include "vertex/hal/ICanBus.hpp"

// The commands of the bench environments (#106) and the frame that carries two of them to the
// toolhead. Parsed on the host so that a typo is a test failure, not a wasted bench run. The
// production images never call anything here.
namespace vertex::proto
{

enum class BenchCommand : uint8_t {
    AssertTask,
    AssertIsr,
    Dry,          // interrupts masked on core 1 for `arg` ms
    EraseGate,    // through FlashGate
    EraseWrapped, // through the wrapped ESP-IDF function
    EraseRaw,     // through the real function, no lock
    EstopRx,      // an ESTOP into the receive interrupt, then the state task stalled `arg` ms
    ThAssert,
    ThStall,     // the toolhead's state task stalled `arg` ms
    ThEstop,     // the toolhead latched as by a protection of its own, to time it (#210)
    ThRxDropped, // the frames the toolhead's receive ring refused since boot (#110)
    ThBoot,      // the toolhead asked to enter its bootloader (#95)
    ThQuery,     // the bootloader of the toolhead asked for its UUID
    Counters,
    Can,        // the bus-offs of the main board since boot (#211)
    Fill,       // the cost of the step fill and of the motion task since the last one
    Pause,      // the last brake in stream time, from the buffer being written at the M25
    HangState,  // the state task loops for good: the task watchdog is the only way out (#26)
    HangMotion, // the motion task is suspended for good: the ring runs dry
    Beat, // the longest gaps between passes of the planner and of the state task, then cleared
    Tmc,  // the current scale each driver of the main board applies now (#123)
    ChopSpread,  // the drivers of the main board in spreadCycle (#125)
    ChopStealth, // and back in stealthChop
    WifiDrop,    // the board leaves the network and rejoins by itself (#187)
    ThPass,      // the longest pass of the state task of the toolhead, then cleared (#167)
    ThQueue,     // the depth of the segment queue of the toolhead, then cleared (#65)
    ThDriver,    // the registers of the extruder driver, read back (#228)
    ThHeat,      // a hotend target of `arg` degC, 0 off, held by the control (#261)
    ThAdc,       // the count of the hotend sensor now, and the last one out of range (#258)
    Steps,       // the STEP pulses generated and seen on the pins since the last one (#368)
};

// Longest stall of each command, in ms. The main board's is under its interrupt watchdog of 300 ms;
// the toolhead's goes past its watchdog of 100 ms, to see the reset.
constexpr uint32_t BENCH_MAX_STALL_MAIN_MS = 200;
constexpr uint32_t BENCH_MAX_STALL_TOOLHEAD_MS = 800;
constexpr uint32_t BENCH_MAX_HEAT_C = 245; // the highest target of the hotend (ADR 0031)

// The longest interval between two marks since the last take(), in the unit of the marks.
struct LongestGap
{
    void mark(uint32_t now)
    {
        if (marked_ && now - last_ > longest_) { // unsigned: right across a wrap
            longest_ = now - last_;
        }
        last_ = now;
        marked_ = true;
    }
    uint32_t take()
    {
        const uint32_t longest = longest_;
        longest_ = 0;
        return longest;
    }

  private:
    uint32_t last_ = 0;
    uint32_t longest_ = 0;
    bool marked_ = false;
};

struct BenchLine
{
    BenchCommand command = BenchCommand::Counters;
    uint32_t arg = 0;
};

namespace detail
{

struct Word
{
    const char* text = nullptr;
    size_t size = 0;
};

constexpr bool is(const Word& w, const char* literal)
{
    size_t i = 0;
    for (; i < w.size; ++i) {
        if (literal[i] == '\0' || literal[i] != w.text[i]) {
            return false;
        }
    }
    return literal[i] == '\0';
}

// Up to three words after the `!`, split on spaces. A fourth is a syntax error.
inline size_t split(const char* line, Word (&words)[3])
{
    size_t count = 0;
    const char* p = line + 1;
    while (*p != '\0') {
        while (*p == ' ') {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        if (count == 3) {
            return 4;
        }
        words[count].text = p;
        while (*p != '\0' && *p != ' ') {
            ++p;
        }
        words[count].size = static_cast<size_t>(p - words[count].text);
        ++count;
    }
    return count;
}

// Digits only, one to four of them.
inline bool number(const Word& w, uint32_t& out)
{
    if (w.size == 0 || w.size > 4) {
        return false;
    }
    uint32_t value = 0;
    for (size_t i = 0; i < w.size; ++i) {
        if (w.text[i] < '0' || w.text[i] > '9') {
            return false;
        }
        value = value * 10U + static_cast<uint32_t>(w.text[i] - '0');
    }
    out = value;
    return true;
}

} // namespace detail

// ParseError for a line that is not a bench command, Rejected for a stall over the limit.
inline core::Status parseBenchLine(const char* line, BenchLine& out)
{
    detail::Word w[3];
    if (line[0] != '!') {
        return core::Status::ParseError;
    }
    const size_t n = detail::split(line, w);
    uint32_t arg = 0;
    if (n == 2 && detail::is(w[0], "assert") && detail::is(w[1], "task")) {
        out = {BenchCommand::AssertTask, 0};
    } else if (n == 2 && detail::is(w[0], "assert") && detail::is(w[1], "isr")) {
        out = {BenchCommand::AssertIsr, 0};
    } else if (n == 2 && detail::is(w[0], "erase") && detail::is(w[1], "gate")) {
        out = {BenchCommand::EraseGate, 0};
    } else if (n == 2 && detail::is(w[0], "erase") && detail::is(w[1], "wrapped")) {
        out = {BenchCommand::EraseWrapped, 0};
    } else if (n == 2 && detail::is(w[0], "erase") && detail::is(w[1], "raw")) {
        out = {BenchCommand::EraseRaw, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "assert")) {
        out = {BenchCommand::ThAssert, 0};
    } else if (n == 1 && detail::is(w[0], "fill")) {
        out = {BenchCommand::Fill, 0};
    } else if (n == 1 && detail::is(w[0], "steps")) {
        out = {BenchCommand::Steps, 0};
    } else if (n == 1 && detail::is(w[0], "pause")) {
        out = {BenchCommand::Pause, 0};
    } else if (n == 1 && detail::is(w[0], "counters")) {
        out = {BenchCommand::Counters, 0};
    } else if (n == 1 && detail::is(w[0], "can")) {
        out = {BenchCommand::Can, 0};
    } else if (n == 1 && detail::is(w[0], "tmc")) {
        out = {BenchCommand::Tmc, 0};
    } else if (n == 2 && detail::is(w[0], "chop") && detail::is(w[1], "spread")) {
        out = {BenchCommand::ChopSpread, 0};
    } else if (n == 2 && detail::is(w[0], "chop") && detail::is(w[1], "stealth")) {
        out = {BenchCommand::ChopStealth, 0};
    } else if (n == 2 && detail::is(w[0], "wifi") && detail::is(w[1], "drop")) {
        out = {BenchCommand::WifiDrop, 0};
    } else if (n == 1 && detail::is(w[0], "beat")) {
        out = {BenchCommand::Beat, 0};
    } else if (n == 2 && detail::is(w[0], "hang") && detail::is(w[1], "state")) {
        out = {BenchCommand::HangState, 0};
    } else if (n == 2 && detail::is(w[0], "hang") && detail::is(w[1], "motion")) {
        out = {BenchCommand::HangMotion, 0};
    } else if (n == 2 && (detail::is(w[0], "dry") || detail::is(w[0], "estop-rx")) &&
               detail::number(w[1], arg)) {
        if (arg > BENCH_MAX_STALL_MAIN_MS) {
            return core::Status::Rejected;
        }
        out = {detail::is(w[0], "dry") ? BenchCommand::Dry : BenchCommand::EstopRx, arg};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "estop")) {
        out = {BenchCommand::ThEstop, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "rx")) {
        out = {BenchCommand::ThRxDropped, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "pass")) {
        out = {BenchCommand::ThPass, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "adc")) {
        out = {BenchCommand::ThAdc, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "queue")) {
        out = {BenchCommand::ThQueue, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "drv")) {
        out = {BenchCommand::ThDriver, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "boot")) {
        out = {BenchCommand::ThBoot, 0};
    } else if (n == 2 && detail::is(w[0], "th") && detail::is(w[1], "query")) {
        out = {BenchCommand::ThQuery, 0};
    } else if (n == 3 && detail::is(w[0], "th") && detail::is(w[1], "stall") &&
               detail::number(w[2], arg)) {
        if (arg > BENCH_MAX_STALL_TOOLHEAD_MS) {
            return core::Status::Rejected;
        }
        out = {BenchCommand::ThStall, arg};
    } else if (n == 3 && detail::is(w[0], "th") && detail::is(w[1], "heat") &&
               detail::number(w[2], arg)) {
        if (arg > BENCH_MAX_HEAT_C) {
            return core::Status::Rejected;
        }
        out = {BenchCommand::ThHeat, arg};
    } else {
        return core::Status::ParseError;
    }
    return core::Status::Ok;
}

// What the segment queue of the toolhead came to since the last read (#65).
struct QueueStats
{
    uint32_t max = 0; // the most entries held after a push
    uint32_t dry = 0; // the segments that arrived with no step left to make
};

// The frame to the toolhead: inside the 0x001 to 0x3FF its filter takes, and over the identifiers
// of the link. Data: the command, then the stall in ms, little endian.
constexpr uint32_t BENCH_FRAME_ID = 0x3F0;
enum class BenchToolheadCommand : uint8_t {
    Assert = 1,
    Stall = 2,
    RxDropped = 3,
    Estop = 4,
    Pass = 5,
    Driver = 6, // answered with mres, CS_ACTUAL and GCONF, from the top: 8, 8 and 16 bits
    Queue = 7,  // answered with the QueueStats, max above dry, 16 bits each
    Adc = 9     // answered with the last count out of range above the count now, 16 bits each
};

constexpr hal::CanFrame makeBenchFrame(BenchToolheadCommand command, uint32_t stall_ms)
{
    hal::CanFrame f;
    f.id = BENCH_FRAME_ID;
    f.dlc = 3;
    f.data[0] = static_cast<uint8_t>(command);
    f.data[1] = static_cast<uint8_t>(stall_ms & 0xFFU);
    f.data[2] = static_cast<uint8_t>((stall_ms >> 8U) & 0xFFU);
    return f;
}

constexpr bool isBenchFrame(const hal::CanFrame& f)
{
    return f.id == BENCH_FRAME_ID && f.dlc == 3;
}

// The answer of the toolhead to `RxDropped`: one number, little endian. The main board takes it in
// its receive interrupt and keeps it out of the ring, so it is no message of the link.
constexpr uint32_t BENCH_REPLY_ID = 0x3F1;

constexpr hal::CanFrame makeBenchReply(uint32_t value)
{
    hal::CanFrame f;
    f.id = BENCH_REPLY_ID;
    f.dlc = 4;
    for (uint8_t i = 0; i < 4; ++i) {
        f.data[i] = static_cast<uint8_t>((value >> (8U * i)) & 0xFFU);
    }
    return f;
}

constexpr bool isBenchReply(const hal::CanFrame& f)
{
    return f.id == BENCH_REPLY_ID && f.dlc == 4;
}

constexpr uint32_t benchReplyValue(const hal::CanFrame& f)
{
    return static_cast<uint32_t>(f.data[0]) | (static_cast<uint32_t>(f.data[1]) << 8U) |
           (static_cast<uint32_t>(f.data[2]) << 16U) | (static_cast<uint32_t>(f.data[3]) << 24U);
}

// The admin query of Katapult for a bootloader with no node id, and its answer on the reply
// identifier: 0x20, the UUID in six bytes, the application byte (update section 3). The toolhead
// application answers neither.
constexpr hal::CanFrame makeBootloaderQuery()
{
    hal::CanFrame f;
    f.id = BENCH_FRAME_ID;
    f.dlc = 1;
    f.data[0] = 0x00;
    return f;
}

constexpr bool isBootloaderReply(const hal::CanFrame& f)
{
    return f.id == BENCH_REPLY_ID && f.dlc == 8 && f.data[0] == 0x20;
}

constexpr uint64_t bootloaderUuid(const hal::CanFrame& f)
{
    uint64_t uuid = 0;
    for (uint8_t i = 1; i <= 6; ++i) {
        uuid = (uuid << 8U) | f.data[i];
    }
    return uuid;
}

constexpr uint32_t benchStallMs(const hal::CanFrame& f)
{
    return static_cast<uint32_t>(f.data[1]) | (static_cast<uint32_t>(f.data[2]) << 8U);
}

} // namespace vertex::proto
