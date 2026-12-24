#pragma once

#include <cstdint>

#include "vertex/proto/Messages.hpp"

// The segments of the extruder stream (extrusion §2): the integer playback of one, and the encoder
// from planned step times. Both boards play with Replay, so what the encoder checks is what the
// toolhead does.

namespace vertex::proto
{

inline constexpr uint64_t STEP_TOLERANCE = 10;       // ticks, 5 us
inline constexpr uint32_t MIN_STEP_INTERVAL = 4;     // ticks
inline constexpr uint32_t MAX_STEP_INTERVAL = 65535; // ticks, what the field holds whole

// Times in 2^-16 tick.
struct Replay
{
    uint64_t phase = 0; // of the last step played, or of the anchor
    int64_t step = 0;   // to the next one
    int32_t add = 0;    // shifted
    uint32_t left = 0;  // steps of the segment not yet played

    constexpr void anchor(uint64_t tick)
    {
        phase = tick << 16U;
        left = 0;
    }
    constexpr void load(const Segment& s)
    {
        step = static_cast<int64_t>(s.interval) * 16; // from 16.12
        add = static_cast<int32_t>(s.add) * (int32_t{1} << s.shift);
        left = s.count;
    }
    // The tick of the next step of the segment. Only with steps left.
    constexpr uint64_t next()
    {
        phase += static_cast<uint64_t>(step);
        step += add;
        --left;
        return (phase + 0x8000U) >> 16U;
    }
};

namespace detail
{

// The segment of `m` steps from `from`: the interval reaches the first, the change of the interval
// makes the last one land on its time.
constexpr Segment segmentTo(const Replay& from, const uint64_t* ticks, uint32_t m, bool reverse)
{
    const int64_t first = static_cast<int64_t>((ticks[0] << 16U) - from.phase);
    Segment s;
    s.interval = static_cast<uint32_t>((first + 8) / 16);
    s.count = static_cast<uint16_t>(m);
    s.reverse = reverse;
    if (m > 1) {
        const int64_t span = static_cast<int64_t>((ticks[m - 1] << 16U) - from.phase);
        const int64_t excess = span - static_cast<int64_t>(m) * s.interval * 16;
        const int64_t pairs = static_cast<int64_t>(m) * (m - 1) / 2;
        const int64_t half = excess < 0 ? -pairs / 2 : pairs / 2;
        int64_t add = (excess + half) / pairs;
        // The finest scale that holds it, rounded.
        int64_t unit = 1;
        while (s.shift < MAX_ADD_SHIFT && (add > INT16_MAX * unit || add < -INT16_MAX * unit)) {
            ++s.shift;
            unit *= 2;
        }
        add = (add + (add < 0 ? -unit / 2 : unit / 2)) / unit;
        add = add > INT16_MAX ? INT16_MAX : (add < -INT16_MAX ? -INT16_MAX : add);
        s.add = static_cast<int16_t>(add);
    }
    return s;
}

// Whether every step of `s` is within the tolerance. `end` is left after the last one.
constexpr bool plays(const Replay& from, const Segment& s, const uint64_t* ticks, Replay& end)
{
    end = from;
    end.load(s);
    for (uint32_t i = 0; i < s.count; ++i) {
        if (end.step < static_cast<int64_t>(MIN_STEP_INTERVAL) << 16 ||
            end.step >= static_cast<int64_t>(MAX_STEP_INTERVAL + 1U) << 16) {
            return false;
        }
        const uint64_t at = end.next();
        const uint64_t off = at > ticks[i] ? at - ticks[i] : ticks[i] - at;
        if (off > STEP_TOLERANCE) {
            return false;
        }
    }
    return true;
}

} // namespace detail

// The longest segment from `replay` that plays ticks[0..n) within the tolerance, found by doubling
// and bisection. Returns the steps it covers, at least 1; `replay` ends after the last of them.
// Precondition: n > 0, and ticks[0] is MIN_STEP_INTERVAL to MAX_STEP_INTERVAL ticks after the
// phase of `replay`.
constexpr uint32_t encodeSegment(Replay& replay, const uint64_t* ticks, uint32_t n, bool reverse,
                                 Segment& out)
{
    const uint32_t most = n < MAX_SEGMENT_STEPS ? n : MAX_SEGMENT_STEPS;
    Replay end;
    const auto fits = [&](uint32_t m) {
        return detail::plays(replay, detail::segmentTo(replay, ticks, m, reverse), ticks, end);
    };
    uint32_t low = 1; // fits, by the precondition
    uint32_t high = 2;
    while (high <= most && fits(high)) {
        low = high;
        high *= 2;
    }
    high = high <= most ? high : most + 1U;
    while (high - low > 1) {
        const uint32_t mid = (low + high) / 2;
        if (fits(mid)) {
            low = mid;
        } else {
            high = mid;
        }
    }
    out = detail::segmentTo(replay, ticks, low, reverse);
    (void)detail::plays(replay, out, ticks, end);
    replay = end;
    return low;
}

} // namespace vertex::proto
