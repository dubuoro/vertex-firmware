// Shared constants and small types of the motion-architecture spike (#20). Throwaway.
#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::spike
{

// Fixed by the step-generation spike (#12, docs/phases/00-spikes.md): 2 MHz step clock, 2 us STEP
// pulse, 64 x 1 KB ring, one byte per tick, STEP on bits 0..2 and DIR on bits 3..5 (X, Y, Z).
constexpr uint32_t TICK_HZ = 2'000'000;
constexpr int AXES = 3;
constexpr uint32_t PULSE_TICKS = 4;
constexpr uint32_t DIR_SETUP_TICKS = 4;
constexpr uint32_t DIR_HOLD_TICKS = 4;
constexpr size_t BUF_BYTES = 1024;
constexpr size_t RING_BUFS = 64;
constexpr int DIR_SHIFT = 3;
constexpr float STEPS_PER_MM = 80.0F;  // the assumption stated in #12
// Parts the generator loads ahead of the buffer it fills. The planner queue gives up this many
// places so that a pause can always hand them back (#48). The test environments of #63 override
// it to show what a smaller window does.
#ifndef WINDOW_PARTS_VALUE
#define WINDOW_PARTS_VALUE 16
#endif
constexpr size_t WINDOW_PARTS = WINDOW_PARTS_VALUE;

using Tick = uint64_t;

enum class Status : uint8_t
{
    Ok,
    QueueFull,
    ZeroLength,
    Busy,
};

/// Operations of the kind that transfer to the ESP32-S3, counted by hand at the sites that
/// perform them (a counter increment sits next to the operation). Host timings are not used.
struct OpCounts
{
    uint64_t fmul = 0;      // float multiply or add/sub (one FPU instruction each)
    uint64_t fdiv = 0;      // float divide
    uint64_t fsqrt = 0;     // float square root
    uint64_t i64mul = 0;    // 64-bit multiply
    uint64_t i64div = 0;    // 64-bit divide
    uint64_t i64other = 0;  // 64-bit add, subtract, shift or compare
    uint64_t isqrt = 0;     // integer square root of a 64-bit value (about 32 iterations)
    uint64_t steps = 0;     // step times produced
    uint64_t buffers = 0;   // buffers filled
    uint64_t parts = 0;     // block parts activated

    void clear() { *this = OpCounts{}; }
};

}  // namespace vertex::spike
