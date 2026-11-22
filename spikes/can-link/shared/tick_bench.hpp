// The cost of the tick types of `core` on each board (issue #33, time §2). Throwaway.
//
// The same code on both boards, with the real `Tick` (64-bit absolute) and `Ticks` (32-bit duration) of
// lib/core and the 32-bit alternative with a wrap-safe comparison. The operands are volatile so that
// nothing is folded; each kernel is N iterations and the result is the cycle counter over them. "Loop only" is
// the loop with one volatile read and one addition, to subtract. The kernels are the operations of the segment
// player: schedule the next step, take a duration between two times, convert to microseconds.
#pragma once

#include <cstdint>

#include "vertex/core/Tick.hpp"

namespace tick_bench {

inline constexpr uint32_t N = 100000;
inline constexpr uint32_t KERNELS = 7;
inline constexpr const char* NAMES[KERNELS] = {
    "loop only",           "schedule, 32-bit wrap-safe", "schedule, 64-bit Tick", "duration, 32-bit",
    "duration, Tick - Tick", "to us, 32-bit",              "to us, 64-bit Tick",
};

inline volatile uint32_t v_interval = 37;
inline volatile uint32_t v_now32 = 0x80000000U;
inline volatile uint64_t v_now64 = 0x0000000180000000ULL;
inline volatile uint32_t v_prev32 = 12345;
inline volatile uint64_t v_prev64 = 0x0000000100003039ULL;

template <class Now>
__attribute__((noinline)) uint32_t kLoop(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        acc += v_interval;
    }
    *cycles = now() - t0;
    return acc;
}

template <class Now>
__attribute__((noinline)) uint32_t kSchedule32(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    uint32_t next = 0;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        next += v_interval;
        acc += static_cast<int32_t>(v_now32 - next) >= 0 ? 1U : 0U;
    }
    *cycles = now() - t0;
    return acc;
}

template <class Now>
__attribute__((noinline)) uint32_t kSchedule64(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    vertex::core::Tick next;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        next = next + vertex::core::Ticks(v_interval);
        acc += (vertex::core::Tick(v_now64) < next) ? 0U : 1U;
    }
    *cycles = now() - t0;
    return acc;
}

template <class Now>
__attribute__((noinline)) uint32_t kDuration32(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        acc += v_now32 - v_prev32;
    }
    *cycles = now() - t0;
    return acc;
}

template <class Now>
__attribute__((noinline)) uint32_t kDuration64(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        acc += (vertex::core::Tick(v_now64) - vertex::core::Tick(v_prev64)).count();
    }
    *cycles = now() - t0;
    return acc;
}

template <class Now>
__attribute__((noinline)) uint32_t kToUs32(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        acc += v_now32 / 2U;
    }
    *cycles = now() - t0;
    return acc;
}

template <class Now>
__attribute__((noinline)) uint32_t kToUs64(Now now, uint32_t* cycles)
{
    uint32_t acc = 0;
    const uint32_t t0 = now();
    for (uint32_t i = 0; i < N; ++i) {
        acc += static_cast<uint32_t>(vertex::core::Tick(v_now64).count() / 2U);
    }
    *cycles = now() - t0;
    return acc;
}

// All the kernels once; `cycles[k]` is the counter over N iterations of kernel k. Returns a sum so that none is removed.
template <class Now>
uint32_t runAll(Now now, uint32_t (&cycles)[KERNELS])
{
    uint32_t sum = 0;
    sum += kLoop(now, &cycles[0]);
    sum += kSchedule32(now, &cycles[1]);
    sum += kSchedule64(now, &cycles[2]);
    sum += kDuration32(now, &cycles[3]);
    sum += kDuration64(now, &cycles[4]);
    sum += kToUs32(now, &cycles[5]);
    sum += kToUs64(now, &cycles[6]);
    return sum;
}

}  // namespace tick_bench
