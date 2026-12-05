#include "vertex/motion/AxisMove.hpp"

#include <cmath>
#include <cstring>

namespace vertex::motion
{

namespace
{

constexpr float Q32 = 4'294'967'296.0F;
constexpr uint64_t HALF_Q32 = 1ULL << 31U;

// The square root of x rounded to the nearest integer, by shifts and subtractions: no FPU, and no
// 64-bit division, which would be a library call.
__attribute__((always_inline)) inline uint32_t roundedSqrt(uint64_t x)
{
    uint64_t remainder = x;
    uint64_t root = 0;
    uint64_t bit = 1ULL << 62U;
    while (bit > remainder) {
        bit >>= 2U;
    }
    while (bit != 0) {
        if (remainder >= root + bit) {
            remainder -= root + bit;
            root = (root >> 1U) + bit;
        } else {
            root >>= 1U;
        }
        bit >>= 2U;
    }
    // x is above (root + 0.5)^2 exactly when the remainder exceeds the root.
    return static_cast<uint32_t>(remainder > root ? root + 1U : root);
}

} // namespace

core::Status AxisMove::plan(uint8_t axis, float distance_mm, bool dir_high, float steps_per_mm,
                            float speed_mm_s, float accel_mm_s2)
{
    if (!(steps_per_mm > 0.0F) || !(speed_mm_s > 0.0F) || !(accel_mm_s2 > 0.0F) ||
        !(distance_mm >= 0.0F) || axis >= 3) {
        return core::Status::Rejected;
    }
    // The rate cap is checked here because a check in fill() would sit in the interrupt.
    if (speed_mm_s * steps_per_mm > MAX_STEP_RATE) {
        return core::Status::SpeedRange;
    }
    const float steps_f = std::floor(distance_mm * steps_per_mm + 0.5F);
    if (steps_f > 4'000'000'000.0F) {
        return core::Status::Rejected;
    }
    const uint32_t steps = static_cast<uint32_t>(steps_f);
    const float total =
        steps_f / steps_per_mm; // a whole number of steps, so the last one lands on D
    float ramp = speed_mm_s * speed_mm_s / (2.0F * accel_mm_s2);
    const bool triangular = 2.0F * ramp >= total; // never reaches the speed asked for
    if (triangular) {
        ramp = total / 2.0F;
    }
    const float cruise = total - 2.0F * ramp;
    const float peak = triangular ? std::sqrt(accel_mm_s2 * total) : speed_mm_s;
    const float seconds = steps == 0 ? 0.0F : 2.0F * (peak / accel_mm_s2) + cruise / peak;
    if (!(seconds < MAX_MOVE_SECONDS)) {
        return core::Status::Rejected;
    }

    step_bit_ = stepLane(axis);
    dir_bits_ = dir_high ? dirLane(axis) : 0;
    total_steps_ = steps;
    steps_emitted_ = 0;
    idle_buffers_ = 0;
    pulse_carry_ = 0;
    move_start_ = base_;
    accel_steps_ = 0;
    cruise_end_step_ = 0;
    total_ticks_ = 0;
    ramp_ticks2_ = 0;
    cruise_start_q32_ = 0;
    cruise_period_q32_ = 0;
    if (steps == 0) {
        return core::Status::Ok;
    }
    accel_steps_ = static_cast<uint32_t>(ramp * steps_per_mm);
    // The deceleration takes as many whole steps as the acceleration. In integers: a float of the
    // distance left can end the cruise a step early and put the last two steps on one tick.
    cruise_end_step_ = triangular ? accel_steps_ : steps - accel_steps_ - 1U;
    // Each constant is bounded by the duration just checked only where its phase has a step.
    if (triangular || accel_steps_ > 0) {
        ramp_ticks2_ = static_cast<uint64_t>(2.0F * TICKS_PER_SECOND * TICKS_PER_SECOND /
                                             (steps_per_mm * accel_mm_s2));
    }
    if (triangular) {
        total_ticks_ = roundedSqrt(2ULL * steps * ramp_ticks2_);
    } else {
        cruise_period_q32_ =
            static_cast<uint64_t>(TICKS_PER_SECOND / (steps_per_mm * speed_mm_s) * Q32);
        cruise_start_q32_ =
            static_cast<uint64_t>(TICKS_PER_SECOND * speed_mm_s / (2.0F * accel_mm_s2) * Q32);
        // The deceleration mirrors the acceleration about the same cruise line, so they join.
        total_ticks_ = static_cast<uint32_t>(
            (steps * cruise_period_q32_ + 2U * cruise_start_q32_ + HALF_Q32) >> 32U);
    }
    return core::Status::Ok;
}

uint32_t AxisMove::stepTick(uint32_t index) const
{
    const uint32_t step = index + 1U;
    if (step <= accel_steps_) {
        return roundedSqrt(step * ramp_ticks2_);
    }
    if (step <= cruise_end_step_) {
        return static_cast<uint32_t>((cruise_start_q32_ + step * cruise_period_q32_ + HALF_Q32) >>
                                     32U);
    }
    return total_ticks_ - roundedSqrt((total_steps_ - step) * ramp_ticks2_);
}

void AxisMove::fillThunk(void* self, uint8_t* buffer)
{
    static_cast<AxisMove*>(self)->fill(buffer);
}

void AxisMove::fill(uint8_t* buffer)
{
    std::memset(buffer, dir_bits_, hal::STEP_BUFFER_BYTES);
    // A pulse that began in the previous buffer.
    for (uint32_t i = 0; i < pulse_carry_ && i < hal::STEP_BUFFER_BYTES; ++i) {
        buffer[i] = static_cast<uint8_t>(buffer[i] | step_bit_);
    }
    pulse_carry_ = 0;
    const uint64_t end = base_ + hal::STEP_BUFFER_BYTES;
    while (steps_emitted_ < total_steps_) {
        const uint64_t at = move_start_ + stepTick(steps_emitted_);
        if (at >= end) {
            break;
        }
        const uint32_t offset = static_cast<uint32_t>(at - base_);
        for (uint32_t j = 0; j < STEP_PULSE_TICKS; ++j) {
            if (offset + j < hal::STEP_BUFFER_BYTES) {
                buffer[offset + j] = static_cast<uint8_t>(buffer[offset + j] | step_bit_);
            } else {
                ++pulse_carry_;
            }
        }
        ++steps_emitted_;
    }
    if (finished() && pulse_carry_ == 0 && idle_buffers_ < 0xFFFF'FFFFU) {
        ++idle_buffers_;
    }
    base_ = end;
}

} // namespace vertex::motion
