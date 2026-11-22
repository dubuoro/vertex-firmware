#include "vertex/motion/AxisMove.hpp"

#include <cmath>
#include <cstring>

namespace vertex::motion
{

constexpr unsigned PROBE = sizeof(double);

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
    (void)PROBE;
    step_bit_ = stepLane(axis);
    dir_bits_ = dir_high ? dirLane(axis) : 0;
    total_steps_ = static_cast<uint32_t>(steps_f);
    steps_emitted_ = 0;
    idle_buffers_ = 0;
    pulse_carry_ = 0;
    move_start_ = base_;
    steps_per_mm_ = steps_per_mm;
    accel_ = accel_mm_s2;
    total_dist_ = steps_f / steps_per_mm; // a whole number of steps, so the last one lands on D
    accel_dist_ = speed_mm_s * speed_mm_s / (2.0F * accel_mm_s2);
    if (2.0F * accel_dist_ >= total_dist_) { // triangular: never reaches the speed asked for
        accel_dist_ = total_dist_ / 2.0F;
        peak_speed_ = std::sqrt(accel_mm_s2 * total_dist_);
        cruise_dist_ = 0.0F;
    } else {
        peak_speed_ = speed_mm_s;
        cruise_dist_ = total_dist_ - 2.0F * accel_dist_;
    }
    total_time_ = 2.0F * (peak_speed_ / accel_mm_s2) + cruise_dist_ / peak_speed_;
    return core::Status::Ok;
}

uint32_t AxisMove::stepTick(uint32_t index) const
{
    const float s = static_cast<float>(index + 1U) / steps_per_mm_;
    float t = 0.0F;
    if (s <= accel_dist_) {
        t = std::sqrt(2.0F * s / accel_);
    } else if (s <= accel_dist_ + cruise_dist_) {
        t = peak_speed_ / accel_ + (s - accel_dist_) / peak_speed_;
    } else {
        const float remaining = total_dist_ > s ? total_dist_ - s : 0.0F;
        t = total_time_ - std::sqrt(2.0F * remaining / accel_);
    }
    return static_cast<uint32_t>(t * TICKS_PER_SECOND + 0.5F);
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
