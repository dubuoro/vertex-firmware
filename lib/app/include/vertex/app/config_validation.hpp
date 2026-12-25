#pragma once

#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/Status.hpp"

namespace vertex::app
{

// Bounds refuse the unphysical, they do not describe a machine; they are wide on purpose.
// NaN fails every comparison, so the same checks refuse it.
namespace limits
{
constexpr float STEPS_PER_MM_MAX = 5'000.0F;
constexpr float TRAVEL_MM_MAX = 2'000.0F;
constexpr float SPEED_MM_S_MAX = 1'000.0F;
constexpr float ACCEL_MM_S2_MAX = 100'000.0F;
constexpr uint16_t CURRENT_MA_MAX = 3'000;
constexpr float BETA_MIN = 1'000.0F;
constexpr float BETA_MAX = 10'000.0F;
constexpr float R25_OHM_MIN = 1'000.0F;
constexpr float R25_OHM_MAX = 1'000'000.0F;
constexpr float PID_MAX = 1'000.0F;
constexpr float BED_TEMP_C_MAX = 150.0F;
constexpr uint16_t FAN_KICK_MS_MAX = 5000;
} // namespace limits

namespace detail
{

constexpr bool validCurrents(uint16_t run_ma, uint16_t hold_ma)
{
    return run_ma <= limits::CURRENT_MA_MAX && hold_ma > 0 && hold_ma <= run_ma;
}

constexpr bool inRange(float v, float lo, float hi)
{
    return v >= lo && v <= hi;
}

constexpr bool positiveUpTo(float v, float hi)
{
    return v > 0.0F && v <= hi;
}

constexpr core::Status validateHeater(const core::HeaterConfig& h)
{
    if (!inRange(h.thermistor_beta, limits::BETA_MIN, limits::BETA_MAX)) {
        return core::Status::ThermistorBetaRange;
    }
    if (!inRange(h.thermistor_r25_ohm, limits::R25_OHM_MIN, limits::R25_OHM_MAX)) {
        return core::Status::ThermistorR25Range;
    }
    if (!inRange(h.pid_kp, 0.0F, limits::PID_MAX) || !inRange(h.pid_ki, 0.0F, limits::PID_MAX) ||
        !inRange(h.pid_kd, 0.0F, limits::PID_MAX)) {
        return core::Status::PidRange;
    }
    return core::Status::Ok;
}

} // namespace detail

// Range-checks every field and returns the first refusal (configuration §3).
[[nodiscard]] constexpr core::Status validate(const core::MachineConfig& c)
{
    for (const core::AxisConfig& a : c.axes) {
        if (!detail::positiveUpTo(a.steps_per_mm, limits::STEPS_PER_MM_MAX)) {
            return core::Status::StepsPerMmRange;
        }
        if (!detail::inRange(a.min_mm, -limits::TRAVEL_MM_MAX, limits::TRAVEL_MM_MAX) ||
            !detail::inRange(a.max_mm, -limits::TRAVEL_MM_MAX, limits::TRAVEL_MM_MAX) ||
            !(a.min_mm < a.max_mm)) {
            return core::Status::TravelLimitsRange;
        }
        if (!detail::positiveUpTo(a.max_speed_mm_s, limits::SPEED_MM_S_MAX)) {
            return core::Status::SpeedRange;
        }
        if (!detail::positiveUpTo(a.max_accel_mm_s2, limits::ACCEL_MM_S2_MAX)) {
            return core::Status::AccelRange;
        }
        if (!detail::validCurrents(a.run_current_ma, a.hold_current_ma)) {
            return core::Status::CurrentRange;
        }
        if (!detail::positiveUpTo(a.homing_fast_mm_s, a.max_speed_mm_s) ||
            !detail::positiveUpTo(a.homing_slow_mm_s, a.homing_fast_mm_s)) {
            return core::Status::HomingSpeedRange;
        }
        // A retract as long as the travel would leave the axis at the other end stop.
        if (!(a.homing_retract_mm > 0.0F && a.homing_retract_mm < a.max_mm - a.min_mm)) {
            return core::Status::HomingRetractRange;
        }
    }
    if (!detail::positiveUpTo(c.extruder_steps_per_mm, limits::STEPS_PER_MM_MAX)) {
        return core::Status::StepsPerMmRange;
    }
    if (!detail::validCurrents(c.extruder_run_current_ma, c.extruder_hold_current_ma)) {
        return core::Status::CurrentRange;
    }
    if (!detail::positiveUpTo(c.extruder_max_speed_mm_s, limits::SPEED_MM_S_MAX) ||
        !detail::positiveUpTo(c.extruder_max_jump_mm_s, c.extruder_max_speed_mm_s)) {
        return core::Status::SpeedRange;
    }
    if (!detail::positiveUpTo(c.extruder_max_accel_mm_s2, limits::ACCEL_MM_S2_MAX)) {
        return core::Status::AccelRange;
    }
    // Seconds: past one, a number is not a pressure advance.
    if (!(c.pressure_advance_max_s >= 0.0F && c.pressure_advance_max_s <= 1.0F)) {
        return core::Status::SpeedRange;
    }
    if (!(c.part_fan_min_duty >= 0.0F && c.part_fan_min_duty <= 1.0F) ||
        c.part_fan_kick_ms > limits::FAN_KICK_MS_MAX) {
        return core::Status::FanRange;
    }
    if (!detail::positiveUpTo(c.bed_max_temp_c, limits::BED_TEMP_C_MAX)) {
        return core::Status::BedMaxTempRange;
    }
    const core::Status bed = detail::validateHeater(c.bed);
    return bed != core::Status::Ok ? bed : detail::validateHeater(c.hotend);
}

} // namespace vertex::app
