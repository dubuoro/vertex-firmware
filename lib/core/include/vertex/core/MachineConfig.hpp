#pragma once

#include <cstdint>

namespace vertex::core
{

constexpr uint8_t AXIS_COUNT = 3;

struct AxisConfig
{
    float steps_per_mm;
    bool invert_direction;
    float min_mm;
    float max_mm;
    float max_speed_mm_s;
    float max_accel_mm_s2;
    uint16_t run_current_ma;  // RMS while it moves
    uint16_t hold_current_ma; // RMS at a standstill, at most the run current
    float homing_fast_mm_s;   // capped by max_speed_mm_s: the stop on a trigger has no deceleration
    float homing_slow_mm_s;   // the pass that sets the reference
    float homing_retract_mm;
};

struct HeaterConfig
{
    float thermistor_beta;
    float thermistor_r25_ohm;
    float pid_kp;
    float pid_ki;
    float pid_kd;
};

// The ceiling of the machine (configuration §1). The toolhead values are sent at the handshake.
struct MachineConfig
{
    AxisConfig axes[AXIS_COUNT];
    HeaterConfig bed;
    float bed_max_temp_c;
    HeaterConfig hotend;
    float extruder_steps_per_mm;
    uint16_t extruder_run_current_ma;
    uint16_t extruder_hold_current_ma;
    float extruder_max_speed_mm_s; // of filament, as the two below
    float extruder_max_accel_mm_s2;
    float extruder_max_jump_mm_s; // the most its speed changes at a junction
    float pressure_advance_max_s; // the most a job may set; 0 allows none
    float part_fan_min_duty;      // 0 to 1: a lower duty that is not 0 is raised to it
    uint16_t part_fan_kick_ms;    // full duty for this long at a start from rest
};

} // namespace vertex::core
