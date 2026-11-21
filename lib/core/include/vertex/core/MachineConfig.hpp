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
    uint16_t current_ma;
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
    uint16_t extruder_current_ma;
};

} // namespace vertex::core
