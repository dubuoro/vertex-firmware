// Host test of the machine configuration validation (#34, ADR 0003). The blob round trip
// belongs to the persisted format (#25) and is not tested here.
#include <cmath>
#include <unity.h>

#include "vertex/app/config_validation.hpp"

using namespace vertex;
using core::MachineConfig;
using core::Status;

void setUp() {}
void tearDown() {}

namespace
{

MachineConfig valid()
{
    const core::AxisConfig axis = {80.0F, false, 0.0F,  220.0F, 300.0F, 3000.0F,
                                   800,   400,   25.0F, 5.0F,   4.0F};
    const core::HeaterConfig heater = {3950.0F, 100'000.0F, 20.0F, 1.0F, 100.0F};
    MachineConfig c = {};
    for (core::AxisConfig& a : c.axes) {
        a = axis;
    }
    c.bed = heater;
    c.bed_max_temp_c = 110.0F;
    c.hotend = heater;
    c.extruder_steps_per_mm = 400.0F;
    c.extruder_run_current_ma = 600;
    c.extruder_hold_current_ma = 300;
    c.extruder_max_speed_mm_s = 30.0F;
    c.extruder_max_accel_mm_s2 = 1000.0F;
    c.extruder_max_jump_mm_s = 5.0F;
    c.pressure_advance_max_s = 0.1F;
    return c;
}

void expect(Status want, const MachineConfig& c)
{
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(want), static_cast<uint8_t>(app::validate(c)));
}

} // namespace

void test_valid_configuration_is_accepted()
{
    expect(Status::Ok, valid());
}

void test_the_extruder_limits_are_checked()
{
    MachineConfig c = valid();
    c.extruder_max_speed_mm_s = 0.0F;
    expect(Status::SpeedRange, c);
    c = valid();
    c.extruder_max_accel_mm_s2 = 0.0F;
    expect(Status::AccelRange, c);
    c = valid();
    c.extruder_max_jump_mm_s = c.extruder_max_speed_mm_s + 1.0F;
    expect(Status::SpeedRange, c);
}

void test_each_out_of_range_value_has_its_own_status()
{
    MachineConfig c = valid();
    c.axes[1].steps_per_mm = 0.0F;
    expect(Status::StepsPerMmRange, c);

    c = valid();
    c.axes[2].max_mm = c.axes[2].min_mm;
    expect(Status::TravelLimitsRange, c);

    c = valid();
    c.axes[0].max_speed_mm_s = app::limits::SPEED_MM_S_MAX + 1.0F;
    expect(Status::SpeedRange, c);

    c = valid();
    c.axes[0].max_accel_mm_s2 = -1.0F;
    expect(Status::AccelRange, c);

    c = valid();
    c.axes[1].run_current_ma = 0;
    expect(Status::CurrentRange, c);

    c = valid();
    c.axes[1].hold_current_ma = 0;
    expect(Status::CurrentRange, c);

    // A motor that holds with more than it runs with is a mistake.
    c = valid();
    c.axes[2].hold_current_ma = static_cast<uint16_t>(c.axes[2].run_current_ma + 1);
    expect(Status::CurrentRange, c);

    c = valid();
    c.extruder_hold_current_ma = 0;
    expect(Status::CurrentRange, c);

    c = valid();
    c.extruder_hold_current_ma = static_cast<uint16_t>(c.extruder_run_current_ma + 1);
    expect(Status::CurrentRange, c);

    c = valid();
    c.axes[1].homing_slow_mm_s = c.axes[1].homing_fast_mm_s + 1.0F;
    expect(Status::HomingSpeedRange, c);

    c = valid();
    c.axes[2].homing_fast_mm_s = c.axes[2].max_speed_mm_s + 1.0F;
    expect(Status::HomingSpeedRange, c);

    c = valid();
    c.axes[0].homing_retract_mm = 0.0F;
    expect(Status::HomingRetractRange, c);

    c = valid();
    c.axes[0].homing_retract_mm = c.axes[0].max_mm - c.axes[0].min_mm;
    expect(Status::HomingRetractRange, c);

    c = valid();
    c.extruder_steps_per_mm = 0.0F;
    expect(Status::StepsPerMmRange, c);

    c = valid();
    c.extruder_run_current_ma = app::limits::CURRENT_MA_MAX + 1;
    expect(Status::CurrentRange, c);

    c = valid();
    c.part_fan_min_duty = 1.5F;
    expect(Status::FanRange, c);

    c = valid();
    c.part_fan_kick_ms = app::limits::FAN_KICK_MS_MAX + 1;
    expect(Status::FanRange, c);

    c = valid();
    c.bed_max_temp_c = app::limits::BED_TEMP_C_MAX + 1.0F;
    expect(Status::BedMaxTempRange, c);

    c = valid();
    c.bed.thermistor_beta = 10.0F;
    expect(Status::ThermistorBetaRange, c);

    c = valid();
    c.hotend.thermistor_r25_ohm = 0.0F;
    expect(Status::ThermistorR25Range, c);

    c = valid();
    c.hotend.pid_kd = -0.1F;
    expect(Status::PidRange, c);
}

void test_range_limits_are_inclusive_and_nan_is_refused()
{
    MachineConfig c = valid();
    c.axes[0].steps_per_mm = app::limits::STEPS_PER_MM_MAX;
    c.axes[0].run_current_ma = app::limits::CURRENT_MA_MAX;
    c.axes[0].hold_current_ma = app::limits::CURRENT_MA_MAX; // as much as it runs with
    expect(Status::Ok, c);

    c.axes[0].steps_per_mm = NAN;
    expect(Status::StepsPerMmRange, c);

    c = valid();
    c.hotend.pid_kp = NAN;
    expect(Status::PidRange, c);
}

void test_an_inverted_travel_is_refused()
{
    MachineConfig c = valid();
    c.axes[0].min_mm = 10.0F;
    c.axes[0].max_mm = 5.0F;
    expect(Status::TravelLimitsRange, c);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_configuration_is_accepted);
    RUN_TEST(test_the_extruder_limits_are_checked);
    RUN_TEST(test_each_out_of_range_value_has_its_own_status);
    RUN_TEST(test_range_limits_are_inclusive_and_nan_is_refused);
    RUN_TEST(test_an_inverted_travel_is_refused);
    return UNITY_END();
}
