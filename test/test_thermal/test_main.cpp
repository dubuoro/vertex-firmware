// Host test of the protection of a heater (#258): each fault and each limit on both sides.
#include <cmath>
#include <unity.h>

#include "vertex/thermal/HeaterControl.hpp"
#include "vertex/thermal/HeaterProtection.hpp"

using namespace vertex;
using thermal::Fault;

void setUp() {}
void tearDown() {}

namespace
{

constexpr uint16_t ROOM = 3900; // about 26 degC
constexpr uint16_t HOT = 686;   // about 184 degC

struct Run
{
    thermal::HeaterProtection protection{thermal::Limits{}};
    uint64_t ticks = 0;

    Fault at(uint16_t count, float target, float after_s = 0.01f)
    {
        ticks += static_cast<uint64_t>(after_s * 2'000'000.0f);
        return protection.sample(count, target, core::Tick(ticks));
    }
    // Samples each 10 ms for `seconds`; the first fault, or None.
    Fault hold(uint16_t count, float target, float seconds)
    {
        Fault fault = Fault::None;
        for (uint32_t i = 0; fault == Fault::None && i < static_cast<uint32_t>(seconds * 100.0f);
             ++i) {
            fault = at(count, target);
        }
        return fault;
    }
};

void is(Fault expected, Fault got)
{
    TEST_ASSERT_EQUAL(static_cast<int>(expected), static_cast<int>(got));
}

// The count that reads `degrees`, the nearest from below the temperature.
uint16_t countFor(float degrees)
{
    uint16_t count = 4075;
    while (thermal::celsius(count) < degrees) {
        --count;
    }
    return count;
}

constexpr thermal::PidGains GAINS{20.4f, 1.53f, 76.5f};

// The block of the spike of #21: 40 W, 22 J/K, 0.15 W/K, a sensor 3 s behind.
struct Block
{
    float block = 25.0f;
    float sensor = 25.0f;
    float peak = 25.0f;
    float lowest = 1000.0f; // of the sensor, since settle()
    thermal::Pid pid;
    thermal::DutyAccumulator out;
    float duty = 0.0f;
    float sum = 0.0f;
    int slot = 0;

    void run(float target, float seconds, const thermal::PidGains& gains = GAINS)
    {
        for (int i = 0; i < static_cast<int>(seconds * 100.0f); ++i) {
            sum += sensor;
            if (++slot == 10) {
                duty = pid.update(sum / 10.0f, target, 0.1f, gains);
                sum = 0.0f;
                slot = 0;
            }
            const float power = out.step(duty) ? 40.0f : 0.0f;
            block += 0.01f * (power - 0.15f * (block - 25.0f)) / 22.0f;
            sensor += 0.01f * (block - sensor) / 3.0f;
            peak = sensor > peak ? sensor : peak;
            lowest = sensor < lowest ? sensor : lowest;
        }
    }
    void settle()
    {
        peak = sensor;
        lowest = sensor;
    }
};

} // namespace

void test_holds_200_and_overshoots_at_most_5()
{
    Block b;
    b.run(200.0f, 200.0f);
    TEST_ASSERT_TRUE(b.peak <= 205.0f);
    b.settle();
    b.run(200.0f, 300.0f);
    TEST_ASSERT_TRUE(b.lowest >= 198.0f && b.peak <= 202.0f);
}

void test_overshoot_at_the_highest_target()
{
    Block b;
    b.run(245.0f, 300.0f);
    TEST_ASSERT_TRUE(b.peak <= 250.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 245.0f, b.sensor);
}

void test_no_windup_after_a_long_saturation()
{
    thermal::Pid pid;
    for (int i = 0; i < 6000; ++i) { // 10 min cold at full duty
        TEST_ASSERT_EQUAL_FLOAT(1.0f, pid.update(25.0f, 200.0f, 0.1f, GAINS));
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(215.0f, 200.0f, 0.1f, GAINS));
}

void test_a_lowered_target_gives_no_power()
{
    Block b;
    b.run(245.0f, 300.0f);
    b.run(180.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.duty);
}

// The count the thermistor of the hotend gives at a temperature (hardware §2).
uint16_t countAt(float degrees)
{
    const float ohm = 100000.0f * std::exp(3950.0f * (1.0f / (degrees + 273.15f) - 1.0f / 298.15f));
    return static_cast<uint16_t>(4095.0f * ohm / (ohm + 4700.0f) + 0.5f);
}

// The protection over what the control really does, going down as well as up.
void test_the_protection_is_quiet_as_the_target_changes()
{
    Block b;
    thermal::HeaterProtection protection{thermal::Limits{}};
    uint64_t ticks = 0;
    const float targets[] = {200.0f, 245.0f, 180.0f, 60.0f, 200.0f, 206.0f, 100.0f};
    for (const float target : targets) {
        for (int i = 0; i < 40000; ++i) { // 400 s
            b.run(target, 0.01f);
            ticks += 20000;
            is(Fault::None, protection.sample(countAt(b.sensor), target, core::Tick(ticks)));
        }
    }
}

void test_target_zero_and_reset_clear_the_integral()
{
    thermal::Pid pid;
    const thermal::PidGains only_i{0.0f, 1.0f, 0.0f};
    for (int i = 0; i < 100; ++i) {
        pid.update(190.0f, 200.0f, 0.1f, only_i);
    }
    TEST_ASSERT_TRUE(pid.update(200.0f, 200.0f, 0.1f, only_i) > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(200.0f, 0.0f, 0.1f, only_i));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(200.0f, 200.0f, 0.1f, only_i));
    pid.update(190.0f, 200.0f, 0.1f, only_i);
    pid.reset();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(200.0f, 200.0f, 0.1f, only_i));
}

void test_no_gains_no_heat()
{
    Block b;
    b.run(200.0f, 30.0f, {0.0f, 0.0f, 0.0f});
    TEST_ASSERT_EQUAL_FLOAT(25.0f, b.block);
}

void test_the_mean_of_the_slots_is_the_duty()
{
    const float duties[] = {0.0f, 0.004f, 0.3f, 0.5f, 0.999f, 1.0f};
    for (const float duty : duties) {
        thermal::DutyAccumulator out;
        int on = 0;
        for (int i = 0; i < 1000; ++i) {
            on += out.step(duty) ? 1 : 0;
        }
        TEST_ASSERT_INT_WITHIN(1, static_cast<int>(duty * 1000.0f + 0.5f), on);
    }
}

void test_sensor_limits()
{
    is(Fault::Sensor, Run{}.at(4076, 0.0f));
    is(Fault::Sensor, Run{}.at(20, 0.0f));
    is(Fault::Sensor, Run{}.at(0, 0.0f));
    is(Fault::None, Run{}.at(4075, 0.0f));
    is(Fault::OverTemp, Run{}.at(21, 0.0f));
}

void test_over_temperature()
{
    is(Fault::OverTemp, Run{}.at(255, 0.0f)); // 255 degC
    is(Fault::None, Run{}.at(256, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 255.0f, thermal::celsius(255));
}

void test_celsius()
{
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 25.0f, thermal::celsius(3909)); // 100 kOhm
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 26.4f, thermal::celsius(ROOM));
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 250.0f, thermal::celsius(273));
}

void test_no_rise()
{
    Run run;
    is(Fault::None, run.hold(ROOM, 200.0f, 19.9f));
    is(Fault::Runaway, run.hold(ROOM, 200.0f, 0.2f));
}

void test_rise_keeps_it_quiet()
{
    Run run;
    float degrees = 30.0f;
    for (int i = 0; i < 10; ++i) {
        is(Fault::None, run.hold(countFor(degrees), 200.0f, 19.0f));
        degrees += 2.5f;
    }
}

void test_drift()
{
    const float target = thermal::celsius(HOT);
    const uint16_t low = countFor(target - 15.0f); // 10 degC under the band
    Run run;
    is(Fault::None, run.hold(HOT, target, 1.0f));
    is(Fault::None, run.hold(low, target, 11.5f));
    is(Fault::None, run.hold(HOT, target, 1.0f)); // back in the band: the sum starts again
    is(Fault::None, run.hold(low, target, 11.5f));
    is(Fault::Runaway, run.hold(low, target, 1.0f));
}

void test_target_change_restarts()
{
    Run run;
    is(Fault::None, run.hold(ROOM, 200.0f, 15.0f));
    is(Fault::None, run.hold(ROOM, 210.0f, 15.0f));
}

void test_late_sample_capped()
{
    const float target = thermal::celsius(HOT);
    Run run;
    is(Fault::None, run.hold(HOT, target, 1.0f));
    is(Fault::None, run.at(countFor(target - 15.0f), target, 60.0f));
}

void test_off_is_quiet()
{
    Run run;
    is(Fault::None, run.hold(ROOM, 0.0f, 100.0f));
    is(Fault::None, run.hold(HOT, 0.0f, 100.0f));
}

// The bed: 33 kOhm pull-up, and an ADC that saturates near 3.1 V (#262).
constexpr thermal::Thermistor BED{3950.0f, 100000.0f, 33000.0f};

void test_the_thermistor_of_the_bed()
{
    TEST_ASSERT_UINT16_WITHIN(2, 3079, thermal::countAt(25.0f, BED));
    TEST_ASSERT_UINT16_WITHIN(2, 1759, thermal::countAt(60.0f, BED));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 60.0f, thermal::celsius(1759, BED));
}

void test_the_limits_of_the_bed()
{
    const thermal::Limits limits = thermal::bedLimits(BED, 110.0f);
    thermal::HeaterProtection protection{limits};
    // 3847 is 3.1 V, where the ADC saturates: an open sensor, not a cold bed.
    is(Fault::Sensor, protection.sample(3847, 0.0f, core::Tick(0)));
    is(Fault::OverTemp, protection.sample(thermal::countAt(111.0f, BED), 0.0f, core::Tick(1)));
    is(Fault::None, protection.sample(thermal::countAt(109.0f, BED), 0.0f, core::Tick(2)));
}

void test_a_bed_has_60_s_to_gain_2_degc()
{
    thermal::HeaterProtection protection{thermal::bedLimits(BED, 110.0f)};
    const uint16_t room = thermal::countAt(25.0f, BED);
    Fault fault = Fault::None;
    uint32_t samples = 0;
    while (fault == Fault::None && samples < 7000) {
        ++samples; // one each 10 ms
        fault = protection.sample(room, 60.0f, core::Tick(uint64_t{samples} * 20000U));
    }
    is(Fault::Runaway, fault);
    TEST_ASSERT_UINT32_WITHIN(2, 6001, samples);
}

// The integral alone, 40 degC under the target: it waits while the heater climbs by itself.
void test_no_integration_while_rising_faster_than_the_limit()
{
    thermal::Pid pid{0.1f};
    const thermal::PidGains only_i{0.0f, 0.5f, 0.0f};
    float temp = 20.0f;
    float out = 0.0f;
    for (int i = 0; i < 30; ++i) { // 1 degC/s, for the slope to be known
        out = pid.update(temp += 0.1f, 60.0f, 0.1f, only_i);
    }
    const float rising = out;
    for (int i = 0; i < 30; ++i) {
        out = pid.update(temp += 0.1f, 60.0f, 0.1f, only_i);
    }
    TEST_ASSERT_EQUAL_FLOAT(rising, out);
    for (int i = 0; i < 100; ++i) { // at rest
        out = pid.update(temp, 60.0f, 0.1f, only_i);
    }
    TEST_ASSERT_TRUE(out > rising + 0.1f);
}

void test_relay_switches_around_the_target()
{
    thermal::Relay relay;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, relay.update(20.0f, 0.1f)); // not started
    relay.start(60.0f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, relay.update(20.0f, 0.1f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, relay.update(61.1f, 0.1f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, relay.update(59.5f, 0.1f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, relay.update(58.9f, 0.1f));
    relay.reset();
    TEST_ASSERT_FALSE(relay.active());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, relay.update(20.0f, 0.1f));
}

void test_relay_gains_of_a_known_oscillation()
{
    thermal::Relay relay;
    relay.start(60.0f);
    // A triangle of 56 to 64 degC every 40 s, at 0.1 s: it switches off at 61, 126 samples in.
    for (uint32_t i = 0; i < 1800; ++i) {
        const uint32_t phase = i % 400U;
        const float temp = phase < 200U ? 56.0f + 0.04f * static_cast<float>(phase)
                                        : 64.0f - 0.04f * static_cast<float>(phase - 200U);
        (void)relay.update(temp, 0.1f);
        if (i == 1700) {
            TEST_ASSERT_FALSE(relay.done()); // the fourth full cycle is not over
        }
    }
    TEST_ASSERT_TRUE(relay.done());
    TEST_ASSERT_TRUE(relay.active());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, relay.update(20.0f, 0.1f));
    TEST_ASSERT_FLOAT_WITHIN(0.25f, 24.35f, relay.gains().kp);
    TEST_ASSERT_FLOAT_WITHIN(0.012f, 1.217f, relay.gains().ki);
    TEST_ASSERT_FLOAT_WITHIN(1.2f, 121.7f, relay.gains().kd);
}

// The relay formula on this bed: 25.514, 0.322, 505.4 missed its band, and the rule held it.
void test_the_bed_takes_no_derivative_and_three_times_the_integral()
{
    const thermal::PidGains gains = thermal::bedGains({25.514f, 0.322f, 505.4f});
    TEST_ASSERT_EQUAL_FLOAT(25.514f, gains.kp);
    TEST_ASSERT_EQUAL_FLOAT(0.966f, gains.ki);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, gains.kd);
}

void test_relay_tunes_a_simulated_heater()
{
    constexpr uint32_t DELAY = 50; // 5 s of dead time
    float delayed[DELAY] = {};
    float temp = 25.0f;
    thermal::Relay relay;
    relay.start(60.0f);
    for (uint32_t i = 0; i < 12000 && !relay.done(); ++i) {
        const float duty = delayed[i % DELAY];
        delayed[i % DELAY] = relay.update(temp, 0.1f);
        temp += (40.0f * duty - 0.15f * (temp - 25.0f)) / 22.0f * 0.1f;
    }
    TEST_ASSERT_TRUE(relay.done());
    TEST_ASSERT_TRUE(relay.gains().kp > 0.0f);
    TEST_ASSERT_TRUE(relay.gains().ki > 0.0f);
    TEST_ASSERT_TRUE(relay.gains().kd > 0.0f);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_sensor_limits);
    RUN_TEST(test_over_temperature);
    RUN_TEST(test_celsius);
    RUN_TEST(test_no_rise);
    RUN_TEST(test_rise_keeps_it_quiet);
    RUN_TEST(test_drift);
    RUN_TEST(test_target_change_restarts);
    RUN_TEST(test_late_sample_capped);
    RUN_TEST(test_off_is_quiet);
    RUN_TEST(test_holds_200_and_overshoots_at_most_5);
    RUN_TEST(test_overshoot_at_the_highest_target);
    RUN_TEST(test_no_windup_after_a_long_saturation);
    RUN_TEST(test_a_lowered_target_gives_no_power);
    RUN_TEST(test_the_protection_is_quiet_as_the_target_changes);
    RUN_TEST(test_target_zero_and_reset_clear_the_integral);
    RUN_TEST(test_no_gains_no_heat);
    RUN_TEST(test_the_mean_of_the_slots_is_the_duty);
    RUN_TEST(test_the_thermistor_of_the_bed);
    RUN_TEST(test_the_limits_of_the_bed);
    RUN_TEST(test_a_bed_has_60_s_to_gain_2_degc);
    RUN_TEST(test_no_integration_while_rising_faster_than_the_limit);
    RUN_TEST(test_relay_switches_around_the_target);
    RUN_TEST(test_relay_gains_of_a_known_oscillation);
    RUN_TEST(test_relay_tunes_a_simulated_heater);
    RUN_TEST(test_the_bed_takes_no_derivative_and_three_times_the_integral);
    return UNITY_END();
}
