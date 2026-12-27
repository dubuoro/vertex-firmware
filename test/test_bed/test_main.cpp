// Host test of the control and protection of the bed heater (#262), against a simulated bed.
#include <unity.h>

#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/app/BedHeater.hpp"
#include "vertex/thermal/HeaterProtection.hpp"

using namespace vertex;
using thermal::Fault;

void setUp() {}
void tearDown() {}

namespace
{

constexpr thermal::Thermistor BED{3950.0f, 100000.0f, 33000.0f};
constexpr core::HeaterConfig CONFIG{3950.0f, 100000.0f, 42.6f, 1.53f, 0.0f};

struct Rig
{
    host::FakeHeaterSensor sensor;
    host::FakeHeater heater;
    core::EstopLatch latch;
    app::BedHeater bed{sensor, heater, latch};
    uint64_t ticks = 0;
    // 1 K/s at full duty; at full duty it settles 85 degC over the room.
    float degrees = 25.0f;
    float peak = 25.0f;
    float lowest = 1000.0f;

    Rig()
    {
        bed.configure(CONFIG, 110.0f);
        sensor.count = thermal::countAt(degrees, BED);
    }
    // One pass of 10 ms.
    Fault pass()
    {
        ticks += 20000;
        const Fault fault = bed.poll(core::Tick(ticks));
        degrees += 0.01f * ((heater.on() ? 1.0f : 0.0f) - (degrees - 25.0f) / 85.0f);
        sensor.count = thermal::countAt(degrees, BED);
        peak = degrees > peak ? degrees : peak;
        lowest = degrees < lowest ? degrees : lowest;
        return fault;
    }
    Fault run(float seconds)
    {
        Fault fault = Fault::None;
        for (int i = 0; fault == Fault::None && i < static_cast<int>(seconds * 100.0f); ++i) {
            fault = pass();
        }
        return fault;
    }
};

void is(Fault expected, Fault got)
{
    TEST_ASSERT_EQUAL(static_cast<int>(expected), static_cast<int>(got));
}

void ok(core::Status status)
{
    TEST_ASSERT_EQUAL(static_cast<int>(core::Status::Ok), static_cast<int>(status));
}

} // namespace

void test_a_calibration_tunes_the_bed_and_leaves_it_off()
{
    Rig rig;
    thermal::PidGains gains{};
    TEST_ASSERT_FALSE(rig.bed.calibrated(gains));
    ok(rig.bed.calibrate(60.0f));
    TEST_ASSERT_TRUE(rig.bed.calibrating());
    TEST_ASSERT_EQUAL_FLOAT(60.0f, rig.bed.target());
    for (int i = 0; rig.bed.calibrating() && i < 120000; ++i) {
        is(Fault::None, rig.pass());
    }
    TEST_ASSERT_TRUE(rig.bed.calibrated(gains));
    TEST_ASSERT_TRUE(gains.kp > 0.0f && gains.ki > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, gains.kd); // the rule of the bed (ADR 0033)
    TEST_ASSERT_TRUE(rig.peak > 61.0f);      // the relay swung around the target
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.bed.target());
    TEST_ASSERT_FALSE(rig.heater.on());
    is(Fault::None, rig.run(5.0f));
    TEST_ASSERT_FALSE(rig.heater.on());
    ok(rig.bed.setTarget(50.0f)); // a new target forgets the result
    TEST_ASSERT_FALSE(rig.bed.calibrated(gains));
}

void test_a_calibration_is_refused_out_of_range_and_ends_with_off_or_a_fault()
{
    Rig rig;
    thermal::PidGains gains{};
    for (const float target : {0.0f, -1.0f, rig.bed.highestTarget() + 1.0f}) {
        TEST_ASSERT_EQUAL(static_cast<int>(core::Status::BedTargetRange),
                          static_cast<int>(rig.bed.calibrate(target)));
    }
    TEST_ASSERT_FALSE(rig.bed.calibrating());
    ok(rig.bed.calibrate(60.0f));
    is(Fault::None, rig.run(2.0f));
    TEST_ASSERT_TRUE(rig.heater.on());
    rig.bed.off();
    TEST_ASSERT_FALSE(rig.bed.calibrating());
    TEST_ASSERT_FALSE(rig.heater.on());
    TEST_ASSERT_FALSE(rig.bed.calibrated(gains));
    ok(rig.bed.calibrate(60.0f));
    rig.sensor.fail = true;
    is(Fault::Sensor, rig.run(1.0f));
    TEST_ASSERT_FALSE(rig.bed.calibrating());
}

void test_holds_60_within_1_for_10_min_with_overshoot_at_most_3()
{
    Rig rig;
    ok(rig.bed.setTarget(60.0f));
    is(Fault::None, rig.run(300.0f));
    TEST_ASSERT_TRUE(rig.peak <= 63.0f);
    rig.peak = rig.degrees;
    rig.lowest = rig.degrees;
    is(Fault::None, rig.run(600.0f));
    TEST_ASSERT_TRUE(rig.lowest >= 59.0f && rig.peak <= 61.0f);
}

void test_the_pin_switches_on_at_most_once_a_second()
{
    Rig rig;
    ok(rig.bed.setTarget(60.0f));
    is(Fault::None, rig.run(300.0f));
    int rises = 0;
    int on = 0;
    bool was = rig.heater.on();
    for (int i = 0; i < 1000; ++i) {
        is(Fault::None, rig.pass());
        rises += rig.heater.on() && !was ? 1 : 0;
        on += rig.heater.on() ? 1 : 0;
        was = rig.heater.on();
    }
    TEST_ASSERT_TRUE(on > 0);
    TEST_ASSERT_TRUE(rises <= 10);
}

void test_target_over_the_highest_is_refused()
{
    Rig rig;
    TEST_ASSERT_EQUAL_FLOAT(100.0f, rig.bed.highestTarget());
    ok(rig.bed.setTarget(100.0f));
    TEST_ASSERT_EQUAL(static_cast<int>(core::Status::BedTargetRange),
                      static_cast<int>(rig.bed.setTarget(100.5f)));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, rig.bed.target());
}

void test_a_tripped_latch_leaves_the_pin_low()
{
    Rig rig;
    ok(rig.bed.setTarget(60.0f));
    is(Fault::None, rig.run(1.0f));
    TEST_ASSERT_TRUE(rig.heater.on());
    rig.latch.trip(core::EstopReason::Console);
    (void)rig.pass();
    TEST_ASSERT_FALSE(rig.heater.on());
}

// A heater whose switching is met by a stop, as by an interrupt between the check and the pin.
class TrippingHeater final : public hal::IHeater
{
  public:
    explicit TrippingHeater(core::EstopLatch& latch) : latch_(latch) {}
    void set(bool on) override
    {
        on_ = on;
        if (on) {
            latch_.trip(core::EstopReason::Console);
        }
    }
    void off() override { on_ = false; }
    bool on() const override { return on_; }

  private:
    core::EstopLatch& latch_;
    bool on_ = false;
};

void test_a_stop_as_the_pin_rises_leaves_it_low()
{
    host::FakeHeaterSensor sensor;
    core::EstopLatch latch;
    TrippingHeater heater{latch};
    app::BedHeater bed{sensor, heater, latch};
    bed.configure(CONFIG, 110.0f);
    sensor.count = thermal::countAt(25.0f, BED);
    ok(bed.setTarget(60.0f));
    for (int i = 1; i <= 100 && !latch.tripped(); ++i) {
        (void)bed.poll(core::Tick(uint64_t(i) * 20000U));
    }
    TEST_ASSERT_TRUE(latch.tripped()); // the duty did switch the pin
    TEST_ASSERT_FALSE(heater.on());
}

void test_a_failed_read_is_a_sensor_fault_with_the_pin_low()
{
    Rig rig;
    ok(rig.bed.setTarget(60.0f));
    is(Fault::None, rig.run(1.0f));
    rig.sensor.fail = true;
    is(Fault::None, rig.pass());
    TEST_ASSERT_FALSE(rig.heater.on()); // low from the first bad sample
    is(Fault::None, rig.pass());
    is(Fault::Sensor, rig.pass());
    TEST_ASSERT_FALSE(rig.heater.on());
    TEST_ASSERT_FALSE(rig.bed.reading().known);
}

// Noise on the input, one sample or two, is not a sensor fault (#303); three in a row are.
void test_only_three_bad_samples_in_a_row_are_a_fault()
{
    Rig rig;
    ok(rig.bed.setTarget(60.0f));
    is(Fault::None, rig.run(1.0f));
    for (int burst = 0; burst < 10; ++burst) {
        for (int i = 0; i < 2; ++i) {
            rig.sensor.count = 3847; // saturated, as an open sensor
            is(Fault::None, rig.pass());
            TEST_ASSERT_FALSE(rig.heater.on());
        }
        is(Fault::None, rig.pass()); // a good one starts the count again
    }
    for (int i = 0; i < 2; ++i) {
        rig.sensor.count = 3847;
        is(Fault::None, rig.pass());
    }
    rig.sensor.count = 3847;
    is(Fault::Sensor, rig.pass());
}

// The window of the PWM, so that both halves of its switching are in every reading.
void test_the_reading_is_the_mean_of_the_last_1_s()
{
    Rig rig;
    for (int i = 1; i <= 200; ++i) {
        rig.sensor.count = i > 150 ? 1759 : 1700;
        (void)rig.bed.poll(core::Tick(uint64_t(i) * 20000U));
    }
    const float mean = (thermal::celsius(1759, BED) + thermal::celsius(1700, BED)) / 2.0f;
    TEST_ASSERT_TRUE(rig.bed.reading().known);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, mean, rig.bed.reading().celsius);
}

void test_off_clears_the_target_and_the_pin()
{
    Rig rig;
    ok(rig.bed.setTarget(60.0f));
    is(Fault::None, rig.run(1.0f));
    rig.bed.off();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.bed.target());
    TEST_ASSERT_FALSE(rig.heater.on());
    is(Fault::None, rig.run(1.0f));
    TEST_ASSERT_FALSE(rig.heater.on());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_holds_60_within_1_for_10_min_with_overshoot_at_most_3);
    RUN_TEST(test_target_over_the_highest_is_refused);
    RUN_TEST(test_a_tripped_latch_leaves_the_pin_low);
    RUN_TEST(test_a_stop_as_the_pin_rises_leaves_it_low);
    RUN_TEST(test_a_failed_read_is_a_sensor_fault_with_the_pin_low);
    RUN_TEST(test_only_three_bad_samples_in_a_row_are_a_fault);
    RUN_TEST(test_the_reading_is_the_mean_of_the_last_1_s);
    RUN_TEST(test_off_clears_the_target_and_the_pin);
    RUN_TEST(test_the_pin_switches_on_at_most_once_a_second);
    RUN_TEST(test_a_calibration_tunes_the_bed_and_leaves_it_off);
    RUN_TEST(test_a_calibration_is_refused_out_of_range_and_ends_with_off_or_a_fault);
    return UNITY_END();
}
