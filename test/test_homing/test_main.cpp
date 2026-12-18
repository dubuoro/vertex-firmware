// Host test of the legs of a homing (app/Homing.hpp, ADR 0017, #32).
#include <unity.h>

#include "vertex/app/Homing.hpp"
#include "vertex/hal/IEndStops.hpp"

using namespace vertex;
using app::Homing;

void setUp() {}
void tearDown() {}

namespace
{

// The switches as the test sets them: what pressed() and fired() answer.
class StubStops final : public hal::IEndStops
{
  public:
    bool available() const override { return true; }
    bool pressed(uint8_t) const override { return pressed_now; }
    void arm(uint8_t axis) override
    {
        armed = axis;
        fired_now = false;
    }
    void disarm() override { armed = 0xFF; }
    bool fired() const override { return fired_now; }

    bool pressed_now = false;
    bool fired_now = false;
    uint8_t armed = 0xFF;
};

core::MachineConfig config()
{
    const core::AxisConfig axis = {80.0F, false, 0.0F,  220.0F, 300.0F, 3000.0F,
                                   880,   440,   25.0F, 5.0F,   4.0F};
    core::MachineConfig c{};
    for (core::AxisConfig& a : c.axes) {
        a = axis;
    }
    return c;
}

// What the board does for a leg that ended: the switch fired or the move ran out.
Homing::Outcome next(Homing& h, StubStops& stops, bool fired, Homing::Leg& leg)
{
    stops.fired_now = fired;
    return h.advance(stops, leg);
}

} // namespace

void test_one_axis_runs_the_fast_approach_the_retract_and_the_slow_approach()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    Homing::Leg leg{};
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_EQUAL_UINT8(0, h.axis());
    TEST_ASSERT_TRUE(leg.approach);
    TEST_ASSERT_EQUAL_FLOAT(220.0F, leg.start_mm); // the position is presumed at the far end
    TEST_ASSERT_EQUAL_FLOAT(0.0F - Homing::MARGIN_MM, leg.target_mm);
    TEST_ASSERT_EQUAL_FLOAT(25.0F, leg.feed_mm_s);

    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, true, leg)); // the switch fired
    TEST_ASSERT_FALSE(leg.approach);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, leg.start_mm);
    TEST_ASSERT_EQUAL_FLOAT(4.0F, leg.target_mm);

    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg)); // the retract ran out
    TEST_ASSERT_TRUE(leg.approach);
    TEST_ASSERT_EQUAL_FLOAT(4.0F, leg.start_mm);
    TEST_ASSERT_EQUAL_FLOAT(0.0F - Homing::MARGIN_MM, leg.target_mm);
    TEST_ASSERT_EQUAL_FLOAT(5.0F, leg.feed_mm_s);

    TEST_ASSERT_EQUAL(Homing::Outcome::AxisHomed, next(h, stops, true, leg));
    TEST_ASSERT_EQUAL_UINT8(0, h.axis());
    TEST_ASSERT_EQUAL(Homing::Outcome::Finished, next(h, stops, false, leg));
    TEST_ASSERT_FALSE(h.active());
}

void test_the_axes_are_homed_in_the_order_x_y_z()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 7));
    Homing::Leg leg{};
    for (uint8_t axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
        TEST_ASSERT_EQUAL_UINT8(axis, h.axis());
        TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, true, leg));
        TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
        TEST_ASSERT_EQUAL(Homing::Outcome::AxisHomed, next(h, stops, true, leg));
        TEST_ASSERT_EQUAL_UINT8(axis, h.axis());
    }
    TEST_ASSERT_EQUAL(Homing::Outcome::Finished, next(h, stops, false, leg));
}

void test_only_the_axes_named_are_homed()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 5)); // X and Z
    Homing::Leg leg{};
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_EQUAL_UINT8(0, h.axis());
    (void)next(h, stops, true, leg);
    (void)next(h, stops, false, leg);
    TEST_ASSERT_EQUAL(Homing::Outcome::AxisHomed, next(h, stops, true, leg));
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_EQUAL_UINT8(2, h.axis());
}

void test_a_switch_pressed_at_the_start_is_backed_off_first()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    stops.pressed_now = true;
    Homing::Leg leg{};
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_FALSE(leg.approach);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, leg.start_mm);
    TEST_ASSERT_EQUAL_FLOAT(4.0F, leg.target_mm);
    stops.pressed_now = false; // it came off
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_TRUE(leg.approach);
    TEST_ASSERT_EQUAL_FLOAT(220.0F, leg.start_mm);
}

void test_a_switch_still_pressed_after_the_back_off_fails()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    stops.pressed_now = true;
    Homing::Leg leg{};
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_EQUAL(Homing::Outcome::Failed, next(h, stops, false, leg));
    TEST_ASSERT_FALSE(h.active());
    TEST_ASSERT_EQUAL_UINT8(0, h.axis()); // the axis that failed
}

// A pressed switch gives no edge, so the slow approach would run into the stop of the axis.
void test_a_switch_still_pressed_after_the_retract_fails()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    Homing::Leg leg{};
    (void)next(h, stops, false, leg);
    (void)next(h, stops, true, leg); // the fast pass fired
    stops.pressed_now = true;        // the retract did not release it
    TEST_ASSERT_EQUAL(Homing::Outcome::Failed, next(h, stops, false, leg));
    TEST_ASSERT_FALSE(h.active());
}

void test_an_approach_that_runs_out_without_the_switch_fails()
{
    const core::MachineConfig c = config();
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    Homing::Leg leg{};
    TEST_ASSERT_EQUAL(Homing::Outcome::Run, next(h, stops, false, leg));
    TEST_ASSERT_EQUAL(Homing::Outcome::Failed, next(h, stops, false, leg)); // the fast pass

    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    (void)next(h, stops, false, leg);
    (void)next(h, stops, true, leg);
    (void)next(h, stops, false, leg);
    TEST_ASSERT_EQUAL(Homing::Outcome::Failed, next(h, stops, false, leg)); // the slow pass
}

void test_the_fast_speed_is_capped_by_the_speed_of_the_axis()
{
    core::MachineConfig c = config();
    c.axes[0].homing_fast_mm_s = 500.0F;
    c.axes[0].max_speed_mm_s = 100.0F;
    Homing h;
    StubStops stops;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    Homing::Leg leg{};
    (void)next(h, stops, false, leg);
    TEST_ASSERT_EQUAL_FLOAT(100.0F, leg.feed_mm_s);
}

void test_a_search_longer_than_the_planner_takes_is_refused()
{
    core::MachineConfig c = config();
    c.axes[1].min_mm = -2000.0F;
    c.axes[1].max_mm = 2000.0F;
    Homing h;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 1));
    TEST_ASSERT_EQUAL(core::Status::TravelLimitsRange, h.begin(c, 2));
    TEST_ASSERT_FALSE(h.active());
    TEST_ASSERT_EQUAL(core::Status::Rejected, h.begin(c, 0));
}

void test_cancel_ends_the_sequence()
{
    const core::MachineConfig c = config();
    Homing h;
    TEST_ASSERT_EQUAL(core::Status::Ok, h.begin(c, 7));
    TEST_ASSERT_TRUE(h.active());
    h.cancel();
    TEST_ASSERT_FALSE(h.active());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_one_axis_runs_the_fast_approach_the_retract_and_the_slow_approach);
    RUN_TEST(test_the_axes_are_homed_in_the_order_x_y_z);
    RUN_TEST(test_only_the_axes_named_are_homed);
    RUN_TEST(test_a_switch_pressed_at_the_start_is_backed_off_first);
    RUN_TEST(test_a_switch_still_pressed_after_the_back_off_fails);
    RUN_TEST(test_a_switch_still_pressed_after_the_retract_fails);
    RUN_TEST(test_an_approach_that_runs_out_without_the_switch_fails);
    RUN_TEST(test_the_fast_speed_is_capped_by_the_speed_of_the_axis);
    RUN_TEST(test_a_search_longer_than_the_planner_takes_is_refused);
    RUN_TEST(test_cancel_ends_the_sequence);
    return UNITY_END();
}
