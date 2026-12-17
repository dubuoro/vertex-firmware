// Host test of the machine of the toolhead (#28, state §5): its table agrees with the main board on
// the rows that matter for safety, and it cuts the heater alone when the link is lost.
#include <initializer_list>
#include <unity.h>

#include "vertex/app/state_table.hpp"
#include "vertex/toolhead/state_table.hpp"

using namespace vertex;
using core::Event;
using core::HeaterState;
using core::LinkState;
using core::Ticks;
using core::TopState;

void setUp() {}
void tearDown() {}

namespace
{

constexpr TopState STATES[core::TOP_STATE_COUNT] = {
    TopState::Init, TopState::Idle, TopState::Active, TopState::Error, TopState::Estop,
};

uint8_t u(core::Status s)
{
    return static_cast<uint8_t>(s);
}

} // namespace

void test_estop_is_accepted_from_every_state_and_nothing_leaves_estop()
{
    for (const TopState state : STATES) {
        TopState out = TopState::Init;
        TEST_ASSERT_EQUAL_UINT8(u(core::Status::Ok),
                                u(toolhead::transition(state, Event::Estop, out)));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TopState::Estop), static_cast<uint8_t>(out));
    }
    for (uint8_t e = 0; e < core::EVENT_COUNT; ++e) {
        if (static_cast<Event>(e) == Event::Estop) {
            continue;
        }
        TopState out = TopState::Init;
        TEST_ASSERT_EQUAL_UINT8(
            u(core::Status::Rejected),
            u(toolhead::transition(TopState::Estop, static_cast<Event>(e), out)));
    }
}

void test_the_toolhead_and_the_main_board_agree_on_the_safety_rows()
{
    // The row of ESTOP and the column of estop are the safety rows; the rest may differ in time.
    for (uint8_t e = 0; e < core::EVENT_COUNT; ++e) {
        TopState a = TopState::Init;
        TopState t = TopState::Init;
        const core::Status ra = app::transition(TopState::Estop, static_cast<Event>(e), a);
        const core::Status rt = toolhead::transition(TopState::Estop, static_cast<Event>(e), t);
        TEST_ASSERT_EQUAL_UINT8(u(ra), u(rt));
        if (ra == core::Status::Ok) {
            TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(a), static_cast<uint8_t>(t));
        }
    }
    for (const TopState state : STATES) {
        TopState a = TopState::Init;
        TopState t = TopState::Init;
        TEST_ASSERT_EQUAL_UINT8(u(app::transition(state, Event::Estop, a)),
                                u(toolhead::transition(state, Event::Estop, t)));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(a), static_cast<uint8_t>(t));
    }
}

void test_a_fault_does_not_leave_estop_and_a_clear_does_not_leave_it_either()
{
    TopState out = TopState::Estop;
    TEST_ASSERT_EQUAL_UINT8(u(core::Status::Rejected),
                            u(toolhead::transition(TopState::Estop, Event::Fault, out)));
    TEST_ASSERT_EQUAL_UINT8(u(core::Status::Rejected),
                            u(toolhead::transition(TopState::Estop, Event::Clear, out)));
    TEST_ASSERT_EQUAL_UINT8(u(core::Status::Rejected),
                            u(toolhead::transition(TopState::Estop, Event::InitOk, out)));
}

void test_the_heater_is_cut_when_the_link_is_down_for_the_timeout()
{
    const Ticks timeout = toolhead::HEATER_LINK_TIMEOUT; // 300 ms: three SYNC periods
    for (const HeaterState heater :
         {HeaterState::Heating, HeaterState::Holding, HeaterState::Autotuning}) {
        TEST_ASSERT_FALSE(
            toolhead::mustCutHeater(heater, LinkState::Down, Ticks(599'999), timeout));
        TEST_ASSERT_TRUE(toolhead::mustCutHeater(heater, LinkState::Down, Ticks(600'000), timeout));
        TEST_ASSERT_TRUE(
            toolhead::mustCutHeater(heater, LinkState::Down, Ticks(0xFFFF'FFFFU), timeout));
        TEST_ASSERT_FALSE_MESSAGE(
            toolhead::mustCutHeater(heater, LinkState::Up, Ticks(0xFFFF'FFFFU), timeout),
            "a link that is up is never a reason to cut");
    }
}

void test_a_heater_that_is_off_is_not_cut_by_the_link()
{
    TEST_ASSERT_FALSE(toolhead::mustCutHeater(HeaterState::Off, LinkState::Down,
                                              Ticks(0xFFFF'FFFFU), toolhead::HEATER_LINK_TIMEOUT));
}

// #95: a reset into the bootloader during an extruder run would lose it.
void test_the_bootloader_is_entered_from_every_state_but_active()
{
    for (const TopState state : STATES) {
        TEST_ASSERT_EQUAL(state != TopState::Active, toolhead::mayEnterBootloader(state));
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_estop_is_accepted_from_every_state_and_nothing_leaves_estop);
    RUN_TEST(test_the_toolhead_and_the_main_board_agree_on_the_safety_rows);
    RUN_TEST(test_a_fault_does_not_leave_estop_and_a_clear_does_not_leave_it_either);
    RUN_TEST(test_the_heater_is_cut_when_the_link_is_down_for_the_timeout);
    RUN_TEST(test_a_heater_that_is_off_is_not_cut_by_the_link);
    RUN_TEST(test_the_bootloader_is_entered_from_every_state_but_active);
    return UNITY_END();
}
