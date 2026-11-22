// Host test of the global state model (#28, ADR 0004). EXPECTED restates the table of state §3
// on its own, so a change to the table in lib/app fails here until the document changes too.
#include <unity.h>

#include "vertex/app/state_table.hpp"

using namespace vertex;
using core::Event;
using core::TopState;

void setUp() {}
void tearDown() {}

namespace
{

// 'I' IDLE, 'A' ACTIVE, 'E' ERROR, 'S' ESTOP, '-' rejected. Columns: init_ok, init_fail, start,
// done, fault, clear, estop.
constexpr const char* EXPECTED[core::TOP_STATE_COUNT] = {
    "IE----S", // INIT
    "--A-E-S", // IDLE
    "---IE-S", // ACTIVE
    "-----IS", // ERROR
    "------S", // ESTOP
};

constexpr TopState STATES[core::TOP_STATE_COUNT] = {
    TopState::Init, TopState::Idle, TopState::Active, TopState::Error, TopState::Estop,
};

TopState fromLetter(char c)
{
    switch (c) {
    case 'I':
        return TopState::Idle;
    case 'A':
        return TopState::Active;
    case 'E':
        return TopState::Error;
    default:
        return TopState::Estop;
    }
}

} // namespace

void test_every_pair_moves_as_documented_or_is_rejected()
{
    for (uint8_t s = 0; s < core::TOP_STATE_COUNT; ++s) {
        for (uint8_t e = 0; e < core::EVENT_COUNT; ++e) {
            // A sentinel that no row can produce shows that a rejection leaves `out` alone.
            TopState out = TopState::Init;
            const core::Status status = app::transition(STATES[s], static_cast<Event>(e), out);
            const char expected = EXPECTED[s][e];
            if (expected == '-') {
                TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::Status::Rejected),
                                                static_cast<uint8_t>(status),
                                                "pair should be rejected");
                TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TopState::Init),
                                        static_cast<uint8_t>(out));
            } else {
                TEST_ASSERT_EQUAL_UINT8_MESSAGE(static_cast<uint8_t>(core::Status::Ok),
                                                static_cast<uint8_t>(status),
                                                "pair should be accepted");
                TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(fromLetter(expected)),
                                        static_cast<uint8_t>(out));
            }
        }
    }
}

void test_estop_is_accepted_everywhere_and_latched()
{
    for (const TopState state : STATES) {
        TopState out = TopState::Init;
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(core::Status::Ok),
                                static_cast<uint8_t>(app::transition(state, Event::Estop, out)));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TopState::Estop), static_cast<uint8_t>(out));
    }
    for (uint8_t e = 0; e < core::EVENT_COUNT; ++e) {
        TopState out = TopState::Init;
        if (static_cast<Event>(e) != Event::Estop) {
            TEST_ASSERT_EQUAL_UINT8(
                static_cast<uint8_t>(core::Status::Rejected),
                static_cast<uint8_t>(app::transition(TopState::Estop, static_cast<Event>(e), out)));
        }
    }
}

void test_invariant_activity_only_while_active()
{
    core::Facets f;
    f.activity = core::Activity::Homing;
    TEST_ASSERT_TRUE(app::invariantsHold(TopState::Active, f));
    TEST_ASSERT_FALSE(app::invariantsHold(TopState::Idle, f));
    TEST_ASSERT_FALSE(app::invariantsHold(TopState::Error, f));
}

void test_invariant_estop_has_no_homed_axes_and_no_job()
{
    core::Facets f;
    TEST_ASSERT_TRUE(app::invariantsHold(TopState::Estop, f));
    f.homed_mask = 0b001;
    TEST_ASSERT_FALSE(app::invariantsHold(TopState::Estop, f));
    f.homed_mask = 0;
    f.job = core::JobState::Paused;
    TEST_ASSERT_FALSE(app::invariantsHold(TopState::Estop, f));
    f.homed_mask = 0b111;
    f.job = core::JobState::None;
    TEST_ASSERT_TRUE(app::invariantsHold(TopState::Idle, f));
}

void test_invariant_autotuning_is_alone_and_without_a_job()
{
    core::Facets f;
    f.heaters[1] = core::HeaterState::Autotuning;
    TEST_ASSERT_TRUE(app::invariantsHold(TopState::Idle, f));
    f.heaters[0] = core::HeaterState::Autotuning;
    TEST_ASSERT_FALSE_MESSAGE(app::invariantsHold(TopState::Idle, f), "two heaters autotuning");
    f.heaters[0] = core::HeaterState::Holding;
    f.job = core::JobState::Running;
    f.activity = core::Activity::Job;
    TEST_ASSERT_FALSE_MESSAGE(app::invariantsHold(TopState::Active, f), "autotuning during a job");
    f.job = core::JobState::Paused;
    TEST_ASSERT_FALSE(app::invariantsHold(TopState::Active, f));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_every_pair_moves_as_documented_or_is_rejected);
    RUN_TEST(test_estop_is_accepted_everywhere_and_latched);
    RUN_TEST(test_invariant_activity_only_while_active);
    RUN_TEST(test_invariant_estop_has_no_homed_axes_and_no_job);
    RUN_TEST(test_invariant_autotuning_is_alone_and_without_a_job);
    return UNITY_END();
}
