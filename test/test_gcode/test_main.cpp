// Host test of the G-code subset of phase 1 (gcode/Parser.hpp).
#include <unity.h>

#include "vertex/gcode/Parser.hpp"

using namespace vertex;
using core::Status;
using gcode::Command;
using gcode::CommandType;

void setUp() {}
void tearDown() {}

void test_a_move_with_one_axis_and_a_feed()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("G1 X10.5 F600", c));
    TEST_ASSERT_EQUAL(CommandType::Move, c.type);
    TEST_ASSERT_EQUAL_UINT8(1, c.axis_mask);
    TEST_ASSERT_EQUAL_FLOAT(10.5F, c.value_mm[0]);
    TEST_ASSERT_TRUE(c.has_feed);
    TEST_ASSERT_EQUAL_FLOAT(600.0F, c.feed_mm_min);
}

void test_case_spaces_g0_and_a_comment_are_accepted()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("  g0 z-2.25   f120 ; up", c));
    TEST_ASSERT_EQUAL(CommandType::Move, c.type);
    TEST_ASSERT_EQUAL_UINT8(4, c.axis_mask);
    TEST_ASSERT_EQUAL_FLOAT(-2.25F, c.value_mm[2]);
    TEST_ASSERT_EQUAL_FLOAT(120.0F, c.feed_mm_min);
}

void test_two_axes_are_parsed_and_left_to_the_caller()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("G1 X1 Y2", c));
    TEST_ASSERT_EQUAL_UINT8(3, c.axis_mask);
    TEST_ASSERT_FALSE(c.has_feed);
}

void test_m112_is_the_emergency_stop()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("M112", c));
    TEST_ASSERT_EQUAL(CommandType::EmergencyStop, c.type);
}

void test_m25_pauses_and_m24_resumes()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M25", c));
    TEST_ASSERT_EQUAL(CommandType::Pause, c.type);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine(" m24 ; go on", c));
    TEST_ASSERT_EQUAL(CommandType::Resume, c.type);
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("M25 X1", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("M24 S0", c));
}

void test_m998_declares_the_position()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("m998 X1 y2.5 Z-3", c));
    TEST_ASSERT_EQUAL(CommandType::SetPosition, c.type);
    TEST_ASSERT_EQUAL_UINT8(7, c.axis_mask);
    TEST_ASSERT_EQUAL_FLOAT(2.5F, c.value_mm[1]);
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("M998", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("M998 X1 F100", c));
}

void test_g28_homes_the_axes_named_or_all_of_them()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G28", c));
    TEST_ASSERT_EQUAL(CommandType::Home, c.type);
    TEST_ASSERT_EQUAL_UINT8(7, c.axis_mask);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("g28 X Z ; two of them", c));
    TEST_ASSERT_EQUAL(CommandType::Home, c.type);
    TEST_ASSERT_EQUAL_UINT8(5, c.axis_mask);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G28 Y0", c)); // a value is accepted and ignored
    TEST_ASSERT_EQUAL_UINT8(2, c.axis_mask);
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("G28 X X", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("G28 F100", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("G28 E", c));
}

void test_m999_asks_for_the_reset_of_the_toolhead()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("m999 ; restart it", c));
    TEST_ASSERT_EQUAL(CommandType::ToolheadReset, c.type);
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("M999 X1", c));
    TEST_ASSERT_EQUAL(CommandType::None, c.type);
}

void test_blank_and_comment_lines_are_nothing()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("", c));
    TEST_ASSERT_EQUAL(CommandType::None, c.type);
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("   ; only a comment", c));
    TEST_ASSERT_EQUAL(CommandType::None, c.type);
}

void test_unsupported_words_are_named_as_such()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("G29", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("M104 S200", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("G1 E5", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("M112 X1", c));
}

void test_malformed_lines_are_parse_errors()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X1 X2", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("X10", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X1.2.3", c));
    // "1e3" is X1 and an E word, not an exponent: well formed and outside the subset.
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("G1 X1e3", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X1234567890", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G", c));
}

void test_a_failed_parse_leaves_no_command_behind()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("G1 X5 F60", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X", c));
    TEST_ASSERT_EQUAL(CommandType::None, c.type);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_move_with_one_axis_and_a_feed);
    RUN_TEST(test_case_spaces_g0_and_a_comment_are_accepted);
    RUN_TEST(test_two_axes_are_parsed_and_left_to_the_caller);
    RUN_TEST(test_m112_is_the_emergency_stop);
    RUN_TEST(test_m25_pauses_and_m24_resumes);
    RUN_TEST(test_m998_declares_the_position);
    RUN_TEST(test_g28_homes_the_axes_named_or_all_of_them);
    RUN_TEST(test_m999_asks_for_the_reset_of_the_toolhead);
    RUN_TEST(test_blank_and_comment_lines_are_nothing);
    RUN_TEST(test_unsupported_words_are_named_as_such);
    RUN_TEST(test_malformed_lines_are_parse_errors);
    RUN_TEST(test_a_failed_parse_leaves_no_command_behind);
    return UNITY_END();
}
