// Host test of the G-code subset of phase 1 (gcode/Parser.hpp).
#include <string>
#include <unity.h>
#include <utility>

#include "vertex/gcode/Interpreter.hpp"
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
    // Whatever follows it, well formed or not: a stop is never refused for its words (#254).
    for (const char* line : {"M112 X1", "M112 S", "M112X1", "m112 now", "M112 *71"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, gcode::parseLine(line, c), line);
        TEST_ASSERT_TRUE_MESSAGE(c.type == CommandType::EmergencyStop, line);
    }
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

void test_update_toolhead_is_a_command()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("update_toolhead", c));
    TEST_ASSERT_EQUAL(CommandType::ToolheadUpdate, c.type);
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("UPDATE_TOOLHEAD NOW=1", c));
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
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("M600", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, gcode::parseLine("BED_MESH_OUTPUT", c));
}

void test_malformed_lines_are_parse_errors()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X1 X2", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("X10", c));
    TEST_ASSERT_EQUAL(Status::ParseError, gcode::parseLine("G1 X1.2.3", c));
    // "1e3" is X1 and an E word, not an exponent.
    TEST_ASSERT_EQUAL(Status::Ok, gcode::parseLine("G1 X1e3", c));
    TEST_ASSERT_TRUE(c.has_e);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, c.value_mm[0]);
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

void test_e_is_read_with_its_value()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G1 X1 E.03341", c));
    TEST_ASSERT_TRUE(c.has_e);
    TEST_ASSERT_EQUAL_FLOAT(0.03341F, c.value_e);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G1 E-.8 F2100", c));
    TEST_ASSERT_EQUAL_UINT8(0, c.axis_mask);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G92 E0", c));
    TEST_ASSERT_EQUAL(CommandType::SetOffset, c.type);
    TEST_ASSERT_EQUAL_UINT8(0, c.axis_mask);
}

void test_the_modes_the_waits_and_the_reports()
{
    const struct
    {
        const char* line;
        CommandType type;
    } cases[] = {
        {"G90", CommandType::Absolute},        {"G91", CommandType::Relative},
        {"G21", CommandType::Accepted},        {"M82", CommandType::ExtrudeAbsolute},
        {"M83", CommandType::ExtrudeRelative}, {"M400", CommandType::Finish},
        {"M84", CommandType::MotorsOff},       {"M18 X Y E", CommandType::MotorsOff},
        {"M114", CommandType::ReportPosition}, {"M115", CommandType::ReportInfo},
    };
    Command c;
    for (const auto& one : cases) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(one.line, c), one.line);
        TEST_ASSERT_EQUAL_MESSAGE(one.type, c.type, one.line);
    }
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("G90 X1", c));
}

void test_g4_waits_p_milliseconds_or_s_seconds()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G4 P250", c));
    TEST_ASSERT_EQUAL(CommandType::Dwell, c.type);
    TEST_ASSERT_EQUAL_FLOAT(250.0F, c.dwell_ms);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G4 S2", c));
    TEST_ASSERT_EQUAL_FLOAT(2000.0F, c.dwell_ms);
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("G4 P-1", c));
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("G4 S100000", c));
}

void test_job_limits_and_the_speed_factor()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M204 S3000", c));
    TEST_ASSERT_EQUAL(CommandType::Limits, c.type);
    TEST_ASSERT_EQUAL_FLOAT(3000.0F, c.accel_mm_s2);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, c.velocity_mm_s);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M204 P1500 T3000", c));
    TEST_ASSERT_EQUAL_FLOAT(1500.0F, c.accel_mm_s2);
    TEST_ASSERT_EQUAL(
        Status::Ok,
        parseLine("set_velocity_limit VELOCITY=80 ACCEL=900 SQUARE_CORNER_VELOCITY=5", c));
    TEST_ASSERT_EQUAL(CommandType::Limits, c.type);
    TEST_ASSERT_EQUAL_FLOAT(80.0F, c.velocity_mm_s);
    TEST_ASSERT_EQUAL_FLOAT(900.0F, c.accel_mm_s2);
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("SET_VELOCITY_LIMIT ACCEL=0", c));
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("SET_VELOCITY_LIMIT ACCEL", c));
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("M204", c));
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M220 S50", c));
    TEST_ASSERT_EQUAL(CommandType::SpeedFactor, c.type);
    TEST_ASSERT_EQUAL_FLOAT(50.0F, c.percent);
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("M220 S0", c));
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M221 S95", c));
    TEST_ASSERT_EQUAL(CommandType::FlowFactor, c.type);
    TEST_ASSERT_EQUAL_FLOAT(95.0F, c.percent);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M221 T0 S95", c)); // the one extruder
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("M221 T1 S95", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("M220 T0 S95", c));
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("M221 S0", c));
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("M221", c));
}

void test_the_state_commands_are_read_without_their_words()
{
    Command command;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SAVE_GCODE_STATE NAME=_ui_movement", command));
    TEST_ASSERT_EQUAL(CommandType::SaveState, command.type);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("restore_gcode_state name=_ui_movement", command));
    TEST_ASSERT_EQUAL(CommandType::RestoreState, command.type);
}

void test_the_two_lines_of_a_pressure_advance()
{
    const std::pair<const char*, float> lines[] = {
        {"M900 K0.04", 0.04F},
        {"M900 K0", 0.0F},
        {"SET_PRESSURE_ADVANCE ADVANCE=0.05", 0.05F},
        {"set_pressure_advance EXTRUDER=extruder ADVANCE=0.02 SMOOTH_TIME=0.02", 0.02F},
    };
    Command c;
    for (const auto& line : lines) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line.first, c), line.first);
        TEST_ASSERT_EQUAL_MESSAGE(CommandType::PressureAdvance, c.type, line.first);
        TEST_ASSERT_FLOAT_WITHIN(1e-6F, line.second, c.advance_s);
    }
    for (const char* line :
         {"M900 K-0.1", "SET_PRESSURE_ADVANCE ADVANCE=-1", "SET_PRESSURE_ADVANCE ADVANCE=x"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::ParseError, parseLine(line, c), line);
    }
    // With nothing to set they are ignored, as a sliced file may carry them.
    for (const char* line : {"M900", "SET_PRESSURE_ADVANCE SMOOTH_TIME=0.04"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line, c), line);
        TEST_ASSERT_EQUAL_MESSAGE(CommandType::Ignored, c.type, line);
    }
}

void test_the_lines_that_use_drop_and_remove_the_mesh()
{
    Command c;
    const std::pair<const char*, CommandType> lines[] = {
        {"BED_MESH_CLEAR", CommandType::MeshClear},
        {"bed_mesh_clear ; done", CommandType::MeshClear},
        {"BED_MESH_PROFILE LOAD=\"default\"", CommandType::MeshLoad},
        {"BED_MESH_PROFILE load=default ; it", CommandType::MeshLoad},
        {"BED_MESH_PROFILE REMOVE=\"default\"", CommandType::MeshRemove},
    };
    for (const auto& line : lines) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line.first, c), line.first);
        TEST_ASSERT_TRUE_MESSAGE(c.type == line.second, line.first);
    }
    for (const char* line : {"BED_MESH_PROFILE SAVE=\"default\"", "BED_MESH_PROFILE LOAD=\"other\"",
                             "BED_MESH_PROFILE REMOVE=defaults", "BED_MESH_PROFILE LOAD="}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Unsupported, parseLine(line, c), line);
    }
    for (const char* line :
         {"BED_MESH_PROFILE", "BED_MESH_PROFILE LOAD", "BED_MESH_PROFILE LOAD=\"default",
          "BED_MESH_PROFILE LOAD=default X"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::ParseError, parseLine(line, c), line);
    }
}

void test_the_lines_of_the_z_offset()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SET_GCODE_OFFSET Z_ADJUST=+0.005 MOVE=1", c));
    TEST_ASSERT_EQUAL(CommandType::ZOffset, c.type);
    TEST_ASSERT_EQUAL_FLOAT(0.005F, c.value_mm[2]);
    TEST_ASSERT_TRUE(c.adjust && c.move);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SET_GCODE_OFFSET Z_ADJUST=-0.05 ", c));
    TEST_ASSERT_EQUAL_FLOAT(-0.05F, c.value_mm[2]);
    TEST_ASSERT_TRUE(c.adjust && !c.move);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("set_gcode_offset z=0 move=0 ; back", c));
    TEST_ASSERT_FALSE(c.adjust || c.move);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("Z_OFFSET_APPLY_ENDSTOP", c));
    TEST_ASSERT_EQUAL(CommandType::ZOffsetKeep, c.type);
    for (const char* line : {"SET_GCODE_OFFSET", "SET_GCODE_OFFSET MOVE=1", "SET_GCODE_OFFSET Z",
                             "SET_GCODE_OFFSET Z=x", "SET_GCODE_OFFSET Z=0 Z_ADJUST=1"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::ParseError, parseLine(line, c), line);
    }
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("SET_GCODE_OFFSET X=1", c));
}

void test_the_lines_of_a_mesh_probed_by_hand()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("BED_MESH_CALIBRATE PROFILE=\"my bed\"", c));
    TEST_ASSERT_EQUAL(CommandType::MeshCalibrate, c.type);
    TEST_ASSERT_EQUAL_UINT8(4, c.points[0]);
    TEST_ASSERT_EQUAL_UINT8(4, c.points[1]);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("BED_MESH_CALIBRATE PROBE_COUNT=7", c));
    TEST_ASSERT_EQUAL_UINT8(7, c.points[0]);
    TEST_ASSERT_EQUAL_UINT8(7, c.points[1]);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("bed_mesh_calibrate probe_count=2,5 PROFILE=a", c));
    TEST_ASSERT_EQUAL_UINT8(2, c.points[0]);
    TEST_ASSERT_EQUAL_UINT8(5, c.points[1]);
    for (const char* line :
         {"BED_MESH_CALIBRATE PROBE_COUNT=1", "BED_MESH_CALIBRATE PROBE_COUNT=8",
          "BED_MESH_CALIBRATE PROBE_COUNT=44", "BED_MESH_CALIBRATE PROBE_COUNT=4,",
          "BED_MESH_CALIBRATE PROBE_COUNT=", "BED_MESH_CALIBRATE PROFILE=\"a", "TESTZ", "TESTZ Z",
          "TESTZ Z=", "TESTZ Z=x", "TESTZ Z=+-", "TESTZ Z=---", "TESTZ Z=-0.1 X"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::ParseError, parseLine(line, c), line);
    }
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("BED_MESH_CALIBRATE METHOD=auto", c));
    using gcode::Bisect;
    const std::pair<const char*, Bisect> signs[] = {{"TESTZ Z=-", Bisect::Down},
                                                    {"TESTZ Z=--", Bisect::DownAll},
                                                    {"TESTZ Z=+ ; up", Bisect::Up},
                                                    {"testz z=++", Bisect::UpAll}};
    for (const auto& sign : signs) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(sign.first, c), sign.first);
        TEST_ASSERT_EQUAL_MESSAGE(CommandType::MeshTest, c.type, sign.first);
        TEST_ASSERT_TRUE_MESSAGE(sign.second == c.bisect, sign.first);
    }
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("TESTZ Z=-0.05", c));
    TEST_ASSERT_TRUE(c.bisect == Bisect::None);
    TEST_ASSERT_EQUAL_FLOAT(-0.05F, c.value_mm[2]);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("TESTZ Z=+0.1", c));
    TEST_ASSERT_EQUAL_FLOAT(0.1F, c.value_mm[2]);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("ACCEPT", c));
    TEST_ASSERT_EQUAL(CommandType::MeshAccept, c.type);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("ABORT", c));
    TEST_ASSERT_EQUAL(CommandType::MeshAbort, c.type);
}

void test_the_two_lines_of_the_part_cooler()
{
    const std::pair<const char*, int> lines[] = {
        {"M106 S255", 255}, {"M106", 255},       {"M106 S0", 0}, {"M106 S127.5", 128},
        {"M106 S300", 255}, {"M106 P0 S51", 51}, {"M107", 0},    {"M107 P0", 0},
    };
    Command c;
    for (const auto& line : lines) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line.first, c), line.first);
        TEST_ASSERT_EQUAL_MESSAGE(CommandType::Fan, c.type, line.first);
        TEST_ASSERT_EQUAL_MESSAGE(line.second, c.fan_duty, line.first);
    }
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("M106 S-1", c));
    // There is one part cooler: a line for another fan must not drive it.
    for (const char* line : {"M106 P2 S255", "M107 P1"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line, c), line);
        TEST_ASSERT_EQUAL_MESSAGE(CommandType::Ignored, c.type, line);
    }
}

void test_fan_and_slicer_lines_are_ignored_by_name()
{
    const char* const lines[] = {
        "M73 P1",
        "EXCLUDE_OBJECT_START NAME=cube_1",
    };
    Command c;
    for (const char* line : lines) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line, c), line);
        TEST_ASSERT_EQUAL_MESSAGE(CommandType::Ignored, c.type, line);
    }
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M73 P1 ; progress", c));
    TEST_ASSERT_EQUAL_STRING("M73", c.name);
}

void test_the_temperature_lines_are_read()
{
    struct Case
    {
        const char* line;
        CommandType type;
        float celsius;
    };
    const Case cases[] = {
        {"M104 S200", CommandType::HotendTarget, 200.0F},
        {"M104 T0 S210.5 ; heat", CommandType::HotendTarget, 210.5F},
        {"M104", CommandType::HotendTarget, 0.0F},
        {"M109 S200", CommandType::HotendWait, 200.0F},
        {"M105", CommandType::ReportTemp, 0.0F},
        {"M105 T0", CommandType::ReportTemp, 0.0F},
        {"M140 S60", CommandType::BedTarget, 60.0F},
        {"M190 R60", CommandType::BedWait, 60.0F},
        {"SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=60", CommandType::BedTarget, 60.0F},
        {"M140", CommandType::BedTarget, 0.0F},
        {"SET_HEATER_TEMPERATURE HEATER=extruder TARGET=215", CommandType::HotendTarget, 215.0F},
        {"set_heater_temperature heater=EXTRUDER", CommandType::HotendTarget, 0.0F},
        {"TURN_OFF_HEATERS", CommandType::HeatersOff, 0.0F},
    };
    Command c;
    for (const Case& k : cases) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(k.line, c), k.line);
        TEST_ASSERT_EQUAL_MESSAGE(k.type, c.type, k.line);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(k.celsius, c.celsius, k.line);
    }
    for (const char* line :
         {"M104 T1 S200", "M109 T1 S200", "M105 T1",
          "SET_HEATER_TEMPERATURE HEATER=chamber TARGET=60", "SET_HEATER_TEMPERATURE TARGET=60"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::Unsupported, parseLine(line, c), line);
    }
    for (const char* line : {"M104 S-1", "M104 Sx", "M104 R200",
                             "SET_HEATER_TEMPERATURE HEATER=extruder TARGET=hot"}) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::ParseError, parseLine(line, c), line);
    }
}

void test_the_calibration_lines_are_read()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("PID_CALIBRATE HEATER=heater_bed TARGET=60", c));
    TEST_ASSERT_EQUAL(CommandType::PidCalibrate, c.type);
    TEST_ASSERT_TRUE(c.bed);
    TEST_ASSERT_EQUAL_FLOAT(60.0F, c.celsius);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("pid_calibrate TARGET=200 HEATER=extruder", c));
    TEST_ASSERT_EQUAL(CommandType::PidCalibrate, c.type);
    TEST_ASSERT_FALSE(c.bed);
    TEST_ASSERT_EQUAL_FLOAT(200.0F, c.celsius);
    TEST_ASSERT_EQUAL(Status::ParseError, parseLine("PID_CALIBRATE HEATER=extruder", c));
    TEST_ASSERT_EQUAL(Status::Unsupported, parseLine("PID_CALIBRATE TARGET=200", c));
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SAVE_CONFIG", c));
    TEST_ASSERT_EQUAL(CommandType::SaveConfig, c.type);
}

Command run(gcode::Interpreter& interpreter, const char* line, const float (&at)[3],
            float e_mm = 0.0F)
{
    Command c;
    TEST_ASSERT_EQUAL_MESSAGE(Status::Ok, parseLine(line, c), line);
    interpreter.apply(c, at, e_mm);
    return c;
}

void test_the_feed_is_modal_and_scaled_by_the_speed_factor()
{
    gcode::Interpreter in;
    const float at[3] = {0.0F, 0.0F, 0.0F};
    TEST_ASSERT_FALSE(run(in, "G1 X1", at).has_feed);
    (void)run(in, "G1 F1200", at);
    Command c = run(in, "G1 X1", at);
    TEST_ASSERT_TRUE(c.has_feed);
    TEST_ASSERT_EQUAL_FLOAT(1200.0F, c.feed_mm_min);
    (void)run(in, "M220 S50", at);
    TEST_ASSERT_EQUAL_FLOAT(600.0F, run(in, "G1 X1", at).feed_mm_min);
    TEST_ASSERT_EQUAL_FLOAT(300.0F, run(in, "G1 X1 F600", at).feed_mm_min);
}

void test_relative_mode_and_the_offset_give_machine_targets()
{
    gcode::Interpreter in;
    const float at[3] = {10.0F, 20.0F, 1.0F};
    (void)run(in, "G92 X0 Y0", at); // here reads as 0, 0
    Command c = run(in, "G1 X5 Z2", at);
    TEST_ASSERT_EQUAL_FLOAT(15.0F, c.value_mm[0]);
    TEST_ASSERT_EQUAL_FLOAT(2.0F, c.value_mm[2]);
    TEST_ASSERT_EQUAL_FLOAT(10.0F, in.offset(0));
    (void)run(in, "G91", at);
    c = run(in, "G1 X-1 Y1", at);
    TEST_ASSERT_EQUAL_FLOAT(9.0F, c.value_mm[0]);
    TEST_ASSERT_EQUAL_FLOAT(21.0F, c.value_mm[1]);
    (void)run(in, "G90", at);
    in.clearOffset(1U); // X homed again
    TEST_ASSERT_EQUAL_FLOAT(5.0F, run(in, "G1 X5", at).value_mm[0]);
    TEST_ASSERT_EQUAL_FLOAT(25.0F, run(in, "G1 Y5", at).value_mm[1]);
}

void test_the_delta_of_e_follows_m82_m83_and_g91()
{
    gcode::Interpreter in;
    const float at[3] = {};
    const auto delta = [&](const char* line) { return run(in, line, at, 10.0F).e_delta_mm; };
    TEST_ASSERT_EQUAL_FLOAT(2.0F, delta("G1 E12")); // absolute from the start
    (void)delta("M83");
    TEST_ASSERT_EQUAL_FLOAT(12.0F, delta("G1 E12"));
    (void)delta("SAVE_GCODE_STATE");
    (void)delta("M82");
    TEST_ASSERT_EQUAL_FLOAT(2.0F, delta("G1 E12"));
    (void)delta("RESTORE_GCODE_STATE");
    TEST_ASSERT_EQUAL_FLOAT(12.0F, delta("G1 E12"));
    (void)delta("M82");
    (void)delta("G91"); // relative coordinates take E with them
    TEST_ASSERT_EQUAL_FLOAT(12.0F, delta("G1 E12"));
    (void)delta("G90");
    TEST_ASSERT_EQUAL_FLOAT(0.0F, delta("G1 X1")); // no E word
}

void test_the_flow_factor_scales_the_filament_and_not_the_e_of_the_file()
{
    gcode::Interpreter in;
    const float at[3] = {};
    (void)run(in, "M221 S50", at);
    const Command c = run(in, "G1 E12", at, 10.0F);
    TEST_ASSERT_EQUAL_FLOAT(1.0F, c.e_delta_mm);
    TEST_ASSERT_EQUAL_FLOAT(12.0F, c.e_end_mm);
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, run(in, "G1 E8", at, 10.0F).e_delta_mm); // a retraction too
    (void)run(in, "M83", at);
    TEST_ASSERT_EQUAL_FLOAT(12.0F, run(in, "G1 E2", at, 10.0F).e_end_mm);
}

void test_a_code_needs_no_space_and_may_have_leading_zeros()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G1X10F600", c));
    TEST_ASSERT_EQUAL_FLOAT(10.0F, c.value_mm[0]);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("g01 X1", c));
    TEST_ASSERT_EQUAL(CommandType::Move, c.type);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("G00 X1", c));
    TEST_ASSERT_EQUAL(CommandType::Move, c.type);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("M0112", c));
    TEST_ASSERT_EQUAL(CommandType::EmergencyStop, c.type);
}

void test_the_last_job_is_cleared_by_its_command()
{
    gcode::Command command;
    TEST_ASSERT_TRUE(gcode::parseLine("SDCARD_RESET_FILE", command) == core::Status::Ok);
    TEST_ASSERT_TRUE(command.type == gcode::CommandType::ResetFile);
}

void test_a_path_stays_under_the_root_of_the_card()
{
    TEST_ASSERT_TRUE(gcode::validPath("a.gcode"));
    TEST_ASSERT_TRUE(gcode::validPath("dir/a..b.gcode"));
    TEST_ASSERT_TRUE(gcode::validPath(std::string(95, 'n').c_str()));
    TEST_ASSERT_FALSE(gcode::validPath(std::string(96, 'n').c_str()));
    for (const char* bad : {"", "..", "a/../b", "../b", "a/..", "a\\b", "a\"b", "a\nb", "a\tb"}) {
        TEST_ASSERT_FALSE_MESSAGE(gcode::validPath(bad), bad);
    }
}

void test_the_lines_of_a_job_are_read()
{
    Command c;
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SDCARD_PRINT_FILE FILENAME=cube.gcode", c));
    TEST_ASSERT_TRUE(c.type == CommandType::PrintFile);
    TEST_ASSERT_EQUAL_STRING("cube.gcode", c.path);
    TEST_ASSERT_EQUAL(Status::Ok,
                      parseLine("sdcard_print_file filename=\"my parts/Cube 1.gcode\"", c));
    TEST_ASSERT_EQUAL_STRING("my parts/Cube 1.gcode", c.path);
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("CANCEL_PRINT", c));
    TEST_ASSERT_TRUE(c.type == CommandType::CancelPrint);
}

void test_a_path_that_is_not_under_the_card_is_refused()
{
    Command c;
    const char* const bad[] = {"SDCARD_PRINT_FILE",
                               "SDCARD_PRINT_FILE FILENAME=",
                               "SDCARD_PRINT_FILE FILENAME=../a.gcode",
                               "SDCARD_PRINT_FILE FILENAME=a/../b.gcode",
                               "SDCARD_PRINT_FILE FILENAME=a\\b.gcode",
                               "SDCARD_PRINT_FILE FILENAME=\"a.gcode",
                               "SDCARD_PRINT_FILE FILENAME=a.gcode more",
                               "SDCARD_PRINT_FILE NAME=a.gcode"};
    for (const char* line : bad) {
        TEST_ASSERT_EQUAL_MESSAGE(Status::ParseError, parseLine(line, c), line);
    }
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SDCARD_PRINT_FILE FILENAME=a..b.gcode", c));
    // Not cut at a `;` of the name: another file would be printed.
    TEST_ASSERT_EQUAL(Status::Ok, parseLine("SDCARD_PRINT_FILE FILENAME=part;v2.gcode", c));
    TEST_ASSERT_EQUAL_STRING("part;v2.gcode", c.path);
}

void test_the_modes_of_a_source_are_reset_alone()
{
    gcode::Interpreter interpreter;
    const float at[gcode::AXES] = {10.0F, 0.0F, 0.0F};
    Command c;
    for (uint8_t source = 0; source < gcode::Interpreter::SOURCES; ++source) {
        interpreter.select(source);
        TEST_ASSERT_EQUAL(Status::Ok, parseLine("G91", c));
        TEST_ASSERT_EQUAL(Status::Ok, interpreter.apply(c, at, 0.0F));
    }
    interpreter.reset(2);
    for (uint8_t source = 0; source < 3; ++source) {
        interpreter.select(source);
        TEST_ASSERT_EQUAL(Status::Ok, parseLine("G1 X1", c));
        TEST_ASSERT_EQUAL(Status::Ok, interpreter.apply(c, at, 0.0F));
        TEST_ASSERT_EQUAL_FLOAT(source == 2 ? 1.0F : 11.0F, c.value_mm[0]);
    }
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
    RUN_TEST(test_update_toolhead_is_a_command);
    RUN_TEST(test_blank_and_comment_lines_are_nothing);
    RUN_TEST(test_unsupported_words_are_named_as_such);
    RUN_TEST(test_malformed_lines_are_parse_errors);
    RUN_TEST(test_a_failed_parse_leaves_no_command_behind);
    RUN_TEST(test_e_is_read_with_its_value);
    RUN_TEST(test_the_delta_of_e_follows_m82_m83_and_g91);
    RUN_TEST(test_the_flow_factor_scales_the_filament_and_not_the_e_of_the_file);
    RUN_TEST(test_the_modes_the_waits_and_the_reports);
    RUN_TEST(test_g4_waits_p_milliseconds_or_s_seconds);
    RUN_TEST(test_job_limits_and_the_speed_factor);
    RUN_TEST(test_the_two_lines_of_a_pressure_advance);
    RUN_TEST(test_the_lines_of_a_mesh_probed_by_hand);
    RUN_TEST(test_the_lines_of_the_z_offset);
    RUN_TEST(test_the_lines_that_use_drop_and_remove_the_mesh);
    RUN_TEST(test_the_two_lines_of_the_part_cooler);
    RUN_TEST(test_fan_and_slicer_lines_are_ignored_by_name);
    RUN_TEST(test_the_temperature_lines_are_read);
    RUN_TEST(test_the_calibration_lines_are_read);
    RUN_TEST(test_the_state_commands_are_read_without_their_words);
    RUN_TEST(test_the_feed_is_modal_and_scaled_by_the_speed_factor);
    RUN_TEST(test_relative_mode_and_the_offset_give_machine_targets);
    RUN_TEST(test_a_code_needs_no_space_and_may_have_leading_zeros);
    RUN_TEST(test_the_lines_of_a_job_are_read);
    RUN_TEST(test_a_path_stays_under_the_root_of_the_card);
    RUN_TEST(test_the_last_job_is_cleared_by_its_command);
    RUN_TEST(test_a_path_that_is_not_under_the_card_is_refused);
    RUN_TEST(test_the_modes_of_a_source_are_reset_alone);
    return UNITY_END();
}
