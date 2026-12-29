#pragma once

#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::gcode
{

enum class CommandType : uint8_t {
    None,            // a blank line or a comment
    Move,            // G0 or G1: a straight move of the axes named by axis_mask
    EmergencyStop,   // M112
    ToolheadReset,   // M999: restart a toolhead that is latched in ESTOP
    ToolheadUpdate,  // UPDATE_TOOLHEAD: write the image the main board carries (update §3)
    Pause,           // M25: brake the move under way and hold the rest
    Resume,          // M24: play what is held
    SetPosition,     // M998: the axes named by axis_mask are at these positions
    Home,            // G28: home the axes named by axis_mask, all of them when none is named
    Absolute,        // G90
    Relative,        // G91
    SetOffset,       // G92: the position of the axes named by axis_mask is read as these
    Accepted,        // G21: nothing to do
    ExtrudeAbsolute, // M82
    ExtrudeRelative, // M83
    Dwell,           // G4: wait dwell_ms after the moves end
    Finish,          // M400: answered when the moves have ended
    MotorsOff,       // M84, M18
    ReportPosition,  // M114
    ReportInfo,      // M115
    Limits,          // M204, SET_VELOCITY_LIMIT: a zero field leaves that limit as it is
    SpeedFactor,     // M220
    FlowFactor,      // M221
    PressureAdvance, // M900, SET_PRESSURE_ADVANCE
    SaveState,       // SAVE_GCODE_STATE: keep the distance mode and the feed
    RestoreState,    // RESTORE_GCODE_STATE: take back what was saved
    Fan,             // M106, M107: the duty of the part cooler in fan_duty
    HotendTarget,    // M104, SET_HEATER_TEMPERATURE: the target in celsius
    HotendWait,      // M109: the same, and the line waits for the temperature
    ReportTemp,      // M105
    BedTarget,       // M140, SET_HEATER_TEMPERATURE
    BedWait,         // M190: the same, and the line waits for the temperature
    HeatersOff,      // TURN_OFF_HEATERS
    PidCalibrate,    // PID_CALIBRATE: the heater in bed, the target in celsius
    SaveConfig,      // SAVE_CONFIG: write the calibrated gains and the bed mesh
    PrintFile,       // SDCARD_PRINT_FILE: start a job from the file at `path`
    CancelPrint,     // CANCEL_PRINT: end the job
    ResetFile,       // SDCARD_RESET_FILE: forget the job that ended
    MeshCalibrate,   // BED_MESH_CALIBRATE: probe a mesh of `points` by hand
    MeshTest,        // TESTZ: try another height, by value_mm[2] or as `bisect` says
    MeshAccept,      // ACCEPT: keep the height and go to the next point
    MeshAbort,       // ABORT: end the probing without a mesh
    MeshClear,       // BED_MESH_CLEAR: stop using the mesh
    MeshLoad,        // BED_MESH_PROFILE LOAD=default: use it again
    MeshRemove,      // BED_MESH_PROFILE REMOVE=default: forget it at the next save
    ZOffset,         // SET_GCODE_OFFSET Z= or Z_ADJUST=, the value in value_mm[2]
    ZOffsetKeep,     // Z_OFFSET_APPLY_ENDSTOP: the offset is for SAVE_CONFIG to write
    Ignored,         // slicer lines; `name` says which
};

// The heights TESTZ names by a sign: half way to the nearest one tried on that side, or all of it.
enum class Bisect : uint8_t { None, Down, DownAll, Up, UpAll };

constexpr uint8_t AXES = 3;
constexpr uint8_t MESH_MIN_POINTS = 2;
constexpr uint8_t MESH_MAX_POINTS = 7;
constexpr uint8_t NAME_CAPACITY = 32;
constexpr uint8_t PATH_CAPACITY = 96; // a line of the board is shorter

struct Command
{
    CommandType type = CommandType::None;
    bool unknown = false;  // a refused line whose first word is no command; `name` says which
    uint8_t axis_mask = 0; // bit 0 X, bit 1 Y, bit 2 Z
    float value_mm[AXES] = {0.0F, 0.0F, 0.0F};
    bool has_feed = false;
    float feed_mm_min = 0.0F;
    bool has_e = false;
    float value_e = 0.0F;    // the E word as read
    float e_delta_mm = 0.0F; // set by the interpreter on a move: the filament it feeds
    float e_end_mm = 0.0F;   // and the E the file reads at its end, without the flow factor
    float dwell_ms = 0.0F;
    float velocity_mm_s = 0.0F;
    float accel_mm_s2 = 0.0F;
    float percent = 0.0F;
    float advance_s = 0.0F;
    uint8_t fan_duty = 0; // 0 to 255
    float celsius = 0.0F; // a temperature target, 0 for off
    bool bed = false;     // the heater of a PID_CALIBRATE
    bool adjust = false;  // the offset is added to the present one
    bool move = false;    // and Z goes there at once
    Bisect bisect = Bisect::None;
    uint8_t points[2] = {4, 4};    // of a mesh, X and Y
    char name[NAME_CAPACITY] = {}; // the first word, upper case
    char path[PATH_CAPACITY] = {}; // of SDCARD_PRINT_FILE, from the root of the card
};

// The subset of gcode §3. Letters may be either case and `;` starts a comment. A number
// is a sign, digits and an optional fraction: no exponent. Returns ParseError for a malformed line
// and Unsupported for a well formed word outside the subset. The words of an ignored line and of
// M112 are not read.
[[nodiscard]] core::Status parseLine(const char* line, Command& out);

// Whether `path` names a file from the root of the card: not empty, under PATH_CAPACITY, with no
// `..` part, backslash, quote or control character. It is checked wherever a path comes in.
[[nodiscard]] bool validPath(const char* path);

} // namespace vertex::gcode
