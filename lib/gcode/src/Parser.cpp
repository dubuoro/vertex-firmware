#include "vertex/gcode/Parser.hpp"

#include <cstddef>

namespace vertex::gcode
{

namespace
{

bool isDigit(char c)
{
    return c >= '0' && c <= '9';
}

char upper(char c)
{
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

bool isSpace(char c)
{
    return c == ' ' || c == '\t' || c == '\r';
}

// Reads [+-]digits[.digits] at `p` into `out`. At most 9 digits in all, so the arithmetic below
// stays close to exact in a float for the sizes that matter (mm to 0.001).
bool parseNumber(const char*& p, float& out)
{
    bool negative = false;
    if (*p == '-' || *p == '+') {
        negative = *p == '-';
        ++p;
    }
    uint32_t digits = 0;
    float value = 0.0F;
    bool any = false;
    while (isDigit(*p)) {
        value = value * 10.0F + static_cast<float>(*p - '0');
        ++p;
        ++digits;
        any = true;
    }
    if (*p == '.') {
        ++p;
        float scale = 0.1F;
        while (isDigit(*p)) {
            value += static_cast<float>(*p - '0') * scale;
            scale *= 0.1F;
            ++p;
            ++digits;
            any = true;
        }
    }
    if (!any || digits > 9) {
        return false;
    }
    out = negative ? -value : value;
    return true;
}

constexpr float MAX_DWELL_MS = 600'000.0F; // ten minutes: far above any file, far below a tick wrap

bool endsWord(char c)
{
    return c == '\0' || c == ';' || isSpace(c);
}

bool same(const char* a, const char* b)
{
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

struct Code
{
    const char* name;
    CommandType type;
};

constexpr Code CODES[] = {
    {"G0", CommandType::Move},
    {"G1", CommandType::Move},
    {"G4", CommandType::Dwell},
    {"G21", CommandType::Accepted},
    {"G28", CommandType::Home},
    {"G90", CommandType::Absolute},
    {"G91", CommandType::Relative},
    {"G92", CommandType::SetOffset},
    {"M18", CommandType::MotorsOff},
    {"M24", CommandType::Resume},
    {"M25", CommandType::Pause},
    {"M73", CommandType::Ignored},
    {"M82", CommandType::ExtrudeAbsolute},
    {"M83", CommandType::ExtrudeRelative},
    {"M84", CommandType::MotorsOff},
    {"M104", CommandType::HotendTarget},
    {"M105", CommandType::ReportTemp},
    {"M106", CommandType::Fan},
    {"M107", CommandType::Fan},
    {"M109", CommandType::HotendWait},
    {"M112", CommandType::EmergencyStop},
    {"M114", CommandType::ReportPosition},
    {"M115", CommandType::ReportInfo},
    {"M140", CommandType::BedTarget},
    {"M190", CommandType::BedWait},
    {"M204", CommandType::Limits},
    {"M220", CommandType::SpeedFactor},
    {"M221", CommandType::FlowFactor},
    {"M400", CommandType::Finish},
    {"M900", CommandType::PressureAdvance},
    {"M998", CommandType::SetPosition},
    {"M999", CommandType::ToolheadReset},
    {"SET_VELOCITY_LIMIT", CommandType::Limits},
    {"PID_CALIBRATE", CommandType::PidCalibrate},
    {"SAVE_CONFIG", CommandType::SaveConfig},
    {"SET_HEATER_TEMPERATURE", CommandType::HotendTarget},
    {"TURN_OFF_HEATERS", CommandType::HeatersOff},
    {"SET_PRESSURE_ADVANCE", CommandType::PressureAdvance},
    {"SAVE_GCODE_STATE", CommandType::SaveState},
    {"RESTORE_GCODE_STATE", CommandType::RestoreState},
    {"UPDATE_TOOLHEAD", CommandType::ToolheadUpdate},
    {"SDCARD_PRINT_FILE", CommandType::PrintFile},
    {"CANCEL_PRINT", CommandType::CancelPrint},
    {"SDCARD_RESET_FILE", CommandType::ResetFile},
    {"BED_MESH_CALIBRATE", CommandType::MeshCalibrate},
    {"BED_MESH_CLEAR", CommandType::MeshClear},
    {"BED_MESH_PROFILE", CommandType::MeshLoad},
    {"SET_GCODE_OFFSET", CommandType::ZOffset},
    {"Z_OFFSET_APPLY_ENDSTOP", CommandType::ZOffsetKeep},
    {"TESTZ", CommandType::MeshTest},
    {"ACCEPT", CommandType::MeshAccept},
    {"ABORT", CommandType::MeshAbort},
    {"EXCLUDE_OBJECT_DEFINE", CommandType::Ignored},
    {"EXCLUDE_OBJECT_START", CommandType::Ignored},
    {"EXCLUDE_OBJECT_END", CommandType::Ignored},
};

// The first word of the line, upper case, into `name`. A G or M code ends with its number, so it
// needs no space before the next word, and its leading zeros are dropped. A word too long to fit is
// nothing known.
bool readName(const char*& p, char (&name)[NAME_CAPACITY])
{
    uint8_t length = 0;
    const char first = upper(*p);
    if ((first == 'G' || first == 'M') && isDigit(p[1])) {
        name[length++] = first;
        ++p;
        while (*p == '0' && isDigit(p[1])) {
            ++p;
        }
        while (isDigit(*p) && length + 1U < NAME_CAPACITY) {
            name[length++] = *p++;
        }
        name[length] = '\0';
        return !isDigit(*p);
    }
    while (!endsWord(*p)) {
        if (length + 1U >= NAME_CAPACITY) {
            return false;
        }
        name[length++] = upper(*p++);
    }
    name[length] = '\0';
    return true;
}

// KEY=VALUE words. Only VELOCITY and ACCEL are used; the other limits of Klipper have no
// counterpart in the planner.
core::Status parseVelocityLimit(const char* p, Command& out)
{
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        char key[NAME_CAPACITY] = {};
        uint8_t length = 0;
        while (!endsWord(*p) && *p != '=' && length + 1U < NAME_CAPACITY) {
            key[length++] = upper(*p++);
        }
        float number = 0.0F;
        if (*p++ != '=' || !parseNumber(p, number) || !endsWord(*p)) {
            return core::Status::ParseError;
        }
        const bool velocity = same(key, "VELOCITY");
        if (velocity || same(key, "ACCEL")) {
            if (!(number > 0.0F)) {
                return core::Status::ParseError;
            }
            (velocity ? out.velocity_mm_s : out.accel_mm_s2) = number;
        }
    }
    return core::Status::Ok;
}

// Only ADVANCE is used: the extruder is one and the window is fixed.
core::Status parsePressureAdvance(const char* p, Command& out)
{
    bool found = false;
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        char key[NAME_CAPACITY] = {};
        uint8_t length = 0;
        while (!endsWord(*p) && *p != '=' && length + 1U < NAME_CAPACITY) {
            key[length++] = upper(*p++);
        }
        if (*p++ != '=') {
            return core::Status::ParseError;
        }
        if (!same(key, "ADVANCE")) {
            while (!endsWord(*p)) {
                ++p;
            }
            continue;
        }
        float number = 0.0F;
        if (!parseNumber(p, number) || !endsWord(*p) || !(number >= 0.0F)) {
            return core::Status::ParseError;
        }
        out.advance_s = number;
        found = true;
    }
    if (!found) {
        out.type = CommandType::Ignored; // a line that only sets the window, which is fixed
    }
    return core::Status::Ok;
}

// Z=0.1 or Z_ADJUST=-0.05, and MOVE=1. There is an offset of Z alone.
core::Status parseZOffset(const char* p, Command& out)
{
    bool found = false;
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        char key[NAME_CAPACITY] = {};
        uint8_t length = 0;
        while (!endsWord(*p) && *p != '=' && length + 1U < NAME_CAPACITY) {
            key[length++] = upper(*p++);
        }
        float number = 0.0F;
        if (*p++ != '=' || !parseNumber(p, number) || !endsWord(*p)) {
            return core::Status::ParseError;
        }
        if (same(key, "MOVE")) {
            out.move = number > 0.0F;
            continue;
        }
        const bool adjust = same(key, "Z_ADJUST");
        if (!adjust && !same(key, "Z")) {
            return core::Status::Unsupported;
        }
        if (found) {
            return core::Status::ParseError;
        }
        out.value_mm[2] = number;
        out.adjust = adjust;
        found = true;
    }
    return found ? core::Status::Ok : core::Status::ParseError;
}

// M106 and M107. There is one part cooler, P0: a line for another fan must not drive it.
core::Status parseFan(const char* p, Command& out)
{
    const bool off = same(out.name, "M107");
    float duty = off ? 0.0F : 255.0F;
    float index = 0.0F;
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        const char letter = upper(*p++);
        float number = 0.0F;
        if ((letter != 'P' && (letter != 'S' || off)) || !parseNumber(p, number) ||
            !(number >= 0.0F)) {
            return core::Status::ParseError;
        }
        (letter == 'P' ? index : duty) = number;
    }
    if (index != 0.0F) {
        out.type = CommandType::Ignored;
        return core::Status::Ok;
    }
    out.fan_duty = static_cast<uint8_t>(duty < 255.0F ? duty + 0.5F : 255.0F);
    return core::Status::Ok;
}

// M104, M105, M109, M140 and M190. There is one hotend, T0: a line for another must not heat it.
core::Status parseTemperature(const char* p, Command& out)
{
    const bool bed = out.type == CommandType::BedTarget || out.type == CommandType::BedWait;
    const bool report = out.type == CommandType::ReportTemp;
    float tool = 0.0F;
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        const char letter = upper(*p++);
        float number = 0.0F;
        const bool target = !report && (letter == 'S' || (bed && letter == 'R'));
        if ((!target && (bed || letter != 'T')) || !parseNumber(p, number) || !(number >= 0.0F)) {
            return core::Status::ParseError;
        }
        (target ? out.celsius : tool) = number;
    }
    return tool == 0.0F ? core::Status::Ok : core::Status::Unsupported;
}

// SET_HEATER_TEMPERATURE HEATER=extruder TARGET=200, the line of the web interface, and
// PID_CALIBRATE, which takes the same words and needs both.
core::Status parseHeaterTemperature(const char* p, Command& out)
{
    bool heater = false;
    bool target = false;
    const bool calibrate = out.type == CommandType::PidCalibrate;
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        char key[NAME_CAPACITY] = {};
        uint8_t length = 0;
        while (!endsWord(*p) && *p != '=' && length + 1U < NAME_CAPACITY) {
            key[length++] = upper(*p++);
        }
        if (*p++ != '=') {
            return core::Status::ParseError;
        }
        if (same(key, "TARGET")) {
            if (!parseNumber(p, out.celsius) || !endsWord(*p) || !(out.celsius >= 0.0F)) {
                return core::Status::ParseError;
            }
            target = true;
        } else if (same(key, "HEATER")) {
            char value[NAME_CAPACITY] = {};
            for (length = 0; !endsWord(*p) && length + 1U < NAME_CAPACITY;) {
                value[length++] = upper(*p++);
            }
            const bool bed = same(value, "HEATER_BED") && endsWord(*p);
            out.bed = bed;
            out.type = bed && !calibrate ? CommandType::BedTarget : out.type;
            heater = bed || (same(value, "EXTRUDER") && endsWord(*p));
            if (!heater) {
                return core::Status::Unsupported;
            }
        } else {
            return core::Status::ParseError;
        }
    }
    if (!heater) {
        return core::Status::Unsupported;
    }
    return calibrate && !target ? core::Status::ParseError : core::Status::Ok;
}

// SDCARD_PRINT_FILE FILENAME=name, in quotes when it has spaces. The path comes from outside and
// stays under the root of the card: no `..` part and no backslash.
core::Status parsePrintFile(const char* p, Command& out)
{
    while (isSpace(*p)) {
        ++p;
    }
    for (const char* key = "FILENAME="; *key != '\0'; ++key, ++p) {
        if (upper(*p) != *key) {
            return core::Status::ParseError;
        }
    }
    const bool quoted = *p == '"';
    if (quoted) {
        ++p;
    }
    size_t length = 0;
    // A `;` of the name is part of it: cut there, another file would be printed.
    while (*p != '\0' && (quoted ? *p != '"' : !isSpace(*p))) {
        if (length + 1U >= PATH_CAPACITY) {
            return core::Status::ParseError;
        }
        out.path[length++] = *p++;
    }
    if (quoted && *p++ != '"') {
        return core::Status::ParseError;
    }
    while (isSpace(*p)) {
        ++p;
    }
    if (length == 0 || (*p != '\0' && *p != ';')) {
        return core::Status::ParseError;
    }
    return validPath(out.path) ? core::Status::Ok : core::Status::ParseError;
}

// PROBE_COUNT=5 or PROBE_COUNT=5,4. The PROFILE that the web interface sends is not used: there is
// one mesh.
core::Status parseMeshCalibrate(const char* p, Command& out)
{
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        char key[NAME_CAPACITY] = {};
        uint8_t length = 0;
        while (!endsWord(*p) && *p != '=' && length + 1U < NAME_CAPACITY) {
            key[length++] = upper(*p++);
        }
        if (*p++ != '=') {
            return core::Status::ParseError;
        }
        if (same(key, "PROFILE")) {
            const bool quoted = *p == '"';
            p += quoted ? 1 : 0;
            while (*p != '\0' && (quoted ? *p != '"' : !endsWord(*p))) {
                ++p;
            }
            if (quoted && *p++ != '"') {
                return core::Status::ParseError;
            }
            continue;
        }
        if (!same(key, "PROBE_COUNT")) {
            return core::Status::Unsupported;
        }
        const auto count = [&p](uint8_t& points) {
            points = isDigit(*p) ? static_cast<uint8_t>(*p++ - '0') : uint8_t{0};
            return points >= MESH_MIN_POINTS && points <= MESH_MAX_POINTS;
        };
        if (!count(out.points[0])) {
            return core::Status::ParseError;
        }
        out.points[1] = out.points[0];
        if (*p == ',') {
            ++p;
            if (!count(out.points[1])) {
                return core::Status::ParseError;
            }
        }
        if (!endsWord(*p)) {
            return core::Status::ParseError;
        }
    }
    return core::Status::Ok;
}

// BED_MESH_PROFILE LOAD=default or REMOVE=default, the name in quotes or not. There is one mesh, of
// this name alone: SAVE, with which the web interface renames one, is refused.
core::Status parseMeshProfile(const char* p, Command& out)
{
    while (isSpace(*p)) {
        ++p;
    }
    char key[NAME_CAPACITY] = {};
    uint8_t length = 0;
    while (!endsWord(*p) && *p != '=' && length + 1U < NAME_CAPACITY) {
        key[length++] = upper(*p++);
    }
    if (*p++ != '=') {
        return core::Status::ParseError;
    }
    const bool remove = same(key, "REMOVE");
    if (!remove && !same(key, "LOAD")) {
        return core::Status::Unsupported;
    }
    const bool quoted = *p == '"';
    p += quoted ? 1 : 0;
    char name[NAME_CAPACITY] = {};
    length = 0;
    while (*p != '\0' && (quoted ? *p != '"' : !endsWord(*p)) && length + 1U < NAME_CAPACITY) {
        name[length++] = upper(*p++);
    }
    if (!same(name, "DEFAULT")) {
        return core::Status::Unsupported;
    }
    if (quoted && *p++ != '"') {
        return core::Status::ParseError;
    }
    while (isSpace(*p)) {
        ++p;
    }
    if (*p != '\0' && *p != ';') {
        return core::Status::ParseError;
    }
    out.type = remove ? CommandType::MeshRemove : CommandType::MeshLoad;
    return core::Status::Ok;
}

// TESTZ Z=-0.05, or Z= with one of the signs `-`, `--`, `+` and `++`.
core::Status parseMeshTest(const char* p, Command& out)
{
    while (isSpace(*p)) {
        ++p;
    }
    if (upper(*p) != 'Z' || p[1] != '=') {
        return core::Status::ParseError;
    }
    p += 2;
    const char sign = *p;
    const bool twice = sign != '\0' && p[1] == sign;
    if ((sign == '-' || sign == '+') && endsWord(p[twice ? 2 : 1])) {
        const Bisect one = sign == '-' ? Bisect::Down : Bisect::Up;
        const Bisect all = sign == '-' ? Bisect::DownAll : Bisect::UpAll;
        out.bisect = twice ? all : one;
        p += twice ? 2 : 1;
    } else if (!parseNumber(p, out.value_mm[2])) {
        return core::Status::ParseError;
    }
    while (isSpace(*p)) {
        ++p;
    }
    return *p == '\0' || *p == ';' ? core::Status::Ok : core::Status::ParseError;
}

// The words of a G or M code.
core::Status parseWords(const char* p, Command& out)
{
    const CommandType type = out.type;
    const bool axes = type == CommandType::Move || type == CommandType::Home ||
                      type == CommandType::SetOffset || type == CommandType::SetPosition;
    bool has_value = false; // G4, M204, M220 or M221 got one
    float accel = 0.0F;
    while (*p != '\0' && *p != ';') {
        if (isSpace(*p)) {
            ++p;
            continue;
        }
        const char letter = upper(*p++);
        if (letter < 'A' || letter > 'Z') {
            return core::Status::ParseError;
        }
        float number = 0.0F;
        // The axes of G28 and M84 are bare letters; a value after one is accepted and ignored.
        const bool bare =
            (type == CommandType::Home || type == CommandType::MotorsOff) && endsWord(*p);
        if (!bare && !parseNumber(p, number)) {
            return core::Status::ParseError;
        }
        if (type == CommandType::MotorsOff) {
            continue; // all drivers go off, whatever is named
        }
        if (axes && letter >= 'X' && letter <= 'Z') {
            const uint8_t axis = static_cast<uint8_t>(letter - 'X');
            if ((out.axis_mask & (1U << axis)) != 0) {
                return core::Status::ParseError; // the same axis twice
            }
            out.axis_mask = static_cast<uint8_t>(out.axis_mask | (1U << axis));
            out.value_mm[axis] = number;
        } else if (letter == 'E' && (type == CommandType::Move || type == CommandType::SetOffset)) {
            out.has_e = true;
            out.value_e = number;
        } else if (letter == 'F' && type == CommandType::Move) {
            out.has_feed = true;
            out.feed_mm_min = number;
        } else if (type == CommandType::Dwell && (letter == 'P' || letter == 'S')) {
            out.dwell_ms = letter == 'P' ? number : number * 1000.0F;
            if (!(out.dwell_ms >= 0.0F && out.dwell_ms <= MAX_DWELL_MS)) {
                return core::Status::ParseError;
            }
        } else if (type == CommandType::Limits &&
                   (letter == 'S' || letter == 'P' || letter == 'T' || letter == 'R')) {
            if (!(number > 0.0F)) {
                return core::Status::ParseError;
            }
            // The retract acceleration has nothing to act on; of print and travel, the lesser.
            if (letter != 'R') {
                accel = accel == 0.0F || number < accel ? number : accel;
                has_value = true;
            }
        } else if (type == CommandType::PressureAdvance && letter == 'K') {
            if (!(number >= 0.0F)) {
                return core::Status::ParseError;
            }
            out.advance_s = number;
            has_value = true;
        } else if (type == CommandType::FlowFactor && letter == 'T' && number == 0.0F) {
            continue; // the one extruder
        } else if ((type == CommandType::SpeedFactor || type == CommandType::FlowFactor) &&
                   letter == 'S') {
            out.percent = number;
            has_value = number > 0.0F;
        } else {
            return core::Status::Unsupported;
        }
    }
    if (type == CommandType::Limits) {
        out.accel_mm_s2 = accel;
    }
    if ((type == CommandType::Limits || type == CommandType::SpeedFactor ||
         type == CommandType::FlowFactor) &&
        !has_value) {
        return core::Status::ParseError;
    }
    if (type == CommandType::PressureAdvance && !has_value) {
        out.type = CommandType::Ignored;
    }
    if (type == CommandType::SetPosition && out.axis_mask == 0) {
        return core::Status::ParseError;
    }
    if (type == CommandType::SetOffset && out.axis_mask == 0 && !out.has_e) {
        return core::Status::ParseError;
    }
    if (type == CommandType::Home && out.axis_mask == 0) {
        out.axis_mask = 7; // no axis named: all of them
    }
    return core::Status::Ok;
}

core::Status parse(const char* p, Command& out)
{
    while (isSpace(*p)) {
        ++p;
    }
    if (*p == '\0' || *p == ';') {
        return core::Status::Ok;
    }
    if (!readName(p, out.name)) {
        out.unknown = true;
        return core::Status::Unsupported;
    }
    for (const Code& code : CODES) {
        if (same(out.name, code.name)) {
            out.type = code.type;
            // A stop is never refused for its words (#254).
            if (code.type == CommandType::EmergencyStop) {
                return core::Status::Ok;
            }
            // The words of the two state commands are not read: there is one slot, and a
            // MOVE=1 of a restore moves nothing.
            if (code.type == CommandType::Ignored || code.type == CommandType::SaveState ||
                code.type == CommandType::RestoreState || code.type == CommandType::HeatersOff ||
                code.type == CommandType::SaveConfig || code.type == CommandType::CancelPrint ||
                code.type == CommandType::ResetFile || code.type == CommandType::MeshAccept ||
                code.type == CommandType::MeshAbort || code.type == CommandType::MeshClear ||
                code.type == CommandType::ZOffsetKeep) {
                return core::Status::Ok;
            }
            if (code.type == CommandType::MeshCalibrate) {
                return parseMeshCalibrate(p, out);
            }
            if (code.type == CommandType::ZOffset) {
                return parseZOffset(p, out);
            }
            if (code.type == CommandType::MeshLoad) {
                return parseMeshProfile(p, out);
            }
            if (code.type == CommandType::MeshTest) {
                return parseMeshTest(p, out);
            }
            if (code.type == CommandType::PrintFile) {
                return parsePrintFile(p, out);
            }
            if (same(code.name, "SET_PRESSURE_ADVANCE")) {
                return parsePressureAdvance(p, out);
            }
            if (code.type == CommandType::Fan) {
                return parseFan(p, out);
            }
            if (same(code.name, "SET_HEATER_TEMPERATURE") ||
                code.type == CommandType::PidCalibrate) {
                return parseHeaterTemperature(p, out);
            }
            if (code.type == CommandType::HotendTarget || code.type == CommandType::HotendWait ||
                code.type == CommandType::ReportTemp || code.type == CommandType::BedTarget ||
                code.type == CommandType::BedWait) {
                return parseTemperature(p, out);
            }
            return same(code.name, "SET_VELOCITY_LIMIT") ? parseVelocityLimit(p, out)
                                                         : parseWords(p, out);
        }
    }
    const bool code = (out.name[0] == 'G' || out.name[0] == 'M') && isDigit(out.name[1]);
    bool extended = false;
    for (const char* c = out.name; *c != '\0'; ++c) {
        extended = extended || *c == '_';
    }
    out.unknown = true;
    return code || extended ? core::Status::Unsupported : core::Status::ParseError;
}

} // namespace

bool validPath(const char* path)
{
    size_t i = 0;
    for (; path[i] != '\0'; ++i) {
        const auto c = static_cast<unsigned char>(path[i]);
        if (i + 1U >= PATH_CAPACITY || c < 0x20U || c == '\\' || c == '"') {
            return false;
        }
        if (c == '.' && path[i + 1] == '.' && (i == 0 || path[i - 1] == '/') &&
            (path[i + 2] == '\0' || path[i + 2] == '/')) {
            return false;
        }
    }
    return i != 0;
}

core::Status parseLine(const char* line, Command& out)
{
    out = Command{};
    const core::Status status = parse(line, out);
    if (status != core::Status::Ok) {
        Command refused;
        refused.unknown = out.unknown;
        for (uint8_t i = 0; refused.unknown && i + 1U < NAME_CAPACITY; ++i) {
            refused.name[i] = out.name[i];
        }
        out = refused;
    }
    return status;
}

} // namespace vertex::gcode
