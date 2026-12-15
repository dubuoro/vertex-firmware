#include "vertex/gcode/Parser.hpp"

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

} // namespace

core::Status parseLine(const char* line, Command& out)
{
    out = Command{};
    const char* p = line;
    bool seen_word = false;
    bool is_move = false;
    bool is_estop = false;
    bool is_reset = false;
    bool is_pause = false;
    bool is_resume = false;
    bool is_position = false;
    bool is_home = false;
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
        // The axes of G28 are bare letters, and a value after one is accepted and ignored.
        const bool bare = is_home && (*p == '\0' || *p == ';' || isSpace(*p));
        if (!bare && !parseNumber(p, number)) {
            return core::Status::ParseError;
        }
        if (!seen_word) {
            seen_word = true;
            if (letter == 'G' && (number == 0.0F || number == 1.0F)) {
                is_move = true;
            } else if (letter == 'G' && number == 28.0F) {
                is_home = true;
            } else if (letter == 'M' && number == 112.0F) {
                is_estop = true;
            } else if (letter == 'M' && number == 25.0F) {
                is_pause = true;
            } else if (letter == 'M' && number == 24.0F) {
                is_resume = true;
            } else if (letter == 'M' && number == 998.0F) {
                is_position = true;
            } else if (letter == 'M' && number == 999.0F) {
                is_reset = true;
            } else if (letter == 'G' || letter == 'M') {
                return core::Status::Unsupported;
            } else {
                return core::Status::ParseError;
            }
            continue;
        }
        if (!is_move && !is_position && !is_home) {
            return core::Status::Unsupported;
        }
        if (letter == 'X' || letter == 'Y' || letter == 'Z') {
            const uint8_t axis = static_cast<uint8_t>(letter - 'X');
            if ((out.axis_mask & (1U << axis)) != 0) {
                return core::Status::ParseError; // the same axis twice
            }
            out.axis_mask = static_cast<uint8_t>(out.axis_mask | (1U << axis));
            out.value_mm[axis] = number;
        } else if (letter == 'F' && is_move) {
            out.has_feed = true;
            out.feed_mm_min = number;
        } else {
            return core::Status::Unsupported;
        }
    }
    if (is_position && out.axis_mask == 0) {
        return core::Status::ParseError;
    }
    if (is_home && out.axis_mask == 0) {
        out.axis_mask = 7; // no axis named: all of them
    }
    if (is_move) {
        out.type = CommandType::Move;
    } else if (is_home) {
        out.type = CommandType::Home;
    } else if (is_estop) {
        out.type = CommandType::EmergencyStop;
    } else if (is_reset) {
        out.type = CommandType::ToolheadReset;
    } else if (is_pause) {
        out.type = CommandType::Pause;
    } else if (is_resume) {
        out.type = CommandType::Resume;
    } else if (is_position) {
        out.type = CommandType::SetPosition;
    }
    return core::Status::Ok;
}

} // namespace vertex::gcode
