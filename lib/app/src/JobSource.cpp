#include "vertex/app/JobSource.hpp"

#include <cstring>

#include "vertex/gcode/Parser.hpp"

namespace vertex::app
{

void JobSource::start(const char* path)
{
    at_ = 0;
    held_ = 0;
    length_ = 0;
    refusal_[0] = '\0';
    number_ = 0;
    taken_ = 0;
    ends_ = 0;
    comment_ = false;
    waiting_ = false;
    ended_ = false;
    blank_ = true;
    fault_ = Fault::None;
    file_.open(path);
}

bool JobSource::take(char c)
{
    if (c == '\n') {
        const bool command = !blank_;
        ++ends_;
        if (command) {
            text_[length_] = '\0';
            number_ = ends_;
        } else {
            length_ = 0;
        }
        comment_ = false;
        blank_ = true;
        return command;
    }
    if (c == ';') {
        comment_ = true;
    }
    if (comment_ || c == '\r') {
        return false;
    }
    if (length_ + 1 >= LINE || c == '\0') {
        // The words of an ignored command are not read, however long: slicers name each object.
        text_[length_] = '\0';
        gcode::Command command;
        if (c != '\0' && gcode::parseLine(text_, command) == core::Status::Ok &&
            command.type == gcode::CommandType::Ignored) {
            comment_ = true; // the rest of it
            return false;
        }
        fault_ = Fault::LineTooLong; // a cut line is another command
        number_ = ends_ + 1;
        return false;
    }
    blank_ = blank_ && (c == ' ' || c == '\t');
    text_[length_++] = c;
    return false;
}

bool JobSource::readLine(char* out, size_t capacity)
{
    if (waiting_ || refusal_[0] != '\0' || fault_ != Fault::None || capacity < LINE) {
        return false;
    }
    bool command = false;
    for (size_t taken = 0; !command && taken < PER_CALL && fault_ == Fault::None;) {
        if (at_ == held_) {
            at_ = 0;
            held_ = 0;
            if (ended_) {
                return false;
            }
            const hal::IJobFile::Read read = file_.read(chunk_, sizeof chunk_, held_);
            if (read == hal::IJobFile::Read::Wait) {
                held_ = 0;
                return false;
            }
            if (read == hal::IJobFile::Read::Error) {
                held_ = 0;
                fault_ = Fault::Read;
                return false;
            }
            if (read == hal::IJobFile::Read::End) {
                held_ = 0;
                ended_ = true;
                command = take('\n'); // the last line may have no newline
                break;
            }
        }
        command = take(chunk_[at_++]);
        ++taken;
        ++taken_;
    }
    if (!command) {
        return false;
    }
    std::memcpy(out, text_, length_ + 1);
    length_ = 0;
    waiting_ = true;
    return true;
}

void JobSource::writeLine(const char* text)
{
    if (std::strncmp(text, "ok", 2) == 0) {
        waiting_ = false;
    } else if (std::strncmp(text, "!!", 2) == 0) {
        std::strncpy(refusal_, text, sizeof refusal_ - 1);
    }
}

} // namespace vertex::app
