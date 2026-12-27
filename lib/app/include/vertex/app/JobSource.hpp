#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/hal/IConsole.hpp"
#include "vertex/hal/IJobFile.hpp"

namespace vertex::app
{

// The lines of a file as the third console of the board: comments and blank lines are dropped, and
// one line is handed over at a time, the next one only when the last is answered.
class JobSource final : public hal::IConsole
{
  public:
    enum class Fault : uint8_t { None, Read, LineTooLong };

    explicit JobSource(hal::IJobFile& file) : file_(file) {}

    void start(const char* path);
    void stop() { file_.close(); }

    [[nodiscard]] bool readLine(char* out, size_t capacity) override;
    // An "ok" answers the line; a "!!" is kept as the refusal and no other line is handed over.
    void writeLine(const char* text) override;
    // The line handed over needs no answer.
    void answered() { waiting_ = false; }

    uint32_t position() const { return taken_; } // bytes of the file
    // The file ended and its last line was answered.
    bool finished() const { return ended_ && length_ == 0 && !waiting_; }
    Fault fault() const { return fault_; }
    const char* refusal() const { return refusal_; } // empty when none
    uint32_t line() const { return number_; }        // of the file, of the line handed over last

  private:
    static constexpr size_t LINE = 96; // the longest line the board takes, with its NUL
    static constexpr size_t CHUNK = 256;
    // Read in one call at most, so that a long run of comments does not hold the state task.
    static constexpr size_t PER_CALL = 4096;

    // True when `c` ends a command, now in text_.
    bool take(char c);

    hal::IJobFile& file_;
    char chunk_[CHUNK] = {};
    size_t at_ = 0;
    size_t held_ = 0; // bytes of chunk_
    char text_[LINE] = {};
    size_t length_ = 0;
    char refusal_[64] = {};
    uint32_t number_ = 0;
    uint32_t taken_ = 0;
    uint32_t ends_ = 0; // line ends seen
    bool comment_ = false;
    bool waiting_ = false;
    bool ended_ = false;
    bool blank_ = true;
    Fault fault_ = Fault::None;
};

} // namespace vertex::app
