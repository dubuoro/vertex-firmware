#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "vertex/core/SpscRing.hpp"
#include "vertex/hal/IConsole.hpp"
#include "vertex/web/IMachine.hpp"
#include "vertex/web/Session.hpp"

namespace vertex::web
{

// The crossing between the server task and the state task, with no lock. To the session it is the
// machine, to the board it is the console of the web. Each side is one task: the server calls the
// IMachine methods, the state task all the others.
class Bridge final : public IMachine, public hal::IConsole
{
  public:
    // `cut` stops the outputs from the server task, past the queue of lines.
    explicit Bridge(void (*cut)()) : stop_(cut) {}

    void read(Snapshot& out) override;
    [[nodiscard]] bool submit(const char* line) override;
    [[nodiscard]] bool answer(char* out, size_t capacity) override;
    [[nodiscard]] bool start(const char* path) override;
    void stop() override { stop_(); }
    void restart() override { restart_.store(true, std::memory_order_release); }

    [[nodiscard]] bool readLine(char* out, size_t capacity) override;
    void writeLine(const char* text) override;
    // The path of a start(), false when none waits.
    [[nodiscard]] bool readStart(char (&path)[gcode::PATH_CAPACITY]);
    void publish(const Snapshot& snapshot);
    // Whether the last publish() held a job; of any task.
    bool jobActive() const { return job_.load(std::memory_order_acquire); }
    // True once for each restart() asked.
    bool restartWanted() { return restart_.exchange(false, std::memory_order_acq_rel); }
    // Answers dropped because the server did not take them: a script may then wait for ever.
    uint32_t lost() const { return answers_.dropped(); }

  private:
    struct Line
    {
        char text[Session::LINE];
    };

    struct Path
    {
        char text[gcode::PATH_CAPACITY];
    };

    static constexpr uint8_t FRESH = 4; // beside the index of the buffer in flight

    void (*stop_)();
    std::atomic<bool> restart_{false};
    std::atomic<bool> job_{false};
    core::SpscRing<Line, 4> lines_;
    core::SpscRing<Path, 2> starts_;
    core::SpscRing<Line, 16> answers_;

    // Three buffers: the writer owns one, the reader one, and the third is in flight, so neither
    // side retries or waits for the other.
    Snapshot snapshots_[3];
    std::atomic<uint8_t> flight_{1};
    uint8_t write_ = 0; // the state task alone
    uint8_t read_ = 2;  // the server task alone
};

} // namespace vertex::web
