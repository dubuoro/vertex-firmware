#pragma once

// The fault commands of the bench environment (#106), for the checks of
// docs/phases/01-bench-runbook-safety.md. Compiled only with VERTEX_BENCH: the production image
// holds none of it, and nothing here turns a protection off except where a command says so.
#ifdef VERTEX_BENCH

#    include <cstddef>

#    include "CanBus.hpp"
#    include "StepOutput.hpp"
#    include "vertex/app/MainBoard.hpp"
#    include "vertex/core/EstopLatch.hpp"
#    include "vertex/hal/ICanBus.hpp"
#    include "vertex/hal/IConsole.hpp"
#    include "vertex/hal/IDriverBus.hpp"
#    include "vertex/hal/IFlash.hpp"
#    include "vertex/motion/Motion.hpp"
#    include "vertex/storage/FlashGate.hpp"

namespace vertex::bench
{

// One sector at a time of the `coredump` partition, which holds nothing since the core dump to
// flash is off. The erase goes through the ESP-IDF function, so the link wraps it.
class BenchFlash final : public hal::IFlash
{
  public:
    [[nodiscard]] core::Status erase(uint32_t sector) override;
    [[nodiscard]] core::Status write(uint32_t offset, const uint8_t* data, size_t size) override;
};

struct BenchPorts
{
    platform::CanBus& can;
    storage::FlashGate& gate;
    core::EstopLatch& latch;
    platform::StepOutput& steps;
    const motion::Motion& motion;
    hal::IDriverBus& drivers; // used from the state task only, which is where the lines are read
};

// Takes the lines that start with `!` and passes the others on, so MainBoard is unchanged.
class BenchConsole final : public hal::IConsole
{
  public:
    BenchConsole(hal::IConsole& inner, const BenchPorts& ports) : inner_(inner), ports_(ports) {}
    // For `!th heat`: the board is built after its console, which it takes.
    void setBoard(app::MainBoard& board) { board_ = &board; }
    // The task and the timer of the commands, made once: no heap after initialisation.
    [[nodiscard]] core::Status init();
    [[nodiscard]] bool readLine(char* out, size_t capacity) override;
    void writeLine(const char* text) override { inner_.writeLine(text); }

  private:
    void run(const char* line);

    hal::IConsole& inner_;
    BenchPorts ports_;
    app::MainBoard* board_ = nullptr;
};

} // namespace vertex::bench

#endif // VERTEX_BENCH
