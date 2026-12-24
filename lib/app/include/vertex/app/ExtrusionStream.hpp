#pragma once

#include <atomic>
#include <cstdint>

#include "vertex/core/SpscRing.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/motion/IExtrusionSink.hpp"
#include "vertex/proto/StepSegments.hpp"

namespace vertex::app
{

// The extruder stream of the main board (extrusion §5). The motion context only queues step times:
// the CAN controller takes frames from the core of the state task alone, which encodes, sends and
// keeps the heartbeat in poll().
class ExtrusionStream final : public motion::IExtrusionSink
{
  public:
    static constexpr uint32_t QUEUE = 32; // batches, one of them kept for the end of a run

    // Motion context.
    [[nodiscard]] core::Status push(const uint64_t* ticks, uint32_t count, int8_t dir) override;
    void endRun() override;
    void abort() override;

    // State context. Stream tick 0 of the output just started was at `at`.
    void start(core::Tick at);
    // Send nothing until the next start(), and drop what is held.
    void halt();
    void poll(core::Tick now, hal::ICanBus& can);

  private:
    static constexpr uint32_t BATCH = 32;
    static constexpr uint32_t STEPS = 256; // taken from the queue and not yet encoded

    struct Batch
    {
        uint64_t ticks[BATCH];
        uint32_t epoch;
        uint8_t count; // 0: the run ends here
        int8_t dir;
    };

    void take(core::Tick now);
    bool build(core::Tick now, hal::CanFrame& out);
    void anchor(hal::CanFrame& out);
    void clear();

    core::SpscRing<Batch, QUEUE> queue_;
    std::atomic<uint32_t> epoch_{0}; // written by the motion context: what is older is dropped
    Batch scratch_{};                // the motion context's

    uint64_t steps_[STEPS] = {};
    uint32_t count_ = 0;
    int8_t dir_ = 1;
    core::Tick since_{}; // when the oldest of steps_ was taken
    uint32_t held_epoch_ = 0;
    bool turned_ = false; // the queue holds steps of the other direction
    bool ended_ = false;  // the queue gave the end of the run

    proto::Replay replay_;
    uint64_t anchor_tick_ = 0; // of the last anchor, stream ticks
    int8_t anchor_dir_ = 1;
    bool anchored_ = false;
    bool run_ = false; // a RESUME is out and the end is not
    bool started_ = false;
    core::Tick start_{};
    core::Tick sent_at_{};
    hal::CanFrame frame_; // built and not yet accepted by the controller
    bool waiting_ = false;
};

} // namespace vertex::app
