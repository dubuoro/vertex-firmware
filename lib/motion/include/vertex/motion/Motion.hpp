#pragma once

#include <atomic>
#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/RamCode.hpp"
#include "vertex/core/SpscRing.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/hal/IStepOutput.hpp"
#include "vertex/motion/PartTiming.hpp"
#include "vertex/motion/Planner.hpp"
#include "vertex/motion/StepLanes.hpp"

namespace vertex::motion
{

// The step stream of queued moves, shared by three contexts (ADR 0002, ADR 0007):
//   - the state context submits moves and restarts;
//   - the motion context, service(), plans them and prepares the parts in float;
//   - the step interrupt, fill(), writes the pulses of the prepared parts with integers only.
// Single-producer, single-consumer rings carry everything between them.
class Motion
{
  public:
    static constexpr uint32_t REQUESTS = 32; // moves waiting for the motion context
    static constexpr uint32_t PARTS = 64;    // prepared parts waiting for the interrupt

    // Before the other contexts run. The position is zero.
    void init(const core::MachineConfig& config);

    // State context. A move to an absolute position, mm. Rejected when the queue is full.
    [[nodiscard]] core::Status submit(const float target_mm[core::AXIS_COUNT], float feed_mm_s);
    // State context, with the output stopped only. Queued after the moves already submitted:
    // drops what was not put out and starts the stream again at tick 0. The position is kept.
    void restart();
    // A part is prepared: the output can be started.
    bool ready() const;
    // Nothing queued, and the last pulse has reached the pins.
    bool idle() const;
    // The stream ran past a part that ends moving before the next one was prepared.
    bool starved() const;

    // Motion context. To be called after each fill and at least once a millisecond.
    void service();

    // Step interrupt: fills one buffer of STEP_BUFFER_BYTES.
    // ISR-SAFE
    VERTEX_RAM_CODE void fill(uint8_t* buffer);
    hal::StepFiller filler() { return {&fillThunk, this}; }

  private:
    struct Request
    {
        float target_mm[core::AXIS_COUNT];
        float feed_mm_s;
        bool restart;
    };
    // The part itself from the motion context; the cursors are the interrupt's once published.
    struct Prepared
    {
        PartTiming timing;
        int32_t k_next[core::AXIS_COUNT];
        uint64_t next_tick[core::AXIS_COUNT];
    };
    struct DirEvent
    {
        uint64_t tick;
        uint8_t level;
    };

    // ISR-SAFE
    VERTEX_RAM_CODE static void fillThunk(void* self, uint8_t* buffer);
    void resetStream();
    bool restartQueued();
    void takeRequests();
    void scheduleDir(const Prepared& part);

    Planner planner_;
    core::SpscRing<Request, 2 * REQUESTS> requests_; // room for a restart behind a full queue
    core::SpscRing<Prepared, PARTS> parts_;
    core::SpscRing<DirEvent, PARTS> dir_events_[core::AXIS_COUNT]; // at most one per part

    std::atomic<uint32_t> restarts_{0}; // queued and not yet done
    std::atomic<bool> planning_{false}; // the planner holds blocks
    std::atomic<bool> starved_{false};
    std::atomic<uint32_t> fills_{0};       // buffers filled or being filled since the restart
    std::atomic<uint32_t> quiet_fills_{0}; // the last ones without a pulse

    // Motion context.
    Prepared scratch_{};
    uint64_t cursor_tick_ = 0;
    int64_t cursor_frac_q_ = 0;
    uint64_t last_start_ = 0; // of the last part prepared
    uint64_t axis_free_tick_[core::AXIS_COUNT] = {};
    uint8_t plan_dir_[core::AXIS_COUNT] = {};
    bool invert_[core::AXIS_COUNT] = {};

    // Step interrupt.
    uint8_t fill_dir_[core::AXIS_COUNT] = {};
    uint32_t carry_[core::AXIS_COUNT] = {};
    uint64_t next_allowed_[core::AXIS_COUNT] = {}; // the earliest next pulse
};

} // namespace vertex::motion
