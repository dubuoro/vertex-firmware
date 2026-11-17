// Planner, generator and ring wired together, with the controls (pause, resume, abort) of the
// motion-architecture spike (#20, #32). Throwaway.
#pragma once

#include "generator.h"
#include "planner.h"
#include "ring_sink.h"

namespace vertex::spike
{

struct ModelConfig
{
    PlannerConfig planner{};
    FillMode mode = FillMode::Float;
    size_t ring_depth = RING_BUFS;  // buffers committed ahead of the DMA
    float pause_decel = 0.0F;       // mm/s^2, 0 = the planner's acceleration
    bool pause_at_boundary = false;  // stop at a block end instead of mid-block
};

class MotionModel
{
public:
    void init(const ModelConfig& config);

    /// Fills the ring completely (the stream starts when the first buffer is committed).
    void prime();
    /// The DMA finishes one buffer and the generator refills one.
    void step();
    void run(size_t buffers);
    /// Runs until the generator has nothing left to emit. Returns false on `max_buffers`.
    bool runUntilIdle(size_t max_buffers);

    /// First tick the DMA has not yet finished (start of the buffer being played).
    Tick playTick() const { return sink.playedTick(); }
    /// First tick that can still be changed (the end of the committed ring).
    Tick holdTick() const { return sink.committedTick(); }

    [[nodiscard]] Status pause(PauseReport* report) { return generator.pause(report); }
    [[nodiscard]] Status resume() { return generator.resume(); }

    /// Abort at `at_tick`: the stream ends there (see RingSink::abortAt) and everything not yet
    /// emitted is dropped. Returns the tick the stream ended at.
    Tick abort(Tick at_tick);
    /// After `abort`: a new stream from the next buffer boundary and the planner position taken
    /// from the steps actually emitted. Moves added after this one run from where it stopped.
    /// Returns the tick the new stream starts at. Without it the sink stays closed.
    Tick restartAfterAbort();

    Planner planner;
    Generator generator;
    RingSink sink;

private:
    void refill();
    uint8_t tmp_[BUF_BYTES] = {};
};

}  // namespace vertex::spike
