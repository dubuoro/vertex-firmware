#pragma once

#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/hal/IEndStops.hpp"

namespace vertex::app
{

// The legs of a homing, one axis after the other (ADR 0017). It knows nothing of the motion module
// or of the stream: the state task runs each leg it hands out, and calls advance() again when that
// leg has ended. For one axis, toward its minimum switch:
//   back-off (only if the switch is pressed), fast approach, retract, slow approach.
// An approach ends when the switch fires, or fails if the move runs out first. The position of the
// axis at the end of the slow approach is min_mm: the reference.
class Homing
{
  public:
    // How far past min_mm an approach is told to go, so that a switch at the edge is found.
    static constexpr float MARGIN_MM = 5.0F;

    // One move. `start_mm` is where the axis is taken to be before it, which the caller sets.
    struct Leg
    {
        float start_mm;
        float target_mm;
        float feed_mm_s;
        bool approach; // the stop of the axis is armed for it
    };

    enum class Outcome : uint8_t {
        Run,       // `leg` is the next move
        AxisHomed, // the axis of axis() has its reference; the next advance() goes on
        Finished,  // every axis asked for has been homed
        Failed,    // the axis of axis() was not homed; the sequence has ended
    };

    // Rejected for no axis, TravelLimitsRange when the search of an axis is longer than the planner
    // takes in one line. `config` must outlive the sequence.
    [[nodiscard]] core::Status begin(const core::MachineConfig& config, uint8_t axis_mask);
    bool active() const { return active_; }
    // The axis being homed, or the last one that was.
    uint8_t axis() const { return axis_; }
    void cancel() { active_ = false; }

    // Called once to begin and after each leg ended; `stops` tells whether it fired (an approach)
    // and whether the switch is pressed (at the start of an axis and after a back-off).
    Outcome advance(const hal::IEndStops& stops, Leg& leg);

  private:
    enum class Phase : uint8_t { Next, BackOff, Fast, Retract, Slow };

    float fastFeed() const;
    Outcome fail();
    Outcome run(Leg& leg, Phase phase, float start, float target, float feed, bool approach);
    Outcome fast(Leg& leg);

    const core::MachineConfig* config_ = nullptr;
    uint8_t pending_ = 0; // the axes not yet started
    uint8_t axis_ = 0;
    Phase phase_ = Phase::Next;
    bool active_ = false;
};

} // namespace vertex::app
