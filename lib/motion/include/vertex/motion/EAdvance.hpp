#pragma once

#include <cstdint>

#include "vertex/motion/PartTiming.hpp"

namespace vertex::motion
{

// The profile of E in time, and its smoothed pressure advance: the mean of E + K dE/dt over a
// window, the weight falling linearly from the centre to zero at the ends. Positions are in steps
// and continuous; a part adds up to three spans of it, one a phase of its trapezoid. Motion
// context.
class EAdvance
{
  public:
    static constexpr uint32_t HALF = 40'000; // ticks, half the window of 40 ms
    static constexpr uint32_t SPANS = 256;

    void reset();
    // The E of a part that starts at `start`. When full the oldest span goes.
    void add(const PlannedBlock& planned, uint64_t start);
    // Drops what is from `at` on: a pause cut it off.
    void cut(uint64_t at);
    // Drops what ended before `before`.
    void forget(uint64_t before);
    bool room() const { return count_ + 3U <= SPANS; }
    uint64_t end() const; // of the last span, 0 with none
    // The smoothed position at `t`, in steps past `from`. Between and after the spans E rests.
    float value(uint64_t t, int32_t from) const;

  private:
    struct Span
    {
        uint64_t t0;
        uint64_t t1;
        int32_t base; // whole steps of the position at t0
        float e0;     // and the rest
        float v;      // steps per tick
        float a;      // steps per tick squared
        float k;      // the advance, ticks
    };

    Span& span(uint32_t i) { return spans_[(head_ + i) % SPANS]; }
    const Span& span(uint32_t i) const { return spans_[(head_ + i) % SPANS]; }

    Span spans_[SPANS] = {};
    uint32_t head_ = 0;
    uint32_t count_ = 0;
    int32_t base_ = 0; // the position after the last span
    float frac_ = 0.0F;
};

} // namespace vertex::motion
