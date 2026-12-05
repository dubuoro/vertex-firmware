#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/RamCode.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/hal/IStepOutput.hpp"

namespace vertex::motion
{

// The step bytes of the ring: one byte per 0.5 us tick, a STEP lane and a DIR lane per axis. STEP
// of X, Y, Z is bits 0 to 2 and DIR of X, Y, Z bits 3 to 5, the routing of the LCD_CAM data lines
// that the step spike measured on the board (hardware §1.1, phase 0 report).
constexpr uint8_t stepLane(uint8_t axis)
{
    return static_cast<uint8_t>(1U << axis);
}
constexpr uint8_t dirLane(uint8_t axis)
{
    return static_cast<uint8_t>(8U << axis);
}

constexpr uint32_t STEP_PULSE_TICKS = 4;         // 2 us (hardware §3, ADR 0002)
constexpr float TICKS_PER_SECOND = 2'000'000.0F; // time §1
constexpr float MAX_STEP_RATE = 40'000.0F;       // R, ADR 0002
constexpr float MAX_MOVE_SECONDS = 2'000.0F;     // the ticks of a move are counted in 32 bits

// One straight move of one axis with a constant-acceleration trapezoid, as the step bytes of a
// ring. The time of each step is a closed form of its index (ADR 0007 measured this form exact), so
// there is no per-step state beyond the index. plan() works in float and leaves integer constants,
// and fill() uses those alone: it runs in an interrupt, where the FPU cannot be used (ADR 0002).
// This is the skeleton's motion (#30): no queue, no junctions, no pause.
// TODO(#72): replace it with the planner and the generator of phase 2.
//
// shortcut: the constants come from floats, so the times of a move are right to about 1 part in
// 10^7 of its length; phase 2 caps the length of a block (ADR 0007).
class AxisMove final
{
  public:
    // Plans `distance_mm` (the magnitude) on `axis`. Call it while the output is stopped: fill()
    // runs in an interrupt and a plan changes what it reads. A move of MAX_MOVE_SECONDS or more
    // is rejected.
    [[nodiscard]] core::Status plan(uint8_t axis, float distance_mm, bool dir_high,
                                    float steps_per_mm, float speed_mm_s, float accel_mm_s2);

    // Fills one buffer of STEP_BUFFER_BYTES. Interrupt context on hardware: integers only, no
    // allocation, no logging.
    // ISR-SAFE
    VERTEX_RAM_CODE void fill(uint8_t* buffer);

    // The filler the step output calls: no virtual table to read from flash (#91).
    hal::StepFiller filler() { return {&fillThunk, this}; }

    bool finished() const { return steps_emitted_ >= total_steps_; }
    uint32_t stepsEmitted() const { return steps_emitted_; }
    uint32_t totalSteps() const { return total_steps_; }
    // Buffers filled since the last pulse was written, counting its own: the move has left the
    // pins when this reaches hal::STEP_DRAIN_FILLS.
    uint32_t idleBuffers() const { return finished() ? idle_buffers_ : 0; }

  private:
    // ISR-SAFE
    VERTEX_RAM_CODE static void fillThunk(void* self, uint8_t* buffer);
    // ISR-SAFE
    VERTEX_RAM_CODE uint32_t stepTick(uint32_t index) const;

    uint8_t step_bit_ = 0;
    uint8_t dir_bits_ = 0;
    uint32_t total_steps_ = 0;
    uint32_t steps_emitted_ = 0;
    uint32_t idle_buffers_ = 0;
    uint32_t pulse_carry_ = 0;
    uint64_t base_ = 0;       // stream tick of the first byte of the next buffer
    uint64_t move_start_ = 0; // stream tick of the start of the move
    // The trapezoid in steps and in ticks from the start of the move; steps are numbered from 1.
    uint32_t accel_steps_ = 0;      // the last step of the acceleration
    uint32_t cruise_end_step_ = 0;  // the last step of the cruise
    uint32_t total_ticks_ = 0;      // the duration
    uint64_t ramp_ticks2_ = 0;      // on a ramp, (ticks from rest)^2 for each step from rest
    uint64_t cruise_start_q32_ = 0; // in the cruise, step n is at start + n * period, in 32.32
    uint64_t cruise_period_q32_ = 0;
};

} // namespace vertex::motion
