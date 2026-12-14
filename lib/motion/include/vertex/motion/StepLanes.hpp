#pragma once

#include <cstdint>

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

constexpr uint32_t TICK_HZ = 2'000'000; // time §1
constexpr uint32_t PULSE_TICKS = 4;     // 2 us (hardware §3, ADR 0002)
constexpr uint32_t DIR_SETUP_TICKS = 4; // hardware §3
constexpr uint32_t DIR_HOLD_TICKS = 4;
constexpr uint32_t LEAD_TICKS = DIR_SETUP_TICKS + 4;
constexpr uint32_t RING_TICKS =
    static_cast<uint32_t>(hal::STEP_BUFFER_BYTES * hal::STEP_BUFFER_COUNT);
constexpr float MAX_STEP_RATE = 40'000.0F; // R, ADR 0002

} // namespace vertex::motion
