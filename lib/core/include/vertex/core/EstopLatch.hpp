#pragma once

#include <atomic>
#include <cstdint>

namespace vertex::core
{

enum class EstopReason : uint8_t {
    None = 0, // not tripped
    Console,  // the operator's M112
    Remote,   // the other board sent ESTOP
    Watchdog,
    LinkLost,
    StepStream,      // the step output stopped by itself: steps were lost
    Assert,          // a failed assertion
    ThermalSensor,   // the sensor of a heater is open, shorted or not read
    ThermalOverTemp, // a heater over its limit
    ThermalRunaway,  // a heater that does not warm or left its target
};

// The e-stop latch of a board (state §4): it goes from not tripped to tripped and never back; only
// a reset of the board clears it. The first reason is kept. Interrupt-reachable: the e-stop input,
// the watchdog and the receipt of an ESTOP frame set it without going through the state task.
// An instance is wired by reference by the composition root; place it in DRAM, never in .rodata.
class EstopLatch
{
  public:
    // A load and a store, not a compare-exchange: the Cortex-M0+ of the toolhead has no exclusive
    // access, so a compare-exchange would call into libatomic. Two trips that race may leave either
    // reason; both mean tripped, which is all the stop depends on.
    void trip(EstopReason reason)
    {
        if (reason_.load(std::memory_order_acquire) == 0) {
            reason_.store(static_cast<uint8_t>(reason), std::memory_order_release);
        }
    }
    bool tripped() const { return reason_.load(std::memory_order_acquire) != 0; }
    EstopReason reason() const
    {
        return static_cast<EstopReason>(reason_.load(std::memory_order_acquire));
    }

  private:
    std::atomic<uint8_t> reason_{0};
};

} // namespace vertex::core
