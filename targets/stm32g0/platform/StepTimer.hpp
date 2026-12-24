#pragma once

// The step pulse of the extruder on the STM32G0B1: compare channels of TIM2, the tick itself.
#include "vertex/core/Status.hpp"
#include "vertex/hal/IStepTimer.hpp"

namespace vertex::platform
{

// STEP on PD0, DIR on PD1 (hardware §2). Compare 1 is the step, compare 3 the deadline, at the
// highest priority. One instance.
class StepTimer final : public hal::IStepTimer
{
  public:
    // After TickSource::init(), which starts TIM2, and before attach().
    [[nodiscard]] core::Status init();
    void attach(hal::IStepClient& client) override;
    void step(const hal::StepAt& at) override;
    void stopSteps() override;
    void setDeadline(uint32_t tick) override;
    void clearDeadline() override;

    // Called by the TIM2 interrupt vector, and by nothing else.
    static void onInterrupt();

  private:
    static StepTimer* instance_;
    hal::IStepClient* client_ = nullptr;
};

} // namespace vertex::platform
