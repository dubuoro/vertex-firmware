#pragma once

#include <cstdint>

namespace vertex::hal
{

// A step to be made at `tick` of the tick source, its low 32 bits.
struct StepAt
{
    uint32_t tick = 0;
    bool reverse = false;
};

// What the timer's interrupt calls.
class IStepClient
{
  public:
    // Asked before the pulse of the armed step: false when a stop came after it was armed.
    virtual bool mayStep() const = 0;
    // The armed step was just made. False: no step is armed.
    virtual bool nextStep(uint32_t now, StepAt& out) = 0;
    virtual void deadline() = 0;

  protected:
    ~IStepClient() = default;
};

// The step pulse of the extruder and the deadline of its stream. Contract: one step and one
// deadline are armed at most; a tick not ahead of the counter fires at once; step() sets DIR
// before the pulse; nothing here blocks, and all of it is callable from the interrupt.
class IStepTimer
{
  public:
    virtual void attach(IStepClient& client) = 0;
    virtual void step(const StepAt& at) = 0;
    virtual void stopSteps() = 0;
    virtual void setDeadline(uint32_t tick) = 0;
    virtual void clearDeadline() = 0;

  protected:
    ~IStepTimer() = default;
};

} // namespace vertex::hal
