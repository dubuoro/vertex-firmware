#include "StepTimer.hpp"

// The vendor headers trip the conversion warnings; off for them only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include "stm32g0xx_hal.h"
#pragma GCC diagnostic pop

namespace vertex::platform
{

namespace
{

constexpr uint32_t STEP_PIN = 0; // PD0
constexpr uint32_t DIR_PIN = 1;  // PD1
#ifdef VERTEX_BENCH
// PD0 reaches no header, so the bench image repeats it on PB4 (I2C SDA) for the analyser.
constexpr uint32_t STEP_MIRROR_PIN = 4;
#endif

// The registers of TIM2 are changed by the state task and by the interrupt: the task masks it.
class Masked
{
  public:
    Masked() : primask_(__get_PRIMASK()) { __disable_irq(); }
    ~Masked() { __set_PRIMASK(primask_); }
    Masked(const Masked&) = delete;
    Masked& operator=(const Masked&) = delete;

  private:
    uint32_t primask_;
};

void output(GPIO_TypeDef* port, uint32_t pin)
{
    port->BSRR = 1U << (16U + pin);
    port->MODER = (port->MODER & ~(3U << (2U * pin))) | (1U << (2U * pin));
}

void setStep(bool high)
{
    GPIOD->BSRR = high ? 1U << STEP_PIN : 1U << (16U + STEP_PIN);
#ifdef VERTEX_BENCH
    GPIOB->BSRR = high ? 1U << STEP_MIRROR_PIN : 1U << (16U + STEP_MIRROR_PIN);
#endif
}

// A compare behind the counter would not match for 35 minutes: its event is made by hand. The
// flag is one bit, so a match that came by itself in between is not counted twice.
void arm(volatile uint32_t& compare, uint32_t tick, uint32_t flag, uint32_t event)
{
    compare = tick;
    TIM2->SR = ~flag;
    TIM2->DIER |= flag; // the enable bits are where the flags are
    if (static_cast<int32_t>(tick - TIM2->CNT) <= 0) {
        TIM2->EGR = event;
    }
}

} // namespace

StepTimer* StepTimer::instance_ = nullptr;

core::Status StepTimer::init()
{
    static_assert(TIM_DIER_CC1IE == TIM_SR_CC1IF && TIM_DIER_CC3IE == TIM_SR_CC3IF,
                  "arm() enables with the flag");
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIODEN;
    (void)RCC->IOPENR;
    output(GPIOD, STEP_PIN);
    output(GPIOD, DIR_PIN);
#ifdef VERTEX_BENCH
    output(GPIOB, STEP_MIRROR_PIN);
#endif
    instance_ = this;
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    return core::Status::Ok;
}

void StepTimer::attach(hal::IStepClient& client)
{
    client_ = &client;
    HAL_NVIC_EnableIRQ(TIM2_IRQn); // no compare is enabled yet
}

void StepTimer::step(const hal::StepAt& at)
{
    const Masked masked;
    GPIOD->BSRR = at.reverse ? 1U << DIR_PIN : 1U << (16U + DIR_PIN);
    arm(TIM2->CCR1, at.tick, TIM_SR_CC1IF, TIM_EGR_CC1G);
}

void StepTimer::stopSteps()
{
    const Masked masked;
    TIM2->DIER &= ~TIM_DIER_CC1IE;
}

void StepTimer::setDeadline(uint32_t tick)
{
    const Masked masked;
    arm(TIM2->CCR3, tick, TIM_SR_CC3IF, TIM_EGR_CC3G);
}

void StepTimer::clearDeadline()
{
    const Masked masked;
    TIM2->DIER &= ~TIM_DIER_CC3IE;
}

// The deadline first: past it no step is made. The pulse is as long as the next step takes to
// compute, far over the 100 ns of the driver (hardware §3).
void StepTimer::onInterrupt()
{
    StepTimer& timer = *instance_;
    if ((TIM2->SR & TIM2->DIER & TIM_SR_CC3IF) != 0U) {
        TIM2->DIER &= ~TIM_DIER_CC3IE;
        TIM2->SR = ~TIM_SR_CC3IF;
        timer.client_->deadline();
    }
    if ((TIM2->SR & TIM2->DIER & TIM_SR_CC1IF) != 0U) {
        TIM2->DIER &= ~TIM_DIER_CC1IE; // one step is armed at most
        TIM2->SR = ~TIM_SR_CC1IF;
        if (!timer.client_->mayStep()) {
            return; // the deadline came while this step was being armed
        }
        setStep(true);
        hal::StepAt next;
        if (timer.client_->nextStep(TIM2->CNT, next)) {
            timer.step(next);
        }
        setStep(false);
    }
}

} // namespace vertex::platform

// TIM2 has its vector to itself.
extern "C" void TIM2_IRQHandler()
{
    vertex::platform::StepTimer::onInterrupt();
}
