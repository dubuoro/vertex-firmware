#include "Platform.hpp"

// The vendor headers trip the conversion warnings; off for them only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include "stm32g0xx_hal.h"
#pragma GCC diagnostic pop

#include "IwdgSetting.hpp"
#include "vertex/core/assertion.hpp"

extern "C" const uint32_t g_pfnVectors[]; // the vector table of the startup code

namespace vertex::platform
{

namespace
{

constexpr uint32_t TICK_HZ = 2000000; // time §1
constexpr uint32_t TICKS_PER_MS = TICK_HZ / 1000;
constexpr uint32_t ENABLE_PIN = 2; // PD2 (hardware §2)
constexpr uint32_t LED_PIN = 13;   // PA13 (hardware §2)
#ifdef VERTEX_BENCH
// PA13 reaches no header, so the bench image repeats it on PB3 (I2C SCL) for the analyser.
constexpr uint32_t LED_MIRROR_PIN = 3;
#endif

constexpr uint32_t IWDG_START = 0xCCCC;
constexpr uint32_t IWDG_UNLOCK = 0x5555;
constexpr uint32_t IWDG_FEED = 0xAAAA;

} // namespace

void takeVectorTable()
{
    SCB->VTOR = reinterpret_cast<uint32_t>(g_pfnVectors);
    __DSB();
}

core::Status initClocks()
{
    if (HAL_Init() != HAL_OK) {
        return core::Status::IoError;
    }
    // VCO = 8 MHz * 16 = 128 MHz, and the system clock half of it, as in the phase 0 spikes.
    RCC_OscInitTypeDef osc{};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = RCC_PLLM_DIV1;
    osc.PLL.PLLN = 16;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        return core::Status::IoError;
    }
    RCC_ClkInitTypeDef clock{};
    clock.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_2) != HAL_OK) {
        return core::Status::IoError;
    }
    // The bit timing of CanBus rests on this clock, so it is stated and not left to the default.
    RCC_PeriphCLKInitTypeDef peripheral{};
    peripheral.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    peripheral.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    return HAL_RCCEx_PeriphCLKConfig(&peripheral) == HAL_OK ? core::Status::Ok
                                                            : core::Status::IoError;
}

void feedWatchdogNow()
{
    IWDG->KR = IWDG_FEED;
}

void disableExtruderNow()
{
    GPIOD->BSRR = 1U << ENABLE_PIN; // high is disabled
}

core::Status ExtruderEnable::init()
{
    RCC->IOPENR |= RCC_IOPENR_GPIODEN;
    (void)RCC->IOPENR; // the clock takes a cycle before the port can be written
    // The level before the mode, so the pin is never driven to the enabled level.
    disableExtruderNow();
    GPIOD->MODER = (GPIOD->MODER & ~(3U << (2U * ENABLE_PIN))) | (1U << (2U * ENABLE_PIN));
    return core::Status::Ok;
}

void ExtruderEnable::enable()
{
    GPIOD->BSRR = 1U << (16U + ENABLE_PIN);
    enabled_.store(true, std::memory_order_relaxed);
}

void ExtruderEnable::disable()
{
    disableExtruderNow();
    enabled_.store(false, std::memory_order_relaxed);
}

core::Status StatusLed::init()
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    (void)RCC->IOPENR;
    set(false);
    // The reset leaves the pin on SWDIO with its pull-up.
    GPIOA->PUPDR &= ~(3U << (2U * LED_PIN));
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (2U * LED_PIN))) | (1U << (2U * LED_PIN));
#ifdef VERTEX_BENCH
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
    (void)RCC->IOPENR;
    GPIOB->MODER = (GPIOB->MODER & ~(3U << (2U * LED_MIRROR_PIN))) | (1U << (2U * LED_MIRROR_PIN));
#endif
    return core::Status::Ok;
}

void StatusLed::set(bool lit)
{
    setStatusLedNow(lit);
}

void setStatusLedNow(bool lit)
{
    GPIOA->BSRR = lit ? 1U << LED_PIN : 1U << (16U + LED_PIN);
#ifdef VERTEX_BENCH
    GPIOB->BSRR = lit ? 1U << LED_MIRROR_PIN : 1U << (16U + LED_MIRROR_PIN);
#endif
}

core::Status TickSource::init()
{
    static_assert(SYSTEM_CLOCK_HZ % TICK_HZ == 0, "the tick divides the timer clock");
    RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
    (void)RCC->APBENR1;
    TIM2->CR1 = 0;
    TIM2->PSC = SYSTEM_CLOCK_HZ / TICK_HZ - 1U;
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->DIER = 0;
    TIM2->EGR = TIM_EGR_UG; // load the prescaler now
    TIM2->CR1 = TIM_CR1_CEN;
    return core::Status::Ok;
}

core::Tick TickSource::now() const
{
    // The counter and its extension are read together, also from an interrupt.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const core::Tick tick = extender_.extend(TIM2->CNT);
    __set_PRIMASK(primask);
    return tick;
}

core::Status Watchdog::start(core::Ticks timeout)
{
    VERTEX_ALWAYS_ASSERT(timeout.count() > 0);
    if (started_) {
        return core::Status::AlreadyStarted;
    }
    const uint32_t ms =
        timeout.count() / TICKS_PER_MS + (timeout.count() % TICKS_PER_MS != 0 ? 1U : 0U);
    IwdgSetting setting{};
    if (!iwdgSetting(ms, setting)) {
        return core::Status::Rejected;
    }
    IWDG->KR = IWDG_START;
    IWDG->KR = IWDG_UNLOCK;
    IWDG->PR = setting.prescaler;
    IWDG->RLR = setting.reload;
    // The watchdog is already running here: should the update never end, it resets the board.
    while (IWDG->SR != 0) {
    }
    IWDG->KR = IWDG_FEED;
    started_ = true;
    return core::Status::Ok;
}

void Watchdog::feed()
{
    IWDG->KR = IWDG_FEED;
}

void BoardReset::reset()
{
    NVIC_SystemReset();
}

// Katapult's own contract (its bootentry.c): the first word of its vector table, at the start of
// the flash, is the address of an 8-byte slot above this image's stack (app.ld); this code there
// keeps it in the bootloader after the reset. Run on the board by the phase 0 spike.
void Bootloader::enter()
{
    constexpr uint64_t REQUEST_CANBOOT = 0x5984E3FA6CA1589BULL;
    __disable_irq();
    const uint32_t* vectors = reinterpret_cast<const uint32_t*>(FLASH_BASE);
    *reinterpret_cast<volatile uint64_t*>(vectors[0]) = REQUEST_CANBOOT;
    NVIC_SystemReset();
}

} // namespace vertex::platform

// The timeouts of the HAL need its 1 ms tick.
extern "C" void SysTick_Handler()
{
    HAL_IncTick();
}
