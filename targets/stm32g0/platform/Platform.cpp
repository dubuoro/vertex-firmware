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
constexpr uint32_t ENABLE_PIN = 2;     // PD2 (hardware §2)
constexpr uint32_t HEATER_PIN = 13;    // PB13
constexpr uint32_t THERMISTOR_PIN = 3; // PA3
#ifdef VERTEX_BENCH
constexpr uint32_t HEATER_MIRROR_PIN = 3; // PD3
#endif
constexpr uint32_t LED_PIN = 13; // PA13 (hardware §2)
#ifdef VERTEX_BENCH
// PA13 reaches no header, so the bench image repeats it on PB3 (I2C SCL) for the analyser.
constexpr uint32_t LED_MIRROR_PIN = 3;
#endif

constexpr uint32_t IWDG_START = 0xCCCC;
constexpr uint32_t IWDG_UNLOCK = 0x5555;
constexpr uint32_t IWDG_FEED = 0xAAAA;

constexpr uint32_t DRIVER_PIN = GPIO_PIN_15; // PA15 (hardware §2)
constexpr uint32_t DRIVER_BAUD = 115200;     // as on the main board
constexpr uint32_t DRIVER_TIMEOUT_MS = 5;    // a datagram and its reply take about 2 ms
UART_HandleTypeDef driver_uart{};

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

namespace
{
// The bench image copies the gate to PD3, on the RGB header: the heater terminal is at the supply
// voltage and not for an analyser.
void mirrorHeater([[maybe_unused]] bool on)
{
#ifdef VERTEX_BENCH
    GPIOD->BSRR = 1U << (on ? HEATER_MIRROR_PIN : 16U + HEATER_MIRROR_PIN);
#endif
}
} // namespace

void heaterOffNow()
{
    GPIOB->BSRR = 1U << (16U + HEATER_PIN);
    mirrorHeater(false);
}

core::Status Heater::init()
{
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
    (void)RCC->IOPENR;
    heaterOffNow(); // the level before the mode
    GPIOB->MODER = (GPIOB->MODER & ~(3U << (2U * HEATER_PIN))) | (1U << (2U * HEATER_PIN));
#ifdef VERTEX_BENCH
    RCC->IOPENR |= RCC_IOPENR_GPIODEN;
    (void)RCC->IOPENR;
    GPIOD->MODER =
        (GPIOD->MODER & ~(3U << (2U * HEATER_MIRROR_PIN))) | (1U << (2U * HEATER_MIRROR_PIN));
#endif
    return core::Status::Ok;
}

void Heater::set(bool on)
{
    if (on) {
        GPIOB->BSRR = 1U << HEATER_PIN;
        mirrorHeater(true);
        on_.store(true, std::memory_order_relaxed);
    } else {
        off();
    }
}

void Heater::off()
{
    heaterOffNow();
    on_.store(false, std::memory_order_relaxed);
}

namespace
{
// DS13560 table 13: AF5 is LPTIM1_OUT on PA0 and TIM15_CH1N on PA1.
constexpr uint32_t FAN_AF = 5;
// LPTIM1 counts PCLK / 128 = 500 kHz, TIM15 PCLK / 640 = 100 kHz: 100 Hz both.
constexpr uint32_t LPTIM_PERIOD = 5000;
constexpr uint32_t TIM15_PRESCALE = 640;
constexpr uint32_t TIM15_PERIOD = 1000;

// A steady level is a plain output, which leaves no edge case of a timer at 0 or at full.
void fanPinMode(uint32_t pin, bool timer)
{
    const uint32_t mode = timer ? 2U : 1U;
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (2U * pin))) | (mode << (2U * pin));
}
// Whether a write of ARR or CMP has reached the timer: a few of its clocks.
bool lptimTook(uint32_t flag)
{
    for (uint32_t n = 0; n < 10'000U; ++n) {
        if ((LPTIM1->ISR & flag) != 0U) {
            return true;
        }
    }
    return false;
}
} // namespace

core::Status Fan::init()
{
    const uint32_t pin = pin_ == Pin::Pa0 ? 0U : 1U;
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    (void)RCC->IOPENR;
    GPIOA->BSRR = 1U << (16U + pin); // the level before the mode
    fanPinMode(pin, false);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFU << (4U * pin))) | (FAN_AF << (4U * pin));
    if (pin_ == Pin::Pa0) {
        RCC->APBENR1 |= RCC_APBENR1_LPTIM1EN;
        (void)RCC->APBENR1;
        LPTIM1->CFGR = LPTIM_CFGR_PRESC | LPTIM_CFGR_PRELOAD; // /128, CMP taken at a period
        LPTIM1->CR = LPTIM_CR_ENABLE; // ARR and CMP are written with it enabled
        // RM0444: enabled two counter clocks after the bit is set, 4 us here.
        for (uint32_t n = 0; n < 512U; ++n) {
            __NOP();
        }
        LPTIM1->ICR = LPTIM_ICR_ARROKCF | LPTIM_ICR_CMPOKCF;
        LPTIM1->ARR = LPTIM_PERIOD - 1U;
        if (!lptimTook(LPTIM_ISR_ARROK)) {
            return core::Status::IoError;
        }
        LPTIM1->CMP = LPTIM_PERIOD / 2U;
        if (!lptimTook(LPTIM_ISR_CMPOK)) {
            return core::Status::IoError;
        }
        LPTIM1->CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;
    } else {
        RCC->APBENR2 |= RCC_APBENR2_TIM15EN;
        (void)RCC->APBENR2;
        TIM15->PSC = TIM15_PRESCALE - 1U;
        TIM15->ARR = TIM15_PERIOD - 1U;
        TIM15->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE; // PWM mode 1
        TIM15->CCER = TIM_CCER_CC1NE; // CH1N alone: high while the reference is, not inverted
        TIM15->BDTR = TIM_BDTR_MOE;
        TIM15->EGR = TIM_EGR_UG;
        TIM15->CR1 = TIM_CR1_CEN;
    }
    return core::Status::Ok;
}

void Fan::set(uint8_t duty)
{
    if (duty == duty_) {
        return;
    }
    duty_ = duty;
    const uint32_t pin = pin_ == Pin::Pa0 ? 0U : 1U;
    if (duty == 0U || duty == 255U) {
        GPIOA->BSRR = 1U << (duty == 0U ? 16U + pin : pin);
        fanPinMode(pin, false);
        return;
    }
    if (pin_ == Pin::Pa0) {
        // The output is high from the compare to the reload. A write of CMP is over before the
        // next call: a few of its clocks, and the duty changes once a pass at the most.
        const uint32_t high = duty * LPTIM_PERIOD / 255U;
        LPTIM1->ICR = LPTIM_ICR_CMPOKCF;
        LPTIM1->CMP = LPTIM_PERIOD - 1U - high;
        (void)lptimTook(LPTIM_ISR_CMPOK);
    } else {
        TIM15->CCR1 = duty * TIM15_PERIOD / 255U;
    }
    fanPinMode(pin, true);
}

namespace
{
ADC_HandleTypeDef adc;
constexpr uint32_t ADC_TIMEOUT_MS = 2; // a conversion takes about 11 us
} // namespace

core::Status HeaterSensor::init()
{
    __HAL_RCC_ADC_CLK_ENABLE();
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    (void)RCC->IOPENR;
    GPIOA->MODER |= 3U << (2U * THERMISTOR_PIN); // analog
    adc.Instance = ADC1;
    adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4; // 16 MHz
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_SEQ_FIXED;
    adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    adc.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5; // a 4.7 kOhm source
    adc.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_160CYCLES_5;
    adc.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
    if (HAL_ADC_Init(&adc) != HAL_OK || HAL_ADCEx_Calibration_Start(&adc) != HAL_OK) {
        return core::Status::IoError;
    }
    ADC_ChannelConfTypeDef channel{};
    channel.Channel = ADC_CHANNEL_3;
    channel.Rank = ADC_REGULAR_RANK_1;
    channel.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
    return HAL_ADC_ConfigChannel(&adc, &channel) == HAL_OK ? core::Status::Ok
                                                           : core::Status::IoError;
}

core::Status HeaterSensor::read(uint16_t& count)
{
    core::Status status = core::Status::IoError;
    if (HAL_ADC_Start(&adc) == HAL_OK) {
        if (HAL_ADC_PollForConversion(&adc, ADC_TIMEOUT_MS) == HAL_OK) {
            count = static_cast<uint16_t>(HAL_ADC_GetValue(&adc));
            status = core::Status::Ok;
        }
        (void)HAL_ADC_Stop(&adc);
    }
#ifdef VERTEX_BENCH
    // The limits of thermal::Limits: at or under the over-temperature, or an open sensor.
    if (status != core::Status::Ok) {
        last_bad_ = FAILED;
    } else if (count <= 255 || count >= 4076) {
        last_bad_ = count;
    }
#endif
    return status;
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

core::Status DriverBus::init()
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef pin{};
    pin.Pin = DRIVER_PIN;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_PULLUP; // the line idles high while neither end drives it
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Alternate = GPIO_AF1_USART2;
    HAL_GPIO_Init(GPIOA, &pin);

    driver_uart.Instance = USART2;
    driver_uart.Init.BaudRate = DRIVER_BAUD;
    driver_uart.Init.WordLength = UART_WORDLENGTH_8B;
    driver_uart.Init.StopBits = UART_STOPBITS_1;
    driver_uart.Init.Parity = UART_PARITY_NONE;
    driver_uart.Init.Mode = UART_MODE_TX_RX;
    driver_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    driver_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    driver_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
    driver_uart.AdvancedInit.Swap = UART_ADVFEATURE_SWAP_ENABLE;
    return HAL_HalfDuplex_Init(&driver_uart) == HAL_OK ? core::Status::Ok : core::Status::IoError;
}

core::Status DriverBus::transfer(const uint8_t* request, size_t request_length, uint8_t* reply,
                                 size_t reply_length)
{
    if (HAL_HalfDuplex_EnableTransmitter(&driver_uart) != HAL_OK ||
        HAL_UART_Transmit(&driver_uart, request, static_cast<uint16_t>(request_length),
                          DRIVER_TIMEOUT_MS) != HAL_OK) {
        return core::Status::IoError;
    }
    if (reply_length == 0) {
        return core::Status::Ok;
    }
    // The receiver was off while this end talked. What a failed transfer left behind goes.
    __HAL_UART_CLEAR_FLAG(&driver_uart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    __HAL_UART_SEND_REQ(&driver_uart, UART_RXDATA_FLUSH_REQUEST);
    if (HAL_HalfDuplex_EnableReceiver(&driver_uart) != HAL_OK ||
        HAL_UART_Receive(&driver_uart, reply, static_cast<uint16_t>(reply_length),
                         DRIVER_TIMEOUT_MS) != HAL_OK) {
        return core::Status::IoError;
    }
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
