#include "board.hpp"

namespace board {

void enterSafeState()
{
    // Clocks for the two ports (reset clock is HSI16/4 here; nothing depends on the speed).
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIODEN;
    (void)RCC->IOPENR;  // read back: the enable takes a cycle before the port can be written

    // Output levels first, then the mode, so the pin never drives the wrong level.
    // PD2 = ENN of the TMC2209, active low: high disables the driver (assumption: the polarity
    // is the TMC2209's own pin convention, hardware.md 3; the board's net is named E0_ENN, but
    // its external pull direction was not checked and nothing is measured).
    GPIOD->BSRR = (1U << DRV_ENN_BIT) | (1U << (16U + DRV_STEP_BIT)) | (1U << (16U + DRV_DIR_BIT));
    const uint32_t d_mask = (3U << (2U * DRV_STEP_BIT)) | (3U << (2U * DRV_DIR_BIT)) | (3U << (2U * DRV_ENN_BIT));
    const uint32_t d_out = (1U << (2U * DRV_STEP_BIT)) | (1U << (2U * DRV_DIR_BIT)) | (1U << (2U * DRV_ENN_BIT));
    GPIOD->MODER = (GPIOD->MODER & ~d_mask) | d_out;

    // PA13 resets as SWDIO (alternate function 0 with a pull-up), so it reads high until this
    // line runs: the analyser sees PA13 high from reset until the firmware takes the pin.
    markerLow();
    GPIOA->OSPEEDR |= 3U << 26U;  // very high speed: crisp edges on the analyser
    GPIOA->PUPDR &= ~(3U << 26U);
    GPIOA->MODER = (GPIOA->MODER & ~(3U << 26U)) | (1U << 26U);

    // PB3 mirror: level low first, then output. PB0 and PB1 (CAN) are configured later by the HAL.
    GPIOB->BSRR = MIRROR_PIN_MASK << 16U;
    GPIOB->OSPEEDR |= 3U << 6U;
    GPIOB->PUPDR &= ~(3U << 6U);
    GPIOB->MODER = (GPIOB->MODER & ~(3U << 6U)) | (1U << 6U);
}

bool initClocks()
{
    HAL_Init();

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
        return false;
    }

    RCC_ClkInitTypeDef clk{};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        return false;
    }

    // FDCAN kernel clock = PCLK1 = 64 MHz. This is the reset default; stated so the bit timing
    // in can_driver.cpp does not rest on a default.
    RCC_PeriphCLKInitTypeDef periph{};
    periph.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    periph.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    return HAL_RCCEx_PeriphCLKConfig(&periph) == HAL_OK;
}

void initTimer()
{
    RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
    (void)RCC->APBENR1;
    TIM2->CR1 = 0;
    TIM2->PSC = (SYSCLK_HZ / TIMER_TICK_HZ) - 1U;
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->DIER = 0;
    TIM2->EGR = TIM_EGR_UG;  // load the prescaler now
    TIM2->SR = 0;
    TIM2->CR1 = TIM_CR1_CEN;
    // Highest priority of the four the Cortex-M0+ has: the marker and pulse edges are made in
    // this interrupt and nothing may delay them (the FDCAN interrupt is 1, the HAL tick 3).
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
}

void initWatchdog()
{
    IWDG_HandleTypeDef hiwdg{};
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_32;  // LSI / 32 = 1 kHz nominal
    hiwdg.Init.Reload = 1000;                  // about 1 s
    hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        fatalBlink(100);
    }
}

void fatalBlink(uint32_t half_period_ms)
{
    // Called after initWatchdog() by every tool when the CAN init fails, and never returns: without
    // the kick the IWDG resets the board within a second, and the slow blink the operator is told
    // to look for becomes a fast reboot loop that looks like a power fault (#49). Kicking here
    // keeps the halt visible; the watchdog is not weakened anywhere else.
    for (;;) {
        markerHigh();
        HAL_Delay(half_period_ms);
        kickWatchdog();
        markerLow();
        HAL_Delay(half_period_ms);
        kickWatchdog();
    }
}

}  // namespace board

// The HAL's timeouts and HAL_Delay need the 1 ms tick.
extern "C" void SysTick_Handler(void)
{
    HAL_IncTick();
}
