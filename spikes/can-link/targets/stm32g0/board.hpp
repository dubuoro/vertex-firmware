// CAN link spike (issue #19), toolhead (EBB42 CAN v1.2, STM32G0B1CBT6): clocks, pins, timer.
// Throwaway. Pins: docs/architecture/hardware.md section 2; nothing else is configured.
#pragma once

#include <cstdint>

#include "stm32g0xx_hal.h"

namespace board {

// System clock: the 8 MHz crystal (HSE) through the PLL.
//   VCO = HSE / PLLM * PLLN = 8 MHz / 1 * 16 = 128 MHz (allowed range 64 to 344 MHz)
//   PLLR = VCO / 2 = 64 MHz = SYSCLK = HCLK = PCLK1 (all dividers 1), flash latency 2
//   PLLQ = VCO / 2 = 64 MHz (not used; set because the HAL wants a legal value)
inline constexpr uint32_t SYSCLK_HZ = 64'000'000;

// TIM2 is the free-running local clock: 32 bit, counting at 1 MHz (PSC = 63 on the 64 MHz
// timer clock, which equals PCLK1 because the APB1 prescaler is 1). 1 us per tick, wraps every
// 4295 s; all uses are wrap-safe.
inline constexpr uint32_t TIMER_TICK_HZ = 1'000'000;

// FDCAN2: PB0 RX, PB1 TX (hardware.md 2). Alternate function 3 on both: GPIO_AF3_FDCAN2 in
// stm32g0xx_hal_gpio_ex.h gives the function number; that it is the one routed to PB0/PB1 is
// from the datasheet's alternate-function table, which is not in the repository (bench assumption).
inline constexpr uint32_t CAN_PINS_PORT_B = GPIO_PIN_0 | GPIO_PIN_1;

// The marker output and status LED, PA13, shared with SWDIO (SWD is unavailable in this spike).
inline constexpr uint32_t MARKER_PIN_MASK = 1U << 13;

// The marker is mirrored on PB3 because PA13 is not reachable on any header of the toolhead (bench
// report). PB3 is not in hardware.md: it is checked on the schematic before it is driven. Two
// stores, so PB3 follows PA13 by a few CPU cycles, far below the microseconds being measured.
inline constexpr uint32_t MIRROR_PIN_MASK = 1U << 3;

inline void markerHigh()
{
    GPIOA->BSRR = MARKER_PIN_MASK;
    GPIOB->BSRR = MIRROR_PIN_MASK;
}

inline void markerLow()
{
    GPIOA->BSRR = MARKER_PIN_MASK << 16U;
    GPIOB->BSRR = MIRROR_PIN_MASK << 16U;
}

// Extruder driver: PD0 STEP, PD1 DIR, PD2 EN (ENN, active low: high disables the TMC2209).
inline constexpr uint32_t DRV_STEP_BIT = 0;
inline constexpr uint32_t DRV_DIR_BIT = 1;
inline constexpr uint32_t DRV_ENN_BIT = 2;

// First thing in main(), before any clock or HAL call: PD2 high (driver disabled), PD0 and PD1
// low, PA13 low (marker idle; the status LED is off). Register writes, no HAL.
void enterSafeState();

// HAL_Init, HSE + PLL to 64 MHz, FDCAN kernel clock = PCLK1. False if the crystal did not start.
bool initClocks();

// TIM2 free-running at 1 MHz, interrupts off, NVIC priority 0.
void initTimer();

// Independent watchdog, about 1 s on the LSI (LSI is nominally 32 kHz, tolerance wide: the
// timeout is "about a second", not a measurement). Started after the clocks are up and kicked
// from the main loop. Never behind a flag (CLAUDE.md non-negotiable 1).
void initWatchdog();
inline void kickWatchdog() { IWDG->KR = 0xAAAAU; }

inline uint32_t nowUs() { return TIM2->CNT; }

// Seconds since boot, from the HAL tick (1 ms SysTick).
inline uint32_t uptimeS() { return HAL_GetTick() / 1000U; }

// Blink PA13 forever: the crystal or the CAN controller did not start. The watchdog may already
// be running (the tools start it before the CAN init), so the loop kicks it: a halt with a
// visible symptom, not a reboot loop (#49). The half period must stay well under the watchdog's
// about 1 s.
[[noreturn]] void fatalBlink(uint32_t half_period_ms);

}  // namespace board
