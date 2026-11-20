// L3 step 2, toolhead (issue #19, question 3, option A). Throwaway.
//
// Plays timestamped step segments, the tables the host model produced (sim/l3_sim.cpp --emit), at
// 13,000 steps/s, to find out what the step interrupt costs on the Cortex-M0+. No CAN: the main
// board is not needed. The queue in RAM is filled from the flash tables by the main loop, the way
// the CAN receive path would fill it.
//
// What is measured, on the analyser:
//   D0  PB4  STEP, a mirror of what PD0 would carry. PD0 itself is not touched; the driver stays
//            disabled (PD2 high from enterSafeState) and no motor is needed.
//   D1  PB3  high from the first to the last instruction of the interrupt: its duty is the CPU
//            load of the step path, its widths the cost of one step. Two stores per entry are
//            part of what is measured.
//
// The pulse is made by two compare events of TIM2 (rise and fall, 2 us apart), so there are two
// interrupts per step; a timer that makes the pulse in hardware would halve the entries. TIM2
// counts at 2 MHz here (the tick of time.md section 1), not at the 1 MHz of the other modes.
//
// Runs forever: constant rate, pressure advance, ripple, each followed by a pause of 1 s, and a
// pause of 2 s before the sequence starts again.

#include "board.hpp"
#include "can_link_config.hpp"
#include "modes.hpp"

#if CAN_LINK_MODE == 5

#include "l3_tables.hpp"

namespace {

constexpr uint32_t TICK_HZ = 2'000'000U;
constexpr uint32_t PULSE_TICKS = 4U;  // 2 us
constexpr uint32_t RING = 32U;
constexpr uint32_t STEP_SHIFT = 4U;  // PB4
constexpr uint32_t BUSY_MASK = 1U << 3;  // PB3
constexpr int64_t HALF = int64_t{1} << (l3::PHASE_FRACTION_BITS - 1);

l3::Seg g_ring[RING];
volatile uint32_t g_head = 0;  // written by the main loop
volatile uint32_t g_tail = 0;  // written by the interrupt
volatile bool g_feed_done = false;
volatile bool g_done = false;
volatile bool g_underrun = false;
volatile uint32_t g_steps = 0;
volatile uint32_t g_late = 0;

// Playback state, touched by the interrupt only once the run has started.
uint32_t g_base = 0;
int64_t g_phase = 0;
int64_t g_interval = 0;  // 2^-16 tick
int32_t g_add = 0;
uint32_t g_remaining = 0;

// The tick of the next step, or false when the queue is empty.
inline bool advance(uint32_t& tick)
{
    while (g_remaining == 0U) {
        if (g_tail == g_head) {
            return false;
        }
        const l3::Seg s = g_ring[g_tail % RING];
        g_tail = g_tail + 1U;
        if (s.count == 0U) {
            g_phase = s.p;
        } else {
            g_interval = static_cast<int64_t>(s.interval) << (l3::PHASE_FRACTION_BITS - l3::INTERVAL_FRACTION_BITS);
            g_add = s.add;
            g_remaining = s.count;
        }
    }
    g_phase += g_interval;
    g_interval += g_add;
    --g_remaining;
    tick = g_base + static_cast<uint32_t>((g_phase + HALF) >> l3::PHASE_FRACTION_BITS);
    return true;
}

struct Table {
    const l3::Seg* seg;
    uint32_t n;
};

const Table TABLES[] = {
    {l3::CONSTANT, sizeof(l3::CONSTANT) / sizeof(l3::Seg)},
    {l3::PRESSURE_ADVANCE, sizeof(l3::PRESSURE_ADVANCE) / sizeof(l3::Seg)},
    {l3::RIPPLE, sizeof(l3::RIPPLE) / sizeof(l3::Seg)},
};

uint32_t g_feed_index = 0;

void refill(const Table& t)
{
    while (g_feed_index < t.n && (g_head - g_tail) < RING) {
        g_ring[g_head % RING] = t.seg[g_feed_index];
        ++g_feed_index;
        g_head = g_head + 1U;
    }
    if (g_feed_index == t.n) {
        g_feed_done = true;
    }
}

void startRun(const Table& t)
{
    TIM2->DIER = 0;
    TIM2->SR = 0;
    g_head = 0;
    g_tail = 0;
    g_feed_index = 0;
    g_feed_done = false;
    g_done = false;
    g_underrun = false;
    g_remaining = 0;
    g_phase = 0;
    g_interval = 0;
    g_add = 0;
    g_steps = 0;
    g_late = 0;
    refill(t);
    g_base = TIM2->CNT + 4000U;  // 2 ms ahead
    uint32_t first = 0;
    if (advance(first)) {
        TIM2->CCR1 = first;
        TIM2->DIER = TIM_DIER_CC1IE;
    } else {
        g_done = true;
    }
}

void pause(uint32_t ms)
{
    for (uint32_t i = 0; i < ms / 10U; ++i) {
        HAL_Delay(10);
        board::kickWatchdog();
    }
}

}  // namespace

// ISR-SAFE: the rise of a step on compare 1 (which also computes the next one) and its fall on
// compare 2. No allocation, no blocking. A compare behind the counter would not fire for 35
// minutes, so a target already past is moved to just ahead of the counter and counted in g_late.
extern "C" void TIM2_IRQHandler(void)
{
    GPIOB->BSRR = BUSY_MASK;
    const uint32_t sr = TIM2->SR;
    if ((sr & TIM_SR_CC1IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC1IF;
        GPIOB->BSRR = 1U << STEP_SHIFT;
        uint32_t fall = TIM2->CCR1 + PULSE_TICKS;
        const uint32_t cnt = TIM2->CNT;
        if (static_cast<int32_t>(fall - cnt) < 2) {
            fall = cnt + 2U;
        }
        TIM2->CCR2 = fall;
        TIM2->SR = ~TIM_SR_CC2IF;
        TIM2->DIER |= TIM_DIER_CC2IE;
        g_steps = g_steps + 1U;
        uint32_t next = 0;
        if (advance(next)) {
            if (static_cast<int32_t>(next - TIM2->CNT) < 3) {
                next = TIM2->CNT + 3U;
                g_late = g_late + 1U;
            }
            TIM2->CCR1 = next;
        } else {
            TIM2->DIER &= ~TIM_DIER_CC1IE;
            g_underrun = !g_feed_done;
            g_done = true;
        }
    }
    if ((sr & TIM_SR_CC2IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC2IF;
        GPIOB->BSRR = 1U << (16U + STEP_SHIFT);
        TIM2->DIER &= ~TIM_DIER_CC2IE;
    }
    GPIOB->BSRR = BUSY_MASK << 16U;
}

namespace modes {

void runSteps()
{
    // PB4 as the STEP mirror, low, before anything can pulse it. PB4 is not in hardware.md: it
    // is reported free on the bench and is checked before it is wired.
    GPIOB->BSRR = 1U << (16U + STEP_SHIFT);
    GPIOB->OSPEEDR |= 3U << (2U * STEP_SHIFT);
    GPIOB->PUPDR &= ~(3U << (2U * STEP_SHIFT));
    GPIOB->MODER = (GPIOB->MODER & ~(3U << (2U * STEP_SHIFT))) | (1U << (2U * STEP_SHIFT));

    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->PSC = (board::SYSCLK_HZ / TICK_HZ) - 1U;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->CR1 |= TIM_CR1_CEN;
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    pause(2000);
    for (;;) {
        for (const Table& t : TABLES) {
            startRun(t);
            while (!g_done) {
                refill(t);
                board::kickWatchdog();
            }
            pause(1000);
        }
        pause(1000);
    }
}

}  // namespace modes

#else

namespace modes {
void runSteps()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
