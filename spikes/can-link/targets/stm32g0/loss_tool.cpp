// L4 loss, toolhead (issue #19, question 4, criterion 4). Throwaway.
//
// The toolhead acts alone (CLAUDE.md rule 3): nothing here asks the main board anything.
//
// A steady pulse train on PA13 stands in for extruder activity (the real STEP pin, PD0, is not
// touched). RUN frames command pulses; a pulse is played only while a command for it is pending
// and the link is not latched. The latch is made by a hardware timer deadline, not by polling:
//   - every valid frame from the main board moves TIM2 compare 2 to "now + L4_TIMEOUT_MS";
//   - when it expires with nothing received, the compare interrupt (priority 0) latches the stop,
//     counts it, and throws the pending pulses away;
//   - the latch is cleared only by a RESUME frame, never by traffic coming back; RUN frames that
//     arrive while latched are counted and ignored;
//   - RESUME also throws away whatever was still pending, so nothing commanded before the loss
//     is ever played afterwards.
// The pulse grid (compare 1) runs from boot at L4_PULSE_PERIOD_US; a slot with nothing pending is
// simply skipped, so a pulse is always on the grid.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 4

#include "board.hpp"
#include "can_driver.hpp"
#include "can_link_wire.hpp"
#include "link_stats.hpp"

namespace {

namespace wire = can_link::wire;

constexpr uint32_t TIMEOUT_US = can_link::L4_TIMEOUT_MS * 1000U;

// Shared between the FDCAN interrupt (priority 1) and the TIM2 interrupt (priority 0). Which
// side writes what is the whole concurrency argument:
//   FDCAN interrupt: added_, runs, resumes, ignored, last_rx; latched only on RESUME
//   TIM2 interrupt:  played, emitted, stop_count, last_gap, latched only on timeout
// `added - played` is the pending count. A timeout that preempts the FDCAN interrupt between its
// check of `latched` and its update of `added` can leave pending > 0 while latched: those
// pulses are never played (the pulse slot checks `latched`) and RESUME discards them.
volatile bool g_latched = true;  // power-up: stopped until the first RESUME
volatile uint32_t g_added = 0;
volatile uint32_t g_played = 0;
volatile uint32_t g_discarded = 0;
volatile uint32_t g_emitted = 0;
volatile uint32_t g_stop_count = 0;
volatile uint32_t g_resume_count = 0;
volatile uint32_t g_ignored_runs = 0;
volatile uint32_t g_runs_rx = 0;
volatile uint32_t g_last_rx_us = 0;
volatile uint32_t g_last_stop_gap_us = 0;
volatile bool g_pin_high = false;
uint32_t g_grid_next_us = 0;

// FDCAN interrupt context.
void armDeadline(uint32_t rx_us)
{
    TIM2->DIER &= ~TIM_DIER_CC2IE;
    TIM2->CCR2 = rx_us + TIMEOUT_US;
    TIM2->SR = ~TIM_SR_CC2IF;
    TIM2->DIER |= TIM_DIER_CC2IE;
}

void onRx(const can_driver::RxMsg& m, uint32_t entry_us, uint32_t)
{
    const uint32_t rx_us = entry_us;
    if (m.id == wire::raw(wire::Id::Run) && m.dlc == sizeof(wire::RunPayload)) {
        g_last_rx_us = rx_us;
        g_runs_rx = g_runs_rx + 1U;
        if (g_latched) {
            g_ignored_runs = g_ignored_runs + 1U;  // a valid frame, but a latched stop only a RESUME clears
            return;
        }
        armDeadline(rx_us);
        const auto p = wire::unpack<wire::RunPayload>(m.data);
        const uint32_t pending = g_added - g_played;
        const uint32_t room = pending >= can_link::L4_MAX_PENDING ? 0U : can_link::L4_MAX_PENDING - pending;
        const uint32_t take = p.pulses < room ? p.pulses : room;
        g_added = g_added + take;
    } else if (m.id == wire::raw(wire::Id::Resume) && m.dlc == sizeof(wire::ResumePayload)) {
        g_last_rx_us = rx_us;
        if (g_latched) {
            g_discarded = g_discarded + (g_added - g_played);
            g_played = g_added;  // nothing commanded before the loss survives it
            g_resume_count = g_resume_count + 1U;
            armDeadline(rx_us);
            g_latched = false;
        }
    }
}

bool sendStatus(uint32_t stage)
{
    uint8_t buf[wire::MAX_PAYLOAD];
    if (stage == 0) {
        wire::StatusLoss1 p{};
        p.stop_count = can_link::saturate16(g_stop_count);
        p.resume_count = can_link::saturate16(g_resume_count);
        p.ignored_runs = can_link::saturate16(g_ignored_runs);
        const bool latched = g_latched;
        p.flags = static_cast<uint8_t>((latched ? wire::LOSS_FLAG_LATCHED : 0U) |
                                       ((!latched && (g_added - g_played) > 0U) ? wire::LOSS_FLAG_PULSING : 0U));
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusLoss1), buf, sizeof(p));
    }
    if (stage == 1) {
        wire::StatusLoss2 p{g_emitted, g_runs_rx};
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusLoss2), buf, sizeof(p));
    }
    wire::StatusLoss3 p{g_last_stop_gap_us, g_discarded};
    wire::pack(p, buf);
    return can_driver::send(wire::raw(wire::Id::StatusLoss3), buf, sizeof(p));
}

}  // namespace

// ISR-SAFE: the pulse grid on compare 1 and the loss deadline on compare 2. No allocation, no
// blocking. The pin is written with BSRR, one store.
extern "C" void TIM2_IRQHandler(void)
{
    const uint32_t sr = TIM2->SR;
    if ((sr & TIM_SR_CC1IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC1IF;
        if (g_pin_high) {
            GPIOA->BSRR = board::MARKER_PIN_MASK << 16U;
            g_pin_high = false;
            TIM2->CCR1 = g_grid_next_us;
        } else {
            const uint32_t slot = TIM2->CCR1;
            g_grid_next_us = slot + can_link::L4_PULSE_PERIOD_US;
            if (!g_latched && (g_added - g_played) > 0U) {
                g_played = g_played + 1U;
                g_emitted = g_emitted + 1U;
                GPIOA->BSRR = board::MARKER_PIN_MASK;
                g_pin_high = true;
                TIM2->CCR1 = slot + can_link::L4_PULSE_WIDTH_US;
            } else {
                TIM2->CCR1 = g_grid_next_us;
            }
        }
    }
    if ((sr & TIM_SR_CC2IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC2IF;
        TIM2->DIER &= ~TIM_DIER_CC2IE;
        if (!g_latched) {
            g_latched = true;
            g_stop_count = g_stop_count + 1U;
            g_last_stop_gap_us = TIM2->CNT - g_last_rx_us;
            g_discarded = g_discarded + (g_added - g_played);
            g_played = g_added;
        }
    }
}

namespace modes {

void runLoss()
{
    if (!can_driver::init(onRx)) {
        board::fatalBlink(250);
    }
    // Start the pulse grid; the first slot is 1 ms away, with nothing pending until a RESUME.
    g_grid_next_us = board::nowUs() + 1000U;
    TIM2->CCR1 = g_grid_next_us;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_CC1IE;
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    uint32_t next_status_us = board::nowUs() + 1'000'000U;
    uint32_t status_stage = 3;  // 3 = idle, 0..2 = frame to send next
    for (;;) {
        board::kickWatchdog();
        can_driver::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        const uint32_t now = board::nowUs();
        if (status_stage == 3 && static_cast<int32_t>(now - next_status_us) >= 0) {
            next_status_us += 1'000'000U;
            status_stage = 0;
        }
        if (status_stage < 3 && sendStatus(status_stage)) {
            ++status_stage;
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runLoss()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
