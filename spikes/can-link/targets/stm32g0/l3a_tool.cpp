// L3a, toolhead (issue #19, question 3, option A over CAN). Throwaway.
//
// The main board sends the step segments of the host model (anchors and segments, one frame
// each) ahead of time and the toolhead plays them against its own clock, placed by the same
// estimate of the main board's time as in L2: an anchor carries the main time of a virtual
// previous step, the main loop turns it into a phase on the local clock with the current
// estimate, and the step interrupt of l3_tool.cpp plays from there. No other task shares the
// interrupt, so the criterion's skew includes the cost of the receive path.
//
// Two stages: the FDCAN interrupt (priority 1) only queues what arrives; the main loop updates
// the estimate, converts anchors and fills the step queue, so the estimator is never touched from
// two contexts. TIM2 counts at 1 MHz here (the estimate is in us), so a step is placed to the
// microsecond; l3_tool.cpp, with no CAN, runs at 2 MHz.
//
// Loss of the main board (CLAUDE.md rule 3: the toolhead acts alone): while a run is on, every frame
// of the step stream (anchor, segment, heartbeat) moves a deadline L4_TIMEOUT_MS ahead on compare 3
// of TIM2. If it expires, the toolhead stops pulsing, throws the queue away and ignores the
// stream until a RESUME, as in L4. The end-of-run anchor takes the deadline off. The deadline is
// moved by one store to CCR3 and never by a read-modify-write of DIER from the FDCAN interrupt,
// which a step interrupt in the middle of it could undo (the end of a pulse would be lost).
//
// Channels on the analyser: D1 PB4 STEP mirror, D2 PB3 high while the step interrupt runs, D3
// PB9 high while the FDCAN interrupt runs; D0 is the main board's reference marker. PD0 is not
// touched and the driver stays disabled.

#include "board.hpp"
#include "can_link_config.hpp"
#include "modes.hpp"

#if CAN_LINK_MODE == 6

#include "can_driver.hpp"
#include "can_link_wire.hpp"
#include "l3_segment.hpp"
#include "link_stats.hpp"
#include "sync_estimator.hpp"

#ifdef CAN_LINK_HOTEND
#include "hotend_loop.hpp"  // the hotend loop of #21 beside the step stream
#endif

namespace {

namespace wire = can_link::wire;

constexpr uint32_t PULSE_TICKS = 2U;  // 2 us at 1 MHz
constexpr uint32_t RING = 32U;
constexpr uint32_t RXQ = 64U;
constexpr uint32_t DEADLINE_TICKS = can_link::L4_TIMEOUT_MS * 1000U;
constexpr uint32_t STEP_SHIFT = 4U;      // PB4
#ifdef CAN_LINK_HOTEND
constexpr uint32_t BUSY_MASK = 1U << 8;  // PB8: PB3 is the heater mirror of the hotend loop
#else
constexpr uint32_t BUSY_MASK = 1U << 3;  // PB3
#endif
constexpr int64_t HALF = int64_t{1} << (l3::PHASE_FRACTION_BITS - 1);

// ---- estimate of the main board's time (as clock_tool.cpp) -------------------------------------

struct SyncStamp {
    uint32_t stamp_us;
    uint16_t seq;
    bool valid;
};
struct FollowUp {
    uint32_t time_us;
    uint16_t seq;
};
SyncStamp g_sync{};
FollowUp g_fu{};
volatile bool g_sync_pending = false;
volatile bool g_fu_pending = false;

can_link::SyncEstimator g_est({can_link::L2_ALPHA_DIV, can_link::L2_BETA_DIV, can_link::L2_LOCK_PAIRS, can_link::L2_LOCK_RESIDUAL_NS,
                               can_link::L2_OUTLIER_NS, can_link::L2_SYNC_BIAS_NS, can_link::L2_RELOCK_OUTLIERS});
uint32_t g_unpaired = 0;
int64_t g_last_shared_us = 0;
bool g_first_pair = true;

// ---- receive queue, filled by the FDCAN interrupt ---------------------------------------------

struct RxItem {
    uint8_t anchor;  // 1 anchor, 0 segment
    uint8_t data[8];
};
RxItem g_rxq[RXQ];
volatile uint32_t g_rx_head = 0;  // interrupt
volatile uint32_t g_rx_tail = 0;  // main loop
volatile uint32_t g_rx_dropped = 0;
uint32_t g_anchors = 0;
uint32_t g_segs = 0;
uint32_t g_anchors_dropped = 0;

// Stop by the deadline.
volatile bool g_deadline_on = false;
volatile bool g_latched = false;
volatile bool g_resume_req = false;
volatile uint32_t g_last_stream_us = 0;
volatile uint32_t g_stops = 0;
volatile uint32_t g_ignored = 0;
uint32_t g_resumes = 0;
uint32_t g_discarded = 0;
bool g_cleaned = false;

void onRx(const can_driver::RxMsg& m, uint32_t entry_us, uint32_t fifo_fill)
{
    if (m.id == wire::raw(wire::Id::Sync) && m.dlc == sizeof(wire::SyncPayload)) {
        g_sync.stamp_us = entry_us;
        g_sync.seq = wire::unpack<wire::SyncPayload>(m.data).seq;
        g_sync.valid = (fifo_fill == 1U);
        g_sync_pending = true;
    } else if (m.id == wire::raw(wire::Id::FollowUp) && m.dlc == sizeof(wire::FollowUpPayload)) {
        const auto p = wire::unpack<wire::FollowUpPayload>(m.data);
        g_fu.time_us = p.sync_time_us;
        g_fu.seq = p.seq;
        g_fu_pending = true;
    } else if (m.id == wire::raw(wire::Id::Resume) && m.dlc == sizeof(wire::ResumePayload)) {
        g_resume_req = true;
    } else if ((m.id == wire::raw(wire::Id::StepAnchor) || m.id == wire::raw(wire::Id::StepSeg) || m.id == wire::raw(wire::Id::StepBeat)) &&
               m.dlc == 8U) {
        if (g_latched) {
            g_ignored = g_ignored + 1U;  // stopped: only a RESUME clears it
            return;
        }
        const bool is_anchor = m.id == wire::raw(wire::Id::StepAnchor);
        const bool end = is_anchor && (wire::unpack<wire::StepAnchorPayload>(m.data).flags & wire::STEP_ANCHOR_END) != 0U;
        if (end) {
            g_deadline_on = false;  // the run is over on purpose
        } else {
            TIM2->CCR3 = entry_us + DEADLINE_TICKS;  // one store; see the header comment
            g_deadline_on = true;
        }
        g_last_stream_us = entry_us;
        if (m.id == wire::raw(wire::Id::StepBeat)) {
            return;
        }
        if (g_rx_head - g_rx_tail >= RXQ) {
            g_rx_dropped = g_rx_dropped + 1U;
            return;
        }
        RxItem& item = g_rxq[g_rx_head % RXQ];
        item.anchor = is_anchor ? 1U : 0U;
        for (uint32_t i = 0; i < 8U; ++i) {
            item.data[i] = m.data[i];
        }
        g_rx_head = g_rx_head + 1U;
    }
}

int64_t localNow64()
{
    static uint32_t last = 0;
    static uint32_t high = 0;
    const uint32_t now = board::nowUs();
    if (now < last) {
        ++high;
    }
    last = now;
    return (static_cast<int64_t>(high) << 32) | static_cast<int64_t>(now);
}

void consumePair()
{
    __disable_irq();
    const SyncStamp s = g_sync;
    const bool have_sync = g_sync_pending;
    const FollowUp f = g_fu;
    g_sync_pending = false;
    g_fu_pending = false;
    __enable_irq();
    if (!have_sync || s.seq != f.seq || !s.valid) {
        ++g_unpaired;
        return;
    }
    const int64_t t = can_link::extend32(s.stamp_us, localNow64());
    int64_t shared;
    if (g_first_pair) {
        shared = f.time_us;
        g_first_pair = false;
    } else {
        shared = can_link::extend32(f.time_us, g_last_shared_us);
    }
    g_last_shared_us = shared;
    (void)g_est.update(t, shared);
}

// ---- step queue and playback (as l3_tool.cpp) ---------------------------------------------------

l3::Seg g_ring[RING];
volatile uint32_t g_head = 0;  // main loop
volatile uint32_t g_tail = 0;  // step interrupt
volatile bool g_feed_done = false;
volatile bool g_done = false;
volatile bool g_underrun = false;
volatile uint32_t g_steps = 0;
volatile uint32_t g_late = 0;
uint32_t g_runs = 0;
uint32_t g_ring_max = 0;
bool g_running = false;

int64_t g_phase = 0;
int64_t g_interval = 0;
int32_t g_add = 0;
uint32_t g_remaining = 0;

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
    tick = static_cast<uint32_t>((g_phase + HALF) >> l3::PHASE_FRACTION_BITS);
    return true;
}

// Main loop: move what the FDCAN interrupt queued into the step queue, anchors placed on the
// local clock by the current estimate.
void pump()
{
    while (g_rx_tail != g_rx_head && (g_head - g_tail) < RING) {
        const RxItem item = g_rxq[g_rx_tail % RXQ];
        g_rx_tail = g_rx_tail + 1U;
        if (item.anchor != 0U) {
            const auto a = wire::unpack<wire::StepAnchorPayload>(item.data);
            ++g_anchors;
            if ((a.flags & wire::STEP_ANCHOR_END) != 0U) {
                g_feed_done = true;
                continue;
            }
            if (!g_est.valid()) {
                ++g_anchors_dropped;
                continue;
            }
            const int64_t ref = g_est.localToSharedUs(localNow64());
            const int64_t main_us = can_link::extend32(a.main_us, ref);
            const int64_t local_us = g_est.sharedToLocalUs(main_us);
            g_ring[g_head % RING] = {local_us << l3::PHASE_FRACTION_BITS, 0U, 0, 0U};
        } else {
            const auto p = wire::unpack<wire::StepSegPayload>(item.data);
            ++g_segs;
            g_ring[g_head % RING] = {0, p.interval, p.add, p.count};
        }
        g_head = g_head + 1U;
        const uint32_t fill = g_head - g_tail;
        if (fill > g_ring_max) {
            g_ring_max = fill;
        }
    }
}

// The status LED (PA13) is lit while a run is playing, so that a person can pull a cable at a
// moment that matters (README, "L3a with a cable pulled by hand"); it goes off by itself when the
// deadline stops the toolhead. PA13 only: PB3 is the busy pin of the analyser.
inline void ledOn() { GPIOA->BSRR = board::MARKER_PIN_MASK; }
inline void ledOff() { GPIOA->BSRR = board::MARKER_PIN_MASK << 16U; }

// Main loop, idle: begin a run when the queue holds an anchor and its first segment; wrap one up;
// clear a stop when a RESUME has come.
void runControl()
{
    if (g_latched) {
        if (!g_cleaned) {
            // The step interrupt has stopped: what is queued will never be played.
            uint32_t pending = g_remaining;
            for (uint32_t k = g_tail; k != g_head; ++k) {
                pending += g_ring[k % RING].count;
            }
            g_discarded += pending;
            g_head = 0;
            g_tail = 0;
            g_remaining = 0;
            g_rx_tail = g_rx_head;
            g_running = false;
            ledOff();
            g_done = false;
            g_feed_done = false;
            g_cleaned = true;
        }
        if (g_resume_req) {
            g_resume_req = false;
            g_latched = false;
            g_cleaned = false;
            ++g_resumes;
        }
        return;
    }
    g_resume_req = false;
    if (g_running) {
        if (g_done) {
            ++g_runs;
            g_running = false;
            ledOff();
            g_done = false;
            g_feed_done = false;
            g_underrun = false;
            g_head = 0;
            g_tail = 0;
            g_remaining = 0;
        }
        return;
    }
    if (g_head - g_tail < 2U) {
        return;
    }
    g_phase = 0;
    g_interval = 0;
    g_add = 0;
    g_remaining = 0;
    uint32_t first = 0;
    if (advance(first) && static_cast<int32_t>(first - board::nowUs()) > 3) {
        __disable_irq();
        TIM2->CCR1 = first;
        TIM2->SR = ~TIM_SR_CC1IF;
        TIM2->DIER |= TIM_DIER_CC1IE;
        __enable_irq();
        g_running = true;
        ledOn();
    } else {
        g_late = g_late + 1U;  // the run's first step was already past: the whole run is lost
        g_head = 0;
        g_tail = 0;
        g_remaining = 0;
        g_rx_tail = g_rx_head;
    }
}

int16_t saturateI16(int64_t v)
{
    return static_cast<int16_t>(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
}

int32_t saturateI32(int64_t v)
{
    return static_cast<int32_t>(v > 2147483647LL ? 2147483647LL : (v < -2147483647LL ? -2147483647LL : v));
}

bool sendStatus(uint32_t stage)
{
    uint8_t buf[wire::MAX_PAYLOAD];
    if (stage == 0) {
        wire::StatusClock1 p{};
        p.pairs_used = can_link::saturate16(g_est.pairsUsed());
        p.pairs_dropped = can_link::saturate8(g_est.pairsDropped() + g_unpaired);
        p.flags = g_est.locked() ? wire::CLOCK_FLAG_LOCKED : 0U;
        p.skew_ppb = saturateI32(g_est.skewPpb());
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusClock1), buf, sizeof(p));
    }
    if (stage == 1) {
        wire::StatusClock2 p{};
        p.offset_us = static_cast<int32_t>(static_cast<uint32_t>(can_link::divRound(g_est.offsetNs(), 1000)));
        p.residual_ns = saturateI16(g_est.lastResidualNs());
        p.residual_mean_abs_ns = can_link::saturate16(static_cast<uint32_t>(g_est.meanAbsResidualNs()));
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusClock2), buf, sizeof(p));
    }
    if (stage == 2) {
        wire::StatusStep1 p{};
        p.steps = g_steps;
        p.late = can_link::saturate16(g_late);
        p.runs = can_link::saturate16(g_runs);
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusStep1), buf, sizeof(p));
    }
    if (stage == 3) {
        wire::StatusStep2 p{};
        p.anchors = can_link::saturate16(g_anchors);
        p.segs = can_link::saturate16(g_segs);
        p.ring_max = can_link::saturate8(g_ring_max);
        p.rx_dropped = can_link::saturate8(g_rx_dropped);
        p.anchors_dropped = can_link::saturate8(g_anchors_dropped);
        p.flags = static_cast<uint8_t>((g_running ? wire::STEP_FLAG_RUNNING : 0U) | (g_latched ? wire::STEP_FLAG_LATCHED : 0U));
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusStep2), buf, sizeof(p));
    }
    wire::StatusStep3 p{};
    p.stops = can_link::saturate16(g_stops);
    p.resumes = can_link::saturate16(g_resumes);
    p.discarded = g_discarded;
    wire::pack(p, buf);
    return can_driver::send(wire::raw(wire::Id::StatusStep3), buf, sizeof(p));
}

}  // namespace

// ISR-SAFE: the stop deadline on compare 3, the rise of a step on compare 1, which also computes
// the next one, and its fall on compare 2 (as l3_tool.cpp). No allocation, no blocking. A compare
// behind the counter would not fire for 71 minutes, so a target already past is moved to just
// ahead of the counter and counted in g_late. Compare 3 stays enabled for good and g_deadline_on
// says whether a match means anything.
extern "C" void TIM2_IRQHandler(void)
{
    GPIOB->BSRR = BUSY_MASK;
    const uint32_t sr = TIM2->SR;
    if ((sr & TIM_SR_CC3IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC3IF;
        if (g_deadline_on && !g_latched) {
            g_deadline_on = false;
            g_latched = true;
            g_stops = g_stops + 1U;
            TIM2->DIER &= ~TIM_DIER_CC1IE;  // no further step is made
        }
    }
    if ((sr & TIM_SR_CC1IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC1IF;
        if (!g_latched) {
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
    }
    if ((sr & TIM_SR_CC2IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC2IF;
        GPIOB->BSRR = 1U << (16U + STEP_SHIFT);
        TIM2->DIER &= ~TIM_DIER_CC2IE;
    }
    GPIOB->BSRR = BUSY_MASK << 16U;
}

namespace modes {

void runStepsCan()
{
    // PB4 as the STEP mirror, low. Reported free on the bench; not in hardware.md.
    GPIOB->BSRR = 1U << (16U + STEP_SHIFT);
    GPIOB->OSPEEDR |= 3U << (2U * STEP_SHIFT);
    GPIOB->PUPDR &= ~(3U << (2U * STEP_SHIFT));
    GPIOB->MODER = (GPIOB->MODER & ~(3U << (2U * STEP_SHIFT))) | (1U << (2U * STEP_SHIFT));
#ifdef CAN_LINK_FDCAN_BUSY
    // PB9 as the FDCAN interrupt's busy pin, low. Reported accessible; not in hardware.md.
    GPIOB->BSRR = 1U << 25;
    GPIOB->OSPEEDR |= 3U << 18;
    GPIOB->PUPDR &= ~(3U << 18);
    GPIOB->MODER = (GPIOB->MODER & ~(3U << 18)) | (1U << 18);
#endif

#ifdef CAN_LINK_HOTEND
    // The hotend loop of #21, heater PHYSICALLY DISCONNECTED and a resistor on PA3; PB8 is the step interrupt's busy pin.
    hotend_loop::Loop hotend;
    hotend_loop::makeOutput(GPIOB, 8);
    if (!hotend.init()) {
        board::fatalBlink(250);
    }
#endif
    if (!can_driver::init(onRx)) {
        board::fatalBlink(250);
    }
    TIM2->SR = ~TIM_SR_CC3IF;
    TIM2->DIER |= TIM_DIER_CC3IE;  // once, here: g_deadline_on decides whether a match counts
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    uint32_t next_status_us = board::nowUs() + 1'000'000U;
    uint32_t status_stage = 5;  // 5 = idle, 0..4 = frame to send next
    for (;;) {
        board::kickWatchdog();
        can_driver::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        (void)localNow64();
        if (g_fu_pending) {
            consumePair();
        }
        pump();
        runControl();
#ifdef CAN_LINK_HOTEND
        hotend.service();
#endif
        const uint32_t now = board::nowUs();
        if (status_stage == 5 && static_cast<int32_t>(now - next_status_us) >= 0) {
            next_status_us += 1'000'000U;
            status_stage = 0;
        }
        if (status_stage < 5 && sendStatus(status_stage)) {
            ++status_stage;
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runStepsCan()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
