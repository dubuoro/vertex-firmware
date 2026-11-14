// L2 clock, toolhead (issue #19, question 2, criterion 2; evidence for #33). Throwaway.
//
// Local clock: TIM2, 32 bit, 1 MHz tick from the 64 MHz timer clock (board.hpp). The same
// counter is the timestamp source and the marker scheduler.
//
// Timestamp of the SYNC: the TIM2 counter read as the first instruction of the FDCAN interrupt
// that follows the SYNC's reception (can_driver.cpp). The FDCAN peripheral has its own
// timestamp counter, but it stamps the START of the frame (hardware timestamps in M_CAN are
// taken at start of frame), while the main board stamps the END of its transmission. A SYNC is
// a frame with no data bits, whose length is 47 bits plus 0 to about 10 stuff bits depending on
// the identifier and CRC: up to ~10 us of variation that cannot be known on the receiver. So the
// read is taken at the end of the frame, where both boards' events coincide to within a few bit
// times and a few interrupt latencies. Added error: the interrupt latency (about 0.5 us at
// 64 MHz when nothing else runs), its jitter from a TIM2 interrupt in progress (under 1 us), the
// 1 us tick (0.5 us rms-ish quantisation), and a constant that is the difference between the two
// controllers' "frame done" instants and the two interrupt latencies. The constant is not
// estimated here: it shows as the mean offset on the analyser, and L2_SYNC_BIAS_NS removes it.
//
// Marker (PA13): TIM2 compare 1 interrupt (priority 0) sets the pin at the local time of the next
// multiple of L2_MARKER_PERIOD_US of main time and clears it L2_MARKER_PULSE_US later. PA13 has
// no timer output function, so the edge is made by the interrupt: its latency (16 cycle entry +
// handler, about 0.5 us) is a constant that adds to the offset, and its jitter (flash wait
// states, a few cycles; nothing of higher priority exists) is well under the 1 us of the compare
// quantisation. The target for each marker is computed in the main loop from the current
// estimate and handed over; the interrupt only writes the pin.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 2

#include "board.hpp"
#include "can_driver.hpp"
#include "can_link_wire.hpp"
#include "link_stats.hpp"
#include "sync_estimator.hpp"

namespace {

namespace wire = can_link::wire;

constexpr uint32_t ARM_GUARD_US = 100;  // a marker target must be at least this far ahead when armed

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

volatile bool g_marker_high = false;
volatile bool g_marker_armed = false;
volatile bool g_need_arm = false;
volatile uint32_t g_marker_count = 0;
bool g_markers_started = false;

can_link::SyncEstimator g_est({can_link::L2_ALPHA_DIV, can_link::L2_BETA_DIV, can_link::L2_LOCK_PAIRS, can_link::L2_LOCK_RESIDUAL_NS,
                               can_link::L2_OUTLIER_NS, can_link::L2_SYNC_BIAS_NS, can_link::L2_RELOCK_OUTLIERS});
uint32_t g_unpaired = 0;
int64_t g_last_shared_us = 0;
bool g_first_pair = true;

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
    }
}

// 64-bit local time. Called every main loop pass, so a wrap of the 32-bit counter (every 71
// minutes) cannot be missed.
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

// Program the next marker rising edge from the current estimate. Main loop only.
void armNextMarker()
{
    if (g_est.pairsUsed() < can_link::L2_MARKERS_AFTER_PAIRS) {
        return;
    }
    // An edge already programmed is left alone: re-deriving it with the ARM_GUARD_US look-ahead
    // would push an edge that is less than the guard away to the next multiple, and one edge
    // would be missing from the capture each time a pair arrived just before a multiple of 10 ms.
    if (g_marker_armed || g_marker_high) {
        return;
    }
    const int64_t now = localNow64();
    const int64_t shared_now = g_est.localToSharedUs(now + ARM_GUARD_US);
    const int64_t period = can_link::L2_MARKER_PERIOD_US;
    const int64_t shared_next = (shared_now / period + 1) * period;
    const uint32_t target = static_cast<uint32_t>(g_est.sharedToLocalUs(shared_next));
    __disable_irq();
    if (!g_marker_high && static_cast<int32_t>(target - board::nowUs()) > 4) {
        TIM2->DIER &= ~TIM_DIER_CC1IE;
        TIM2->CCR1 = target;
        TIM2->SR = ~TIM_SR_CC1IF;
        TIM2->DIER |= TIM_DIER_CC1IE;
        g_marker_armed = true;
        g_markers_started = true;
    }
    __enable_irq();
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
        ++g_unpaired;  // the SYNC or the FOLLOW_UP was missed, or the stamp was not the frame's own
        return;
    }
    const int64_t t = can_link::extend32(s.stamp_us, localNow64());
    int64_t shared;
    if (g_first_pair) {
        // The main board's counter starts at zero when its mode starts, so the first value is
        // taken as it is: valid if the main board started less than 71 minutes ago.
        shared = f.time_us;
        g_first_pair = false;
    } else {
        shared = can_link::extend32(f.time_us, g_last_shared_us);
    }
    g_last_shared_us = shared;
    (void)g_est.update(t, shared);
    armNextMarker();
}

uint8_t clockFlags()
{
    uint8_t flags = 0;
    if (g_est.locked()) {
        flags |= wire::CLOCK_FLAG_LOCKED;
    }
    if (g_markers_started) {
        flags |= wire::CLOCK_FLAG_MARKERS;
    }
    return flags;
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
        p.flags = clockFlags();
        p.skew_ppb = saturateI32(g_est.skewPpb());
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusClock1), buf, sizeof(p));
    }
    wire::StatusClock2 p{};
    p.offset_us = static_cast<int32_t>(static_cast<uint32_t>(can_link::divRound(g_est.offsetNs(), 1000)));
    p.residual_ns = saturateI16(g_est.lastResidualNs());
    p.residual_mean_abs_ns = can_link::saturate16(static_cast<uint32_t>(g_est.meanAbsResidualNs()));
    wire::pack(p, buf);
    return can_driver::send(wire::raw(wire::Id::StatusClock2), buf, sizeof(p));
}

}  // namespace

// ISR-SAFE: sets and clears PA13 on compare 1. No allocation, no blocking.
extern "C" void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & TIM_SR_CC1IF) == 0U) {
        return;
    }
    TIM2->SR = ~TIM_SR_CC1IF;
    if (!g_marker_high) {
        GPIOA->BSRR = board::MARKER_PIN_MASK;
        g_marker_high = true;
        g_marker_count = g_marker_count + 1U;
        TIM2->CCR1 = TIM2->CCR1 + can_link::L2_MARKER_PULSE_US;
    } else {
        GPIOA->BSRR = board::MARKER_PIN_MASK << 16U;
        g_marker_high = false;
        g_marker_armed = false;
        TIM2->DIER &= ~TIM_DIER_CC1IE;  // no compare pending until the main loop programs the next one
        g_need_arm = true;
    }
}

namespace modes {

void runClock()
{
    if (!can_driver::init(onRx)) {
        board::fatalBlink(250);
    }
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    uint32_t next_status_us = board::nowUs() + 1'000'000U;
    uint32_t status_stage = 2;  // 2 = idle, 0..1 = frame to send next
    for (;;) {
        board::kickWatchdog();
        can_driver::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        (void)localNow64();  // keeps the wrap count current
        if (g_fu_pending) {
            consumePair();
        }
        if (g_need_arm) {
            g_need_arm = false;
            armNextMarker();
        }
        const uint32_t now = board::nowUs();
        if (status_stage == 2 && static_cast<int32_t>(now - next_status_us) >= 0) {
            next_status_us += 1'000'000U;
            status_stage = 0;
        }
        if (status_stage < 2 && sendStatus(status_stage)) {
            ++status_stage;
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runClock()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
