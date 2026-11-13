// L1 link, toolhead (issue #19, question 1, criterion 1). Throwaway.
//
// Receives the main board's sequence-numbered stream (planned ID or saturation ID, one counter),
// sends its own stream at the planned load while a phase is on, and reports counters, error
// counters and bus state in a status set of four frames once a second. The main board decides
// the phase with CONTROL frames and prints both sides.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 1

#include "board.hpp"
#include "can_driver.hpp"
#include "can_link_wire.hpp"
#include "link_stats.hpp"

namespace {

namespace wire = can_link::wire;
using can_link::SeqTracker;

SeqTracker g_rx;                       // written by the interrupt only
volatile uint8_t g_phase = static_cast<uint8_t>(wire::Phase::Idle);
volatile bool g_reset_request = false;

void onRx(const can_driver::RxMsg& m, uint32_t, uint32_t)
{
    if (m.dlc != 8) {
        return;
    }
    switch (m.id) {
    case wire::raw(wire::Id::LinkMain):
    case wire::raw(wire::Id::LinkMainSat): {
        const auto p = wire::unpack<wire::LinkPayload>(m.data);
        if (p.seq_inverse != ~p.seq) {
            g_rx.onCorrupt();
        } else {
            g_rx.onFrame(p.seq);
        }
        break;
    }
    case wire::raw(wire::Id::Control): {
        const auto p = wire::unpack<wire::ControlPayload>(m.data);
        if (p.phase == static_cast<uint8_t>(wire::Phase::Reset)) {
            g_rx = SeqTracker{};
            g_phase = static_cast<uint8_t>(wire::Phase::Idle);
            g_reset_request = true;
        } else {
            g_phase = p.phase;
        }
        break;
    }
    default: break;
    }
}

SeqTracker snapshotRx()
{
    __disable_irq();
    const SeqTracker copy = g_rx;
    __enable_irq();
    return copy;
}

// One status set, a frame per call (the transmit FIFO holds three; a burst of four would not fit).
struct StatusSet {
    SeqTracker rx;
    can_driver::Errors err;
    uint32_t tx_frames;
    uint32_t tx_fail;
    uint16_t set_seq;
};

bool sendStatusFrame(uint32_t stage, const StatusSet& s)
{
    uint8_t buf[wire::MAX_PAYLOAD];
    switch (stage) {
    case 0: {
        wire::StatusLink1 p{s.rx.received, s.rx.lost};
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusLink1), buf, sizeof(p));
    }
    case 1: {
        wire::StatusLink2 p{can_link::saturate16(s.rx.gap_events), can_link::saturate16(s.rx.duplicates),
                            can_link::saturate16(s.rx.out_of_order), can_link::saturate16(s.rx.corrupt)};
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusLink2), buf, sizeof(p));
    }
    case 2: {
        wire::StatusLink3 p{s.tx_frames, s.err.tec, s.err.rec, s.err.bus_state, can_link::saturate8(can_driver::g_bus_off_events)};
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusLink3), buf, sizeof(p));
    }
    default: {
        wire::StatusLink4 p{s.set_seq, can_link::saturate16(s.tx_fail), can_link::saturate16(can_driver::g_bus_off_uptime_s),
                            can_link::saturate16(can_driver::g_rx_fifo_lost)};
        wire::pack(p, buf);
        return can_driver::send(wire::raw(wire::Id::StatusLink4), buf, sizeof(p));
    }
    }
}

}  // namespace

namespace modes {

void runLink()
{
    if (!can_driver::init(onRx)) {
        board::fatalBlink(250);  // slow blink: the CAN controller refused its configuration
    }
    uint32_t tx_seq = 0;
    uint32_t tx_fail = 0;
    uint16_t set_seq = 0;
    uint32_t status_stage = 4;  // 4 = idle, 0..3 = frame of the set to send next
    StatusSet set{};
    uint32_t next_data_us = board::nowUs() + 1000U;
    uint32_t next_status_us = board::nowUs() + can_link::L1_STATUS_PERIOD_MS * 1000U;

    for (;;) {
        board::kickWatchdog();
        can_driver::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        if (g_reset_request) {
            g_reset_request = false;
            tx_seq = 0;
            tx_fail = 0;
        }
        const uint32_t now = board::nowUs();
        const uint8_t phase = g_phase;

        if (phase == static_cast<uint8_t>(wire::Phase::Planned) || phase == static_cast<uint8_t>(wire::Phase::Saturation)) {
            if (static_cast<int32_t>(now - next_data_us) >= 0) {
                // The planned load is one frame per millisecond. After a stall longer than 2 ms
                // the missed slots are not made up: a burst would be a different load. The rate
                // shows in the tx counter.
                next_data_us += 1000U;
                if (static_cast<int32_t>(now - next_data_us) > 2000) {
                    next_data_us = now + 1000U;
                }
                const wire::LinkPayload p{tx_seq, ~tx_seq};
                uint8_t buf[wire::MAX_PAYLOAD];
                wire::pack(p, buf);
                if (can_driver::send(wire::raw(wire::Id::LinkTool), buf, sizeof(p))) {
                    ++tx_seq;
                } else {
                    ++tx_fail;
                }
            }
        } else {
            next_data_us = now + 1000U;
        }

        if (status_stage == 4 && static_cast<int32_t>(now - next_status_us) >= 0) {
            next_status_us += can_link::L1_STATUS_PERIOD_MS * 1000U;
            set.rx = snapshotRx();
            set.err = can_driver::errors();
            set.tx_frames = tx_seq;
            set.tx_fail = tx_fail;
            set.set_seq = set_seq;
            status_stage = 0;
        }
        if (status_stage < 4 && sendStatusFrame(status_stage, set)) {
            if (++status_stage == 4) {
                ++set_seq;
            }
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runLink()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
