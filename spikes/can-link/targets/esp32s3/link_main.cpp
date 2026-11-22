// L1 link, main board (issue #19, question 1, criterion 1). Throwaway.
//
// Phases, each with its own summary:
//   planned     both directions at L1_PLANNED_FRAMES_PER_S for L1_PLANNED_RUN_S
//   saturation  main board back to back at the lowest priority ID for L1_SATURATION_RUN_S, the
//               toolhead still sending at the planned load (so its frames and its status have
//               to win the bus against the flood)
// Before the first phase the toolhead is reset over the bus (counters and sequence numbers to
// zero), after each phase both sides stop and the books are closed from the toolhead's next
// complete status set, so a frame lost at the very end of a stream is still found: it shows as
// sent != received + lost.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 1

#include <cinttypes>
#include <cstdio>

#include <esp_attr.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "can_link_wire.hpp"
#include "can_node.hpp"
#include "link_stats.hpp"

namespace {

namespace wire = can_link::wire;
using can_link::SeqTracker;

constexpr uint32_t SAT_OUTSTANDING = 2;  // one on the wire, one queued: the bus never idles between frames

struct ToolStatus {
    wire::StatusLink1 s1;
    wire::StatusLink2 s2;
    wire::StatusLink3 s3;
    wire::StatusLink4 s4;
    uint32_t sets;      // incremented when a StatusLink4 arrives
    int64_t last_us;    // esp_timer time of the last StatusLink4
};

ToolStatus g_tool{};
SeqTracker g_rx{};                  // the toolhead's data stream, as the main board sees it
volatile uint32_t g_main_seq = 0;   // next sequence number to issue towards the toolhead
volatile bool g_sat_active = false;
portMUX_TYPE g_state_lock = portMUX_INITIALIZER_UNLOCKED;
uint32_t g_control_token = 0;

// Sequence number and submission are one step: the interrupt chain and the task can both issue,
// and two frames with the same number would look like a duplicate to the toolhead.
bool IRAM_ATTR issueNext(wire::Id id, bool in_isr)
{
    if (!in_isr) {
        portENTER_CRITICAL(&g_state_lock);
    }
    const uint32_t seq = g_main_seq;
    wire::LinkPayload payload{seq, ~seq};
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(payload, buf);
    const uint16_t raw_id = wire::raw(id);
    const bool ok = in_isr ? can_node::submitFromIsr(raw_id, buf, sizeof(payload)) : can_node::submit(raw_id, buf, sizeof(payload));
    if (ok) {
        g_main_seq = seq + 1U;
    }
    if (!in_isr) {
        portEXIT_CRITICAL(&g_state_lock);
    }
    return ok;
}

void IRAM_ATTR topUpSaturation(bool in_isr)
{
    while (g_sat_active && !can_node::isBusOff() && can_node::outstanding() < SAT_OUTSTANDING) {
        if (!issueNext(wire::Id::LinkMainSat, in_isr)) {
            break;
        }
    }
}

void IRAM_ATTR onRx(const can_node::RxFrame& f)
{
    if (f.dlc != 8) {
        return;
    }
    switch (f.id) {
    case wire::raw(wire::Id::LinkTool): {
        const auto p = wire::unpack<wire::LinkPayload>(f.data);
        if (p.seq_inverse != ~p.seq) {
            g_rx.onCorrupt();
        } else {
            g_rx.onFrame(p.seq);
        }
        break;
    }
    case wire::raw(wire::Id::StatusLink1): g_tool.s1 = wire::unpack<wire::StatusLink1>(f.data); break;
    case wire::raw(wire::Id::StatusLink2): g_tool.s2 = wire::unpack<wire::StatusLink2>(f.data); break;
    case wire::raw(wire::Id::StatusLink3): g_tool.s3 = wire::unpack<wire::StatusLink3>(f.data); break;
    case wire::raw(wire::Id::StatusLink4):
        g_tool.s4 = wire::unpack<wire::StatusLink4>(f.data);
        g_tool.sets = g_tool.sets + 1U;
        g_tool.last_us = esp_timer_get_time();
        break;
    default: break;
    }
}

void IRAM_ATTR onTxDone(uint16_t, bool)
{
    topUpSaturation(true);
}

void sendControl(wire::Phase phase)
{
    wire::ControlPayload payload{};
    payload.phase = static_cast<uint8_t>(phase);
    payload.token = g_control_token;
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(payload, buf);
    // The toolhead needs this; a rejected submit is retried by the caller's next call.
    (void)can_node::submit(wire::raw(wire::Id::Control), buf, sizeof(payload));
}

struct Snapshot {
    SeqTracker rx;
    ToolStatus tool;
    uint32_t main_tx;
};

Snapshot snapshot()
{
    Snapshot s{};
    portENTER_CRITICAL(&g_state_lock);
    s.rx = g_rx;
    s.tool = g_tool;
    s.main_tx = g_main_seq;
    portEXIT_CRITICAL(&g_state_lock);
    return s;
}

const char* toolStateName(uint8_t state)
{
    switch (static_cast<wire::BusState>(state)) {
    case wire::BusState::Active: return "ACTIVE";
    case wire::BusState::Warning: return "WARNING";
    case wire::BusState::Passive: return "PASSIVE";
    case wire::BusState::BusOff: return "BUS-OFF";
    }
    return "?";
}

void printLine(const char* phase_name, uint32_t elapsed_s, uint32_t length_s, uint32_t tx_last)
{
    const Snapshot s = snapshot();
    const can_node::Info info = can_node::info();
    const can_node::Counters& c = can_node::counters();
    // Age of the toolhead's last status set in ms (-1: none yet). Integer: no double in this repository.
    const int32_t age_ms = s.tool.last_us == 0 ? -1 : static_cast<int32_t>((esp_timer_get_time() - s.tool.last_us) / 1000);
    std::printf("L1 %-10s %4" PRIu32 "/%-4" PRIu32 " s | main tx=%" PRIu32 " (+%" PRIu32 "/s) rx=%" PRIu32 " lost=%" PRIu32 " gaps=%" PRIu32
                " dup=%" PRIu32 " ooo=%" PRIu32 " bad=%" PRIu32 " tec=%u rec=%u %s busoff=%" PRIu32 " busoff_rec=%" PRIu32 " qfull=%" PRIu32
                " rej_off=%" PRIu32 " txfail=%" PRIu32 " buserr=%" PRIu32 " | tool tx=%" PRIu32 " rx=%" PRIu32 " lost=%" PRIu32 " gaps=%u dup=%u ooo=%u bad=%u tec=%u rec=%u %s busoff=%u txfail=%u rxfifo=%u age=%" PRId32 " ms\n",
                phase_name, elapsed_s, length_s, s.main_tx, s.main_tx - tx_last, s.rx.received, s.rx.lost, s.rx.gap_events,
                s.rx.duplicates, s.rx.out_of_order, s.rx.corrupt, info.tec, info.rec, can_node::stateName(info.state),
                c.bus_off_events, c.bus_off_recoveries, c.rejected_full, c.rejected_busoff, c.done_fail, info.bus_errors,
                s.tool.s3.tx_frames, s.tool.s1.rx_frames, s.tool.s1.rx_lost, s.tool.s2.gap_events, s.tool.s2.duplicates,
                s.tool.s2.out_of_order, s.tool.s2.corrupt, s.tool.s3.tec, s.tool.s3.rec, toolStateName(s.tool.s3.bus_state),
                s.tool.s3.bus_off_count, s.tool.s4.tx_fail, s.tool.s4.rx_fifo_lost, age_ms);
}

struct PhaseSpec {
    const char* name;
    wire::Phase phase;
    uint32_t run_s;
};

constexpr PhaseSpec PHASES[] = {
    {"planned", wire::Phase::Planned, can_link::L1_PLANNED_RUN_S},
    {"saturation", wire::Phase::Saturation, can_link::L1_SATURATION_RUN_S},
};

// One second of the loop: the tick-by-tick work, the per-second bookkeeping, bus-off service.
// `issue_rate` frames per tick are issued in the planned phase.
void tickLoop(const PhaseSpec& spec, uint32_t seconds, uint32_t& tx_last)
{
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t sec = 1; sec <= seconds; ++sec) {
        for (uint32_t tick = 0; tick < 1000; ++tick) {
            vTaskDelayUntil(&wake, 1);
            if (spec.phase == wire::Phase::Planned) {
                // L1_PLANNED_FRAMES_PER_S is 1000 = one per tick; other rates are not
                // supported by this loop and are refused at build time.
                (void)issueNext(wire::Id::LinkMain, false);
            } else if (spec.phase == wire::Phase::Saturation) {
                topUpSaturation(false);
            }
        }
        if (can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS)) {
            // The recovery waits 100 ms or more: without this the next ticks run back to back to
            // catch up, a burst the planned load is not and that trips the full-queue refusal.
            wake = xTaskGetTickCount();
        }
        sendControl(spec.phase);
        printLine(spec.name, sec, seconds, tx_last);
        tx_last = snapshot().main_tx;
    }
}

static_assert(can_link::L1_PLANNED_FRAMES_PER_S == 1000, "tickLoop issues one planned frame per 1 ms tick");

// Zero both sides so sequence numbers line up. The toolhead acknowledges with a status set that
// shows zero counters; without one the run goes on, loudly.
void resetToolhead()
{
    ++g_control_token;
    for (int attempt = 1; attempt <= 30; ++attempt) {
        sendControl(wire::Phase::Reset);
        const uint32_t sets_before = snapshot().tool.sets;
        for (int wait = 0; wait < 12; ++wait) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        const Snapshot s = snapshot();
        if (s.tool.sets >= sets_before + 1U && s.tool.s1.rx_frames == 0 && s.tool.s3.tx_frames == 0) {
            portENTER_CRITICAL(&g_state_lock);
            g_rx = SeqTracker{};
            g_main_seq = 0;
            portEXIT_CRITICAL(&g_state_lock);
            std::printf("L1 toolhead reset acknowledged (status set %" PRIu32 ", all counters zero)\n", s.tool.sets);
            return;
        }
        std::printf("L1 waiting for the toolhead's reset status (attempt %d/30, status sets seen %" PRIu32 ")\n", attempt, s.tool.sets);
        can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
    }
    std::printf("L1 WARNING: the toolhead never acknowledged the reset; counters below are not comparable\n");
}

void closeBooks(const PhaseSpec& spec, const Snapshot& start, uint32_t phase_seconds)
{
    // Stop issuing, tell the toolhead to stop, and wait for two status sets that began after the stop.
    g_sat_active = false;
    ++g_control_token;
    const uint32_t sets_at_stop = snapshot().tool.sets;
    uint32_t waited_ms = 0;
    uint32_t last_line_tx = snapshot().main_tx;
    while (waited_ms < can_link::L1_DRAIN_MS || snapshot().tool.sets < sets_at_stop + 2U) {
        sendControl(wire::Phase::Idle);
        vTaskDelay(pdMS_TO_TICKS(250));
        waited_ms += 250;
        can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        if (waited_ms % 1000 == 0) {
            printLine("draining", waited_ms / 1000, 0, last_line_tx);
        }
        if (waited_ms > 10000) {
            std::printf("L1 WARNING: no complete toolhead status set within 10 s of the stop; the toolhead figures below are stale\n");
            break;
        }
    }
    const Snapshot end = snapshot();
    const can_node::Info info = can_node::info();
    const can_node::Counters& c = can_node::counters();

    const uint32_t m2t_sent = end.main_tx - start.main_tx;
    const uint32_t m2t_rx = end.tool.s1.rx_frames - start.tool.s1.rx_frames;
    const uint32_t m2t_lost = end.tool.s1.rx_lost - start.tool.s1.rx_lost;
    const uint32_t m2t_gaps = end.tool.s2.gap_events - start.tool.s2.gap_events;
    const uint32_t m2t_dup = end.tool.s2.duplicates - start.tool.s2.duplicates;
    const uint32_t m2t_ooo = end.tool.s2.out_of_order - start.tool.s2.out_of_order;
    const uint32_t m2t_bad = end.tool.s2.corrupt - start.tool.s2.corrupt;
    const uint32_t t2m_sent = end.tool.s3.tx_frames - start.tool.s3.tx_frames;
    const uint32_t t2m_rx = end.rx.received - start.rx.received;
    const uint32_t t2m_lost = end.rx.lost - start.rx.lost;
    const uint32_t t2m_gaps = end.rx.gap_events - start.rx.gap_events;
    const uint32_t t2m_dup = end.rx.duplicates - start.rx.duplicates;
    const uint32_t t2m_ooo = end.rx.out_of_order - start.rx.out_of_order;
    const uint32_t t2m_bad = end.rx.corrupt - start.rx.corrupt;
    // Frames neither received nor counted as a gap: found only by comparing with what was sent.
    const int64_t m2t_unaccounted = static_cast<int64_t>(m2t_sent) - static_cast<int64_t>(m2t_rx) - static_cast<int64_t>(m2t_lost);
    const int64_t t2m_unaccounted = static_cast<int64_t>(t2m_sent) - static_cast<int64_t>(t2m_rx) - static_cast<int64_t>(t2m_lost);
    const uint32_t busoff_main = c.bus_off_events;  // since boot: the books are per run of the image
    const uint32_t busoff_tool = end.tool.s3.bus_off_count;

    std::printf("L1 SUMMARY phase=%s duration=%" PRIu32 " s (+ drain)\n", spec.name, phase_seconds);
    std::printf("L1   main->tool: sent=%" PRIu32 " received=%" PRIu32 " lost=%" PRIu32 " gap_events=%" PRIu32 " duplicates=%" PRIu32
                " out_of_order=%" PRIu32 " corrupt=%" PRIu32 " unaccounted=%" PRId64 " (rate %" PRIu32 " frames/s)\n",
                m2t_sent, m2t_rx, m2t_lost, m2t_gaps, m2t_dup, m2t_ooo, m2t_bad, m2t_unaccounted,
                phase_seconds ? m2t_sent / phase_seconds : 0U);
    std::printf("L1   tool->main: sent=%" PRIu32 " received=%" PRIu32 " lost=%" PRIu32 " gap_events=%" PRIu32 " duplicates=%" PRIu32
                " out_of_order=%" PRIu32 " corrupt=%" PRIu32 " unaccounted=%" PRId64 "\n",
                t2m_sent, t2m_rx, t2m_lost, t2m_gaps, t2m_dup, t2m_ooo, t2m_bad, t2m_unaccounted);
    std::printf("L1   error counters at the end: main tec=%u rec=%u %s, bus errors=%" PRIu32 "; tool tec=%u rec=%u %s\n", info.tec, info.rec,
                can_node::stateName(info.state), info.bus_errors, end.tool.s3.tec, end.tool.s3.rec, toolStateName(end.tool.s3.bus_state));
    std::printf("L1   bus-off events since boot: main=%" PRIu32 " (recoveries %" PRIu32 ") tool=%" PRIu32 "; main tx not submitted: full=%" PRIu32
                " bus-off=%" PRIu32 " driver=%" PRIu32 "; sent without a tx-done at bus-off=%" PRIu32 "; tool tx fifo full=%u, rx fifo lost=%u\n",
                busoff_main, c.bus_off_recoveries, busoff_tool, c.rejected_full, c.rejected_busoff, c.rejected_driver, c.lost_in_busoff, end.tool.s4.tx_fail,
                end.tool.s4.rx_fifo_lost);
    const uint32_t lost_total = m2t_lost + t2m_lost + static_cast<uint32_t>(m2t_unaccounted > 0 ? m2t_unaccounted : 0) +
                                static_cast<uint32_t>(t2m_unaccounted > 0 ? t2m_unaccounted : 0);
    const bool length_ok = phase_seconds >= can_link::CRIT1_RUN_S;
    const bool pass = lost_total <= can_link::CRIT1_MAX_LOST_FRAMES && (busoff_main + busoff_tool) <= can_link::CRIT1_MAX_BUS_OFF &&
                      m2t_unaccounted == 0 && t2m_unaccounted == 0;
    std::printf("L1   criterion 1 as proposed (>= %" PRIu32 " s, lost <= %" PRIu32 ", bus-off <= %" PRIu32 "): lost in total %" PRIu32 ", bus-off %" PRIu32
                ", length %s -> %s\n",
                can_link::CRIT1_RUN_S, can_link::CRIT1_MAX_LOST_FRAMES, can_link::CRIT1_MAX_BUS_OFF, lost_total, busoff_main + busoff_tool,
                length_ok ? "reached" : "SHORTER than the criterion", (pass && length_ok) ? "within the proposed limits" : "NOT within the proposed limits");
}

void runPhase(const PhaseSpec& spec)
{
    std::printf("L1 phase %s starts: %" PRIu32 " s\n", spec.name, spec.run_s);
    const Snapshot start = snapshot();
    ++g_control_token;
    sendControl(spec.phase);
    g_sat_active = (spec.phase == wire::Phase::Saturation);
    uint32_t tx_last = start.main_tx;
    tickLoop(spec, spec.run_s, tx_last);
    closeBooks(spec, start, spec.run_s);
}

}  // namespace

namespace modes {

void runLink()
{
    can_node::Hooks hooks{onRx, onTxDone};
    ESP_ERROR_CHECK(can_node::init(hooks));
    std::printf("L1 link: planned %" PRIu32 " frames/s each way for %" PRIu32 " s, then saturation from this board for %" PRIu32
                " s. Thresholds are the issue's proposals: lost <= %" PRIu32 ", bus-off <= %" PRIu32 ".\n",
                can_link::L1_PLANNED_FRAMES_PER_S, can_link::L1_PLANNED_RUN_S, can_link::L1_SATURATION_RUN_S,
                can_link::CRIT1_MAX_LOST_FRAMES, can_link::CRIT1_MAX_BUS_OFF);
    resetToolhead();
    for (const PhaseSpec& spec : PHASES) {
        runPhase(spec);
    }
    std::printf("L1 DONE: both phases finished. Paste the two SUMMARY blocks.\n");
    for (;;) {
        can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

}  // namespace modes

#else  // other modes

namespace modes {
void runLink() {}
}  // namespace modes

#endif
