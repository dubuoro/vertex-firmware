// L2 clock, main board (issue #19, question 2, criterion 2; evidence for #33). Throwaway.
//
// Local clock: GPTimer 0, 64-bit up counter, clocked from the 40 MHz crystal (XTAL source, so
// it does not depend on the PLL or the CPU frequency) and divided to a 1 us tick. A GPTimer
// rather than esp_timer because its alarm interrupt can be placed on core 1 at the highest level,
// and because the same counter is what the SYNC timestamp reads: one time base for the pin and
// the timestamp. Time zero is the moment this mode starts.
//
// Two-step sync: SYNC (ID 1, no data) goes out; in the transmit-done interrupt of that frame
// the counter is read, and that value goes out in FOLLOW_UP (ID 2). The toolhead pairs it with
// its own timestamp of the SYNC's reception.
//
// Marker (GPIO 2): the ESP32-S3 has no event task matrix (the IDF's soc_caps.h for it has no ETM
// entry), so no hardware path from the timer to a pin exists here. The edge is made by software
// that waits on the hardware counter: the timer alarm fires MARKER_LEAD_US before the edge, on
// core 1 (idle, and not subject to the critical sections core 0 takes for CAN), and the
// interrupt spins on the counter until it reaches the target and then writes the pin register.
// That removes the interrupt latency from the edge; what is left is the spin loop's period (one
// counter read, a few tenths of a microsecond), the 1 us counter quantisation, and the cost of
// the register write. An edge whose interrupt was entered after its target is counted and its
// lateness kept (marker_late, marker_max_late_us on the status line): the number to read first.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 2

#include <cinttypes>
#include <cstdio>

#include <driver/gpio.h>
#include <driver/gptimer.h>
// IDF's gpio_ll.h trips -Wconversion in its own inline functions (bit-field stores); not this
// spike's code, so the warning is off for the include only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>
#pragma GCC diagnostic pop
#include <esp_attr.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board.hpp"
#include "can_link_wire.hpp"
#include "can_node.hpp"

namespace {

namespace wire = can_link::wire;

gptimer_handle_t g_timer = nullptr;
volatile uint16_t g_sync_seq = 0;
volatile uint32_t g_syncs_sent = 0;
volatile uint32_t g_followups_sent = 0;
volatile uint32_t g_followups_rejected = 0;
volatile uint32_t g_sync_failed = 0;
volatile uint32_t g_last_stamp_us = 0;
volatile uint32_t g_marker_edges = 0;
volatile uint32_t g_marker_late = 0;
volatile uint32_t g_marker_max_late_us = 0;
volatile bool g_clock_ready = false;
bool g_edge_is_rising = true;          // the edge the next alarm makes is a rising one
uint64_t g_next_edge_us = can_link::L2_MARKER_PERIOD_US;
// The alarm fires this long before the edge; the interrupt must be entered before the target for
// the edge to be on time. Core 1 is idle, so the margin is generous.
constexpr uint64_t MARKER_LEAD_US = 20;
// The soonest an alarm is set ahead of the counter, so that it is still in the future when the
// write takes effect. An assumption, not a measurement.
constexpr uint64_t MARKER_MIN_ALARM_US = 5;
constexpr int SPIN_LIMIT = 400;  // reads; a stuck counter must not hang the interrupt
#ifdef CAN_LINK_LATE_ISR_US
#ifndef CAN_LINK_LATE_ISR_EVERY
#define CAN_LINK_LATE_ISR_EVERY 500U  // 100 rising edges a second: one injection every 5 s
#endif
#endif

struct ToolClock {
    wire::StatusClock1 c1;
    wire::StatusClock2 c2;
    int64_t last_us;
};
ToolClock g_tool{};

bool IRAM_ATTR onMarkerAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t*, void*)
{
    const uint64_t target = g_next_edge_us;
#ifdef CAN_LINK_LATE_ISR_US
    // Bench check of #60: hold this interrupt for CAN_LINK_LATE_ISR_US after it is entered, once
    // every CAN_LINK_LATE_ISR_EVERY rising edges. The falling-edge alarm of that pulse
    // (target + 100 - MARKER_LEAD_US) is then behind the counter when it is set, which is the
    // state the guard below must recover from. Only rising edges: the alarm after a falling edge
    // is far in the future.
    static uint32_t inject_tick = 0;
    if (g_edge_is_rising && (++inject_tick % CAN_LINK_LATE_ISR_EVERY) == 0U) {
        uint64_t t_enter = 0;
        uint64_t t_now = 0;
        gptimer_get_raw_count(timer, &t_enter);
        do {
            gptimer_get_raw_count(timer, &t_now);
        } while (t_now - t_enter < CAN_LINK_LATE_ISR_US);
    }
#endif
    uint64_t now = 0;
    gptimer_get_raw_count(timer, &now);
    if (now > target) {
        g_marker_late = g_marker_late + 1U;
        const uint32_t late = static_cast<uint32_t>(now - target);
        if (late > g_marker_max_late_us) {
            g_marker_max_late_us = late;
        }
    }
    for (int i = 0; now < target && i < SPIN_LIMIT; ++i) {
        gptimer_get_raw_count(timer, &now);
    }
    gpio_ll_set_level(&GPIO, board::MARKER, g_edge_is_rising ? 1U : 0U);
    g_marker_edges = g_marker_edges + 1U;

    uint64_t next;
    if (g_edge_is_rising) {
        next = target + can_link::L2_MARKER_PULSE_US;
    } else {
        next = target - can_link::L2_MARKER_PULSE_US + can_link::L2_MARKER_PERIOD_US;
    }
    g_edge_is_rising = !g_edge_is_rising;
    g_next_edge_us = next;
    // An interrupt that ran later than the pulse or the lead leaves this alarm behind the counter,
    // where it never fires and the marker stops for good (#60). Fire as soon as the timer allows:
    // that edge is late, counted as such by the next entry, and the schedule goes on from the
    // nominal edge times.
    uint64_t alarm_at = next - MARKER_LEAD_US;
    uint64_t now_set = 0;
    gptimer_get_raw_count(timer, &now_set);
    if (alarm_at < now_set + MARKER_MIN_ALARM_US) {
        alarm_at = now_set + MARKER_MIN_ALARM_US;
    }
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = alarm_at;
    alarm.reload_count = 0;
    alarm.flags.auto_reload_on_alarm = false;
    gptimer_set_alarm_action(timer, &alarm);
    return false;
}

void IRAM_ATTR onTxDone(uint16_t id, bool ok)
{
    if (id != wire::raw(wire::Id::Sync)) {
        return;
    }
    // Timestamp first: everything else in this interrupt only matters after it is taken.
    uint64_t now_us = 0;
    gptimer_get_raw_count(g_timer, &now_us);
    if (!ok) {
        g_sync_failed = g_sync_failed + 1U;
        return;
    }
    wire::FollowUpPayload payload{};
    payload.sync_time_us = static_cast<uint32_t>(now_us);
    payload.seq = g_sync_seq;
    g_last_stamp_us = payload.sync_time_us;
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(payload, buf);
    if (can_node::submitFromIsr(wire::raw(wire::Id::FollowUp), buf, sizeof(payload))) {
        g_followups_sent = g_followups_sent + 1U;
    } else {
        g_followups_rejected = g_followups_rejected + 1U;
    }
}

void IRAM_ATTR onRx(const can_node::RxFrame& f)
{
    if (f.dlc != 8) {
        return;
    }
    if (f.id == wire::raw(wire::Id::StatusClock1)) {
        g_tool.c1 = wire::unpack<wire::StatusClock1>(f.data);
    } else if (f.id == wire::raw(wire::Id::StatusClock2)) {
        g_tool.c2 = wire::unpack<wire::StatusClock2>(f.data);
        g_tool.last_us = esp_timer_get_time();
    }
}

// Runs on core 1: the timer's interrupt is allocated on the core that enables it.
void markerTask(void*)
{
    gptimer_config_t cfg{};
    cfg.clk_src = GPTIMER_CLK_SRC_XTAL;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1'000'000;
    cfg.intr_priority = 3;  // the highest level a C handler may have
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &g_timer));
    gptimer_event_callbacks_t cbs{};
    cbs.on_alarm = onMarkerAlarm;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(g_timer, &cbs, nullptr));
    ESP_ERROR_CHECK(gptimer_set_raw_count(g_timer, 0));
    gptimer_alarm_config_t first{};
    first.alarm_count = g_next_edge_us - MARKER_LEAD_US;
    first.flags.auto_reload_on_alarm = false;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(g_timer, &first));
    ESP_ERROR_CHECK(gptimer_enable(g_timer));
    ESP_ERROR_CHECK(gptimer_start(g_timer));
    g_clock_ready = true;  // time zero is the start call above
    vTaskDelete(nullptr);
}

void startMarkerAndClock()
{
    xTaskCreatePinnedToCore(markerTask, "marker", 4096, nullptr, 6, nullptr, 1);
    while (!g_clock_ready) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void printLine(uint32_t elapsed_s)
{
    const can_node::Info info = can_node::info();
    const can_node::Counters& c = can_node::counters();
    const ToolClock tool = g_tool;
    const int32_t age_ms = tool.last_us == 0 ? -1 : static_cast<int32_t>((esp_timer_get_time() - tool.last_us) / 1000);
    std::printf("L2 %4" PRIu32 " s | main sync=%" PRIu32 " followup=%" PRIu32 " fu_rej=%" PRIu32 " sync_fail=%" PRIu32 " last_stamp=%" PRIu32
                " us marker_edges=%" PRIu32 " marker_late=%" PRIu32 " marker_max_late_us=%" PRIu32 " tec=%u rec=%u %s busoff=%" PRIu32 " | tool pairs=%u dropped=%u locked=%d markers=%d"
                " skew=%+" PRId32 " ppb offset=%" PRId32 " us resid=%d ns mean_abs_resid=%u ns age=%" PRId32 " ms\n",
                elapsed_s, g_syncs_sent, g_followups_sent, g_followups_rejected, g_sync_failed, g_last_stamp_us, g_marker_edges,
                g_marker_late, g_marker_max_late_us, info.tec, info.rec, can_node::stateName(info.state), c.bus_off_events, tool.c1.pairs_used,
                tool.c1.pairs_dropped, (tool.c1.flags & wire::CLOCK_FLAG_LOCKED) != 0, (tool.c1.flags & wire::CLOCK_FLAG_MARKERS) != 0,
                tool.c1.skew_ppb, tool.c2.offset_us, tool.c2.residual_ns, tool.c2.residual_mean_abs_ns, age_ms);
}

}  // namespace

namespace modes {

void runClock()
{
    can_node::Hooks hooks{onRx, onTxDone};
    ESP_ERROR_CHECK(can_node::init(hooks));
    std::printf("L2 clock: SYNC every %" PRIu32 " ms, marker on GPIO %d every %" PRIu32 " us (pulse %" PRIu32
                " us), 1 us GPTimer tick from the crystal, edges timed on core 1. The analyser measures the offset; the toolhead's own view is on the line below.\n",
                can_link::L2_SYNC_PERIOD_MS, static_cast<int>(board::MARKER), can_link::L2_MARKER_PERIOD_US, can_link::L2_MARKER_PULSE_US);
    startMarkerAndClock();

    TickType_t wake = xTaskGetTickCount();
    uint32_t tick = 0;
    uint32_t seconds = 0;
    for (;;) {
        vTaskDelayUntil(&wake, 1);
        ++tick;
        if (tick % can_link::L2_SYNC_PERIOD_MS == 0 && !can_node::isBusOff()) {
            g_sync_seq = static_cast<uint16_t>(g_sync_seq + 1U);
            wire::SyncPayload payload{g_sync_seq};
            uint8_t buf[wire::MAX_PAYLOAD];
            wire::pack(payload, buf);
            if (can_node::submit(wire::raw(wire::Id::Sync), buf, sizeof(payload))) {
                g_syncs_sent = g_syncs_sent + 1U;
            }
        }
        if (tick % 1000 == 0) {
            ++seconds;
            can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
            printLine(seconds);
            if (seconds == can_link::CRIT2_DURATION_S) {
                std::printf("L2 the proposed criterion duration (%" PRIu32 " s) has been reached; the markers and syncs continue\n",
                            can_link::CRIT2_DURATION_S);
            }
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runClock() {}
}  // namespace modes

#endif
