// L3a, main board (issue #19, question 3, option A over CAN). Throwaway.
//
// Plays the tables of the host model (shared/l3_tables_us.hpp, 1 us ticks) as the extruder's
// steps, with the main board as the reference clock:
//   - SYNC and FOLLOW_UP every 100 ms as in L2, so the toolhead can place things on its clock;
//   - each frame of a table (an anchor or a segment) goes out L3A_LEAD_US before the first step it
//     brings into play, so the toolhead holds a few segments ahead and never needs them early;
//   - GPIO 2 (analyser D0) rises at the planned time of every 100th step of the table, on the main
//     board's own clock: the stand-in for an XYZ step. The toolhead's STEP mirror on PB4 (D1) is
//     compared with it, step 100 k against marker k, by tools/analyze_l3a.py.
// Three runs (constant rate, pressure advance, ripple) with 2 s between them, once the toolhead
// reports a locked estimate. The main board prints one line a second.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 6

#include <cinttypes>
#include <cstdio>

#include <driver/gpio.h>
#include <driver/gptimer.h>
// IDF's gpio_ll.h trips -Wconversion in its own inline functions; the warning is off for the
// include only.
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
#include "l3_plan.hpp"
#include "l3_tables_us.hpp"

namespace {

namespace wire = can_link::wire;

constexpr int64_t LEAD_US = 60'000;           // a frame goes out this long before its first step
constexpr int64_t START_AHEAD_US = 700'000;   // the run's time zero is this far from the moment it is planned
constexpr int64_t TAIL_US = 200'000;          // after the last step, before the run is wound up
constexpr int64_t GAP_US = 2'000'000;         // between runs
constexpr uint32_t WARMUP_S = 15;             // before the first run, for the estimate to lock
constexpr uint32_t MARKER_EVERY = 100;        // steps
constexpr uint64_t MARKER_PULSE_US = 100;
constexpr uint64_t MARKER_LEAD_US = 20;
constexpr uint64_t MARKER_MIN_ALARM_US = 5;
constexpr int SPIN_LIMIT = 400;
constexpr unsigned MAX_FRAMES = 700;
constexpr unsigned MAX_MARKERS = 600;

struct Table {
    const char* name;
    const l3::Seg* seg;
    unsigned n;
    unsigned steps;
};
const Table TABLES[] = {
    {"constant", l3::CONSTANT, sizeof(l3::CONSTANT) / sizeof(l3::Seg), l3::CONSTANT_STEPS},
    {"pressure advance", l3::PRESSURE_ADVANCE, sizeof(l3::PRESSURE_ADVANCE) / sizeof(l3::Seg), l3::PRESSURE_ADVANCE_STEPS},
    {"ripple", l3::RIPPLE, sizeof(l3::RIPPLE) / sizeof(l3::Seg), l3::RIPPLE_STEPS},
};
static_assert(sizeof(l3::CONSTANT) / sizeof(l3::Seg) <= MAX_FRAMES && sizeof(l3::PRESSURE_ADVANCE) / sizeof(l3::Seg) <= MAX_FRAMES &&
                  sizeof(l3::RIPPLE) / sizeof(l3::Seg) <= MAX_FRAMES,
              "a table must fit the frame schedule");
static_assert(l3::PRESSURE_ADVANCE_STEPS / MARKER_EVERY <= MAX_MARKERS && l3::RIPPLE_STEPS / MARKER_EVERY <= MAX_MARKERS &&
                  l3::CONSTANT_STEPS / MARKER_EVERY <= MAX_MARKERS,
              "a table must fit the marker schedule");

gptimer_handle_t g_timer = nullptr;  // main time: 1 us, from zero at its start
volatile bool g_clock_ready = false;
volatile uint16_t g_sync_seq = 0;
volatile uint32_t g_syncs_sent = 0;
volatile uint32_t g_followups_sent = 0;
volatile uint32_t g_followups_rejected = 0;
volatile uint32_t g_sync_failed = 0;

// Marker schedule, written by the task before the first alarm of a run is set.
uint64_t g_marker_t[MAX_MARKERS];
volatile unsigned g_marker_n = 0;
volatile unsigned g_marker_idx = 0;
volatile bool g_edge_is_rising = true;
volatile uint64_t g_fall_target = 0;
volatile uint32_t g_marker_edges = 0;
volatile uint32_t g_marker_late = 0;
volatile uint32_t g_marker_max_late_us = 0;

struct ToolStatus {
    wire::StatusClock1 c1;
    wire::StatusClock2 c2;
    wire::StatusStep1 s1;
    wire::StatusStep2 s2;
};
ToolStatus g_tool{};
volatile int64_t g_tool_last_us = 0;

int64_t g_frame_need[MAX_FRAMES];

uint64_t mainNowUs()
{
    uint64_t v = 0;
    gptimer_get_raw_count(g_timer, &v);
    return v;
}

void IRAM_ATTR setAlarm(gptimer_handle_t timer, uint64_t at)
{
    uint64_t now = 0;
    gptimer_get_raw_count(timer, &now);
    if (at < now + MARKER_MIN_ALARM_US) {
        at = now + MARKER_MIN_ALARM_US;  // an alarm behind the counter never fires again (#60)
    }
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = at;
    alarm.reload_count = 0;
    alarm.flags.auto_reload_on_alarm = false;
    gptimer_set_alarm_action(timer, &alarm);
}

bool IRAM_ATTR onMarkerAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t*, void*)
{
    const bool rising = g_edge_is_rising;
    const uint64_t target = rising ? g_marker_t[g_marker_idx] : g_fall_target;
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
    gpio_ll_set_level(&GPIO, board::MARKER, rising ? 1U : 0U);
    if (rising) {
        g_marker_edges = g_marker_edges + 1U;
        g_fall_target = target + MARKER_PULSE_US;
        g_edge_is_rising = false;
        setAlarm(timer, g_fall_target - MARKER_LEAD_US);
    } else {
        g_edge_is_rising = true;
        g_marker_idx = g_marker_idx + 1U;
        if (g_marker_idx < g_marker_n) {
            setAlarm(timer, g_marker_t[g_marker_idx] - MARKER_LEAD_US);
        }
    }
    return false;
}

void IRAM_ATTR onTxDone(uint16_t id, bool ok)
{
    if (id != wire::raw(wire::Id::Sync)) {
        return;
    }
    uint64_t now_us = 0;
    gptimer_get_raw_count(g_timer, &now_us);  // first: this is the stamp of the SYNC
    if (!ok) {
        g_sync_failed = g_sync_failed + 1U;
        return;
    }
    wire::FollowUpPayload payload{};
    payload.sync_time_us = static_cast<uint32_t>(now_us);
    payload.seq = g_sync_seq;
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
    switch (f.id) {
    case wire::raw(wire::Id::StatusClock1): g_tool.c1 = wire::unpack<wire::StatusClock1>(f.data); break;
    case wire::raw(wire::Id::StatusClock2): g_tool.c2 = wire::unpack<wire::StatusClock2>(f.data); break;
    case wire::raw(wire::Id::StatusStep1): g_tool.s1 = wire::unpack<wire::StatusStep1>(f.data); break;
    case wire::raw(wire::Id::StatusStep2):
        g_tool.s2 = wire::unpack<wire::StatusStep2>(f.data);
        g_tool_last_us = esp_timer_get_time();
        break;
    default: break;
    }
}

// Runs on core 1: the timer's interrupt is allocated on the core that enables it.
void timerTask(void*)
{
    gptimer_config_t cfg{};
    cfg.clk_src = GPTIMER_CLK_SRC_XTAL;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1'000'000;
    cfg.intr_priority = 3;
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &g_timer));
    gptimer_event_callbacks_t cbs{};
    cbs.on_alarm = onMarkerAlarm;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(g_timer, &cbs, nullptr));
    ESP_ERROR_CHECK(gptimer_set_raw_count(g_timer, 0));
    ESP_ERROR_CHECK(gptimer_enable(g_timer));
    ESP_ERROR_CHECK(gptimer_start(g_timer));
    g_clock_ready = true;
    vTaskDelete(nullptr);
}

bool sendFrame(const Table& t, unsigned i, int64_t t0)
{
    uint8_t buf[wire::MAX_PAYLOAD];
    const l3::Seg& s = t.seg[i];
    if (s.count == 0U) {
        wire::StepAnchorPayload p{static_cast<uint32_t>(t0 + ((s.p + l3::HALF_TICK) >> l3::PHASE_FRACTION_BITS)), 0U};
        wire::pack(p, buf);
        return can_node::submit(wire::raw(wire::Id::StepAnchor), buf, sizeof(p));
    }
    wire::StepSegPayload p{s.interval, s.add, s.count};
    wire::pack(p, buf);
    return can_node::submit(wire::raw(wire::Id::StepSeg), buf, sizeof(p));
}

bool sendEnd()
{
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::StepAnchorPayload p{0U, wire::STEP_ANCHOR_END};
    wire::pack(p, buf);
    return can_node::submit(wire::raw(wire::Id::StepAnchor), buf, sizeof(p));
}

// Fill the marker schedule of a table from main time zero t0 and set the first alarm.
void armMarkers(const Table& t, int64_t t0)
{
    unsigned n = 0;
    l3::forEachStep(t.seg, t.n, [&](uint32_t step, int64_t tick) {
        if (step % MARKER_EVERY == 0U && n < MAX_MARKERS) {
            g_marker_t[n++] = static_cast<uint64_t>(t0 + tick);
        }
    });
    g_marker_idx = 0;
    g_marker_n = n;
    g_edge_is_rising = true;
    if (n > 0) {
        setAlarm(g_timer, g_marker_t[0] - MARKER_LEAD_US);
    }
}

void printLine(uint32_t elapsed_s, const char* what, unsigned frames_sent, unsigned frames)
{
    const can_node::Info info = can_node::info();
    const can_node::Counters& c = can_node::counters();
    const ToolStatus tool = g_tool;
    const int32_t age_ms = g_tool_last_us == 0 ? -1 : static_cast<int32_t>((esp_timer_get_time() - g_tool_last_us) / 1000);
    std::printf("L3A %4" PRIu32 " s %-16s frames %3u/%3u | main submitted=%" PRIu32 " rej_full=%" PRIu32 " markers=%" PRIu32 " marker_late=%" PRIu32
                " max_late=%" PRIu32 " us tec=%u rec=%u %s busoff=%" PRIu32 " | tool steps=%" PRIu32 " late=%u runs=%u anchors=%u segs=%u ring_max=%u rx_dropped=%u"
                " anchors_dropped=%u running=%d pairs=%u locked=%d skew=%+" PRId32 " ppb age=%" PRId32 " ms\n",
                elapsed_s, what, frames_sent, frames, c.submitted, c.rejected_full, g_marker_edges, g_marker_late, g_marker_max_late_us, info.tec,
                info.rec, can_node::stateName(info.state), c.bus_off_events, tool.s1.steps, tool.s1.late, tool.s1.runs, tool.s2.anchors, tool.s2.segs,
                tool.s2.ring_max, tool.s2.rx_dropped, tool.s2.anchors_dropped, (tool.s2.flags & wire::STEP_FLAG_RUNNING) != 0, tool.c1.pairs_used,
                (tool.c1.flags & wire::CLOCK_FLAG_LOCKED) != 0, tool.c1.skew_ppb, age_ms);
}

enum class Phase { Warmup, Sending, Tail, Gap, Done };

}  // namespace

namespace modes {

void runStepsCan()
{
    can_node::Hooks hooks{onRx, onTxDone};
    ESP_ERROR_CHECK(can_node::init(hooks));
    std::printf("L3a: %u tables of extruder steps over CAN at 13,000 steps/s, 1 us ticks; a frame %" PRId64 " ms ahead of its first step; the marker on GPIO %d at every %" PRIu32 "-th step.\n",
                static_cast<unsigned>(sizeof(TABLES) / sizeof(TABLES[0])), LEAD_US / 1000, static_cast<int>(board::MARKER), MARKER_EVERY);
    xTaskCreatePinnedToCore(timerTask, "timer", 4096, nullptr, 6, nullptr, 1);
    while (!g_clock_ready) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    Phase phase = Phase::Warmup;
    unsigned run = 0;
    unsigned idx = 0;      // next frame of the run
    unsigned frames = 0;
    bool end_sent = false;
    int64_t t0 = 0;
    int64_t phase_until = 0;  // main time at which Tail or Gap ends
    int64_t last_tick = 0;

    TickType_t wake = xTaskGetTickCount();
    uint32_t tick = 0;
    uint32_t seconds = 0;
    for (;;) {
        vTaskDelayUntil(&wake, 1);
        ++tick;
        const int64_t now = static_cast<int64_t>(mainNowUs());
        if (tick % can_link::L2_SYNC_PERIOD_MS == 0 && !can_node::isBusOff()) {
            g_sync_seq = static_cast<uint16_t>(g_sync_seq + 1U);
            wire::SyncPayload payload{g_sync_seq};
            uint8_t buf[wire::MAX_PAYLOAD];
            wire::pack(payload, buf);
            (void)can_node::submit(wire::raw(wire::Id::Sync), buf, sizeof(payload));
            g_syncs_sent = g_syncs_sent + 1U;
        }

        switch (phase) {
        case Phase::Warmup:
            if (seconds >= WARMUP_S && (g_tool.c1.flags & wire::CLOCK_FLAG_LOCKED) != 0U) {
                phase = Phase::Gap;
                phase_until = now;  // straight to the first run
            }
            break;
        case Phase::Gap:
            if (now >= phase_until) {
                if (run >= sizeof(TABLES) / sizeof(TABLES[0])) {
                    phase = Phase::Done;
                    std::printf("L3A DONE: %u runs sent\n", run);
                    break;
                }
                const Table& t = TABLES[run];
                frames = t.n;
                (void)l3::frameNeededTicks(t.seg, t.n, g_frame_need);
                t0 = now + START_AHEAD_US;
                idx = 0;
                end_sent = false;
                int64_t last = 0;
                l3::forEachStep(t.seg, t.n, [&](uint32_t, int64_t tk) { last = tk; });
                last_tick = last;
                armMarkers(t, t0);
                std::printf("L3A run %u (%s): %u steps, %u frames, time zero at main %" PRId64 " us\n", run + 1U, t.name, t.steps, t.n, t0);
                phase = Phase::Sending;
            }
            break;
        case Phase::Sending: {
            const Table& t = TABLES[run];
            while (idx < frames && now >= t0 + g_frame_need[idx] - LEAD_US) {
                if (!sendFrame(t, idx, t0)) {
                    break;  // the driver queue is full: try again next millisecond
                }
                ++idx;
            }
            if (idx == frames && !end_sent && sendEnd()) {
                end_sent = true;
                phase = Phase::Tail;
                phase_until = t0 + last_tick + TAIL_US;
            }
            break;
        }
        case Phase::Tail:
            if (now >= phase_until) {
                ++run;
                phase = Phase::Gap;
                phase_until = now + GAP_US;
            }
            break;
        case Phase::Done: break;
        }

        if (tick % 1000 == 0) {
            ++seconds;
            can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
            const char* what = phase == Phase::Warmup ? "warmup" : phase == Phase::Done ? "done" : run < sizeof(TABLES) / sizeof(TABLES[0]) ? TABLES[run].name : "-";
            printLine(seconds, what, idx, frames);
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runStepsCan() {}
}  // namespace modes

#endif
