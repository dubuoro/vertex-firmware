// L4 loss, main board (issue #19, question 4, criterion 4). Throwaway.
//
// The toolhead acts alone (CLAUDE.md rule 3): this board only produces the scripted traffic.
// Per cycle:
//   A  RUN frames every L4_RUN_PERIOD_MS for L4_RUN_S. The last one commands L4_BATCH_BEFORE_LOSS
//      pulses, more than the toolhead's timeout lets it play; GPIO 2 rises when that frame's
//      transmit-done interrupt fires, which is the moment the toolhead's timeout starts.
//   B  nothing sent for L4_SILENCE_S. The toolhead stops its pulse train by itself and latches.
//   C  RUN frames again for L4_NO_RESUME_S, no resume. The toolhead must stay stopped.
//   D  an explicit RESUME frame. The next cycle's A shows the train running again.
// Before the first cycle one RESUME takes the toolhead out of its power-up latch.
//
// The analyser measures the stop latency (GPIO 2 rise to the last pulse on PA13) and checks that
// no pulse appears in B or C. The toolhead's own counters are printed once per second.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 4

#include <cinttypes>
#include <cstdio>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board.hpp"
#include "can_link_wire.hpp"
#include "can_node.hpp"

namespace {

namespace wire = can_link::wire;

struct ToolLoss {
    wire::StatusLoss1 l1;
    wire::StatusLoss2 l2;
    wire::StatusLoss3 l3;
    uint32_t sets;
    int64_t last_us;
};
ToolLoss g_tool{};
volatile bool g_arm_marker = false;
volatile int64_t g_marker_us = 0;
uint32_t g_run_seq = 0;
uint32_t g_runs_sent = 0;
uint32_t g_runs_rejected = 0;

void IRAM_ATTR onTxDone(uint16_t id, bool ok)
{
    // outstanding() already excludes this frame: zero means nothing else is queued behind it.
    if (ok && g_arm_marker && id == wire::raw(wire::Id::Run) && can_node::outstanding() == 0) {
        gpio_set_level(board::MARKER, 1);
        g_marker_us = esp_timer_get_time();
        g_arm_marker = false;
    }
}

void IRAM_ATTR onRx(const can_node::RxFrame& f)
{
    if (f.dlc != 8) {
        return;
    }
    switch (f.id) {
    case wire::raw(wire::Id::StatusLoss1): g_tool.l1 = wire::unpack<wire::StatusLoss1>(f.data); break;
    case wire::raw(wire::Id::StatusLoss2): g_tool.l2 = wire::unpack<wire::StatusLoss2>(f.data); break;
    case wire::raw(wire::Id::StatusLoss3):
        g_tool.l3 = wire::unpack<wire::StatusLoss3>(f.data);
        g_tool.sets = g_tool.sets + 1U;
        g_tool.last_us = esp_timer_get_time();
        break;
    default: break;
    }
}

void sendRun(uint16_t pulses)
{
    wire::RunPayload payload{};
    payload.seq = g_run_seq;
    payload.pulses = pulses;
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(payload, buf);
    if (can_node::submit(wire::raw(wire::Id::Run), buf, sizeof(payload))) {
        ++g_run_seq;
        ++g_runs_sent;
    } else {
        ++g_runs_rejected;
    }
}

void sendResume()
{
    wire::ResumePayload payload{};
    payload.seq = g_run_seq;
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(payload, buf);
    if (!can_node::submit(wire::raw(wire::Id::Resume), buf, sizeof(payload))) {
        std::printf("L4 WARNING: the resume frame was not accepted by the driver\n");
    }
}

void printLine(uint32_t cycle, const char* phase, uint32_t second)
{
    const can_node::Info info = can_node::info();
    const ToolLoss t = g_tool;
    const int32_t age_ms = t.last_us == 0 ? -1 : static_cast<int32_t>((esp_timer_get_time() - t.last_us) / 1000);
    std::printf("L4 cycle %" PRIu32 "/%" PRIu32 " %-9s %2" PRIu32 " s | main runs=%" PRIu32 " rejected=%" PRIu32 " tec=%u rec=%u %s | tool stops=%u resumes=%u ignored_runs=%u latched=%d pulsing=%d"
                " pulses=%" PRIu32 " runs_rx=%" PRIu32 " last_stop_gap=%" PRIu32 " us discarded=%" PRIu32 " age=%" PRId32 " ms\n",
                cycle, can_link::L4_CYCLES, phase, second, g_runs_sent, g_runs_rejected, info.tec, info.rec, can_node::stateName(info.state), t.l1.stop_count,
                t.l1.resume_count, t.l1.ignored_runs, (t.l1.flags & wire::LOSS_FLAG_LATCHED) != 0, (t.l1.flags & wire::LOSS_FLAG_PULSING) != 0,
                t.l2.pulses_emitted, t.l2.runs_received, t.l3.last_stop_gap_us, t.l3.pulses_discarded, age_ms);
}

// Frames every L4_RUN_PERIOD_MS for `seconds`; with `last_is_batch` the final frame is the large
// batch that arms the marker, and the loop waits for its transmit-done.
void runFrames(uint32_t cycle, const char* phase, uint32_t seconds, bool last_is_batch)
{
    TickType_t wake = xTaskGetTickCount();
    const uint32_t ticks = seconds * 1000U;
    for (uint32_t tick = 1; tick <= ticks; ++tick) {
        vTaskDelayUntil(&wake, 1);
        if (tick % can_link::L4_RUN_PERIOD_MS == 0) {
            if (last_is_batch && tick == ticks) {
                g_arm_marker = true;
                sendRun(can_link::L4_BATCH_BEFORE_LOSS);
            } else {
                sendRun(can_link::L4_PULSES_PER_RUN);
            }
        }
        if (tick % 1000 == 0) {
            can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
            printLine(cycle, phase, tick / 1000U);
        }
    }
    if (last_is_batch) {
        // Give the last frame time to complete; the marker rises in its transmit-done interrupt.
        vTaskDelay(pdMS_TO_TICKS(5));
        if (g_arm_marker) {
            std::printf("L4 WARNING: the last run frame did not complete; the marker did not rise\n");
            g_arm_marker = false;
        }
    }
}

void silence(uint32_t cycle, uint32_t seconds)
{
    for (uint32_t s = 1; s <= seconds; ++s) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        printLine(cycle, "silence", s);
    }
}

}  // namespace

namespace modes {

void runLoss()
{
    can_node::Hooks hooks{onRx, onTxDone};
    ESP_ERROR_CHECK(can_node::init(hooks));
    std::printf("L4 loss: %" PRIu32 " cycles of run %" PRIu32 " s / silence %" PRIu32 " s / frames without resume %" PRIu32 " s / resume. Run frame every %" PRIu32
                " ms, toolhead timeout %" PRIu32 " ms, criterion as proposed: stop within %" PRIu32 " ms.\n",
                can_link::L4_CYCLES, can_link::L4_RUN_S, can_link::L4_SILENCE_S, can_link::L4_NO_RESUME_S, can_link::L4_RUN_PERIOD_MS,
                can_link::L4_TIMEOUT_MS, can_link::CRIT4_STOP_WITHIN_MS);
    std::printf("L4 marker GPIO %d rises when the last run frame of phase A has been sent and falls when frames resume in phase C.\n",
                static_cast<int>(board::MARKER));
    vTaskDelay(pdMS_TO_TICKS(1500));  // let the toolhead's first status arrive

    // No delay after a RESUME: it arms the toolhead's 20 ms timeout, so the first run frame (5 ms
    // later) must follow at once. A 100 ms wait latched the toolhead again before any pulse (L4 bench run).
    sendResume();  // out of the power-up latch
    for (uint32_t cycle = 1; cycle <= can_link::L4_CYCLES; ++cycle) {
        std::printf("L4 cycle %" PRIu32 " phase A: run frames\n", cycle);
        runFrames(cycle, "run", can_link::L4_RUN_S, true);
        std::printf("L4 cycle %" PRIu32 " phase B: silence (marker high since the last frame)\n", cycle);
        silence(cycle, can_link::L4_SILENCE_S);
        gpio_set_level(board::MARKER, 0);
        std::printf("L4 cycle %" PRIu32 " phase C: frames again, no resume (the toolhead must stay stopped)\n", cycle);
        runFrames(cycle, "no-resume", can_link::L4_NO_RESUME_S, false);
        std::printf("L4 cycle %" PRIu32 " phase D: resume\n", cycle);
        sendResume();
    }
    std::printf("L4 closing run so the last resume is visible\n");
    runFrames(can_link::L4_CYCLES, "final-run", 2, false);
    vTaskDelay(pdMS_TO_TICKS(1500));
    printLine(can_link::L4_CYCLES, "done", 0);
    std::printf("L4 DONE: expect on the toolhead stops=%" PRIu32 " (one per cycle) plus one for the end of this script, resumes=%" PRIu32
                " (one initial plus one per cycle). Frames stop now; the toolhead will latch once more.\n",
                can_link::L4_CYCLES, can_link::L4_CYCLES + 1U);
    for (;;) {
        can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        vTaskDelay(pdMS_TO_TICKS(1000));
        printLine(can_link::L4_CYCLES, "idle", 0);
    }
}

}  // namespace modes

#else

namespace modes {
void runLoss() {}
}  // namespace modes

#endif
