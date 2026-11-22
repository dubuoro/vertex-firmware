// Fail-safe, main board (issue #26). Throwaway. THE BED HEATER IS PHYSICALLY DISCONNECTED: GPIO 38 only
// drives a pin that the analyser reads. DRIVER_ENABLE is driven low (armed) and then high (safe); no
// motor needs to be connected.
//
// A cycle of FS_CYCLE_SYNCS SYNC periods (100 ms), counted by the main board, and the toolhead follows it
// from the SYNC sequence number:
//   FS_MAIN_ESTOP_SEQ   the main board raises an e-stop: marker, ENABLE high and the gate low at once,
//                       then the e-stop frame (identifier 0x000). The analyser reads the toolhead's
//                       heater pin falling after the marker.
//   FS_SILENCE_SEQ      no frame at all for FS_SILENCE_SYNCS periods; the last SYNC before it is marked by a
//                       short pulse. The toolhead cuts its heater FS_HEATER_LINK_TIMEOUT_MS after it.
//   FS_TOOL_ESTOP_SEQ   the toolhead raises its own e-stop and sends the frame: this board, in the receive
//                       interrupt, raises the marker, ENABLE and the gate. The analyser reads the delay from
//                       the toolhead's heater pin falling to this board's outputs.
// A raised e-stop is undone by the test after FS_REARM_MS so that the cycle goes on; the product stays in
// ESTOP until a reset (state §5). The marker is GPIO 2, ENABLE GPIO 8, the gate GPIO 38.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 8

#include <cinttypes>
#include <cstdio>

#include <driver/gpio.h>
// IDF's gpio_ll.h trips -Wconversion in its own inline functions; not this spike's code, so the warning is
// off for the include only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>
#pragma GCC diagnostic pop
#include <esp_attr.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board.hpp"
#include "can_link_wire.hpp"
#include "can_node.hpp"

namespace {

namespace wire = can_link::wire;

constexpr gpio_num_t BED_GATE = GPIO_NUM_38;  // external MOSFET gate, no pull-down on the built board (hardware.md)

volatile bool g_in_estop = false;
volatile int64_t g_estop_us = 0;
volatile uint32_t g_estop_rx = 0;
volatile uint32_t g_estop_tx = 0;
volatile uint32_t g_estop_tx_failed = 0;
volatile uint32_t g_syncs_sent = 0;
volatile uint16_t g_seq = 0;
volatile wire::StatusFs g_tool{};
volatile int64_t g_tool_us = 0;

void armOutputs()
{
    gpio_ll_set_level(&GPIO, board::MARKER, 0);
    gpio_ll_set_level(&GPIO, BED_GATE, 1);
    gpio_ll_set_level(&GPIO, board::DRIVER_ENABLE, 0);
    g_in_estop = false;
}

// The marker first, so that it is the earliest edge, then the outputs go safe.
void IRAM_ATTR safeOutputs()
{
    gpio_ll_set_level(&GPIO, board::MARKER, 1);
    gpio_ll_set_level(&GPIO, board::DRIVER_ENABLE, 1);
    gpio_ll_set_level(&GPIO, BED_GATE, 0);
    g_estop_us = esp_timer_get_time();
    g_in_estop = true;
}

// TWAI interrupt.
void IRAM_ATTR onRx(const can_node::RxFrame& f)
{
    if (f.id == wire::raw(wire::Id::Estop) && f.dlc == sizeof(wire::EstopPayload)) {
        if (!g_in_estop) {
            safeOutputs();
        }
        g_estop_rx = g_estop_rx + 1U;
    } else if (f.id == wire::raw(wire::Id::StatusFs) && f.dlc == 8) {
        uint8_t buf[wire::MAX_PAYLOAD];
        for (int i = 0; i < 8; ++i) {
            buf[i] = f.data[i];
        }
        const wire::StatusFs s = wire::unpack<wire::StatusFs>(buf);
        g_tool.estop_rx = s.estop_rx;
        g_tool.cuts_estop = s.cuts_estop;
        g_tool.cuts_timeout = s.cuts_timeout;
        g_tool.heater_on = s.heater_on;
        g_tool.estop_tx = s.estop_tx;
        g_tool_us = esp_timer_get_time();
    }
}

void sendSync()
{
    wire::SyncPayload p{g_seq};
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(p, buf);
    if (can_node::submit(wire::raw(wire::Id::Sync), buf, sizeof(p))) {
        g_syncs_sent = g_syncs_sent + 1U;
    }
}

void mainEstop()
{
    safeOutputs();
    wire::EstopPayload p{static_cast<uint8_t>(wire::EstopReason::Test), static_cast<uint8_t>(wire::EstopSource::Main)};
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(p, buf);
    if (can_node::submit(wire::raw(wire::Id::Estop), buf, sizeof(p))) {
        g_estop_tx = g_estop_tx + 1U;
    } else {
        g_estop_tx_failed = g_estop_tx_failed + 1U;
    }
}

void printLine(uint32_t seconds)
{
    const can_node::Info info = can_node::info();
    const can_node::Counters& c = can_node::counters();
    const wire::StatusFs t = {g_tool.estop_rx, g_tool.cuts_estop, g_tool.cuts_timeout, g_tool.heater_on, g_tool.estop_tx};
    const int32_t age_ms = g_tool_us == 0 ? -1 : static_cast<int32_t>((esp_timer_get_time() - g_tool_us) / 1000);
    std::printf("FS %4" PRIu32 " s | main seq=%u sync=%" PRIu32 " estop_tx=%" PRIu32 " (failed %" PRIu32 ") estop_rx=%" PRIu32
                " in_estop=%d tec=%u rec=%u %s busoff=%" PRIu32 " | tool estop_rx=%u cuts_estop=%u cuts_timeout=%u heater=%u estop_tx=%u age=%" PRId32 " ms\n",
                seconds, static_cast<unsigned>(g_seq), g_syncs_sent, g_estop_tx, g_estop_tx_failed, g_estop_rx, g_in_estop ? 1 : 0, info.tec,
                info.rec, can_node::stateName(info.state), c.bus_off_events, t.estop_rx, t.cuts_estop, t.cuts_timeout, t.heater_on, t.estop_tx,
                age_ms);
}

}  // namespace

namespace modes {

void runFailsafe()
{
    gpio_set_direction(BED_GATE, GPIO_MODE_OUTPUT);
    armOutputs();
    can_node::Hooks hooks{onRx, nullptr};
    ESP_ERROR_CHECK(can_node::init(hooks));
    std::printf("fail-safe (#26): cycle of %u SYNCs, main e-stop at %u, silence at %u for %u, toolhead e-stop at %u; heater link timeout %u ms. "
                "marker GPIO %d, DRIVER_ENABLE GPIO %d, gate GPIO %d.\n",
                static_cast<unsigned>(can_link::FS_CYCLE_SYNCS), static_cast<unsigned>(can_link::FS_MAIN_ESTOP_SEQ),
                static_cast<unsigned>(can_link::FS_SILENCE_SEQ), static_cast<unsigned>(can_link::FS_SILENCE_SYNCS),
                static_cast<unsigned>(can_link::FS_TOOL_ESTOP_SEQ), static_cast<unsigned>(can_link::FS_HEATER_LINK_TIMEOUT_MS),
                static_cast<int>(board::MARKER), static_cast<int>(board::DRIVER_ENABLE), static_cast<int>(BED_GATE));

    TickType_t wake = xTaskGetTickCount();
    uint32_t tick = 0;
    uint32_t seconds = 0;
    for (;;) {
        vTaskDelayUntil(&wake, 1);
        ++tick;
        if (g_in_estop && esp_timer_get_time() - g_estop_us >= static_cast<int64_t>(can_link::FS_REARM_MS) * 1000) {
            armOutputs();
        }
        if (tick % 100 == 0 && !can_node::isBusOff()) {
            g_seq = static_cast<uint16_t>(g_seq + 1U);
            const uint16_t cycle = static_cast<uint16_t>(g_seq % can_link::FS_CYCLE_SYNCS);
            const bool silent = cycle >= can_link::FS_SILENCE_SEQ && cycle < can_link::FS_SILENCE_SEQ + can_link::FS_SILENCE_SYNCS;
            if (!silent) {
                sendSync();
                // The last SYNC before the silence is marked by a short pulse.
                if (cycle == can_link::FS_SILENCE_SEQ - 1U && !g_in_estop) {
                    gpio_ll_set_level(&GPIO, board::MARKER, 1);
                    esp_rom_delay_us(50);
                    gpio_ll_set_level(&GPIO, board::MARKER, 0);
                }
            }
            if (cycle == can_link::FS_MAIN_ESTOP_SEQ && !g_in_estop) {
                mainEstop();
            }
        }
        if (tick % 1000 == 0) {
            ++seconds;
            can_node::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
            printLine(seconds);
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runFailsafe() {}
}  // namespace modes

#endif
