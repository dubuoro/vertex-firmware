#include "can_node.hpp"

#include <cinttypes>
#include <cstdio>
#include <cstring>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_timer.h>
#include <esp_twai.h>
#include <esp_twai_onchip.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board.hpp"
#include "can_link_config.hpp"

namespace can_node {
namespace {

constexpr uint32_t SLOTS = 16;
static_assert(SLOTS > QUEUE_DEPTH + 1, "a slot must be free again before the ring wraps onto it");

struct TxSlot {
    twai_frame_t frame;
    uint8_t data[8];
};

TxSlot g_slots[SLOTS];
uint32_t g_next_slot = 0;
twai_node_handle_t g_node = nullptr;
Hooks g_hooks{};
Counters g_counters{};
volatile bool g_bus_off = false;
bool g_bus_off_reported = false;
portMUX_TYPE g_submit_lock = portMUX_INITIALIZER_UNLOCKED;

// Shared by the task path (inside the critical section) and the interrupt path.
bool IRAM_ATTR submitLocked(uint16_t id, const uint8_t* data, uint8_t dlc)
{
    if (g_bus_off) {
        g_counters.rejected_busoff = g_counters.rejected_busoff + 1U;
        return false;
    }
    if (outstanding() >= QUEUE_DEPTH) {
        g_counters.rejected_full = g_counters.rejected_full + 1U;
        return false;
    }
    TxSlot& slot = g_slots[g_next_slot % SLOTS];
    std::memset(&slot.frame, 0, sizeof(slot.frame));
    std::memcpy(slot.data, data, dlc);
    slot.frame.header.id = id;
    slot.frame.header.dlc = dlc;
    slot.frame.buffer = slot.data;
    slot.frame.buffer_len = dlc;
    // Timeout 0: never block here, this may be an interrupt.
    if (twai_node_transmit(g_node, &slot.frame, 0) != ESP_OK) {
        g_counters.rejected_driver = g_counters.rejected_driver + 1U;
        return false;
    }
    ++g_next_slot;
    g_counters.submitted = g_counters.submitted + 1U;
    return true;
}

bool IRAM_ATTR onTxDone(twai_node_handle_t, const twai_tx_done_event_data_t* event, void*)
{
    const uint16_t id = static_cast<uint16_t>(event->done_tx_frame->header.id);
    if (event->is_tx_success) {
        g_counters.done_ok = g_counters.done_ok + 1U;
    } else {
        g_counters.done_fail = g_counters.done_fail + 1U;
    }
    if (g_hooks.on_tx_done != nullptr) {
        g_hooks.on_tx_done(id, event->is_tx_success);
    }
    return false;
}

bool IRAM_ATTR onRxDone(twai_node_handle_t node, const twai_rx_done_event_data_t*, void*)
{
    RxFrame rx{};
    twai_frame_t frame{};
    frame.buffer = rx.data;
    frame.buffer_len = sizeof(rx.data);
    if (twai_node_receive_from_isr(node, &frame) == ESP_OK && g_hooks.on_rx != nullptr) {
        rx.id = static_cast<uint16_t>(frame.header.id);
        rx.dlc = static_cast<uint8_t>(frame.header.dlc);
        g_hooks.on_rx(rx);
    }
    return false;
}

bool IRAM_ATTR onStateChange(twai_node_handle_t, const twai_state_change_event_data_t* event, void*)
{
    if (event->new_sta == TWAI_ERROR_BUS_OFF) {
        g_bus_off = true;
        g_counters.bus_off_events = g_counters.bus_off_events + 1U;
        g_counters.last_bus_off_us = esp_timer_get_time();
    } else if (event->old_sta == TWAI_ERROR_BUS_OFF) {
        g_bus_off = false;
    }
    return false;
}

}  // namespace

esp_err_t init(const Hooks& hooks)
{
    g_hooks = hooks;
    twai_onchip_node_config_t cfg{};
    cfg.io_cfg.tx = board::CAN_TX;
    cfg.io_cfg.rx = board::CAN_RX;
    cfg.io_cfg.quanta_clk_out = GPIO_NUM_NC;
    cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
    cfg.bit_timing.bitrate = can_link::BITRATE_BPS;
    // 80 MHz APB source, 1 Mbit/s: the driver finds 20 time quanta per bit (prescaler 4) and
    // with 850 permill puts the sample point at 17 of 20 quanta (85%): tseg1 = 16 (propagation 4
    // plus 12), tseg2 = 3 (esp_twai.c, twai_node_timing_calc_param). Read from the source; the
    // registers are not read back, and the sample point on the wire is not measured.
    cfg.bit_timing.sp_permill = 850;
    // Standard CAN: the controller retransmits a frame that failed until it succeeds. A frame
    // is never dropped silently by the controller; trouble shows in the error counters.
    cfg.fail_retry_cnt = -1;
    cfg.tx_queue_depth = QUEUE_DEPTH;
    // No self-test and no loopback: this spike runs against a real transceiver and a real
    // acknowledging node. RX must be wired to the transceiver (or jumpered to TX), because the
    // controller reads its own bits back (hardware.md 1.3, #17).
    cfg.flags.enable_self_test = 0;
    cfg.flags.enable_loopback = 0;
    esp_err_t err = twai_new_node_onchip(&cfg, &g_node);
    if (err != ESP_OK) {
        return err;
    }
    twai_event_callbacks_t cbs{};
    cbs.on_tx_done = onTxDone;
    cbs.on_rx_done = onRxDone;
    cbs.on_state_change = onStateChange;
    err = twai_node_register_event_callbacks(g_node, &cbs, nullptr);
    if (err != ESP_OK) {
        return err;
    }
    return twai_node_enable(g_node);
}

bool submit(uint16_t id, const uint8_t* data, uint8_t dlc)
{
    portENTER_CRITICAL(&g_submit_lock);
    const bool ok = submitLocked(id, data, dlc);
    portEXIT_CRITICAL(&g_submit_lock);
    return ok;
}

bool submitFromIsr(uint16_t id, const uint8_t* data, uint8_t dlc)
{
    return submitLocked(id, data, dlc);
}

uint32_t outstanding()
{
    return g_counters.submitted - g_counters.done_ok - g_counters.done_fail - g_counters.lost_in_busoff;
}

bool isBusOff()
{
    return g_bus_off;
}

Info info()
{
    twai_node_status_t status{};
    twai_node_record_t record{};
    Info out{};
    if (twai_node_get_info(g_node, &status, &record) == ESP_OK) {
        out.state = status.state;
        out.tec = status.tx_error_count;
        out.rec = status.rx_error_count;
        out.bus_errors = record.bus_err_num;
    }
    return out;
}

const Counters& counters()
{
    return g_counters;
}

bool serviceBusOff(uint32_t delay_ms)
{
    if (!g_bus_off) {
        g_bus_off_reported = false;
        return false;
    }
    if (!g_bus_off_reported) {
        g_bus_off_reported = true;
        // Integer milliseconds: the repository allows no double, not even in a print.
        std::printf("BUSOFF main board node went bus-off at t=%" PRId64 " ms (event %" PRIu32 "); recovery in %" PRIu32 " ms\n",
                    g_counters.last_bus_off_us / 1000, g_counters.bus_off_events, delay_ms);
    }
    vTaskDelay(pdMS_TO_TICKS(delay_ms));
    // A frame that was on the wire when the node went bus-off is dequeued by the driver and gets
    // no transmit-done (the driver restarts only what is still in its queue, see
    // esp_twai_onchip.c, the BUS_OFF to ACTIVE branch). Left alone it counts as outstanding for
    // ever, and after QUEUE_DEPTH of them every submit is refused as "full" (#51). The node is
    // stopped here and the critical section masks the interrupt, so nothing moves meanwhile.
    portENTER_CRITICAL(&g_submit_lock);
    twai_node_status_t status{};
    if (twai_node_get_info(g_node, &status, nullptr) == ESP_OK) {
        const uint32_t queued = QUEUE_DEPTH - static_cast<uint32_t>(status.tx_queue_remaining);
        const uint32_t out = outstanding();
        if (out > queued) {
            g_counters.lost_in_busoff = g_counters.lost_in_busoff + (out - queued);
        }
    }
    portEXIT_CRITICAL(&g_submit_lock);
    const esp_err_t err = twai_node_recover(g_node);
    if (err != ESP_OK) {
        std::printf("BUSOFF recovery call failed: %s\n", esp_err_to_name(err));
        return false;
    }
    g_counters.bus_off_recoveries = g_counters.bus_off_recoveries + 1U;
    std::printf("BUSOFF recovery started at t=%" PRId64 " ms (recovery %" PRIu32 "); node stays off the bus until 128 x 11 recessive bits are seen\n",
                esp_timer_get_time() / 1000, g_counters.bus_off_recoveries);
    // Reported again if it goes bus-off again after this recovery.
    g_bus_off_reported = false;
    return true;
}

const char* stateName(twai_error_state_t state)
{
    switch (state) {
    case TWAI_ERROR_ACTIVE: return "ACTIVE";
    case TWAI_ERROR_WARNING: return "WARNING";
    case TWAI_ERROR_PASSIVE: return "PASSIVE";
    case TWAI_ERROR_BUS_OFF: return "BUS-OFF";
    }
    return "?";
}

}  // namespace can_node
