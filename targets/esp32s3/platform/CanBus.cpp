#include "CanBus.hpp"

#include "freertos/task.h"

#include "vertex/core/assertion.hpp"

namespace vertex::platform
{

namespace
{

// CAN_TX and CAN_RX, to the SN65HVD230 module (hardware §1.1).
constexpr gpio_num_t TX_PIN = GPIO_NUM_14;
constexpr gpio_num_t RX_PIN = GPIO_NUM_21;
constexpr uint32_t BITRATE = 1000000;
// The sample point of the link spike, which ran at this bit rate with the toolhead (#19).
constexpr uint16_t SAMPLE_POINT_PERMILL = 850;

} // namespace

core::Status CanBus::init()
{
    core_ = xPortGetCoreID();
    twai_onchip_node_config_t config{};
    config.io_cfg.tx = TX_PIN;
    config.io_cfg.rx = RX_PIN;
    config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
    config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
    config.bit_timing.bitrate = BITRATE;
    config.bit_timing.sp_permill = SAMPLE_POINT_PERMILL;
    // A frame that failed is sent again until it succeeds: none is dropped in silence.
    config.fail_retry_cnt = -1;
    config.tx_queue_depth = QUEUE_DEPTH;

    twai_event_callbacks_t callbacks{};
    callbacks.on_rx_done = onReceive;
    callbacks.on_tx_done = onSent;
    callbacks.on_state_change = onStateChange;

    const bool ok = twai_new_node_onchip(&config, &node_) == ESP_OK &&
                    twai_node_register_event_callbacks(node_, &callbacks, this) == ESP_OK &&
                    twai_node_enable(node_) == ESP_OK;
    return ok ? core::Status::Ok : core::Status::IoError;
}

bool CanBus::onOwnCore() const
{
    return !xPortInIsrContext() && xPortGetCoreID() == core_;
}

core::Status CanBus::send(const hal::CanFrame& frame)
{
    VERTEX_ASSERT(frame.dlc <= 8);
    if (!onOwnCore()) {
        return core::Status::TxFull;
    }
    core::Status status = core::Status::TxFull;
    portENTER_CRITICAL(&lock_);
    if (state() == hal::CanBusState::BusOff) {
        status = core::Status::BusOff;
    } else if (!window_.full()) {
        Slot& slot = slots_[window_.next()];
        slot.data = frame.data;
        slot.frame = {};
        slot.frame.header.id = frame.id;
        slot.frame.header.dlc = frame.dlc;
        slot.frame.buffer = slot.data.data();
        slot.frame.buffer_len = frame.dlc;
        // No wait: the queue of the driver holds everything the window admits.
        if (twai_node_transmit(node_, &slot.frame, 0) == ESP_OK) {
            window_.submit();
            status = core::Status::Ok;
        }
    }
    portEXIT_CRITICAL(&lock_);
    return status;
}

hal::CanBusState CanBus::state() const
{
    twai_node_status_t status{};
    if (twai_node_get_info(node_, &status, nullptr) != ESP_OK) {
        return hal::CanBusState::BusOff; // no controller, no bus
    }
    switch (status.state) {
    case TWAI_ERROR_BUS_OFF:
        return hal::CanBusState::BusOff;
    case TWAI_ERROR_PASSIVE:
        return hal::CanBusState::Passive;
    default:
        return hal::CanBusState::Active;
    }
}

core::Status CanBus::recover()
{
    if (!onOwnCore()) {
        return core::Status::Rejected;
    }
    core::Status result = core::Status::Ok;
    portENTER_CRITICAL(&lock_);
    twai_node_status_t status{};
    if (twai_node_get_info(node_, &status, nullptr) != ESP_OK) {
        result = core::Status::IoError;
    } else if (status.state == TWAI_ERROR_BUS_OFF && !recovering_) {
        // The frame on the wire at the bus-off may get no report; only the queued ones are sent
        // after the recovery (esp_twai_onchip.c, IDF 6.0.1).
        window_.keep(QUEUE_DEPTH - status.tx_queue_remaining);
        if (twai_node_recover(node_) == ESP_OK) {
            recovering_ = true;
        } else {
            result = core::Status::IoError;
        }
    }
    portEXIT_CRITICAL(&lock_);
    return result;
}

bool CanBus::onReceive(twai_node_handle_t node, const twai_rx_done_event_data_t*, void* context)
{
    hal::CanFrame received;
    twai_frame_t frame{};
    frame.buffer = received.data.data();
    frame.buffer_len = received.data.size();
    // Extended and remote frames are none of the link's, and a dlc above 8 is not in the contract.
    if (twai_node_receive_from_isr(node, &frame) == ESP_OK && !frame.header.ide &&
        !frame.header.rtr && frame.header.dlc <= 8) {
        received.id = frame.header.id;
        received.dlc = static_cast<uint8_t>(frame.header.dlc);
        (void)static_cast<CanBus*>(context)->received_.push(received);
    }
    return false;
}

bool CanBus::onSent(twai_node_handle_t, const twai_tx_done_event_data_t* event, void* context)
{
    CanBus& bus = *static_cast<CanBus*>(context);
    for (uint32_t i = 0; i < QUEUE_DEPTH; ++i) {
        if (event->done_tx_frame == &bus.slots_[i].frame) {
            bus.window_.complete(i);
        }
    }
    return false;
}

bool CanBus::onStateChange(twai_node_handle_t, const twai_state_change_event_data_t*, void* context)
{
    // Whatever the new state, a recovery that was asked for is over: a node that is bus-off again
    // needs another.
    static_cast<CanBus*>(context)->recovering_ = false;
    return false;
}

} // namespace vertex::platform
