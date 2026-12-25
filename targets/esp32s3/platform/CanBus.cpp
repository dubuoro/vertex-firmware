#include "CanBus.hpp"

#include "freertos/task.h"

#include "Platform.hpp"
#include "StepOutput.hpp"
#include "vertex/core/assertion.hpp"
#include "vertex/proto/Messages.hpp"
#ifdef VERTEX_BENCH
#    include "vertex/proto/Bench.hpp"
#endif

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
#ifdef VERTEX_BENCH
    // The node receives its own frames, so that the bench can send an ESTOP into the receive
    // interrupt (#106). Every frame of this board comes back to it: MainBoard ignores all but its
    // own ESTOP, which only repeats the stop it has just sent.
    config.flags.enable_loopback = 1;
#endif

    twai_event_callbacks_t callbacks{};
    callbacks.on_rx_done = onReceive;
    callbacks.on_tx_done = onSent;
    callbacks.on_state_change = onStateChange;

    twai_node_handle_t node = nullptr;
    const bool ok = twai_new_node_onchip(&config, &node) == ESP_OK &&
                    twai_node_register_event_callbacks(node, &callbacks, this) == ESP_OK &&
                    twai_node_enable(node) == ESP_OK;
    if (!ok) {
        return core::Status::IoError;
    }
    // Only a node that works: the driver logs a bad handle, here with the interrupts masked.
    node_ = node;
    return core::Status::Ok;
}

void CanBus::setEstopTargets(core::EstopLatch& latch, StepOutput& steps)
{
    estop_latch_ = &latch;
    estop_steps_ = &steps;
}

core::Status CanBus::send(const hal::CanFrame& frame)
{
    VERTEX_ASSERT(frame.dlc <= 8);
    if (node_ == nullptr) {
        return core::Status::BusOff;
    }
    if (xPortInIsrContext()) {
        return core::Status::TxFull;
    }
    core::Status status = core::Status::TxFull;
    portENTER_CRITICAL(&lock_);
    // The core is read here, where the task can no longer move to the other one.
    const bool own_core = xPortGetCoreID() == core_;
    if (own_core && state() == hal::CanBusState::BusOff) {
        status = core::Status::BusOff;
    } else if (own_core && !window_.full()) {
        const uint32_t index = window_.next();
        Slot& slot = slots_[index];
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
            // Under the lock, so before its transmit-done. A tick of an older frame is no longer
            // of use, and this slot may have held the last one asked for, lost at a bus-off.
            if (frame.stamp_tx) {
                stamp_slot_ = index;
                stamped_ = false;
            } else if (stamp_slot_ == index) {
                stamp_slot_ = QUEUE_DEPTH;
            }
        }
    }
    portEXIT_CRITICAL(&lock_);
    return status;
}

core::Status CanBus::sendAfterHalt(const hal::CanFrame& frame)
{
    VERTEX_ASSERT(frame.dlc <= 8);
    if (node_ == nullptr) {
        return core::Status::BusOff;
    }
    halt_slot_.data = frame.data;
    halt_slot_.frame = {};
    halt_slot_.frame.header.id = frame.id;
    halt_slot_.frame.header.dlc = frame.dlc;
    halt_slot_.frame.buffer = halt_slot_.data.data();
    halt_slot_.frame.buffer_len = frame.dlc;
    // shortcut: a bus-off controller is not recovered from here (recover() belongs to core_), and a
    // frame queued behind one whose interrupt the assertion blocks never leaves. The toolhead's own
    // loss of SYNC covers both once it can heat.
    return twai_node_transmit(node_, &halt_slot_.frame, 0) == ESP_OK ? core::Status::Ok
                                                                     : core::Status::TxFull;
}

hal::CanBusState CanBus::state() const
{
    twai_node_status_t status{};
    if (node_ == nullptr || twai_node_get_info(node_, &status, nullptr) != ESP_OK) {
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
    if (node_ == nullptr) {
        return core::Status::IoError;
    }
    if (xPortInIsrContext()) {
        return core::Status::Rejected;
    }
    core::Status result = core::Status::Ok;
    portENTER_CRITICAL(&lock_);
    twai_node_status_t status{};
    if (xPortGetCoreID() != core_) {
        result = core::Status::Rejected;
    } else if (twai_node_get_info(node_, &status, nullptr) != ESP_OK) {
        result = core::Status::IoError;
    } else if (status.state == TWAI_ERROR_BUS_OFF && !recovering_) {
        // The frame on the wire at the bus-off may get no report; only the queued ones are sent
        // after the recovery (esp_twai_onchip.c, IDF 6.0.1).
        window_.keep(QUEUE_DEPTH - status.tx_queue_remaining);
        stamped_ = false; // a tick from before the bus-off is not to be sent
        if (twai_node_recover(node_) == ESP_OK) {
            recovering_ = true;
        } else {
            result = core::Status::IoError;
        }
    }
    portEXIT_CRITICAL(&lock_);
    return result;
}

bool CanBus::takeTxTick(uint32_t& tick)
{
    portENTER_CRITICAL(&lock_);
    const bool had = stamped_;
    stamped_ = false;
    if (had) {
        tick = tx_tick_;
    }
    portEXIT_CRITICAL(&lock_);
    return had;
}

// An ESTOP trips the latch and aborts the step stream here, before the frame goes into the ring:
// neither waits for the state task, and a full ring cannot lose it (state §4, #87).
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
        CanBus& bus = *static_cast<CanBus*>(context);
#ifdef VERTEX_BENCH
        if (proto::isBenchReply(received)) {
            bus.bench_reply_ = proto::benchReplyValue(received);
            bus.bench_reply_valid_ = true;
            return false; // not a message of the link
        }
        if (proto::isBootloaderReply(received)) {
            bus.boot_uuid_ = proto::bootloaderUuid(received);
            bus.boot_reply_valid_ = true;
            // And on to the ring: it is the answer the update of the toolhead waits for.
        }
#endif
        if (proto::isEstop(received) && bus.estop_latch_ != nullptr) {
            bus.estop_latch_->trip(core::EstopReason::Remote);
            platform::bedHeaterOffNow();
            bus.estop_steps_->abort();
        }
        (void)bus.received_.push(received);
    }
    return false;
}

bool CanBus::onSent(twai_node_handle_t, const twai_tx_done_event_data_t* event, void* context)
{
    CanBus& bus = *static_cast<CanBus*>(context);
    for (uint32_t i = 0; i < QUEUE_DEPTH; ++i) {
        if (event->done_tx_frame == &bus.slots_[i].frame) {
            bus.window_.complete(i);
            // The callback also comes for a frame given up, which left at no time.
            portENTER_CRITICAL_ISR(&bus.lock_);
            if (i == bus.stamp_slot_ && event->is_tx_success && bus.clock_ != nullptr) {
                bus.tx_tick_ = bus.clock_->isrTick();
                bus.stamped_ = true;
            }
            portEXIT_CRITICAL_ISR(&bus.lock_);
        }
    }
    return false;
}

bool CanBus::onStateChange(twai_node_handle_t,
                           [[maybe_unused]] const twai_state_change_event_data_t* event,
                           void* context)
{
#ifdef VERTEX_BENCH
    if (event->new_sta == TWAI_ERROR_BUS_OFF) {
        CanBus& bus = *static_cast<CanBus*>(context);
        bus.bus_offs_ = bus.bus_offs_ + 1U;
    }
#endif
    // Whatever the new state, a recovery that was asked for is over: a node that is bus-off again
    // needs another.
    static_cast<CanBus*>(context)->recovering_ = false;
    return false;
}

} // namespace vertex::platform
