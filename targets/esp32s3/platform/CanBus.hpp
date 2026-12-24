#pragma once

// The CAN bus of the main board, the TWAI controller on ESP-IDF (#74).
#include <array>
#include <cstdint>

// IDF's twai_types.h trips -Wconversion in two inline functions; off for these includes only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#pragma GCC diagnostic pop
#include "freertos/FreeRTOS.h"

#include "Platform.hpp"
#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/RamCode.hpp"
#include "vertex/core/SpscRing.hpp"
#include "vertex/core/TxWindow.hpp"
#include "vertex/hal/ICanBus.hpp"

namespace vertex::platform
{

class StepOutput;

// The controller's interrupt runs on the core that calls init(), core 0 (resources §2), and every
// other call is made from a task on that core. send() from an interrupt or from the other core
// returns TxFull: queueing a frame beside the transmit-done interrupt trips an assertion in the
// driver of IDF 6.0.1 (phase 0 report, #17), and only masking that interrupt prevents it.
class CanBus final : public hal::ICanBus
{
  public:
    [[nodiscard]] core::Status init();
    // Before init(): the receive interrupt trips the latch and aborts the steps on an ESTOP.
    void setEstopTargets(core::EstopLatch& latch, StepOutput& steps);
    [[nodiscard]] core::Status send(const hal::CanFrame& frame) override;
    [[nodiscard]] bool receive(hal::CanFrame& out) override { return received_.pop(out); }
    hal::CanBusState state() const override;
    // Frames received into a full ring since boot, and lost (#88). An ESTOP has acted before that.
    uint32_t droppedFrames() const override { return received_.dropped(); }
    [[nodiscard]] bool takeTxTick(uint32_t& tick) override;
    // Before init(): the tick of a transmit-done is read from here (time §3).
    void setClock(const TickSource& clock) { clock_ = &clock; }
    [[nodiscard]] core::Status recover() override;
    // For the halt notifier alone, from the other core, once the state task no longer sends
    // (core::HaltNotice). Once it returns Ok it is not called again: the driver keeps the frame.
    [[nodiscard]] core::Status sendAfterHalt(const hal::CanFrame& frame);
#ifdef VERTEX_BENCH
    // The answer of the toolhead to `!th rx` (#110), kept out of the ring by the receive interrupt.
    void clearBenchReply() { bench_reply_valid_ = false; }
    bool benchReply(uint32_t& value) const
    {
        value = bench_reply_;
        return bench_reply_valid_;
    }
    uint32_t busOffs() const { return bus_offs_; }
    void clearBootReply() { boot_reply_valid_ = false; }
    bool bootReply(uint64_t& uuid) const
    {
        const bool valid = boot_reply_valid_; // read first: written after the value
        uuid = boot_uuid_;
        return valid;
    }
#endif

  private:
    core::EstopLatch* estop_latch_ = nullptr; // set before the interrupt can run
    StepOutput* estop_steps_ = nullptr;
    static constexpr uint32_t QUEUE_DEPTH = 8;

    // The driver keeps a pointer to a frame until it has sent it.
    struct Slot
    {
        twai_frame_t frame;
        std::array<uint8_t, 8> data;
    };

    // The callbacks inline all they can (flatten): what is emitted out of line lands in flash,
    // where an interrupt with the cache off cannot run it.
    // ISR-SAFE
    VERTEX_RAM_CODE __attribute__((flatten)) static bool
    onReceive(twai_node_handle_t node, const twai_rx_done_event_data_t* event, void* context);
    // ISR-SAFE
    VERTEX_RAM_CODE __attribute__((flatten)) static bool
    onSent(twai_node_handle_t node, const twai_tx_done_event_data_t* event, void* context);
    // ISR-SAFE
    VERTEX_RAM_CODE static bool onStateChange(twai_node_handle_t node,
                                              const twai_state_change_event_data_t* event,
                                              void* context);

    twai_node_handle_t node_ = nullptr;
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    std::array<Slot, QUEUE_DEPTH> slots_{};
    Slot halt_slot_{}; // outside the window: onSent() ignores it
    core::TxWindow<QUEUE_DEPTH> window_;
    core::SpscRing<hal::CanFrame, 32> received_;
    BaseType_t core_ = 0;
    volatile bool recovering_ = false;
    const TickSource* clock_ = nullptr;
    uint32_t tx_tick_ = 0; // under lock_, as the two below
    bool stamped_ = false;
    uint32_t stamp_slot_ = QUEUE_DEPTH; // of the last frame sent with stamp_tx; none at the depth
#ifdef VERTEX_BENCH
    volatile uint32_t bench_reply_ = 0;
    volatile bool bench_reply_valid_ = false; // written after the value
    volatile uint64_t boot_uuid_ = 0;
    volatile bool boot_reply_valid_ = false; // written after the value
    volatile uint32_t bus_offs_ = 0;
#endif
};

} // namespace vertex::platform
