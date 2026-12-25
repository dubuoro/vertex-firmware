#pragma once

// The CAN bus of the toolhead: FDCAN2 in classic mode (#75).
#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/SpscRing.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/IDriverBus.hpp"
#include "vertex/proto/Bench.hpp"

namespace vertex::platform
{

// The reception interrupt empties the controller's FIFO, which holds three frames, into a ring that
// receive() reads. An ESTOP trips the latch and cuts the extruder there, before the frame goes into
// the ring, so that neither waits for the state task and a full ring cannot lose it (state §4,
// #87). send() from an interrupt returns TxFull.
class HeaterSensor;

class CanBus final : public hal::ICanBus
{
  public:
    // After initClocks().
    // Before init(): the interrupt trips this latch on an ESTOP.
    void setEstopLatch(core::EstopLatch& latch) { estop_latch_ = &latch; }
    [[nodiscard]] core::Status init();
    [[nodiscard]] core::Status send(const hal::CanFrame& frame) override;
    [[nodiscard]] bool receive(hal::CanFrame& out) override { return received_.pop(out); }
    hal::CanBusState state() const override;
    [[nodiscard]] core::Status recover() override;

#ifdef VERTEX_BENCH
    void setDriverBus(hal::IDriverBus& bus) { driver_bus_ = &bus; }
    void setSensor(HeaterSensor& sensor) { sensor_ = &sensor; }
    void setQueueStats(proto::QueueStats& stats) { queue_stats_ = &stats; }
#endif
    // Frames received into a full ring since boot, and lost (#110). An ESTOP has acted before that.
    uint32_t droppedFrames() const override { return received_.dropped(); }
    bool takeTxTick(uint32_t& /*tick*/) override
    {
        return false;
    } // the toolhead sends no stamped frame

    // Called by the FDCAN interrupt vector, and by nothing else.
    static void onInterrupt();

  private:
    static CanBus* instance_;

    bool ready_ = false;
    core::EstopLatch* estop_latch_ = nullptr; // set before the interrupt is enabled
    // Over the 9 frames the main board may hold for a toolhead that was away, 8 queued and one on
    // the wire, which arrive faster than a pass of 1.4 ms reads them (#269).
    core::SpscRing<hal::CanFrame, 16> received_;
#ifdef VERTEX_BENCH
    friend void benchPoll();
    hal::IDriverBus* driver_bus_ = nullptr;
    proto::QueueStats* queue_stats_ = nullptr;
    HeaterSensor* sensor_ = nullptr;
#endif
};

#ifdef VERTEX_BENCH
// The bench frame of #106, taken by the interrupt and run here, from the state task's loop: an
// assertion, a stall of that many ms (one over the timeout of the watchdog resets the board), or
// the answer with the count of dropped frames (#110) or with the longest pass (#167). Does nothing
// when no frame came.
void benchPoll();
// The hotend target of `!th heat`, once for each command (#258).
bool takeBenchHeat(uint32_t& celsius);
#endif

} // namespace vertex::platform
