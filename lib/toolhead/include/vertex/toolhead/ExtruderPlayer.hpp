#pragma once

#include <atomic>
#include <cstdint>

#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/SpscRing.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/IStepTimer.hpp"
#include "vertex/proto/Bench.hpp"
#include "vertex/proto/ClockEstimator.hpp"
#include "vertex/proto/Messages.hpp"
#include "vertex/proto/StepSegments.hpp"

namespace vertex::toolhead
{

// The extruder stream on the toolhead (extrusion §2, §4). The state task queues what the frames
// say; the timer's interrupt takes from the queue, and the state task only while no step is armed.
class ExtruderPlayer final : public hal::IStepClient
{
  public:
    static constexpr uint32_t QUEUE = 32;
    static constexpr uint32_t DEADLINE = 40'000; // ticks, 20 ms (extrusion §4)
    static constexpr uint32_t LATE = 200;        // ticks, 100 us: past that a step is not made

    ExtruderPlayer(hal::IStepTimer& timer, const core::EstopLatch& latch)
        : timer_(timer), latch_(latch)
    {
        timer_.attach(*this);
    }

    // State context: a frame of the stream, with the map in force.
    void frame(const hal::CanFrame& f, const proto::ClockEstimator& map, core::Tick now);
    // Stop with no report: an e-stop or a reset, which are reported already.
    void halt() { stop(); }
    // A stop the main board has not been told of.
    bool owed(proto::StreamStop& reason) const;
    void reported() { report_.store(0); }
    // State context: whether the driver is set up. Without it a stream is refused.
    void driverReady(bool ready) { driver_ready_ = ready; }
    // The driver was lost after its setup: a stop to report, whether or not a stream was running.
    void driverLost();
    // Whether a step is armed.
    bool stepping() const { return armed_.load(); }

    // State context: read and cleared by the bench.
    proto::QueueStats& queueStats() { return stats_; }

    // Interrupt context.
    bool mayStep() const override { return !stopped_.load(); }
    bool nextStep(uint32_t now, hal::StepAt& out) override;
    void deadline() override { fail(proto::StreamStop::Deadline); }

  private:
    struct Entry
    {
        uint64_t anchor = 0; // local tick
        proto::Segment segment;
        bool is_anchor = false;
    };

    void arm(uint32_t now);
    void stop();
    void fail(proto::StreamStop reason);

    hal::IStepTimer& timer_;
    const core::EstopLatch& latch_;
    core::SpscRing<Entry, QUEUE> queue_;
    proto::Replay replay_;
    proto::QueueStats stats_;
    bool reverse_ = false;
    bool driver_ready_ = false;
    std::atomic<bool> stopped_{true}; // only a RESUME accepts the stream
    std::atomic<bool> armed_{false};
    std::atomic<uint8_t> report_{0}; // a proto::StreamStop, or 0
};

} // namespace vertex::toolhead
