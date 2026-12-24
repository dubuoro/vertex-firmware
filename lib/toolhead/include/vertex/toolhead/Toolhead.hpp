#pragma once

#include <cstdint>

#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/State.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/IBootloader.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"

namespace vertex::toolhead
{

struct ToolheadPorts
{
    const hal::ITickSource& clock;
    hal::ICanBus& can;
    hal::IDriverEnable& extruder;
    hal::IWatchdog& watchdog;
    hal::IBoardReset& reset;
    hal::IBootloader& bootloader;
    core::EstopLatch& latch;
};

struct ToolheadSettings
{
    uint32_t firmware_version; // the identifier of this build, compared at the handshake
    core::Ticks watchdog_timeout;
};

// The composition root of the toolhead (state §5, link): the machine of `state_table.hpp`, the
// handshake, the link facet and the e-stop path. It protects itself alone (CLAUDE.md rule 3): it
// needs nothing of the main board to cut the extruder driver. There is no heater here until
// phase 7, so the cut on a silent link has nothing to cut and is not implemented.
class Toolhead
{
  public:
    Toolhead(const ToolheadPorts& ports, const ToolheadSettings& settings);

    [[nodiscard]] core::Status init();
    // One pass of the state task: the watchdog, the frames received, the link, the latch.
    void poll();
    // Local e-stop: latch, cut the driver, tell the main board.
    void estop(core::EstopReason reason);

    core::TopState state() const { return state_; }
    core::LinkState link() const { return link_; }

  private:
    void apply(core::Event event);
    void handleFrame(const hal::CanFrame& frame);
    void trySendEstop();
    void reportDropped(core::Tick now);

    ToolheadPorts ports_;
    ToolheadSettings settings_;
    core::TopState state_ = core::TopState::Init;
    core::LinkState link_ = core::LinkState::Down;
    core::Tick last_sync_{};
    core::Tick next_report_{}; // of the dropped frames
    uint32_t reported_ = 0;    // the count the controller last took
    bool mismatched_ = false;  // ERROR for another build, which a hello of this one clears
    bool estop_notify_pending_ = false;
    bool estop_sent_ = false;
};

} // namespace vertex::toolhead
