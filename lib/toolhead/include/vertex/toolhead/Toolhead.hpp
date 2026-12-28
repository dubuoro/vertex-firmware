#pragma once

#include <cstdint>

#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/State.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/IBootloader.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/IDriverBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/IFan.hpp"
#include "vertex/hal/IHeater.hpp"
#include "vertex/hal/IHeaterSensor.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"
#include "vertex/proto/ClockEstimator.hpp"
#include "vertex/proto/Tmc2209.hpp"
#include "vertex/thermal/HeaterControl.hpp"
#include "vertex/thermal/HeaterProtection.hpp"
#include "vertex/toolhead/ExtruderPlayer.hpp"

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
    hal::IStepTimer& step_timer;
    hal::IDriverBus& driver_bus; // the UART of the extruder driver
    hal::IHeaterSensor& sensor;  // the thermistor of the hotend
    hal::IHeater& heater;
    hal::IFan& part_fan;
    hal::IFan& hotend_fan;
};

struct ToolheadSettings
{
    uint32_t firmware_version; // the identifier of this build, compared at the handshake
    core::Ticks watchdog_timeout;
};

// The composition root of the toolhead (state §5, link): the machine of `state_table.hpp`, the
// handshake, the link facet and the e-stop path. It protects itself alone (CLAUDE.md rule 3): it
// needs nothing of the main board to cut the extruder driver or the heater. The target of the
// hotend and its gains come in HEAT (ADR 0031).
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
    // Whether the map of the main board's clock is locked (time §3).
    bool synced() const { return clock_map_.locked(); }
    proto::QueueStats& queueStats() { return player_.queueStats(); }
    const proto::ClockEstimator& clockEstimate() const { return clock_map_; }

  private:
    void apply(core::Event event);
    void handleFrame(const hal::CanFrame& frame);
    void trySendEstop();
    void applyDriver(const hal::CanFrame& frame);
    void stepDriverSetup();
    void applyEnable();
    void watchDriver(core::Tick now);
    void watchHeater(core::Tick now);
    void applyHeat(const hal::CanFrame& frame);
    void controlHeater(uint16_t count);
    void heaterOff(); // the target, the output and the state of the control
    void runPartFan(core::Tick now);
    void cutOutputs(); // the extruder driver, the heater and the part cooler
    void reportStreamStop();
    void reportDropped(core::Tick now);
    void reportTemp(core::Tick now);

    ToolheadPorts ports_;
    ToolheadSettings settings_;
    ExtruderPlayer player_;
    thermal::HeaterProtection protection_{thermal::Limits{}};
    uint8_t bad_samples_ = 0; // in a row
    float heater_target_c_ = 0.0f;
    bool heat_armed_ = false; // a target of 0 has arrived since this start
    thermal::PidGains gains_{};
    thermal::Pid pid_;
    thermal::Relay relay_; // of a calibration (#263); its result until a target of 0
    thermal::DutyAccumulator heater_out_;
    float heater_duty_ = 0.0f;
    float celsius_sum_ = 0.0f; // of the readings since the last period of the PID
    uint8_t celsius_count_ = 0;
    core::Tick next_sample_{};
    float report_sum_ = 0.0f; // of the readings since the last TEMP period
    uint16_t report_count_ = 0;
    core::Tick next_temp_{};
    uint8_t fan_wanted_ = 0; // of the last FAN, and its two values of the configuration
    uint8_t fan_min_ = 0;
    uint16_t fan_kick_ms_ = 0;
    bool fan_turning_ = false;
    core::Tick fan_kick_end_{};
    core::TopState state_ = core::TopState::Init;
    core::LinkState link_ = core::LinkState::Down;
    core::Tick last_sync_{};
    proto::ClockEstimator clock_map_;
    core::Tick sync_at_{}; // the reception of the SYNC that waits for its FOLLOW_UP
    uint8_t sync_seq_ = 0;
    bool sync_waits_ = false;
    core::Tick paired_at_{};   // of the last pair the map took
    core::Tick next_report_{}; // of the dropped frames
    uint32_t reported_ = 0;    // the count the controller last took
    bool mismatched_ = false;  // ERROR for another build, which a hello of this one clears
    bool estop_notify_pending_ = false;
    bool estop_sent_ = false;
    proto::tmc2209::Setup setup_;
    bool setting_up_ = false;    // one transfer of the setup at each pass
    bool driver_wanted_ = false; // the enable of the last DRIVER
    bool driver_ready_ = false;  // set up with the currents below
    uint16_t run_ma_ = 0;
    uint16_t hold_ma_ = 0;
    bool driver_lost_ = false; // until the main board has its drivers off
    core::Tick next_driver_read_{};
    uint32_t driver_misses_ = 0; // reads of GSTAT in a row with no good reply
};

} // namespace vertex::toolhead
