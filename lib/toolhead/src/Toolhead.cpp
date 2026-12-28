#include "vertex/toolhead/Toolhead.hpp"

#include "vertex/proto/Messages.hpp"
#include "vertex/proto/Tmc2209.hpp"
#include "vertex/toolhead/state_table.hpp"

namespace vertex::toolhead
{

namespace
{

constexpr uint8_t DRIVER_ADDRESS = 0;    // hardware §2
constexpr uint16_t SENSE_MILLIOHM = 110; // of the board (hardware §1)

} // namespace

namespace
{
// A sustained overrun must not fill the bus and the console with its count.
constexpr core::Ticks REPORT_PERIOD(2'000'000);    // 1 s
constexpr core::Ticks DRIVER_READ_PERIOD(200'000); // 100 ms, as on the main board
constexpr core::Ticks HEATER_PERIOD(20'000);       // 10 ms
// Single samples read an open sensor as the motors are energised (#340, ADR 0039).
constexpr uint8_t BAD_SAMPLES = 3;
constexpr core::Ticks TEMP_PERIOD(1'000'000); // 500 ms
constexpr uint8_t PID_READINGS = 10;          // the PID runs every 100 ms, on their mean
constexpr float PID_PERIOD_S = 0.1f;
constexpr uint32_t TICKS_PER_MS = 2'000;
// The hotend fan: what the heat break needs, whatever the print does.
constexpr float FAN_ON_C = 50.0f;
constexpr float FAN_OFF_C = 45.0f;
} // namespace

Toolhead::Toolhead(const ToolheadPorts& ports, const ToolheadSettings& settings)
    : ports_(ports), settings_(settings), player_(ports.step_timer, ports.latch)
{
}

core::Status Toolhead::init()
{
    // Disabled from the first instant, before anything else can fail.
    cutOutputs();
    return ports_.watchdog.start(settings_.watchdog_timeout);
}

void Toolhead::apply(core::Event event)
{
    core::TopState next = state_;
    if (transition(state_, event, next) == core::Status::Ok) {
        state_ = next;
    }
}

void Toolhead::estop(core::EstopReason reason)
{
    ports_.latch.trip(reason);
    cutOutputs();
    player_.halt();
    if (reason != core::EstopReason::Remote) {
        estop_notify_pending_ = true;
        trySendEstop();
    }
}

void Toolhead::cutOutputs()
{
    ports_.extruder.disable();
    heaterOff();
    fan_wanted_ = 0; // until the main board says it again
    fan_turning_ = false;
    ports_.part_fan.set(0);
}

// The duty of the last FAN, raised to the minimum, after a kick of full duty when it starts from
// rest.
void Toolhead::runPartFan(core::Tick now)
{
    uint8_t duty = link_ == core::LinkState::Up && !ports_.latch.tripped() ? fan_wanted_ : 0U;
    if (duty == 0) {
        fan_turning_ = false;
        ports_.part_fan.set(0);
        return;
    }
    duty = duty < fan_min_ ? fan_min_ : duty;
    if (!fan_turning_) {
        fan_turning_ = true;
        fan_kick_end_ = now + core::Ticks(fan_kick_ms_ * TICKS_PER_MS);
    }
    ports_.part_fan.set(now < fan_kick_end_ ? uint8_t{255} : duty);
}

void Toolhead::heaterOff()
{
    ports_.heater.off();
    heater_target_c_ = 0.0f;
    heater_duty_ = 0.0f;
    celsius_sum_ = 0.0f;
    celsius_count_ = 0;
    pid_.reset();
    relay_.reset();
    heater_out_.reset();
}

// A target above 0 is taken only after one of 0: a toolhead that reset and is back before the main
// board misses it is sent the old target (ADR 0031).
void Toolhead::applyHeat(const hal::CanFrame& frame)
{
    const uint8_t celsius = proto::heatCelsius(frame);
    gains_ = {proto::heatKp(frame), proto::heatKi(frame), proto::heatKd(frame)};
    if (celsius == 0) {
        heat_armed_ = true;
        heaterOff();
        return;
    }
    // Not before the handshake nor in ERROR (state §5).
    const bool may_heat = state_ == core::TopState::Idle || state_ == core::TopState::Active;
    if (!heat_armed_ || !may_heat || ports_.latch.tripped() || celsius > proto::MAX_HEAT_C) {
        return;
    }
    if (proto::heatCalibrate(frame)) {
        if (!relay_.active()) {
            relay_.start(static_cast<float>(celsius));
        }
        // One that is done stays off: HEAT repeats what was asked.
        heater_target_c_ = relay_.done() ? 0.0f : static_cast<float>(celsius);
        return;
    }
    relay_.reset();
    heater_target_c_ = static_cast<float>(celsius);
}

void Toolhead::controlHeater(uint16_t count)
{
    celsius_sum_ += thermal::celsius(count);
    if (++celsius_count_ == PID_READINGS) {
        const float celsius = celsius_sum_ / static_cast<float>(PID_READINGS);
        if (relay_.active()) {
            heater_duty_ = relay_.update(celsius, PID_PERIOD_S);
            if (relay_.done()) {
                heater_target_c_ = 0.0f;
            }
        } else {
            heater_duty_ = pid_.update(celsius, heater_target_c_, PID_PERIOD_S, gains_);
        }
        celsius_sum_ = 0.0f;
        celsius_count_ = 0;
    }
    ports_.heater.set(heater_target_c_ > 0.0f && heater_out_.step(heater_duty_));
}

// The sensor is watched whether or not the hotend heats (#258), and latched too, for the fan.
void Toolhead::watchHeater(core::Tick now)
{
    if (ports_.latch.tripped()) {
        ports_.heater.off();
    }
    if (now < next_sample_) {
        return;
    }
    next_sample_ = now + HEATER_PERIOD;
    uint16_t count = 0;
    const bool read = ports_.sensor.read(count) == core::Status::Ok;
    // With no reading that can be a temperature the hotend may be hot: the fan runs.
    const thermal::Limits limits{};
    if (!read || count <= limits.short_count || count >= limits.open_count) {
        report_sum_ = 0.0f; // no mean across a reading that is none
        report_count_ = 0;
        ports_.hotend_fan.set(255);
    } else {
        const float celsius = thermal::celsius(count);
        report_sum_ += celsius;
        ++report_count_;
        if (celsius > FAN_ON_C) {
            ports_.hotend_fan.set(255);
        } else if (celsius < FAN_OFF_C) {
            ports_.hotend_fan.set(0);
        }
    }
    if (ports_.latch.tripped()) {
        return;
    }
    thermal::Fault fault = thermal::Fault::Sensor; // a sensor that is not read is a fault
    if (read) {
        fault = protection_.sample(count, heater_target_c_, now);
    }
    if (fault == thermal::Fault::None) {
        bad_samples_ = 0;
    } else if (++bad_samples_ < BAD_SAMPLES) {
        ports_.heater.off(); // no power on a sample not trusted
        return;
    }
    switch (fault) {
    case thermal::Fault::Sensor:
        estop(core::EstopReason::ThermalSensor);
        return;
    case thermal::Fault::OverTemp:
        estop(core::EstopReason::ThermalOverTemp);
        return;
    case thermal::Fault::Runaway:
        estop(core::EstopReason::ThermalRunaway);
        return;
    case thermal::Fault::None:
        break;
    }
    controlHeater(count); // the protection took the count: it is a temperature
    if (ports_.latch.tripped()) {
        ports_.heater.off(); // an ESTOP in an interrupt, between the check and here
    }
}

void Toolhead::trySendEstop()
{
    if (ports_.can.send(proto::makeEstop(ports_.latch.reason())) == core::Status::Ok) {
        estop_notify_pending_ = false;
        estop_sent_ = true;
    }
}

// Starts the setup of the extruder driver with what the main board says and follows its enable
// line. A driver that did not take its setup stays off, and the next message tries again.
void Toolhead::applyDriver(const hal::CanFrame& frame)
{
    const uint16_t run_ma = proto::driverRunMa(frame);
    const uint16_t hold_ma = proto::driverHoldMa(frame);
    driver_wanted_ = proto::driverEnabled(frame);
    // A lost driver is set up again only once the main board has stopped for it: otherwise this
    // message would bring the extruder back into the print (#241).
    driver_lost_ = driver_lost_ && driver_wanted_;
    const bool changed = run_ma != run_ma_ || hold_ma != hold_ma_;
    if (!driver_lost_ && (changed || (!driver_ready_ && !setting_up_)) && !player_.stepping()) {
        ports_.extruder.disable();
        driver_ready_ = false;
        player_.driverReady(false);
        run_ma_ = run_ma;
        hold_ma_ = hold_ma;
        setting_up_ =
            setup_.start(DRIVER_ADDRESS, run_ma, hold_ma, SENSE_MILLIOHM) == core::Status::Ok;
    }
    applyEnable();
}

// One transfer of the setup a pass: all of it at once would hold the loop some 17 ms (#269).
void Toolhead::stepDriverSetup()
{
    if (!setting_up_) {
        return;
    }
    const core::Status status = setup_.step(ports_.driver_bus);
    if (status == core::Status::Pending) {
        return;
    }
    setting_up_ = false;
    driver_ready_ = status == core::Status::Ok;
    player_.driverReady(driver_ready_);
    driver_misses_ = 0;
    applyEnable();
}

void Toolhead::applyEnable()
{
    // With the link down nothing would time the enable out.
    if (driver_ready_ && driver_wanted_ && link_ == core::LinkState::Up &&
        !ports_.latch.tripped()) {
        ports_.extruder.enable();
        if (ports_.latch.tripped()) {
            ports_.extruder.disable(); // an ESTOP in an interrupt, between the check and here
        }
    } else {
        ports_.extruder.disable();
    }
}

// One try a pass: a silent driver must not hold the task for longer than one transfer, and the
// stream has a deadline of 20 ms. Three in a row, as on the main board, are a loss and not noise.
void Toolhead::watchDriver(core::Tick now)
{
    if (!driver_ready_ || ports_.latch.tripped() || now < next_driver_read_) {
        return;
    }
    namespace tmc = proto::tmc2209;
    uint32_t gstat = 0;
    const bool answered = tmc::readRegister(ports_.driver_bus, DRIVER_ADDRESS, tmc::REG_GSTAT,
                                            gstat) == core::Status::Ok;
    if (!answered && ++driver_misses_ < tmc::GSTAT_TRIES) {
        return; // again at the next pass
    }
    if (answered && (gstat & (tmc::GSTAT_RESET | tmc::GSTAT_DRV_ERR)) == 0) {
        driver_misses_ = 0;
        next_driver_read_ = now + DRIVER_READ_PERIOD;
        return;
    }
    ports_.extruder.disable();
    driver_ready_ = false;
    driver_lost_ = true;
    player_.driverLost();
}

void Toolhead::reportStreamStop()
{
    proto::StreamStop reason{};
    if (player_.owed(reason) &&
        ports_.can.send(proto::makeStreamStopped(reason)) == core::Status::Ok) {
        player_.reported();
    }
}

void Toolhead::reportDropped(core::Tick now)
{
    const uint32_t dropped = ports_.can.droppedFrames();
    if (dropped != reported_ && !(now < next_report_) &&
        ports_.can.send(proto::makeToolheadDropped(dropped)) == core::Status::Ok) {
        reported_ = dropped;
        next_report_ = now + REPORT_PERIOD;
    }
}

void Toolhead::handleFrame(const hal::CanFrame& frame)
{
    switch (proto::classify(frame)) {
    case proto::MessageType::Estop:
        ports_.latch.trip(core::EstopReason::Remote);
        cutOutputs();
        player_.halt();
        break;
    case proto::MessageType::MainBoot:
        // Back within the silence the link allows, a restart is seen by this alone (ADR 0029).
        if (heater_target_c_ > 0.0f && !ports_.latch.tripped()) {
            estop(core::EstopReason::LinkLost);
        }
        break;
    case proto::MessageType::Reset:
        // Only a latched ESTOP leaves by a reset, and the reset is this command (ADR 0012).
        if (state_ == core::TopState::Estop) {
            ports_.reset.reset();
        }
        break;
    case proto::MessageType::BootRequest:
        if (mayEnterBootloader(state_)) {
            cutOutputs();
            player_.halt();
            ports_.bootloader.enter();
        }
        break;
    case proto::MessageType::Sync: {
        last_sync_ = ports_.clock.now();
        link_ = core::LinkState::Up;
        // The reception is the board's stamp, whole again: it is a little before now.
        const uint32_t ago = static_cast<uint32_t>(last_sync_.count()) - frame.rx_tick;
        sync_at_ = core::Tick(last_sync_.count() - ago);
        sync_seq_ = proto::syncSeq(frame);
        sync_waits_ = true;
        break;
    }
    case proto::MessageType::FollowUp:
        if (sync_waits_ && proto::followUpSeq(frame) == sync_seq_) {
            clock_map_.add(sync_at_, proto::followUpTick(frame));
            paired_at_ = sync_at_;
            sync_waits_ = false;
        }
        break;
    case proto::MessageType::HelloMain: {
        const bool same = proto::helloVersion(frame) == settings_.firmware_version;
        if (state_ == core::TopState::Init) {
            mismatched_ = !same;
            apply(same ? core::Event::InitOk : core::Event::InitFail);
        } else if (state_ == core::TopState::Error && mismatched_ && same) {
            // The cause is gone: the main board now runs this build (#178).
            apply(core::Event::Clear);
        }
        // The answer carries this build's identifier whether or not it matches, so the main board
        // can tell a mismatch from silence, and the state the hello has just left it in (#98).
        (void)ports_.can.send(
            proto::makeHelloToolhead(settings_.firmware_version, state_, synced()));
        break;
    }
    case proto::MessageType::Driver:
        applyDriver(frame);
        break;
    case proto::MessageType::Heat:
        applyHeat(frame);
        break;
    case proto::MessageType::Fan:
        fan_wanted_ = proto::fanDuty(frame);
        fan_min_ = proto::fanMinDuty(frame);
        fan_kick_ms_ = proto::fanKickMs(frame);
        break;
    case proto::MessageType::Resume:
    case proto::MessageType::StepAnchor:
    case proto::MessageType::StepSegment:
    case proto::MessageType::StepBeat:
        if (!ports_.latch.tripped()) {
            player_.frame(frame, clock_map_, ports_.clock.now());
        }
        break;
    default:
        break;
    }
}

// Latched or not: a hotend stays hot after a stop. With no reading there is no frame.
void Toolhead::reportTemp(core::Tick now)
{
    if (now < next_temp_) {
        return;
    }
    next_temp_ = now + TEMP_PERIOD;
    // The mean of the period, so that the value shown moves less than one reading (#280).
    const uint16_t readings = report_count_;
    const float celsius = readings > 0 ? report_sum_ / static_cast<float>(readings) : 0.0f;
    report_sum_ = 0.0f;
    report_count_ = 0;
    if (state_ == core::TopState::Init || mismatched_ || readings == 0) {
        return;
    }
    const float duty = heater_target_c_ > 0.0f ? heater_duty_ : 0.0f;
    // A frame not taken is left to the next period.
    (void)ports_.can.send(proto::makeTemp(celsius, static_cast<uint8_t>(duty * 255.0f + 0.5f)));
    if (relay_.done()) {
        const thermal::PidGains found = relay_.gains();
        (void)ports_.can.send(proto::makePidResult(found.kp, found.ki, found.kd));
    }
}

void Toolhead::poll()
{
    ports_.watchdog.feed();
    // Read at every pass, whatever the state: a clock that extends a narrow counter loses a wrap
    // that nobody read.
    const core::Tick now = ports_.clock.now();
    if (ports_.can.state() == hal::CanBusState::BusOff) {
        // The frame on the wire at a bus-off is lost without a report: a stop already handed to
        // the controller is owed again.
        estop_notify_pending_ = estop_notify_pending_ || estop_sent_;
        if (driver_lost_) {
            player_.driverLost();
        }
        (void)ports_.can.recover();
    }
    hal::CanFrame frame;
    while (ports_.can.receive(frame)) {
        handleFrame(frame);
    }
    // A SYNC handled in this pass is later than `now`, which must not be subtracted from it.
    if (link_ == core::LinkState::Up && last_sync_ < now &&
        !(now - last_sync_ < HEATER_LINK_TIMEOUT)) {
        link_ = core::LinkState::Down;
        ports_.extruder.disable();
        fan_wanted_ = 0;
        clock_map_ = {}; // whatever comes back may count from another zero
        sync_waits_ = false;
    }
    const core::HeaterState heater =
        heater_target_c_ > 0.0f ? core::HeaterState::Heating : core::HeaterState::Off;
    // A SYNC of this pass is later than `now`: the link is up and the time down is not read.
    if (!ports_.latch.tripped() && link_ == core::LinkState::Down &&
        mustCutHeater(heater, link_, now - last_sync_, HEATER_LINK_TIMEOUT)) {
        estop(core::EstopReason::LinkLost);
    }
    // A map with no new pair drifts unseen: after ten periods it is dropped and locks again.
    if (paired_at_ < now && !(now - paired_at_ < MAP_AGE)) {
        clock_map_ = {};
    }
    if (ports_.latch.tripped() && state_ != core::TopState::Estop) {
        cutOutputs();
        player_.halt();
        apply(core::Event::Estop);
        if (ports_.latch.reason() != core::EstopReason::Remote && !estop_sent_) {
            estop_notify_pending_ = true;
        }
    }
    if (estop_notify_pending_) {
        trySendEstop();
    }
    watchDriver(now);
    stepDriverSetup();
    watchHeater(now);
    runPartFan(now);
    reportStreamStop();
    reportDropped(now);
    reportTemp(now);
}

} // namespace vertex::toolhead
