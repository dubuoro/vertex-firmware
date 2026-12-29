#include "vertex/app/MainBoard.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <initializer_list>

#include "vertex/app/config_validation.hpp"
#include "vertex/app/fixed_text.hpp"
#include "vertex/app/job_text.hpp"
#include "vertex/app/state_table.hpp"
#include "vertex/proto/Messages.hpp"
#include "vertex/proto/Tmc2209.hpp"
#include "vertex/storage/MachineConfigBlob.hpp"

namespace vertex::app
{

namespace
{

constexpr size_t LINE_CAPACITY = 96;

const char* updateText(UpdateError error)
{
    switch (error) {
    case UpdateError::NoBootloader:
        return "!! update: no bootloader";
    case UpdateError::NoReply:
        return "!! update: no reply, power cycle the toolhead if it repeats";
    case UpdateError::Refused:
        return "!! update: refused";
    case UpdateError::Layout:
        return "!! update: layout";
    case UpdateError::Verify:
        return "!! update: verify";
    case UpdateError::Stopped:
        return "!! update: stopped";
    case UpdateError::None:
        break;
    }
    return "!! update";
}

// For the answer to leave the console before the reset.
constexpr core::Ticks RESET_DELAY{200'000}; // 100 ms

} // namespace

MainBoard::MainBoard(const MainBoardPorts& ports, const MainBoardSettings& settings)
    : ports_(ports), settings_(settings), bed_(ports.bed_sensor, ports.bed_heater, ports.latch),
      update_(ports.can, ports.clock), reply_(&ports.console), held_by_(&ports.console),
      job_(ports.job_file)
{
}

void MainBoard::apply(core::Event event)
{
    core::TopState next = state_;
    if (transition(state_, event, next) == core::Status::Ok) {
        state_ = next;
    }
}

core::Status MainBoard::init()
{
    // Disabled before anything can fail: the drivers are off from the first instant.
    ports_.drivers.disable();
    const core::Status watchdog = ports_.watchdog.start(settings_.watchdog_timeout);
    if (watchdog != core::Status::Ok) {
        apply(core::Event::InitFail);
        return watchdog;
    }
    storage::BlobBytes a{};
    storage::BlobBytes b{};
    core::Status status = ports_.store.read(0, a.data(), a.size());
    if (status == core::Status::Ok) {
        status = ports_.store.read(1, b.data(), b.size());
    }
    if (status == core::Status::Ok) {
        status = storage::chooseCopy(a, b, config_, sequence_, copy_);
    }
    if (status == core::Status::Ok) {
        status = validate(config_);
    }
    if (status != core::Status::Ok) {
        apply(core::Event::InitFail);
        return status;
    }
    // The drivers start in the microstep their pins give (X 1/8, Y 1/32, Z 1/64 on the board),
    // which is not the one the steps per millimetre of the configuration assume: nothing moves
    // before each is set to 1/16 and its current. The enable line stays off until a move.
    // The toolhead sets its driver up out of sight of this board: a current that its sense
    // resistor, the same as here, cannot give is refused now and not at the first extrusion. The
    // hold current is at most the run current.
    if (proto::tmc2209::currentSteps(config_.extruder_run_current_ma,
                                     settings_.driver_sense_milliohm) >
        proto::tmc2209::MAX_CURRENT_STEPS) {
        apply(core::Event::InitFail);
        return core::Status::CurrentRange;
    }
    status = configureDrivers();
    if (status != core::Status::Ok) {
        apply(core::Event::InitFail);
        return status;
    }
    ports_.motion.init(config_, ports_.extrusion);
    loadMesh();
    bed_.configure(config_.bed, config_.bed_max_temp_c);
    config_ok_ = true;
    return core::Status::Ok;
}

core::Status MainBoard::configureDrivers()
{
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const core::Status status = proto::tmc2209::configure(
            ports_.driver_bus, axis, config_.axes[axis].run_current_ma,
            config_.axes[axis].hold_current_ma, settings_.driver_sense_milliohm);
        if (status != core::Status::Ok) {
            driverLost(); // half set up is not set up
            return status;
        }
    }
    driver_lost_ = false;
    return core::Status::Ok;
}

// A driver back from a lost supply holds its motor at its reset current, up to full scale: none
// stays energised until all are set up again (#155).
void MainBoard::driverLost()
{
    if (heating_ || calibrating_) {
        dropHeatTargets(); // the sender of the line that waits stops, nobody is left to print
    }
    if (calibrating_) {
        held_by_->writeLine("!! calibration stopped");
    }
    dropHeld();
    ports_.drivers.disable();
    facets_.homed_mask = 0;
    driver_lost_ = true;
}

// A driver that lost power moves its axis by another microstep: no position is kept past it. It
// blocks on the UART: the state task may, the motion path never does (#133).
core::Status MainBoard::checkDrivers()
{
    // A loss with GSTAT clear, noise or a failed setup, stays a loss until M998 sets them up.
    if (driver_lost_) {
        return core::Status::DriverReset;
    }
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const core::Status status = proto::tmc2209::checkPowered(ports_.driver_bus, axis);
        if (status != core::Status::Ok) {
            driverLost();
            return status;
        }
    }
    return core::Status::Ok;
}

void MainBoard::estop(core::EstopReason reason)
{
    ports_.latch.trip(reason);
    stopOutput();
    ports_.drivers.disable();
    ports_.bed_heater.off(); // the target is dropped, and said, by poll()
    if (reason != core::EstopReason::Remote) {
        estop_notify_pending_ = true;
        trySendEstop();
    }
}

void MainBoard::trySendEstop()
{
    if (ports_.can.send(proto::makeEstop(ports_.latch.reason())) == core::Status::Ok) {
        estop_notify_pending_ = false;
        estop_sent_ = true;
    }
}

void MainBoard::handleFrame(const hal::CanFrame& frame)
{
    // The bootloader answers on identifiers of its own, and the application is not there.
    if (update_.active() && proto::classify(frame) != proto::MessageType::Estop) {
        update_.receive(frame);
        return;
    }
    switch (proto::classify(frame)) {
    case proto::MessageType::Estop: {
        // The other board stopped: the same hardware effects, and no frame back.
        const auto reason = static_cast<core::EstopReason>(frame.data[0]);
        // A bench image receives its own frames: the reason already latched here is not news.
        const bool own = ports_.latch.tripped() && ports_.latch.reason() == reason;
        ports_.latch.trip(core::EstopReason::Remote);
        stopOutput();
        ports_.drivers.disable();
        if (!own) {
            reportThermalStop(reason);
        }
        break;
    }
    case proto::MessageType::HelloToolhead:
        // Whatever the state of this board; another build is no state to report.
        if (proto::helloVersion(frame) == settings_.firmware_version) {
            toolhead_known_ = true;
            toolhead_state_ = proto::helloState(frame);
            // A map that was locked and is not: the toolhead restarted, or lost the pairs.
            if (toolhead_synced_ && !proto::helloSynced(frame)) {
                dropHeatTargets();
            }
            toolhead_synced_ = proto::helloSynced(frame);
            heard_ = ports_.clock.now();
            if (link_ == core::LinkState::Down && state_ != core::TopState::Init) {
                link_ = core::LinkState::Up;
                if (lost_said_) {
                    lost_said_ = false;
                    notify("toolhead link up");
                }
            }
        }
        if (state_ == core::TopState::Init && config_ok_ && hello_sent_) {
            if (proto::helloVersion(frame) == settings_.firmware_version) {
                apply(core::Event::InitOk);
                link_ = core::LinkState::Up;
                next_send_ = ports_.clock.now();
            } else {
                apply(core::Event::InitFail);
            }
        }
        break;
    case proto::MessageType::Temp:
        hotend_read_c_ = proto::tempCelsius(frame);
        hotend_duty_ = proto::tempDuty(frame);
        hotend_reported_ = true;
        hotend_read_at_ = ports_.clock.now();
        break;
    case proto::MessageType::PidResult:
        // Only of the calibration under way, and only the first.
        if (calibrating_ && calibrating_heater_ == HOTEND && !hotend_found_) {
            hotend_result_ = {proto::pidResultGain(frame, 0), proto::pidResultGain(frame, 1),
                              proto::pidResultGain(frame, 2)};
            hotend_found_ = true;
        }
        break;
    case proto::MessageType::StreamStopped:
        stopForStream(proto::streamStopOf(frame));
        break;
    case proto::MessageType::ToolheadDropped:
        reportToolheadDrops(proto::droppedCount(frame));
        break;
    default:
        break;
    }
}

// Written backwards from the end: the layer has no printf.
void MainBoard::reportToolheadDrops(uint32_t dropped)
{
    constexpr char PREFIX[] = "toolhead can rx dropped ";
    char text[sizeof PREFIX + 10]; // and the digits of a uint32_t
    char* at = text + sizeof text - 1;
    *at = '\0';
    do {
        *--at = static_cast<char>('0' + dropped % 10U);
        dropped /= 10U;
    } while (dropped != 0);
    at -= sizeof PREFIX - 1;
    std::memcpy(at, PREFIX, sizeof PREFIX - 1);
    notify(at);
}

// The toolhead answers each hello, so its silence is the loss of the cable, of its power or of its
// loop. Said only where the hello is sent: elsewhere nothing was asked.
void MainBoard::watchLink()
{
    if (link_ != core::LinkState::Up || ports_.clock.now() - heard_ < proto::LINK_TIMEOUT) {
        return;
    }
    link_ = core::LinkState::Down;
    toolhead_known_ = false; // what it last said is no state to act on
    toolhead_synced_ = false;
    if ((state_ == core::TopState::Idle || state_ == core::TopState::Active) && !updating()) {
        lost_said_ = true;
        notify("toolhead link lost");
    }
}

core::Status MainBoard::toolheadStatus() const
{
    if (link_ != core::LinkState::Up) {
        return core::Status::ToolheadLinkDown;
    }
    if (toolhead_state_ == core::TopState::Estop) {
        return core::Status::ToolheadEstop;
    }
    return toolhead_state_ == core::TopState::Error ? core::Status::ToolheadError
                                                    : core::Status::Ok;
}

// The toolhead stopped the extruder by itself: a print that goes on would have none (extrusion §4).
void MainBoard::stopForStream(proto::StreamStop reason)
{
    if (ports_.latch.tripped()) {
        return; // the stop is why, or has made the report of no use
    }
    if (driver_lost_ && reason == proto::StreamStop::Deadline) {
        return; // the move was dropped for the driver, which was said: the stream just ceased
    }
    // As a lost driver of this board (safety §2): no e-stop, and at rest too (#241).
    if (reason == proto::StreamStop::DriverLost) {
        driverLost();
        if (state_ == core::TopState::Active) {
            endMove(); // a probing at rest too
        }
        notify("!! toolhead driver lost");
        return;
    }
    const char* text = "!! toolhead stopped the extruder: deadline";
    switch (reason) {
    case proto::StreamStop::Deadline:
    case proto::StreamStop::DriverLost: // handled above
        break;
    case proto::StreamStop::LateStep:
        text = "!! toolhead stopped the extruder: late step";
        break;
    case proto::StreamStop::QueueFull:
        text = "!! toolhead stopped the extruder: queue full";
        break;
    case proto::StreamStop::MapNotLocked:
        text = "!! toolhead stopped the extruder: not synced";
        break;
    case proto::StreamStop::NoDriver:
        text = "!! toolhead stopped the extruder: no driver";
        break;
    }
    if (underway() && extruding_) {
        notify(text);
        estop(core::EstopReason::LinkLost);
    } else {
        notify(text + 3); // no error: nothing was stopped
    }
}

// A move without its toolhead is of no use: a stop, not a pause, since a toolhead with its heater
// on latches by itself and would end the pause anyway (ADR 0023).
void MainBoard::stopForToolhead()
{
    const core::Status gone = toolheadStatus();
    if (!underway() || ports_.latch.tripped()) {
        return;
    }
    if (gone == core::Status::Ok) {
        // It can no longer place the steps of E in time, and the lines that follow would be
        // refused one by one with the print going on (#237).
        if (extruding_ && !toolheadSynced()) {
            notify("toolhead not synced");
            estop(core::EstopReason::LinkLost);
        }
        return;
    }
    if (gone == core::Status::ToolheadLinkDown) {
        estop(core::EstopReason::LinkLost); // said by watchLink
        return;
    }
    notify(gone == core::Status::ToolheadEstop ? "toolhead in estop" : "toolhead in error");
    estop(core::EstopReason::Remote); // the toolhead is stopped: no frame for it
}

void MainBoard::sendPeriodic()
{
    const core::Tick now = ports_.clock.now();
    if (updating() || now < next_send_) {
        return;
    }
    hal::CanFrame frame;
    if (state_ == core::TopState::Init && config_ok_) {
        // No answer is not an error yet: the main board stays in INIT and asks again (state §9).
        // MAIN_BOOT first: the toolhead is told before an answer of it can end INIT (ADR 0029).
        if (ports_.can.send(proto::makeMainBoot()) != core::Status::Ok) {
            return;
        }
        frame = proto::makeHello(proto::MessageId::HelloMain, settings_.firmware_version);
    } else if (state_ == core::TopState::Idle || state_ == core::TopState::Active) {
        frame = proto::makeSync(now, static_cast<uint8_t>(sync_seq_ + 1U));
        frame.stamp_tx = true;
        uint32_t stale = 0;
        (void)ports_.can.takeTxTick(stale); // of a SYNC whose FOLLOW_UP is no longer of use
    } else {
        return;
    }
    if (ports_.can.send(frame) != core::Status::Ok) {
        return;
    }
    next_send_ = now + proto::SYNC_PERIOD;
    if (state_ == core::TopState::Init) {
        hello_sent_ = true;
    } else {
        ++sync_seq_;
        follow_up_due_ = true;
        driver_due_ = true;
        fan_due_ = true;
        heat_due_ = true;
        // The answer to this is how the toolhead is seen after the handshake: one that restarted
        // is in INIT and takes it as its own, one that is latched says so (#98). Best effort: a
        // full queue loses one, the next period asks again.
        (void)ports_.can.send(
            proto::makeHello(proto::MessageId::HelloMain, settings_.firmware_version));
    }
}

// The tick at which the last SYNC left, once the controller has it. Best effort, as the SYNC is: a
// refused one leaves the toolhead without this pair.
void MainBoard::sendFollowUp()
{
    uint32_t tick = 0;
    if (!follow_up_due_ || updating() || !ports_.can.takeTxTick(tick)) {
        return;
    }
    follow_up_due_ = false;
    (void)ports_.can.send(proto::makeFollowUp(tick, sync_seq_));
}

// What the toolhead needs for the extruder driver: after each SYNC, and at once when the enable
// line of the drivers changes, which is then what every path that moves or stops them does.
void MainBoard::sendDriver()
{
    if (!config_ok_ || updating() ||
        (state_ != core::TopState::Idle && state_ != core::TopState::Active)) {
        return;
    }
    const bool on = ports_.drivers.enabled();
    if (!driver_due_ && on == driver_said_on_) {
        return;
    }
    if (ports_.can.send(proto::makeDriver(config_.extruder_run_current_ma,
                                          config_.extruder_hold_current_ma, on)) ==
        core::Status::Ok) {
        driver_due_ = false;
        driver_said_on_ = on;
    }
}

// The duty of the move under way: after each SYNC, and at once when it changes. A board in ESTOP
// says nothing: its toolhead cuts the fan itself.
void MainBoard::sendFan()
{
    if (!config_ok_ || updating() ||
        (state_ != core::TopState::Idle && state_ != core::TopState::Active)) {
        return;
    }
    const uint8_t duty = ports_.motion.fan();
    if (!fan_due_ && duty == fan_said_) {
        return;
    }
    const uint8_t min_duty = static_cast<uint8_t>(config_.part_fan_min_duty * 255.0F + 0.5F);
    if (ports_.can.send(proto::makeFan(duty, min_duty, config_.part_fan_kick_ms)) ==
        core::Status::Ok) {
        fan_due_ = false;
        fan_said_ = duty;
    }
}

float MainBoard::fanSpeed() const
{
    const bool running = state_ == core::TopState::Idle || state_ == core::TopState::Active;
    const bool heard = running && !updating() && toolheadStatus() == core::Status::Ok;
    return heard ? static_cast<float>(ports_.motion.fan()) / 255.0F : 0.0F;
}

core::Status MainBoard::setHotendTarget(uint8_t celsius)
{
    if (celsius > proto::MAX_HEAT_C) {
        return core::Status::HotendTargetRange;
    }
    if (celsius > 0) {
        const bool running = state_ == core::TopState::Idle || state_ == core::TopState::Active;
        if (!running || ports_.latch.tripped() || updating()) {
            return core::Status::Rejected;
        }
        if (toolheadStatus() != core::Status::Ok) {
            return toolheadStatus();
        }
        // Without its map a restart of the toolhead would go unseen, and the target never taken.
        if (!toolheadSynced()) {
            return core::Status::ToolheadNotSynced;
        }
    }
    hotend_c_ = celsius;
    return core::Status::Ok;
}

MainBoard::HotendReading MainBoard::hotendReading() const
{
    if (!hotend_reported_ || !(ports_.clock.now() - hotend_read_at_ < HOTEND_STALE)) {
        return {};
    }
    return {true, hotend_read_c_, static_cast<float>(hotend_duty_) / 255.0F};
}

// Over a byte it would wrap to a target that is accepted.
core::Status MainBoard::setHotend(float celsius)
{
    return celsius < 255.0F ? setHotendTarget(static_cast<uint8_t>(celsius + 0.5F))
                            : core::Status::HotendTargetRange;
}

// The target of the hotend and its gains: after each SYNC, a 0 included, which is what arms a
// toolhead that started, and at once when the target changes (ADR 0031).
void MainBoard::sendHeat()
{
    if (!config_ok_ || updating() ||
        (state_ != core::TopState::Idle && state_ != core::TopState::Active)) {
        return;
    }
    if (!heat_due_ && hotend_c_ == heat_said_) {
        return;
    }
    const core::HeaterConfig& hotend = config_.hotend;
    const bool calibrate = calibrating_ && calibrating_heater_ == HOTEND && hotend_c_ != 0;
    if (ports_.can.send(proto::makeHeat(hotend_c_, hotend.pid_kp, hotend.pid_ki, hotend.pid_kd,
                                        calibrate)) == core::Status::Ok) {
        heat_due_ = false;
        heat_said_ = hotend_c_;
    }
}

// A target the board drops by itself is said, or the cold hotend looks like a fault of its own.
core::Status MainBoard::setBedTarget(float celsius, bool calibrate)
{
    if (celsius > 0.0F) {
        const bool running = state_ == core::TopState::Idle || state_ == core::TopState::Active;
        if (!running || ports_.latch.tripped() || updating()) {
            return core::Status::Rejected;
        }
        // A link that falls clears the target, so none is taken without one.
        if (toolheadStatus() != core::Status::Ok) {
            return toolheadStatus();
        }
        // No flash write while it heats: one stops both cores for longer than the watch of the
        // state task allows (ADR 0014).
        const core::Status claimed = claimMotion();
        if (claimed != core::Status::Ok) {
            return claimed;
        }
    }
    const core::Status status = calibrate ? bed_.calibrate(celsius) : bed_.setTarget(celsius);
    releaseMotionIfStopped();
    return status;
}

core::Status MainBoard::claimMotion()
{
    if (!motion_claimed_) {
        if (ports_.interlock.claimMotion() != core::Status::Ok) {
            return core::Status::Rejected;
        }
        motion_claimed_ = true;
    }
    return core::Status::Ok;
}

void MainBoard::pollBed()
{
    if (!config_ok_) {
        return;
    }
    const thermal::Fault fault = bed_.poll(ports_.clock.now());
    core::EstopReason reason = core::EstopReason::ThermalSensor;
    const char* text = "!! bed sensor";
    switch (fault) {
    case thermal::Fault::None:
        return;
    case thermal::Fault::Sensor:
        break;
    case thermal::Fault::OverTemp:
        reason = core::EstopReason::ThermalOverTemp;
        text = "!! bed over temperature";
        break;
    case thermal::Fault::Runaway:
        reason = core::EstopReason::ThermalRunaway;
        text = "!! bed runaway";
        break;
    }
    notify(text);
    estop(reason);
}

void MainBoard::dropHeatTargets()
{
    if (bed_.target() > 0.0F) {
        bed_.off();
        notify("bed target cleared");
    }
    if (hotend_c_ != 0) {
        hotend_c_ = 0;
        notify("hotend target cleared");
    }
}

void MainBoard::stopOutput()
{
    ports_.steps.abort();
    if (ports_.stream != nullptr) {
        ports_.stream->halt();
    }
}

bool MainBoard::moving() const
{
    return state_ == core::TopState::Active && facets_.activity == core::Activity::Moving;
}

bool MainBoard::homing() const
{
    return state_ == core::TopState::Active && facets_.activity == core::Activity::Homing;
}

bool MainBoard::underway() const
{
    return moving() || homing() || (probing() && probe_moving_);
}

core::Status MainBoard::startMove(const gcode::Command& command)
{
    // A move starts from IDLE, the only place of the start event (state §3); while moving, a line
    // joins the queue. The latch too: a stop of this same pass has not reached the state yet.
    const bool queued = moving();
    core::TopState next = state_;
    if (ports_.latch.tripped() ||
        (!queued && transition(state_, core::Event::Start, next) != core::Status::Ok)) {
        return core::Status::Rejected;
    }
    const core::Status toolhead = toolheadStatus();
    if (toolhead != core::Status::Ok) {
        return toolhead;
    }
    if (command.axis_mask == 0 && command.e_delta_mm == 0.0F) {
        return core::Status::Unsupported;
    }
    if (command.e_delta_mm != 0.0F && !toolheadSynced()) {
        return core::Status::ToolheadNotSynced; // it could not place the steps in time
    }
    if (!command.has_feed) {
        return core::Status::ParseError;
    }
    const float speed = command.feed_mm_min / 60.0F;
    if (!(speed > 0.0F)) {
        return core::Status::SpeedRange;
    }
    // An axis that is not named is held where the planner has it: after a homing that failed, that
    // is not where position_mm_ says.
    float target[core::AXIS_COUNT];
    float submit[core::AXIS_COUNT] = {NAN, NAN, NAN};
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        target[axis] = position_mm_[axis];
        if ((command.axis_mask & (1U << axis)) == 0) {
            continue;
        }
        if ((facets_.homed_mask & (1U << axis)) == 0) {
            return core::Status::NotHomed;
        }
        const core::AxisConfig& cfg = config_.axes[axis];
        target[axis] = command.value_mm[axis];
        // Of the Z asked for: the correction of the mesh may take the motor under the minimum.
        if (!(target[axis] >= cfg.min_mm && target[axis] <= cfg.max_mm)) {
            return core::Status::TravelLimitsRange;
        }
        submit[axis] = target[axis];
    }
    // The planner refuses a line of more blocks than it holds, even empty, and "refused" there
    // means "try again": the line would sit at the head of the request ring for ever (#127).
    float length2 = 0.0F;
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const float delta = target[axis] - position_mm_[axis];
        length2 += delta * delta;
    }
    if (length2 == 0.0F) {
        length2 = command.e_delta_mm * command.e_delta_mm; // of E alone: its filament is its length
    }
    if (length2 > motion::Planner::MAX_LINE_MM * motion::Planner::MAX_LINE_MM ||
        !(std::fabs(command.e_delta_mm) <= motion::Planner::MAX_LINE_MM)) {
        return core::Status::TravelLimitsRange;
    }
    if (!queued) {
        const core::Status drivers = checkDrivers();
        if (drivers != core::Status::Ok) {
            return drivers;
        }
    }
    // The only path that leads to the stream (ADR 0014): a flash write in progress refuses it,
    // and the sender repeats the line.
    if (!queued) {
        if (claimMotion() != core::Status::Ok) {
            return core::Status::Rejected;
        }
    }
    // The mesh is of places on the bed: with an axis not homed there is none.
    const bool raw = facets_.homed_mask != (1U << core::AXIS_COUNT) - 1U;
    const core::Status submitted = ports_.motion.submit(submit, command.e_delta_mm, speed, raw);
    if (submitted != core::Status::Ok) {
        releaseMotionIfStopped();
        return submitted;
    }
    if (!queued) {
        state_ = next;
        facets_.activity = core::Activity::Moving;
        next_driver_read_ = ports_.clock.now() + DRIVER_READ_PERIOD;
    }
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        position_mm_[axis] = target[axis];
    }
    if (command.has_e) {
        e_mm_ = command.e_end_mm;
    }
    extruding_ =
        (queued && extruding_) || command.e_delta_mm != 0.0F; // a new run of moves starts clean
    return core::Status::Ok;
}

// The stream is started once the motion task has a part for it: the drivers come on with it.
void MainBoard::startStreamWhenReady()
{
    if (!underway() || stream_started_ || ports_.latch.tripped() || !ports_.motion.ready()) {
        return;
    }
    // A switch that has fired ends its leg in pollHoming: its abort found no stream to stop, so
    // one must not be started toward it, nor left running if the edge came during the start.
    if (approachFired()) {
        return;
    }
    const core::Status started = ports_.steps.start(ports_.motion.filler());
    // A stop that lands during the start cancels it, and is the stop of whoever raised it: the
    // latch already holds its reason, and a frame back would answer the other board's own stop
    // (#129).
    if (ports_.latch.tripped()) {
        stopOutput();
        ports_.drivers.disable();
        return;
    }
    if (approachFired()) {
        stopOutput();
        return;
    }
    if (started != core::Status::Ok) {
        estop(core::EstopReason::StepStream); // a move was accepted and cannot be put out
        return;
    }
    ports_.drivers.enable();
    stream_started_ = true;
    if (ports_.stream != nullptr) {
        ports_.stream->start(ports_.steps.startTick());
    }
}

// G28, from IDLE like any move (state §3). The axes named lose their mark while they are searched.
core::Status MainBoard::startHoming(const gcode::Command& command)
{
    core::TopState next = state_;
    if (ports_.latch.tripped() ||
        transition(state_, core::Event::Start, next) != core::Status::Ok) {
        return core::Status::Rejected;
    }
    const core::Status toolhead = toolheadStatus();
    if (toolhead != core::Status::Ok) {
        return toolhead;
    }
    // Without switches a search would drive the axis into its stop.
    if (!ports_.endstops.available()) {
        return core::Status::Unsupported;
    }
    const core::Status drivers = checkDrivers();
    if (drivers != core::Status::Ok) {
        return drivers;
    }
    const core::Status begun = homing_.begin(config_, command.axis_mask);
    if (begun != core::Status::Ok) {
        return begun;
    }
    if (claimMotion() != core::Status::Ok) {
        homing_.cancel();
        return core::Status::Rejected;
    }
    facets_.homed_mask = static_cast<uint8_t>(facets_.homed_mask & ~command.axis_mask);
    state_ = next;
    facets_.activity = core::Activity::Homing;
    next_driver_read_ = ports_.clock.now() + DRIVER_READ_PERIOD;
    advanceHoming();
    return core::Status::Ok;
}

// Only from IDLE, where nothing is queued: the travel limits hold from a position the operator
// states, until homing finds it (#124).
core::Status MainBoard::declarePosition(const gcode::Command& command)
{
    if (ports_.latch.tripped() || state_ != core::TopState::Idle) {
        return core::Status::Rejected;
    }
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const core::AxisConfig& cfg = config_.axes[axis];
        const float at = command.value_mm[axis];
        if ((command.axis_mask & (1U << axis)) != 0 && !(at >= cfg.min_mm && at <= cfg.max_mm)) {
            return core::Status::TravelLimitsRange;
        }
    }
    // Asked before the setup, which clears what a lost driver reports: the marks of the axes not
    // named here must not outlive it.
    (void)checkDrivers();
    const core::Status configured = configureDrivers();
    if (configured != core::Status::Ok) {
        return configured;
    }
    // As with a move, no mesh while an axis is not homed.
    const bool raw = (facets_.homed_mask | command.axis_mask) != (1U << core::AXIS_COUNT) - 1U;
    const core::Status set = ports_.motion.setPosition(command.value_mm, command.axis_mask, raw);
    if (set != core::Status::Ok) {
        return set;
    }
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        if ((command.axis_mask & (1U << axis)) != 0) {
            position_mm_[axis] = command.value_mm[axis];
        }
    }
    facets_.homed_mask = static_cast<uint8_t>(facets_.homed_mask | command.axis_mask);
    return core::Status::Ok;
}

// Only from IDLE, with the typed command as the confirmation (state §5). A toolhead that is not
// latched ignores it. A frame the controller refuses is not kept: the command is typed again. One
// it took is sent until a node acknowledges it, so it may arrive well after the command (link §4).
core::Status MainBoard::resetToolhead()
{
    if (ports_.latch.tripped() || state_ != core::TopState::Idle) {
        return core::Status::Rejected;
    }
    return ports_.can.send(proto::makeReset());
}

// In ERROR too, where a toolhead of another build leaves the board, and in INIT, where it waits
// for one that an interrupted update left in its bootloader.
core::Status MainBoard::startUpdate()
{
    const bool stopped = state_ == core::TopState::Init || state_ == core::TopState::Idle ||
                         state_ == core::TopState::Error;
    if (ports_.latch.tripped() || !stopped || holding_ || underway() ||
        settings_.toolhead_image.size == 0) {
        return core::Status::Rejected;
    }
    update_by_ = reply_;
    update_shown_ = UpdateStep::Idle;
    update_.start(settings_.toolhead_image);
    return core::Status::Ok;
}

void MainBoard::pollUpdate()
{
    if (reset_pending_ && !(ports_.clock.now() < reset_at_) && !ports_.latch.tripped()) {
        reset_pending_ = false;
        ports_.reset.reset();
    }
    if (update_.active()) {
        if (ports_.latch.tripped()) {
            update_.stop();
        }
        update_.poll();
    }
    if (update_.step() == update_shown_) {
        return;
    }
    update_shown_ = update_.step();
    switch (update_shown_) {
    case UpdateStep::Idle:
        break;
    case UpdateStep::Enter:
        update_by_->writeLine("update: enter");
        break;
    case UpdateStep::Connect:
        update_by_->writeLine("update: connect");
        break;
    case UpdateStep::Erase:
        update_by_->writeLine("update: erase");
        break;
    case UpdateStep::Write:
        update_by_->writeLine("update: write");
        break;
    case UpdateStep::Verify:
        update_by_->writeLine("update: verify");
        break;
    case UpdateStep::Commit:
        update_by_->writeLine("update: commit");
        break;
    case UpdateStep::Done:
        // ERROR has no other exit, and a reset gives both boards a normal handshake.
        update_by_->writeLine("ok");
        reset_at_ = ports_.clock.now() + RESET_DELAY;
        reset_pending_ = true;
        break;
    case UpdateStep::Failed:
        update_by_->writeLine(updateText(update_.error()));
        // The toolhead may be in its bootloader: from IDLE to ERROR, which takes no move and
        // takes the update again.
        apply(core::Event::Fault);
        break;
    }
}

// A paused move stays ACTIVE and MOVING: the drivers hold the position and the flash lock is kept.
core::Status MainBoard::pauseMove()
{
    if (!moving() || ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    ports_.motion.pause();
    ports_.drivers.enable(); // a move held before its stream started holds its position too
    return core::Status::Ok;
}

core::Status MainBoard::resumeMove()
{
    if (!moving() || ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    // Read once: the motion context may publish Held between two reads, and resume unchecked.
    if (ports_.motion.pauseState() != motion::PauseState::Held) {
        return core::Status::Rejected;
    }
    const bool waiting = holding_;
    const core::Status drivers = checkDrivers();
    if (drivers != core::Status::Ok) {
        if (waiting) {
            held_by_->writeLine(errorText(drivers)); // the dropped line is owed an answer too
        }
        endMove(); // the held move would run from a position that is no longer true
        return drivers;
    }
    return ports_.motion.resume();
}

void MainBoard::stopStream()
{
    stopOutput();
    ports_.endstops.disarm();
    ports_.motion.restart();
    stream_started_ = false;
    probe_moving_ = false;
}

// The output stopped, the queue and what is held dropped, back to IDLE.
void MainBoard::endMove()
{
    homing_.cancel();
    stopStream();
    facets_.activity = core::Activity::None;
    apply(core::Event::Done);
}

// A loss and return inside a move, or in a queue kept fed, is not seen by the checks around it, and
// one at rest only by the next move. The stop does not brake: the position is already lost. After a
// loss nothing is asked until the drivers are set up again: a silent one holds the task 60 ms.
void MainBoard::pollDrivers()
{
    if (!config_ok_ || driver_lost_ || ports_.latch.tripped()) {
        return;
    }
    const core::Tick now = ports_.clock.now();
    if (now < next_driver_read_) {
        return;
    }
    next_driver_read_ = now + DRIVER_READ_PERIOD;
    const core::Status driver = proto::tmc2209::checkPowered(ports_.driver_bus, next_driver_);
    next_driver_ = static_cast<uint8_t>((next_driver_ + 1U) % core::AXIS_COUNT);
    // The latch again: a stop that came during the read ends the move as ESTOP, not as IDLE.
    if (driver != core::Status::Ok && !ports_.latch.tripped()) {
        driverLost();
        if (state_ == core::TopState::Active) {
            endMove(); // a probing at rest too
        }
        notify(errorText(driver));
    }
}

// The planner is a context of its own: when it stops, the ring and the parts prepared ahead go on
// being put out, far past what the planner would have allowed. The output is cut here at once.
void MainBoard::pollMotionBeat()
{
    const core::Tick now = ports_.clock.now();
    const uint32_t passes = ports_.motion.passes();
    if (!underway() || ports_.latch.tripped()) {
        motion_watch_.rearm(now, passes); // nothing is owed while no move is under way
        return;
    }
    if (motion_watch_.stale(now, passes)) {
        estop(core::EstopReason::Watchdog);
    }
}

bool MainBoard::approachFired() const
{
    return homing() && leg_approach_ && ports_.endstops.fired();
}

// A leg of the homing ends when its switch fires, or when the move runs out. The stop of an
// approach is expected: the output was aborted by the switch, and nothing was lost. The next leg
// sets the position it starts from, so the abort leaves nothing to account for (ADR 0017).
void MainBoard::pollHoming()
{
    // The output is read before the switch: its interrupt may land between the two, and it marks
    // the switch fired before it aborts.
    const bool stopped = stream_started_ && !ports_.steps.running();
    if (!approachFired() && !ports_.motion.idle()) {
        if (stopped) {
            estop(core::EstopReason::StepStream); // stopped without being told to
        }
        return;
    }
    stopStream();
    advanceHoming();
}

// The next leg, or the end. Several steps may pass at once: an axis done begins the next one.
void MainBoard::advanceHoming()
{
    for (;;) {
        Homing::Leg leg{};
        const Homing::Outcome outcome = homing_.advance(ports_.endstops, leg);
        const uint8_t axis = homing_.axis();
        if (outcome == Homing::Outcome::AxisHomed) {
            // The planner holds where the slow approach would have ended: the reference replaces
            // it.
            position_mm_[axis] = config_.axes[axis].min_mm;
            const core::Status set =
                ports_.motion.setPosition(position_mm_, static_cast<uint8_t>(1U << axis), true);
            if (set != core::Status::Ok) {
                dropHeld();
                endMove();
                notify(errorText(set));
                return;
            }
            facets_.homed_mask = static_cast<uint8_t>(facets_.homed_mask | (1U << axis));
            continue;
        }
        if (outcome == Homing::Outcome::Finished) {
            endMove();
            return;
        }
        if (outcome == Homing::Outcome::Failed) {
            dropHeld();
            endMove();
            notify(errorText(core::Status::HomingFailed));
            return;
        }
        // The other axes keep what the planner has: with a mesh, Z is not where the motor is.
        float at[core::AXIS_COUNT] = {};
        float target[core::AXIS_COUNT] = {NAN, NAN, NAN};
        at[axis] = leg.start_mm;
        target[axis] = leg.target_mm;
        core::Status status = ports_.motion.setPosition(at, static_cast<uint8_t>(1U << axis), true);
        if (status == core::Status::Ok) {
            status = ports_.motion.submit(target, 0.0F, leg.feed_mm_s, true);
        }
        if (status != core::Status::Ok) {
            dropHeld();
            endMove();
            notify(errorText(status));
            return;
        }
        leg_approach_ = leg.approach;
        if (leg.approach) {
            ports_.endstops.arm(axis);
        }
        return;
    }
}

void MainBoard::finishMoveIfDone()
{
    // A job that is dropping its queue reads where the move stopped before it ends.
    if (!underway() || ports_.latch.tripped() || job_drop_ == Drop::Asked) {
        return;
    }
    if (ports_.motion.starved()) {
        // The motion task fell behind inside a move: the machine would stop without braking.
        estop(core::EstopReason::StepStream);
    } else if (homing()) {
        pollHoming();
    } else if (ports_.motion.idle()) {
        // Done when the last pulse has left the ring, not when it was last written. A ring that
        // drained is done even if the output stopped since: nothing was lost.
        if (probing()) {
            finishProbeMove();
            return;
        }
        endMove();
        const core::Status drivers = checkDrivers();
        if (drivers != core::Status::Ok) {
            notify(errorText(drivers)); // lost during the move
        }
    } else if (stream_started_ && !ports_.steps.running()) {
        // The output stopped without being told to: steps were lost, and so was the position.
        estop(core::EstopReason::StepStream);
    }
}

// Released only once the move is over and the stream reads as stopped, so an abort from an
// interrupt releases nothing. A probing keeps it between its moves.
void MainBoard::releaseMotionIfStopped()
{
    if (motion_claimed_ && !underway() && !probing() && !ports_.steps.running() &&
        !(bed_.target() > 0.0F)) {
        ports_.interlock.releaseMotion();
        motion_claimed_ = false;
    }
}

// The latch holds `Remote`; which protection of the toolhead fired is in the frame alone (#258).
void MainBoard::reportThermalStop(core::EstopReason reason)
{
    switch (reason) {
    case core::EstopReason::ThermalSensor:
        notify("!! toolhead: hotend sensor");
        break;
    case core::EstopReason::ThermalOverTemp:
        notify("!! toolhead: hotend over temperature");
        break;
    case core::EstopReason::ThermalRunaway:
        notify("!! toolhead: hotend runaway");
        break;
    default:
        break;
    }
}

void MainBoard::notify(const char* text)
{
    ports_.console.writeLine(text);
    ports_.web_console.writeLine(text);
    if (jobActive() && text[0] == '!' && text[1] == '!') {
        job_.writeLine(text); // ends it
    }
}

namespace
{

bool isAnyOf(const char* name, std::initializer_list<const char*> names)
{
    return std::any_of(names.begin(), names.end(),
                       [name](const char* other) { return std::strcmp(name, other) == 0; });
}

} // namespace

void MainBoard::runLine(const char* line, hal::IConsole& from)
{
    reply_ = &from;
    gcode::Command command;
    const core::Status parsed = gcode::parseLine(line, command);
    const bool from_job = &from == &job_;
    if (parsed != core::Status::Ok) {
        // The slicer's ways to ask for a pause; their words are not read.
        if (from_job && command.unknown && isAnyOf(command.name, {"M0", "M600", "PAUSE"})) {
            command.type = gcode::CommandType::Pause;
            dispatch(command);
            return;
        }
        // As Klipper: a command not known is said, and the file goes on. One that shapes the print
        // is refused: skipped, the job would end as complete with the part wrong.
        if (from_job && command.unknown &&
            !isAnyOf(command.name, {"G2", "G3", "G10", "G11", "G20"})) {
            char text[96];
            composeJobText(text, sizeof text, "// unknown command at line ", job_.line(),
                           command.name);
            notify(text);
            job_.answered();
            return;
        }
        reply(errorText(parsed));
        return;
    }
    if (command.type == gcode::CommandType::None) {
        if (from_job) {
            job_.answered();
        }
        return;
    }
    dispatch(command);
}

void MainBoard::startFromWeb(const char* path)
{
    reply_ = &ports_.web_console;
    gcode::Command command;
    command.type = gcode::CommandType::PrintFile;
    std::strncpy(command.path, path, sizeof command.path - 1U);
    dispatch(command);
}

void MainBoard::dispatch(const gcode::Command& command)
{
    const bool from_job = reply_ == &job_;
    // A reset on its way would cut what started here.
    if ((updating() || reset_pending_) && command.type != gcode::CommandType::EmergencyStop) {
        reply("!! busy");
        return;
    }
    // A file does not reset, rewrite or recalibrate the board that reads it.
    if (from_job && (command.type == gcode::CommandType::SaveConfig ||
                     command.type == gcode::CommandType::PidCalibrate ||
                     command.type == gcode::CommandType::MeshCalibrate ||
                     command.type == gcode::CommandType::MeshRemove ||
                     command.type == gcode::CommandType::ZOffsetKeep ||
                     command.type == gcode::CommandType::ToolheadUpdate ||
                     command.type == gcode::CommandType::ToolheadReset ||
                     command.type == gcode::CommandType::SetPosition)) {
        reply(errorText(core::Status::Rejected));
        return;
    }
    if (jobActive() && !from_job) {
        runOperatorLine(command);
        return;
    }
    if (probing() && !takenWhileProbing(command.type)) {
        reply("!! busy");
        return;
    }
    // While a line waits, only what stops or restarts the motion passes it, and the modes of the
    // console that does not wait, which are its own.
    const bool own_modes =
        reply_ != held_by_ && (command.type == gcode::CommandType::Absolute ||
                               command.type == gcode::CommandType::Relative ||
                               command.type == gcode::CommandType::ExtrudeAbsolute ||
                               command.type == gcode::CommandType::ExtrudeRelative ||
                               command.type == gcode::CommandType::SaveState ||
                               command.type == gcode::CommandType::RestoreState);
    // The report and the way out of the heat pass any line that waits.
    if (holding_ && !own_modes && command.type != gcode::CommandType::EmergencyStop &&
        command.type != gcode::CommandType::Pause && command.type != gcode::CommandType::Resume &&
        command.type != gcode::CommandType::ReportTemp &&
        command.type != gcode::CommandType::HeatersOff) {
        reply("!! busy");
        return;
    }
    if (!holding_ && mustWait(command)) {
        held_ = command;
        held_by_ = reply_;
        holding_ = true;
        return;
    }
    perform(command);
}

bool MainBoard::mustWait(const gcode::Command& command) const
{
    if (ports_.latch.tripped()) {
        return false; // refused at once, not held
    }
    switch (command.type) {
    case gcode::CommandType::EmergencyStop:
    case gcode::CommandType::Resume:
    case gcode::CommandType::ReportTemp:
    case gcode::CommandType::HeatersOff:
    case gcode::CommandType::PidCalibrate:
    case gcode::CommandType::SaveConfig:
    case gcode::CommandType::CancelPrint:
        return false; // refused at once when it cannot run
    case gcode::CommandType::Pause:
        // A console brakes at once; a file is read ahead, and pauses where the line is.
        return reply_ == &job_ && underway();
    case gcode::CommandType::Move:
        return homing() || (moving() && ports_.motion.full());
    case gcode::CommandType::Limits:
    case gcode::CommandType::PressureAdvance:
    case gcode::CommandType::Fan:
        return homing() || ports_.motion.full(); // queued with the moves it applies after
    case gcode::CommandType::Finish:
    case gcode::CommandType::Dwell:
    case gcode::CommandType::MotorsOff:
    case gcode::CommandType::Home:
    case gcode::CommandType::HotendWait:
    case gcode::CommandType::BedWait:
    case gcode::CommandType::MeshCalibrate:
        return underway();
    case gcode::CommandType::MeshClear:
    case gcode::CommandType::MeshLoad:
    case gcode::CommandType::MeshRemove:
        // Elsewhere refused at once: a motion that was not started is never idle.
        return (state_ == core::TopState::Idle || state_ == core::TopState::Active) &&
               (underway() || !ports_.motion.idle());
    case gcode::CommandType::ZOffset:
        // It passes the moves queued. For an operator that is the point; a file means those after.
        if (jobActive()) {
            return reply_ == &job_ && underway();
        }
        return homing() || (command.move && moving() && ports_.motion.full());
    case gcode::CommandType::MeshTest:
    case gcode::CommandType::MeshAccept:
    case gcode::CommandType::MeshAbort:
        // Idle too: a mesh is refused until the motion context has taken the end of the last move.
        return probing() && (probe_moving_ || !ports_.motion.idle());
    default:
        // Nothing else joins a homing, which sets the positions itself.
        return homing();
    }
}

void MainBoard::perform(gcode::Command command)
{
    core::Status status = core::Status::Ok;
    interpreter_.select(reply_ == &ports_.web_console ? 1U : (reply_ == &job_ ? 2U : 0U));
    switch (command.type) {
    case gcode::CommandType::None:
    case gcode::CommandType::Accepted:
        break;
    case gcode::CommandType::Finish:
        // "The moves have ended" is not true of a board that stopped them.
        status = ports_.latch.tripped() ? core::Status::Rejected : core::Status::Ok;
        break;
    case gcode::CommandType::EmergencyStop:
        estop(core::EstopReason::Console);
        break;
    case gcode::CommandType::Move:
        (void)interpreter_.apply(command, position_mm_, e_mm_);
        // A line of F alone moves nothing.
        if (command.axis_mask != 0 || command.e_delta_mm != 0.0F) {
            status = startMove(command);
        }
        break;
    case gcode::CommandType::Absolute:
    case gcode::CommandType::Relative:
    case gcode::CommandType::ExtrudeAbsolute:
    case gcode::CommandType::ExtrudeRelative:
    case gcode::CommandType::SpeedFactor:
    case gcode::CommandType::FlowFactor:
    case gcode::CommandType::SaveState:
    case gcode::CommandType::RestoreState:
        status = interpreter_.apply(command, position_mm_, e_mm_);
        break;
    case gcode::CommandType::SetOffset:
        (void)interpreter_.apply(command, position_mm_, e_mm_);
        if (command.has_e) {
            e_mm_ = command.value_e;
        }
        break;
    case gcode::CommandType::SetPosition:
        status = declarePosition(command);
        if (status == core::Status::Ok) {
            interpreter_.clearOffset(command.axis_mask);
        }
        break;
    case gcode::CommandType::Home:
        status = startHoming(command);
        if (status == core::Status::Ok) {
            interpreter_.clearOffset(command.axis_mask);
        }
        break;
    case gcode::CommandType::MeshCalibrate:
        status = startProbing(command);
        break;
    case gcode::CommandType::MeshClear:
        status = useMesh(false);
        break;
    case gcode::CommandType::MeshLoad:
        status = useMesh(true);
        break;
    case gcode::CommandType::MeshRemove:
        status = removeMesh();
        break;
    case gcode::CommandType::ZOffset:
        status = setZOffset(command);
        break;
    case gcode::CommandType::ZOffsetKeep:
        status = keepZOffset();
        break;
    case gcode::CommandType::MeshTest:
        status = testMesh(command);
        break;
    case gcode::CommandType::MeshAccept:
        status = acceptPoint();
        break;
    case gcode::CommandType::MeshAbort:
        status = abortProbing();
        break;
    case gcode::CommandType::Dwell:
        if (ports_.latch.tripped()) {
            status = core::Status::Rejected;
            break;
        }
        held_ = command;
        held_by_ = reply_;
        holding_ = true;
        dwelling_ = true;
        // 2000 ticks of 0.5 us in a millisecond.
        dwell_end_ =
            ports_.clock.now() + core::Ticks(static_cast<uint32_t>(command.dwell_ms * 2000.0F));
        return;
    case gcode::CommandType::MotorsOff:
        if (ports_.latch.tripped()) {
            status = core::Status::Rejected;
            break;
        }
        ports_.drivers.disable();
        facets_.homed_mask = 0; // an axis with no current may be moved by hand
        break;
    case gcode::CommandType::ReportPosition:
        reportPosition();
        break;
    case gcode::CommandType::ReportInfo:
        reportInfo();
        break;
    case gcode::CommandType::Fan:
        status = ports_.latch.tripped() ? core::Status::Rejected
                                        : ports_.motion.setFan(command.fan_duty);
        break;
    case gcode::CommandType::Ignored:
        reportIgnored(command.name);
        break;
    case gcode::CommandType::HotendTarget:
        status = setHotend(command.celsius);
        break;
    case gcode::CommandType::HotendWait:
        status = setHotend(command.celsius);
        if (status == core::Status::Ok && hotend_c_ >= HOTEND_WAIT_MIN_C) {
            held_ = command;
            held_by_ = reply_;
            holding_ = true;
            heating_ = true;
            awaiting_bed_ = false;
            awaited_c_ = hotend_c_;
            return; // answered at the temperature
        }
        break;
    case gcode::CommandType::PidCalibrate:
        status = startCalibration(command);
        if (status == core::Status::Ok) {
            return; // answered with the gains
        }
        break;
    case gcode::CommandType::SaveConfig:
        status = save();
        if (status == core::Status::IoError) {
            reply("!! save failed");
            return;
        }
        break;
    case gcode::CommandType::HeatersOff:
        status = setHotendTarget(0);
        (void)setBedTarget(0.0F); // a 0 is never refused
        dropWaitingTargets();
        // An M109 still waiting for the moves would set its target after this: it ends instead,
        // with no target to match, in the pass that answers this line.
        if (holding_ && held_.type == gcode::CommandType::HotendWait) {
            heating_ = true;
            awaiting_bed_ = false;
            awaited_c_ = UINT8_MAX;
        }
        if (holding_ && held_.type == gcode::CommandType::BedWait) {
            heating_ = true;
            awaiting_bed_ = true;
            awaited_bed_c_ = -1.0F;
        }
        if (holding_ && held_.type == gcode::CommandType::BedTarget) {
            held_.celsius = 0.0F;
        }
        // Nor does an M104 that waits for a homing heat after this.
        if (holding_ && held_.type == gcode::CommandType::HotendTarget) {
            held_.celsius = 0.0F;
        }
        break;
    case gcode::CommandType::ReportTemp:
        reportTemperature();
        return;
    case gcode::CommandType::BedTarget:
        status = setBedTarget(command.celsius);
        break;
    case gcode::CommandType::BedWait:
        status = setBedTarget(command.celsius);
        if (status == core::Status::Ok && bed_.target() >= BED_WAIT_MIN_C) {
            held_ = command;
            held_by_ = reply_;
            holding_ = true;
            heating_ = true;
            awaiting_bed_ = true;
            awaited_bed_c_ = bed_.target();
            return; // answered at the temperature
        }
        break;
    case gcode::CommandType::Limits:
        status = setLimits(command);
        break;
    case gcode::CommandType::PressureAdvance:
        status = setPressureAdvance(command);
        break;
    case gcode::CommandType::ToolheadReset:
        status = resetToolhead();
        break;
    case gcode::CommandType::ToolheadUpdate:
        status = startUpdate();
        if (status == core::Status::Ok) {
            return; // answered when it ends
        }
        break;
    case gcode::CommandType::Pause:
        status = jobActive() ? pauseJob() : pauseMove();
        break;
    case gcode::CommandType::Resume:
        status = jobActive() ? resumeJob() : resumeMove();
        break;
    case gcode::CommandType::PrintFile:
        status = startJob(command);
        break;
    case gcode::CommandType::CancelPrint:
        if (!jobActive() || ending_ != JobResult::None) {
            status = core::Status::Rejected;
        } else {
            endJob(JobResult::Cancelled, "// job cancelled");
        }
        break;
    case gcode::CommandType::ResetFile:
        if (jobActive()) {
            status = core::Status::Rejected;
        } else {
            job_result_ = JobResult::None;
            job_path_[0] = '\0';
        }
        break;
    }
    reply(status == core::Status::Ok ? "ok" : errorText(status));
}

void MainBoard::retryHeld()
{
    if (!holding_) {
        return;
    }
    reply_ = held_by_;
    // A paused job starts nothing: its line that waits, unless it is a wait already under way.
    if (held_by_ == &job_ && facets_.job == core::JobState::Paused && !dwelling_ && !heating_) {
        return;
    }
    if (!dwelling_ && !heating_ && !calibrating_ && mustWait(held_)) {
        return;
    }
    // A stop from another task or an interrupt may land anywhere in a pass, and ends a wait without
    // the line being done: the next pass drops it with that answer (#195). Looked at after
    // mustWait, which a stop makes false.
    if (ports_.latch.tripped()) {
        return;
    }
    if (calibrating_) {
        pollCalibration();
        return;
    }
    if (dwelling_) {
        if (!(ports_.clock.now() < dwell_end_)) {
            dropHeld();
            reply("ok");
        }
        return;
    }
    if (heating_ && awaiting_bed_) {
        const BedHeater::Reading bed = bed_.reading();
        const float off_c = bed.celsius - awaited_bed_c_;
        if (bed_.target() < awaited_bed_c_ || bed_.target() > awaited_bed_c_) {
            dropHeld();
            reply("!! bed target changed");
        } else if (bed.known && off_c <= HOTEND_REACHED_C && off_c >= -HOTEND_REACHED_C) {
            dropHeld();
            reply("ok");
        }
        return;
    }
    if (heating_) {
        const HotendReading hotend = hotendReading();
        const float off_c = hotend.celsius - static_cast<float>(awaited_c_);
        if (hotend_c_ != awaited_c_) {
            dropHeld();
            reply("!! hotend target changed");
        } else if (hotend.known && off_c <= HOTEND_REACHED_C && off_c >= -HOTEND_REACHED_C) {
            dropHeld();
            reply("ok");
        }
        return;
    }
    holding_ = false;
    perform(held_);
}

// The line that waits is forgotten: what ended the wait was reported, and stops the sender.
void MainBoard::dropHeld()
{
    holding_ = false;
    dwelling_ = false;
    heating_ = false;
    if (calibrating_) {
        calibrating_ = false;
        if (calibrating_heater_ == BED) {
            bed_.off();
        } else {
            hotend_c_ = 0;
        }
    }
}

// From IDLE with nothing under way and both heaters off; the line is held until the relay ends.
core::Status MainBoard::startCalibration(const gcode::Command& command)
{
    if (ports_.latch.tripped() || state_ != core::TopState::Idle || underway() || updating() ||
        holding_ || hotend_c_ != 0 || bed_.target() > 0.0F) {
        return core::Status::Rejected;
    }
    if (command.bed) {
        // A target of 0 would be taken as off.
        if (!(command.celsius > 0.0F)) {
            return core::Status::BedTargetRange;
        }
        const core::Status status = setBedTarget(command.celsius, true);
        if (status != core::Status::Ok) {
            return status;
        }
    } else {
        if (!(command.celsius >= 1.0F && command.celsius < 255.0F)) {
            return core::Status::HotendTargetRange;
        }
        const uint8_t celsius = static_cast<uint8_t>(command.celsius + 0.5F);
        const core::Status status = setHotendTarget(celsius);
        if (status != core::Status::Ok) {
            return status;
        }
        // The zero that ended the calibration before may not have left yet: without it the
        // toolhead keeps that relay and its result.
        const core::HeaterConfig& hotend = config_.hotend;
        if (ports_.can.send(proto::makeHeat(0, hotend.pid_kp, hotend.pid_ki, hotend.pid_kd)) !=
            core::Status::Ok) {
            hotend_c_ = 0;
            return core::Status::Rejected;
        }
        calibrate_c_ = celsius;
        hotend_found_ = false;
        heat_due_ = true;
    }
    calibrating_ = true;
    calibrating_heater_ = command.bed ? BED : HOTEND;
    calibrate_end_ = ports_.clock.now() + CALIBRATE_LIMIT;
    held_ = command;
    held_by_ = reply_;
    holding_ = true;
    return core::Status::Ok;
}

void MainBoard::pollCalibration()
{
    thermal::PidGains found{};
    bool done = false;
    bool stopped = false;
    if (calibrating_heater_ == BED) {
        done = bed_.calibrated(found);
        stopped = !done && !bed_.calibrating();
    } else {
        done = hotend_found_;
        found = hotend_result_;
        stopped = !done && hotend_c_ != calibrate_c_;
    }
    if (done) {
        dropHeld();
        finishCalibration(found);
    } else if (stopped) {
        dropHeld();
        reply("!! calibration stopped");
    } else if (!(ports_.clock.now() < calibrate_end_)) {
        dropHeld();
        reply("!! calibration timeout");
    }
}

// A result the configuration would refuse is not kept; an earlier one stays.
void MainBoard::finishCalibration(const thermal::PidGains& found)
{
    if (!detail::inRange(found.kp, 0.0F, limits::PID_MAX) ||
        !detail::inRange(found.ki, 0.0F, limits::PID_MAX) ||
        !detail::inRange(found.kd, 0.0F, limits::PID_MAX)) {
        reply("!! calibration out of range");
        return;
    }
    tuned_[calibrating_heater_] = found;
    has_tuned_[calibrating_heater_] = true;
    ++mesh_revision_; // there is something to save
    char text[80] = "// PID_CALIBRATE:";
    char* at = text + sizeof "// PID_CALIBRATE:" - 1;
    const auto add = [&at](const char* name, float value) {
        while (*name != '\0') {
            *at++ = *name++;
        }
        at = writeFixed(at, value, 3);
    };
    add(" kp=", found.kp);
    add(" ki=", found.ki);
    add(" kd=", found.kd);
    *at = '\0';
    reply(text);
    reply("ok");
}

core::Status MainBoard::saveConfig()
{
    if ((!has_tuned_[BED] && !has_tuned_[HOTEND]) || ports_.latch.tripped() ||
        state_ != core::TopState::Idle || underway() || updating() || holding_ || hotend_c_ != 0 ||
        bed_.target() > 0.0F) {
        return core::Status::Rejected;
    }
    core::MachineConfig next = config_;
    if (has_tuned_[BED]) {
        next.bed.pid_kp = tuned_[BED].kp;
        next.bed.pid_ki = tuned_[BED].ki;
        next.bed.pid_kd = tuned_[BED].kd;
    }
    if (has_tuned_[HOTEND]) {
        next.hotend.pid_kp = tuned_[HOTEND].kp;
        next.hotend.pid_ki = tuned_[HOTEND].ki;
        next.hotend.pid_kd = tuned_[HOTEND].kd;
    }
    const core::Status valid = validate(next);
    if (valid != core::Status::Ok) {
        return valid;
    }
    const storage::BlobBytes blob = storage::writeBlob(next, sequence_ + 1U);
    const uint8_t target = static_cast<uint8_t>(1 - copy_);
    storage::BlobBytes back{};
    const core::Status status =
        writeCopy(ports_.flash, ports_.store, target, blob.data(), back.data(), blob.size());
    if (status != core::Status::Ok) {
        return status;
    }
    reset_at_ = ports_.clock.now() + RESET_DELAY;
    reset_pending_ = true;
    return core::Status::Ok;
}

void MainBoard::reportIgnored(const char* word)
{
    char text[sizeof "// ignored: " + gcode::NAME_CAPACITY] = "// ignored: ";
    char* at = text + sizeof "// ignored: " - 1;
    while (*word != '\0') {
        *at++ = *word++;
    }
    *at = '\0';
    reply(text);
}

// The planner holds each axis at its configured limit whatever is asked; a request above the higher
// of X and Y, the axes these lines are written for, is reported (ADR 0012).
core::Status MainBoard::setLimits(const gcode::Command& command)
{
    if (ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    const core::AxisConfig& x = config_.axes[0];
    const core::AxisConfig& y = config_.axes[1];
    const float speed = x.max_speed_mm_s > y.max_speed_mm_s ? x.max_speed_mm_s : y.max_speed_mm_s;
    const float accel =
        x.max_accel_mm_s2 > y.max_accel_mm_s2 ? x.max_accel_mm_s2 : y.max_accel_mm_s2;
    if (command.velocity_mm_s > speed) {
        reply("// limited: VELOCITY");
    }
    const bool under =
        command.accel_mm_s2 > 0.0F && command.accel_mm_s2 < motion::Planner::MIN_JOB_ACCEL_MM_S2;
    if (command.accel_mm_s2 > accel || under) {
        reply("// limited: ACCEL");
    }
    return ports_.motion.setLimits(command.velocity_mm_s, command.accel_mm_s2);
}

core::Status MainBoard::setPressureAdvance(const gcode::Command& command)
{
    if (ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    float seconds = command.advance_s;
    if (seconds > config_.pressure_advance_max_s) {
        seconds = config_.pressure_advance_max_s;
        reply("// limited: ADVANCE");
    }
    return ports_.motion.setPressureAdvance(seconds);
}

// X, Y and Z as the file reads them, where the last accepted line ends.
void MainBoard::reportPosition()
{
    char text[64];
    char* at = text;
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        const float mm = position_mm_[axis] - interpreter_.offset(axis);
        if (axis != 0) {
            *at++ = ' ';
        }
        *at++ = static_cast<char>('X' + axis);
        *at++ = ':';
        at = writeFixed(at, mm, 3);
    }
    *at = '\0';
    reply(text);
}

// `ok T:200.1 /200.0 B:60.0 /60.0`, without the part of a heater with no reading.
void MainBoard::reportTemperature()
{
    char text[64] = "ok";
    char* at = text + 2;
    const auto add = [&at](char letter, float celsius, float target) {
        *at++ = ' ';
        *at++ = letter;
        *at++ = ':';
        at = writeFixed(at, celsius, 1);
        *at++ = ' ';
        *at++ = '/';
        at = writeFixed(at, target, 1);
    };
    const HotendReading hotend = hotendReading();
    if (hotend.known) {
        add('T', hotend.celsius, static_cast<float>(hotend_c_));
    }
    const BedHeater::Reading bed = bed_.reading();
    if (bed.known) {
        add('B', bed.celsius, bed_.target());
    }
    *at = '\0';
    reply(text);
}

void MainBoard::reportInfo()
{
    char text[] = "FIRMWARE_NAME:Vertex FIRMWARE_VERSION:00000000";
    char* at = text + sizeof text - 1;
    for (uint32_t rest = settings_.firmware_version, i = 0; i < 8; ++i, rest >>= 4U) {
        *--at = "0123456789abcdef"[rest & 0xFU];
    }
    reply(text);
}

void MainBoard::poll()
{
    ports_.watchdog.feed();
    if (ports_.can.state() == hal::CanBusState::BusOff) {
        // The frame on the wire at a bus-off is lost without a report: a stop already handed to
        // the controller is owed again.
        estop_notify_pending_ = estop_notify_pending_ || estop_sent_;
        (void)ports_.can.recover();
    }
    hal::CanFrame frame;
    while (ports_.can.receive(frame)) {
        handleFrame(frame);
    }
    watchLink(); // after the frames, so that a waiting answer counts; before a line is judged
    char line[LINE_CAPACITY];
    while (ports_.console.readLine(line, sizeof line)) {
        runLine(line, ports_.console);
    }
    while (ports_.web_console.readLine(line, sizeof line)) {
        runLine(line, ports_.web_console);
    }
    pollBed();              // before the latch is looked at: its fault is a stop of this pass
    startStreamWhenReady(); // before the latch is looked at: a stop from an interrupt is seen
    if (ports_.latch.tripped() && state_ != core::TopState::Estop) {
        // Whatever tripped it, the hardware is stopped before the state is written.
        stopOutput();
        ports_.drivers.disable();
        ports_.endstops.disarm();
        homing_.cancel();
        ports_.motion.restart(); // the queue and the E not yet taken leave with it
        apply(core::Event::Estop);
        if (holding_) {
            dropHeld();
            held_by_->writeLine("!! estop");
        }
        facets_.activity = core::Activity::None;
        facets_.homed_mask = 0;
        if (jobActive()) {
            setJobMessage("// job ended: estop");
            finishJob(JobResult::Error);
        }
        if (ports_.latch.reason() != core::EstopReason::Remote && !estop_sent_) {
            estop_notify_pending_ = true;
        }
    }
    if (estop_notify_pending_) {
        trySendEstop();
    }
    stopForToolhead();
    sendFollowUp(); // before the next SYNC takes its place
    sendPeriodic();
    if (ports_.stream != nullptr && !updating()) {
        ports_.stream->poll(ports_.clock.now(), ports_.can); // after SYNC, which goes first
    }
    sendDriver(); // after what moved or stopped the drivers in this pass
    // A job does not print on without the heat it had: a resume would extrude cold.
    if (jobActive() && ending_ == JobResult::None && !ports_.latch.tripped() &&
        toolheadStatus() != core::Status::Ok && (hotend_c_ != 0 || bed_.target() > 0.0F)) {
        endJob(JobResult::Error, "!! job error: toolhead unavailable");
    }
    // A target does not outlast a stop, nor a toolhead that cannot take it.
    if (ports_.latch.tripped() || updating() || toolheadStatus() != core::Status::Ok) {
        dropHeatTargets();
    }
    sendFan();
    sendHeat();
    pollUpdate();
    pollDrivers();
    pollMotionBeat();
    finishMoveIfDone();
    releaseMotionIfStopped();
    runPending();
    retryHeld(); // the answer goes in the pass that makes the room or ends the moves
    pollJob();   // last: it takes the next line of the file as soon as the last is answered
}

} // namespace vertex::app
