#include "vertex/app/MainBoard.hpp"

#include <cmath>

#include "vertex/app/config_validation.hpp"
#include "vertex/app/state_table.hpp"
#include "vertex/proto/Messages.hpp"
#include "vertex/proto/Tmc2209.hpp"
#include "vertex/storage/MachineConfigBlob.hpp"

namespace vertex::app
{

namespace
{

constexpr size_t LINE_CAPACITY = 96;

const char* errorText(core::Status status)
{
    switch (status) {
    case core::Status::ParseError:
        return "!! parse";
    case core::Status::Unsupported:
        return "!! unsupported";
    case core::Status::Rejected:
        return "!! rejected";
    case core::Status::TravelLimitsRange:
        return "!! travel";
    case core::Status::SpeedRange:
        return "!! speed";
    default:
        return "!! error";
    }
}

} // namespace

MainBoard::MainBoard(const MainBoardPorts& ports, const MainBoardSettings& settings)
    : ports_(ports), settings_(settings)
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
    uint32_t sequence = 0;
    int which = 0;
    if (status == core::Status::Ok) {
        status = storage::chooseCopy(a, b, config_, sequence, which);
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
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        status = proto::tmc2209::configure(
            ports_.driver_bus, axis, config_.axes[axis].run_current_ma,
            config_.axes[axis].hold_current_ma, settings_.driver_sense_milliohm);
        if (status != core::Status::Ok) {
            apply(core::Event::InitFail);
            return status;
        }
    }
    config_ok_ = true;
    return core::Status::Ok;
}

void MainBoard::estop(core::EstopReason reason)
{
    ports_.latch.trip(reason);
    ports_.steps.abort();
    ports_.drivers.disable();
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
    switch (proto::classify(frame)) {
    case proto::MessageType::Estop:
        // The other board stopped: the same hardware effects, and no frame back.
        ports_.latch.trip(core::EstopReason::Remote);
        ports_.steps.abort();
        ports_.drivers.disable();
        break;
    case proto::MessageType::HelloToolhead:
        if (state_ == core::TopState::Init && config_ok_) {
            if (proto::helloVersion(frame) == settings_.firmware_version) {
                apply(core::Event::InitOk);
                link_ = core::LinkState::Up;
                next_send_ = ports_.clock.now();
            } else {
                apply(core::Event::InitFail);
            }
        }
        break;
    default:
        break;
    }
}

void MainBoard::sendPeriodic()
{
    const core::Tick now = ports_.clock.now();
    if (now < next_send_) {
        return;
    }
    hal::CanFrame frame;
    if (state_ == core::TopState::Init && config_ok_) {
        // No answer is not an error yet: the main board stays in INIT and asks again (state §8).
        frame = proto::makeHello(proto::MessageId::HelloMain, settings_.firmware_version);
    } else if (state_ == core::TopState::Idle || state_ == core::TopState::Active) {
        frame = proto::makeSync(now);
    } else {
        return;
    }
    if (ports_.can.send(frame) == core::Status::Ok) {
        next_send_ = now + proto::SYNC_PERIOD;
    }
}

core::Status MainBoard::startMove(const gcode::Command& command)
{
    // The machine is stopped and ready, or nothing starts (state §3: `start` only from IDLE).
    core::TopState next = state_;
    // The latch too: a stop of this same pass has not reached the state yet.
    if (ports_.latch.tripped() ||
        transition(state_, core::Event::Start, next) != core::Status::Ok) {
        return core::Status::Rejected;
    }
    if (command.axis_mask != 1 && command.axis_mask != 2 && command.axis_mask != 4) {
        return core::Status::Unsupported; // one axis at a time in the skeleton
    }
    if (!command.has_feed) {
        return core::Status::ParseError;
    }
    uint8_t axis = 0;
    while ((command.axis_mask & (1U << axis)) == 0) {
        ++axis;
    }
    const core::AxisConfig& cfg = config_.axes[axis];
    const float target = command.value_mm[axis];
    if (!(target >= cfg.min_mm && target <= cfg.max_mm)) {
        return core::Status::TravelLimitsRange;
    }
    const float speed = command.feed_mm_min / 60.0F;
    if (!(speed > 0.0F && speed <= cfg.max_speed_mm_s)) {
        return core::Status::SpeedRange;
    }
    const float delta = target - position_mm_[axis];
    const bool positive = delta > 0.0F;
    const core::Status planned =
        move_.plan(axis, std::fabs(delta), positive != cfg.invert_direction, cfg.steps_per_mm,
                   speed, cfg.max_accel_mm_s2);
    if (planned != core::Status::Ok) {
        return planned;
    }
    if (move_.totalSteps() == 0) {
        return core::Status::Ok; // already there
    }
    // The only path that starts the stream (ADR 0014): a flash write in progress refuses it, and
    // the sender repeats the line.
    if (ports_.interlock.claimMotion() != core::Status::Ok) {
        return core::Status::Rejected;
    }
    motion_claimed_ = true;
    const core::Status started = ports_.steps.start(move_.filler());
    if (started != core::Status::Ok) {
        releaseMotionIfStopped();
        return started;
    }
    ports_.drivers.enable();
    state_ = next;
    facets_.activity = core::Activity::Moving;
    move_axis_ = axis;
    move_target_mm_ = target;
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
    // TODO(#98): the restarted toolhead waits in INIT until the main board restarts too.
    return ports_.can.send(proto::makeReset());
}

void MainBoard::finishMoveIfDone()
{
    if (state_ != core::TopState::Active || facets_.activity != core::Activity::Moving ||
        ports_.latch.tripped()) {
        return;
    }
    // The move is done when its last pulse has left the ring, not when it was last written. One
    // that has drained is done even if the output stopped since: nothing was lost.
    if (move_.idleBuffers() >= hal::STEP_DRAIN_FILLS) {
        ports_.steps.abort();
        position_mm_[move_axis_] = move_target_mm_;
        facets_.activity = core::Activity::None;
        apply(core::Event::Done);
    } else if (!ports_.steps.running()) {
        // The output stopped without being told to: steps were lost, and so was the position.
        estop(core::EstopReason::StepStream);
    }
}

// Released only once the stream reads as stopped, so an abort from an interrupt releases nothing.
void MainBoard::releaseMotionIfStopped()
{
    if (motion_claimed_ && !ports_.steps.running()) {
        ports_.interlock.releaseMotion();
        motion_claimed_ = false;
    }
}

void MainBoard::runLine(const char* line)
{
    gcode::Command command;
    core::Status status = gcode::parseLine(line, command);
    if (status == core::Status::Ok) {
        switch (command.type) {
        case gcode::CommandType::None:
            return;
        case gcode::CommandType::EmergencyStop:
            estop(core::EstopReason::Console);
            break;
        case gcode::CommandType::Move:
            status = startMove(command);
            break;
        case gcode::CommandType::ToolheadReset:
            status = resetToolhead();
            break;
        }
    }
    ports_.console.writeLine(status == core::Status::Ok ? "ok" : errorText(status));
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
    char line[LINE_CAPACITY];
    while (ports_.console.readLine(line, sizeof line)) {
        runLine(line);
    }
    if (ports_.latch.tripped() && state_ != core::TopState::Estop) {
        // Whatever tripped it, the hardware is stopped before the state is written.
        ports_.steps.abort();
        ports_.drivers.disable();
        apply(core::Event::Estop);
        facets_.activity = core::Activity::None;
        facets_.homed_mask = 0;
        facets_.job = core::JobState::None;
        if (ports_.latch.reason() != core::EstopReason::Remote && !estop_sent_) {
            estop_notify_pending_ = true;
        }
    }
    if (estop_notify_pending_) {
        trySendEstop();
    }
    sendPeriodic();
    finishMoveIfDone();
    releaseMotionIfStopped();
}

} // namespace vertex::app
