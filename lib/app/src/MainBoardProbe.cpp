// The mesh probed by hand: ACTIVE and PROBING from its first move to its last (#333, state §3).
#include <cmath>

#include "vertex/app/MainBoard.hpp"
#include "vertex/app/fixed_text.hpp"
#include "vertex/app/state_table.hpp"

namespace vertex::app
{

namespace
{

constexpr float TRAVEL_MM_S = 100.0F;
constexpr float Z_MM_S = 5.0F;

char* add(char* at, const char* text)
{
    while (*text != '\0') {
        *at++ = *text++;
    }
    return at;
}

} // namespace

bool MainBoard::probing() const
{
    return state_ == core::TopState::Active && facets_.activity == core::Activity::Probing;
}

// What a probing takes besides its own lines: nothing that moves an axis or lets go of one.
bool MainBoard::takenWhileProbing(gcode::CommandType type)
{
    switch (type) {
    case gcode::CommandType::EmergencyStop:
    case gcode::CommandType::MeshTest:
    case gcode::CommandType::MeshAccept:
    case gcode::CommandType::MeshAbort:
    case gcode::CommandType::HotendTarget:
    case gcode::CommandType::BedTarget:
    case gcode::CommandType::HeatersOff:
    case gcode::CommandType::ReportTemp:
    case gcode::CommandType::ReportPosition:
    case gcode::CommandType::ReportInfo:
    case gcode::CommandType::Absolute:
    case gcode::CommandType::Relative:
    case gcode::CommandType::ExtrudeAbsolute:
    case gcode::CommandType::ExtrudeRelative:
    case gcode::CommandType::SaveState:
    case gcode::CommandType::RestoreState:
        return true;
    default:
        return false;
    }
}

MainBoard::ProbeInfo MainBoard::probeInfo() const
{
    if (!probing()) {
        return {};
    }
    ProbeInfo info;
    info.active = true;
    info.z = probe_.z();
    info.has_lower = probe_.lower(info.lower);
    info.has_upper = probe_.upper(info.upper);
    return info;
}

core::Status MainBoard::startProbing(const gcode::Command& command)
{
    core::TopState next = state_;
    if (ports_.latch.tripped() ||
        transition(state_, core::Event::Start, next) != core::Status::Ok) {
        return core::Status::Rejected;
    }
    if (facets_.homed_mask != (1U << core::AXIS_COUNT) - 1U) {
        return core::Status::NotHomed;
    }
    const core::Status ready = probeReady();
    if (ready != core::Status::Ok) {
        return ready;
    }
    // The mesh in use stays as it is until the new one is whole.
    if (!probe_.begin(meshes_[1U - mesh_slot_], config_, command.points)) {
        return core::Status::TravelLimitsRange;
    }
    if (claimMotion() != core::Status::Ok) {
        return core::Status::Rejected;
    }
    state_ = next;
    facets_.activity = core::Activity::Probing;
    probe_end_ = ProbeEnd::No;
    return probeTravel();
}

// Asked before each move, as of a move from rest. A driver lost takes the position with it.
core::Status MainBoard::probeReady()
{
    const core::Status toolhead = toolheadStatus();
    if (toolhead != core::Status::Ok) {
        return toolhead;
    }
    const core::Status drivers = checkDrivers();
    if (drivers != core::Status::Ok && probing()) {
        endMove();
    }
    return drivers;
}

// Never corrected: it is the bed itself that is looked for.
core::Status MainBoard::probeLeg(float x_mm, float y_mm, float z_mm, float feed_mm_s)
{
    const float target[core::AXIS_COUNT] = {x_mm, y_mm, z_mm};
    const core::Status status = ports_.motion.submit(target, 0.0F, feed_mm_s, true);
    if (status != core::Status::Ok) {
        endMove();
        return status;
    }
    for (uint8_t axis = 0; axis < core::AXIS_COUNT; ++axis) {
        position_mm_[axis] = std::isnan(target[axis]) ? position_mm_[axis] : target[axis];
    }
    probe_moving_ = true;
    extruding_ = false;
    next_driver_read_ = ports_.clock.now() + DRIVER_READ_PERIOD;
    return core::Status::Ok;
}

// Up, over to the present point and down to the height the tries start from.
core::Status MainBoard::probeTravel()
{
    probe_arrives_ = true;
    core::Status status = core::Status::Ok;
    if (position_mm_[2] < MeshProbe::TRAVEL_Z_MM) {
        status = probeLeg(NAN, NAN, MeshProbe::TRAVEL_Z_MM, Z_MM_S);
    }
    if (status == core::Status::Ok) {
        status = probeLeg(probe_.x(), probe_.y(), NAN, TRAVEL_MM_S);
    }
    if (status == core::Status::Ok) {
        status = probeLeg(NAN, NAN, MeshProbe::TRAVEL_Z_MM, Z_MM_S);
    }
    return status;
}

core::Status MainBoard::testMesh(const gcode::Command& command)
{
    if (!probing() || ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    const core::Status ready = probeReady();
    if (ready != core::Status::Ok) {
        return ready;
    }
    // A height above is passed and come back to, so that every one is reached from over it.
    const float from = probe_.z();
    switch (probe_.test(command)) {
    case MeshProbe::Test::OutOfRange:
        return core::Status::TravelLimitsRange;
    case MeshProbe::Test::TooFarDown:
        return core::Status::ProbeStepRange;
    case MeshProbe::Test::Move:
        break;
    }
    const core::Status status = probe_.z() > from
                                    ? probeLeg(NAN, NAN, probe_.z() + MeshProbe::BOB_MM, Z_MM_S)
                                    : core::Status::Ok;
    return status == core::Status::Ok ? probeLeg(NAN, NAN, probe_.z(), Z_MM_S) : status;
}

core::Status MainBoard::acceptPoint()
{
    if (!probing() || ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    // Before the point is kept: a line that is refused can be typed again.
    const core::Status ready = probeReady();
    if (ready != core::Status::Ok) {
        return ready;
    }
    if (!probe_.accept()) {
        return core::Status::TravelLimitsRange;
    }
    if (probe_.next()) {
        return probeTravel();
    }
    // The state task alone submits, and it waited for the motion to be idle: this is taken.
    const uint8_t made = static_cast<uint8_t>(1U - mesh_slot_);
    const core::Status set = ports_.motion.setMesh(&meshes_[made]);
    if (set != core::Status::Ok) {
        endMove();
        return set;
    }
    mesh_slot_ = made;
    has_mesh_ = true;
    mesh_active_ = true;
    mesh_unsaved_ = true;
    ++mesh_revision_;
    probe_end_ = ProbeEnd::Done;
    return probeLeg(NAN, NAN, MeshProbe::TRAVEL_Z_MM, Z_MM_S);
}

// The nozzle is lifted first: it may be on the bed, or under zero. With no toolhead nothing moves,
// and the probing ends where it is: one that never comes back must not hold the board here.
core::Status MainBoard::abortProbing()
{
    if (!probing() || ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    if (toolheadStatus() != core::Status::Ok) {
        endMove();
        notify("// bed mesh: aborted");
        return core::Status::Ok;
    }
    const core::Status ready = probeReady();
    if (ready != core::Status::Ok) {
        return ready;
    }
    probe_end_ = ProbeEnd::Aborted;
    return probeLeg(NAN, NAN, MeshProbe::TRAVEL_Z_MM, Z_MM_S);
}

// The stream of one move ended; the probing itself only with its last one.
void MainBoard::finishProbeMove()
{
    if (probe_end_ != ProbeEnd::No) {
        endMove();
    } else {
        stopStream();
    }
    const core::Status drivers = checkDrivers();
    if (drivers != core::Status::Ok) {
        if (probing()) {
            endMove();
        }
        notify(errorText(drivers));
        return;
    }
    if (probe_end_ != ProbeEnd::No) {
        notify(probe_end_ == ProbeEnd::Done ? "// bed mesh: done" : "// bed mesh: aborted");
        return;
    }
    char text[80];
    if (probe_arrives_) {
        probe_arrives_ = false;
        char* at = add(text, "// bed mesh: point ");
        at = writeFixed(at, static_cast<float>(probe_.point()), 0);
        at = add(at, " of ");
        at = writeFixed(at, static_cast<float>(probe_.count()), 0);
        *at = '\0';
        notify(text);
    }
    char* at = add(text, "// Z position: ");
    float tried = 0.0F;
    at = probe_.lower(tried) ? writeFixed(at, tried, 3) : add(at, "??????");
    at = add(at, " --> ");
    at = writeFixed(at, probe_.z(), 3);
    at = add(at, " <-- ");
    at = probe_.upper(tried) ? writeFixed(at, tried, 3) : add(at, "??????");
    *at = '\0';
    notify(text);
}

} // namespace vertex::app
