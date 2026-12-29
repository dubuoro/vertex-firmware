// The job: a file of the card run as a third console (#294, #295, #297). Design: state §3.
#include <cstring>

#include "vertex/app/MainBoard.hpp"
#include "vertex/app/job_text.hpp"

namespace vertex::app
{

namespace
{

// The lines of a console a job takes: they tune it, pause it or end it, and move nothing.
bool tunesAJob(gcode::CommandType type)
{
    switch (type) {
    case gcode::CommandType::EmergencyStop:
    case gcode::CommandType::Pause:
    case gcode::CommandType::Resume:
    case gcode::CommandType::CancelPrint:
    case gcode::CommandType::HotendTarget:
    case gcode::CommandType::BedTarget:
    case gcode::CommandType::HeatersOff:
    case gcode::CommandType::Fan:
    case gcode::CommandType::SpeedFactor:
    case gcode::CommandType::FlowFactor:
    case gcode::CommandType::Limits:
    case gcode::CommandType::PressureAdvance:
    case gcode::CommandType::ZOffset:
    case gcode::CommandType::ZOffsetKeep:
    case gcode::CommandType::ReportTemp:
    case gcode::CommandType::ReportPosition:
    case gcode::CommandType::ReportInfo:
    case gcode::CommandType::Ignored:
        return true;
    default:
        return false;
    }
}

// Lines of the file taken in one pass at most: those answered at once would hold the state task.
constexpr uint8_t LINES_PER_PASS = 8;

} // namespace

void MainBoard::runOperatorLine(const gcode::Command& command)
{
    if (!tunesAJob(command.type)) {
        reply("!! busy");
        return;
    }
    if (mustWait(command)) {
        if (pending_by_ != nullptr) {
            reply("!! busy");
            return;
        }
        pending_ = command;
        pending_by_ = reply_;
        return;
    }
    perform(command);
    // A wait of the file is now for the target the operator set, not the one it asked for.
    if (!holding_ || held_by_ != &job_ || !heating_) {
        return;
    }
    if (command.type == gcode::CommandType::HotendTarget && !awaiting_bed_) {
        awaited_c_ = hotend_c_;
        if (hotend_c_ < HOTEND_WAIT_MIN_C) {
            dropHeld();
            job_.answered();
        }
    } else if (command.type == gcode::CommandType::BedTarget && awaiting_bed_) {
        awaited_bed_c_ = bed_.target();
        if (awaited_bed_c_ < BED_WAIT_MIN_C) {
            dropHeld();
            job_.answered();
        }
    }
}

void MainBoard::runPending()
{
    if (pending_by_ == nullptr) {
        return;
    }
    reply_ = pending_by_;
    if (ports_.latch.tripped()) {
        reply("!! estop");
    } else if (mustWait(pending_)) {
        return;
    } else {
        perform(pending_);
    }
    pending_by_ = nullptr;
}

core::Status MainBoard::startJob(const gcode::Command& command)
{
    if (state_ != core::TopState::Idle || jobActive() || holding_ || ports_.latch.tripped() ||
        updating()) {
        return core::Status::Rejected;
    }
    job_.start(command.path);
    std::memcpy(job_path_, command.path, sizeof job_path_);
    job_start_ = ports_.clock.now();
    job_paused_ticks_ = 0;
    interpreter_.reset(2);
    facets_.job = core::JobState::Running;
    job_result_ = JobResult::None;
    ending_ = JobResult::None;
    job_drop_ = Drop::No;
    return core::Status::Ok;
}

core::Status MainBoard::pauseJob()
{
    if (facets_.job != core::JobState::Running || ending_ != JobResult::None) {
        return core::Status::Rejected;
    }
    if (moving()) {
        const core::Status status = pauseMove();
        if (status != core::Status::Ok) {
            return status;
        }
    }
    facets_.job = core::JobState::Paused;
    job_paused_at_ = ports_.clock.now();
    return core::Status::Ok;
}

core::Status MainBoard::resumeJob()
{
    if (facets_.job != core::JobState::Paused || ending_ != JobResult::None) {
        return core::Status::Rejected;
    }
    // A brake under way is waited for; one that left nothing to hold has nothing to play.
    if (moving() && ports_.motion.pauseState() != motion::PauseState::None) {
        const core::Status status = resumeMove();
        if (status != core::Status::Ok) {
            return status;
        }
    }
    facets_.job = core::JobState::Running;
    job_paused_ticks_ += ports_.clock.now().count() - job_paused_at_.count();
    return core::Status::Ok;
}

// Counts are subtracted in 64 bits: a duration of Ticks ends at 35.8 minutes.
MainBoard::JobInfo MainBoard::jobInfo() const
{
    constexpr uint64_t PER_SECOND = 2'000'000;
    if (job_path_[0] == '\0') {
        return {"", "", 0, 0, 0, 0}; // none yet, or cleared
    }
    const core::Tick end = jobActive() ? ports_.clock.now() : job_end_;
    const uint64_t total = end.count() - job_start_.count();
    uint64_t paused = job_paused_ticks_;
    if (facets_.job == core::JobState::Paused) {
        paused += end.count() - job_paused_at_.count();
    }
    return {job_path_,
            job_result_ == JobResult::Error ? job_message_ : "",
            job_.position(),
            ports_.job_file.size(),
            static_cast<uint32_t>(total / PER_SECOND),
            static_cast<uint32_t>((total - paused) / PER_SECOND)};
}

void MainBoard::dropWaitingTargets()
{
    if (pending_by_ != nullptr && (pending_.type == gcode::CommandType::HotendTarget ||
                                   pending_.type == gcode::CommandType::BedTarget)) {
        pending_.celsius = 0.0F;
    }
}

void MainBoard::setJobMessage(const char* text)
{
    std::strncpy(job_message_, text, sizeof job_message_ - 1U);
}

void MainBoard::endJob(JobResult result, const char* why)
{
    ending_ = result;
    setJobMessage(why);
    if (holding_ && held_by_ == &job_) {
        dropHeld(); // or it would join the queue that is about to be dropped
    }
    job_.stop();
    dropWaitingTargets();
    dropHeatTargets();
}

// The move of an ended job is braked along its path and the rest dropped, so that the position
// stays true. The brake is still on its way to the pins then: the move ends as any other, when the
// ring has drained.
void MainBoard::stopJob()
{
    if (homing()) {
        endMove();
    }
    if (job_drop_ == Drop::Asked) {
        if (ports_.motion.dropping()) {
            return;
        }
        // Ended meanwhile, by a lost driver, the position is lost with it.
        for (uint8_t a = 0; moving() && a < core::AXIS_COUNT; ++a) {
            position_mm_[a] = ports_.motion.droppedAt(a);
        }
        job_drop_ = Drop::Done;
    }
    if (moving()) {
        if (job_drop_ == Drop::Done) {
            return;
        }
        const motion::PauseState pause = ports_.motion.pauseState();
        if (pause == motion::PauseState::Held) {
            if (ports_.motion.drop() == core::Status::Ok) {
                job_drop_ = Drop::Asked;
            }
        } else if (pause == motion::PauseState::None && !ports_.motion.idle()) {
            (void)pauseMove();
        }
        return;
    }
    finishJob(ending_);
}

void MainBoard::finishJob(JobResult result)
{
    job_.stop();
    job_end_ = ports_.clock.now();
    if (facets_.job == core::JobState::Paused) {
        job_paused_ticks_ += job_end_.count() - job_paused_at_.count();
    }
    facets_.job = core::JobState::None;
    job_result_ = result;
    ending_ = JobResult::None;
    job_drop_ = Drop::No;
    if (result != JobResult::Complete && !ports_.latch.tripped()) {
        (void)ports_.motion.setFan(0);
    }
    notify(job_message_);
}

void MainBoard::pollJob()
{
    if (!jobActive() || ports_.latch.tripped()) {
        return; // a stop ends it where the latch is taken
    }
    if (ending_ != JobResult::None) {
        stopJob();
        return;
    }
    char why[96];
    if (driver_lost_ || job_.fault() != JobSource::Fault::None || job_.refusal()[0] != '\0') {
        const char* said = "driver lost";
        if (job_.fault() == JobSource::Fault::Read) {
            said = "read failed";
        } else if (job_.fault() == JobSource::Fault::LineTooLong) {
            said = "line too long";
        } else if (job_.refusal()[0] != '\0') {
            said = job_.refusal();
        }
        composeJobText(why, sizeof why, "!! job error at line ", job_.line(), said);
        endJob(JobResult::Error, why);
        return;
    }
    if (holding_ || pending_by_ != nullptr) {
        return;
    }
    if (job_.finished()) {
        if (!underway() && facets_.job == core::JobState::Running) {
            setJobMessage("// job complete");
            finishJob(JobResult::Complete);
        }
        return;
    }
    char line[96];
    for (uint8_t i = 0;
         i < LINES_PER_PASS && ending_ == JobResult::None &&
         facets_.job == core::JobState::Running && !holding_ && job_.readLine(line, sizeof line);
         ++i) {
        runLine(line, job_);
    }
}

} // namespace vertex::app
