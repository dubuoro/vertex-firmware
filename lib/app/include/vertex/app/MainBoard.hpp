#pragma once

#include <cstdint>

#include "vertex/app/BedHeater.hpp"
#include "vertex/app/ExtrusionStream.hpp"
#include "vertex/app/Homing.hpp"
#include "vertex/app/JobSource.hpp"
#include "vertex/app/MeshProbe.hpp"
#include "vertex/app/ToolheadUpdate.hpp"
#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/FlashInterlock.hpp"
#include "vertex/core/Heartbeat.hpp"
#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/State.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/gcode/Interpreter.hpp"
#include "vertex/gcode/Parser.hpp"
#include "vertex/hal/IBlobStore.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/IConsole.hpp"
#include "vertex/hal/IDriverBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/IEndStops.hpp"
#include "vertex/hal/IJobFile.hpp"
#include "vertex/hal/IStepOutput.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"
#include "vertex/motion/Motion.hpp"
#include "vertex/storage/FlashGate.hpp"

namespace vertex::app
{

struct MainBoardPorts
{
    const hal::ITickSource& clock;
    hal::ICanBus& can;
    hal::IDriverEnable& drivers;
    hal::IDriverBus& driver_bus;
    hal::IWatchdog& watchdog;
    hal::IBoardReset& reset;
    hal::IStepOutput& steps;
    hal::IBlobStore& store;
    storage::FlashGate& flash;      // writes the copies `store` reads
    hal::IBlobStore& mesh_store;    // of the bed mesh, in a partition of its own
    storage::FlashGate& mesh_flash; // writes the copies `mesh_store` reads
    hal::IConsole& console;
    hal::IConsole& web_console; // the second source of command lines
    core::EstopLatch& latch;
    core::FlashInterlock& interlock;
    motion::Motion& motion; // its service() runs in the context the root gives it
    hal::IEndStops& endstops;
    hal::IHeaterSensor& bed_sensor; // the thermistor of the bed
    hal::IHeater& bed_heater;
    hal::IJobFile& job_file;                     // of the card, read by a job
    motion::IExtrusionSink* extrusion = nullptr; // where motion puts E
    ExtrusionStream* stream = nullptr;           // what sends it, of the same object on the board
};

struct MainBoardSettings
{
    uint32_t firmware_version; // the identifier of this build, compared at the handshake
    // The task watchdog: 5 s on the main board, with the outputs cut when it expires (state §4).
    core::Ticks watchdog_timeout;
    // The sense resistor of the TMC2209 drivers, which converts the configured current into IRUN:
    // 110 on both boards (hardware §1.2).
    uint16_t driver_sense_milliohm;
    // None in an image built without the toolhead's, which then refuses the update.
    ToolheadImage toolhead_image = {};
};

using core::JobResult;

// The composition root of the main board for the walking skeleton (#30): boot into INIT, read and
// validate the configuration, the handshake with the toolhead, IDLE, moves of up to three axes from
// console lines, and the e-stop path. It wires the modules by reference and owns the state; the
// state task of state §4 is poll().
class MainBoard
{
  public:
    MainBoard(const MainBoardPorts& ports, const MainBoardSettings& settings);

    // Starts the watchdog and reads the configuration. A bad configuration leaves ERROR (state §3).
    [[nodiscard]] core::Status init();
    // One pass of the state task.
    void poll();
    // A SDCARD_PRINT_FILE of the console of the web, by its path: a line holds no name this long.
    // The path is one that gcode::validPath() takes.
    void startFromWeb(const char* path);
    // The e-stop: latch, stop the step stream, cut the drivers, tell the toolhead. Does not wait
    // for the state task; callable from the e-stop interrupt on hardware.
    void estop(core::EstopReason reason);

    core::TopState state() const { return state_; }
    const core::Facets& facets() const { return facets_; }
    core::LinkState link() const { return link_; }
    JobResult jobResult() const { return job_result_; }
    // The job under way or the last one. The strings are empty when there is none.
    struct JobInfo
    {
        const char* file;
        const char* message; // of a job that ended in an error
        uint32_t position;   // bytes of the file taken
        uint32_t size;       // of the file, 0 until known
        uint32_t total_s;
        uint32_t print_s; // the total without the pauses
    };
    JobInfo jobInfo() const;
    // The state the toolhead last reported in its hello, which answers every one the main board
    // sends (link §2). Not known until the first answer, and not cleared by a silence.
    // The update under way, or done and waiting for the reset of this board: no link is kept, and
    // nothing else may reset the board.
    bool updating() const { return update_.active() || update_.step() == UpdateStep::Done; }
    bool toolheadKnown() const { return toolhead_known_; }
    // Whether the toolhead holds a map of this board's clock, as its last hello said (time §3).
    bool toolheadSynced() const { return link_ == core::LinkState::Up && toolhead_synced_; }
    core::TopState toolheadState() const { return toolhead_state_; }
    // Whole degrees Celsius, 0 is off. A target over proto::MAX_HEAT_C is refused, and one above 0
    // with the board not in IDLE or ACTIVE or the toolhead unavailable or not synced. Cleared at
    // every stop.
    [[nodiscard]] core::Status setHotendTarget(uint8_t celsius);
    uint8_t hotendTarget() const { return hotend_c_; }
    // The last report of the toolhead; unknown when it is older than HOTEND_STALE.
    struct HotendReading
    {
        bool known = false;
        float celsius = 0.0F;
        float power = 0.0F; // the duty of the heater, 0 to 1
    };
    HotendReading hotendReading() const;
    // 0 is off. A target over bedHighestTarget() is refused, and one above 0 with the board not in
    // IDLE or ACTIVE, the toolhead unavailable or a flash write under way. Cleared as the hotend's.
    // With `calibrate`, the target is tuned at (#263) and the same is asked of the board.
    [[nodiscard]] core::Status setBedTarget(float celsius, bool calibrate = false);
    float bedTarget() const { return bed_.target(); }
    float bedHighestTarget() const { return bed_.highestTarget(); }
    BedHeater::Reading bedReading() const { return bed_.reading(); }
    const core::MachineConfig& config() const { return config_; }
    // Where the last accepted line ends.
    float position(uint8_t axis) const { return position_mm_[axis]; }
    // Machine position minus the position a file reads (G92).
    float offset(uint8_t axis) const { return interpreter_.offset(axis); }
    float speedFactor() const { return interpreter_.speedFactor(); }
    float flowFactor() const { return interpreter_.flowFactor(); }
    // The modes of the file while a job is under way, else those of the web console.
    bool absoluteCoordinates() const { return !interpreter_.relative(shownSource()); }
    bool absoluteExtrude() const { return !interpreter_.relativeE(shownSource()); }
    // The duty of the part cooler, 0 to 1. 0 where the toolhead has cut it.
    float fanSpeed() const;
    // The mesh being probed by hand: the present height and the nearest ones tried around it.
    struct ProbeInfo
    {
        bool active = false;
        float z = 0.0F;
        bool has_lower = false;
        float lower = 0.0F;
        bool has_upper = false;
        float upper = 0.0F;
    };
    ProbeInfo probeInfo() const;
    // The bed mesh, and what SAVE_CONFIG has to write.
    struct MeshInfo
    {
        const motion::BedMesh* mesh; // nullptr with none
        bool active;                 // in use
        bool unsaved;                // not as in the flash, a removed one too
        bool gains_unsaved;
        float z_adjust_mm;   // the offset of Z over the saved one
        bool offset_unsaved; // asked to be saved
        uint8_t revision;    // another one after each change of the others
    };
    MeshInfo meshInfo() const;

  private:
    void apply(core::Event event);
    void handleFrame(const hal::CanFrame& frame);
    void reportToolheadDrops(uint32_t dropped);
    void trySendEstop();
    void runLine(const char* line, hal::IConsole& from);
    // The rest of runLine, of a command of the console of reply_.
    void dispatch(const gcode::Command& command);
    // A line of a console while a job runs: it tunes the job and moves nothing.
    void runOperatorLine(const gcode::Command& command);
    void runPending();
    [[nodiscard]] core::Status startJob(const gcode::Command& command);
    [[nodiscard]] core::Status pauseJob();
    [[nodiscard]] core::Status resumeJob();
    // Ends the job: the move under way is braked and what is queued dropped, then finishJob().
    void endJob(JobResult result, const char* why);
    void stopJob();
    void dropWaitingTargets();            // an operator line that waits to heat sets 0 instead
    void setJobMessage(const char* text); // said when the job has ended
    void finishJob(JobResult result);
    void pollJob();
    bool jobActive() const { return facets_.job != core::JobState::None; }
    // The sources of interpreter_: 0 the serial console, 1 the web one, 2 the file.
    uint8_t shownSource() const { return jobActive() ? 2U : 1U; }
    // Answers the line being run, on the console it came from.
    void reply(const char* text) { reply_->writeLine(text); }
    // A line that answers no command goes to every console.
    void notify(const char* text);
    // Whether the line has to wait, for room in the queue or for the moves to end.
    bool mustWait(const gcode::Command& command) const;
    // Runs a line that does not have to wait, and answers it; a G4 is held and answered later.
    void perform(gcode::Command command);
    void retryHeld();
    void dropHeld();
    void reportIgnored(const char* word);
    void reportPosition();
    void reportTemperature();
    [[nodiscard]] core::Status setHotend(float celsius);
    void reportInfo();
    [[nodiscard]] core::Status setLimits(const gcode::Command& command);
    [[nodiscard]] core::Status setPressureAdvance(const gcode::Command& command);
    [[nodiscard]] core::Status startMove(const gcode::Command& command);
    [[nodiscard]] core::Status declarePosition(const gcode::Command& command);
    [[nodiscard]] core::Status startHoming(const gcode::Command& command);
    [[nodiscard]] core::Status resetToolhead();
    [[nodiscard]] core::Status startUpdate();
    void pollUpdate();
    [[nodiscard]] core::Status pauseMove();
    [[nodiscard]] core::Status resumeMove();
    bool moving() const;
    bool homing() const;
    // From BED_MESH_CALIBRATE to the last lift, at rest between its moves too.
    bool probing() const;
    // A move, one of a probing included, or a homing: the stream is, or is about to be, running.
    bool underway() const;
    [[nodiscard]] core::Status configureDrivers();
    [[nodiscard]] core::Status checkDrivers();
    void stopStream(); // of the move that ended; the state stays
    void endMove();
    void pollDrivers();
    void driverLost();
    void pollMotionBeat();
    void startStreamWhenReady();
    void finishMoveIfDone();
    bool approachFired() const;
    void pollHoming();
    void advanceHoming();
    static bool takenWhileProbing(gcode::CommandType type);
    [[nodiscard]] core::Status startProbing(const gcode::Command& command);
    [[nodiscard]] core::Status probeReady();
    [[nodiscard]] core::Status probeLeg(float x_mm, float y_mm, float z_mm, float feed_mm_s);
    [[nodiscard]] core::Status probeTravel();
    [[nodiscard]] core::Status testMesh(const gcode::Command& command);
    [[nodiscard]] core::Status acceptPoint();
    [[nodiscard]] core::Status abortProbing();
    void finishProbeMove();
    [[nodiscard]] core::Status startCalibration(const gcode::Command& command);
    void pollCalibration();
    void loadMesh();
    [[nodiscard]] core::Status useMesh(bool on);
    [[nodiscard]] core::Status removeMesh();
    [[nodiscard]] core::Status setZOffset(const gcode::Command& command);
    [[nodiscard]] core::Status keepZOffset();
    void tellZOffset(const char* text, float mm);
    [[nodiscard]] core::Status save();
    [[nodiscard]] core::Status saveMesh();
    // Writes a blob to `copy` and reads it into `back` to prove it.
    [[nodiscard]] core::Status writeCopy(storage::FlashGate& flash, hal::IBlobStore& store,
                                         uint8_t copy, const uint8_t* blob, uint8_t* back,
                                         size_t size);
    // Writes the calibrated gains to the copy not in use, and resets the board (#263).
    [[nodiscard]] core::Status saveConfig();
    void finishCalibration(const thermal::PidGains& found);
    void sendPeriodic();
    void sendFollowUp();
    void sendDriver();
    void sendFan();
    void sendHeat();
    void dropHeatTargets();
    // The claim of the motion side of the interlock (ADR 0014), held by moves and by a hot bed.
    [[nodiscard]] core::Status claimMotion();
    void pollBed();
    // Every stop of the step output goes through here: E stops with it.
    void stopOutput();
    void watchLink();
    void stopForToolhead();
    void stopForStream(proto::StreamStop reason);
    void reportThermalStop(core::EstopReason reason);
    core::Status toolheadStatus() const;
    void releaseMotionIfStopped();

    // A planner that has not run for this long, with a move under way, is hung: the stream it
    // prepared ahead lasts 0.27 to 0.41 s at 30 mm/s, which is too long to wait (#26). Its pass is
    // 1 ms; the value is not yet measured against the longest pass under load (#26).
    static constexpr core::Ticks MOTION_BEAT_LIMIT{40'000}; // 20 ms of 0.5 us ticks
    // One driver is asked this often, at rest or moving, in turn: each one every three periods
    // (#133).
    static constexpr core::Ticks DRIVER_READ_PERIOD{200'000}; // 100 ms
    static constexpr core::Ticks HOTEND_STALE{4'000'000};     // 2 s, four reports
    static constexpr float HOTEND_REACHED_C = 2.0F;           // the band that ends an M109
    // shortcut: a target under this is not waited for, as a warm room never cools to it.
    static constexpr uint8_t HOTEND_WAIT_MIN_C = 50;
    static constexpr float BED_WAIT_MIN_C = 35.0F;               // the same, for the bed
    static constexpr core::Ticks CALIBRATE_LIMIT{2'400'000'000}; // 20 minutes
    static constexpr uint8_t BED = 0;                            // of the results of a calibration
    static constexpr uint8_t HOTEND = 1;

    MainBoardPorts ports_;
    MainBoardSettings settings_;
    BedHeater bed_;
    core::HeartbeatWatch motion_watch_{MOTION_BEAT_LIMIT};
    Homing homing_;
    MeshProbe probe_;
    motion::BedMesh meshes_[2]; // the mesh of the board, if any, and the one being probed
    uint8_t mesh_slot_ = 0;     // of the first
    bool has_mesh_ = false;
    bool mesh_active_ = false;  // in use
    bool mesh_stored_ = false;  // the flash holds one, this or an older one
    bool mesh_unsaved_ = false; // the flash is not as this
    uint8_t mesh_revision_ = 0;
    float z_offset_mm_ = 0.0F;   // in use: the saved one and the adjustment over it
    float z_saved_mm_ = 0.0F;    // in the flash
    float z_to_save_mm_ = 0.0F;  // for the next SAVE_CONFIG
    uint32_t mesh_sequence_ = 0; // of the copy in use
    uint8_t mesh_copy_ = 1;
    enum class ProbeEnd : uint8_t { No, Done, Aborted }; // what the move under way ends
    ProbeEnd probe_end_ = ProbeEnd::No;
    bool probe_moving_ = false;
    bool probe_arrives_ = false; // the move under way goes to another point
    ToolheadUpdate update_;
    hal::IConsole* update_by_ = nullptr; // who typed the command
    UpdateStep update_shown_ = UpdateStep::Idle;
    core::Tick reset_at_{};
    bool reset_pending_ = false;
    gcode::Interpreter interpreter_;
    // The one line that waits (the host sends the next when it is answered).
    gcode::Command held_{};
    hal::IConsole* reply_;
    hal::IConsole* held_by_; // who is owed the answer of held_
    bool holding_ = false;
    bool dwelling_ = false; // held_ is a G4 whose time is running
    core::Tick dwell_end_{};
    bool heating_ = false; // held_ is an M109 whose temperature is awaited
    uint8_t awaited_c_ = 0;
    bool awaiting_bed_ = false; // the wait of heating_ is an M190
    bool calibrating_ = false;  // held_ is a PID_CALIBRATE whose relay runs
    uint8_t calibrating_heater_ = BED;
    uint8_t calibrate_c_ = 0; // the hotend target of the calibration
    core::Tick calibrate_end_{};
    bool hotend_found_ = false; // a PID_RESULT of the calibration under way
    thermal::PidGains hotend_result_{};
    thermal::PidGains tuned_[2]{}; // kept for SAVE_CONFIG
    bool has_tuned_[2] = {false, false};
    uint32_t sequence_ = 0; // of the copy the configuration was read from
    int copy_ = 0;
    float awaited_bed_c_ = 0.0F;
    float e_mm_ = 0.0F; // the E the file reads where the last accepted line ends
    JobSource job_;
    JobResult job_result_ = JobResult::None;
    JobResult ending_ = JobResult::None; // not None while the move of an ended job stops
    char job_message_[96] = {};          // said when the job has ended
    char job_path_[gcode::PATH_CAPACITY] = {};
    core::Tick job_start_{};
    core::Tick job_end_{};
    core::Tick job_paused_at_{};
    uint64_t job_paused_ticks_ = 0;                // of the pauses that are over
    enum class Drop : uint8_t { No, Asked, Done }; // of what an ended job had queued
    Drop job_drop_ = Drop::No;
    gcode::Command pending_{}; // an operator line that waits for room, ahead of the file
    hal::IConsole* pending_by_ = nullptr;
    core::TopState state_ = core::TopState::Init;
    core::Facets facets_{};
    core::LinkState link_ = core::LinkState::Down;
    bool toolhead_known_ = false;
    bool toolhead_synced_ = false;
    core::Tick heard_{};     // the last hello of a toolhead of this build
    bool lost_said_ = false; // "toolhead link up" follows a loss that was said, alone
    core::TopState toolhead_state_ = core::TopState::Init;
    core::MachineConfig config_{};
    bool config_ok_ = false;
    float position_mm_[core::AXIS_COUNT] = {0.0F, 0.0F, 0.0F};
    core::Tick next_send_{};
    uint8_t sync_seq_ = 0;
    bool hello_sent_ = false;    // in INIT, with MAIN_BOOT ahead of it (ADR 0029)
    bool follow_up_due_ = false; // the tick of the last SYNC is not sent yet
    bool driver_due_ = false;    // the toolhead is owed the setup of its driver
    bool driver_said_on_ = false;
    bool fan_due_ = false; // the toolhead is owed the duty of the part cooler
    uint8_t fan_said_ = 0;
    uint8_t hotend_c_ = 0;       // the target of the hotend
    float hotend_read_c_ = 0.0F; // of the last TEMP
    uint8_t hotend_duty_ = 0;
    bool hotend_reported_ = false;
    core::Tick hotend_read_at_{};
    bool heat_due_ = false;
    uint8_t heat_said_ = 0;
    core::Tick next_driver_read_{};
    bool driver_lost_ = false; // until the drivers are set up again
    uint8_t next_driver_ = 0;
    bool estop_notify_pending_ = false;
    bool estop_sent_ = false;
    bool motion_claimed_ = false;
    bool stream_started_ = false;
    bool extruding_ = false;    // the moves under way carry E
    bool leg_approach_ = false; // the leg of the homing under way ends when its switch fires
};

} // namespace vertex::app
