#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/State.hpp"
#include "vertex/gcode/Parser.hpp"

namespace vertex::web
{

constexpr uint8_t AXES = 3;

// The job under way or the last one; the strings are empty when there is none.
struct JobView
{
    core::JobResult result = core::JobResult::None;
    uint32_t position = 0; // bytes of the file taken
    uint32_t size = 0;
    uint32_t total_s = 0;
    uint32_t print_s = 0; // without the pauses
    char file[gcode::PATH_CAPACITY] = {};
    char message[96] = {};
};

// A mesh being probed by hand: the present height and the nearest ones tried around it.
struct ProbeView
{
    bool active = false;
    float z = 0.0F;
    bool has_lower = false;
    float lower = 0.0F;
    bool has_upper = false;
    float upper = 0.0F;
};

// What the interface shows of the machine, read at one moment.
struct Snapshot
{
    core::TopState state = core::TopState::Init;
    core::JobState job = core::JobState::None;
    uint8_t homed_mask = 0;          // bit 0 X, bit 1 Y, bit 2 Z
    float position[AXES] = {};       // commanded, in machine mm
    float gcode_position[AXES] = {}; // as a file reads it
    float axis_minimum[AXES] = {};
    float axis_maximum[AXES] = {};
    float max_velocity = 0.0F;
    float max_accel = 0.0F;
    float hotend_c = 0.0F; // 0 with no reading
    float hotend_target_c = 0.0F;
    float hotend_power = 0.0F; // the duty of the heater, 0 to 1
    float bed_c = 0.0F;        // 0 with no reading
    float bed_target_c = 0.0F;
    float bed_power = 0.0F;
    float bed_max_target_c = 0.0F;
    JobView job_view;
    ProbeView probe;
};

// The machine as the web layer sees it, implemented by the composition root. No call blocks.
class IMachine
{
  public:
    virtual void read(Snapshot& out) = 0;
    // Hands one command line to the console of the web; false when it cannot be taken now.
    [[nodiscard]] virtual bool submit(const char* line) = 0;
    // The next line written to that console, false when there is none.
    [[nodiscard]] virtual bool answer(char* out, size_t capacity) = 0;
    // Starts the job of a file, as a line of this console that names it: answered by answer().
    // False when it cannot be taken now.
    [[nodiscard]] virtual bool start(const char* path) = 0;
    // The e-stop, at once: it does not wait behind the lines.
    virtual void stop() = 0;
    // A chip reset (state §6).
    virtual void restart() = 0;

  protected:
    ~IMachine() = default;
};

// Where the messages to the clients go. A client that is not there is the sink's to drop.
class ISink
{
  public:
    virtual void send(uint8_t client, const char* message, size_t length) = 0;

  protected:
    ~ISink() = default;
};

} // namespace vertex::web
