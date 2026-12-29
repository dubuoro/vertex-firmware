#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/State.hpp"
#include "vertex/gcode/Parser.hpp"
#include "vertex/motion/BedMesh.hpp"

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

// The bed mesh, and what SAVE_CONFIG has to write.
struct MeshView
{
    motion::BedMesh mesh;
    bool known = false; // there is one, in use or not
    bool active = false;
    bool unsaved = false;
    bool gains_unsaved = false;
    float z_adjust = 0.0F; // the offset of Z over the saved one
    bool offset_unsaved = false;
    uint8_t revision = 0;   // another one after each change
    float area_min[2] = {}; // where a probing would go
    float area_max[2] = {};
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
    float fan_speed = 0.0F;           // the duty of the part cooler, 0 to 1
    float speed_factor = 1.0F;        // of M220
    float flow_factor = 1.0F;         // of M221
    bool absolute_coordinates = true; // G90, not G91
    bool absolute_extrude = true;     // M82, not M83
    JobView job_view;
    ProbeView probe;
    MeshView mesh;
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
