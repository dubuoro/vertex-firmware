#include "vertex/web/Session.hpp"

#include <cstring>

namespace vertex::web
{

namespace
{

constexpr const char* OBJECTS[] = {
    "webhooks",      "print_stats",  "toolhead",     "gcode_move",     "heaters",
    "fan",           "idle_timeout", "pause_resume", "display_status", "virtual_sdcard",
    "motion_report", "system_stats", "configfile",   "extruder",       "heater_bed",
    "manual_probe",  "bed_mesh",     "gcode",
};
constexpr uint32_t OBJECT_COUNT = sizeof OBJECTS / sizeof OBJECTS[0];

constexpr bool same(const char* a, const char* b)
{
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

constexpr core::Ticks PUSH_PERIOD(2'000'000); // 1 s
constexpr core::Ticks SAVE_AFTER(4'000'000);  // 2 s after the last change

constexpr uint32_t maskOf(const char* name)
{
    uint32_t mask = 0;
    for (uint32_t i = 0; i < OBJECT_COUNT; ++i) {
        mask |= same(OBJECTS[i], name) ? 1U << i : 0U;
    }
    return mask;
}

// Pushed when they change and not each second: the mesh, and what is left to save.
constexpr uint32_t MESH_OBJECTS = maskOf("bed_mesh") | maskOf("configfile");

// The objects not pushed each second. The answer of the subscription holds them; `heaters` never
// changes, and a list sent again is a new one to the interface, which draws its chart anew (#278).
constexpr uint32_t fixedObjects()
{
    return maskOf("heaters") | maskOf("gcode") | MESH_OBJECTS;
}

// One row for each `y`, each of `nx` heights.
template <typename At>
void writeMatrix(Writer& out, uint8_t nx, uint8_t ny, At at)
{
    out.raw("[");
    for (uint8_t y = 0; y < ny; ++y) {
        out.raw(y == 0 ? "[" : ",[");
        for (uint8_t x = 0; x < nx; ++x) {
            if (x != 0) {
                out.raw(",");
            }
            out.number(at(x, y));
        }
        out.raw("]");
    }
    out.raw("]");
}

void writePair(Writer& out, float x, float y)
{
    out.raw("[");
    out.number(x);
    out.raw(",");
    out.number(y);
    out.raw("]");
}

void writeMesh(Writer& out, const MeshView& view)
{
    const motion::BedMesh& mesh = view.mesh;
    const auto probed = [&mesh](uint8_t x, uint8_t y) { return mesh.offset_mm[y][x]; };
    const uint8_t nx = mesh.points[0];
    const uint8_t ny = mesh.points[1];
    if (view.known && view.active) {
        out.raw("\"profile_name\":\"default\",\"mesh_min\":");
        writePair(out, mesh.min_mm[0], mesh.min_mm[1]);
        out.raw(",\"mesh_max\":");
        writePair(out, mesh.max_mm[0], mesh.max_mm[1]);
        out.raw(",\"probed_matrix\":");
        writeMatrix(out, nx, ny, probed);
        out.raw(",\"mesh_matrix\":");
        // The surface between the points too, as the planner follows it: 13 a side at the most.
        const uint8_t between = nx > 4 || ny > 4 ? 2 : 3;
        const uint8_t fine_x = static_cast<uint8_t>((nx - 1U) * between + 1U);
        const uint8_t fine_y = static_cast<uint8_t>((ny - 1U) * between + 1U);
        writeMatrix(out, fine_x, fine_y, [&](uint8_t x, uint8_t y) {
            const float tx = static_cast<float>(x) / static_cast<float>(fine_x - 1);
            const float ty = static_cast<float>(y) / static_cast<float>(fine_y - 1);
            return mesh.offset(mesh.min_mm[0] + (mesh.max_mm[0] - mesh.min_mm[0]) * tx,
                               mesh.min_mm[1] + (mesh.max_mm[1] - mesh.min_mm[1]) * ty);
        });
    } else {
        out.raw("\"profile_name\":\"\",\"mesh_min\":[0,0],\"mesh_max\":[0,0],"
                "\"probed_matrix\":[[]],\"mesh_matrix\":[[]]");
    }
    out.raw(",\"profiles\":{");
    if (view.known) {
        out.raw("\"default\":{\"points\":");
        writeMatrix(out, nx, ny, probed);
        out.raw(",\"mesh_params\":{}}");
    }
    out.raw("}");
}

bool sameProbe(const ProbeView& a, const ProbeView& b)
{
    const auto equal = [](float x, float y) { return !(x < y) && !(x > y); };
    return a.active == b.active && a.has_lower == b.has_lower && a.has_upper == b.has_upper &&
           equal(a.z, b.z) && equal(a.lower, b.lower) && equal(a.upper, b.upper);
}

const char* webhooksState(core::TopState state)
{
    switch (state) {
    case core::TopState::Init:
        return "startup";
    case core::TopState::Error:
        return "error";
    case core::TopState::Estop:
        return "shutdown";
    case core::TopState::Idle:
    case core::TopState::Active:
        break;
    }
    return "ready";
}

// state §7.
const char* printState(const Snapshot& machine)
{
    if (machine.state == core::TopState::Error || machine.state == core::TopState::Estop) {
        return "error";
    }
    if (machine.job == core::JobState::Running) {
        return "printing";
    }
    if (machine.job == core::JobState::Paused) {
        return "paused";
    }
    switch (machine.job_view.result) {
    case core::JobResult::Complete:
        return "complete";
    case core::JobResult::Cancelled:
        return "cancelled";
    case core::JobResult::Error:
        return "error";
    case core::JobResult::None:
        break;
    }
    return "standby";
}

// 0 to 1, by the bytes of the file.
float progressOf(const JobView& job)
{
    if (job.size == 0 || job.position >= job.size) {
        return job.size == 0 ? 0.0F : 1.0F;
    }
    return static_cast<float>(job.position) / static_cast<float>(job.size);
}

void writeState(Writer& out, const char* state)
{
    out.raw("\"state\":");
    out.text(state);
    out.raw(",\"state_message\":");
    out.text(state);
}

// X, Y, Z and an E that stays at zero.
void writeAxes(Writer& out, const float (&axes)[AXES])
{
    out.raw("[");
    for (uint8_t a = 0; a < AXES; ++a) {
        out.number(axes[a]);
        out.raw(",");
    }
    out.raw("0.000]");
}

void writeError(Writer& out, const char* id, int code, const char* message)
{
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(id);
    out.raw(",\"error\":{\"code\":");
    if (code < 0) {
        out.raw("-");
    }
    out.integer(static_cast<unsigned>(code < 0 ? -code : code));
    out.raw(",\"message\":");
    out.text(message);
    out.raw("}}");
}

void writeOk(Writer& out, const char* id)
{
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(id);
    out.raw(",\"result\":\"ok\"}");
}

// The next line of `text` from `at` that the board answers, into `line`: blank and comment lines
// are passed over, since nothing answers them. 0 when there is none, 2 when the line does not fit,
// which leaves its start in `line`.
int nextLine(const char* text, size_t& at, char (&line)[Session::LINE])
{
    while (text[at] != '\0') {
        size_t length = 0;
        bool fits = true;
        for (; text[at] != '\0' && text[at] != '\n'; ++at) {
            if (length + 1 < Session::LINE) {
                line[length++] = text[at];
            } else {
                fits = false;
            }
        }
        line[length] = '\0';
        if (text[at] == '\n') {
            ++at;
        }
        if (!fits && std::strchr(line, ';') == nullptr) {
            return 2;
        }
        gcode::Command command;
        if (gcode::parseLine(line, command) != core::Status::Ok ||
            command.type != gcode::CommandType::None) {
            return 1;
        }
    }
    return 0;
}

bool isStop(const char* line)
{
    gcode::Command command;
    return gcode::parseLine(line, command) == core::Status::Ok &&
           command.type == gcode::CommandType::EmergencyStop;
}

// M112 at the start of a line of a string as JSON writes it, for a script too long to be read.
bool rawMentionsStop(const char* text, size_t length)
{
    bool start = true;
    for (size_t i = 0; i < length; ++i) {
        if (text[i] == '\\' && i + 1 < length) {
            ++i;
            start = text[i] == 'n' || text[i] == 'r' || (start && text[i] == 't');
            continue;
        }
        if (start && i + 3 < length && (text[i] == 'M' || text[i] == 'm') &&
            std::memcmp(text + i + 1, "112", 3) == 0 &&
            (i + 4 >= length || text[i + 4] < '0' || text[i + 4] > '9')) {
            return true;
        }
        start = text[i] == '"' || (start && text[i] == ' ');
    }
    return false;
}

} // namespace

void Session::send(const Writer& out, ISink& sink, uint8_t client)
{
    sink.send(client, out.data(), out.size());
}

void Session::receive(uint8_t client, const char* message, size_t length, ISink& sink)
{
    from_ = client;
    sink_ = &sink;
    // What already waits to be read is of nothing this message starts.
    drain(sink);
    Writer out(reply_, sizeof reply_);
    busy_ = false;
    if (!reader_.parse(message, length)) {
        writeError(out, "null", -32700, "Parse error");
    } else if (reader_.isArray(reader_.root())) {
        out.raw("[");
        for (int i = 0; i < reader_.size(reader_.root()); ++i) {
            if (i != 0) {
                out.raw(",");
            }
            call(out, reader_.element(reader_.root(), i), true);
        }
        out.raw("]");
    } else {
        call(out, reader_.root(), false);
    }
    if (!out.ok()) {
        Writer refused(reply_, sizeof reply_);
        writeError(refused, "null", -32603, "Answer too long");
        send(refused, sink, client);
    } else if (out.size() != 0) {
        send(out, sink, client);
    }
    if (busy_) {
        notifyResponse(sink, client, "!! busy");
    }
}

void Session::call(Writer& out, int request, bool batched)
{
    char id[sizeof id_] = "null";
    size_t length = 0;
    const char* raw = reader_.raw(reader_.member(request, "id"), length);
    if (length != 0 && length < sizeof id) {
        std::memcpy(id, raw, length);
        id[length] = '\0';
    }
    char method[48];
    if (!reader_.string(reader_.member(request, "method"), method, sizeof method)) {
        writeError(out, id, -32600, "Invalid request");
        return;
    }
    const int params = reader_.member(request, "params");
    if (std::strcmp(method, "printer.gcode.script") == 0) {
        script(out, id, params, batched);
        return;
    }
    if (file(out, id, method, params, batched)) {
        return;
    }
    if (std::strcmp(method, "printer.print.start") == 0) {
        print(out, id, params, batched);
        return;
    }
    // The other three are one line of the console each.
    constexpr const char* PRINT[][2] = {{"printer.print.pause", "M25"},
                                        {"printer.print.resume", "M24"},
                                        {"printer.print.cancel", "CANCEL_PRINT"}};
    for (const auto& row : PRINT) {
        if (std::strcmp(method, row[0]) == 0) {
            char text[SCRIPT] = {};
            std::memcpy(text, row[1], std::strlen(row[1]));
            run(out, id, text, batched);
            return;
        }
    }
    if (std::strcmp(method, "printer.emergency_stop") == 0) {
        machine_.stop();
        writeOk(out, id);
        return;
    }
    if (std::strcmp(method, "printer.restart") == 0 ||
        std::strcmp(method, "printer.firmware_restart") == 0) {
        Snapshot now;
        machine_.read(now);
        if (now.state == core::TopState::Active) {
            writeError(out, id, 400, "!! rejected");
        } else {
            writeOk(out, id);
            machine_.restart();
        }
        return;
    }
    if (database(out, id, method, params, batched)) {
        return;
    }
    Writer attempt = out; // an unknown method leaves nothing of its result behind
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(id);
    out.raw(",\"result\":");
    if (result(out, method, params)) {
        out.raw("}");
        return;
    }
    out = attempt;
    writeError(out, id, -32601, "Method not found");
}

bool Session::database(Writer& out, const char* id, const char* method, int params, bool batched)
{
    const bool get = std::strcmp(method, "server.database.get_item") == 0;
    const bool post = std::strcmp(method, "server.database.post_item") == 0;
    const bool erase = std::strcmp(method, "server.database.delete_item") == 0;
    if ((!get && !post && !erase) ||
        !reader_.equals(reader_.member(params, "namespace"), "mainsail")) {
        return false;
    }
    const int named = reader_.member(params, "key");
    char key[Settings::KEY] = "";
    if (reader_.isString(named) && !reader_.string(named, key, sizeof key)) {
        writeError(out, id, 400, "bad key");
        return true;
    }
    size_t length = 0;
    const char* value = nullptr;
    if (post) {
        value = reader_.raw(reader_.member(params, "value"), length);
        if (!settings_.set(key, value, length)) {
            writeError(out, id, 400, "not saved: bad key or too large");
            return true;
        }
    } else if (get) {
        value = settings_.find(key, length);
    }
    if ((get && value == nullptr) || (erase && !settings_.remove(key))) {
        writeError(out, id, 404, "Key not found");
        return true;
    }
    if (!get) {
        dirty_ = true;
        save_at_ = now_ + SAVE_AFTER;
    }
    // The whole of them does not fit reply_; a batch is answered as one message.
    Writer whole(settings_.answer(), settings_.answerCapacity());
    Writer& answer = get && !batched ? whole : out;
    answer.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    answer.raw(id);
    answer.raw(",\"result\":{\"namespace\":\"mainsail\",\"key\":");
    size_t written = 0;
    const char* echoed = reader_.raw(named, written);
    if (written == 0) {
        answer.raw("null");
    } else {
        answer.raw(echoed, written);
    }
    answer.raw(",\"value\":");
    if (erase) {
        answer.raw("null");
    } else {
        answer.raw(value, length);
    }
    answer.raw("}}");
    if (&answer == &whole) {
        sink_->send(from_, whole.data(), whole.size());
    }
    return true;
}

void Session::saveSettings(core::JobState job)
{
    if (!dirty_ || calling_ || now_ < save_at_ || job != core::JobState::None) {
        return;
    }
    FileCall call;
    call.kind = FileCall::Kind::Save;
    call.data = settings_.data();
    call.length = static_cast<uint32_t>(settings_.size());
    if (files_.request(call)) {
        calling_ = true;
        saving_ = true;
        caller_ = CLIENTS; // no client, so that none that leaves drops it
        dirty_ = false;
    }
}

bool Session::result(Writer& out, const char* method, int params)
{
    Snapshot machine;
    machine_.read(machine);
    const auto is = [method](const char* name) { return std::strcmp(method, name) == 0; };
    const auto echo = [this, &out](int object, const char* key) {
        size_t length = 0;
        const char* text = reader_.raw(reader_.member(object, key), length);
        if (length == 0) {
            out.raw("null");
        } else {
            out.raw(text, length);
        }
    };
    if (is("server.connection.identify")) {
        out.raw("{\"connection_id\":1}");
    } else if (is("server.info")) {
        out.raw("{\"klippy_connected\":true,\"klippy_state\":");
        out.text(webhooksState(machine.state));
        out.raw(",\"components\":[],\"failed_components\":[],\"registered_directories\":"
                "[\"gcodes\",\"config\"],\"warnings\":[],\"websocket_count\":1,"
                "\"moonraker_version\":\"v0.9.3-vertex\",\"api_version\":[1,5,0],"
                "\"api_version_string\":\"1.5.0\"}");
    } else if (is("server.config")) {
        out.raw("{\"config\":{\"server\":{},\"file_manager\":{}},\"orig\":{},\"files\":[]}");
    } else if (is("printer.info")) {
        out.raw("{");
        writeState(out, webhooksState(machine.state));
        out.raw(",\"hostname\":\"vertex\",\"software_version\":\"vertex\",\"cpu_info\":"
                "\"ESP32-S3\",\"klipper_path\":\"\",\"python_path\":\"\",\"log_file\":\"\","
                "\"config_file\":\"\"}");
    } else if (is("machine.system_info")) {
        out.raw("{\"system_info\":{\"cpu_info\":{\"cpu_count\":2,\"bits\":\"32bit\","
                "\"processor\":\"xtensa\",\"cpu_desc\":\"ESP32-S3\",\"serial_number\":\"\","
                "\"hardware_desc\":\"\",\"model\":\"ESP32-S3\",\"total_memory\":0,"
                "\"memory_units\":\"kB\"},\"sd_info\":{},\"distribution\":{\"name\":\"vertex\"},"
                "\"available_services\":[],\"service_state\":{},\"virtualization\":"
                "{\"virt_type\":\"none\",\"virt_identifier\":\"none\"}}}");
    } else if (is("machine.proc_stats")) {
        out.raw("{\"moonraker_stats\":[],\"throttled_state\":null,\"cpu_temp\":null,"
                "\"network\":{},\"system_cpu_usage\":{},\"system_memory\":{},"
                "\"websocket_connections\":1}");
    } else if (is("server.database.list")) {
        out.raw("{\"namespaces\":[\"mainsail\"],\"backups\":[]}");
    } else if (is("server.database.get_item") || is("server.database.post_item")) {
        out.raw("{\"namespace\":");
        echo(params, "namespace");
        out.raw(",\"key\":");
        echo(params, "key");
        out.raw(",\"value\":");
        if (is("server.database.post_item")) {
            echo(params, "value"); // not stored: the interface keeps its settings in the browser
        } else {
            out.raw("{}");
        }
        out.raw("}");
    } else if (is("server.files.get_directory")) {
        out.raw("{\"dirs\":[],\"files\":[],\"disk_usage\":{\"total\":0,\"used\":0,\"free\":0},"
                "\"root_info\":{\"name\":\"gcodes\",\"permissions\":\"r\"}}");
    } else if (is("server.files.roots")) {
        out.raw("[{\"name\":\"gcodes\",\"path\":\"/gcodes\",\"permissions\":\"rw\"},"
                "{\"name\":\"config\",\"path\":\"/config\",\"permissions\":\"r\"}]");
    } else if (is("server.webcams.list")) {
        out.raw("{\"webcams\":[]}");
    } else if (is("server.gcode_store")) {
        out.raw("{\"gcode_store\":[]}");
    } else if (is("server.temperature_store")) {
        out.raw("{}");
    } else if (is("printer.objects.list")) {
        out.raw("{\"objects\":[");
        for (uint32_t i = 0; i < OBJECT_COUNT; ++i) {
            if (i != 0) {
                out.raw(",");
            }
            out.text(OBJECTS[i]);
        }
        out.raw("]}");
    } else if (is("printer.objects.query") || is("printer.objects.subscribe")) {
        const uint32_t objects = objectsOf(params);
        if (is("printer.objects.subscribe")) {
            subscribed_[from_] = objects;
            next_push_[from_] = now_;
            mesh_due_[from_] = false; // the answer has it
        }
        out.raw("{\"eventtime\":");
        writeTime(out);
        out.raw(",\"status\":");
        writeStatus(out, objects, true);
        out.raw("}");
    } else {
        return false;
    }
    return true;
}

uint32_t Session::objectsOf(int params) const
{
    const int asked = reader_.member(params, "objects");
    uint32_t objects = 0;
    for (uint32_t i = 0; i < OBJECT_COUNT; ++i) {
        if (reader_.member(asked, OBJECTS[i]) >= 0) {
            objects |= 1U << i;
        }
    }
    return objects;
}

void Session::writeTime(Writer& out) const
{
    const uint64_t ms = now_.count() / 2000U;
    const unsigned rest = static_cast<unsigned>(ms % 1000U);
    out.integer(static_cast<unsigned>(ms / 1000U));
    out.raw(".");
    const char digits[3] = {static_cast<char>('0' + rest / 100U),
                            static_cast<char>('0' + rest / 10U % 10U),
                            static_cast<char>('0' + rest % 10U)};
    out.raw(digits, sizeof digits);
}

// The fields the client reads. What the firmware does not have yet is idle.
void Session::writeStatus(Writer& out, uint32_t objects, bool whole)
{
    Snapshot machine;
    machine_.read(machine);
    out.raw("{");
    bool first = true;
    for (uint32_t i = 0; i < OBJECT_COUNT; ++i) {
        if ((objects & (1U << i)) == 0) {
            continue;
        }
        if (!first) {
            out.raw(",");
        }
        first = false;
        const char* name = OBJECTS[i];
        const auto is = [name](const char* other) { return std::strcmp(name, other) == 0; };
        out.text(name);
        out.raw(":{");
        if (is("webhooks")) {
            writeState(out, webhooksState(machine.state));
        } else if (is("print_stats")) {
            out.raw("\"state\":");
            out.text(printState(machine));
            out.raw(",\"filename\":");
            out.text(machine.job_view.file);
            out.raw(",\"total_duration\":");
            out.integer(machine.job_view.total_s);
            out.raw(",\"print_duration\":");
            out.integer(machine.job_view.print_s);
            out.raw(",\"filament_used\":0,\"message\":");
            out.text(machine.job_view.message);
            out.raw(",\"info\":{\"total_layer\":null,\"current_layer\":null}");
        } else if (is("toolhead")) {
            out.raw("\"position\":");
            writeAxes(out, machine.position);
            out.raw(",\"homed_axes\":\"");
            for (uint8_t a = 0; a < AXES; ++a) {
                if ((machine.homed_mask & (1U << a)) != 0) {
                    out.raw(&"xyz"[a], 1);
                }
            }
            out.raw("\"");
            if (whole) { // sent again, they make the map of the mesh be drawn anew (#348)
                out.raw(",\"axis_minimum\":");
                writeAxes(out, machine.axis_minimum);
                out.raw(",\"axis_maximum\":");
                writeAxes(out, machine.axis_maximum);
            }
            out.raw(",\"max_velocity\":");
            out.number(machine.max_velocity);
            out.raw(",\"max_accel\":");
            out.number(machine.max_accel);
            out.raw(",\"print_time\":0,\"estimated_print_time\":0,\"extruder\":\"\","
                    "\"minimum_cruise_ratio\":0.5,\"square_corner_velocity\":5,\"stalls\":0");
        } else if (is("gcode_move")) {
            out.raw("\"speed_factor\":");
            out.number(machine.speed_factor);
            out.raw(",\"extrude_factor\":");
            out.number(machine.flow_factor);
            out.raw(",\"speed\":0,\"absolute_coordinates\":");
            out.raw(machine.absolute_coordinates ? "true" : "false");
            out.raw(",\"absolute_extrude\":");
            out.raw(machine.absolute_extrude ? "true" : "false");
            out.raw(",\"homing_origin\":[0,0,");
            out.number(machine.mesh.z_adjust);
            out.raw(",0],\"position\":");
            writeAxes(out, machine.position);
            out.raw(",\"gcode_position\":");
            writeAxes(out, machine.gcode_position);
        } else if (is("heaters")) {
            out.raw("\"available_heaters\":[\"heater_bed\",\"extruder\"],"
                    "\"available_sensors\":[\"heater_bed\",\"extruder\"],"
                    "\"available_monitors\":[]");
        } else if (is("extruder")) {
            out.raw("\"temperature\":");
            out.number(machine.hotend_c);
            out.raw(",\"target\":");
            out.number(machine.hotend_target_c);
            out.raw(",\"power\":");
            out.number(machine.hotend_power);
        } else if (is("heater_bed")) {
            out.raw("\"temperature\":");
            out.number(machine.bed_c);
            out.raw(",\"target\":");
            out.number(machine.bed_target_c);
            out.raw(",\"power\":");
            out.number(machine.bed_power);
        } else if (is("fan")) {
            out.raw("\"speed\":");
            out.number(machine.fan_speed);
            out.raw(",\"rpm\":null");
        } else if (is("idle_timeout")) {
            out.raw("\"state\":\"Idle\",\"printing_time\":0");
        } else if (is("pause_resume")) {
            out.raw("\"is_paused\":");
            out.raw(machine.job == core::JobState::Paused ? "true" : "false");
        } else if (is("display_status")) {
            out.raw("\"progress\":");
            out.number(progressOf(machine.job_view));
            out.raw(",\"message\":null");
        } else if (is("virtual_sdcard")) {
            out.raw("\"file_path\":");
            if (machine.job_view.file[0] == '\0') {
                out.raw("null");
            } else {
                out.text(machine.job_view.file);
            }
            out.raw(",\"progress\":");
            out.number(progressOf(machine.job_view));
            out.raw(",\"is_active\":");
            out.raw(machine.job == core::JobState::Running ? "true" : "false");
            out.raw(",\"file_position\":");
            out.integer(machine.job_view.position);
            out.raw(",\"file_size\":");
            out.integer(machine.job_view.size);
        } else if (is("motion_report")) {
            out.raw("\"live_position\":");
            writeAxes(out, machine.position);
            out.raw(",\"live_velocity\":0,\"live_extruder_velocity\":0,\"steppers\":"
                    "[\"stepper_x\",\"stepper_y\",\"stepper_z\"],\"trapq\":[\"toolhead\"]");
        } else if (is("manual_probe")) {
            const ProbeView& probe = machine.probe;
            const auto height = [&out](bool known, float mm) {
                if (known) {
                    out.number(mm);
                } else {
                    out.raw("null");
                }
            };
            out.raw(probe.active ? "\"is_active\":true" : "\"is_active\":false");
            out.raw(",\"z_position\":");
            height(probe.active, probe.z);
            out.raw(",\"z_position_lower\":");
            height(probe.has_lower, probe.lower);
            out.raw(",\"z_position_upper\":");
            height(probe.has_upper, probe.upper);
        } else if (is("bed_mesh")) {
            writeMesh(out, machine.mesh);
        } else if (is("gcode")) {
            // The interface shows the save button of the Z offset only with this command listed.
            out.raw("\"commands\":{\"Z_OFFSET_APPLY_ENDSTOP\":{}}");
        } else if (is("system_stats")) {
            out.raw("\"sysload\":0,\"cputime\":0,\"memavail\":0");
        } else {
            if (whole) {
                out.raw("\"config\":{},\"settings\":{\"printer\":{\"kinematics\":\"cartesian\","
                        "\"max_velocity\":");
                out.number(machine.max_velocity);
                out.raw(",\"max_accel\":");
                out.number(machine.max_accel);
                // The range of the control of the interface; 245 is proto::MAX_HEAT_C.
                out.raw("},\"extruder\":{\"min_temp\":0,\"max_temp\":245},"
                        "\"heater_bed\":{\"min_temp\":0,\"max_temp\":");
                out.number(machine.bed_max_target_c);
                // The interface shows its page of the mesh only with these settings.
                out.raw("},\"bed_mesh\":{\"probe_count\":[4,4],\"mesh_min\":");
                writePair(out, machine.mesh.area_min[0], machine.mesh.area_min[1]);
                out.raw(",\"mesh_max\":");
                writePair(out, machine.mesh.area_max[0], machine.mesh.area_max[1]);
                out.raw("}},\"warnings\":[],");
            }
            const bool mesh = machine.mesh.unsaved;
            const bool gains = machine.mesh.gains_unsaved;
            const bool offset = machine.mesh.offset_unsaved;
            out.raw(mesh || gains || offset ? "\"save_config_pending\":true"
                                            : "\"save_config_pending\":false");
            out.raw(",\"save_config_pending_items\":{");
            out.raw(mesh ? "\"bed_mesh default\":{}" : "");
            out.raw(mesh && gains ? "," : "");
            out.raw(gains ? "\"heaters\":{}" : "");
            out.raw(offset && (mesh || gains) ? "," : "");
            out.raw(offset ? "\"z_offset\":{}" : "");
            out.raw("}");
        }
        out.raw("}");
    }
    out.raw("}");
}

bool Session::file(Writer& out, const char* id, const char* method, int params, bool batched)
{
    struct Row
    {
        const char* method;
        FileCall::Kind kind;
    };
    constexpr Row CALLS[] = {{"server.files.get_directory", FileCall::Kind::List},
                             {"server.files.metadata", FileCall::Kind::Metadata},
                             {"server.files.metascan", FileCall::Kind::Metascan},
                             {"server.files.post_directory", FileCall::Kind::MakeDir},
                             {"server.files.delete_file", FileCall::Kind::DeleteFile},
                             {"server.files.delete_directory", FileCall::Kind::DeleteDir},
                             {"server.files.move", FileCall::Kind::Move}};
    const Row* row = nullptr;
    for (const Row& each : CALLS) {
        row = std::strcmp(method, each.method) == 0 ? &each : row;
    }
    if (row == nullptr) {
        return false;
    }
    const bool moving = row->kind == FileCall::Kind::Move;
    // These two name a file from the root of the card.
    const bool named =
        row->kind == FileCall::Kind::Metadata || row->kind == FileCall::Kind::Metascan;
    FileCall call;
    const size_t root = named ? 7 : 0;
    std::memcpy(call.path, "gcodes/", root);
    const bool read =
        reader_.string(reader_.member(params, named ? "filename" : (moving ? "source" : "path")),
                       call.path + root, sizeof call.path - root) &&
        (!moving || reader_.string(reader_.member(params, "dest"), call.dest, sizeof call.dest));
    // The files of the card are read by their own task; any other root is listed by result(),
    // empty.
    if (row->kind == FileCall::Kind::List && std::strncmp(call.path, "gcodes", 6) != 0) {
        return false;
    }
    if (!read) {
        writeError(out, id, 400, "bad path");
        return true;
    }
    if (row->kind == FileCall::Kind::DeleteDir &&
        !reader_.equals(reader_.member(params, "force"), "true")) {
        writeError(out, id, 400, "a folder is deleted with force only");
        return true;
    }
    // A batch is answered as a whole, and these are answered later.
    if (batched) {
        writeError(out, id, 400, "No file call in a batch");
        return true;
    }
    if (queued_ == FILE_QUEUE) {
        writeError(out, id, 400, "!! busy");
        return true;
    }
    call.kind = row->kind;
    call.client = from_;
    std::memcpy(call.id, id, std::strlen(id) + 1);
    queue_[queued_++] = call;
    pumpFiles();
    return true;
}

void Session::pumpFiles()
{
    if (calling_ || queued_ == 0 || !files_.request(queue_[0])) {
        return;
    }
    calling_ = true;
    caller_ = queue_[0].client;
    --queued_;
    std::memmove(&queue_[0], &queue_[1], queued_ * sizeof queue_[0]);
}

void Session::serveFiles(ISink& sink)
{
    FileDone done{};
    if (files_.done(done)) {
        if (done.reply[0] != '\0' && saving_) {
            const bool failed = std::strcmp(done.reply, "ok") != 0;
            if (failed && !save_failed_) {
                for (uint8_t client = 0; client < CLIENTS; ++client) {
                    notifyResponse(sink, client, "!! settings not saved on the card");
                }
            }
            save_failed_ = failed;
            saving_ = false;
            calling_ = false;
        } else if (done.reply[0] != '\0') {
            if (!forget_) {
                sink.send(done.client, done.reply, std::strlen(done.reply));
            }
            calling_ = false;
            forget_ = false;
        }
        for (uint8_t client = 0; done.notice[0] != '\0' && client < CLIENTS; ++client) {
            sink.send(client, done.notice, std::strlen(done.notice));
        }
        // Not kept for later when the console is busy: a job must not start on its own.
        if (done.print[0] != '\0') {
            if (running_ || unowned_ != 0 || restore_ || !machine_.start(done.print)) {
                notifyResponse(sink, "!! busy: the file was uploaded and not started");
            } else {
                ++unowned_;
            }
        }
        files_.release();
    }
    pumpFiles();
}

void Session::script(Writer& out, const char* id, int params, bool batched)
{
    char text[SCRIPT];
    const int value = reader_.member(params, "script");
    if (!reader_.string(value, text, sizeof text)) {
        size_t length = 0;
        const char* raw = reader_.raw(value, length);
        if (rawMentionsStop(raw, length)) {
            machine_.stop();
        }
        writeError(out, id, 400, "Script missing or too long");
        return;
    }
    run(out, id, text, batched);
}

void Session::print(Writer& out, const char* id, int params, bool batched)
{
    char name[gcode::PATH_CAPACITY];
    if (!reader_.string(reader_.member(params, "filename"), name, sizeof name) ||
        !gcode::validPath(name)) {
        writeError(out, id, 400, "!! bad filename");
        return;
    }
    if (batched) {
        writeError(out, id, 400, "No script in a batch");
        return;
    }
    if (running_ || unowned_ != 0 || restore_ || !machine_.start(name)) {
        busy_ = true;
        writeError(out, id, 400, "!! busy");
        return;
    }
    // Waited for as a script of no further line.
    script_[0] = '\0';
    std::memcpy(id_, id, std::strlen(id) + 1);
    next_ = 0;
    owner_ = from_;
    sent_ = gcode::CommandType::PrintFile;
    running_ = true;
    waiting_ = true;
    saved_ = false;
}

void Session::run(Writer& out, const char* id, const char (&text)[SCRIPT], bool batched)
{
    char line[LINE];
    size_t at = 0;
    bool stop = false;
    bool too_long = false;
    for (int found = nextLine(text, at, line); found != 0; found = nextLine(text, at, line)) {
        too_long = too_long || found == 2;
        stop = stop || isStop(line);
    }
    // An e-stop anywhere in the script stops at once, whatever is under way.
    if (stop) {
        machine_.stop();
        writeOk(out, id);
        return;
    }
    if (too_long) {
        writeError(out, id, 400, "Line too long");
        return;
    }
    // shortcut: a batch is answered as a whole and a script is answered later, so none is taken in
    // one; Mainsail batches only reads of files.
    if (batched) {
        writeError(out, id, 400, "No script in a batch");
        return;
    }
    at = 0;
    if (nextLine(text, at, line) == 0) {
        writeOk(out, id);
        return;
    }
    gcode::Command command;
    (void)gcode::parseLine(line, command);
    // What passes a line that waits (state §3, gcode §4): the board answers them before it.
    size_t rest = at;
    char more[LINE];
    // A cancel only with a job: without one it is refused, which is not to be answered "ok" here
    // nor taken for the answer of the line that waits.
    Snapshot machine;
    machine_.read(machine);
    if ((running_ || unowned_ != 0) &&
        (command.type == gcode::CommandType::Pause || command.type == gcode::CommandType::Resume ||
         command.type == gcode::CommandType::ReportTemp ||
         command.type == gcode::CommandType::HeatersOff ||
         (command.type == gcode::CommandType::CancelPrint &&
          machine.job != core::JobState::None)) &&
        nextLine(text, rest, more) == 0 && machine_.submit(line)) {
        ++unowned_;
        writeOk(out, id);
        return;
    }
    // Answers still owed to nobody would be taken for those of this script.
    if (running_ || unowned_ != 0 || restore_ || !machine_.submit(line)) {
        busy_ = true;
        writeError(out, id, 400, "!! busy");
        return;
    }
    std::memcpy(script_, text, sizeof script_);
    std::memcpy(id_, id, std::strlen(id) + 1);
    next_ = at;
    owner_ = from_;
    sent_ = command.type;
    running_ = true;
    waiting_ = true;
    saved_ = false;
}

bool Session::submitNext(ISink& sink)
{
    char line[LINE];
    if (nextLine(script_, next_, line) == 0) {
        return false;
    }
    if (!machine_.submit(line)) {
        notifyResponse(sink, owner_, "!! busy");
        finishScript(sink, "!! busy");
        return true;
    }
    gcode::Command command;
    (void)gcode::parseLine(line, command);
    sent_ = command.type;
    waiting_ = true;
    return true;
}

void Session::finishScript(ISink& sink, const char* error)
{
    running_ = false;
    waiting_ = false;
    // A jog cut short must not leave the console relative.
    restore_ = restore_ || (error != nullptr && saved_);
    saved_ = false;
    if (std::strcmp(id_, "null") == 0) {
        return;
    }
    Writer out(reply_, sizeof reply_);
    if (error == nullptr) {
        writeOk(out, id_);
    } else {
        writeError(out, id_, 400, error);
    }
    send(out, sink, owner_);
}

void Session::take(const char* line, ISink& sink)
{
    const bool report = std::strncmp(line, "ok ", 3) == 0; // the temperatures of M105
    const bool ok = report || std::strcmp(line, "ok") == 0;
    if (report) {
        notifyResponse(sink, line);
    }
    const bool error = std::strncmp(line, "!!", 2) == 0;
    if ((ok || error) && unowned_ != 0) {
        --unowned_;
        if (error) {
            notifyResponse(sink, line);
        }
        return;
    }
    if (ok) {
        if (!waiting_) {
            return;
        }
        waiting_ = false;
        saved_ = sent_ == gcode::CommandType::SaveState ||
                 (saved_ && sent_ != gcode::CommandType::RestoreState);
        if (!submitNext(sink)) {
            finishScript(sink, nullptr);
        }
        return;
    }
    notifyResponse(sink, line);
    // shortcut: an error that answers no line, such as a lost driver, also ends the script; the
    // answer of the line under way then finds none waiting.
    if (error && running_) {
        finishScript(sink, line);
    }
}

void Session::notifyResponse(ISink& sink, const char* line)
{
    for (uint8_t client = 0; client < CLIENTS; ++client) {
        notifyResponse(sink, client, line);
    }
}

void Session::notifyResponse(ISink& sink, uint8_t client, const char* line)
{
    Writer out(reply_, sizeof reply_);
    out.raw("{\"jsonrpc\":\"2.0\",\"method\":\"notify_gcode_response\",\"params\":[");
    out.text(line);
    out.raw("]}");
    send(out, sink, client);
}

void Session::drain(ISink& sink)
{
    char line[LINE];
    while (machine_.answer(line, sizeof line)) {
        take(line, sink);
    }
}

void Session::poll(core::Tick now, ISink& sink)
{
    now_ = now;
    drain(sink);
    serveFiles(sink);
    notifyState(sink);
    // After the answers owed: while the line of this console waits, the board would refuse it.
    if (restore_ && unowned_ == 0 && machine_.submit("RESTORE_GCODE_STATE")) {
        restore_ = false;
        ++unowned_;
    }
    for (uint8_t client = 0; client < CLIENTS; ++client) {
        if (subscribed_[client] == 0 || now < next_push_[client]) {
            continue;
        }
        next_push_[client] = now + PUSH_PERIOD;
        Writer out(reply_, sizeof reply_);
        out.raw("{\"jsonrpc\":\"2.0\",\"method\":\"notify_status_update\",\"params\":[");
        const uint32_t changed = mesh_due_[client] ? MESH_OBJECTS : 0U;
        mesh_due_[client] = false;
        writeStatus(out, subscribed_[client] & (~fixedObjects() | changed), false);
        out.raw(",");
        writeTime(out);
        out.raw("]}");
        if (out.ok()) {
            send(out, sink, client);
        }
    }
}

void Session::notifyState(ISink& sink)
{
    Snapshot machine;
    machine_.read(machine);
    if (!sameProbe(machine.probe, probe_)) {
        probe_ = machine.probe;
        for (core::Tick& next : next_push_) {
            next = now_; // the buttons are pressed by what it shows
        }
    }
    saveSettings(machine.job);
    if (machine.mesh.revision != mesh_revision_) {
        mesh_revision_ = machine.mesh.revision;
        for (uint8_t client = 0; client < CLIENTS; ++client) {
            mesh_due_[client] = true;
            next_push_[client] = now_;
        }
    }
    const bool down =
        machine.state == core::TopState::Error || machine.state == core::TopState::Estop;
    if (down == down_) {
        return;
    }
    down_ = down;
    for (uint8_t client = 0; client < CLIENTS; ++client) {
        if (subscribed_[client] == 0) {
            continue;
        }
        Writer out(reply_, sizeof reply_);
        out.raw("{\"jsonrpc\":\"2.0\",\"method\":\"notify_klippy_");
        out.raw(down ? "shutdown\"}" : "ready\"}");
        send(out, sink, client);
    }
}

void Session::reset(uint8_t client)
{
    subscribed_[client] = 0;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < queued_; ++i) {
        if (queue_[i].client != client) {
            queue_[kept++] = queue_[i];
        }
    }
    queued_ = kept;
    forget_ = forget_ || (calling_ && caller_ == client);
    if (client != owner_) {
        return;
    }
    if (waiting_) {
        ++unowned_;
    }
    restore_ = restore_ || saved_;
    running_ = false;
    waiting_ = false;
    saved_ = false;
}

} // namespace vertex::web
