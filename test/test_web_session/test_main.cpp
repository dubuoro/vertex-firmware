// The Moonraker subset against a machine that only records what it is asked (#182).
#include <cstdio>
#include <cstring>
#include <string>
#include <unity.h>

#include "vertex/web/Session.hpp"

using vertex::core::Tick;
using vertex::core::TopState;
using vertex::web::Session;
using vertex::web::Settings;

void setUp() {}
void tearDown() {}

namespace
{

class FakeMachine final : public vertex::web::IMachine
{
  public:
    void read(vertex::web::Snapshot& out) override { out = snapshot; }
    bool submit(const char* line) override
    {
        if (!taking) {
            return false;
        }
        std::snprintf(lines[count++ % 16], sizeof lines[0], "%s", line);
        return true;
    }
    bool answer(char* out, size_t capacity) override
    {
        if (read_ == written_) {
            return false;
        }
        std::snprintf(out, capacity, "%s", answers_[read_++ % 16]);
        return true;
    }
    bool start(const char* path) override
    {
        if (!taking) {
            return false;
        }
        std::snprintf(started, sizeof started, "%s", path);
        ++starts;
        return true;
    }
    void stop() override { ++stops; }
    void restart() override { ++restarts; }

    void say(const char* text)
    {
        std::snprintf(answers_[written_++ % 16], sizeof answers_[0], "%s", text);
    }

    vertex::web::Snapshot snapshot;
    char lines[16][96] = {};
    size_t count = 0;
    bool taking = true;
    char started[96] = {};
    int starts = 0;
    int stops = 0;
    int restarts = 0;

  private:
    char answers_[16][96] = {};
    size_t written_ = 0;
    size_t read_ = 0;
};

class FakeFiles final : public vertex::web::IFiles
{
  public:
    bool request(const vertex::web::FileCall& call) override
    {
        if (busy) {
            return false;
        }
        busy = true;
        last = call;
        ++requests;
        return true;
    }
    bool done(vertex::web::FileDone& out) override
    {
        if (!ready) {
            return false;
        }
        out = {client, reply, notice, print};
        ready = false;
        return true;
    }
    void release() override
    {
        if (reply[0] != '\0') {
            busy = false;
        }
    }
    // Answers the call under way with `text`.
    void answer(const char* text, const char* said = "")
    {
        client = last.client;
        reply = text;
        notice = said;
        ready = true;
    }

    vertex::web::FileCall last{};
    int requests = 0;
    bool busy = false;
    bool ready = false;
    uint8_t client = 0;
    const char* reply = "";
    const char* notice = "";
    const char* print = "";
};

class Sink final : public vertex::web::ISink
{
  public:
    void send(uint8_t client, const char* message, size_t length) override
    {
        to_[count % 8] = client;
        TEST_ASSERT_EQUAL(std::strlen(message), length);
        std::snprintf(messages[count++ % 8], sizeof messages[0], "%s", message);
        whole = message;
    }
    const char* last() const { return count == 0 ? "" : messages[(count - 1) % 8]; }
    const char* before() const { return count < 2 ? "" : messages[(count - 2) % 8]; }

    int client() const { return count == 0 ? -1 : to_[(count - 1) % 8]; }
    int client_before() const { return count < 2 ? -1 : to_[(count - 2) % 8]; }

    char messages[8][Session::REPLY] = {};
    uint8_t to_[8] = {};
    size_t count = 0;
    std::string whole; // the last message, however long
};

struct Rig
{
    Rig() : session(machine, files, queue, settings)
    {
        machine.snapshot.state = TopState::Idle;
        for (int a = 0; a < 3; ++a) {
            machine.snapshot.axis_maximum[a] = 220.0F;
        }
    }
    void send(const char* message) { session.receive(from, message, std::strlen(message), sink); }
    void call(const char* method, const char* params = "{}")
    {
        char message[512];
        std::snprintf(message, sizeof message,
                      "{\"jsonrpc\":\"2.0\",\"method\":\"%s\",\"params\":%s,\"id\":7}", method,
                      params);
        send(message);
    }
    void script(const char* text)
    {
        char params[256];
        std::snprintf(params, sizeof params, "{\"script\":\"%s\"}", text);
        call("printer.gcode.script", params);
    }
    void poll(uint32_t ms = 0)
    {
        now = now + vertex::core::Ticks(ms * 2000U);
        session.poll(now, sink);
    }

    FakeMachine machine;
    FakeFiles files;
    vertex::web::FileCall queue[Session::FILE_QUEUE] = {};
    Sink sink;
    char document[Settings::CAPACITY] = {};
    char answer[Settings::CAPACITY + Settings::ENVELOPE] = {};
    Settings settings{document, sizeof document, answer, sizeof answer};
    Session session;
    Tick now{};
    uint8_t from = 0; // the client that send() speaks for
};

#define ASSERT_HOLDS(text, part) TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, part), text)

void test_each_method_of_connection_and_state_is_answered()
{
    const char* const methods[] = {
        "server.connection.identify",
        "server.info",
        "server.config",
        "machine.system_info",
        "machine.proc_stats",
        "server.database.list",
        "server.database.get_item",
        "server.database.post_item",
        "server.files.get_directory",
        "server.files.roots",
        "server.webcams.list",
        "server.gcode_store",
        "server.temperature_store",
        "printer.info",
        "printer.objects.list",
        "printer.objects.query",
        "printer.objects.subscribe",
    };
    Rig rig;
    for (const char* method : methods) {
        const size_t sent = rig.sink.count;
        rig.call(method);
        TEST_ASSERT_EQUAL_MESSAGE(sent + 1, rig.sink.count, method);
        ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"result\":");
        vertex::web::Reader reader;
        TEST_ASSERT_TRUE_MESSAGE(reader.parse(rig.sink.last(), std::strlen(rig.sink.last())),
                                 method);
    }
}

void test_an_unknown_method_and_bad_json_are_errors()
{
    Rig rig;
    rig.call("machine.reboot");
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"error\":{\"code\":-32601");
    rig.send("{\"method\":");
    ASSERT_HOLDS(rig.sink.last(), "\"code\":-32700");
    rig.send("{\"id\":3}");
    ASSERT_HOLDS(rig.sink.last(), "\"id\":3,\"error\":{\"code\":-32600");
}

void test_a_batch_is_answered_as_a_batch()
{
    Rig rig;
    rig.send("[{\"method\":\"printer.info\",\"id\":1},{\"method\":\"nope\",\"id\":2}]");
    TEST_ASSERT_EQUAL(1, rig.sink.count);
    TEST_ASSERT_EQUAL_CHAR('[', rig.sink.last()[0]);
    ASSERT_HOLDS(rig.sink.last(), "\"id\":1,\"result\"");
    ASSERT_HOLDS(rig.sink.last(), "\"id\":2,\"error\"");
}

void test_the_status_follows_the_state_of_the_machine()
{
    const struct
    {
        TopState state;
        vertex::core::JobState job;
        const char* webhooks;
        const char* print;
        vertex::core::JobResult result = vertex::core::JobResult::None;
    } rows[] = {
        {TopState::Init, vertex::core::JobState::None, "startup", "standby"},
        {TopState::Idle, vertex::core::JobState::None, "ready", "standby"},
        {TopState::Active, vertex::core::JobState::Running, "ready", "printing"},
        {TopState::Active, vertex::core::JobState::Paused, "ready", "paused"},
        {TopState::Error, vertex::core::JobState::None, "error", "error"},
        {TopState::Estop, vertex::core::JobState::None, "shutdown", "error"},
        {TopState::Idle, vertex::core::JobState::None, "ready", "complete",
         vertex::core::JobResult::Complete},
        {TopState::Idle, vertex::core::JobState::None, "ready", "cancelled",
         vertex::core::JobResult::Cancelled},
        {TopState::Idle, vertex::core::JobState::None, "ready", "error",
         vertex::core::JobResult::Error},
    };
    Rig rig;
    rig.machine.snapshot.homed_mask = 3;
    rig.machine.snapshot.position[0] = 12.5F;
    for (const auto& row : rows) {
        rig.machine.snapshot.state = row.state;
        rig.machine.snapshot.job = row.job;
        rig.machine.snapshot.job_view.result = row.result;
        rig.call("printer.objects.query",
                 "{\"objects\":{\"webhooks\":null,\"print_stats\":null,\"toolhead\":null}}");
        char part[64];
        std::snprintf(part, sizeof part, "\"webhooks\":{\"state\":\"%s\"", row.webhooks);
        ASSERT_HOLDS(rig.sink.last(), part);
        std::snprintf(part, sizeof part, "\"print_stats\":{\"state\":\"%s\"", row.print);
        ASSERT_HOLDS(rig.sink.last(), part);
        ASSERT_HOLDS(rig.sink.last(), "\"homed_axes\":\"xy\"");
        ASSERT_HOLDS(rig.sink.last(), "\"position\":[12.500,0.000,0.000,0.000]");
    }
}

void test_the_status_tells_the_fan_and_the_factors()
{
    Rig rig;
    rig.machine.snapshot.fan_speed = 0.5F;
    rig.machine.snapshot.speed_factor = 0.8F;
    rig.machine.snapshot.flow_factor = 1.05F;
    rig.call("printer.objects.query", "{\"objects\":{\"gcode_move\":null,\"fan\":null}}");
    ASSERT_HOLDS(rig.sink.last(), "\"speed_factor\":0.800");
    ASSERT_HOLDS(rig.sink.last(), "\"extrude_factor\":1.050");
    ASSERT_HOLDS(rig.sink.last(), "\"fan\":{\"speed\":0.500");
}

void test_the_status_tells_the_modes()
{
    Rig rig;
    rig.machine.snapshot.absolute_coordinates = false;
    rig.machine.snapshot.absolute_extrude = false;
    rig.call("printer.objects.query", "{\"objects\":{\"gcode_move\":null}}");
    ASSERT_HOLDS(rig.sink.last(), "\"absolute_coordinates\":false,\"absolute_extrude\":false");
}

constexpr const char* JOB_OBJECTS =
    "{\"objects\":{\"print_stats\":null,\"virtual_sdcard\":null,\"pause_resume\":null,"
    "\"display_status\":null}}";

void test_the_status_tells_the_job()
{
    Rig rig;
    rig.call("printer.objects.query", JOB_OBJECTS);
    ASSERT_HOLDS(rig.sink.last(), "\"file_path\":null,\"progress\":0.000");

    auto& view = rig.machine.snapshot.job_view;
    std::snprintf(view.file, sizeof view.file, "dir/a b.gcode");
    view.position = 1500000;
    view.size = 3000000;
    view.total_s = 90;
    view.print_s = 60;
    rig.machine.snapshot.job = vertex::core::JobState::Running;
    rig.call("printer.objects.query", JOB_OBJECTS);
    const char* const running[] = {"\"filename\":\"dir/a b.gcode\"",
                                   "\"total_duration\":90",
                                   "\"print_duration\":60",
                                   "\"file_path\":\"dir/a b.gcode\"",
                                   "\"progress\":0.500",
                                   "\"is_active\":true",
                                   "\"file_position\":1500000",
                                   "\"file_size\":3000000",
                                   "\"is_paused\":false",
                                   "\"display_status\":{\"progress\":0.500"};
    for (const char* part : running) {
        ASSERT_HOLDS(rig.sink.last(), part);
    }

    rig.machine.snapshot.job = vertex::core::JobState::Paused;
    rig.call("printer.objects.query", JOB_OBJECTS);
    ASSERT_HOLDS(rig.sink.last(), "\"is_paused\":true");
    ASSERT_HOLDS(rig.sink.last(), "\"is_active\":false");
}

void test_the_whole_status_with_the_longest_job_fits()
{
    Rig rig;
    auto& view = rig.machine.snapshot.job_view;
    std::memset(view.file, 'a', sizeof view.file - 1);
    std::memset(view.message, 'm', sizeof view.message - 1);
    view.result = vertex::core::JobResult::Error;
    view.position = view.size = view.total_s = view.print_s = UINT32_MAX;
    // And the largest mesh, of the widest numbers.
    auto& mesh = rig.machine.snapshot.mesh;
    mesh.known = mesh.active = mesh.unsaved = mesh.gains_unsaved = mesh.offset_unsaved = true;
    for (uint8_t side = 0; side < 2; ++side) {
        mesh.mesh.points[side] = 7;
        mesh.mesh.min_mm[side] = 120.125F;
        mesh.mesh.max_mm[side] = 200.125F;
    }
    for (auto& row : mesh.mesh.offset_mm) {
        for (float& mm : row) {
            mm = -0.875F;
        }
    }
    rig.call("printer.objects.subscribe",
             "{\"objects\":{\"webhooks\":null,\"print_stats\":null,\"toolhead\":null,"
             "\"gcode_move\":null,\"heaters\":null,\"fan\":null,\"idle_timeout\":null,"
             "\"pause_resume\":null,\"display_status\":null,\"virtual_sdcard\":null,"
             "\"motion_report\":null,\"system_stats\":null,\"configfile\":null,"
             "\"extruder\":null,\"heater_bed\":null,\"manual_probe\":null,\"bed_mesh\":null,"
             "\"gcode\":null}}");
    TEST_ASSERT_TRUE(std::strlen(rig.sink.last()) < Session::REPLY - 256);
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"result\":");
    rig.poll(1000);
    ASSERT_HOLDS(rig.sink.last(), "\"method\":\"notify_status_update\"");
    ASSERT_HOLDS(rig.sink.last(), "\"file_size\":4294967295");
}

void test_a_job_is_started_paused_resumed_and_cancelled()
{
    Rig rig;
    rig.call("printer.print.start", "{\"filename\":\"dir/a b.gcode\"}");
    TEST_ASSERT_EQUAL_STRING("dir/a b.gcode", rig.machine.started);
    TEST_ASSERT_EQUAL(0, rig.machine.count);
    rig.machine.say("ok");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"result\":\"ok\"");

    const struct
    {
        const char* method;
        const char* line;
    } rows[] = {{"printer.print.pause", "M25"},
                {"printer.print.resume", "M24"},
                {"printer.print.cancel", "CANCEL_PRINT"}};
    for (const auto& row : rows) {
        rig.call(row.method);
        TEST_ASSERT_EQUAL_STRING(row.line, rig.machine.lines[rig.machine.count - 1]);
        rig.machine.say("ok");
        rig.poll();
        ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
    }

    rig.call("printer.print.start", "{\"filename\":\"a.gcode\"}");
    rig.machine.say("!! rejected");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"error\":{");
}

void test_a_file_name_cannot_add_a_line_nor_be_cut()
{
    const char* const bad[] = {"{}", "{\"filename\":\"\"}", "{\"filename\":\"a\\\"b\"}",
                               "{\"filename\":\"a\\nM112\"}", "{\"filename\":\"a\\tb\"}"};
    Rig rig;
    for (const char* params : bad) {
        rig.call("printer.print.start", params);
        ASSERT_HOLDS(rig.sink.last(), "!! bad filename");
    }
    TEST_ASSERT_EQUAL(0, rig.machine.count);
    TEST_ASSERT_EQUAL(0, rig.machine.stops);

    char params[128];
    std::snprintf(params, sizeof params, "{\"filename\":\"%s\"}", std::string(96, 'n').c_str());
    rig.call("printer.print.start", params);
    ASSERT_HOLDS(rig.sink.last(), "!! bad filename");
    rig.call("printer.print.start", "{\"filename\":\"a/../b\"}");
    ASSERT_HOLDS(rig.sink.last(), "!! bad filename");
    TEST_ASSERT_EQUAL(0, rig.machine.starts);
    std::snprintf(params, sizeof params, "{\"filename\":\"%s\"}", std::string(95, 'n').c_str());
    rig.call("printer.print.start", params);
    TEST_ASSERT_EQUAL(1, rig.machine.starts);
    TEST_ASSERT_EQUAL_STRING(std::string(95, 'n').c_str(), rig.machine.started);
}

void test_a_start_waits_for_no_script()
{
    Rig rig;
    rig.script("G28");
    rig.call("printer.print.start", "{\"filename\":\"a.gcode\"}");
    ASSERT_HOLDS(rig.sink.before(), "!! busy");
    TEST_ASSERT_EQUAL(0, rig.machine.starts);
}

void test_a_cancel_passes_a_script_that_waits()
{
    Rig rig;
    rig.machine.snapshot.job = vertex::core::JobState::Running;
    rig.script("M106 S255");
    rig.call("printer.print.cancel");
    TEST_ASSERT_EQUAL_STRING("CANCEL_PRINT", rig.machine.lines[1]);
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
}

// With no job the board would refuse it: not said to be done, and its answer not taken for that of
// the script.
void test_a_cancel_with_no_job_does_not_pass_a_script_that_waits()
{
    Rig rig;
    rig.script("G28");
    rig.call("printer.print.cancel");
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    ASSERT_HOLDS(rig.sink.before(), "\"error\":{\"code\":400,\"message\":\"!! busy\"");
    rig.machine.say("ok");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
}

constexpr const char* GCODES = "{\"path\":\"gcodes\"}";

void test_a_folder_is_answered_when_the_card_has_it()
{
    Rig rig;
    rig.call("server.files.get_directory", "{\"path\":\"gcodes/sub\"}");
    TEST_ASSERT_EQUAL(0, rig.sink.count);
    TEST_ASSERT_EQUAL_STRING("gcodes/sub", rig.files.last.path);
    TEST_ASSERT_EQUAL_STRING("7", rig.files.last.id);
    rig.poll();
    TEST_ASSERT_EQUAL(0, rig.sink.count);
    rig.files.answer("{\"id\":7}");
    rig.poll();
    TEST_ASSERT_EQUAL_STRING("{\"id\":7}", rig.sink.last());
    rig.call("server.files.post_directory", "{\"path\":\"gcodes/new\"}");
    TEST_ASSERT_TRUE(rig.files.last.kind == vertex::web::FileCall::Kind::MakeDir);
}

void test_the_changes_of_the_files_go_to_the_card()
{
    using Kind = vertex::web::FileCall::Kind;
    Rig rig;
    rig.call("server.files.delete_file", "{\"path\":\"gcodes/a\"}");
    TEST_ASSERT_TRUE(rig.files.last.kind == Kind::DeleteFile);
    TEST_ASSERT_EQUAL_STRING("gcodes/a", rig.files.last.path);
    rig.files.answer("{\"id\":7}");
    rig.poll();
    rig.call("server.files.move", "{\"source\":\"gcodes/a\",\"dest\":\"gcodes/b\"}");
    TEST_ASSERT_TRUE(rig.files.last.kind == Kind::Move);
    TEST_ASSERT_EQUAL_STRING("gcodes/a", rig.files.last.path);
    TEST_ASSERT_EQUAL_STRING("gcodes/b", rig.files.last.dest);
    rig.files.answer("{\"id\":7}");
    rig.poll();
    rig.call("server.files.delete_directory", "{\"path\":\"gcodes/d\",\"force\":true}");
    TEST_ASSERT_TRUE(rig.files.last.kind == Kind::DeleteDir);
    rig.files.answer("{\"id\":7}");
    rig.poll();
    for (const char* method : {"server.files.metadata", "server.files.metascan"}) {
        rig.call(method, "{\"filename\":\"dir/a.gcode\"}");
        TEST_ASSERT_EQUAL_STRING("gcodes/dir/a.gcode", rig.files.last.path);
        rig.files.answer("{\"id\":7}");
        rig.poll();
    }
    TEST_ASSERT_TRUE(rig.files.last.kind == Kind::Metascan);
    // The longest path of the card fits after the root, and one more character does not.
    const std::string longest(95, 'n');
    rig.call("server.files.metadata", ("{\"filename\":\"" + longest + "\"}").c_str());
    TEST_ASSERT_EQUAL_STRING(("gcodes/" + longest).c_str(), rig.files.last.path);
    rig.files.answer("{\"id\":7}");
    rig.poll();
    rig.call("server.files.metadata", ("{\"filename\":\"" + longest + "nn\"}").c_str());
    ASSERT_HOLDS(rig.sink.last(), "\"error\"");
    // Without its consent a client loses no file of a folder; and a move names both ends.
    rig.call("server.files.delete_directory", "{\"path\":\"gcodes/d\"}");
    ASSERT_HOLDS(rig.sink.last(), "\"error\"");
    rig.call("server.files.move", "{\"source\":\"gcodes/a\"}");
    ASSERT_HOLDS(rig.sink.last(), "\"error\"");
    TEST_ASSERT_EQUAL(6, rig.files.requests);
}

void test_an_uploaded_file_is_started_when_the_console_is_free()
{
    Rig rig;
    rig.files.print = "a.gcode";
    rig.files.answer("", "{\"method\":\"notify_filelist_changed\"}");
    rig.poll();
    TEST_ASSERT_EQUAL(1, rig.machine.starts);
    TEST_ASSERT_EQUAL_STRING("a.gcode", rig.machine.started);
    // Until the machine answers it, a script would take that answer for its own.
    const size_t lines = rig.machine.count;
    rig.call("printer.gcode.script", "{\"script\":\"G28\"}");
    TEST_ASSERT_EQUAL(lines, rig.machine.count);
    // A refusal of the machine reaches the console.
    rig.machine.say("!! homing needed");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "!! homing needed");
    // With a script under way it is dropped, and does not start later.
    rig.call("printer.gcode.script", "{\"script\":\"G28\"}");
    rig.files.answer("", "{\"method\":\"notify_filelist_changed\"}");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "!! busy: the file was uploaded and not started");
    rig.machine.say("ok");
    rig.poll();
    rig.poll();
    TEST_ASSERT_EQUAL(1, rig.machine.starts);
}

void test_the_root_of_the_cards_can_be_written()
{
    Rig rig;
    rig.call("server.files.roots");
    ASSERT_HOLDS(rig.sink.last(), "\"path\":\"/gcodes\",\"permissions\":\"rw\"");
}

// A card copied from a PC may hold many folders, and Mainsail asks for all of them at once.
void test_file_calls_are_queued_up_to_a_limit()
{
    Rig rig;
    static_assert(Session::FILE_QUEUE >= 64, "folders of a card");
    for (int i = 0; i < 1 + Session::FILE_QUEUE; ++i) {
        rig.call("server.files.get_directory", GCODES);
    }
    TEST_ASSERT_EQUAL(0, rig.sink.count); // one under way and the rest queued
    rig.call("server.files.get_directory", GCODES);
    ASSERT_HOLDS(rig.sink.last(), "!! busy");
    for (int i = 0; i < 1 + Session::FILE_QUEUE; ++i) {
        rig.files.answer("{\"id\":7}");
        rig.poll();
    }
    TEST_ASSERT_EQUAL(1 + Session::FILE_QUEUE, rig.files.requests);
}

void test_a_file_call_is_not_taken_in_a_batch()
{
    Rig rig;
    rig.send("[{\"method\":\"server.files.get_directory\",\"params\":{\"path\":\"gcodes\"},"
             "\"id\":1}]");
    ASSERT_HOLDS(rig.sink.last(), "\"error\"");
    TEST_ASSERT_EQUAL(0, rig.files.requests);
}

void test_the_file_calls_of_a_client_that_left_are_dropped()
{
    Rig rig;
    rig.call("server.files.get_directory", GCODES);
    rig.call("server.files.get_directory", GCODES);
    rig.session.reset(0);
    rig.files.answer("{\"id\":7}");
    rig.poll();
    TEST_ASSERT_EQUAL(0, rig.sink.count);
    TEST_ASSERT_EQUAL(1, rig.files.requests);
}

void test_a_change_of_the_files_is_told_to_every_client()
{
    Rig rig;
    rig.files.answer("", "{\"method\":\"notify_filelist_changed\"}"); // of an upload
    rig.poll();
    TEST_ASSERT_EQUAL(2, rig.sink.count);
    ASSERT_HOLDS(rig.sink.last(), "notify_filelist_changed");
}

void test_the_stop_is_taken_with_a_file_call_under_way()
{
    Rig rig;
    rig.call("server.files.get_directory", GCODES);
    rig.call("printer.emergency_stop");
    TEST_ASSERT_EQUAL(1, rig.machine.stops);
}

void test_a_subscriber_gets_the_status_once_a_second()
{
    Rig rig;
    rig.poll(5000);
    TEST_ASSERT_EQUAL(0, rig.sink.count);
    rig.call("printer.objects.subscribe", "{\"objects\":{\"toolhead\":null}}");
    rig.poll();
    const size_t sent = rig.sink.count;
    rig.poll(999);
    TEST_ASSERT_EQUAL(sent, rig.sink.count);
    rig.poll(1);
    TEST_ASSERT_EQUAL(sent + 1, rig.sink.count);
    ASSERT_HOLDS(rig.sink.last(), "\"method\":\"notify_status_update\"");
    ASSERT_HOLDS(rig.sink.last(), "\"toolhead\"");
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"webhooks\""));
    rig.session.reset(0);
    rig.poll(5000);
    TEST_ASSERT_EQUAL(sent + 1, rig.sink.count);
}

void test_a_change_of_the_probing_is_pushed_at_once()
{
    Rig rig;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"manual_probe\":null}}");
    ASSERT_HOLDS(rig.sink.last(), "\"is_active\":false,\"z_position\":null,"
                                  "\"z_position_lower\":null,\"z_position_upper\":null");
    rig.poll();
    const size_t sent = rig.sink.count;
    rig.machine.snapshot.probe = {true, -0.05F, false, 0.0F, true, 0.15F};
    rig.poll(1);
    TEST_ASSERT_EQUAL(sent + 1, rig.sink.count);
    ASSERT_HOLDS(rig.sink.last(), "\"is_active\":true,\"z_position\":-0.050,"
                                  "\"z_position_lower\":null,\"z_position_upper\":0.150");
    rig.poll(1);
    TEST_ASSERT_EQUAL(sent + 1, rig.sink.count);
}

void test_the_mesh_is_shown_and_pushed_only_when_it_changes()
{
    Rig rig;
    rig.machine.snapshot.mesh.area_min[0] = 20.0F;
    rig.machine.snapshot.mesh.area_max[0] = 200.0F;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"bed_mesh\":null,\"configfile\":null}}");
    ASSERT_HOLDS(rig.sink.last(), "\"profile_name\":\"\"");
    ASSERT_HOLDS(rig.sink.last(), "\"probed_matrix\":[[]],\"mesh_matrix\":[[]],\"profiles\":{}");
    ASSERT_HOLDS(rig.sink.last(), "\"bed_mesh\":{\"probe_count\":[4,4],\"mesh_min\":[20.000,0.000],"
                                  "\"mesh_max\":[200.000,0.000]}");
    ASSERT_HOLDS(rig.sink.last(), "\"save_config_pending\":false,\"save_config_pending_items\":{}");
    rig.poll();

    auto& view = rig.machine.snapshot.mesh;
    view.mesh.points[0] = 3; // more in X than in Y: a row is one Y
    view.mesh.points[1] = 2;
    view.mesh.max_mm[0] = 200.0F;
    view.mesh.max_mm[1] = 100.0F;
    view.mesh.offset_mm[0][2] = 0.25F;
    view.mesh.offset_mm[1][0] = -0.5F;
    view.known = view.active = view.unsaved = true;
    ++view.revision;
    rig.poll(1);
    ASSERT_HOLDS(rig.sink.last(), "\"method\":\"notify_status_update\"");
    ASSERT_HOLDS(rig.sink.last(), "\"profile_name\":\"default\"");
    ASSERT_HOLDS(rig.sink.last(), "\"mesh_max\":[200.000,100.000]");
    ASSERT_HOLDS(rig.sink.last(), "\"probed_matrix\":[[0.000,0.000,0.250],[-0.500,0.000,0.000]]");
    ASSERT_HOLDS(rig.sink.last(), "\"profiles\":{\"default\":{\"points\":[[0.000,0.000,0.250],");
    ASSERT_HOLDS(rig.sink.last(), "\"configfile\":{\"save_config_pending\":true,"
                                  "\"save_config_pending_items\":{\"bed_mesh default\":{}}");
    rig.poll(1500);
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"profiles\""));
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"configfile\""));

    // Not in use: out of the map, and still in the list.
    view.active = view.unsaved = false;
    ++view.revision;
    rig.poll(1);
    ASSERT_HOLDS(rig.sink.last(), "\"profile_name\":\"\"");
    ASSERT_HOLDS(rig.sink.last(), "\"profiles\":{\"default\":{");
    ASSERT_HOLDS(rig.sink.last(), "\"save_config_pending\":false");
}

void test_the_z_offset_is_shown_with_its_save_button()
{
    Rig rig;
    auto& view = rig.machine.snapshot.mesh;
    view.z_adjust = -0.05F;
    view.offset_unsaved = true;
    rig.call("printer.objects.subscribe",
             "{\"objects\":{\"gcode_move\":null,\"gcode\":null,\"configfile\":null}}");
    ASSERT_HOLDS(rig.sink.last(), "\"homing_origin\":[0,0,-0.050,0]");
    ASSERT_HOLDS(rig.sink.last(), "\"commands\":{\"Z_OFFSET_APPLY_ENDSTOP\":{}}");
    ASSERT_HOLDS(rig.sink.last(), "\"save_config_pending_items\":{\"z_offset\":{}}");
    rig.poll(1500);
    ASSERT_HOLDS(rig.sink.last(), "\"homing_origin\":[0,0,-0.050,0]");
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"commands\""));
}

void test_a_script_is_run_one_line_at_a_time()
{
    Rig rig;
    rig.script("G28\\nG1 X5 F600");
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    TEST_ASSERT_EQUAL_STRING("G28", rig.machine.lines[0]);
    rig.poll();
    TEST_ASSERT_EQUAL(1, rig.machine.count); // not answered yet
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL_STRING("G1 X5 F600", rig.machine.lines[1]);
    TEST_ASSERT_EQUAL(0, rig.sink.count);
    rig.machine.say("// limited: ACCEL");
    rig.machine.say("ok");
    rig.poll();
    ASSERT_HOLDS(rig.sink.before(), "\"notify_gcode_response\",\"params\":[\"// limited: ACCEL\"]");
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"result\":\"ok\"");
}

void test_the_first_error_ends_the_script_and_restores_what_it_saved()
{
    Rig rig;
    rig.script("SAVE_GCODE_STATE NAME=a\\nG91\\nG1 X500\\nG1 X1\\nRESTORE_GCODE_STATE NAME=a");
    rig.machine.say("ok");
    rig.poll();
    rig.machine.say("ok");
    rig.poll();
    rig.machine.say("!! travel");
    rig.poll();
    TEST_ASSERT_EQUAL_STRING("RESTORE_GCODE_STATE", rig.machine.lines[3]);
    TEST_ASSERT_EQUAL(4, rig.machine.count);
    ASSERT_HOLDS(rig.sink.before(), "\"params\":[\"!! travel\"]");
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"error\":{");
    ASSERT_HOLDS(rig.sink.last(), "!! travel");
    // The answer of the restore belongs to nobody, and the next script starts clean.
    rig.machine.say("ok");
    rig.poll();
    rig.script("M114");
    TEST_ASSERT_EQUAL_STRING("M114", rig.machine.lines[4]);
}

void test_a_second_script_is_refused_while_one_is_under_way()
{
    Rig rig;
    rig.script("G4 P5000");
    rig.script("G28");
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    ASSERT_HOLDS(rig.sink.last(), "!! busy");
}

void test_the_stop_does_not_wait_for_the_lines()
{
    Rig rig;
    rig.script("G4 P5000");
    rig.call("printer.emergency_stop");
    TEST_ASSERT_EQUAL(1, rig.machine.stops);
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
    rig.script("G28\\nm112");
    TEST_ASSERT_EQUAL(2, rig.machine.stops);
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    rig.machine.taking = false;
    rig.script("M112");
    TEST_ASSERT_EQUAL(3, rig.machine.stops);
}

// Mainsail changes its panels on these, not on the status (#196).
void test_a_subscriber_is_told_that_the_board_shut_down_and_came_back()
{
    Rig rig;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"toolhead\":null}}");
    rig.poll();
    size_t sent = rig.sink.count;
    rig.machine.snapshot.state = TopState::Active; // ready all the same
    rig.poll(1);
    TEST_ASSERT_EQUAL(sent, rig.sink.count);
    rig.machine.snapshot.state = TopState::Estop;
    rig.poll(1);
    TEST_ASSERT_EQUAL(sent + 1, rig.sink.count);
    TEST_ASSERT_EQUAL_STRING("{\"jsonrpc\":\"2.0\",\"method\":\"notify_klippy_shutdown\"}",
                             rig.sink.last());
    rig.poll(1);
    TEST_ASSERT_EQUAL(sent + 1, rig.sink.count);
    rig.machine.snapshot.state = TopState::Idle;
    rig.poll(1);
    ASSERT_HOLDS(rig.sink.last(), "\"notify_klippy_ready\"");
}

void test_a_restart_is_refused_while_the_machine_moves()
{
    Rig rig;
    rig.machine.snapshot.state = TopState::Active;
    rig.call("printer.firmware_restart");
    TEST_ASSERT_EQUAL(0, rig.machine.restarts);
    ASSERT_HOLDS(rig.sink.last(), "!! rejected");
    rig.machine.snapshot.state = TopState::Estop;
    rig.call("printer.restart");
    TEST_ASSERT_EQUAL(1, rig.machine.restarts);
}

void test_a_script_that_cannot_be_taken_is_refused()
{
    Rig rig;
    rig.machine.taking = false;
    rig.script("G28");
    ASSERT_HOLDS(rig.sink.last(), "!! busy");
    rig.machine.taking = true;
    rig.send("[{\"method\":\"printer.gcode.script\",\"params\":{\"script\":\"G28\"},\"id\":1}]");
    ASSERT_HOLDS(rig.sink.last(), "No script in a batch");
    rig.call("printer.gcode.script", "{}");
    ASSERT_HOLDS(rig.sink.last(), "Script missing or too long");
    static char long_line[200];
    std::memset(long_line, 'G', sizeof long_line - 1);
    rig.script(long_line);
    ASSERT_HOLDS(rig.sink.last(), "Line too long");
    TEST_ASSERT_EQUAL(0, rig.machine.count);
}

void test_a_line_that_answers_no_script_is_passed_on()
{
    Rig rig;
    rig.machine.say("!! driver");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"notify_gcode_response\",\"params\":[\"!! driver\"]");
}

void test_a_message_that_does_not_fit_the_answer_is_an_error()
{
    Rig rig;
    static char message[Session::REPLY + 1000];
    static char value[Session::REPLY];
    std::memset(value, 'a', sizeof value - 1);
    std::snprintf(message, sizeof message,
                  "{\"method\":\"server.database.post_item\",\"params\":{\"value\":\"%s\"},"
                  "\"id\":3}",
                  value);
    rig.send(message);
    ASSERT_HOLDS(rig.sink.last(), "\"error\"");
}

constexpr const char* LAYOUT =
    "{\"namespace\":\"mainsail\",\"key\":\"dashboard.one\",\"value\":[{\"name\":\"a\"}]}";

void test_a_setting_posted_is_read_back()
{
    Rig rig;
    rig.call("server.database.post_item", LAYOUT);
    ASSERT_HOLDS(rig.sink.last(), "\"value\":[{\"name\":\"a\"}]}");
    rig.call("server.database.get_item", "{\"namespace\":\"mainsail\"}");
    ASSERT_HOLDS(rig.sink.last(), "\"result\":{\"namespace\":\"mainsail\",\"key\":null,"
                                  "\"value\":{\"dashboard\":{\"one\":[{\"name\":\"a\"}]}}}");
    rig.call("server.database.get_item", "{\"namespace\":\"mainsail\",\"key\":\"dashboard.one\"}");
    ASSERT_HOLDS(rig.sink.last(), "\"value\":[{\"name\":\"a\"}]}");
}

void test_a_setting_deleted_or_never_posted_is_an_error()
{
    Rig rig;
    const char* key = "{\"namespace\":\"mainsail\",\"key\":\"dashboard.one\"}";
    rig.call("server.database.get_item", key);
    ASSERT_HOLDS(rig.sink.last(), "\"code\":404");
    rig.call("server.database.post_item", LAYOUT);
    rig.call("server.database.delete_item", key);
    ASSERT_HOLDS(rig.sink.last(), "\"result\"");
    rig.call("server.database.get_item", key);
    ASSERT_HOLDS(rig.sink.last(), "\"code\":404");
    rig.call("server.database.delete_item", key);
    ASSERT_HOLDS(rig.sink.last(), "\"code\":404");
}

void test_another_namespace_keeps_nothing()
{
    Rig rig;
    rig.call("server.database.post_item", "{\"namespace\":\"webcams\",\"key\":\"a\",\"value\":1}");
    ASSERT_HOLDS(rig.sink.last(), "\"value\":1}");
    rig.call("server.database.get_item", "{\"namespace\":\"webcams\"}");
    ASSERT_HOLDS(rig.sink.last(), "\"value\":{}}");
    TEST_ASSERT_EQUAL(2, rig.settings.size());
}

void test_settings_longer_than_an_answer_are_read_whole()
{
    Rig rig;
    const std::string value = "\"" + std::string(Session::REPLY, 'x') + "\"";
    TEST_ASSERT_TRUE(rig.settings.set("a", value.c_str(), value.size()));
    rig.call("server.database.get_item", "{\"namespace\":\"mainsail\"}");
    TEST_ASSERT_TRUE(rig.sink.whole.size() > value.size());
    TEST_ASSERT_TRUE(rig.sink.whole.find(value + "}}") != std::string::npos);
}

void test_settings_read_by_a_key_written_in_escapes_are_read_whole()
{
    Rig rig;
    std::string escaped;
    for (size_t i = 0; i + 1 < Settings::KEY; ++i) {
        escaped += "\\u0061";
    }
    const std::string key(Settings::KEY - 1, 'a');
    const std::string value =
        "\"" + std::string(Settings::CAPACITY - Settings::KEY - 16, 'x') + "\"";
    TEST_ASSERT_TRUE(rig.settings.set(key.c_str(), value.c_str(), value.size()));
    const std::string message =
        "{\"method\":\"server.database.get_item\",\"params\":{\"namespace\":"
        "\"mainsail\",\"key\":\"" +
        escaped + "\"},\"id\":7}";
    rig.send(message.c_str());
    TEST_ASSERT_TRUE(rig.sink.whole.find(value + "}}") != std::string::npos);
}

void test_a_setting_that_does_not_fit_is_an_error()
{
    Rig rig;
    const std::string value = "\"" + std::string(Settings::CAPACITY - 16, 'x') + "\"";
    TEST_ASSERT_TRUE(rig.settings.set("a", value.c_str(), value.size()));
    rig.call("server.database.post_item", LAYOUT);
    ASSERT_HOLDS(rig.sink.last(), "\"error\"");
}

void test_a_change_is_saved_two_seconds_after_the_last()
{
    Rig rig;
    rig.poll();
    rig.call("server.database.post_item", LAYOUT);
    rig.poll(1500);
    rig.call("server.database.post_item", LAYOUT);
    rig.poll(1500);
    TEST_ASSERT_EQUAL(0, rig.files.requests);
    rig.poll(600);
    TEST_ASSERT_EQUAL(1, rig.files.requests);
    TEST_ASSERT_TRUE(rig.files.last.kind == vertex::web::FileCall::Kind::Save);
    TEST_ASSERT_EQUAL(rig.settings.size(), rig.files.last.length);
    const size_t sent = rig.sink.count;
    rig.files.answer("ok");
    rig.poll(3000);
    TEST_ASSERT_EQUAL(sent, rig.sink.count); // no client asked
    TEST_ASSERT_EQUAL(1, rig.files.requests);
}

void test_a_change_waits_for_the_job_to_end()
{
    Rig rig;
    rig.machine.snapshot.job = vertex::core::JobState::Paused;
    rig.call("server.database.post_item", LAYOUT);
    rig.poll(5000);
    TEST_ASSERT_EQUAL(0, rig.files.requests);
    rig.machine.snapshot.job = vertex::core::JobState::None;
    rig.poll();
    TEST_ASSERT_EQUAL(1, rig.files.requests);
}

void test_a_save_that_fails_is_told_once()
{
    Rig rig;
    for (int i = 0; i < 2; ++i) {
        rig.call("server.database.post_item", LAYOUT);
        const size_t before = rig.sink.count;
        rig.poll(2500);
        rig.files.answer("failed");
        rig.poll();
        TEST_ASSERT_EQUAL(i == 0 ? before + Session::CLIENTS : before, rig.sink.count);
    }
    TEST_ASSERT_EQUAL(2, rig.files.requests);
}

// The board answers no blank and no comment line, so none may be waited for.
void test_lines_the_board_does_not_answer_are_not_handed_over()
{
    Rig rig;
    rig.script("; home\\n   \\nG28\\r\\n\\r\\n; done");
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    ASSERT_HOLDS(rig.machine.lines[0], "G28");
    rig.machine.say("ok");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
    rig.script("; only a comment");
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
    TEST_ASSERT_EQUAL(1, rig.machine.count);
}

void test_a_stop_is_found_in_a_script_that_is_refused()
{
    Rig rig;
    static char text[900];
    std::memset(text, 'x', 150);
    std::snprintf(text + 150, sizeof text - 150, "\\nM112");
    static char message[1200];
    std::snprintf(message, sizeof message,
                  "{\"method\":\"printer.gcode.script\",\"params\":{\"script\":\";%s\"},\"id\":1}",
                  text);
    rig.send(message);
    TEST_ASSERT_EQUAL(1, rig.machine.stops);
    std::memset(text, 'x', 700);
    std::snprintf(text + 700, sizeof text - 700, "\\n m112 ;now");
    std::snprintf(message, sizeof message,
                  "{\"method\":\"printer.gcode.script\",\"params\":{\"script\":\";%s\"},\"id\":1}",
                  text);
    rig.send(message);
    TEST_ASSERT_EQUAL(2, rig.machine.stops);
    std::memset(text + 700, 'x', 5);
    std::snprintf(text + 705, sizeof text - 705, " M112");
    std::snprintf(message, sizeof message,
                  "{\"method\":\"printer.gcode.script\",\"params\":{\"script\":\";%s\"},\"id\":1}",
                  text);
    rig.send(message);
    TEST_ASSERT_EQUAL(2, rig.machine.stops); // inside a comment it stops nothing
}

// A client gone in the middle of a jog leaves the modes as it found them, and the answers still
// owed are not credited to the next script.
void test_a_client_that_goes_away_leaves_the_modes_restored()
{
    Rig rig;
    rig.script("SAVE_GCODE_STATE\\nG91\\nG1 X10\\nRESTORE_GCODE_STATE");
    rig.machine.say("ok");
    rig.poll();
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL(3, rig.machine.count);
    rig.session.reset(0);
    rig.poll();
    TEST_ASSERT_EQUAL(3, rig.machine.count); // the move is not answered yet
    rig.script("G90");
    ASSERT_HOLDS(rig.sink.last(), "!! busy");
    TEST_ASSERT_EQUAL(3, rig.machine.count);
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL_STRING("RESTORE_GCODE_STATE", rig.machine.lines[3]);
    rig.machine.say("ok");
    rig.poll();
    rig.script("G90");
    TEST_ASSERT_EQUAL_STRING("G90", rig.machine.lines[4]);
}

// The board lets M25 and M24 pass a line that waits, so the browser must be able to send them.
void test_pause_and_resume_pass_a_script_under_way()
{
    Rig rig;
    rig.script("M400\\nG28");
    rig.script("M25");
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
    TEST_ASSERT_EQUAL_STRING("M25", rig.machine.lines[1]);
    rig.machine.say("!! rejected"); // of the M25: the script goes on
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"params\":[\"!! rejected\"]");
    TEST_ASSERT_EQUAL(2, rig.machine.count);
    rig.script("M24");
    TEST_ASSERT_EQUAL_STRING("M24", rig.machine.lines[2]);
    rig.machine.say("ok"); // of the M24
    rig.poll();
    TEST_ASSERT_EQUAL(3, rig.machine.count);
    rig.machine.say("ok"); // of the M400
    rig.poll();
    TEST_ASSERT_EQUAL_STRING("G28", rig.machine.lines[3]);
}

void test_the_hotend_is_shown()
{
    Rig rig;
    rig.machine.snapshot.hotend_c = 200.5F;
    rig.machine.snapshot.hotend_target_c = 210.0F;
    rig.machine.snapshot.hotend_power = 0.5F;
    rig.call("printer.objects.query",
             "{\"objects\":{\"extruder\":null,\"heaters\":null,\"configfile\":null}}");
    ASSERT_HOLDS(rig.sink.last(),
                 "\"extruder\":{\"temperature\":200.500,\"target\":210.000,\"power\":0.500}");
    ASSERT_HOLDS(rig.sink.last(), "\"available_heaters\":[\"heater_bed\",\"extruder\"]");
    ASSERT_HOLDS(rig.sink.last(), "\"available_sensors\":[\"heater_bed\",\"extruder\"]");
    ASSERT_HOLDS(rig.sink.last(), "\"extruder\":{\"min_temp\":0,\"max_temp\":245}");
}

void test_the_bed_is_shown()
{
    Rig rig;
    rig.machine.snapshot.bed_c = 60.0F;
    rig.machine.snapshot.bed_target_c = 60.0F;
    rig.machine.snapshot.bed_power = 0.5F;
    rig.machine.snapshot.bed_max_target_c = 100.0F;
    rig.call("printer.objects.subscribe",
             "{\"objects\":{\"heater_bed\":null,\"heaters\":null,\"configfile\":null}}");
    ASSERT_HOLDS(rig.sink.last(),
                 "\"heater_bed\":{\"temperature\":60.000,\"target\":60.000,\"power\":0.500}");
    ASSERT_HOLDS(rig.sink.last(), "\"heater_bed\":{\"min_temp\":0,\"max_temp\":100.000}");
    rig.machine.snapshot.bed_c = 61.0F;
    rig.poll(1500);
    ASSERT_HOLDS(rig.sink.last(), "\"heater_bed\":{\"temperature\":61.000");
}

// The board lets M105 and TURN_OFF_HEATERS pass an M109 that waits, so the browser must too.
void test_the_report_and_the_cooldown_pass_an_m109()
{
    Rig rig;
    rig.script("M109 S200");
    rig.script("M105");
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
    rig.machine.say("ok T:26.4 /200.0");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "ok T:26.4 /200.0");
    rig.script("TURN_OFF_HEATERS");
    TEST_ASSERT_EQUAL_STRING("TURN_OFF_HEATERS", rig.machine.lines[2]);
    rig.machine.say("ok");
    rig.machine.say("!! hotend target changed");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "!! hotend target changed");
}

// An M105 of a script of its own answers with its temperatures and ends it.
void test_an_m105_script_ends_at_its_report()
{
    Rig rig;
    rig.script("M105");
    rig.machine.say("ok T:26.4 /0.0");
    rig.poll();
    ASSERT_HOLDS(rig.sink.before(), "ok T:26.4 /0.0");
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
}

// The interface takes a list sent again for a new one, and draws the chart anew.
void test_a_push_leaves_out_what_never_changes()
{
    Rig rig;
    rig.call(
        "printer.objects.subscribe",
        "{\"objects\":{\"extruder\":null,\"heaters\":null,\"configfile\":null,\"toolhead\":null}}");
    ASSERT_HOLDS(rig.sink.last(), "\"heaters\":{");
    ASSERT_HOLDS(rig.sink.last(), "\"configfile\":{");
    ASSERT_HOLDS(rig.sink.last(), "\"axis_minimum\":[");
    ASSERT_HOLDS(rig.sink.last(), "\"axis_maximum\":[");
    rig.poll(1500);
    ASSERT_HOLDS(rig.sink.last(), "\"extruder\":{");
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"heaters\":{"));
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"configfile\":{"));
    ASSERT_HOLDS(rig.sink.last(), "\"homed_axes\":");
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"axis_m")); // the map of the mesh (#348)
}

void test_a_long_comment_does_not_refuse_the_script()
{
    Rig rig;
    static char text[101];
    std::memset(text, 'x', 100);
    static char script[256];
    std::snprintf(script, sizeof script, "; %s\\nG28 ; %s", text, text);
    rig.script(script);
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    ASSERT_HOLDS(rig.machine.lines[0], "G28 ;");
}

void test_an_error_already_waiting_is_not_the_new_script_s()
{
    Rig rig;
    rig.machine.say("!! driver");
    rig.script("G28");
    rig.poll();
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"error\""));
    rig.machine.say("ok");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"id\":7,\"result\":\"ok\"");
}

void test_a_script_with_a_long_id_is_answered()
{
    Rig rig;
    rig.send("{\"method\":\"printer.gcode.script\",\"params\":{\"script\":\"G28\"},"
             "\"id\":\"123e4567-e89b-12d3-a456-426614174000\"}");
    rig.machine.say("ok");
    rig.poll();
    ASSERT_HOLDS(rig.sink.last(), "\"id\":\"123e4567-e89b-12d3-a456-426614174000\",\"result\"");
}

void test_each_client_gets_the_answer_of_its_own_call()
{
    Rig rig;
    rig.from = 1;
    rig.call("printer.info");
    TEST_ASSERT_EQUAL(1, rig.sink.count);
    TEST_ASSERT_EQUAL(1, rig.sink.client());
    rig.script("G28");
    rig.from = 0;
    rig.call("printer.info");
    TEST_ASSERT_EQUAL(0, rig.sink.client());
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL(1, rig.sink.client()); // the script was of the second
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
}

void test_a_script_of_the_second_client_is_busy_while_one_is_under_way()
{
    Rig rig;
    rig.script("G28");
    rig.from = 1;
    rig.script("G1 X1 F600");
    TEST_ASSERT_EQUAL(1, rig.machine.count);
    TEST_ASSERT_EQUAL(1, rig.sink.client());
    TEST_ASSERT_EQUAL(2, rig.sink.count); // the error and the console line, both to it alone
    ASSERT_HOLDS(rig.sink.before(), "\"error\"");
    ASSERT_HOLDS(rig.sink.last(), "!! busy");
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL(0, rig.sink.client());
    ASSERT_HOLDS(rig.sink.last(), "\"result\":\"ok\"");
}

void test_a_line_of_the_board_goes_to_both_clients()
{
    Rig rig;
    rig.machine.say("!! driver");
    rig.poll();
    TEST_ASSERT_EQUAL(2, rig.sink.count);
    TEST_ASSERT_EQUAL(0, rig.sink.client_before());
    TEST_ASSERT_EQUAL(1, rig.sink.client());
    TEST_ASSERT_EQUAL_STRING(rig.sink.before(), rig.sink.last());
}

void test_each_subscriber_gets_its_own_objects()
{
    Rig rig;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"toolhead\":null}}");
    rig.from = 1;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"webhooks\":null}}");
    rig.poll();
    ASSERT_HOLDS(rig.sink.before(), "\"toolhead\"");
    ASSERT_HOLDS(rig.sink.last(), "\"webhooks\"");
    TEST_ASSERT_NULL(std::strstr(rig.sink.last(), "\"toolhead\""));
    TEST_ASSERT_EQUAL(0, rig.sink.client_before());
    TEST_ASSERT_EQUAL(1, rig.sink.client());
}

void test_a_client_that_goes_away_leaves_the_other_subscribed()
{
    Rig rig;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"toolhead\":null}}");
    rig.from = 1;
    rig.script("SAVE_GCODE_STATE\\nG91");
    rig.session.reset(0); // not the owner of the script
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL_STRING("G91", rig.machine.lines[1]);
    const size_t sent = rig.sink.count;
    rig.poll(2000);
    TEST_ASSERT_EQUAL(sent, rig.sink.count); // client 0 is gone and 1 never subscribed
    rig.from = 0;
    rig.call("printer.objects.subscribe", "{\"objects\":{\"toolhead\":null}}");
    rig.session.reset(1); // the owner
    const size_t before = rig.sink.count;
    rig.poll(2000);
    TEST_ASSERT_EQUAL(before + 1, rig.sink.count);
    TEST_ASSERT_EQUAL(0, rig.sink.client());
}

void test_the_script_of_a_client_that_went_away_answers_nobody()
{
    Rig rig;
    rig.from = 1;
    rig.script("SAVE_GCODE_STATE\\nG91\\nG1 X10");
    rig.machine.say("ok");
    rig.poll();
    rig.session.reset(1);
    rig.machine.say("ok");
    rig.poll();
    TEST_ASSERT_EQUAL(0, rig.sink.count);
    TEST_ASSERT_EQUAL_STRING("RESTORE_GCODE_STATE", rig.machine.lines[2]);
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_each_method_of_connection_and_state_is_answered);
    RUN_TEST(test_an_unknown_method_and_bad_json_are_errors);
    RUN_TEST(test_a_batch_is_answered_as_a_batch);
    RUN_TEST(test_the_status_follows_the_state_of_the_machine);
    RUN_TEST(test_a_subscriber_gets_the_status_once_a_second);
    RUN_TEST(test_a_folder_is_answered_when_the_card_has_it);
    RUN_TEST(test_the_changes_of_the_files_go_to_the_card);
    RUN_TEST(test_an_uploaded_file_is_started_when_the_console_is_free);
    RUN_TEST(test_the_root_of_the_cards_can_be_written);
    RUN_TEST(test_file_calls_are_queued_up_to_a_limit);
    RUN_TEST(test_a_file_call_is_not_taken_in_a_batch);
    RUN_TEST(test_the_file_calls_of_a_client_that_left_are_dropped);
    RUN_TEST(test_a_change_of_the_files_is_told_to_every_client);
    RUN_TEST(test_the_stop_is_taken_with_a_file_call_under_way);
    RUN_TEST(test_the_status_tells_the_fan_and_the_factors);
    RUN_TEST(test_the_status_tells_the_modes);
    RUN_TEST(test_the_status_tells_the_job);
    RUN_TEST(test_the_whole_status_with_the_longest_job_fits);
    RUN_TEST(test_a_job_is_started_paused_resumed_and_cancelled);
    RUN_TEST(test_a_file_name_cannot_add_a_line_nor_be_cut);
    RUN_TEST(test_a_start_waits_for_no_script);
    RUN_TEST(test_a_cancel_passes_a_script_that_waits);
    RUN_TEST(test_a_cancel_with_no_job_does_not_pass_a_script_that_waits);
    RUN_TEST(test_a_change_of_the_probing_is_pushed_at_once);
    RUN_TEST(test_the_mesh_is_shown_and_pushed_only_when_it_changes);
    RUN_TEST(test_the_z_offset_is_shown_with_its_save_button);
    RUN_TEST(test_a_script_is_run_one_line_at_a_time);
    RUN_TEST(test_the_first_error_ends_the_script_and_restores_what_it_saved);
    RUN_TEST(test_a_second_script_is_refused_while_one_is_under_way);
    RUN_TEST(test_the_stop_does_not_wait_for_the_lines);
    RUN_TEST(test_a_restart_is_refused_while_the_machine_moves);
    RUN_TEST(test_a_script_that_cannot_be_taken_is_refused);
    RUN_TEST(test_a_line_that_answers_no_script_is_passed_on);
    RUN_TEST(test_a_message_that_does_not_fit_the_answer_is_an_error);
    RUN_TEST(test_a_setting_posted_is_read_back);
    RUN_TEST(test_a_setting_deleted_or_never_posted_is_an_error);
    RUN_TEST(test_another_namespace_keeps_nothing);
    RUN_TEST(test_settings_longer_than_an_answer_are_read_whole);
    RUN_TEST(test_settings_read_by_a_key_written_in_escapes_are_read_whole);
    RUN_TEST(test_a_setting_that_does_not_fit_is_an_error);
    RUN_TEST(test_a_change_is_saved_two_seconds_after_the_last);
    RUN_TEST(test_a_change_waits_for_the_job_to_end);
    RUN_TEST(test_a_save_that_fails_is_told_once);
    RUN_TEST(test_lines_the_board_does_not_answer_are_not_handed_over);
    RUN_TEST(test_a_stop_is_found_in_a_script_that_is_refused);
    RUN_TEST(test_a_client_that_goes_away_leaves_the_modes_restored);
    RUN_TEST(test_pause_and_resume_pass_a_script_under_way);
    RUN_TEST(test_the_hotend_is_shown);
    RUN_TEST(test_the_bed_is_shown);
    RUN_TEST(test_the_report_and_the_cooldown_pass_an_m109);
    RUN_TEST(test_an_m105_script_ends_at_its_report);
    RUN_TEST(test_a_push_leaves_out_what_never_changes);
    RUN_TEST(test_a_long_comment_does_not_refuse_the_script);
    RUN_TEST(test_an_error_already_waiting_is_not_the_new_script_s);
    RUN_TEST(test_a_script_with_a_long_id_is_answered);
    RUN_TEST(test_each_client_gets_the_answer_of_its_own_call);
    RUN_TEST(test_a_script_of_the_second_client_is_busy_while_one_is_under_way);
    RUN_TEST(test_a_line_of_the_board_goes_to_both_clients);
    RUN_TEST(test_each_subscriber_gets_its_own_objects);
    RUN_TEST(test_a_client_that_goes_away_leaves_the_other_subscribed);
    RUN_TEST(test_a_subscriber_is_told_that_the_board_shut_down_and_came_back);
    RUN_TEST(test_the_script_of_a_client_that_went_away_answers_nobody);
    return UNITY_END();
}
