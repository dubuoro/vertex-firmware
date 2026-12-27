// The crossing between the server task and the state task, and the origin it accepts (#185).
#include <cstdio>
#include <cstring>
#include <unity.h>

#include "vertex/web/Bridge.hpp"
#include "vertex/web/Clients.hpp"
#include "vertex/web/Origin.hpp"

using vertex::core::JobState;
using vertex::core::Tick;
using vertex::core::TopState;
using vertex::web::Bridge;
using vertex::web::Snapshot;

void setUp() {}
void tearDown() {}

namespace
{

int stops = 0;
void countStop()
{
    ++stops;
}

void test_a_line_submitted_is_read_by_the_board_once()
{
    static Bridge bridge(countStop);
    char line[96];
    TEST_ASSERT_TRUE(bridge.submit("G28"));
    TEST_ASSERT_TRUE(bridge.readLine(line, sizeof line));
    TEST_ASSERT_EQUAL_STRING("G28", line);
    TEST_ASSERT_FALSE(bridge.readLine(line, sizeof line));
}

void test_a_fifth_line_waiting_is_refused()
{
    static Bridge bridge(countStop);
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_TRUE(bridge.submit("M114"));
    }
    TEST_ASSERT_FALSE(bridge.submit("M114"));
}

void test_an_answer_written_is_taken_in_order()
{
    static Bridge bridge(countStop);
    char line[96];
    TEST_ASSERT_FALSE(bridge.answer(line, sizeof line));
    bridge.writeLine("// limited: ACCEL");
    bridge.writeLine("ok");
    TEST_ASSERT_TRUE(bridge.answer(line, sizeof line));
    TEST_ASSERT_EQUAL_STRING("// limited: ACCEL", line);
    TEST_ASSERT_TRUE(bridge.answer(line, sizeof line));
    TEST_ASSERT_EQUAL_STRING("ok", line);
}

void test_a_seventeenth_answer_is_dropped_and_counted()
{
    static Bridge bridge(countStop);
    for (int i = 0; i < 17; ++i) {
        bridge.writeLine("ok");
    }
    TEST_ASSERT_EQUAL(1, bridge.lost());
}

void test_the_reader_sees_the_last_snapshot_published()
{
    static Bridge bridge(countStop);
    Snapshot out;
    out.state = TopState::Idle;
    bridge.read(out);
    TEST_ASSERT_TRUE(out.state == TopState::Init);
    Snapshot in;
    for (int i = 1; i <= 3; ++i) { // more publishes than a reader takes
        in.position[0] = static_cast<float>(i);
        bridge.publish(in);
    }
    bridge.read(out);
    TEST_ASSERT_EQUAL_FLOAT(3.0F, out.position[0]);
    bridge.read(out);
    TEST_ASSERT_EQUAL_FLOAT(3.0F, out.position[0]);
    in.position[0] = 4.0F;
    bridge.publish(in);
    bridge.read(out);
    TEST_ASSERT_EQUAL_FLOAT(4.0F, out.position[0]);
}

void test_the_stop_calls_at_once_and_queues_nothing()
{
    static Bridge bridge(countStop);
    char line[96];
    stops = 0;
    bridge.stop();
    TEST_ASSERT_EQUAL(1, stops);
    TEST_ASSERT_FALSE(bridge.readLine(line, sizeof line));
}

void test_a_restart_is_wanted_once()
{
    static Bridge bridge(countStop);
    TEST_ASSERT_FALSE(bridge.restartWanted());
    bridge.restart();
    TEST_ASSERT_TRUE(bridge.restartWanted());
    TEST_ASSERT_FALSE(bridge.restartWanted());
}

void test_only_the_address_of_the_board_is_an_origin()
{
    using vertex::web::originAllowed;
    const uint8_t parts[4] = {192, 168, 1, 50};
    uint32_t address = 0;
    std::memcpy(&address, parts, sizeof address);
    for (const char* origin : {"", "http://192.168.1.50", "http://192.168.1.50:80"}) {
        TEST_ASSERT_TRUE_MESSAGE(originAllowed(origin, address), origin);
    }
    for (const char* origin : {"http://192.168.1.5", "http://192.168.1.500",
                               "http://192.168.1.50.evil.com", "https://192.168.1.50", "null"}) {
        TEST_ASSERT_FALSE_MESSAGE(originAllowed(origin, address), origin);
    }
    TEST_ASSERT_TRUE(originAllowed("", 0));
    TEST_ASSERT_FALSE(originAllowed("http://0.0.0.0", 0));
}

void test_a_third_client_takes_the_place_of_the_oldest()
{
    vertex::web::Clients clients;
    TEST_ASSERT_EQUAL(-1, clients.open(10).evicted);
    TEST_ASSERT_EQUAL(-1, clients.open(11).evicted);
    const auto third = clients.open(12);
    TEST_ASSERT_EQUAL(10, third.evicted);
    TEST_ASSERT_EQUAL(0, third.place);
    TEST_ASSERT_EQUAL(-1, clients.close(10)); // its close comes later and finds nothing
    const auto fourth = clients.open(13);
    TEST_ASSERT_EQUAL(11, fourth.evicted);
    TEST_ASSERT_EQUAL(1, fourth.place);
}

void test_a_closed_place_is_taken_again()
{
    vertex::web::Clients clients;
    (void)clients.open(10);
    (void)clients.open(11);
    TEST_ASSERT_EQUAL(0, clients.close(10));
    TEST_ASSERT_EQUAL(-1, clients.find(10));
    TEST_ASSERT_EQUAL(-1, clients.target(0));
    const auto next = clients.open(12);
    TEST_ASSERT_EQUAL(-1, next.evicted);
    TEST_ASSERT_EQUAL(0, next.place);
    TEST_ASSERT_EQUAL(1, clients.find(11));
}

void test_a_failed_client_is_sent_nothing_and_keeps_its_place_until_closed()
{
    vertex::web::Clients clients;
    (void)clients.open(10);
    clients.fail(0);
    TEST_ASSERT_EQUAL(-1, clients.target(0));
    TEST_ASSERT_EQUAL(0, clients.close(10));
    (void)clients.open(10);
    TEST_ASSERT_EQUAL(10, clients.target(0));
}

// What the socket takes at each try: a count, 0 for a full buffer, below 0 for an error.
struct FakeSocket
{
    bool send(const int (&takes)[4], int waits)
    {
        int next = 0;
        return vertex::web::sendWhole(
            "abcdef", 6,
            [&](const char* data, size_t length) {
                const int take = next < 4 ? takes[next++] : 0;
                for (int i = 0; i < take && i < static_cast<int>(length); ++i) {
                    sent[count++] = data[i];
                }
                return take;
            },
            [&] { return waits-- > 0; });
    }
    char sent[16] = {};
    size_t count = 0;
};

void test_a_message_taken_in_parts_is_sent_whole()
{
    FakeSocket socket;
    TEST_ASSERT_TRUE(socket.send({2, 0, 3, 1}, 1));
    TEST_ASSERT_EQUAL_STRING("abcdef", socket.sent);
}

void test_a_message_that_is_not_taken_in_time_fails()
{
    FakeSocket socket;
    TEST_ASSERT_FALSE(socket.send({2, 0, 0, 0}, 2));
}

void test_a_socket_error_fails_at_once()
{
    FakeSocket socket;
    TEST_ASSERT_FALSE(socket.send({2, -1, 4, 0}, 9));
    TEST_ASSERT_EQUAL(2, socket.count);
}

} // namespace

void test_a_start_crosses_to_the_board_with_its_path()
{
    static Bridge bridge(countStop);
    char path[vertex::gcode::PATH_CAPACITY] = {};
    TEST_ASSERT_FALSE(bridge.readStart(path));
    TEST_ASSERT_TRUE(bridge.start("dir/a.gcode"));
    TEST_ASSERT_TRUE(bridge.readStart(path));
    TEST_ASSERT_EQUAL_STRING("dir/a.gcode", path);
    TEST_ASSERT_FALSE(bridge.readStart(path));
}

void test_a_job_is_told_to_any_task()
{
    static Bridge bridge(countStop);
    TEST_ASSERT_FALSE(bridge.jobActive());
    (void)bridge.due(Tick(0), JobState::Paused);
    TEST_ASSERT_TRUE(bridge.jobActive());
    (void)bridge.due(Tick(1), JobState::None);
    TEST_ASSERT_FALSE(bridge.jobActive());
}

void test_a_snapshot_is_due_every_10_ms()
{
    static Bridge bridge(countStop);
    TEST_ASSERT_TRUE(bridge.due(Tick(5000), JobState::None));
    TEST_ASSERT_FALSE(bridge.due(Tick(5000), JobState::None));
    TEST_ASSERT_FALSE(bridge.due(Tick(24999), JobState::None));
    TEST_ASSERT_TRUE(bridge.due(Tick(25000), JobState::None));
    TEST_ASSERT_FALSE(bridge.due(Tick(25001), JobState::None));
}

// The server asks for the state after an "ok": it is not to read one from before the line.
void test_an_answer_or_a_job_makes_a_snapshot_due_at_once()
{
    static Bridge bridge(countStop);
    TEST_ASSERT_TRUE(bridge.due(Tick(5000), JobState::None));
    bridge.writeLine("ok");
    TEST_ASSERT_TRUE(bridge.due(Tick(5001), JobState::None));
    TEST_ASSERT_FALSE(bridge.due(Tick(5002), JobState::None));
    TEST_ASSERT_TRUE(bridge.due(Tick(5003), JobState::Running));
    TEST_ASSERT_FALSE(bridge.due(Tick(5004), JobState::Running));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_line_submitted_is_read_by_the_board_once);
    RUN_TEST(test_a_fifth_line_waiting_is_refused);
    RUN_TEST(test_an_answer_written_is_taken_in_order);
    RUN_TEST(test_a_seventeenth_answer_is_dropped_and_counted);
    RUN_TEST(test_the_reader_sees_the_last_snapshot_published);
    RUN_TEST(test_the_stop_calls_at_once_and_queues_nothing);
    RUN_TEST(test_a_restart_is_wanted_once);
    RUN_TEST(test_only_the_address_of_the_board_is_an_origin);
    RUN_TEST(test_a_third_client_takes_the_place_of_the_oldest);
    RUN_TEST(test_a_closed_place_is_taken_again);
    RUN_TEST(test_a_failed_client_is_sent_nothing_and_keeps_its_place_until_closed);
    RUN_TEST(test_a_message_taken_in_parts_is_sent_whole);
    RUN_TEST(test_a_message_that_is_not_taken_in_time_fails);
    RUN_TEST(test_a_socket_error_fails_at_once);
    RUN_TEST(test_a_start_crosses_to_the_board_with_its_path);
    RUN_TEST(test_a_job_is_told_to_any_task);
    RUN_TEST(test_a_snapshot_is_due_every_10_ms);
    RUN_TEST(test_an_answer_or_a_job_makes_a_snapshot_due_at_once);
    return UNITY_END();
}
