// The crossing between the server task and the state task, and the origin it accepts (#185).
#include <cstdio>
#include <cstring>
#include <unity.h>

#include "vertex/web/Bridge.hpp"
#include "vertex/web/Origin.hpp"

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

} // namespace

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
    return UNITY_END();
}
