// Host test of app::JobSource: the lines of a file as a console (#294, #297).
#include <cstring>
#include <string>
#include <unity.h>

#include "../../targets/host/platform/AssertFailed.hpp"
#include "../../targets/host/platform/Fakes.hpp"
#include "vertex/app/JobSource.hpp"

using namespace vertex;

void setUp() {}
void tearDown() {}

namespace
{

struct Rig
{
    host::FakeJobFile file;
    app::JobSource job{file};
    char line[96] = {};

    explicit Rig(const std::string& content, size_t chunk = 7)
    {
        file.content = content;
        file.chunk = chunk;
        job.start("a.gcode");
    }
    // The next command, answered at once; "" when there is none.
    std::string next()
    {
        for (int i = 0; i < 100; ++i) {
            if (job.readLine(line, sizeof line)) {
                job.writeLine("ok");
                return line;
            }
        }
        return "";
    }
};

void test_comments_and_blank_lines_are_dropped_and_counted()
{
    Rig rig("; header\r\n\r\n   \nG28 ; home\nG1 X1\n");
    TEST_ASSERT_EQUAL_STRING("G28 ", rig.next().c_str());
    TEST_ASSERT_EQUAL_UINT32(4, rig.job.line());
    TEST_ASSERT_EQUAL_STRING("G1 X1", rig.next().c_str());
    TEST_ASSERT_EQUAL_UINT32(5, rig.job.line());
    TEST_ASSERT_EQUAL_STRING("", rig.next().c_str());
    TEST_ASSERT_TRUE(rig.job.finished());
}

void test_a_last_line_with_no_newline_is_a_line()
{
    Rig rig("G1 X1");
    TEST_ASSERT_EQUAL_STRING("G1 X1", rig.next().c_str());
    rig.next();
    TEST_ASSERT_TRUE(rig.job.finished());
}

void test_no_line_is_handed_over_before_the_last_is_answered()
{
    Rig rig("G1 X1\nG1 X2\n", 64);
    TEST_ASSERT_TRUE(rig.job.readLine(rig.line, sizeof rig.line));
    TEST_ASSERT_FALSE(rig.job.readLine(rig.line, sizeof rig.line));
    rig.job.writeLine("// a comment is not an answer");
    TEST_ASSERT_FALSE(rig.job.readLine(rig.line, sizeof rig.line));
    rig.job.writeLine("ok");
    TEST_ASSERT_TRUE(rig.job.readLine(rig.line, sizeof rig.line));
    TEST_ASSERT_EQUAL_STRING("G1 X2", rig.line);
    TEST_ASSERT_FALSE(rig.job.finished()); // the last line is not answered
}

void test_a_long_comment_is_no_fault_and_a_long_command_is()
{
    Rig ok("; " + std::string(300, 'c') + "\nG1 X1 ;" + std::string(300, 'c') + "\n");
    TEST_ASSERT_EQUAL_STRING("G1 X1 ", ok.next().c_str());

    Rig bad("G1 X" + std::string(100, '1') + "\nG1 X2\n");
    TEST_ASSERT_EQUAL_STRING("", bad.next().c_str());
    TEST_ASSERT_TRUE(bad.job.fault() == app::JobSource::Fault::LineTooLong);
    TEST_ASSERT_FALSE(bad.job.finished());
}

void test_nothing_buffered_is_not_the_end()
{
    Rig rig("G1 X1\n");
    rig.file.waiting = true;
    TEST_ASSERT_EQUAL_STRING("", rig.next().c_str());
    TEST_ASSERT_FALSE(rig.job.finished());
    rig.file.waiting = false;
    TEST_ASSERT_EQUAL_STRING("G1 X1", rig.next().c_str());
}

void test_a_read_failure_is_a_fault()
{
    Rig rig("G1 X1\nG1 X2\n", 6);
    rig.file.fail_at = 6;
    TEST_ASSERT_EQUAL_STRING("G1 X1", rig.next().c_str());
    TEST_ASSERT_EQUAL_STRING("", rig.next().c_str());
    TEST_ASSERT_TRUE(rig.job.fault() == app::JobSource::Fault::Read);
}

void test_a_refusal_is_kept_and_stops_the_lines()
{
    Rig rig("G1 X999\nG1 X1\n", 64);
    TEST_ASSERT_TRUE(rig.job.readLine(rig.line, sizeof rig.line));
    rig.job.writeLine("!! out of range");
    TEST_ASSERT_EQUAL_STRING("!! out of range", rig.job.refusal());
    TEST_ASSERT_FALSE(rig.job.readLine(rig.line, sizeof rig.line));
}

void test_a_start_forgets_the_job_before()
{
    Rig rig("G1 X999\n", 64);
    TEST_ASSERT_TRUE(rig.job.readLine(rig.line, sizeof rig.line));
    rig.job.writeLine("!! out of range");
    rig.job.stop();
    TEST_ASSERT_FALSE(rig.file.is_open);
    rig.job.start("b.gcode");
    TEST_ASSERT_EQUAL_STRING("", rig.job.refusal());
    TEST_ASSERT_EQUAL_STRING("b.gcode", rig.file.path.c_str());
    TEST_ASSERT_EQUAL_STRING("G1 X999", rig.next().c_str());
    TEST_ASSERT_EQUAL_UINT32(1, rig.job.line());
}

void test_the_position_is_the_bytes_taken()
{
    Rig rig("; a\nG1 X1\r\n", 64);
    TEST_ASSERT_EQUAL_UINT32(0, rig.job.position());
    TEST_ASSERT_EQUAL_STRING("G1 X1", rig.next().c_str());
    TEST_ASSERT_EQUAL_STRING("", rig.next().c_str());
    TEST_ASSERT_EQUAL_UINT32(11, rig.job.position());
}

} // namespace

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_comments_and_blank_lines_are_dropped_and_counted);
    RUN_TEST(test_a_last_line_with_no_newline_is_a_line);
    RUN_TEST(test_no_line_is_handed_over_before_the_last_is_answered);
    RUN_TEST(test_a_long_comment_is_no_fault_and_a_long_command_is);
    RUN_TEST(test_nothing_buffered_is_not_the_end);
    RUN_TEST(test_a_read_failure_is_a_fault);
    RUN_TEST(test_a_refusal_is_kept_and_stops_the_lines);
    RUN_TEST(test_a_start_forgets_the_job_before);
    RUN_TEST(test_the_position_is_the_bytes_taken);
    return UNITY_END();
}
