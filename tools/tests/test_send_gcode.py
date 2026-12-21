import unittest

from tools.send_gcode import SendError, prepare, read_line, send, stop, summary


class FakeBoard:
    def __init__(self, replies):
        self.replies = list(replies)
        self.written = []

    def write(self, line):
        self.written.append(line)

    def read(self):
        return self.replies.pop(0)


class PrepareTest(unittest.TestCase):
    def test_comments_and_blank_lines_are_removed(self):
        self.assertEqual(prepare(["; head", "", "G28 ; home", "  G1 X1 F600  "]),
                         ["G28", "G1 X1 F600"])

    def test_a_long_exclude_object_definition_is_dropped(self):
        long_line = "EXCLUDE_OBJECT_DEFINE NAME=a POLYGON=" + "1" * 100
        self.assertEqual(prepare([long_line, "M400"]), ["M400"])

    def test_another_line_too_long_for_the_board_is_an_error(self):
        with self.assertRaises(SendError):
            prepare(["G1 X" + "1" * 100])


class SendTest(unittest.TestCase):
    def test_one_line_waits_for_its_ok(self):
        board = FakeBoard(["// ignored: M104", "ok", "status noise", "ok"])
        said = []
        send(["M104 S200", "M400"], board.write, board.read, said.append)
        self.assertEqual(board.written, ["M104 S200", "M400"])
        self.assertEqual(said, ["// ignored: M104"])

    def test_an_error_stops_the_file(self):
        board = FakeBoard(["!! travel"])
        with self.assertRaisesRegex(SendError, "line 1.*G1 X999.*!! travel"):
            send(["G1 X999", "M400"], board.write, board.read, print)
        self.assertEqual(board.written, ["G1 X999"])


class ResetTest(unittest.TestCase):
    def test_a_board_that_restarted_stops_the_file(self):
        for banner in ("vertex 1a2b3c4d bench", "init status 0"):
            board = FakeBoard([banner])
            with self.assertRaisesRegex(SendError, "restarted"):
                send(["M400"], board.write, board.read, print)


class ReadTest(unittest.TestCase):
    def test_a_line_is_gathered_across_timed_out_reads(self):
        parts = iter([b"", b"o", b"", b"k\r\n"])
        self.assertEqual(read_line(lambda: next(parts)), "ok")


class StopTest(unittest.TestCase):
    def test_ctrl_c_says_when_the_brake_was_refused(self):
        board = FakeBoard(["status noise", "!! rejected"])
        said = []
        stop(board.write, board.read, said.append)
        self.assertEqual(board.written, ["M25"])
        self.assertIn("M112", said[-1])


class SummaryTest(unittest.TestCase):
    def test_no_rate_when_no_time_was_measured(self):
        self.assertEqual(summary(1, 0.0), "1 lines in 0.0 s")

    def test_rate_of_the_lines(self):
        self.assertEqual(summary(30, 2.0), "30 lines in 2.0 s, 15 lines/s")


if __name__ == "__main__":
    unittest.main()
