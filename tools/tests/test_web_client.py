import unittest

from web_client import decode_frame, encode_text


class Frames(unittest.TestCase):
    def test_a_frame_round_trips_in_each_length_form(self):
        for size in (1, 200, 70_000):
            payload = "a" * size
            frame = encode_text(payload, b"\x01\x02\x03\x04")
            self.assertEqual(decode_frame(frame + b"next"), (1, payload.encode(), len(frame)))

    def test_the_text_of_a_frame_of_the_client_is_masked(self):
        self.assertNotIn(b"M112", encode_text("M112", b"\x01\x02\x03\x04"))

    def test_a_truncated_frame_is_not_decoded(self):
        frame = encode_text("a" * 200, b"\0\0\0\0")
        for length in (0, 1, 3, len(frame) - 1):
            self.assertIsNone(decode_frame(frame[:length]))


if __name__ == "__main__":
    unittest.main()
