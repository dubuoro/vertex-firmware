"""Host test of the marker classification in analyze_exp6.py (#62). Run: python -m unittest
discover -s spikes/step-generation/tools -p "test_*.py" (no numpy needed for this part)."""
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import analyze_exp6  # noqa: E402

US = 12.0  # samples per microsecond at 12 MHz


def pulse(width_us, start=0):
    return (start, start + round(width_us * US))


class SplitMarkerTest(unittest.TestCase):
    def test_burst_pulse_is_not_an_operation(self):
        bursts, ops = analyze_exp6.splitMarker([pulse(20)], US)
        self.assertEqual((len(bursts), len(ops)), (1, 0))

    def test_short_flash_operations_are_operations(self):
        # 5 us and 40 us are below and above the burst band: a plain "< 60 us" rule counted
        # the 40 us one into the next burst.
        for width in (5, 40, 59, 250, 1500):
            bursts, ops = analyze_exp6.splitMarker([pulse(width)], US)
            self.assertEqual((len(bursts), len(ops)), (0, 1), f"{width} us")

    def test_mixed_marker_trace(self):
        pulses = [pulse(20, 0), pulse(20, 1000), pulse(40, 50000), pulse(430, 90000)]
        bursts, ops = analyze_exp6.splitMarker(pulses, US)
        self.assertEqual((len(bursts), len(ops)), (2, 2))


if __name__ == "__main__":
    unittest.main()
