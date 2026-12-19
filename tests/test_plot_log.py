"""plot_log: summary numbers from a synthetic csv; png only when matplotlib exists."""
import csv
import importlib.util
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, ROOT)

_spec = importlib.util.spec_from_file_location("plot_log", os.path.join(ROOT, "tools", "plot_log.py"))
plot_log = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(plot_log)

HEADER = ["t", "state", "depth", "depth_sp", "bar30_depth", "heading", "heading_sp",
          "fwd", "vert", "yaw", "roll", "pitch", "armed", "mode"]


def _has_matplotlib():
    try:
        import matplotlib  # noqa: F401
        return True
    except ImportError:
        return False


def write_csv(path, rows):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(HEADER)
        w.writerows(rows)


class TestPlotLog(unittest.TestCase):
    def setUp(self):
        # 2 s of "run" at 20 hz: depth ramps to 0.45 m by t = 1 s, then holds it
        # (0.0225 m per tick x 20 ticks = 0.45), heading holds 37 then turns 2 deg/s
        rows = []
        for i in range(41):
            t = i / 20.0
            depth = min(0.45, 0.0225 * i)
            heading = 37.0 + (2.0 * (t - 1.0) if t > 1.0 else 0.0)
            rows.append([f"{t:.3f}", "FORWARD1" if t >= 1.0 else "DESCEND",
                         f"{depth:.3f}", "0.450", f"{depth:.3f}",
                         f"{heading:.1f}", "37.0", "0.50", "0.100", "0.000",
                         "0.0", "0.0", "1", "STABILIZE"])
        self.path = os.path.join(tempfile.mkdtemp(), "run_test.csv")
        write_csv(self.path, rows)

    def test_summary_numbers(self):
        text = plot_log.summary(self.path)
        self.assertIn("duration: 2.0 s", text)
        self.assertIn("DESCEND", text)
        self.assertIn("FORWARD1", text)
        self.assertIn("depth tracking:", text)
        self.assertIn("heading tracking:", text)
        self.assertIn("loop rate: 20.0 hz", text)
        # ramp rows sit below the setpoint (worst -0.450 at t = 0), settled rows on it
        self.assertIn("worst +0.000", text)
        self.assertIn("-0.450", text)

    def test_heading_error_uses_wrap(self):
        # heading 359 deg vs setpoint 1 deg: real error -2 deg, not 358
        rows = [[f"{i / 20:.3f}", "FORWARD1", "0.45", "0.45", "0.45",
                 "359.0", "1.0", "0.5", "0.0", "0.0", "0.0", "0.0", "1", "STABILIZE"]
                for i in range(21)]
        path = os.path.join(tempfile.mkdtemp(), "run_wrap.csv")
        write_csv(path, rows)
        text = plot_log.summary(path)
        self.assertIn("mean |error| 2.0 deg", text)

    def test_newest_csv_picks_latest(self):
        d = tempfile.mkdtemp()
        a = os.path.join(d, "a.csv")
        b = os.path.join(d, "b.csv")
        write_csv(a, [["0"] + ["0"] * (len(HEADER) - 1)])
        write_csv(b, [["0"] + ["0"] * (len(HEADER) - 1)])
        os.utime(a, (1, 1))
        os.utime(b, (2, 2))
        self.assertEqual(os.path.basename(plot_log.newest_csv(d)), "b.csv")

    @unittest.skipUnless(_has_matplotlib(), "matplotlib not installed")
    def test_png_written(self):
        out = os.path.join(tempfile.mkdtemp(), "track.png")
        plot_log.plot(self.path, out)
        self.assertTrue(os.path.getsize(out) > 1000)


if __name__ == "__main__":
    unittest.main()
