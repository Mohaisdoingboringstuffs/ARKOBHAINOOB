"""run_all.py planning + surfaced-wait logic, and the [autonomy]/[vision]
config validation behind them."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

HERE = os.path.dirname(os.path.abspath(__file__))

from auv.config import load            # noqa: E402
import run_all                         # noqa: E402


class TestPlanTasks(unittest.TestCase):
    def test_default_order(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        self.assertEqual(run_all.plan_tasks(cfg.autonomy.order),
                         ["qual", "task2", "task3", "task4"])

    def test_only_filters_within_order(self):
        got = run_all.plan_tasks(["qual", "task2", "task3", "task4"], only="task4,qual")
        self.assertEqual(got, ["qual", "task4"])

    def test_only_keeps_order_sequence(self):
        got = run_all.plan_tasks(["task2", "task4"], only="task4")
        self.assertEqual(got, ["task4"])

    def test_unknown_task_rejected(self):
        with self.assertRaises(ValueError):
            run_all.plan_tasks(["qual", "task9"])

    def test_duplicate_task_rejected(self):
        with self.assertRaises(ValueError):
            run_all.plan_tasks(["task2", "task2"])

    def test_unknown_only_rejected(self):
        with self.assertRaises(ValueError):
            run_all.plan_tasks(["qual"], only="nope")

    def test_only_task_missing_from_order_rejected(self):
        with self.assertRaises(ValueError):
            run_all.plan_tasks(["qual"], only="task2")


class _FakeVehicle:
    """Depth trajectory the surfaced-wait logic can be tested against."""

    def __init__(self, depths):
        self.depths = list(depths)
        self.state = type("S", (), {"depth": self.depths[0]})()

    def poll(self):
        if self.depths:
            self.state.depth = self.depths.pop(0)


class TestWaitSurfaced(unittest.TestCase):
    @staticmethod
    def _clock():
        """A fake clock that advances 0.1 s per call (never blocks)."""
        state = {"t": 0.0}

        def tick():
            state["t"] += 0.1
            return state["t"]

        return tick

    def test_surfaced_when_band_held(self):
        v = _FakeVehicle([1.0, 0.5, 0.2] + [0.05] * 20)     # stays in band 2 s+
        self.assertTrue(run_all.wait_surfaced(v, 0.15, 30.0, lambda *_: None,
                                             clock=self._clock(), sleep=lambda *_: None))

    def test_timeout_when_never_surfacing(self):
        v = _FakeVehicle([1.5] * 500)
        self.assertFalse(run_all.wait_surfaced(v, 0.15, 5.0, lambda *_: None,
                                              clock=self._clock(), sleep=lambda *_: None))

    def test_timeout_when_surfacing_only_briefly(self):
        v = _FakeVehicle([1.0, 0.1, 0.8, 0.8] + [0.8] * 400)   # dips in, pops out
        self.assertFalse(run_all.wait_surfaced(v, 0.15, 5.0, lambda *_: None,
                                              clock=self._clock(), sleep=lambda *_: None))


class TestAutonomyVisionConfig(unittest.TestCase):
    def test_task2_toml_inherits_vision_from_base(self):
        # task2.toml has no [vision]: loading it with base=config.toml must
        # still hand the task the vision settings tuned once in config.toml
        cfg = load(os.path.join(HERE, "..", "task2.toml"),
                   base=os.path.join(HERE, "..", "config.toml"))
        self.assertFalse(cfg.vision.enabled)
        cfg.vision.enabled = True
        cfg.vision.fov_h_deg = 70.0
        cfg.validate()                     # must not raise

    def test_task_file_overrides_base_keys(self):
        # task2.toml's deeper max_depth_m must win over config.toml's 1.0
        cfg = load(os.path.join(HERE, "..", "task2.toml"),
                   base=os.path.join(HERE, "..", "config.toml"))
        self.assertEqual(cfg.safety.max_depth_m, 1.9)
        self.assertEqual(cfg.task2.transit_depth_m, 1.2)

    def test_bad_autonomy_order_rejected(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.autonomy.order = ["qual", "banana"]
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_duplicate_autonomy_order_rejected(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.autonomy.order = ["task2", "task2"]
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_bad_vision_values_rejected(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.vision.fov_h_deg = 500.0
        with self.assertRaises(ValueError):
            cfg.validate()
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.vision.hsv_color_map = "nope"
        with self.assertRaises(ValueError):
            cfg.validate()
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.vision.model = "models/weights.onnx"
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_task3_turn_deg_zero_valid(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        self.assertEqual(cfg.task3.turn_deg, 0.0)   # the corrected default
        cfg.validate()

    def test_task3_turn_deg_360_valid_negative_rejected(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.turn_deg = 360.0
        cfg.validate()
        cfg.task3.turn_deg = -10.0
        with self.assertRaises(ValueError):
            cfg.validate()


if __name__ == "__main__":
    unittest.main()
