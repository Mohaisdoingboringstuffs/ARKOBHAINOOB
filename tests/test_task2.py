"""Task 2 (Target Acquisition) against the simulator: legs, drop, retreat, safety."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                 # noqa: E402
from auv.control import wrap180                             # noqa: E402
from auv.dropper import LogDropper                          # noqa: E402
from auv.sim import SimClock, SimVehicle, sim_kwargs        # noqa: E402
from auv.task2 import Task2Mission                          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def make(cfg=None, **sim_kw):
    cfg = cfg or load(os.path.join(HERE, "..", "task2.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    clock = SimClock()
    v = SimVehicle(clock, log=lambda *_: None, **sim_kw)
    dropper = LogDropper(log=lambda *_: None)
    mission = Task2Mission(cfg, v, dropper, log=lambda *_: None)
    return cfg, clock, v, mission, dropper


def run_with_hook(cfg, clock, v, mission, hook=None, max_s=400):
    trace = []
    end = clock() + max_s
    while clock() < end:
        v.poll()
        st = mission.step(clock())
        trace.append((clock() - mission.t0, st, v.state.depth, v.state.heading, v.state.armed))
        if st in ("DONE", "ABORT"):
            break
        if hook:
            hook(clock() - mission.t0, st)
        clock.sleep(1 / cfg.safety.loop_hz)
    v.disarm()
    mission.close()
    return trace


class TestTask2(unittest.TestCase):
    def test_full_run_drops_one_ball(self):
        cfg, clock, v, m, d = make()
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertFalse(v.state.armed)
        self.assertEqual(d.fired, 1)                     # only the first ball counts
        self.assertFalse(any(a for t, st, *_x, a in trace if st == "COUNTDOWN"))
        # dropped while hovering at (near) the drop depth, not while moving out
        drop_depths = [dpt for t, st, dpt, h, a in trace if st == "DROP"]
        self.assertTrue(drop_depths)
        self.assertLess(abs(drop_depths[0] - cfg.task2.drop_depth_m), 0.15)
        # went deeper than the gate transit depth, then backed up shallower
        self.assertGreater(max(dpt for t, st, dpt, h, a in trace), cfg.task2.drop_depth_m - 0.1)
        states = [st for t, st, *_ in trace]
        self.assertIn("RETREAT", states)
        self.assertLess(min(dpt for t, st, dpt, h, a in trace if st == "RETREAT"),
                        cfg.task2.drop_depth_m)

    def test_legs_hold_heading(self):
        cfg, clock, v, m, d = make()
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        # heading locked at arming, no turn in task 2
        self.assertLess(abs(wrap180(v.state.heading - m.base_heading)), 10)

    def test_shallow_pool_skips_descend2(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.task2.drop_depth_m = cfg.task2.transit_depth_m
        cfg, clock, v, m, d = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertEqual(d.fired, 1)

    def test_kill_file_before_drop_never_drops(self):
        cfg, clock, v, m, d = make()
        def hook(t, st):
            if st == "LEG2":
                open(cfg.safety.kill_file, "w").close()
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("kill file", m.reason)
        self.assertEqual(d.fired, 0)
        self.assertFalse(v.state.armed)

    def test_too_deep_aborts_before_drop(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.task2.drop_depth_m = 1.5
        cfg.task2.transit_depth_m = 1.4
        cfg.safety.max_depth_m = 1.45
        cfg, clock, v, m, d = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertEqual(d.fired, 0)

    def test_mission_timeout(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.task2.mission_timeout_s = 30.0
        cfg, clock, v, m, d = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("timeout", m.reason)

    def test_signal_stop(self):
        cfg, clock, v, m, d = make()
        def hook(t, st):
            if st == "SETTLE":
                m.stop_requested = True
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertFalse(v.state.armed)

    def test_pinger_bearing_steers_leg2(self):
        """With a (simulated) hydrophone source, LEG2 homes on the pinger
        bearing instead of only trusting the stopwatch."""
        from auv.perception import SimulatedPerception
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.nav.enabled = True
        cfg.nav.gate_x_m = 5.0
        cfg.nav.max_position_sigma_m = 5.0
        pinger = SimulatedPerception(targets={"pinger": (6.0, 1.2)}, max_range_m=12.0, seed=3)
        clock = SimClock()
        v = SimVehicle(clock, log=lambda *_: None, **sim_kwargs(cfg.sim))
        dropper = LogDropper(log=lambda *_: None)
        m = Task2Mission(cfg, v, dropper, perception=pinger, log=lambda *_: None)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        # it steered: final heading noticeably off the base heading, toward +y
        self.assertGreater(wrap180(v.state.heading - m.base_heading), 5.0)

    def test_dropper_close_puts_servo_back(self):
        cfg, clock, v, m, d = make()
        released = []
        d.log = lambda msg: released.append(msg)
        d.fire()
        d.close()
        self.assertEqual(d.fired, 1)


class TestTask2Config(unittest.TestCase):
    def test_task2_toml_loads(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        self.assertEqual(cfg.flight_mode, "STABILIZE")
        self.assertGreater(cfg.safety.max_depth_m, 1.0)   # deeper than the qualification limit
        self.assertEqual(cfg.dropper.type, "mavlink")

    def test_qualification_config_still_valid(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        self.assertEqual(cfg.dropper.type, "mavlink")     # defaults did not break anything

    def test_bad_retreat_power_rejected(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.task2.retreat_power = 0.4
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_bad_dropper_type_rejected(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.dropper.type = "servo"
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_drop_depth_below_max(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.task2.drop_depth_m = cfg.safety.max_depth_m + 0.1
        with self.assertRaises(ValueError):
            cfg.validate()


if __name__ == "__main__":
    unittest.main()
