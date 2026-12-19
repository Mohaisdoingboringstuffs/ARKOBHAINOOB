"""Task 3 (Target Reacquisition) against the simulator: rulebook flow +
safety paths. Without a perception source / manipulator the run is a
rehearsal: same flow, timed fallbacks, nothing actually picked up."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                 # noqa: E402
from auv.control import wrap180                             # noqa: E402
from auv.sim import SimClock, SimVehicle                    # noqa: E402
from auv.task3 import Task3Mission                          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def make(cfg=None, **sim_kw):
    cfg = cfg or load(os.path.join(HERE, "..", "task3.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    clock = SimClock()
    v = SimVehicle(clock, log=lambda *_: None, **sim_kw)
    mission = Task3Mission(cfg, v, log=lambda *_: None)
    return cfg, clock, v, mission


def run_with_hook(cfg, clock, v, mission, hook=None, max_s=600):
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


class TestTask3(unittest.TestCase):
    def test_full_reacquisition_run_rehearsal(self):
        cfg, clock, v, m = make()
        self.assertTrue(m.rehearsal)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertFalse(v.state.armed)
        states = [st for t, st, *_ in trace]
        # the rulebook order happens: zone cleared -> turned -> approach -> grasp -> hold
        for st in ("LEAVE", "CLEAR", "TURN", "APPROACH", "SEARCH", "GRASP", "HOLD"):
            self.assertIn(st, states)
        idx = lambda name: states.index(name)
        self.assertLess(idx("LEAVE"), idx("CLEAR"))
        self.assertLess(idx("CLEAR"), idx("TURN"))
        self.assertLess(idx("TURN"), idx("APPROACH"))
        self.assertLess(idx("APPROACH"), idx("SEARCH"))
        self.assertLess(idx("SEARCH"), idx("GRASP"))
        self.assertLess(idx("GRASP"), idx("HOLD"))
        # default geometry: the vehicle backed out of the zone FACING it, so
        # turn_deg = 0 turns (almost) nothing and the approach drives forward
        # toward the zone it left
        turned, prev = 0.0, None
        for t, st, d, h, a in trace:
            if prev is not None and st == "TURN":
                turned += wrap180(h - prev)
            prev = h
        self.assertLess(abs(turned), 30)
        self.assertLess(abs(wrap180(v.state.heading - m.base_heading)), 10)
        # hold phase lasts its configured time and the vehicle sits still in it
        ts = [t for t, st, *_ in trace if st == "HOLD"]
        self.assertAlmostEqual(ts[-1] - ts[0], cfg.task3.hold_s, delta=0.3)
        hold_fwd = [a for t, st, d, h, a in trace if st == "HOLD"]
        # armed during HOLD (it must keep holding the ball), disarmed only at DONE
        self.assertTrue(any(a for t, st, d, h, a in trace if st == "HOLD"))

    def test_full_reacquisition_with_vision(self):
        """sim eyes + sim gripper: SEARCH steers onto the ball, creeps into
        grasp range, GRASP confirms a grip, HOLD keeps it - not a rehearsal."""
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.nav.enabled = True
        cfg.nav.max_position_sigma_m = 6.0
        from auv.perception import SimulatedPerception
        from auv.manipulator import SimManipulator
        cfg, clock, v, m = make(cfg)
        m.perception = SimulatedPerception(
            targets={"ball": (cfg.task3.leg2_s * 0.4 + 1.0, 0.3)}, max_range_m=8.0, seed=1)
        m.manipulator = SimManipulator()
        m.rehearsal = False
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertTrue(m.grasp_ok, "grip must be confirmed before HOLD")
        self.assertFalse(m.rehearsal)
        states = [st for t, st, *_ in trace]
        self.assertIn("SEARCH", states)

    def test_ccw_turn(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.turn_deg = 180.0             # an explicitly configured turn
        cfg.task3.turn_direction = "ccw"
        cfg, clock, v, m = make(cfg)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        turned, prev = 0.0, None
        for t, st, d, h, a in trace:
            if prev is not None and st == "TURN":
                turned += wrap180(h - prev)
            prev = h
        self.assertLess(turned, -150)

    def test_failed_turn_aborts_by_default(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.turn_deg = 180.0             # an actual turn must finish
        cfg.task3.turn_rate_dps = 2.0          # turn crawls: never finishes in time
        cfg.task3.turn_timeout_s = 4.0
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("turn", m.reason)

    def test_failed_turn_continues_when_policy_allows(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.turn_deg = 180.0
        cfg.task3.turn_rate_dps = 2.0
        cfg.task3.turn_timeout_s = 4.0
        cfg.task3.turn_fail_policy = "continue"
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)

    def test_kill_file_aborts_and_disarms(self):
        cfg, clock, v, m = make()
        def hook(t, st):
            if st == "APPROACH":
                open(cfg.safety.kill_file, "w").close()
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("kill file", m.reason)
        self.assertFalse(v.state.armed)

    def test_mission_timeout(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.mission_timeout_s = 40     # shorter than the full flow
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("timeout", m.reason)

    def test_never_moves_before_countdown_ends(self):
        cfg, clock, v, m = make()
        trace = run_with_hook(cfg, clock, v, m)
        self.assertTrue(all(not armed for t, st, *_x, armed in trace if st == "COUNTDOWN"))


class TestTask3Config(unittest.TestCase):
    def test_task3_toml_loads(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        self.assertEqual(cfg.task3.leave_depth_m, 1.2)
        self.assertEqual(cfg.telemetry.port, 14555)

    def test_qualification_config_still_valid(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        self.assertEqual(cfg.task3.leave_depth_m, 0.45)   # defaults stay inside the 1.0 m limit

    def test_bad_turn_direction_rejected(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.turn_direction = "left"
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_leave_depth_below_max(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.leave_depth_m = 5.0
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_timeout_shorter_than_legs_rejected(self):
        cfg = load(os.path.join(HERE, "..", "task3.toml"))
        cfg.task3.mission_timeout_s = 10.0
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_retreat_power_zero_now_valid(self):
        # regression: the old validator rejected 0 although 0 = "stop and stay"
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.task2.retreat_power = 0.0
        cfg.validate()       # must not raise

    def test_bump_order_rejected(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.task4.bump_order = "RRB"   # repeated letter
        with self.assertRaises(ValueError):
            cfg.validate()


if __name__ == "__main__":
    unittest.main()
