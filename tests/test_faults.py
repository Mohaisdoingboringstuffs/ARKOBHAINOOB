"""Fault injection: the missions and safety layers under adversary conditions.

Everything here uses the sim's realism knobs ([sim] section): currents, sensor
noise/bias, thruster asymmetry, communication drop-out, a stuck dropper. The
point is to prove how the system FAILS, not that an idealised run passes.
"""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                # noqa: E402
from auv.dropper import LogDropper                          # noqa: E402
from auv.sim import SimClock, SimVehicle                    # noqa: E402
from auv.task2 import Task2Mission                          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def make(cfg=None, dropper=None, **sim_kw):
    cfg = cfg or load(os.path.join(HERE, "..", "task2.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    clock = SimClock()
    v = SimVehicle(clock, log=lambda *_: None, **sim_kw)
    dropper = dropper or LogDropper(log=lambda *_: None)
    mission = Task2Mission(cfg, v, dropper, log=lambda *_: None)
    return cfg, clock, v, mission, dropper


def run_with_hook(cfg, clock, v, mission, hook=None, max_s=1200):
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


class TestCurrents(unittest.TestCase):
    def _nav_on(self, cfg):
        cfg.nav.enabled = True
        cfg.nav.gate_x_m = 5.0           # reachable by the timed legs so the gate
        cfg.nav.max_position_sigma_m = 3.0   # wide enough that the uncertainty
        return cfg                       # guard does not end this demo early

    def test_current_walks_the_vehicle_off_the_line_invisibly(self):
        """THE blind spot, on purpose: a cross current pushes the vehicle away
        while the heading PID holds perfectly, and a thrust-proxy estimate
        does not see any of it. This is why timed movement is not navigation
        and why a speed-over-ground sensor is on the shopping list."""
        cfg = self._nav_on(load(os.path.join(HERE, "..", "task2.toml")))
        cfg, clock, v, m, _d = make(cfg, current_y_mps=0.30, seed=7)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)          # nothing caught it...
        # ...the truth drifted far off the start line
        self.assertGreater(abs(v.y), 1.5, f"truth y {v.y:.2f}: current did not move the vehicle?")
        # ...while the thrust-proxy estimate only saw the small heading wobble,
        # not the metres of position slip (0.3 m/s x ~100 s of current)
        self.assertLess(abs(m.nav.loc.y), 0.6,
                        f"estimate y {m.nav.loc.y:.2f}: intent estimate should not track "
                        "current drift (that is the point)")
        self.assertGreater(abs(v.y), 5.0 * max(abs(m.nav.loc.y), 1e-6))

    def test_speed_over_ground_source_catches_the_drift(self):
        """With a (future) speed sensor feeding the estimate, the same current
        is caught: the navigator aborts instead of finishing blind."""
        cfg = self._nav_on(load(os.path.join(HERE, "..", "task2.toml")))
        cfg, clock, v, m, _d = make(cfg, current_y_mps=0.30, seed=7)
        m.nav.loc.speed_source = lambda: v.ground_speed      # pretend a DVL exists
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertTrue(any(k in m.reason for k in ("off track", "uncertain", "geofence", "gate")),
                        m.reason)
        self.assertFalse(v.state.armed)


class TestSensorFaults(unittest.TestCase):
    def test_depth_noise_and_bias_still_converge(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg, clock, v, m, d = make(cfg, depth_noise_m=0.02, depth_bias_m=0.05, seed=3)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        # the PID holds the drop depth through noise + a 5 cm bias
        legs = [dpt for t, st, dpt, h, a in trace if st in ("LEG2", "SETTLE", "DROP")]
        self.assertTrue(legs)
        self.assertLess(max(abs(dpt - cfg.task2.drop_depth_m) for dpt in legs), 0.2)
        self.assertEqual(d.fired, 1)

    def test_heading_noise_is_absorbed(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg, clock, v, m, d = make(cfg, heading_noise_deg=2.0, seed=5)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)


class TestThrusterFaults(unittest.TestCase):
    def test_forward_thruster_asymmetry_slows_but_survives(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg, clock, v, m, d = make(cfg, thrust_fwd_scale=0.6, seed=9)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertGreater(v.path, 0.0)


class TestComms(unittest.TestCase):
    def test_total_link_drop_is_caught(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg, clock, v, m, d = make(cfg, comm_drop_prob=1.0)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertTrue("heartbeat" in m.reason or "stale" in m.reason, m.reason)
        self.assertEqual(d.fired, 0)                     # no ball dropped blind
        self.assertFalse(v.state.armed)

    def test_link_delay_looks_stale_and_aborts(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg, clock, v, m, d = make(cfg, comm_delay_s=5.0)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertTrue("heartbeat" in m.reason or "stale" in m.reason, m.reason)


class TestDropperFaults(unittest.TestCase):
    def test_stuck_servo_is_logged_not_claimed(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        stuck = LogDropper(log=lambda *_: None, ack_prob=0.0)
        cfg, clock, v, m, _d = make(cfg, dropper=stuck)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)      # run finishes...
        self.assertFalse(m.drop_status.actuator_ack)     # ...but admits the actuator never confirmed
        self.assertTrue(m.drop_status.commanded)

    def test_sim_fail_prob_feeds_through_make_dropper(self):
        cfg = load(os.path.join(HERE, "..", "task2.toml"))
        cfg.sim.dropper_fail_prob = 1.0
        from auv.dropper import make_dropper
        d = make_dropper(cfg, sim=True, log=lambda *_: None)
        st = d.fire()
        self.assertFalse(st.actuator_ack)


if __name__ == "__main__":
    unittest.main()
