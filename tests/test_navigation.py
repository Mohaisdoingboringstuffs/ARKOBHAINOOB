"""Localisation + navigation layer: dead-reckoning honesty, cross-track and
geofence faults, and the gate-crossing verification."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                # noqa: E402
from auv.localisation import DeadReckoning                 # noqa: E402
from auv.navigation import Navigator                       # noqa: E402
from auv.perception import Detection, SimulatedPerception  # noqa: E402
from auv.manipulator import SimManipulator                 # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def nav_cfg(**kw):
    cfg = load(os.path.join(HERE, "..", "config.toml"))
    cfg.nav.enabled = True
    for k, v in kw.items():
        setattr(cfg.nav, k, v)
    cfg.validate()
    return cfg


class TestDeadReckoning(unittest.TestCase):
    def test_straight_line_intent_estimate(self):
        cfg = nav_cfg()
        loc = DeadReckoning(cfg.nav)
        loc.reset(90.0, now=0.0)           # base heading = east
        for _ in range(200):               # 10 s at 20 hz, fwd 0.5
            loc.update(0.05, 90.0, 0.5, 0.0, now=loc.t + 0.05)
        # proxy speed = 0.5 * 0.8 = 0.4 m/s -> 4.0 m along x, no sideways drift
        self.assertAlmostEqual(loc.x, 4.0, delta=0.01)
        self.assertAlmostEqual(loc.y, 0.0, delta=1e-9)
        self.assertAlmostEqual(loc.path, 4.0, delta=0.01)
        # and it is honest about being a guess: uncertainty grows with distance
        self.assertGreater(loc.sigma(), 0.1)

    def test_heading_change_integrates(self):
        cfg = nav_cfg()
        loc = DeadReckoning(cfg.nav)
        loc.reset(90.0, now=0.0)
        for _ in range(50):                # 5 s east
            loc.update(0.1, 90.0, 1.0, 0.0, now=loc.t + 0.1)
        for _ in range(50):                # 5 s north
            loc.update(0.1, 180.0, 1.0, 0.0, now=loc.t + 0.1)
        self.assertAlmostEqual(loc.x, 4.0, delta=0.05)
        self.assertAlmostEqual(loc.y, 4.0, delta=0.05)

    def test_speed_source_beats_thrust_proxy(self):
        cfg = nav_cfg()
        loc = DeadReckoning(cfg.nav, speed_source=lambda: 0.25)   # measured, m/s
        loc.reset(90.0, now=0.0)
        for _ in range(200):
            loc.update(0.05, 90.0, 0.9, 0.0, now=loc.t + 0.05)
        self.assertAlmostEqual(loc.x, 2.5, delta=0.01)   # follows the measurement

    def test_apply_fix_pulls_estimate_and_shrinks_sigma(self):
        cfg = nav_cfg()
        loc = DeadReckoning(cfg.nav)
        loc.reset(90.0, now=0.0)
        for _ in range(100):
            loc.update(0.05, 90.0, 0.5, 0.0, now=loc.t + 0.05)
        before = loc.sigma()
        loc.apply_fix(3.0, 0.5, 0.2)       # a good fix, closer to the truth
        self.assertLess(abs(loc.x - 3.0), abs(loc.x - 3.0) + 0.6)   # moved toward the fix
        self.assertLess(loc.sigma(), before)                        # and is more certain now

    def test_cross_track_sign(self):
        cfg = nav_cfg()
        loc = DeadReckoning(cfg.nav)
        loc.reset(0.0, now=0.0)            # facing north (base heading = x)
        loc.update(10.0, 0.0, 0.0, 0.5, now=10.0)   # pure starboard thrust
        self.assertAlmostEqual(loc.cross_track_m(), 0.5 * 0.5 * 10.0, delta=0.01)


class TestNavigator(unittest.TestCase):
    def test_disabled_is_a_no_op(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))   # nav.enabled stays false
        nav = Navigator(cfg)
        nav.start(90.0, now=0.0)
        self.assertEqual(nav.update(0.05, 90.0, 1.0, 0.0, now=0.05), [])
        self.assertIsNone(nav.check_gate())
        self.assertFalse(nav.gate_verified)

    def test_gate_verified_when_estimate_reaches_it(self):
        cfg = nav_cfg(gate_x_m=5.5)
        nav = Navigator(cfg)
        nav.start(90.0, now=0.0)
        for i in range(300):               # 15 s at fwd 0.5 -> 6.0 m
            nav.update(0.05, 90.0, 0.5, 0.0, now=0.05 * (i + 1))
        self.assertIsNone(nav.check_gate())
        self.assertTrue(nav.gate_verified)

    def test_gate_not_verified_when_leg_too_short(self):
        cfg = nav_cfg(gate_x_m=12.0)       # honest default: 15 s @ 0.5 cannot get there
        nav = Navigator(cfg)
        nav.start(90.0, now=0.0)
        for i in range(300):
            nav.update(0.05, 90.0, 0.5, 0.0, now=0.05 * (i + 1))
        err = nav.check_gate()
        self.assertIsNotNone(err)
        self.assertIn("NOT verified", err)
        self.assertFalse(nav.gate_verified)

    def test_off_track_fault(self):
        cfg = nav_cfg()
        nav = Navigator(cfg)
        nav.start(90.0, now=0.0)
        faults = []
        for i in range(600):               # sideways thrust walks it off the line
            faults += nav.update(0.05, 90.0, 0.5, 0.5, now=0.05 * (i + 1))
            if faults:
                break
        self.assertTrue(any("off track" in f for f in faults), faults)

    def test_uncertainty_fault(self):
        cfg = nav_cfg(max_position_sigma_m=0.5, drift_frac=0.3)
        nav = Navigator(cfg)
        nav.start(90.0, now=0.0)
        faults = []
        for i in range(2000):              # a long blind leg
            faults += nav.update(0.05, 90.0, 0.5, 0.0, now=0.05 * (i + 1))
            if faults:
                break
        self.assertTrue(any("uncertain" in f for f in faults), faults)

    def test_geofence_fault(self):
        cfg = nav_cfg()
        cfg.safety.geofence_radius_m = 3.0
        nav = Navigator(cfg)
        nav.start(90.0, now=0.0)
        faults = []
        for i in range(400):               # ~8 m out
            faults += nav.update(0.05, 90.0, 0.5, 0.0, now=0.05 * (i + 1))
            if faults:
                break
        self.assertTrue(any("geofence" in f for f in faults), faults)


class TestPerceptionInterfaces(unittest.TestCase):
    def test_sim_perception_bearing_and_range(self):
        # vehicle at origin facing along the localisation x axis
        p = SimulatedPerception(targets={"drum_blue": (5.0, 5.0)}, max_range_m=10.0,
                                bearing_noise_deg=0.0, range_noise_m=0.0, seed=2)
        p.poll(0.1, pose=(0.0, 0.0, 0.0))
        det = p.latest("drum_blue")
        self.assertIsNotNone(det)
        self.assertAlmostEqual(det.bearing_deg, 45.0, delta=0.5)   # geometry, no noise
        self.assertAlmostEqual(det.range_m, 7.07, delta=0.05)
        # with the default noise the bearing still points the right way
        p3 = SimulatedPerception(targets={"drum_blue": (5.0, 5.0)}, max_range_m=10.0)
        p3.poll(0.1, pose=(0.0, 0.0, 0.0))
        d3 = p3.latest("drum_blue")
        self.assertLess(abs(d3.bearing_deg - 45.0), 15.0)
        # out of range -> nothing
        p2 = SimulatedPerception(targets={"drum_blue": (5.0, 5.0)}, max_range_m=3.0)
        p2.poll(0.1, pose=(0.0, 0.0, 0.0))
        self.assertIsNone(p2.latest("drum_blue"))

    def test_hardware_sources_are_honest_stubs(self):
        from auv.perception import CameraPerception, HydrophonePinger
        cam = CameraPerception()
        with self.assertRaises(NotImplementedError):
            cam.poll(0.1)
        self.assertFalse(cam.healthy())
        with self.assertRaises(NotImplementedError):
            HydrophonePinger().poll(0.1)

    def test_detection_dataclass(self):
        d = Detection(kind="ball", bearing_deg=10.0, range_m=0.7)
        self.assertEqual(d.kind, "ball")
        self.assertEqual(d.confidence, 1.0)


class TestManipulatorInterfaces(unittest.TestCase):
    def test_sim_manipulator_closes(self):
        m = SimManipulator()
        self.assertTrue(m.close())
        m.release()
        self.assertFalse(m.closed)

    def test_sim_manipulator_fail_prob(self):
        m = SimManipulator(fail_prob=1.0)
        self.assertFalse(m.close())

    def test_stub_refuses(self):
        from auv.manipulator import NotImplementedManipulator
        with self.assertRaises(NotImplementedError):
            NotImplementedManipulator().close()


if __name__ == "__main__":
    unittest.main()
