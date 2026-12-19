"""Task 4 (Communication & Localisation) against the simulator: the bump
sequence, with and without a perception source."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                        # noqa: E402
from auv.perception import SimulatedPerception                     # noqa: E402
from auv.sim import SimClock, SimVehicle, sim_kwargs               # noqa: E402
from auv.task4 import Task4Mission                                 # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))

FLARES = {"flare_red": (10.0, -1.5), "flare_yellow": (14.0, 1.5), "flare_blue": (18.0, -1.0)}


def make(cfg=None, perception="none", **sim_kw):
    cfg = cfg or load(os.path.join(HERE, "..", "config.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    cfg.task4.bump_order = "RYB"          # make the expected sequence explicit
    if perception != "none":
        # the estimate must be alive to pose the perception source, and loose
        # enough for a ~22 m blind path not to trip the uncertainty guard
        cfg.nav.enabled = True
        cfg.nav.max_position_sigma_m = 5.0
    clock = SimClock()
    v = SimVehicle(clock, log=lambda *_: None, **sim_kwargs(cfg.sim), **sim_kw)
    if perception == "sim":
        perception = SimulatedPerception(targets=dict(FLARES), max_range_m=8.0, seed=cfg.sim.seed)
    elif perception == "missing_one":
        targets = {k: t for k, t in FLARES.items() if k != "flare_blue"}
        perception = SimulatedPerception(targets=targets, max_range_m=8.0, seed=cfg.sim.seed)
    elif perception == "none":
        perception = None
    mission = Task4Mission(cfg, v, perception=perception, log=lambda *_: None)
    return cfg, clock, v, mission


def run_with_hook(cfg, clock, v, mission, hook=None, max_s=900):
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


class TestTask4(unittest.TestCase):
    def test_rehearsal_run_bumps_the_whole_order(self):
        cfg, clock, v, m = make()
        self.assertIsNone(m.perception)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertEqual(m.bumped, ["R", "Y", "B"])      # config order, kept
        states = [st for t, st, *_ in trace]
        # each bump holds ~bump_power_s of forward pulse, so many ticks per BUMP
        self.assertGreaterEqual(states.count("BUMP"), 3 * 20)
        self.assertIn("SCAN", states)
        self.assertFalse(v.state.armed)

    def test_sim_perception_run_finds_and_bumps_in_order(self):
        cfg, clock, v, m = make(perception="sim")
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertEqual(m.bumped, ["R", "Y", "B"])
        # it really steered toward the flares, not just drove blind
        turned = any(abs(h - m.base_heading) > 10 for t, st, d, h, a in trace)
        self.assertTrue(turned)

    def test_missing_flare_ends_the_run(self):
        cfg, clock, v, m = make(perception="missing_one")
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("flare B", m.reason)
        self.assertEqual(len(m.bumped), 2)
        self.assertFalse(v.state.armed)

    def test_never_moves_before_countdown_ends(self):
        cfg, clock, v, m = make()
        trace = run_with_hook(cfg, clock, v, m)
        self.assertTrue(all(not armed for t, st, *_x, armed in trace if st == "COUNTDOWN"))

    def test_mission_timeout(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.task4.mission_timeout_s = 25.0
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("timeout", m.reason)


if __name__ == "__main__":
    unittest.main()
