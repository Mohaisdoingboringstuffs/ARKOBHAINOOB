"""The independent safety supervisor: its own checks, and the force-disarm
path when the mission loop is stuck."""
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                 # noqa: E402
from auv.sim import SimClock, SimVehicle                    # noqa: E402
from auv.supervisor import SafetySupervisor                 # noqa: E402
from auv.mission import QualificationMission                # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SILENT = lambda *_: None


def make():
    cfg = load(os.path.join(HERE, "..", "config.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    clock = SimClock()
    v = SimVehicle(clock, log=SILENT)
    v.poll()                      # prime hb_t / depth_t / att_t at the current sim time
    m = QualificationMission(cfg, v, log=SILENT)
    return cfg, clock, v, m


class TestSupervisorFaults(unittest.TestCase):
    def test_silent_before_arming(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        sup.attach(m)
        self.assertIsNone(sup.fault(clock()))     # arm_t is None: nothing to watch

    def test_heartbeat_fault(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        sup.attach(m)
        m.arm_t = clock() - 5.0
        v.state.hb_t = clock() - 10.0             # Pixhawk went quiet
        self.assertIn("heartbeat", sup.fault(clock()))

    def test_stale_sensors_fault(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        sup.attach(m)
        m.arm_t = clock() - 5.0
        v.state.depth_t = clock() - 10.0
        self.assertIn("depth", sup.fault(clock()))
        v.state.depth_t = clock()
        v.state.att_t = clock() - 10.0
        self.assertIn("attitude", sup.fault(clock()))

    def test_mode_fault(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        sup.attach(m)
        m.arm_t = clock() - 5.0
        v.state.armed = True
        m.expected_mode = cfg.flight_mode
        v.state.mode = "MANUAL"
        self.assertIn("unexpected flight mode", sup.fault(clock()))
        # mode churn inside the grace window is tolerated
        m.arm_t = clock() - 0.2
        self.assertIsNone(sup.fault(clock()))

    def test_depth_and_tilt_faults(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        sup.attach(m)
        m.arm_t = clock() - 5.0
        v.state.armed = True
        v.state.depth = 5.0
        self.assertIn("depth", sup.fault(clock()))
        v.state.depth = 0.5
        v.state.pitch = 80.0
        self.assertIn("tilt", sup.fault(clock()))

    def test_timeout_fault(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        sup.attach(m)
        m.arm_t = clock() - 500.0
        v.state.armed = True
        self.assertIn("timeout", sup.fault(clock()))


class TestSupervisorThread(unittest.TestCase):
    def test_thread_flags_and_force_disarms_stuck_loop(self):
        cfg, clock, v, m = make()
        sup = SafetySupervisor(cfg, v, log=SILENT)
        # pretend the mission armed a while ago and then froze
        m.arm_t = clock() - 50.0
        m.last_step_t = clock() - 30.0            # no step() for far too long
        v.state.hb_t = clock() - 10.0             # and the link died
        v.state.armed = True
        sup.start(m)
        try:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and m.abort_flag is None:
                time.sleep(0.05)
            self.assertIsNotNone(m.abort_flag, "supervisor never flagged the fault")
            self.assertIn("heartbeat", m.abort_flag)
            self.assertGreaterEqual(v.disarm_calls, 1, "stuck mission loop was not force-disarmed")
        finally:
            sup.stop()

    def test_abort_flag_ends_the_mission_on_next_step(self):
        cfg, clock, v, m = make()
        m.arm_t = clock()
        m.abort_flag = "supervisor: depth sensor stale"
        st = m.step(clock())
        self.assertEqual(st, "ABORT")
        self.assertIn("supervisor", m.reason)


if __name__ == "__main__":
    unittest.main()
