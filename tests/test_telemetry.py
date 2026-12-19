"""Live telemetry: broadcaster, rate limiting, payload, run_loop integration."""
import json
import os
import socket
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import load                                # noqa: E402
from auv.mission import QualificationMission, run_loop     # noqa: E402
from auv.sim import SimClock, SimVehicle                   # noqa: E402
from auv.telemetry import TelemetryBroadcaster, make_telemetry  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


class FakeMission:
    """Just enough mission for the payload builder."""
    def __init__(self):
        from auv.control import DepthController, HeadingController
        from auv.config import DepthCfg, HeadingCfg
        self.state, self.reason, self.t0 = "FORWARD1", "", 100.0
        self.depth = DepthController(DepthCfg())
        self.depth.setpoint = 0.45
        self.heading = HeadingController(HeadingCfg())
        self.heading.setpoint = 37.0
        self.fwd, self.vert, self.yaw = 0.5, 0.02, 0.0


class FakeVehicle:
    def __init__(self):
        from auv.vehicle import VehicleState
        self.state = VehicleState(depth=0.45, heading=37.0)
        self.state.armed = True
        self.state.mode = "STABILIZE"


class TestBroadcaster(unittest.TestCase):
    def setUp(self):
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(2.0)
        self.port = self.rx.getsockname()[1]

    def tearDown(self):
        self.rx.close()

    def recv(self):
        data, _ = self.rx.recvfrom(4096)
        return json.loads(data.decode())

    def test_payload_fields(self):
        tel = TelemetryBroadcaster("127.0.0.1", self.port, hz=100, log=lambda *_: None)
        tel.tick(FakeMission(), FakeVehicle(), now=12.304)
        p = self.recv()
        self.assertEqual(p["state"], "FORWARD1")
        self.assertAlmostEqual(p["t"], 12.304 - 100.0, delta=1e-6)  # t = now - t0, mission t0=100
        self.assertEqual(p["depth_sp"], 0.45)
        self.assertEqual(p["heading_sp"], 37.0)
        self.assertEqual(p["fwd"], 0.5)
        self.assertTrue(p["armed"])
        self.assertEqual(p["mode"], "STABILIZE")
        self.assertEqual(p["dropped"], 0)
        self.assertEqual(tel.sent, 1)
        tel.close()

    def test_rate_limited(self):
        tel = TelemetryBroadcaster("127.0.0.1", self.port, hz=10, log=lambda *_: None)
        tel.tick(FakeMission(), FakeVehicle(), now=1.0)
        tel.tick(FakeMission(), FakeVehicle(), now=1.05)    # 50 ms later, 100 ms period: dropped
        tel.tick(FakeMission(), FakeVehicle(), now=1.101)   # past the period: sent
        self.assertEqual(tel.sent, 2)
        self.recv()
        self.recv()
        tel.close()

    def test_force_bypasses_rate_limit(self):
        tel = TelemetryBroadcaster("127.0.0.1", self.port, hz=10, log=lambda *_: None)
        tel.tick(FakeMission(), FakeVehicle(), now=1.0)
        tel.tick(FakeMission(), FakeVehicle(), now=1.0, force=True)   # final state must go out
        self.assertEqual(tel.sent, 2)
        tel.close()

    def test_send_errors_do_not_raise(self):
        # nothing is bound on this port... udp to 127.0.0.1 unbound port does not
        # error on send, so force it with a closed socket family error instead
        tel = TelemetryBroadcaster("127.0.0.1", self.port, hz=100, log=lambda *_: None)
        tel._sock.close()                    # sending on a closed socket raises OSError
        tel.tick(FakeMission(), FakeVehicle(), now=1.0)
        self.assertEqual(tel.errors, 1)
        self.assertEqual(tel.sent, 0)
        tel.close()

    def test_nan_becomes_null(self):
        tel = TelemetryBroadcaster("127.0.0.1", self.port, hz=100, log=lambda *_: None)
        v = FakeVehicle()
        v.state.depth = float("nan")
        tel.tick(FakeMission(), v, now=1.0)
        p = self.recv()
        self.assertIsNone(p["depth"])
        tel.close()


class TestRunLoopIntegration(unittest.TestCase):
    def setUp(self):
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(2.0)
        self.port = self.rx.getsockname()[1]

    def tearDown(self):
        self.rx.close()

    def test_run_loop_streams_packets(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
        # a short run so all packets fit in the receive buffer
        cfg.mission.start_delay_s = 0.5
        cfg.mission.forward1_s = cfg.mission.forward2_s = 1.0
        cfg.mission.stop_s = cfg.mission.final_stop_s = 0.3
        cfg.mission.turn_rate_dps = 60.0
        cfg.mission.turn_settle_s = 0.3
        cfg.mission.mission_timeout_s = 30.0
        cfg.telemetry.enabled = True
        cfg.telemetry.hz = 20.0
        tel = TelemetryBroadcaster("127.0.0.1", self.port, hz=cfg.telemetry.hz,
                                   log=lambda *_: None)
        clock = SimClock()
        v = SimVehicle(clock, log=lambda *_: None)
        mission = QualificationMission(cfg, v, log=lambda *_: None)
        final = run_loop(mission, v, cfg.safety.loop_hz, clock=clock, sleep=clock.sleep,
                         telemetry=tel)
        self.assertEqual(final, "DONE", mission.reason)
        tel.close()
        # drain what was buffered while the sim ran
        self.rx.settimeout(0.5)
        packets = []
        try:
            while True:
                packets.append(json.loads(self.rx.recvfrom(4096)[0].decode()))
        except (socket.timeout, OSError):
            pass
        self.assertGreater(len(packets), 10)
        states = [p["state"] for p in packets]
        self.assertIn("COUNTDOWN", states)
        self.assertIn("FORWARD1", states)
        self.assertEqual(states[-1], "DONE")

    def test_make_telemetry_disabled(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.telemetry.enabled = False
        self.assertIsNone(make_telemetry(cfg, log=lambda *_: None))
        cfg.telemetry.enabled = True
        cfg.telemetry.host = "255.255.255.255"
        tel = make_telemetry(cfg, log=lambda *_: None)
        self.assertIsNotNone(tel)     # may fail to send later, but building works
        tel.close()


if __name__ == "__main__":
    unittest.main()
