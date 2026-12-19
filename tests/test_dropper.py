"""Dropper: the gpio pulse timer honours [dropper] pulse_s (0 = legacy behaviour)."""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import Config                              # noqa: E402
from auv.dropper import BaseDropper, GpioDropper, LogDropper, make_dropper  # noqa: E402


class StubGpio(GpioDropper):
    """GpioDropper with the hardware layer stubbed out; records pin writes.
    Same constructor signature as the real thing."""

    def __init__(self, pin, pulse_s=0.0, feedback_pin=0, log=print):
        BaseDropper.__init__(self, log=lambda *_: None)
        self.pin = int(pin)
        self.pulse_s = max(0.0, float(pulse_s))
        self.feedback_pin = int(feedback_pin)
        self._timer = None
        self._dev = None
        self._value_path = None
        self.last_status = None
        self.writes = []

    def _setup_io(self) -> None:
        pass

    def _write(self, value: str) -> None:
        self.writes.append((time.monotonic(), value))


class TestGpioPulse(unittest.TestCase):
    def test_pulse_auto_off(self):
        d = StubGpio(17, pulse_s=0.05)
        d.fire()
        self.assertEqual(d.fired, 1)
        self.assertEqual(d.writes[-1][1], "1")
        time.sleep(0.25)
        self.assertEqual(d.writes[-1][1], "0")       # the timer turned it off
        self.assertEqual(len(d.writes), 2)

    def test_pulse_zero_stays_on_until_hold(self):
        d = StubGpio(17, pulse_s=0.0)
        d.fire()
        time.sleep(0.15)
        self.assertEqual([v for _, v in d.writes], ["1"])   # no auto off
        d.hold()
        self.assertEqual([v for _, v in d.writes], ["1", "0"])

    def test_hold_cancels_the_pulse_timer(self):
        d = StubGpio(17, pulse_s=0.05)
        d.fire()
        d.hold()                                     # cancels the pending auto-off
        n = len(d.writes)
        time.sleep(0.2)
        self.assertEqual(len(d.writes), n)           # nothing fired after hold
        self.assertEqual(d.writes[-1][1], "0")

    def test_close_disarms_a_pending_pulse(self):
        d = StubGpio(17, pulse_s=0.1)
        d.fire()
        d.close()
        self.assertIsNone(d._timer)
        self.assertEqual(d.writes[-1][1], "0")


class TestMakeDropper(unittest.TestCase):
    def test_none_and_sim_give_dry_run(self):
        cfg = Config()
        self.assertIsInstance(make_dropper(cfg, sim=True, log=lambda *_: None), LogDropper)
        cfg.dropper.type = "none"
        self.assertIsInstance(make_dropper(cfg, log=lambda *_: None), LogDropper)

    def test_gpio_type_gets_pulse_from_config(self):
        from unittest.mock import patch
        cfg = Config()
        cfg.dropper.type = "gpio"
        cfg.dropper.pulse_s = 0.42
        with patch("auv.dropper.GpioDropper", StubGpio):
            d = make_dropper(cfg, log=lambda *_: None)
        self.assertIsInstance(d, StubGpio)
        self.assertEqual(d.pulse_s, 0.42)
        d.close()


class TestConfirmationChain(unittest.TestCase):
    """fire() must report command / actuator / physical as separate facts."""

    def test_dry_run_confirmed(self):
        d = LogDropper(log=lambda *_: None)
        st = d.fire()
        self.assertTrue(st.commanded)
        self.assertTrue(st.actuator_ack)
        self.assertIsNone(st.physical)          # never claim a physical release
        self.assertIn("actuator confirmed", st.describe())

    def test_dry_run_rehearsed_fault(self):
        d = LogDropper(log=lambda *_: None, ack_prob=0.0)
        st = d.fire()
        self.assertTrue(st.commanded)           # the command was still sent
        self.assertFalse(st.actuator_ack)
        self.assertIsNone(st.physical)
        self.assertIn("NOT confirmed", st.describe())

    @staticmethod
    def _pop_msg(msgs, mtype):
        for i, m in enumerate(msgs):
            if m.get_type() == mtype:
                return msgs.pop(i)
        return None

    def _fake_vehicle(self, msgs):
        from types import SimpleNamespace
        from pymavlink import mavutil
        conn = SimpleNamespace()          # stands in for the mavlink connection (v.m)
        conn.recv_match = lambda type=None, blocking=False, timeout=None, \
                _pop=self._pop_msg, _m=msgs: _pop(_m, type)
        conn.target_system, conn.target_component = 1, 1
        conn.mav = SimpleNamespace(command_long_send=lambda *a, **k: None)
        v = SimpleNamespace()             # stands in for MavVehicle
        v.m = conn
        v.mavutil = SimpleNamespace(mavlink=mavutil.mavlink)
        v.poll = lambda: None
        return v

    @staticmethod
    def _msg(mtype, **kw):
        """Minimal MAVLink message stand-in (constructor names differ across
        pymavlink versions; only get_type + fields are consumed)."""
        class StubMsg:
            def __init__(self):
                self.__dict__.update(kw)
            def get_type(self):
                return mtype
        return StubMsg()

    def test_mavlink_dropper_full_confirmation(self):
        from pymavlink import mavutil
        from auv.dropper import MavlinkDropper
        mu = mavutil.mavlink
        msgs = [self._msg("COMMAND_ACK", command=mu.MAV_CMD_DO_SET_SERVO, result=0),
                self._msg("SERVO_OUTPUT_RAW", servo1_raw=1500, servo5_raw=1890)]
        d = MavlinkDropper(self._fake_vehicle(msgs), output=5, pwm_hold=1500,
                           pwm_release=1900, log=lambda *_: None)
        st = d.fire()
        self.assertTrue(st.commanded)
        self.assertTrue(st.actuator_ack)        # ack + servo within 80 us of target
        self.assertIsNone(st.physical)

    def test_mavlink_dropper_command_rejected(self):
        from pymavlink import mavutil
        from auv.dropper import MavlinkDropper
        mu = mavutil.mavlink
        msgs = [self._msg("COMMAND_ACK", command=mu.MAV_CMD_DO_SET_SERVO, result=1)]
        d = MavlinkDropper(self._fake_vehicle(msgs), output=5, pwm_hold=1500,
                           pwm_release=1900, log=lambda *_: None)
        st = d.fire()
        self.assertTrue(st.commanded)
        self.assertFalse(st.actuator_ack)
        self.assertIn("COMMAND_ACK", st.detail)

    def test_mavlink_dropper_servo_never_moved(self):
        from pymavlink import mavutil
        from auv.dropper import MavlinkDropper
        mu = mavutil.mavlink
        msgs = [self._msg("COMMAND_ACK", command=mu.MAV_CMD_DO_SET_SERVO, result=0),
                self._msg("SERVO_OUTPUT_RAW", servo1_raw=1500, servo5_raw=1500)]
        d = MavlinkDropper(self._fake_vehicle(msgs), output=5, pwm_hold=1500,
                           pwm_release=1900, log=lambda *_: None)
        st = d.fire()
        self.assertFalse(st.actuator_ack)
        self.assertIn("servo not at release pwm", st.detail)

    def test_mavlink_dropper_no_servo_telemetry_still_honest(self):
        # no SERVO_OUTPUT_RAW in this dialect: ack only, not claimed as confirmed
        from pymavlink import mavutil
        from auv.dropper import MavlinkDropper
        mu = mavutil.mavlink
        msgs = [self._msg("COMMAND_ACK", command=mu.MAV_CMD_DO_SET_SERVO, result=0)]
        d = MavlinkDropper(self._fake_vehicle(msgs), output=5, pwm_hold=1500,
                           pwm_release=1900, log=lambda *_: None)
        st = d.fire()
        self.assertTrue(st.actuator_ack)        # ack is real confirmation of acceptance
        self.assertIn("command sent", st.describe())


if __name__ == "__main__":
    unittest.main()
