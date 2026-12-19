"""Ball dropper actuator for Task 2 (Target Acquisition), with a confirmation
chain instead of a blind counter.

"dropper.fired" only ever meant "the software sent a command" - the audit is
right that this proves nothing about the ball. fire() now returns a
DropStatus that separates the three stages:

* commanded     the release command was sent
* actuator_ack  the ACTUATOR layer responded: autopilot accepted the command
                (COMMAND_ACK) and, where the feedback exists, the servo is
                actually at the release PWM (SERVO_OUTPUT_RAW) / the gpio
                read-back is on / the limit switch fired
* physical      the ball actually left - only confirmable with a physical
                sensor (limit switch on the release mechanism); None means
                "not observable on this vehicle", never "yes"

Task 2 logs the chain honestly and warns when actuator_ack is False, but a
missing confirmation does NOT abort the run: with the sensor hardware not
built yet, an abort would just mean no ball at all. It is logged for the
debrief and shown in the telemetry.

Three types, chosen in config.toml -> [dropper] type:

* "mavlink"  a hobby servo on a spare Pixhawk aux output. SERVOn_FUNCTION must
  be 0 (disabled) or ArduSub will fight the command. fire() sends the release
  pwm, hold() moves it back (if return_servo).
* "gpio"     a solenoid / mosfet on a Pi BCM pin. fire() pulls the pin on for
  pulse_s seconds (config [dropper] pulse_s; 0 = stay on until hold()), a
  background timer turns it off again, so a solenoid is not held energised.
  gpiozero if it is installed, plain sysfs otherwise.
* "none"     dry run, only logs. used by --sim and to rehearse the run.
"""
from __future__ import annotations

import os
import random
import threading
import time
from dataclasses import dataclass


@dataclass
class DropStatus:
    commanded: bool
    actuator_ack: bool | None = None    # None = this vehicle cannot observe it
    physical: bool | None = None        # None = no release sensor on board
    detail: str = ""

    def describe(self) -> str:
        bits = ["command sent"]
        bits.append("actuator confirmed" if self.actuator_ack
                    else "actuator NOT confirmed" if self.actuator_ack is False
                    else "actuator ack not observable")
        bits.append("release physically confirmed" if self.physical
                    else "release not physically observable")
        return ", ".join(bits) + (f" ({self.detail})" if self.detail else "")


class BaseDropper:
    def __init__(self, log=print):
        self.log = log
        self.fired = 0

    def fire(self) -> DropStatus:
        raise NotImplementedError

    def hold(self) -> None:
        raise NotImplementedError

    def close(self) -> None:
        pass


class LogDropper(BaseDropper):
    """Dry run: log instead of actuating. ack_prob lets the sim rehearse a
    stuck servo (sim.dropper_fail_prob)."""

    def __init__(self, log=print, ack_prob: float = 1.0, seed: int = 1):
        super().__init__(log)
        self.ack_prob = max(0.0, min(1.0, float(ack_prob)))
        self.rng = random.Random(seed)
        self.last_status: DropStatus | None = None

    def fire(self) -> DropStatus:
        self.fired += 1
        ack = self.rng.random() < self.ack_prob
        self.last_status = DropStatus(commanded=True, actuator_ack=ack, physical=None,
                                      detail="dry run")
        self.log("DROPPER: would release the ball now (dry run)")
        if not ack:
            self.log("DROPPER: WARNING actuator did not confirm (rehearsed fault)")
        return self.last_status

    def hold(self) -> None:
        self.log("DROPPER: would return to hold (dry run)")


class MavlinkDropper(BaseDropper):
    """Servo on a spare Pixhawk output, driven with MAV_CMD_DO_SET_SERVO."""

    ACK_TIMEOUT = 0.8        # s to wait for COMMAND_ACK
    PWM_TOL = 80.0           # us: SERVO_OUTPUT_RAW within this of target = confirmed
    FEEDBACK_WINDOW = 0.5    # s to wait for SERVO_OUTPUT_RAW

    def __init__(self, vehicle, output: int, pwm_hold: float, pwm_release: float,
                 return_servo: bool = True, log=print):
        super().__init__(log)
        self.v = vehicle
        self.output, self.pwm_hold, self.pwm_release = int(output), float(pwm_hold), float(pwm_release)
        self.return_servo = return_servo
        self.last_status: DropStatus | None = None

    def _send(self, pwm: float) -> None:
        mu = self.v.mavutil.mavlink
        self.v.m.mav.command_long_send(self.v.m.target_system, self.v.m.target_component,
                                       mu.MAV_CMD_DO_SET_SERVO, 0, self.output, pwm, 0, 0, 0, 0, 0)

    def _wait_ack(self, timeout: float) -> bool | None:
        """True = autopilot accepted the DO_SET_SERVO command."""
        mu = self.v.mavutil.mavlink
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            msg = self.v.m.recv_match(type="COMMAND_ACK", blocking=False)
            if msg is not None:
                if msg.command == mu.MAV_CMD_DO_SET_SERVO:
                    return msg.result == 0    # MAV_RESULT_ACCEPTED
                continue
            try:
                self.v.poll()
            except Exception:
                pass
            time.sleep(0.02)
        return False

    def _servo_at_pwm(self, pwm: float, timeout: float) -> bool | None:
        """True when SERVO_OUTPUT_RAW shows this output at the target pwm."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            msg = self.v.m.recv_match(type="SERVO_OUTPUT_RAW", blocking=False)
            if msg is not None:
                got = getattr(msg, f"servo{self.output}_raw", None)
                if got is not None:
                    return abs(got - pwm) < self.PWM_TOL
            try:
                self.v.poll()
            except Exception:
                pass
            time.sleep(0.02)
        return None

    def fire(self) -> DropStatus:
        self.fired += 1
        self.log(f"DROPPER: servo output {self.output} -> {self.pwm_release:.0f} us (release)")
        ack: bool | None = None
        servo_ok: bool | None = None
        for _ in range(2):            # sent twice so a lost packet does not leave the servo mid move
            self._send(self.pwm_release)
            ack = self._wait_ack(self.ACK_TIMEOUT)
            if ack:
                break
            time.sleep(0.05)
        if ack:
            servo_ok = self._servo_at_pwm(self.pwm_release, self.FEEDBACK_WINDOW)
        self.last_status = DropStatus(commanded=True, actuator_ack=bool(ack) and servo_ok is not False,
                                      physical=None,
                                      detail="no COMMAND_ACK from the autopilot" if not ack
                                      else "servo not at release pwm" if servo_ok is False
                                      else "")
        if not self.last_status.actuator_ack:
            self.log("DROPPER: WARNING " + self.last_status.detail)
        return self.last_status

    def hold(self) -> None:
        if self.return_servo:
            self.log(f"DROPPER: servo output {self.output} -> {self.pwm_hold:.0f} us (hold)")
            for _ in range(2):
                self._send(self.pwm_hold)
                self.v.poll()
                time.sleep(0.05)

    def close(self) -> None:
        # safety net: if the run aborted between fire() and hold(), put the servo back
        try:
            self.hold()
        except Exception:
            pass


class GpioDropper(BaseDropper):
    """Solenoid / mosfet dropper on a Pi BCM pin. On = release.

    pulse_s > 0: fire() auto-turns the pin off again after pulse_s seconds
    (background timer), so a solenoid is never held energised by mistake.
    pulse_s = 0: the pin stays on until hold() / close() (the old behaviour).
    """

    def __init__(self, pin: int, pulse_s: float = 0.0, feedback_pin: int = 0, log=print):
        super().__init__(log)
        self.pin = int(pin)
        self.pulse_s = max(0.0, float(pulse_s))
        self.feedback_pin = int(feedback_pin)     # limit switch input, 0 = none
        self._timer: threading.Timer | None = None
        self._dev = None
        self._value_path: str | None = None
        self.last_status: DropStatus | None = None
        self._setup_io()

    def _setup_io(self) -> None:
        try:
            from gpiozero import DigitalOutputDevice
            self._dev = DigitalOutputDevice(self.pin, initial_value=False)
            self.log(f"DROPPER: gpio {self.pin} via gpiozero (off = hold)")
        except Exception:
            self._sysfs_start()
            self.log(f"DROPPER: gpio {self.pin} via sysfs (off = hold)")

    def _sysfs_start(self) -> None:
        base = f"/sys/class/gpio/gpio{self.pin}"
        try:
            with open("/sys/class/gpio/export", "w") as fh:
                fh.write(str(self.pin))
        except OSError:
            pass    # already exported
        if not os.path.isdir(base):
            raise RuntimeError(f"gpio {self.pin}: sysfs export failed; install gpiozero or use the mavlink dropper")
        with open(f"{base}/direction", "w") as fh:
            fh.write("out")
        with open(f"{base}/value", "w") as fh:
            fh.write("0")
        self._value_path = f"{base}/value"

    def _write(self, value: str) -> None:
        if self._dev is not None:
            (self._dev.on if value == "1" else self._dev.off)()
        else:
            with open(self._value_path, "w") as fh:
                fh.write(value)

    def _auto_off(self) -> None:
        # called by the pulse timer; guarded so hold()/close() racing it is safe
        self._timer = None
        try:
            self._write("0")
            self.log(f"DROPPER: gpio {self.pin} off (pulse {self.pulse_s:.2f}s over)")
        except Exception as exc:
            self.log(f"DROPPER: pulse auto-off failed: {exc}")

    def _readback(self) -> bool | None:
        """Pin state read-back: sysfs has it, gpiozero's output device does not."""
        if self._value_path:
            try:
                with open(self._value_path) as fh:
                    return fh.read().strip() == "1"
            except OSError:
                return None
        return None

    def _feedback_release(self) -> bool | None:
        """Physical release confirmation from a limit switch, when wired."""
        if not self.feedback_pin:
            return None
        path = f"/sys/class/gpio/gpio{self.feedback_pin}/value"
        try:
            with open(path) as fh:
                return fh.read().strip() == "1"
        except OSError:
            return None

    def fire(self) -> DropStatus:
        self.fired += 1
        self._write("1")
        self.log(f"DROPPER: gpio {self.pin} ON (release)")
        ack = self._readback()
        physical = self._feedback_release()
        self.last_status = DropStatus(commanded=True, actuator_ack=ack, physical=physical,
                                      detail="" if ack else "gpio read-back unavailable" if ack is None
                                      else "pin did not read back ON")
        if ack is False:
            self.log("DROPPER: WARNING " + self.last_status.detail)
        if self.pulse_s > 0:
            self._timer = threading.Timer(self.pulse_s, self._auto_off)
            self._timer.daemon = True
            self._timer.start()
        return self.last_status

    def hold(self) -> None:
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        self._write("0")
        self.log(f"DROPPER: gpio {self.pin} off (hold)")

    def close(self) -> None:
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        try:
            self._write("0")
        except Exception:
            pass
        if self._dev is not None:
            self._dev.close()


def make_dropper(cfg, vehicle=None, sim: bool = False, log=print):
    """Build the dropper from [dropper] config. sim=True forces the dry run
    (with a rehearsed ack failure rate from sim.dropper_fail_prob)."""
    if sim:
        return LogDropper(log=log, ack_prob=1.0 - float(cfg.sim.dropper_fail_prob))
    t = cfg.dropper.type
    if t == "none":
        return LogDropper(log=log)
    if t == "mavlink":
        if vehicle is None or not hasattr(vehicle, "mavutil"):
            return LogDropper(log=log)
        return MavlinkDropper(vehicle, cfg.dropper.output, cfg.dropper.pwm_hold,
                              cfg.dropper.pwm_release, cfg.dropper.return_servo, log=log)
    if t == "gpio":
        return GpioDropper(cfg.dropper.gpio_pin, cfg.dropper.pulse_s,
                           feedback_pin=cfg.dropper.feedback_pin, log=log)
    raise ValueError(f"dropper.type must be mavlink, gpio or none, not {t!r}")
