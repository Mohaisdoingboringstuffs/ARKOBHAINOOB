"""Ball dropper actuator for Task 2 (Target Acquisition).

Three types, chosen in config.toml -> [dropper] type:

* "mavlink"  a hobby servo on a spare Pixhawk aux output. SERVOn_FUNCTION must
  be 0 (disabled) or ArduSub will fight the command. fire() sends the release
  pwm, hold() moves it back (if return_servo).
* "gpio"     a solenoid / mosfet on a Pi BCM pin. fire() pulls the pin on,
  hold() pulls it off. gpiozero if it is installed, plain sysfs otherwise.
* "none"     dry run, only logs. used by --sim and to rehearse the run.
"""
from __future__ import annotations

import os
import time


class BaseDropper:
    def __init__(self, log=print):
        self.log = log
        self.fired = 0

    def fire(self) -> None:
        raise NotImplementedError

    def hold(self) -> None:
        raise NotImplementedError

    def close(self) -> None:
        pass


class LogDropper(BaseDropper):
    """Dry run: log instead of actuating."""

    def fire(self) -> None:
        self.fired += 1
        self.log("DROPPER: would release the ball now (dry run)")

    def hold(self) -> None:
        self.log("DROPPER: would return to hold (dry run)")


class MavlinkDropper(BaseDropper):
    """Servo on a spare Pixhawk output, driven with MAV_CMD_DO_SET_SERVO."""

    def __init__(self, vehicle, output: int, pwm_hold: float, pwm_release: float,
                 return_servo: bool = True, log=print):
        super().__init__(log)
        self.v = vehicle
        self.output, self.pwm_hold, self.pwm_release = int(output), float(pwm_hold), float(pwm_release)
        self.return_servo = return_servo

    def _pwm(self, pwm: float) -> None:
        # sent twice so a lost packet does not leave the servo mid move
        mu = self.v.mavutil.mavlink
        for _ in range(2):
            self.v.m.mav.command_long_send(self.v.m.target_system, self.v.m.target_component,
                                           mu.MAV_CMD_DO_SET_SERVO, 0, self.output, pwm, 0, 0, 0, 0, 0)
            self.v.poll()
            time.sleep(0.05)

    def fire(self) -> None:
        self.fired += 1
        self.log(f"DROPPER: servo output {self.output} -> {self.pwm_release:.0f} us (release)")
        self._pwm(self.pwm_release)

    def hold(self) -> None:
        if self.return_servo:
            self.log(f"DROPPER: servo output {self.output} -> {self.pwm_hold:.0f} us (hold)")
            self._pwm(self.pwm_hold)

    def close(self) -> None:
        # safety net: if the run aborted between fire() and hold(), put the servo back
        try:
            self.hold()
        except Exception:
            pass


class GpioDropper(BaseDropper):
    """Solenoid / mosfet dropper on a Pi BCM pin. On = release."""

    def __init__(self, pin: int, log=print):
        super().__init__(log)
        self.pin = int(pin)
        self._dev = None
        self._value_path: str | None = None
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

    def fire(self) -> None:
        self.fired += 1
        self._write("1")
        self.log(f"DROPPER: gpio {self.pin} ON (release)")

    def hold(self) -> None:
        self._write("0")
        self.log(f"DROPPER: gpio {self.pin} off (hold)")

    def close(self) -> None:
        try:
            self._write("0")
        except Exception:
            pass
        if self._dev is not None:
            self._dev.close()


def make_dropper(cfg, vehicle=None, sim: bool = False, log=print):
    """Build the dropper from [dropper] config. sim=True forces the dry run."""
    if sim:
        return LogDropper(log=log)
    t = cfg.dropper.type
    if t == "none":
        return LogDropper(log=log)
    if t == "mavlink":
        if vehicle is None or not hasattr(vehicle, "mavutil"):
            return LogDropper(log=log)
        return MavlinkDropper(vehicle, cfg.dropper.output, cfg.dropper.pwm_hold,
                              cfg.dropper.pwm_release, cfg.dropper.return_servo, log=log)
    if t == "gpio":
        return GpioDropper(cfg.dropper.gpio_pin, log=log)
    raise ValueError(f"dropper.type must be mavlink, gpio or none, not {t!r}")
