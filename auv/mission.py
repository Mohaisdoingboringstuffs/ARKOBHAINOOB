"""Timed qualification run as a small state machine, plus the shared mission base.

    COUNTDOWN -> ARM -> DESCEND -> FORWARD1 -> STOP1 -> TURN -> FORWARD2 -> STOP2 -> DONE
                  any state, any safety fault ----------------------------------> ABORT

Depth hold and heading hold run in every state after ARM. Each state only
changes the forward thrust or the heading setpoint. With the default
"autopilot" modes, ArduSub (ALT_HOLD) closes both loops and we send it the
ramped depth target and the heading target every tick; in "companion" mode the
PIDs in control.py close them here. DONE and ABORT both
cut thrust and disarm; the vehicle is positively buoyant and floats up.

BaseMission holds everything the run missions share (the safety checks,
arming, the control tail, the csv telemetry); QualificationMission and
auv/task2.py's Task2Mission only build their own state machines on top of it,
so a safety fix lands in every mission at once.
"""
from __future__ import annotations

import csv
import os
import time

from .config import Config
from .control import DepthController, HeadingController, clamp, wrap180
from .navigation import Navigator
from .supervisor import SafetySupervisor

FINISHED = ("DONE", "ABORT")


class BaseMission:
    """Shared machinery for every run mission. Subclasses implement the state
    machine in _run_state() and set self.fwd; everything else lives here."""

    # shown in the abort message when the flight mode cannot be set
    mode_fail_note = ""

    def __init__(self, cfg: Config, vehicle, log=print, csv_path: str | None = None,
                 perception=None):
        self.cfg, self.v, self.log = cfg, vehicle, log
        self.perception = perception   # PerceptionSource (auv/vision.py) or None
        self.depth = DepthController(cfg.depth)
        self.heading = HeadingController(cfg.heading)
        # cross-track / uncertainty / geofence supervision of the timed legs.
        # disabled (cfg.nav.enabled = false) = exactly the old timed behaviour.
        self.nav = Navigator(cfg, log=log)
        # independent watchdog thread: flags aborts and force-disarms if the
        # mission loop itself gets stuck (see auv/supervisor.py)
        self.supervisor = SafetySupervisor(cfg, vehicle, log=log)
        self.abort_flag = None        # set by the supervisor
        self.last_step_t = None
        self._sup_started = False
        self.state = "COUNTDOWN"
        self.state_t = 0.0
        self.t0 = None            # mission start (GO)
        self.arm_t = None         # time we armed
        self.last_t = None
        self.reason = ""
        self.stop_requested = False   # set by the signal handler
        self.base_heading = None
        self.expected_mode = None     # flight mode we armed into (mode watch)
        self.settle_since = None
        self.fwd = 0.0
        self._gate_err = None      # smoothed gate off-centre error (vision steering)
        self.vert = 0.0           # last vertical command (+ = down), read by telemetry
        self.yaw = 0.0            # last yaw command, read by telemetry
        self._csv = None
        if csv_path:
            os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
            self._csv_fh = open(csv_path, "w", newline="")
            self._csv = csv.writer(self._csv_fh)
            self._csv.writerow(["t", "state", "depth", "depth_sp", "bar30_depth", "heading",
                                "heading_sp", "fwd", "vert", "yaw", "roll", "pitch", "armed", "mode"])

    # ------------------------------------------------------------------
    # subclass hooks
    @property
    def mission_timeout_s(self) -> float:
        """Which timeout the safety checks count from arming."""
        raise NotImplementedError

    def on_go(self, now: float) -> None:
        """Called once when GO is received, after the standard log line."""

    def on_armed(self, now: float) -> None:
        """Called after mode + arm succeeded, before DESCEND is entered."""

    def _run_state(self, elapsed: float, now: float, dt: float) -> None:
        """One tick of the state machine. May call _enter() / abort(). When it
        reaches a FINISHED state the control tail is skipped for that tick."""
        raise NotImplementedError

    def on_close(self) -> None:
        """Called from close() after the csv file is closed."""

    # ------------------------------------------------------------------
    # shared machinery
    def _enter(self, state: str, now: float) -> None:
        self.log(f"[{now - self.t0:6.1f}s] {self.state} -> {state}")
        self.state, self.state_t, self.settle_since = state, now, None

    def abort(self, reason: str, now: float) -> None:
        if self.state in FINISHED:
            return
        self.reason = reason
        self.log(f"ABORT: {reason}")
        self._enter("ABORT", now)
        self.v.disarm()

    def _safety(self, now: float) -> str | None:
        c, s = self.cfg.safety, self.v.state
        if self.abort_flag:
            return self.abort_flag
        if self.stop_requested:
            return "operator stop (signal)"
        if os.path.exists(c.kill_file):
            return f"kill file {c.kill_file} present"
        if self.state == "COUNTDOWN":
            return None
        if now - s.hb_t > c.heartbeat_timeout_s:
            return "lost Pixhawk heartbeat"
        if now - s.depth_t > c.sensor_timeout_s:
            return "depth sensor stale"
        if now - s.att_t > c.sensor_timeout_s:
            return "attitude stale"
        if self.arm_t is not None and not s.armed and now - self.arm_t > 1.0:
            return "vehicle disarmed (physical kill switch or autopilot failsafe)"
        # active mode watch: after arming, ArduSub must stay in the mode we
        # set. a mode change means something else (a GCS, a failsafe, stale
        # pilot input) is commanding the vehicle - never keep running blind.
        if (c.strict_mode_watch and self.arm_t is not None and self.expected_mode is not None
                and now - self.arm_t > c.mode_change_grace_s and s.mode != self.expected_mode):
            return f"unexpected flight mode {s.mode} (expected {self.expected_mode})"
        if s.depth > c.max_depth_m:
            return f"depth {s.depth:.2f} m beyond max {c.max_depth_m} m"
        if abs(s.roll) > c.max_tilt_deg or abs(s.pitch) > c.max_tilt_deg:
            return f"tilt roll {s.roll:.0f} pitch {s.pitch:.0f} beyond {c.max_tilt_deg}"
        if self.arm_t is not None and now - self.arm_t > self.mission_timeout_s:
            return "mission timeout"
        return None

    def _drive(self, dt: float, now: float) -> None:
        """One control tick: depth + heading hold, thrust, csv row."""
        s = self.v.state
        if self.cfg.depth.mode == "autopilot":
            vert = 0.0     # z neutral: ArduSub holds the target we send
            self.v.send_depth_target(self.depth.advance(s.depth, dt))
        else:
            vert = self.depth.update(s.depth, s.depth_rate, dt)
        if self.cfg.heading.mode == "autopilot":
            yaw = 0.0      # r neutral: ArduSub holds the heading target we send
            self.heading.advance(s.heading, dt)
            self.v.send_heading_target(self.heading.setpoint)
        else:
            yaw = self.heading.update(s.heading, s.yaw_rate, dt)
        self.vert, self.yaw = vert, yaw
        self.v.send_control(forward=self.fwd, vertical_down=vert, yaw=yaw)
        if self._csv:
            self._csv.writerow([f"{now - self.t0:.3f}", self.state, f"{s.depth:.3f}",
                                f"{self.depth.setpoint:.3f}", f"{s.bar30_depth:.3f}",
                                f"{s.heading:.1f}", f"{self.heading.setpoint:.1f}",
                                f"{self.fwd:.2f}", f"{vert:.3f}", f"{yaw:.3f}",
                                f"{s.roll:.1f}", f"{s.pitch:.1f}", int(s.armed), s.mode])

    def step(self, now: float) -> str:
        """Run one control tick. Returns the current state."""
        self.last_step_t = now
        if self.t0 is None:
            self.t0 = self.state_t = self.last_t = now
            self.log(f"GO received. Arming in {self.cfg.mission.start_delay_s:.0f}s. "
                     f"Kill: Ctrl-C or `touch {self.cfg.safety.kill_file}`")
            self.on_go(now)
        if self.state in FINISHED:
            return self.state
        dt = max(1e-3, min(0.2, now - self.last_t))
        self.last_t = now

        fault = self._safety(now)
        if fault:
            self.abort(fault, now)
            return self.state

        elapsed = now - self.state_t

        if self.state == "COUNTDOWN":
            self.v.neutral()
            if elapsed >= self.cfg.mission.start_delay_s:
                self._enter("ARM", now)
            return self.state

        if self.state == "ARM":
            if not self.v.set_mode(self.cfg.flight_mode):
                self.abort(f"could not set mode {self.cfg.flight_mode}{self.mode_fail_note}", now)
                return self.state
            if not self.v.arm(self.cfg.safety.arm_timeout_s):
                self.abort("arming refused by autopilot (check its pre-arm messages)", now)
                return self.state
            self.arm_t = now
            s = self.v.state
            self.base_heading = s.heading
            self.expected_mode = self.cfg.flight_mode
            self.nav.start(s.heading, now=now)
            if not self._sup_started:
                self.supervisor.start(self)
                self._sup_started = True
            self.heading.hold(s.heading)
            self.depth.reset(max(0.0, s.depth))
            self.on_armed(now)
            self._enter("DESCEND", now)
            return self.state

        # --- states with active depth + heading hold ---
        self.fwd = 0.0
        self._run_state(elapsed, now, dt)
        if self.state in FINISHED:
            return self.state
        self._drive(dt, now)
        # position supervision: too uncertain, off the line, or outside the
        # geofence -> stop instead of driving on a guess
        for fault in self.nav.update(dt, self.v.state.heading, self.fwd, 0.0, now=now):
            self.abort(fault, now)
            break
        return self.state

    def verify_gate(self, now: float) -> None:
        """Called at the end of the first forward leg: does the position
        estimate say we actually passed through the gate? Aborts when not."""
        err = self.nav.check_gate()
        if err:
            self.abort(err, now)
        elif self.nav.gate_verified:
            self.log(f"gate crossing verified: {self.nav.loc.x:.1f} m out, "
                     f"{abs(self.nav.loc.y):.2f} m off centre (sigma {self.nav.loc.sigma():.2f} m)")

    def steer_to_bearing(self, s, det, max_step_deg: float = 20.0) -> None:
        """Nudge the heading setpoint toward a detection bearing, rate limited.
        det.bearing_deg is vehicle-relative (+ = starboard), or None = ignore."""
        if det is None:
            return
        err = det.bearing_deg
        if abs(err) > self.cfg.heading.tolerance_deg:
            new_sp = s.heading + clamp(err, -max_step_deg, max_step_deg)
            if abs(wrap180(self.heading.setpoint - new_sp)) > 5.0:
                self.heading.hold(new_sp)

    def _poll_perception(self) -> None:
        """Feed the perception source one tick with the nav estimate as pose.
        A hardware stub attached by mistake silently disables perception."""
        if self.perception is None:
            return
        loc = self.nav.loc
        pose = (loc.x, loc.y, self.v.state.heading - loc.base_heading)
        try:
            self.perception.poll(0.05, pose=pose)
        except NotImplementedError:
            self.perception = None
            self.log("perception source is a hardware stub - falling back to timed legs")

    def _steer_gate(self, s) -> None:
        """First-leg vision aid: centre the heading between the red and green
        gate posts when BOTH are visible (one post alone cannot tell which
        side of the gate we are on). The timed leg length is unchanged - this
        only steers, so a blind camera changes nothing.

        The error is low-pass filtered and nudges are capped: raw per-frame
        bearings are noisy, and steering on instantaneous noise would walk the
        heading setpoint around instead of through the gate."""
        v = self.cfg.vision
        if not (v.enabled and v.steer_gate) or self.perception is None:
            return
        dets = [self.perception.latest(k) for k in ("gate_red", "gate_green")]
        dets = [d for d in dets if d is not None]
        if len(dets) < 2:
            self._gate_err = None      # gate lost: reset the filter from scratch
            return
        err = sum(d.bearing_deg for d in dets) / len(dets)
        # exponential smoothing of the off-centre error
        self._gate_err = err if self._gate_err is None else \
            0.75 * self._gate_err + 0.25 * err
        if abs(self._gate_err) > self.cfg.heading.tolerance_deg:
            new_sp = s.heading + clamp(self._gate_err, -v.gate_steer_max_step_deg,
                                       v.gate_steer_max_step_deg)
            if abs(wrap180(self.heading.setpoint - new_sp)) > 1.0:
                self.heading.hold(new_sp)

    def close(self) -> None:
        if self._csv:
            self._csv_fh.close()
        self.supervisor.stop()
        self.on_close()


class QualificationMission(BaseMission):
    mode_fail_note = " (ALT_HOLD needs a healthy depth sensor)"

    @property
    def mission_timeout_s(self) -> float:
        return self.cfg.mission.mission_timeout_s

    def on_armed(self, now: float) -> None:
        s = self.v.state
        self.log(f"armed. base heading {s.heading:.1f} deg, target depth {self.depth.target:.2f} m")

    def _run_state(self, elapsed: float, now: float, dt: float) -> None:
        m, s = self.cfg.mission, self.v.state

        if self.state == "DESCEND":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("FORWARD1", now)
            else:
                self.settle_since = None
            if elapsed > m.descend_timeout_s:
                self.abort("did not reach target depth in time", now)
                return

        elif self.state == "FORWARD1":
            self._poll_perception()
            self._steer_gate(s)
            self.fwd = m.forward_power
            if elapsed >= m.forward1_s:
                self._enter("STOP1", now)

        elif self.state == "STOP1":
            if elapsed >= m.stop_s:
                self.verify_gate(now)
                if self.state in FINISHED:
                    return
                sign = 1.0 if m.turn_direction == "cw" else -1.0
                goal = self.heading.turn_by(sign * m.turn_deg, m.turn_rate_dps)
                self.log(f"turning {m.turn_direction} to {goal:.1f} deg")
                self._enter("TURN", now)

        elif self.state == "TURN":
            if self.heading.at_goal(s.heading):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= m.turn_settle_s:
                    self._enter("FORWARD2", now)
            else:
                self.settle_since = None
            if elapsed > m.turn_timeout_s:
                err = wrap180(self.heading.setpoint - s.heading)
                if m.turn_fail_policy == "abort":
                    # a failed turn means FORWARD2 would drive in a direction
                    # nobody verified - end the run instead of hoping.
                    self.abort(f"turn did not finish (heading error {err:.1f} deg); "
                               "next leg would drive an unverified direction", now)
                else:
                    # old behaviour, pool testing only (turn_fail_policy = continue)
                    self.log(f"turn timeout, heading error {err:.1f} deg; continuing "
                             "(turn_fail_policy = continue)")
                    self._enter("FORWARD2", now)

        elif self.state == "FORWARD2":
            self.fwd = m.forward_power
            if elapsed >= m.forward2_s:
                self._enter("STOP2", now)

        elif self.state == "STOP2":
            if elapsed >= m.final_stop_s:
                self._enter("DONE", now)
                self.log("run complete; disarming (vehicle floats up)")
                self.v.disarm()


def run_loop(mission: BaseMission, vehicle, hz: float,
             clock=time.monotonic, sleep=time.sleep, telemetry=None) -> str:
    """Fixed-rate loop. Always leaves the vehicle disarmed, whatever happens.
    `telemetry` (auv/telemetry.py, optional) is ticked once per loop; it
    rate-limits itself, so this stays cheap."""
    period = 1.0 / hz
    try:
        while True:
            t = clock()
            vehicle.poll()
            finished = mission.step(clock()) in FINISHED
            # tick even on the finishing tick (forced) so the ground station
            # sees the final DONE / ABORT state change
            if telemetry is not None:
                telemetry.tick(mission, vehicle, t, force=finished)
            if finished:
                break
            sleep(max(0.0, period - (clock() - t)))
    except BaseException as exc:  # includes KeyboardInterrupt
        mission.abort(f"exception: {exc!r}", clock())
        raise
    finally:
        vehicle.disarm()
        mission.close()
    return mission.state
