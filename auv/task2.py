"""SAUVC 2027 Task 2: Target Acquisition (30 / 50 / 10 pts).

Rulebook: a green mat (8 m x 2 m) with four 60 cm drums on it. One drum is
blue (30 pts), three are red (10 pts); one random red drum carries the
45 kHz pinger (50 pts). Drop ONE team ball (3.5-4.5 cm) into a drum; only the
first ball counts. This vehicle has no camera / hydrophone yet, so the drop
point is dead reckoned: timed legs from the start line to a drum position you
measure in the pool, hover, release, back out of the zone.

    COUNTDOWN -> ARM -> DESCEND -> LEG1 -> DESCEND2 -> LEG2 -> SETTLE -> DROP -> RETREAT -> DONE
                  any safety fault ----------------------------------------------> ABORT

DESCEND2 is skipped automatically when drop_depth == transit_depth (shallow
pool). RETREAT backs the vehicle out of the target zone (Task 3, Target
Reacquisition, only scores if the zone was fully cleared first). Depth hold
and heading hold (locked at arming) run in every state after ARM, exactly
like the qualification run. DONE and ABORT both disarm; the vehicle floats up.
"""
from __future__ import annotations

import csv
import os

from .config import Config
from .control import DepthController, HeadingController

FINISHED = ("DONE", "ABORT")


class Task2Mission:
    def __init__(self, cfg: Config, vehicle, dropper, log=print, csv_path: str | None = None):
        self.cfg, self.v, self.log = cfg, vehicle, log
        self.dropper = dropper
        self.depth = DepthController(cfg.depth)
        self.heading = HeadingController(cfg.heading)
        self.state = "COUNTDOWN"
        self.state_t = 0.0
        self.t0 = None
        self.arm_t = None
        self.last_t = None
        self.reason = ""
        self.stop_requested = False
        self.base_heading = None
        self.settle_since = None
        self.fwd = 0.0
        self._csv = None
        if csv_path:
            os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
            self._csv_fh = open(csv_path, "w", newline="")
            self._csv = csv.writer(self._csv_fh)
            self._csv.writerow(["t", "state", "depth", "depth_sp", "bar30_depth", "heading",
                                "heading_sp", "fwd", "vert", "yaw", "roll", "pitch", "armed", "mode"])

    # ------------------------------------------------------------------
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
        if s.depth > c.max_depth_m:
            return f"depth {s.depth:.2f} m beyond max {c.max_depth_m} m"
        if abs(s.roll) > c.max_tilt_deg or abs(s.pitch) > c.max_tilt_deg:
            return f"tilt roll {s.roll:.0f} pitch {s.pitch:.0f} beyond {c.max_tilt_deg}"
        if self.arm_t is not None and now - self.arm_t > self.cfg.task2.mission_timeout_s:
            return "mission timeout"
        return None

    # ------------------------------------------------------------------
    def step(self, now: float) -> str:
        """Run one control tick. Returns the current state."""
        if self.t0 is None:
            self.t0 = self.state_t = self.last_t = now
            t = self.cfg.task2
            self.log(f"GO received. Arming in {self.cfg.mission.start_delay_s:.0f}s. "
                     f"Kill: Ctrl-C or `touch {self.cfg.safety.kill_file}`")
            self.log(f"task2 plan: dive {t.transit_depth_m} m, fwd {t.leg1_s}s (gate area), "
                     f"dive {t.drop_depth_m} m, fwd {t.leg2_s}s (to the drum), hover {t.settle_s}s, "
                     f"drop, back out {t.retreat_s}s")
        if self.state in FINISHED:
            return self.state
        dt = max(1e-3, min(0.2, now - self.last_t))
        self.last_t = now
        t, s = self.cfg.task2, self.v.state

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
                self.abort(f"could not set mode {self.cfg.flight_mode}", now)
                return self.state
            if not self.v.arm(self.cfg.safety.arm_timeout_s):
                self.abort("arming refused by autopilot (check its pre-arm messages)", now)
                return self.state
            self.arm_t = now
            self.base_heading = s.heading
            self.heading.hold(s.heading)
            self.depth.reset(max(0.0, s.depth))
            self.depth.target = t.transit_depth_m
            self.log(f"armed. base heading {s.heading:.1f} deg, first depth {t.transit_depth_m:.2f} m")
            self._enter("DESCEND", now)
            return self.state

        # --- states with active depth + heading hold ---
        self.fwd = 0.0

        if self.state == "DESCEND":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("LEG1", now)
            else:
                self.settle_since = None
            if elapsed > t.descend_timeout_s:
                self.abort("did not reach transit depth in time", now)
                return self.state

        elif self.state == "LEG1":
            self.fwd = t.leg1_power
            if elapsed >= t.leg1_s:
                self.depth.target = t.drop_depth_m
                self._enter("DESCEND2", now)

        elif self.state == "DESCEND2":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("LEG2", now)
            else:
                self.settle_since = None
            if elapsed > t.descend2_timeout_s:
                self.abort("did not reach drop depth in time", now)
                return self.state

        elif self.state == "LEG2":
            self.fwd = t.leg2_power
            if elapsed >= t.leg2_s:
                self._enter("SETTLE", now)

        elif self.state == "SETTLE":
            # hovering over the drop point: depth hold only, let it lock on
            if elapsed >= t.settle_s:
                self._enter("DROP", now)

        elif self.state == "DROP":
            # fire once on entering, keep holding position, then RETREAT
            if not self.dropper.fired:
                self.dropper.fire()
            if elapsed >= t.drop_settle_s:
                self.dropper.hold()
                self.depth.target = t.retreat_depth_m
                self._enter("RETREAT", now)

        elif self.state == "RETREAT":
            self.fwd = t.retreat_power
            if elapsed >= t.retreat_s:
                self._enter("DONE", now)
                self.log("zone cleared; disarming (vehicle floats up)")
                self.v.disarm()
                return self.state

        if self.cfg.depth.mode == "autopilot":
            vert = 0.0     # z neutral: ArduSub holds the target we send
            self.v.send_depth_target(self.depth.advance(s.depth, dt))
        else:
            vert = self.depth.update(s.depth, s.depth_rate, dt)
        if self.cfg.heading.mode == "autopilot":
            yaw = 0.0
            self.heading.advance(s.heading, dt)
            self.v.send_heading_target(self.heading.setpoint)
        else:
            yaw = self.heading.update(s.heading, s.yaw_rate, dt)
        self.v.send_control(forward=self.fwd, vertical_down=vert, yaw=yaw)
        if self._csv:
            self._csv.writerow([f"{now - self.t0:.3f}", self.state, f"{s.depth:.3f}",
                                f"{self.depth.setpoint:.3f}", f"{s.bar30_depth:.3f}",
                                f"{s.heading:.1f}", f"{self.heading.setpoint:.1f}",
                                f"{self.fwd:.2f}", f"{vert:.3f}", f"{yaw:.3f}",
                                f"{s.roll:.1f}", f"{s.pitch:.1f}", int(s.armed), s.mode])
        return self.state

    def close(self) -> None:
        if self._csv:
            self._csv_fh.close()
        try:
            self.dropper.close()
        except Exception:
            pass
