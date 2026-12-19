"""SAUVC 2027 Task 2: Target Acquisition (30 / 50 / 10 pts).

Rulebook: a green mat (8 m x 2 m) with four 60 cm drums on it. One drum is
blue (30 pts), three are red (10 pts); one random red drum carries the
45 kHz pinger (50 pts). Drop ONE team ball (3.5-4.5 cm) into a drum; only the
first ball counts.

    COUNTDOWN -> ARM -> DESCEND -> LEG1 -> DESCEND2 -> LEG2 -> SETTLE -> DROP -> RETREAT -> DONE
                  any safety fault ----------------------------------------------> ABORT

LEG1 is the gate run and ends with the same gate-crossing verification as the
qualification run. LEG2's drop point is dead reckoned (timed legs from the
start line to a drum position you measure in the pool). When a perception
source is attached (auv/perception.py - today only the simulator one; the
hydrophone interface is ready for the real sensor), LEG2 additionally steers
onto fresh pinger bearings instead of trusting the timed leg alone.
DESCEND2 is skipped automatically when drop_depth == transit_depth (shallow
pool). RETREAT backs the vehicle out of the target zone (Task 3, Target
Reacquisition, only scores if the zone was fully cleared first). Depth hold
and heading hold (locked at arming) run in every state after ARM. DONE and
ABORT both disarm; the vehicle floats up.
"""
from __future__ import annotations

from .mission import BaseMission, FINISHED


class Task2Mission(BaseMission):
    @property
    def mission_timeout_s(self) -> float:
        return self.cfg.task2.mission_timeout_s

    def __init__(self, cfg, vehicle, dropper, perception=None, log=print,
                 csv_path: str | None = None):
        super().__init__(cfg, vehicle, log=log, csv_path=csv_path, perception=perception)
        self.dropper = dropper
        self.drop_status = None

    def on_go(self, now: float) -> None:
        t = self.cfg.task2
        self.log(f"task2 plan: dive {t.transit_depth_m} m, fwd {t.leg1_s}s (gate area), "
                 f"dive {t.drop_depth_m} m, fwd {t.leg2_s}s (to the drum), hover {t.settle_s}s, "
                 f"drop, back out {t.retreat_s}s")
        if self.perception is None:
            self.log("no perception source attached: the drop point is dead reckoned "
                     "(timed legs); with the hydrophone interface attached LEG2 homes "
                     "on the 45 kHz pinger bearing instead")

    def on_armed(self, now: float) -> None:
        t = self.cfg.task2
        self.depth.target = t.transit_depth_m
        self.log(f"armed. base heading {self.v.state.heading:.1f} deg, first depth {t.transit_depth_m:.2f} m")

    def on_close(self) -> None:
        # safety net: put the servo back / turn the solenoid off, whatever happened
        try:
            self.dropper.close()
        except Exception:
            pass

    def _pinger_seen(self):
        det = self.perception.latest("pinger") if self.perception else None
        return det

    def _drum_seen(self):
        """Nearest drum the camera currently sees (vision only: the hydrophone
        never reports drums). None when there is no camera or no drum in view."""
        if self.perception is None or not self.cfg.vision.enabled:
            return None
        dets = [d for d in (self.perception.latest("drum_blue"),
                            self.perception.latest("drum_red")) if d is not None]
        return min(dets, key=lambda d: d.range_m) if dets else None

    def _run_state(self, elapsed: float, now: float, dt: float) -> None:
        t, s = self.cfg.task2, self.v.state

        if self.state == "DESCEND":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("LEG1", now)
            else:
                self.settle_since = None
            if elapsed > t.descend_timeout_s:
                self.abort("did not reach transit depth in time", now)
                return

        elif self.state == "LEG1":
            # same vision aid as the qualification run: centre between the gate
            # posts when both are visible (timed leg length unchanged)
            self._poll_perception()
            self._steer_gate(s)
            self.fwd = t.leg1_power
            if elapsed >= t.leg1_s:
                # same gate check as the qualification run: no verified gate
                # crossing, no drum run (timed movement is not navigation)
                self.verify_gate(now)
                if self.state in FINISHED:
                    return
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
                return

        elif self.state == "LEG2":
            self.fwd = t.leg2_power
            self._poll_perception()
            det = self._pinger_seen()
            if det is not None:
                # hydrophone bearing is fresher information than the stopwatch.
                # homing deliberately leaves the straight start line, so the
                # cross-track guard yields from here on (uncertainty + geofence stay).
                if self.nav.track_guard:
                    self.log("pinger bearing acquired - cross-track guard off for the homing turn")
                self.nav.track_guard = False
                self.steer_to_bearing(s, det)
            else:
                drum = self._drum_seen()
                if drum is not None:
                    self.steer_to_bearing(s, drum)
            if elapsed >= t.leg2_s:
                self._enter("SETTLE", now)

        elif self.state == "SETTLE":
            # hovering over the drop point: depth hold only, let it lock on
            self._poll_perception()
            det = self._pinger_seen() or self._drum_seen()
            if det is not None:
                self.steer_to_bearing(s, det)
            if elapsed >= t.settle_s:
                self._enter("DROP", now)

        elif self.state == "DROP":
            # fire once on entering, keep holding position, then RETREAT
            if not self.dropper.fired:
                status = self.dropper.fire()
                self.drop_status = status
                self.log(f"DROPPER: {status.describe()}")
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
