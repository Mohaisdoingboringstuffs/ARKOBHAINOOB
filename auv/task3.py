"""SAUVC 2027 Task 3: Target Reacquisition (60 pts).

Rulebook: only after Target Acquisition, and only once the vehicle has FULLY
cleared the target zone, come back, pick up the dropped ball and HOLD it until
the attempt ends. The old "turn around and retrace timed legs" version did not
implement that task, so this state machine now follows the rulebook flow:

    COUNTDOWN -> ARM -> DESCEND -> LEAVE -> CLEAR -> TURN -> APPROACH -> SEARCH -> GRASP -> HOLD -> DONE
                  any safety fault ------------------------------------------------------------------> ABORT

* LEAVE + CLEAR  back out past the zone edge and wait there: the zone must be
  fully clear before reacquisition starts (rulebook requirement).
* TURN           an amount you can set (task3.turn_deg, default 0): after a
  task-2 retreat the vehicle is already FACING the zone it backed out of, so
  the default turns nothing; set 180 only if you deploy it facing away.
  A configured turn that does not finish in time ends the run
  (turn_fail_policy = "abort", default).
* APPROACH       dead-reckoned return leg to the zone (leg2_s / leg2_power).
* SEARCH         find the dropped ball. With a perception source
  (auv/perception.py) the vehicle steers onto ball detections until one is
  inside grasp range; without one it falls back to a timed leg (leg1_s) and the
  run is marked a REHEARSAL.
* GRASP          close the manipulator (auv/manipulator.py), up to
  grasp_retries times. Without a manipulator: logged as rehearsal, run continues.
* HOLD           sit still and keep the grip for hold_s - the rulebook scores
  the ball only if it is held until the attempt ends. Set hold_s to the
  remaining game time on the real attempt.

EXPERIMENTAL: the camera + gripper hardware does not exist yet, so by default
(perception=None, manipulator=None) this is a rehearsed dead-reckoned version
of the rulebook flow, not a scoring attempt. The interfaces it will plug into
are documented in docs/INTERFACES.md.
"""
from __future__ import annotations

from .mission import BaseMission
from .control import wrap180


class Task3Mission(BaseMission):
    @property
    def mission_timeout_s(self) -> float:
        return self.cfg.task3.mission_timeout_s

    def __init__(self, cfg, vehicle, perception=None, manipulator=None,
                 log=print, csv_path: str | None = None):
        super().__init__(cfg, vehicle, log=log, csv_path=csv_path)
        self.perception = perception      # PerceptionSource with latest()/poll(), or None
        self.manipulator = manipulator    # BaseManipulator with close()/hold(), or None
        self.rehearsal = manipulator is None or perception is None
        self.grasp_ok = False
        self._grasp_tries = 0
        self._last_grasp_t = None
        self._held_logged = False

    def on_go(self, now: float) -> None:
        t = self.cfg.task3
        self.log(f"task3 plan (reacquisition): dive {t.leave_depth_m} m, back out {t.leave1_s}s, "
                 f"clear {t.leave2_s}s, turn {t.turn_deg} {t.turn_direction}, "
                 f"approach {t.leg2_s}s, reacquire, grasp x{t.grasp_retries}, hold {t.hold_s}s")
        if self.rehearsal:
            why = []
            if self.perception is None:
                why.append("no camera/perception")
            if self.manipulator is None:
                why.append("no gripper")
            self.log(f"REHEARSAL MODE (missing: {', '.join(why)}). The flow matches the rulebook "
                     "but nothing is actually picked up - not a scoring attempt.")

    def on_armed(self, now: float) -> None:
        t = self.cfg.task3
        self.depth.target = t.leave_depth_m
        self.log(f"armed. base heading {self.v.state.heading:.1f} deg, depth {t.leave_depth_m:.2f} m")

    def _run_state(self, elapsed: float, now: float, dt: float) -> None:
        t, s = self.cfg.task3, self.v.state

        if self.state == "DESCEND":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("LEAVE", now)
            else:
                self.settle_since = None
            if elapsed > self.cfg.mission.descend_timeout_s:
                self.abort("did not reach return depth in time", now)
            return

        if self.state == "LEAVE":
            # keep going in the task 2 retreat direction until the zone is clear
            self.fwd = t.leave1_power
            if elapsed >= t.leave1_s:
                self._enter("CLEAR", now)
            return

        if self.state == "CLEAR":
            # hover outside the zone: rulebook requires it fully clear first
            if elapsed >= t.leave2_s:
                sign = 1.0 if t.turn_direction == "cw" else -1.0
                goal = self.heading.turn_by(sign * t.turn_deg, t.turn_rate_dps)
                self.log(f"zone clear. turning {t.turn_direction} to {goal:.1f} deg")
                self._enter("TURN", now)
            return

        if self.state == "TURN":
            if self.heading.at_goal(s.heading):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= t.turn_settle_s:
                    self._enter("APPROACH", now)
            else:
                self.settle_since = None
            if elapsed > t.turn_timeout_s:
                if t.turn_fail_policy == "abort":
                    err = wrap180(self.heading.setpoint - s.heading)
                    self.abort(f"turn did not finish (heading error {err:.1f} deg); "
                               "the approach leg would drive an unverified direction", now)
                else:
                    err = wrap180(self.heading.setpoint - s.heading)
                    self.log(f"turn timeout, heading error {err:.1f} deg; continuing "
                             "(turn_fail_policy = continue)")
                    self._enter("APPROACH", now)
            return

        if self.state == "APPROACH":
            # dead-reckoned return to the zone; steer onto ball bearings if we have eyes
            self._poll_perception()
            self.fwd = t.leg2_power
            self._steer_to_ball(s)
            if elapsed >= t.leg2_s:
                self._enter("SEARCH", now)
            return

        if self.state == "SEARCH":
            self._poll_perception()
            self._steer_to_ball(s)
            ball = self.perception.latest("ball") if self.perception is not None else None
            if ball is not None and ball.range_m <= t.grasp_range_m:
                self.log(f"ball reacquired at {ball.range_m:.2f} m, bearing {ball.bearing_deg:+.0f} deg")
                self._enter("GRASP", now)
                return
            if self.perception is not None:
                # ball in view but out of grasp range: creep toward it -
                # a stationary vehicle never closes the last metres
                self.fwd = 0.25 if ball is not None else 0.0
                if elapsed > t.reacquire_timeout_s:
                    self.abort("could not reacquire the dropped ball in time", now)
                return
            # no eyes: dead-reckoned rehearsal leg instead
            self.fwd = t.leg1_power
            if elapsed >= t.leg1_s:
                self._enter("GRASP", now)
            return

        if self.state == "GRASP":
            if self.manipulator is None:
                if elapsed >= 2.0:
                    self.log("GRASP: no gripper attached (rehearsal) - continuing to HOLD")
                    self._enter("HOLD", now)
                return
            if self.grasp_ok:
                self._enter("HOLD", now)
                return
            if (self._last_grasp_t is None or now - self._last_grasp_t >= 2.0) \
                    and self._grasp_tries < max(1, int(t.grasp_retries)):
                self._grasp_tries += 1
                self._last_grasp_t = now
                self.grasp_ok = bool(self.manipulator.close())
                self.log(f"GRASP: close attempt {self._grasp_tries}/{t.grasp_retries} -> "
                         + ("grip confirmed" if self.grasp_ok else "no grip confirmation"))
                if not self.grasp_ok and self._grasp_tries >= t.grasp_retries:
                    self.abort("manipulator never confirmed a grip on the ball", now)
            return

        if self.state == "HOLD":
            # rulebook: hold the ball until the attempt ends. keep gripping,
            # hold position, then end the run (DONE disarms; it floats up).
            if self.manipulator is not None and elapsed >= 1.0 and not self._held_logged:
                self.manipulator.hold()
                self._held_logged = True
            if elapsed >= t.hold_s:
                self._enter("DONE", now)
                self.log("ball held to the end of the attempt; disarming (vehicle floats up)")
                self.v.disarm()
            return

    def _steer_to_ball(self, s) -> None:
        """Nudge the heading setpoint toward a fresh ball bearing, if we have eyes."""
        if self.perception is None or self.fwd <= 0:
            return
        self.steer_to_bearing(s, self.perception.latest("ball"))
