"""SAUVC 2027 Task 4: Communication & Localisation (20 pts/flare, +60 in order).

Rulebook: three coloured flares (red / yellow / blue, 80 cm tall) stand
somewhere in the arena. After Navigation the judge announces the required
bump order (e.g. "R-Y-B"); the team may relay it to the vehicle over allowed
untethered comms. The vehicle must find each flare and bump it, in order.

    COUNTDOWN -> ARM -> DESCEND -> TRANSIT -> (SCAN -> BUMP) x len(order) -> DONE
                  any safety fault -----------------------------------------> ABORT

* TRANSIT   dead-reckoned entry into the arena (transit_s / transit_power).
* SCAN      find the next flare in the order. With a perception source
  (auv/perception.py) the vehicle steers onto fresh detections and creeps
  forward until the flare is inside bump_range_m; without one this is a
  REHEARSAL: the flare is assumed to be straight ahead after a fixed pause.
  A flare not found within scan_timeout_s ends the run.
* BUMP      a short forward pulse (bump_power_s), then settle_s before the
  next flare.

EXPERIMENTAL: the camera that classifies coloured flares does not exist yet
(the interface is ready, docs/INTERFACES.md). Without a perception source
this module rehearses the sequence only - it is NOT a scoring implementation.
"""
from __future__ import annotations

from .mission import BaseMission

FLARE_KINDS = {"R": "flare_red", "Y": "flare_yellow", "B": "flare_blue"}


class Task4Mission(BaseMission):
    @property
    def mission_timeout_s(self) -> float:
        return self.cfg.task4.mission_timeout_s

    def __init__(self, cfg, vehicle, perception=None, log=print, csv_path: str | None = None):
        super().__init__(cfg, vehicle, log=log, csv_path=csv_path, perception=perception)
        # the flare search manoeuvres on purpose: no straight-line guard,
        # but uncertainty + geofence supervision stay active
        self.nav.track_guard = False
        self.order = [c for c in cfg.task4.bump_order.upper() if c in FLARE_KINDS]
        self.bumped = []              # letters, in the order they were bumped
        self._scan_started = None
        self._bumped_logged = False

    def on_go(self, now: float) -> None:
        t = self.cfg.task4
        self.log(f"task4 plan (communication & localisation): dive {t.transit_depth_m} m, "
                 f"fwd {t.transit_s}s into the arena, then bump flares in the order "
                 f"{'-'.join(self.order)} (20 pts each, +60 if the full order matches)")
        if self.perception is None:
            self.log("REHEARSAL MODE (no camera/perception): flares are assumed to be "
                     "straight ahead - the sequence is rehearsed, nothing is found. "
                     "Not a scoring attempt.")

    def on_armed(self, now: float) -> None:
        t = self.cfg.task4
        self.depth.target = t.transit_depth_m
        self.log(f"armed. base heading {self.v.state.heading:.1f} deg, depth {t.transit_depth_m:.2f} m")

    def _run_state(self, elapsed: float, now: float, dt: float) -> None:
        t, s = self.cfg.task4, self.v.state

        if self.state == "DESCEND":
            if self.depth.at_depth(s.depth):
                self.settle_since = self.settle_since or now
                if now - self.settle_since >= self.cfg.depth.settle_s:
                    self._enter("TRANSIT", now)
            else:
                self.settle_since = None
            if elapsed > self.cfg.mission.descend_timeout_s:
                self.abort("did not reach search depth in time", now)
            return

        if self.state == "TRANSIT":
            self.fwd = t.transit_power
            if elapsed >= t.transit_s:
                self.log("arena entered; starting the bump sequence")
                self._enter("SCAN", now)
            return

        if self.state == "SCAN":
            self._poll_perception()
            letter = self.order[0]
            det = self.perception.latest(FLARE_KINDS[letter]) if self.perception else None
            if det is not None:
                self.steer_to_bearing(s, det)
                if det.range_m <= t.bump_range_m:
                    self.log(f"flare {letter} in bumping range ({det.range_m:.2f} m, "
                             f"bearing {det.bearing_deg:+.0f} deg)")
                    self._enter("BUMP", now)
                    return
            elif self.perception is None:
                # rehearsal: assume it is straight ahead after a short pause
                if elapsed >= 2.0:
                    self.log(f"rehearsal: flare {letter} assumed found")
                    self._enter("BUMP", now)
                    return
            # not in bumping range yet (visible or not): creep forward and look.
            # searching means MOVING - a stationary vehicle never finds anything.
            self.fwd = 0.25
            if elapsed > t.scan_timeout_s:
                self.abort(f"could not find flare {letter} within scan_timeout_s "
                           "(camera/perception missing or blind)", now)
            return

        if self.state == "BUMP":
            if not self._bumped_logged:
                self._bumped_logged = True
                self.fwd = 1.0           # the bump itself: one firm pulse
            if elapsed >= t.bump_power_s:
                self.bumped.append(self.order.pop(0))
                self.log(f"bumped flare {self.bumped[-1]} ({len(self.bumped)}/{len(self.bumped) + len(self.order)} done)")
                self._bumped_logged = False
                self.fwd = 0.0
                if not self.order:
                    self._enter("DONE", now)
                    self.log(f"sequence complete: {'-'.join(self.bumped)}; disarming")
                    self.v.disarm()
                else:
                    self._enter("SETTLE", now)
            return

        if self.state == "SETTLE":
            # pause so the camera settles and the flare stops moving
            if elapsed >= t.settle_s:
                self._enter("SCAN", now)
            return
