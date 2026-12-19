"""Navigation: supervision of the timed forward legs with the localisation
estimate, plus the gate-crossing check the rulebook scoring actually needs.

The missions still DRIVE with timed legs (that is all the vehicle can do
without position feedback), but when nav.enabled is true every forward leg is
supervised:

* the position estimate is updated each tick and aborted when it gets too
  uncertain (nav.max_position_sigma_m) - an estimate that has drifted for
  20+ m is not navigation, it is a guess, and continuing on a guess is how
  vehicles end up in walls;
* aborted when the cross-track estimate leaves the allowed corridor
  (nav.gate_max_offset_m) - e.g. a sideways current walking the vehicle off
  the line while the heading PID happily holds the compass;
* aborted when the safety geofence is left (safety.geofence_radius_m > 0);
* the qualification run and task 2 VERIFY the gate crossing at the end of
  the first forward leg: the estimate must be past nav.gate_x_m and inside
  nav.gate_halfwidth_m of the centre, or the run stops instead of scoring
  "timed movement" that may never have passed through the gate.

With nav.enabled = false (the default) everything here is skipped and the
missions behave exactly like the pure timed versions.
"""
from __future__ import annotations

from .config import Config
from .localisation import DeadReckoning


class Navigator:
    def __init__(self, cfg: Config, speed_source=None, log=print):
        self.cfg = cfg
        self.enabled = bool(cfg.nav.enabled)
        self.loc = DeadReckoning(cfg.nav, speed_source=speed_source, log=log)
        self.gate_verified = False
        self.started = False
        # straight-line cross-track supervision (a current walking the vehicle
        # off the leg). Missions that manoeuvre by design (task 4's flare
        # search) turn this off; uncertainty + geofence stay on.
        self.track_guard = True

    def start(self, heading_deg: float, now: float | None = None) -> None:
        """Anchor the estimate at the start point, facing the given heading."""
        self.loc.reset(heading_deg, now=now)
        self.gate_verified = False
        self.started = True

    def update(self, dt: float, heading_deg: float, fwd: float, lateral: float = 0.0,
               now: float | None = None) -> list:
        """Advance the estimate one tick; returns a list of fault strings."""
        if not self.enabled or not self.started:
            return []
        self.loc.update(dt, heading_deg, fwd, lateral, now=now)
        faults = []
        if self.loc.sigma() > self.cfg.nav.max_position_sigma_m:
            faults.append(f"position estimate too uncertain (sigma {self.loc.sigma():.2f} m, "
                          "no fix source on board)")
        if self.track_guard and abs(self.loc.cross_track_m()) > self.cfg.nav.gate_max_offset_m:
            faults.append(f"off track by {abs(self.loc.cross_track_m()):.2f} m "
                          f"(allowed {self.cfg.nav.gate_max_offset_m:.2f} m)")
        r = self.cfg.safety.geofence_radius_m
        if r > 0 and self.loc.distance_from_start() > r:
            faults.append(f"outside geofence ({self.loc.distance_from_start():.1f} m > {r:.1f} m)")
        return faults

    def check_gate(self) -> str | None:
        """Verify the estimated position says the gate was passed. None = ok.

        Called once at the end of the first forward leg. A FAIL here means the
        vehicle can only claim 'drove forward for a while', not 'navigated
        through the gate'."""
        if not self.enabled or not self.started:
            return None
        loc = self.loc
        if loc.x < self.cfg.nav.gate_x_m:
            return (f"gate crossing NOT verified: estimated {loc.x:.1f} m of "
                    f"{self.cfg.nav.gate_x_m:.1f} m out (sigma {loc.sigma():.2f} m)")
        if abs(loc.y) > self.cfg.nav.gate_halfwidth_m:
            return (f"gate crossing NOT verified: {abs(loc.y):.2f} m off the gate centre, "
                    f"gate half width {self.cfg.nav.gate_halfwidth_m:.2f} m")
        self.gate_verified = True
        return None
