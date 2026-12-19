"""Localisation: where the vehicle thinks it is, and how sure it is.

There is NO position sensor on this vehicle yet (no DVL, no camera pose, no
USBL). So the best available estimate is dead reckoning: integrate the
compass heading with a speed model anchored at the start point, and be
HONEST about how fast that estimate rots.

* Without a speed sensor (the default) the speed is a proxy from commanded
  thrust (nav.speed_fwd_mps at full power). Current, thruster asymmetry and
  pool turbulence all end up as position error, so every metre travelled
  grows sigma: sigma = sqrt(sigma0^2 + (drift_frac * path)^2).
* If a speed-over-ground source exists (function returning m/s >= 0, or
  None), pass it in: the estimate then follows the measured speed instead of
  the thrust guess.
* apply_fix() lets a future DVL / vision pose pull the estimate back and
  shrink sigma. Until one exists, fixes never arrive - the estimate only
  ever gets worse, which is exactly why the nav layer treats it as a SAFETY
  input (abort on too much drift), not a ground truth.

World frame: x = the base heading at arming (the direction the vehicle first
faced), y = to starboard, both in metres from the start point. Depth is not
tracked here - it has its own closed loop.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

from .config import NavCfg


@dataclass
class Pose:
    x: float          # m, along the base heading from the start point
    y: float          # m, to starboard of the start line
    heading: float    # deg, last compass heading fed in
    t: float          # time of the update


class DeadReckoning:
    def __init__(self, cfg: NavCfg, speed_source=None, log=print):
        self.cfg = cfg
        self.speed_source = speed_source   # () -> m/s | None, measured over ground
        self.log = log
        self.base_heading = 0.0
        self.x = self.y = 0.0
        self.path = 0.0                    # total distance travelled, m
        self.t = 0.0
        self._sigma0 = 0.10                # m, just for placement error at the start

    def reset(self, heading_deg: float, now: float | None = None) -> None:
        self.base_heading = heading_deg
        self.x = self.y = self.path = 0.0
        self.t = now if now is not None else time.monotonic()

    def update(self, dt: float, heading_deg: float, fwd: float, lateral: float = 0.0,
               now: float | None = None) -> None:
        """One tick: advance the estimate along the compass heading.

        fwd / lateral are the commanded (or measured) thrust fractions in the
        body frame; speed comes from the speed source when one exists, else
        from the thrust proxy."""
        speed_fwd = self.speed_source() if self.speed_source is not None else None
        if speed_fwd is None:
            speed_fwd = fwd * self.cfg.speed_fwd_mps
        speed_fwd = max(0.0, speed_fwd)
        speed_lat = lateral * self.cfg.speed_lat_mps
        # body frame -> world frame (x along base heading, y to starboard)
        theta = math.radians(heading_deg - self.base_heading)
        dx = (speed_fwd * math.cos(theta) - speed_lat * math.sin(theta)) * dt
        dy = (speed_fwd * math.sin(theta) + speed_lat * math.cos(theta)) * dt
        self.x += dx
        self.y += dy
        self.path += math.hypot(dx, dy)
        self.t = now if now is not None else time.monotonic()
        self._heading = heading_deg

    def apply_fix(self, x: float, y: float, sigma_fix: float) -> None:
        """Pull the estimate toward an external fix (vision pose, DVL, USBL).

        The fix is weighted by relative uncertainty: a good fix moves us most.
        sigma never grows from a fix."""
        w = sigma_fix ** 2 / (sigma_fix ** 2 + max(self.sigma(), 1e-6) ** 2)
        w = min(max(w, 0.05), 0.95)
        self.x += w * (x - self.x)
        self.y += w * (y - self.y)
        self.path *= (1.0 - w)      # a fix resets part of the accumulated drift
        self.log(f"localisation: fix accepted ({x:+.2f}, {y:+.2f}) m, sigma now {self.sigma():.2f} m")

    def sigma(self) -> float:
        """1-sigma position uncertainty, m. Only grows without fixes."""
        return math.hypot(self._sigma0, self.cfg.drift_frac * self.path)

    def pose(self) -> Pose:
        return Pose(x=self.x, y=self.y, heading=getattr(self, "_heading", self.base_heading), t=self.t)

    def cross_track_m(self) -> float:
        """Lateral distance from the straight start line (the x axis)."""
        return self.y

    def distance_from_start(self) -> float:
        return math.hypot(self.x, self.y)
