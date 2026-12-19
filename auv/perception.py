"""Perception interfaces: what the missions can "see".

HONEST STATUS: the only implemented source is SimulatedPerception (driven by
the simulator's ground truth). The camera and hydrophone hardware does not
exist on this vehicle yet; the classes below define the exact interfaces the
missions already consume, so bolting on a real sensor is one class, not a
mission rewrite. See docs/INTERFACES.md for how to implement them.

Every source reports Detection objects:
    kind        "ball" (the team's dropped ball), "drum_blue", "drum_red",
                "pinger" (the drum carrying the 45 kHz pinger),
                "flare_red" / "flare_yellow" / "flare_blue",
                "gate_post" (red = port, green = starboard)
    bearing_deg relative to the vehicle nose (+ = to starboard)
    range_m     best-effort distance estimate (may be sigma-heavy)
    confidence  0..1

bearings are vehicle-relative on purpose: missions steer with the heading
loop they already have, and a relative bearing needs no extra calibration.
"""
from __future__ import annotations

import math
import random
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class Detection:
    kind: str
    bearing_deg: float        # relative to the nose, + = starboard
    range_m: float
    confidence: float = 1.0
    t: float = 0.0            # set by the source


class PerceptionSource(ABC):
    """Anything the missions can ask 'what do you see?'."""

    @abstractmethod
    def poll(self, dt: float, pose=None) -> None:
        """One tick. `pose` = (x, y, heading_deg) in the localisation frame, if known."""

    @abstractmethod
    def latest(self, kind: str) -> Detection | None:
        """Most recent Detection of this kind, or None if not in view."""

    @abstractmethod
    def healthy(self) -> bool:
        """False = the sensor is not answering; missions must fall back safely."""


class SimulatedPerception(PerceptionSource):
    """Truth from the simulator, with noise and a max viewing range.

    targets: {kind: (dx, dy)} world-frame offsets from the start point (the
    localisation frame). A target is "seen" when inside max_range_m; bearing
    and range get gaussian noise so missions cannot rely on exact numbers.
    """

    def __init__(self, targets: dict, max_range_m: float = 6.0, bearing_noise_deg: float = 4.0,
                 range_noise_m: float = 0.25, seed: int = 1):
        self.targets = dict(targets)
        self.max_range_m = float(max_range_m)
        self.bearing_noise = bearing_noise_deg
        self.range_noise = range_noise_m
        self.rng = random.Random(seed)
        self._seen: dict[str, Detection] = {}
        self._pose = (0.0, 0.0, 0.0)

    def poll(self, dt: float, pose=None) -> None:
        if pose is not None:
            self._pose = pose
        x, y, heading = self._pose
        for kind, (tx, ty) in self.targets.items():
            dx, dy = tx - x, ty - y
            rng_m = math.hypot(dx, dy)
            if rng_m > self.max_range_m:
                self._seen.pop(kind, None)
                continue
            # world angle -> vehicle-relative bearing
            world_bearing = math.degrees(math.atan2(dy, dx))
            rel = world_bearing - heading
            self._seen[kind] = Detection(
                kind=kind,
                bearing_deg=(rel + self.rng.gauss(0, self.bearing_noise) + 180) % 360 - 180,
                range_m=max(0.1, rng_m + self.rng.gauss(0, self.range_noise)),
                confidence=1.0,
                t=0.0)

    def latest(self, kind: str) -> Detection | None:
        return self._seen.get(kind)

    def healthy(self) -> bool:
        return True


class MultiSource(PerceptionSource):
    """Several sources at once (e.g. camera vision + a hydrophone): poll them
    all, and for latest() return the first source that currently sees the
    kind, in the order the sources were given. healthy() only when ALL of
    them answer - a dead camera must not hide behind a working pinger."""

    def __init__(self, sources):
        self.sources = [s for s in sources if s is not None]

    def poll(self, dt: float, pose=None) -> None:
        for s in self.sources:
            s.poll(dt, pose=pose)

    def latest(self, kind: str) -> Detection | None:
        for s in self.sources:
            det = s.latest(kind)
            if det is not None:
                return det
        return None

    def healthy(self) -> bool:
        return bool(self.sources) and all(s.healthy() for s in self.sources)


# ---------------------------------------------------------------------------
# Hardware sources: INTERFACES ONLY. They raise NotImplementedError so nobody
# mistakes them for working code; subclass them when the hardware exists.
# ---------------------------------------------------------------------------

class CameraPerception(PerceptionSource):
    """Down/forward camera: drums, the dropped ball, coloured flares, gate posts.

    IMPLEMENTED in auv/vision.py (VisionSource): threaded capture + a trained
    YOLO model or the HSV colour fallback, pixel box -> bearing/range from the
    configured FOV and real object sizes. This stub stays as the interface
    documentation; missions accept any PerceptionSource, so swapping sources
    never touches mission code."""

    def poll(self, dt: float, pose=None) -> None:
        raise NotImplementedError("use auv/vision.py VisionSource instead")

    def latest(self, kind: str) -> Detection | None:
        raise NotImplementedError("no camera on this vehicle yet; see docs/INTERFACES.md")

    def healthy(self) -> bool:
        return False


class HydrophonePinger(PerceptionSource):
    """45 kHz pinger bearing from a hydrophone array (Task 2's 50-pt drum).

    Implementation sketch: sample the array, band-pass around 45 kHz, cross
    correlate between channels for the arrival-time difference -> bearing.
    Range is NOT obtainable from a single pinger: report range_m = NaN-ish
    large value and let the mission home on bearing only."""

    def poll(self, dt: float, pose=None) -> None:
        raise NotImplementedError("no hydrophone on this vehicle yet; see docs/INTERFACES.md")

    def latest(self, kind: str) -> Detection | None:
        raise NotImplementedError("no hydrophone on this vehicle yet; see docs/INTERFACES.md")

    def healthy(self) -> bool:
        return False
