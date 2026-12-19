# Interfaces

The contracts the missions consume, and how to attach real hardware. The rule
across the repo: **an interface may be a stub, but a stub must fail loudly**
(`NotImplementedError` with a pointer here) — never silently pretend to work.

## Perception (`auv/perception.py`)

```python
class PerceptionSource(ABC):
    def poll(self, dt: float, pose=None) -> None: ...   # one tick; pose = (x, y, heading_deg)
    def latest(self, kind: str) -> Detection | None: ...
    def healthy(self) -> bool: ...
```

* `Detection(kind, bearing_deg, range_m, confidence, t)`; bearing is
  **vehicle-relative** (+ = starboard), so missions steer with the heading
  loop they already have.
* `kind`: `"ball"`, `"drum_blue"`, `"drum_red"`, `"pinger"`,
  `"flare_red"` / `"flare_yellow"` / `"flare_blue"`, `"gate_post"`.
* `pose` comes from the localisation estimate (world frame: x along the base
  heading at arming). Feed fresh poses every tick or bearings drift.
* Implemented: `SimulatedPerception` (simulator truth + noise + max range),
  and since v3.1 the real camera — `auv/vision.py VisionSource` (threaded
  capture + trained YOLO or the HSV colour fallback + bearing/range
  geometry). `MultiSource` chains several sources (camera + hydrophone).
* Stubs (raise on use): `HydrophonePinger`.

The camera is DONE as an interface: train it on your own photos
(`tools/capture_dataset.py` -> `tools/label_dataset.py` ->
`tools/train_vision.py` -> `models/vision.pt`), enable `[vision]`, bench it
with `tools/check_camera.py`. Class names must be the known kinds. Bearing
comes from the pixel x-offset against `vision.fov_h_deg`; range from the box
height against real object sizes in config.toml. Return `healthy() = False`
when the stream dies so missions fall back to timed legs instead of chasing
stale bearings — `VisionSource` does this by expiring detections.

To add a hydrophone: band-pass around 45 kHz, cross-correlate channels for
the arrival-time difference → bearing. A single pinger gives NO range:
report `range_m` large and let task 2 home on bearing only.

Attach point: `Task2Mission(..., perception=src)` / `Task3Mission(...,
perception=src)` / `Task4Mission(..., perception=src)`; `run_task4.py --sim`
shows the wiring end to end.

## Localisation / speed source (`auv/localisation.py`)

```python
loc = DeadReckoning(cfg.nav, speed_source=lambda: mps_or_none)
loc.update(dt, heading_deg, fwd_cmd, lateral_cmd)
loc.apply_fix(x, y, sigma_fix)      # pull toward an external position fix
loc.x, loc.y, loc.sigma(), loc.cross_track_m(), loc.distance_from_start()
```

* Default (no speed source): speed proxy from commanded thrust — an *intent
  estimate*. Sigma grows with distance; the navigator aborts when it is too
  uncertain. This is deliberately honest: without sensing, the estimate is a
  guess that degrades.
* `speed_source`: any callable returning measured speed-over-ground (m/s ≥ 0)
  or None. A DVL / bottom-tracking sonar drops in here and immediately
  closes the current blind spot (see tests/test_faults.py).
* `apply_fix`: vision pose, USBL, whatever arrives later — weighted by
  relative uncertainty, sigma only shrinks.

## Manipulator (`auv/manipulator.py`)

```python
class BaseManipulator(ABC):
    def close(self) -> bool: ...    # True ONLY on confirmed grip
    def hold(self) -> None: ...
    def release(self) -> None: ...
```

Same rule as the dropper: *command sent ≠ action happened*. A real gripper
must confirm (limit switch, current signature, camera check) or return False.
`SimManipulator` exists for tests; `NotImplementedManipulator` raises with a
pointer here. Attach point: `Task3Mission(..., manipulator=...)`.

## Dropper (`auv/dropper.py`)

`fire()` returns `DropStatus(commanded, actuator_ack, physical)`:

* `commanded` — the release command was sent.
* `actuator_ack` — autopilot accepted (COMMAND_ACK) + servo at the release
  PWM (SERVO_OUTPUT_RAW), or gpio read-back ON. `None` = not observable on
  this vehicle, never treat as success.
* `physical` — the ball actually left: needs a release limit switch
  (`[dropper] feedback_pin`). `None` without one.

Missions log the chain and warn on `actuator_ack = False`; they do not abort
on a missing confirmation (with no sensor hardware an abort would just mean
no ball). If you build a release switch, wire it and set the pin — the
reporting is already in place.

## Ground station extension points

Buttons are data (`station_core.DEFAULT_BUTTONS` + settings tab JSON) and are
the `/api/run` allowlist — a new diagnostic is a button, not a code change.
The telemetry udp json (`auv/telemetry.py`) is the contract between any run
and any station.
