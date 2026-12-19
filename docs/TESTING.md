# Testing: what is proven, what is not

The audit's core criticism — "passing the simulator is not proof that the
physical vehicle will complete the mission" — is correct, and this document
is the honest map of what each level of testing can and cannot show.

## The ladder

| Level | What it proves | Status |
|---|---|---|
| 1. Unit tests (`make test`) | Controllers converge; state machines order correctly; safety paths fire (mode change, link loss, kill file, geofence, turn failure); config validation; dropper confirmation chain; ground-station auth/CSRF/allowlist; host-key pinning | **Running** — 175 tests (vision, run_all, config inheritance, GS button sync included), CI on 3.9–3.12 |
| 2. Fault injection (`tests/test_faults.py`) | The system FAILS the way we claim: currents, sensor noise/bias, thruster asymmetry, comm drop-out, stuck dropper; documents the current blind spot and that a speed sensor closes it | **Running in CI** |
| 3. MAVLink loopback (`make loopback`) | The real `MavVehicle` protocol code against a fake ArduSub over UDP: depth modes, arm/disarm, mode setting, dropper ack chain | **Running in CI** |
| 4. Simulator missions (`make sim sim-task2 sim-task3 sim-task4`) | Whole missions end-to-end, including with adversary knobs | **Running in CI** |
| 5. ArduSub SITL | The real autopilot stack: mode changes, failsafe behaviour, parameter effects | **Not built yet** — candidate next step; the loopback harness (fake ArduSub) is 80 % of the plumbing |
| 6. Hardware-in-the-loop | Real Pixhawk + real Bar30, simulated environment | **Not built yet** |
| 7. Supervised pool validation | The only thing that proves anything about the actual vehicle | **Pending** — the preflight checklist (`tools/preflight.py --hardware`) exists precisely for this |

## What CI green does NOT mean

* It does not mean the vehicle can dive, hold depth in a real pool, or
  survive real currents. Every gain in `config.toml` is a simulator value
  (marked GUESS).
* It does not mean the missions score: the gate verification depends on
  speed numbers measured in water; perception is simulated.
* It does not mean the ground station is secure against a determined
  attacker on the same wifi — it means the audit's P0 findings (unauth
  access, arbitrary shell, accepting any host key) are fixed and regression-
  tested. Put it behind a wifi you control, prefer `--tls-cert/--tls-key`.

## Pool session protocol (when hardware time comes)

1. `python3 tools/preflight.py --hardware` — all checks pass, including the
   ArduSub failsafe parameter verification (FS_PILOT_INPUT not disabled, the
   pilot-input timeout small).
2. `make bench TEST=depth` then `TEST=heading` — tune one axis at a time.
3. Measure the actual ground speed at the mission's forward power; put it in
   `nav.speed_fwd_mps`. Only then does `nav.enabled = true` mean anything.
4. Short legs first (`forward1_s = forward2_s = 3`), then lengthen.
5. After every run: `python3 tools/plot_log.py --summary` and look at the
   tracking rms before changing any gain.
6. Rehearse aborts on purpose: kill file mid-run, lost link (unplug usb),
   unexpected mode change (flip modes from QGC). The fault-injection tests
   predict what should happen — check reality agrees.

## Vision model protocol (train it on YOUR pool)

The detector is only as good as the photos it trained on. The loop:

1. `python3 tools/check_camera.py --save frame.png` — confirm the camera
   opens underwater and note the tint (this decides the HSV fallback ranges,
   not the trained model).
2. `python3 tools/capture_dataset.py --count 80 --tag gate` (and more runs
   with `--tag drum`, `--tag flare`) — varied angles, distances, lighting;
   the pi captures headlessly, no window needed.
3. Copy `dataset/` to a laptop, `python3 tools/label_dataset.py --dir
   dataset` — drag a box per object, class key 1–8, space to save. Class
   order is fixed (`auv/vision.py KINDS`), `classes.txt` records it.
4. On the training machine (`pip install ultralytics`; GPU is minutes for
   yolov8n on a few hundred images, CPU works but is slow):
   `python3 tools/train_vision.py --epochs 80`, then
   `python3 tools/train_vision.py --check` and eyeball the val detections.
5. Copy `models/vision.pt` to the pi, set `[vision] enabled = true`
   (+ measured `fov_h_deg` and object sizes), `python3 tools/check_camera.py`
   at the pool: bearing signs (+ = starboard) and ranges must be sane before
   a run steers on them.
6. Re-train whenever the venue changes: water tint, lighting and the actual
   gate all shift the domain. A model from the practice pool has no
   obligation to work in the competition pool.

`[vision] enabled = false` (the default) keeps every mission on its timed
legs — vision is an assist layer, never a dependency for a run to complete.

## Regression discipline

* Every safety fix lands in `BaseMission`/`auv/supervisor.py` with a test
  that fails without it (see the git history — one commit per fix, each
  green).
* The simulator keeps a deterministic mode (all `[sim]` knobs 0) so CI never
  flakes; adversary runs use seeds and live in `tests/test_faults.py`.
* The ground-station security layer is tested at the HTTP level (401/403
  paths, CSRF, origin, roles, allowlist) so it cannot be refactored away
  silently.
