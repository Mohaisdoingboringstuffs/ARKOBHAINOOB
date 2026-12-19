# Changelog

## v3.2 - 2026-12-19 (no web password + efficiency pass)

### Ground station: the web password is gone
* The single credential is now the pi's own ssh login (typed in the header,
  sent only to the pi, never saved). The page itself is open; every button is
  inert until Connect succeeds over ssh - the pi is the gate, because that
  password had to be used anyway.
* Removed: `--password` / `GS_PASSWORD` / `.gs_token` / `--viewer-password`
  and the whole login overlay + logout flow (`auth.js` is now a ~20-line CSRF
  bootstrap). `/api/login` and `/api/logout` no longer exist.
* Kept (invisible, no password involved): every visitor gets an anonymous
  session whose CSRF token must accompany every POST, with a same-origin
  check (a hostile page on ANOTHER site still cannot drive the sub from ur
  browser); the `/api/run` allowlist; ssh host-key pinning; optional https.

### Efficiency / dedup pass
* `auv/run_common.py` (new): the operator-run scaffolding all four runners
  repeated (logger, vehicle builder, kill-file check, AUTO/interactive
  surface start, GO prompt, signal wiring) now exists once - an operator-flow
  fix lands in every runner at once. The runners shrank to 139-150 lines each
  and keep only their mission-specific parts.
* `auv/vision.py` HsvDetector: the HSV mask, morphology kernel and range
  bound arrays are allocated once per frame size instead of per frame per
  colour (the detector runs ~10x/s on the pi's cpu).
* Verified after the pass: all 4 sim runs, the full `run_all.py --sim` day
  (4/4 DONE), the vision smoke test, and the 175-test suite.

## v3.1 - 2026-12-19 (computer vision + full unattended autonomy)

Everything here is offline-tested (177 tests, `make test`, all four missions
plus the whole `run_all.py` day verified end to end in the simulator).
Hardware status is unchanged: nothing has touched water yet.

### Computer vision (`auv/vision.py`, new)
* Threaded camera source: picamera2 first, then OpenCV V4L2; the control loop
  never waits on the camera. Detections are smoothed and expire when an
  object leaves the frame, so "gate posts gone" is information, not a stale
  guess.
* Two detectors behind one interface: a trained YOLO model
  (`models/vision.pt`, class names = the known object kinds) and an HSV
  colour fallback (`[vision] hsv_color_map`) that honestly reports it cannot
  tell two red objects apart. No camera / no model = missions fall back to
  their timed legs unchanged.
* Geometry: bearing from the pixel offset against `vision.fov_h_deg`, range
  from box height against real object sizes (gate post 0.6 m, drum 0.6 m,
  flare 0.8 m, ball 4 cm) — both configurable, both only as honest as the
  numbers you measure in the pool.
* Training loop tools: `tools/capture_dataset.py` (auto-captures to
  `dataset/images/`), `tools/label_dataset.py` (drag-a-box YOLO labeller),
  `tools/train_vision.py` (split + data.yaml + YOLO training -> best weights
  copied to `models/vision.pt` + `--check`), `tools/check_camera.py` (bench
  detections, nothing arms). `ultralytics` is a training-machine dependency
  only; the pi just loads the .pt file.

### Full autonomy
* `run_all.py`: every task in `[autonomy] order` (config.toml) on one
  vehicle link — wait for the surface, zero depth by itself, countdown, run,
  disarm, next task. An aborted task is logged and (continue_on_abort =
  true) the rest still run; a vehicle that never surfaces between tasks
  stops the sequence instead of re-zeroing depth mid-water. Built for
  ssh + tmux + dropped wifi: nothing is typed after launch.
* `run_mission.py` / `run_task2.py` / `run_task3.py` / `run_task4.py` gained
  `--auto` (unattended zero-depth + GO). The old interactive runners are
  kept byte-identical as `backup_run_mission.py` / `backup_run_task2.py` /
  `backup_run_task3.py` / `backup_run_task4.py`.
* Config inheritance: `auv.config.load(path, base=...)` — task2.toml /
  task3.toml override per key, everything they do not set (including
  `[vision]` and `[autonomy]`) is inherited from config.toml. New sections
  `[vision]` and `[autonomy]` with full validation.

### Missions use the camera
* Qualification + task 2 first legs: `_steer_gate()` centres the heading
  between BOTH visible gate posts (one post alone cannot say which side of
  the gate we are on), low-pass filtered and step-capped so noisy bearings
  cannot walk the setpoint around. Timed leg lengths unchanged.
* Task 2 LEG2/SETTLE: steers onto a visible drum when no pinger bearing
  exists (`vision.steer_drum`).
* Task 3: SEARCH now polls its perception source (it never did — `latest()`
  could not refresh) and creeps forward when the ball is visible but beyond
  grasp range (a stationary vehicle never closes the last metres).
* Task 3 geometry fix: the vehicle backs out of the zone FACING it, so
  `task3.turn_deg` defaults to 0 (was 180 — the turn + forward APPROACH used
  to drive away from the zone). Set 180 only for an away-facing deployment.
* `MultiSource` (perception.py): camera + hydrophone in one source; healthy()
  only when all children answer.

### Ground station
* New big button: **start ALL missions (full auto)** (`run_all.py` in tmux);
  the four mission buttons start the `--auto` runners; the interactive
  backup runner gets its own buttons (ENTER / GO still allowlisted for it).
  `kill tmux` now also kills run_all.py and run_task4.py (it previously
  missed task 4). A test pins index.html's TPL commands to the
  PAGE_RUN_ALLOWLIST so they cannot drift apart.

### Tests / CI
* 177 tests (was 145): vision detector/geometry/expiry/YOLO-adapter,
  run_all planning + surfaced-wait, config inheritance + new-section
  validation, ground-station button sync. CI compiles the new runners and
  runs the full `run_all.py --sim` day.

## v3.0 - 2026-12-19 (audit fixes: security, autonomy, honest missions)

This release answers an external audit point by point. Every item below is
offline-tested (145 tests, `make test`); **nothing here has touched water
yet** — hardware-untested status is now labelled explicitly, see the README's
*Status* section and docs/TESTING.md.

### P0: web ground station security
* Login required for every endpoint (password or auto-generated token, printed
  + pinned to `ground_station/.gs_token` 0600). Session cookie HttpOnly +
  SameSite=Strict; per-session CSRF token; Origin check; login rate limit
  (5 per 5 min, correct password included during lockout).
* Two roles: operator (everything) and optional read-only viewer
  (`--viewer-password` / `GS_VIEWER_PASSWORD`).
* `/api/run` restricted to an allowlist (dashboard's own buttons +
  user-configured buttons). The free-text command box is gone; the thruster
  tab's dynamically-built strings moved to a validated `/api/thruster/test`
  endpoint; pixhawk param NAME/VALUE are regex-checked before they reach a
  shell line.
* SSH host keys: `AutoAddPolicy()` (accept anything) replaced by trust-on-
  first-use pinning to `ground_station/known_hosts` with the fingerprint
  logged, or full rejection with `strict_hostkey = true`.
* Optional HTTPS via `--tls-cert/--tls-key`.

### P1: autonomy + safety
* **Localisation layer** (`auv/localisation.py`): honest dead-reckoning
  estimate with growing uncertainty, optional speed-over-ground source,
  `apply_fix()` hook for a future DVL/vision pose. No position sensor exists
  on the vehicle — the estimate is a safety input, not ground truth.
* **Navigation supervision** (`auv/navigation.py`): when `[nav] enabled`,
  forward legs are aborted on cross-track drift (a current can walk the
  vehicle off the line while the heading PID holds), on too much estimate
  uncertainty, and on leaving the `[safety] geofence_radius_m`. The
  qualification run and task 2 VERIFY the gate crossing from the position
  estimate before turning — timed movement no longer silently counts as
  navigation.
* **Independent safety supervisor** (`auv/supervisor.py`): its own daemon
  thread re-derives the vehicle-level safety rules and can force-disarm when
  the mission loop is stuck. Missions no longer are the only safety net.
* **Active mode watch**: after arming, an unexpected ArduSub mode change
  aborts the run (`strict_mode_watch`).
* **Failed turns are no longer casual**: turn timeout now ends the run
  (`turn_fail_policy = "abort"`, the default) instead of logging and
  continuing; "continue" restores the old behaviour for pool rehearsals.

### P1: actual competition tasks (rulebook-aligned, honestly labelled)
* **Task 3 rewritten** as Target Reacquisition: leave the zone fully, clear
  it, turn, approach, REACQUIRE (perception steered), GRASP (manipulator
  interface with grip confirmation), HOLD until the attempt ends. The old
  "turn around and retrace timed legs" did not implement the task.
* **Task 4 added** (`auv/task4.py`, `run_task4.py`): Communication &
  Localisation — find and bump the coloured flares in the judge-announced
  order; missing flare ends the run. Without a camera it is a logged
  REHEARSAL.
* **Task 2 perception hook**: with a perception source, LEG2 homes on fresh
  45 kHz pinger bearings instead of only the stopwatch.
* **Interfaces, honestly stubbed** (`auv/perception.py`, `auv/manipulator.py`):
  camera and hydrophone sources raise NotImplementedError with pointers;
  only the simulator source is implemented. See docs/INTERFACES.md.

### P2: actuator + simulator + config
* **Dropper confirmation chain**: `fire()` returns command / actuator-ack /
  physical-release as separate facts; a green `fired` counter no longer
  claims a ball was dropped. Optional release limit switch
  (`[dropper] feedback_pin`).
* **Simulator realism** (`[sim]`): water current + gusts, sensor noise/bias,
  thruster asymmetry, communication drop-out/delay, rehearsed dropper faults;
  truth is kept separate from what sensors report.
  `tests/test_faults.py` proves how the system fails (including the current
  blind spot — and that a speed sensor closes it).
* **Config validation overhaul**: `retreat_power = 0` accepted (the message
  always said 0 = stay in place), range checks for every safety-critical
  field, new `[task4]`/`[nav]`/`[sim]`/`[preflight]` sections.
* **CI**: python 3.9 job pinned to ubuntu-22.04 (setup-python can no longer
  install 3.9 on current ubuntu images — the audit caught that job failing
  before its tests ran). Task 4 rehearsal added to CI.
* **Preflight**: `--hardware` now verifies the ArduSub failsafe parameters
  (FS_PILOT_TIMEOUT/FS_PILOT_INPUT/FS_GCS_ENABLE/FS_EKF_ACTION/FS_CRASH_CHECK/
  FS_LEAK_ENABLE) read-only, instead of the README merely claiming the
  failsafe. Names verified against ArduSub's source; 4.5.x's PILOT_INPUT_TMO
  probed too.
* Docs: docs/ARCHITECTURE.md, docs/MISSIONS.md (rulebook mapping with status
  labels), docs/INTERFACES.md, docs/TESTING.md; README rewritten with
  SIM-TESTED / HARDWARE-UNTESTED labels; COMPARISON.md no longer claims to be
  an independent assessment.

## v2.1 - 2026-12-17 (web ground station)

The ground station moved to the browser. `ground_station/web_station.py`
(aiohttp, one small server on ur laptop) serves
`ground_station/static/index.html` and does everything the tk window did —
same buttons, same ssh layer, same behaviour — plus what a window cannot do:

* **Any device is the operator station**: laptop, tablet, phone on the pool
  wifi (`--host 0.0.0.0`). The page is one self-contained html file, no
  build step, responsive layout, and several pages can watch at once.
* **Live graphs**: depth gauge with setpoint + target marks, heading compass
  with setpoint needle, a 2-minute depth chart — drawn on plain canvas from
  the udp telemetry stream, no browser dependencies.
* **Everything in one page**: mission runs in tmux, ENTER/GO/Ctrl-C, ABORT
  + kill file, is-it-armed capture, log streaming, quick buttons (same json
  as before, editable in the page), free-text command box, file browser +
  editor with .bak backups, one-file and whole-folder push, pull as a
  browser download, config.toml/task2.toml/task3.toml value editor (only
  changed lines written, comments kept, invalid refused), motor direction /
  spin test / trim, pixhawk param get/set, wifi scan + connect, reboot /
  shutdown.
* **Live console**: every command and its output stream over a websocket
  that reconnects by itself; the console history replays when u reopen the
  page.
* **Passwords stay in memory**: pi + sudo passwords are typed once per
  session and never hit the disk (same rule as the tk app). The server
  binds 127.0.0.1 unless u pass `--host 0.0.0.0`, because the page can run
  commands on the pi.

Under the hood:

* The ssh layer, settings and toml helpers moved into
  `ground_station/station_core.py`, shared by both stations — a fix lands
  in the web app and the tk app at once. `ground_station.py` (tk) keeps
  working unchanged for offline use.
* `tests/test_web_station.py` runs the whole web api against `fake_pi.py`
  end to end (connect, run, files, config save, telemetry over the
  websocket, settings/password rules): 7 new tests, 82 total. Skips
  silently when aiohttp/paramiko are not installed, so `make test` still
  passes on a bare pi.
* `ground_station/requirements.txt` gains `aiohttp>=3.9`; CI installs it
  and compile-checks the new modules; `make web` starts the station.

## v2.0 - 2026-12-17 (the upgrade)

Everything below is offline-tested (75 unit tests, `make test`) and runs the
same on the sim, so nothing here needs pool time before it is trustworthy.

Merged from arkoacharya/BengalSub_SAUVC (the baseline repo):

* `.gitignore` was missing here entirely - `logs/`, `__pycache__/`, venvs,
  editor files and `config.local.toml` would all have been committed. Taken
  from the baseline and extended with the ground station's settings file.

New capabilities:

* **Live telemetry** - while a run is on, the vehicle now streams its status
  (state, depth/heading + setpoints, commands, armed, drops) as small json
  packets over udp at `[telemetry] hz`. New `auv/telemetry.py`, a
  `[telemetry]` config section in every toml, and a **telemetry tab** in the
  ground station (labels + a state-change log, no ssh involved). The stream
  is fire-and-forget: send errors are counted, never raised, and the
  broadcaster disables itself after 50 errors so it can never disturb a run.
  `tools/telemetry_replay.py` replays a logged csv as packets for demos.
  `run_loop()` now always emits one forced final packet, so the ground
  station sees the `DONE`/`ABORT` change even under rate limiting.
* **Pre-dive checklist** - `tools/preflight.py` checks python/deps, config
  validity, kill file, disk space, logs writability, and with `--hardware`
  also probes the Bar30 on I2C and the Pixhawk link + parameter spot-checks
  (read-only, never arms). Exit 0 only when everything passes.
* **Log analysis** - `tools/plot_log.py` turns a run csv into tuning numbers
  (duration, state timeline, depth/heading tracking error and rms, loop
  rate) with `--summary`, and draws a depth/heading/commands png with
  `--png` when matplotlib is installed.
* **Task 3 skeleton** - `auv/task3.py`, `run_task3.py`, `task3.toml`:
  dead-reckoned return to the start line (turn 180, retrace the two legs).
  Clearly experimental; reuses every safety path of the other missions.

Refactoring and fixes:

* `BaseMission` in `auv/mission.py` now holds everything the run missions
  share (safety checks, arming, the control tail, csv telemetry); the
  qualification, task 2 and task 3 missions only build state machines on
  top. A safety fix lands in every mission at once. Behaviour is unchanged
  (the full pre-existing suite passes without edits).
* `GpioDropper` finally honours `[dropper] pulse_s`: the pin auto-off after
  the pulse (background timer), so a solenoid is not held energised.
  `pulse_s = 0` restores the old stay-on-until-hold behaviour.
* README clone/update instructions pointed at the baseline repo; fixed.
* Comment typos cleaned in `auv/config.py` and `task2.toml` (no values changed).
* Ground station default `remote_dir` now matches this repo.

Project plumbing:

* GitHub Actions CI: the unit tests + loopback + preflight + compile check
  on python 3.9-3.12, plus all three missions in the simulator and a
  `plot_log` smoke test on the fresh telemetry.
* `Makefile` for the everyday commands (`make test`, `make sim`, ...).

## v1.0 - baseline

Qualification mission, task 2 + ball dropper, ground station (ssh gui),
bench tests, 44 unit tests - parity with arkoacharya/BengalSub_SAUVC plus
the task 2 / ground station / tooling additions documented in the README.
