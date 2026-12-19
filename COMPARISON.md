# ARKOBHAINOOB vs BengalSub_SAUVC — comparison and upgrade notes

> **What this document is, and is not.** This is a self-authored comparison
> written by the people who built this repo, from the v2 upgrade onwards.
> It is NOT an independent assessment, and it no longer claims either repo is
> "strictly better" — the v3.0 audit made clear how much that claim was worth
> (spoiler: more files and more tests are not a more capable AUV). Read it as
> a changelog with context, not as a verdict. docs/MISSIONS.md and
> docs/TESTING.md carry the honest status labels.

Both repos implement the same vehicle: a Raspberry Pi 4 reading a Blue
Robotics Bar30 on I2C, holding depth and heading with PIDs in a single 20 Hz
pymavlink loop, driving a Pixhawk 6X / ArduSub with MANUAL_CONTROL, with a
simulator, offline unit tests and bench tools. ARKOBHAINOOB grew out of the
BengalSub_SAUVC baseline, so the comparison below is file-level.

## 1. What the baseline (BengalSub_SAUVC) looked like

* Qualification mission only (`run_mission.py`): dive, two timed legs, 180 deg
  turn, done.
* `auv/`: bar30, vehicle, control, mission, sim, config — all present here too.
* `tests/`: 31 offline tests (mission, bar30, bench) + the MAVLink loopback.
* `tools/`: check_link, check_bar30, set_pixhawk_params (batch only), bench_test.
* A `.gitignore` covering logs/, caches, venvs, editor files, local config.

## 2. Direct file comparison (main vs main, before this upgrade)

| File | BengalSub_SAUVC | ARKOBHAINOOB (before) | verdict |
|---|---|---|---|
| auv/bar30.py, control.py, sim.py, vehicle.py, bench.py | present | byte-identical | equal |
| auv/mission.py | qualification only | qualification only | equal |
| auv/config.py | base sections | + DropperCfg, Task2Cfg + validation | ARKOBHAINOOB ahead |
| auv/task2.py, auv/dropper.py, task2.toml, run_task2.py, tests/test_task2.py | absent | present (13 tests) | ARKOBHAINOOB ahead |
| ground_station/ (gui + fake_pi) | absent | present | ARKOBHAINOOB ahead |
| tools/motor_test.py | absent | present | ARKOBHAINOOB ahead |
| tools/set_pixhawk_params.py | batch only | + `--get NAME`, `--set NAME=VALUE --apply` | ARKOBHAINOOB ahead |
| run_mission.py | tracebacks on bad config/cable/Ctrl-C | clean one-line exits, build_vehicle refactor, log handle closed | ARKOBHAINOOB ahead |
| README.md | baseline docs | + task 2, ground station, tools docs | ARKOBHAINOOB ahead |
| `.gitignore` | present | **missing** | baseline ahead → merged in this upgrade |

So before this upgrade the only good thing the baseline had that was missing
here was the `.gitignore` — that is merged now (with one addition: the ground
station's settings file).

## 2b. What the baseline had that this repo STILL does not match

The audit deserves this section in bold: file counts are not capability.

* **A smaller, easier-to-review surface.** The baseline's 31 tests cover the
  core deeply; more code here means more places for bugs, and the v2.x
  history was one bulk-replacement commit (partly fixed in v3.0: every audit
  fix is its own green commit, but the v2 import remains a bulk snapshot).
* **Honest scope.** The baseline never implied it could do more than the
  qualification run. This repo now implements competition-task *flows*, but
  without camera/hydrophone/gripper hardware those are rehearsals — see the
  labels in docs/MISSIONS.md rather than anything in this table.
* **Incremental git history.** The baseline's history is incremental; this
  repo's early history is not, and cannot be reconstructed retroactively.

## 3. What this upgrade (v2) adds on top

Everything is offline-tested (82 unit tests, `make test`) and runs against
the built-in simulator, so none of it needs pool time to be trustworthy:

* **Live telemetry** (`auv/telemetry.py`, `[telemetry]` in every toml): the
  vehicle streams its state as json over udp while a run is on; the ground
  station's new telemetry tab shows it live, no ssh involved.
  `tools/telemetry_replay.py` replays logged csvs as packets. Fire-and-forget:
  send errors are counted, never raised, and the broadcaster disables itself
  after 50 errors so it can never disturb a run.
* **Pre-dive checklist** (`tools/preflight.py`): config/deps/kill file/disk/
  logs checks, `--hardware` adds read-only Bar30 + Pixhawk probes.
* **Log analysis** (`tools/plot_log.py`): tuning numbers from any run csv
  (`--summary`, stdlib only) plus a tracking png with `--png`.
* **Task 3 skeleton** (`auv/task3.py`, `run_task3.py`, `task3.toml`):
  dead-reckoned return to start, clearly marked experimental.
* **BaseMission refactor**: one shared safety/control/csv core; the three
  missions only build state machines. A safety fix lands everywhere at once.
* **GpioDropper pulse fix**: `[dropper] pulse_s` is honoured now (auto-off
  timer); 0 restores the old behaviour.
* **CI** (GitHub Actions, python 3.9–3.12: tests, loopback, preflight, all
  three sims) and a **Makefile**.
* **Web ground station (v2.1)**: `ground_station/web_station.py` +
  `static/index.html` — the whole gui in a browser tab (any device on the
  wifi), with live depth gauge / heading compass / depth chart; shares the
  ssh + settings core (`station_core.py`) with the tk window, which stays
  as an offline fallback.
* README fixes (clone URL pointed at the baseline repo), typo cleanup in
  config comments (no values changed), ground station `remote_dir` default.

## 4. Scorecard vs the baseline after the upgrade

| dimension | BengalSub_SAUVC | ARKOBHAINOOB v2 |
|---|---|---|
| missions | 1 (qualification) | 3 (qualification, task 2, task 3 skeleton) |
| offline tests | 31 | 82 |
| actuator support | none | ball dropper (mavlink servo / gpio / dry run) |
| operator interface | ssh + terminal | ssh + terminal + browser ground station (graphs, any device) + tk gui with live telemetry |
| tuning workflow | open csv in a spreadsheet | `plot_log --summary` / `--png`, bench tests, preflight |
| CI | none | GitHub Actions, 3.9–3.12 + sim runs |
| repo hygiene | .gitignore | .gitignore + CI + changelog |
| hardware failure paths | clean exits on run scripts | same + preflight probes + read-only param checks |

See `CHANGELOG.md` for the full v2 list.

## 5. What v3.0 changed (the audit-fix release)

The v3.0 audit found real problems; every one has a fix commit:

| Audit finding | Fix |
|---|---|
| P0: ground station unauthenticated, arbitrary shell, accepts any ssh host key | login + sessions + CSRF + origin + rate limit + roles; allowlisted command surface; host-key pinning (TOFU or strict); optional TLS |
| P1: missions do not implement the SAUVC tasks | task 3 rewritten to the rulebook flow; task 4 added; task 2 homing hook; honest REHEARSAL labels |
| P1: no localisation/navigation | DeadReckoning + Navigator: cross-track / uncertainty / geofence supervision, gate-crossing verification |
| P1: turn failures treated casually | `turn_fail_policy = "abort"` default |
| P1: safety docs vs code mismatch | active mode watch; preflight verifies the ArduSub failsafe params; independent supervisor thread |
| P2: config validation hole (retreat_power 0) + thin checks | fixed + comprehensive range checks |
| P2: dropper had no confirmation | command / actuator / physical chain |
| P2: simulator idealised | realism knobs + fault-injection suite (incl. the documented current blind spot) |
| P2: python 3.9 CI job broken | pinned to ubuntu-22.04 |
| P2: bulk history, self-praising comparison | one commit per fix from v3.0 on; this file's disclaimer |

The scorecard row that matters most did not change: **both repos have never
been validated on the actual vehicle.** What v3.0 changes is that the repo
now says so everywhere, tests its own failure paths, and has the interfaces
ready for the hardware that is missing.
