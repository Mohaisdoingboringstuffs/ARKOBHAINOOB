# Missions vs the SAUVC 2027 rulebook

Status labels used everywhere in this repo (and in the README):

* **IMPLEMENTED (SIM-TESTED)** — the logic exists and is covered by offline
  tests + CI simulator runs. Never seen water.
* **INTERFACE-READY (NO HARDWARE)** — the mission consumes an interface, the
  hardware does not exist yet; the run degrades to a labelled REHEARSAL.
* **NOT IMPLEMENTED** — nothing exists for it.

Rulebook facts below are from sauvc.org/rulebook (2027): Navigation 15 pts
(mandatory, first), Target Acquisition 30/50/10, Target Reacquisition 60,
Communication & Localization 20/flare + 60 bonus, surfacing 5 (+20 square),
timing bonus, auto-abort after 10 s cumulative contact.

## Task 1 — Navigation (15 pts)

| Rulebook requirement | Status |
|---|---|
| Dive and travel ~12 m to the gate | **IMPLEMENTED (SIM-TESTED)** — timed legs, depth + heading PIDs |
| Pass through the 150 × 150 cm gate (−2 for touching) | **INTERFACE-READY** — with `[nav] enabled` the run VERIFIES the crossing from the position estimate (past `gate_x_m`, inside `gate_halfwidth_m`) or aborts. Without a speed sensor the estimate is thrust-based, so the check is only as good as the measured speed — measure `nav.speed_fwd_mps` in the pool first |
| Do not touch the orange flare (auto-abort) | **NOT IMPLEMENTED** — needs vision |
| Position-aware route (current rejection) | **INTERFACE-READY** — cross-track + uncertainty + geofence supervision; honest about the blind spot (tests/test_faults.py demonstrates it and the speed-sensor fix) |

## Task 2 — Target Acquisition (30 / 50 / 10)

| Rulebook requirement | Status |
|---|---|
| Reach the drum zone, drop ONE ball | **IMPLEMENTED (SIM-TESTED)** — `auv/task2.py`, dropper with command/actuator/physical confirmation chain |
| Identify the blue drum (30 pts) | **NOT IMPLEMENTED** — needs camera (`CameraPerception` stub) |
| Find the pinger drum acoustically (50 pts) | **INTERFACE-READY (NO HARDWARE)** — `HydrophonePinger` stub; with a perception source LEG2 homes on fresh bearings instead of the stopwatch; timed fallback otherwise |

Only the first ball counts — the mission fires once; the drop status is
logged for the debrief, a missing actuator confirmation does NOT abort (no
sensor hardware yet; an abort would just mean no ball at all).

## Task 3 — Target Reacquisition (60 pts)

| Rulebook requirement | Status |
|---|---|
| Fully clear the target zone first | **IMPLEMENTED (SIM-TESTED)** — LEAVE + CLEAR states, rulebook order enforced by the state machine |
| Return, find the dropped ball | **IMPLEMENTED (SIM-TESTED) / HARDWARE-UNTESTED** — SEARCH steers onto `ball` detections from the camera (`auv/vision.py`) and creeps into grasp range; without a camera the timed fallback marks the run a REHEARSAL |
| Pick it up | **INTERFACE-READY (NO HARDWARE)** — GRASP via the manipulator interface with grip confirmation + retries; no gripper exists |
| HOLD it until the attempt ends | **IMPLEMENTED (SIM-TESTED)** — HOLD state; set `[task3] hold_s` to the remaining game time on a real attempt |

The v2.x "turn around and retrace timed legs" version did not implement this
task; it was rewritten in v3.0. v3.1 also fixed the geometry: after a task-2
retreat the vehicle faces the zone it backed out of, so `task3.turn_deg`
defaults to 0 — the old 180 deg turn + forward APPROACH drove AWAY from the
zone.

## Task 4 — Communication & Localization (20/flare, +60)

| Rulebook requirement | Status |
|---|---|
| Find and bump flares in the judge's order | **IMPLEMENTED (SIM-TESTED) / HARDWARE-UNTESTED** — `auv/task4.py` implements the full sequence (SCAN with bearing steering + creep, BUMP, in-order, abort when a flare is not found); SCAN runs on the real camera (`auv/vision.py`) once you train it on flare photos, else it is a REHEARSAL. In the simulator the whole flow runs with simulated detections |
| Receive the order via untethered comms | **NOT IMPLEMENTED** — set `[task4] bump_order` by hand for now (that is what the ground station's config editor is for) |

## Surfacing (+5 / +20)

Not implemented. Every mission ends by disarming at depth and letting the
(positively buoyant) vehicle float — where it comes up is not controlled.

## What this table means for competition readiness

The vehicle today can: hold depth and heading reliably (pool validation
still pending), fly the qualification route on a stopwatch, verify that route
with the localisation layer, steer between gate posts it sees, drop a ball,
rehearse every task's control flow, and run the whole day unattended
(`run_all.py`). It cannot: hear (hydrophone), localise against a map, pick
anything up (gripper), or know where it is beyond a growing-interror
estimate. The camera sees what you train it to see — a model on your own
pool photos turns the REHEARSAL labels above into real, still
hardware-untested, attempts. Those are the next build
priorities, in rulebook-value order: camera + classifier (Task 2 + 4 + gate
verification), speed-over-ground sensor (DVL or bottom-tracking sonar), a
gripper, a hydrophone.
