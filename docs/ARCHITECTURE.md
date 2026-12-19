# Architecture

One 20 Hz pymavlink loop, no ROS. This document describes the subsystem split
added in v3.0 and — importantly — what each subsystem does and does not know.

## Subsystems

```
                +---------------------------------------------------+
                |                  run_mission.py / run_taskN.py    |
                |        (operator flow: connect, zero, GO)         |
                +---------------------------------------------------+
                                     |
                +--------------------v---------------------+
                |              mission loop (20 Hz)        |
                |   BaseMission: state machine + control   |
                |   + csv + telemetry tick                 |
                +----+------------------+-------------+---+
                     |                  |             |
        +------------v-------+  +-------v-------+  +--v------------------+
        | perception (opt.)  |  | navigator     |  | controllers         |
        | camera / hydrophone|  | position      |  | depth PID, heading  |
        | SIMULATED ONLY -   |  | estimate,     |  | PID + setpoint      |
        | hardware stubs     |  | cross-track,  |  | shaping (ramp/turn) |
        +--------------------+  | geofence      |  +---------------------+
                                +-------+-------+
                                        |
        +-------------------------------v--------------------------------+
        |                  safety layers (independent of each other)      |
        | 1. BaseMission._safety   in-loop checks every tick              |
        | 2. SafetySupervisor    its own thread, force-disarms a stuck    |
        |                        mission loop                             |
        | 3. Navigator faults    drift / uncertainty / geofence           |
        | 4. ArduSub failsafes   FS_PILOT_INPUT, FS_GCS_ENABLE ...        |
        |                        (verified by tools/preflight.py)         |
        +-------------------------------+--------------------------------+
                                        |
        +-------------------------------v--------------------------------+
        |                  vehicle interface (auv/vehicle.py)             |
        |        MavVehicle (MAVLink)  or  SimVehicle (simulator)         |
        +-----------------------------------------------------------------+
```

## What knows what

* **Missions** (`auv/mission.py`, `auv/task2.py`, `auv/task3.py`,
  `auv/task4.py`) are state machines on top of `BaseMission`. They set
  thrust/heading/depth targets; they never talk MAVLink directly.
* **Controllers** (`auv/control.py`) close the depth and heading loops in
  companion mode, or shape setpoints for ArduSub's ALT_HOLD in autopilot
  mode. Forward/lateral remain open loop — that is exactly why the navigator
  exists (see below).
* **Localisation** (`auv/localisation.py`) is a dead-reckoning estimate
  anchored at the start point. It is honest: uncertainty grows with distance
  travelled, and until a speed/position sensor is plugged in it is an
  *intent estimate* (from commanded thrust), not a position measurement.
* **Navigation** (`auv/navigation.py`) supervises the timed legs with that
  estimate: cross-track corridor, uncertainty cap, geofence, and the gate
  crossing check. `nav.enabled = false` (default) = pure timed behaviour.
* **Perception** (`auv/perception.py`): only `SimulatedPerception` is
  implemented. Camera + hydrophone are interfaces the missions already
  consume, so bolting on a real sensor is one class (docs/INTERFACES.md).
* **Safety supervisor** (`auv/supervisor.py`): a daemon thread that
  re-derives the vehicle-level rules (heartbeat, sensor staleness, depth,
  tilt, timeout, flight mode) and, if the mission loop is stuck, disarms the
  vehicle itself. It does not need the mission's cooperation to act.
* **Actuators**: the dropper (`auv/dropper.py`) reports command / actuator /
  physical as separate facts; the manipulator interface does the same for
  grip confirmation.
* **Ground station** (`ground_station/`): browser + tk share
  `station_core.py`; the web station is password-gated and its command
  surface is an allowlist (see CHANGELOG v3.0).

## Deliberate limitations

* There is **no position sensor, no camera, no hydrophone, no gripper on the
  vehicle**. Everything that needs them runs against interfaces and the
  simulator, and is labelled SIM-TESTED / HARDWARE-UNTESTED in the README.
* The simulator (`auv/sim.py`) is a physics-toy, not a hydrodynamics model.
  It exists to test state machines, safety paths and controller convergence,
  with realism knobs (`[sim]`) for fault injection. Passing the simulator
  proves nothing about the pool.
* One serial link, one loop, no threads on MAVLink — except the supervisor's
  force-disarm path, which is the deliberate exception.
