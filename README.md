# BengalSub: SAUVC 2027 AUV software

Software for the BengalSub AUV. One **Raspberry Pi 4** runs everything:

* It reads the Blue Robotics **Bar30** depth sensor on its own I2C pins and
  holds depth with a PID.
* It holds heading ("straightening") with a PID on the **Pixhawk's heading**.
* It talks MAVLink over **USB** to a Pixhawk 6X running **ArduSub**
  (Vectored6DOF frame, STABILIZE mode) and sends only `MANUAL_CONTROL`
  movement commands.

Right now it runs the qualification / video run:

    surface -> descend to 0.45 m -> 15 s forward -> stop -> 180 deg clockwise turn -> 15 s forward -> stop -> disarm (floats up)

## Status: what is tested where (read this first)

Everything below is honest about how each claim was verified. Labels:

* **SIM-TESTED** — offline tests + CI simulator runs prove it (175 tests,
  python 3.9–3.12, fault injection, MAVLink loopback). Never seen water.
* **HARDWARE-UNTESTED** — the code path exists but no hardware run has
  exercised it yet (every gain in the tomls is marked GUESS).
* **INTERFACE-READY (NO HARDWARE)** — the mission consumes an interface; the
  sensor/actuator does not exist on this vehicle and the code refuses to
  pretend otherwise. Those runs are logged as REHEARSALS.

| Piece | Status |
|---|---|
| Depth + heading control (companion PIDs, autopilot paths) | SIM-TESTED, gains HARDWARE-UNTESTED |
| Qualification mission, task 2, task 3, task 4 control flow | SIM-TESTED |
| Full-autonomy day (`run_all.py`, all tasks unattended) | SIM-TESTED end to end |
| Safety layers (aborts, mode watch, supervisor, geofence) | SIM-TESTED + fault-injected |
| Gate-crossing verification (`[nav]`) | SIM-TESTED; only as good as the pool-measured speed you feed it |
| Camera pipeline (`auv/vision.py`): capture thread, YOLO + HSV fallback, bearing/range | SIM-TESTED on synthetic frames; detections are only as good as the model you train + the FOV/size numbers you measure |
| Hydrophone, gripper, position sensor | DO NOT EXIST — see docs/INTERFACES.md |
| Web ground station security layer | SIM-TESTED at the HTTP level |
| Anything on the actual vehicle | **NOT YET RUN** — start with `tools/preflight.py --hardware` and docs/TESTING.md's pool protocol |

The rulebook-by-rulebook mapping is in [docs/MISSIONS.md](docs/MISSIONS.md);
what each test level can and cannot prove is in
[docs/TESTING.md](docs/TESTING.md); the architecture is in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## How control is split

| Axis | Who holds it | Sensor | Command to ArduSub |
|---|---|---|---|
| Depth | PID on the Pi, 20 Hz | Bar30 on the Pi's I2C (about 45 Hz) | `MANUAL_CONTROL` z |
| Heading | PID on the Pi, 20 Hz | Pixhawk `ATTITUDE` yaw | `MANUAL_CONTROL` r |
| Roll / pitch | ArduSub STABILIZE keeps the vehicle level | Pixhawk IMU | none |
| Forward / lateral | open loop | none | `MANUAL_CONTROL` x / y |

**Depth:** depth = (P - P_surface) / (rho * g). P_surface is averaged for 3 s
right before the run, while the vehicle floats at the surface. The setpoint
ramps down at `descent_rate_mps`, so the vehicle eases to depth instead of
diving at full thrust. D acts on the measured depth rate. `hover_bias` is a
constant push down to cancel positive buoyancy; set it to roughly the average
`vert` in the telemetry once tuned.

**Heading straightening:** at arming the current Pixhawk heading is locked and
held on both legs, so the vehicle drives straight even if one thruster is
stronger or the water pushes it. For the turn, the heading setpoint sweeps
180 deg clockwise at `turn_rate_dps`, with `rate_ff` feeding the turn rate
forward. The sweep waits if the vehicle falls more than 45 deg behind, so the
turn can never flip direction.

The Bar30 driver (`auv/bar30.py`) reads the sensor in a background thread, so
the control loop never waits on I2C. If readings stop for more than 1 s, the
run aborts.

### Other modes (not used now)
`config.toml` can also use a Bar30 wired to the Pixhawk (`depth.source =
"mavlink"`), and ArduSub's own ALT_HOLD for depth and heading (`mode =
"autopilot"`). Those paths stay tested in case the wiring changes. The rest of
this README assumes the default: Bar30 on the Pi, PIDs on the Pi.

## Code layout

```
run_mission.py      qualification run, AUTO-CAPABLE: --auto = zero depth + GO by
                    themselves (unattended ssh/tmux runs); interactive by default
run_task2.py        task 2 runner, same --auto flow, task2.toml (inherits config.toml)
run_task3.py        task 3 runner, same --auto flow, task3.toml (inherits config.toml)
run_task4.py        task 4 runner, same --auto flow
run_all.py          THE COMPETITION RUN: every task in [autonomy] order, one after
                    another, zero operator input after launch (see "The full day")
backup_run_*.py     the old interactive-only runners, kept byte-identical as
                    backups (GO typed by hand; no vision, no auto)
auv/run_common.py   the operator-run scaffolding all runners share (logger,
                    vehicle builder, kill-file check, AUTO/interactive start, GO)
auv/bar30.py        Bar30 (MS5837-30BA) I2C driver + background reader thread
auv/vehicle.py      MAVLink link: heartbeat, MANUAL_CONTROL, ATTITUDE in, arm/disarm, mode
auv/control.py      depth PID with ramped setpoint, heading PID with directed turn sweep
auv/vision.py       CAMERA VISION: threaded capture, trained YOLO or HSV colour
                    fallback, pixel boxes -> bearing/range Detection objects
auv/perception.py   Detection + PerceptionSource + MultiSource (vision + hydrophone)
auv/localisation.py dead-reckoning position estimate with honest uncertainty (+ fix hook)
auv/navigation.py   cross-track / uncertainty / geofence supervision + gate-crossing check
auv/manipulator.py  gripper interface (grip confirmation), SimManipulator for tests
auv/mission.py      BaseMission (shared safety + control + csv) and the qualification state machine
auv/task2.py        Task 2 state machine: dive -> legs (gate check) -> hover -> DROP -> back out
auv/task3.py        Task 3 Target Reacquisition: leave -> clear -> approach -> reacquire -> grasp -> hold
auv/task4.py        Task 4 Communication & Localisation: scan -> bump each flare in the judge's order
auv/supervisor.py   independent safety supervisor thread (force-disarms a stuck mission loop)
auv/dropper.py      ball dropper with a command/actuator/physical confirmation chain
auv/telemetry.py    live run status over udp for the ground station (fire and forget)
auv/sim.py          simulated vehicle with realism knobs (currents, noise, comm drop-out)
auv/config.py       loads every toml (task files inherit config.toml), rejects typos and unsafe values
config.toml         every number for the qualification run + [nav] [vision] [autonomy] [sim] [task4] ...
task2.toml          task2 legs + dropper + deeper safety limits (drums are on the pool floor)
task3.toml          task3 reacquisition + deeper safety limits
tools/capture_dataset.py   camera -> dataset/images/ photos (your training set)
tools/label_dataset.py     draw boxes + class keys -> YOLO labels (needs a display)
tools/train_vision.py      trains YOLO on the dataset -> models/vision.pt (GPU laptop)
tools/check_camera.py      live detections on the bench, nothing arms
tools/check_link.py        bench check of the Pixhawk link, never arms
tools/check_bar30.py       bench check of the Bar30 on I2C, no Pixhawk needed
tools/set_pixhawk_params.py  sets/reads ArduSub parameters (--get NAME, --set NAME=VALUE --apply)
tools/motor_test.py        spins ONE thruster disarmed, like QGC's motor test
tools/preflight.py         pre-dive checklist + ArduSub failsafe parameter verification
tools/plot_log.py          tuning numbers + png from a run's csv (summary needs no extras)
tools/telemetry_replay.py  replays a logged csv as live telemetry, to test the ground station
tools/bench_test.py        single-axis tests: heading hold or depth hold alone (auv/bench.py)
ground_station/     control the vehicle from a browser (password-gated, allowlisted commands)
                    + the old tk window + fake_pi.py (see Ground station)
docs/               ARCHITECTURE, MISSIONS (rulebook mapping), INTERFACES, TESTING
tests/              175 offline tests: simulator, fault injection, Bar30 driver, fake-ArduSub
                    MAVLink loopback, task2/3/4, vision, run_all, telemetry, tools, web station
```

Plain pymavlink in one 20 Hz loop, no ROS. Each part maps 1:1 onto a ROS 2 node
later (sensor, depth, heading, mission) if vision needs it for the finals.

## One-time setup

### Bar30 -> Raspberry Pi
| Bar30 wire | Pi header pin |
|---|---|
| red (+V) | pin 1 (3.3 V) |
| black (GND) | pin 6 (GND) |
| white (SDA) | pin 3 (GPIO2 / SDA1) |
| green (SCL) | pin 5 (GPIO3 / SCL1) |

I2C: on Ubuntu it is on by default (`dtparam=i2c_arm=on` in
`/boot/firmware/config.txt`). On Raspberry Pi OS, turn it on with
`sudo raspi-config` > Interface Options > I2C. Reboot, then check that `sudo apt install -y i2c-tools && i2cdetect -y 1` shows **76**.

### Pixhawk 6X (QGroundControl)
1. Flash the current stable **ArduSub**. Set the frame to **Vectored6DOF**.
2. **Thrusters on outputs 3-10** (outputs 1-2 unused), see below.
3. Calibrate the accelerometers and compass.
4. Set the control parameters. They let the Pi's PIDs reach the thrusters at
   full scale:

| Parameter | Value | Why |
|---|---|---|
| `JS_GAIN_DEFAULT` | 1.0 | ArduSub multiplies every MANUAL_CONTROL axis by this (default 0.5) |
| `RC3_DZ`, `RC4_DZ`, `RC5_DZ`, `RC6_DZ` | 0 | dead zones on throttle / yaw / forward / lateral (default 30-40 us) would swallow small PID corrections |
| `SYSID_MYGCS` | 255 | ArduSub only takes MANUAL_CONTROL from this system id; we send as 255 (newest firmware calls it `MAV_GCS_SYSID`) |

   `python3 tools/set_pixhawk_params.py --apply` sets these and the thruster
   outputs in one go, then reads each one back. Reboot the Pixhawk afterwards.
5. Keep ArduSub's pilot-input failsafe (`FS_PILOT_INPUT`) enabled. If the Pi
   program dies, MANUAL_CONTROL stops and ArduSub goes neutral. This is not
   taken on trust: `tools/preflight.py --hardware` reads the vehicle's actual
   failsafe parameters (FS_PILOT_INPUT, FS_PILOT_TIMEOUT / PILOT_INPUT_TMO,
   FS_GCS_ENABLE, FS_EKF_ACTION, FS_CRASH_CHECK, FS_LEAK_ENABLE) and fails
   the checklist if the pilot-input failsafe is disabled or its timeout is
   too long.
6. Heading: compasses near thrusters and batteries are often poor. If the
   heading jumps when the thrusters spin, try the run with the compass disabled.
   Gyro-only yaw drifts very little over one minute.

### Thruster outputs 3-10
ArduSub puts Motor 1-8 on outputs 1-8 by default. We leave outputs 1-2 free,
so thruster N (its number in ArduSub's Vectored6DOF frame diagram) plugs into
output N+2. On the Pixhawk 6X, outputs 1-8 are the **MAIN** pins and 9-16 the
**AUX** pins, so thrusters 7 and 8 go on **AUX 1 and AUX 2**.

| Parameter | Value | Meaning |
|---|---|---|
| `SERVO1_FUNCTION` | 0 | disabled |
| `SERVO2_FUNCTION` | 0 | disabled |
| `SERVO3_FUNCTION` | 33 | Motor1 (MAIN 3) |
| `SERVO4_FUNCTION` | 34 | Motor2 (MAIN 4) |
| `SERVO5_FUNCTION` | 35 | Motor3 (MAIN 5) |
| `SERVO6_FUNCTION` | 36 | Motor4 (MAIN 6) |
| `SERVO7_FUNCTION` | 37 | Motor5 (MAIN 7) |
| `SERVO8_FUNCTION` | 38 | Motor6 (MAIN 8) |
| `SERVO9_FUNCTION` | 39 | Motor7 (AUX 1) |
| `SERVO10_FUNCTION` | 40 | Motor8 (AUX 2) |
| `SERVO3..10_MIN / _MAX / _TRIM` | 1100 / 1900 / 1500 | Blue Robotics ESC range |

Set them in QGC (Vehicle Setup > Parameters, search `SERVO`) or from the
onboard computer, with the vehicle disarmed:

```bash
python3 tools/set_pixhawk_params.py            # shows current vs wanted, writes nothing
python3 tools/set_pixhawk_params.py --apply    # writes them (and the control params) and reads each back
```

Then **reboot the Pixhawk** and, with the vehicle in water, run QGC's motor test
for each motor. Check two things: the right thruster spins, and it pushes the
way the frame diagram shows. If one pushes the wrong way, flip it with
`MOT_n_DIRECTION = -1` (n = motor number, not output number) instead of
rewiring.

Do not set `SERVO1/2_FUNCTION` to a motor later, or that motor will be driven
from two pins.

### Raspberry Pi
Ubuntu 22.04 / 24.04 for Raspberry Pi, or Raspberry Pi OS. Any Python from 3.8 works.

```bash
sudo apt install -y git python3-venv python3-pip tmux i2c-tools
sudo usermod -aG dialout $USER          # serial port access
getent group i2c && sudo usermod -aG i2c $USER   # I2C access (if the group exists)
# log out and back in (or reboot) so the groups apply

# Ubuntu only: ModemManager grabs /dev/ttyACM* and garbles MAVLink
sudo systemctl disable --now ModemManager

git clone https://github.com/Mohaisdoingboringstuffs/ARKOBHAINOOB.git ~/ARKOBHAINOOB
cd ~/ARKOBHAINOOB
python3 -m venv .venv && . .venv/bin/activate
pip install -U pip && pip install -r requirements.txt

python3 -m unittest discover -s tests -v    # offline tests, no hardware needed
python3 tests/mavlink_loopback.py           # MAVLink code vs a fake ArduSub
python3 run_mission.py --sim                # whole mission in the simulator
python3 tools/preflight.py                  # pre-dive checklist (software part)
```

To update later: `cd ~/ARKOBHAINOOB && git pull`. If you changed
`config.toml` on the Pi, commit it or `git stash` it before pulling.

Connect the Pixhawk by USB. It shows up as `/dev/ttyACM0`. A name that never
changes is in `ls /dev/serial/by-id/`; put it in `config.toml` -> `[link] url`.

### Bench checks (nothing arms)
```bash
python3 tools/preflight.py                # the whole pre-dive checklist, PASS/FAIL lines
python3 tools/check_bar30.py              # Bar30 pressure / temperature / depth; dip it and watch depth
python3 tools/check_link.py               # Pixhawk: mode, heading, roll/pitch
python3 tools/set_pixhawk_params.py       # shows which parameters still need changing
```
`preflight.py --hardware` adds a one-shot Bar30 probe and a Pixhawk link +
parameter spot-check (read-only) to the same list. Rotate the vehicle by
hand: the heading should follow (clockwise = increasing).

On competition morning the safe pattern is:
```bash
python3 tools/preflight.py --hardware && python3 run_mission.py
```

## Single-axis tests (do these before the full run)

Check and tune one controller at a time. Both tests use the gains in
`config.toml`, so what you tune here is what the mission uses. Both have the
same safety as the mission: GO, then countdown, then kill file / Ctrl-C /
kill switch, plus a hard timeout. Each run writes a CSV to `logs/`.

**Heading straightening:**
```bash
python3 tools/bench_test.py heading                 # forward 0.2, vertical neutral, 60 s
python3 tools/bench_test.py heading --power 0       # hold heading in place
python3 tools/bench_test.py heading --mode MANUAL   # vertical thrusters fully off
```
At arming it locks the current heading and drives slowly forward. Push the
bow sideways: it should turn back and settle within a few degrees. The terminal
shows heading, locked heading, error and yaw command twice a second.
* In STABILIZE (the default, same as the mission) the vertical thrusters only
  make ArduSub's small levelling corrections.
* In MANUAL they stay off. Yaw behaves a little differently there (direct
  thrust instead of a rate command), so do the final tuning in STABILIZE.
* If it turns the wrong way, or oscillates, lower `[heading] kp` or add `kd`.

**Depth hold:**
```bash
python3 tools/bench_test.py depth --depth 0.3       # hold 0.3 m, vertical thrusters only, 60 s
```
Zero the depth at the surface (Enter), then type GO. It eases down to the
target and holds it with no forward and no yaw command. Push it deeper or lift
it: it should come back. It aborts if the depth passes `safety.max_depth_m`
(1.0 m) or the Bar30 stops reading.
* Raise `[depth] kp` until it bobs, back off about 40 %, add `kd`, then a
  little `ki`. Set `hover_bias` to the average `vert` once it holds.

Add `--sim` to either test to try it in the simulator first.

## Running in the pool

The vehicle has no tether during the run, so your SSH session will drop. Run
inside `tmux` so the program keeps going:

```bash
ssh <user>@<onboard-computer>
cd ~/ARKOBHAINOOB && . .venv/bin/activate
tmux new -s run
python3 run_mission.py
#  -> vehicle floating at the surface: press Enter (zeros depth)
#  -> check the plan it prints (mode STABILIZE, Bar30 via i2c, depth/heading by companion), type GO
#  -> 10 s countdown: disconnect, hold the vehicle against the start wall, let go
# Ctrl-b d detaches; `tmux attach -t run` re-attaches after you reconnect.
```

Each run writes `logs/run_<time>.log` and `logs/run_<time>.csv` at 20 Hz:
depth, depth setpoint, raw Bar30 depth, heading, heading setpoint, commands and
mode. Open the CSV in a spreadsheet to tune, or let
`python3 tools/plot_log.py --summary` do it (see below).

### Suggested first pool session
1. Shorten the legs (`forward1_s = forward2_s = 3`, `forward_power = 0.3`).
   Check the depth hold alone first, then that the heading stays locked.
2. Depth tuning (`[depth]` in `config.toml`): raise `kp` until it oscillates,
   back off about 40 %, add `kd` to damp, then a little `ki`. Set `hover_bias`.
3. Heading: same procedure with `[heading]`. Then tune `rate_ff` until the turn
   tracks the sweep without lagging, or lower `turn_rate_dps`.
4. Measure how far the vehicle goes in 15 s at your `forward_power`. The gate
   is about 10 m out: the first leg must take the vehicle fully through it, and
   the turn must not hit the gate or the far wall.

## Computer vision: it swims on what it sees (auv/vision.py)

The camera is a first-class perception source now. One background thread owns
the camera (picamera2 or a /dev/videoN USB camera), runs the detector at
`[vision] fps`, and turns pixel boxes into the `Detection` objects the
missions already steered with: bearing from the pixel offset against
`[vision] fov_h_deg`, range from the box height against the real object
sizes in config.toml. Detections are smoothed and they EXPIRE a couple of
frame timeouts after an object leaves the frame - "gate posts gone" is real
information, not a stale guess.

Train it on YOUR gate (and drums / flares / ball) — the full loop:

```bash
# on the pi (auto-captures, no window needed):
python3 tools/capture_dataset.py --count 80 --tag gate
# copy dataset/ to the laptop, then label (drag a box, press the class key):
python3 tools/label_dataset.py --dir dataset
# train on the laptop (pip install ultralytics; GPU is minutes, CPU is slow):
python3 tools/train_vision.py --epochs 80
# copy models/vision.pt back to the pi, enable it, bench check:
python3 tools/check_camera.py
```

* With a trained model (`models/vision.pt`, `[vision] enabled = true`) the
  classes are real objects: gate_red / gate_green posts, drum_red /
  drum_blue, ball, flare_red / flare_yellow / flare_blue.
* Without one, an HSV colour fallback runs (`vision.hsv_color_map` decides
  what colours mean). It is honest about being a last resort: it cannot tell
  a red drum from a red flare - it is for the gate, whose red + green posts
  are the only red/green things in that area.
* What the missions DO with it: the qualification run and task 2 centre the
  heading between BOTH visible gate posts on the first leg (timed leg length
  unchanged - a blind camera changes nothing); task 2's second leg also
  steers onto a visible drum when no pinger bearing exists; task 3's SEARCH
  steers onto the ball and creeps into grasp range; task 4's SCAN steers onto
  each flare in the judge's order.

## The full day: run every task, unattended (run_all.py)

This is the "start it over ssh and lose the connection" mode:

    ssh <user>@<pi>
    cd ~/ARKOBHAINOOB && . .venv/bin/activate
    tmux new -s day
    python3 run_all.py            # or from the ground station's big button

* Every task in `[autonomy] order` (config.toml; default qual -> task2 ->
  task3 -> task4) runs one after another on the same vehicle link.
* Each task: wait for the surface -> zero depth by itself -> the task's
  countdown -> the task runs -> disarm -> float up -> next task. No ENTER,
  no GO, nothing typed after launch.
* A task that ABORTS is logged with its reason and (continue_on_abort =
  true) the next task still runs. If the vehicle never surfaces between
  tasks, the sequence stops rather than re-zero depth mid-water.
* The same four runners also work alone: `python3 run_task2.py --auto` etc.
  `--auto` = zero depth + countdown + start with zero operator input.
* Kill everything: Ctrl-C (the ground station's button sends it into tmux),
  `touch /tmp/auv_kill`, or the physical kill switch.

## Position awareness and the nav layer (new in v3.0)

Timed legs are not navigation, and the audit was right about that. The nav
layer (`auv/localisation.py` + `auv/navigation.py`, enabled with
`[nav] enabled = true`) adds position supervision to every forward leg:

* a dead-reckoning estimate anchored at the start point, with uncertainty
  that grows with distance (it is an *intent estimate* from commanded thrust
  until a speed sensor exists — it never pretends to be a measurement);
* abort when the estimate drifts off the leg's straight line more than
  `nav.gate_max_offset_m` (a cross current walking the vehicle away while
  the heading PID happily holds), when the uncertainty passes
  `nav.max_position_sigma_m`, or when the vehicle leaves
  `safety.geofence_radius_m` of the start point;
* the qualification run and task 2 **verify the gate crossing** at the end
  of the first leg: the estimate must be past `nav.gate_x_m` and inside the
  gate half width, or the run stops instead of claiming a passage that
  cannot be shown;
* a speed-over-ground sensor (DVL / sonar) plugs in as one callable and
  closes the current blind spot — `tests/test_faults.py` demonstrates both
  the blind spot and the fix.

It defaults to **off** so the pool-first behaviour is unchanged. Enable it
only after measuring `nav.speed_fwd_mps` in water (docs/TESTING.md, pool
protocol step 3).

## Task 2: Target Acquisition (run_task2.py)

Rulebook (SAUVC 2027): a green mat (8 m x 2 m) with four 60 cm drums — one
blue (30 pts), three red (10), one random red carries the 45 kHz pinger (50).
Drop ONE ball into a drum; only the first ball counts. This vehicle has no
camera or hydrophone yet, so the run is **dead reckoned**: timed legs from the
start line to a drum position you measure in the pool, hover, release, back
out of the zone (backing out matters — Task 3 only scores if the zone was
fully cleared first).

    COUNTDOWN -> ARM -> DESCEND -> LEG1 -> DESCEND2 -> LEG2 -> SETTLE -> DROP -> RETREAT -> DONE

* `LEG1` drives out at `transit_depth_m` (the navigation gate is on the pool
  floor, ~12 m out — pass through it on this leg).
* `DESCEND2` raises the target to `drop_depth_m` (skipped automatically in a
  shallow pool where the two depths are equal).
* `SETTLE` hovers over the drop point; `DROP` fires the dropper once, then
  `RETREAT` backs out shallower.
* Heading is locked at arming and held the whole run, same as qualification.

The dropper is `[dropper]` in `task2.toml`:

* `type = "mavlink"`: a hobby servo on a spare Pixhawk aux output, fired with
  MAV_CMD_DO_SET_SERVO. The output's `SERVOn_FUNCTION` must be 0 (disabled)
  or ArduSub will fight it — `python3 tools/set_pixhawk_params.py --set
  SERVO11_FUNCTION=0 --apply` (output 11 = AUX 3 by default).
* `type = "gpio"`: a solenoid / mosfet on a Pi BCM pin (gpiozero if installed,
  plain sysfs otherwise).
* `type = "none"`: dry run, only logs.

Tune `leg1_s`, `leg2_s` and the depths in the pool exactly like the
qualification legs. Try it first with `python3 run_task2.py --sim` (dropper
only logs). Safety is the same as the qualification run (kill file, Ctrl-C,
auto-aborts, mission timeout) but `max_depth_m` is deeper in `task2.toml`
because the drums sit on the floor — set it to your pool's floor depth minus
~0.1 m; touching the bottom is -5 pts and 10 s of contact aborts the attempt.

Tune `leg1_s`, `leg2_s` and the depths in the pool exactly like the
qualification legs. Try it first with `python3 run_task2.py --sim` (dropper
only logs). Safety is the same as the qualification run (kill file, Ctrl-C,
auto-aborts, mission timeout, mode watch, supervisor) but `max_depth_m` is
deeper in `task2.toml` because the drums sit on the floor — set it to your
pool's floor depth minus ~0.1 m; touching the bottom is -5 pts and 10 s of
contact aborts the attempt.

When a perception source is attached (the hydrophone interface in
`auv/perception.py`; the simulated one in tests), `LEG2` homes on fresh 45
kHz pinger bearings instead of trusting only the stopwatch — the timed leg
stays the fallback. `SETTLE`/`DROP` only actuate once, so the "first ball
counts" rule holds no matter how the approach was steered.

## Task 3: Target Reacquisition (run_task3.py, EXPERIMENTAL)

The rulebook task: after Target Acquisition, fully clear the target zone,
come back, pick up the dropped ball and hold it until the attempt ends. The
old "turn around and retrace timed legs" version did not implement that, so
`run_task3.py` now follows the rulebook flow:

    COUNTDOWN -> ARM -> DESCEND -> LEAVE -> CLEAR -> TURN -> APPROACH -> SEARCH -> GRASP -> HOLD -> DONE

* `LEAVE` + `CLEAR` — back out past the zone edge and wait there (the zone
  must be fully clear before reacquisition starts).
* `TURN` — face the zone; a turn that does not finish in time ends the run
  (`turn_fail_policy = "abort"`, default).
* `APPROACH` — dead-reckoned return leg.
* `SEARCH` — with a perception source, steer onto `ball` detections until
  one is inside `task3.grasp_range_m`; without one, a timed fallback leg and
  the run is marked a **REHEARSAL**.
* `GRASP` — close the manipulator (`auv/manipulator.py`), up to
  `grasp_retries`; a run without a confirmed grip never proceeds.
* `HOLD` — sit still and keep the grip for `hold_s` (rulebook: until the
  attempt ends — set it to the remaining game time on a real attempt).

There is no gripper and no camera yet, so by default this is a rehearsed
rulebook flow, not a scoring attempt — the log says so in the first line.

## Task 4: Communication & Localisation (run_task4.py, EXPERIMENTAL)

The rulebook task: three coloured flares stand in the arena; after
navigation the judge announces the bump order (e.g. R-B-Y) and the vehicle
must bump each flare in that order (20 pts each, +60 for the full order).
`run_task4.py` implements the sequence:

    COUNTDOWN -> ARM -> DESCEND -> TRANSIT -> (SCAN -> BUMP) x order -> DONE

* `SCAN` — steer onto fresh flare detections (`flare_red/yellow/blue`) and
  creep forward until inside `bump_range_m`; a flare not found within
  `scan_timeout_s` ends the run.
* `BUMP` — one firm forward pulse, then a short settle before the next flare.
* The order comes from `[task4] bump_order` (type it in from the ground
  station's config editor once the judge announces it).

There is no camera yet: on the real vehicle this is a logged REHEARSAL
(flares assumed straight ahead); in the simulator the full
perception-driven path runs end to end (`--sim`), including the missing-
flare abort.

## Live telemetry (watch the run from the laptop)

The vehicle is untethered, but it is on the pool's wifi. While a run is on,
it now broadcasts its status as small json packets over udp at
`[telemetry] hz` (default 5):

* vehicle side: `[telemetry]` in the toml — `host` (lan broadcast
  `255.255.255.255` by default, or the laptop's ip), `port` 14555. Send
  errors are counted and never touch the run; after 50 the broadcaster
  disables itself.
* laptop side: the web ground station's **telemetry** tab — hit
  *start listening*, and a depth gauge, a heading compass, a 2-minute depth
  chart, every value as a tile and the armed / state badges appear live,
  with every state change logged underneath. No ssh needed, so it keeps
  working while the vehicle swims away. (The tk window has the same tab in
  label form.)

Nothing to install on either side (plain udp + json). To try it with no
vehicle: run any `--sim` mission and `python3 tools/telemetry_replay.py` on
a logged csv, or point the replay at the laptop.

## After the run: tuning numbers from the csv

```bash
python3 tools/plot_log.py --summary                 # newest csv: states, tracking errors, loop rate
python3 tools/plot_log.py logs/run_x.csv --png tracking.png   # needs matplotlib
```
The summary prints how well depth and heading tracked their setpoints (mean
and rms error) and the achieved loop rate — enough to decide whether to
raise `kp` or `hover_bias` before the next run. The png draws depth /
heading / commands with the idle states shaded.

## Ground station (web gui in ur browser)

`ground_station/web_station.py` — open a page, get the whole ground station:
every button the old tk app had, plus live graphs, on any device on the wifi
(laptop, tablet, phone). The page talks to a small server on ur laptop; the
server talks ssh/sftp to the pi and listens to the vehicle's udp telemetry,
pushing everything to the page over a websocket. The browser never needs
paramiko — any device with a browser is an operator station.

```bash
cd ground_station
pip install -r requirements.txt      # paramiko + aiohttp
python3 web_station.py               # -> http://127.0.0.1:8090
python3 web_station.py --host 0.0.0.0 --port 8090   # reach it from the wifi
python3 web_station.py --tls-cert cert.pem --tls-key key.pem   # https
```

**Access model** — deliberately simple: there is NO web password. The single
credential is the pi's own ssh login (typed in the header, sent only to the
pi, never saved), because that is a password you have to use anyway:

* **The page is open; the vehicle is not.** Anyone on the network can open
  the dashboard, but every button is inert until Connect succeeds with the
  pi's ssh user + password. No ssh login, no control — the pi is the gate.
* **No arbitrary shell.** `/api/run` only executes commands configured as
  buttons (the dashboard's own mission buttons + the quick buttons u edit in
  the settings tab). The free-text command box is gone. Pixhawk parameter
  writes are regex-checked (no shell metacharacters), motor tests go through
  a validated endpoint.
* **Cross-site abuse is still blocked** (invisible, needs no password): every
  visitor gets an anonymous session whose CSRF token must accompany every
  POST, with a same-origin check — a hostile web page on ANOTHER site cannot
  drive ur sub through ur browser.
* **SSH host keys are pinned**, not blindly accepted: first connect saves the
  fingerprint to `ground_station/known_hosts` (logged loudly so u can verify
  it), later mismatches are refused. Set `strict_hostkey = true` in the
  settings to refuse even first connections until u pin keys on purpose.
* Optional **https** with `--tls-cert/--tls-key` — use it whenever the
  station is reachable beyond ur own machine, so the ssh password is not on
  the wifi in the clear. And keep the station on a wifi u control.

Even with all of this: only expose the station on a wifi u control.

The pi password and the sudo password live in memory only; settings persist
to `ground_station/ground_station_settings.json` with nothing password-ish
in it, same rule as the tk app.

What the page has, tab by tab:

* **run** — mission runs inside `tmux` (survive the ssh drop). The big
  button starts **run_all.py: every task, unattended** — and the single
  buttons start each runner with `--auto` (depth zeroed + countdown + start
  by themselves, so losing the wifi after launching changes nothing). The
  interactive backup runner is still there with its ENTER / GO buttons.
  Then: Ctrl-C, kill tmux, is-it-armed capture. Safety: ABORT (touch kill
  file), remove kill file, stream the run log into the console, pull the
  newest log + csv into ur browser downloads, reboot / shutdown the pi.
  Quick buttons (status, check link, check bar30, pixhawk params, tail logs,
  ip) are editable as JSON in the settings tab — and they are the command
  allowlist; there is no free-text shell box any more.
* **telemetry** — the vehicle's live status drawn, not just printed: a depth
  gauge with the setpoint and target marked, a heading compass with the
  setpoint needle, a 2-minute depth chart, every value as a tile, armed /
  state badges and the state-change log. No ssh — only the udp stream, so
  it keeps working while the vehicle swims away.
* **files** — browse the pi's folders (click to walk in, up button to walk
  out), edit a file in the page (save writes it back with a `.bak` backup),
  push one file or a whole folder (webkitdirectory; same-name files get
  overwritten, .git/.venv etc are just not picked if u keep them out of the
  folder), pull = browser download, delete with confirm.
* **config** — `config.toml`, `task2.toml`, `task3.toml` (or any path) as
  editable value boxes. Save writes only the lines u changed, keeps the
  comments, refuses invalid values, makes a `.bak` first. This is how u
  change depth target, powers, gains, leg times from the pool deck.
* **thrusters** — per motor: flip direction (`MOT_n_DIRECTION` cw/ccw),
  spin test at 15 % for 3 s (disarmed only, vehicle in water), set the
  output trim (`SERVO(n+2)_TRIM`). Plus the standard parameter batch and a
  get/set box for any single parameter (write asks for confirm).
* **wifi** — scan networks, pick one from the list, type the password,
  connect. The switch runs detached on the pi so it survives the ssh drop;
  reconnect ~15 s later. Set the sudo password in settings if it needs root.
* **settings** — python on the pi, pixhawk url, wifi interface, ssh key
  file, sudo password, telemetry udp port, quick-buttons JSON.

Every command and its output land in the console panel at the bottom (the
same text the tk app showed), and the websocket reconnects itself if the
page was asleep. Open the page twice (laptop + tablet) and both see the
same stream.

Try it with no pi: `python3 fake_pi.py` starts a fake pi on 127.0.0.1:2222
(user pi, password demo) with a real shell + sftp, so every button works
except the hardware ones. `tools/telemetry_replay.py` feeds the telemetry
tab from a logged csv. Or run a sim mission (`python3 run_mission.py --sim`)
with `[telemetry] host` pointed at the laptop and watch the graphs move.

### The old tk window (offline fallback)

`ground_station/ground_station.py` still works exactly as before — same
tabs, same behaviour, for a laptop with no browser or when u want a plain
window without a server. Both stations share the ssh layer, settings and
toml helpers in `ground_station/station_core.py`, so a fix lands in both at
once. Needs `pip install paramiko` (tkinter ships with python):

```bash
python3 ground_station.py        # or: python3 fake_pi.py to try it with no pi
```

Set host / port / user / password at the top (or a key file in settings) and
hit Connect. The **remote dir** field is the repo path on the pi — every
button does `cd` there first.

## Safety

* **Never arms on its own.** Press Enter to zero depth, then type `GO`
  exactly. A `start_delay_s` countdown (10 s) follows with the thrusters disarmed.
* **Kill paths** (any one stops thrust and force-disarms):
  1. The physical kill switch (required by the rules; the real safety device).
  2. `Ctrl-C` in the terminal, or `kill <pid>` (SIGTERM).
  3. `touch /tmp/auv_kill` from any shell. The program refuses to start while this file exists.
* **Automatic aborts** (checked every tick by the mission loop *and*
  independently by the supervisor thread, so a stuck mission loop still gets
  disarmed): mission timeout, Pixhawk heartbeat lost (3 s), depth or
  attitude data older than 1 s, depth beyond `max_depth_m` (1.0 m for the
  qualification run), roll or pitch beyond 45 deg, depth not reached within
  the descend timeout, the autopilot disarming (kill switch or failsafe),
  **an unexpected flight mode after arming** (`strict_mode_watch`), **a turn
  that does not finish in time** (`turn_fail_policy = "abort"` default),
  arming refused, any exception.
* **Position supervision** (when `[nav] enabled`): off the leg's line beyond
  `gate_max_offset_m`, position estimate too uncertain, or outside the
  `geofence_radius_m` — abort instead of driving on a guess.
* **The supervisor can act without the mission**: if the mission loop stops
  stepping while a fault is active for `supervisor_stall_s` (5 s), the
  supervisor thread force-disarms the vehicle itself.
* On abort and at the end: neutral thrust, then force-disarm (sent 3 times). The
  vehicle **must be positively buoyant** so it floats up when disarmed.

## Things still guessed (check them in the pool)

* `forward_power`, `turn_rate_dps`, `hover_bias` and every PID gain are
  simulator values only.
* Depth: target 0.45 m (hull centre), abort at 1.0 m. If your hull is tall,
  change both in `config.toml`.
* `turn_direction = "cw"` follows the video rule. The qualification run itself
  only needs a U-turn.
* `nav.speed_fwd_mps` / `speed_lat_mps` are guesses — until they are measured
  in water, keep `nav.enabled = false`; the gate check is only as honest as
  the speed behind it.
* The whole autonomy layer, the security layer and the mission state machines
  are SIM-TESTED. docs/TESTING.md's pool protocol is the path from here to
  HARDWARE-TESTED.

## What changed in this version

Coming from the baseline repo (arkoacharya/BengalSub_SAUVC)? Read
[COMPARISON.md](COMPARISON.md) first — it maps every file of both repos.
The full change lists are in [CHANGELOG.md](CHANGELOG.md). The short version
of v3.1 (the vision + full-autonomy release):

* **Computer vision** (`auv/vision.py` + four tools): threaded camera capture,
  a trained YOLO detector or the honest HSV colour fallback, pixel boxes ->
  bearing/range detections, expiry when objects leave the frame. Train on
  your own gate photos: capture -> label -> train -> `models/vision.pt`.
* **Full autonomy**: `--auto` on every runner (zero depth + GO by
  themselves) and `run_all.py` (all tasks back-to-back, waits for the
  surface between tasks, keeps going when one task aborts). Made for the
  ssh-then-no-connection reality of an untethered run.
* **Ground station**: a "start ALL missions (full auto)" button plus
  auto-capable per-mission buttons (still allowlisted, still login-gated).
* **Missions use the camera**: gate centring on the first legs (both posts
  required), drum steering on task 2's second leg, task 3 SEARCH creeps onto
  the visible ball (and now actually polls its perception source - a bug),
  task 4 SCAN unchanged (it already steered on detections).
* **Task 3 geometry fix**: after a task-2 retreat the vehicle faces the zone,
  so `task3.turn_deg` now defaults to 0 (was 180 = facing AWAY from the
  zone); set 180 only if you deploy it facing away.
* **Config inheritance**: task2.toml / task3.toml inherit everything they do
  not override from config.toml (so [vision]/[autonomy] are tuned once).
* The old interactive runners are kept as `backup_run_*.py`, byte-identical.
* 175 offline tests: vision, run_all planning/surfacing, config
  inheritance, ground-station button sync.

The short version of v3.0 (the audit-fix release):

* **Security (P0)**: web ground station now has login + sessions + CSRF +
  origin checks + rate limiting + viewer/operator roles, an allowlisted
  command surface (no arbitrary shell), SSH host-key pinning instead of
  accept-anything, and optional HTTPS.
* **Autonomy (P1)**: localisation estimate + navigation supervision
  (cross-track / uncertainty / geofence) with gate-crossing verification;
  an independent safety supervisor thread that force-disarms a stuck mission
  loop; active flight-mode watch; failed turns end the run by default.
* **Real competition tasks (P1)**: task 3 rewritten as actual Target
  Reacquisition (leave → clear → reacquire → grasp → hold), task 4 added
  (flare bump sequence), task 2 steerable by pinger bearings; camera /
  hydrophone / gripper are honest interfaces, and runs without them are
  labelled REHEARSALS — never claimed as scoring attempts.
* **Actuators + sim (P2)**: dropper command/actuator/physical confirmation
  chain; simulator realism knobs (currents, sensor noise, comm drop-out,
  thruster asymmetry) with a fault-injection test suite that documents how
  the system fails.
* **CI + preflight (P2)**: python 3.9 job fixed (pinned to ubuntu-22.04);
  preflight verifies the ArduSub failsafe parameters read-only.
* **Docs**: docs/ARCHITECTURE.md, MISSIONS.md, INTERFACES.md, TESTING.md;
  status labels everywhere; COMPARISON.md no longer claims independence.

And the earlier v2 + v2.1 highlights: web ground station + live telemetry,
preflight / plot_log tools, the BaseMission refactor, CI and a Makefile.
175 offline tests total: `python3 -m unittest discover -s tests -v`
(or `make test`).
