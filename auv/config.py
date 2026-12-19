"""Load config.toml into typed dataclasses. Unknown keys are an error so typos are caught."""
from __future__ import annotations

import sys
from dataclasses import dataclass, field, fields

if sys.version_info >= (3, 11):
    import tomllib
else:  # Jetson JetPack 5/6 ships Python 3.8/3.10: use the tomli backport
    import tomli as tomllib


PRESSURE_MSGS = ("SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3")
CONTROL_MODES = ("autopilot", "companion")
DEPTH_SOURCES = ("i2c", "mavlink")


@dataclass
class LinkCfg:
    url: str = "/dev/ttyACM0"
    baud: int = 115200
    pressure_msg: str = "auto"
    source_system: int = 255
    source_component: int = 191


@dataclass
class DepthCfg:
    mode: str = "companion"
    source: str = "i2c"
    i2c_bus: int = 1
    bar30_model: str = "auto"
    water_density: float = 997.0
    target_m: float = 0.45
    descent_rate_mps: float = 0.15
    tolerance_m: float = 0.07
    settle_s: float = 2.0
    kp: float = 1.6
    ki: float = 0.25
    kd: float = 0.9
    i_limit: float = 0.3
    max_out: float = 0.6
    hover_bias: float = 0.0


@dataclass
class HeadingCfg:
    mode: str = "companion"
    kp: float = 0.012
    ki: float = 0.003
    kd: float = 0.004
    rate_ff: float = 0.015
    i_limit: float = 0.15
    max_out: float = 0.5
    tolerance_deg: float = 5.0


@dataclass
class MissionCfg:
    start_delay_s: float = 10.0
    descend_timeout_s: float = 25.0
    forward1_s: float = 15.0
    forward_power: float = 0.5
    stop_s: float = 3.0
    turn_deg: float = 180.0
    turn_direction: str = "cw"
    turn_rate_dps: float = 30.0
    turn_settle_s: float = 1.0
    turn_timeout_s: float = 20.0
    forward2_s: float = 15.0
    final_stop_s: float = 2.0
    mission_timeout_s: float = 100.0
    # what to do when the heading loop does not reach the turn goal in time:
    # "abort"    end the run: the next leg would drive in the wrong direction
    # "continue" log a warning and carry on anyway (discouraged; pool testing
    #            only, and then only with a diver/spoter ready to grab it)
    turn_fail_policy: str = "abort"


@dataclass
class SafetyCfg:
    kill_file: str = "/tmp/auv_kill"
    sensor_timeout_s: float = 1.0
    heartbeat_timeout_s: float = 3.0
    max_depth_m: float = 1.0
    max_tilt_deg: float = 45.0
    arm_timeout_s: float = 5.0
    loop_hz: float = 20.0
    # abort if ArduSub leaves the flight mode we armed into (a mode change
    # after arming means something else is commanding the vehicle)
    strict_mode_watch: bool = True
    mode_change_grace_s: float = 1.0   # ignore mode churn right after arming
    # estimated distance from the start point beyond which the safety
    # supervisor aborts (needs the nav localisation layer). 0 = disabled.
    geofence_radius_m: float = 0.0
    # the independent supervisor (auv/supervisor.py) force-disarms when the
    # mission loop has not stepped for this long while a fault is active
    supervisor_stall_s: float = 5.0


@dataclass
class DropperCfg:
    # ball dropper actuator. "mavlink" = servo on a spare pixhawk aux output
    # (DO_SET_SERVO, SERVOn_FUNCTION must be 0), "gpio" = pin on the pi
    # (solenoid / mosfet), "none" = dry run, only logs
    type: str = "mavlink"
    output: int = 11               # change: aux output number the dropper servo is on
    pwm_hold: float = 1500.0       # change: servo pwm while holding the ball
    pwm_release: float = 1900.0    # change: servo pwm that lets the ball go
    return_servo: bool = True      # move back to hold pwm after the drop
    gpio_pin: int = 17             # change: bcm pin number for type = "gpio"
    pulse_s: float = 0.3           # gpio only: how long the pin stays on after fire()
                                   # (0 = stay on until hold(), the old behaviour)
    feedback_pin: int = 0          # gpio only: bcm pin of a release limit switch
                                   # (0 = none: physical release stays unobservable)


@dataclass
class Task2Cfg:
    # target acquisition legs. all dead reckon (no camera yet), tune in the pool.
    # defaults sit inside the qualification run's 1.0 m depth limit so both
    # config files validate; task2.toml sets the real (deeper) numbers.
    transit_depth_m: float = 0.45  # change: depth on the way out (nav gate is on the floor)
    drop_depth_m: float = 0.6      # change: depth hovering over the drums
    descend_timeout_s: float = 40.0
    descend2_timeout_s: float = 40.0   # abort if the deeper drop depth not reached
    leg1_s: float = 14.0           # change: fwd time to get thru the gate area (~12 m)
    leg1_power: float = 0.5
    leg2_s: float = 20.0           # change: fwd time from gate to over the drum
    leg2_power: float = 0.5
    settle_s: float = 4.0          # hover before the drop so depth hold locks on
    drop_settle_s: float = 2.0     # stay still after release so the ball sinks clean
    retreat_s: float = 6.0         # back out of the zone (task 3 needs it cleared)
    retreat_power: float = -0.4    # negative = backwards
    retreat_depth_m: float = 0.2   # come up a bit while backing out
    mission_timeout_s: float = 150.0
    # with a hydrophone perception source (auv/perception.py) attached, LEG2
    # steers onto the pinger bearing for at most this long before giving up
    # and falling back to the timed leg. 0 = never steer on the bearing.
    acquire_timeout_s: float = 30.0


@dataclass
class Task3Cfg:
    # target reacquisition (EXPERIMENTAL: the pickup needs a gripper + camera
    # that do not exist yet; the interfaces are ready, see docs/INTERFACES.md).
    # rulebook flow: leave the target zone, come back, find the dropped ball,
    # pick it up and hold it until the attempt ends. without perception the
    # reacquire/approach states fall back to timed dead reckoning and the run
    # is labelled as a rehearsal, not a scoring attempt.
    leave_depth_m: float = 0.45    # change: depth for leaving and coming back
    leave1_s: float = 6.0          # change: fwd time to fully clear the zone
    leave1_power: float = -0.4     # continue the task 2 retreat direction
    leave2_s: float = 6.0          # change: extra clearance hold before returning
    leg1_s: float = 14.0           # change: timed fallback for the last part
    leg1_power: float = 0.5
    leg2_s: float = 20.0           # change: timed fallback for the first part
    leg2_power: float = 0.5
    turn_deg: float = 0.0          # after a task-2 retreat the vehicle is
                                   # already facing the zone; set 180 only if
                                   # it is deployed facing away
    turn_direction: str = "cw"     # turn to face the target zone again
    turn_rate_dps: float = 30.0
    turn_settle_s: float = 1.0
    turn_timeout_s: float = 20.0
    turn_fail_policy: str = "abort"
    reacquire_timeout_s: float = 40.0   # give up the search after this
    approach_timeout_s: float = 30.0
    grasp_range_m: float = 0.8    # ball closer than this = close enough to grab
    grasp_retries: int = 3
    hold_s: float = 30.0           # hold the ball this long at the end
                                   # (rulebook: until the attempt ends)
    mission_timeout_s: float = 180.0


@dataclass
class Task4Cfg:
    # communication & localisation skeleton (EXPERIMENTAL: needs the camera).
    # three coloured flares stand somewhere in the arena; after navigation the
    # judge gives the required bump order (e.g. "R-Y-B"). the vehicle finds
    # each flare with a perception source, drives to it and bumps it in order.
    transit_depth_m: float = 0.45  # change: depth while searching
    transit_s: float = 15.0        # change: fwd time into the arena
    transit_power: float = 0.5
    scan_timeout_s: float = 60.0   # max time to find each flare
    bump_range_m: float = 1.2      # closer than this = bump it
    bump_power_s: float = 1.5      # short forward pulse for the bump
    settle_s: float = 2.0          # pause between flares so the camera settles
    mission_timeout_s: float = 150.0
    bump_order: str = "RBY"        # change: the order the judge announces


@dataclass
class VisionCfg:
    # on-board camera + detection (auv/vision.py). disabled = missions behave
    # exactly as before (no camera is even opened). when enabled, a background
    # thread grabs frames and produces Detection objects; missions steer on
    # them when they can and fall back to their timed legs when they cannot.
    enabled: bool = False
    model: str = "models/vision.pt"   # trained YOLO weights (tools/train_vision.py);
                                      # missing/unloadable -> HSV colour fallback
    camera: str = "auto"              # "auto" (picamera2 then v4l), "picamera2" or "v4l2"
    device_index: int = 0             # v4l2 camera number: /dev/video0 = 0
    image_width: int = 640
    image_height: int = 480
    fov_h_deg: float = 62.0           # GUESS: horizontal field of view of the lens
                                      # (measure it in the pool; the range estimate
                                      # is only as good as this number)
    fps: float = 10.0                 # detector rate cap (camera thread)
    min_confidence: float = 0.45      # detections below this are dropped
    frame_timeout_s: float = 2.0      # no fresh frame this long -> source unhealthy
    smooth_n: int = 5                 # bearing/range smoothing window (detections)
    max_range_m: float = 8.0          # ignore detections farther than this
    # real-world sizes used to turn a bounding box into a range estimate
    gate_post_height_m: float = 0.60
    drum_height_m: float = 0.60
    flare_height_m: float = 0.80
    ball_diameter_m: float = 0.04
    # mission helpers: nudge the heading setpoint toward the gate centre when
    # BOTH posts are visible (first leg of the qualification run / task 2),
    # and toward a drum on task 2's second leg when no pinger bearing exists
    steer_gate: bool = True
    gate_steer_max_step_deg: float = 8.0
    steer_drum: bool = True
    # what untrained colours mean for the HSV fallback (no model on board):
    # "gate"  red -> gate_red, green -> gate_green (the gate posts)
    # "flare" red/yellow/blue -> the three flares
    # "drum"  red/blue -> drum_red / drum_blue
    # "off"   no fallback: no model, no vision
    hsv_color_map: str = "gate"


@dataclass
class AutonomyCfg:
    # run_all.py (the full-competition unattended run). start it over ssh in
    # tmux, lose the ssh session, and it still does every task by itself.
    order: list = field(default_factory=lambda: ["qual", "task2", "task3", "task4"])
    continue_on_abort: bool = True    # one task failing does not stop the rest
    between_tasks_s: float = 20.0     # surfaced hold between two tasks
    surface_wait_timeout_s: float = 180.0   # give up waiting for the float-up


@dataclass
class NavCfg:
    # localisation + navigation layer (auv/localisation.py, auv/navigation.py).
    # disabled = missions behave exactly like before (pure timed legs). when
    # enabled, forward legs track a cross-track estimate and the qualification
    # run / task 2 verify the gate crossing before continuing.
    enabled: bool = False
    speed_fwd_mps: float = 0.8     # GUESS: ground speed at fwd power 1.0
    speed_lat_mps: float = 0.5     # GUESS: ground speed at lateral power 1.0
    drift_frac: float = 0.15       # fraction of speed that becomes position error
    max_position_sigma_m: float = 1.5   # abort when the estimate is this uncertain
    gate_halfwidth_m: float = 0.75 # the gate is 150 cm wide
    gate_max_offset_m: float = 0.6 # |lateral offset| allowed while crossing
    gate_x_m: float = 12.0         # distance from the start line to the gate


@dataclass
class SimCfg:
    # realism knobs for auv/sim.py (all default to 0 = the old deterministic
    # sim, so unit tests stay stable). used by --sim runs and fault tests.
    current_x_mps: float = 0.0     # world-frame water current
    current_y_mps: float = 0.0
    current_gust_mps: float = 0.0  # random-walk gust magnitude on top
    depth_noise_m: float = 0.0     # 1-sigma sensor noise on depth
    depth_bias_m: float = 0.0      # constant sensor bias
    heading_noise_deg: float = 0.0
    thrust_fwd_scale: float = 1.0  # thruster asymmetry (forward thrust scale)
    thrust_rev_scale: float = 1.0
    comm_drop_prob: float = 0.0    # per-poll chance that telemetry is stale
    comm_delay_s: float = 0.0      # extra age painted on sensor timestamps
    dropper_fail_prob: float = 0.0 # chance the (sim) dropper does not confirm
    seed: int = 1


@dataclass
class PreflightCfg:
    # which ArduSub failsafe parameters tools/preflight.py verifies. these are
    # report + warn checks against the values from ArduSub's own docs; change
    # them here if the team deliberately configured differently.
    verify_failsafe_params: bool = True
    fs_pilot_timeout_max_s: float = 3.0   # FS_PILOT_TIMEOUT must be <= this
    require_fs_pilot_input: bool = True   # FS_PILOT_INPUT != Disabled (disarm or warn)
    require_fs_ekf_action: bool = True    # FS_EKF_ACTION != Disabled
    require_fs_crash_check: bool = False  # warn only by default
    require_fs_leak: bool = False         # only meaningful with a leak sensor


@dataclass
class TelemetryCfg:
    # live run status for the ground station's telemetry tab: one small json
    # line over udp every 1/hz while a run is on, so the laptop can watch the
    # vehicle with no tether. host "255.255.255.255" = lan broadcast; the
    # laptop's own ip works too (unicast). losing packets is fine (udp).
    enabled: bool = True
    host: str = "255.255.255.255"
    port: int = 14555
    hz: float = 5.0


@dataclass
class Config:
    link: LinkCfg = field(default_factory=LinkCfg)
    depth: DepthCfg = field(default_factory=DepthCfg)
    heading: HeadingCfg = field(default_factory=HeadingCfg)
    mission: MissionCfg = field(default_factory=MissionCfg)
    safety: SafetyCfg = field(default_factory=SafetyCfg)
    dropper: DropperCfg = field(default_factory=DropperCfg)
    task2: Task2Cfg = field(default_factory=Task2Cfg)
    task3: Task3Cfg = field(default_factory=Task3Cfg)
    task4: Task4Cfg = field(default_factory=Task4Cfg)
    nav: NavCfg = field(default_factory=NavCfg)
    vision: VisionCfg = field(default_factory=VisionCfg)
    autonomy: AutonomyCfg = field(default_factory=AutonomyCfg)
    sim: SimCfg = field(default_factory=SimCfg)
    preflight: PreflightCfg = field(default_factory=PreflightCfg)
    telemetry: TelemetryCfg = field(default_factory=TelemetryCfg)

    @property
    def flight_mode(self) -> str:
        """ArduSub mode for the run: ALT_HOLD when ArduSub holds depth, else STABILIZE."""
        return "ALT_HOLD" if self.depth.mode == "autopilot" else "STABILIZE"

    def validate(self) -> None:
        d, m, s = self.depth, self.mission, self.safety
        for name, mode in (("depth", d.mode), ("heading", self.heading.mode)):
            _require(mode in CONTROL_MODES, f'{name}.mode must be one of {CONTROL_MODES}')
        _require(d.source in DEPTH_SOURCES, f"depth.source must be one of {DEPTH_SOURCES}")
        _require(d.bar30_model in ("auto", "30ba", "02ba"),
                 'depth.bar30_model must be "auto", "30ba" or "02ba"')
        _require(d.mode != "autopilot" or d.source == "mavlink",
                 'depth.mode = "autopilot" (ALT_HOLD) needs the Bar30 on the Pixhawk: '
                 'set depth.source = "mavlink"')
        _require(self.heading.mode != "autopilot" or d.mode == "autopilot",
                 'heading.mode = "autopilot" needs depth.mode = "autopilot": ArduSub '
                 'only takes a heading target (SET_ATTITUDE_TARGET) in ALT_HOLD')
        _require(d.source != "i2c" or self.link.source_system == 255,
                 'link.source_system must stay 255: ArduSub only accepts MANUAL_CONTROL '
                 'from SYSID_MYGCS and its GCS failsafe watches this heartbeat')
        _in_range(d.target_m, 0.1, 10.0, "depth.target_m")
        _require(d.target_m < s.max_depth_m,
                 f"depth.target_m ({d.target_m}) must be below safety.max_depth_m ({s.max_depth_m})")
        _in_range(d.tolerance_m, 0.01, 0.5, "depth.tolerance_m")
        _in_range(d.descent_rate_mps, 0.02, 0.5, "depth.descent_rate_mps")
        _in_range(d.i2c_bus, 0, 64, "depth.i2c_bus")
        for g in ("kp", "ki", "kd"):
            _nonneg(getattr(d, g), f"depth.{g}")
        _in_range(d.i_limit, 0.0, d.max_out, "depth.i_limit (must be <= depth.max_out)")
        _in_range(d.max_out, 0.05, 1.0, "depth.max_out")
        for g in ("kp", "ki", "kd", "rate_ff"):
            _nonneg(getattr(self.heading, g), f"heading.{g}")
        h = self.heading
        _in_range(h.i_limit, 0.0, h.max_out, "heading.i_limit (must be <= heading.max_out)")
        _in_range(h.max_out, 0.05, 1.0, "heading.max_out")
        _in_range(h.tolerance_deg, 0.5, 45.0, "heading.tolerance_deg")
        lk = self.link
        _pos(lk.baud, "link.baud")
        _in_range(lk.source_system, 1, 255, "link.source_system")
        _in_range(lk.source_component, 1, 255, "link.source_component")
        _require(lk.pressure_msg in PRESSURE_MSGS + ("auto",),
                 f"link.pressure_msg must be auto or one of {PRESSURE_MSGS}")

        _in_range(s.sensor_timeout_s, 0.1, 10.0, "safety.sensor_timeout_s")
        _in_range(s.heartbeat_timeout_s, 0.1, 30.0, "safety.heartbeat_timeout_s")
        _in_range(s.max_depth_m, 0.3, 10.0, "safety.max_depth_m")
        _in_range(s.max_tilt_deg, 10.0, 89.0, "safety.max_tilt_deg")
        _in_range(s.arm_timeout_s, 1.0, 30.0, "safety.arm_timeout_s")
        _in_range(s.loop_hz, 5.0, 100.0, "safety.loop_hz")
        _nonneg(s.geofence_radius_m, "safety.geofence_radius_m")
        _nonneg(s.mode_change_grace_s, "safety.mode_change_grace_s")
        _require(bool(s.kill_file), "safety.kill_file must not be empty")

        _in_range(m.start_delay_s, 0.0, 60.0, "mission.start_delay_s")
        for k in ("descend_timeout_s", "forward1_s", "stop_s", "turn_timeout_s",
                  "forward2_s", "final_stop_s", "mission_timeout_s"):
            _pos(getattr(m, k), f"mission.{k}")
        _in_range(m.forward_power, 0.0, 1.0, "mission.forward_power")
        _in_range(m.turn_deg, 1.0, 360.0, "mission.turn_deg")
        _in_range(m.turn_rate_dps, 1.0, 120.0, "mission.turn_rate_dps")
        _nonneg(m.turn_settle_s, "mission.turn_settle_s")
        _require(m.turn_direction in ("cw", "ccw"), 'mission.turn_direction must be "cw" or "ccw"')
        _require(m.turn_fail_policy in ("abort", "continue"),
                 'mission.turn_fail_policy must be "abort" or "continue"')
        legs = (m.start_delay_s + m.descend_timeout_s + m.forward1_s + m.stop_s
                + m.turn_timeout_s + m.forward2_s + m.final_stop_s)
        _require(m.mission_timeout_s >= m.forward1_s + m.forward2_s,
                 "mission.mission_timeout_s is shorter than the two forward legs")
        _require(m.mission_timeout_s <= legs + 60,
                 "mission.mission_timeout_s is far longer than the mission; lower it")

        t, dr = self.task2, self.dropper
        _require(dr.type in ("mavlink", "gpio", "none"), 'dropper.type must be "mavlink", "gpio" or "none"')
        _in_range(dr.output, 1, 16, "dropper.output")
        _in_range(dr.pwm_hold, 1000.0, 2000.0, "dropper.pwm_hold")
        _in_range(dr.pwm_release, 1000.0, 2000.0, "dropper.pwm_release")
        _nonneg(dr.pulse_s, "dropper.pulse_s")
        _nonneg(dr.gpio_pin, "dropper.gpio_pin")
        _in_range(t.leg1_power, 0.0, 1.0, "task2.leg1_power")
        _in_range(t.leg2_power, 0.0, 1.0, "task2.leg2_power")
        # 0 is allowed: it means "stop and stay in place" for the retreat leg
        _in_range(t.retreat_power, -1.0, 0.0, "task2.retreat_power (negative = backwards, 0 = stay)")
        _pos(t.descend_timeout_s, "task2.descend_timeout_s")
        _pos(t.descend2_timeout_s, "task2.descend2_timeout_s")
        _pos(t.leg1_s, "task2.leg1_s")
        _pos(t.leg2_s, "task2.leg2_s")
        _nonneg(t.settle_s, "task2.settle_s")
        _nonneg(t.drop_settle_s, "task2.drop_settle_s")
        _nonneg(t.retreat_s, "task2.retreat_s")
        _pos(t.mission_timeout_s, "task2.mission_timeout_s")
        _nonneg(t.acquire_timeout_s, "task2.acquire_timeout_s")
        _in_range(t.transit_depth_m, 0.1, s.max_depth_m - 1e-6, "task2.transit_depth_m")
        _require(t.drop_depth_m >= t.transit_depth_m, "task2.drop_depth_m must be >= transit_depth_m")
        _require(t.drop_depth_m < s.max_depth_m, "task2.drop_depth_m must be below safety.max_depth_m")
        _require(t.retreat_depth_m < s.max_depth_m, "task2.retreat_depth_m must be below safety.max_depth_m")
        _require(t.mission_timeout_s >= t.leg1_s + t.leg2_s,
                 "task2.mission_timeout_s is shorter than the two legs")

        t3 = self.task3
        for k in ("leg1_s", "leg2_s", "reacquire_timeout_s", "approach_timeout_s",
                  "hold_s", "mission_timeout_s", "turn_timeout_s"):
            _pos(getattr(t3, k), f"task3.{k}")
        _nonneg(t3.leave1_s, "task3.leave1_s")
        _nonneg(t3.leave2_s, "task3.leave2_s")
        _in_range(t3.leave1_power, -1.0, 1.0, "task3.leave1_power")
        _in_range(t3.leg1_power, 0.0, 1.0, "task3.leg1_power")
        _in_range(t3.leg2_power, 0.0, 1.0, "task3.leg2_power")
        _require(t3.turn_direction in ("cw", "ccw"), 'task3.turn_direction must be "cw" or "ccw"')
        _require(t3.turn_fail_policy in ("abort", "continue"),
                 'task3.turn_fail_policy must be "abort" or "continue"')
        _in_range(t3.turn_deg, 0.0, 360.0, "task3.turn_deg (0 = no turn: the "
                  "vehicle backs out facing the zone)")
        _in_range(t3.leave_depth_m, 0.1, s.max_depth_m - 1e-6, "task3.leave_depth_m")
        _require(t3.mission_timeout_s >= t3.leg1_s + t3.leg2_s,
                 "task3.mission_timeout_s is shorter than the two legs")
        _nonneg(t3.grasp_retries, "task3.grasp_retries")

        t4 = self.task4
        _pos(t4.transit_s, "task4.transit_s")
        _pos(t4.scan_timeout_s, "task4.scan_timeout_s")
        _pos(t4.mission_timeout_s, "task4.mission_timeout_s")
        _in_range(t4.transit_power, 0.0, 1.0, "task4.transit_power")
        _in_range(t4.transit_depth_m, 0.1, s.max_depth_m - 1e-6, "task4.transit_depth_m")
        _pos(t4.bump_range_m, "task4.bump_range_m")
        _pos(t4.bump_power_s, "task4.bump_power_s")
        _nonneg(t4.settle_s, "task4.settle_s")
        order = t4.bump_order.upper()
        _require(order and set(order) <= set("RYB") and len(set(order)) == len(order),
                 'task4.bump_order must be 1-3 unique letters from R, Y, B (e.g. "RBY")')

        nv = self.nav
        _in_range(nv.speed_fwd_mps, 0.05, 2.0, "nav.speed_fwd_mps")
        _in_range(nv.speed_lat_mps, 0.0, 2.0, "nav.speed_lat_mps")
        _in_range(nv.drift_frac, 0.0, 0.9, "nav.drift_frac")
        _in_range(nv.max_position_sigma_m, 0.2, 10.0, "nav.max_position_sigma_m")
        _in_range(nv.gate_halfwidth_m, 0.3, 2.0, "nav.gate_halfwidth_m")
        _in_range(nv.gate_max_offset_m, 0.1, 5.0, "nav.gate_max_offset_m")
        _in_range(nv.gate_x_m, 1.0, 60.0, "nav.gate_x_m")
        _require(nv.gate_max_offset_m <= nv.gate_halfwidth_m,
                 "nav.gate_max_offset_m cannot be wider than nav.gate_halfwidth_m")

        vs = self.vision
        _require(vs.camera in ("auto", "picamera2", "v4l2"),
                 'vision.camera must be "auto", "picamera2" or "v4l2"')
        _nonneg(vs.device_index, "vision.device_index")
        _in_range(vs.image_width, 160, 4096, "vision.image_width")
        _in_range(vs.image_height, 120, 4096, "vision.image_height")
        _in_range(vs.fov_h_deg, 20.0, 180.0, "vision.fov_h_deg")
        _in_range(vs.fps, 0.5, 60.0, "vision.fps")
        _in_range(vs.min_confidence, 0.05, 0.99, "vision.min_confidence")
        _in_range(vs.frame_timeout_s, 0.2, 30.0, "vision.frame_timeout_s")
        _in_range(vs.smooth_n, 1, 30, "vision.smooth_n")
        _in_range(vs.max_range_m, 0.5, 30.0, "vision.max_range_m")
        for k in ("gate_post_height_m", "drum_height_m", "flare_height_m", "ball_diameter_m"):
            _pos(getattr(vs, k), f"vision.{k}")
        _in_range(vs.gate_steer_max_step_deg, 0.5, 45.0, "vision.gate_steer_max_step_deg")
        _require(vs.hsv_color_map in ("gate", "flare", "drum", "off"),
                 'vision.hsv_color_map must be "gate", "flare", "drum" or "off"')
        _require(vs.model.endswith(".pt"), "vision.model must point to a .pt weights file")

        au = self.autonomy
        known = ("qual", "task2", "task3", "task4")
        _require(1 <= len(au.order) <= 4, "autonomy.order must list 1-4 tasks")
        _require(all(t in known for t in au.order),
                 f"autonomy.order entries must be chosen from {known}")
        _require(len(set(au.order)) == len(au.order), "autonomy.order must not repeat a task")
        _nonneg(au.between_tasks_s, "autonomy.between_tasks_s")
        _pos(au.surface_wait_timeout_s, "autonomy.surface_wait_timeout_s")

        sm = self.sim
        for k in ("current_x_mps", "current_y_mps", "current_gust_mps", "depth_noise_m",
                  "depth_bias_m", "heading_noise_deg", "comm_delay_s", "dropper_fail_prob"):
            _nonneg(getattr(sm, k), f"sim.{k}")
        _in_range(sm.thrust_fwd_scale, 0.1, 2.0, "sim.thrust_fwd_scale")
        _in_range(sm.thrust_rev_scale, 0.1, 2.0, "sim.thrust_rev_scale")
        _in_range(sm.comm_drop_prob, 0.0, 1.0, "sim.comm_drop_prob")

        pf = self.preflight
        _pos(pf.fs_pilot_timeout_max_s, "preflight.fs_pilot_timeout_max_s")

        tm = self.telemetry
        _in_range(tm.port, 1024, 65535, "telemetry.port")
        _in_range(tm.hz, 0.5, 20.0, "telemetry.hz")
        _require(bool(tm.host), "telemetry.host must not be empty")


def _require(cond: bool, msg: str) -> None:
    if not cond:
        raise ValueError(msg)


def _in_range(v: float, lo: float, hi: float, name: str) -> None:
    _require(lo <= v <= hi, f"{name} must be within {lo}..{hi}, not {v}")


def _pos(v: float, name: str) -> None:
    _require(v > 0, f"{name} must be > 0, not {v}")


def _nonneg(v: float, name: str) -> None:
    _require(v >= 0, f"{name} must be >= 0, not {v}")


def _fill(dc_type, data: dict, section: str):
    known = {f.name: f for f in fields(dc_type)}
    unknown = set(data) - set(known)
    if unknown:
        raise ValueError(f"[{section}] unknown keys: {sorted(unknown)}")
    obj = dc_type()
    for k, v in data.items():
        default = getattr(obj, k)
        setattr(obj, k, type(default)(v) if not isinstance(default, str) else str(v))
    return obj


def load(path: str, base: str | None = None) -> Config:
    """Load a task toml into a Config. With `base`, keys of `base` (normally
    config.toml) are inherited first and the task file overrides per key, so
    [vision]/[autonomy] tuned once in config.toml also drive the task runs,
    while [safety]/[depth] overrides in task2.toml still win."""
    raw: dict = {}
    if base:
        with open(base, "rb") as fh:
            raw = tomllib.load(fh)
    with open(path, "rb") as fh:
        overlay = tomllib.load(fh)
    for sec, data in overlay.items():
        if isinstance(data, dict) and isinstance(raw.get(sec), dict):
            raw[sec] = {**raw[sec], **data}
        else:
            raw[sec] = data
    cfg = Config()
    sections = {"link": LinkCfg, "depth": DepthCfg, "heading": HeadingCfg,
                "mission": MissionCfg, "safety": SafetyCfg,
                "dropper": DropperCfg, "task2": Task2Cfg,
                "task3": Task3Cfg, "task4": Task4Cfg,
                "nav": NavCfg, "vision": VisionCfg, "autonomy": AutonomyCfg,
                "sim": SimCfg, "preflight": PreflightCfg,
                "telemetry": TelemetryCfg}
    unknown = set(raw) - set(sections)
    if unknown:
        raise ValueError(f"unknown config sections: {sorted(unknown)}")
    for name, typ in sections.items():
        setattr(cfg, name, _fill(typ, raw.get(name, {}), name))
    cfg.validate()
    return cfg
