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


@dataclass
class SafetyCfg:
    kill_file: str = "/tmp/auv_kill"
    sensor_timeout_s: float = 1.0
    heartbeat_timeout_s: float = 3.0
    max_depth_m: float = 1.0
    max_tilt_deg: float = 45.0
    arm_timeout_s: float = 5.0
    loop_hz: float = 20.0


@dataclass
class DropperCfg:
    # ball dropper actuator. "mavlink" = servo on a spare pixhawk aux output
    # (DO_SET_SERVO, SERVOn_FUNCTION must be 0), "gpio" = pin on the pi
    # (solenoid / mosfet), "none" = dry run, only logs
    type: str = "mavlink"
    output: int = 11               # chnge: aux output num the dropper servo is on
    pwm_hold: float = 1500.0       # chnge: servo pwm while holding the ball
    pwm_release: float = 1900.0    # chnge: servo pwm that lets the ball go
    return_servo: bool = True      # move back to hold pwm after the drop
    gpio_pin: int = 17             # chnge: bcm pin num for type = "gpio"
    pulse_s: float = 0.3           # gpio only: how long the pin stays on


@dataclass
class Task2Cfg:
    # target acquisition legs. all dead reckon (no camera yet), tune in the pool.
    # defaults sit inside the qualification run's 1.0 m depth limit so both
    # config files validate; task2.toml sets the real (deeper) numbers.
    transit_depth_m: float = 0.45  # chnge: depth on the way out (nav gate is on the floor)
    drop_depth_m: float = 0.6      # chnge: depth hovering over the drums
    descend_timeout_s: float = 40.0
    descend2_timeout_s: float = 40.0   # abort if the deeper drop depth not reached
    leg1_s: float = 14.0           # chnge: fwd time to get thru the gate area (~12 m)
    leg1_power: float = 0.5
    leg2_s: float = 20.0           # chnge: fwd time from gate to over the drum
    leg2_power: float = 0.5
    settle_s: float = 4.0          # hover before the drop so depth hold locks on
    drop_settle_s: float = 2.0     # stay still after release so the ball sinks clean
    retreat_s: float = 6.0         # back out of the zone (task 3 needs it cleared)
    retreat_power: float = -0.4    # negative = backwards
    retreat_depth_m: float = 0.2   # come up a bit while backing out
    mission_timeout_s: float = 150.0


@dataclass
class Config:
    link: LinkCfg = field(default_factory=LinkCfg)
    depth: DepthCfg = field(default_factory=DepthCfg)
    heading: HeadingCfg = field(default_factory=HeadingCfg)
    mission: MissionCfg = field(default_factory=MissionCfg)
    safety: SafetyCfg = field(default_factory=SafetyCfg)
    dropper: DropperCfg = field(default_factory=DropperCfg)
    task2: Task2Cfg = field(default_factory=Task2Cfg)

    @property
    def flight_mode(self) -> str:
        """ArduSub mode for the run: ALT_HOLD when ArduSub holds depth, else STABILIZE."""
        return "ALT_HOLD" if self.depth.mode == "autopilot" else "STABILIZE"

    def validate(self) -> None:
        d, m, s = self.depth, self.mission, self.safety
        for name, mode in (("depth", d.mode), ("heading", self.heading.mode)):
            if mode not in CONTROL_MODES:
                raise ValueError(f'{name}.mode must be one of {CONTROL_MODES}')
        if d.source not in DEPTH_SOURCES:
            raise ValueError(f"depth.source must be one of {DEPTH_SOURCES}")
        if d.bar30_model not in ("auto", "30ba", "02ba"):
            raise ValueError('depth.bar30_model must be "auto", "30ba" or "02ba"')
        if d.mode == "autopilot" and d.source != "mavlink":
            raise ValueError('depth.mode = "autopilot" (ALT_HOLD) needs the Bar30 on the Pixhawk: '
                             'set depth.source = "mavlink"')
        if self.heading.mode == "autopilot" and d.mode != "autopilot":
            raise ValueError('heading.mode = "autopilot" needs depth.mode = "autopilot": ArduSub '
                             'only takes a heading target (SET_ATTITUDE_TARGET) in ALT_HOLD')
        if not 0.1 <= d.target_m < s.max_depth_m:
            raise ValueError("depth.target_m must be >= 0.1 and below safety.max_depth_m")
        if self.link.pressure_msg not in PRESSURE_MSGS + ("auto",):
            raise ValueError(f"link.pressure_msg must be auto or one of {PRESSURE_MSGS}")
        if m.turn_direction not in ("cw", "ccw"):
            raise ValueError('mission.turn_direction must be "cw" or "ccw"')
        if not 0.0 <= m.forward_power <= 1.0:
            raise ValueError("mission.forward_power must be within 0..1")
        legs = (m.start_delay_s + m.descend_timeout_s + m.forward1_s + m.stop_s
                + m.turn_timeout_s + m.forward2_s + m.final_stop_s)
        if m.mission_timeout_s < m.forward1_s + m.forward2_s:
            raise ValueError("mission.mission_timeout_s is shorter than the two forward legs")
        if m.mission_timeout_s > legs + 60:
            raise ValueError("mission.mission_timeout_s is far longer than the mission; lower it")
        t, dr = self.task2, self.dropper
        if dr.type not in ("mavlink", "gpio", "none"):
            raise ValueError('dropper.type must be "mavlink", "gpio" or "none"')
        if not 0.0 <= t.leg1_power <= 1.0 or not 0.0 <= t.leg2_power <= 1.0:
            raise ValueError("task2 leg powers must be within 0..1")
        if not -1.0 <= t.retreat_power < 0.0:
            raise ValueError("task2.retreat_power must be negative (backwards) or 0 = stay")
        if not 0.1 <= t.transit_depth_m < s.max_depth_m:
            raise ValueError("task2.transit_depth_m must be >= 0.1 and below safety.max_depth_m")
        if t.drop_depth_m < t.transit_depth_m:
            raise ValueError("task2.drop_depth_m must be >= transit_depth_m")
        if t.drop_depth_m >= s.max_depth_m or t.retreat_depth_m >= s.max_depth_m:
            raise ValueError("task2 drop/retreat depth must be below safety.max_depth_m")
        if t.mission_timeout_s < t.leg1_s + t.leg2_s:
            raise ValueError("task2.mission_timeout_s is shorter than the two legs")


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


def load(path: str) -> Config:
    with open(path, "rb") as fh:
        raw = tomllib.load(fh)
    cfg = Config()
    sections = {"link": LinkCfg, "depth": DepthCfg, "heading": HeadingCfg,
                "mission": MissionCfg, "safety": SafetyCfg,
                "dropper": DropperCfg, "task2": Task2Cfg}
    unknown = set(raw) - set(sections)
    if unknown:
        raise ValueError(f"unknown config sections: {sorted(unknown)}")
    for name, typ in sections.items():
        setattr(cfg, name, _fill(typ, raw.get(name, {}), name))
    cfg.validate()
    return cfg
