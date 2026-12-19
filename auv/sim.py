"""A simulated vehicle with the same interface as MavVehicle.

Good enough to check the mission logic, safety paths and that the
controllers converge. In ALT_HOLD it also imitates ArduSub holding the depth
and heading targets it is sent (with its own crude PID). It is NOT a model of
your real AUV: gains tuned here are only a starting point for the pool.

Realism knobs (all default to 0 / 1 = the old deterministic sim, so the CI
unit tests stay stable). They exist so the fault-injection tests
(tests/test_faults.py) and pool rehearsals can run the missions against
adversary conditions instead of an idealised world:

* water current, world frame, with an optional random-walk gust
* depth sensor noise + a constant bias, heading noise
* thruster asymmetry (forward vs reverse thrust scale)
* communication drop-out: per-poll chance that sensor timestamps are NOT
  refreshed, so heartbeat / staleness failsafes actually fire
* communication delay: timestamps painted older than they are (same effect,
  steady instead of random)

The vehicle keeps TRUTH separately from what it REPORTS (state.* is what the
mission sees, truth_* / x / y / path is what actually happened) - exactly the
gap the localisation layer's uncertainty is honest about.
"""
from __future__ import annotations

import math
import random

from .control import clamp, wrap180
from .vehicle import VehicleState


class SimClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t

    def sleep(self, s: float) -> None:
        self.t += max(s, 0.001)


def sim_kwargs(sim_cfg) -> dict:
    """Map a [sim] config section onto SimVehicle constructor kwargs."""
    return {k: getattr(sim_cfg, k) for k in
            ("current_x_mps", "current_y_mps", "current_gust_mps", "depth_noise_m",
             "depth_bias_m", "heading_noise_deg", "thrust_fwd_scale", "thrust_rev_scale",
             "comm_drop_prob", "comm_delay_s", "seed")}


class SimVehicle:
    def __init__(self, clock: SimClock, buoyancy=0.15, heave_gain=0.9, heave_drag=2.0,
                 yaw_rate_max=60.0, yaw_tau=0.4, yaw_disturbance=4.0, seed=1, log=print,
                 current_x_mps=0.0, current_y_mps=0.0, current_gust_mps=0.0,
                 depth_noise_m=0.0, depth_bias_m=0.0, heading_noise_deg=0.0,
                 thrust_fwd_scale=1.0, thrust_rev_scale=1.0,
                 comm_drop_prob=0.0, comm_delay_s=0.0, heading0=37.0):
        self.clock, self.log = clock, log
        self.state = VehicleState(depth=0.02, heading=heading0)
        self.buoyancy, self.heave_gain, self.heave_drag = buoyancy, heave_gain, heave_drag
        self.yaw_rate_max, self.yaw_tau, self.yaw_dist = yaw_rate_max, yaw_tau, yaw_disturbance
        self.rng = random.Random(seed)
        self.cmd = (0.0, 0.0, 0.0, 0.0)
        self.vz = 0.0
        # truth (world frame: x = compass east, y = compass north)
        self.x = 0.0
        self.y = 0.0
        self.path = 0.0                # distance actually travelled, m
        self.ground_speed = 0.0        # |velocity| incl. current, m/s
        self.truth_depth = 0.02
        self.truth_heading = heading0
        self.current = (current_x_mps, current_y_mps)
        self.current_gust = current_gust_mps
        self._gust = (0.0, 0.0)
        self.depth_noise, self.depth_bias = depth_noise_m, depth_bias_m
        self.heading_noise = heading_noise_deg
        self.thrust_fwd_scale, self.thrust_rev_scale = thrust_fwd_scale, thrust_rev_scale
        self.comm_drop_prob, self.comm_delay = comm_drop_prob, comm_delay_s
        self.last = clock()
        self.alive = True            # set False to simulate losing the Pixhawk
        self.arm_ok = True
        self.disarm_calls = 0
        self.depth_target = None     # set by send_depth_target (ALT_HOLD)
        self.heading_target = None   # set by send_heading_target (ALT_HOLD)
        self._ap_i = 0.0             # "ArduSub" depth integrator
        self.sent_z = []             # vertical commands we were sent, for tests

    def connect(self, timeout: float = 0) -> None:
        pass

    def calibrate_surface(self, seconds: float = 0) -> float:
        return 1013.0

    def poll(self) -> None:
        now = self.clock()
        dt = now - self.last
        self.last = now
        s = self.state
        fwd, lat, down, yaw = self.cmd if s.armed else (0.0, 0.0, 0.0, 0.0)
        if s.armed and s.mode == "ALT_HOLD":
            # pretend-ArduSub: pilot z/r must be neutral for the targets to be held
            if self.depth_target is not None and down == 0.0:
                err = self.depth_target - s.depth
                self._ap_i = clamp(self._ap_i + 0.4 * err * dt, -0.4, 0.4)
                down = clamp(2.5 * err - 1.5 * self.vz + self._ap_i, -1.0, 1.0)
            if self.heading_target is not None and yaw == 0.0:
                yaw = clamp(0.04 * wrap180(self.heading_target - s.heading) - 0.008 * s.yaw_rate, -1.0, 1.0)
        # heave: thrust down vs positive buoyancy and quadratic-ish drag
        az = self.heave_gain * down - self.buoyancy - self.heave_drag * self.vz * abs(self.vz) - 0.5 * self.vz
        self.vz += az * dt
        self.truth_depth = max(0.0, self.truth_depth + self.vz * dt)
        if self.truth_depth == 0.0 and self.vz < 0:
            self.vz = 0.0
        s.depth_rate = self.vz
        # yaw: first-order response to command, plus a constant current that pushes the bow
        target_rate = yaw * self.yaw_rate_max + (self.yaw_dist if s.armed and fwd else 0.0)
        s.yaw_rate += (target_rate - s.yaw_rate) * min(1.0, dt / self.yaw_tau)
        self.truth_heading = (self.truth_heading + s.yaw_rate * dt) % 360.0
        # translation: thrust in the direction the bow faces + world current.
        # thruster asymmetry scales the effective forward thrust.
        eff = fwd * (self.thrust_fwd_scale if fwd >= 0 else self.thrust_rev_scale)
        speed = eff * 0.8
        if self.current_gust > 0:
            g = self.rng.gauss(0, self.current_gust) * math.sqrt(max(dt, 1e-3))
            self._gust = (clamp(self._gust[0] + g, -self.current_gust, self.current_gust),
                          clamp(self._gust[1] + g, -self.current_gust, self.current_gust))
        th = math.radians(self.truth_heading)
        vx = speed * math.cos(th) + self.current[0] + self._gust[0]
        vy = speed * math.sin(th) + self.current[1] + self._gust[1]
        self.x += vx * dt
        self.y += vy * dt
        self.path += math.hypot(vx, vy) * dt
        self.ground_speed = math.hypot(vx, vy)
        # sensors: truth + bias + noise (state.* is what the mission gets to see)
        s.depth = max(0.0, self.truth_depth + self.depth_bias
                      + self.rng.gauss(0, self.depth_noise))
        s.heading = (self.truth_heading + self.rng.gauss(0, self.heading_noise)) % 360.0
        s.bar30_depth = s.depth
        s.roll = self.rng.gauss(0, 1)
        s.pitch = self.rng.gauss(0, 1)
        if self.alive:
            if self.comm_drop_prob and self.rng.random() < self.comm_drop_prob:
                pass                      # "link packet lost": timestamps NOT refreshed
            else:
                age = self.comm_delay
                s.hb_t = s.depth_t = s.att_t = now - age

    def send_control(self, forward=0.0, lateral=0.0, vertical_down=0.0, yaw=0.0) -> None:
        self.cmd = (forward, lateral, vertical_down, yaw)
        self.sent_z.append(vertical_down)

    def send_depth_target(self, depth_m: float) -> None:
        self.depth_target = depth_m

    def send_heading_target(self, heading_deg: float) -> None:
        self.heading_target = heading_deg % 360.0

    def neutral(self) -> None:
        self.send_control()

    def set_mode(self, name: str, timeout: float = 0) -> bool:
        self.state.mode = name
        return True

    def arm(self, timeout: float) -> bool:
        self.state.armed = self.arm_ok
        return self.arm_ok

    def disarm(self) -> None:
        self.disarm_calls += 1
        self.cmd = (0.0, 0.0, 0.0, 0.0)
        self.state.armed = False
