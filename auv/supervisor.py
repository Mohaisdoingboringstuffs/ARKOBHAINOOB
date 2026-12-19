"""Independent safety supervisor.

The mission state machine has its own safety checks (BaseMission._safety),
but safety must not depend on the mission loop behaving. This supervisor is
deliberately separate:

* it runs its OWN daemon thread at safety.loop_hz, reading the shared
  VehicleState directly - it does not trust the mission loop to poll or to
  step;
* on a fault it sets mission.abort_flag (which the mission acts on at its
  next tick) and, if the mission loop looks STUCK (no step() for
  safety.supervisor_stall_s), it force-disarms the vehicle itself - the one
  case where a second thread touches the MAVLink link;
* it re-derives the same rules as the mission (heartbeat age, sensor
  staleness, depth, tilt, mission timeout, flight mode) so a bug in one of
  them cannot hide the other.

It does not do anything the mission could not do - it does it INDEPENDENTLY.
Geofence / cross-track faults live in the navigator (they need the position
estimate); everything vehicle-level is here.
"""
from __future__ import annotations

import threading
import time


class SafetySupervisor:
    def __init__(self, cfg, vehicle, log=print):
        self.cfg, self.v, self.log = cfg, vehicle, log
        self.mission = None
        self.last_fault = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    def _now(self) -> float:
        """The vehicle's own timebase (the sim carries a fake clock)."""
        clock = getattr(self.v, "clock", None)
        return clock() if callable(clock) else time.monotonic()

    # ------------------------------------------------------------- checks
    def fault(self, now: float | None = None) -> str | None:
        """One safety pass. Returns a fault string or None. Pure function."""
        now = now if now is not None else self._now()
        s, c = self.v.state, self.cfg.safety
        armed_t = self.mission.arm_t if self.mission is not None else None
        expected = getattr(self.mission, "expected_mode", None) if self.mission else None
        if armed_t is None:
            return None        # nothing to supervise before the mission arms
        if now - s.hb_t > c.heartbeat_timeout_s:
            return "supervisor: lost Pixhawk heartbeat"
        if now - s.depth_t > c.sensor_timeout_s:
            return "supervisor: depth sensor stale"
        if now - s.att_t > c.sensor_timeout_s:
            return "supervisor: attitude stale"
        if not s.armed and now - armed_t > 1.0:
            return "supervisor: vehicle disarmed under us"
        if c.strict_mode_watch and expected is not None \
                and now - armed_t > c.mode_change_grace_s and s.mode != expected:
            return f"supervisor: unexpected flight mode {s.mode} (expected {expected})"
        if s.depth > c.max_depth_m:
            return f"supervisor: depth {s.depth:.2f} m beyond max {c.max_depth_m} m"
        if abs(s.roll) > c.max_tilt_deg or abs(s.pitch) > c.max_tilt_deg:
            return f"supervisor: tilt roll {s.roll:.0f} pitch {s.pitch:.0f} beyond {c.max_tilt_deg}"
        if now - armed_t > self.mission.mission_timeout_s:
            return "supervisor: mission timeout"
        return None

    # ------------------------------------------------------------- thread
    def attach(self, mission) -> None:
        self.mission = mission

    def start(self, mission) -> None:
        self.attach(mission)
        self._stop.clear()
        self._thread = threading.Thread(target=self._watch, daemon=True, name="safety-supervisor")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _watch(self) -> None:
        period = 1.0 / max(1.0, self.cfg.safety.loop_hz)
        stall = self.cfg.safety.supervisor_stall_s
        while not self._stop.is_set():
            now = self._now()
            f = self.fault(now)
            if f and f != self.last_fault:
                self.last_fault = f
                self.log(f"SUPERVISOR FAULT: {f}")
                if self.mission is not None:
                    self.mission.abort_flag = f
                    last_step = getattr(self.mission, "last_step_t", None)
                    if last_step is None or now - last_step > stall:
                        # mission loop is stuck: nobody else will act on this
                        self.log("SUPERVISOR: mission loop unresponsive, force disarming")
                        try:
                            self.v.disarm()
                        except Exception as exc:
                            self.log(f"SUPERVISOR: force disarm failed: {exc}")
            self._stop.wait(period)
