"""Live mission status over UDP, for the ground station's telemetry tab.

While a run is on, run_loop() ticks the broadcaster every loop; the
broadcaster sends at most one small json line per 1/[telemetry] hz:

    {"t": 12.304, "state": "FORWARD1", "depth": 0.451, "depth_sp": 0.45, ...}

The vehicle has no tether, but it is on the pool's wifi: the laptop just
listens on the same udp port and shows the values live. Nothing needs to
connect to the vehicle - a one-way stream is enough and cannot disturb the
run.

Fire and forget: udp may lose packets (fine), every send error is counted and
swallowed, and after 50 errors in a row the broadcaster disables itself, so a
missing route or a closed laptop can never slow down or crash the control
loop. Build it with make_telemetry(cfg); it returns None when disabled.
"""
from __future__ import annotations

import json
import math
import socket
import time


def _r(v, nd: int):
    """Round for json, mapping nan (sensor not seen yet) to null."""
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return None
    return round(v, nd)


class TelemetryBroadcaster:
    def __init__(self, host: str, port: int, hz: float, log=print):
        self.host, self.port = host, int(port)
        self.min_interval = 1.0 / max(float(hz), 1e-6)
        self.log = log
        self.sent = 0
        self.errors = 0
        self._last_t: float | None = None
        self._disabled = False
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except OSError:
            pass    # some systems refuse broadcast on the given socket; unicast still works

    # ------------------------------------------------------------------
    def tick(self, mission, vehicle, now: float | None = None, force: bool = False) -> None:
        """Send one packet if enough time has passed since the last one.
        force=True skips the rate limit (used for the final DONE/ABORT state).
        Never raises: telemetry problems must never disturb a run."""
        if self._disabled:
            return
        now = time.monotonic() if now is None else now
        if not force and self._last_t is not None and now - self._last_t < self.min_interval:
            return
        self._last_t = now
        try:
            self._sock.sendto(self._payload(mission, vehicle, now), (self.host, self.port))
            self.sent += 1
        except OSError as exc:
            self.errors += 1
            if self.errors == 1:
                self.log(f"telemetry: cannot send to {self.host}:{self.port} ({exc}); "
                         "the run continues without it")
            if self.errors >= 50:
                self._disabled = True
                self.log("telemetry: 50 send errors, giving up (the run is not affected)")

    def _payload(self, mission, vehicle, now: float) -> bytes:
        s = vehicle.state
        # depth/heading setpoints: BaseMission keeps controllers; the bench
        # tests (auv/bench.py) expose setpoints() instead
        if hasattr(mission, "depth") and hasattr(mission, "heading"):
            dsp, dtg, hsp = mission.depth.setpoint, mission.depth.target, mission.heading.setpoint
        elif hasattr(mission, "setpoints"):
            dsp, hsp = mission.setpoints()
            dtg = None
        else:
            dsp = dtg = hsp = None
        data = {
            "t": None if mission.t0 is None else round(now - mission.t0, 3),
            "state": mission.state,
            "reason": mission.reason,
            "depth": _r(s.depth, 3),
            "depth_sp": _r(dsp, 3),
            "depth_target": _r(dtg, 3),
            "bar30_depth": _r(s.bar30_depth, 3),
            "heading": _r(s.heading, 1),
            "heading_sp": _r(hsp, 1),
            "fwd": _r(getattr(mission, "fwd", 0.0), 2),
            "vert": _r(getattr(mission, "vert", 0.0), 3),
            "yaw": _r(getattr(mission, "yaw", 0.0), 3),
            "roll": _r(s.roll, 1),
            "pitch": _r(s.pitch, 1),
            "armed": bool(s.armed),
            "mode": s.mode,
            "dropped": getattr(getattr(mission, "dropper", None), "fired", 0),
        }
        return (json.dumps(data) + "\n").encode()

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass


def make_telemetry(cfg, log=print) -> TelemetryBroadcaster | None:
    """Build the broadcaster from [telemetry] config; None when disabled."""
    t = cfg.telemetry
    if not t.enabled:
        return None
    try:
        return TelemetryBroadcaster(t.host, t.port, t.hz, log=log)
    except OSError as exc:
        log(f"telemetry disabled: {exc}")
        return None
