#!/usr/bin/env python3
"""Qualification run: descend, hold depth + heading, 15 s forward, stop,
180 deg turn, 15 s forward, surface. Auto-capable for unattended runs.

The vehicle is NEVER armed until the operator types GO (or --auto is given).
Stop at any time: Ctrl-C, `kill <pid>`, or `touch /tmp/auv_kill`
(and the physical kill switch, which is the real safety device).

    python3 run_mission.py                 # real vehicle, interactive GO
    python3 run_mission.py --auto          # real vehicle, NO operator input
    python3 run_mission.py --sim           # simulated vehicle, runs instantly

--auto (the unattended mode): for ssh + tmux runs where the wifi drops when
the vehicle swims. It zeroes depth by itself after a short surface settle and
starts by itself after the usual countdown - no ENTER, no GO, and every later
loss of connection changes nothing. Depth zeroing assumes the vehicle floats
at the surface when you launch it: hold it at the start wall, launch, let go.

When [vision] is enabled (config.toml) the first leg steers between the red /
green gate posts as long as BOTH are visible; the timed leg length stays, so
a blind camera changes nothing. The old interactive version is kept as
backup_run_mission.py.
"""
from __future__ import annotations

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from auv.config import load                              # noqa: E402
from auv.mission import QualificationMission, run_loop   # noqa: E402
from auv.run_common import (ask_go, build_vehicle, install_signal_handlers,  # noqa: E402
                            kill_file_blocks, make_logger, surface_start)
from auv.telemetry import make_telemetry                 # noqa: E402


def build_perception(cfg, args, log):
    """Simulated gate posts in the sim; the real camera (auv/vision.py) when
    [vision] is enabled. None = the mission runs its timed legs unchanged."""
    if args.sim:
        from auv.perception import SimulatedPerception
        cfg.nav.enabled = True           # the sim source needs the pose estimate
        cfg.nav.max_position_sigma_m = 6.0
        # the sim swims ~0.4 m/s at forward_power 0.5, so a 15 s leg covers
        # ~6 m: put the sim gate (and the crossing check) at a reachable 5 m
        cfg.nav.gate_x_m = min(cfg.nav.gate_x_m, 5.0)
        log("sim: localisation estimate enabled (it poses the simulated perception)")
        return SimulatedPerception(
            targets={"gate_red": (cfg.nav.gate_x_m, -cfg.nav.gate_halfwidth_m),
                     "gate_green": (cfg.nav.gate_x_m, cfg.nav.gate_halfwidth_m)},
            max_range_m=8.0, seed=cfg.sim.seed)
    if not cfg.vision.enabled:
        return None
    from auv.vision import make_vision
    return make_vision(cfg.vision, log=log)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.toml"))
    ap.add_argument("--sim", action="store_true", help="run against the built-in simulator")
    ap.add_argument("--auto", action="store_true",
                    help="unattended: zero depth by itself at the surface and start "
                         "by itself after the countdown (for ssh/tmux runs where the "
                         "wifi drops; no ENTER and no GO are ever needed)")
    args = ap.parse_args()

    log_fh = None
    telemetry = None
    try:
        try:
            cfg = load(args.config)
        except (OSError, ValueError) as exc:
            print(f"config problem in {args.config}: {exc}", file=sys.stderr)
            return 2

        log, log_fh, stamp = make_logger(os.path.join(HERE, "logs"), "run")
        if kill_file_blocks(cfg, log):
            return 2

        telemetry = make_telemetry(cfg, log=log)
        if telemetry is not None:
            log(f"telemetry: live status on udp {cfg.telemetry.host}:{cfg.telemetry.port} "
                f"at {cfg.telemetry.hz} hz (ground station > telemetry tab)")

        try:
            vehicle, clock_fn, sleep_fn = build_vehicle(cfg, args.sim, log)
            vehicle.connect()
        except KeyboardInterrupt:
            raise
        except Exception as exc:
            # startup problems are usually wiring / cable / sensor, not a crash in the code
            print(f"\ncould not start the vehicle: {exc}", file=sys.stderr)
            print("check the Pixhawk cable and the Bar30 wiring, then try again", file=sys.stderr)
            return 2

        if vehicle.state.armed:
            log("Vehicle is already armed. Disarm it first.")
            return 2
        if args.sim and cfg.depth.mode == "autopilot":
            log("sim: ArduSub ALT_HOLD is imitated by the simulator")
        if not surface_start(cfg, vehicle, args, log):
            return 0

        vehicle.poll()
        s, m = vehicle.state, cfg.mission
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}, "
            f"depth hold by {cfg.depth.mode}, heading hold by {cfg.heading.mode}")
        log(f"plan: depth {cfg.depth.target_m} m, fwd {m.forward1_s}s @ {m.forward_power}, "
            f"stop {m.stop_s}s, turn {m.turn_deg} {m.turn_direction}, fwd {m.forward2_s}s, "
            f"timeout {m.mission_timeout_s}s" + (" [AUTO]" if args.auto else ""))

        if not ask_go(args, log):
            return 0

        perception = build_perception(cfg, args, log)
        csv_name = f"run_{stamp}_sim.csv" if args.sim else f"run_{stamp}.csv"
        mission = QualificationMission(cfg, vehicle, log=log,
                                       csv_path=os.path.join(HERE, "logs", csv_name),
                                       perception=perception)
        install_signal_handlers(mission)

        final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn,
                         telemetry=telemetry)
        log(f"finished: {final} {mission.reason}".rstrip())
        log(f"telemetry: {os.path.join(HERE, 'logs', csv_name)}")
        if args.sim:
            log(f"sim: travelled {vehicle.path:.1f} m (truth pos {vehicle.x:.1f}, {vehicle.y:.1f}), "
                f"final heading {vehicle.state.heading:.1f} deg")
        return 0 if final == "DONE" else 1
    except KeyboardInterrupt:
        # Ctrl-C anywhere else (e.g. during the countdown wait): leave disarmed, no traceback
        print("\nstopped by operator (Ctrl-C). The vehicle was left disarmed.", file=sys.stderr)
        return 130
    finally:
        if telemetry is not None:
            telemetry.close()
        if log_fh is not None:
            log_fh.close()


if __name__ == "__main__":
    sys.exit(main())
