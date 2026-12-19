#!/usr/bin/env python3
"""Qualification run: descend, hold depth + heading, 15 s forward, stop,
180 deg turn, 15 s forward, surface.

The vehicle is NEVER armed until the operator types GO.
Stop at any time: Ctrl-C, `kill <pid>`, or `touch /tmp/auv_kill`
(and the physical kill switch, which is the real safety device).

    python3 run_mission.py                 # real vehicle, uses config.toml
    python3 run_mission.py --sim           # simulated vehicle, runs instantly
"""
from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from auv.config import load                       # noqa: E402
from auv.mission import QualificationMission, run_loop  # noqa: E402
from auv.telemetry import make_telemetry          # noqa: E402


def build_vehicle(cfg, args, log):
    """Bar30 reader (if the sensor is on our own I2C) + the MAVLink vehicle."""
    if args.sim:
        from auv.sim import SimClock, SimVehicle, sim_kwargs
        clock = SimClock()
        return SimVehicle(clock, log=log, **sim_kwargs(cfg.sim)), clock, clock.sleep
    from auv.vehicle import MavVehicle
    reader = None
    if cfg.depth.source == "i2c":
        from auv.bar30 import Bar30, Bar30Reader
        reader = Bar30Reader(Bar30(bus=cfg.depth.i2c_bus, model=cfg.depth.bar30_model, log=log),
                             log=log).start()
        log(f"Bar30 on I2C bus {cfg.depth.i2c_bus} started")
    vehicle = MavVehicle(cfg.link, cfg.depth.water_density, log=log, depth_mode=cfg.depth.mode,
                         depth_reader=reader)
    return vehicle, time.monotonic, time.sleep


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.toml"))
    ap.add_argument("--sim", action="store_true", help="run against the built-in simulator")
    args = ap.parse_args()

    log_fh = None
    telemetry = None
    try:
        try:
            cfg = load(args.config)
        except (OSError, ValueError) as exc:
            print(f"config problem in {args.config}: {exc}", file=sys.stderr)
            return 2

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        log_dir = os.path.join(HERE, "logs")
        os.makedirs(log_dir, exist_ok=True)
        log_fh = open(os.path.join(log_dir, f"run_{stamp}.log"), "w")

        def log(msg: str) -> None:
            line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
            print(line, flush=True)
            if log_fh is not None:
                log_fh.write(line + "\n")
                log_fh.flush()

        if os.path.exists(cfg.safety.kill_file):
            log(f"Kill file {cfg.safety.kill_file} exists. Remove it (rm {cfg.safety.kill_file}) and start again.")
            return 2

        telemetry = make_telemetry(cfg, log=log)
        if telemetry is not None:
            log(f"telemetry: live status on udp {cfg.telemetry.host}:{cfg.telemetry.port} at {cfg.telemetry.hz} hz "
                f"(ground station > telemetry tab)")

        try:
            vehicle, clock_fn, sleep_fn = build_vehicle(cfg, args, log)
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

        try:
            if not args.sim:
                input("Vehicle floating AT THE SURFACE, Bar30 just under water? Press Enter to zero depth...")
            elif cfg.depth.mode == "autopilot":
                log("sim: ArduSub ALT_HOLD is imitated by the simulator")
            vehicle.calibrate_surface(3.0)
        except (KeyboardInterrupt, EOFError):
            print("\nstopped. Vehicle was not armed.")
            return 0

        vehicle.poll()
        s = vehicle.state
        m = cfg.mission
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}, depth hold by {cfg.depth.mode}, "
            f"heading hold by {cfg.heading.mode}")
        log(f"plan: depth {cfg.depth.target_m} m, fwd {m.forward1_s}s @ {m.forward_power}, "
            f"stop {m.stop_s}s, turn {m.turn_deg} {m.turn_direction}, fwd {m.forward2_s}s, "
            f"timeout {m.mission_timeout_s}s")

        try:
            answer = input("Type GO to arm and start (anything else exits): ").strip() if not args.sim else "GO"
        except (KeyboardInterrupt, EOFError):
            print("\nstopped. Vehicle was not armed.")
            return 0
        if answer != "GO":
            log("Not started. Vehicle was not armed.")
            return 0

        csv_path = os.path.join(log_dir, f"run_{stamp}{'_sim' if args.sim else ''}.csv")
        mission = QualificationMission(cfg, vehicle, log=log, csv_path=csv_path)

        def on_signal(signum, _frame):
            mission.stop_requested = True   # the loop aborts and disarms on its next tick
        signal.signal(signal.SIGINT, on_signal)
        signal.signal(signal.SIGTERM, on_signal)

        final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn,
                         telemetry=telemetry)
        log(f"finished: {final} {mission.reason}".rstrip())
        log(f"telemetry: {csv_path}")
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
