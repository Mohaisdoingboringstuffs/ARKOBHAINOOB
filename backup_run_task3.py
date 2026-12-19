#!/usr/bin/env python3
"""SAUVC 2027 Task 3 skeleton - dead-reckoned return to the start line: hold
depth, turn 180 deg, retrace the two task 2 legs, float up. EXPERIMENTAL:
tune leg1_s / leg2_s in task3.toml exactly like the qualification legs and
expect drift (no camera / no hydrophone yet).

    python3 run_task3.py                # real vehicle
    python3 run_task3.py --sim          # dry run in the simulator

Same operator flow as the other runs: Enter to zero depth at the surface,
type GO, countdown, then it runs. Kill: Ctrl-C, `touch /tmp/auv_kill` or the
physical kill switch.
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
from auv.mission import run_loop                  # noqa: E402
from auv.task3 import Task3Mission                # noqa: E402
from auv.telemetry import make_telemetry          # noqa: E402


def build_vehicle(cfg, args, log):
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
    ap.add_argument("--config", default=os.path.join(HERE, "task3.toml"))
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
        log_fh = open(os.path.join(log_dir, f"task3_{stamp}.log"), "w")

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
            print(f"\ncould not start the vehicle: {exc}", file=sys.stderr)
            print("check the Pixhawk cable and the Bar30 wiring, then try again", file=sys.stderr)
            return 2

        if vehicle.state.armed:
            log("Vehicle is already armed. Disarm it first.")
            return 2

        try:
            if not args.sim:
                input("Vehicle floating AT THE SURFACE, Bar30 just under water? Press Enter to zero depth...")
            vehicle.calibrate_surface(3.0)
        except (KeyboardInterrupt, EOFError):
            print("\nstopped. Vehicle was not armed.")
            return 0

        vehicle.poll()
        s = vehicle.state
        t = cfg.task3
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}")
        log(f"task3 plan (reacquisition): dive {t.leave_depth_m} m, back out {t.leave1_s}s, "
            f"clear {t.leave2_s}s, turn {t.turn_deg} {t.turn_direction}, "
            f"approach {t.leg2_s}s, reacquire (timeout {t.reacquire_timeout_s}s), "
            f"grasp x{t.grasp_retries}, hold {t.hold_s}s, timeout {t.mission_timeout_s}s")

        try:
            answer = input("Type GO to arm and start (anything else exits): ").strip() if not args.sim else "GO"
        except (KeyboardInterrupt, EOFError):
            print("\nstopped. Vehicle was not armed.")
            return 0
        if answer != "GO":
            log("Not started. Vehicle was not armed.")
            return 0

        csv_path = os.path.join(log_dir, f"task3_{stamp}{'_sim' if args.sim else ''}.csv")
        mission = Task3Mission(cfg, vehicle, log=log, csv_path=csv_path)

        def on_signal(signum, _frame):
            mission.stop_requested = True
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
        print("\nstopped by operator (Ctrl-C). The vehicle was left disarmed.", file=sys.stderr)
        return 130
    finally:
        if telemetry is not None:
            telemetry.close()
        if log_fh is not None:
            log_fh.close()


if __name__ == "__main__":
    sys.exit(main())
