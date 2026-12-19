#!/usr/bin/env python3
"""SAUVC 2027 Task 4 (Communication & Localisation) - EXPERIMENTAL.

Rehearses the flare bump sequence from the rulebook: after navigation the
judge announces an order (task4.toml -> [task4] bump_order), the vehicle
transits into the arena, then finds and bumps each flare in that order.
Without a camera/perception source this is a REHEARSAL only: flares are
assumed to be straight ahead, nothing is actually found.

    python3 run_task4.py                # real vehicle (rehearsal, no camera yet)
    python3 run_task4.py --sim          # simulator, with simulated flare detections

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
from auv.task4 import Task4Mission                # noqa: E402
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


def build_perception(cfg, args, log):
    """Simulated flare detections in the localisation frame (x along the base
    heading). Real flares stand wherever they stand; these defaults make the
    sequence runnable end to end in the sim."""
    if not args.sim:
        return None        # no camera hardware yet: rehearsal mode
    from auv.perception import SimulatedPerception
    return SimulatedPerception(
        targets={"flare_red": (10.0, -1.5), "flare_yellow": (14.0, 1.5),
                 "flare_blue": (18.0, -1.0)},
        max_range_m=8.0, seed=cfg.sim.seed)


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
        log_fh = open(os.path.join(log_dir, f"task4_{stamp}.log"), "w")

        def log(msg: str) -> None:
            line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
            print(line, flush=True)
            if log_fh is not None:
                log_fh.write(line + "\n")
                log_fh.flush()

        if os.path.exists(cfg.safety.kill_file):
            log(f"Kill file {cfg.safety.kill_file} exists. Remove it (rm {cfg.safety.kill_file}) and start again.")
            return 2

        if args.sim:
            # the simulated perception needs a live position estimate for its pose
            cfg.nav.enabled = True
            cfg.nav.max_position_sigma_m = 6.0
            log("sim: localisation estimate enabled (it poses the simulated perception)")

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
        t = cfg.task4
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}")
        log(f"task4 plan: dive {t.transit_depth_m} m, transit {t.transit_s}s, "
            f"bump order {'-'.join(t.bump_order.upper())}, scan timeout {t.scan_timeout_s}s, "
            f"timeout {t.mission_timeout_s}s")

        try:
            answer = input("Type GO to arm and start (anything else exits): ").strip() if not args.sim else "GO"
        except (KeyboardInterrupt, EOFError):
            print("\nstopped. Vehicle was not armed.")
            return 0
        if answer != "GO":
            log("Not started. Vehicle was not armed.")
            return 0

        csv_path = os.path.join(log_dir, f"task4_{stamp}{'_sim' if args.sim else ''}.csv")
        mission = Task4Mission(cfg, vehicle, perception=build_perception(cfg, args, log),
                               log=log, csv_path=csv_path)

        def on_signal(signum, _frame):
            mission.stop_requested = True
        signal.signal(signal.SIGINT, on_signal)
        signal.signal(signal.SIGTERM, on_signal)

        final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn,
                         telemetry=telemetry)
        log(f"finished: {final} {mission.reason}".rstrip())
        log(f"bumped: {'-'.join(mission.bumped) or 'nothing'}")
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
