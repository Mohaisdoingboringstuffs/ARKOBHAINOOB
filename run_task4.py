#!/usr/bin/env python3
"""SAUVC 2027 Task 4 (Communication & Localisation) - flare bump sequence.

After navigation the judge announces an order (task4 config -> [task4]
bump_order, editable from the ground station's config tab), the vehicle
transits into the arena, then finds and bumps each flare in that order.
Auto-capable.

    python3 run_task4.py                # real vehicle, interactive GO
    python3 run_task4.py --auto         # real vehicle, NO operator input
    python3 run_task4.py --sim          # simulator, with simulated flare detections

--auto zeroes depth and starts by itself after the countdown: made for ssh +
tmux runs where the wifi drops once the vehicle swims - nothing later needs a
connection. With [vision] enabled the real camera drives SCAN (steer onto each
flare, creep until inside bump_range_m); in --sim simulated flares exercise the
same code path. Without a camera this is a REHEARSAL (flares assumed straight
ahead - labelled as one in the log). The old interactive version is kept as
backup_run_task4.py.
"""
from __future__ import annotations

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from auv.config import load                       # noqa: E402
from auv.mission import run_loop                  # noqa: E402
from auv.run_common import (ask_go, build_vehicle, install_signal_handlers,  # noqa: E402
                            kill_file_blocks, make_logger, surface_start)
from auv.task4 import Task4Mission                # noqa: E402
from auv.telemetry import make_telemetry          # noqa: E402


def build_perception(cfg, args, log):
    """Simulated flare detections in the localisation frame (x along the base
    heading). Real flares stand wherever they stand; these defaults make the
    sequence runnable end to end in the sim. Real vehicle: the camera when
    [vision] is enabled, else None (rehearsal mode)."""
    if args.sim:
        from auv.perception import SimulatedPerception
        cfg.nav.enabled = True           # the sim source needs the pose estimate
        cfg.nav.max_position_sigma_m = 6.0
        log("sim: localisation estimate enabled (it poses the simulated perception)")
        return SimulatedPerception(
            targets={"flare_red": (10.0, -1.5), "flare_yellow": (14.0, 1.5),
                     "flare_blue": (18.0, -1.0)},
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

        log, log_fh, stamp = make_logger(os.path.join(HERE, "logs"), "task4")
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
            print(f"\ncould not start the vehicle: {exc}", file=sys.stderr)
            print("check the Pixhawk cable and the Bar30 wiring, then try again", file=sys.stderr)
            return 2

        if vehicle.state.armed:
            log("Vehicle is already armed. Disarm it first.")
            return 2
        if not surface_start(cfg, vehicle, args, log):
            return 0

        vehicle.poll()
        s, t = vehicle.state, cfg.task4
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}")
        log(f"task4 plan: dive {t.transit_depth_m} m, transit {t.transit_s}s, "
            f"bump order {'-'.join(t.bump_order.upper())}, scan timeout {t.scan_timeout_s}s, "
            f"timeout {t.mission_timeout_s}s" + (" [AUTO]" if args.auto else ""))

        if not ask_go(args, log):
            return 0

        perception = build_perception(cfg, args, log)
        csv_name = f"task4_{stamp}_sim.csv" if args.sim else f"task4_{stamp}.csv"
        mission = Task4Mission(cfg, vehicle, perception=perception, log=log,
                               csv_path=os.path.join(HERE, "logs", csv_name))
        install_signal_handlers(mission)

        final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn,
                         telemetry=telemetry)
        log(f"finished: {final} {mission.reason}".rstrip())
        log(f"bumped: {'-'.join(mission.bumped) or 'nothing'}")
        log(f"telemetry: {os.path.join(HERE, 'logs', csv_name)}")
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
