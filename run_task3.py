#!/usr/bin/env python3
"""SAUVC 2027 Task 3 - Target Reacquisition: clear the zone, come back, find
the dropped ball, grasp and hold it. Uses task3.toml. Auto-capable.

    python3 run_task3.py                # real vehicle, interactive GO
    python3 run_task3.py --auto         # real vehicle, NO operator input
    python3 run_task3.py --sim          # dry run in the simulator (sim eyes + gripper)

--auto zeroes depth and starts by itself after the countdown: made for ssh +
tmux runs where the wifi drops once the vehicle swims - nothing later needs a
connection. Config: task3.toml values win, everything you do not override
there ([vision], [autonomy], [nav], tuned gains) is inherited from config.toml.

Perception: with [vision] enabled the real camera runs the SEARCH (steer onto
the ball, creep until inside grasp range); in --sim a simulated ball + gripper
exercise the same code path. Without any perception this is a REHEARSAL
(timed fallback) - it is labelled as one in the log. The old interactive
version is kept as backup_run_task3.py.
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
from auv.task3 import Task3Mission                # noqa: E402
from auv.telemetry import make_telemetry          # noqa: E402


def build_perception(cfg, args, log):
    """Sim: a ball just past the approach leg's end (the sim swims ~0.4 m/s,
    so leg2_s 20 s -> 8 m). Real vehicle: the camera when [vision] is on."""
    if args.sim:
        from auv.perception import SimulatedPerception
        cfg.nav.enabled = True           # the sim source needs the pose estimate
        cfg.nav.max_position_sigma_m = 6.0
        log("sim: localisation estimate enabled (it poses the simulated perception)")
        return SimulatedPerception(
            targets={"ball": (cfg.task3.leg2_s * 0.4 + 1.0, 0.3)},
            max_range_m=8.0, seed=cfg.sim.seed)
    if not cfg.vision.enabled:
        return None
    from auv.vision import make_vision
    return make_vision(cfg.vision, log=log)


def build_manipulator(cfg, args, log):
    """Real gripper hardware does not exist yet (auv/manipulator.py interface):
    the sim gets the simulated gripper, a real run rehearses the grasp."""
    if args.sim:
        from auv.manipulator import SimManipulator
        return SimManipulator()
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "task3.toml"))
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
            # task3.toml overrides per key; the rest is inherited from config.toml
            cfg = load(args.config, base=os.path.join(HERE, "config.toml"))
        except (OSError, ValueError) as exc:
            print(f"config problem in {args.config}: {exc}", file=sys.stderr)
            return 2

        log, log_fh, stamp = make_logger(os.path.join(HERE, "logs"), "task3")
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
        s, t = vehicle.state, cfg.task3
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}")
        log(f"task3 plan (reacquisition): dive {t.leave_depth_m} m, back out {t.leave1_s}s, "
            f"clear {t.leave2_s}s, turn {t.turn_deg} {t.turn_direction}, "
            f"approach {t.leg2_s}s, reacquire (timeout {t.reacquire_timeout_s}s), "
            f"grasp x{t.grasp_retries}, hold {t.hold_s}s, timeout {t.mission_timeout_s}s"
            + (" [AUTO]" if args.auto else ""))

        if not ask_go(args, log):
            return 0

        perception = build_perception(cfg, args, log)
        manipulator = build_manipulator(cfg, args, log)
        csv_name = f"task3_{stamp}_sim.csv" if args.sim else f"task3_{stamp}.csv"
        mission = Task3Mission(cfg, vehicle, log=log,
                               csv_path=os.path.join(HERE, "logs", csv_name),
                               perception=perception, manipulator=manipulator)
        install_signal_handlers(mission)

        final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn,
                         telemetry=telemetry)
        log(f"finished: {final} {mission.reason}".rstrip())
        log(f"grasp: {'confirmed' if mission.grasp_ok else 'no confirmed grip'}; "
            f"rehearsal: {mission.rehearsal}")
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
