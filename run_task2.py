#!/usr/bin/env python3
"""SAUVC 2027 Task 2 - Target Acquisition: timed legs to a drum, hover, drop
one ball, back out of the zone. Uses task2.toml (deeper safety limits than the
qualification run: the drums sit on the pool floor). Auto-capable.

    python3 run_task2.py                # real vehicle, interactive GO
    python3 run_task2.py --auto         # real vehicle, NO operator input
    python3 run_task2.py --sim          # dry run in the simulator (dropper only logs)

--auto zeroes depth and starts by itself after the countdown: made for ssh +
tmux runs where the wifi drops once the vehicle swims - nothing later needs a
connection. Config: task2.toml values win, everything you do not override
there ([vision], [autonomy], [nav], tuned gains) is inherited from config.toml.

With [vision] enabled, LEG1 steers between the visible gate posts and LEG2 /
SETTLE also steer onto a visible drum when no pinger bearing exists. The old
interactive version is kept as backup_run_task2.py.
"""
from __future__ import annotations

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from auv.config import load                       # noqa: E402
from auv.dropper import make_dropper              # noqa: E402
from auv.mission import run_loop                  # noqa: E402
from auv.run_common import (ask_go, build_vehicle, install_signal_handlers,  # noqa: E402
                            kill_file_blocks, make_logger, surface_start)
from auv.task2 import Task2Mission                # noqa: E402
from auv.telemetry import make_telemetry          # noqa: E402


def build_perception(cfg, args, log):
    """Sim: pinger + drum detections near the drop point (the sim swims ~0.4
    m/s at power 0.5, so leg1 14 s -> 5.6 m, leg2 20 s -> 8 m). Real vehicle:
    the camera when [vision] is enabled, else None (timed legs)."""
    if args.sim:
        from auv.perception import SimulatedPerception
        cfg.nav.enabled = True           # the sim source needs the pose estimate
        cfg.nav.max_position_sigma_m = 6.0
        cfg.nav.gate_x_m = min(cfg.nav.gate_x_m, 5.0)
        log("sim: localisation estimate enabled (it poses the simulated perception)")
        leg1_m = cfg.task2.leg1_s * 0.4
        return SimulatedPerception(
            targets={"gate_red": (cfg.nav.gate_x_m, -cfg.nav.gate_halfwidth_m),
                     "gate_green": (cfg.nav.gate_x_m, cfg.nav.gate_halfwidth_m),
                     "pinger": (leg1_m + cfg.task2.leg2_s * 0.4 - 2.0, 0.4),
                     "drum_blue": (leg1_m + cfg.task2.leg2_s * 0.4 - 2.0, 0.4)},
            max_range_m=8.0, seed=cfg.sim.seed)
    if not cfg.vision.enabled:
        return None
    from auv.vision import make_vision
    return make_vision(cfg.vision, log=log)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "task2.toml"))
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
            # task2.toml overrides per key; the rest ([vision], gains, nav...)
            # is inherited from config.toml
            cfg = load(args.config, base=os.path.join(HERE, "config.toml"))
        except (OSError, ValueError) as exc:
            print(f"config problem in {args.config}: {exc}", file=sys.stderr)
            return 2

        log, log_fh, stamp = make_logger(os.path.join(HERE, "logs"), "task2")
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

        dropper = make_dropper(cfg, vehicle=vehicle, sim=args.sim, log=log)
        if not surface_start(cfg, vehicle, args, log):
            return 0

        vehicle.poll()
        s, t = vehicle.state, cfg.task2
        log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
        log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}, "
            f"dropper {cfg.dropper.type}")
        log(f"task2 plan: dive {t.transit_depth_m} m, fwd {t.leg1_s}s @ {t.leg1_power}, "
            f"dive {t.drop_depth_m} m, fwd {t.leg2_s}s @ {t.leg2_power}, hover {t.settle_s}s, "
            f"DROP, back {t.retreat_s}s @ {t.retreat_power}, timeout {t.mission_timeout_s}s"
            + (" [AUTO]" if args.auto else ""))

        if not ask_go(args, log):
            return 0

        perception = build_perception(cfg, args, log)
        csv_name = f"task2_{stamp}_sim.csv" if args.sim else f"task2_{stamp}.csv"
        mission = Task2Mission(cfg, vehicle, dropper, log=log,
                               csv_path=os.path.join(HERE, "logs", csv_name),
                               perception=perception)
        install_signal_handlers(mission)

        final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn,
                         telemetry=telemetry)
        log(f"finished: {final} {mission.reason}".rstrip())
        log(f"ball released {dropper.fired} time(s)")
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
