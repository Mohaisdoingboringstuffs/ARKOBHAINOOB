#!/usr/bin/env python3
"""Full-competition unattended run: every enabled task, one after another.

    python3 run_all.py                       # all tasks in [autonomy] order
    python3 run_all.py --only task2,task4    # a subset, same unattended flow
    python3 run_all.py --sim                 # rehearse the whole day in the sim

Made for the real constraint: you ssh in, start it inside tmux, walk to the
pool edge - and the wifi drops as soon as the vehicle swims. NOTHING later
needs a connection. Each task: the vehicle floats at the surface -> depth is
zeroed by itself -> the task's countdown runs -> the task runs to DONE or
ABORT -> disarm -> the vehicle floats up -> wait for the surface -> next task.

Order and behaviour come from [autonomy] in config.toml (order, whether one
task's abort stops the rest, the between-tasks hold). A task that aborts is
logged with its reason; with continue_on_abort = true the remaining tasks
still run. Kill everything at any time: Ctrl-C (tmux send-keys C-c works from
the ground station), `touch /tmp/auv_kill`, or the physical kill switch.

Between tasks the run RE-ZEROES depth at the surface. If the vehicle does not
surface within [autonomy] surface_wait_timeout_s the sequence stops instead of
diving off a wrong zero.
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
from auv.telemetry import make_telemetry          # noqa: E402

TASK_KEYS = ("qual", "task2", "task3", "task4")
TASK_TOML = {"qual": "config.toml", "task2": "task2.toml",
             "task3": "task3.toml", "task4": "config.toml"}


def plan_tasks(order, only=None) -> list:
    """The task sequence to run: [autonomy] order, filtered by --only.
    Raises ValueError on unknown/duplicate names (config validation already
    catches the toml; this catches hand-typed --only lists)."""
    order = list(order)
    unknown = [t for t in order if t not in TASK_KEYS]
    if unknown:
        raise ValueError(f"unknown task(s) {unknown}; choose from {TASK_KEYS}")
    if len(set(order)) != len(order):
        raise ValueError("task order must not repeat a task")
    if only:
        want = [t.strip() for t in only.split(",") if t.strip()]
        bad = [t for t in want if t not in TASK_KEYS]
        if bad:
            raise ValueError(f"unknown task(s) {bad} in --only; choose from {TASK_KEYS}")
        keep = set(want)
        order = [t for t in order if t in keep]
        missing = keep - set(order)
        if missing:
            raise ValueError(f"--only asked for {sorted(missing)} but [autonomy] "
                             "order does not include them")
    return order


def wait_surfaced(vehicle, depth_band: float, timeout_s: float, log,
                  clock=time.monotonic, sleep=time.sleep) -> bool:
    """True when the vehicle has been inside `depth_band` of the surface for
    2 s straight. False on timeout - the caller must NOT re-zero depth."""
    deadline = clock() + timeout_s
    below_since = None
    log(f"waiting for the vehicle to surface (band {depth_band:.2f} m, "
        f"timeout {timeout_s:.0f} s)...")
    while clock() < deadline:
        vehicle.poll()
        d = vehicle.state.depth
        if d <= depth_band:
            below_since = below_since if below_since is not None else clock()
            if clock() - below_since >= 2.0:
                return True
        else:
            below_since = None
        sleep(0.2)
    log(f"vehicle did NOT surface within {timeout_s:.0f} s "
        f"(depth {vehicle.state.depth:.2f} m) - stopping the sequence rather "
        "than re-zeroing depth mid-water")
    return False


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.toml"))
    ap.add_argument("--sim", action="store_true", help="rehearse everything in the simulator")
    ap.add_argument("--only", default="",
                    help="comma list subset of [autonomy] order, e.g. task2,task4")
    args = ap.parse_args()

    log_fh = None
    vision = None
    results = []          # (task, final_state, reason)
    try:
        try:
            cfg = load(args.config)
            tasks = plan_tasks(cfg.autonomy.order, args.only)
        except (OSError, ValueError) as exc:
            print(f"config problem: {exc}", file=sys.stderr)
            return 2

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        log_dir = os.path.join(HERE, "logs")
        os.makedirs(log_dir, exist_ok=True)
        log_fh = open(os.path.join(log_dir, f"all_{stamp}.log"), "w")

        def log(msg: str) -> None:
            line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
            print(line, flush=True)
            if log_fh is not None:
                log_fh.write(line + "\n")
                log_fh.flush()

        if os.path.exists(cfg.safety.kill_file):
            log(f"Kill file {cfg.safety.kill_file} exists. Remove it (rm {cfg.safety.kill_file}) and start again.")
            return 2

        log(f"AUTO RUN: tasks {' -> '.join(tasks)}; one vehicle, no operator input, "
            f"kill = Ctrl-C / touch {cfg.safety.kill_file} / physical switch")

        # the vehicle is built once: every task reuses the same link + Bar30
        import run_mission as rm
        ns = argparse.Namespace(sim=args.sim)
        try:
            vehicle, clock_fn, sleep_fn = rm.build_vehicle(cfg, args.sim, log)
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

        # one camera for the whole day (real vehicle + [vision] enabled only)
        if not args.sim and cfg.vision.enabled:
            from auv.vision import make_vision
            vision = make_vision(cfg.vision, log=log)
            if vision is None:
                log("vision did not start - vision-steered tasks fall back to their "
                    "timed legs (rehearsal where perception is required)")

        seq_abort = None
        for idx, task in enumerate(tasks, 1):
            log("=" * 62)
            log(f"TASK {idx}/{len(tasks)}: {task}")
            if os.path.exists(cfg.safety.kill_file):
                seq_abort = f"kill file appeared before {task}"
                break

            task_toml = os.path.join(HERE, TASK_TOML[task])
            try:
                tcfg = load(task_toml, base=args.config if task_toml != args.config else None)
            except (OSError, ValueError) as exc:
                log(f"skipping {task}: its config {task_toml} does not load: {exc}")
                results.append((task, "SKIP", str(exc)))
                if not cfg.autonomy.continue_on_abort:
                    seq_abort = f"{task} config invalid"
                    break
                continue

            if not wait_surfaced(vehicle, max(0.15, tcfg.depth.tolerance_m),
                                 cfg.autonomy.surface_wait_timeout_s, log,
                                 clock=clock_fn, sleep=sleep_fn):
                seq_abort = "vehicle never surfaced between tasks"
                break

            # zero depth at the surface, then straight into the countdown
            time.sleep(2.0)     # let the surface reading settle
            vehicle.calibrate_surface(3.0)
            vehicle.poll()
            log(f"surface zeroed (depth {vehicle.state.depth:.2f} m, heading "
                f"{vehicle.state.heading:.1f} deg) - starting {task} "
                f"({tcfg.mission.start_delay_s:.0f} s countdown)")

            telemetry = make_telemetry(tcfg, log=log)
            perception = vision
            mission = None
            try:
                if task == "qual":
                    mission = rm.QualificationMission(tcfg, vehicle, log=log,
                                                      csv_path=os.path.join(
                                                          log_dir, f"all_{stamp}_qual.csv"),
                                                      perception=perception)
                elif task == "task2":
                    import run_task2 as rt2
                    from auv.dropper import make_dropper
                    dropper = make_dropper(tcfg, vehicle=vehicle, sim=args.sim, log=log)
                    perception = rt2.build_perception(tcfg, ns, log) if args.sim else vision
                    mission = rt2.Task2Mission(tcfg, vehicle, dropper, log=log,
                                               csv_path=os.path.join(
                                                   log_dir, f"all_{stamp}_task2.csv"),
                                               perception=perception)
                elif task == "task3":
                    import run_task3 as rt3
                    perception = rt3.build_perception(tcfg, ns, log) if args.sim else vision
                    manipulator = rt3.build_manipulator(tcfg, ns, log)
                    mission = rt3.Task3Mission(tcfg, vehicle, log=log,
                                               csv_path=os.path.join(
                                                   log_dir, f"all_{stamp}_task3.csv"),
                                               perception=perception,
                                               manipulator=manipulator)
                elif task == "task4":
                    import run_task4 as rt4
                    perception = rt4.build_perception(tcfg, ns, log) if args.sim else vision
                    mission = rt4.Task4Mission(tcfg, vehicle, perception=perception,
                                               log=log,
                                               csv_path=os.path.join(
                                                   log_dir, f"all_{stamp}_task4.csv"))

                def on_signal(signum, _frame):
                    if mission is not None:
                        mission.stop_requested = True
                signal.signal(signal.SIGINT, on_signal)
                signal.signal(signal.SIGTERM, on_signal)

                final = run_loop(mission, vehicle, tcfg.safety.loop_hz,
                                 clock=clock_fn, sleep=sleep_fn, telemetry=telemetry)
                log(f"{task} finished: {final} {mission.reason}".rstrip())
                if task == "task4":
                    log(f"{task} bumped: {'-'.join(mission.bumped) or 'nothing'}")
                if task == "task3":
                    log(f"{task} grasp: {'confirmed' if mission.grasp_ok else 'no grip'} "
                        f"(rehearsal: {mission.rehearsal})")
                results.append((task, final, mission.reason))
                if final != "DONE":
                    if not cfg.autonomy.continue_on_abort:
                        seq_abort = f"{task} did not finish (continue_on_abort = false)"
                        break
                    log(f"{task} ended early - continuing with the next task "
                        "(continue_on_abort = true)")
            except KeyboardInterrupt:
                raise
            except Exception as exc:
                log(f"{task} crashed: {exc!r} - the vehicle was left disarmed")
                results.append((task, "CRASH", repr(exc)))
                vehicle.disarm()
                if not cfg.autonomy.continue_on_abort:
                    seq_abort = f"{task} crashed"
                    break
            finally:
                if telemetry is not None:
                    telemetry.close()

        log("=" * 62)
        for task, final, reason in results:
            log(f"RESULT {task}: {final} {reason}".rstrip())
        if seq_abort:
            log(f"sequence stopped: {seq_abort}")
        log("all tasks complete; vehicle disarmed (it floats up)")
        return 1 if (seq_abort or any(f != "DONE" for _t, f, _r in results)) else 0
    except KeyboardInterrupt:
        print("\nstopped by operator (Ctrl-C). The vehicle was left disarmed.", file=sys.stderr)
        return 130
    finally:
        if vision is not None:
            try:
                vision.close()
            except Exception:
                pass
        if log_fh is not None:
            log_fh.close()


if __name__ == "__main__":
    sys.exit(main())
