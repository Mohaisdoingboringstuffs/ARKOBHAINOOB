"""Shared operator-run scaffolding for run_mission.py / run_task2/3/4.py.

One place for the parts every runner repeats: the timestamped logger (console
+ logs/<name>_<stamp>.log), the vehicle builder (Bar30 on I2C + MAVLink, or
the built-in simulator), the kill-file check, the AUTO/interactive surface
start (zero depth + GO), and the Ctrl-C signal wiring. A fix to the operator
flow lands in every runner at once - the same reason BaseMission exists for
the missions themselves.
"""
from __future__ import annotations

import os
import signal
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))


def make_logger(log_dir: str, name: str, stamp: str | None = None):
    """Timestamped logger writing to the console AND logs/<name>_<stamp>.log.
    Returns (log_fn, open_file_handle, stamp)."""
    stamp = stamp or datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(log_dir, exist_ok=True)
    fh = open(os.path.join(log_dir, f"{name}_{stamp}.log"), "w")

    def log(msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
        print(line, flush=True)
        fh.write(line + "\n")
        fh.flush()

    return log, fh, stamp


def build_vehicle(cfg, sim: bool, log):
    """The MAVLink vehicle (+ its own-I2C Bar30 reader when configured), or the
    built-in simulator. Returns (vehicle, clock_fn, sleep_fn)."""
    if sim:
        from .sim import SimClock, SimVehicle, sim_kwargs
        clock = SimClock()
        return SimVehicle(clock, log=log, **sim_kwargs(cfg.sim)), clock, clock.sleep
    from .vehicle import MavVehicle
    reader = None
    if cfg.depth.source == "i2c":
        from .bar30 import Bar30, Bar30Reader
        reader = Bar30Reader(Bar30(bus=cfg.depth.i2c_bus, model=cfg.depth.bar30_model, log=log),
                             log=log).start()
        log(f"Bar30 on I2C bus {cfg.depth.i2c_bus} started")
    vehicle = MavVehicle(cfg.link, cfg.depth.water_density, log=log, depth_mode=cfg.depth.mode,
                         depth_reader=reader)
    return vehicle, time.monotonic, time.sleep


def kill_file_blocks(cfg, log) -> bool:
    """True (and logged) when the kill file exists - the runner must not start."""
    if os.path.exists(cfg.safety.kill_file):
        log(f"Kill file {cfg.safety.kill_file} exists. Remove it "
            f"(rm {cfg.safety.kill_file}) and start again.")
        return True
    return False


def surface_start(cfg, vehicle, args, log) -> bool:
    """Zero depth at the surface, AUTO or interactive. True = ready to arm.

    --auto (the unattended mode): no operator input at all - a short settle,
    then calibrate_surface. Made for ssh + tmux runs where the wifi drops:
    hold the vehicle at the start wall, launch, let go. Interactive asks the
    standard question first. Returns False if the operator bailed (the
    vehicle was NOT armed)."""
    try:
        if args.auto:
            log(f"AUTO MODE: no operator input. Depth zeroed at the surface in 2 s, "
                f"then the run starts by itself ({cfg.mission.start_delay_s:.0f} s countdown). "
                f"Hold the vehicle at the start wall, launch, let go.")
            time.sleep(2.0)
            vehicle.calibrate_surface(3.0)
        else:
            if not args.sim:
                input("Vehicle floating AT THE SURFACE, Bar30 just under water? "
                      "Press Enter to zero depth...")
            vehicle.calibrate_surface(3.0)
        return True
    except (KeyboardInterrupt, EOFError):
        print("\nstopped. Vehicle was not armed.")
        return False


def ask_go(args, log) -> bool:
    """--auto / --sim start by themselves; interactive waits for the typed GO."""
    if args.auto or args.sim:
        return True
    try:
        answer = input("Type GO to arm and start (anything else exits): ").strip()
    except (KeyboardInterrupt, EOFError):
        print("\nstopped. Vehicle was not armed.")
        return False
    if answer != "GO":
        log("Not started. Vehicle was not armed.")
        return False
    return True


def install_signal_handlers(mission) -> None:
    """Ctrl-C / kill: flag the mission; the loop aborts and disarms on its
    next tick (never mid-write), which is the safe path."""
    def on_signal(signum, _frame):
        mission.stop_requested = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
