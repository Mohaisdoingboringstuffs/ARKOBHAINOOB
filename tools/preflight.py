#!/usr/bin/env python3
"""Pre-dive checklist. Reads and probes only - never arms, never writes a parameter.

    python3 tools/preflight.py               # software checks: config, imports, disk, kill file
    python3 tools/preflight.py --hardware    # + Bar30 on I2C + Pixhawk link + parameter spot-check

Run it in the pool right before a dive (the software part also runs in CI,
after the unit tests). Exit code 0 = everything passed, 1 = at least one
check failed, so `python3 tools/preflight.py --hardware && python3 run_mission.py`
is a safe pattern.

Hardware checks are skipped with a clear [skip] line when the hardware is not
connected - a missing Pixhawk fails the check only when --hardware is given.
"""
from __future__ import annotations

import argparse
import os
import shutil
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

from auv.config import load                       # noqa: E402

MIN_FREE_GB = 0.2


def software_checks(cfg_path: str) -> list:
    checks = []   # (name, ok, detail)

    v = sys.version_info
    checks.append(("python >= 3.8", v >= (3, 8), f"{v.major}.{v.minor}.{v.micro}"))

    missing = []
    for mod in ("pymavlink", "serial", "smbus2"):
        try:
            __import__(mod)
        except ImportError:
            missing.append(mod)
    if sys.version_info < (3, 11):
        try:
            __import__("tomli")
        except ImportError:
            missing.append("tomli")
    checks.append(("required modules", not missing,
                   "all present" if not missing else
                   f"missing: {', '.join(missing)}  ->  pip install -r requirements.txt"))

    try:
        cfg = load(cfg_path)
        checks.append((f"config {os.path.basename(cfg_path)} loads + validates", True,
                       f"depth {cfg.depth.target_m} m, mode {cfg.flight_mode}"))
    except (OSError, ValueError) as exc:
        checks.append((f"config {os.path.basename(cfg_path)} loads + validates", False, str(exc)))
        return checks    # the rest of the checks depend on the config

    kill = cfg.safety.kill_file
    checks.append(("kill file absent", not os.path.exists(kill),
                   f"{kill} not present" if not os.path.exists(kill)
                   else f"{kill} exists  ->  rm {kill}"))

    try:
        free_gb = shutil.disk_usage(ROOT).free / 1e9
        checks.append((f"disk free > {MIN_FREE_GB} gb", free_gb > MIN_FREE_GB,
                       f"{free_gb:.1f} gb free on the repo disk"))
    except OSError as exc:
        checks.append(("disk free", False, str(exc)))

    try:
        logs = os.path.join(ROOT, "logs")
        os.makedirs(logs, exist_ok=True)
        probe = os.path.join(logs, ".preflight_probe")
        with open(probe, "w") as fh:
            fh.write("x")
        os.remove(probe)
        checks.append(("logs/ writable", True, "telemetry csv + log files can be written"))
    except OSError as exc:
        checks.append(("logs/ writable", False, str(exc)))

    return checks


def bar30_check(cfg) -> tuple:
    """One Bar30 reading on the configured I2C bus. (name, ok, detail)."""
    if cfg.depth.source != "i2c":
        return ("bar30 on i2c", True, "skipped: depth.source is not i2c")
    try:
        from auv.bar30 import Bar30
        sensor = Bar30(bus=cfg.depth.i2c_bus, model=cfg.depth.bar30_model, log=lambda *_: None)
        sensor.init()
        hpa, temp = sensor.read()
        ok = 700.0 <= hpa <= 1300.0
        return ("bar30 on i2c answers", ok,
                f"{hpa:.1f} hPa, {temp:.1f} C, model {sensor.model}"
                + ("" if ok else "  ->  not a surface pressure; is it in air / at the surface?"))
    except Exception as exc:
        return ("bar30 on i2c answers", False,
                f"{type(exc).__name__}: {exc}  ->  wiring, i2c_bus ({cfg.depth.i2c_bus}), or run tools/check_bar30.py")


def pixhawk_checks(cfg, url: str, baud: int) -> list:
    """Link + parameter spot-check. Read-only: fetches params, sends nothing else."""
    from pymavlink import mavutil
    checks = []
    try:
        m = mavutil.mavlink_connection(url, baud=baud, source_system=cfg.link.source_system,
                                       source_component=cfg.link.source_component)
        hb = m.wait_heartbeat(timeout=10.0)
        if hb is None:
            raise RuntimeError("no heartbeat in 10 s")
        checks.append(("pixhawk heartbeat", True,
                       f"system {hb.get_srcSystem()}, type {hb.type}"
                       + ("" if hb.type == mavutil.mavlink.MAV_TYPE_SUBMARINE
                          else "  ->  not a submarine; is ArduSub flashed?")))
        modes = m.mode_mapping() or {}
        want = cfg.flight_mode
        checks.append((f"mode {want} available", want in modes,
                       f"has: {', '.join(sorted(modes))}" if want in modes else f"has: {sorted(modes)}"))
    except Exception as exc:
        checks.append(("pixhawk link", False,
                       f"{type(exc).__name__}: {exc}  ->  cable, url ({url}), or run tools/check_link.py"))
        return checks

    def read_param(name, timeout=3.0):
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is not None and msg.param_id == name:
                return msg.param_value
        return None

    spot = {"JS_GAIN_DEFAULT": 1.0, "SYSID_MYGCS": 255.0, "SERVO3_FUNCTION": 33.0,
            "SERVO10_FUNCTION": 40.0}
    for name, want in spot.items():
        got = read_param(name)
        ok = got is not None and abs(got - want) < 1e-3
        checks.append((f"param {name} = {want:g}", ok,
                       "ok" if ok else f"got {got if got is not None else 'not found'}  ->  "
                       f"python3 tools/set_pixhawk_params.py --apply"))
    if cfg.preflight.verify_failsafe_params:
        checks.extend(failsafe_param_checks(m, cfg.preflight))
    else:
        checks.append(("failsafe params verified", True,
                       "[skip] preflight.verify_failsafe_params = false in the config"))
    try:
        m.close()
    except Exception:
        pass
    return checks


def failsafe_param_checks(m, pf) -> list:
    """Verify the ArduSub failsafe configuration (read-only).

    The README always claimed the pilot-input failsafe as a safety layer; these
    checks actually verify it against the vehicle, using the parameter names
    from ArduSub's own source (FS_PILOT_TIMEOUT / FS_PILOT_INPUT; older 4.5.x
    firmware called the timeout PILOT_INPUT_TMO - both are probed).
    """
    checks = []

    def read(name):
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is not None and msg.param_id == name:
                return msg.param_value
        return None

    def add(name, ok, detail):
        checks.append((name, ok, detail))

    # pilot-input failsafe: our companion code drives the vehicle with
    # MANUAL_CONTROL. If THIS code hangs while the vehicle is armed, ArduSub
    # must stop, not keep swimming blind.
    timeout_val, timeout_name = None, None
    for name in ("FS_PILOT_TIMEOUT", "PILOT_INPUT_TMO"):
        v = read(name)
        if v is not None:
            timeout_val, timeout_name = v, name
            break
    if timeout_val is None:
        add("failsafe pilot-input timeout readable", False,
            "neither FS_PILOT_TIMEOUT nor PILOT_INPUT_TMO answered - firmware too old? "
            "update ArduSub or check manually in QGC")
    elif timeout_val > pf.fs_pilot_timeout_max_s:
        add(f"failsafe {timeout_name} <= {pf.fs_pilot_timeout_max_s:g} s", False,
            f"got {timeout_val:g} s -> python3 tools/set_pixhawk_params.py "
            f"--set {timeout_name}={pf.fs_pilot_timeout_max_s:g} --apply")
    else:
        add(f"failsafe {timeout_name} <= {pf.fs_pilot_timeout_max_s:g} s", True,
            f"ok ({timeout_val:g} s)")

    v = read("FS_PILOT_INPUT")
    if v is None:
        add("failsafe FS_PILOT_INPUT readable", True,
            "[warn] not on this firmware - verify the pilot-input failsafe in QGC")
    elif v < 1 and pf.require_fs_pilot_input:
        add("failsafe FS_PILOT_INPUT not Disabled", False,
            f"got {v:.0f} (Disabled) -> the vehicle would keep flying if this computer "
            "hangs. Set it to 1 (warn) or 2 (disarm): "
            "python3 tools/set_pixhawk_params.py --set FS_PILOT_INPUT=2 --apply")
    else:
        add("failsafe FS_PILOT_INPUT not Disabled", True, f"ok ({v:.0f})")

    v = read("FS_GCS_ENABLE")
    if v is None:
        add("failsafe FS_GCS_ENABLE readable", True, "[warn] not on this firmware")
    elif v == 0:
        add("failsafe FS_GCS_ENABLE not Disabled", True,
            f"[warn] disabled ({v:.0f}): losing the ground station telemetry will not stop "
            "ArduSub itself. The companion's own heartbeat timeout still aborts the mission.")
    else:
        add("failsafe FS_GCS_ENABLE not Disabled", True, f"ok ({v:.0f})")

    v = read("FS_EKF_ACTION")
    if v is None:
        add("failsafe FS_EKF_ACTION readable", True, "[warn] not on this firmware")
    elif v < 1 and pf.require_fs_ekf_action:
        add("failsafe FS_EKF_ACTION not Disabled", False,
            f"got {v:.0f} (Disabled) -> python3 tools/set_pixhawk_params.py --set "
            "FS_EKF_ACTION=2 --apply")
    else:
        add("failsafe FS_EKF_ACTION not Disabled", True, f"ok ({v:.0f})")

    v = read("FS_CRASH_CHECK")
    if v is None:
        add("failsafe FS_CRASH_CHECK readable", True, "[warn] not on this firmware")
    elif v < 1 and pf.require_fs_crash_check:
        add("failsafe FS_CRASH_CHECK not Disabled", False, f"got {v:.0f} (Disabled)")
    else:
        add("failsafe FS_CRASH_CHECK not Disabled", True,
            f"ok ({v:.0f})" if v >= 1 else f"[warn] disabled ({v:.0f})")

    v = read("FS_LEAK_ENABLE")
    if v is None:
        add("failsafe FS_LEAK_ENABLE readable", True,
            "[warn] not readable; if a leak sensor is wired, check it in QGC")
    elif v < 1 and pf.require_fs_leak:
        add("failsafe FS_LEAK_ENABLE not Disabled", False, f"got {v:.0f} (Disabled)")
    else:
        add("failsafe FS_LEAK_ENABLE not Disabled", True,
            f"ok ({v:.0f})" if v >= 1 else f"[warn] disabled ({v:.0f}) (no leak sensor configured?)")

    return checks


def run_checks(cfg_path: str, hardware: bool, url: str, baud: int) -> list:
    checks = software_checks(cfg_path)
    cfg_ok = all(ok for name, ok, _ in checks if name.startswith("config"))
    if not cfg_ok:
        return checks    # config is broken; the hardware checks cannot run meaningfully
    if not hardware:
        checks.append(("bar30 on i2c answers", True, "[skip] add --hardware to probe the sensor"))
        checks.append(("pixhawk link + params", True, "[skip] add --hardware to probe the link"))
        return checks
    cfg = load(cfg_path)
    checks.append(bar30_check(cfg))
    checks.extend(pixhawk_checks(cfg, url, baud))
    return checks


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(ROOT, "config.toml"))
    ap.add_argument("--hardware", action="store_true", help="also probe the Bar30 and the Pixhawk (read-only)")
    ap.add_argument("--url", default=None, help="pixhawk url for --hardware (default: [link] url in the config)")
    ap.add_argument("--baud", type=int, default=None, help="pixhawk baud for --hardware (default: [link] baud)")
    a = ap.parse_args()

    url = a.url
    baud = a.baud
    if (url is None or baud is None) and a.hardware:
        try:
            cfg = load(a.config)
            url = url or cfg.link.url
            baud = baud or cfg.link.baud
        except (OSError, ValueError):
            pass    # the config check below reports it properly

    checks = run_checks(a.config, a.hardware, url or "/dev/ttyACM0", baud or 115200)
    failed = 0
    print(f"preflight ({'software + hardware' if a.hardware else 'software only'}):")
    for name, ok, detail in checks:
        if not ok:
            failed += 1
        mark = "pass" if ok else "FAIL"
        print(f"  [{mark}] {name:34s} {detail}")
    if failed:
        print(f"{failed} check(s) FAILED - fix them before diving.")
        return 1
    print("all checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
