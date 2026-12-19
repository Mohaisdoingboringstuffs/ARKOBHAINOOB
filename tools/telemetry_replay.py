#!/usr/bin/env python3
"""Replay a logged run's csv as live telemetry udp packets.

Lets you test / demo the ground station's telemetry tab (and any telemetry
consumer) without the vehicle: it reads a logs/*.csv written by a run (or a
bench test) and sends the same json packets auv/telemetry.py would send,
sped up by --speed.

    python3 tools/telemetry_replay.py                          # newest csv, x10, udp 14555
    python3 tools/telemetry_replay.py logs/run_x.csv --speed 5
    python3 tools/telemetry_replay.py --host 192.168.1.20      # unicast to the laptop
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import socket
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def packet(row: dict) -> bytes:
    """One csv row -> the same json line auv/telemetry.py sends."""
    data = {
        "t": _f(row.get("t")),
        "state": row.get("state") or "?",
        "reason": "",
        "depth": _f(row.get("depth")),
        "depth_sp": _f(row.get("depth_sp")),
        "depth_target": None,
        "bar30_depth": _f(row.get("bar30_depth")),
        "heading": _f(row.get("heading")),
        "heading_sp": _f(row.get("heading_sp")),
        "fwd": _f(row.get("fwd")),
        "vert": _f(row.get("vert")),
        "yaw": _f(row.get("yaw")),
        "roll": _f(row.get("roll")),
        "pitch": _f(row.get("pitch")),
        "armed": row.get("armed") == "1",
        "mode": row.get("mode") or "?",
        "dropped": 0,
        "replay": True,
    }
    return (json.dumps(data) + "\n").encode()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", default=None, help="csv file (default: the newest in logs/)")
    ap.add_argument("--host", default="255.255.255.255", help="where to send (default: lan broadcast)")
    ap.add_argument("--port", type=int, default=14555)
    ap.add_argument("--speed", type=float, default=10.0, help="replay speed multiplier (default 10)")
    a = ap.parse_args()

    path = a.csv
    if path is None:
        logs = os.path.join(ROOT, "logs")
        cands = sorted((f for f in os.listdir(logs) if f.endswith(".csv")),
                       key=lambda f: os.path.getmtime(os.path.join(logs, f))) if os.path.isdir(logs) else []
        if not cands:
            raise SystemExit(f"no csv files in {logs}; run a mission first (make sim)")
        path = os.path.join(logs, cands[-1])

    with open(path, newline="") as fh:
        reader = csv.DictReader(fh)
        rows = list(reader)
    if not rows:
        raise SystemExit(f"{path}: no data rows")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    except OSError:
        pass

    print(f"replaying {len(rows)} rows from {path} -> udp {a.host}:{a.port} at x{a.speed:g}")
    sent = 0
    t0 = _f(rows[0].get("t")) or 0.0
    wall0 = time.monotonic()
    try:
        for row in rows:
            sock.sendto(packet(row), (a.host, a.port))
            sent += 1
            t_now = _f(row.get("t"))
            if t_now is not None:
                target = wall0 + (t_now - t0) / max(a.speed, 1e-6)
                delay = target - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
    except KeyboardInterrupt:
        print("\nstopped.")
    finally:
        sock.close()
    print(f"sent {sent} packets.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
