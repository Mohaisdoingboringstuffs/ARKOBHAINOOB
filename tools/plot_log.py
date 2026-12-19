#!/usr/bin/env python3
"""Turn one run's csv (logs/run_*.csv, logs/task2_*.csv, logs/bench_*.csv)
into tuning numbers and an optional plot.

    python3 tools/plot_log.py logs/run_20261217_101010.csv --summary
    python3 tools/plot_log.py logs/run_20261217_101010.csv --png tracking.png

--summary always works (stdlib only): duration, state timeline, how well
depth / heading tracked their setpoints, and the achieved loop rate. Look at
it after every pool run: if the depth error grew when the forward thrusters
started, raise kp or hover_bias; if the heading rms is a few degrees, the
straightening is fine.

--png draws depth / heading / commands against time. It needs matplotlib
(`pip install matplotlib` on the pi or laptop); without it the tool prints a
clear hint and nothing else.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import statistics
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

from auv.control import wrap180                  # noqa: E402

IDLE_STATES = ("COUNTDOWN", "ARM", "DONE", "ABORT")

def load_csv(path: str) -> dict:
    """Read one telemetry csv -> {'header': [...], 'rows': [dict[str, str]]}."""
    with open(path, newline="") as fh:
        reader = csv.reader(fh)
        header = next(reader)
        rows = [dict(zip(header, row)) for row in reader]
    if not rows:
        raise SystemExit(f"{path}: no data rows")
    return {"header": header, "rows": rows}


def _f(row: dict, key: str) -> float:
    v = row.get(key)
    try:
        return float(v) if v is not None else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def active_rows(rows) -> list:
    return [r for r in rows if r.get("state") not in IDLE_STATES]


def summary(path: str) -> str:
    data = load_csv(path)
    rows = data["rows"]
    act = active_rows(rows)
    lines = [f"file: {path}", f"rows: {len(rows)} ({len(act)} in active states)"]

    t0, t1 = _f(rows[0], "t"), _f(rows[-1], "t")
    lines.append(f"duration: {t1 - t0:.1f} s")

    # state timeline, compact: "COUNTDOWN 10.0 -> DESCEND 4.1 -> ..."
    timeline, cur, start = [], None, None
    for r in rows:
        st = r.get("state", "?")
        if st != cur:
            if cur is not None:
                timeline.append(f"{cur} {_f(r, 't') - start:.1f}")
            cur, start = st, _f(r, "t")
    if cur is not None:
        timeline.append(f"{cur} {t1 - start:.1f}")
    lines.append("states: " + " -> ".join(timeline))

    # depth tracking (needs the depth_sp column; bench heading csv has none)
    if "depth_sp" in data["header"]:
        errs, over = [], []
        for r in act:
            d, sp = _f(r, "depth"), _f(r, "depth_sp")
            if not (math.isnan(d) or math.isnan(sp)):
                errs.append(d - sp)
        if errs:
            rms = math.sqrt(statistics.fmean(e * e for e in errs))
            lines.append(f"depth tracking: mean |error| {statistics.fmean(abs(e) for e in errs):.3f} m, "
                         f"rms {rms:.3f} m, worst {max(errs):+.3f} / {min(errs):+.3f} m")
    if "heading_sp" in data["header"]:
        errs = []
        for r in act:
            h, sp = _f(r, "heading"), _f(r, "heading_sp")
            if not (math.isnan(h) or math.isnan(sp)):
                errs.append(wrap180(h - sp))
        if errs:
            rms = math.sqrt(statistics.fmean(e * e for e in errs))
            lines.append(f"heading tracking: mean |error| {statistics.fmean(abs(e) for e in errs):.1f} deg, "
                         f"rms {rms:.1f} deg")

    # loop rate from the dt of consecutive rows
    dts = [_f(b, "t") - _f(a, "t") for a, b in zip(act, act[1:]) if _f(b, "t") > _f(a, "t")]
    if dts:
        med = statistics.median(dts)
        lines.append(f"loop rate: {1.0 / med:.1f} hz (median dt {med * 1000:.1f} ms)" if med > 0 else "")
    return "\n".join(ln for ln in lines if ln)


def plot(path: str, out_png: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed - the png needs it (pip install matplotlib). "
              "--summary works without it.", file=sys.stderr)
        raise SystemExit(2)

    data = load_csv(path)
    rows = data["rows"]
    t = [_f(r, "t") for r in rows]

    def col(key):
        return [_f(r, key) for r in rows]

    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True, constrained_layout=True)
    fig.suptitle(os.path.basename(path))

    ax = axes[0]
    if "depth_sp" in data["header"]:
        ax.plot(t, col("depth_sp"), label="depth setpoint", lw=1.2)
        ax.plot(t, col("depth"), label="depth", lw=1.0)
        if "bar30_depth" in data["header"]:
            ax.plot(t, col("bar30_depth"), label="bar30 raw", lw=0.7, alpha=0.6)
        ax.set_ylabel("depth [m]")
    else:
        ax.plot(t, col("depth"), label="depth", lw=1.0)
        ax.set_ylabel("depth [m]")
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    if "heading_sp" in data["header"]:
        ax.plot(t, col("heading_sp"), label="heading setpoint", lw=1.2)
    ax.plot(t, col("heading"), label="heading", lw=1.0)
    ax.set_ylabel("heading [deg]")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    ax.plot(t, col("fwd"), label="forward", lw=1.0)
    ax.plot(t, col("vert"), label="vertical (+down)", lw=1.0)
    ax.plot(t, col("yaw"), label="yaw (+cw)", lw=1.0)
    ax.set_ylabel("command [-1..1]")
    ax.set_xlabel("time [s]")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # state bands so the plot can be read against the timeline
    if "state" in data["header"]:
        bounds, prev, start = [], None, None
        for ti, r in zip(t, rows):
            st = r.get("state", "?")
            if st != prev:
                if prev is not None:
                    bounds.append((start, ti, prev))
                prev, start = st, ti
        if prev is not None:
            bounds.append((start, t[-1], prev))
        for ax in axes:
            for start_t, end_t, st in bounds:
                if st in IDLE_STATES:
                    ax.axvspan(start_t, end_t, color="0.85", alpha=0.35, zorder=0)

    fig.savefig(out_png, dpi=140)
    print(f"wrote {out_png}")


def newest_csv(logs_dir: str) -> str:
    cands = sorted((f for f in os.listdir(logs_dir) if f.endswith(".csv")),
                   key=lambda f: os.path.getmtime(os.path.join(logs_dir, f)))
    if not cands:
        raise SystemExit(f"no csv files in {logs_dir}")
    return os.path.join(logs_dir, cands[-1])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", default=None, help="csv file (default: the newest in logs/)")
    ap.add_argument("--summary", action="store_true", help="print the tuning numbers (default when no --png)")
    ap.add_argument("--png", metavar="FILE", default=None, help="also draw depth/heading/commands to a png")
    a = ap.parse_args()

    path = a.csv or newest_csv(os.path.join(ROOT, "logs"))
    print(summary(path))
    if a.png:
        plot(path, a.png)
    elif not a.summary:
        print("\n(add --png FILE to draw the run, or --summary to be quiet about it)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
