#!/usr/bin/env python3
"""Bench check of the camera + detector: live detections, nothing arms.

    python3 tools/check_camera.py                  # 20 s of detection lines
    python3 tools/check_camera.py --seconds 60
    python3 tools/check_camera.py --save frame.png # also save one raw frame

Poolside habit: dip the camera, run this, and check the gate posts / drums /
flares show up with sane bearings (+ = to starboard) and ranges before a run.
Uses exactly what the missions use: auv/vision.make_vision() with the current
[vision] config - model when present, HSV colour fallback otherwise.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from auv.config import load                    # noqa: E402
from auv.vision import KINDS, make_vision      # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "..", "config.toml"))
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--save", default="", help="save one raw frame to this file")
    args = ap.parse_args()

    try:
        cfg = load(args.config)
    except (OSError, ValueError) as exc:
        print(f"config problem in {args.config}: {exc}", file=sys.stderr)
        return 2

    vision = make_vision(cfg.vision, log=print)
    if vision is None:
        print("vision did not start - [vision] disabled or no camera", file=sys.stderr)
        return 2
    print(f"detector: {vision.describe()}; printing detections for {args.seconds:.0f} s "
          "(Ctrl-C stops)")
    if args.save:
        time.sleep(1.0)
        if vision.snapshot(args.save):
            print(f"frame saved -> {os.path.abspath(args.save)}")

    t_end = time.monotonic() + args.seconds
    next_line = 0.0
    try:
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now < next_line:
                time.sleep(0.05)
                continue
            next_line = now + 1.0
            found = []
            for kind in KINDS:
                d = vision.latest(kind)
                if d is not None:
                    found.append(f"{kind}@{d.range_m:.2f}m/{d.bearing_deg:+.0f}deg"
                                 f"/{d.confidence:.2f}")
            state = "healthy" if vision.healthy() else "NO FRAMES"
            print(f"  [{state}] {', '.join(found) if found else 'nothing in view'}")
    except KeyboardInterrupt:
        print("\nstopped.")
    finally:
        vision.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
