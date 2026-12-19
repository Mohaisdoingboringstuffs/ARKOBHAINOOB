#!/usr/bin/env python3
"""Capture training photos from the vehicle's camera into dataset/images/.

    python3 tools/capture_dataset.py --count 60 --interval 1.0
    python3 tools/capture_dataset.py --count 40 --tag gate
    python3 tools/capture_dataset.py --list          # which camera opened?

No vehicle needed - just the camera configured in [vision] (config.toml).
Run it on the pi over ssh (auto-captures, no window) or on the laptop with a
USB webcam. Copy the whole dataset/ folder to the training machine afterwards
(tools/label_dataset.py needs a display; training wants the GPU there).
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from auv.config import load                    # noqa: E402
from auv.vision import open_grabber            # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "..", "config.toml"))
    ap.add_argument("--out", default=os.path.join(HERE, "..", "dataset", "images"))
    ap.add_argument("--count", type=int, default=60, help="how many frames to save")
    ap.add_argument("--interval", type=float, default=1.0,
                    help="seconds between saved frames")
    ap.add_argument("--tag", default="",
                    help="filename prefix, e.g. --tag gate -> gate_0001.jpg")
    ap.add_argument("--list", action="store_true", help="just show which camera opens")
    args = ap.parse_args()

    try:
        cfg = load(args.config)
    except (OSError, ValueError) as exc:
        print(f"config problem in {args.config}: {exc}", file=sys.stderr)
        return 2
    vc = cfg.vision

    grabber = open_grabber(vc, log=print)
    if grabber is None:
        print("no camera opened - fix [vision] in config.toml first", file=sys.stderr)
        return 2
    print(f"camera: {grabber.describe()} at {vc.image_width}x{vc.image_height}")
    if args.list:
        grabber.release()
        return 0

    os.makedirs(args.out, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d")
    prefix = f"{args.tag}_" if args.tag else ""
    # let auto exposure settle before the first saved frame
    print("warming the camera up (auto exposure, 1 s)...")
    t_end = time.monotonic() + 1.0
    while time.monotonic() < t_end:
        grabber.read()
        time.sleep(0.05)

    saved = 0
    n = 0
    next_t = 0.0
    print(f"saving {args.count} frames every {args.interval:.1f} s -> {os.path.abspath(args.out)}")
    print("move the camera / vehicle between shots: varied angles and lighting")
    print("train better models than one position ever will. Ctrl-C stops early.")
    try:
        while saved < args.count:
            now = time.monotonic()
            if now < next_t:
                time.sleep(min(0.05, next_t - now))
                continue
            next_t = now + args.interval
            ok, frame = grabber.read()
            if not ok or frame is None:
                print("camera read failed, retrying...")
                time.sleep(0.5)
                continue
            n += 1
            path = os.path.join(args.out, f"{prefix}{stamp}_{n:04d}.jpg")
            import cv2
            if not cv2.imwrite(path, frame):
                print(f"could not write {path}", file=sys.stderr)
                continue
            saved += 1
            print(f"  [{saved}/{args.count}] {os.path.basename(path)}")
    except KeyboardInterrupt:
        print("\nstopped early.")
    finally:
        grabber.release()
    print(f"saved {saved} frame(s) to {os.path.abspath(args.out)}")
    print("next: label them (tools/label_dataset.py on a laptop), then train "
          "(tools/train_vision.py)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
