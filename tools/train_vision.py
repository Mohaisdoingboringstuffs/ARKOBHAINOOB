#!/usr/bin/env python3
"""Train the YOLO detector on the labeled dataset -> models/vision.pt.

Run this on a machine with ultralytics installed (a GPU laptop is minutes,
a CPU is slow but works for yolov8n on a few hundred images):

    pip install ultralytics
    python3 tools/train_vision.py --epochs 80
    python3 tools/train_vision.py --check          # try the trained model

Expects dataset/images + dataset/labels (from capture_dataset.py +
label_dataset.py). Splits 90/10 train/val automatically when no
dataset/val_images exists, writes dataset/data.yaml with the 8 known classes,
trains a small yolov8n (fine for a Raspberry Pi), and copies the best weights
to models/vision.pt - the path [vision] model in config.toml already points at.

Copy models/vision.pt back onto the pi (git push + pull, or the ground
station's files tab) and set [vision] enabled = true.
"""
from __future__ import annotations

import argparse
import os
import random
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from auv.vision import KINDS                   # noqa: E402

IMG_EXT = (".jpg", ".jpeg", ".png")


def dataset_paths(ds: str):
    images = os.path.join(ds, "images")
    labels = os.path.join(ds, "labels")
    val_images = os.path.join(ds, "val_images")
    val_labels = os.path.join(ds, "val_labels")
    return images, labels, val_images, val_labels


def build_split(ds: str, val_frac: float) -> str | None:
    """Make (or reuse) the train/val split. Returns an error string or None."""
    images, labels, val_images, val_labels = dataset_paths(ds)
    if not os.path.isdir(images):
        return f"no images/ folder in {ds}"
    if os.path.isdir(val_images):
        return None     # an explicit split already exists; leave it alone
    os.makedirs(val_images, exist_ok=True)
    os.makedirs(val_labels, exist_ok=True)
    stems = [os.path.splitext(f)[0] for f in sorted(os.listdir(images))
             if f.lower().endswith(IMG_EXT)]
    have = [s for s in stems if os.path.exists(os.path.join(labels, s + ".txt"))]
    if len(have) < 8:
        return (f"only {len(have)} labeled image(s) (need >= 8). capture more "
                "(tools/capture_dataset.py) and label them (tools/label_dataset.py)")
    random.seed(7)
    random.shuffle(have)
    n_val = max(1, int(len(have) * val_frac))
    for stem in have[:n_val]:
        for src_ext, dst in ((".txt", val_labels),):
            src = os.path.join(labels, stem + src_ext)
            if os.path.exists(src):
                shutil.move(src, os.path.join(dst, stem + src_ext))
        for ext in IMG_EXT:
            src = os.path.join(images, stem + ext)
            if os.path.exists(src):
                shutil.move(src, os.path.join(val_images, stem + ext))
                break
    print(f"split: {len(have) - n_val} train / {n_val} val")
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", default=os.path.join(ROOT, "dataset"))
    ap.add_argument("--base", default="yolov8n.pt",
                    help="starting weights (yolov8n.pt is downloaded on first use)")
    ap.add_argument("--epochs", type=int, default=80)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default=None,
                    help="torch device: cpu / 0 / mps (default: ultralytics auto)")
    ap.add_argument("--val-frac", type=float, default=0.1)
    ap.add_argument("--out", default=os.path.join(ROOT, "models", "vision.pt"))
    ap.add_argument("--check", action="store_true",
                    help="no training: run --out against the val images and print detections")
    args = ap.parse_args()

    try:
        from ultralytics import YOLO
    except ImportError:
        print("ultralytics is not installed here. On the TRAINING machine:\n"
              "    pip install ultralytics\n"
              "(never needed on the pi itself - it only runs the .pt file)",
              file=sys.stderr)
        return 2

    if args.check:
        if not os.path.exists(args.out):
            print(f"no model at {args.out} - train first", file=sys.stderr)
            return 2
        model = YOLO(args.out)
        val_images = dataset_paths(args.dir)[2]
        targets = sorted(os.listdir(val_images)) if os.path.isdir(val_images) else []
        if not targets:
            print("no val_images to check - run a training pass first", file=sys.stderr)
            return 2
        import cv2
        for name in targets[:5]:
            frame = cv2.imread(os.path.join(val_images, name))
            if frame is None:
                continue
            dets = model.predict(frame, verbose=False)[0].boxes
            summary = ", ".join(f"{model.names[int(c)]} {float(cf):.2f}"
                                for c, cf in zip(dets.cls, dets.conf)) or "nothing"
            print(f"  {name}: {summary}")
        print("check done: every object you labeled should appear with a high score")
        return 0

    err = build_split(args.dir, args.val_frac)
    if err:
        print(err, file=sys.stderr)
        return 2
    images, labels, val_images, _ = dataset_paths(args.dir)
    yaml_path = os.path.join(args.dir, "data.yaml")
    with open(yaml_path, "w") as fh:
        fh.write(f"path: {os.path.abspath(args.dir)}\n"
                 f"train: images\nval: {os.path.relpath(val_images, os.path.abspath(args.dir))}\n"
                 f"names:\n")
        fh.write("".join(f"  {i}: {k}\n" for i, k in enumerate(KINDS)))
    print(f"data.yaml -> {yaml_path}")

    model = YOLO(args.base)
    kwargs = dict(data=yaml_path, epochs=args.epochs, imgsz=args.imgsz,
                  batch=args.batch)
    if args.device:
        kwargs["device"] = args.device
    model.train(**kwargs)

    best = getattr(model.trainer, "best", None) if hasattr(model, "trainer") else None
    best = best if best and os.path.exists(best) else os.path.join(
        "runs", "detect", "train", "weights", "best.pt")
    if not os.path.exists(best):
        print("training finished but best.pt was not found - check the run output above",
              file=sys.stderr)
        return 2
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    shutil.copy(best, args.out)
    print(f"best weights -> {os.path.abspath(args.out)}")
    print("next steps:")
    print(f"  1. python3 tools/train_vision.py --check   (sanity check the model)")
    print(f"  2. put {os.path.relpath(args.out, ROOT)} on the pi (git push, or the")
    print(f"     ground station's files tab)")
    print(f"  3. pi: set [vision] enabled = true in config.toml")
    print(f"  4. pi: python3 tools/check_camera.py       (detections live, no vehicle)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
