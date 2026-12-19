#!/usr/bin/env python3
"""Label captured photos in YOLO format: drag a box, press the class key.

    python3 tools/label_dataset.py --dir dataset      # needs a display (laptop)
    python3 tools/label_dataset.py --dir dataset --redo

Controls (one image at a time):
    drag mouse      draw a box around the object
    1..8            pick the class for the NEXT box (the 8 known classes)
    space / enter   save this image's boxes and go to the next image
    u               undo the last box on this image
    s               skip (save nothing new, next image)
    q / esc         quit

Writes dataset/labels/<image>.txt (one line per box: class_index cx cy w h,
all normalised 0..1 - the exact format ultralytics trains from) and
dataset/classes.txt (the class order, which train_vision.py reads back).
Images without any box are skipped (they are background shots - move them to
dataset/background/ if you want them used as negatives).
"""
from __future__ import annotations

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from auv.vision import KINDS                   # noqa: E402

IMG_EXT = (".jpg", ".jpeg", ".png")


def load_boxes(label_path: str, n_classes: int):
    boxes = []
    if not os.path.exists(label_path):
        return boxes
    with open(label_path) as fh:
        for line in fh:
            parts = line.split()
            if len(parts) != 5:
                continue
            c, cx, cy, w, h = (float(p) for p in parts)
            if 0 <= int(c) < n_classes:
                boxes.append([int(c), cx, cy, w, h])
    return boxes


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", default=os.path.join(HERE, "..", "dataset"),
                    help="dataset folder (expects images/ inside, writes labels/)")
    ap.add_argument("--redo", action="store_true", help="relabel already-labeled images")
    args = ap.parse_args()

    import cv2

    images_dir = os.path.join(args.dir, "images")
    labels_dir = os.path.join(args.dir, "labels")
    if not os.path.isdir(images_dir):
        print(f"no images/ folder in {args.dir} - run tools/capture_dataset.py first",
              file=sys.stderr)
        return 2
    os.makedirs(labels_dir, exist_ok=True)

    names = [os.path.join(images_dir, f) for f in sorted(os.listdir(images_dir))
             if f.lower().endswith(IMG_EXT)]
    if not names:
        print("no images found", file=sys.stderr)
        return 2

    selected = 0
    done = 0
    for path in names:
        label_path = os.path.join(labels_dir, os.path.splitext(os.path.basename(path))[0] + ".txt")
        if os.path.exists(label_path) and not args.redo:
            continue
        img = cv2.imread(path)
        if img is None:
            print(f"unreadable: {path}")
            continue
        h, w = img.shape[:2]
        boxes = load_boxes(label_path, len(KINDS))
        while True:
            show = img.copy()
            for c, cx, cy, bw, bh in boxes:
                x1, y1 = int((cx - bw / 2) * w), int((cy - bh / 2) * h)
                x2, y2 = int((cx + bw / 2) * w), int((cy + bh / 2) * h)
                cv2.rectangle(show, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(show, KINDS[c], (x1, max(12, y1 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
            bar = " | ".join(f"{i + 1}:{k}" for i, k in enumerate(KINDS))
            cv2.putText(show, f"[{os.path.basename(path)}] class: {KINDS[selected]}   "
                              f"({len(boxes)} boxes)  space=save u=undo s=skip q=quit",
                        (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
            cv2.imshow("label (drag a box, press the class key, space to save)", show)
            key = cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):
                cv2.destroyAllWindows()
                print(f"labeled {done} image(s). quit.")
                return 0
            if key == ord("u"):
                if boxes:
                    boxes.pop()
            elif key == ord("s"):
                break
            elif key in (ord(" "), 13):
                with open(label_path, "w") as fh:
                    for c, cx, cy, bw, bh in boxes:
                        fh.write(f"{c} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}\n")
                done += 1
                break
            elif ord("1") <= key <= ord(str(min(8, len(KINDS)))):
                selected = key - ord("1")
            elif key == -1:
                pass
            else:
                roi = cv2.selectROI("label", show, showCrosshair=False)
                cv2.setWindowProperty("label", cv2.WND_PROP_VISIBLE, 1)
                x, y, bw, bh = roi
                if bw and bh:
                    boxes.append([selected, (x + bw / 2) / w, (y + bh / 2) / h,
                                  bw / w, bh / h])
        cv2.destroyAllWindows()
    cv2.destroyAllWindows()
    with open(os.path.join(args.dir, "classes.txt"), "w") as fh:
        fh.write("\n".join(KINDS) + "\n")
    print(f"labeled {done} image(s). labels -> {os.path.abspath(labels_dir)}")
    print("next: tools/train_vision.py (on the GPU laptop)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
