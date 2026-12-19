# Trained vision models

`models/vision.pt` (the default `[vision] model` path) is the trained YOLO
detector that `tools/train_vision.py` produces on your own photos:

    capture (tools/capture_dataset.py) -> label (tools/label_dataset.py)
    -> train (tools/train_vision.py) -> copy the best weights here

No .pt file on board = `auv/vision.py` runs the HSV colour fallback instead
([vision] hsv_color_map decides what colours mean), and with no camera at all
the missions run their timed legs unchanged.

Commit the trained .pt to the repo so the pi pulls it with everything else.
