"""auv/vision.py: HSV detector on synthetic frames, geometry (bearing/range),
detection expiry, thread health, YOLO adapter with a mocked ultralytics."""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

try:
    import cv2                      # noqa: F401
    import numpy as np
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False

from auv.config import VisionCfg   # noqa: E402

W, H = 640, 480


def frame(red_x=None, green_x=None, blue_x=None, yellow_x=None, h_px=120):
    """Murky-water background + optional coloured posts (BGR pixel colours)."""
    img = np.full((H, W, 3), (60, 40, 20), dtype=np.uint8)

    def blob(x, colour):
        x1 = max(0, int(x) - 25)
        x2 = min(W, int(x) + 25)
        img[H // 2 - h_px // 2:H // 2 + h_px // 2, x1:x2] = colour
    if red_x is not None:
        blob(red_x, (40, 40, 220))
    if green_x is not None:
        blob(green_x, (60, 220, 40))
    if blue_x is not None:
        blob(blue_x, (240, 80, 20))
    if yellow_x is not None:
        blob(yellow_x, (30, 230, 230))
    return img


@unittest.skipUnless(HAVE_CV2, "opencv-python-headless missing")
class TestHsvDetector(unittest.TestCase):
    def test_gate_posts_found(self):
        from auv.vision import HsvDetector
        det = HsvDetector("gate")
        kinds = sorted(d.kind for d in det.detect(frame(red_x=160, green_x=480)))
        self.assertEqual(kinds, ["gate_green", "gate_red"])

    def test_background_is_not_an_object(self):
        from auv.vision import HsvDetector
        # the murky water column matched a colour range once (full-frame blob)
        for cmap in ("gate", "flare", "drum"):
            self.assertEqual(HsvDetector(cmap).detect(frame()), [])

    def test_flare_map_yellow(self):
        from auv.vision import HsvDetector
        dets = HsvDetector("flare").detect(frame(yellow_x=320, h_px=160))
        self.assertEqual([d.kind for d in dets], ["flare_yellow"])

    def test_off_map_detects_nothing(self):
        from auv.vision import HsvDetector
        self.assertEqual(HsvDetector("off").detect(frame(red_x=200)), [])


@unittest.skipUnless(HAVE_CV2, "opencv-python-headless missing")
class TestVisionSource(unittest.TestCase):
    def make(self, frames=None, grabber=None, expire_s=None, **cfg_kw):
        from auv.vision import HsvDetector, VisionSource

        class FakeGrabber:
            name = "fake"

            def __init__(self, seq):
                self.seq = seq
                self.i = 0

            def read(self):
                f = self.seq[self.i % len(self.seq)]
                self.i += 1
                return True, f

            def release(self):
                pass

        cfg = VisionCfg(enabled=True, image_width=W, image_height=H,
                        fov_h_deg=62.0, **cfg_kw)
        src = VisionSource(cfg, HsvDetector("gate"),
                           grabber or FakeGrabber(frames or [frame()]),
                           log=lambda *_: None, expire_s=expire_s).start()
        self.addCleanup(src.close)
        return src

    def wait_for(self, src, kind, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            d = src.latest(kind)
            if d is not None:
                return d
            time.sleep(0.05)
        return None

    def test_bearing_and_range_geometry(self):
        src = self.make([frame(red_x=160, green_x=480)])
        red = self.wait_for(src, "gate_red")
        green = self.wait_for(src, "gate_green")
        self.assertIsNotNone(red)
        focal = (W / 2.0) / math.tan(math.radians(31.0))
        expect_bearing = math.degrees(math.atan2(160 - W / 2.0, focal))
        expect_range = focal * 0.6 / 120.0        # 120 px tall post, 0.6 m real
        self.assertAlmostEqual(red.bearing_deg, expect_bearing, delta=1.0)
        self.assertAlmostEqual(red.range_m, expect_range, delta=expect_range * 0.15)
        # red on the left half of the image = port (negative), green starboard
        self.assertLess(red.bearing_deg, 0)
        self.assertGreater(green.bearing_deg, 0)

    def test_healthy_while_frames_flow(self):
        src = self.make()
        time.sleep(0.3)
        self.assertTrue(src.healthy())

    def test_detections_expire_when_object_leaves(self):
        class GoneGrabber:
            name = "fake-gone"

            def __init__(self, last):
                self.last = last
                self.n = 0

            def read(self):
                self.n += 1
                return True, (self.last if self.n == 1 else frame())

            def release(self):
                pass

        src = self.make(grabber=GoneGrabber(frame(red_x=160, green_x=480)),
                        expire_s=0.6)
        self.assertIsNotNone(self.wait_for(src, "gate_red"))
        time.sleep(1.5)
        self.assertIsNone(src.latest("gate_red"), "stale detections must expire")

    def test_low_confidence_dropped(self):
        # a speck below min_area_px is filtered inside the detector already;
        # here check the source's own confidence gate
        src = self.make([frame(red_x=160, green_x=480)], min_confidence=0.999)
        time.sleep(0.5)
        self.assertIsNone(src.latest("gate_red"))


class TestYoloAdapter(unittest.TestCase):
    def test_mocked_ultralytics_mapping(self):
        import types
        from auv.vision import YoloDetector

        class FakeBoxes:
            xywh = [[160.0, 240.0, 50.0, 120.0], [480.0, 240.0, 50.0, 120.0]]
            conf = [0.9, 0.82]
            cls = [0, 1]

        class FakeResult:
            boxes = FakeBoxes()

        class FakeModel:
            names = {0: "gate_red", 1: "gate_green", 2: "weird_class"}

            def predict(self, frame, **kw):
                return [FakeResult()]

        weights = os.path.join(os.path.dirname(__file__), "fake_weights.pt")
        open(weights, "w").close()
        self.addCleanup(os.remove, weights)
        fake = types.ModuleType("ultralytics")
        fake.YOLO = lambda _w: FakeModel()
        saved = sys.modules.get("ultralytics")
        sys.modules["ultralytics"] = fake
        try:
            det = YoloDetector(weights, min_confidence=0.4, log=lambda *_: None)
            got = det.detect(None)          # frame unused by the mock
        finally:
            if saved is None:
                sys.modules.pop("ultralytics", None)
            else:
                sys.modules["ultralytics"] = saved
        self.assertEqual(sorted(d.kind for d in got), ["gate_green", "gate_red"])
        self.assertEqual(got[0].confidence, 0.9)
        self.assertAlmostEqual(got[0].cx, 160.0)

    def test_missing_weights_fall_back_to_hsv(self):
        from auv.config import VisionCfg
        from auv.vision import HsvDetector, make_detector
        cfg = VisionCfg(model="/tmp/definitely_missing_vision_model.pt")
        self.assertIsInstance(make_detector(cfg, log=lambda *_: None), HsvDetector)


if __name__ == "__main__":
    unittest.main()
