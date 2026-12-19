"""On-board computer vision: camera frames -> Detection objects the missions
already consume (auv/perception.py's PerceptionSource interface).

HONEST STATUS: the camera pipeline itself works (threaded capture, two
detectors, geometry, tests with synthetic images). What the detections MEAN
depends on the model you train:

* with a trained YOLO model (tools/capture_dataset.py -> label ->
  tools/train_vision.py -> models/vision.pt) the classes are the real objects:
  gate_red / gate_green (posts), drum_red / drum_blue, ball,
  flare_red / flare_yellow / flare_blue;
* without a model, an HSV colour fallback runs (vision.hsv_color_map picks what
  colours mean). It cannot tell a red drum from a red flare - it is a last
  resort for the gate (red + green posts are the only red/green things there),
  not a substitute for training;
* with no camera at all, make_vision() returns None and every mission falls
  back to its timed-leg behaviour, exactly as before this module existed.

Geometry: bearing_deg comes from the pixel x-offset against the horizontal
FOV; range_m comes from the bounding-box height against the object's real
height (vision.gate_post_height_m etc.). Both are only as good as
vision.fov_h_deg and the sizes you configure - measure them in the pool.

The camera thread never touches the control loop: missions read only the
smoothed latest() detections, and an unhealthy/stale source simply reports
"nothing seen", which every mission already treats as "fall back".
"""
from __future__ import annotations

import math
import os
import threading
import time
from abc import ABC, abstractmethod
from collections import deque

from .config import VisionCfg
from .perception import Detection, PerceptionSource

# every class name a model may output; YOLO class names must match these
KINDS = ("gate_red", "gate_green", "drum_red", "drum_blue", "ball",
         "flare_red", "flare_yellow", "flare_blue")

_HEIGHT_KEY = {
    "gate_red": "gate_post_height_m", "gate_green": "gate_post_height_m",
    "drum_red": "drum_height_m", "drum_blue": "drum_height_m",
    "flare_red": "flare_height_m", "flare_yellow": "flare_height_m",
    "flare_blue": "flare_height_m",
    "ball": "ball_diameter_m",
}


class Detector(ABC):
    """Something that turns one BGR frame into raw pixel detections."""

    @abstractmethod
    def detect(self, frame) -> list:
        """Return a list of RawDet for one BGR numpy frame."""

    def describe(self) -> str:
        return self.__class__.__name__


class RawDet:
    """One detector output in PIXELS (before the geometry conversion)."""

    __slots__ = ("kind", "cx", "cy", "w", "h", "confidence")

    def __init__(self, kind: str, cx: float, cy: float, w: float, h: float,
                 confidence: float):
        self.kind = kind
        self.cx, self.cy = float(cx), float(cy)
        self.w, self.h = float(w), float(h)
        self.confidence = float(confidence)


# ---------------------------------------------------------------------------
# detectors
# ---------------------------------------------------------------------------

class HsvDetector(Detector):
    """Classical colour-blob fallback (opencv only, no trained model).

    Finds the largest blob per colour in the frame and reports it under the
    kind that vision.hsv_color_map assigns to that colour. Weaknesses are real
    and documented: no shape understanding, one object per colour per frame,
    and it cannot distinguish two different red objects.
    """

    # OpenCV HSV, H in 0..180. red wraps around 0, so it gets two windows.
    # The V (brightness) floors are set ABOVE murky pool water (which sits at
    # V 40..70) so the water column itself is never detected as an object -
    # re-tune them against your pool's photos (tools/check_camera.py --save).
    RANGES = {
        "red": (((0, 90, 75), (10, 255, 255)), ((170, 90, 75), (180, 255, 255))),
        "green": (((38, 60, 70), (85, 255, 255)),),
        "blue": (((95, 80, 80), (135, 255, 255)),),
        "yellow": (((20, 90, 90), (40, 255, 255)),),
    }
    MAPS = {
        "gate": {"red": "gate_red", "green": "gate_green"},
        "flare": {"red": "flare_red", "yellow": "flare_yellow", "blue": "flare_blue"},
        "drum": {"red": "drum_red", "blue": "drum_blue"},
        "off": {},
    }

    def __init__(self, color_map: str = "gate", min_area_px: int = 400, log=print):
        self.map = dict(self.MAPS.get(color_map, {}))
        self.min_area_px = int(min_area_px)
        self.log = log
        self._warned = False
        # per-shape scratch buffers: the detector runs ~10x/s on the pi's cpu,
        # so mask + kernel + range bounds are allocated once, not per frame
        self._kernel = None
        self._bounds: dict = {}
        self._mask = None
        self._mask_shape = None
        if not self.map and color_map != "off":
            log(f"vision: unknown hsv_color_map {color_map!r} - fallback detects nothing")

    def _scratch(self, shape):
        """Buffers reused across frames (allocated once per frame size)."""
        import cv2
        import numpy as np

        if self._mask_shape != shape:
            self._mask = np.zeros(shape[:2], dtype=np.uint8)
            self._mask_shape = shape
            self._kernel = np.ones((5, 5), np.uint8)
            self._bounds = {color: tuple(
                (np.array(lo, np.uint8), np.array(hi, np.uint8))
                for lo, hi in self.RANGES[color]) for color in self.map}
        return self._mask, self._kernel, self._bounds

    def detect(self, frame) -> list:
        import cv2

        if not self.map:
            if not self._warned:
                self._warned = True
                self.log("vision: HSV fallback has no colour map - train a model "
                         "(tools/train_vision.py) for real detections")
            return []
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h, w = hsv.shape[:2]
        frame_area = h * w
        mask, kernel, bounds = self._scratch(hsv.shape)
        out = []
        for color, kind in self.map.items():
            mask[:] = 0
            for lo, hi in bounds[color]:
                mask |= cv2.inRange(hsv, lo, hi)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            biggest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(biggest)
            if area < self.min_area_px or area > 0.85 * frame_area:
                continue     # specks below the bar; a near-full-frame blob is the
                             # water column matching the colour, not an object
            x, y, bw, bh = cv2.boundingRect(biggest)
            # confidence from how much of the frame the blob fills: a real
            # target fills a few percent, noise specks barely reach the area bar
            conf = min(0.95, max(0.5, area / (0.02 * frame_area)))
            out.append(RawDet(kind, x + bw / 2.0, y + bh / 2.0, bw, bh, conf))
        return out


class YoloDetector(Detector):
    """Trained ultralytics YOLO model (tools/train_vision.py -> models/vision.pt).

    Class names in the model must be the KINDS strings above (label with
    tools/label_dataset.py, which writes exactly those classes). Unknown class
    names are skipped with a one-time warning instead of crashing the run.
    """

    def __init__(self, weights: str, min_confidence: float = 0.45,
                 imgsz: int = 640, log=print):
        from ultralytics import YOLO      # ImportError -> caller uses the fallback
        if not os.path.exists(weights):
            raise FileNotFoundError(f"no vision model at {weights}")
        self.model = YOLO(weights)
        self.conf = float(min_confidence)
        self.imgsz = int(imgsz)
        self.log = log
        names = dict(getattr(self.model, "names", {}) or {})
        self.idx_map = {}
        unknown = []
        for idx, name in names.items():
            if name in KINDS:
                self.idx_map[int(idx)] = name
            else:
                unknown.append(str(name))
        if unknown and log:
            log(f"vision: model classes not recognised and ignored: {sorted(unknown)} "
                f"(known: {KINDS})")
        if not self.idx_map:
            raise ValueError(f"model {weights} has none of the known classes {KINDS}")

    def detect(self, frame) -> list:
        result = self.model.predict(frame, conf=self.conf, imgsz=self.imgsz,
                                    verbose=False)[0]
        out = []
        boxes = getattr(result, "boxes", None)
        if boxes is None:
            return out

        def _tolist(x):
            return x.tolist() if hasattr(x, "tolist") else list(x or [])

        xywh = _tolist(boxes.xywh)
        confs = _tolist(boxes.conf)
        clss = _tolist(boxes.cls)
        for (cx, cy, bw, bh), conf, cls in zip(xywh, confs, clss):
            kind = self.idx_map.get(int(cls))
            if kind is None:
                continue
            out.append(RawDet(kind, cx, cy, bw, bh, float(conf)))
        return out

    def describe(self) -> str:
        names = sorted(set(self.idx_map.values()))
        return f"YOLO({', '.join(names)})"


# ---------------------------------------------------------------------------
# camera grabbers
# ---------------------------------------------------------------------------

class V4l2Grabber:
    """USB / CSI camera through OpenCV's V4L2 backend (a /dev/videoN device)."""

    def __init__(self, device_index: int = 0, width: int = 640, height: int = 480):
        import cv2
        self.cap = cv2.VideoCapture(int(device_index), cv2.CAP_V4L2)
        if self.cap.isOpened():
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
        self.name = f"/dev/video{int(device_index)}"

    def read(self):
        ok, frame = self.cap.read()
        return ok, frame

    def release(self):
        self.cap.release()

    def describe(self) -> str:
        return self.name


class Picamera2Grabber:
    """Pi camera module through libcamera (picamera2), the native CSI path."""

    def __init__(self, width: int = 640, height: int = 480):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": (int(width), int(height)), "format": "BGR888"}))
        self.cam.start()
        self.name = "picamera2"

    def read(self):
        try:
            return True, self.cam.capture_array()
        except Exception:
            return False, None

    def release(self):
        try:
            self.cam.stop()
        except Exception:
            pass

    def describe(self) -> str:
        return self.name


def open_grabber(cfg: VisionCfg, log=print):
    """Open the configured camera. Returns None (with a log line) when no
    camera can be opened - the run then continues without vision."""
    want = cfg.camera
    if want in ("auto", "picamera2"):
        try:
            g = Picamera2Grabber(cfg.image_width, cfg.image_height)
            probe = g.read()
            if probe[0] and probe[1] is not None:
                return g
            g.release()
        except Exception:
            pass    # no picamera2 module / no CSI camera: fall through to v4l2
        if want == "picamera2":
            log("vision: picamera2 requested but not usable - no camera opened")
            return None
    try:
        g = V4l2Grabber(cfg.device_index, cfg.image_width, cfg.image_height)
        ok, frame = g.read()
        if ok and frame is not None:
            return g
        g.release()
    except Exception:
        pass
    log(f"vision: no camera opened (tried picamera2, /dev/video{cfg.device_index})")
    return None


def make_detector(cfg: VisionCfg, log=print) -> Detector:
    """YOLO when a model exists, HSV fallback otherwise. Never raises."""
    try:
        det = YoloDetector(cfg.model, min_confidence=cfg.min_confidence, log=log)
        log(f"vision: model {cfg.model} loaded ({det.describe()})")
        return det
    except ImportError:
        log("vision: ultralytics not installed on this machine - using the HSV "
            "colour fallback (detections are colours, not objects)")
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        log(f"vision: model {cfg.model} unusable ({exc}) - using the HSV colour fallback")
    det = HsvDetector(cfg.hsv_color_map, log=log)
    if not det.map:
        log("vision: hsv_color_map = off and no model: vision will see nothing")
    return det


# ---------------------------------------------------------------------------
# the perception source the missions consume
# ---------------------------------------------------------------------------

class VisionSource(PerceptionSource):
    """Background camera + detector thread exposing Detection objects.

    One thread owns the camera: it grabs frames as fast as the camera allows,
    runs the detector at most cfg.fps times per second, converts each raw
    pixel box into a bearing/range Detection, and smooths them over a short
    window. poll() costs nothing (the work already happened in the thread);
    latest(kind) hands out the freshest smoothed detection, or None once the
    object has not been seen for a couple of frame timeouts (that expiry is
    what lets missions tell "gate is behind us" from "gate ahead").
    """

    def __init__(self, cfg: VisionCfg, detector: Detector, grabber, log=print,
                 clock=time.monotonic, expire_s: float | None = None):
        self.cfg = cfg
        self.detector = detector
        self.grabber = grabber
        self.log = log
        self.clock = clock
        self.expire_s = float(expire_s if expire_s is not None
                              else cfg.frame_timeout_s + 1.0)
        self._buf: dict[str, deque] = {}
        self._last_seen: dict[str, float] = {}
        self._last_frame_t: float | None = None
        self._last_frame = None
        self._detect_count = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self.period = 1.0 / max(float(cfg.fps), 0.1)

    # ------------------------------------------------------------- lifecycle
    def start(self) -> "VisionSource":
        self._thread = threading.Thread(target=self._loop, daemon=True,
                                        name="auv-vision")
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        try:
            self.grabber.release()
        except Exception:
            pass

    def _loop(self) -> None:
        last_detect_t = 0.0
        while not self._stop.is_set():
            t0 = self.clock()
            try:
                ok, frame = self.grabber.read()
            except Exception as exc:
                self.log(f"vision: camera read failed ({exc!r})")
                ok, frame = False, None
            now = self.clock()
            if ok and frame is not None:
                self._last_frame_t = now
                self._last_frame = frame
                if now - last_detect_t >= self.period:
                    last_detect_t = now
                    try:
                        raw = self.detector.detect(frame)
                    except Exception as exc:
                        if self._detect_count == 0:
                            self.log(f"vision: detector failed ({exc!r})")
                        raw = []
                    self._absorb(raw, now)
                    self._detect_count += 1
            elif self._last_frame_t is not None and now - self._last_frame_t > \
                    self.cfg.frame_timeout_s * 3:
                # camera died outright: drop the stale detections so missions
                # see "nothing" (their fallback path) instead of old bearings
                with self._lock:
                    self._buf.clear()
                    self._last_seen.clear()
            self._stop.wait(max(0.0, 0.01 - (self.clock() - t0)))

    # -------------------------------------------------------------- geometry
    def _convert(self, det: RawDet) -> Detection:
        focal_px = (self.cfg.image_width / 2.0) / math.tan(math.radians(self.cfg.fov_h_deg) / 2.0)
        bearing = math.degrees(math.atan2(det.cx - self.cfg.image_width / 2.0, focal_px))
        real_h = getattr(self.cfg, _HEIGHT_KEY[det.kind])
        rng = focal_px * real_h / max(det.h, 1.0)
        return Detection(kind=det.kind, bearing_deg=bearing, range_m=rng,
                         confidence=det.confidence, t=0.0)

    def _absorb(self, raw: list, now: float) -> None:
        with self._lock:
            for det in raw:
                if det.confidence < self.cfg.min_confidence or det.kind not in _HEIGHT_KEY:
                    continue
                d = self._convert(det)
                if d.range_m > self.cfg.max_range_m:
                    continue
                buf = self._buf.setdefault(d.kind, deque(maxlen=int(self.cfg.smooth_n)))
                buf.append((d.bearing_deg, d.range_m, d.confidence))
                self._last_seen[d.kind] = now
            seen = {det.kind for det in raw}
            for kind in list(self._buf):
                if kind not in seen and now - self._last_seen.get(kind, 0.0) > self.expire_s:
                    del self._buf[kind]

    # ------------------------------------------------------ PerceptionSource
    def poll(self, dt: float, pose=None) -> None:
        """Nothing to do per tick - the camera thread runs on its own."""
        self._pose = pose     # kept for a future vision-based localisation fix

    def latest(self, kind: str) -> Detection | None:
        with self._lock:
            buf = self._buf.get(kind)
            if not buf:
                return None
        n = len(buf)
        bearing = sum(b for b, _r, _c in buf) / n
        rng = sum(r for _b, r, _c in buf) / n
        conf = min(c for _b, _r, c in buf)     # weakest sample sets the confidence
        return Detection(kind=kind, bearing_deg=bearing, range_m=rng,
                         confidence=conf, t=0.0)

    def healthy(self) -> bool:
        if self._last_frame_t is None:
            return False
        return (self.clock() - self._last_frame_t) < self.cfg.frame_timeout_s

    # ---------------------------------------------------------------- debug
    def snapshot(self, path: str) -> bool:
        """Save the newest frame (poolside debugging / dataset capture)."""
        frame = self._last_frame
        if frame is None:
            return False
        import cv2
        return bool(cv2.imwrite(path, frame))

    def describe(self) -> str:
        return f"{self.detector.describe()} @ {self.grabber.describe()}"


def make_vision(cfg: VisionCfg, log=print) -> VisionSource | None:
    """Build and start the vision source from [vision] config. None = no
    vision (disabled, or camera/model unusable) - missions fall back."""
    if not cfg.enabled:
        return None
    grabber = open_grabber(cfg, log=log)
    if grabber is None:
        return None
    detector = make_detector(cfg, log=log)
    src = VisionSource(cfg, detector, grabber, log=log).start()
    log(f"vision: {src.describe()} started ({cfg.image_width}x{cfg.image_height}, "
        f"{cfg.fps:.0f} fps cap)")
    return src
