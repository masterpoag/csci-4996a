"""
Finds the dice in a frame. Two backends with the same interface:

    yolo   our trained model (model/weights in config/vision.yaml), with the per-vehicle cutoffs
    color  plain HSV color masks from code/camera/basic.py. Doesn't need a model, but it can't
           tell a die from anything else of the same color, so it's only a fallback

    det = Detector(vehicle="UGV")
    for d in det.detect(frame):        # frame is a BGR image
        print(d.color, d.conf, d.box, d.center)

Try it from the repo root:
    python code/vision/detector.py                              # webcam 0
    python code/vision/detector.py dice/images/test --vehicle UGV
    python code/vision/detector.py videos/clip.mp4 --backend color --save out/
q quits, any other key goes to the next image.
"""
from __future__ import annotations

import argparse
import json
import logging
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2 as cv
import numpy as np

try:
    from . import vision_config as vc
except ImportError:
    import vision_config as vc

log = logging.getLogger(__name__)

DIE_COLORS = ("black", "blue", "red", "yellow")
CLASS_PREFIX = "die_"
VEHICLES = ("UAV", "UGV", "default")


# turns a class name like die_red into red
def class_to_color(name: str) -> str:
    return name[len(CLASS_PREFIX):] if name.startswith(CLASS_PREFIX) else name


# turns a color like red into the class name die_red
def color_to_class(color: str) -> str:
    return color if color.startswith(CLASS_PREFIX) else CLASS_PREFIX + color


@dataclass(frozen=True)
class Detection:
    color: str
    conf: float
    box: tuple[int, int, int, int]  # x1, y1, x2, y2 in frame pixels
    center: tuple[int, int]
    label: str                      # class name like die_red
    source: str                     # 'yolo' or 'color'

    # box width in pixels
    @property
    def width(self) -> int:
        return self.box[2] - self.box[0]

    # box height in pixels
    @property
    def height(self) -> int:
        return self.box[3] - self.box[1]

    # box area in pixels
    @property
    def area(self) -> int:
        return self.width * self.height

    # returns the detection as a plain dict (for json)
    def to_dict(self) -> dict:
        d = asdict(self)
        d["conf"] = round(self.conf, 4)
        d["box"], d["center"] = list(self.box), list(self.center)
        return d

    # builds a detection from box corners, rounded to whole pixels and kept inside the frame
    @classmethod
    def from_xyxy(cls, label, conf, x1, y1, x2, y2, source, frame_shape):
        h, w = frame_shape[:2]
        x1, x2 = (int(np.clip(round(float(v)), 0, w)) for v in (x1, x2))
        y1, y2 = (int(np.clip(round(float(v)), 0, h)) for v in (y1, y2))
        return cls(
            color=class_to_color(label),
            conf=float(conf),
            box=(x1, y1, x2, y2),
            center=((x1 + x2) // 2, (y1 + y2) // 2),
            label=label,
            source=source,
        )


class YoloBackend:
    name = "yolo"
    uses_cutoffs = True

    # loads the yolo model
    def __init__(self, weights=None, imgsz=None, device=None):
        from ultralytics import YOLO  # imported here so the color backend works without torch installed

        self.weights = Path(weights) if weights else vc.weights_path()
        if not self.weights.exists():
            raise FileNotFoundError(f"YOLO weights not found: {self.weights} (model/weights in {vc.CONFIG_PATH})")
        self.model = YOLO(str(self.weights))
        self.imgsz = int(imgsz or vc.image_size())
        self.device = device
        self.labels = [self.model.names[i] for i in sorted(self.model.names)]
        odd = [n for n in self.labels if class_to_color(n) not in DIE_COLORS]
        if odd:
            log.warning("%s has classes that are not dice colors: %s", self.weights.name, odd)

    # runs the model on one frame and returns every box above min_conf
    def detect(self, frame, min_conf=0.0):
        r = self.model.predict(frame, conf=min_conf, imgsz=self.imgsz, device=self.device, verbose=False)[0]
        if not len(r.boxes):
            return []
        xyxy = r.boxes.xyxy.cpu().numpy()
        confs = r.boxes.conf.cpu().numpy()
        classes = r.boxes.cls.cpu().numpy().astype(int)
        return [
            Detection.from_xyxy(self.model.names[k], c, *b, source=self.name, frame_shape=frame.shape)
            for b, c, k in zip(xyxy, confs, classes)
        ]

    # runs the model once on a blank image so the first real frame isn't slow
    def warmup(self):
        self.detect(np.zeros((self.imgsz, self.imgsz, 3), np.uint8))


class ColorBackend:
    name = "color"
    uses_cutoffs = False

    # loads the hsv ranges and blob limits from the config
    def __init__(self, settings=None):
        s = settings or vc.color_settings()
        self.brightness = s["brightness"]
        self.kernel = np.ones((s["kernel"], s["kernel"]), np.uint8)
        self.min_area = s["min_area_px"]
        self.aspect = s["aspect"]
        self.min_fill = s["min_fill"]
        self.ranges = {
            color: [(np.array(lo, np.uint8), np.array(hi, np.uint8)) for lo, hi in pairs]
            for color, pairs in s["colors"].items()
        }
        self.labels = [color_to_class(c) for c in self.ranges]

    # makes a cleaned up black and white mask of one color
    def mask(self, hsv, color):
        m = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in self.ranges[color]:
            m |= cv.inRange(hsv, lo, hi)
        m = cv.morphologyEx(m, cv.MORPH_OPEN, self.kernel)
        return cv.morphologyEx(m, cv.MORPH_CLOSE, self.kernel)

    # finds roughly square, well filled blobs of each die color
    def detect(self, frame, min_conf=0.0):
        if self.brightness:
            frame = cv.convertScaleAbs(frame, alpha=1, beta=self.brightness)
        hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
        found = []
        for color in self.ranges:
            contours, _ = cv.findContours(self.mask(hsv, color), cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
            for c in contours:
                area = cv.contourArea(c)
                if area < self.min_area:
                    continue
                x, y, w, h = cv.boundingRect(c)
                if not self.aspect[0] <= w / h <= self.aspect[1]:
                    continue
                fill = min(1.0, area / (w * h))  # used as the confidence for this backend
                if fill < max(self.min_fill, min_conf):
                    continue
                found.append(Detection.from_xyxy(color_to_class(color), fill, x, y, x + w, y + h,
                                                 source=self.name, frame_shape=frame.shape))
        return found

    # nothing to warm up for the color backend
    def warmup(self):
        pass


class Detector:
    # picks the backend and loads the cutoffs; anything not passed in comes from vision.yaml
    def __init__(self, backend=None, vehicle=None, weights=None, device=None, imgsz=None):
        v = str(vehicle or vc.current_vehicle()).strip()
        self.vehicle = "default" if v.lower() == "default" else v.upper()
        if self.vehicle not in VEHICLES:
            raise ValueError(f"vehicle must be one of {VEHICLES}, got {vehicle!r}")

        name = (backend or vc.backend_name()).lower()
        if name == "yolo":
            if weights and not Path(weights).is_absolute():
                weights = vc.REPO_ROOT / weights
            self.backend = YoloBackend(weights, imgsz=imgsz or vc.image_size(self.vehicle),
                                       device=device if device is not None else vc.device())
        elif name == "color":
            self.backend = ColorBackend()
        else:
            raise ValueError(f"backend must be one of {vc.BACKENDS}, got {name!r}")

        # cutoffs are read once, so restart to pick up changes in the config
        if self.backend.uses_cutoffs:
            self.cutoffs = {lbl: vc.conf_threshold(self.vehicle, lbl) for lbl in self.backend.labels}
        else:
            self.cutoffs = {lbl: 0.0 for lbl in self.backend.labels}
        self.min_cutoff = min(self.cutoffs.values(), default=0.0)
        self.last_ms = 0.0  # time spent in the last detect() call

        log.info("Detector ready: backend=%s vehicle=%s imgsz=%s cutoffs=%s", self.backend.name, self.vehicle,
                 getattr(self.backend, "imgsz", "-"),
                 {class_to_color(k): v for k, v in self.cutoffs.items()})

    # name of the backend in use
    @property
    def backend_name(self) -> str:
        return self.backend.name

    # returns the dice in the frame that pass the cutoffs, highest confidence first
    def detect(self, frame) -> list[Detection]:
        _check_frame(frame)
        t0 = time.perf_counter()
        raw = self.backend.detect(frame, self.min_cutoff)
        dets = [d for d in raw if d.conf >= self.cutoffs.get(d.label, self.min_cutoff)]
        dets.sort(key=lambda d: d.conf, reverse=True)
        self.last_ms = (time.perf_counter() - t0) * 1000
        return dets

    # runs the model once so the first real frame isn't slow
    def warmup(self):
        self.backend.warmup()

    # short text version for printing
    def __repr__(self):
        return f"Detector(backend={self.backend.name!r}, vehicle={self.vehicle!r})"


# raises an error if the frame isn't a normal color image
def _check_frame(frame):
    if frame is None:
        raise ValueError("frame is None (did the camera read fail?)")
    if not isinstance(frame, np.ndarray) or frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
        desc = f"{frame.dtype} array of shape {frame.shape}" if isinstance(frame, np.ndarray) else type(frame).__name__
        raise ValueError(f"expected an HxWx3 uint8 BGR image, got {desc}")


BOX_BGR = {"black": (60, 60, 60), "blue": (255, 120, 0), "red": (0, 0, 255), "yellow": (0, 220, 255)}


# returns a copy of the frame with the boxes and labels drawn on it
def draw(frame, detections, note=None):
    out = frame.copy()
    scale = max(0.5, out.shape[1] / 1280)
    thick = max(1, round(2 * scale))
    for d in detections:
        x1, y1, x2, y2 = d.box
        bgr = BOX_BGR.get(d.color, (0, 255, 0))
        cv.rectangle(out, (x1, y1), (x2, y2), bgr, thick)
        cv.drawMarker(out, d.center, bgr, cv.MARKER_CROSS, int(12 * scale), thick)
        text = f"{d.color} {d.conf:.2f}"
        (tw, th), base = cv.getTextSize(text, cv.FONT_HERSHEY_SIMPLEX, 0.6 * scale, thick)
        ty = max(y1, th + base + 4)
        cv.rectangle(out, (x1, ty - th - base - 4), (x1 + tw + 4, ty), bgr, -1)
        cv.putText(out, text, (x1 + 2, ty - base - 2), cv.FONT_HERSHEY_SIMPLEX, 0.6 * scale,
                   (255, 255, 255) if d.color in ("black", "blue", "red") else (0, 0, 0), thick)
    if note:
        cv.putText(out, note, (10, int(30 * scale)), cv.FONT_HERSHEY_SIMPLEX, 0.8 * scale, (0, 255, 0), thick)
    return out


IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp"}


# one line of text listing the detections
def _summary(dets):
    return "  ".join(f"{d.color} {d.conf:.2f} {d.box}" for d in dets) or "-"


# shows an image in a window and returns the key pressed
def _show(window, img, wait):
    if img.shape[1] > 1280:  # shrink big frames so they fit on screen
        img = cv.resize(img, None, fx=1280 / img.shape[1], fy=1280 / img.shape[1])
    cv.imshow(window, img)
    return cv.waitKey(wait) & 0xFF


# runs the detector on a list of image files
def _run_images(det, paths, args):
    for p in paths:
        frame = cv.imread(str(p))
        if frame is None:
            print(f"{p.name}: could not read")
            continue
        dets = det.detect(frame)
        if args.json:
            print(json.dumps({"file": p.name, "ms": round(det.last_ms, 1), "detections": [d.to_dict() for d in dets]}))
        else:
            print(f"{p.name}  {det.last_ms:6.1f} ms  {_summary(dets)}")
        annotated = draw(frame, dets) if (args.save or not args.no_show) else None
        if args.save:
            cv.imwrite(str(args.save / p.name), annotated)
        if not args.no_show and _show("detector", annotated, 0) == ord("q"):
            break


# runs the detector on a webcam or video file
def _run_stream(det, source, args):
    cap = cv.VideoCapture(source)
    if not cap.isOpened():
        raise SystemExit(f"could not open {source!r}")
    writer, n = None, 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            dets = det.detect(frame)
            if args.json:
                print(json.dumps({"frame": n, "ms": round(det.last_ms, 1), "detections": [d.to_dict() for d in dets]}))
            else:
                print(f"frame {n:5d}  {det.last_ms:6.1f} ms  {_summary(dets)}")
            if args.save or not args.no_show:
                annotated = draw(frame, dets, f"{det.backend_name} {det.vehicle}  {det.last_ms:.0f} ms")
                if args.save:
                    if writer is None:
                        stem = f"camera{source}" if isinstance(source, int) else Path(source).stem
                        fps = cap.get(cv.CAP_PROP_FPS) or 30
                        h, w = frame.shape[:2]
                        writer = cv.VideoWriter(str(args.save / f"{stem}_det.mp4"), cv.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
                    writer.write(annotated)
                if not args.no_show and _show("detector", annotated, 1) == ord("q"):
                    break
            n += 1
    finally:
        cap.release()
        if writer is not None:
            writer.release()


# command line entry point
def main(argv=None):
    ap = argparse.ArgumentParser(description="Run the dice detector on a camera, image, folder of images, or video")
    ap.add_argument("source", nargs="?", default="0", help="camera index, image, folder, or video (default: camera 0)")
    ap.add_argument("--backend", choices=vc.BACKENDS, help="override detector/backend from the config")
    ap.add_argument("--vehicle", help="UAV, UGV or default (overrides AVC_VEHICLE)")
    ap.add_argument("--weights", help="other YOLO weights, e.g. models/dice_v1.pt")
    ap.add_argument("--device", help="cpu, or a GPU index such as 0")
    ap.add_argument("--imgsz", type=int, help="model input size, e.g. 640, 960, 1280")
    ap.add_argument("--save", type=Path, help="folder to write annotated images / video into")
    ap.add_argument("--no-show", action="store_true", help="don't open a window (headless, SSH)")
    ap.add_argument("--json", action="store_true", help="print one JSON line per image/frame")
    args = ap.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    det = Detector(backend=args.backend, vehicle=args.vehicle, weights=args.weights, device=args.device, imgsz=args.imgsz)
    det.warmup()
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)

    src = args.source
    try:
        if src.isdigit():
            _run_stream(det, int(src), args)
        elif Path(src).is_dir():
            paths = sorted(p for p in Path(src).iterdir() if p.suffix.lower() in IMAGE_EXTS)
            if not paths:
                raise SystemExit(f"no images in {src}")
            _run_images(det, paths, args)
        elif Path(src).suffix.lower() in IMAGE_EXTS:
            _run_images(det, [Path(src)], args)
        elif Path(src).exists():
            _run_stream(det, src, args)
        else:
            raise SystemExit(f"not found: {src}")
    finally:
        if not args.no_show:
            cv.destroyAllWindows()


if __name__ == "__main__":
    main()