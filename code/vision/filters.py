"""
Checks every detection has to pass before it's tracked. Settings are under filters: in
config/vision.yaml.

    f = DetectionFilter(vehicle="UGV")
    kept, rejected = f.apply(frame, detections)   # rejected: (detection, 'shape' | 'color' | 'overlap')

shape    box can't be much taller or flatter than a die. Catches a die boxed together with its
         floor reflection. The drone gets a higher limit because dice seen at an angle from above
         look taller.
color    enough of the middle of the box has to be the die's color. Catches things like a white
         table called yellow. It can't catch an object that really is that color.
overlap  two boxes of the same color, the smaller mostly inside the bigger: keep the smaller one
         (the die without its reflection). There's only one die per color so this is safe.
"""
from __future__ import annotations

import cv2 as cv
import numpy as np

try:
    from . import vision_config as vc
except ImportError:
    import vision_config as vc


class DetectionFilter:
    # loads the filter settings for the vehicle (no filters at all if the config has none)
    def __init__(self, settings=None, vehicle=None):
        s = settings if settings is not None else vc.filter_settings(vehicle)
        self.enabled = s is not None
        if not self.enabled:
            return
        self.overlap_min_inside = s.get("overlap_min_inside")
        self.max_aspect = s["max_aspect"]
        self.min_aspect = s["min_aspect"]
        self.skip_at_edge = s["skip_at_edge"]
        self.min_fraction = s["min_fraction"]
        self.shrink = s["shrink"]
        self.black_max_blue_tint = s.get("black_max_blue_tint")
        self.ranges = {
            color: [(np.array(lo, np.uint8), np.array(hi, np.uint8)) for lo, hi in pairs]
            for color, pairs in s["ranges"].items()
        }

    # true if the box touches the edge of the frame
    @staticmethod
    def at_edge(det, frame_shape, margin=2) -> bool:
        h, w = frame_shape[:2]
        x1, y1, x2, y2 = det.box
        return x1 <= margin or y1 <= margin or x2 >= w - margin or y2 >= h - margin

    # true if the box is shaped like a die
    def shape_ok(self, det, frame_shape) -> bool:
        if det.width <= 0 or det.height <= 0:
            return False
        if self.skip_at_edge and self.at_edge(det, frame_shape):
            return True  # a die cut off by the edge can have any shape
        return self.min_aspect <= det.height / det.width <= self.max_aspect

    # share (0 to 1) of the middle of the box that is the detection's color
    def color_fraction(self, hsv, det) -> float:
        ranges = self.ranges.get(det.color)
        if ranges is None:
            return 1.0  # no color range for this class, so don't judge it
        x1, y1, x2, y2 = det.box
        dx, dy = int((x2 - x1) * self.shrink), int((y2 - y1) * self.shrink)
        roi = hsv[y1 + dy:y2 - dy, x1 + dx:x2 - dx]
        if roi.size == 0:
            roi = hsv[y1:y2, x1:x2]
            if roi.size == 0:
                return 0.0
        mask = np.zeros(roi.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv.inRange(roi, lo, hi)
        return float(np.count_nonzero(mask)) / mask.size

    # how blue the middle of the box is (median of blue minus red)
    def blue_tint(self, frame, det) -> float:
        x1, y1, x2, y2 = det.box
        dx, dy = int((x2 - x1) * self.shrink), int((y2 - y1) * self.shrink)
        roi = frame[y1 + dy:y2 - dy, x1 + dx:x2 - dx]
        if roi.size == 0:
            return 0.0
        return float(np.median(roi[..., 0].astype(np.int16) - roi[..., 2].astype(np.int16)))

    # true if the box passes the color checks
    def color_ok(self, frame, hsv, det) -> bool:
        if self.color_fraction(hsv, det) < self.min_fraction:
            return False
        # A blue die in shadow is dark enough to pass as black. At the 11/13 gym trial it read
        # 66-88 on this measure and real black dice read about 0, so a "black" box that's too
        # blue is rejected. Off on the drone, since the old drone camera made black dice look blue.
        if det.color == "black" and self.black_max_blue_tint is not None:
            return self.blue_tint(frame, det) <= self.black_max_blue_tint
        return True

    # runs every check and returns (kept, rejected)
    def apply(self, frame, detections):
        if not self.enabled or not detections:
            return list(detections), []
        hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
        passed, rejected = [], []
        for d in detections:
            if not self.shape_ok(d, frame.shape):
                rejected.append((d, "shape"))
            elif not self.color_ok(frame, hsv, d):
                rejected.append((d, "color"))
            else:
                passed.append(d)
        if not self.overlap_min_inside:
            return passed, rejected
        kept = []
        for d in sorted(passed, key=lambda x: x.area):  # smallest first so the smaller box wins
            if any(k.color == d.color and self.inside_fraction(k, d) >= self.overlap_min_inside for k in kept):
                rejected.append((d, "overlap"))
            else:
                kept.append(d)
        order = {id(d): i for i, d in enumerate(detections)}
        kept.sort(key=lambda d: order[id(d)])  # back to highest confidence first
        return kept, rejected

    # share of the smaller box that is inside the other box
    @staticmethod
    def inside_fraction(small, big) -> float:
        ax1, ay1, ax2, ay2 = small.box
        bx1, by1, bx2, by2 = big.box
        ix, iy = max(0, min(ax2, bx2) - max(ax1, bx1)), max(0, min(ay2, by2) - max(ay1, by1))
        return ix * iy / max(1, min(small.area, big.area))
