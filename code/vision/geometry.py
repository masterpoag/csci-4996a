"""
Distance to a die and how far it is from the center of the camera's view.

If you only have a box and want the numbers (for example in the simulation), use locate_die():

    from vision.geometry import locate_die
    loc = locate_die((x1, y1, x2, y2), (1280, 720), hfov_deg=69.0)
    loc.distance_m    # meters to the die, or None if it can't tell
    loc.bearing_deg   # angle off center: + right, - left
    loc.offset_m      # sideways distance from the camera's center line: + right, - left
    loc.source        # 'depth' or 'size'

Pass depth_m (a RealSense depth image in meters, aligned to color) to use real depth. Without it
the distance is estimated from how wide the die looks, which is rough (see size_distance).
"""
from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

DIE_SIZE_M = 0.1524  # 6 inch dice (rules 2.7)


class DieLocation(NamedTuple):
    distance_m: float | None
    bearing_deg: float
    offset_m: float | None
    source: str | None


# gets the (x1, y1, x2, y2) box from a detection or from a plain tuple
def _xyxy(box):
    return tuple(box.box) if hasattr(box, "box") else tuple(box)


class CameraModel:
    # stores the image size and focal length in pixels
    def __init__(self, width, height, fx, fy=None, cx=None, cy=None, source="hfov"):
        self.width, self.height = int(width), int(height)
        self.fx = float(fx)
        self.fy = float(fy if fy is not None else fx)
        self.cx = float(cx if cx is not None else width / 2)
        self.cy = float(cy if cy is not None else height / 2)
        self.source = source  # 'intrinsics' if it came from the RealSense, 'hfov' otherwise

    # builds a camera from its horizontal field of view in degrees
    @classmethod
    def from_hfov(cls, hfov_deg, width, height):
        fx = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        return cls(width, height, fx, source="hfov")

    # builds a camera from a camera profile in vision.yaml
    @classmethod
    def from_settings(cls, settings, width, height):
        return cls.from_hfov(settings["hfov_deg"], width, height)

    # builds a camera from the lens values the realsense reports
    @classmethod
    def from_intrinsics(cls, fx, fy, ppx, ppy, width, height):
        return cls(width, height, fx, fy, ppx, ppy, source="intrinsics")

    # gives the horizontal field of view back in degrees
    @property
    def hfov_deg(self) -> float:
        return math.degrees(2 * math.atan(self.width / 2 / self.fx))

    # returns the angle from the image center to the middle of the box
    def bearing_deg(self, box) -> float:
        x1, _, x2, _ = _xyxy(box)
        return math.degrees(math.atan(((x1 + x2) // 2 - self.cx) / self.fx))  # same center as Detection

    # estimates the distance from how wide the die looks in the image
    def size_distance(self, box, die_size_m=DIE_SIZE_M) -> float | None:
        # Rough, about +-30%. A die seen corner-on looks up to 1.4x wider, so it reads closer
        # than it really is.
        x1, _, x2, _ = _xyxy(box)
        width = x2 - x1
        if x1 <= 2 or x2 >= self.width - 2 or width <= 0:
            return None  # cut off by the side of the image, so the width isn't the die's width
        z = self.fx * die_size_m / width
        return z / math.cos(math.radians(self.bearing_deg(box)))

    # works out distance, angle and sideways offset for one box
    def locate(self, box, depth_m=None, die_size_m=DIE_SIZE_M) -> DieLocation:
        bearing = self.bearing_deg(box)
        dist, source = depth_distance(depth_m, box, bearing, (self.height, self.width)), "depth"
        if dist is None:
            dist, source = self.size_distance(box, die_size_m), "size"
        if dist is None:
            return DieLocation(None, bearing, None, None)
        return DieLocation(dist, bearing, dist * math.sin(math.radians(bearing)), source)


# reads the distance to the die from a realsense depth image, or none if there's no good depth
def depth_distance(depth_m, box, bearing_deg=0.0, frame_shape=None, min_m=0.1, max_m=15.0,
                   min_pixels=10) -> float | None:
    if depth_m is None:
        return None
    x1, y1, x2, y2 = _xyxy(box)
    if frame_shape is not None and depth_m.shape[:2] != tuple(frame_shape[:2]):
        sy, sx = depth_m.shape[0] / frame_shape[0], depth_m.shape[1] / frame_shape[1]
        x1, x2, y1, y2 = int(x1 * sx), int(x2 * sx), int(y1 * sy), int(y2 * sy)
    # Only the top third of the box, middle half across: the bottom of the box can include the
    # die's reflection on the floor, which has the depth of the floor behind it.
    w, h = x2 - x1, y2 - y1
    rx1, rx2 = x1 + w // 4, x2 - w // 4
    ry1, ry2 = y1, y1 + max(1, h // 3)
    region = depth_m[ry1:ry2, rx1:rx2]
    if region.size == 0:
        return None
    vals = region[(region > min_m) & (region < max_m)]  # 0 means no reading
    if vals.size < min(min_pixels, region.size):
        return None
    z = float(np.median(vals))
    return z / math.cos(math.radians(bearing_deg))  # depth is straight ahead, we want the range


# finds distance, angle and sideways offset to a die from its box, without the rest of the pipeline
def locate_die(box, image_size, hfov_deg=None, intrinsics=None, depth_m=None,
               die_size_m=DIE_SIZE_M) -> DieLocation:
    width, height = image_size
    if intrinsics:
        cam = CameraModel.from_intrinsics(intrinsics["fx"], intrinsics["fy"], intrinsics["ppx"],
                                          intrinsics["ppy"], width, height)
    elif hfov_deg:
        cam = CameraModel.from_hfov(hfov_deg, width, height)
    else:
        raise ValueError("locate_die needs hfov_deg or the camera intrinsics")
    return cam.locate(box, depth_m, die_size_m)
