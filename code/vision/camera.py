"""
Where frames come from: the RealSense (color plus depth), a webcam, or a video file.

    with open_source("realsense") as src:      # or a webcam index like 1, or "videos/x.mp4"
        while (f := src.read()) is not None:
            f.color        # BGR image
            f.depth_m      # depth in meters, same size as color (RealSense only)
            f.intrinsics   # fx, fy, ppx, ppy of the color camera (RealSense only)
            f.t            # time.time() when the frame was read

The RealSense needs pyrealsense2 and a USB 3 port. Its depth is aligned to the color image, so
a pixel inside a box in the color image is the same pixel in depth_m.
"""
from __future__ import annotations

import logging
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path

# On Windows, OpenCV's default webcam backend took over 2 minutes to open the C920 on 11/13 and
# never opened it at 1280x720. We open webcams with DirectShow instead (see VideoSource).
os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")

import cv2 as cv  # noqa: E402
import numpy as np  # noqa: E402

try:
    from . import vision_config as vc
except ImportError:
    import vision_config as vc


log = logging.getLogger(__name__)


@dataclass
class Frame:
    color: np.ndarray
    index: int
    t: float
    depth_m: np.ndarray | None = None
    intrinsics: dict | None = None
    video_t: float | None = None


# true if the realsense python package is installed
def realsense_available() -> bool:
    try:
        import pyrealsense2  # noqa: F401
        return True
    except ImportError:
        return False


class VideoSource:
    # opens a webcam (by index) or a video file; capture is the webcam settings from vision.yaml
    def __init__(self, source, capture=None):
        self.source = source
        self.is_file = not isinstance(source, int)
        if self.is_file and not Path(source).exists():
            raise FileNotFoundError(f"video not found: {source}")
        t_open = time.perf_counter()
        if not self.is_file and sys.platform == "win32":
            self.cap = cv.VideoCapture(source, cv.CAP_DSHOW)
            if not self.cap.isOpened():
                self.cap = cv.VideoCapture(source)
        else:
            self.cap = cv.VideoCapture(source)
        if not self.cap.isOpened():
            raise RuntimeError(f"could not open {'video' if self.is_file else 'camera'} {source!r}")
        if not self.is_file and capture:
            # fourcc has to be set first: the C920 only does 30 fps at 720p and up in MJPG
            if capture.get("fourcc"):
                self.cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*capture["fourcc"]))
            if capture.get("width"):
                self.cap.set(cv.CAP_PROP_FRAME_WIDTH, capture["width"])
            if capture.get("height"):
                self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, capture["height"])
            if capture.get("fps"):
                self.cap.set(cv.CAP_PROP_FPS, capture["fps"])
        if not self.is_file:
            log.info("camera %s opened with %s in %.1f s", source, self.cap.getBackendName(),
                     time.perf_counter() - t_open)
        self.fps = self.cap.get(cv.CAP_PROP_FPS) or 30.0
        self.size = (int(self.cap.get(cv.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv.CAP_PROP_FRAME_HEIGHT)))
        self.name = Path(source).stem if self.is_file else f"camera{source}"
        if not self.is_file and capture and capture.get("width") and self.size[0] != capture["width"]:
            log.warning("%s gives %dx%d, not the %dx%d asked for; the field of view may differ",
                        self.name, *self.size, capture["width"], capture.get("height", 0))
        self._i = 0

    # reads the next frame, or returns none at the end of the video
    def read(self) -> Frame | None:
        ok, img = self.cap.read()
        if not ok:
            return None
        f = Frame(color=img, index=self._i, t=time.time(), video_t=self._i / self.fps if self.is_file else None)
        self._i += 1
        return f

    # closes the camera or file
    def release(self):
        self.cap.release()

    # lets the source be used in a with block
    def __enter__(self):
        return self

    # closes the source when the with block ends
    def __exit__(self, *exc):
        self.release()


class RealSenseSource:
    # starts the realsense color and depth streams (sizes from camera/realsense in vision.yaml)
    def __init__(self, width=None, height=None, depth_width=None, depth_height=None, fps=None):
        import pyrealsense2 as rs

        s = (vc.load().get("camera") or {}).get("realsense") or {}
        width, height = width or s.get("width", 1280), height or s.get("height", 720)
        depth_width, depth_height = depth_width or s.get("depth_width", 848), depth_height or s.get("depth_height", 480)
        fps = fps or s.get("fps", 30)

        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, depth_width, depth_height, rs.format.z16, fps)
        try:
            profile = self.pipe.start(cfg)
        except RuntimeError as e:
            raise RuntimeError(f"RealSense did not start ({e}). Is it plugged into USB 3, and does it support "
                               f"color {width}x{height} / depth {depth_width}x{depth_height} at {fps} fps?") from e
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intrinsics = {"fx": intr.fx, "fy": intr.fy, "ppx": intr.ppx, "ppy": intr.ppy}
        self.fps = fps
        self.name = "realsense"
        self.is_file = False
        self._i = 0

    # waits for the next color and depth pair, or returns none if nothing arrives
    def read(self, timeout_ms=5000) -> Frame | None:
        try:
            frames = self.pipe.wait_for_frames(timeout_ms)
        except RuntimeError:
            return None
        aligned = self.align.process(frames)
        c, d = aligned.get_color_frame(), aligned.get_depth_frame()
        if not c or not d:
            return None
        color = np.asanyarray(c.get_data()).copy()
        depth_m = np.asanyarray(d.get_data()).astype(np.float32) * self.depth_scale  # raw units to meters
        f = Frame(color=color, index=self._i, t=time.time(), depth_m=depth_m, intrinsics=self.intrinsics)
        self._i += 1
        return f

    # stops the realsense
    def release(self):
        try:
            self.pipe.stop()
        except RuntimeError:
            pass

    # lets the source be used in a with block
    def __enter__(self):
        return self

    # stops the realsense when the with block ends
    def __exit__(self, *exc):
        self.release()


# opens 'realsense', a webcam index, or a video file
def open_source(spec, capture=None):
    if isinstance(spec, str) and spec.lower() == "realsense":
        if not realsense_available():
            raise RuntimeError("pyrealsense2 is not installed: pip install pyrealsense2 "
                               "(on a Raspberry Pi it needs Python 3.9, 3.10 or 3.12)")
        return RealSenseSource()
    if isinstance(spec, int) or (isinstance(spec, str) and spec.isdigit()):
        return VideoSource(int(spec), capture)
    return VideoSource(str(spec))
