"""
The whole vision step: detect, filter, track, distance and angle, pick target, log

    from vision.pipeline import Vision
    from vision.camera import open_source

    vision = Vision(vehicle="UGV", target="red", csv_path="code/logs/vision_run.csv")
    with open_source("realsense") as src:
        while (f := src.read()) is not None:
            r = vision.update(f.color, depth_m=f.depth_m, intrinsics=f.intrinsics, t=f.t)
            if r.target:
                print(r.target.describe())   # red die, 1.8 m, 12° left (0.38 m off center)
                r.target.distance_m, r.target.bearing_deg, r.target.offset_m
    vision.set_target("blue")                # the target can change mid-run (rules 2.5)
    vision.close()

Events go through Python's logging, which code/logger.py writes to code/logs/ with timestamps:
destination discovery (first time the target is confirmed), target acquired/lost/changed, and
die confirmed/lost. csv_path adds one row per detection per frame, rejected ones included.
"""
from __future__ import annotations

import csv
import logging
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

try:
    from . import vision_config as vc
    from .detector import DIE_COLORS, Detector
    from .filters import DetectionFilter
    from .geometry import CameraModel
    from .tracker import Tracker, select_target
except ImportError:
    import vision_config as vc
    from detector import DIE_COLORS, Detector
    from filters import DetectionFilter
    from geometry import CameraModel
    from tracker import Tracker, select_target

log = logging.getLogger(__name__)

CSV_COLUMNS = ["time", "t", "frame", "status", "track", "color", "conf", "x1", "y1", "x2", "y2",
               "confirmed", "target", "distance_m", "distance_source", "bearing_deg", "offset_m"]

@dataclass
class VisionResult:
    frame_index: int
    t: float
    target_color: str | None
    target: object | None                            # Track, or None if no confirmed die of the target color
    tracks: list = field(default_factory=list)       # every die being tracked
    detections: list = field(default_factory=list)   # this frame's detections that passed the filters
    rejected: list = field(default_factory=list)     # (Detection, reason) for the ones that didn't
    events: list = field(default_factory=list)       # messages logged this frame
    ms: float = 0.0                                  # time spent in update()

    # dice that are confirmed right now
    @property
    def confirmed(self):
        return [t for t in self.tracks if t.confirmed]


class Vision:
    # sets up the detector, filters and tracker for one vehicle
    def __init__(self, vehicle=None, target=None, backend=None, weights=None, device=None, imgsz=None,
                 camera=None, csv_path=None, use_filters=True, detector=None):
        self.detector = detector or Detector(backend=backend, vehicle=vehicle, weights=weights,
                                             device=device, imgsz=imgsz)
        self.vehicle = self.detector.vehicle
        self.filter = DetectionFilter(vehicle=self.vehicle)
        self.filter.enabled = self.filter.enabled and use_filters
        self.tracker = Tracker(self.vehicle)
        self.camera = vc.camera_settings(self.vehicle, camera)
        self._cam_model, self._cam_key = None, None
        self.frame_index = -1
        self.target_color = None
        self._target_id = None
        self._discovered = set()           # target colors already reported as discovered
        self._csv_file = self._csv = None
        if csv_path:
            Path(csv_path).parent.mkdir(parents=True, exist_ok=True)
            self._csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            self._csv = csv.writer(self._csv_file)
            self._csv.writerow(CSV_COLUMNS)
            self.csv_path = Path(csv_path)
        log.info("Vision ready: vehicle=%s backend=%s camera=%s filters=%s confirm=%s",
                 self.vehicle, self.detector.backend_name, self.camera["name"],
                 "on" if self.filter.enabled else "off", vc.confirm_rule(self.vehicle))
        if target:
            self.set_target(target)

    # sets the target color or none for no target
    def set_target(self, color):
        color = color.lower().removeprefix("die_") if color else None
        if color is not None and color not in DIE_COLORS:
            raise ValueError(f"target must be one of {DIE_COLORS} or None, got {color!r}")
        if color == self.target_color:
            return
        log.info("Target changed: %s -> %s", self.target_color or "none", color or "none")
        self.target_color, self._target_id = color, None

    # forgets all tracked dice
    def reset(self):
        self.tracker.reset()
        self._target_id = None

    # returns the camera model for this frame size
    def _camera_model(self, shape, intrinsics):
        h, w = shape[:2]
        key = (w, h, tuple(sorted(intrinsics.items())) if intrinsics else None)
        if key != self._cam_key:
            if intrinsics:
                self._cam_model = CameraModel.from_intrinsics(intrinsics["fx"], intrinsics["fy"], intrinsics["ppx"], intrinsics["ppy"], w, h)
            else:
                self._cam_model = CameraModel.from_hfov(self.camera["hfov_deg"], w, h)
            self._cam_key = key
        return self._cam_model

    # runs one camera frame through the whole vision step and returns result
    def update(self, frame, depth_m=None, intrinsics=None, t=None) -> VisionResult:
        t0 = time.perf_counter()
        t = time.time() if t is None else t
        self.frame_index += 1
        events = []

        detections = self.detector.detect(frame)
        kept, rejected = self.filter.apply(frame, detections)
        tracks, track_events = self.tracker.update(kept, self.frame_index)

        cam = self._camera_model(frame.shape, intrinsics)
        for tr in tracks:
            if not tr.visible:
                continue  # keep the last distance and angle we had
            loc = cam.locate(tr.det.box, depth_m, self.camera["die_size_m"])
            tr.bearing_deg = loc.bearing_deg
            if loc.distance_m is not None:  # otherwise keep the last known distance
                tr.distance_m, tr.distance_source, tr.offset_m = loc.distance_m, loc.source, loc.offset_m

        for kind, tr in track_events:
            if kind == "confirmed":
                events.append(f"Die confirmed: {tr.describe()} (die #{tr.id}, conf {tr.conf:.2f})")
            elif kind == "lost" and tr.confirmed:
                events.append(f"Die lost: {tr.color} die #{tr.id}")

        target = select_target(tracks, self.target_color, self._target_id)
        new_id = target.id if target else None
        if new_id != self._target_id:
            if target is not None:
                if self.target_color not in self._discovered:
                    self._discovered.add(self.target_color)
                    events.append(f"Destination discovery: target {target.describe()} "
                                  f"(die #{target.id}, conf {target.conf:.2f})")
                else:
                    events.append(f"Target acquired: {target.describe()} (die #{target.id})")
            else:
                events.append(f"Target lost: {self.target_color} die #{self._target_id}")
            self._target_id = new_id

        for msg in events:
            log.info(msg)
        if self._csv:
            self._write_csv(t, tracks, kept, rejected, target)

        return VisionResult(frame_index=self.frame_index, t=t, target_color=self.target_color, target=target,
                            tracks=tracks, detections=kept, rejected=rejected, events=events,
                            ms=(time.perf_counter() - t0) * 1000)

    # writes one csv row per detection (kept and rejected) for this frame
    def _write_csv(self, t, tracks, kept, rejected, target):
        stamp = datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        by_det = {id(tr.det): tr for tr in tracks if tr.visible}
        rows = []
        for d in kept:
            tr = by_det.get(id(d))
            rows.append([stamp, f"{t:.3f}", self.frame_index, "kept", tr.id if tr else "", d.color, f"{d.conf:.4f}",
                         *d.box, int(bool(tr and tr.confirmed)), int(bool(tr and target and tr.id == target.id)),
                         "" if not tr or tr.distance_m is None else f"{tr.distance_m:.3f}",
                         (tr.distance_source or "") if tr else "",
                         "" if not tr or tr.bearing_deg is None else f"{tr.bearing_deg:.2f}",
                         "" if not tr or tr.offset_m is None else f"{tr.offset_m:.3f}"])
        for d, reason in rejected:
            rows.append([stamp, f"{t:.3f}", self.frame_index, f"rejected_{reason}", "", d.color, f"{d.conf:.4f}",
                         *d.box, 0, 0, "", "", "", ""])
        self._csv.writerows(rows)
        if self.frame_index % 30 == 0:
            self._csv_file.flush()

    # closes the csv file
    def close(self):
        if self._csv_file:
            self._csv_file.close()
            self._csv_file = self._csv = None

    # lets vision be used in a with block
    def __enter__(self):
        return self

    # closes the csv when the with block ends
    def __exit__(self, *exc):
        self.close()
