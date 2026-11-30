"""
Follows dice from frame to frame, decides when a die is confirmed, and picks the target.

    tracker = Tracker(vehicle="UGV")
    tracks, events = tracker.update(detections, frame_index)
    target = select_target(tracks, "red")

A die is confirmed once it scores at least min_conf in `frames` of the last `window` frames
(confirm: in config/vision.yaml). It's only dropped after max_missed frames in a row without
being seen, so one bad frame doesn't make the vehicle lose its target.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

try:
    from . import vision_config as vc
except ImportError:
    import vision_config as vc


@dataclass
class Track:
    id: int
    color: str
    det: object                       # latest Detection matched to this die
    history: deque                    # confidence per frame, 0.0 when it was missed
    first_frame: int
    last_frame: int
    missed: int = 0                   # frames in a row without a match
    confirmed: bool = False
    confirmed_frame: int | None = None
    # set by pipeline.py, None until known
    distance_m: float | None = None
    distance_source: str | None = None   # 'depth' or 'size'
    bearing_deg: float | None = None     # + right of center, - left
    offset_m: float | None = None        # sideways distance from the center line, + right, - left
    extra: dict = field(default_factory=dict)

    # true if the die was seen in the latest frame
    @property
    def visible(self) -> bool:
        return self.missed == 0

    # average confidence over the window, with misses counted as 0
    @property
    def score(self) -> float:
        return sum(self.history) / len(self.history) if self.history else 0.0

    # confidence of the latest detection
    @property
    def conf(self) -> float:
        return self.det.conf

    # describes the die in words, like "red die, 1.8 m, 12° left (0.38 m off center)"
    def describe(self) -> str:
        parts = [f"{self.color} die"]
        if self.distance_m is not None:
            approx = "~" if self.distance_source == "size" else ""  # ~ means it's only a size estimate
            parts.append(f"{approx}{self.distance_m:.1f} m")
        if self.bearing_deg is not None:
            b = self.bearing_deg
            parts.append("ahead" if abs(b) < 2 else f"{abs(b):.0f}° {'right' if b > 0 else 'left'}")
        text = ", ".join(parts)
        if self.offset_m is not None:
            text += f" ({abs(self.offset_m):.2f} m off center)"
        return text

    # returns the track as a plain dict (for json or other code)
    def to_dict(self) -> dict:
        return {
            "id": self.id, "color": self.color, "conf": round(self.det.conf, 4), "score": round(self.score, 4),
            "box": list(self.det.box), "center": list(self.det.center), "confirmed": self.confirmed,
            "visible": self.visible, "distance_m": None if self.distance_m is None else round(self.distance_m, 3),
            "distance_source": self.distance_source,
            "bearing_deg": None if self.bearing_deg is None else round(self.bearing_deg, 2),
            "offset_m": None if self.offset_m is None else round(self.offset_m, 3),
        }


class Tracker:
    # loads the confirm rule and tracking settings for the vehicle
    def __init__(self, vehicle=None, confirm=None, max_missed=None, match_distance=None):
        rule = confirm or vc.confirm_rule(vehicle)
        settings = vc.tracking_settings()
        self.min_conf = rule["min_conf"]
        self.frames = rule["frames"]
        self.window = rule["window"]
        self.max_missed = settings["max_missed"] if max_missed is None else max_missed
        self.match_distance = settings["match_distance"] if match_distance is None else match_distance
        self.tracks: list[Track] = []
        self._next_id = 1

    # forgets every die
    def reset(self):
        self.tracks.clear()

    # how far a detection is from a tracked die, in box widths
    def _match_cost(self, track, det):
        (tx, ty), (dx, dy) = track.det.center, det.center
        scale = max(track.det.width, det.width, 1)
        return ((tx - dx) ** 2 + (ty - dy) ** 2) ** 0.5 / scale

    # matches this frame's detections to known dice and returns (tracks, events)
    def update(self, detections, frame_index):
        # events are (kind, track) with kind 'new', 'confirmed' or 'lost'
        events = []
        unmatched = set(range(len(self.tracks)))
        for det in sorted(detections, key=lambda d: d.conf, reverse=True):
            best, best_cost = None, None
            for i in unmatched:
                t = self.tracks[i]
                if t.color != det.color:
                    continue
                cost = self._match_cost(t, det)
                if cost <= self.match_distance and (best_cost is None or cost < best_cost):
                    best, best_cost = i, cost
            if best is None:
                t = Track(id=self._next_id, color=det.color, det=det, history=deque([det.conf], maxlen=self.window),
                          first_frame=frame_index, last_frame=frame_index)
                self._next_id += 1
                self.tracks.append(t)
                events.append(("new", t))
            else:
                unmatched.discard(best)
                t = self.tracks[best]
                t.det, t.missed, t.last_frame = det, 0, frame_index
                t.history.append(det.conf)
            if not t.confirmed and sum(c >= self.min_conf for c in t.history) >= self.frames:
                t.confirmed, t.confirmed_frame = True, frame_index
                events.append(("confirmed", t))

        keep = []
        for i, t in enumerate(self.tracks):
            if i in unmatched:
                t.missed += 1
                t.history.append(0.0)
                if t.missed > self.max_missed:
                    events.append(("lost", t))
                    continue
            keep.append(t)
        self.tracks = keep
        return list(self.tracks), events

    # list of the dice that are confirmed right now
    @property
    def confirmed(self):
        return [t for t in self.tracks if t.confirmed]


# picks the best confirmed die of the target color, or none
def select_target(tracks, target_color, current_id=None):
    if not target_color:
        return None
    candidates = [t for t in tracks if t.confirmed and t.color == target_color]
    if not candidates:
        return None
    # Stick with the current target while it's still tracked so the choice doesn't flip back and
    # forth between two candidates
    for t in candidates:
        if t.id == current_id:
            return t
    # otherwise: seen this frame, then highest average confidence, then biggest (usually closest) box
    return max(candidates, key=lambda t: (t.visible, round(t.score, 2), t.det.area))
