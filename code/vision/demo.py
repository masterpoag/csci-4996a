"""
Live demo: finds the target die and shows how far away it is and how far off center.

Run from the repo root with the .venv active:
    python code/vision/demo.py realsense --vehicle UGV --target red
    python code/vision/demo.py 1 --vehicle UAV                 # webcam 1 (the C920)
    python code/vision/demo.py videos/clip.mp4 --vehicle UAV --target blue
    python code/vision/demo.py realsense --vehicle UGV --save videos/gym2/UGV

Keys: 1 black, 2 blue, 3 red, 4 yellow, 0 no target, d depth picture on/off, space pause, q quit

Each box shows color, confidence, distance and angle off center, like "red 0.93 1.8m 12deg L (0.38m L)".
Thin box = not confirmed yet, thick = confirmed, white outline = the target. A distance with ~
in front is estimated from the die's size (no depth camera), so it's rough.

--save writes <time>_<source>_raw.mp4 (plain video, for training) and <time>_<source>_demo.mp4
(with the boxes). Every run also writes code/logs/<time>.txt and code/logs/vision_<time>.csv.
"""
from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path

import cv2 as cv
import numpy as np

_CODE = Path(__file__).resolve().parents[1]
if str(_CODE) not in sys.path:
    sys.path.insert(0, str(_CODE))

import logger  # noqa: E402  importing it starts the run log in code/logs/
from vision import vision_config as vc  # noqa: E402
from vision.camera import open_source, realsense_available  # noqa: E402
from vision.detector import BOX_BGR, DIE_COLORS  # noqa: E402
from vision.pipeline import Vision  # noqa: E402

KEYS = {ord("1"): "black", ord("2"): "blue", ord("3"): "red", ord("4"): "yellow", ord("0"): None}


# draws text on a filled background so it's readable on any image
def _text(img, text, org, scale, color, thick, bg=(0, 0, 0)):
    (tw, th), base = cv.getTextSize(text, cv.FONT_HERSHEY_SIMPLEX, scale, thick)
    x, y = org
    cv.rectangle(img, (x - 4, y - th - 6), (x + tw + 4, y + base + 2), bg, -1)
    cv.putText(img, text, (x, y), cv.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv.LINE_AA)


# makes the box label text: color, confidence, distance and angle off center
def box_label(tr):
    label = f"{tr.color} {tr.conf:.2f}" + ("" if tr.confirmed else " ?")
    if tr.distance_m is not None:
        label += f" {'~' if tr.distance_source == 'size' else ''}{tr.distance_m:.1f}m"
    if tr.bearing_deg is not None:
        b = tr.bearing_deg
        label += " ahead" if abs(b) < 2 else f" {abs(b):.0f}deg {'R' if b > 0 else 'L'}"
    if tr.offset_m is not None:
        label += f" ({abs(tr.offset_m):.2f}m {'R' if tr.offset_m > 0 else 'L'})"
    return label


# draws the boxes, the target banner and the status line on a copy of the frame
def draw_overlay(frame, result, vision, source_name, paused=False):
    out = frame.copy()
    s = max(0.6, out.shape[1] / 1280)
    for d, reason in result.rejected:  # rejected boxes in thin grey with the reason
        x1, y1, x2, y2 = d.box
        cv.rectangle(out, (x1, y1), (x2, y2), (130, 130, 130), 1)
        cv.putText(out, f"x {d.color} ({reason})", (x1, max(12, y1 - 4)), cv.FONT_HERSHEY_SIMPLEX,
                   0.45 * s, (130, 130, 130), 1, cv.LINE_AA)
    for tr in result.tracks:
        if not tr.visible:
            continue
        x1, y1, x2, y2 = tr.det.box
        bgr = BOX_BGR.get(tr.color, (0, 255, 0))
        is_target = result.target is not None and tr.id == result.target.id
        if is_target:
            cv.rectangle(out, (x1 - 4, y1 - 4), (x2 + 4, y2 + 4), (255, 255, 255), max(2, int(3 * s)))
        cv.rectangle(out, (x1, y1), (x2, y2), bgr, max(1, int((4 if tr.confirmed else 1) * s)))
        _text(out, box_label(tr), (x1, max(int(20 * s), y1 - 8)), 0.5 * s, (255, 255, 255), 1, bgr)

    if result.target_color is None:
        banner, col = "No target  (press 1 black, 2 blue, 3 red, 4 yellow)", (200, 200, 200)
    elif result.target is None:
        banner, col = f"TARGET {result.target_color}: searching...", (0, 165, 255)
    else:
        banner = f"TARGET {result.target.describe()}".replace("°", " deg")  # opencv can't draw the degree sign
        if not result.target.visible:
            banner += f"  (not seen for {result.target.missed} frames)"
        col = (0, 255, 0)
    _text(out, banner, (12, int(40 * s)), 1.0 * s, col, max(2, int(2 * s)))

    n_conf = len(result.confirmed)
    footer = (f"{source_name} | {vision.vehicle} | {vision.detector.backend_name} "
              f"{getattr(vision.detector.backend, 'imgsz', '')} | {result.ms:.0f} ms | "
              f"{n_conf} confirmed | dist: {'depth' if vision._cam_model and vision._cam_model.source == 'intrinsics' else 'size est.'}")
    if paused:
        footer += " | PAUSED"
    _text(out, footer, (12, out.shape[0] - int(14 * s)), 0.5 * s, (255, 255, 255), 1)
    return out


# draws a small depth picture in the corner (red near, blue far, black no reading) to check depth works
def add_depth_inset(out, depth_m, max_m=5.0):
    h, w = out.shape[:2]
    gray = (255 - (np.clip(depth_m, 0, max_m) / max_m * 255)).astype(np.uint8)
    gray[depth_m <= 0] = 0
    color = cv.applyColorMap(gray, cv.COLORMAP_TURBO)
    color[depth_m <= 0] = 0
    iw = w // 4
    ih = int(iw * h / w)
    inset = cv.resize(color, (iw, ih), interpolation=cv.INTER_NEAREST)
    cx, cy = iw // 2, ih // 2
    cv.drawMarker(inset, (cx, cy), (255, 255, 255), cv.MARKER_CROSS, 14, 1)
    centre = depth_m[h // 2 - 2:h // 2 + 3, w // 2 - 2:w // 2 + 3]
    centre = centre[centre > 0]
    label = f"{np.median(centre):.2f} m at center" if centre.size else "no depth at center"
    _text(inset, label, (6, ih - 8), 0.45, (255, 255, 255), 1)
    out[8:8 + ih, w - iw - 8:w - 8] = inset
    return out


class RealTimeWriter:
    # The live loop runs slower than the camera (about 6 frames/s on the laptop), so each frame
    # is written as many times as needed for the video to play back at normal speed.

    # sets up the video writer, with realtime off it just writes each frame once (for video files)
    def __init__(self, path, fps, realtime=True):
        self.path, self.fps, self.realtime = Path(path), float(fps), realtime
        self.vw, self.t0, self.last_t, self.count = None, None, None, 0

    # writes a frame taken at time t
    def write(self, img, t):
        if self.vw is None:
            h, w = img.shape[:2]
            self.vw = cv.VideoWriter(str(self.path), cv.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            if not self.vw.isOpened():
                raise RuntimeError(f"could not create video {self.path}")
            self.t0 = t
        if not self.realtime:
            self.vw.write(img)
            self.count += 1
            return
        if self.last_t is not None and t - self.last_t > 1.0:  # paused or stalled, don't fill the gap
            self.t0 += t - self.last_t - 1.0 / self.fps
        self.last_t = t
        want = max(self.count + 1, int(round((t - self.t0) * self.fps)) + 1)
        for _ in range(want - self.count):
            self.vw.write(img)
        self.count = want

    # finishes the video file
    def release(self):
        if self.vw is not None:
            self.vw.release()
            logger.log(f"Saved video: {self.path} ({self.count / self.fps:.1f} s)")


# command line entry point
def main(argv=None):
    ap = argparse.ArgumentParser(description="Vision demo: find the target die and report distance and bearing")
    ap.add_argument("source", nargs="?", help="realsense, a webcam index, or a video file "
                                              "(default: realsense if available, else webcam 0)")
    ap.add_argument("--target", choices=DIE_COLORS, help="starting target color (change with keys 1-4)")
    ap.add_argument("--vehicle", help="UAV, UGV or default (overrides AVC_VEHICLE)")
    ap.add_argument("--camera", help="camera profile from config/vision.yaml (default: by vehicle)")
    ap.add_argument("--backend", choices=vc.BACKENDS)
    ap.add_argument("--weights", help="other YOLO weights, e.g. models/dice_v1.pt")
    ap.add_argument("--imgsz", type=int, help="model input size, e.g. 640, 960, 1280")
    ap.add_argument("--device", help="cpu, or a GPU index such as 0")
    ap.add_argument("--no-filters", action="store_true", help="turn off the shape and color checks (for comparison)")
    ap.add_argument("--save", type=Path, help="folder to record into: <time>_<source>_raw.mp4 (plain, for "
                                              "training) and <time>_<source>_demo.mp4 (with boxes)")
    ap.add_argument("--save-fps", type=float, default=15.0, help="frame rate of recordings from live cameras")
    ap.add_argument("--no-show", action="store_true", help="no window (headless); prints the target each frame")
    ap.add_argument("--no-csv", action="store_true", help="don't write the per-frame CSV")
    args = ap.parse_args(argv)

    source = args.source or ("realsense" if realsense_available() else "0")
    csv_path = None if args.no_csv else logger.LOG_DIRECTORY / f"vision_{datetime.now():%Y%m%d_%H%M%S}.csv"
    vision = Vision(vehicle=args.vehicle, target=args.target, backend=args.backend, weights=args.weights,
                    device=args.device, imgsz=args.imgsz, camera=args.camera, csv_path=csv_path,
                    use_filters=not args.no_filters)
    vision.detector.warmup()
    if csv_path:
        logger.log(f"Per-frame detections: {csv_path}")

    writers, paused, last, show_depth = {}, False, None, True
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)  # made up front so it exists even if the camera fails
    with open_source(source, capture=vision.camera.get("capture")) as src:
        logger.log(f"Demo source: {src.name}")
        if args.save:
            fps, realtime = (src.fps, False) if src.is_file else (args.save_fps, True)
            writers = {k: RealTimeWriter(args.save / f"{stamp}_{src.name}_{k}.mp4", fps, realtime)
                       for k in ("raw", "demo")}
            logger.log(f"Recording to {args.save / (stamp + '_' + src.name)}_raw.mp4 and _demo.mp4")
        while True:
            if not paused or last is None:
                f = src.read()
                if f is None:
                    break
                result = vision.update(f.color, depth_m=f.depth_m, intrinsics=f.intrinsics, t=f.t)
                last = (f, result)
                if args.no_show:
                    tgt = result.target.describe() if result.target else "-"
                    print(f"frame {result.frame_index:5d}  {result.ms:6.1f} ms  target: {tgt}")
            f, result = last
            if args.save or not args.no_show:
                out = draw_overlay(f.color, result, vision, src.name, paused)
                if show_depth and f.depth_m is not None:
                    out = add_depth_inset(out, f.depth_m)
                if writers and not paused:
                    t_rec = f.video_t if src.is_file else f.t
                    writers["raw"].write(f.color, t_rec)
                    writers["demo"].write(out, t_rec)
                if not args.no_show:
                    show = out if out.shape[1] <= 1280 else cv.resize(out, None, fx=1280 / out.shape[1],
                                                                      fy=1280 / out.shape[1])
                    cv.imshow("AVC vision demo", show)
                    key = cv.waitKey(1) & 0xFF
                    if key == ord("q"):
                        break
                    if key == ord(" "):
                        paused = not paused
                    elif key == ord("d"):
                        show_depth = not show_depth
                    elif key in KEYS:
                        vision.set_target(KEYS[key])
    for w in writers.values():
        w.release()
    vision.close()
    if not args.no_show:
        cv.destroyAllWindows()


if __name__ == "__main__":
    main()
