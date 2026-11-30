"""
Extract every Nth frame from every video in a folder.

Each video gets its own output folder, named after the video:
    videos/UAV/UAV_Black1.mp4  ->  frames/UAV/UAV_Black1/UAV_Black1_0000.jpg, ...

Usage:
    python extract_frames.py                         # videos/UAV -> frames/UAV, every 10th frame
    python extract_frames.py --every 15              # every 15th frame instead
    python extract_frames.py --src videos/UGV --dst frames/UGV
    python extract_frames.py --overwrite             # redo videos that were already extracted
"""

import argparse
import pathlib

import cv2

VIDEO_TYPES = {".mp4", ".mov", ".avi", ".mkv", ".m4v"}
ROOT = pathlib.Path(__file__).resolve().parent.parent  # project folder, so it works from anywhere


def extract_video(video_path, out_dir, every):
    """Save every `every`-th frame of one video into out_dir. Returns (saved, total_frames)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        print("  !! could not open {}".format(video_path.name))
        return 0, 0

    i = saved = 0
    while True:
        ok, frame = cap.read()
        if not ok:  # end of the video or a broken frame
            break
        if i % every == 0:
            # name each frame uniquely
            name = "{}_{:04d}.jpg".format(video_path.stem, saved)
            cv2.imwrite(str(out_dir / name), frame)
            saved += 1
        i += 1
    cap.release()
    return saved, i

def main():
    parser = argparse.ArgumentParser(description="Extract frames from every video in a folder.")
    parser.add_argument("--src", default="videos/UAV", help="folder with the videos")
    parser.add_argument("--dst", default="frames/UAV", help="where the per-video folders go")
    parser.add_argument("--every", type=int, default=10, help="keep 1 frame out of every N")
    parser.add_argument("--overwrite", action="store_true",
                        help="re-extract videos whose output folder already has frames")
    args = parser.parse_args()

    src = (ROOT / args.src).resolve()
    dst = (ROOT / args.dst).resolve()
    videos = sorted(p for p in src.iterdir() if p.suffix.lower() in VIDEO_TYPES)
    if not videos:
        print("No videos found in {}".format(src))
        return

    print("Found {} videos in {}; keeping every {}th frame\n".format(len(videos), src, args.every))
    grand_total = 0
    for video in videos:
        out_dir = dst / video.stem          # e.g. frames/UAV/UAV_Black1
        if out_dir.exists() and any(out_dir.glob("*.jpg")) and not args.overwrite:
            print("  skip {:<22} (already extracted; use --overwrite to redo)".format(video.name))
            continue
        saved, total = extract_video(video, out_dir, args.every)
        grand_total += saved
        print("  {:<22} {:>5} frames read -> {:>4} saved".format(video.name, total, saved))

    print("\nDone: {} new images in {}".format(grand_total, dst))


if __name__ == "__main__":
    main()
