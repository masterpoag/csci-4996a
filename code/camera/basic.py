import sys
from pathlib import Path

import cv2 as cv
import numpy as np
from matplotlib import pyplot as plt

from vision_config import conf_threshold, image_size, min_threshold, weights_path

cv.setUseOptimized(True)

KERNEL = np.ones((5, 5), np.uint8) # 5x5 square used by the morphology steps
BRIGHTNESS = 0 # 20-50 in dark rooms
MIN_AREA_PX = 400 # ignore blobs smaller than this (noise)

def rng(lo, hi):
    return (np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))

COLOR_RANGES = {
    "Red":    [rng([0, 100, 100], [10, 255, 255]), rng([170, 100, 100], [179, 255, 255])],
    "Yellow": [rng([23, 100, 100], [35, 255, 255])],
    "Blue":   [rng([101, 50, 50], [130, 255, 255])],
    "White":  [rng([0, 0, 200], [179, 55, 255])],
    "Black":  [rng([0, 0, 85], [179, 30, 165])],
}
COLOR_MENU = list(COLOR_RANGES.keys())

DIE_COLORS = ["Blue", "Red", "Yellow", "Black"]

_camera = None
_model = None

def get_camera(index=1):
    global _camera
    if _camera is None:
        _camera = cv.VideoCapture(index)
    return _camera

def get_model():
    global _model
    if _model is None:
        from ultralytics import YOLO
        _model = YOLO(str(weights_path()))  # path set in config/vision.yaml
    return _model


# Still-image helpers
def imageCV(imageLocation="cubes.jpg"):
    imageFile = cv.samples.findFile(imageLocation)
    img = cv.imread(imageFile)
    if img is None:
        sys.exit("Could not read the image.")
    cv.imshow("Display window", img)
    cv.waitKey(0) 
    cv.destroyAllWindows() 


def bgr_to_hsv(bgr=(0, 255, 0)):
    pixel = np.uint8([[list(bgr)]])
    return cv.cvtColor(pixel, cv.COLOR_BGR2HSV)[0][0]


# ---------------------------------------------------------------------------
# Color detection
# ---------------------------------------------------------------------------
def color_mask(frame, ranges):
    if BRIGHTNESS:
        frame = cv.convertScaleAbs(frame, alpha=1, beta=BRIGHTNESS)
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)

    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in ranges:
        mask = cv.bitwise_or(mask, cv.inRange(hsv, lower, upper))

    mask = cv.morphologyEx(mask, cv.MORPH_OPEN, KERNEL)
    mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, KERNEL)
    return mask

# turn a mask into a list of detections using contours
def find_blobs(mask, color_name, min_area=MIN_AREA_PX):
    contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    detections = []
    for c in contours:
        area = cv.contourArea(c)
        if area < min_area:
            continue # too small: noise
        x, y, w, h = cv.boundingRect(c)
        aspect = w / float(h)
        if not 0.5 <= aspect <= 2.0:
            continue  # a die face is roughly square
        if color_name == "Black" and not 0.8 <= aspect <= 1.25:
            continue  # reject elongated black shadows
        fill = area / float(w * h) # how much of the box is colored
        if fill < 0.5:
            continue # thin/odd shapes are not dice
        detections.append({
            "color": color_name,
            "box": (x, y, w, h), # pixels, top-left + size
            "center": (x + w // 2, y + h // 2),
            "area": area,
            "score": round(min(1.0, fill), 2), # crude confidence for now
        })
    return detections

# Run color detection for several colors and return all detections
def detect_colors(frame, color_names=DIE_COLORS, show=True):
    all_dets = []
    for name in color_names:
        mask = color_mask(frame, COLOR_RANGES[name])
        all_dets.extend(find_blobs(mask, name))

    if show:
        out = frame.copy()
        for d in all_dets:
            x, y, w, h = d["box"]
            cv.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv.putText(out, "{} {:.2f}".format(d["color"], d["score"]), (x, y - 6),
                       cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv.imshow("color detections", out)
    return all_dets

# show the mask for 1 range
def detectmovingobject(frame, lower_bound=None, upper_bound=None):
    mask = color_mask(frame, [(lower_bound, upper_bound)])
    res = cv.bitwise_and(frame, frame, mask=mask)
    cv.imshow("frame", frame)
    cv.imshow("mask", mask)
    cv.imshow("res", res)
    return res

# ---------------------------------------------------------------------------
# Edge detection
# ---------------------------------------------------------------------------
def edgeDetection(frame, threshold1=100, threshold2=200):
    resEdge = cv.Canny(frame, threshold1, threshold2)
    cv.imshow("resEdge", resEdge)
    return resEdge

def edgeDetectionImage(imageLocation="cubes.jpg"):
    imageFile = cv.samples.findFile(imageLocation)
    img = cv.imread(imageFile, cv.IMREAD_GRAYSCALE)
    assert img is not None, "file could not be read, check with os.path.exists()"
    e1 = cv.getTickCount()
    edges = cv.Canny(img, 100, 200)
    e2 = cv.getTickCount()
    print("Time taken: {:.4f} s".format((e2 - e1) / cv.getTickFrequency()))
    plt.subplot(121), plt.imshow(img, cmap="gray")
    plt.title("Original Image"), plt.xticks([]), plt.yticks([])
    plt.subplot(122), plt.imshow(edges, cmap="gray")
    plt.title("Edge Image"), plt.xticks([]), plt.yticks([])
    plt.show()

# ---------------------------------------------------------------------------
# YOLO
# ---------------------------------------------------------------------------
def visualizeYOLO(frame):
    # Confidence cutoffs come from config/vision.yaml (vehicle set by AVC_VEHICLE)
    model = get_model()
    result = model.predict(source=frame, conf=min_threshold(), imgsz=image_size(), verbose=False)[0]
    if len(result.boxes):
        cutoffs = result.boxes.conf.new_tensor(
            [conf_threshold(color=model.names[int(k)]) for k in result.boxes.cls])
        result = result[result.boxes.conf >= cutoffs]  # apply any per-color cutoffs
    cv.imshow("YOLO webcam", result.plot())
    return result

# ---------------------------------------------------------------------------
# Menu
# ---------------------------------------------------------------------------
def main():
    while True:
        print("\nChoose a function:")
        print("1. YOLO webcam predictions")
        print("2. Show mask for one color")
        print("3. Webcam edge detection")
        print("4. Run all webcam functions")
        print("5. Display an image")
        print("6. Edge detection on an image")
        print("7. Detect the four die colors (boxes)")
        print("0. Exit")
        choice = input("Choice: ").strip()

        if choice == "0":
            break
        if choice in ("5", "6"):
            image_path = input("Image path (leave blank for default): ").strip()
            image_path = image_path or "cubes.jpg"
            if choice == "5":
                imageCV(image_path)
            else:
                edgeDetectionImage(image_path)
            continue
        if choice not in ("1", "2", "3", "4", "7"):
            print("Invalid choice.")
            continue

        selected = COLOR_RANGES["Red"]
        if choice == "2":
            print("\nChoose a color:")
            for i, name in enumerate(COLOR_MENU, start=1):
                print("{}. {}".format(i, name))
            print("0. Back")
            c = input("Color: ").strip()
            if c == "0":
                continue
            if not c.isdigit() or not 1 <= int(c) <= len(COLOR_MENU):
                print("Invalid color choice.")
                continue
            selected = COLOR_RANGES[COLOR_MENU[int(c) - 1]]

        camera = get_camera()
        while True:
            success, frame = camera.read()
            if not success:
                print("Could not read a frame from the webcam.")
                break

            frame_start = cv.getTickCount()

            if choice in ("1", "4"):
                visualizeYOLO(frame)
            if choice in ("2", "4"):
                mask = color_mask(frame, selected)
                cv.imshow("mask", mask)
            if choice in ("3", "4"):
                edgeDetection(frame)
            if choice in ("4", "7"):
                dets = detect_colors(frame)
                if dets:
                    print(dets)

            ms = (cv.getTickCount() - frame_start) / cv.getTickFrequency() * 1000
            print("Frame processing time: {:.2f} ms".format(ms))

            if cv.waitKey(1) & 0xFF == ord("q"):
                break
        cv.destroyAllWindows()

    if _camera is not None:
        _camera.release()


if __name__ == "__main__":
    main()