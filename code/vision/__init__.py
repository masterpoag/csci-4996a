"""
Dice vision for the AVC vehicles. Import from code/, e.g. `from vision.pipeline import Vision`.

    pipeline.py       Vision: runs the whole vision step on a frame (use this from navigation)
    geometry.py       distance and angle to a die; locate_die() works on its own
    detector.py       finds the dice (YOLO model or color masks)
    filters.py        shape and color checks on each detection
    tracker.py        follows dice between frames and picks the target
    camera.py         RealSense, webcam or video file
    demo.py           live demo with the boxes drawn
    vision_config.py  reads config/vision.yaml
"""
