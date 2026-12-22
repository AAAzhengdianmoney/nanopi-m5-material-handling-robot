#!/usr/bin/env python3
"""Camera benchmark for NanoPi M5 / CAM415 (IMX415)"""
import cv2, time

DEVICE = "/dev/video-camera1"

resolutions = [
    ("4K",     3840, 2160, 30),
    ("1080p",  1920, 1080, 30),
    ("1080p60",1920, 1080, 60),
    ("720p",   1280, 720,  60),
    ("480p",   640,  480,  120),
]

for label, w, h, fps in resolutions:
    pipeline = (
        f"v4l2src device={DEVICE} ! "
        f"video/x-raw,format=NV12,width={w},height={h},framerate={fps}/1 ! "
        f"videoconvert ! appsink"
    )
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print(f"{label} ({w}x{h}@{fps}fps): OPEN FAILED")
        continue

    # Warmup
    for _ in range(15):
        cap.read()

    # Measure
    t0 = time.time()
    count = 0
    while time.time() - t0 < 3:
        ret, frame = cap.read()
        if ret:
            count += 1
    dt = time.time() - t0
    cap.release()
    print(f"{label} ({w}x{h}@{fps}fps): {count} frames in {dt:.1f}s = {count/dt:.1f} FPS")

print("Done")
