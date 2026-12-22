#!/usr/bin/env python3
"""测试实际相机帧率"""
import cv2, time

for w, h in [(640,480),(1280,720),(1920,1080)]:
    pipe = f"v4l2src device=/dev/video-camera1 ! video/x-raw,format=NV12,width={w},height={h},framerate=60/1 ! videoconvert ! appsink"
    cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print(f"{w}x{h}: OPEN FAILED")
        continue
    for _ in range(20): cap.read()
    t0=time.time()
    for _ in range(90): cap.read()
    dt=time.time()-t0
    cap.release()
    print(f"{w}x{h}: {90/dt:.0f} FPS (总延迟{dt*1000/90:.0f}ms/帧)")
