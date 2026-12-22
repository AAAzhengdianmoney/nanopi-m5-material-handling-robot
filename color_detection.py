#!/usr/bin/env python3
"""HSV颜色识别 + 目标检测 — 运行在 NanoPi M5"""
import cv2
import numpy as np
import time

DEVICE = "/dev/video-camera1"
W, H = 1280, 720

# 颜色 HSV 范围 (V3方案书定义)
COLOR_RANGES = {
    "RED":   (np.array([0, 120, 70]),   np.array([10, 255, 255])),
    "RED2":  (np.array([170, 120, 70]), np.array([180, 255, 255])),
    "GREEN": (np.array([40, 60, 70]),   np.array([80, 255, 255])),
    "BLUE":  (np.array([100, 80, 70]),  np.array([140, 255, 255])),
    "YELLOW":(np.array([20, 100, 100]), np.array([40, 255, 255])),
}

def open_camera():
    pipeline = f"v4l2src device={DEVICE} ! video/x-raw,format=NV12,width={W},height={H},framerate=30/1 ! videoconvert ! appsink"
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {DEVICE}")
    for _ in range(10):
        cap.read()
    return cap

def detect_objects(frame, target_color):
    blurred = cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    if target_color == "RED":
        mask1 = cv2.inRange(hsv, *COLOR_RANGES["RED"])
        mask2 = cv2.inRange(hsv, *COLOR_RANGES["RED2"])
        mask = cv2.bitwise_or(mask1, mask2)
    else:
        mask = cv2.inRange(hsv, *COLOR_RANGES[target_color])

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    results = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 500:
            continue
        M = cv2.moments(cnt)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            results.append({"cx": cx, "cy": cy, "area": int(area)})
    return results, mask

def draw_results(frame, objects, mask, target_color, fps):
    # 画掩码
    mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    display = np.hstack([frame, mask_bgr])
    display = cv2.resize(display, (W, H))

    # 画目标
    colors = {"RED": (0, 0, 255), "GREEN": (0, 255, 0),
              "BLUE": (255, 0, 0), "YELLOW": (0, 255, 255)}
    col = colors.get(target_color, (255, 255, 255))

    for obj in objects[:10]:
        cv2.circle(display, (obj["cx"], obj["cy"]), obj["area"]//100 + 10, col, 2)
        cv2.circle(display, (obj["cx"], obj["cy"]), 3, col, -1)

    # FPS
    cv2.putText(display, f"FPS: {fps:.0f}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    # 检测到的目标数
    cv2.putText(display, f"Targets: {len(objects)}", (10, 65),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    # 当前检测颜色
    cv2.putText(display, f"Color: {target_color}", (10, 100),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
    return display

def main():
    print("Opening camera...")
    cap = open_camera()
    print("Camera ready. 1280x720@30fps")
    print("Press Q to quit, 1-4 to switch color, SPACE for all")
    print("1=RED  2=GREEN  3=BLUE  4=YELLOW  SPACE=ALL")

    target = "RED"
    fps = 0
    t0 = time.time()
    fc = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        fc += 1
        if fc % 10 == 0:
            t1 = time.time()
            fps = 10 / (t1 - t0)
            t0 = t1

        if target == "ALL":
            display = frame.copy()
            for color in ["RED", "GREEN", "BLUE", "YELLOW"]:
                objs, mask = detect_objects(frame, color)
                col_map = {"RED": (0,0,255), "GREEN": (0,255,0), "BLUE": (255,0,0), "YELLOW": (0,255,255)}
                for obj in objs[:5]:
                    cv2.circle(display, (obj["cx"], obj["cy"]), 15, col_map[color], 2)
            cv2.putText(display, f"ALL COLORS | FPS:{fps:.0f}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        else:
            objs, mask = detect_objects(frame, target)
            display = draw_results(frame, objs, mask, target, fps)

        cv2.imshow("NanoPi M5 - Color Detection", display)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("1"):
            target = "RED"
        elif key == ord("2"):
            target = "GREEN"
        elif key == ord("3"):
            target = "BLUE"
        elif key == ord("4"):
            target = "YELLOW"
        elif key == ord(" "):
            target = "ALL"

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
