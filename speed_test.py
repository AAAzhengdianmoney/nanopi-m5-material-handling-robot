import cv2, time, numpy as np

pipe = "v4l2src device=/dev/video-camera1 ! video/x-raw,format=NV12,width=320,height=240 ! videoconvert ! appsink"
cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
for i in range(10): cap.read()

# Raw capture
t0 = time.time()
for i in range(60): cap.read()
raw_fps = 60 / (time.time() - t0)
print(f"Raw 320x240: {int(raw_fps)}fps")

# Detection speed
ret, f = cap.read()
t0 = time.time()
for i in range(15):
    h = cv2.cvtColor(cv2.GaussianBlur(f, (3,3), 0), cv2.COLOR_BGR2HSV)
    m1 = cv2.inRange(h, np.array([0,120,70]), np.array([10,255,255]))
    m2 = cv2.inRange(h, np.array([170,120,70]), np.array([180,255,255]))
    m = cv2.bitwise_or(m1, m2)
    k = np.ones((3,3), np.uint8)
    cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
det_fps = 15 / (time.time() - t0)
print(f"Detection (1 color): {int(det_fps)}fps")
print(f"4 colors estimate: {int(det_fps/4)}fps")

cap.release()
