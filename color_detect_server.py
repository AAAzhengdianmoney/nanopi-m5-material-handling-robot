#!/usr/bin/env python3
"""HSV颜色识别 MJPEG服务器 — 浏览器直接看检测画面"""
import signal, cv2, numpy as np, threading, time
from http.server import HTTPServer, BaseHTTPRequestHandler

signal.signal(signal.SIGPIPE, signal.SIG_DFL)

DEVICE = "/dev/video-camera1"
W, H = 1280, 720

COLOR_RANGES = {
    "RED":   (np.array([0, 120, 70]),   np.array([10, 255, 255])),
    "RED2":  (np.array([170, 120, 70]), np.array([180, 255, 255])),
    "GREEN": (np.array([40, 60, 70]),   np.array([80, 255, 255])),
    "BLUE":  (np.array([100, 80, 70]),  np.array([140, 255, 255])),
    "YELLOW":(np.array([20, 100, 100]), np.array([40, 255, 255])),
}
FRAME = None
LOCK = threading.Lock()
TARGET = "ALL"
FPS = 0

def detect(frame, target):
    blurred = cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    if target == "RED":
        m1 = cv2.inRange(hsv, *COLOR_RANGES["RED"])
        m2 = cv2.inRange(hsv, *COLOR_RANGES["RED2"])
        mask = cv2.bitwise_or(m1, m2)
    else:
        mask = cv2.inRange(hsv, *COLOR_RANGES[target])
    k = np.ones((5,5),np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    results = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 500: continue
        M = cv2.moments(cnt)
        if M["m00"] != 0:
            cx = int(M["m10"]/M["m00"])
            cy = int(M["m01"]/M["m00"])
            results.append({"cx": cx, "cy": cy, "area": int(area)})
    return results

def camera_thread():
    global FRAME, FPS
    pipeline = f"v4l2src device={DEVICE} ! video/x-raw,format=NV12,width={W},height={H},framerate=30/1 ! videoconvert ! appsink"
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print("ERROR: Cannot open camera")
        return
    print("Camera OK — 1280x720@30fps")
    t0 = time.time()
    fc = 0
    while True:
        ret, frame = cap.read()
        if not ret: continue
        fc += 1
        if fc % 15 == 0:
            t1 = time.time()
            FPS = 15 / (t1 - t0)
            t0 = t1

        # Draw detections
        vis = frame.copy()
        colors = {"RED": (0,0,255), "GREEN": (0,255,0), "BLUE": (255,0,0), "YELLOW": (0,255,255), "ALL": (255,255,255)}

        if TARGET == "ALL":
            cv2.putText(vis, f"ALL COLORS | FPS:{FPS:.0f}", (10,30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255,255,255), 2)
            total = 0
            for color in ["RED","GREEN","BLUE","YELLOW"]:
                for obj in detect(frame, color)[:5]:
                    cv2.circle(vis, (obj["cx"],obj["cy"]), 18, colors[color], 2)
                    cv2.circle(vis, (obj["cx"],obj["cy"]), 3, colors[color], -1)
                    total += 1
            cv2.putText(vis, f"Detected: {total}", (10,65),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,0), 2)
        else:
            objs = detect(frame, TARGET)
            cv2.putText(vis, f"{TARGET} | FPS:{FPS:.0f}", (10,30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, colors[TARGET], 2)
            cv2.putText(vis, f"Found: {len(objs)}", (10,65),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,0), 2)
            for obj in objs[:10]:
                cv2.circle(vis, (obj["cx"],obj["cy"]), obj["area"]//100+10, colors[TARGET], 2)
                cv2.circle(vis, (obj["cx"],obj["cy"]), 3, colors[TARGET], -1)

        _, jpeg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 75])
        with LOCK:
            FRAME = jpeg.tobytes()

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        global TARGET
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-type", "text/html")
            self.end_headers()
            html = '''<html><head><title>NanoPi M5 - Color Detection</title>
<meta charset="utf-8">
<style>body{margin:0;background:#111;text-align:center;font-family:Arial}
img{max-width:100vw;max-height:90vh}
.btns{position:fixed;bottom:20px;left:50%;transform:translateX(-50%);z-index:10}
button{font-size:18px;margin:5px;padding:12px 24px;border:none;border-radius:8px;cursor:pointer;color:#fff}
button:hover{opacity:0.8}
</style></head><body>
<img src="/stream" id="cam">
<div class="btns">
<button onclick="setColor('RED')" style="background:#cc0000">RED</button>
<button onclick="setColor('GREEN')" style="background:#00aa00">GREEN</button>
<button onclick="setColor('BLUE')" style="background:#0066cc">BLUE</button>
<button onclick="setColor('YELLOW')" style="background:#cccc00;color:#000">YELLOW</button>
<button onclick="setColor('ALL')" style="background:#555">ALL</button>
</div>
<script>
function setColor(c){fetch("/set?color="+c).then(()=>location.reload())}
</script>
</body></html>'''
            self.wfile.write(html.encode())
        elif self.path.startswith("/set"):
            color = self.path.split("=")[-1]
            if color in ["RED","GREEN","BLUE","YELLOW","ALL"]:
                TARGET = color
            self.send_response(302)
            self.send_header("Location", "/")
            self.end_headers()
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    with LOCK: data = FRAME
                    if data:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                        self.wfile.write(data)
                        self.wfile.write(b"\r\n")
                    time.sleep(0.025)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_response(404); self.end_headers()

if __name__ == "__main__":
    threading.Thread(target=camera_thread, daemon=True).start()
    time.sleep(2)
    print("Detection server: http://0.0.0.0:8090")
    HTTPServer(("0.0.0.0", 8090), Handler).serve_forever()
