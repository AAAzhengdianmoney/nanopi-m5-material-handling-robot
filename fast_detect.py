#!/usr/bin/env python3
"""低延迟 MJPEG 流服务器 - 用 socket 替换 BaseHTTPRequestHandler"""
import signal, cv2, numpy as np, threading, time, socket

signal.signal(signal.SIGPIPE, signal.SIG_DFL)

DEV = "/dev/video-camera1"
W, H = 480, 360
JPEG_Q = 40
DETECT_N = 2

R_LO = np.array([0, 120, 70]); R_HI = np.array([10, 255, 255])
R2_LO = np.array([170, 120, 70]); R2_HI = np.array([180, 255, 255])
G_LO = np.array([40, 60, 70]); G_HI = np.array([80, 255, 255])
B_LO = np.array([100, 80, 70]); B_HI = np.array([140, 255, 255])
Y_LO = np.array([20, 100, 100]); Y_HI = np.array([40, 255, 255])
K3 = np.ones((3, 3), np.uint8)
CL = {"RED": (0,0,255), "GREEN": (0,255,0), "BLUE": (255,0,0), "YELLOW": (0,255,255)}

FRAME = None
FPS = 0
TARGET = "ALL"
LOCK = threading.Lock()
CACHE = {}

def detect(frame, target):
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (3,3), 0), cv2.COLOR_BGR2HSV)
    if target == "RED":
        mask = cv2.bitwise_or(
            cv2.inRange(hsv, R_LO, R_HI),
            cv2.inRange(hsv, R2_LO, R2_HI))
    elif target == "GREEN": mask = cv2.inRange(hsv, G_LO, G_HI)
    elif target == "BLUE":  mask = cv2.inRange(hsv, B_LO, B_HI)
    else: mask = cv2.inRange(hsv, Y_LO, Y_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, K3)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, K3)
    cts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    res = []
    for ct in cts:
        a = cv2.contourArea(ct)
        if a < 50: continue
        M = cv2.moments(ct)
        if M["m00"] != 0:
            res.append({"x": int(M["m10"]/M["m00"]), "y": int(M["m01"]/M["m00"]), "a": int(a)})
    return res

def cam():
    global FRAME, FPS, CACHE
    pipe = f"v4l2src device={DEV} ! video/x-raw,format=NV12,width={W},height={H} ! videoconvert ! appsink"
    cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print("CAM FAIL")
        return
    print(f"Cam {W}x{H} Q{JPEG_Q}")
    t0, fc = time.time(), 0
    while True:
        ret, frame = cap.read()
        if not ret: continue
        fc += 1
        if fc % 20 == 0:
            t1 = time.time()
            FPS = 20 / (t1 - t0)
            t0 = t1
        vis = frame.copy()
        if fc % DETECT_N == 1:
            if TARGET == "ALL":
                for c in ["RED", "GREEN", "BLUE", "YELLOW"]:
                    CACHE[c] = detect(frame, c)
            else:
                CACHE[TARGET] = detect(frame, TARGET)
        if TARGET == "ALL":
            total = 0
            for c in ["RED", "GREEN", "BLUE", "YELLOW"]:
                for o in CACHE.get(c, [])[:5]:
                    r = max(o["a"]//80+8, 8)
                    cv2.circle(vis, (o["x"], o["y"]), r, CL[c], 2)
                    cv2.circle(vis, (o["x"], o["y"]), 2, CL[c], -1)
                    total += 1
            cv2.putText(vis, f"ALL {int(FPS)}fps {total}obj", (10, 22),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        else:
            objs = CACHE.get(TARGET, [])
            for o in objs[:10]:
                r = max(o["a"]//80+8, 8)
                cv2.circle(vis, (o["x"], o["y"]), r, CL[TARGET], 2)
                cv2.circle(vis, (o["x"], o["y"]), 2, CL[TARGET], -1)
            cv2.putText(vis, f"{TARGET} {int(FPS)}fps {len(objs)}obj", (10, 22),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, CL[TARGET], 2)
        _, jpeg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
        with LOCK:
            FRAME = jpeg.tobytes()

HTML = """\
HTTP/1.1 200 OK\r
Content-Type: text/html; charset=utf-8\r
Content-Length: {}\r
\r
{}
"""

PAGE = """<html><head><title>NanoPi M5</title><meta charset=utf-8>
<style>body{{margin:0;background:#111;text-align:center}}
img{{max-width:100vw;max-height:85vh}}
nav{{position:fixed;bottom:0;left:0;right:0;padding:8px;display:flex;gap:6px;justify-content:center;background:rgba(0,0,0,.6)}}
button{{font-size:15px;padding:8px 16px;border:none;border-radius:6px;cursor:pointer;color:#fff;font-weight:bold}}
</style></head><body><img src=/stream><nav>
<button style=background:#c00 onclick="s('RED')">RED</button>
<button style=background:#0a0 onclick="s('GREEN')">GREEN</button>
<button style=background:#06c onclick="s('BLUE')">BLUE</button>
<button style=background:#cc0;color:#000 onclick="s('YELLOW')">YELLOW</button>
<button style=background:#555 onclick="s('ALL')">ALL</button>
</nav><script>function s(c){{fetch('/set?c='+c).then(function(){{location.reload()}})}}</script></body></html>"""

STREAM_HEADER = b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
STREAM_TAIL = b"\r\n\r\n"

def handle_client(conn, addr):
    """Handle one HTTP connection"""
    global TARGET
    try:
        request = b""
        while b"\r\n\r\n" not in request:
            request += conn.recv(4096)
        req_line = request.split(b"\r\n")[0].decode()

        if req_line.startswith("GET / "):
            # HTML page
            body = PAGE.encode()
            resp = f"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: {len(body)}\r\nConnection: close\r\n\r\n".encode()
            conn.sendall(resp + body)
        elif req_line.startswith("GET /set"):
            color = req_line.split("c=")[-1].split(" ")[0]
            if color in ("RED", "GREEN", "BLUE", "YELLOW", "ALL"):
                TARGET = color
            resp = b"HTTP/1.1 302 Found\r\nLocation: /\r\nConnection: close\r\n\r\n"
            conn.sendall(resp)
        elif req_line.startswith("GET /stream"):
            # MJPEG stream - direct socket loop, no HTTP overhead
            try:
                conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nConnection: close\r\n\r\n")
                last = None
                while True:
                    with LOCK:
                        d = FRAME
                    if d and d is not last:
                        last = d
                        buf = bytearray()
                        buf += b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        buf += str(len(d)).encode()
                        buf += b"\r\n\r\n"
                        buf += d
                        buf += b"\r\n"
                        conn.sendall(buf)
                    time.sleep(0.003)
            except:
                pass
    except:
        pass
    finally:
        conn.close()

def http_server():
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 8090))
    sock.listen(5)
    sock.settimeout(1.0)
    print("HTTP on :8090 (socket)")
    while True:
        try:
            conn, addr = sock.accept()
            threading.Thread(target=handle_client, args=(conn, addr), daemon=True).start()
        except socket.timeout:
            continue

if __name__ == "__main__":
    threading.Thread(target=cam, daemon=True).start()
    time.sleep(2)
    http_server()
