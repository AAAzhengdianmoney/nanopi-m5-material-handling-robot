#!/usr/bin/env python3
"""MJPEG streaming server for NanoPi M5 + CAM415"""
import signal, cv2, threading, time, socket
from http.server import HTTPServer, BaseHTTPRequestHandler

signal.signal(signal.SIGPIPE, signal.SIG_DFL)

FRAME = None
LOCK = threading.Lock()

def camera_thread():
    global FRAME
    pipeline = (
        "v4l2src device=/dev/video-camera1 ! "
        "video/x-raw,format=NV12,width=1280,height=720,framerate=30/1 ! "
        "videoconvert ! appsink"
    )
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print("ERROR: Cannot open camera")
        return
    print("Camera OK - 1280x720@30fps")
    while True:
        ret, frame = cap.read()
        if ret:
            _, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            with LOCK:
                FRAME = jpeg.tobytes()
        else:
            time.sleep(0.005)

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-type", "text/html")
            self.end_headers()
            html = (
                '<html><head><title>NanoPi M5 Camera</title></head>'
                '<body style="margin:0;background:#000;text-align:center">'
                '<img src="/stream" style="max-width:100vw;max-height:100vh" />'
                '</body></html>'
            )
            self.wfile.write(html.encode())
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    with LOCK:
                        data = FRAME
                    if data:
                        self.wfile.write(b"--frame\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n\r\n")
                        self.wfile.write(data)
                        self.wfile.write(b"\r\n")
                    time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_response(404)
            self.end_headers()

if __name__ == "__main__":
    threading.Thread(target=camera_thread, daemon=True).start()
    time.sleep(2)
    print("http://0.0.0.0:8090")
    HTTPServer(("0.0.0.0", 8090), Handler).serve_forever()
