#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VisionLab MJPEG 推流服务（板端，无检测）。

- 相机优先 V4L2，失败回落 GStreamer；两者都失败且指定 --pattern 时输出测试图案
- 只负责取帧+编码 JPEG+推流，端口 8091
- 运行于 npu_env（cv2 4.10）

用法:
  /home/pi/npu_env/bin/python vision_stream.py --width 1280 --height 720 \
      --quality 75 --fps 30 [--pattern] [--port 8091]
"""
from __future__ import annotations

import argparse
import math
import socket
import threading
import time

import cv2
import numpy as np

BOUNDARY = b"--frame\r\n"


# ---------------- 帧源 ----------------
class CameraSource:
    def __init__(self, dev, w, h):
        self.cap = None
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # 低延迟：只保留 1 帧缓冲
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            ok, _ = cap.read()
            if ok:
                self.cap = cap
            else:
                cap.release()
        if self.cap is None:
            pipe = (f"v4l2src device={dev} ! "
                    f"video/x-raw,format=NV12,width={w},height={h},framerate=30/1 ! "
                    f"videoconvert ! appsink max-buffers=1 drop=true")
            cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
            if cap.isOpened():
                ok, _ = cap.read()
                if ok:
                    self.cap = cap
                else:
                    cap.release()
        if self.cap is None:
            raise RuntimeError("camera open failed (V4L2 & GStreamer)")

    def read(self):
        ok, fr = self.cap.read()
        return fr if ok else None


class PatternSource:
    """测试图案：移动色块 + 时间，用于无相机时验证链路。"""

    def __init__(self, w, h):
        self.w, self.h = w, h

    def read(self):
        t = time.time()
        img = np.zeros((self.h, self.w, 3), np.uint8)
        img[:] = (24, 28, 36)
        x = int((self.w - 120) * (0.5 + 0.5 * math.sin(t * 0.8)))
        cv2.rectangle(img, (x, self.h // 2 - 60), (x + 120, self.h // 2 + 60),
                      (0, 160, 255), -1)
        cv2.putText(img, "VisionLab test pattern", (16, 36),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (220, 220, 220), 2)
        cv2.putText(img, time.strftime("%H:%M:%S"), (16, 74),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 229, 255), 2)
        return img


# ---------------- 共享状态 ----------------
class State:
    def __init__(self, source: str = "camera"):
        self.cond = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.fps = 0.0
        self.running = True
        self.source = source

    def publish(self, jpeg):
        with self.cond:
            self.jpeg = jpeg
            self.seq += 1
            self.cond.notify_all()

    def wait(self, last_seq, timeout=2.0):
        with self.cond:
            self.cond.wait_for(
                lambda: self.seq != last_seq or not self.running, timeout)
            return self.seq, self.jpeg


# ---------------- 线程 ----------------
def producer(src, state, quality, fps):
    interval = 1.0 / fps if fps > 0 else 0.0
    t0, n, fps_est = time.time(), 0, 0.0
    while state.running:
        t_start = time.time()
        fr = src.read()
        if fr is None:
            time.sleep(0.02)
            continue
        ok, enc = cv2.imencode(".jpg", fr,
                               [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok:
            state.publish(enc.tobytes())
            n += 1
            el = time.time() - t0
            if el >= 1.0:
                fps_est, t0, n = n / el, time.time(), 0
                state.fps = fps_est
        wait = interval - (time.time() - t_start)
        if wait > 0:
            time.sleep(wait)


def client_thread(conn, state):
    try:
        conn.settimeout(10)
        req = conn.recv(1024).decode(errors="replace")
        path = req.split(" ")[1] if " " in req else "/"
        if path.startswith("/health"):
            body = (f'{{"ok":true,"fps":{state.fps:.1f},'
                    f'"seq":{state.seq},"source":"{state.source}"}}'
                    .encode())
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
                         + f"Content-Length: {len(body)}\r\n\r\n".encode() + body)
            return
        conn.sendall(b"HTTP/1.1 200 OK\r\n"
                     b"Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                     b"Cache-Control: no-cache\r\n"
                     b"Connection: close\r\n\r\n")
        conn.settimeout(5)
        last = -1
        while state.running:
            seq, jpeg = state.wait(last)
            if jpeg is None or seq == last:
                continue
            last = seq
            header = (b"--frame\r\nContent-Type: image/jpeg\r\n"
                      + f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
            conn.sendall(header + jpeg + b"\r\n")
    except OSError:
        pass
    finally:
        try:
            conn.close()
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dev", default="/dev/video-camera1")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--quality", type=int, default=75)
    ap.add_argument("--fps", type=float, default=30)
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--pattern", action="store_true",
                    help="相机不可用时用测试图案代替")
    ap.add_argument("--pattern-fallback", action="store_true",
                    help="相机打不开时自动退到测试图案（相机维修期间用）")
    args = ap.parse_args()

    try:
        src = CameraSource(args.dev, args.width, args.height)
        source = "camera"
        print(f"[stream] camera {args.dev} {args.width}x{args.height}", flush=True)
    except RuntimeError as e:
        if not (args.pattern or args.pattern_fallback):
            print(f"[stream] 相机打开失败: {e}（可加 --pattern 测试链路）",
                  flush=True)
            return 1
        src = PatternSource(args.width, args.height)
        source = "pattern"
        print(f"[stream] 相机不可用（{e}），使用测试图案", flush=True)

    state = State(source)
    threading.Thread(target=producer, daemon=True,
                     args=(src, state, args.quality, args.fps)).start()

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.port))
    srv.listen(8)
    print(f"[stream] http://0.0.0.0:{args.port}/stream", flush=True)
    try:
        while True:
            conn, _ = srv.accept()
            threading.Thread(target=client_thread, daemon=True,
                             args=(conn, state)).start()
    except KeyboardInterrupt:
        state.running = False
        srv.close()


if __name__ == "__main__":
    raise SystemExit(main() or 0)
