# -*- coding: utf-8 -*-
"""MJPEG 取流客户端：后台线程解码最新帧，断流自动重连。"""
from __future__ import annotations

import threading
import time

import cv2

RECONNECT_DELAY = 1.5   # 秒
STALL_RECONNECT = 3.0   # 秒无帧视为断流


class StreamClient:
    def __init__(self, url: str):
        self.url = url
        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.status = "未连接"
        self.fps = 0.0

    # ---- 生命周期 ----
    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3)
        self.status = "未连接"
        self.fps = 0.0

    # ---- 读取 ----
    def latest(self):
        with self._lock:
            return self._frame, self._seq

    # ---- 后台循环 ----
    def _run(self):
        while not self._stop.is_set():
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                self.status = "重连中"
                self._stop.wait(RECONNECT_DELAY)
                continue
            self.status = "已连接"
            t0, n = time.time(), 0
            last_ok = time.time()
            while not self._stop.is_set():
                ok, fr = cap.read()
                if not ok:
                    break
                with self._lock:
                    self._frame = fr
                    self._seq += 1
                last_ok = time.time()
                n += 1
                if last_ok - t0 >= 1.0:
                    self.fps, t0, n = n / (last_ok - t0), last_ok, 0
                if time.time() - last_ok > STALL_RECONNECT:
                    break
            cap.release()
            self.status = "重连中"
            self._stop.wait(RECONNECT_DELAY)
