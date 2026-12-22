# -*- coding: utf-8 -*-
"""推理线程：取最新帧 → 跑启用的检测器 → 画框 → 提供带标注画面。"""
from __future__ import annotations

import threading
import time

import cv2
import numpy as np

from ..core.params import Detection, Project
from ..plugins.base import DetectorPlugin

# 类别配色（BGR），按出现顺序循环
_PALETTE = [
    (0, 229, 255),   # 青
    (0, 138, 255),   # 橙
    (77, 77, 255),   # 红
    (34, 197, 94),   # 绿
    (255, 138, 255), # 紫
    (255, 230, 0),   # 黄
]


class InferenceWorker(threading.Thread):
    def __init__(self, client, project: Project,
                 plugins: dict[str, DetectorPlugin]):
        super().__init__(daemon=True)
        self.client = client
        self.project = project
        self.plugins = plugins
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.out_frame = None
        self.raw_frame = None
        self.out_seq = -1
        self.dets: list[Detection] = []
        self.infer_ms = 0.0
        self.error = ""
        self._colors: dict[str, tuple[int, int, int]] = {}

    def stop(self):
        self._stop.set()

    # ---- 绘制 ----
    def _color(self, label: str):
        if label not in self._colors:
            self._colors[label] = _PALETTE[len(self._colors) % len(_PALETTE)]
        return self._colors[label]

    def _draw(self, frame: np.ndarray, dets: list[Detection]) -> np.ndarray:
        vis = frame.copy()
        for d in dets:
            x1, y1, x2, y2 = (int(v) for v in d.box)
            c = self._color(d.label)
            cv2.rectangle(vis, (x1, y1), (x2, y2), c, 2)
            text = f"{d.label} {d.score:.2f}"
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX,
                                          0.5, 1)
            ty = max(y1 - 4, th + 4)
            cv2.rectangle(vis, (x1, ty - th - 4), (x1 + tw + 6, ty), c, -1)
            cv2.putText(vis, text, (x1 + 3, ty - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (16, 18, 24), 1,
                        cv2.LINE_AA)
        return vis

    # ---- 主循环 ----
    def run(self):
        last = -1
        while not self._stop.is_set():
            frame, seq = self.client.latest()
            if frame is None or seq == last:
                time.sleep(0.02)
                continue
            last = seq
            t0 = time.perf_counter()
            dets: list[Detection] = []
            err = ""
            for inst in self.project.instances:
                if not inst.enabled:
                    continue
                plugin = self.plugins.get(inst.type)
                if plugin is None:
                    continue
                try:
                    dets.extend(plugin.detect(frame, dict(inst.params)))
                except Exception as e:  # noqa: BLE001 单实例失败不影响其他
                    err = f"{inst.id}: {e}"
            ms = (time.perf_counter() - t0) * 1000
            vis = self._draw(frame, dets)
            with self._lock:
                self.out_frame, self.out_seq = vis, seq
                self.raw_frame = frame
                self.dets, self.infer_ms, self.error = dets, ms, err

    def latest(self):
        with self._lock:
            return self.out_frame, self.out_seq, self.dets, self.infer_ms

    def latest_raw(self):
        """原图 + 最近一次检测结果（采集用）。"""
        with self._lock:
            return self.raw_frame, self.out_seq, list(self.dets)
