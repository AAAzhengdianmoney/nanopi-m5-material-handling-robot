# -*- coding: utf-8 -*-
"""LAB 颜色分类插件：像素级最近原型分类（通用原型文件驱动）。"""
from __future__ import annotations

import json

import cv2
import numpy as np

from ..core.params import Detection, ParamSpec
from .base import DetectorPlugin, register


def _load_protos(path: str) -> dict[str, list[float]]:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    if isinstance(data, dict) and "protos" in data:
        data = data["protos"]
    return {str(k): [float(x) for x in v] for k, v in data.items()}


class ColorLabPlugin(DetectorPlugin):
    name = "color_lab"
    title = "LAB 颜色分类"

    def __init__(self):
        self._path = None
        self._names: list[str] = []
        self._proto = None

    def param_schema(self) -> list[ParamSpec]:
        return [
            ParamSpec("protos", "原型文件 (.json)", "str", "",
                      hint='{"red": [L, a-128, b-128], ...}'),
            ParamSpec("max_dist", "最大色距", "float", 30.0, 5.0, 120.0, 1.0),
            ParamSpec("min_area", "最小面积 (px²)", "int", 300, 10, 50000, 10),
            ParamSpec("proc_width", "处理宽度", "int", 640, 320, 1280, 32),
        ]

    def _ensure(self, path: str):
        if path == self._path and self._proto is not None:
            return
        protos = _load_protos(path)
        self._names = list(protos.keys())
        self._proto = np.array([protos[n] for n in self._names], np.float32)
        self._path = path

    def detect(self, frame: np.ndarray, params: dict) -> list[Detection]:
        path = str(params.get("protos", "")).strip()
        if not path:
            return []
        try:
            self._ensure(path)
        except Exception:
            return []
        if self._proto is None or not self._names:
            return []

        h, w = frame.shape[:2]
        pw = max(160, int(params.get("proc_width", 640)))
        pw = min(pw, w)
        ph = int(h * pw / w)
        small = cv2.resize(frame, (pw, ph), interpolation=cv2.INTER_AREA)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).astype(np.float32)
        # OpenCV LAB: L 0..255, a/b 0..255(偏 128) → 与原型定义一致
        lab[..., 1] -= 128.0
        lab[..., 2] -= 128.0

        d = np.linalg.norm(lab[..., None, :] - self._proto[None, None, :],
                           axis=-1)              # H x W x N
        idx = d.argmin(-1)
        dist = d.min(-1)

        thr = float(params.get("max_dist", 30))
        min_area = int(params.get("min_area", 300))
        sx, sy = w / pw, h / ph
        out: list[Detection] = []
        k = np.ones((3, 3), np.uint8)
        for ci, name in enumerate(self._names):
            mask = ((idx == ci) & (dist < thr)).astype(np.uint8) * 255
            if not mask.any():
                continue
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                area = cv2.contourArea(c)
                if area * sx * sy < min_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(c)
                out.append(Detection(name, 1.0,
                                     (x * sx, y * sy,
                                      (x + bw) * sx, (y + bh) * sy)))
        return out


register(ColorLabPlugin())
