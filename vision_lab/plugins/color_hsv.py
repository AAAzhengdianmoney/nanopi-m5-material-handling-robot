# -*- coding: utf-8 -*-
"""HSV 阈值颜色分割插件（通用：任意颜色，用单组阈值描述）。"""
from __future__ import annotations

import cv2
import numpy as np

from ..core.params import Detection, ParamSpec
from .base import DetectorPlugin, register


class ColorHsvPlugin(DetectorPlugin):
    name = "color_hsv"
    title = "HSV 颜色分割"

    def param_schema(self) -> list[ParamSpec]:
        return [
            ParamSpec("label", "目标名称", "str", "target"),
            ParamSpec("h_min", "H 下限", "int", 15, 0, 180, 1),
            ParamSpec("h_max", "H 上限", "int", 35, 0, 180, 1),
            ParamSpec("s_min", "S 下限", "int", 80, 0, 255, 1),
            ParamSpec("v_min", "V 下限", "int", 80, 0, 255, 1),
            ParamSpec("min_area", "最小面积 (px²)", "int", 400, 10, 50000, 10),
        ]

    def detect(self, frame: np.ndarray, params: dict) -> list[Detection]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lo = np.array([int(params.get("h_min", 15)),
                       int(params.get("s_min", 80)),
                       int(params.get("v_min", 80))], np.uint8)
        hi = np.array([int(params.get("h_max", 35)), 255, 255], np.uint8)
        mask = cv2.inRange(hsv, lo, hi)
        k = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        label = str(params.get("label", "target")) or "target"
        min_area = int(params.get("min_area", 400))
        out: list[Detection] = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            out.append(Detection(label, min(1.0, area / (min_area * 4)),
                                 (x, y, x + w, y + h),
                                 {"area": int(area)}))
        return out


register(ColorHsvPlugin())
