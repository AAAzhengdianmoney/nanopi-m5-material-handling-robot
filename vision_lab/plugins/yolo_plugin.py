# -*- coding: utf-8 -*-
"""YOLO 检测插件（Ultralytics，GPU）。"""
from __future__ import annotations

import os

import numpy as np

from ..core.params import Detection, ParamSpec
from .base import DetectorPlugin, register

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_DEFAULT_MODEL = os.path.join(_ROOT, "runs", "material_color6", "weights", "best.pt")


class YoloPlugin(DetectorPlugin):
    name = "yolo"
    title = "YOLO 检测"

    def __init__(self):
        self._model = None
        self._path = None
        self._names = {}

    def param_schema(self) -> list[ParamSpec]:
        return [
            ParamSpec("model", "模型 (.pt)", "str", _DEFAULT_MODEL,
                      hint="Ultralytics 模型路径"),
            ParamSpec("conf", "置信度", "float", 0.25, 0.01, 0.99, 0.01),
            ParamSpec("iou", "IoU", "float", 0.45, 0.10, 0.95, 0.01),
            ParamSpec("class_filter", "类别过滤 (逗号分隔，空=全部)", "str", ""),
            ParamSpec("max_dets", "最多框数", "int", 30, 1, 200, 1),
        ]

    def _ensure_model(self, path: str):
        if path == self._path and self._model is not None:
            return self._model
        from ultralytics import YOLO
        self._model = YOLO(path)
        self._names = self._model.names
        self._path = path
        return self._model

    def detect(self, frame: np.ndarray, params: dict) -> list[Detection]:
        path = str(params.get("model", "")).strip()
        if not path or not os.path.exists(path):
            return []
        model = self._ensure_model(path)
        res = model.predict(
            frame,
            conf=float(params.get("conf", 0.25)),
            iou=float(params.get("iou", 0.45)),
            verbose=False,
            device=0,
        )[0]
        allow = {s.strip().lower() for s in
                 str(params.get("class_filter", "")).split(",") if s.strip()}
        max_dets = int(params.get("max_dets", 30))
        out: list[Detection] = []
        boxes = res.boxes
        if boxes is None:
            return out
        xyxy = boxes.xyxy.cpu().numpy()
        conf = boxes.conf.cpu().numpy()
        cls = boxes.cls.cpu().numpy().astype(int)
        for i in range(min(len(xyxy), max_dets)):
            label = str(self._names.get(int(cls[i]), cls[i]))
            if allow and label.lower() not in allow:
                continue
            x1, y1, x2, y2 = (float(v) for v in xyxy[i])
            out.append(Detection(label, float(conf[i]), (x1, y1, x2, y2)))
        return out


register(YoloPlugin())
