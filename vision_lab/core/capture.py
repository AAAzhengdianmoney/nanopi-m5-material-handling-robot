# -*- coding: utf-8 -*-
"""采集：当前帧 + 自动预标注 → LabelMe 格式（兼容 dataset_builder.py）。

目录结构：<root>/<类别名>/<stem>.jpg + <stem>.json
同一帧有多个类别时，每个类别目录各存一份（图像复制），json 保留全部框。
"""
from __future__ import annotations

import json
import os
import time

import cv2
import numpy as np

from ..core.params import Detection


class CaptureWriter:
    def __init__(self, root: str):
        self.root = root
        self.count = 0
        self._seq = 0

    def save(self, frame: np.ndarray, detections: list[Detection]) -> list[str]:
        self._seq += 1
        stem = time.strftime("%Y%m%d_%H%M%S") + f"_{self._seq:04d}"
        ok, enc = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
        if not ok:
            return []
        data = enc.tobytes()

        shapes = []
        for d in detections:
            x1, y1, x2, y2 = (float(v) for v in d.box)
            shapes.append({
                "label": d.label,
                "points": [[x1, y1], [x2, y2]],
                "group_id": None,
                "shape_type": "rectangle",
                "flags": {},
            })
        labels = sorted({d.label for d in detections})
        h, w = frame.shape[:2]
        json_doc = {
            "version": "5.0.1",
            "flags": {},
            "shapes": shapes,
            "imagePath": stem + ".jpg",
            "imageData": None,
            "imageHeight": int(h),
            "imageWidth": int(w),
        }

        paths: list[str] = []
        if not labels:   # 无检测：只存图（不进类别目录，dataset_builder 会忽略）
            folder = os.path.join(self.root, "_raw")
            os.makedirs(folder, exist_ok=True)
            p = os.path.join(folder, stem + ".jpg")
            with open(p, "wb") as f:
                f.write(data)
            self.count += 1
            return [p]

        for label in labels:
            folder = os.path.join(self.root, label)
            os.makedirs(folder, exist_ok=True)
            p = os.path.join(folder, stem + ".jpg")
            with open(p, "wb") as f:
                f.write(data)
            with open(os.path.join(folder, stem + ".json"), "w",
                      encoding="utf-8") as f:
                json.dump(json_doc, f, ensure_ascii=False, indent=2)
            paths.append(p)
        self.count += 1
        return paths
