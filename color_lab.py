#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LAB 颜色命名 + 每场标定。

运行时颜色来自 NPU YOLO 的框；本模块只负责把框内的颜色"命名"成 6 类之一
（YOLO 管"框在哪"，本模块管"框是什么颜色"）。

为什么用 LAB 而不是 HSV 阈值：场地换了 → 照明色温和物料本身颜色都会偏。
本仓库数据实测(见 color_shift_experiment.py)：最恶劣的"冷光+材料色偏"下，
HSV 阈值 69% → **LAB 最近原型 88%**；1 号难点浅蓝，HSV 因靠 S/V 分而 0%，LAB 96%。

每场标定：到场后对着本场实物各采几帧(yolo 框内中值色)，用**本场真实颜色**重建原型，
写入 json；之后分类不再依赖实验室取的颜色。不做任何光照/材料假设。
"""
from __future__ import annotations
import json
import os
import numpy as np

CLASSES = ["black", "blue", "green", "light_blue", "red", "yellow"]

# 默认原型 = 实验室颜色集(yolo_color6)每类 (L*,a*,b*) 中值（OpenCV LAB 尺度）
DEFAULT_PROTOS = {
    "black":      (44.0,    0.0,   0.0),
    "blue":       (88.0,    9.0, -38.0),
    "green":      (151.0, -56.0,  40.0),
    "light_blue": (134.0,  -9.0, -15.0),
    "red":        (90.0,   55.0,  29.0),
    "yellow":     (152.0,   0.5,  51.0),
}

CALIB_PATH = os.environ.get("COLOR_CALIB", "/home/pi/.color_calib.json")


def measure_lab(frame, box):
    """框内中值像素的 LAB，返回 np.array([L*, a*, b*])：
    L* 用 OpenCV 原始 0..255；a*/b* 已减去 128（居中，与 DEFAULT_PROTOS 一致）。"""
    import cv2
    x1, y1, x2, y2 = (int(v) for v in box)
    x1 = max(0, x1); y1 = max(0, y1)
    x2 = min(frame.shape[1], x2); y2 = min(frame.shape[0], y2)
    if x2 - x1 < 3 or y2 - y1 < 3:
        return None
    roi = frame[y1:y2, x1:x2].reshape(-1, 3)
    bgr = np.median(roi, axis=0).astype(np.uint8).reshape(1, 1, 3)
    L, a, b = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[0, 0].astype(np.float64)
    return np.array([L, a - 128.0, b - 128.0])


def load_protos(path=CALIB_PATH):
    """读标定原型；文件里的类覆盖默认，缺的用默认。返回 {name:(L,a,b)}。

    优先级：默认 < VisionLab 部署的 vision_params.json（color_lab 实例）
            < 本场标定文件 path。
    """
    out = dict(DEFAULT_PROTOS)
    try:  # 1) VisionLab 统一参数（可选，缺失则跳过）
        import vision_params
        inst = vision_params.find("color_lab")
        protos = (inst or {}).get("params", {}).get("protos")
        if isinstance(protos, dict):
            for k, v in protos.items():
                if k in CLASSES and len(v) == 3:
                    out[k] = tuple(float(x) for x in v)
    except Exception:
        pass
    try:  # 2) 本场标定（最高优先级）
        with open(path) as f:
            d = json.load(f)
        for k, v in d.items():
            if k in CLASSES and len(v) == 3:
                out[k] = tuple(float(x) for x in v)
    except Exception:
        pass
    return out


def save_protos(protos, path=CALIB_PATH):
    with open(path, "w") as f:
        json.dump({k: [round(float(x), 1) for x in v] for k, v in protos.items()},
                  f, indent=2, ensure_ascii=False)


def build_protos(samples):
    """samples={name:[lab,...]} → (每类中值原型, 缺样本的类名列表)。"""
    protos, missing = {}, []
    for c in CLASSES:
        arr = samples.get(c) or []
        if not arr:
            missing.append(c)
            continue
        protos[c] = tuple(np.median(np.array(arr), axis=0))
    return protos, missing


class ColorName:
    """按 LAB 最近原型给框命名。线程安全（只读 protos）。"""

    def __init__(self, path=CALIB_PATH):
        self.path = path
        self.protos = load_protos(path)

    def reload(self):
        self.protos = load_protos(self.path)

    def classify(self, labv):
        if labv is None:
            return None
        best, bestd = None, 1e18
        for name, p in self.protos.items():
            d = (labv[0] - p[0]) ** 2 + (labv[1] - p[1]) ** 2 + (labv[2] - p[2]) ** 2
            if d < bestd:
                bestd, best = d, name
        return best

    def name_box(self, frame, box):
        return self.classify(measure_lab(frame, box))


if __name__ == "__main__":
    import sys
    c = ColorName()
    print("当前原型:")
    for k, v in c.protos.items():
        print(f"  {k:<11} L*={v[0]:5.0f}  a*={v[1]:6.1f}  b*={v[2]:6.1f}")
    print(f"来源: {CALIB_PATH}"
          + ("（存在=已现场标定）" if os.path.exists(CALIB_PATH) else "（默认=实验室色）"))
