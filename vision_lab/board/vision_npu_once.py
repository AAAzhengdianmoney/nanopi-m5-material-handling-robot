#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VisionLab 板端单帧实测：POST /infer（JPEG 正文）→ RKNN 推理 → 返回带框 JPEG。

- 模型: /home/pi/vision/npu/best.rknn（部署时被 VisionLab 更新）
- 类别名: 优先取 vision_params.json 的 classes，否则内置 6 色
- 响应头: X-Infer-Ms / X-Dets
- 自包含实现（不 import npu_detect，避免与现有全屏程序耦合）
"""
from __future__ import annotations

import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

sys.path.insert(0, "/home/pi")
import vision_params  # noqa: E402

MODEL_PATH = "/home/pi/vision/npu/best.rknn"
CLASSES_FALLBACK = ["black", "blue", "green", "light_blue", "red", "yellow"]
COLORS = [(0, 229, 255), (0, 138, 255), (77, 77, 255),
          (34, 197, 94), (255, 138, 255), (255, 230, 0)]

_LOCK = threading.Lock()


# ---------------- YOLO 后处理 ----------------
def nms(boxes, scores, iou_thres):
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        w = np.maximum(0, xx2 - xx1)
        h = np.maximum(0, yy2 - yy1)
        inter = w * h
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-6)
        order = order[np.where(iou <= iou_thres)[0] + 1]
    return keep


def letterbox(img, new_shape=(640, 640), color=(114, 114, 114)):
    shape = img.shape[:2]
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw = (new_shape[1] - new_unpad[0]) // 2
    dh = (new_shape[0] - new_unpad[1]) // 2
    img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    img = cv2.copyMakeBorder(img, dh, dh, dw, dw, cv2.BORDER_CONSTANT,
                             value=color)
    return img, r, (dw, dh)


def postprocess(output, classes, conf_thres=0.35, iou_thres=0.45):
    """向量化版本：先按分数过滤再逐框（不再 8400 行 Python 循环）。"""
    pred = np.transpose(output[0][0], (1, 0))          # (8400, 4+nc)
    cls_scores = pred[:, 4:]
    cls = cls_scores.argmax(1)
    score = cls_scores[np.arange(pred.shape[0]), cls]
    mask = score >= conf_thres
    if not mask.any():
        return []
    xywh = pred[mask, :4]
    sc = score[mask]
    cl = cls[mask]
    boxes = np.empty_like(xywh)
    boxes[:, 0] = xywh[:, 0] - xywh[:, 2] / 2
    boxes[:, 1] = xywh[:, 1] - xywh[:, 3] / 2
    boxes[:, 2] = xywh[:, 0] + xywh[:, 2] / 2
    boxes[:, 3] = xywh[:, 1] + xywh[:, 3] / 2
    keep = nms(boxes, sc, iou_thres)
    out = []
    for i in keep:
        c = int(cl[i])
        name = classes[c] if c < len(classes) else f"cls{c}"
        out.append((name, float(sc[i]), boxes[i]))
    return out


# ---------------- RKNN ----------------
class Engine:
    def __init__(self):
        from rknnlite.api import RKNNLite
        self.rknn = RKNNLite()
        if self.rknn.load_rknn(MODEL_PATH) != 0:
            raise RuntimeError("load_rknn failed")
        if self.rknn.init_runtime(core_mask=RKNNLite.NPU_CORE_0) != 0:
            raise RuntimeError("init_runtime failed")
        self.classes = vision_params.classes() or CLASSES_FALLBACK

    def infer(self, frame, conf=0.35, iou=0.45, draw=True):
        """返回 (vis|None, dets[{label,score,box[x1,y1,x2,y2]}] 原图坐标)。"""
        img, ratio, (dw, dh) = letterbox(frame, (640, 640))
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        with _LOCK:
            outputs = self.rknn.inference(inputs=[rgb[None, ...]],
                                          data_format="nhwc")
        raw = postprocess(outputs, self.classes, conf, iou)
        h, w = frame.shape[:2]
        dets = []
        for name, score, box in raw:
            x1 = max(0, int((box[0] - dw) / ratio))
            y1 = max(0, int((box[1] - dh) / ratio))
            x2 = min(w, int((box[2] - dw) / ratio))
            y2 = min(h, int((box[3] - dh) / ratio))
            dets.append({"label": name, "score": round(float(score), 4),
                         "box": [x1, y1, x2, y2]})
        vis = None
        if draw:
            vis = frame.copy()
            for d in dets:
                idx = (self.classes.index(d["label"])
                       if d["label"] in self.classes else 0)
                color = COLORS[idx % len(COLORS)]
                x1, y1, x2, y2 = d["box"]
                cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
                cv2.putText(vis, f"{d['label']} {d['score']:.2f}",
                            (x1, max(y1 - 6, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        return vis, dets


_ENGINE: Engine | None = None


class Handler(BaseHTTPRequestHandler):
    def _json(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/health"):
            self._json(200, {
                "ok": _ENGINE is not None,
                "model": MODEL_PATH,
                "classes": _ENGINE.classes if _ENGINE else [],
            })
        else:
            self._json(404, {"error": "not found"})

    def do_POST(self):
        if not self.path.startswith("/infer"):
            self._json(404, {"error": "not found"})
            return
        if _ENGINE is None:
            self._json(503, {"error": "engine not ready"})
            return
        n = int(self.headers.get("Content-Length", 0))
        if n <= 0:
            self._json(400, {"error": "empty body"})
            return
        buf = self.rfile.read(n)
        img = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            self._json(400, {"error": "bad jpeg"})
            return
        qs = parse_qs(urlparse(self.path).query)
        conf = float(qs.get("conf", ["0.35"])[0])
        iou = float(qs.get("iou", ["0.45"])[0])
        t0 = time.time()
        want_json = self.path.startswith("/infer_json")
        vis, dets = _ENGINE.infer(img, conf, iou, draw=not want_json)
        if want_json:
            ms = (time.time() - t0) * 1000
            self._json(200, {"ms": round(ms, 1), "dets": dets})
            return
        ms = (time.time() - t0) * 1000
        ok, enc = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            self._json(500, {"error": "encode failed"})
            return
        body = enc.tobytes()
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("X-Infer-Ms", f"{ms:.1f}")
        self.send_header("X-Dets", str(len(dets)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def main():
    global _ENGINE
    print("[npu_once] loading model…", flush=True)
    _ENGINE = Engine()
    print(f"[npu_once] ready, classes={_ENGINE.classes}", flush=True)
    srv = ThreadingHTTPServer(("0.0.0.0", 8092), Handler)
    print("[npu_once] http://0.0.0.0:8092/infer", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
