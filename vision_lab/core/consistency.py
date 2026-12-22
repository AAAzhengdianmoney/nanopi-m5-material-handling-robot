# -*- coding: utf-8 -*-
"""一致性校验：同一批帧分别走 PC 模型与板端 RKNN，比对检测框。

- PC 侧：Ultralytics .pt（GPU）
- 板端：/infer_json（RKNN fp16）
- 匹配：同类别、IoU ≥ 阈值、按分数贪心
报告：每类 matched / pc_only / board_only / 平均 IoU / 置信度差
"""
from __future__ import annotations

import json
import os
import urllib.request

import cv2
import numpy as np


def iou(a, b) -> float:
    xa, ya = max(a[0], b[0]), max(a[1], b[1])
    xb, yb = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0.0, xb - xa), max(0.0, yb - ya)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    return inter / (area_a + area_b - inter + 1e-9)


def match_frame(pc_dets, board_dets, thr=0.5):
    """返回 (pairs[(pc,board,iou)], pc_only, board_only)。同类贪心匹配。"""
    used = set()
    pairs, pc_only = [], []
    for d in sorted(pc_dets, key=lambda x: -x["score"]):
        best_iou, best_i = thr, -1
        for i, b in enumerate(board_dets):
            if i in used or b["label"] != d["label"]:
                continue
            v = iou(d["box"], b["box"])
            if v >= best_iou:
                best_iou, best_i = v, i
        if best_i >= 0:
            used.add(best_i)
            pairs.append((d, board_dets[best_i], best_iou))
        else:
            pc_only.append(d)
    board_only = [b for i, b in enumerate(board_dets) if i not in used]
    return pairs, pc_only, board_only


class BoardClient:
    def __init__(self, host: str | None = None, port: int = 8092):
        host = host or os.environ.get("M5_HOST", "127.0.0.1")
        self.base = f"http://{host}:{port}"

    def health(self, timeout: float = 2.0) -> dict | None:
        try:
            with urllib.request.urlopen(self.base + "/health",
                                        timeout=timeout) as r:
                return json.loads(r.read())
        except Exception:
            return None

    def infer_json(self, jpeg: bytes, conf: float = 0.25,
                   iou_thr: float = 0.45, timeout: float = 10.0) -> dict:
        req = urllib.request.Request(
            f"{self.base}/infer_json?conf={conf}&iou={iou_thr}",
            data=jpeg, headers={"Content-Type": "image/jpeg"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read())


def run_consistency(frames, pc_model_path: str, board: BoardClient,
                    conf: float = 0.25, iou_thr: float = 0.45,
                    progress=None) -> dict:
    """跑一致性校验，返回报告 dict。progress(done, total) 可选回调。"""
    from ultralytics import YOLO
    model = YOLO(pc_model_path)
    names = model.names

    per_cls: dict[str, dict] = {}
    tot_pc = tot_board = tot_match = 0
    ious: list[float] = []

    def cls_stat(label: str) -> dict:
        return per_cls.setdefault(label, {"pc": 0, "board": 0, "matched": 0,
                                          "pc_only": 0, "board_only": 0,
                                          "_ious": [], "_dconf": []})

    for k, frame in enumerate(frames):
        res = model.predict(frame, conf=conf, iou=iou_thr, verbose=False,
                            device=0)[0]
        pc_dets = []
        boxes = res.boxes
        if boxes is not None and len(boxes) > 0:
            xyxy = boxes.xyxy.cpu().numpy()
            cf = boxes.conf.cpu().numpy()
            cl = boxes.cls.cpu().numpy().astype(int)
            for i in range(len(xyxy)):
                pc_dets.append({"label": str(names.get(int(cl[i]), cl[i])),
                                "score": float(cf[i]),
                                "box": [float(v) for v in xyxy[i]]})
        ok, buf = cv2.imencode(".jpg", frame,
                               [cv2.IMWRITE_JPEG_QUALITY, 90])
        board_dets = board.infer_json(buf.tobytes(), conf, iou_thr)["dets"] \
            if ok else []

        pairs, pc_only, board_only = match_frame(pc_dets, board_dets)
        for d in pc_dets:
            cls_stat(d["label"])["pc"] += 1
        for b in board_dets:
            cls_stat(b["label"])["board"] += 1
        for d, b, v in pairs:
            s = cls_stat(d["label"])
            s["matched"] += 1
            s["_ious"].append(v)
            s["_dconf"].append(abs(d["score"] - b["score"]))
        for d in pc_only:
            cls_stat(d["label"])["pc_only"] += 1
        for b in board_only:
            cls_stat(b["label"])["board_only"] += 1
        tot_pc += len(pc_dets)
        tot_board += len(board_dets)
        tot_match += len(pairs)
        ious.extend(v for _, _, v in pairs)
        if progress:
            progress(k + 1, len(frames))

    classes = {}
    for label, s in sorted(per_cls.items()):
        classes[label] = {
            "pc": s["pc"], "board": s["board"], "matched": s["matched"],
            "pc_only": s["pc_only"], "board_only": s["board_only"],
            "mean_iou": (sum(s["_ious"]) / len(s["_ious"]))
            if s["_ious"] else None,
            "mean_conf_diff": (sum(s["_dconf"]) / len(s["_dconf"]))
            if s["_dconf"] else None,
        }
    denom = max(tot_pc, tot_board, 1)
    return {
        "frames": len(frames),
        "classes": classes,
        "overall": {
            "pc": tot_pc, "board": tot_board, "matched": tot_match,
            "agree": tot_match / denom,
            "mean_iou": (sum(ious) / len(ious)) if ious else None,
        },
    }


def format_report(report: dict) -> str:
    """报告 → 等宽文本表格。"""
    lines = [f"帧数 {report['frames']}"]
    o = report["overall"]
    lines.append(f"合计  PC {o['pc']} / 板端 {o['board']} / 匹配 {o['matched']}"
                 f"  一致率 {o['agree'] * 100:.1f}%"
                 + (f"  平均IoU {o['mean_iou']:.3f}" if o["mean_iou"] else ""))
    lines.append("")
    lines.append(f"{'类别':<14}{'PC':>4}{'板端':>6}{'匹配':>6}"
                 f"{'漏检':>6}{'多检':>6}{'IoU':>8}{'Δconf':>8}")
    for label, s in report["classes"].items():
        mi = f"{s['mean_iou']:.3f}" if s["mean_iou"] is not None else "-"
        dc = f"{s['mean_conf_diff']:.3f}" if s["mean_conf_diff"] is not None else "-"
        lines.append(f"{label:<14}{s['pc']:>4}{s['board']:>6}{s['matched']:>6}"
                     f"{s['pc_only']:>6}{s['board_only']:>6}"
                     f"{mi:>8}{dc:>8}")
    if not report["classes"]:
        lines.append("（双方均未检出目标——请用真实场景帧再测）")
    return "\n".join(lines)
