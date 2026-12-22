#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""持续从 results.csv 导出 train_progress.json，供 train_progress.html 刷新。"""
import csv, json, time, os

CSV = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "runs", "npu_yellow", "results.csv")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "train_progress.json")

while True:
    try:
        if os.path.exists(CSV):
            rows = list(csv.DictReader(open(CSV, encoding="utf-8")))
            out = []
            for r in rows:
                out.append({
                    "epoch": int(r["epoch"]),
                    "box": float(r["train/box_loss"]),
                    "cls": float(r["train/cls_loss"]),
                    "dfl": float(r["train/dfl_loss"]),
                    "P": float(r["metrics/precision(B)"]),
                    "R": float(r["metrics/recall(B)"]),
                    "mAP50": float(r["metrics/mAP50(B)"]),
                    "mAP50_95": float(r["metrics/mAP50-95(B)"]),
                    "val_box": float(r["val/box_loss"]),
                    "val_cls": float(r["val/cls_loss"]),
                })
            tmp = OUT + ".tmp"
            json.dump(out, open(tmp, "w"))
            os.replace(tmp, OUT)
    except Exception as e:
        pass
    time.sleep(3)
