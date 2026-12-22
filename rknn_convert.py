#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""YOLOv8 ONNX -> RKNN 转换脚本 (rknn-toolkit2 1.6.0)
输入: best.onnx (640x640, RGB)
输出: best.rknn (部署到 M5 NPU)
"""
import os
from rknn.api import RKNN

ONNX = "/mnt/d/Projects/nano-pi5-vision/runs_wsl/npu_color-2/weights/best.onnx"
OUT = "/mnt/d/Projects/nano-pi5-vision/runs_wsl/npu_color-2/weights/best.rknn"
DATASET = "/mnt/d/Projects/nano-pi5-vision/yolo_dataset/calib.txt"  # 量化校准集

# 生成校准集（从训练集抽几张）
def make_calib():
    img_dir = "/mnt/d/Projects/nano-pi5-vision/yolo_dataset/images/val"
    files = sorted(os.listdir(img_dir))[:50]
    with open(DATASET, "w") as f:
        for name in files:
            f.write(os.path.join(img_dir, name) + "\n")
    print(f"校准集: {len(files)} 张 -> {DATASET}")

def main():
    make_calib()
    rknn = RKNN(verbose=True)

    # 配置（与 ultralytics 导出 ONNX 匹配: RGB, 640x640, NCHW）
    rknn.config(
        mean_values=[[0, 0, 0]],       # YOLO 归一化 0-1，用 0 均值
        std_values=[[255, 255, 255]],  # 除以 255 归一化
        target_platform="rk3576",        optimization_level=3,
    )

    # 加载 ONNX
    ret = rknn.load_onnx(model=ONNX, outputs=None)
    assert ret == 0, f"load_onnx failed: {ret}"

    # 量化（int8）
    ret = rknn.build(do_quantization=True, dataset=DATASET)
    assert ret == 0, f"build failed: {ret}"

    # 导出
    ret = rknn.export_rknn(OUT)
    assert ret == 0, f"export_rknn failed: {ret}"
    print(f"转换完成: {OUT}")
    rknn.release()

if __name__ == "__main__":
    main()
