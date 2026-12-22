#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LabelMe → YOLO 数据集生成（薄包装，调 dataset_builder）。

用法:
  python make_yolo_dataset.py --data D:\\Donwloads\\frames --out D:\\Projects\\nano-pi5-vision
  # --classes 可选，留空自动发现子目录类名
"""
import argparse

from dataset_builder import build_dataset


def main():
    ap = argparse.ArgumentParser(description="LabelMe → YOLO 数据集生成")
    ap.add_argument("--data", required=True, help="素材根目录（子目录=类名）")
    ap.add_argument("--out", required=True, help="输出根目录（生成 yolo_dataset/ 子目录）")
    ap.add_argument("--classes", default="", help="逗号分隔类名；留空自动发现")
    args = ap.parse_args()
    cls = args.classes.split(",") if args.classes else None
    info = build_dataset(args.data, args.out, cls)
    print(f"完成: 训练 {info['n_train']} / 验证 {info['n_val']} / 类别 {info['classes']}")


if __name__ == "__main__":
    main()
