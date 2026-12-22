#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LabelMe 标注 → YOLO 格式数据集生成（通用版）。

子目录名即类名：`<素材根>/<类名>/` 下放 LabelMe json（图可在同目录或由 imagePath 引用到别处）。

路径解析统一规则：json 的 imagePath 一律相对 json 所在目录做 normpath 解析。
- 图在 json 同目录：imagePath="frame.jpg" → join(类目录, "frame.jpg")
- 图在别处：imagePath="..\\VID_x\\frame.jpg" → normpath 后落到素材根下真实位置

输出：<out>/yolo_dataset/{images,labels}/{train,val}/ + data.yaml + calib.txt
"""
import glob
import json
import os
import random
import shutil
from collections import defaultdict


def discover_classes(src: str) -> list[str]:
    """顶层子目录名排序即类名；跳过无 json 的目录。"""
    classes = []
    for d in os.scandir(src):
        if d.is_dir() and glob.glob(os.path.join(d.path, "*.json")):
            classes.append(d.name)
    return sorted(classes)


def resolve_image_path(jf: str, d: dict):
    """按 imagePath 解析真实图片路径，相对 json 所在目录 normpath。找不到返回 None。"""
    ip = d.get("imagePath", "")
    base = os.path.dirname(jf)
    cand = os.path.normpath(os.path.join(base, ip))
    if not os.path.exists(cand):
        cand = os.path.join(base, os.path.basename(ip))  # 兜底：图被挪到 json 同目录
    return cand if os.path.exists(cand) else None


def parse_labelme(jf: str, classes: list[str]) -> list[tuple]:
    """LabelMe json → [(class_id, x0, y0, x1, y1)] 像素坐标。label 不在 classes 则跳过。"""
    d = json.load(open(jf, encoding="utf-8"))
    boxes = []
    for s in d.get("shapes", []):
        label = s.get("label", "").lower()
        if label not in classes:
            continue
        xs, ys = zip(*s["points"])
        boxes.append((classes.index(label), min(xs), min(ys), max(xs), max(ys)))
    return boxes


def build_dataset(src: str, out_root: str, classes: list[str] | None = None,
                  val_ratio: float = 0.2, seed: int = 42) -> dict:
    """从 LabelMe 素材目录生成 YOLO 数据集。返回统计信息 dict。

    classes=None 时自动 discover_classes()。写出：
      <out_root>/yolo_dataset/{images,labels}/{train,val}/
      <out_root>/yolo_dataset/data.yaml
      <out_root>/yolo_dataset/calib.txt（训练集前 50 张，WSL 路径，供量化）
    """
    import cv2
    if classes is None:
        classes = discover_classes(src)
    if not classes:
        raise ValueError(f"素材目录 {src} 下没有任何含 json 的子目录")
    print(f"发现类别: {classes}")

    random.seed(seed)
    out = os.path.join(out_root, "yolo_dataset")
    samples = []  # (img_src, name, lines)
    used_names = set()

    for cid, cls in enumerate(classes):
        cls_dir = os.path.join(src, cls)
        for jf in sorted(glob.glob(os.path.join(cls_dir, "*.json"))):
            boxes = parse_labelme(jf, classes)
            if not boxes:
                continue
            img_src = resolve_image_path(jf, json.load(open(jf, encoding="utf-8")))
            if not img_src:
                print(f"  [跳过] 找不到图片: {jf}")
                continue
            img = cv2.imread(img_src)
            if img is None:
                print(f"  [跳过] 读不到图片: {img_src}")
                continue
            H, W = img.shape[:2]
            lines = []
            for _, x0, y0, x1, y1 in boxes:
                lines.append(f"{cid} {(x0+x1)/2/W:.6f} {(y0+y1)/2/H:.6f} "
                             f"{(x1-x0)/W:.6f} {(y1-y0)/H:.6f}")
            name = os.path.basename(img_src)
            if name in used_names:
                name = f"{len(used_names)}_{name}"
            used_names.add(name)
            samples.append((img_src, name, lines))

    if not samples:
        raise ValueError("没有可用的标注样本（无匹配 label 或图片缺失）")
    per_cls = defaultdict(int)
    for _, _, lines in samples:
        for ln in lines:
            per_cls[int(ln.split()[0])] += 1
    for cid, cls in enumerate(classes):
        print(f"  class {cid} ({cls}): {per_cls[cid]} 框")

    random.shuffle(samples)
    n_val = max(1, int(len(samples) * val_ratio))
    val_set, train_set = samples[:n_val], samples[n_val:]

    for split, data in [("train", train_set), ("val", val_set)]:
        os.makedirs(os.path.join(out, "images", split), exist_ok=True)
        os.makedirs(os.path.join(out, "labels", split), exist_ok=True)
        for img_src, name, lines in data:
            shutil.copy(img_src, os.path.join(out, "images", split, name))
            base = os.path.splitext(name)[0]
            with open(os.path.join(out, "labels", split, base + ".txt"), "w") as f:
                f.write("\n".join(lines))
        print(f"  {split}: {len(data)} 张")

    yaml_path = os.path.join(out, "data.yaml")
    yaml = (f"path: {out.replace(chr(92), '/')}\n"
            f"train: images/train\nval: images/val\n\n"
            f"nc: {len(classes)}\nnames: {classes}\n")
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml)

    # 校准集（训练集前 50 张，WSL 路径格式）
    calib_files = sorted(os.path.join(out, "images", "train", n)
                         for n in os.listdir(os.path.join(out, "images", "train")))[:50]
    calib_path = os.path.join(out, "calib.txt")
    with open(calib_path, "w") as f:
        for p in calib_files:
            f.write(wsl_path(p) + "\n")

    return {
        "classes": classes, "n_train": len(train_set), "n_val": len(val_set),
        "per_cls": dict(per_cls), "data_yaml": yaml_path, "calib_txt": calib_path,
    }


def wsl_path(p: str) -> str:
    """Windows 路径 → WSL 路径：D:\\X\\a → /mnt/d/X/a"""
    p = os.path.abspath(p)
    drive = p[0].lower()
    return "/mnt/" + drive + "/" + p[3:].replace("\\", "/")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="LabelMe → YOLO 数据集生成")
    ap.add_argument("--data", required=True, help="素材根目录（子目录=类名）")
    ap.add_argument("--out", required=True, help="输出根目录")
    ap.add_argument("--classes", default="", help="逗号分隔类名；留空自动发现")
    args = ap.parse_args()
    cls = args.classes.split(",") if args.classes else None
    build_dataset(args.data, args.out, cls)
    print("数据集生成完成")
