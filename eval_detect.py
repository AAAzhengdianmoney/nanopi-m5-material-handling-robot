#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""批量评测 M5 颜色检测逻辑在数据集上的准确率。
复用 fast_detect.py 完全相同的阈值和逻辑，对比标注框。
用法: python3 eval_detect.py <数据集目录>
"""
import cv2, numpy as np, json, os, glob, sys, argparse

# ---- 与 M5 fast_detect.py 完全一致的阈值 ----
R_LO = np.array([0, 120, 70]);   R_HI = np.array([10, 255, 255])
R2_LO = np.array([170, 120, 70]); R2_HI = np.array([180, 255, 255])
G_LO = np.array([40, 60, 70]);   G_HI = np.array([80, 255, 255])
B_LO = np.array([80, 80, 60]);  B_HI = np.array([140, 255, 255])  # 修正: H下限100→80（青蓝物体）
Y_LO = np.array([20, 100, 100]); Y_HI = np.array([40, 255, 255])
K3 = np.ones((3, 3), np.uint8)

def detect(frame, target):
    """与 fast_detect.py 的 detect() 一致，额外返回轮廓真实边界框。返回 [{x,y,a,box}]"""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (3,3), 0), cv2.COLOR_BGR2HSV)
    if target == "RED":
        mask = cv2.bitwise_or(cv2.inRange(hsv, R_LO, R_HI), cv2.inRange(hsv, R2_LO, R2_HI))
    elif target == "GREEN": mask = cv2.inRange(hsv, G_LO, G_HI)
    elif target == "BLUE":  mask = cv2.inRange(hsv, B_LO, B_HI)
    else: mask = cv2.inRange(hsv, Y_LO, Y_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, K3)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, K3)
    cts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    res = []
    for ct in cts:
        a = cv2.contourArea(ct)
        if a < 50: continue
        M = cv2.moments(ct)
        if M["m00"] != 0:
            x, y, w, h = cv2.boundingRect(ct)
            res.append({"x": int(M["m10"]/M["m00"]), "y": int(M["m01"]/M["m00"]),
                        "a": int(a), "box": (x, y, x+w, y+h)})
    return res

def label_from_name(name):
    """从文件名推断目标色: frame_blue*.jpg -> BLUE, frame_*.jpg -> RED"""
    b = os.path.basename(name).lower()
    if "blue" in b: return "BLUE"
    if "red" in b:  return "RED"
    if "green" in b: return "GREEN"
    if "yellow" in b: return "YELLOW"
    return "RED"

def iou(boxA, boxB):
    x1 = max(boxA[0], boxB[0]); y1 = max(boxA[1], boxB[1])
    x2 = min(boxA[2], boxB[2]); y2 = min(boxA[3], boxB[3])
    inter = max(0, x2-x1) * max(0, y2-y1)
    areaA = (boxA[2]-boxA[0])*(boxA[3]-boxA[1])
    areaB = (boxB[2]-boxB[0])*(boxB[3]-boxB[1])
    uni = areaA + areaB - inter
    return inter/uni if uni > 0 else 0

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dsdir", help="数据集目录，含 red/ 和 blue/ 子目录")
    ap.add_argument("--max", type=int, default=0, help="最多处理多少张(0=全部)")
    ap.add_argument("--save", default="", help="保存检测结果到目录(可视化)")
    args = ap.parse_args()

    # 收集 (图片路径, 标注, 目标色)
    cases = []  # (img_path, gt_box, target)
    for subdir, target in [("red","RED"), ("blue","BLUE")]:
        sdir = os.path.join(args.dsdir, subdir)
        if not os.path.isdir(sdir): continue
        for jf in sorted(glob.glob(os.path.join(sdir, "*.json"))):
            d = json.load(open(jf))
            ipath = d.get("imagePath", "").replace("\\", "/")  # 兼容Windows路径
            imgpath = os.path.join(sdir, ipath)
            if not os.path.exists(imgpath):
                imgpath = os.path.join(sdir, os.path.basename(ipath))
                if not os.path.exists(imgpath): continue
            for s in d.get("shapes", []):
                if s.get("label","").lower() not in (target.lower(), subdir.lower()):
                    continue
                xs, ys = zip(*s["points"])
                box = (int(min(xs)), int(min(ys)), int(max(xs)), int(max(ys)))
                cases.append((imgpath, box, target))
    if args.max > 0: cases = cases[:args.max]

    print(f"数据集: {len(cases)} 个标注框")
    # 统计
    stats = {"hit":0, "miss":0, "iou_sum":0.0, "n_gt":0}
    worst = []
    save_ok = False
    if args.save: os.makedirs(args.save, exist_ok=True)

    for idx, (imgpath, gt, target) in enumerate(cases):
        img = cv2.imread(imgpath)
        if img is None:
            print(f"  [跳过] 读不到 {imgpath}")
            continue
        # 标注框坐标是原图(1920x1080)的，缩放时需等比换算
        H, W = img.shape[:2]
        scale_x, scale_y = W/1920.0, H/1080.0
        gt = (int(gt[0]*scale_x), int(gt[1]*scale_y),
              int(gt[2]*scale_x), int(gt[3]*scale_y))
        dets = detect(img, target)
        stats["n_gt"] += 1
        # 找与标注框 IoU 最高的检测框（用轮廓真实边界框）
        best_iou = 0
        for d in dets:
            dbox = d.get("box")
            if dbox is None:
                r = max(d["a"]//80+8, 8)
                dbox = (d["x"]-r, d["y"]-r, d["x"]+r, d["y"]+r)
            best_iou = max(best_iou, iou(gt, dbox))
        if best_iou > 0.3:
            stats["hit"] += 1
            stats["iou_sum"] += best_iou
        else:
            stats["miss"] += 1
            worst.append((imgpath, target, best_iou, gt))
        # 可视化
        if args.save:
            vis = img.copy()
            cv2.rectangle(vis, (gt[0],gt[1]), (gt[2],gt[3]), (0,255,0), 2)
            for d in dets[:8]:
                db = d.get("box")
                if db:
                    cv2.rectangle(vis, (db[0],db[1]), (db[2],db[3]), (0,0,255), 2)
                else:
                    r = max(d["a"]//80+8, 8)
                    cv2.circle(vis, (d["x"],d["y"]), r, (0,0,255), 2)
                cv2.circle(vis, (d["x"],d["y"]), 2, (0,0,255), -1)
            cv2.putText(vis, f"iou={best_iou:.2f} {target}", (10,22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
            cv2.imwrite(os.path.join(args.save, f"{idx:04d}_{os.path.basename(imgpath)}"), vis)
            save_ok = True

    n = stats["n_gt"]
    print("="*50)
    print(f"总标注框: {n}")
    if n:
        print(f"检测命中(IoU>0.3): {stats['hit']}  ({stats['hit']/n*100:.1f}%)")
        print(f"未命中:            {stats['miss']}  ({stats['miss']/n*100:.1f}%)")
        print(f"命中框平均IoU:     {stats['iou_sum']/max(stats['hit'],1):.3f}")
    if save_ok:
        print(f"可视化已保存到: {args.save}")

if __name__ == "__main__":
    main()
