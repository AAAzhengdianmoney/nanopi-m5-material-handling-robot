"""
低算力靶心检测器 — Blob粗定位 + ROI霍夫精检测
┌─────────────────────────────────────────────────────┐
│ 全图 (640x480)                                      │
│  ┌──────────────────────────────────────────────┐   │
│  │ Step1: HSV Blob 粗定位 (CPU, ~1ms)            │   │
│  │   找最大深色圆形区域 → 估计圆心+半径           │   │
│  └──────────────────────────────────────────────┘   │
│                    ↓ crop ROI                       │
│           ┌──────────────┐                          │
│           │ Step2: 霍夫圆 │  (CPU, ROI ~100x100)    │
│           │ + 椭圆拟合    │  ← 精准亚像素中心       │
│           └──────────────┘                          │
│                                                      │
│ NPU 同期跑 YOLO 物料识别，互不抢占                    │
└─────────────────────────────────────────────────────┘
"""
import cv2
import numpy as np
import time
from config import CIRCLE


class FastTargetDetector:
    """
    两阶段低算力靶心检测
    - Phase 1: HSV Blob 粗定位（全图，极快）
    - Phase 2: 霍夫圆 + 椭圆拟合（ROI，精准）
    """

    def __init__(self, cfg: dict = None):
        c = cfg or CIRCLE
        self.rings = c["rings"]
        self.radius_ranges = c["radius_ranges"]

        # ---- Blob 粗定位参数 ----
        self.blob_hsv_low = (0, 0, 0)     # 深色靶面
        self.blob_hsv_high = (180, 80, 80)
        self.blob_min_area = 500
        self.roi_padding = 1.3            # ROI 扩展系数

        # ---- 霍夫精检测参数 ----
        self.canny_low = c["canny_low"]
        self.canny_high = c["canny_high"]
        self.hough_dp = c["hough_dp"]
        self.hough_min_dist = c["hough_min_dist"]
        self.hough_param1 = c["hough_param1"]
        self.hough_param2 = c["hough_param2"]
        self.concentricity_th = c["concentricity_threshold"]

        # 性能统计
        self.stats = {"blob_ms": 0, "hough_ms": 0, "total_ms": 0}

    def detect(self, image: np.ndarray):
        """
        两阶段检测
        返回: {center, circles, confidence, concentric, roi} or None
        """
        t0 = time.perf_counter()

        # ====== Phase 1: Blob 粗定位 ======
        roi, blob_center, blob_radius = self._blob_locate(image)
        t1 = time.perf_counter()

        if roi is None:
            self.stats["blob_ms"] = (t1 - t0) * 1000
            self.stats["total_ms"] = (t1 - t0) * 1000
            return None

        # ====== Phase 2: ROI 霍夫精检测 ======
        result = self._hough_fine(roi, blob_center, blob_radius)
        t2 = time.perf_counter()

        self.stats["blob_ms"] = round((t1 - t0) * 1000, 2)
        self.stats["hough_ms"] = round((t2 - t1) * 1000, 2)
        self.stats["total_ms"] = round((t2 - t0) * 1000, 2)

        if result:
            result["roi"] = roi
        return result

    # ================================================================
    # Phase 1: Blob 粗定位
    # ================================================================
    def _blob_locate(self, image: np.ndarray):
        """
        HSV Blob 找最大的深色圆形区域
        返回: (roi_image, center, radius) or (None, None, None)
        """
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # 深色区域掩码（靶面通常是黑/深色）
        mask = cv2.inRange(hsv, np.array(self.blob_hsv_low),
                           np.array(self.blob_hsv_high))

        # 形态学去噪
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        # 找轮廓
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return None, None, None

        # 找最大的近圆形轮廓
        best = None
        best_score = -1
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.blob_min_area:
                continue

            # 圆度评分
            perimeter = cv2.arcLength(cnt, True)
            if perimeter < 10:
                continue
            circularity = 4 * np.pi * area / (perimeter * perimeter)
            if circularity < 0.5:   # 非圆形过滤
                continue

            score = area * circularity  # 面积 × 圆度
            if score > best_score:
                best_score = score
                best = cnt

        if best is None:
            return None, None, None

        # 最小外接圆
        (cx, cy), radius = cv2.minEnclosingCircle(best)
        cx, cy, radius = int(cx), int(cy), int(radius)

        # 裁剪 ROI（带 padding）
        roi_size = int(radius * self.roi_padding * 2)
        roi_size = max(roi_size, 60)  # 最小 60px
        x1 = max(0, cx - roi_size // 2)
        y1 = max(0, cy - roi_size // 2)
        x2 = min(image.shape[1], x1 + roi_size)
        y2 = min(image.shape[0], y1 + roi_size)

        roi = image[y1:y2, x1:x2]
        roi_center = (cx - x1, cy - y1)

        return roi, roi_center, radius

    # ================================================================
    # Phase 2: ROI 霍夫圆精检测
    # ================================================================
    def _hough_fine(self, roi: np.ndarray, blob_center: tuple,
                    blob_radius: int):
        """
        在 ROI 内运行霍夫圆 + 椭圆拟合
        """
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 2)
        edges = cv2.Canny(blurred, self.canny_low, self.canny_high)

        roi_h, roi_w = roi.shape[:2]
        # 根据 ROI 大小缩放半径范围
        scale = max(roi_w, roi_h) / max(200, blob_radius * 2)

        all_circles = []
        for r_min, r_max in self.radius_ranges:
            # 缩放半径到 ROI
            sr_min = max(5, int(r_min / scale))
            sr_max = min(roi_w // 2, int(r_max / scale))
            if sr_min >= sr_max:
                continue

            circles = cv2.HoughCircles(
                blurred, cv2.HOUGH_GRADIENT,
                dp=self.hough_dp,
                minDist=self.hough_min_dist // 2,  # ROI 内间距容忍更小
                param1=self.hough_param1,
                param2=self.hough_param2,
                minRadius=sr_min,
                maxRadius=sr_max,
            )
            if circles is not None:
                all_circles.extend(circles[0])

        if len(all_circles) < self.rings:
            return None

        # 椭圆拟合精修
        refined = []
        for cx_r, cy_r, r in all_circles:
            mask_r = np.zeros_like(edges)
            cv2.circle(mask_r, (int(cx_r), int(cy_r)),
                       int(r * 1.2), 255, 2)
            edge_pts = cv2.findNonZero(cv2.bitwise_and(edges, mask_r))

            if edge_pts is not None and len(edge_pts) >= 10:
                pts = edge_pts.reshape(-1, 2).astype(np.float32)
                ellipse = cv2.fitEllipse(pts)
                ecx, ecy = ellipse[0]
                er = (ellipse[1][0] + ellipse[1][1]) / 4
                refined.append((float(ecx), float(ecy), float(er)))
            else:
                refined.append((float(cx_r), float(cy_r), float(r)))

        # 同心度验证
        refined.sort(key=lambda x: x[2], reverse=True)
        refined = refined[:self.rings]

        centers = [(c[0], c[1]) for c in refined]
        mean_cx = np.mean([c[0] for c in centers])
        mean_cy = np.mean([c[1] for c in centers])
        outer_r = refined[0][2]

        concentric = True
        for cx, cy in centers:
            if np.hypot(cx - mean_cx, cy - mean_cy) / outer_r > self.concentricity_th:
                concentric = False
                break

        return {
            "center": (mean_cx, mean_cy),  # ROI 坐标系
            "circles": refined,
            "confidence": 1.0 if concentric else 0.5,
            "concentric": concentric,
            "scale": scale,
        }

    def draw(self, image: np.ndarray, result: dict):
        """可视化"""
        img = image.copy()

        if result is None:
            return img

        colors = [(0, 255, 0), (255, 0, 0), (0, 0, 255)]
        for i, (cx, cy, r) in enumerate(result["circles"]):
            c = colors[i % 3]
            cv2.circle(img, (int(cx), int(cy)), int(r), c, 2)

        cx, cy = result["center"]
        cv2.drawMarker(img, (int(cx), int(cy)), (0, 255, 255),
                       cv2.MARKER_CROSS, 15, 2)

        perf = f"blob={self.stats['blob_ms']}ms hough={self.stats['hough_ms']}ms"
        cv2.putText(img, perf, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        return img


# ---- 快速对比测试 ----
if __name__ == "__main__":
    import sys

    from circle_detector import CircleDetector

    path = sys.argv[1] if len(sys.argv) > 1 else None
    if not path:
        print("Usage: python fast_target_detector.py <image>")
        sys.exit(1)

    img = cv2.imread(path)

    # 原版全图霍夫
    old = CircleDetector()
    t0 = time.perf_counter()
    r1 = old.detect(img)
    t_old = (time.perf_counter() - t0) * 1000

    # 新版 Blob+ROI
    fast = FastTargetDetector()
    t0 = time.perf_counter()
    r2 = fast.detect(img)
    t_new = (time.perf_counter() - t0) * 1000

    print(f"\n{'='*50}")
    print(f"原版全图霍夫: {t_old:.1f}ms")
    if r1:
        print(f"  中心: ({r1['center'][0]:.1f}, {r1['center'][1]:.1f})")
    print(f"\n新版Blob+ROI:")
    print(f"  Blob粗定位: {fast.stats['blob_ms']}ms")
    print(f"  ROI霍夫:    {fast.stats['hough_ms']}ms")
    print(f"  总耗时:      {fast.stats['total_ms']}ms")
    if r2:
        print(f"  中心: ({r2['center'][0]:.1f}, {r2['center'][1]:.1f})")
    print(f"\n加速比: {t_old/t_new:.1f}x")
    print(f"{'='*50}")

    # 显示
    cv2.imshow("Old (full-frame Hough)", old.draw(img, r1) if r1 else img)
    cv2.imshow("New (Blob+ROI)", fast.draw(img, r2))
    if r2:
        cv2.imshow("ROI", r2["roi"])
    cv2.waitKey(0)
