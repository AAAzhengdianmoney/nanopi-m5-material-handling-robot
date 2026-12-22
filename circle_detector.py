"""
同心圆高精度检测器
- Hough 圆粗定位 + 椭圆拟合精定位（亚像素级）
- 同心度验证
- 中心坐标输出
"""
import cv2
import numpy as np
from config import CIRCLE


class CircleDetector:
    def __init__(self, cfg: dict = None):
        c = cfg or CIRCLE
        self.rings = c["rings"]
        self.radius_ranges = c["radius_ranges"]
        self.canny_low = c["canny_low"]
        self.canny_high = c["canny_high"]
        self.hough_dp = c["hough_dp"]
        self.hough_min_dist = c["hough_min_dist"]
        self.hough_param1 = c["hough_param1"]
        self.hough_param2 = c["hough_param2"]
        self.ellipse_iters = c["ellipse_iterations"]
        self.concentricity_th = c["concentricity_threshold"]

    def detect(self, image: np.ndarray):
        """
        检测同心圆
        返回: {
            'center': (cx, cy),       # 亚像素中心
            'circles': [(cx,cy,r),...],  # 每层圆的参数
            'confidence': float,
            'concentric': bool,
        } or None
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (9, 9), 2)

        # ---- Step 1: Canny 边缘 ----
        edges = cv2.Canny(blurred, self.canny_low, self.canny_high)

        # ---- Step 2: Hough 圆初检 ----
        all_circles = []
        for r_min, r_max in self.radius_ranges:
            circles = cv2.HoughCircles(
                blurred, cv2.HOUGH_GRADIENT,
                dp=self.hough_dp,
                minDist=self.hough_min_dist,
                param1=self.hough_param1,
                param2=self.hough_param2,
                minRadius=r_min,
                maxRadius=r_max,
            )
            if circles is not None:
                all_circles.extend(circles[0])

        if len(all_circles) < self.rings:
            return None

        # ---- Step 3: 椭圆拟合精定位（亚像素） ----
        refined = []
        for cx, cy, r in all_circles:
            # 提取边缘点 ROI
            mask = np.zeros_like(edges)
            cv2.circle(mask, (int(cx), int(cy)), int(r * 1.2), 255, 2)
            edge_pts = cv2.findNonZero(cv2.bitwise_and(edges, mask))
            if edge_pts is None or len(edge_pts) < 10:
                refined.append((cx, cy, r))
                continue

            pts = edge_pts.reshape(-1, 2).astype(np.float32)
            # 椭圆拟合
            ellipse = cv2.fitEllipse(pts)
            # 取椭圆中心、长短轴均值作为圆参数
            ecx, ecy = ellipse[0]
            er = (ellipse[1][0] + ellipse[1][1]) / 4
            refined.append((float(ecx), float(ecy), float(er)))

        # ---- Step 4: 同心度验证 ----
        refined.sort(key=lambda x: x[2], reverse=True)  # 按半径降序
        refined = refined[:self.rings]

        outer_r = refined[0][2]
        centers = [(c[0], c[1]) for c in refined]
        mean_cx = np.mean([c[0] for c in centers])
        mean_cy = np.mean([c[1] for c in centers])

        # 检查圆心是否足够集中
        concentric = True
        for cx, cy in centers:
            dist = np.hypot(cx - mean_cx, cy - mean_cy)
            if dist / outer_r > self.concentricity_th:
                concentric = False
                break

        return {
            "center": (mean_cx, mean_cy),
            "circles": refined,
            "confidence": 1.0 if concentric else 0.5,
            "concentric": concentric,
        }

    def draw(self, image: np.ndarray, result: dict):
        """可视化检测结果"""
        img = image.copy()
        if result is None:
            return img

        colors = [(0, 255, 0), (255, 0, 0), (0, 0, 255)]
        for i, (cx, cy, r) in enumerate(result["circles"]):
            c = colors[i % len(colors)]
            cv2.circle(img, (int(cx), int(cy)), int(r), c, 2)
            cv2.circle(img, (int(cx), int(cy)), 3, c, -1)

        # 同心圆心
        cx, cy = result["center"]
        cv2.drawMarker(img, (int(cx), int(cy)), (0, 255, 255),
                       cv2.MARKER_CROSS, 20, 2)
        status = "CONCENTRIC" if result["concentric"] else "OFF-CENTER"
        cv2.putText(img, f"{status} ({cx:.1f}, {cy:.1f})",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        return img


# ---- 快速测试 ----
if __name__ == "__main__":
    import sys
    detector = CircleDetector()
    path = sys.argv[1] if len(sys.argv) > 1 else None
    if path:
        img = cv2.imread(path)
        result = detector.detect(img)
        if result:
            img = detector.draw(img, result)
            cv2.imshow("Circle Detection", img)
            cv2.waitKey(0)
    else:
        print("Usage: python circle_detector.py <image_path>")
