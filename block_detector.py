"""
色块检测器
- HSV 颜色空间分割
- 轮廓提取 + 形状过滤
- 返回色块中心坐标和颜色标签
"""
import cv2
import numpy as np
from config import COLOR as _CFG


class BlockDetector:
    def __init__(self, cfg: dict = None):
        c = cfg or _CFG
        self.color_ranges = c["ranges"]
        self.min_area = c["min_area"]
        self.morph_kernel = np.ones(c["morph_kernel"], np.uint8)
        self.ar_range = c["aspect_ratio_range"]

    def detect(self, image: np.ndarray):
        """
        检测图像中的所有色块
        返回: [{
            'center': (cx, cy),
            'bbox': (x, y, w, h),
            'color': 'red'|'blue'|...,
            'area': float,
            'contour': np.ndarray,
        }, ...]
        """
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        blocks = []

        for color_name, range_list in self.color_ranges.items():
            # 合并该颜色的所有 HSV 区间
            mask = None
            for low, high in range_list:
                m = cv2.inRange(hsv, np.array(low), np.array(high))
                mask = m if mask is None else cv2.bitwise_or(mask, m)

            if mask is None:
                continue

            # 形态学去噪
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.morph_kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.morph_kernel)

            # 轮廓提取
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < self.min_area:
                    continue

                x, y, w, h = cv2.boundingRect(cnt)
                ar = w / h if h > 0 else 0
                if not (self.ar_range[0] < ar < self.ar_range[1]):
                    continue

                # 用矩计算亚像素中心
                M = cv2.moments(cnt)
                if M["m00"] > 0:
                    cx = M["m10"] / M["m00"]
                    cy = M["m01"] / M["m00"]
                else:
                    cx, cy = x + w / 2, y + h / 2

                blocks.append({
                    "center": (float(cx), float(cy)),
                    "bbox": (x, y, w, h),
                    "color": color_name,
                    "area": float(area),
                    "contour": cnt,
                })

        # 按面积排序
        blocks.sort(key=lambda b: b["area"], reverse=True)
        return blocks

    def draw(self, image: np.ndarray, blocks: list):
        """可视化"""
        img = image.copy()
        color_map = {
            "red": (0, 0, 255), "blue": (255, 0, 0),
            "green": (0, 255, 0), "yellow": (0, 255, 255),
            "purple": (255, 0, 255),
        }
        for b in blocks:
            c = color_map.get(b["color"].lower(), (255, 255, 255))
            x, y, w, h = b["bbox"]
            cv2.rectangle(img, (x, y), (x + w, y + h), c, 2)
            cx, cy = b["center"]
            cv2.circle(img, (int(cx), int(cy)), 4, c, -1)
            cv2.putText(img, f"{b['color']}",
                        (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2)
        return img


# ---- 快速测试 ----
if __name__ == "__main__":
    import sys
    detector = BlockDetector()
    path = sys.argv[1] if len(sys.argv) > 1 else None
    if path:
        img = cv2.imread(path)
        blocks = detector.detect(img)
        print(f"Found {len(blocks)} blocks:")
        for b in blocks:
            print(f"  {b['color']}: center=({b['center'][0]:.1f}, {b['center'][1]:.1f})")
        img = detector.draw(img, blocks)
        cv2.imshow("Block Detection", img)
        cv2.waitKey(0)
    else:
        print("Usage: python block_detector.py <image_path>")
