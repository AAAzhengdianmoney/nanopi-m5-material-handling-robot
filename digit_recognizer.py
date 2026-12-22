"""
靶面数字识别器 — 识别同心圆靶上的标识数字

策略: CPU 模板匹配 (二值化 + 轮廓提取 + 多尺度模板匹配)
      Deep Research 验证结论:
      - RKNN Model Zoo 无专用数字识别模型
      - PPOCR (Det+Rec) 是唯一 NPU 文本方案, 但重量级且需 FP16
      - CPU 模板匹配 ~2ms, 精度足够, 不占 NPU, 为最优方案

升级路径: 如需更高精度 → PPOCR-Det(64FPS INT8) + PPOCR-Rec(97FPS FP16)
         注意 PPOCR-Rec 必须 FP16, 与 YOLO INT8 量化策略不同
"""
import cv2
import numpy as np
from pathlib import Path


class DigitRecognizer:
    """
    靶面数字识别
    支持两种模式:
      - 'cnn': 轻量ONNX CNN (NPU推理, 高精度)
      - 'template': 模板匹配 (纯CPU, 无需模型, 快)
    """

    # 标准印刷体数字模板特征 (7段式数码管 / 打印体)
    DIGIT_TEMPLATES = {}

    def __init__(self, mode: str = "template",
                 model_path: str = "export/digit_cnn.rknn"):
        self.mode = mode
        self.model_path = model_path
        self._init_templates()

    def _init_templates(self):
        """预生成 0-9 数字的简单特征模板"""
        font = cv2.FONT_HERSHEY_SIMPLEX
        for d in range(10):
            img = np.zeros((40, 30), dtype=np.uint8)
            cv2.putText(img, str(d), (5, 30), font, 1.0, 255, 2)
            self.DIGIT_TEMPLATES[d] = img

    def detect(self, image: np.ndarray, circle_center: tuple = None):
        """
        检测靶面上的数字
        image: 靶面区域的图像 (ROI或全图)
        circle_center: 同心圆中心, 用于定位数字(通常在圆环外侧)
        返回: [{'digit': 3, 'bbox': (x,y,w,h), 'center': (cx,cy), 'conf': 0.95}, ...]
        """
        if self.mode == "template":
            return self._detect_template(image, circle_center)
        else:
            return self._detect_cnn(image, circle_center)

    # ================================================================
    # 模板匹配模式 (纯CPU, 0模型, 极快)
    # ================================================================
    def _detect_template(self, image: np.ndarray, circle_center=None):
        """二值化 → 找数字轮廓 → 模板匹配识别"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # 自适应二值化 (应对光照变化)
        binary = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, 31, 5)

        # 形态学: 连接断裂笔画
        kernel = np.ones((2, 2), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)

        # 找数字轮廓
        contours, _ = cv2.findContours(
            binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        results = []
        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)

            # 过滤: 数字应该有一定大小，且长宽比合理
            area = w * h
            if area < 100 or area > 5000:
                continue
            aspect = w / h if h > 0 else 0
            if aspect < 0.2 or aspect > 1.5:
                continue

            # 如果提供了圆心，数字通常在圆环外侧
            if circle_center:
                cx_c, cy_c = circle_center
                digit_cx = x + w // 2
                digit_cy = y + h // 2
                dist = np.hypot(digit_cx - cx_c, digit_cy - cy_c)
                # 数字应该在圆环附近，不是圆心处
                if dist < 20:
                    continue

            # 提取数字ROI + 模板匹配
            digit_roi = binary[y:y+h, x:x+w]
            digit_roi = cv2.resize(digit_roi, (30, 40))

            best_digit, best_score = self._match_template(digit_roi)

            if best_score > 0.3:  # 匹配置信度阈值
                results.append({
                    "digit": best_digit,
                    "bbox": (x, y, w, h),
                    "center": (x + w // 2, y + h // 2),
                    "conf": round(best_score, 3),
                })

        # 去重: 相同数字只保留最高置信度
        results = self._deduplicate(results)
        return results

    def _match_template(self, roi: np.ndarray):
        """模板匹配，返回 (best_digit, score)"""
        best_digit, best_score = -1, 0
        for d, tmpl in self.DIGIT_TEMPLATES.items():
            # 多尺度匹配
            for scale in [0.8, 1.0, 1.2]:
                scaled = cv2.resize(roi, None, fx=scale, fy=scale)
                if (scaled.shape[0] > tmpl.shape[0] and
                        scaled.shape[1] > tmpl.shape[1]):
                    # ROI 比模板大, 滑窗匹配
                    res = cv2.matchTemplate(scaled, tmpl, cv2.TM_CCOEFF_NORMED)
                    _, max_val, _, _ = cv2.minMaxLoc(res)
                else:
                    # 模板比ROI大, 反向匹配
                    res = cv2.matchTemplate(tmpl, scaled, cv2.TM_CCOEFF_NORMED)
                    _, max_val, _, _ = cv2.minMaxLoc(res)

                if max_val > best_score:
                    best_score = max_val
                    best_digit = d

        return best_digit, best_score

    def _deduplicate(self, results: list):
        """去重: 相同数字只保留置信度最高的"""
        seen = {}
        for r in results:
            d = r["digit"]
            if d not in seen or r["conf"] > seen[d]["conf"]:
                seen[d] = r
        return sorted(seen.values(), key=lambda x: x["conf"], reverse=True)

    # ================================================================
    # CNN 模式 (NPU推理, 更高精度)
    # ================================================================
    def _detect_cnn(self, image: np.ndarray, circle_center=None):
        """与 _detect_template 相同的预处理, 但用CNN分类"""
        # TODO: 加载 RKNN 数字分类模型
        # 预处理相同 → 提取数字ROI → rknn.inference()
        # 先回退到模板匹配
        return self._detect_template(image, circle_center)

    def draw(self, image: np.ndarray, results: list):
        """可视化"""
        img = image.copy()
        for r in results:
            x, y, w, h = r["bbox"]
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.putText(img, f"{r['digit']} ({r['conf']:.2f})",
                        (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 255, 255), 2)
        return img


# ---- 测试 ----
if __name__ == "__main__":
    import sys

    # 生成测试图: 画同心圆 + 数字
    test = np.ones((300, 300, 3), dtype=np.uint8) * 200
    cv2.circle(test, (150, 150), 80, (50, 50, 50), 3)
    cv2.circle(test, (150, 150), 50, (50, 50, 50), 3)
    cv2.circle(test, (150, 150), 20, (50, 50, 50), 3)
    cv2.putText(test, "3", (180, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 0), 3)
    cv2.putText(test, "7", (80, 200), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 0), 3)

    rec = DigitRecognizer(mode="template")
    results = rec.detect(test)
    print(f"Detected digits: {results}")

    img = rec.draw(test, results)
    cv2.imshow("Digit Recognition", img)
    cv2.waitKey(0)
