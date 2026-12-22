"""
动态目标运动预测 — 方案书 7.2 节
加权最小二乘速度估计 + 拦截点预测
用于旋转平台上动态抓取物料
"""
import numpy as np
import time
from collections import deque
from config import TRACKER


class MotionTracker:
    """
    加权最小二乘运动预测器
    追踪旋转平台上的目标，预测拦截位置
    """

    def __init__(self, cfg: dict = None):
        c = cfg or TRACKER
        self.history = c["history_frames"]
        self.weights = np.array(c["weights"])
        self.conf_th = c["confidence_threshold"]

        # 存储: [(t, x, y), ...]  最近N帧
        self.positions = deque(maxlen=self.history)
        self.vx = 0.0  # 估计的像素速度 (px/s)
        self.vy = 0.0

    def update(self, x: float, y: float, confidence: float = 1.0):
        """更新目标位置"""
        if confidence < self.conf_th:
            return  # 低置信度丢弃

        t = time.time()
        self.positions.append((t, x, y))

        if len(self.positions) >= 2:
            self._estimate_velocity()

    def _estimate_velocity(self):
        """加权最小二乘速度估计（方案书 7.2 节）"""
        n = len(self.positions)
        ts = np.array([p[0] for p in self.positions])
        xs = np.array([p[1] for p in self.positions])
        ys = np.array([p[2] for p in self.positions])

        # 以最近帧为基准
        t0 = ts[-1]
        ts = ts - t0

        # 加权最小二乘: v = Σ(w_i * t_i * p_i) / Σ(w_i * t_i²)
        w = self.weights[-n:]

        sum_w = np.sum(w)
        sum_wt = np.sum(w * ts)
        sum_wx = np.sum(w * xs)
        sum_wy = np.sum(w * ys)
        sum_wt2 = np.sum(w * ts * ts)

        denom = sum_w * sum_wt2 - sum_wt * sum_wt
        if abs(denom) < 1e-10:
            return

        self.vx = (sum_w * (w * ts * xs).sum() - sum_wt * sum_wx) / denom
        self.vy = (sum_w * (w * ts * ys).sum() - sum_wt * sum_wy) / denom

    def predict(self, travel_time_s: float):
        """
        预测目标在 travel_time_s 后的位置
        travel_time_s: 机械臂到达抓取点所需时间
        返回: (x_pred, y_pred, valid)
        """
        if len(self.positions) < 2:
            return None

        last_x = self.positions[-1][1]
        last_y = self.positions[-1][2]

        px = last_x + self.vx * travel_time_s
        py = last_y + self.vy * travel_time_s

        return (px, py)

    def predict_in_platform(self, travel_time_s: float,
                            platform_cx: float, platform_cy: float,
                            platform_r: float):
        """
        预测拦截点 + 校验是否在旋转平台范围内（方案书 7.2 节）
        返回: (px, py) or None（超出范围）
        """
        pred = self.predict(travel_time_s)
        if pred is None:
            return None

        px, py = pred
        dist = np.hypot(px - platform_cx, py - platform_cy)
        # 允许超出 10% 的容差
        if dist < platform_r * 1.1:
            return (px, py)
        return None

    def speed_px_s(self):
        """当前估计速度 (px/s)"""
        return np.hypot(self.vx, self.vy)

    def age_ms(self):
        """最近一次更新的时间 (ms)"""
        if not self.positions:
            return float('inf')
        return (time.time() - self.positions[-1][0]) * 1000

    def reset(self):
        self.positions.clear()
        self.vx = 0.0
        self.vy = 0.0


# ---- 测试 ----
if __name__ == "__main__":
    tracker = MotionTracker()

    # 模拟圆周运动
    center = np.array([320.0, 240.0])
    radius = 100.0
    omega = np.pi / 2  # 90°/s

    t_start = time.time()
    for i in range(30):
        t = time.time() - t_start
        angle = omega * t
        x = center[0] + radius * np.cos(angle)
        y = center[1] + radius * np.sin(angle)
        tracker.update(x, y)
        time.sleep(0.1)

        if i >= 3:
            pred = tracker.predict(0.5)
            if pred:
                px, py = pred
                # 真实位置
                real_angle = omega * (t + 0.5)
                real_x = center[0] + radius * np.cos(real_angle)
                real_y = center[1] + radius * np.sin(real_angle)
                error = np.hypot(px - real_x, py - real_y)
                print(f"  t={t:.2f}s pred=({px:.0f},{py:.0f}) "
                      f"real=({real_x:.0f},{real_y:.0f}) err={error:.1f}px")
