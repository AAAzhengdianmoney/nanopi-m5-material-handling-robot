"""
视觉总控系统 — 方案书 V3.0
┌─────────────────────────────────────────────┐
│ 前视相机: QR扫码(外部) → 颜色识别 → 动态抓取  │
│ 下视相机: ArUco精对位 → 堆叠校准 (±1mm)      │
│ 输出: 目标世界坐标 → 串口/CAN 发 F407         │
└─────────────────────────────────────────────┘
"""
import cv2
import numpy as np
import json
import time
from pathlib import Path
from dataclasses import dataclass, asdict

from circle_detector import CircleDetector
from block_detector import BlockDetector
from aruco_align import ArUcoAligner
from motion_tracker import MotionTracker
from task_receiver import TaskReceiver, TaskQueue, TaskItem
from config import COLOR, CIRCLE, TARGETS


@dataclass
class VisionOutput:
    """输出给控制层(F407)的视觉结果"""
    timestamp: float
    # 抓取相关
    target_color: str = ""
    grab_x_mm: float = 0.0     # 抓取点世界坐标
    grab_y_mm: float = 0.0
    # 放置相关
    place_x_mm: float = 0.0    # 放置点世界坐标
    place_y_mm: float = 0.0
    offset_x_mm: float = 0.0   # 精对位偏移
    offset_y_mm: float = 0.0
    # 状态
    in_position: bool = False  # ±1mm 到位
    score: int = 0             # 环数（0=脱靶）
    error: str = ""


class VisionSystem:
    """
    完整视觉管线
    ┌──────────┐    ┌──────────┐    ┌──────────┐
    │ 接收任务  │ →  │ 前视搜索  │ →  │ 动态抓取  │
    │ (外部QR) │    │ 颜色+圆  │    │ 运动预测  │
    └──────────┘    └──────────┘    └──────────┘
                                          ↓
    ┌──────────┐    ┌──────────┐    ┌──────────┐
    │ 完成     │ ←  │ 堆叠放置  │ ←  │ 前往目标  │
    └──────────┘    └──────────┘    └──────────┘
    """

    def __init__(self, camera_params: str = "tools/camera_params.npz",
                 hand_eye: str = "tools/hand_eye_matrix.npy"):
        # 检测器
        self.circle_det = CircleDetector()
        self.block_det = BlockDetector()
        self.aruco = ArUcoAligner()
        self.tracker = MotionTracker()
        self.task_receiver = TaskReceiver()

        # 相机
        self.mtx, self.dist = None, None
        self.T_cam2base = None
        self._load_calib(camera_params, hand_eye)

        # 相机映射
        self.cam_front = None
        self.cam_bottom = None

    def _load_calib(self, cam_path: str, he_path: str):
        if Path(cam_path).exists():
            d = np.load(cam_path)
            self.mtx, self.dist = d["mtx"], d["dist"]
            self.aruco.load_camera(self.mtx, self.dist)

        if Path(he_path).exists():
            self.T_cam2base = np.load(he_path)

    # ================================================================
    # Phase 1: 前视 — 搜索目标颜色物料
    # ================================================================
    def search_target(self, image: np.ndarray, target_color: str):
        """
        在旋转平台上搜索指定颜色的物料
        返回: (x_px, y_px, confidence) 或 None
        """
        blocks = self.block_det.detect(image)
        for b in blocks:
            if b["color"].lower() == target_color.lower():
                return (*b["center"], 1.0)
        return None

    # ================================================================
    # Phase 2: 动态抓取 — 预测拦截
    # ================================================================
    def track_and_predict(self, image: np.ndarray, target_color: str,
                          travel_time_s: float = 0.5):
        """
        追踪目标 + 预测拦截点
        travel_time_s: 机械臂从当前位置到抓取点的耗时
        返回: (grab_x_px, grab_y_px, valid)
        """
        target = self.search_target(image, target_color)

        if target:
            x, y, conf = target
            self.tracker.update(x, y, conf)

        pred = self.tracker.predict_in_platform(
            travel_time_s,
            platform_cx=image.shape[1] / 2,
            platform_cy=image.shape[0] / 2,
            platform_r=min(image.shape[:2]) / 2 * 0.9,
        )

        if pred:
            return (*pred, True)
        return (0, 0, False)

    # ================================================================
    # Phase 3: 下视 — ArUco 精对位
    # ================================================================
    def align_to_target(self, image: np.ndarray, target_id: int = 0):
        """
        下视相机精对位
        返回: offset 字典, in_position = True 表示 ±1mm 内
        """
        offset = self.aruco.compute_offset(image, target_id)
        return offset

    # ================================================================
    # Phase 4: 同心圆靶检测 — 环数判定
    # ================================================================
    def score_placement(self, image: np.ndarray):
        """
        检测同心圆靶 + 判定当前放置环数
        返回: (score, center_mm, deviation_mm)
        """
        circles = self.circle_det.detect(image)
        if circles is None:
            return (0, None, None)

        cx, cy = circles["center"]
        # 放置后检测色块在哪个环
        blocks = self.block_det.detect(image)

        # 找离圆心最近的色块
        best_score = 0
        best_dev = None
        for b in blocks:
            bx, by = b["center"]
            dist = np.hypot(bx - cx, by - cy)
            rings = circles["circles"]
            for i, (_, _, r) in enumerate(reversed(rings)):
                if dist < r:
                    score = 10 - i
                    if score > best_score:
                        best_score = score
                        if self.mtx is not None:
                            mm_per_px = 100 / self.mtx[0, 0]  # 100mm高度
                            best_dev = dist * mm_per_px
                    break

        center_mm = None
        if self.T_cam2base is not None and self.mtx is not None:
            center_mm = self._pixel_to_world((cx, cy), 100)

        return (best_score, center_mm, best_dev)

    def _pixel_to_world(self, pixel: tuple, depth_mm: float):
        fx, fy = self.mtx[0, 0], self.mtx[1, 1]
        cx_m, cy_m = self.mtx[0, 2], self.mtx[1, 2]
        px, py = pixel
        x = (px - cx_m) * depth_mm / fx
        y = (py - cy_m) * depth_mm / fy
        p = np.array([x, y, depth_mm, 1.0])
        return tuple(np.round((self.T_cam2base @ p)[:3], 2))

    # ================================================================
    # 总控 — 完整流程
    # ================================================================
    def run_full_pipeline(self, task_queue: TaskQueue):
        """
        完整自动流程（方案书状态机驱动）
        每个任务: 搜索→跟踪→预测→抓取→缓存→前往→对位→放置→评分
        """
        results = []
        start_time = time.time()
        time_limit = TARGETS["total_time_s"]  # 180s

        self.cam_front = cv2.VideoCapture(0)
        self.cam_bottom = cv2.VideoCapture(1)

        while not task_queue.done():
            if time.time() - start_time > time_limit:
                print("[WARN] Time limit reached!")
                break

            task = task_queue.next()
            if task is None:
                break

            print(f"\n[TASK {task_queue.current}] {task.color} → "
                  f"({task.target_x:.1f},{task.target_y:.1f})")

            # ---- Step 1: 搜索 + 动态追踪 ----
            grab_x, grab_y = 0.0, 0.0
            for attempt in range(3):  # 最多重试3次
                ret, frame = self.cam_front.read()
                if not ret:
                    continue

                pred = self.track_and_predict(frame, task.color,
                                              travel_time_s=0.5)
                if pred[2]:  # valid
                    grab_x, grab_y = pred[0], pred[1]
                    print(f"  [GRAB] Predicted: ({grab_x:.0f},{grab_y:.0f})px")
                    break
                time.sleep(0.05)
            else:
                print(f"  [SKIP] Grab failed for {task.color}")
                continue

            # ---- Step 2: 模拟抓取 (实际由机械臂执行) ----
            # 此处输出坐标给 F407

            # ---- Step 3: 前往目标区 + 精对位 ----
            for align_attempt in range(5):
                ret, frame = self.cam_bottom.read()
                if not ret:
                    continue

                offset = self.align_to_target(frame)
                if offset and offset["in_position"]:
                    print(f"  [ALIGN] In position ±1mm")
                    break
                time.sleep(0.1)

            # ---- Step 4: 放置 + 评分 ----
            ret, frame = self.cam_bottom.read()
            if ret:
                score, center_mm, dev_mm = self.score_placement(frame)
                print(f"  [PLACE] Score: {score}环, deviation: {dev_mm}mm")

            results.append({
                "task": task.color,
                "score": score,
                "deviation_mm": dev_mm,
            })

        self.cam_front.release()
        self.cam_bottom.release()

        # 汇总
        total = len(results)
        hit10 = sum(1 for r in results if r.get("score", 0) == 10)
        elapsed = time.time() - start_time
        print(f"\n{'='*40}")
        print(f"Total: {total} items, 10-rings: {hit10}")
        print(f"Time: {elapsed:.1f}s / {time_limit}s")
        return results
