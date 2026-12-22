"""
ArUco 精对位 — 方案书 11.1 节
下视相机检测 ArUco 标记 → 计算偏移 → 触发底盘微调
精度目标: ≤ ±1mm
"""
import cv2
import numpy as np
from config import ARUCO


class ArUcoAligner:
    """ArUco 标记精对位"""

    def __init__(self, marker_size_mm: float = None):
        self.marker_size_mm = marker_size_mm or ARUCO["marker_size_mm"]

        # 获取字典
        dict_name = ARUCO["dict"]
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, dict_name))
        self.params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(
            self.aruco_dict, self.params)

        # 相机内参（从标定加载）
        self.mtx = None
        self.dist = None

    def load_camera(self, mtx: np.ndarray, dist: np.ndarray):
        self.mtx = mtx
        self.dist = dist

    def detect(self, image: np.ndarray):
        """
        检测 ArUco 标记
        返回: {
            'ids': [id1, id2, ...],
            'corners': [[...], ...],
            'centers': [(cx,cy), ...],
            'pose': (rvec, tvec) or None  # 如果有相机内参
        }
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = self.detector.detectMarkers(gray)

        result = {"ids": [], "corners": [], "centers": [], "pose": None}
        if ids is None:
            return result

        result["ids"] = ids.flatten().tolist()
        result["corners"] = corners

        # 计算每个标记的中心
        for c in corners:
            cx = np.mean(c[0][:, 0])
            cy = np.mean(c[0][:, 1])
            result["centers"].append((float(cx), float(cy)))

        # 姿态估计（需要相机内参）
        if self.mtx is not None and self.dist is not None:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, self.marker_size_mm / 1000,  # → 米
                self.mtx, self.dist)
            result["pose"] = (rvecs, tvecs)

        return result

    def compute_offset(self, image: np.ndarray, target_id: int = 0):
        """
        计算与目标 ArUco 标记的偏移量
        返回: (dx_mm, dy_mm, d_angle_deg)
        """
        result = self.detect(image)

        if target_id not in result["ids"]:
            return None

        idx = result["ids"].index(target_id)
        cx, cy = result["centers"][idx]

        # 图像中心
        h, w = image.shape[:2]
        img_cx, img_cy = w / 2, h / 2

        # 像素偏移
        dx_px = cx - img_cx
        dy_px = cy - img_cy

        # 转换为 mm（需要标定参数）
        if self.mtx is not None:
            fx, fy = self.mtx[0, 0], self.mtx[1, 1]
            # 假设检测距离约 100mm（下视相机到地面）
            z_mm = 100
            dx_mm = dx_px * z_mm / fx
            dy_mm = dy_px * z_mm / fy
        else:
            dx_mm, dy_mm = dx_px, dy_px  # 未标定时返回像素

        # 角度偏差
        d_angle = 0.0
        if result["pose"] is not None:
            rvec = result["pose"][0][idx]
            R, _ = cv2.Rodrigues(rvec)
            d_angle = np.degrees(np.arctan2(R[1, 0], R[0, 0]))

        return {
            "offset_px": (round(dx_px, 1), round(dy_px, 1)),
            "offset_mm": (round(dx_mm, 2), round(dy_mm, 2)),
            "angle_deg": round(d_angle, 2),
            "in_position": abs(dx_mm) < 1.0 and abs(dy_mm) < 1.0,  # ±1mm
        }

    def draw(self, image: np.ndarray, result: dict, offset: dict = None):
        """可视化"""
        img = image.copy()
        if result["ids"]:
            cv2.aruco.drawDetectedMarkers(img, result["corners"],
                                          np.array([[i] for i in result["ids"]]))

        if offset:
            status = "IN POSITION" if offset["in_position"] else "ADJUSTING"
            color = (0, 255, 0) if offset["in_position"] else (0, 0, 255)
            h, w = img.shape[:2]
            cv2.putText(img, f"{status} dx={offset['offset_mm'][0]}mm dy={offset['offset_mm'][1]}mm",
                        (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        return img
