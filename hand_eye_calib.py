"""
手眼标定：相机 → 机械臂坐标系转换
支持两种模式：
  - eye-in-hand: 相机装在机械臂上
  - eye-to-hand: 相机固定在外

用法:
  python hand_eye_calib.py --mode eye-to-hand
"""
import cv2
import numpy as np
from pathlib import Path


class HandEyeCalibration:
    """
    手眼标定
    采集多组 (标定板位姿, 机械臂末端位姿) → 求解变换矩阵
    """

    def __init__(self, grid_size: tuple = (9, 6), square_mm: float = 25):
        self.grid_w, self.grid_h = grid_size
        self.square_mm = square_mm
        self.criteria = (cv2.TERM_CRITERIA_EPS +
                         cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

        # 标定板 3D 点
        self.objp = np.zeros((self.grid_h * self.grid_w, 3), np.float32)
        self.objp[:, :2] = (np.mgrid[0:self.grid_w, 0:self.grid_h]
                            .T.reshape(-1, 2) * square_mm)

    def collect_sample(self, image: np.ndarray, robot_pose: list):
        """
        采集一组样本
        image: 棋盘格图像
        robot_pose: 机械臂末端位姿 [x, y, z, rx, ry, rz] (mm, 度)
        返回: (R_cam2base, t_cam2base) 或 None
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, (self.grid_w, self.grid_h), None)

        if not found:
            return None

        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   self.criteria)

        # 求解 PnP：标定板在相机坐标系下的位姿
        ret, rvec, tvec = cv2.solvePnP(
            self.objp, corners, self._get_camera_matrix(), None)

        if not ret:
            return None

        R_board2cam, _ = cv2.Rodrigues(rvec)
        t_board2cam = tvec.reshape(3, 1)

        # 标定板 → 相机
        T_board2cam = np.eye(4)
        T_board2cam[:3, :3] = R_board2cam
        T_board2cam[:3, 3] = t_board2cam.flatten()

        # 机械臂基座 → 末端
        T_base2gripper = self._robot_pose_to_matrix(robot_pose)

        return T_board2cam, T_base2gripper

    def calibrate(self, samples: list):
        """
        samples: [(T_board2cam, T_base2gripper), ...]
        返回: T_cam2base (相机→机械臂基座的变换矩阵)

        使用 Tsai-Lenz 方法求解 AX = XB
        """
        # 构建 A, B 矩阵（相邻帧之间的相对运动）
        A_list, B_list = [], []
        for i in range(len(samples) - 1):
            T1_cam, T1_robot = samples[i]
            T2_cam, T2_robot = samples[i + 1]

            # A: 相机在相邻帧之间的运动
            A = np.linalg.inv(T2_cam) @ T1_cam
            # B: 机械臂在相邻帧之间的运动
            B = np.linalg.inv(T1_robot) @ T2_robot

            A_list.append(A)
            B_list.append(B)

        # 使用 OpenCV calibrateHandEye
        R_gripper2base, t_gripper2base = cv2.calibrateHandEye(
            [m[:3, :3] for m in A_list],
            [m[:3, 3] for m in A_list],
            [m[:3, :3] for m in B_list],
            [m[:3, 3] for m in B_list],
            method=cv2.CALIB_HAND_EYE_TSAI,
        )

        T_cam2gripper = np.eye(4)
        T_cam2gripper[:3, :3] = R_gripper2base
        T_cam2gripper[:3, 3] = t_gripper2base.flatten()

        # 对于 eye-to-hand，这就是 T_cam2base
        return T_cam2gripper

    def transform_point(self, point_2d: tuple, depth_mm: float,
                        T_cam2base: np.ndarray):
        """
        将像素坐标 + 深度 → 机械臂基座坐标
        point_2d: (px, py) 像素坐标
        depth_mm: 目标点的深度（相机到目标的距离, mm）
        返回: (x, y, z) 机械臂基座坐标系下的坐标 (mm)
        """
        mtx = self._get_camera_matrix()
        fx, fy = mtx[0, 0], mtx[1, 1]
        cx, cy = mtx[0, 2], mtx[1, 2]

        # 像素 → 归一化相机坐标 → 相机 3D 坐标
        px, py = point_2d
        x_cam = (px - cx) * depth_mm / fx
        y_cam = (py - cy) * depth_mm / fy
        z_cam = depth_mm

        point_cam = np.array([x_cam, y_cam, z_cam, 1.0])
        point_base = T_cam2base @ point_cam

        return tuple(point_base[:3].flatten())

    def _get_camera_matrix(self):
        """加载相机内参（从 calibrate.py 的输出）"""
        param_file = Path("tools/camera_params.npz")
        if param_file.exists():
            data = np.load(param_file)
            return data["mtx"]
        # 默认值，需要先运行 calibrate.py
        return np.array([[800, 0, 320], [0, 800, 240], [0, 0, 1]], dtype=np.float32)

    @staticmethod
    def _robot_pose_to_matrix(pose: list):
        """机械臂位姿 [x,y,z,rx,ry,rz] → 4x4 变换矩阵"""
        x, y, z, rx, ry, rz = pose
        # 欧拉角 → 旋转矩阵
        Rx = cv2.Rodrigues(np.array([np.radians(rx), 0, 0]))[0]
        Ry = cv2.Rodrigues(np.array([0, np.radians(ry), 0]))[0]
        Rz = cv2.Rodrigues(np.array([0, 0, np.radians(rz)]))[0]
        R = Rz @ Ry @ Rx

        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        return T


# ---- 标定脚本 ----
if __name__ == "__main__":
    import argparse
    import json

    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default="eye-to-hand",
                        choices=["eye-in-hand", "eye-to-hand"])
    parser.add_argument("--grid", default="9x6")
    parser.add_argument("--square", type=float, default=25.0)
    args = parser.parse_args()

    gw, gh = map(int, args.grid.split("x"))
    calib = HandEyeCalibration((gw, gh), args.square)

    print("=" * 50)
    print("手眼标定采集")
    print("=" * 50)
    print("每步操作：")
    print("1. 移动机械臂到新位置，棋盘格保持在相机视野中")
    print("2. 输入机械臂末端位姿: x y z rx ry rz")
    print("3. 按 SPACE 拍照")
    print("4. 重复 10-15 次")
    print("5. 按 Q 完成标定")
    print()

    cap = cv2.VideoCapture(0)
    samples = []

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, (gw, gh), None)

        display = frame.copy()
        if found:
            cv2.drawChessboardCorners(display, (gw, gh), corners, found)
        cv2.putText(display, f"Samples: {len(samples)}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("Hand-Eye Calibration", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord(' ') and found:
            try:
                print(f"\n--- Sample {len(samples)+1} ---")
                pose_str = input("Robot pose (x y z rx ry rz): ").strip()
                pose = [float(v) for v in pose_str.split()]
                if len(pose) != 6:
                    print("Need 6 values!")
                    continue

                result = calib.collect_sample(frame, pose)
                if result:
                    samples.append(result)
                    print(f"OK! Total: {len(samples)}")
            except ValueError:
                print("Invalid input")
        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

    if len(samples) < 5:
        print(f"[FAIL] Need at least 5 samples, got {len(samples)}")
    else:
        T = calib.calibrate(samples)
        save_path = Path("tools/hand_eye_matrix.npy")
        np.save(save_path, T)
        print(f"\n[OK] T_cam2base saved to {save_path}")
        print(f"Transformation matrix:\n{T}")
