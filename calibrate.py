"""
相机标定工具
- 棋盘格标定
- 保存内参到 config.py
用法:
  python calibrate.py --grid 9x6 --size 25
  （9x6 = 内角点数，25 = 方格边长 mm）
"""
import cv2
import numpy as np
import argparse
from pathlib import Path


def calibrate(grid_w: int = 9, grid_h: int = 6, square_size_mm: float = 25.0,
              save_dir: str = "tools"):
    """
    实时相机标定
    grid_w, grid_h: 棋盘格内角点数
    square_size_mm: 每格实际边长 (mm)
    """
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    objp = np.zeros((grid_h * grid_w, 3), np.float32)
    objp[:, :2] = np.mgrid[0:grid_w, 0:grid_h].T.reshape(-1, 2) * square_size_mm

    obj_points = []   # 世界坐标系 3D 点
    img_points = []   # 图像 2D 点

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    print("[INFO] 按 SPACE 拍照，按 Q 完成标定")
    print(f"[INFO] 需要至少 10 张不同角度的棋盘格照片")

    count = 0
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, (grid_w, grid_h), None)

        display = frame.copy()
        if found:
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            cv2.drawChessboardCorners(display, (grid_w, grid_h), corners2, found)

        cv2.putText(display, f"Captured: {count}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("Calibration", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord(' ') and found:  # 空格拍照
            obj_points.append(objp)
            img_points.append(corners2)
            count += 1
            print(f"  Captured {count} / 10+")
        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

    if count < 5:
        print("[FAIL] 照片不够，至少 5 张")
        return None

    # 标定
    print("[INFO] 计算标定参数...")
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, gray.shape[::-1], None, None)

    print(f"\n[RESULT] 重投影误差: {ret:.4f}")
    print(f"[RESULT] 内参矩阵:\n{mtx}")
    print(f"[RESULT] 畸变系数: {dist.ravel()}")

    # 保存
    save_dir = Path(save_dir)
    save_dir.mkdir(exist_ok=True)
    np.savez(save_dir / "camera_params.npz",
             mtx=mtx, dist=dist, error=ret)
    print(f"\n[OK] Saved to {save_dir / 'camera_params.npz'}")

    return mtx, dist


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--grid", default="9x6")
    parser.add_argument("--size", type=float, default=25.0,
                        help="Square size in mm")
    args = parser.parse_args()

    gw, gh = map(int, args.grid.split("x"))
    calibrate(gw, gh, args.size)
