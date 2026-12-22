"""
视觉推理 — 同心圆靶心 + 色块 + 环数判定 + 机械臂坐标
用法:
  python inference.py                    # 摄像头实时
  python inference.py --image test.jpg   # 单张图片

环数规则：最内圈=10环，向外递减
"""
import cv2
import numpy as np
import argparse
from pathlib import Path

from circle_detector import CircleDetector
from block_detector import BlockDetector


class VisionPipeline:
    """
    同心圆 + 色块 联合检测
    - 靶心定位（10环=最内圈）
    - 色块位置 → 环数判定
    - 像素坐标 → 机械臂世界坐标
    """

    def __init__(self, camera_params: str = None,
                 hand_eye_matrix: str = None,
                 depth_mm: float = 300.0):
        self.circle_det = CircleDetector()
        self.block_det = BlockDetector()
        self.depth_mm = depth_mm  # 相机到靶面的距离

        # 相机内参
        self.mtx, self.dist = None, None
        if camera_params and Path(camera_params).exists():
            data = np.load(camera_params)
            self.mtx = data["mtx"]
            self.dist = data["dist"]

        # 手眼标定矩阵 (相机 → 机械臂基座)
        self.T_cam2base = None
        if hand_eye_matrix and Path(hand_eye_matrix).exists():
            self.T_cam2base = np.load(hand_eye_matrix)

        # 环数与颜色映射（不同颜色物块 → 对应的靶）
        self.color_targets = {}  # {color: target_center_world}

    def process(self, image: np.ndarray):
        """处理一帧"""
        if self.mtx is not None:
            h, w = image.shape[:2]
            image = cv2.undistort(image, self.mtx, self.dist)

        circles = self.circle_det.detect(image)
        blocks = self.block_det.detect(image)

        # 环数判定
        placement = []
        if circles and blocks:
            cx, cy = circles["center"]
            rings = circles["circles"]  # 从外到内排序
            num_rings = len(rings)

            for b in blocks:
                bx, by = b["center"]
                dist_px = np.hypot(bx - cx, by - cy)

                # 判定环数：从内到外，最内圈=10环
                score = 0  # 脱靶
                for i, (_, _, r) in enumerate(reversed(rings)):
                    if dist_px < r:
                        score = 10 - i  # 最内=10, 其次=9...
                        break

                # 计算偏离量 (mm)
                deviation_mm = None
                if self.mtx is not None:
                    mm_per_px = self.depth_mm / self.mtx[0, 0]
                    deviation_mm = dist_px * mm_per_px

                # 世界坐标
                world_xyz = None
                if self.T_cam2base is not None and self.mtx is not None:
                    world_xyz = self._pixel_to_world((bx, by), self.depth_mm)

                placement.append({
                    "block": b,
                    "score": score,
                    "dist_px": round(dist_px, 1),
                    "deviation_mm": round(deviation_mm, 2) if deviation_mm else None,
                    "world_xyz": world_xyz,
                    "hit_10": score == 10,
                })

        return {
            "circles": circles,
            "blocks": blocks,
            "placement": placement,
        }

    def get_grasp_target(self, result: dict, target_color: str):
        """
        获取机械臂抓取/放置目标
        返回: {
            'block_world': (x,y,z),    # 要抓的色块位置
            'target_world': (x,y,z),   # 靶心位置
            'score': int,              # 如果已放置，当前环数
        }
        """
        if not result["circles"]:
            return None

        # 靶心世界坐标
        cx, cy = result["circles"]["center"]
        target_world = self._pixel_to_world((cx, cy), self.depth_mm)

        # 找指定颜色的色块
        block_world = None
        for p in result["placement"]:
            if p["block"]["color"] == target_color:
                block_world = p["world_xyz"]
                break

        if block_world is None:
            return None

        return {
            "block_world": block_world,
            "target_world": target_world,
            "score": None,  # 还未放置
        }

    def _pixel_to_world(self, pixel: tuple, depth_mm: float):
        """像素 → 机械臂世界坐标 (mm)"""
        fx = self.mtx[0, 0]
        fy = self.mtx[1, 1]
        cx_m = self.mtx[0, 2]
        cy_m = self.mtx[1, 2]

        px, py = pixel
        x_cam = (px - cx_m) * depth_mm / fx
        y_cam = (py - cy_m) * depth_mm / fy

        point_cam = np.array([x_cam, y_cam, depth_mm, 1.0])
        point_base = self.T_cam2base @ point_cam

        return tuple(np.round(point_base[:3], 2))

    def draw(self, image: np.ndarray, result: dict):
        """可视化"""
        img = image.copy()

        if result["circles"]:
            img = self.circle_det.draw(img, result["circles"])

        if result["blocks"]:
            img = self.block_det.draw(img, result["blocks"])

        if result["circles"] and result["placement"]:
            cx, cy = result["circles"]["center"]
            rings = result["circles"]["circles"]

            for p in result["placement"]:
                bx, by = p["block"]["center"]
                s = p["score"]

                # 颜色：10环=金，9=红，其他=绿
                if s == 10:
                    line_color = (0, 215, 255)  # 金色
                elif s >= 8:
                    line_color = (0, 0, 255)    # 红色
                else:
                    line_color = (0, 255, 0)    # 绿色

                cv2.line(img, (int(cx), int(cy)), (int(bx), int(by)),
                         line_color, 2)

                label = f"{s}环" if s > 0 else "脱靶"
                dev = f" {p['deviation_mm']}mm" if p['deviation_mm'] else ""
                cv2.putText(img, f"{p['block']['color']}: {label}{dev}",
                            (int(bx) + 15, int(by)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, line_color, 1)

        # 显示靶心坐标
        if result["circles"]:
            cx, cy = result["circles"]["center"]
            target_str = f"Target: ({cx:.1f}, {cy:.1f})"
            if self.T_cam2base is not None:
                w = self._pixel_to_world((cx, cy), self.depth_mm)
                target_str += f" | World: ({w[0]:.1f}, {w[1]:.1f}, {w[2]:.1f})mm"
            cv2.putText(img, target_str, (10, img.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        return img


# ---- 运行入口 ----
def run_webcam(pipeline: VisionPipeline, cam_id: int = 0):
    cap = cv2.VideoCapture(cam_id)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print("[INFO] Press Q to quit, S to print status")
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        result = pipeline.process(frame)
        display = pipeline.draw(frame, result)

        if result["circles"]:
            scores = [p["score"] for p in result["placement"]]
            hit10 = sum(1 for s in scores if s == 10)
            cv2.putText(display, f"10-rings: {hit10}/{len(scores)}",
                        (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 255), 2)

        cv2.imshow("NanoPi M5 Vision", display)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            _print_status(result)

    cap.release()
    cv2.destroyAllWindows()


def run_image(pipeline: VisionPipeline, path: str):
    img = cv2.imread(path)
    result = pipeline.process(img)
    display = pipeline.draw(img, result)

    _print_status(result)
    cv2.imshow("Result", display)
    cv2.waitKey(0)


def _print_status(result: dict):
    """打印当前状态"""
    print("\n" + "=" * 40)
    if result["circles"]:
        cx, cy = result["circles"]["center"]
        print(f"靶心: ({cx:.1f}, {cy:.1f}) px")
    else:
        print("靶心: 未检测到")

    print(f"色块: {len(result['blocks'])}个")
    for p in result["placement"]:
        s = f"{p['score']}环" if p["score"] > 0 else "脱靶"
        dev = f"偏差 {p['deviation_mm']}mm" if p['deviation_mm'] else ""
        w = f"世界 {p['world_xyz']}" if p['world_xyz'] else ""
        print(f"  {p['block']['color']}: {s} | {dev} | {w}")
    print("=" * 40)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", help="单张图片")
    parser.add_argument("--webcam", type=int, default=0)
    parser.add_argument("--camera-params", default="tools/camera_params.npz")
    parser.add_argument("--hand-eye", default="tools/hand_eye_matrix.npy")
    parser.add_argument("--depth", type=float, default=300.0,
                        help="相机到靶面的距离 (mm)")
    args = parser.parse_args()

    pipeline = VisionPipeline(
        camera_params=args.camera_params,
        hand_eye_matrix=args.hand_eye,
        depth_mm=args.depth,
    )

    if args.image:
        run_image(pipeline, args.image)
    else:
        run_webcam(pipeline, args.webcam)
