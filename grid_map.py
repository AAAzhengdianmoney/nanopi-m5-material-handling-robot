#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""交互式方格地图 + A* 路径规划 + 摄像头实时画面（R36S / HDMI 显示屏）

用途：在方格地图上标记障碍物、设置起点终点、手动画路径或 A* 自动规划，
      结果以「世界坐标(mm)」形式输出，供机器人控制栈（F407 via CAN）循迹。

交互：
  - 左键点击/拖拽      → 放置/擦除障碍物
  - 右键点击           → 循环设置 起点 → 终点 → 清除该点
  - Shift+左键拖拽     → 手动画一条路径
  - 空格               → 运行 A* 自动规划
  - C                  → 清空障碍物
  - V                  → 切换 地图 ↔ 摄像头实时画面（叠加 NPU 检测框）
  - 工具栏按钮          → 同样的操作（触屏可用）

顶部栏实时显示 SoC 温度。

依赖：python3-pyqt5  opencv-python (cv2)  rknn-toolkit-lite2（NPU 检测）
NPU 模型：/home/pi/vision/npu/best.rknn（YOLOv8, red/blue 2类），与 npu_detect.py 共用
"""

import json
import math
import os
import sys
import threading
import time

# Qt 兼容层：优先 PyQt5，无则 PySide6（npu_env 只有 PySide6）
try:
    from PyQt5 import QtCore, QtGui, QtWidgets
    QT_BACKEND = "PyQt5"
except ImportError:
    from PySide6 import QtCore, QtGui, QtWidgets
    QT_BACKEND = "PySide6"
    # Qt6 命名空间化枚举（QImage.Format_BGR888 → QImage.Format.Format_BGR888）
    QtGui.QImage.Format_BGR888 = QtGui.QImage.Format.Format_BGR888

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

try:
    from serial_panel import SerialPanel
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

try:
    from competition_map import CompetitionMap, N, MM_PER_CELL
    HAS_COMP_MAP = True
except ImportError:
    HAS_COMP_MAP = False

# ---------------------------------------------------------------- 场地配置
# 比赛地图：24×24 栅格，每格 100mm，总场地 2400×2400mm（competition_map.py）
GRID_COLS = N if HAS_COMP_MAP else 32    # 24×24
GRID_ROWS = N if HAS_COMP_MAP else 24
CELL_PX = 20              # 每格像素 → 24×24@20px = 480×480（适配 800×480 窗口）
MM_PER_CELL = MM_PER_CELL if HAS_COMP_MAP else 50.0

# 摄像头（CAM415，复用 fast_detect.py 的 GStreamer 管道）
CAM_DEV = "/dev/video-camera1"
CAM_W, CAM_H = 480, 360

# NPU 检测（V 键摄像头页叠加检测框；模型与 npu_detect.py 共用）
NPU_MODEL = "/home/pi/vision/npu/best.rknn"
INF_W, INF_H = 640, 640     # 推理分辨率
CONF_THRES, NMS_THRES = 0.5, 0.45
CLASSES = ["yellow"]
COLORS = {"yellow": (0, 255, 255)}

try:
    from rknnlite.api import RKNNLite
    HAS_RKNN = True
except ImportError:
    HAS_RKNN = False

# 温度节点
THERMAL_ZONE = "/sys/class/thermal/thermal_zone0"   # soc-thermal


def cell_to_world(col, row):
    """格心 → 世界坐标(mm)，原点左下角 y 向上。"""
    x = (col + 0.5) * MM_PER_CELL
    y = (GRID_ROWS - 1 - row + 0.5) * MM_PER_CELL
    return x, y


def read_soc_temp():
    """读 SoC 温度（°C），失败返回 None。"""
    try:
        with open(os.path.join(THERMAL_ZONE, "temp")) as f:
            return int(f.read().strip()) / 1000.0
    except Exception:
        return None


# ---------------------------------------------------------------- NPU 检测（YOLOv8 后处理，与 npu_detect.py 共用）
def _letterbox(img, new_shape=(INF_W, INF_H), color=(114, 114, 114)):
    shape = img.shape[:2]
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    nu = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw, dh = (new_shape[1] - nu[0]) // 2, (new_shape[0] - nu[1]) // 2
    img = cv2.resize(img, nu, interpolation=cv2.INTER_LINEAR)
    img = cv2.copyMakeBorder(img, dh, dh, dw, dw, cv2.BORDER_CONSTANT, value=color)
    return img, r, (dw, dh)


def _nms(boxes, scores, iou_thres):
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-6)
        order = order[np.where(iou <= iou_thres)[0] + 1]
    return keep


def _postprocess(output, conf_thres=CONF_THRES, iou_thres=NMS_THRES):
    """YOLOv8 输出 [1, 6, 8400] → [(class, conf, x1,y1,x2,y2)] 640 坐标系。全向量化。"""
    pred = np.transpose(output[0][0], (1, 0))  # (8400, 6)
    cs = pred[:, 4:]
    cid = np.argmax(cs, axis=1)
    sc = cs[np.arange(len(cs)), cid]
    m = sc >= conf_thres
    if not m.any():
        return []
    p = pred[m]
    cid, sc = cid[m], sc[m]
    xc, yc, w, h = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
    boxes = np.stack([xc - w / 2, yc - h / 2, xc + w / 2, yc + h / 2], axis=1)
    keep = _nms(boxes, sc, iou_thres)
    return [(CLASSES[cid[i]], sc[i], boxes[i]) for i in keep]


# ---------------------------------------------------------------- A* 算法
def astar(grid, start, goal, allow_diagonal=True):
    """grid: 二维 list[list[bool]]，True=可通行。返回路径列表 [(col,row),...]，含起点终点。"""
    rows, cols = len(grid), len(grid[0])

    def inb(c, r):
        return 0 <= c < cols and 0 <= r < rows

    def passable(c, r):
        return inb(c, r) and grid[r][c]

    if not passable(*start) or not passable(*goal):
        return None

    dirs4 = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
    diag = [(1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    dirs = dirs4 + (diag if allow_diagonal else [])

    open_set = {start}
    came = {}
    g = {start: 0.0}

    def h(p):
        return math.hypot(p[0] - goal[0], p[1] - goal[1])

    f = {start: h(start)}

    while open_set:
        cur = min(open_set, key=lambda p: f.get(p, float("inf")))
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            return path[::-1]

        open_set.remove(cur)
        for dc, dr, cost in dirs:
            nb = (cur[0] + dc, cur[1] + dr)
            if not passable(*nb):
                continue
            if dc != 0 and dr != 0:
                if not (passable(cur[0] + dc, cur[1]) and passable(cur[0], cur[1] + dr)):
                    continue
            ng = g[cur] + cost
            if ng < g.get(nb, float("inf")):
                came[nb] = cur
                g[nb] = ng
                f[nb] = ng + h(nb)
                open_set.add(nb)
    return None


def simplify_path(path, grid):
    """直线可视性简化：只保留拐点。"""
    if not path or len(path) <= 2:
        return path

    def visible(a, b):
        c0, r0 = a
        c1, r1 = b
        dc = c1 - c0
        dr = r1 - r0
        steps = max(abs(dc), abs(dr))
        if steps == 0:
            return True
        for i in range(1, steps + 1):
            t = i / steps
            c = round(c0 + dc * t)
            r = round(r0 + dr * t)
            if not grid[r][c]:
                return False
        return True

    out = [path[0]]
    anchor = 0
    i = 1
    while i < len(path):
        if not visible(path[anchor], path[i]):
            anchor = i - 1
            out.append(path[anchor])
        i += 1
    out.append(path[-1])
    return out


# ---------------------------------------------------------------- 画布
class GridCanvas(QtWidgets.QWidget):
    """示意图画布：视觉层严格复刻 simple_map.py 官方图（连续 mm 坐标），
    逻辑层（障碍/起点终点/A*）仍基于 24×24 网格。"""

    # 示意图尺寸：2400×2400mm 缩放到 400×400px
    VIEW_MM = 2400
    VIEW_PX = 400
    SCALE = VIEW_PX / VIEW_MM   # px/mm ≈ 0.1667

    def __init__(self):
        super().__init__()
        self.cols = GRID_COLS
        self.rows = GRID_ROWS
        self.cell = CELL_PX
        self.comp = CompetitionMap(expand=0) if HAS_COMP_MAP else None
        self.obstacles = set()      # {(col,row)} 手动附加障碍（圆柱=单格障碍）
        self.start = None           # (col,row)
        self.goal = None            # (col,row)
        self.astar_path = []        # [(col,row),...]
        self.manual_path = []       # [(col,row),...]
        self.manual_drawing = False
        self.drag_paint = None      # True=加障碍 / False=擦除
        self.robot = None           # (x_mm, y_mm, angle) 车体真实位置
        self.robot_target = None    # (x_mm, y_mm) 车体目标
        self.robot_mode = False     # 车体模式开关
        self.on_robot_target = None # 回调: (x_mm, y_mm) 下发 MOVE
        self.status_cb = None       # 回调: (str) 状态栏提示
        self.setFixedSize(self.VIEW_PX, self.VIEW_PX)

    # ---- 坐标换算 ----
    def mm_to_px(self, x_mm, y_mm):
        """simple_map 屏幕 mm → canvas px。y 顶部原点，不翻转。"""
        return x_mm * self.SCALE, y_mm * self.SCALE

    def px_to_mm(self, pos):
        """canvas px → simple_map 屏幕 mm。"""
        return pos.x() / self.SCALE, pos.y() / self.SCALE

    def cell_to_px(self, col, row):
        """格坐标 → 格心 canvas px。格派生内容用物理 mm（cell_to_world）再翻转回屏幕 y。"""
        wx, wy = cell_to_world(col, row)       # 物理 mm（y 底部向上）
        sy = self.VIEW_MM - wy                  # 翻转回屏幕 y（顶部原点）
        return self.mm_to_px(wx, sy)

    def cell_at(self, pos):
        """canvas pos → (col,row)。canvas 顶=row0，不翻转。"""
        mx, my = self.px_to_mm(pos)
        col = int(mx // 100)
        row = int(my // 100)
        if 0 <= col < self.cols and 0 <= row < self.rows:
            return col, row
        return None

    # 比赛地图上的格子是否可通行
    def comp_passable(self, col, row):
        if self.comp is not None:
            return self.comp.passable(col, row)
        return (col, row) not in self.obstacles

    def toggle_obstacle(self, cell):
        # 比赛模式下，障碍由 comp 地图决定，手动点击不覆盖；仅作临时标记
        self.obstacles.discard(cell) if cell in self.obstacles else self.obstacles.add(cell)
        self.update()

    def cycle_point(self, cell):
        if self.start == cell:
            self.start = None
        elif self.goal == cell:
            self.goal = None
        elif self.start is None:
            self.start = cell
        elif self.goal is None:
            self.goal = cell
        else:
            self.start, self.goal = None, None
        self.update()

    def clear_obstacles(self):
        self.obstacles.clear()
        self.astar_path = []
        self.manual_path = []
        self.update()

    # ---- 禁入区域判定（禁止区/粗加工区/原料转盘圆弧）----
    TURNTABLE_CENTER = (1200, 2465)   # 原料转盘圆心（世界 mm，y 底部向上）
    TURNTABLE_R = 150

    def forbidden(self, col, row):
        """格是否禁入：禁止区/粗加工区/原料转盘圆弧/手动障碍。"""
        if self.comp is None:
            return (col, row) in self.obstacles
        kind = self.comp.kind[col][row]
        if kind in (self.comp.OBST_RAW, self.comp.PROCESS):
            return True
        # 原料转盘圆弧：格心到圆心距离 < r
        wx, wy = cell_to_world(col, row)
        cx, cy = self.TURNTABLE_CENTER
        if (wx - cx) ** 2 + (wy - cy) ** 2 < self.TURNTABLE_R ** 2:
            return True
        return (col, row) in self.obstacles

    # ---- 车体状态 ----
    ROBOT_W = 280      # mm
    ROBOT_H = 285
    ROBOT_SAFE = 140   # 默认安全间距（车体半宽）

    def set_robot(self, x_mm, y_mm, angle_deg=0):
        """F407 回传：更新车体真实位置（世界 mm，y 底部向上）。"""
        self.robot = (float(x_mm), float(y_mm), float(angle_deg))
        self.update()

    def set_robot_target(self, x_mm, y_mm):
        """图上下发：设车体目标（世界 mm）。"""
        self.robot_target = (float(x_mm), float(y_mm))
        self.update()

    def robot_collides(self, x_mm, y_mm, angle_deg=0):
        """车体 280×285 矩形（带角度）是否触碰禁入区/越界。密集采样判定。"""
        import math as _m
        hw, hh = self.ROBOT_W / 2, self.ROBOT_H / 2
        a = _m.radians(angle_deg)
        ca, sa = _m.cos(a), _m.sin(a)
        step = 25
        for dy in range(-int(hh), int(hh) + 1, step):
            for dx in range(-int(hw), int(hw) + 1, step):
                # 旋转：局部(dx,dy) → 世界偏移
                wx = x_mm + dx * ca - dy * sa
                wy = y_mm + dx * sa + dy * ca
                if wx < 0 or wx > 2400 or wy < 0 or wy > 2400:
                    return True
                col = int(wx // 100)
                row = int((2400 - wy) // 100)
                if 0 <= col < self.cols and 0 <= row < self.rows:
                    if self.forbidden(col, row):
                        return True
        return False

    def set_startstop(self, col, row):
        """右键在可通行格设起点/终点（禁入区不可设）。"""
        if self.comp is not None and self.forbidden(col, row):
            return False
        self.cycle_point((col, row))
        return True

    def clear_all(self):
        self.clear_obstacles()
        self.start = None
        self.goal = None
        self.update()

    def run_astar(self):
        if self.start is None or self.goal is None:
            QtWidgets.QMessageBox.information(self, "提示", "请先用右键设置起点和终点")
            return
        grid = self.grid_array()
        start = self._snap_passable(self.start, grid)
        goal = self._snap_passable(self.goal, grid)
        if start is None or goal is None:
            self.astar_path = []
            QtWidgets.QMessageBox.warning(self, "无路径", "起点/终点附近无可用路径")
            return
        path = astar(grid, start, goal)
        if path is None:
            self.astar_path = []
            QtWidgets.QMessageBox.warning(self, "无路径", "起点到终点之间被障碍物隔断")
        else:
            self.astar_path = simplify_path(path, grid)
        self.update()

    def _snap_passable(self, cell, grid):
        """cell 若不可通行，BFS 找最近可通行格；返回可通行格坐标。"""
        from collections import deque
        if 0 <= cell[1] < self.rows and 0 <= cell[0] < self.cols and grid[cell[1]][cell[0]]:
            return cell
        q = deque([cell])
        seen = {cell}
        while q:
            c, r = q.popleft()
            for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                nc, nr = c + dc, r + dr
                if 0 <= nc < self.cols and 0 <= nr < self.rows and (nc, nr) not in seen:
                    if grid[nr][nc]:
                        return nc, nr
                    seen.add((nc, nr))
                    q.append((nc, nr))
        return None

    def grid_array(self):
        """返回 A* 输入：二维 list[list[bool]]，True=可通行。

        禁入区（禁止区/粗加工区/原料转盘圆弧/手动障碍）不可通行；
        再按车体安全间距 ROBOT_SAFE 做等效腐蚀，保证规划的路径车体能走。
        """
        g = [[True] * self.cols for _ in range(self.rows)]
        for c in range(self.cols):
            for r in range(self.rows):
                if self.comp is not None and self.forbidden(c, r):
                    g[r][c] = False
                elif (c, r) in self.obstacles:
                    g[r][c] = False
        # 等效腐蚀：可通行格到禁入区距离 < ROBOT_SAFE → 不可通行
        safe = self.ROBOT_SAFE
        eroded = [[False] * self.cols for _ in range(self.rows)]
        reach = max(1, safe // 100 + 1)
        for c in range(self.cols):
            for r in range(self.rows):
                if not g[r][c]:
                    continue
                too_close = False
                wc, wr = cell_to_world(c, r)
                lo_c, hi_c = max(0, c - reach), min(self.cols - 1, c + reach)
                lo_r, hi_r = max(0, r - reach), min(self.rows - 1, r + reach)
                for cc in range(lo_c, hi_c + 1):
                    for rr in range(lo_r, hi_r + 1):
                        if g[rr][cc]:
                            continue
                        wcc, wrr = cell_to_world(cc, rr)
                        if ((wc - wcc) ** 2 + (wr - wrr) ** 2) ** 0.5 < safe:
                            too_close = True
                            break
                    if too_close:
                        break
                eroded[r][c] = not too_close
        return eroded

    def waypoints(self):
        path = self.astar_path if self.astar_path else self.manual_path
        return [cell_to_world(c, r) for c, r in path]

    # ---- 鼠标 ----
    def mousePressEvent(self, e):
        cell = self.cell_at(e.pos())
        if cell is None:
            return
        if e.button() == QtCore.Qt.RightButton:
            if self.comp is not None and self.forbidden(*cell):
                self.update()
                return
            self.cycle_point(cell)
        elif e.button() == QtCore.Qt.LeftButton:
            if self.robot_mode:
                # 车体模式：左键单击设车体目标并下发
                wx, wy = cell_to_world(*cell)
                if self.robot_collides(wx, wy, 0):
                    self.status_cb("目标点禁止驶入（禁入区/越界）")
                else:
                    self.set_robot_target(wx, wy)
                    if self.on_robot_target:
                        self.on_robot_target(wx, wy)
                    if self.status_cb:
                        self.status_cb(f"车体目标: ({wx:.0f},{wy:.0f}) mm")
                self.update()
                return
            if e.modifiers() & QtCore.Qt.ShiftModifier:
                self.manual_drawing = True
                self.manual_path = [cell]
                self.astar_path = []
            else:
                self.drag_paint = cell not in self.obstacles
                self.toggle_obstacle(cell)
        self.update()

    def mouseMoveEvent(self, e):
        cell = self.cell_at(e.pos())
        if cell is None:
            return
        if self.robot_mode:
            return  # 车体模式：禁用拖动
        if self.manual_drawing:
            if not self.manual_path or self.manual_path[-1] != cell:
                self.manual_path.append(cell)
            self.update()
        elif self.drag_paint is not None:
            if self.drag_paint and cell not in self.obstacles:
                self.obstacles.add(cell)
                self.update()
            elif not self.drag_paint and cell in self.obstacles:
                self.obstacles.discard(cell)
                self.update()

    def mouseReleaseEvent(self, e):
        self.manual_drawing = False
        self.drag_paint = None

    def keyPressEvent(self, e):
        if e.key() == QtCore.Qt.Key_Space:
            self.run_astar()
        elif e.key() == QtCore.Qt.Key_C:
            self.clear_obstacles()

    # ---- 绘制：复刻 simple_map.py 官方示意图 ----
    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        # 背景
        p.fillRect(self.rect(), QtGui.QColor("#f5f5f0"))
        self._draw_field(p)
        self._draw_zones(p)
        if self.comp is not None:
            self._draw_comp_overlay(p)
        # 手动障碍（格→px）
        p.setBrush(QtGui.QColor("#3a3a3a"))
        p.setPen(QtCore.Qt.NoPen)
        for c, r in self.obstacles:
            px, py = self.cell_to_px(c, r)
            s = self.SCALE * 100
            p.drawRect(QtCore.QRectF(px - s / 2, py - s / 2, s, s))
        # 路径
        if self.astar_path:
            self._draw_path(p, self.astar_path, QtGui.QColor("#27ae60"))
        if self.manual_path:
            self._draw_path(p, self.manual_path, QtGui.QColor("#2980b9"))
        # 起点/终点
        if self.start:
            self._draw_marker(p, self.start, "S", QtGui.QColor("#27ae60"))
        if self.goal:
            self._draw_marker(p, self.goal, "G", QtGui.QColor("#e74c3c"))
        # 车体（最后画，压过路径/标记）
        if self.robot_target:
            tx, ty = self.robot_target
            self._draw_robot(p, (tx, ty, 0), QtGui.QColor(0, 120, 255, 120))
        if self.robot:
            self._draw_robot(p, self.robot, QtGui.QColor("#ff9800"))

    def _world_to_px(self, x_mm, y_mm):
        """世界 mm（y 底部向上）→ canvas px。"""
        return self.mm_to_px(x_mm, self.VIEW_MM - y_mm)

    def _draw_robot(self, p, state, color):
        """画车体 280×285 矩形。state=(x_mm, y_mm, angle)。"""
        import math as _m
        x_mm, y_mm, angle = state
        px, py = self._world_to_px(x_mm, y_mm)
        s = self.SCALE
        hw, hh = self.ROBOT_W / 2 * s, self.ROBOT_H / 2 * s
        p.save()
        p.translate(px, py)
        p.rotate(-_m.degrees(angle))   # 物理y向上 vs 屏幕y向下 → 取负
        p.setBrush(QtGui.QColor(color))
        p.setPen(QtGui.QPen(QtGui.QColor("#333333"), 1))
        p.drawRect(QtCore.QRectF(-hw, -hh, self.ROBOT_W * s, self.ROBOT_H * s))
        # 前向指示线（车头）
        p.setPen(QtGui.QPen(QtGui.QColor("#000000"), 2))
        p.drawLine(QtCore.QPointF(0, 0), QtCore.QPointF(self.ROBOT_W / 2 * s, 0))
        p.restore()

    def _draw_field(self, p):
        """场地外框 + 100mm 辅助线 + 24 格边界 + 尺寸刻度。"""
        w = self.VIEW_MM * self.SCALE
        s = self.SCALE
        # 场地底色 + 外框
        p.setPen(QtGui.QPen(QtGui.QColor("#333333"), 2))
        p.setBrush(QtGui.QColor("#e8e8e0"))
        p.drawRect(QtCore.QRectF(0, 0, w, w))
        # 100mm 辅助线（浅）+ 24 格边界（每 100mm 一条 = 同一组线，用粗细区分）
        for i in range(25):
            v = i * 100 * s
            if i % 5 == 0:   # 500mm 主线
                p.setPen(QtGui.QPen(QtGui.QColor("#bbbbbb"), 1))
            else:
                p.setPen(QtGui.QPen(QtGui.QColor("#e0ddd4"), 1))
            p.drawLine(QtCore.QPointF(v, 0), QtCore.QPointF(v, w))
            p.drawLine(QtCore.QPointF(0, v), QtCore.QPointF(w, v))
        # 尺寸刻度（500mm 间隔，字号 7px 可读）
        p.setPen(QtGui.QPen(QtGui.QColor("#888888"), 1))
        font = QtGui.QFont(); font.setPixelSize(7)
        p.setFont(font)
        for i in range(0, 25, 5):
            v = i * 100 * s
            p.drawText(QtCore.QPointF(v + 2, 8), str(i * 100))
            p.drawText(QtCore.QPointF(2, v + 8), str(i * 100))

    def _draw_zones(self, p):
        """官方示意图区域：禁止区/启停区/暂存区/粗加工区/原料转盘/二维码板。"""
        s = self.SCALE
        mm = self.mm_to_px

        def rect(x0, y0, x1, y1):
            return QtCore.QRectF(*mm(x0, y0), (x1 - x0) * s, (y1 - y0) * s)

        def dot(x, y, r_mm=25):
            cx, cy = mm(x, y)
            r = r_mm * s
            p.setBrush(QtGui.QColor("#000088"))
            p.setPen(QtCore.Qt.NoPen)
            p.drawEllipse(QtCore.QPointF(cx, cy), r, r)

        # 禁止区 1-4（黄底，450×450）
        p.setBrush(QtGui.QColor("#ffffcc"))
        p.setPen(QtGui.QPen(QtGui.QColor("#000088"), 1))
        for zx, zy in [(550, 550), (1400, 550), (550, 1400), (1400, 1400)]:
            p.drawRect(rect(zx, zy, zx + 450, zy + 450))
        # 禁止区标签
        p.setPen(QtGui.QPen(QtGui.QColor("#000088"), 1))
        font = QtGui.QFont(); font.setBold(True); font.setPixelSize(10)
        p.setFont(font)
        for name, zx, zy in [("禁止区1", 550, 550), ("禁止区2", 1400, 550),
                             ("禁止区3", 550, 1400), ("禁止区4", 1400, 1400)]:
            cx, cy = mm(zx + 225, zy + 225)
            p.drawText(QtCore.QRectF(cx - 40, cy - 6, 80, 12),
                       QtCore.Qt.AlignCenter, name)

        # 启停区 1/2（蓝底，300×300）
        p.setBrush(QtGui.QColor("#0000ff"))
        p.setPen(QtGui.QPen(QtGui.QColor("#000088"), 1))
        for zy in [0, 2100]:
            p.drawRect(rect(2100, zy, 2400, zy + 300))
        p.setPen(QtGui.QColor("white"))
        font2 = QtGui.QFont(); font2.setBold(True); font2.setPixelSize(9)
        p.setFont(font2)
        for name, zy in [("启停区1", 0), ("启停区2", 2100)]:
            cx, cy = mm(2250, zy + 150)
            p.drawText(QtCore.QRectF(cx - 40, cy - 5, 80, 10),
                       QtCore.Qt.AlignCenter, name)

        # 暂存区（白底竖条，左边缘，3 圆点）
        p.setBrush(QtGui.QColor("#ffffff"))
        p.setPen(QtGui.QPen(QtGui.QColor("#000088"), 1))
        p.drawRect(rect(0, 910, 150, 1490))
        p.setPen(QtGui.QColor("#000088"))
        font3 = QtGui.QFont(); font3.setBold(True); font3.setPixelSize(9)
        p.setFont(font3)
        p.drawText(QtCore.QRectF(*mm(2, 1050), 60, 400),
                   QtCore.Qt.AlignLeft, "暂存区")
        for i in (-1, 0, 1):
            dot(75, 1200 + i * 150)

        # 粗加工区（白底横条，底部，3 圆点）
        p.setBrush(QtGui.QColor("#ffffff"))
        p.setPen(QtGui.QPen(QtGui.QColor("#000088"), 1))
        p.drawRect(rect(910, 2250, 1490, 2400))
        p.setPen(QtGui.QColor("#000088"))
        p.setFont(font3)
        p.drawText(QtCore.QRectF(1120 * s, 2262 * s, 240, 12),
                   QtCore.Qt.AlignCenter, "粗加工区")
        for i in (-1, 0, 1):
            dot(1200 + i * 100, 2325)

        # 原料转盘（顶部中央，圆 + 3 圆点）
        cx, cy = mm(1200, -65)
        r = 150 * s
        p.setBrush(QtGui.QColor("#e8e8e0"))
        p.setPen(QtGui.QPen(QtGui.QColor("#000088"), 2))
        p.drawEllipse(QtCore.QPointF(cx, cy), r, r)
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor("#000088"))
        for tx, ty in [(1200 - 50, -65 - 30), (1200 + 50, -65 - 30), (1200, -65 + 50)]:
            tpx, tpy = mm(tx, ty)
            tr = 15 * s
            p.drawEllipse(QtCore.QPointF(tpx, tpy), tr, tr)
        p.setPen(QtGui.QColor("#000088"))
        p.setFont(font3)
        p.drawText(QtCore.QRectF(770 * s, -150 * s, 260, 12),
                   QtCore.Qt.AlignCenter, "原料区")

        # 二维码板（右侧竖线）
        qx, qy1 = mm(2400, 1100)
        qy2 = 1300 * s
        p.setPen(QtGui.QPen(QtGui.QColor("#000000"), 3))
        p.drawLine(QtCore.QPointF(qx, qy1), QtCore.QPointF(qx, qy2))

    def _draw_comp_overlay(self, p):
        """叠加目标点红点（禁入区域由 grid_array 处理，不再画膨胀区）。"""
        p.setBrush(QtGui.QColor("#e74c3c"))
        p.setPen(QtCore.Qt.NoPen)
        for c, r, lab in self.comp.targets:
            px, py = self.cell_to_px(c, r)
            p.drawEllipse(QtCore.QPointF(px, py), 3, 3)

    def _draw_path(self, p, path, color):
        p.setPen(QtGui.QPen(QtGui.QColor(color), 2))
        pts = []
        for c, r in path:
            px, py = self.cell_to_px(c, r)
            pts.append(QtCore.QPointF(px, py))
        for i in range(len(pts) - 1):
            p.drawLine(pts[i], pts[i + 1])

    def _draw_marker(self, p, cell, text, color):
        px, py = self.cell_to_px(*cell)
        r = self.SCALE * 45
        p.setBrush(QtGui.QColor(color))
        p.setPen(QtCore.Qt.NoPen)
        p.drawEllipse(QtCore.QPointF(px, py), r, r)
        p.setPen(QtGui.QColor("white"))
        font = QtGui.QFont()
        font.setBold(True)
        font.setPixelSize(12)
        p.setFont(font)
        p.drawText(QtCore.QRectF(px - r, py - r, r * 2, r * 2),
                   QtCore.Qt.AlignCenter, text)


# ---------------------------------------------------------------- 摄像头画面（叠加 NPU 检测框）
class CameraWidget(QtWidgets.QWidget):
    """实时摄像头画面，叠加 NPU YOLO 检测框。抓帧与推理都在后台线程，QTimer 刷屏。"""

    def __init__(self):
        super().__init__()
        self.cap = None
        self.running = False
        self.lock = threading.Lock()
        self.latest = None
        self.dets = []          # 最近一次检测结果 [(cls, conf, box)]
        self.fps = 0            # 摄像头帧率
        self.infer_ms = 0       # 推理耗时 ms
        self.has_npu = False
        self._rknn = None
        self._npu_fail = False  # NPU 不可用时只显示纯画面

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.label = QtWidgets.QLabel("摄像头未开启")
        self.label.setAlignment(QtCore.Qt.AlignCenter)
        self.label.setStyleSheet("background:#000; color:#888; font-size:18px;")
        layout.addWidget(self.label)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh)

    def _load_npu(self):
        if not HAS_RKNN:
            return False
        try:
            self._rknn = RKNNLite()
            if self._rknn.load_rknn(NPU_MODEL) != 0:
                return False
            # 双核推理（RK3576 双核 NPU），比单核快 ~25%
            core = getattr(RKNNLite, "NPU_CORE_0_1", RKNNLite.NPU_CORE_0)
            if self._rknn.init_runtime(core_mask=core) != 0:
                return False
            return True
        except Exception:
            self._rknn = None
            return False

    def start(self):
        if self.running:
            return
        if not HAS_CV2:
            self.label.setText("未安装 cv2，无法显示摄像头")
            return
        # 优先 V4L2 直连（npu_env 的 OpenCV 无 GStreamer）；失败再试 GStreamer 管道
        try:
            self.cap = cv2.VideoCapture(CAM_DEV, cv2.CAP_V4L2)
            if self.cap.isOpened():
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)
        except Exception:
            self.cap = None
        if self.cap is None or not self.cap.isOpened():
            pipe = (f"v4l2src device={CAM_DEV} ! "
                    f"video/x-raw,format=NV12,width={CAM_W},height={CAM_H},framerate=30/1 ! "
                    f"videoconvert ! appsink")
            try:
                self.cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
            except Exception as ex:
                self.label.setText(f"打开摄像头失败: {ex}")
                self.cap = None
                return
        if self.cap is None or not self.cap.isOpened():
            self.label.setText("摄像头打开失败（设备占用或未接入？）")
            self.cap = None
            return

        # 首次进入尝试加载 NPU 模型（失败则只显示纯画面）
        if not self.has_npu and not self._npu_fail:
            self.has_npu = self._load_npu()
            if not self.has_npu:
                self._npu_fail = True

        self.running = True
        self._thread = threading.Thread(target=self._grab_loop, daemon=True)
        self._thread.start()
        self._infer_thread = threading.Thread(target=self._infer_loop, daemon=True)
        self._infer_thread.start()
        self.timer.start(33)   # ~30fps
        self.label.setText("")

    def stop(self):
        self.running = False
        self.timer.stop()
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        self.latest = None
        self.dets = []
        self.has_npu = False
        self._rknn = None

    def _grab_loop(self):
        """抓帧线程：只读摄像头，存最新帧。推理在 _infer_loop 并行做。"""
        fps_n, fps_t0 = 0, time.time()
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                continue
            fps_n += 1
            if fps_n % 20 == 0:
                self.fps = 20 / (time.time() - fps_t0)
                fps_t0, fps_n = time.time(), 0
            with self.lock:
                self.latest = frame

    def _infer_loop(self):
        """推理线程：取最新帧跑 NPU，结果存 dets。"""
        while self.running:
            with self.lock:
                frame = self.latest
            if frame is None:
                time.sleep(0.005)
                continue
            dets, ms = self._infer(frame)
            with self.lock:
                self.dets = dets
                self.infer_ms = ms

    def _infer(self, frame):
        """返回 (检测列表, 推理ms)。NPU 未加载/推理失败 → ([], 0)。"""
        if not self.has_npu or self._rknn is None:
            return [], 0
        try:
            t0 = time.time()
            img, ratio, (dw, dh) = _letterbox(frame)
            img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            outputs = self._rknn.inference(
                inputs=[img_rgb[None, ...]], data_format="nhwc")
            dets = _postprocess(outputs, CONF_THRES, NMS_THRES)
            # 还原到原图坐标
            out = []
            for cls, conf, box in dets:
                x1, y1, x2, y2 = box
                x1 = (x1 - dw) / ratio
                y1 = (y1 - dh) / ratio
                x2 = (x2 - dw) / ratio
                y2 = (y2 - dh) / ratio
                out.append((cls, conf, (x1, y1, x2, y2)))
            return out, (time.time() - t0) * 1000
        except Exception:
            return [], 0

    def _refresh(self):
        with self.lock:
            frame, dets, infer_ms, fps = self.latest, self.dets, self.infer_ms, self.fps
        if frame is None:
            return
        vis = frame.copy()
        for cls, conf, (x1, y1, x2, y2) in dets:
            p1 = (max(0, int(x1)), max(0, int(y1)))
            p2 = (min(CAM_W, int(x2)), min(CAM_H, int(y2)))
            cl = COLORS.get(cls, (0, 255, 0))
            cv2.rectangle(vis, p1, p2, cl, 2)
            cv2.putText(vis, f"{cls} {conf:.2f}", (p1[0], max(12, p1[1] - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, cl, 2)
        # 状态角标：模型/目标数/耗时
        if not self.has_npu:
            status = "NPU 未加载"
            color = (0, 0, 255)
        elif not dets:
            status = f"{int(fps)}fps 未检测到目标 ({infer_ms:.0f}ms)"
            color = (200, 200, 200)
        else:
            status = f"{int(fps)}fps {len(dets)}目标 ({infer_ms:.0f}ms)"
            color = (0, 255, 0)
        cv2.putText(vis, status, (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        h, w, ch = vis.shape
        img = QtGui.QImage(vis.data, w, h, ch * w, QtGui.QImage.Format_BGR888)
        self.label.setPixmap(QtGui.QPixmap.fromImage(img).scaled(
            self.label.size(), QtCore.Qt.KeepAspectRatio,
            QtCore.Qt.SmoothTransformation))


# ---------------------------------------------------------------- 主窗口
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("方格地图 · 路径规划 (R36S/HDMI)")
        self.canvas = GridCanvas()
        self.camera = CameraWidget()
        self.serial = SerialPanel() if HAS_SERIAL else None
        # 车体回调接线
        self.canvas.on_robot_target = self._send_move_to_serial
        self.canvas.status_cb = lambda s: self.status.setText(s)
        if self.serial is not None:
            self.serial.rx_line.connect(self._on_serial_line)

        central = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(central)

        # 顶部工具栏
        bar = QtWidgets.QHBoxLayout()
        for text, slot, tip in [
            ("规划路径 A*", self.canvas.run_astar, "根据障碍物自动规划最短路径 (空格)"),
            ("导出路径", self.export_path, "把路径点写成 JSON (mm)"),
            ("串口发路径", self.send_path_to_serial, "把路径点通过串口逐点发送"),
            ("清空障碍", self.canvas.clear_obstacles, "清除手动障碍和路径 (C)"),
            ("全部清空", self.canvas.clear_all, "清除所有内容"),
        ]:
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            bar.addWidget(b)

        # 车体模式开关（开启后左键点击=设车体目标并下发 MOVE）
        self.robot_btn = QtWidgets.QPushButton("车体模式")
        self.robot_btn.setCheckable(True)
        self.robot_btn.setToolTip("开启后左键点击地图=设车体目标并下发 MOVE x,y")
        self.robot_btn.toggled.connect(self._toggle_robot_mode)
        bar.addWidget(self.robot_btn)

        bar.addStretch(1)
        self.view_btn = QtWidgets.QPushButton("切换摄像头 (V)")
        self.view_btn.clicked.connect(self.toggle_view)
        bar.addWidget(self.view_btn)

        if self.serial is not None:
            self.serial_btn = QtWidgets.QPushButton("串口 (U)")
            self.serial_btn.clicked.connect(self.toggle_serial)
            bar.addWidget(self.serial_btn)

        self.temp_label = QtWidgets.QLabel("--°C")
        self.temp_label.setStyleSheet("font-weight:bold; padding:0 6px;")
        bar.addWidget(self.temp_label)
        v.addLayout(bar)

        # 提示行
        hint = QtWidgets.QLabel(
            "左键点/拖=标障碍  右键=起点→终点  Shift+左键拖=手动画线  "
            "空格=规划  C=清障碍  V=摄像头  U=串口  车体模式=设目标下发")
        hint.setStyleSheet("font-size:11px; color:#555;")
        v.addWidget(hint)

        # 视图堆叠：0=地图，1=摄像头，2=串口
        # 地图页：canvas 400×400 用水平+垂直居中容器包裹（QStackedWidget 默认靠左上）
        map_wrap = QtWidgets.QWidget()
        map_lay = QtWidgets.QHBoxLayout(map_wrap)
        map_lay.addStretch(1)
        map_lay.addWidget(self.canvas)
        map_lay.addStretch(1)
        self.stack = QtWidgets.QStackedWidget()
        self.stack.addWidget(map_wrap)
        self.stack.addWidget(self.camera)
        if self.serial is not None:
            self.stack.addWidget(self.serial)
        v.addWidget(self.stack)

        self.status = QtWidgets.QLabel()
        v.addWidget(self.status)
        self.canvas.mouseMoveEvent = self._wrap_mouse(self.canvas.mouseMoveEvent)

        self.setCentralWidget(central)
        self.canvas.setFocusPolicy(QtCore.Qt.StrongFocus)
        # 适配 800×480 显示屏（比赛用 HDMI 800×480）
        self.resize(800, 480)

        # 温度定时刷新
        self.temp_timer = QtCore.QTimer(self)
        self.temp_timer.timeout.connect(self._refresh_temp)
        self.temp_timer.start(2000)
        self._refresh_temp()

    # ---- 视图切换 ----
    def toggle_view(self):
        if self.stack.currentIndex() == 0:
            self.camera.start()
            self.stack.setCurrentIndex(1)
            self.view_btn.setText("切回地图 (V)")
            self.camera.setFocus()
        elif self.stack.currentIndex() == 2:
            self.camera.stop()
            self.stack.setCurrentIndex(0)
            self.view_btn.setText("切换摄像头 (V)")
            self.canvas.setFocus()
        else:
            self.camera.stop()
            self.stack.setCurrentIndex(0)
            self.view_btn.setText("切换摄像头 (V)")
            self.canvas.setFocus()

    def toggle_serial(self):
        if self.serial is None:
            return
        if self.stack.currentIndex() == 2:
            self.stack.setCurrentIndex(0)
            self.serial_btn.setText("串口 (U)")
            self.canvas.setFocus()
            QtCore.QTimer.singleShot(50, self._grab_kb)
        else:
            self.camera.stop()
            self.stack.setCurrentIndex(2)
            self.serial_btn.setText("地图 (U)")
            # 释放键盘抓取，让发送输入框能正常打字
            self.release_keyboard_if_serial()
            self.serial.setFocus()
            # 聚焦到发送输入框，让键盘能直接打字
            QtCore.QTimer.singleShot(50, self.serial.send_edit.setFocus)

    def _refresh_temp(self):
        t = read_soc_temp()
        if t is not None:
            self.temp_label.setText(f"SoC {t:.0f}°C")
        else:
            self.temp_label.setText("--°C")

    # ---- 键盘（无 WM 时 grabKeyboard 强制抓键）----
    def showEvent(self, e):
        super().showEvent(e)
        QtCore.QTimer.singleShot(100, self._grab_kb)

    def _grab_kb(self):
        # 只在非串口页时抓键盘（串口页要留焦点给输入框打字）
        try:
            if self.stack.currentIndex() != 2:
                self.grabKeyboard()
                self.canvas.setFocus()
        except Exception:
            pass

    def release_keyboard_if_serial(self):
        # 串口页释放键盘抓取，让 QLineEdit 能收到输入
        try:
            self.releaseKeyboard()
        except Exception:
            pass

    def keyPressEvent(self, e):
        k = e.key()
        if k == QtCore.Qt.Key_V:
            self.toggle_view()
        elif k == QtCore.Qt.Key_U and self.serial is not None:
            self.toggle_serial()
        elif self.stack.currentIndex() == 0:
            # 地图页：把按键转发给画布
            self.canvas.keyPressEvent(e)
        else:
            super().keyPressEvent(e)

    # ---- 鼠标状态栏 ----
    def _wrap_mouse(self, fn):
        def wrapped(e):
            fn(e)
            c = self.canvas.cell_at(e.pos())
            if c:
                x, y = cell_to_world(*c)
                self.status.setText(f"格 ({c[0]},{c[1]})  世界 ({x:.0f},{y:.0f}) mm")
        return wrapped

    def export_path(self):
        wp = self.canvas.waypoints()
        if not wp:
            QtWidgets.QMessageBox.information(self, "提示", "当前没有路径（先规划或手动绘制）")
            return
        data = {"unit": "mm", "count": len(wp),
                "waypoints": [{"x": round(x, 1), "y": round(y, 1)} for x, y in wp]}
        out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "path_waypoints.json")
        with open(out, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        print("已导出路径 →", out)
        for i, (x, y) in enumerate(wp):
            print(f"  {i:2d}: ({x:7.1f}, {y:7.1f}) mm")
        self.status.setText(f"已导出 {len(wp)} 个路径点 → {out}")

    def send_can(self):
        # TODO: 循迹 CAN 协议尚未定义。届时在此调用 can_protocol.CanSender，
        #       把 waypoints 按帧发送给 F407。当前仅打印占位。
        wp = self.canvas.waypoints()
        if not wp:
            QtWidgets.QMessageBox.information(self, "提示", "当前没有路径")
            return
        QtWidgets.QMessageBox.information(
            self, "占位", f"循迹 CAN 协议待定。已规划 {len(wp)} 个路径点，\n"
                         "目前仅支持「导出路径」到 JSON。")

    def _toggle_robot_mode(self, on):
        self.canvas.robot_mode = on
        self.canvas.setFocus()
        self.robot_btn.setText("车体模式" if not on else "编辑模式")
        self.status.setText("车体模式：左键点击=设车体目标并下发 MOVE" if on else "")

    def _send_move_to_serial(self, x_mm, y_mm):
        """把车体目标通过串口下发 MOVE x,y（世界 mm）。"""
        if self.serial is None:
            self.status.setText(f"车体目标 ({x_mm:.0f},{y_mm:.0f}) mm（串口面板不可用）")
            return
        if not self.serial.is_connected():
            self.status.setText(f"车体目标 ({x_mm:.0f},{y_mm:.0f}) mm（串口未连接）")
            return
        self.serial.send_move(x_mm, y_mm)
        self.status.setText(f"已下发 MOVE {x_mm:.1f},{y_mm:.1f}")

    def _on_serial_line(self, line):
        """解析 F407 回传：POS x,y[,angle] → 更新车体位置。"""
        import re
        m = re.match(r"^\s*POS\s+([\d.-]+)[,; ]+([\d.-]+)(?:[,; ]+([\d.-]+))?\s*$", line, re.I)
        if not m:
            return
        x = float(m.group(1)); y = float(m.group(2))
        angle = float(m.group(3)) if m.group(3) else 0.0
        self.canvas.set_robot(x, y, angle)
        self.status.setText(f"车体位置: ({x:.0f},{y:.0f}) mm {angle:.0f}°")

    def send_path_to_serial(self):
        """把当前路径点通过串口逐点发送（每点一行 x,y）。"""
        if self.serial is None:
            QtWidgets.QMessageBox.information(self, "提示", "串口面板不可用（serial_panel 未加载）")
            return
        if not self.serial.is_connected():
            QtWidgets.QMessageBox.information(
                self, "未连接", "请先切换到串口页 (U) 并连接串口")
            return
        wp = self.canvas.waypoints()
        if not wp:
            QtWidgets.QMessageBox.information(self, "提示", "当前没有路径（先规划或手动绘制）")
            return
        self.serial.send_waypoints(wp)
        self.status.setText(f"已通过串口发送 {len(wp)} 个路径点")

    def closeEvent(self, e):
        """关闭窗口时确保停止摄像头线程，避免后台线程 crash。"""
        self.camera.stop()
        super().closeEvent(e)


def main():
    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
