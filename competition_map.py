#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""智能搬运赛项 24×24 栅格地图生成器（按官方初赛场地示意图）。

场地 2400×2400mm，24×24 栅格，每格 100mm。
- 4 块禁止区（黄）＝ 实体障碍（膨胀源）
- 场地其余区域 ＝ 可通行地面
- 中央十字通道（禁止区间隙 400mm）＝ 主要通行车道，受保护不被膨胀覆盖
- 功能区（可通行）：启停区1/2（蓝）、暂存区（白）、粗加工区（白）、原料转盘（绿）
- 随机圆柱障碍：运行时输入物理坐标(mm)，标记单格障碍后重新膨胀
- 膨胀格数可调（1~3），应对定位漂移

坐标约定：
  内部用 (col, row) 屏幕坐标，row=0 在顶部（世界 Y=2400），row=23 在底部（Y=0）。
  世界 Y 轴从底部向上，world Y = 2400 - row*100。
  物理坐标 (px,py) 原点左下角：col=px/100, row=23-py/100。
"""

# ---------------- 尺寸 ----------------
N = 24                 # 24×24
MM_PER_CELL = 100.0    # 每格 100mm
FIELD_MM = N * MM_PER_CELL   # 2400mm


def _r(y):
    """世界 Y(底部原点) → 屏幕 row(顶部原点)。"""
    return N - 1 - y


class CompetitionMap:
    """生成并维护比赛寻路地图。

    - raw[col][row]: 原始障碍（膨胀前），1=障碍
    - grid[col][row]: 膨胀后寻路地图，1=不可通行
    - kind[col][row]: 每格显示类别，供绘图
    """

    LANE = "lane"          # 中央十字通道
    STARTSTOP = "startstop"  # 启停区
    CONNECT = "connect"      # 连接通道（预留）
    OBST_RAW = "obst_raw"    # 禁止区（实体障碍）——膨胀源
    OBST_EXP = "obst_exp"    # 膨胀扩展区
    FLOOR = "floor"          # 可通行地面
    TEMP = "temp"            # 暂存区
    PROCESS = "process"      # 粗加工区
    RAW = "raw"              # 原料转盘
    WHITE = "white"          # 兼容旧名（本版本不使用）

    def __init__(self, expand=2):
        self.expand = expand
        self.raw = [[0] * N for _ in range(N)]       # raw[col][row]
        self.kind = [[self.FLOOR] * N for _ in range(N)]  # kind[col][row]
        self._build_raw()
        self.rebuild()

    # ---------------- 原始地图构建 ----------------
    def _build_raw(self):
        # 全场默认 = 可通行地面
        for c in range(N):
            for r in range(N):
                self.raw[c][r] = 0
                self.kind[c][r] = self.FLOOR

        # 中央十字通道（禁止区间隙 400mm → col/row 10-13）
        for c in range(N):
            for r in range(10, 14):
                self.kind[c][r] = self.LANE
        for r in range(N):
            for c in range(10, 14):
                self.kind[c][r] = self.LANE

        # 4 块禁止区（实体障碍，膨胀源）：左上/右上/左下/右下
        for (c0, c1, r0, r1) in [
            (5, 9, 5, 9),    # 左上
            (14, 18, 5, 9),  # 右上
            (5, 9, 14, 18),  # 左下
            (14, 18, 14, 18),  # 右下
        ]:
            for c in range(c0, c1 + 1):
                for r in range(r0, r1 + 1):
                    self.raw[c][r] = 1
                    self.kind[c][r] = self.OBST_RAW

        # 启停区1（右上角 X2100-2400, Y2100-2400 → col21-23, row0-2）
        for c in range(21, 24):
            for r in range(0, 3):
                self.raw[c][r] = 0
                self.kind[c][r] = self.STARTSTOP
        # 启停区2（右下角 X2100-2400, Y0-300 → col21-23, row21-23）
        for c in range(21, 24):
            for r in range(21, 24):
                self.raw[c][r] = 0
                self.kind[c][r] = self.STARTSTOP

        # 暂存区（左侧 X0-150, Y910-1490 → col0-1, row9-14）
        for c in range(0, 2):
            for r in range(9, 15):
                self.kind[c][r] = self.TEMP

        # 粗加工区（底部 X910-1490, Y0-150 → col9-13, row22-23）
        for c in range(9, 14):
            for r in range(22, 24):
                self.kind[c][r] = self.PROCESS

        # 原料转盘（顶部中央 X1050-1350, Y2315-2400 → col10-12, row0）
        for c in range(10, 13):
            self.kind[c][0] = self.RAW

    # ---------------- 膨胀 ----------------
    def rebuild(self):
        """按 self.raw 重新膨胀生成寻路地图 grid。

        膨胀源 = 禁止区(OBST_RAW)。
        可通行功能区（十字通道/启停/暂存/粗加工/原料）= 保护格，永不被膨胀覆盖。
        地面(FLOOR)可被膨胀覆盖 → 膨胀格数可调生效。
        """
        e = self.expand
        sources = [(c, r) for c in range(N) for r in range(N)
                   if self.kind[c][r] == self.OBST_RAW]
        # 保护所有可通行功能区
        protected = {(c, r) for c in range(N) for r in range(N)
                     if self.kind[c][r] in
                     (self.LANE, self.STARTSTOP, self.CONNECT,
                      self.TEMP, self.PROCESS, self.RAW)}

        # 上次膨胀留下的扩展区恢复为地面
        for c in range(N):
            for r in range(N):
                if self.kind[c][r] == self.OBST_EXP:
                    self.kind[c][r] = self.FLOOR

        self.grid = [[0] * N for _ in range(N)]   # grid[col][row]
        # 膨胀（覆盖地面，不覆盖功能区）
        for c, r in sources:
            for dc in range(-e, e + 1):
                for dr in range(-e, e + 1):
                    nc, nr = c + dc, r + dr
                    if 0 <= nc < N and 0 <= nr < N and (nc, nr) not in protected:
                        self.grid[nc][nr] = 1
                        if self.kind[nc][nr] == self.FLOOR:
                            self.kind[nc][nr] = self.OBST_EXP

    # ---------------- 随机圆柱障碍 ----------------
    def add_cylinder(self, px, py):
        """输入圆柱物理坐标(mm)，标记单格原始障碍后重新膨胀。返回栅格坐标。"""
        gx = int(px / MM_PER_CELL)
        gy = int(py / MM_PER_CELL)
        gx = max(0, min(N - 1, gx))
        gy = max(0, min(N - 1, gy))
        self.raw[gx][_r(gy)] = 1
        self.kind[gx][_r(gy)] = self.OBST_RAW
        self.rebuild()
        return gx, gy

    # ---------------- 目标停靠点（任务目标，非可通行区）----------------
    @property
    def targets(self):
        """返回目标点列表 [(col,row,label)]。"""
        return [
            (11, 1, "原料取料"),
            (0, 12, "暂存放料"),
            (11, 22, "粗加工放料"),
            (22, 1, "回起点1"),
            (22, 22, "回起点2"),
        ]

    # ---------------- 便捷访问 ----------------
    def passable(self, col, row):
        return self.grid[col][row] == 0

    def as_astar_grid(self):
        """转成 A* 需要的二维 list[list[bool]]，True=可通行。"""
        return [[not self.grid[c][r] for c in range(N)] for r in range(N)]

    def dump_text(self):
        """打印 24×24 文本地图（Y 从顶部到底部），用于检查。"""
        lines = []
        for r in range(N):
            row = "".join("0" if not self.grid[c][r] else "1" for c in range(N))
            lines.append(f"Y{23 - r:2d}: {row}")
        return "\n".join(lines)

    def dump_kind(self):
        """按类别打印地图（调试用）。"""
        ch = {self.LANE: "+", self.STARTSTOP: "S", self.CONNECT: "C",
              self.OBST_RAW: "#", self.OBST_EXP: "x", self.FLOOR: ".",
              self.TEMP: "T", self.PROCESS: "P", self.RAW: "R", self.WHITE: "?"}
        lines = []
        for r in range(N):
            lines.append("".join(ch.get(self.kind[c][r], "?") for c in range(N)))
        return "\n".join(lines)


if __name__ == "__main__":
    m = CompetitionMap(expand=2)
    print(f"场地: {N}×{N} 格, 每格 {MM_PER_CELL:.0f}mm, 共 {FIELD_MM:.0f}×{FIELD_MM:.0f}mm")
    print(f"膨胀: {m.expand} 格")
    print(m.dump_text())
    print("\n类别图:")
    print(m.dump_kind())
    print("\n目标停靠点:")
    for c, r, lab in m.targets:
        print(f"  {lab}: 栅格(X={c}, Y={23 - r})")
