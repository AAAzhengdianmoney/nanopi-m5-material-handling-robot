"""
任务接收接口 — 通过串口/CAN接收外部模块发来的QR解析结果
外部模块完成QR扫描后，通过通讯协议发送任务JSON到RK3576
"""
import json
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class TaskItem:
    color: str              # RED/GREEN/BLUE/YELLOW
    target_number: int = 0  # 目标靶编号 (0-9)
    target_x: float = 0.0   # 目标区坐标 (m) — 备选
    target_y: float = 0.0
    layer: int = 0          # 堆叠层数


@dataclass
class TaskQueue:
    items: list = field(default_factory=list)
    current: int = 0

    def next(self) -> Optional[TaskItem]:
        if self.current < len(self.items):
            item = self.items[self.current]
            self.current += 1
            return item
        return None

    def remaining(self) -> int:
        return len(self.items) - self.current

    def done(self) -> bool:
        return self.current >= len(self.items)


class TaskReceiver:
    """
    任务接收器 — 等待外部模块发送任务数据
    支持: 串口(UART) / CAN / 网络Socket
    """

    def __init__(self, protocol: str = "uart", port: str = "/dev/ttyS1",
                 baudrate: int = 115200):
        self.protocol = protocol
        self.port = port
        self.baudrate = baudrate
        self._buffer = ""

    def wait_for_tasks(self, timeout_s: float = 30.0) -> Optional[TaskQueue]:
        """
        阻塞等待外部模块发送任务数据
        消息格式: JSON + 换行符分隔
        {"tasks":[{"color":"RED","x":0.5,"y":1.2,"layer":0},...]}
        """
        import time
        start = time.time()

        while time.time() - start < timeout_s:
            raw = self._read_line(timeout=0.5)
            if raw:
                return self._parse(raw)
        return None

    def parse_raw(self, data: str) -> Optional[TaskQueue]:
        """直接解析收到的原始数据（不从硬件读）"""
        return self._parse(data)

    def _parse(self, data: str) -> Optional[TaskQueue]:
        try:
            obj = json.loads(data)
            tasks = obj.get("tasks", [obj] if isinstance(obj, dict) else obj)
        except json.JSONDecodeError:
            tasks = self._parse_simple(data)

        queue = TaskQueue()
        for t in tasks:
            queue.items.append(TaskItem(
                color=t.get("color", t.get("c", "?")),
                target_number=t.get("target", t.get("num", 0)),
                target_x=t.get("x", 0.0),
                target_y=t.get("y", 0.0),
                layer=t.get("layer", 0),
            ))
        print(f"[TASK] Received {len(queue.items)} tasks")
        return queue

    def _read_line(self, timeout: float) -> Optional[str]:
        """从硬件读一行（在NanoPi上运行时实现）"""
        # 在NanoPi上运行时替换为实际串口/CAN读取
        return None

    def _parse_simple(self, data: str) -> list:
        parts = data.replace("\n", ";").replace("\r", "").split(";")
        tasks = []
        for p in parts:
            f = p.strip().split(",")
            if len(f) >= 2:
                tasks.append({"color": f[0], "x": float(f[1]),
                              "y": float(f[2]) if len(f) > 2 else 0,
                              "layer": int(f[3]) if len(f) > 3 else 0})
        return tasks
