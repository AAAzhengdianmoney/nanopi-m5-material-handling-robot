"""
CAN 2.0A 通讯协议 — 智能搬运机器人
实现: RK3576 ↔ F407 ↔ F103 三级控制链

物理层: ISO 11898-2, CAN 2.0A, 1 Mbps
帧格式: 标准帧 (11-bit ID), 数据场 0-8 字节
编码方式: 小端序 (Little-Endian), ARM 原生
"""
import struct
import time
import threading
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional, Callable


# ================================================================
# CAN ID 分配
# ================================================================
class CanId:
    """CAN 2.0A 标准帧 ID (11-bit)"""
    # Vision → F407
    GRAB_CMD      = 0x001   # 抓取指令
    PLACE_CMD     = 0x002   # 放置指令
    OFFSET_CORR   = 0x003   # 精对位偏移
    TASK_DONE     = 0x004   # 任务完成
    HEARTBEAT     = 0x005   # 心跳

    # F407 → RK3576
    STATUS        = 0x101   # 系统状态
    POSE_FB       = 0x102   # 位姿反馈
    GRAB_COMPLETE = 0x103   # 抓取完成
    PLACE_COMPLETE= 0x104   # 放置完成
    ERROR_REPORT  = 0x105   # 错误上报

    # F407 → F103
    @staticmethod
    def motor_cmd(motor_id: int, cmd: int) -> int:
        """电机 m 的指令基址 + 偏移"""
        return 0x200 + motor_id * 16 + cmd

    # F103 → F407
    @staticmethod
    def motor_fb(motor_id: int, fb_type: int) -> int:
        """电机 m 的反馈基址 + 偏移"""
        return 0x300 + motor_id * 16 + fb_type

    # 紧急/广播
    E_STOP        = 0x400   # 急停
    SYS_SYNC      = 0x401   # 时钟同步


# 电机子命令偏移
MOTOR_CMD_POS    = 0   # 位置指令
MOTOR_CMD_VEL    = 1   # 速度指令
MOTOR_CMD_TORQUE = 2   # 力矩指令
MOTOR_CMD_STOP   = 3   # 停止
MOTOR_CMD_HOME   = 4   # 回零

MOTOR_FB_POS     = 0   # 位置反馈
MOTOR_FB_STATUS  = 1   # 状态反馈


# ================================================================
# 枚举定义
# ================================================================
class ColorCode(IntEnum):
    RED       = 0
    GREEN     = 1
    BLUE      = 2
    YELLOW    = 3
    BLACK     = 4
    WHITE     = 5
    ORANGE    = 6
    PURPLE    = 7
    LIGHT_BLUE = 8
    GRAY      = 9


class SystemState(IntEnum):
    IDLE    = 0x00
    BUSY    = 0x01
    READY   = 0x02
    ERROR   = 0x03
    E_STOP  = 0x04
    HOMING  = 0x05

    @classmethod
    def name_of(cls, v: int) -> str:
        return cls(v).name if v in cls._value2member_map_ else "UNKNOWN"


class MotorState(IntEnum):
    DISABLED = 0x00
    READY    = 0x01
    RUNNING  = 0x02
    DONE     = 0x03
    FAULT    = 0x04


class GripperState(IntEnum):
    OPEN   = 0
    CLOSED = 1
    LOADED = 2


class ErrorLevel(IntEnum):
    WARN  = 0
    ERROR = 1
    FATAL = 2


# ================================================================
# 数据结构体
# ================================================================
@dataclass
class GrabCmd:
    """抓取指令 (RK3576 → F407)"""
    x_mm: int          # 世界坐标 X (mm), int16
    y_mm: int          # 世界坐标 Y (mm), int16
    z_mm: int          # 抓取高度 (mm), int16
    color: ColorCode   # 物料颜色
    flags: int = 0     # bit0: 0=绝对坐标

    def pack(self) -> bytes:
        return struct.pack('<hhhBB', self.x_mm, self.y_mm, self.z_mm,
                          int(self.color), self.flags)

    @classmethod
    def unpack(cls, data: bytes) -> 'GrabCmd':
        x, y, z, c, f = struct.unpack('<hhhBB', data[:8])
        return cls(x, y, z, ColorCode(c), f)


@dataclass
class PlaceCmd:
    """放置指令 (RK3576 → F407)"""
    x_mm: int          # 世界坐标 X (mm)
    y_mm: int          # 世界坐标 Y (mm)
    z_mm: int          # 基准高度 (mm)
    layer: int = 0     # 堆叠层数
    target_num: int = 0  # 目标区编号

    def pack(self) -> bytes:
        return struct.pack('<hhhBB', self.x_mm, self.y_mm, self.z_mm,
                          self.layer, self.target_num)

    @classmethod
    def unpack(cls, data: bytes) -> 'PlaceCmd':
        x, y, z, l, t = struct.unpack('<hhhBB', data[:8])
        return cls(x, y, z, l, t)


@dataclass
class OffsetCorrection:
    """精对位偏移 (RK3576 → F407)"""
    x_um: int = 0         # X 方向偏移 (μm), int16
    y_um: int = 0         # Y 方向偏移 (μm), int16
    z_um: int = 0         # Z 方向偏移 (μm), int16
    in_position: bool = False  # True = 误差 < ±1mm

    def pack(self) -> bytes:
        return struct.pack('<hhhBB', self.x_um, self.y_um, self.z_um,
                          int(self.in_position), 0)


@dataclass
class SystemStatus:
    """系统状态反馈 (F407 → RK3576)"""
    state: SystemState
    error_code: int = 0
    progress_pct: int = 0

    @classmethod
    def unpack(cls, data: bytes) -> 'SystemStatus':
        s, _, e, p = struct.unpack('<BBHB', data[:5])
        return cls(SystemState(s), e, p)


@dataclass
class PoseFeedback:
    """位姿反馈 (F407 → RK3576)"""
    x_mm: int
    y_mm: int
    z_mm: int
    gripper: GripperState

    @classmethod
    def unpack(cls, data: bytes) -> 'PoseFeedback':
        x, y, z, g = struct.unpack('<hhhB', data[:7])
        return cls(x, y, z, GripperState(g))


@dataclass
class MotorPosCmd:
    """电机位置指令"""
    target_pos: int    # 目标位置 (编码器脉冲)
    max_vel: int       # 最大速度 (脉冲/s)

    def pack(self) -> bytes:
        return struct.pack('<ii', self.target_pos, self.max_vel)

    @classmethod
    def unpack(cls, data: bytes) -> 'MotorPosCmd':
        p, v = struct.unpack('<ii', data[:8])
        return cls(p, v)


@dataclass
class MotorPosFb:
    """电机位置反馈"""
    position: int      # 当前位置 (编码器脉冲)
    velocity: int      # 当前速度 (脉冲/s)
    current_ma: int    # 当前电流 (mA)

    @classmethod
    def unpack(cls, data: bytes) -> 'MotorPosFb':
        p, v, c = struct.unpack('<ihh', data[:8])
        return cls(p, v, c)


@dataclass
class MotorStatusFb:
    """电机状态反馈"""
    state: MotorState
    temp_c: int        # 温度 (°C), int8 (-128~127)
    voltage_mv: int    # 电压 (mV)
    error_code: int

    @classmethod
    def unpack(cls, data: bytes) -> 'MotorStatusFb':
        s, t, v, e = struct.unpack('<bBhH', data[:6])
        return cls(MotorState(s), t, v, e)


@dataclass
class ErrorReport:
    """错误上报 (F407 → RK3576)"""
    level: ErrorLevel
    code: int
    motor_id: int = 0xFF

    @classmethod
    def unpack(cls, data: bytes) -> 'ErrorReport':
        l, c, m = struct.unpack('<BBB', data[:3])
        return cls(ErrorLevel(l), c, m)


# ================================================================
# CAN 帧结构
# ================================================================
@dataclass
class CanFrame:
    """标准 CAN 2.0A 帧"""
    id: int          # 11-bit CAN ID
    data: bytes      # 0-8 字节数据
    timestamp: float = 0.0

    @property
    def dlc(self) -> int:
        return len(self.data)

    def __repr__(self):
        return (f"CAN(id=0x{self.id:03X}, "
                f"dlc={self.dlc}, data={self.data.hex(' ')})")


# ================================================================
# 消息分发器
# ================================================================
class CanDispatcher:
    """CAN 消息分发 — 根据 ID 路由到对应 handler"""

    def __init__(self):
        self._handlers: dict[int, list[Callable]] = {}
        self._lock = threading.Lock()

    def register(self, can_id: int, handler: Callable[[CanFrame], None]):
        """注册 ID 处理器"""
        with self._lock:
            if can_id not in self._handlers:
                self._handlers[can_id] = []
            self._handlers[can_id].append(handler)

    def unregister(self, can_id: int, handler: Callable):
        with self._lock:
            if can_id in self._handlers:
                self._handlers[can_id].remove(handler)

    def dispatch(self, frame: CanFrame):
        """分发帧到已注册的处理器"""
        handlers = self._handlers.get(frame.id, [])
        for h in handlers:
            try:
                h(frame)
            except Exception as e:
                print(f"[CAN] Handler error for 0x{frame.id:03X}: {e}")


# ================================================================
# CAN 发送器 (socketCAN / 模拟)
# ================================================================
class CanSender:
    """CAN 帧发送器 — 对接 Linux socketCAN"""

    def __init__(self, interface: str = "can0"):
        self._iface = interface
        self._sock = None
        self._seq = 0          # 序列号 (关键帧用)
        self._use_mock = False

    # ----- 生命周期 -----
    def open(self) -> bool:
        """打开 CAN 接口"""
        try:
            import socket
            self._sock = socket.socket(
                socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self._sock.bind((self._iface,))
            print(f"[CAN] Opened {self._iface}")
            return True
        except Exception as e:
            print(f"[CAN] socketCAN unavailable: {e}")
            print(f"[CAN] Falling back to mock mode")
            self._use_mock = True
            return False

    def close(self):
        if self._sock:
            self._sock.close()
            self._sock = None

    # ----- 底层发送 -----
    def send_raw(self, can_id: int, data: bytes):
        """发送原始 CAN 帧"""
        if len(data) > 8:
            raise ValueError(f"CAN 2.0A max 8 bytes, got {len(data)}")

        if self._use_mock or self._sock is None:
            # 模拟模式 — 打印到 stdout (调试用)
            print(f"[CAN TX] 0x{can_id:03X} [{len(data)}] {data.hex(' ')}")
            return

        # socketCAN 帧格式: id(4B) + dlc(1B) + flags(1B) + padding(3B) + data(8B)
        frame = struct.pack('<IBB3x8s',
                           can_id & 0x7FF,
                           len(data),
                           0,
                           data.ljust(8, b'\x00'))
        try:
            self._sock.send(frame)
        except OSError as e:
            print(f"[CAN] Send error: {e}")

    # ----- 高层发送 -----
    def send_grab(self, x_mm: float, y_mm: float, z_mm: float,
                  color: ColorCode, flags: int = 0):
        """发送抓取坐标"""
        c = GrabCmd(round(x_mm), round(y_mm), round(z_mm), color, flags)
        self.send_raw(CanId.GRAB_CMD, c.pack())

    def send_place(self, x_mm: float, y_mm: float, z_mm: float,
                   layer: int = 0, target_num: int = 0):
        """发送放置坐标"""
        c = PlaceCmd(round(x_mm), round(y_mm), round(z_mm),
                     layer, target_num)
        self.send_raw(CanId.PLACE_CMD, c.pack())

    def send_offset(self, ox_um: float, oy_um: float, oz_um: float = 0,
                    in_pos: bool = False):
        """发送精对位偏移"""
        c = OffsetCorrection(round(ox_um), round(oy_um),
                            round(oz_um), in_pos)
        self.send_raw(CanId.OFFSET_CORR, c.pack())

    def send_task_done(self, result: int = 0, score: int = 0,
                       elapsed_ms: int = 0):
        """发送任务完成"""
        data = struct.pack('<BBH4x', result, score, elapsed_ms)
        self.send_raw(CanId.TASK_DONE, data)

    def send_heartbeat(self):
        """发送心跳"""
        self.send_raw(CanId.HEARTBEAT, b'\xAA' + b'\x00' * 7)

    def send_e_stop(self, active: bool = True):
        """发送急停 (任何节点均可发送)"""
        self.send_raw(CanId.E_STOP, b'\x01' if active else b'\x00')


# ================================================================
# CAN 接收器
# ================================================================
class CanReceiver:
    """CAN 帧接收器 (后台线程)"""

    def __init__(self, interface: str = "can0",
                 dispatcher: Optional[CanDispatcher] = None):
        self._iface = interface
        self._dispatcher = dispatcher or CanDispatcher()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._sock = None
        self._use_mock = False

    def open(self) -> bool:
        try:
            import socket
            self._sock = socket.socket(
                socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self._sock.bind((self._iface,))
            self._sock.settimeout(0.1)
            return True
        except Exception:
            self._use_mock = True
            return False

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._recv_loop,
                                        daemon=True, name="can-rx")
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)

    def _recv_loop(self):
        while self._running:
            try:
                if self._sock and not self._use_mock:
                    raw = self._sock.recv(16)
                    # 解析 socketCAN 帧
                    can_id = struct.unpack('<I', raw[:4])[0] & 0x7FF
                    dlc = raw[4]
                    data = raw[8:8 + dlc]
                else:
                    time.sleep(0.1)
                    continue

                frame = CanFrame(can_id, data, time.time())
                self._dispatcher.dispatch(frame)
            except (BlockingIOError, socket.timeout):
                continue
            except Exception as e:
                if self._running:
                    print(f"[CAN] RX error: {e}")

    @property
    def dispatcher(self) -> CanDispatcher:
        return self._dispatcher


# ================================================================
# 心跳管理器
# ================================================================
class HeartbeatManager:
    """心跳管理 — 检测 F407 / Vision 是否在线"""

    def __init__(self, sender: CanSender, interval_ms: int = 100,
                 timeout_ms: int = 300):
        self._sender = sender
        self._interval = interval_ms / 1000.0
        self._timeout = timeout_ms / 1000.0
        self._last_rx = time.time()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._on_timeout: Optional[Callable] = None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._beat_loop,
                                        daemon=True, name="can-hb")
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)

    def feed(self):
        """收到对方心跳时调用"""
        self._last_rx = time.time()

    def is_alive(self) -> bool:
        return (time.time() - self._last_rx) < self._timeout

    def on_timeout(self, callback: Callable):
        self._on_timeout = callback

    def _beat_loop(self):
        while self._running:
            self._sender.send_heartbeat()
            if not self.is_alive() and self._on_timeout:
                self._on_timeout()
            time.sleep(self._interval)


# ================================================================
# 协议验证工具
# ================================================================
def validate_grab_cmd(x_mm: int, y_mm: int, z_mm: int,
                      color: ColorCode) -> Optional[str]:
    """验证抓取指令参数合法性"""
    if not (-32768 <= x_mm <= 32767):
        return f"x_mm={x_mm} out of int16 range"
    if not (-32768 <= y_mm <= 32767):
        return f"y_mm={y_mm} out of int16 range"
    if not (0 <= z_mm <= 2000):
        return f"z_mm={z_mm} out of valid range (0-2000)"
    if color not in ColorCode:
        return f"Invalid color {color}"
    return None  # OK


def print_frame(frame: CanFrame):
    """格式化打印 CAN 帧 (调试用)"""
    name = {
        CanId.GRAB_CMD: "GRAB",
        CanId.PLACE_CMD: "PLACE",
        CanId.OFFSET_CORR: "OFFSET",
        CanId.TASK_DONE: "TASK_DONE",
        CanId.HEARTBEAT: "HEARTBEAT",
        CanId.STATUS: "STATUS",
        CanId.POSE_FB: "POSE",
        CanId.ERROR_REPORT: "ERROR",
        CanId.E_STOP: "E_STOP!",
    }.get(frame.id, "?")
    print(f"[CAN] {name:12s} 0x{frame.id:03X} dlc={frame.dlc} "
          f"data={frame.data.hex(' ')}")


# ================================================================
# 快速测试
# ================================================================
if __name__ == "__main__":
    print("=== CAN Protocol Self-Test ===\n")

    # 测试编码/解码
    grab = GrabCmd(5000, 3392, 100, ColorCode.BLUE)
    packed = grab.pack()
    print(f"GRAB pack:   {packed.hex(' ')}")
    unpacked = GrabCmd.unpack(packed)
    print(f"GRAB unpack: x={unpacked.x_mm} y={unpacked.y_mm} "
          f"z={unpacked.z_mm} color={unpacked.color.name}")

    # 测试 struct 大小
    assert len(packed) == 8, "GRAB must be 8 bytes"
    assert len(PlaceCmd(0,0,0).pack()) == 8, "PLACE must be 8 bytes"
    assert len(OffsetCorrection().pack()) == 8, "OFFSET must be 8 bytes"
    assert len(MotorPosCmd(0,0).pack()) == 8, "MOTOR_POS must be 8 bytes"

    # 测试 CAN ID 范围
    for m in range(6):
        assert 0x200 <= CanId.motor_cmd(m, MOTOR_CMD_POS) <= 0x2FF
        assert 0x300 <= CanId.motor_fb(m, MOTOR_FB_POS) <= 0x3FF

    # 测试验证
    assert validate_grab_cmd(32768, 0, 100, ColorCode.RED) is not None  # 溢出
    assert validate_grab_cmd(1000, 2000, 100, ColorCode.RED) is None    # OK

    print("\n✓ All tests passed")
