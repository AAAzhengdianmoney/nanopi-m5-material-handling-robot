#!/usr/bin/env python3
"""
CAN 上位机调试软件 — 智能搬运机器人
=====================================
功能:
  1. CAN 指令发送 (GRAB / PLACE / OFFSET / HEARTBEAT / E_STOP)
  2. CAN 总线监听 (实时解码接收帧)
  3. 电机调试面板 (POS_CMD / VEL_CMD / STOP)
  4. PCAN-USB 真机支持 (PCANBasic.dll)
  5. Mock 模式 (无硬件时使用虚拟 CAN)

运行:
  启动CAN上位机.bat             # 双击运行 (Windows)
  python can_upper_computer.py  # 命令行

依赖: Python 3.8+ (tkinter 内置), PCAN-USB 需安装 PEAK 驱动
"""
import sys
import os
import struct
import time
import threading
import json
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox, filedialog
from dataclasses import dataclass, field
from datetime import datetime
from enum import IntEnum
from pathlib import Path
from typing import Optional, Callable

# ============================================================
# CAN 协议常量 (与 can_protocol.py 保持一致)
# ============================================================
CAN_ID_GRAB_CMD      = 0x001
CAN_ID_PLACE_CMD     = 0x002
CAN_ID_OFFSET_CORR   = 0x003
CAN_ID_TASK_DONE     = 0x004
CAN_ID_HEARTBEAT     = 0x005
CAN_ID_STATUS        = 0x101
CAN_ID_POSE_FB       = 0x102
CAN_ID_GRAB_COMPLETE = 0x103
CAN_ID_PLACE_COMPLETE= 0x104
CAN_ID_ERROR_REPORT  = 0x105
CAN_ID_E_STOP        = 0x400
CAN_ID_SYS_SYNC      = 0x401

CAN_NAMES = {
    0x001: 'GRAB_CMD',      0x002: 'PLACE_CMD',
    0x003: 'OFFSET_CORR',   0x004: 'TASK_DONE',
    0x005: 'HEARTBEAT',     0x101: 'STATUS',
    0x102: 'POSE_FB',       0x103: 'GRAB_COMPLETE',
    0x104: 'PLACE_COMPLETE',0x105: 'ERROR_REPORT',
    0x400: 'E_STOP',        0x401: 'SYS_SYNC',
}

COLOR_MAP  = {
    0: 'RED', 1: 'GREEN', 2: 'BLUE', 3: 'YELLOW',
    4: 'BLACK', 5: 'WHITE', 6: 'ORANGE', 7: 'PURPLE',
    8: 'LIGHT_BLUE', 9: 'GRAY',
}
COLOR_REV  = {v: k for k, v in COLOR_MAP.items()}

STATE_MAP  = {0: 'IDLE', 1: 'BUSY', 2: 'READY', 3: 'ERROR', 4: 'E_STOP', 5: 'HOMING'}
MOTOR_MAP  = {0: 'DISABLED', 1: 'READY', 2: 'RUNNING', 3: 'DONE', 4: 'FAULT'}

ELECTRIC_GREEN = '#00FF41'
DARK_BG  = '#1E1E2E'
DARK_FG  = '#CDD6F4'
PANEL_BG = '#262636'
BTN_BG   = '#45475A'
BTN_FG   = '#CDD6F4'
ACCENT   = '#89B4FA'
DANGER   = '#F38BA8'
WARN     = '#F9E2AF'
SUCCESS  = '#A6E3A1'
ENTRY_BG = '#313244'
LOG_BG   = '#11111B'


# ============================================================
# CAN 帧编解码
# ============================================================
def encode_grab(x: int, y: int, z: int, color: int, flags: int = 0) -> bytes:
    return struct.pack('<hhhBB', x, y, z, color, flags)

def encode_place(x: int, y: int, z: int, layer: int = 0, target: int = 0) -> bytes:
    return struct.pack('<hhhBB', x, y, z, layer, target)

def encode_offset(ox: int, oy: int, oz: int = 0, in_pos: bool = False) -> bytes:
    return struct.pack('<hhhBB', ox, oy, oz, int(in_pos), 0)

def encode_task_done(result: int = 0, score: int = 0, elapsed_ms: int = 0) -> bytes:
    return struct.pack('<BBH4x', result, score, elapsed_ms)

def encode_heartbeat() -> bytes:
    return b'\xAA' + b'\x00' * 7

def encode_e_stop(active: bool = True) -> bytes:
    return b'\x01' if active else b'\x00'

def encode_motor_pos(pos: int, max_vel: int) -> bytes:
    return struct.pack('<ii', pos, max_vel)

def encode_motor_vel(vel: int) -> bytes:
    return struct.pack('<i4x', vel)

def encode_motor_stop(mode: int = 0) -> bytes:
    return struct.pack('<B7x', mode)


# ============================================================
# CAN 后端抽象层
# ============================================================
class CanBackend:
    """CAN 后端基类"""
    def open(self) -> bool: ...
    def close(self): ...
    def send(self, can_id: int, data: bytes): ...
    def recv(self, timeout: float = 0.01) -> Optional['RawFrame']: ...


@dataclass
class RawFrame:
    id: int
    data: bytes
    timestamp: float = 0.0
    @property
    def dlc(self) -> int: return len(self.data)


class SocketCanBackend(CanBackend):
    """Linux socketCAN 后端"""
    def __init__(self, iface: str = 'can0'):
        self.iface = iface
        self._sock = None

    def open(self) -> bool:
        try:
            import socket
            self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self._sock.bind((self.iface,))
            self._sock.settimeout(0.01)
            return True
        except Exception as e:
            print(f"[CAN] socketCAN open failed: {e}")
            return False

    def close(self):
        if self._sock:
            self._sock.close()
            self._sock = None

    def send(self, can_id: int, data: bytes):
        if not self._sock:
            return
        frame = struct.pack('<IBB3x8s', can_id & 0x7FF, len(data), 0, data.ljust(8, b'\x00'))
        try:
            self._sock.send(frame)
        except OSError as e:
            print(f"[CAN] Send error: {e}")

    def recv(self, timeout: float = 0.01) -> Optional[RawFrame]:
        if not self._sock:
            return None
        try:
            raw = self._sock.recv(16)
            can_id = struct.unpack('<I', raw[:4])[0] & 0x7FF
            dlc = raw[4]
            data = raw[8:8 + dlc]
            return RawFrame(can_id, data, time.time())
        except (BlockingIOError, socket.timeout):
            return None
        except Exception:
            return None


class MockCanBackend(CanBackend):
    """虚拟 CAN 后端 — Windows / 无硬件时使用"""
    def __init__(self):
        self._queue: list[RawFrame] = []
        self._lock = threading.Lock()
        self._log: list[RawFrame] = []
        self._running = False

    def open(self) -> bool:
        self._running = True
        return True

    def close(self):
        self._running = False

    def send(self, can_id: int, data: bytes):
        frame = RawFrame(can_id, data, time.time())
        with self._lock:
            self._log.append(frame)
        print(f"[MOCK TX] 0x{can_id:03X} [{len(data)}] {data.hex(' ')}")

    def recv(self, timeout: float = 0.01) -> Optional[RawFrame]:
        with self._lock:
            if self._queue:
                return self._queue.pop(0)
        return None

    def inject(self, frame: RawFrame):
        """手动注入接收帧（用于模拟 F407 发来的消息）"""
        with self._lock:
            self._queue.append(frame)

    # ---- 便捷注入方法 ----
    def inject_status(self, state=0, error=0):
        data = struct.pack('<BBHB3x', state, 0, error, 0)
        self.inject(RawFrame(CAN_ID_STATUS, data, time.time()))

    def inject_pose(self, x=1000, y=2000, z=100, gripper=0):
        data = struct.pack('<hhhBB', x, y, z, gripper, 0)
        self.inject(RawFrame(CAN_ID_POSE_FB, data, time.time()))

    def inject_motor_fb(self, motor_id=0, pos=0, vel=0, current_ma=0):
        data = struct.pack('<ihh', pos, vel, current_ma)
        self.inject(RawFrame(0x300 + motor_id * 16, data, time.time()))

    def inject_motor_status(self, motor_id=0, state=1, temp=25, voltage=12000, error=0):
        data = struct.pack('<bBhH', state, temp, voltage, error)
        self.inject(RawFrame(0x300 + motor_id * 16 + 1, data, time.time()))


class PcanBackend(CanBackend):
    """PCAN-USB 后端 — 通过 PCANBasic.dll (ctypes, 零依赖)"""
    # PCANBasic API 常量
    PCAN_USBBUS1 = 0x51
    PCAN_USBBUS2 = 0x52
    PCAN_BAUD_1M  = 0x0014
    PCAN_BAUD_500K = 0x001C
    PCAN_BAUD_250K = 0x011C

    CHANNELS = {
        'PCAN_USBBUS1': 0x51, 'PCAN_USBBUS2': 0x52,
        'PCAN_USBBUS3': 0x53, 'PCAN_USBBUS4': 0x54,
    }
    BAUDRATES = {
        '1M': 0x0014, '800K': 0x0016, '500K': 0x001C,
        '250K': 0x011C, '125K': 0x031C, '100K': 0x432F,
    }

    def __init__(self, channel: int = 0x51, baudrate: int = 0x0014):
        self._channel = channel
        self._baudrate = baudrate
        self._dll = None

    def open(self):
        """返回 (bool, str) — 成功/失败 + 失败原因"""
        try:
            import ctypes
            dll_paths = [
                'PCANBasic.dll',
                r'C:\Windows\System32\PCANBasic.dll',
                r'C:\Program Files\PEAK-System\PCANBasic\PCANBasic.dll',
            ]
            for p in dll_paths:
                try:
                    self._dll = ctypes.windll.LoadLibrary(p)
                    break
                except OSError:
                    continue

            if self._dll is None:
                return False, 'PCANBasic.dll 加载失败'

            # 初始化
            result = self._dll.CAN_Initialize(self._channel, self._baudrate)
            if result != 0:
                PCAN_ERR = {
                    0xFFFF0001: 'ILLHANDLE', 0xFFFF0002: 'INITIALIZE',
                    0xFFFF0003: 'NOTINITIALIZED', 0xFFFF0004: 'BUSLIGHT',
                    0xFFFF0005: 'BUSHEAVY', 0xFFFF0020: 'HARDWARE',
                    0xFFFF0021: 'FAILED', 0x00001400: 'ALREADY INITIALIZED',
                }
                err = PCAN_ERR.get(result, f'0x{result:08X}')
                return False, f'CAN_Initialize 错误: {err}'

            # 设置读取超时 (1ms)
            self._dll.CAN_SetValue(self._channel, 0x05, b'\x00\x00\x00\x00')

            return True, 'OK'
        except Exception as e:
            return False, str(e)

    def close(self):
        if self._dll:
            self._dll.CAN_Uninitialize(self._channel)
            self._dll = None

    def send(self, can_id: int, data: bytes):
        if not self._dll:
            return
        import ctypes

        class TPCANMsg(ctypes.Structure):
            _fields_ = [('ID', ctypes.c_uint32), ('MSGTYPE', ctypes.c_byte),
                        ('LEN', ctypes.c_byte), ('DATA', ctypes.c_byte * 8)]

        msg = TPCANMsg()
        msg.ID = can_id & 0x7FF
        msg.MSGTYPE = 0x00  # Standard frame
        msg.LEN = len(data)
        for i, b in enumerate(data):
            msg.DATA[i] = b

        result = self._dll.CAN_Write(self._channel, ctypes.byref(msg))
        if result != 0:
            print(f'[PCAN] CAN_Write error: 0x{result:08X}')

    def recv(self, timeout: float = 0.01) -> Optional[RawFrame]:
        if not self._dll:
            return None
        import ctypes

        class TPCANMsg(ctypes.Structure):
            _fields_ = [('ID', ctypes.c_uint32), ('MSGTYPE', ctypes.c_byte),
                        ('LEN', ctypes.c_byte), ('DATA', ctypes.c_byte * 8)]

        class TPCANTimestamp(ctypes.Structure):
            _fields_ = [('millis', ctypes.c_uint32),
                        ('millis_overflow', ctypes.c_uint16),
                        ('micros', ctypes.c_uint16)]

        msg = TPCANMsg()
        ts = TPCANTimestamp()

        result = self._dll.CAN_Read(self._channel, ctypes.byref(msg), ctypes.byref(ts))
        if result == 0:
            data = bytes(bytearray(b & 0xFF for b in msg.DATA[:msg.LEN]))
            return RawFrame(msg.ID & 0x7FF, data, ts.millis / 1000.0)
        return None


def _find_linux_can_ifaces() -> list[str]:
    """查找 Linux 上可用的 CAN 接口"""
    try:
        result = os.popen('ip -br link show type can 2>/dev/null').read()
        lines = result.strip().split('\n')
        return [l.split()[0] for l in lines if l.strip()]
    except Exception:
        return []


# ============================================================
# 消息解码器 (用于显示)
# ============================================================
def decode_frame(frame: RawFrame) -> str:
    """解码 CAN 帧为人类可读字符串"""
    cid = frame.id
    data = frame.data
    name = CAN_NAMES.get(cid, '?')

    if cid == CAN_ID_GRAB_CMD and len(data) >= 8:
        x, y, z, c, f = struct.unpack('<hhhBB', data[:8])
        return f'GRAB  X={x:+d}mm  Y={y:+d}mm  Z={z}mm  {COLOR_MAP.get(c,"?")}  flags=0b{f:08b}'
    elif cid == CAN_ID_PLACE_CMD and len(data) >= 8:
        x, y, z, l, t = struct.unpack('<hhhBB', data[:8])
        return f'PLACE X={x:+d}mm  Y={y:+d}mm  Z={z}mm  layer={l}  target#{t}'
    elif cid == CAN_ID_OFFSET_CORR and len(data) >= 8:
        ox, oy, oz, ip, _ = struct.unpack('<hhhBB', data[:8])
        return f'OFFSET dX={ox:+d}μm  dY={oy:+d}μm  dZ={oz:+d}μm  {"✓到位" if ip else "调整中"}'
    elif cid == CAN_ID_TASK_DONE and len(data) >= 4:
        r, s, e = struct.unpack('<BBH', data[:4])
        results = {0: '成功', 1: '脱靶', 2: '超时', 3: '缺失'}
        return f'TASK_DONE {results.get(r,"?")}  环数={s}  耗时={e}ms'
    elif cid == CAN_ID_HEARTBEAT:
        return 'HEARTBEAT ♡'
    elif cid == CAN_ID_STATUS and len(data) >= 5:
        s, _, e, p = struct.unpack('<BBHB', data[:5])
        return f'STATUS {STATE_MAP.get(s,"?")}  错误=0x{e:04X}  进度={p}%'
    elif cid == CAN_ID_STATUS and len(data) == 2 and data[:2] == b'OK':
        return 'STATUS STM32→PC: OK (通讯测试成功!)'
    elif cid == CAN_ID_POSE_FB and len(data) >= 7:
        x, y, z, g = struct.unpack('<hhhB', data[:7])
        grip = {0: '张开', 1: '闭合', 2: '负载'}.get(g, '?')
        return f'POSE  X={x:+d}mm  Y={y:+d}mm  Z={z}mm  夹爪={grip}'
    elif cid == CAN_ID_E_STOP:
        return '⚠ E_STOP !!!' if (data[0] if data else 0) else 'E_STOP 解除'
    elif 0x200 <= cid <= 0x2FF:
        motor = (cid - 0x200) // 16
        sub = (cid - 0x200) % 16
        names = {0: 'POS_CMD', 1: 'VEL_CMD', 2: 'TORQUE', 3: 'STOP', 4: 'HOME'}
        if sub == 0 and len(data) >= 8:
            pos, vel = struct.unpack('<ii', data[:8])
            return f'M{motor} POS_CMD  target={pos}  max_vel={vel}'
        elif sub == 1:
            vel = struct.unpack('<i', data[:4])[0]
            return f'M{motor} VEL_CMD  target={vel}'
        return f'M{motor} {names.get(sub, "?")}  {data[:8].hex(" ")}'
    elif 0x300 <= cid <= 0x3FF:
        motor = (cid - 0x300) // 16
        sub = (cid - 0x300) % 16
        if sub == 0 and len(data) >= 8:
            pos, vel, cur = struct.unpack('<ihh', data[:8])
            return f'M{motor} POS_FB  pos={pos}  vel={vel}  cur={cur}mA'
        elif sub == 1 and len(data) >= 6:
            s, t, v, e = struct.unpack('<bBhH', data[:6])
            return f'M{motor} STATUS_FB  {MOTOR_MAP.get(s,"?")}  {t}°C  {v}mV  err=0x{e:04X}'

    elif cid == 0x321:
        return f'STM32 HEARTBEAT  数据={data.hex(" ")}'

    # 未识别 → 原始 hex
    return f'{name}  {data.hex(" ")}'


# ============================================================
# 主界面
# ============================================================
class CanUpperComputer:
    def __init__(self, force_mock: bool = False):
        self.force_mock = force_mock
        self.backend: Optional[CanBackend] = None
        self.rx_running = False
        self.rx_thread: Optional[threading.Thread] = None
        self.heartbeat_running = False
        self.heartbeat_thread: Optional[threading.Thread] = None
        self.frame_count_tx = 0
        self.frame_count_rx = 0
        self.auto_scroll = True

        # ---- 主窗口 ----
        self.root = tk.Tk()
        self.root.title('CAN 上位机 — 智能搬运机器人 v2.0')
        self.root.geometry('1280x820')
        self.root.configure(bg=DARK_BG)
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        # 样式
        self._setup_styles()
        self._build_ui()

        # 状态栏
        self._update_status('就绪 — 点击"连接 CAN"开始')

        # 自动连接
        self.root.after(500, self._auto_connect)

    # ================================================================
    # 样式
    # ================================================================
    def _setup_styles(self):
        style = ttk.Style()
        style.theme_use('clam')

        # 框架
        style.configure('Dark.TFrame', background=DARK_BG)
        style.configure('Panel.TFrame', background=PANEL_BG)
        style.configure('Title.TLabel', background=PANEL_BG, foreground=ACCENT,
                        font=('Microsoft YaHei', 11, 'bold'))
        style.configure('Normal.TLabel', background=PANEL_BG, foreground=DARK_FG,
                        font=('Microsoft YaHei', 9))
        style.configure('Small.TLabel', background=PANEL_BG, foreground='#888',
                        font=('Consolas', 8))
        style.configure('Status.TLabel', background=DARK_BG, foreground=ELECTRIC_GREEN,
                        font=('Consolas', 10))

        # 按钮
        style.configure('Send.TButton', font=('Microsoft YaHei', 9),
                        background=BTN_BG, foreground=BTN_FG)
        style.configure('Danger.TButton', font=('Microsoft YaHei', 10, 'bold'),
                        background=DANGER, foreground='#1E1E2E')
        style.configure('Accent.TButton', font=('Microsoft YaHei', 9),
                        background=ACCENT, foreground='#1E1E2E')

        # Combobox
        style.configure('Dark.TCombobox', fieldbackground=ENTRY_BG, background=BTN_BG,
                        foreground=DARK_FG, arrowcolor=DARK_FG)

    def _build_ui(self):
        # ---- 顶部状态栏 ----
        top_bar = tk.Frame(self.root, bg=DARK_BG, height=36)
        top_bar.pack(fill=tk.X, padx=5, pady=(5, 0))
        top_bar.pack_propagate(False)

        self.lbl_status = tk.Label(top_bar, text='', bg=DARK_BG, fg=ELECTRIC_GREEN,
                                   font=('Consolas', 10), anchor=tk.W)
        self.lbl_status.pack(side=tk.LEFT, padx=10, fill=tk.X, expand=True)

        self.lbl_stats = tk.Label(top_bar, text='TX:0  RX:0', bg=DARK_BG, fg='#888',
                                  font=('Consolas', 9))
        self.lbl_stats.pack(side=tk.RIGHT, padx=10)

        # ---- 主区域: 两栏 ----
        main_pane = tk.PanedWindow(self.root, orient=tk.HORIZONTAL,
                                   bg=DARK_BG, sashwidth=4)
        main_pane.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        left = tk.Frame(main_pane, bg=DARK_BG)
        right = tk.Frame(main_pane, bg=DARK_BG)
        main_pane.add(left, minsize=420)
        main_pane.add(right, minsize=600)

        self._build_left_panel(left)
        self._build_right_panel(right)

        # ---- 底栏 ----
        bottom = tk.Frame(self.root, bg=DARK_BG, height=28)
        bottom.pack(fill=tk.X, padx=5, pady=(0, 5))
        bottom.pack_propagate(False)

        self.lbl_conn = tk.Label(bottom, text='● 未连接', bg=DARK_BG, fg=DANGER,
                                 font=('Consolas', 9))
        self.lbl_conn.pack(side=tk.LEFT, padx=10)

        self.btn_connect = tk.Button(bottom, text='连接 CAN', bg=SUCCESS, fg='#111',
                                     font=('Microsoft YaHei', 9, 'bold'),
                                     command=self._toggle_connect, width=10)
        self.btn_connect.pack(side=tk.RIGHT, padx=10)

        # CAN 配置区域
        tk.Label(bottom, text='接口:', bg=DARK_BG, fg=DARK_FG,
                font=('Consolas', 9)).pack(side=tk.RIGHT)
        iface_values = ['PCAN_USBBUS1', 'PCAN_USBBUS2', 'can0', 'vcan0', 'mock']
        self.cmb_iface = ttk.Combobox(bottom, values=iface_values,
                                      width=8, state='readonly')
        self.cmb_iface.set('PCAN_USBBUS1' if sys.platform == 'win32' else 'can0')
        self.cmb_iface.pack(side=tk.RIGHT, padx=(2, 5))

    # ================================================================
    # 左栏 — 发送面板
    # ================================================================
    def _build_left_panel(self, parent):
        canvas = tk.Canvas(parent, bg=DARK_BG, highlightthickness=0)
        scrollbar = tk.Scrollbar(parent, orient=tk.VERTICAL, command=canvas.yview)
        scroll_frame = tk.Frame(canvas, bg=DARK_BG)

        scroll_frame.bind('<Configure>', lambda e: canvas.configure(
            scrollregion=canvas.bbox('all')))
        canvas.create_window((0, 0), window=scroll_frame, anchor='nw')
        canvas.configure(yscrollcommand=scrollbar.set)

        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # 鼠标滚轮
        def _on_mousewheel(event):
            canvas.yview_scroll(int(-1 * (event.delta / 120)), 'units')
        canvas.bind_all('<MouseWheel>', _on_mousewheel)
        canvas.bind('<Enter>', lambda e: canvas.bind_all('<MouseWheel>', _on_mousewheel))
        canvas.bind('<Leave>', lambda e: canvas.unbind_all('<MouseWheel>'))

        # ===== 1. GRAB 抓取指令 =====
        self._section(scroll_frame, '🎯 GRAB 抓取指令', ACCENT)
        frm = tk.Frame(scroll_frame, bg=PANEL_BG)
        frm.pack(fill=tk.X, padx=10, pady=(0, 5))

        self.grab_vars = {}
        for i, (label, var_name, default) in enumerate([
            ('X (mm)', 'x', '0'), ('Y (mm)', 'y', '0'), ('Z (mm)', 'z', '100')]):
            tk.Label(frm, text=label, bg=PANEL_BG, fg=DARK_FG,
                    font=('Consolas', 8)).grid(row=0, column=i*2, padx=(5,1), pady=2)
            v = tk.StringVar(value=default)
            self.grab_vars[var_name] = v
            tk.Entry(frm, textvariable=v, width=7, bg=ENTRY_BG, fg=DARK_FG,
                    insertbackground=DARK_FG, font=('Consolas', 10),
                    relief='flat').grid(row=0, column=i*2+1, padx=(1,5), pady=2)

        # 颜色选择
        tk.Label(frm, text='颜色', bg=PANEL_BG, fg=DARK_FG,
                font=('Consolas', 8)).grid(row=1, column=0, padx=(5,1), pady=2, sticky='e')
        self.grab_color = ttk.Combobox(frm, values=[
            'RED', 'GREEN', 'BLUE', 'YELLOW',
            'BLACK', 'WHITE', 'ORANGE', 'PURPLE',
            'LIGHT_BLUE', 'GRAY',
        ],
                                       width=7, state='readonly')
        self.grab_color.set('RED')
        self.grab_color.grid(row=1, column=1, padx=(1,5), pady=2, sticky='w')

        tk.Button(frm, text='▶ 发送', bg=SUCCESS, fg='#111',
                  font=('Microsoft YaHei', 9, 'bold'),
                  command=self._send_grab, width=6).grid(
            row=1, column=4, columnspan=2, padx=10, pady=5)

        # ===== 2. PLACE 放置指令 =====
        self._section(scroll_frame, '📥 PLACE 放置指令', ACCENT)
        frm = tk.Frame(scroll_frame, bg=PANEL_BG)
        frm.pack(fill=tk.X, padx=10, pady=(0, 5))

        self.place_vars = {}
        for i, (label, var_name, default) in enumerate([
            ('X (mm)', 'x', '0'), ('Y (mm)', 'y', '0'),
            ('Z (mm)', 'z', '0'), ('层数', 'layer', '0'),
            ('靶号', 'target', '1')]):
            tk.Label(frm, text=label, bg=PANEL_BG, fg=DARK_FG,
                    font=('Consolas', 8)).grid(row=0, column=i*2, padx=(5,1), pady=2)
            v = tk.StringVar(value=default)
            self.place_vars[var_name] = v
            tk.Entry(frm, textvariable=v, width=6, bg=ENTRY_BG, fg=DARK_FG,
                    insertbackground=DARK_FG, font=('Consolas', 10),
                    relief='flat').grid(row=0, column=i*2+1, padx=(1,3), pady=2)

        tk.Button(frm, text='▶ 发送', bg=SUCCESS, fg='#111',
                  font=('Microsoft YaHei', 9, 'bold'),
                  command=self._send_place, width=6).grid(
            row=0, column=10, padx=8, pady=5)

        # ===== 3. OFFSET 精对位 =====
        self._section(scroll_frame, '🔍 OFFSET 精对位偏移', WARN)
        frm = tk.Frame(scroll_frame, bg=PANEL_BG)
        frm.pack(fill=tk.X, padx=10, pady=(0, 5))

        self.offset_vars = {}
        for i, (label, var_name, default) in enumerate([
            ('dX μm', 'x', '0'), ('dY μm', 'y', '0'), ('dZ μm', 'z', '0')]):
            tk.Label(frm, text=label, bg=PANEL_BG, fg=DARK_FG,
                    font=('Consolas', 8)).grid(row=0, column=i*2, padx=(5,1))
            v = tk.StringVar(value=default)
            self.offset_vars[var_name] = v
            tk.Entry(frm, textvariable=v, width=7, bg=ENTRY_BG, fg=DARK_FG,
                    insertbackground=DARK_FG, font=('Consolas', 10),
                    relief='flat').grid(row=0, column=i*2+1, padx=(1,5))

        self.offset_inpos = tk.BooleanVar(value=False)
        tk.Checkbutton(frm, text='到位 ±1mm', variable=self.offset_inpos,
                       bg=PANEL_BG, fg=DARK_FG, selectcolor=PANEL_BG,
                       font=('Consolas', 8)).grid(row=0, column=6, padx=5)

        tk.Button(frm, text='▶ 发送', bg=SUCCESS, fg='#111',
                  font=('Microsoft YaHei', 9, 'bold'),
                  command=self._send_offset, width=6).grid(
            row=0, column=7, padx=8, pady=5)

        # ===== 4. 快速控制 =====
        self._section(scroll_frame, '⚡ 快速控制', None)
        frm = tk.Frame(scroll_frame, bg=PANEL_BG)
        frm.pack(fill=tk.X, padx=10, pady=(0, 5))

        tk.Button(frm, text='♥ 心跳', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 9), command=self._send_heartbeat, width=8).pack(
            side=tk.LEFT, padx=5, pady=5)

        self.hb_auto = tk.BooleanVar(value=False)
        tk.Checkbutton(frm, text='自动 100ms', variable=self.hb_auto,
                       bg=PANEL_BG, fg=DARK_FG, selectcolor=PANEL_BG,
                       font=('Consolas', 8),
                       command=self._toggle_auto_heartbeat).pack(side=tk.LEFT, padx=5)

        tk.Button(frm, text='TASK_DONE', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 9), command=self._send_task_done, width=10).pack(
            side=tk.LEFT, padx=5, pady=5)

        # E-STOP 大按钮
        self.btn_estop = tk.Button(frm, text='⚠ E-STOP', bg=DANGER, fg='#111',
                                    font=('Microsoft YaHei', 12, 'bold'),
                                    command=lambda: self._send_e_stop(True),
                                    width=10, height=2)
        self.btn_estop.pack(side=tk.RIGHT, padx=8, pady=5)

        tk.Button(frm, text='解除急停', bg=WARN, fg='#111',
                  font=('Consolas', 9),
                  command=lambda: self._send_e_stop(False), width=8).pack(
            side=tk.RIGHT, padx=3, pady=5)

        # ===== 5. 电机调试 =====
        self._section(scroll_frame, '🔧 电机调试 (F103)', None)
        frm = tk.Frame(scroll_frame, bg=PANEL_BG)
        frm.pack(fill=tk.X, padx=10, pady=(0, 5))

        tk.Label(frm, text='电机', bg=PANEL_BG, fg=DARK_FG,
                font=('Consolas', 9)).pack(side=tk.LEFT, padx=(5,2))
        self.motor_id = ttk.Combobox(frm, values=[str(i) for i in range(6)],
                                     width=3, state='readonly')
        self.motor_id.set('0')
        self.motor_id.pack(side=tk.LEFT, padx=(0,5))

        self.motor_pos = tk.StringVar(value='0')
        tk.Label(frm, text='位置', bg=PANEL_BG, fg=DARK_FG,
                font=('Consolas', 8)).pack(side=tk.LEFT, padx=(5,1))
        tk.Entry(frm, textvariable=self.motor_pos, width=8, bg=ENTRY_BG, fg=DARK_FG,
                insertbackground=DARK_FG, font=('Consolas', 10),
                relief='flat').pack(side=tk.LEFT, padx=(0,5))

        self.motor_vel = tk.StringVar(value='1000')
        tk.Label(frm, text='速度', bg=PANEL_BG, fg=DARK_FG,
                font=('Consolas', 8)).pack(side=tk.LEFT, padx=(5,1))
        tk.Entry(frm, textvariable=self.motor_vel, width=8, bg=ENTRY_BG, fg=DARK_FG,
                insertbackground=DARK_FG, font=('Consolas', 10),
                relief='flat').pack(side=tk.LEFT, padx=(0,5))

        tk.Button(frm, text='POS', bg=BTN_BG, fg=BTN_FG, font=('Consolas', 8),
                  command=self._send_motor_pos, width=4).pack(side=tk.LEFT, padx=2, pady=5)
        tk.Button(frm, text='STOP', bg=DANGER, fg='#111', font=('Consolas', 8),
                  command=self._send_motor_stop, width=5).pack(side=tk.LEFT, padx=2, pady=5)

        # ===== 6. Mock 模式注入 =====
        self._section(scroll_frame, '🧪 Mock 注入 (模拟 F407 回复)', None)
        frm = tk.Frame(scroll_frame, bg=PANEL_BG)
        frm.pack(fill=tk.X, padx=10, pady=(0, 5))

        tk.Button(frm, text='注入 STATUS(IDLE)', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 8),
                  command=lambda: self._inject_status(0)).pack(side=tk.LEFT, padx=2, pady=5)
        tk.Button(frm, text='注入 STATUS(BUSY)', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 8),
                  command=lambda: self._inject_status(1)).pack(side=tk.LEFT, padx=2, pady=5)
        tk.Button(frm, text='注入 POSE', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 8),
                  command=self._inject_pose).pack(side=tk.LEFT, padx=2, pady=5)
        tk.Button(frm, text='注入 M0 POS_FB', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 8),
                  command=lambda: self._inject_motor_fb(0)).pack(side=tk.LEFT, padx=2, pady=5)
        tk.Button(frm, text='注入 ERROR', bg=DANGER, fg='#111',
                  font=('Consolas', 8),
                  command=self._inject_error).pack(side=tk.LEFT, padx=2, pady=5)

    def _section(self, parent, title, color):
        frm = tk.Frame(parent, bg=PANEL_BG, height=28)
        frm.pack(fill=tk.X, padx=5, pady=(10, 2))
        frm.pack_propagate(False)
        lbl = tk.Label(frm, text=title, bg=PANEL_BG,
                       fg=(color or DARK_FG),
                       font=('Microsoft YaHei', 10, 'bold'))
        lbl.pack(anchor=tk.W, padx=10, pady=2)

    # ================================================================
    # 右栏 — 接收日志
    # ================================================================
    def _build_right_panel(self, parent):
        # 工具栏
        toolbar = tk.Frame(parent, bg=DARK_BG)
        toolbar.pack(fill=tk.X, pady=(0, 3))

        tk.Label(toolbar, text='📡 CAN 总线监听', bg=DARK_BG, fg=ACCENT,
                font=('Microsoft YaHei', 10, 'bold')).pack(side=tk.LEFT, padx=5)

        self.log_auto = tk.BooleanVar(value=True)
        tk.Checkbutton(toolbar, text='自动滚动', variable=self.log_auto,
                       bg=DARK_BG, fg=DARK_FG, selectcolor=DARK_BG,
                       font=('Consolas', 8)).pack(side=tk.LEFT, padx=10)

        tk.Button(toolbar, text='清空', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 8), command=self._clear_log, width=5).pack(
            side=tk.RIGHT, padx=3)

        tk.Button(toolbar, text='导出', bg=BTN_BG, fg=BTN_FG,
                  font=('Consolas', 8), command=self._export_log, width=5).pack(
            side=tk.RIGHT, padx=3)

        self.rx_pause = tk.BooleanVar(value=False)
        tk.Checkbutton(toolbar, text='暂停', variable=self.rx_pause,
                       bg=DARK_BG, fg=DARK_FG, selectcolor=DARK_BG,
                       font=('Consolas', 8)).pack(side=tk.RIGHT, padx=10)

        # 过滤器
        tk.Label(toolbar, text='过滤ID:', bg=DARK_BG, fg='#666',
                font=('Consolas', 8)).pack(side=tk.RIGHT)
        self.filter_id = tk.StringVar(value='')
        tk.Entry(toolbar, textvariable=self.filter_id, width=8,
                 bg=ENTRY_BG, fg=DARK_FG, insertbackground=DARK_FG,
                 font=('Consolas', 9), relief='flat').pack(side=tk.RIGHT, padx=(2,5))

        # 日志区域
        self.log_text = scrolledtext.ScrolledText(
            parent, bg=LOG_BG, fg=ELECTRIC_GREEN,
            insertbackground=ELECTRIC_GREEN,
            font=('Consolas', 9), relief='flat',
            wrap=tk.WORD, state=tk.DISABLED)
        self.log_text.pack(fill=tk.BOTH, expand=True)

        # 配置 tag 颜色
        self.log_text.tag_config('tx', foreground='#89B4FA')    # 蓝 — 发送
        self.log_text.tag_config('rx', foreground='#A6E3A1')    # 绿 — 接收
        self.log_text.tag_config('err', foreground='#F38BA8')   # 红 — 错误/E-STOP
        self.log_text.tag_config('warn', foreground='#F9E2AF')  # 黄 — 警告
        self.log_text.tag_config('info', foreground='#888')     # 灰 — 系统信息

    # ================================================================
    # 发送动作
    # ================================================================
    def _send_grab(self):
        try:
            x = int(self.grab_vars['x'].get())
            y = int(self.grab_vars['y'].get())
            z = int(self.grab_vars['z'].get())
            c = COLOR_REV.get(self.grab_color.get().upper(), 0)
            data = encode_grab(x, y, z, c)
            self._do_send(CAN_ID_GRAB_CMD, data)
        except ValueError as e:
            messagebox.showerror('参数错误', f'请输入有效整数: {e}')

    def _send_place(self):
        try:
            x = int(self.place_vars['x'].get())
            y = int(self.place_vars['y'].get())
            z = int(self.place_vars['z'].get())
            layer = int(self.place_vars['layer'].get())
            target = int(self.place_vars['target'].get())
            data = encode_place(x, y, z, layer, target)
            self._do_send(CAN_ID_PLACE_CMD, data)
        except ValueError as e:
            messagebox.showerror('参数错误', f'请输入有效整数: {e}')

    def _send_offset(self):
        try:
            ox = int(self.offset_vars['x'].get())
            oy = int(self.offset_vars['y'].get())
            oz = int(self.offset_vars['z'].get())
            data = encode_offset(ox, oy, oz, self.offset_inpos.get())
            self._do_send(CAN_ID_OFFSET_CORR, data)
        except ValueError as e:
            messagebox.showerror('参数错误', f'请输入有效整数: {e}')

    def _send_heartbeat(self):
        self._do_send(CAN_ID_HEARTBEAT, encode_heartbeat())

    def _send_task_done(self):
        self._do_send(CAN_ID_TASK_DONE, encode_task_done(0, 10, 500))

    def _send_e_stop(self, active: bool):
        if active:
            ok = messagebox.askokcancel('⚠ 急停确认',
                                        '确认发送急停信号？\n\n所有电机将在 10ms 内断电！')
            if not ok:
                return
            self.btn_estop.config(bg='#FF0000', text='⚠ 已急停 !!!')
            self.root.after(3000, lambda: self.btn_estop.config(
                bg=DANGER, text='⚠ E-STOP'))

        self._do_send(CAN_ID_E_STOP, encode_e_stop(active))
        if not active:
            self.btn_estop.config(bg=DANGER, text='⚠ E-STOP')

    def _send_motor_pos(self):
        try:
            m = int(self.motor_id.get())
            pos = int(self.motor_pos.get())
            vel = int(self.motor_vel.get())
            data = encode_motor_pos(pos, vel)
            self._do_send(0x200 + m * 16, data)
        except ValueError:
            pass

    def _send_motor_stop(self):
        m = int(self.motor_id.get())
        self._do_send(0x200 + m * 16 + 3, encode_motor_stop(0))

    def _inject_status(self, state):
        if isinstance(self.backend, MockCanBackend):
            self.backend.inject_status(state)
            self._log('info', f'[Mock] Injected STATUS ({STATE_MAP.get(state, "?")})')
        else:
            self._log('info', '[提示] Mock 注入仅在工作模式有效，请使用 --mock')

    def _inject_pose(self):
        if isinstance(self.backend, MockCanBackend):
            self.backend.inject_pose()
            self._log('info', '[Mock] Injected POSE_FB')
        else:
            self._log('info', '[提示] Mock 注入仅在工作模式有效')

    def _inject_motor_fb(self, motor):
        if isinstance(self.backend, MockCanBackend):
            self.backend.inject_motor_fb(motor, pos=500)
            self._log('info', f'[Mock] Injected M{motor} POS_FB')
        else:
            self._log('info', '[提示] Mock 注入仅在工作模式有效')

    def _inject_error(self):
        if isinstance(self.backend, MockCanBackend):
            data = struct.pack('<BBB5x', 1, 0x10, 0xFF)
            self.backend.inject(RawFrame(CAN_ID_ERROR_REPORT, data, time.time()))
            self._log('info', '[Mock] Injected ERROR_REPORT')
        else:
            self._log('info', '[提示] Mock 注入仅在工作模式有效')

    def _do_send(self, can_id: int, data: bytes):
        if self.backend is None:
            messagebox.showwarning('未连接', '请先点击右下角"连接 CAN"')
            return

        name = CAN_NAMES.get(can_id, f'0x{can_id:03X}')
        self._log('tx', f'[TX] {name:16s} 0x{can_id:03X}  [{len(data)}] {data.hex(" ")}')
        self.backend.send(can_id, data)
        self.frame_count_tx += 1
        self._update_stats()

    # ================================================================
    # CAN 连接管理
    # ================================================================
    def _auto_connect(self):
        if self.force_mock:
            self.cmb_iface.set('mock')

        iface = self.cmb_iface.get()
        if iface == 'mock' or self.force_mock:
            self._connect_mock()

    def _toggle_connect(self):
        if self.backend is not None:
            self._disconnect()
        else:
            iface = self.cmb_iface.get()
            if iface == 'mock' or self.force_mock:
                self._connect_mock()
            elif iface.startswith('PCAN'):
                ch = PcanBackend.CHANNELS.get(iface, 0x51)
                self._connect_pcan(ch)
            elif _find_linux_can_ifaces():
                self._connect_real(iface)
            else:
                # 尝试 PCAN → socketCAN → mock
                if sys.platform == 'win32':
                    self._connect_pcan(0x51)
                else:
                    self._connect_real(iface)

    def _connect_mock(self):
        self.backend = MockCanBackend()
        self.backend.open()
        self._on_connected('mock (虚拟 CAN)')

    def _connect_pcan(self, channel: int):
        """连接 PCAN-USB 硬件"""
        ch_names = {v: k for k, v in PcanBackend.CHANNELS.items()}
        ch_name = ch_names.get(channel, f'PCAN(0x{channel:02X})')

        backend = PcanBackend(channel)
        ok, err = backend.open()
        if ok:
            self.backend = backend
            self._on_connected(f'{ch_name} @ 1Mbps (PCAN-USB)')
        else:
            self._log('error', f'[!] PCAN-USB 连接失败: {err}')
            self._log('info', '[提示] 检查: 设备是否已插入? 驱动是否已安装? 是否被其他软件占用?')

    def _connect_real(self, iface: str):
        backend = SocketCanBackend(iface)
        if backend.open():
            self.backend = backend
            self._on_connected(f'{iface} @ 1Mbps')
        else:
            self._log('warn', f'[!] 连接 {iface} 失败，切换到 mock 模式')
            self.cmb_iface.set('mock')
            self._connect_mock()

    def _disconnect(self):
        self._rx_stop()
        self._hb_stop()
        if self.backend:
            self.backend.close()
        self.backend = None
        self.lbl_conn.config(text='● 未连接', fg=DANGER)
        self.btn_connect.config(text='连接 CAN', bg=SUCCESS)
        self._update_status('已断开')

    def _on_connected(self, desc: str):
        self._rx_start()
        self.lbl_conn.config(text=f'● 已连接 {desc}', fg=SUCCESS)
        self.btn_connect.config(text='断开', bg=DANGER)
        self._log('info', f'[✓] CAN 已连接 — {desc}')
        self._update_status(f'已连接 — {desc}')

    # ================================================================
    # 接收线程
    # ================================================================
    def _rx_start(self):
        self.rx_running = True
        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()

    def _rx_stop(self):
        self.rx_running = False
        if self.rx_thread:
            self.rx_thread.join(timeout=1.0)

    def _rx_loop(self):
        while self.rx_running:
            if self.rx_pause.get():
                time.sleep(0.1)
                continue

            if self.backend:
                frame = self.backend.recv(timeout=0.05)
                if frame:
                    self.frame_count_rx += 1

                    # 过滤器
                    filt = self.filter_id.get().strip()
                    if filt:
                        try:
                            if frame.id != int(filt, 16):
                                continue
                        except ValueError:
                            pass

                    # 解码并显示
                    decoded = decode_frame(frame)
                    tag = 'rx'
                    if frame.id == CAN_ID_E_STOP:
                        tag = 'err'
                    elif frame.id == CAN_ID_ERROR_REPORT:
                        tag = 'err'
                    elif frame.id == CAN_ID_HEARTBEAT:
                        tag = 'info'

                    self._log(tag, f'[RX] {decoded}')

                    # 更新统计
                    self.root.after(0, self._update_stats)

            time.sleep(0.001)

    # ================================================================
    # 心跳线程
    # ================================================================
    def _toggle_auto_heartbeat(self):
        if self.hb_auto.get():
            self._hb_start()
        else:
            self._hb_stop()

    def _hb_start(self):
        self.heartbeat_running = True
        self.heartbeat_thread = threading.Thread(target=self._hb_loop, daemon=True)
        self.heartbeat_thread.start()

    def _hb_stop(self):
        self.heartbeat_running = False
        if self.heartbeat_thread:
            self.heartbeat_thread.join(timeout=1.0)

    def _hb_loop(self):
        while self.heartbeat_running:
            if self.backend:
                self.backend.send(CAN_ID_HEARTBEAT, encode_heartbeat())
                self.frame_count_tx += 1
            time.sleep(0.1)

    # ================================================================
    # 日志与状态
    # ================================================================
    def _log(self, tag: str, msg: str):
        """线程安全地写入日志"""
        timestamp = datetime.now().strftime('%H:%M:%S.%f')[:-4]

        def _append():
            self.log_text.config(state=tk.NORMAL)
            self.log_text.insert(tk.END, f'{timestamp}  ', 'info')
            self.log_text.insert(tk.END, f'{msg}\n', tag)
            self.log_text.config(state=tk.DISABLED)

            if self.log_auto.get():
                self.log_text.see(tk.END)

            # 限制行数
            line_count = int(self.log_text.index('end-1c').split('.')[0])
            if line_count > 5000:
                self.log_text.config(state=tk.NORMAL)
                self.log_text.delete('1.0', f'{line_count - 4000}.0')
                self.log_text.config(state=tk.DISABLED)

        self.root.after(0, _append)

    def _clear_log(self):
        self.log_text.config(state=tk.NORMAL)
        self.log_text.delete('1.0', tk.END)
        self.log_text.config(state=tk.DISABLED)

    def _export_log(self):
        path = filedialog.asksaveasfilename(
            defaultextension='.log',
            filetypes=[('日志文件', '*.log'), ('文本', '*.txt'), ('全部', '*.*')],
            initialfile=f'can_log_{datetime.now().strftime("%Y%m%d_%H%M%S")}.log')
        if path:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(self.log_text.get('1.0', tk.END))
            self._log('info', f'[✓] 日志已导出: {path}')

    def _update_status(self, msg: str):
        self.root.after(0, lambda: self.lbl_status.config(text=msg))

    def _update_stats(self):
        self.root.after(0, lambda: self.lbl_stats.config(
            text=f'TX:{self.frame_count_tx}  RX:{self.frame_count_rx}'))

    def _on_close(self):
        self._rx_stop()
        self._hb_stop()
        if self.backend:
            self.backend.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


# ============================================================
# 入口
# ============================================================
def main():
    import argparse
    parser = argparse.ArgumentParser(description='CAN Upper Computer')
    parser.add_argument('--mock', action='store_true', help='Force mock mode')
    args = parser.parse_args()

    # 检测平台
    is_linux = sys.platform.startswith('linux')
    force_mock = args.mock

    app = CanUpperComputer(force_mock=force_mock)
    app.run()


if __name__ == '__main__':
    main()
