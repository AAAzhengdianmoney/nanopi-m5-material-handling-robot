# CAN 总线通讯协议规范 V1.0

> **历史版本说明**：本文档中的 F407/F103 节点命名来自早期控制链设计。当前公开项目采用 H750 作为车体控制/网关、N32G452 作为驱动和机械臂执行节点。本文保留早期 CAN ID 与消息设计，供追踪协议演变使用；它不证明当前整车固件已按本表完整联调。当前架构取舍和验证边界见 [`ENGINEERING_DECISIONS.md`](ENGINEERING_DECISIONS.md)。

**项目**: 智能搬运机器人视觉系统 (NanoPi M5 RK3576)
**物理层**: ISO 11898-2, CAN 2.0A, 1 Mbps
**日期**: 2026-06-24

---

## 1. 设计决策

| 决策项 | 选择 | 理由 |
|--------|------|------|
| 帧格式 | CAN 2.0A (11-bit ID) | 节点 < 10，2048 个 ID 足够；F103/F407/RK3576 全支持 |
| 上层协议 | **自定义轻量协议** | 封闭系统，无需与第三方 CANopen 设备互通；消息简单明确 |
| 速率 | 1 Mbps | 方案书已定；40m 总线长度内可靠（≤25m 可跑 1Mbps） |
| 数据编码 | 小端序 (Little-Endian) | ARM 原生字节序，零转换开销 |

### 为什么不选 CANopen？

你的系统是 RK3576 → F407 → F103 三级封闭控制链，消息类型 < 30 种。CANopen 的
Object Dictionary + NMT + SDO/PDO 对这么简单的链路是过度设计。
但建议**预留 CANopen DS402 兼容性**给 F103 电机层，方便后续更换标准伺服驱动器。

---

## 2. CAN ID 分配方案

采用**功能段 + 电机编号**的扁平分配，STM32 硬件滤波器可精确匹配。

```
┌─────────────────────────────────────────────────────────────┐
│  ID 范围      │ 方向           │ 用途                         │
├───────────────┼────────────────┼──────────────────────────────┤
│  0x001-0x0FF  │ RK3576 → F407  │ 视觉指令 (Vision Commands)   │
│  0x101-0x1FF  │ F407 → RK3576  │ 状态反馈 (Status Feedback)   │
│  0x200-0x2FF  │ F407 → F103s   │ 电机指令 (Motor Commands)    │
│  0x300-0x3FF  │ F103s → F407   │ 电机反馈 (Motor Feedback)    │
│  0x400-0x4FF  │ 所有节点       │ 紧急/广播 (Emergency/Broadcast)│
│  0x500-0x7FF  │ —              │ 预留                          │
└───────────────────────────────────────────────────────────────┘
```

### 电机子 ID 偏移公式

```
电机 m (m = 0..5):
  指令基址 = 0x200 + m × 16
  反馈基址 = 0x300 + m × 16
```

---

## 3. 消息详细定义

### 3.1 视觉 → F407 指令 (0x001–0x0FF)

#### 0x001 — GRAB_CMD（抓取指令）

RK3576 检测到目标物料后，向 F407 发送世界坐标系下的抓取点。

```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │  target_x_mm  │  target_y_mm  │  target_z_mm  │color │flags │
     │    int16_le    │    int16_le    │    int16_le    │ u8   │ u8   │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| 字段 | 偏移 | 类型 | 范围 | 说明 |
|------|------|------|------|------|
| target_x_mm | 0-1 | int16 | ±32767 mm | 世界坐标 X (mm) |
| target_y_mm | 2-3 | int16 | ±32767 mm | 世界坐标 Y (mm) |
| target_z_mm | 4-5 | int16 | 0-2000 mm | 抓取高度 Z (mm) |
| color | 6 | u8 | enum | 0=RED, 1=GREEN, 2=BLUE, 3=YELLOW |
| flags | 7 | u8 | bitmap | bit0:0=绝对坐标; bit1:0=常规抓取,1=侧面抓取 |

**典型数据**：`[0x88, 0x13, 0x40, 0x0D, 0x64, 0x00, 0x02, 0x00]`
→ X=5000mm, Y=3392mm, Z=100mm, 蓝色, 绝对坐标

---

#### 0x002 — PLACE_CMD（放置指令）

指定物料放置的目标区和堆叠层数。

```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │  place_x_mm    │  place_y_mm    │  place_z_mm    │layer │target│
     │    int16_le    │    int16_le    │    int16_le    │ u8   │ u8   │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| 字段 | 偏移 | 类型 | 范围 | 说明 |
|------|------|------|------|------|
| place_x_mm | 0-1 | int16 | mm | 放置区世界坐标 X |
| place_y_mm | 2-3 | int16 | mm | 放置区世界坐标 Y |
| place_z_mm | 4-5 | int16 | mm | 放置基准高度 Z |
| layer | 6 | u8 | 0-10 | 当前堆叠层数 (0=第一层) |
| target_number | 7 | u8 | 0-9 | 目标区编号 (1-3 对应左→右) |

---

#### 0x003 — OFFSET_CORRECTION（精对位偏移）

ArUco 下视相机检测到的微调偏移量。

```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │  offset_x_um   │  offset_y_um   │  offset_z_um   │in_pos│  rsv │
     │    int16_le    │    int16_le    │    int16_le    │ u8   │  u8  │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| 字段 | 偏移 | 类型 | 范围 | 说明 |
|------|------|------|------|------|
| offset_x_um | 0-1 | int16 | ±32767 μm | X 方向偏移 (1μm 分辨率) |
| offset_y_um | 2-3 | int16 | ±32767 μm | Y 方向偏移 |
| offset_z_um | 4-5 | int16 | ±32767 μm | Z 方向偏移 (可选) |
| in_position | 6 | u8 | 0/1 | 1 = 当前误差 < ±1mm, 可放置 |
| rsv | 7 | u8 | — | 保留 |

---

#### 0x004 — TASK_DONE（任务完成通知）

```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │ result │score │  elapsed_ms   │  rsv (4 bytes)          │
     │  u8   │ u8   │   uint16_le   │                         │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| 字段 | 偏移 | 类型 | 说明 |
|------|------|------|------|
| result | 0 | u8 | 0=成功, 1=脱靶, 2=超时, 3=物料缺失 |
| score | 1 | u8 | 0-10 环数 |
| elapsed_ms | 2-3 | u16 | 本次任务耗时 (ms) |

---

#### 0x005 — HEARTBEAT（心跳）

```
Byte:  0      1-7
     ┌──────┬──────────────┐
     │ 0xAA │   保留       │
     │  u8  │              │
     └──────┴──────────────┘
```

F407 若 **连续 3 个周期 (建议 100ms 周期)** 未收到心跳，应判定视觉系统离线并执行安全停止。

---

### 3.2 F407 → RK3576 反馈 (0x101–0x1FF)

#### 0x101 — STATUS（控制器状态）

```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │state │bat_pct│  error_code  │  progress    │  rsv (2B)  │
     │ u8   │  u8   │   uint16_le  │   uint8      │            │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| state | 含义 |
|-------|------|
| 0x00 | IDLE — 空闲，等待指令 |
| 0x01 | BUSY — 正在执行运动 |
| 0x02 | READY — 到达目标，等待确认 |
| 0x03 | ERROR — 故障，见 error_code |
| 0x04 | E_STOP — 急停中 |
| 0x05 | HOMING — 回零中 |

---

#### 0x102 — POSE_FEEDBACK（当前姿态）

```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │   x_mm       │   y_mm       │   z_mm       │grip  │rsv   │
     │   int16_le   │   int16_le   │   int16_le   │ u8   │ u8   │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| 字段 | 说明 |
|------|------|
| x/y/z_mm | 末端执行器当前世界坐标 |
| gripper | 0=张开, 1=闭合, 2=有负载 |

---

#### 0x103 — GRAB_COMPLETE（抓取完成）

```
Byte:  0      1-7
     ┌──────┬──────────────┐
     │result│   保留       │
     │ u8   │              │
     └──────┴──────────────┘
```

| result | 含义 |
|--------|------|
| 0 | 抓取成功 |
| 1 | 未抓到 (真空检测失败) |
| 2 | 抓取超时 |

---

#### 0x105 — ERROR_REPORT（错误上报）

```
Byte:  0      1      2      3-7
     ┌──────┬──────┬──────┬──────────┐
     │level │  code│motor │  保留    │
     │ u8   │  u8  │ u8   │          │
     └──────┴──────┴──────┴──────────┘
```

| level | 含义 |
|-------|------|
| 0=WARN (可恢复) | 1=ERROR (停止当前任务) | 2=FATAL (急停) |

错误码表见附录 A。

---

### 3.3 F407 → F103 电机指令 (0x200–0x2FF)

| ID 偏移 | 消息名 | 数据格式 |
|---------|--------|----------|
| `0x200 + m*16 + 0` | POS_CMD | target_pos (i32), max_vel (i32) — 编码器脉冲 |
| `0x200 + m*16 + 1` | VEL_CMD | target_vel (i32) — 脉冲/s |
| `0x200 + m*16 + 2` | TORQUE_CMD | target_torque (i16) — ‰额定, Kp (u16), Kd (u16) |
| `0x200 + m*16 + 3` | STOP | mode (u8): 0=减速停, 1=急停, 2=自由停 |
| `0x200 + m*16 + 4` | HOME | direction (u8): 0=正向, 1=反向; speed (u16) |

**POS_CMD 帧格式**：
```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │          target_position (int32_le)    │    max_velocity (int32_le)    │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

### 3.4 F103 → F407 电机反馈 (0x300–0x3FF)

| ID 偏移 | 消息名 | 数据格式 |
|---------|--------|----------|
| `0x300 + m*16 + 0` | POS_FB | position (i32), velocity (i16), current (u16 mA) |
| `0x300 + m*16 + 1` | STATUS_FB | state (u8), temp (i8 °C), voltage (u16 mV), error (u16) |

**POS_FB 帧格式**：
```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │     position (int32_le)     │ velocity(i16)│current(u16) │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

**STATUS_FB 帧格式**：
```
Byte:  0      1      2      3      4      5      6      7
     ┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
     │state │ temp │    voltage    │  error_code   │  rsv (2B)  │
     │ u8   │ i8   │   uint16_le   │   uint16_le   │            │
     └──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┘
```

| state | 含义 |
|-------|------|
| 0x00 | DISABLED |
| 0x01 | READY |
| 0x02 | RUNNING |
| 0x03 | DONE (到位) |
| 0x04 | FAULT |

---

### 3.5 紧急/广播 (0x400–0x4FF)

| ID | 消息名 | 数据 |
|----|--------|------|
| 0x400 | E_STOP | `[0x01]` = 急停生效, `[0x00]` = 复位清除 |
| 0x401 | SYS_SYNC | 同步时间戳 uint32 (ms), 用于多节点时钟对齐 |

E_STOP 使用 CAN 最高优先级 (ID=0x400 在仲裁中优先于所有数据帧)，
任何节点均可发送。收到 E_STOP 后所有电机须在 10ms 内断电。

---

## 4. 通讯时序

### 4.1 标准任务周期 (正常模式)

```
RK3576                F407                   F103(s)
  │                     │                       │
  │─── GRAB_CMD ──────→│                       │  0ms
  │                     │─── POS_CMD(s) ──────→│  1ms
  │                     │←── POS_FB(s)  ───────│  2ms (持续)
  │←── STATUS(BUSY) ───│                       │  5ms
  │                     │                       │
  │─── OFFSET ────────→│                       │  ~500ms (到达目标区)
  │                     │                       │
  │←── STATUS(READY) ──│                       │  510ms
  │─── PLACE_CMD ─────→│                       │  520ms
  │                     │─── POS_CMD(s) ──────→│  521ms
  │                     │←── DONE ─────────────│  ~800ms
  │←── STATUS(IDLE) ───│                       │  810ms
  │─── TASK_DONE ─────→│                       │  820ms
  │                     │                       │
```

### 4.2 心跳周期

| 节点 | 周期 | 超时 |
|------|------|------|
| RK3576 → F407 | 100ms | 300ms (3个周期) |
| F407 → F103 | 50ms | 150ms |

### 4.3 总线负载预算

```
CAN 1Mbps = 125 KB/s 理论带宽

标准帧开销 (11-bit ID, 8B data): ~108 bits = 13.5 bytes/frame
实际数据率: ~74 KB/s

预算:
  - 6 路电机反馈 @ 500Hz = 6 × 500 × 13.5 = 40.5 KB/s (55%)
  - 6 路电机指令 @ 500Hz = 6 × 500 × 13.5 = 40.5 KB/s (55%)
  - 视觉指令 @ 20Hz       =  20 × 13.5 = 0.27 KB/s  (<1%)
  - 心跳                  =  10 × 13.5 = 0.13 KB/s  (<1%)
  ─────────────────────────────────────────────────
  合计: ~81.4 KB/s → 超出!

  调整策略（降低电机反馈到 200Hz 或分相发送）:
  - 电机反馈 @ 200Hz → 16.2 KB/s (22%)  ← 推荐
  - 电机指令 @ 500Hz → 40.5 KB/s (55%)  ← 保持
  - 以上 77% 负载，留 23% 余量
```

> **重要**：如果 6 路电机都需要 500Hz 实时反馈，建议启用第二条 CAN 总线
> (RK3576 有 5 路 CAN-FD 控制器，F407 有 2 路 CAN)，
> 将 F103 电机分为两组，每组 3 路使用独立 CAN 总线。

---

## 5. 错误处理

### 5.1 发送失败

CAN 控制器会自动重传。应用层只需检查 `TX mailbox` 是否空闲：
若连续 3 次发送失败 → 上报 ERROR (对应 ID 的 error 消息)

### 5.2 接收超时

| 消息 | 超时 | 动作 |
|------|------|------|
| GRAB_CMD 未收到 | — | RK3576 主动发起，F407 无需超时检测 |
| HEARTBEAT 超时 | 300ms | F407 减速停止，进入 SAFE 状态 |
| POS_FB 超时 | 150ms | F407 标记该电机 FAULT, 停止相关轴 |
| STATUS 超时 | 500ms | RK3576 在 UI 显示警告 |

### 5.3 数据完整性

CAN 硬件层已提供：
- CRC-15 校验
- 位填充错误检测
- ACK 确认
- 帧格式检查

应用层**无需额外校验和**。但仍建议关键指令 (GRAB_CMD, PLACE_CMD)
保留 byte[7] 作为序列号，接收端检测丢帧。

---

## 6. STM32 硬件滤波器配置建议

```c
// F407 侧 CAN1 滤波器 (接收 RK3576 → F407)
CAN_FilterTypeDef f;

// Filter Bank 0: 接收 ID 0x001 ~ 0x00F (Vision Commands)
f.FilterIdHigh   = 0x0000;  // ID = 0x000
f.FilterMaskIdHigh = 0x1FF0; // Mask: 忽略低4位
f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
f.FilterMode  = CAN_FILTERMODE_IDMASK;
f.FilterScale = CAN_FILTERSCALE_16BIT;
f.FilterBank  = 0;

// Filter Bank 1: 接收 E_STOP (0x400)
f.FilterIdHigh   = 0x4000;
f.FilterMaskIdHigh = 0x7FF0; // 精确匹配 0x400
f.FilterFIFOAssignment = CAN_FILTER_FIFO1;  // 高优先级 FIFO
f.FilterBank  = 1;
```

---

## 7. Python 端实现 (RK3576 发送)

```python
"""
can_protocol.py — CAN 2.0A 协议编码/解码
适用于 NanoPi M5 (RK3576) + MCP2515 或 socketCAN
"""
import struct
from dataclasses import dataclass
from enum import IntEnum


class ColorCode(IntEnum):
    RED = 0
    GREEN = 1
    BLUE = 2
    YELLOW = 3


class GrabFlags:
    ABSOLUTE = 0x00
    RELATIVE = 0x01
    SIDE_GRIP = 0x02


# ============================================================
# CAN ID 定义
# ============================================================
CAN_ID_GRAB_CMD        = 0x001
CAN_ID_PLACE_CMD       = 0x002
CAN_ID_OFFSET_CORR     = 0x003
CAN_ID_TASK_DONE       = 0x004
CAN_ID_HEARTBEAT       = 0x005
CAN_ID_STATUS          = 0x101
CAN_ID_POSE_FEEDBACK   = 0x102
CAN_ID_GRAB_COMPLETE   = 0x103
CAN_ID_ERROR_REPORT    = 0x105
CAN_ID_E_STOP          = 0x400


# ============================================================
# 编码函数 (RK3576 → F407)
# ============================================================
def encode_grab_cmd(x_mm: int, y_mm: int, z_mm: int,
                    color: ColorCode, flags: int = 0) -> bytes:
    """编码抓取指令"""
    return struct.pack('<hhhBB', x_mm, y_mm, z_mm, int(color), flags)


def encode_place_cmd(x_mm: int, y_mm: int, z_mm: int,
                     layer: int = 0, target_num: int = 0) -> bytes:
    """编码放置指令"""
    return struct.pack('<hhhBB', x_mm, y_mm, z_mm, layer, target_num)


def encode_offset_correction(offset_x_um: int, offset_y_um: int,
                             offset_z_um: int = 0,
                             in_position: bool = False) -> bytes:
    """编码精对位偏移"""
    return struct.pack('<hhhBB', offset_x_um, offset_y_um, offset_z_um,
                       int(in_position), 0)


def encode_heartbeat() -> bytes:
    """心跳帧"""
    return b'\xAA' + b'\x00' * 7


# ============================================================
# 解码函数 (F407 → RK3576)
# ============================================================
def decode_status(data: bytes) -> dict:
    state_map = {0: 'IDLE', 1: 'BUSY', 2: 'READY', 3: 'ERROR',
                 4: 'E_STOP', 5: 'HOMING'}
    state, batt, err, prog = struct.unpack('<BBHB', data[:5])
    return {'state': state_map.get(state, 'UNKNOWN'),
            'battery_pct': batt,
            'error_code': err,
            'progress_pct': prog}


def decode_pose_feedback(data: bytes) -> dict:
    x, y, z, grip = struct.unpack('<hhhB', data[:7])
    grip_map = {0: 'OPEN', 1: 'CLOSED', 2: 'LOADED'}
    return {'x_mm': x, 'y_mm': y, 'z_mm': z,
            'gripper': grip_map.get(grip, 'UNKNOWN')}


# ============================================================
# 发送助手
# ============================================================
class CanSender:
    """CAN 发送抽象层（在 NanoPi 上对接 socketCAN）"""
    def __init__(self, interface: str = "can0"):
        self.iface = interface
        self._sock = None
        self._seq = 0

    def open(self):
        import socket
        import struct as _struct
        self._sock = socket.socket(socket.AF_CAN,
                                    socket.SOCK_RAW,
                                    socket.CAN_RAW)
        self._sock.bind((self.iface,))

    def send(self, can_id: int, data: bytes):
        """发送标准 CAN 帧"""
        if len(data) > 8:
            raise ValueError("CAN 2.0A max 8 bytes per frame")
        # socketCAN frame: can_id (4B) + dlc (1B) + flags (1B) + data (8B)
        frame = struct.pack('<IBB3x8s', can_id & 0x7FF, len(data), 0, data)
        if self._sock:
            self._sock.send(frame)
        else:
            print(f"[CAN] ID=0x{can_id:03X} data={data.hex()}")

    def send_grab(self, x_mm, y_mm, z_mm, color, flags=0):
        data = encode_grab_cmd(x_mm, y_mm, z_mm, color, flags)
        self.send(CAN_ID_GRAB_CMD, data)

    def send_offset(self, ox_um, oy_um, oz_um=0, in_pos=False):
        data = encode_offset_correction(ox_um, oy_um, oz_um, in_pos)
        self.send(CAN_ID_OFFSET_CORR, data)

    def send_heartbeat(self):
        self.send(CAN_ID_HEARTBEAT, encode_heartbeat())
```

---

## 8. C 端实现 (F407 接收/发送)

```c
// can_protocol.h — F407 CAN 协议定义
#pragma once
#include <stdint.h>

// CAN ID
#define CAN_ID_GRAB_CMD      0x001
#define CAN_ID_PLACE_CMD     0x002
#define CAN_ID_OFFSET_CORR   0x003
#define CAN_ID_TASK_DONE     0x004
#define CAN_ID_HEARTBEAT     0x005
#define CAN_ID_STATUS        0x101
#define CAN_ID_POSE_FB       0x102
#define CAN_ID_GRAB_COMPLETE 0x103
#define CAN_ID_ERROR_REPORT  0x105
#define CAN_ID_E_STOP        0x400

// 电机 CAN ID
#define MOTOR_CMD_BASE(m)    (0x200 + (m) * 16)
#define MOTOR_FB_BASE(m)     (0x300 + (m) * 16)

// 状态枚举
typedef enum {
    STATE_IDLE   = 0x00,
    STATE_BUSY   = 0x01,
    STATE_READY  = 0x02,
    STATE_ERROR  = 0x03,
    STATE_ESTOP  = 0x04,
    STATE_HOMING = 0x05,
} SystemState;

// 抓取指令
typedef struct __attribute__((packed)) {
    int16_t  target_x_mm;
    int16_t  target_y_mm;
    int16_t  target_z_mm;
    uint8_t  color;   // 0=RED,1=GREEN,2=BLUE,3=YELLOW
    uint8_t  flags;   // bit0: 0=absolute
} GrabCmd;

// 放置指令
typedef struct __attribute__((packed)) {
    int16_t  place_x_mm;
    int16_t  place_y_mm;
    int16_t  place_z_mm;
    uint8_t  layer;
    uint8_t  target_number;
} PlaceCmd;

// 偏移修正
typedef struct __attribute__((packed)) {
    int16_t  offset_x_um;
    int16_t  offset_y_um;
    int16_t  offset_z_um;
    uint8_t  in_position;
    uint8_t  reserved;
} OffsetCorrection;

// 电机位置指令
typedef struct __attribute__((packed)) {
    int32_t  target_position;  // encoder counts
    int32_t  max_velocity;     // counts/s
} MotorPosCmd;

// 电机位置反馈
typedef struct __attribute__((packed)) {
    int32_t  position;
    int16_t  velocity;
    uint16_t current_ma;
} MotorPosFb;

// CAN 帧解析宏
#define CAN_PARSE(ptr, type)  ((type*)(ptr))
```

---

## 附录 A: 错误码表

| 错误码 | 级别 | 含义 |
|--------|------|------|
| 0x0001 | WARN | 电机温度 > 60°C |
| 0x0002 | WARN | 总线负载 > 80% |
| 0x0010 | ERROR | 电机过流 |
| 0x0011 | ERROR | 编码器异常 |
| 0x0012 | ERROR | 位置偏差 > 阈值 |
| 0x0013 | ERROR | 抓取真空失败 |
| 0x0020 | FATAL | 电机过热 (> 85°C) |
| 0x0021 | FATAL | 急停触发 |
| 0x0022 | FATAL | 通讯丢失 (heartbeat timeout) |
| 0x0023 | FATAL | 驱动器故障 |

## 附录 B: 总线布线建议

```
CAN_H ────┬─────────┬─────────┬─────────┐
          │         │         │         │
         120Ω      F407      F103#0   F103#1  ...  F103#N  120Ω
          │         │         │         │         │         │
CAN_L ────┴─────────┴─────────┴─────────┴─────────┴─────────┘

线材: 双绞屏蔽线 (CAN_H+CAN_L 对绞), 特征阻抗 120Ω
终端电阻: 120Ω ±1%, 两端各一个 (总线最远端)
支线长度: ≤ 30cm (从总线到节点)
```

---

*协议版本: V1.0 | 基于 CAN 2.0A / ISO 11898-2*
*F407 与 F103 间可选升级为 CANopen DS402 以兼容标准伺服驱动器*
