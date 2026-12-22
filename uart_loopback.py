#!/usr/bin/env python3
"""M5 UART8 回环测试：TX(Pin11) 短接到 RX(Pin13) 后，自己发数据自己收。

用法: sudo python3 uart_loopback.py
结果:
  - 收到自己发的数据 → UART8 TX/RX 硬件全通
  - 收不到 → TX 引脚没有信号输出（硬件/引脚问题）
"""
import os
import sys
import time
import termios
import select

PORT = "/dev/ttyS8"
BAUD = 115200

# 打开串口
fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)

# 配置 8N1 raw
tty = termios.tcgetattr(fd)
iflag, oflag, cflag, lflag, ispeed, ospeed, cc = tty
cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE)
cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
iflag &= ~(termios.IXON | termios.IXOFF | termios.IXANY | termios.ICRNL |
           termios.INLCR | termios.IGNCR | termios.ISTRIP)
oflag &= ~termios.OPOST
lflag &= ~(termios.ECHO | termios.ICANON | termios.ISIG)
cc[termios.VMIN] = 0
cc[termios.VTIME] = 1
speed = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW,
                  [iflag, oflag, cflag, lflag, speed, speed, cc])

# 先清空接收缓冲
try:
    os.read(fd, 256)
except (BlockingIOError, OSError):
    pass

msg = b"LOOPBACK-PIN11-TO-PIN13-42\r\n"
print(f"[TEST] 写入 {len(msg)} 字节: {msg.decode().strip()}")
os.write(fd, msg)

# 读 2 秒
time.sleep(0.3)
total = b""
deadline = time.time() + 2.0
while time.time() < deadline:
    r, _, _ = select.select([fd], [], [], 0.3)
    if r:
        data = os.read(fd, 256)
        if data:
            total += data
            if msg in total:
                break

os.close(fd)

if total:
    print(f"[RESULT] 收到 {len(total)} 字节: {total.decode('utf-8', 'replace')!r}")
    if msg in total:
        print("[RESULT] 回环成功！UART8 TX(Pin11) -> RX(Pin13) 数据完整返回")
        print("[RESULT] 说明 M5 的 TX 引脚有信号输出，问题在 USB-TTL 接线/对端")
    else:
        print("[RESULT] 收到数据但不完整/不匹配，可能有干扰")
else:
    print("[RESULT] 2 秒内没收到任何回环数据")
    print("[RESULT] = M5 的 UART8 TX(Pin11) 没有信号输出，或 Pin11-13 没短接")
