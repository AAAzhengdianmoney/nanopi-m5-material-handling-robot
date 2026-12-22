#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""裸测 PCAN-USB 收发 — 绕过 GUI"""
import ctypes, sys, time

class TPCANMsg(ctypes.Structure):
    _fields_ = [('ID', ctypes.c_uint32), ('MSGTYPE', ctypes.c_byte),
                ('LEN', ctypes.c_byte), ('DATA', ctypes.c_byte * 8)]

class TPCANTimestamp(ctypes.Structure):
    _fields_ = [('millis', ctypes.c_uint32), ('millis_overflow', ctypes.c_uint16),
                ('micros', ctypes.c_uint16)]

dll = ctypes.windll.LoadLibrary('PCANBasic.dll')

try:
    r = dll.CAN_Initialize(0x51, 0x0014)
    print(f'CAN_Initialize = 0x{r:08X} {"OK" if r==0 else "FAIL"}')
    if r != 0:
        sys.exit(1)

    # 发送 GRAB
    msg = TPCANMsg()
    msg.ID = 0x001; msg.MSGTYPE = 0; msg.LEN = 8
    data = [0x88, 0x13, 0x40, 0x0D, 0x64, 0x00, 0x02, 0x00]
    for i, b in enumerate(data): msg.DATA[i] = b & 0xFF
    r = dll.CAN_Write(0x51, ctypes.byref(msg))
    print(f'CAN_Write(0x001) = 0x{r:08X} {"OK" if r==0 else "FAIL"}')

    time.sleep(0.1)

    # 收 3 秒
    print('\nListening (3s)...')
    deadline = time.time() + 3.0
    count = 0
    while time.time() < deadline:
        rx = TPCANMsg()
        ts = TPCANTimestamp()
        r = dll.CAN_Read(0x51, ctypes.byref(rx), ctypes.byref(ts))
        if r == 0:
            raw = bytearray(b & 0xFF for b in rx.DATA[:rx.LEN])
            print(f'  RX: ID=0x{rx.ID:03X} LEN={rx.LEN} DATA=[{raw.hex(" ")}]')
            count += 1
        time.sleep(0.001)

    print(f'\n收到 {count} 帧')

finally:
    dll.CAN_Uninitialize(0x51)
    print('Done.')

input('\n按回车退出...')
