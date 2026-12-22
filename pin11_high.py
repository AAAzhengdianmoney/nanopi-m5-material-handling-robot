#!/usr/bin/env python3
"""把 gpio70 (Pin11) 设为持续高电平 20 秒，用于万用表测量。"""
import os, sys, time

def w(path, val):
    with open(path, "w") as f:
        f.write(str(val))

# 确保释放之前的占用
if os.path.exists("/sys/class/gpio/gpio70"):
    w("/sys/class/gpio/gpio70/direction", "out")
else:
    w("/sys/class/gpio/export", "70")
    time.sleep(0.2)
    w("/sys/class/gpio/gpio70/direction", "out")

w("/sys/class/gpio/gpio70/value", "1")
print("Pin11 = 持续高电平 (3.3V), 保持 40 秒...")
print("请现在用万用表量 Pin11 对 GND 的电压")
time.sleep(40)
w("/sys/class/gpio/gpio70/value", "0")
w("/sys/class/gpio/unexport", "70")
print("已释放 gpio70")
