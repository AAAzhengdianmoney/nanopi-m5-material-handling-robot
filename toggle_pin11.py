#!/usr/bin/env python3
"""持续拉高拉低 Pin11 (gpio70)，用于万用表测量。Ctrl+C 停止。"""
import sys
import time
import os

def gpio_write(path, val):
    with open(path, "w") as f:
        f.write(str(val))

def main():
    # export gpio70
    if not os.path.exists("/sys/class/gpio/gpio70"):
        try:
            gpio_write("/sys/class/gpio/export", 70)
        except Exception:
            pass
        time.sleep(0.2)
    gpio_write("/sys/class/gpio/gpio70/direction", "out")
    print("Pin11 持续高/低循环中... 高1秒低1秒")
    try:
        while True:
            gpio_write("/sys/class/gpio/gpio70/value", 1)
            time.sleep(1.0)
            gpio_write("/sys/class/gpio/gpio70/value", 0)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            gpio_write("/sys/class/gpio/unexport", 70)
        except Exception:
            pass
        print("已停止")

if __name__ == "__main__":
    main()
