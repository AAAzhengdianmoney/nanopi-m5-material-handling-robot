#!/usr/bin/env python3
# 就绪状态页（framebuffer 版）：直接写 /dev/fb0，不依赖 Xorg。
# 用法：ready_page_fb.py [标志文件]
#   - 启动后先在内存里"准备"（import + 加载字体 + 渲染首帧）——开机动画期间后台完成
#   - 等标志文件出现（= 动画播完），把首帧瞬间写进 fb0
#   - 之后每 2s 重渲染刷新（时间/IP/负载/准备任务进度都会变）
#
# 准备任务机制：/home/pi/prepare.d/ 里每个可执行脚本 = 一个准备任务，
# 状态写在 /tmp/prepare/<名>.{running,done,fail}，本页实时读取并显示清单。
import sys, time, os, subprocess
from PIL import Image, ImageDraw, ImageFont
import numpy as np

# ---- fb0 参数（无 Xorg 时实测）----
W, H = 1600, 900        # 可见区（fbcon crtc 窗口），硬件再缩放到 800x480 HDMI
STRIDE = 7680           # 每行字节 = xres_virtual(1920) * 4，可见区每行只占 W*4=6400
BPP = 4
FB = "/dev/fb0"

PREPARE_DIR = "/home/pi/prepare.d"
STATE_DIR = "/tmp/prepare"
MAX_TASKS = 8           # 任务清单最多显示行数，超出汇总

# 字体回退：Droid 只含中文、DejaVu 只含拉丁/符号，按字符分段渲染
FONT_LATIN = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_CJK   = "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"
MARKER = sys.argv[1] if len(sys.argv) > 1 else None

BG      = (0, 0, 0)
C_LOGO  = (79, 195, 247)    # #4fc3f7
C_OK    = (76, 175, 80)     # #4caf50
C_WARN  = (255, 193, 7)     # 黄：准备中
C_FAIL  = (239, 83, 80)     # 红：失败
C_INFO  = (224, 224, 224)
C_SSH   = (128, 128, 128)

FONTS = {
    88: (ImageFont.truetype(FONT_LATIN, 88), ImageFont.truetype(FONT_CJK, 88)),
    52: (ImageFont.truetype(FONT_LATIN, 52), ImageFont.truetype(FONT_CJK, 52)),
    40: (ImageFont.truetype(FONT_LATIN, 40), ImageFont.truetype(FONT_CJK, 40)),
    36: (ImageFont.truetype(FONT_LATIN, 36), ImageFont.truetype(FONT_CJK, 36)),
    30: (ImageFont.truetype(FONT_LATIN, 30), ImageFont.truetype(FONT_CJK, 30)),
}
LINE_H = {88: 108, 52: 66, 40: 50, 36: 46, 30: 38, 0: 24}


def is_cjk(ch):
    cp = ord(ch)
    return 0x3400 <= cp <= 0x4DBF or 0x4E00 <= cp <= 0x9FFF


def segments(text, fl, fc):
    segs, cur, cur_cjk = [], "", None
    for ch in text:
        cjk = is_cjk(ch)
        if cur and cjk != cur_cjk:
            segs.append((cur, fc if cur_cjk else fl))
            cur = ""
        cur += ch
        cur_cjk = cjk
    if cur:
        segs.append((cur, fc if cur_cjk else fl))
    return segs


def get_ips():
    ips = {}
    try:
        out = subprocess.check_output(["ip", "-o", "-4", "addr", "show"], text=True, timeout=2)
        for line in out.splitlines():
            p = line.split()
            if len(p) >= 4 and p[1] != "lo":
                ips[p[1]] = p[3].split("/")[0]
    except Exception:
        pass
    return ips


def get_load():
    try:
        return open("/proc/loadavg").read().split()[0]
    except Exception:
        return "-"


def get_mem():
    try:
        d = {}
        for line in open("/proc/meminfo"):
            k, _, v = line.partition(":")
            d[k.strip()] = int(v.strip().split()[0])
        return "%.1f/%.1fG" % (d.get("MemAvailable", 0) / 1048576, d.get("MemTotal", 0) / 1048576)
    except Exception:
        return "-"


def get_prepare_tasks():
    """读准备任务清单 + 状态，返回 [(显示名, status)]，status ∈ done/fail/running/pending"""
    tasks = []
    if os.path.isdir(PREPARE_DIR):
        for fn in sorted(os.listdir(PREPARE_DIR)):
            path = os.path.join(PREPARE_DIR, fn)
            if not os.path.isfile(path) or not os.access(path, os.X_OK):
                continue
            if os.path.exists(os.path.join(STATE_DIR, fn + ".done")):
                st = "done"
            elif os.path.exists(os.path.join(STATE_DIR, fn + ".fail")):
                st = "fail"
            elif os.path.exists(os.path.join(STATE_DIR, fn + ".running")):
                st = "running"
            else:
                st = "pending"
            tasks.append((os.path.splitext(fn)[0], st))
    return tasks


def draw_line(d, text, size, color, y, sw=0):
    """水平居中渲染一行，返回该行实际像素宽度（用 latin/cjk 分段）"""
    fl, fc = FONTS[size]
    segs = segments(text, fl, fc)
    tw = sum(d.textlength(s, font=f) for s, f in segs)
    x = (W - tw) // 2
    for s, f in segs:
        d.text((x, y), s, font=f, fill=color, stroke_width=sw, stroke_fill=color)
        x += d.textlength(s, font=f)


def render():
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    ips = get_ips()
    tasks = get_prepare_tasks()
    done = sum(1 for _, st in tasks if st == "done")
    total = len(tasks)

    # 状态行
    if total == 0 or done == total:
        status, scolor = "● 已就绪", C_OK
    else:
        status, scolor = "● 准备中 %d/%d" % (done, total), C_WARN

    # 组装行：logo / 状态 / 任务清单 / 空行 / 系统信息 / ssh
    rows = [("NanoPi M5", 88, C_LOGO, 3), (status, 52, scolor, 2)]

    shown = tasks[:MAX_TASKS]
    hidden = total - len(shown)
    for name, st in shown:
        if st == "done":
            mark, mcolor = "✓", C_OK
        elif st == "fail":
            mark, mcolor = "✗", C_FAIL
        elif st == "running":
            mark, mcolor = "…", C_INFO
        else:
            mark, mcolor = "…", C_SSH
        rows.append(("%s  %s" % (mark, name), 36, mcolor, 0))
    if hidden > 0:
        rows.append(("…  +%d 项" % hidden, 36, C_SSH, 0))

    rows.append((None, 0, None, 0))
    rows.append(("时间  " + time.strftime("%Y-%m-%d %H:%M:%S"), 40, C_INFO, 0))
    rows.append(("有线  " + ips.get("eth0", "未连接"), 40, C_INFO, 0))
    rows.append(("WiFi  " + ips.get("wlan0", "未连接"), 40, C_INFO, 0))
    rows.append(("负载  %s    内存  %s" % (get_load(), get_mem()), 40, C_INFO, 0))
    rows.append((None, 0, None, 0))
    rows.append(("Remote SSH access", 30, C_SSH, 0))

    total_h = sum(LINE_H[size if text is not None else 0] for text, size, _, _ in rows)
    y = (H - total_h) // 2
    for text, size, color, sw in rows:
        lh = LINE_H[size if text is not None else 0]
        if text is None:
            y += lh
            continue
        draw_line(d, text, size, color, y, sw)
        y += lh

    # RGB → BGRX
    a = np.array(img, dtype=np.uint8)
    out = np.zeros((H, W, 4), dtype=np.uint8)
    out[:, :, 0] = a[:, :, 2]
    out[:, :, 1] = a[:, :, 1]
    out[:, :, 2] = a[:, :, 0]
    out[:, :, 3] = 0
    return out.tobytes()


def write_fb(data):
    row = W * BPP
    with open(FB, "r+b") as f:
        for y in range(H):
            f.seek(y * STRIDE)
            f.write(data[y * row:(y + 1) * row])


def main():
    first = render()
    if MARKER:
        for _ in range(1200):
            if os.path.exists(MARKER):
                break
            time.sleep(0.1)
    write_fb(first)
    while True:
        time.sleep(2)
        write_fb(render())


if __name__ == "__main__":
    main()
