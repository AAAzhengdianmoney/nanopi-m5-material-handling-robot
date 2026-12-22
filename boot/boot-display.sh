#!/bin/bash
# 开机编排：动画(fbdevsink 遮屏) -> 动画期间后台并行准备系统 -> 动画结束瞬间切就绪页
#
# 准备任务 = /home/pi/prepare.d/ 里的可执行脚本（每个脚本一个任务，往后加系统程序就丢脚本进去）。
# 状态写在 /tmp/prepare/<名>.{running,done,fail}，就绪页实时读取显示清单。
# 动画和就绪页都直接写 /dev/fb0（不依赖 Xorg），零黑屏零间隙。
# 注：getty@tty1 已禁用（agetty 启动会重置 KD_TEXT 导致 login 闪现；板子 headless 用 SSH/串口即可）。
VIDEO=/home/pi/bootanim.mp4
MARKER=/tmp/bootanim.done
PREPARE_DIR=/home/pi/prepare.d
STATE_DIR=/tmp/prepare

# 0. 清屏兜底：动画播前把 fb0 可见区刷黑
dd if=/dev/zero of=/dev/fb0 bs=7680 count=900 2>/dev/null || true

# 1. 清旧状态
rm -f "$MARKER"
rm -rf "$STATE_DIR"
mkdir -p "$STATE_DIR"

# 2. 启动就绪页（后台：先准备首帧，等动画结束信号再写 fb0）
python3 /home/pi/ready_page_fb.py "$MARKER" &
READY_PID=$!
trap 'kill $READY_PID 2>/dev/null' TERM INT

# 3. 启动所有准备任务（后台并行，互不影响；失败只标 fail 不拖垮整体）
#    nice -n 10 降优先级：动画由 MPP 硬解 + RGA 硬件缩放/颜色转换，后台任务低优先级运行。
if [ -d "$PREPARE_DIR" ]; then
    for task in "$PREPARE_DIR"/*; do
        [ -x "$task" ] || continue
        name=$(basename "$task")
        (
            touch "$STATE_DIR/$name.running"
            if nice -n 10 "$task"; then
                touch "$STATE_DIR/$name.done"
            else
                touch "$STATE_DIR/$name.fail"
            fi
            rm -f "$STATE_DIR/$name.running"
        ) &
    done
fi

# 4. 动画硬件管线：MPP 硬解 NV12 → RGA 硬件缩放/转 BGRX → 直接写 mmap framebuffer。
#    只有 RGA 初始化/运行失败时才回退到 videoconvert 软件管线；正常路径不占 CPU 做缩放/转色。
if ! /usr/local/bin/bootanim_rga "$VIDEO" /dev/fb0 >/tmp/bootanim-rga.log 2>&1; then
    echo "RGA 播放失败，回退软件转换；详情见 /tmp/bootanim-rga.log" >> /tmp/boot-display.log
    gst-launch-1.0 -e \
      filesrc location="$VIDEO" \
      ! qtdemux ! h264parse ! mppvideodec \
      ! videoconvert ! videoscale ! video/x-raw,width=1600,height=900 \
      ! fbdevsink device=/dev/fb0 >/dev/null 2>&1 || true
fi

# 5. 动画播完，通知就绪页（它首帧早已备好，收到信号后 9ms 写进 fb0）
touch "$MARKER"

# 6. 常驻等就绪页（作为 systemd 主进程，崩了会被 Restart=on-failure 拉起）
wait $READY_PID 2>/dev/null
exit $?
