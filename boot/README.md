# NanoPi M5 开机显示与后台准备

此目录收录 RK3576 NanoPi M5 上验证过的启动显示模块。动画作为启动遮屏；播放期间，`prepare.d/` 中的任务并行执行；动画结束后，framebuffer 就绪页显示任务结果。

## 硬件路径

```text
H.264 文件 → Rockchip MPP 硬件解码 (NV12)
          → Rockchip RGA 硬件缩放 + NV12→BGRX
          → /dev/fb0 framebuffer (1600×900 可见区)
```

`bootanim_rga.cpp` 是播放器。它把 RGA 输出直接写入 mmap 的 framebuffer，不需要 `videoconvert` / `videoscale` 的软件逐帧转换。板上实测 275 帧约 9.28 秒、约 30fps。若 RGA 初始化或处理失败，`boot-display.sh` 会记录错误并回退到软件转换管线，以免启动动画完全缺失。

就绪页 `ready_page_fb.py` 在动画开始时于后台导入库、载入字体并预渲染首帧，然后等待动画结束标记；收到标记后写入 framebuffer，之后每两秒更新任务状态、时间、IP 和系统负载。

## 可扩展准备任务

每个可执行文件就是一个任务，放到 `/home/pi/prepare.d/`：

```bash
#!/bin/bash
# 示例：预热模型、启动服务或检查硬件
python3 /home/pi/vision/initialize.py
```

退出码 `0` 标记完成，非 `0` 标记失败。任务互相并行，以 `nice -n 10` 低于动画播放器的调度优先级运行。状态文件位于 `/tmp/prepare/<文件名>.running|done|fail`，就绪页每两秒读取一次。脚本应设置合理超时；单个任务失败不会中止动画或其他任务。

`prepare.d/00-network-ready.sh` 是一个通用示例，只等待网卡取得 IPv4 地址，不假定具体 SSID、密码或固定 IP。把项目自己的初始化脚本复制到板端任务目录并设为可执行即可：

```bash
chmod +x /home/pi/prepare.d/20-vision-init.sh
```

## 板端依赖

以 Debian/FriendlyElec RK3576 BSP 为例，需要：

- Rockchip MPP GStreamer 插件（`mppvideodec`）
- GStreamer core、app、video 开发库和插件
- `librga` / `librga-dev`，RGA 设备节点 `/dev/rga`
- C++ 编译器与 `pkg-config`
- Python 3、Pillow、NumPy、Droid Sans Fallback 与 DejaVu Sans 字体
- framebuffer 设备 `/dev/fb0`，可见尺寸 1600×900、32bpp、stride 7680

示例编译命令（发行版包名可能随 BSP 变化）：

```bash
g++ -O2 -std=c++17 bootanim_rga.cpp -o bootanim_rga \
  $(pkg-config --cflags --libs gstreamer-app-1.0 gstreamer-video-1.0 librga)
```

## 部署参考

将本目录文件复制到板端：

```text
boot-display.sh       → /usr/local/bin/boot-display.sh
bootanim_rga          → /usr/local/bin/bootanim_rga  (由板端编译产生)
ready_page_fb.py      → /home/pi/ready_page_fb.py
prepare.d/*           → /home/pi/prepare.d/
```

把动画文件放到 `/home/pi/bootanim.mp4`。再按实际机器修改 `boot-display.service` 的用户、依赖和路径。启用前，确认该用户在 `video` 组且能访问 `/dev/fb0`、`/dev/rga`、`/dev/dri`。

服务会独占 HDMI framebuffer。板端如果用 HDMI 显示开机就绪页，应禁用 `getty@tty1`，否则 agetty 会重新切到文本模式并画出 login 提示；保留 SSH 或串口管理通道。**禁用 tty1 会取消本地 HDMI 登录提示**，部署者应按自己的设备管理方式决定是否适用。

```bash
sudo systemctl disable --now getty@tty1.service
sudo install -m 0755 boot-display.sh /usr/local/bin/boot-display.sh
sudo systemctl enable --now boot-display.service
```

测试日志：`/tmp/bootanim-rga.log`（实际硬件路径或 RGA 错误）和 `/tmp/prepare/`（准备任务状态）。

## 验证范围

在 NanoPi M5（RK3576，MPP/RGA BSP）上验证了硬件播放、framebuffer 切换及准备任务并行。不同 BSP 的 MPP caps、RGA API、framebuffer 尺寸和 stride 可能不同；移植前请先检查本机实际值。该模块的验证**不代表本仓库描述的机器人整车已经通过比赛验证**，详见 [`../docs/PROJECT_STATUS.md`](../docs/PROJECT_STATUS.md)。
