# NanoPi M5 智能搬运机器人系统

2027 第十届中国大学生工程实践与创新能力大赛 · 智能+工程创新赛道 · 智能搬运赛项（初赛）

> **项目状态说明**：本项目原为上述比赛开发。项目组因多种问题未能参加初赛，因此整车在真实比赛流程中的可行性、稳定性、成功率和时间指标均**没有得到比赛验证**。仓库记录的是设计、模块开发和实验结果，不代表完整竞赛方案已经跑通。详见 [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md)。

**架构**：NanoPi M5（RK3576，视觉+A* 路径规划） + STM32H750（车体控制+EKF 定位） + N32G452×N（驱动与机械臂控制）

---

## 系统架构

```
M5 (RK3576) ──串口──► H750 (网关/车体EKF) ──CAN──► N32G452×N (驱动/机械臂)
 视觉+A* 路径规划       车体定位/指令转发                 │
     │                    │                              └──► 车体驱动闭环
     │  ARM 指令          │ CAN                          ┌──► 旋转 / 伸缩 / Z 轴
     └───────────────► H750 ────────────────► 臂MCU(N32) ─┼──► 舵机夹爪
     ◄── ARMPOS/回执 ─── H750 ◄────── 反馈 ─── 臂MCU ─────┴──► 编码器闭环
```

- **M5**：设计上的高层决策者。负责相机画面、视觉检测/判色、地图与路径目标；当前公开串口代码可下发 `MOVE`、`STOP`、`OFFSET`。关节坐标到 `ARM/ARMI` 的完整指令链仍属规划/待接线。
- **H750**：网关 + 车体 EKF 定位（±2 mm 设计目标，未完成整车验证），转发臂指令。
- **臂 MCU（N32G452）**：纯执行 + AS5047P 磁式绝对角度编码器反馈；相对早期 AS5600 方案属于硬件/接口改型，为改善旋转轴动态响应而采用，需配套 SPI 驱动和角度映射标定，不是直接插拔兼容替换。不做视觉/决策。
- **M5↔H750 串口已实现的指令**：下行 `MOVE x,y`、`STOP`、`OFFSET dx,dy,inpos`；上行 `POS x,y,angle`。`ARM/ARMI`、`ARMPOS`、`ARMDONE` 属于规划/早期文档接口，当前公开 H750 串口解析器尚未实现完整机械臂命令闭环。
- 竞赛流程目前为方案设计，实际参赛验证状态见 [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md)。

### 为什么采用这套分层

这套架构是为了把三种不同性质的任务分开：M5 负责相机、视觉、地图和高层决策；H750 负责需要稳定周期的车体状态估计与运动控制；N32G452 节点靠近电机和机械臂，负责局部执行。这样 Linux 上的视觉/界面负载不用直接控制每个电机，执行节点也不必运行整套视觉软件。代价是必须维护 UART/CAN 协议、不同 MCU 固件和跨层故障处理。

N32G452 是相对 STM32 执行方案的实际选型：**它带 FPU，而且在当时的项目条件下更经济**。更多选型理由、方案代价和“设计目标/单项结果/未验证事项”的区分见 [`docs/ENGINEERING_DECISIONS.md`](docs/ENGINEERING_DECISIONS.md)。

## 项目复盘中的重要教训

驱动板多次损坏、现场光照影响识别，以及 H750 上 SPI/Flash 与光流计资源冲突，都是备赛过程中暴露出的重大工程风险。快速刹停浪涌和静电冲击是项目组对驱动板损坏的怀疑因素，尚无充分测量确认唯一根因。复盘的方向是优先采用成熟方案、尽早验证电源/ESD/接口资源、给相机配合补光，并让传统视觉承担可建模的主任务、YOLO 补充歪放和复杂背景等难例。详细经过、代价和未验证建议见 [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md)。

---

## 关键功能模块

| 模块 | 文件 | 说明 |
|------|------|------|
| **地图 + A* 路径规划** | `grid_map.py` | 官方示意图复刻、禁入区、车体 280×285 带角度、车体模式、串口双向 |
| **串口面板** | `serial_panel.py` | 串口收发，MOVE/POS 双向协议 |
| **HSV 颜色检测** | `fast_detect.py` | 低延迟 MJPEG 流 + 多色 HSV 分割 + 质心提取 |
| **NPU 检测** | `npu_detect.py` | RKNN YOLO 实时检测（PySide6 全屏） |
| **摄像头** | `camera_test.py` `camera_bench.py` | CAM415 (IMX415) 测试/基准 |
| **CAN 协议库** | `can_protocol.py` | CAN 2.0A 编解码（GRAB/PLACE/电机指令/心跳） |
| **CAN 上位机** | `can_upper_computer.py` | 调试 GUI（PCAN-USB / Mock / socketCAN） |
| **YOLO 训练流水线** | `train_npu.py` | LabelMe→YOLO→GPU→ONNX→RKNN→部署 全自动 |
| **部署到 M5** | `m5_deploy.py` | SFTP 上传模型 + 改配置 + 重启服务 |
| **训练进度可视化** | `progress_server.py` `train_progress.html` | results.csv → JSON → 网页实时曲线 |

## MCU 固件

公开仓库现已包含 H750 主控与 N32G452 电机执行层源码，见 [`firmware/README.md`](firmware/README.md)。H750 工程涵盖 M5 指令解析、FDCAN 底盘控制、PMW3901/AK09911C 与位姿跟踪；N32 工程涵盖 TMC2209、AS5047P、四轮运动学、CAN、PID、速度斜坡和保护。项目组确认**曾有一套配套的最后版 H750/N32 固件可通过 CAN 让底盘前进和后退**，但那套运行固件的版本标识没有完整归档；当前公开的 H750/N32 源码快照有协议差异，**不可直接假定可混搭复现**。这项动作能力不等于抓放、定位精度或完整比赛流程已验证。源码目录不含本机生成的 ELF/HEX/对象文件；N32 工程依赖未捆绑的官方 SDK。

第一次上手、上电安全顺序、CAN 快照兼容性、静态审查发现的运动风险和待硬件验证项目，见 [`docs/BRINGUP_AND_REVIEW.md`](docs/BRINGUP_AND_REVIEW.md)。

> **H750 上电安全：**当前归档的 H750 源码会在启动后自动清除 CAN 故障锁存，并让底盘前进/后退、机械臂伸缩机构往返自检。第一次接电机前必须抬起车轮、限流、清空运动范围，并准备独立硬件急停；详情见 [`docs/BRINGUP_AND_REVIEW.md`](docs/BRINGUP_AND_REVIEW.md)。

## 开机显示与后台准备

NanoPi M5 的启动显示实现已整理在 [`boot/`](boot/README.md)：MPP 硬件解码 + RGA 硬件缩放/颜色转换，动画播放期间并行运行 `prepare.d/` 准备任务，任务状态由 framebuffer 就绪页显示。该模块已在一块 RK3576 NanoPi M5 上验证播放和任务编排；完整比赛系统仍未参加初赛，**不能据此推断整车比赛方案已验证**。

## 相关硬件项目：M.2 E-Key 无线网卡转接板

为减少市售 NanoPi M5 无线网卡转接板的溢价与方便无线调试，项目组另行设计了一块 M.2 E-Key 转接板，并以独立仓库发布：[`nano-pi5-m2-wireless-card`](https://github.com/AAAzhengdianmoney/nano-pi5-m2-wireless-card)。该 PCB **尚未实物验证**，不能视为已可制造或已能在 M5 上稳定工作。

## 训练流水线

```
LabelMe 标注 → dataset_builder.py 转 YOLO → train_npu.py GPU 训练 (plots=False)
  → export ONNX → rknn_convert.py (WSL) → .rknn → m5_deploy.py 上传 M5
```

- RTX 5060 Laptop 8GB，torch 2.7.1+cu128，ultralytics 8.4.127
- 训练必须 `plots=False`（PIL 字体 segfault）、`amp=False`
- M5 上 `npu_env`（Python 3.12）跑 rknnlite + PySide6；系统 Python 3.13 不支持 rknnlite
- 部署到 M5 前，通过 `M5_HOST`、`M5_USER` 和可选的 `M5_PASSWORD` 环境变量提供连接配置；仓库不保存板端口令。优先使用 SSH key。

## 比赛场地（2400×2400mm）

| 区域 | 规格 | 位置 |
|------|------|------|
| 原料区转盘 | φ300 顶面，间歇转动 6-10 秒/圈 | 顶部中央偏左，圆心(1200,2465) |
| 粗加工区 | 580×150，3 同心圆靶环 | 底部中央 |
| 暂存区 | 580×150，3 同心圆靶环 | 左侧中部 |
| 启停区 | 300×300 ×2 | 右上/右下角 |
| 物料 | 带凸缘圆台体，φ50 底、高 76mm | 3 个 120° 分布于 φ200 分度圆 |

## 项目结构

| 文件 | 功能 |
|------|------|
| `grid_map.py` | 交互式方格地图 + A* 路径规划 + 摄像头画面（V 键切 NPU 检测框） |
| `serial_panel.py` | 串口面板（MOVE/POS 双向协议） |
| `fast_detect.py` | 低延迟 MJPEG 流 + HSV 颜色检测服务器 |
| `npu_detect.py` | NPU YOLO 实时检测（PySide6 全屏） |
| `can_protocol.py` | CAN 2.0A 协议编解码库 |
| `can_upper_computer.py` | CAN 上位机 GUI（PCAN-USB / Mock / socketCAN） |
| `train_npu.py` | 一键训练流水线（LabelMe→YOLO→ONNX→RKNN→部署） |
| `dataset_builder.py` | LabelMe → YOLO 数据集转换 |
| `make_yolo_dataset.py` | 数据集整理 |
| `rknn_convert.py` | ONNX → RKNN 转换（WSL） |
| `m5_deploy.py` | 部署到 M5（SFTP 上传 + 改配置 + 重启） |
| `progress_server.py` | 训练进度导出（results.csv → JSON） |
| `competition_map.py` | 比赛场地地图模型 |

### 文档

| 文件 | 内容 |
|------|------|
| [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md) | 项目现状、未参加初赛及比赛验证边界 |
| [`docs/ENGINEERING_DECISIONS.md`](docs/ENGINEERING_DECISIONS.md) | M5/H750/N32、通信、视觉、定位与启动设计的理由和代价 |
| [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md) | 硬件与现场复盘 |
| [`docs/BRINGUP_AND_REVIEW.md`](docs/BRINGUP_AND_REVIEW.md) | 新成员上手、上电安全、CAN 兼容与审查风险清单 |
| [`boot/README.md`](boot/README.md) | M5 framebuffer 开机显示、MPP/RGA 硬件管线和准备任务接口 |
| [`docs/M5_H750_UART_Protocol.md`](docs/M5_H750_UART_Protocol.md) | M5↔H750 串口协议 |
| [`docs/CAN_PROTOCOL_SPEC.md`](docs/CAN_PROTOCOL_SPEC.md) | CAN 2.0A 完整协议规范 |
| [`docs/用户使用说明书.md`](docs/用户使用说明书.md) | CAN 上位机使用手册 |
| [`RESEARCH_REPORT.md`](RESEARCH_REPORT.md) | 视觉方案深度调研报告 |

## 快速开始

```bash
# 1. 地图 + A* + 摄像头（M5 上跑）
python grid_map.py

# 2. HSV 颜色检测流（M5）
python fast_detect.py      # http://<M5_IP>:8090

# 3. NPU 实时检测（M5）
python npu_detect.py

# 4. CAN 上位机（PC 调试）
python can_upper_computer.py --mock

# 5. 一键训练（PC，RTX 5060）
python train_npu.py --data merge_src --classes yellow --name npu_yellow --epochs 120 --deploy
```

## 核心性能目标

| 指标 | 目标 | 方案 |
|------|------|------|
| NPU 检测 | ~24fps | RK3576 双核推理 + 向量化后处理 |
| EKF 定位精度 | ±2mm | 陀螺+地磁+四轮编码器 |
| 放置精度 | ±1.5mm（1环） | 手眼相机 + 靶环中心对准 |
| HSV 颜色识别 | 6 色（红/黄/蓝/绿/黑/浅蓝） | 多阈值 HSV |

## 开发环境

- **M5**：`npu_env`（Python 3.12.7）含 rknnlite + cv2 4.10 + PySide6；系统 python3.13 无法跑 rknnlite
- **PC 训练**：RTX 5060 Laptop 8GB, CUDA 13, torch 2.7.1+cu128
- **WSL**：ONNX→RKNN 转换

## License

本项目按 MIT License 发布，详见 [`LICENSE`](LICENSE)。
