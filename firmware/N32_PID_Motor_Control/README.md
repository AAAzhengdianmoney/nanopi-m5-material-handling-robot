# N32G452 四轮电机控制固件

本目录收录 N32G452 电机控制工程的应用源码与 Keil 工程。代码面向分布式四轮底盘节点，围绕 TMC2209 步进驱动器和 AS5047P 磁式角度编码器组织；包含 CAN 通讯、麦克纳姆轮运动学、PID、速度斜坡和保护逻辑。

## 主要文件

| 目录/文件 | 作用 |
|---|---|
| `src/main.c` | 节点启动、板 ID、主/从角色、CAN/PID/保护初始化和运行任务 |
| `src/can_comm.c` | N32 节点间 CAN 命令与反馈 |
| `src/kinematics.c` | 底盘速度与轮速的运动学换算 |
| `src/motor.c` | TMC2209 STEP/DIR/DIAG 等电机接口 |
| `src/encoder.c` | AS5047P SPI 编码器采样 |
| `src/pid.c` | 速度环/位置环 PID |
| `src/speed_ramp.c` | 速度变化斜坡，限制突变 |
| `src/protection.c` | 堵转、超速、驱动故障及编码器异常保护 |
| `MDK-ARM/PID_Motor_Control.uvprojx` | Keil uVision 工程配置 |
| `inc/`、`src/` | 应用头文件与源码 |

源码注释描述的目标结构是四块相同固件板通过板 ID 区分 LF/RF/LR/RR，1 号板负责全局运动学/同步斜坡广播，其他节点按 CAN 命令做本地闭环。代码中也留有 H750 心跳状态和串口调试/开环测试路径。实际启用的功能应以当前构建配置和固件测试为准。

## 构建依赖

- Keil MDK/uVision 5（原项目使用 ARM Compiler 5.06 update 5）。
- Nationstech N32G45x DFP 1.3.0。
- N32G45x Standard Peripheral Library 2.6.0。

出于第三方 SDK 再分发许可不明确，本仓库没有捆绑 54 MB 的 N32 官方 SDK。项目文件里的 SDK 路径已从原开发机绝对路径改为相对目录 `../Nations.N32G45x_Library.2.6.0/`（相对 `MDK-ARM/`）；安装官方库后，将其解压到本目录下：

```text
firmware/N32_PID_Motor_Control/Nations.N32G45x_Library.2.6.0/
```

随后用 Keil 打开 `MDK-ARM/PID_Motor_Control.uvprojx`，按本机情况确认 N32G45x DFP、下载器和器件型号。工程内的 Flash 算法需与目标芯片和 Keil pack 匹配。

## 构建/烧录状态

原开发目录中的 `build_log_final3.txt` 记录 Keil 编译 **0 error / 0 warning**，并生成过 HEX。旧 `flash_log.txt` 记录了一次 Flash Download failed。因此目前可以确认的是源码曾经构建成功；**不能据此声称这份固件已成功烧入 N32 板并通过电机闭环实测**。本公开目录刻意不附带 HEX/AXF、对象文件、用户电脑路径或旧烧录日志。

当前 PID 默认参数和编码器分辨率只是工程默认值，必须按实际电机、减速比、编码器配置、供电和负载重新检查与整定。未经台架验证，不要直接把测试默认值用于带负载的机构。

## 后续应验证

1. 核对 TMC2209 接线、DIAG 极性、电流设置和硬件急停。
2. 核对 AS5047P 磁铁安装、SPI 时序、方向和每转角度映射。
3. 单轮低速开环检查方向，再验证编码器反馈和 PID。
4. 验证 CAN 板 ID、主从角色、H750 心跳失联处理和急停广播。
5. 在四轮离地、限流条件下先验证运动学符号与速度同步，再做带地面负载测试。

完整机器人没有参加初赛，N32 单板工程通过构建也不代表底盘或整车通过验证。项目总体状态见 [`../../docs/PROJECT_STATUS.md`](../../docs/PROJECT_STATUS.md)。
