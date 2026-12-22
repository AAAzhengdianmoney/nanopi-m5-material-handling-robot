# MCU 固件工程

本目录补充 NanoPi M5 智能搬运机器人方案中的 H750 与 N32 工程源码。它们此前没有包含在公开仓库中；本次从桌面 `工创27/H750_Final_v3` 和项目工作区 `PID_Motor_Control` 整理而来。

| 工程 | 位置 | 主要职责 | 当前可确认状态 |
|---|---|---|---|
| STM32H750 | [`H750_Final_v3/`](H750_Final_v3/README.md) | M5 UART 协议、底盘控制、FDCAN、位姿跟踪、PMW3901/AK09911C 驱动 | CubeIDE/CMake 工程与源码齐全；本仓库不含生成产物，板上烧录和完整闭环状态见工程说明 |
| N32G452 | [`N32_PID_Motor_Control/`](N32_PID_Motor_Control/README.md) | 四轮 TMC2209 控制、AS5047P、运动学、CAN、PID、斜坡和保护 | Keil 工程和源码已整理；已有 Keil 构建成功日志，但旧烧录日志显示失败，不能称作实机验证通过 |

两套工程都是项目开发资料。项目组确认，最后配套的 H750/N32 固件可以通过 CAN 指令让底盘前进和后退：H750 将底盘速度换算为轮速并发送，N32 执行层按正负速度驱动相应方向，N32 主控还可做四轮同步斜坡广播。这项动作能力已确认；不代表定位、侧移/旋转、机械臂抓放、保护全覆盖或完整比赛流程均已通过验证。

**复现时注意协议版本：**本次归档的 H750 与 N32 源码快照存在 CAN ID 约定差异。H750 `chassis_control.c` 的逐轮速度帧按 `0x201 + 0x10 × 轮序号` 发送；N32 `can_comm.c` 中节点命令过滤器按 `0x200 + 节点号`（注释的节点号为 1～4），并另外实现了 `0x300` 底盘速度命令与 `0x310` 同步速度广播。项目组确认能前后运动的是最后配套运行版本；公开源码目录没有保留该次实机固件的完整版本标识，因此**烧录复现前应先对齐两端 CAN ID、DLC 和数据字段**，不要混搭不同时间点的快照。比赛没有参加初赛。

## 为什么不放生成文件

Keil/CMake 的 `build/`、`Objects/`、ELF/HEX/BIN 和调试日志均为本地生成或机器相关产物，不作为源码发布。H750 需要 STM32CubeH7 HAL、CMSIS 和 FreeRTOS；N32 需要官方 N32G45x DFP 与 Standard Peripheral Library。第三方 SDK 请按各自许可从官方渠道安装。

另见：[`../docs/ENGINEERING_DECISIONS.md`](../docs/ENGINEERING_DECISIONS.md)、[`../docs/LESSONS_LEARNED.md`](../docs/LESSONS_LEARNED.md)。
