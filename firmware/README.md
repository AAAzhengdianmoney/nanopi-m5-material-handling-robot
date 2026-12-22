# MCU 固件工程

本目录补充 NanoPi M5 智能搬运机器人方案中的 H750 与 N32 工程源码。它们此前没有包含在公开仓库中；本次从桌面 `工创27/H750_Final_v3` 和项目工作区 `PID_Motor_Control` 整理而来。

| 工程 | 位置 | 主要职责 | 当前可确认状态 |
|---|---|---|---|
| STM32H750 | [`H750_Final_v3/`](H750_Final_v3/README.md) | M5 UART 协议、底盘控制、FDCAN、位姿跟踪、PMW3901/AK09911C 驱动 | CubeIDE/CMake 工程与源码齐全；本仓库不含生成产物，板上烧录和完整闭环状态见工程说明 |
| N32G452 | [`N32_PID_Motor_Control/`](N32_PID_Motor_Control/README.md) | 四轮 TMC2209 控制、AS5047P、运动学、CAN、PID、斜坡和保护 | Keil 工程和源码已整理；已有 Keil 构建成功日志，但旧烧录日志显示失败，不能称作实机验证通过 |

两套工程都是项目开发资料。项目组确认，**当时配套的最后版 H750/N32 固件可以通过 CAN 指令让底盘前进和后退**：H750 产生底盘轮速目标并经 CAN 下发，N32 执行层按目标方向驱动车轮。这项动作能力已确认；不代表定位、侧移/旋转、机械臂抓放、保护全覆盖或完整比赛流程均已通过验证。

> **重要：公开源码快照目前不能直接视为这套已工作的配对固件。**代码审查发现 H750 和 N32 归档源码的 CAN 帧 ID、字段布局和在线状态反馈协议有差异；H750 的底盘输出还受“检测到在线电机节点”状态门控。仅从当前两个快照重新编译再组合烧录，可能无法启动底盘。复现前必须找到/确认最后已工作的 H750 与 N32 固件版本，并核对 CAN ID、DLC、速度单位、字节序、CRC、节点 ID 与反馈帧；若无该配套版本，先按两端源码共同选定一套协议并修改/联测，不能只改一个 ID。比赛没有参加初赛。

## 为什么不放生成文件

Keil/CMake 的 `build/`、`Objects/`、ELF/HEX/BIN 和调试日志均为本地生成或机器相关产物，不作为源码发布。H750 需要 STM32CubeH7 HAL、CMSIS 和 FreeRTOS；N32 需要官方 N32G45x DFP 与 Standard Peripheral Library。第三方 SDK 请按各自许可从官方渠道安装。

另见：[`../docs/ENGINEERING_DECISIONS.md`](../docs/ENGINEERING_DECISIONS.md)、[`../docs/LESSONS_LEARNED.md`](../docs/LESSONS_LEARNED.md)。

## 新成员上手与风险清单

第一次构建和接硬件前，先看 [`../docs/BRINGUP_AND_REVIEW.md`](../docs/BRINGUP_AND_REVIEW.md)。H750 源码当前含自动上电动作自检，N32 UID 占位和急停/失联行为也有待处理风险；在限流、急停和节点协议确认前，不要直接连接带负载的整车上电。
