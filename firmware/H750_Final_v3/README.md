# STM32H750 主控固件工程

从桌面 `工创27/H750_Final_v3` 整理的 STM32CubeIDE/CMake 工程，目标芯片为 STM32H750。源码包含 STM32CubeMX 配置、CMSIS、STM32H7 HAL、FreeRTOS/CMSIS-RTOS、链接脚本和用户模块。本次只发布工程源码与配置，没有复制 `build/` 下的 ELF/HEX/BIN、CMakeCache 或 Ninja 产物。

## 主要模块

| 文件 | 作用 |
|---|---|
| `Core/Src/m5_protocol.c` | M5 UART 文本命令解析；包含 `MOVE` 和 `OFFSET` 路径 |
| `Core/Src/chassis_control.c` | 底盘控制与 FDCAN 发送/接收、滤波器和回调 |
| `Core/Src/motion_tracker.c` | 运动/位姿跟踪逻辑 |
| `Core/Src/pose_controller.c` | 位姿控制相关逻辑 |
| `Core/Src/pmw3901.c` | PMW3901 光流计驱动 |
| `Core/Src/AK09911C.c` | AK09911C 地磁计驱动 |
| `Core/Src/dma_uart.c` | DMA UART 支持 |
| `Final.ioc` | STM32CubeMX 工程配置 |

## CAN 前进/后退动作

项目组确认，最后版 H750/N32 固件可通过 CAN 指令让底盘前进和后退。H750 接收 M5 任务或底盘速度目标，使用带符号的 `vx` 计算四轮目标速度，再经 FDCAN 发送带符号的电机速度命令；正、负速度对应相反转向。N32 侧接收目标并由本地 PID/电机方向输出执行。

该确认只覆盖底盘前后动作能力，不代表侧移、旋转、位姿精度、视觉精对位、机械臂抓放或完整比赛流程都已验证。仓库保留了多时期的协议文档和源码，复现前应使用相互匹配的最后版 H750/N32 固件，并按该固件的 CAN ID/节点映射核对；不要混用早期协议表。

## 构建

需要 STM32CubeIDE 或等价 STM32CubeH7/CMake 工具链。使用命令行时，在本目录执行：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

具体 preset 可用值以 `CMakePresets.json` 为准。此处发布源码时没有在干净环境重新构建，所以该命令只说明工程入口，不能作为本次构建通过的声明。

## 代码与验证状态

桌面原工程目录中曾有 `build/Debug/Final.elf`、`.hex` 和 `.bin` 产物，因此源码至少在原开发环境完成过构建。公开包不包含这些二进制；我们没有在本次整理中复现构建，也没有核对板上实际烧录版本。

M5 指令文档记录了 `MOVE`、`OFFSET` 等协议，而源码已包含相应解析路径。这能证明 MCU 侧有对应实现代码，不足以证明当前 H750 固件和公开 M5 端代码已在整车上完成闭环联调。特别是 `OFFSET` 的坐标符号、轴映射、超时保护和实际底盘响应，需要连接真实硬件验证。

## 依赖与许可

- STM32CubeH7 HAL/CMSIS：见 `Drivers/**/LICENSE*`。
- FreeRTOS/CMSIS-RTOS middleware：见 `Middlewares/**` 中随源文件附带的许可说明。
- 项目用户代码按仓库根目录 MIT License 发布；第三方库继续受其原始许可约束。
