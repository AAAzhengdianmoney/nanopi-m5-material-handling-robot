# 上手、上电与源码审查清单

这份清单供第一次接触仓库的成员使用。它把现有源码能证明的行为、公开快照的限制和必须做的硬件验证分开记录。项目组未参加初赛，以下工程没有整车比赛级验收记录。

## 0. 安全提示：不要把 H750 第一次上电当作静止待机

当前 H750 源码在主循环中**自动执行上电自检**：

- 上电先发送 CAN E-stop clear。
- 等约 500 ms 后底盘前进约 1.5 s，再后退约 1.5 s，然后停车。
- 臂轴自检并行启动：X28S 伸出/缩回，丝杆按源码的默认行程往返；注释要求按实际接线标定，但源码启动时会自动调用。
- 调用位置见 `firmware/H750_Final_v3/Core/Src/main.c` 中 `post_4wheel_update()` 和 `post_arm_update()` 的主循环。

**上电前要做：**抬起车轮、拆除或机械限制机械臂/丝杆负载、确认驱动电源限流、急停可用、运动范围内无人和无障碍。首次验证建议先隔离执行器或断开功率级，只看 MCU 串口日志与 CAN 帧；然后逐个机构低速、短时、单独验证。

当前上电自检没有显式的人工授权互锁。不要把本说明当作安全自检已满足功能安全要求；自动自检是否改成默认关闭/显式命令触发，是需要团队决定并验证的代码改动。

## 1. 从干净环境打开工程

### H750

工程：`firmware/H750_Final_v3/Final.ioc` 与 `CMakeLists.txt`。

原开发目录曾生成过 `Final.elf/.hex/.bin`，证明当时环境构建过；公开仓库不包含产物，本次没有用干净环境重新构建。命令行 preset 依赖：

- CMake（支持 presets，工程要求 3.22 或更高）
- Ninja
- `arm-none-eabi-gcc`、binutils/newlib
- 仓库内 STM32CubeH7 HAL/CMSIS 与 FreeRTOS middleware

配置路径见 `CMakePresets.json` 和 `cmake/gcc-arm-none-eabi.cmake`。**先在本机确认这些工具存在并生成/构建成功，再谈烧录。**当前文档给出的 CMake 命令不是本次环境实测结果。

### NanoPi M5 / PC 软件

主 README 的快捷命令假定用户已经有匹配的 Python 环境、板端 SDK/运行库和模型，不是干净系统的一键安装步骤。上手时分开准备：

- **PC VisionLab/训练：**Python 3.12、PySide6、Ultralytics、PyTorch/CUDA（训练用）、OpenCV/NumPy；训练示例还需用户自己的标注数据目录。仓库忽略大型 `.pt/.onnx/.rknn` 与数据集，不包含可直接推理的模型。
- **M5 传统视觉/GUI：**按选定脚本安装对应 Python Qt、OpenCV、NumPy、GStreamer 和相机接口；CAM415 设备节点/格式以实际 BSP 为准。
- **M5 NPU 推理：**需板端兼容版本的 RKNN Lite runtime、模型文件和正确的类别配置；PC 上的 `npu_detect.py` 运行环境不能自动代替板端依赖。

建议先在 `--pattern` 或保存的代表性图像上启动 VisionLab/推流，再连实际相机；依赖没对齐前不要按根 README 的示例命令推断设备或模型已准备好。

### N32G452

工程：`firmware/N32_PID_Motor_Control/MDK-ARM/PID_Motor_Control.uvprojx`。

需要 Keil MDK/uVision、Nationstech N32G45x DFP 和 N32G45x Standard Peripheral Library 2.6.0。SDK 没有随仓库发布；按工程 README 的相对位置放置后，逐项检查 SDK 头文件/源文件路径与 DFP Flash algorithm。

原日志记录 Keil **0 error / 0 warning**；旧 Flash 下载日志则失败，Keil 工程状态里还留着 `InvalidFlash=1`。所以当前能确认的是历史构建成功，不能确认干净环境能立即构建，也不能确认公开快照已成功烧录运行。

## 2. CAN 协议兼容性：公开 H750/N32 快照不能直接混搭

代码审查发现公开归档的 H750 与 N32 CAN 约定不一致：

| 项目 | H750 归档快照 | N32 归档快照 |
|---|---|---|
| 逐轮速度 ID | `0x201 + 0x10 × wheel_index`，四轮约为 `0x201/0x211/0x221/0x231` | 单板命令 `0x200 + board_id`，节点注释为 `0x201`～`0x204` |
| 逐轮速度字段 | `int32 pps + tick + CRC8` | `int16 RPM + mode + flags + int32 position` |
| N32 主控底盘命令 | 该 H750 底盘输出路径发送逐轮帧 | N32 另定义 `0x300`：`vx/vy` mm/s、`omega` mrad/s |
| 四轮同步广播 | H750 代码中 ID/字段布局与下方不同 | N32 主控发送 `0x310`，四个 `int16 RPM` |
| 节点上线反馈 | H750 等待 `0x300 + 0x10 × node + sub` 分组帧，含其预期校验 | N32 快照上报 `0x100 + board_id` 的状态帧，布局也不同 |

H750 的 `chassis_set_velocity()` 还受在线节点状态门控；若收不到它认可的反馈，速度输出不会启动。因而“项目组确认最后配套版本能经 CAN 前进/后退”是一个**历史运行版本的项目组确认**，不是对仓库当前两份快照直接组合可运行的保证。最后配套固件的版本标识没有完整归档。

**复现前必须：**找到同一套最终运行版本，或统一两端协议；逐项核对标准/扩展帧类型、CAN ID、DLC、字段宽度、单位、符号、字节序、CRC、板 ID 和状态反馈格式。不能只把一个过滤器 ID 改成看起来相同。

## 3. N32 节点配置与电机上电

- `src/bsp.c` 的 UID 映射目前全是零值；`src/main.c` 遇到未映射芯片 UID 时会把板 ID 默认设为 **1（主控）**。多块新板都未映射时，可能全部以主控身份启动。先对每块板打印/记录 UID，填好不同板 ID，再接入共享 CAN 总线；不要把占位 UID 带进多板部署。
- N32 CAN 急停接收分支调用 `Motor_Stop()`，但主循环/TIM2 PID 路径仍运行。静态审查看到急停分支没有明显锁存状态，后续 PID 输出是否会重新驱动需要特别验证。硬件急停应独立作用于驱动使能/功率级；软件急停要先定义锁存、清故障授权和复位流程。
- 从板接收 `0x310` 同步速度后更新目标；快照里没有明显的同步帧年龄超时停车。总线失联时最后目标可能继续存在。每块从板应在台架确认失联策略，计划增加超时停车/锁存。
- N32 的 UID 角色、驱动电流、DIAG 极性、TMC2209 ENN/STEP/DIR/DIAG 接线、AS5047P SPI 模式/方向/磁铁安装都必须先按原理图和器件手册核对。
- AS5047P 是轴角编码器，不是车体 MEMS 陀螺仪；绝对角度读数要验证机械零点、正方向、跨零处理、校验位/错误标志和动态连续性。

## 4. H750 审查中发现的阻断/风险项

| 级别 | 发现 | 文件/代码位置 | 上手处理建议 |
|---|---|---|---|
| P1 | H750 启动自动驱动底盘和臂轴（见第 0 节） | `Core/Src/main.c` 的 `post_4wheel_update()` / `post_arm_update()` 与主循环调用 | 在安全台架验证；团队决定是否改为默认静止并由明确命令触发 |
| P2/需按芯片复用表复核 | FDCAN2 使用 PB12/PB13，代码写 `GPIO_AF9_FDCAN1`；HAL 中该宏与 `GPIO_AF9_FDCAN2` 的底层数值都为 0x09，因此**宏后缀不同本身不能证明引脚配置错误** | `Core/Src/chassis_control.c` 的 `HAL_FDCAN_MspInit()` 与 `stm32h7xx_hal_gpio_ex.h` | 仍需对照 STM32H750 具体封装的数据手册和板级原理图确认 PB12/PB13 对应 FDCAN2 RX/TX，并用 CAN 分析仪验证总线信号 |
| P1 | OFFSET 连续微调命令没有明显陈旧命令租约；UART 失联时需核查最后速度如何归零 | `Core/Src/m5_protocol.c` OFFSET 分支；`chassis_control_update()` | 增加最后命令时间戳和超时停车，并测试拔线 |
| P1 | 仅 `node_online_count() >= 1` 就可能启动，随后逐帧对四轮发速度 | `Core/Src/chassis_control.c` `chassis_set_velocity()` / `output_link()` | 运行前要求必要节点齐全；运行中丢失节点应停车并锁故障 |
| P1/待干净构建确认 | linker script 的 `/DISCARD/` 包含 `libc.a/libm.a/libgcc.a`，代码同时使用 printf/scanf 浮点和数学函数 | `STM32H750xx_FLASH.ld`、`CMakeLists.txt` | 用干净的 ARM GNU 工具链构建；若遇 undefined symbols，审查 discard 规则，不要无证据直接改链接脚本 |
| P2 | `pmw3901.c/.h` 在仓库但未加入 CMake source list，且静态搜索未找到实际调用 | `CMakeLists.txt` 与 `Core/Src/motion_tracker.c` | 若当前固件要使用光流，把驱动接入构建和采样链路；否则把 PMW3901 标记为未接入/历史模块 |
| P2 | AK09911C 自检代码中存在互斥的范围判断（同一个值要求大于 -50 且小于 -100） | `Core/Src/AK09911C.c` 自检函数 | 按数据手册单位和范围修正，并做模拟/实物自检验证 |
| P2 | M5/H750 OFFSET 文档版本状态不一致 | `firmware/H750_Final_v3/docs/M5_H750_指令集.md` 与 `Core/Src/m5_protocol.c` | 区分“代码已实现”和“物理闭环待实机校准”；统一符号/轴定义 |
| P2 | M5 地图的“串口发路径”发裸 `x,y` 行，而 H750 当前解析器只处理 `MOVE`、`STOP`、`OFFSET` | 根目录 `serial_panel.py` 的 `send_waypoints()` 与 H750 `Core/Src/m5_protocol.c` | 当前先禁用/标注该按钮为未支持；若要启用，先定义路径帧、逐点确认和 H750 路径队列，再加端到端测试 |
| P2 | README/架构图提到 `ARM/ARMI`、`ARMPOS`、`ARMDONE`，但 H750 解析器目前未处理机械臂命令 | 根 README 与 H750 `Core/Src/m5_protocol.c` | 把这些接口标成规划/未实现，或补齐解析、CAN 臂协议、回执与超时后再称当前功能 |

上表是静态审查发现，不等于上述每一项都已在实机复现。特别是 FDCAN pinmux、链接器、急停重新驱动和 UART/CAN 失联行为，都应在断开电机功率或限流台架下复核。

## 5. N32 审查中发现的阻断/风险项

| 级别 | 发现 | 文件/代码位置 | 上手处理建议 |
|---|---|---|---|
| P1 | UID map 四个值均为 0；未匹配时 `main.c` 设成节点 ID 1。多块未配 UID 的板可能都成为主控 | `src/bsp.c` UID 表；`src/main.c` 未匹配回退 | 先逐板读取 UID、录入唯一映射；未映射应保持失能并拒绝动作，而不是默认 ID 1 |
| P1 | CAN 急停分支 `Motor_Stop()` 后未明显锁住后续 PID 更新；串口强制停止路径也要核查 | `src/n32g45x_it.c` CAN RX；`src/main.c` 串口调试命令；TIM2 控制路径 | 加独立锁存急停状态，未显式复位前禁止 PWM/STEP/DIR 输出；硬件急停独立断驱动使能 |
| P1 | 从板缺少 `0x310` 同步帧超时停车 | `src/n32g45x_it.c` 同步速度处理；`src/main.c` 从板循环 | 记录最后同步帧时间，过期后本地停车、锁存并上报 |
| P2 | 位置模式堵转判定传入的目标速度来自速度斜坡；位置环输出可能没有更新该斜坡 | `src/main.c` 保护检查；`src/n32g45x_it.c` 位置环输出 | 让保护逻辑读取真实位置环速度命令，并对速度/位置模式分别做卡堵测试 |
| P2 | 主控进入串口调试模式时跳过四轮同步广播，从板没有明确被广播停车 | `src/main.c` `serial_control_active`；从板同步超时缺失 | 切换调试模式先统一停车并隔离总线控制权；串口开环模式加硬件使能与限速 |
| P2 | 当前 Keil 工程带 `InvalidFlash=1`，需外部 DFP/Flash algorithm；公开仓库没捆绑 SDK | `MDK-ARM/PID_Motor_Control.uvprojx`、工程 README | 本机安装指定 N32G45x DFP/SDK，检查器件与 FLM；先确认 Debug 下载器连接，再谈烧录 |
| P2/待硬件 | TIM4 更新 STEP ARR 时若 ARR 小于当前计数器，可能出现长间隔 | `src/motor.c` | 示波器观察加减速期间 STEP 波形，必要时同步重置计数器或用预装载更新 |
| P2/待硬件 | TMC2209 DIAG 极性、ENN 接法、电流设置、AS5047P SPI 模式/方向仍依赖板级实际值 | `inc/motor.h`, `src/motor.c`, `inc/encoder.h`, `src/encoder.c` | 对照原理图/手册，限流、单轮离地验证故障和方向；确认急停切断路径 |

这些是代码审查指出的优先风险，不代表已经发生每一种故障。安全相关逻辑修改必须先定策略，再在无负载/限流台架验证。

## 6. 其他可落地改进

1. **防止源码被忽略：**已把仓库根 `.gitignore` 的 `tools/` 改为 `/tools/`，只忽略仓库根目录工具目录，避免日后固件子目录新增 `tools/` 时源码静默不进入 Git。
2. **把可复现依赖写全：**H750 的 CMake/Ninja/`arm-none-eabi-gcc` 版本和干净构建记录；N32 的 DFP、SDK 版本、Keil target/Flash algorithm 和下载器配置。
3. **补一份实际协议抓包/单元测试：**给每种 CAN 帧写 ID、DLC、字段单位、端序、CRC 的固定字节样例；H750 和 N32 共享 golden vectors 自动校验。
4. **从源码产物中记录硬件版本：**每份固件打上 Git commit、协议版本、板 ID 映射版本和 build date，串口启动打印；这样“最后能前后动的版本”可追溯。
5. **对所有运动命令加超时租约：**M5 UART 目标、H750 CAN 节点速度、N32 同步斜坡都应有独立的更新时间和超时策略。
6. **把设备自检变成显式流程：**先检查急停、节点在线、机构限位和电机电源状态，再由用户触发单轴测试；默认上电不带负载运动。
7. **拆分“源码已存在、已编入构建、已单测、已台架、已整车、已比赛”状态：**逐文件/逐功能标注，避免代码注释中的设计意图被读成已完成测试。

## 7. 建议新成员的最小上手顺序

1. 先阅读仓库根 README、`docs/PROJECT_STATUS.md`、`docs/ENGINEERING_DECISIONS.md` 和本清单。
2. 看 `firmware/README.md` 了解两个 MCU 工程和 SDK 依赖；不要先连实际电机上电。
3. 在无驱动功率或电机断开的条件下，分别从干净环境构建 H750 和 N32。
4. 用独立测试程序或总线分析仪验证 CAN 的 ID/字节布局/CRC，再烧录成套固件；当前两个归档快照有差异，不能直接混搭。
5. 逐板配置 N32 UID/ID；单板限流验证编码器、方向、急停、节点超时。
6. H750 先禁用电机负载运行，观察启动上电自检；确认 Pin AF、UART、FDCAN、传感器识别和链接产物。
7. 逐轮离地验证，再做整车闭环。最后才验证相机现场光照、地图路线、抓放和完整节拍。

## 审查范围与结论边界

本清单综合源码静态审查与文档/构建路径检查。没有在本轮重新构建、烧录、接电机、捕获 CAN 波形或执行整车测试；所有标为“待硬件/干净构建确认”的项应由台架验证。此前的构建和动作测试记录是历史项目反馈，不等于本公开快照通过复现。
