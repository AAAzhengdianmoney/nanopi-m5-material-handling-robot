# VisionLab —— 通用视觉模型工作台 设计文档

- 日期：2026-12-01
- 状态：待评审
- 位置：PC 端工具（Windows，RTX 5060），配合 NanoPi M5（RK3576）取流/板端实测
- 仓库：`D:\Projects\nano-pi5-vision`

## 1. 背景与目标

现有工作流是"改代码 → 跑一遍 → 看效果 → 再改 → 转 RKNN → 部署"，每次循环数分钟；采集、标注、训练、部署分散在多个脚本里（`train_gui.py`、`train_npu.py`、`m5_deploy.py`、`auto_label.py`）。

目标：做一个类似 OpenMV IDE 的**通用视觉工作台**——实时看识别效果、拖滑块调参数即时生效、采集并自动预标注、一键训练、部署到 M5，并用**一致性校验**回答"PC 模型和板端 NPU 效果差多少"。

### 非目标（v1 不做）

- 不做内置标注编辑器（人工修正继续用 LabelMe/label-studio）。
- 不做板端推理为主的实时模式（方案 B）。
- 不做多相机/多机管理。
- 不做除 M5 以外设备的部署适配（接口预留，不实现）。

## 2. 通用性设计（核心要求）

软件不得内置任何业务类别。一个**项目（Project）**定义：

- 类别列表（任意名称、任意数量）
- 启用的检测器集合
- 每个检测器的参数
- 数据集目录、模型输出目录

**检测器是插件**：每个插件实现统一接口

```python
class DetectorPlugin:
    name: str                      # 如 "yolo"
    def param_schema(self) -> list[ParamSpec]   # (key, 类型, 范围, 默认值, 中文名)
    def detect(self, frame, params) -> list[Detection]  # Detection(box, label, score, extra)
```

界面根据 `param_schema()` **自动生成调参面板**；新增检测器不需要改界面代码。

v1 提供三个插件：

| 插件 | 说明 |
|---|---|
| `yolo` | 任意 Ultralytics 模型（.pt/.onnx），类别名从模型读取；参数：conf、iou、启用类别 |
| `color_lab` | LAB 最近原型分类（复用板端 color_lab 算法）；参数：各原型色（可从画面取色）、灵敏度 |
| `color_hsv` | HSV 阈值分割（复用 fast_detect 算法）；参数：每类别 1-2 组阈值、最小面积 |

## 3. 总体架构

**代码位置**：`D:\Projects\nano-pi5-vision\vision_lab\`（新包），启动入口 `vision_lab/main.py` + 桌面/仓库根目录 `启动VisionLab.bat`。
**运行环境**：Windows Python 3.12（已装 PySide6 6.11、torch 2.7.1+cu128、onnxruntime-gpu、ultralytics、opencv）；板端用 `npu_env`（Python 3.12）。
**与现有代码关系**：只读复用（import）现有算法与训练/部署脚本，不复制业务逻辑；板端三处修改严格限定在第 4 节清单内。

```
M5 (M5_HOST)                                 PC（RTX 5060）
┌──────────────────────────┐               ┌────────────────────────────────┐
│ vision_stream.py  [新]   │  MJPEG 720p   │  VisionLab（PySide6）           │
│  相机 → JPEG 推流 :8091  │ ────────────► │  ├─ stream_client（取流/解码）  │
│                          │               │  ├─ 推理线程（检测器插件）       │
│ vision_npu_once.py [新]  │ ◄──────────── │  ├─ 参数面板（自动生成）        │
│  收帧 → RKNN 推理 → 回传 │  单帧+参数     │  ├─ capture（截图+预标注）      │
│                          │               │  ├─ train（调 train_npu.py）    │
│ vision_params.py   [新]  │ ◄──────────── │  ├─ deploy（SFTP+重启）         │
│  /home/pi/vision_params. │   参数文件     │  └─ consistency（一致性校验）   │
│  json                    │               └────────────────────────────────┘
└──────────────────────────┘
```

### 组件与边界

| 组件 | 位置 | 职责 | 依赖 |
|---|---|---|---|
| `vision_stream.py` | M5 | 占相机，MJPEG 输出；分辨率/质量可配 | v4l2 / GStreamer |
| `vision_npu_once.py` | M5 | HTTP 收一帧 → RKNN 推理 → 回传带框 JPEG | rknnlite（复用 npu_detect 推理代码） |
| `vision_params.py` | M5 | 加载参数 json，缺键回落默认值 | 无 |
| `params.py` | PC | 项目/参数 schema、校验、存取 | 无 |
| `detectors/` | PC | 插件实现与注册表 | ultralytics、cv2 |
| `stream_client.py` | PC | MJPEG 解码、断流看门狗 | requests |
| `capture.py` | PC | 截图 + 自动预标注 → LabelMe JSON | detectors |
| `train.py` | PC | 子进程调用 `train_npu.py`，解析进度 | 现有脚本 |
| `deploy.py` | PC | 模型/参数上传、备份、重启、回滚 | paramiko/SFTP |
| `consistency.py` | PC | 同帧 PC↔NPU 推理对比报告 | stream_client、deploy |
| `main_window.py` + `widgets/` | PC | 界面装配 | 以上 |

### 相机占用约定

相机只有一路。连接板子时：`systemctl stop gridmap` → `systemctl start vision_stream`；断开时反向。通过 **polkit 规则**允许 `pi` 免密启停 `gridmap` / `vision_stream` 两个服务。软件崩溃或板子重启后，默认回到 gridmap，不会失联。

## 4. 板端改动清单

| 文件 | 改动 | 回滚方式 |
|---|---|---|
| `vision_stream.py` [新] | MJPEG 推流服务 | 删除文件/禁用服务 |
| `vision_npu_once.py` [新] | 单帧 RKNN 推理 HTTP 接口 | 同上 |
| `vision_params.py` [新] | 参数加载器（缺省回落硬编码） | 同上 |
| `color_lab.py` | `load_protos()` 优先读参数文件 | 还原函数 |
| `grid_map.py` | 阈值读取改走参数加载器，默认值等于现值 | `.bak` 还原 |
| `fast_detect.py` | HSV 范围改走参数加载器 | `.bak` 还原 |

原则：**不推参数时板子行为与现在完全一致**。

## 5. 参数文件规范 `vision_params.json`

```json
{
  "version": 1,
  "project": "material_color6",
  "detectors": {
    "yolo": {
      "model": "best.rknn",
      "input_size": 640,
      "conf": 0.25,
      "iou": 0.45,
      "class_names": ["black", "blue", "green", "light_blue", "red", "yellow"],
      "enabled_classes": ["red", "yellow"]
    },
    "color_lab": {
      "protos": {"red": [90.0, 55.0, 29.0]}
    },
    "color_hsv": {
      "ranges": {"red": [[[0, 120, 70], [10, 255, 255]], [[170, 120, 70], [180, 255, 255]]]}
    }
  }
}
```

- `detectors` 的键 = 插件名；未知插件节被板端忽略。
- PC 端推送前校验 schema；板端加载时逐键回落默认值。

## 6. PC 端界面与工作流

布局：顶部项目栏 + 连接状态；左侧实时画面（检测叠加 + 推理耗时）；右侧 Tab 面板；底部日志。

**四个工作流**：

1. **调参**：连接 → 实时效果 → 滑块即时生效 → 「板端实测」对照真实 NPU 结果 → 保存参数。
2. **采集**：截图 → 已启用检测器自动出框 → 写 `<项目>/labelme/<类名>/*.jpg+.json`（兼容 `dataset_builder.py`）。
3. **训练**：选数据集/参数 → 调 `train_npu.py` 全流程（进度条 + 日志 + 曲线）。
4. **部署与校验**：一致性校验（N 帧 PC↔NPU 对比）→ 部署（模型 + 参数，`.bak` 备份，重启服务）。

### GPU ↔ NPU 一致性（明确不承诺"完全一致"）

差异来源：量化（fp16/int8）、预处理（letterbox/RGA 缩放）、后处理（DFL/NMS）、输入尺寸。
软件内置**一致性校验**：同 N 帧分别走 PC 模型与板端 RKNN，输出每类平均 IoU、置信度差、漏检/多检数量表格。每次训练新模型、部署前跑一次，作为部署门槛。

## 6.1 界面视觉规范（风格 C · 深色赛博，2026-12-01 已选定）

**色板（Token，实现在 `vision_lab/theme.py`）**

| Token | 值 | 用途 |
|---|---|---|
| `bg` | `#0d0f14` | 窗口底色 |
| `panel` | `#11141b` | 面板/侧栏 |
| `border` | `#262a35` | 分隔线、控件描边 |
| `accent` | `#ff8a00`（橙） | 主操作（板端实测、部署）、当前选中项 |
| `accent2` | `#00e5ff`（青） | 连接状态、滑块高亮、数据标签 |
| `text` | `#e5e7eb` | 正文 |
| `text-dim` | `#8b93a7` | 次要文字 |
| `ok / warn / err` | `#22c55e / #fbbf24 / #ef4444` | 状态点、告警 |

**检测框类别色板**：按类别自动分配（红/橙/青/绿/紫/粉循环），可在项目设置里改。框 = 2px 描边 + 8px 发光（仅框体，文字标签用实底色）。

**字体**：UI 微软雅黑（Segoe UI 回退）；数值、日志、参数用 Consolas。

**控件规范**
- 圆角 8–10px，间距 8px 网格；面板内边距 8px。
- 滑块：轨道 3px 深灰，已选段青→橙渐变，滑块头 9px 白点 + 青色微光。
- 发光效果**克制使用**：只用在检测框、连接状态点、主按钮悬停；正文和表单不发光，保证长时间可读性。
- 状态点 300ms 刷新；参数变化下一帧生效（不做过渡动画，避免误解为滞后）。

**布局**：顶部项目栏（项目选择、检测器芯片、连接状态）→ 左侧画面（右下角叠加耗时/来源信息）→ 右侧 Tab（检测器/采集/训练/部署）→ 底部日志（等宽字体，带级别颜色）。

## 7. 错误处理

| 场景 | 行为 |
|---|---|
| 板子不可达 | 状态灯红 + 重试提示；检查网线与 PC 网卡配置（复用连接判断逻辑） |
| 推流中断 | 看门狗自动重连，画面区显示"重连中" |
| 相机被占用 | 明确提示哪个进程持有相机，给出停止建议 |
| 训练失败 | 原始 stderr 输出到日志区，状态置失败 |
| 部署失败 | 临时文件 + 原子替换；旧模型/参数保留 `.bak`；一键回滚 |
| 参数不合法 | schema 校验拒绝推送，标出非法字段 |

## 8. 性能与验收标准

- 调参后下一帧生效，端到端延迟 < 150 ms（720p 推流 + PC 推理）
- 实时画面 ≥ 20 fps（YOLO 640 输入，RTX 5060）
- 采集产出的 LabelMe JSON 可被 `dataset_builder.py` 无警告解析
- 一致性校验能定量报出 fp16 RKNN 与 ONNX 的框差异
- 断开/崩溃/断电后板子自动回到 gridmap，不失联

## 9. 测试计划

- **单元**：参数 schema 往返、插件接口（合成帧）、LabelMe JSON 输出格式、一致性统计函数
- **板端集成**：stream 服务启停与相机切换、npu_once 延迟、polkit 免密启停
- **端到端**：调参流程、采集→训练→校验→部署完整走一遍（用小数据集）

## 10. 里程碑

| 阶段 | 内容 | 验收 |
|---|---|---|
| M1 | 板端 stream + PC 取流 + 实时显示 | 720p 画面 ≥ 20fps |
| M2 | 插件框架 + yolo/color 插件 + 自动参数面板 | 拖滑块即时生效 |
| M3 | 采集 + 自动预标注 | JSON 被 dataset_builder 解析 |
| M4 | 训练集成 + 进度曲线 | train_npu 全流程可跑 |
| M5 | 部署 + 参数推送 + 板端实测 | 板子按新参数运行 |
| M6 | 一致性校验 + 打磨 | 对比报告可用 |

## 11. 扩展接口（v1 定义骨架，未来按需实现）

所有扩展点都是抽象基类 + 注册表，v1 只实现表中"M5/现在"列，其余留接口不写实现。

| 接口 | 职责 | v1 实现 | 未来可接 |
|---|---|---|---|
| `DataSource` | 帧的来源（`open/read/close`，产 `Frame`） | MJPEG 板端推流 | 视频文件回放、图片目录、PC USB 相机、RTSP 网络相机 |
| `DetectorPlugin` | 单帧检测（`param_schema()/detect()`） | `yolo`、`color_lab`、`color_hsv` | 分割（YOLO-seg）、分类、关键点、模板匹配、条码 |
| `PipelineStage` | 预处理/后处理中间件（去畸变、ROI、NMS、追踪） | 无（直通） | 畸变校正、ROI 裁剪、ByteTrack 跟踪、RGA 加速 |
| `LabelWriter` | 自动预标注输出格式 | LabelMe JSON | label-studio、COCO、YOLO txt、分割掩膜 |
| `TrainBackend` | 训练入口（子进程或 API） | 调 `train_npu.py` | 分类训练、分割训练、其他框架 |
| `ModelExporter` | 模型格式转换 | ONNX（PC）、RKNN（WSL） | TFLite、OpenVINO、TensorRT |
| `DeployTarget` | 部署目的地 | SSH/SFTP 到 M5 + 重启 | 其他板卡、OTA、多机批量 |
| `MetricRunner` | 评测/校验 | 一致性校验（PC↔NPU） | mAP 评测、漏检统计、现场回放回归 |
| `UIPanelProvider` | 插件自带面板（如取色器、曲线） | 无 | 第三方检测器的专属可视化 |
| `ScriptHook` | 用户项目内脚本接入帧流（类 OpenMV） | 仅有调用点，不开放 | 高级用户自定义检测/输出逻辑 |
| `EventBus` | 帧/检测/状态事件订阅 | 内部日志用 | 录制、统计、外部通知 |

**兼容性约定**：
- 参数文件带 `version` 字段；每个检测器节带 `type` 字段标明插件名。板端按 `type` 分发，未知 `type` 忽略——**新插件不会拖垮旧板子**。
- 插件放在 `vision_lab/plugins/`（PC）与板端目录，自动扫描注册；加载失败只禁用该插件并在界面提示，不影响主流程。
- `DataSource`、`DeployTarget` 先拆接口、后写实现，避免锁死在 M5+MJPEG 上。

## 12. 风险与开放问题

- RKNN 推理代码从 `npu_detect.py` 抽取时的耦合（需先重构出纯函数，不影响现有全屏程序）。
- MJPEG 720p 在板子上的编码开销（软编码 ~20fps 可能占 1-2 核；必要时降到 960×540）。
- `train_npu.py` 的进度输出格式需确认（当前有 `progress_server.py` 可复用）。
- 板端 polkit 规则需验证在 systemd 服务环境下的 `allow_any` 行为（已有 NM 先例）。
