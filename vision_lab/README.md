# VisionLab —— 通用视觉模型工作台

PC 端（Windows / RTX 5060）实时调参、采集、训练、部署到 NanoPi M5 的可视化工具。
类似 OpenMV IDE 的使用体验：**拖滑块立刻看到检测效果**，采集的帧自动预标注，
训练完一键部署，并可做 **PC ↔ 板端 NPU 一致性校验**。

## 启动

双击仓库根目录 **`启动VisionLab.bat`**（自动使用 Python 3.12 + PySide6）。

## 界面与流程

### 1. 连接
- 通过 `M5_HOST` 指定板端 IPv4 地址或 SSH 主机别名（例如先在本机 SSH config 配置 alias）
- 点右上角「连接板子」→ 板端 MJPEG 流（`vision_stream.service`，:8091，**1280×720@30fps**）
- 低延迟要点：V4L2/GStreamer 缓冲各设为 1 帧、UI 刷新 60Hz
- 断开后板子恢复 gridmap（相机交接由 systemd + polkit 完成）

### 2. 检测器（多实例）
- 顶部下拉 + 「添加」：同一插件可开多个实例（如 3 个 HSV 各管一种颜色）
- 每个实例独立参数/标签，可启用/删除；**修改下一帧生效**
- 内置插件：`YOLO`（Ultralytics .pt，GPU）、`HSV 颜色分割`、`LAB 颜色分类`

### 3. 采集
- 空格键或按钮截帧 → 按检测结果自动写 LabelMe JSON
- 输出：`datasets/<项目>/labelme/<类别>/xxx.jpg + .json`（兼容 `dataset_builder.py`）

### 4. 训练
- 数据目录（默认上面的采集目录）→ 模型名/epochs/batch → 开始
- 进度按 5 阶段显示，日志实时滚动，可停止
- 「只到 ONNX」跳过 WSL RKNN 转换

### 5. 部署与校验
- **部署到 M5**：模型 + 参数文件上传（自动 `.bak` 备份、原子替换），重启 gridmap
- **回滚模型**：一键恢复 `.bak`
- **板端实测**：当前帧发给板端 RKNN 真实推理，弹窗显示带框结果与耗时
- **一致性校验**：N 帧分别走 PC 模型与板端 NPU，输出每类 匹配/漏检/多检/平均 IoU/置信度差
  （需要先在检测器页添加一个 YOLO 实例作为 PC 侧对比模型）

## 板端组件（由部署流程管理）

| 文件/服务 | 作用 |
|---|---|
| `/home/pi/vision_stream.py` + `vision_stream.service` | MJPEG 推流 :8091（相机→`--pattern` 测试图案兜底） |
| `/home/pi/vision_npu_once.py` + `vision_npu_once.service` | 单帧 RKNN 推理 :8092（`/infer` 返回图，`/infer_json` 返回框） |
| `/home/pi/vision_params.py` | 统一参数加载（vision_params.json，缺省回落） |
| `/etc/polkit-1/rules.d/60-vision-pi.rules` | 允许 pi 免密启停 gridmap / vision_stream / vision_npu_once |
| `/home/pi/vision_params.json` | 部署时推送的项目参数（旧版保留 `.bak`） |

## 参数文件

项目参数保存在 `vision_lab/projects/default.json`（v2 格式：`plugins[]` 多实例）。
部署时推送为板端 `/home/pi/vision_params.json`。

板端优先级：内置默认 < `vision_params.json` < `/home/pi/.color_calib.json`（本场标定）。

## 已知限制

- 板端 MIPI 相机当前排线损坏（2026-12-01），期间用 `--pattern` 测试图案验证链路
- `grid_map.py` / `fast_detect.py` 的阈值尚未接参数文件（参数文件已就位）
- 一致性校验要求 PC 端 YOLO 模型与板端部署模型同源（同一次训练产物）
- YOLO 插件首次启用需 ~30 s 加载模型，之后 ~69 ms/帧

## 目录结构

```
vision_lab/
├── main.py / __main__.py     入口
├── theme.py                  风格 C 深色赛博 token
├── core/
│   ├── params.py             Project / DetectorInstance / ParamSpec / Detection
│   ├── pipeline.py           推理线程（多实例调度 + 画框）
│   ├── stream_client.py      MJPEG 取流 + 重连
│   ├── capture.py            采集 + LabelMe 预标注
│   ├── trainer.py            train_npu.py 子进程封装
│   ├── deploy.py             部署/回滚（ssh+scp）
│   └── consistency.py        PC↔NPU 一致性校验
├── plugins/                  yolo / color_hsv / color_lab（自动注册）
├── ui/                       main_window / detector_panel
├── board/                    板端文件（vision_stream / vision_npu_once / vision_params / service / polkit）
└── projects/default.json     当前项目参数
```
