# -*- coding: utf-8 -*-
"""主窗口：M0 骨架（布局 + 主题）。M1 在此接入取流显示。"""
from __future__ import annotations

import os
import queue
import threading
import time
import urllib.request

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QFileDialog, QFrame, QHBoxLayout,
    QLabel, QLineEdit, QMainWindow, QPlainTextEdit, QProgressBar,
    QPushButton, QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

from ..core.capture import CaptureWriter
from ..core.consistency import BoardClient, format_report, run_consistency
from ..core.deploy import Deployer
from ..core.params import Project
from ..core.pipeline import InferenceWorker
from ..core.stream_client import StreamClient
from ..core.trainer import TrainProcess
from ..plugins.base import discover
from ..theme import COLORS
from .detector_panel import DetectorPanel

STREAM_HOST = os.environ.get("M5_HOST", "127.0.0.1")
STREAM_URL = f"http://{STREAM_HOST}:8091/stream"
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
_PROJECT_FILE = os.path.join(_REPO_ROOT, "vision_lab", "projects",
                             "default.json")


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("VisionLab — 通用视觉工作台")
        self.resize(1280, 800)
        self.plugins = discover()
        self.project = self._load_project()
        self.client: StreamClient | None = None
        self.worker: InferenceWorker | None = None
        self.writer: CaptureWriter | None = None
        self.train_job: TrainProcess | None = None
        self._bg_queue: queue.Queue = queue.Queue()
        self._gridmap_stopped = False
        self._last_seq = -1
        self._build_ui()

        self._space = QShortcut(QKeySequence(Qt.Key.Key_Space), self)
        self._space.activated.connect(self._capture)

        self._train_timer = QTimer(self)
        self._train_timer.timeout.connect(self._poll_train)
        self._train_timer.start(120)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh_frame)
        self._timer.start(16)  # ~60 Hz 刷新显示

    # ---------------- 布局 ----------------
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self._top_bar())

        body = QSplitter(Qt.Orientation.Horizontal)
        body.setContentsMargins(8, 8, 8, 0)
        body.addWidget(self._video_area())
        body.addWidget(self._right_tabs())
        body.setStretchFactor(0, 3)
        body.setStretchFactor(1, 1)
        body.setSizes([880, 380])
        root.addWidget(body, 1)

        self.log_view = QPlainTextEdit()
        self.log_view.setObjectName("Log")
        self.log_view.setReadOnly(True)
        self.log_view.setFixedHeight(120)
        log_wrap = QWidget()
        lw = QVBoxLayout(log_wrap)
        lw.setContentsMargins(8, 8, 8, 8)
        lw.addWidget(self.log_view)
        root.addWidget(log_wrap)

        self.log("界面骨架就绪（M0）。等待 M1 接入板端取流。")

    def _top_bar(self) -> QFrame:
        bar = QFrame()
        bar.setObjectName("TopBar")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(12, 8, 12, 8)
        lay.setSpacing(8)

        lay.addWidget(self._dim_label("项目"))
        self.project_combo = QComboBox()
        self.project_combo.addItem("material_color6")
        lay.addWidget(self.project_combo)
        lay.addWidget(QPushButton("新建项目"))
        lay.addStretch(1)

        self.connect_btn = QPushButton("连接板子")
        self.connect_btn.setObjectName("Primary")
        self.connect_btn.clicked.connect(self._toggle_connect)
        lay.addWidget(self.connect_btn)

        self.status_lbl = QLabel("● 未连接")
        self.status_lbl.setObjectName("Status")
        lay.addWidget(self.status_lbl)
        return bar

    def _video_area(self) -> QLabel:
        self.video_lbl = QLabel("未连接\n\n点击右上角「连接板子」开始实时预览")
        self.video_lbl.setObjectName("VideoArea")
        self.video_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.video_lbl.setMinimumWidth(560)
        return self.video_lbl

    def _right_tabs(self) -> QTabWidget:
        tabs = QTabWidget()
        tabs.addTab(DetectorPanel(self.project, self.plugins), "检测器")
        tabs.addTab(self._capture_tab(), "采集")
        tabs.addTab(self._train_tab(), "训练")
        tabs.addTab(self._deploy_tab(), "部署")
        tabs.setMinimumWidth(320)
        return tabs

    # ---------------- 采集 ----------------
    def _capture_tab(self) -> QWidget:
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(8)
        v.addWidget(self._dim_label("输出目录（LabelMe 素材根）"))

        row = QHBoxLayout()
        default_dir = os.path.join(_REPO_ROOT, "datasets",
                                   self.project.name, "labelme")
        self.capture_dir = QLineEdit(default_dir)
        row.addWidget(self.capture_dir, 1)
        browse = QPushButton("…")
        browse.setFixedWidth(36)
        browse.clicked.connect(self._pick_capture_dir)
        row.addWidget(browse)
        v.addLayout(row)

        self.capture_btn = QPushButton("采集当前帧（空格）")
        self.capture_btn.setObjectName("Primary")
        self.capture_btn.clicked.connect(self._capture)
        v.addWidget(self.capture_btn)

        self.capture_lbl = self._dim_label("已采集 0 帧")
        v.addWidget(self.capture_lbl)
        v.addStretch(1)
        return page

    def _pick_capture_dir(self):
        d = QFileDialog.getExistingDirectory(self, "选择输出目录",
                                             self.capture_dir.text())
        if d:
            self.capture_dir.setText(d)

    def _capture(self):
        if not self.worker:
            self.log("未连接：先连接板子再采集")
            return
        frame, seq, dets = self.worker.latest_raw()
        if frame is None:
            self.log("还没有收到画面")
            return
        root = self.capture_dir.text().strip()
        if not root:
            self.log("请先设置输出目录")
            return
        if self.writer is None or self.writer.root != root:
            self.writer = CaptureWriter(root)
        paths = self.writer.save(frame, dets)
        self.capture_lbl.setText(f"已采集 {self.writer.count} 帧")
        if paths:
            try:
                shown = os.path.relpath(os.path.dirname(paths[0]), _REPO_ROOT)
            except ValueError:      # 不同盘符
                shown = os.path.dirname(paths[0])
            self.log(f"采集 #{seq}：{len(dets)} 个框 → {shown}"
                     + (f"（{len(paths)} 个类别目录）" if len(paths) > 1 else ""))
        else:
            self.log("采集失败（编码错误）")

    # ---------------- 训练 ----------------
    def _train_tab(self) -> QWidget:
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(8)

        v.addWidget(self._dim_label("LabelMe 素材根目录"))
        row = QHBoxLayout()
        self.train_data = QLineEdit(os.path.join(
            _REPO_ROOT, "datasets", self.project.name, "labelme"))
        row.addWidget(self.train_data, 1)
        b = QPushButton("…")
        b.setFixedWidth(36)
        b.clicked.connect(self._pick_train_dir)
        row.addWidget(b)
        v.addLayout(row)

        row2 = QHBoxLayout()
        row2.addWidget(self._dim_label("模型名"))
        self.train_name = QLineEdit("vision_" + time.strftime("%m%d_%H%M"))
        row2.addWidget(self.train_name, 1)
        v.addLayout(row2)

        row3 = QHBoxLayout()
        row3.addWidget(self._dim_label("epochs"))
        self.train_epochs = QSpinBox()
        self.train_epochs.setRange(10, 300)
        self.train_epochs.setValue(60)
        row3.addWidget(self.train_epochs)
        row3.addWidget(self._dim_label("batch"))
        self.train_batch = QSpinBox()
        self.train_batch.setRange(2, 32)
        self.train_batch.setValue(8)
        row3.addWidget(self.train_batch)
        row3.addStretch(1)
        v.addLayout(row3)

        self.train_deploy = QCheckBox("训练完成后部署到 M5")
        self.train_skip = QCheckBox("只到 ONNX（跳过 RKNN 转换）")
        v.addWidget(self.train_deploy)
        v.addWidget(self.train_skip)

        row4 = QHBoxLayout()
        self.train_start_btn = QPushButton("开始训练")
        self.train_start_btn.setObjectName("Primary")
        self.train_start_btn.clicked.connect(self._start_training)
        self.train_stop_btn = QPushButton("停止")
        self.train_stop_btn.setEnabled(False)
        self.train_stop_btn.clicked.connect(self._stop_training)
        row4.addWidget(self.train_start_btn)
        row4.addWidget(self.train_stop_btn)
        row4.addStretch(1)
        v.addLayout(row4)

        self.train_prog = QProgressBar()
        self.train_prog.setRange(0, 100)
        self.train_prog.setValue(0)
        v.addWidget(self.train_prog)
        self.train_stage = self._dim_label("就绪")
        v.addWidget(self.train_stage)

        self.train_log = QPlainTextEdit()
        self.train_log.setObjectName("Log")
        self.train_log.setReadOnly(True)
        v.addWidget(self.train_log, 1)
        return page

    def _pick_train_dir(self):
        d = QFileDialog.getExistingDirectory(self, "选择 LabelMe 素材根目录",
                                             self.train_data.text())
        if d:
            self.train_data.setText(d)

    def _start_training(self):
        if self.train_job and self.train_job.running:
            self.log("已有训练在运行")
            return
        data = self.train_data.text().strip()
        name = self.train_name.text().strip()
        if not os.path.isdir(data):
            self.log("训练数据目录不存在：" + data)
            return
        has_class = any(os.path.isdir(os.path.join(data, d))
                        and not d.startswith("_")
                        for d in os.listdir(data))
        if not has_class:
            self.log("数据目录里没有类别子目录（先去「采集」）")
            return
        if not name:
            self.log("请填写模型名")
            return
        self.train_job = TrainProcess(
            data, name,
            epochs=self.train_epochs.value(),
            batch=self.train_batch.value(),
            deploy=self.train_deploy.isChecked(),
            skip_convert=self.train_skip.isChecked())
        self.train_log.clear()
        self.train_prog.setValue(0)
        self.train_stage.setText("启动中…")
        self.train_start_btn.setEnabled(False)
        self.train_stop_btn.setEnabled(True)
        self.train_job.start()
        self.log(f"训练启动：{name}（{self.train_epochs.value()} epochs）")

    def _stop_training(self):
        if self.train_job and self.train_job.running:
            self.train_job.stop()
            self.log("已请求停止训练")

    def _poll_train(self):
        self._poll_bg()
        job = self.train_job
        if job is None:
            return
        try:
            while True:
                ev = job.events.get_nowait()
                kind = ev[0]
                if kind == "log":
                    self.train_log.appendPlainText(ev[1])
                    if self.train_log.blockCount() > 2000:
                        self.train_log.clear()
                elif kind == "stage":
                    _, idx, title = ev
                    self.train_prog.setValue((idx - 1) * 20)
                    self.train_stage.setText(f"{idx}/5 {title}")
                elif kind == "done":
                    rc = ev[1]
                    ok = rc == 0
                    if ok:
                        self.train_prog.setValue(100)
                        self.train_stage.setText("完成 ✓")
                    else:
                        self.train_stage.setText(f"失败 (rc={rc})")
                    self.train_start_btn.setEnabled(True)
                    self.train_stop_btn.setEnabled(False)
                    self.log("训练完成" if ok else f"训练失败 (rc={rc})")
        except queue.Empty:
            pass

    # ---------------- 项目 ----------------
    def _load_project(self) -> Project:
        if os.path.exists(_PROJECT_FILE):
            return Project.load(_PROJECT_FILE)   # v1 文件自动转换
        p = Project(name="default")
        hv = self.plugins.get("color_hsv")
        if hv:
            p.add_instance("color_hsv", hv.param_schema())
        p.save(_PROJECT_FILE)
        return p

    # ---------------- 取流 ----------------
    def _toggle_connect(self):
        if self.client is None:
            # 后台先拉起板端推流服务，等 /health 就绪再连接
            self.connect_btn.setEnabled(False)
            self.connect_btn.setText("连接中…")
            self.log("正在启动板端推流服务…")

            def job():
                d = Deployer()

                def wait_stream(limit):
                    t0 = time.time()
                    while time.time() - t0 < limit:
                        h = BoardClient(port=8091).health(timeout=1.0)
                        if h and h.get("ok"):
                            return h
                        time.sleep(0.5)
                    return None

                try:
                    d._ssh("systemctl start vision_stream")
                except Exception as e:  # noqa: BLE001
                    self._bg_queue.put(("log", f"启动推流服务失败: {e}"))
                h = wait_stream(6)
                if h and h.get("source") == "camera":
                    self._bg_queue.put(("connect_done", True, "camera"))
                    return
                # 相机可能被 gridmap 占用：暂停它后重试
                self._bg_queue.put(("log", "相机未就绪，尝试暂停 gridmap 释放相机…"))
                try:
                    d._ssh("systemctl stop gridmap")
                    self._gridmap_stopped = True
                    d._ssh("systemctl restart vision_stream")
                except Exception as e:  # noqa: BLE001
                    self._bg_queue.put(("log", f"切换相机失败: {e}"))
                h = wait_stream(10)
                ok = bool(h)
                source = (h or {}).get("source", "?")
                self._bg_queue.put(("connect_done", ok, source))

            self._bg_run(job)
        else:
            if self.worker:
                self.worker.stop()
                self.worker = None
            self.client.stop()
            self.client = None
            self._last_seq = -1
            self.video_lbl.clear()
            self.video_lbl.setText("未连接\n\n点击右上角「连接板子」开始实时预览")
            self.status_lbl.setText("● 未连接")
            self.status_lbl.setStyleSheet(
                f"color: {COLORS['text_dim']}; font-weight: 600;")
            self.connect_btn.setText("连接板子")
            self.log("已断开")
            if self._gridmap_stopped:
                self._gridmap_stopped = False

                def restore():
                    try:
                        Deployer()._ssh("systemctl stop vision_stream")
                        Deployer()._ssh("systemctl start --no-block gridmap")
                        self._bg_queue.put(("log", "已恢复 gridmap"))
                    except Exception as e:  # noqa: BLE001
                        self._bg_queue.put(("log", f"恢复 gridmap 失败: {e}"))

                threading.Thread(target=restore, daemon=True).start()

    def _on_connect_done(self, ok: bool, source: str):
        self.connect_btn.setEnabled(True)
        if not ok:
            self.connect_btn.setText("连接板子")
            self.log("板端推流未就绪：检查 vision_stream 服务与相机状态")
            return
        if source == "pattern":
            self.log("⚠ 板端画面来源：测试图案（相机不可用）")
        else:
            self.log(f"板端画面来源：{source}")
        self.client = StreamClient(STREAM_URL)
        self.client.start()
        self.worker = InferenceWorker(self.client, self.project,
                                      self.plugins)
        self.worker.start()
        self.connect_btn.setText("断开")
        self.log(f"连接 {STREAM_URL} …（检测器："
                 f"{', '.join(i.id for i in self.project.instances if i.enabled) or '无'}）")

    def _refresh_frame(self):
        if self.client is None:
            return
        if self.client.status == "已连接":
            dets, ms = [], 0.0
            frame, seq = None, -1
            if self.worker:
                frame, seq, dets, ms = self.worker.latest()
            if frame is None:
                frame, seq = self.client.latest()
            self.status_lbl.setText(
                f"● 已连接 {self.client.fps:.0f}fps · {len(dets)} 目标"
                + (f" · 推理 {ms:.1f}ms" if self.worker else ""))
            self.status_lbl.setStyleSheet(
                f"color: {COLORS['accent2']}; font-weight: 600;")
        else:
            frame, seq = (self.worker.latest()[:2] if self.worker
                          else self.client.latest())
            self.status_lbl.setText(f"● {self.client.status}")
            self.status_lbl.setStyleSheet(
                f"color: {COLORS['warn']}; font-weight: 600;")
        if seq == self._last_seq or frame is None:
            return
        self._last_seq = seq
        img = QImage(frame.data, frame.shape[1], frame.shape[0],
                     int(frame.strides[0]), QImage.Format.Format_BGR888)
        pix = QPixmap.fromImage(img).scaled(
            self.video_lbl.size(), Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation)
        self.video_lbl.setPixmap(pix)

    def closeEvent(self, event):
        if self.train_job and self.train_job.running:
            self.train_job.stop()
        if self.worker:
            self.worker.stop()
        if self.client:
            self.client.stop()
        try:
            self.project.save(_PROJECT_FILE)
        except Exception:  # noqa: BLE001 保存失败不阻塞退出
            pass
        super().closeEvent(event)

    # ---------------- 部署 ----------------
    def _deploy_tab(self) -> QWidget:
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(8)

        v.addWidget(self._dim_label("模型文件（.rknn）"))
        row = QHBoxLayout()
        self.model_path = QLineEdit(self._latest_rknn())
        row.addWidget(self.model_path, 1)
        b = QPushButton("…")
        b.setFixedWidth(36)
        b.clicked.connect(self._pick_model)
        row.addWidget(b)
        v.addLayout(row)

        row2 = QHBoxLayout()
        self.deploy_btn = QPushButton("部署到 M5（模型+参数+重启）")
        self.deploy_btn.setObjectName("Primary")
        self.deploy_btn.clicked.connect(self._deploy_to_m5)
        self.rollback_btn = QPushButton("回滚模型")
        self.rollback_btn.clicked.connect(self._rollback_model)
        self.probe_btn = QPushButton("板端实测")
        self.probe_btn.clicked.connect(self._probe_npu)
        row2.addWidget(self.deploy_btn)
        row2.addWidget(self.rollback_btn)
        row2.addWidget(self.probe_btn)
        row2.addStretch(1)
        v.addLayout(row2)

        row3 = QHBoxLayout()
        row3.addWidget(self._dim_label("一致性校验（帧数）"))
        self.cons_frames = QSpinBox()
        self.cons_frames.setRange(2, 50)
        self.cons_frames.setValue(8)
        row3.addWidget(self.cons_frames)
        self.cons_btn = QPushButton("开始校验")
        self.cons_btn.clicked.connect(self._consistency)
        row3.addWidget(self.cons_btn)
        row3.addStretch(1)
        v.addLayout(row3)

        self.deploy_status = self._dim_label("就绪")
        v.addWidget(self.deploy_status)

        v.addWidget(self._dim_label("参数预览（部署时推送为 vision_params.json）"))
        self.params_preview = QPlainTextEdit()
        self.params_preview.setObjectName("Log")
        self.params_preview.setReadOnly(True)
        self.params_preview.setPlainText(self.project.to_json())
        v.addWidget(self.params_preview, 1)
        return page

    @staticmethod
    def _latest_rknn() -> str:
        import glob
        files = glob.glob(os.path.join(_REPO_ROOT, "runs", "*", "weights",
                                       "best.rknn"))
        return max(files, key=os.path.getmtime) if files else ""

    def _pick_model(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择 RKNN 模型", self.model_path.text(), "RKNN (*.rknn)")
        if path:
            self.model_path.setText(path)

    def _set_deploy_busy(self, busy: bool):
        for b in (self.deploy_btn, self.rollback_btn, self.probe_btn,
                  self.cons_btn):
            b.setEnabled(not busy)
        self.deploy_status.setText("执行中…" if busy else "就绪")

    def _bg_run(self, fn):
        def wrapper():
            try:
                fn()
            except Exception as e:  # noqa: BLE001
                self._bg_queue.put(("log", f"[错误] {e}"))
            finally:
                self._bg_queue.put(("busy", False))

        self._set_deploy_busy(True)
        threading.Thread(target=wrapper, daemon=True).start()

    def _poll_bg(self):
        try:
            while True:
                ev = self._bg_queue.get_nowait()
                kind = ev[0]
                if kind == "log":
                    self.log(ev[1])
                elif kind == "busy":
                    self._set_deploy_busy(ev[1])
                elif kind == "probe":
                    self._show_probe(ev[1], ev[2], ev[3])
                elif kind == "consistency":
                    self._show_consistency(ev[1])
                elif kind == "connect_done":
                    self._on_connect_done(ev[1], ev[2])
        except queue.Empty:
            pass

    def _show_probe(self, body: bytes, ms, nd):
        pix = QPixmap()
        pix.loadFromData(body)
        dlg = QDialog(self)
        dlg.setWindowTitle(f"板端实测 · {ms} ms · {nd} 个目标")
        lay = QVBoxLayout(dlg)
        lbl = QLabel()
        lbl.setPixmap(pix.scaled(960, 540,
                                 Qt.AspectRatioMode.KeepAspectRatio,
                                 Qt.TransformationMode.SmoothTransformation))
        lay.addWidget(lbl)
        dlg.exec()

    def _deploy_to_m5(self):
        path = self.model_path.text().strip()
        if not os.path.isfile(path):
            self.log("模型文件不存在：" + path)
            return

        def job():
            d = Deployer()
            self._bg_queue.put(("log", f"上传模型 {os.path.basename(path)} …"))
            r = d.deploy_model(path)
            self._bg_queue.put(("log", f"模型已部署: {r}（旧版已备份 .bak）"))
            p = d.push_params(self.project)
            self._bg_queue.put(("log", f"参数已推送: {p}"))
            d.restart("gridmap")
            self._bg_queue.put(("log", "gridmap 已重启，板端生效"))

        self._bg_run(job)

    def _rollback_model(self):
        def job():
            d = Deployer()
            out = d.rollback_model()
            self._bg_queue.put(("log", f"回滚结果: {out}"))
            d.restart("gridmap")
            self._bg_queue.put(("log", "gridmap 已重启"))

        self._bg_run(job)

    def _probe_npu(self):
        if not self.worker:
            self.log("先连接板子（板端实测需要一帧画面）")
            return
        frame, seq, dets = self.worker.latest_raw()
        if frame is None:
            self.log("还没有收到画面")
            return
        import cv2
        ok, buf = cv2.imencode(".jpg", frame,
                               [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            return
        data = buf.tobytes()

        def job():
            req = urllib.request.Request(
                f"http://{STREAM_HOST}:8092/infer?conf=0.25",
                data=data, headers={"Content-Type": "image/jpeg"})
            t0 = time.time()
            resp = urllib.request.urlopen(req, timeout=15)
            body = resp.read()
            ms = resp.headers.get("X-Infer-Ms", "?")
            nd = resp.headers.get("X-Dets", "?")
            self._bg_queue.put((
                "log",
                f"板端实测: {ms} ms · {nd} 目标 · 往返 "
                f"{(time.time() - t0) * 1000:.0f} ms"))
            self._bg_queue.put(("probe", body, ms, nd))

        self._bg_run(job)

    def _consistency(self):
        yolo_inst = next((i for i in self.project.instances
                          if i.type == "yolo"), None)
        if yolo_inst is None:
            self.log("先在「检测器」页添加一个 YOLO 实例（提供 PC 侧对比模型）")
            return
        model_path = str(yolo_inst.params.get("model", ""))
        if not os.path.isfile(model_path):
            self.log("YOLO 模型文件不存在：" + model_path)
            return
        conf = float(yolo_inst.params.get("conf", 0.25))
        iou_thr = float(yolo_inst.params.get("iou", 0.45))
        n = self.cons_frames.value()

        def job():
            d = Deployer()
            try:
                d._ssh("systemctl start vision_npu_once")
            except Exception:  # noqa: BLE001 已在运行或稍后重试
                pass
            board = BoardClient()
            t0 = time.time()
            while time.time() - t0 < 20 and board.health() is None:
                time.sleep(1)
            if board.health() is None:
                raise RuntimeError("板端推理服务未就绪（:8092）")

            frames, last_seq = [], -1
            t0 = time.time()
            while len(frames) < n and time.time() - t0 < n * 1.5 + 10:
                if not self.worker:
                    raise RuntimeError("先连接板子（需要实时帧）")
                fr, seq, _ = self.worker.latest_raw()
                if fr is not None and seq != last_seq:
                    frames.append(fr.copy())
                    last_seq = seq
                time.sleep(0.15)
            self._bg_queue.put((
                "log", f"一致性校验：{len(frames)} 帧，PC 模型 "
                       f"{os.path.basename(model_path)}（conf={conf}, "
                       f"iou={iou_thr}）…"))
            report = run_consistency(frames, model_path, board, conf, iou_thr)
            self._bg_queue.put(("log", "一致性校验完成"))
            self._bg_queue.put(("consistency", report))

        self._bg_run(job)

    def _show_consistency(self, report: dict):
        dlg = QDialog(self)
        dlg.setWindowTitle("一致性校验结果（PC ↔ 板端 NPU）")
        lay = QVBoxLayout(dlg)
        txt = QPlainTextEdit()
        txt.setObjectName("Log")
        txt.setReadOnly(True)
        txt.setPlainText(format_report(report))
        txt.setMinimumSize(600, 340)
        lay.addWidget(txt)
        close_btn = QPushButton("关闭")
        close_btn.clicked.connect(dlg.accept)
        lay.addWidget(close_btn)
        dlg.exec()

    # ---------------- 工具 ----------------
    @staticmethod
    def _dim_label(text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setObjectName("Dim")
        return lbl

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.log_view.appendPlainText(f"[{ts}] {msg}")
