# -*- coding: utf-8 -*-
"""训练进程封装：子进程运行 train_npu.py，解析 5 阶段进度。

线程安全：后台读线程把事件放进 queue，UI 定时轮询取用。
事件格式：("log", str) / ("stage", idx, title) / ("done", returncode)
"""
from __future__ import annotations

import os
import queue
import re
import subprocess
import sys
import threading

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
_TRAIN_SCRIPT = os.path.join(_ROOT, "train_npu.py")
STAGE_RE = re.compile(r"\[(\d)/5\s*([^\]]+)\]")
CREATE_NEW_PROCESS_GROUP = 0x00000200
CREATE_NO_WINDOW = 0x08000000


class TrainProcess:
    def __init__(self, data: str, name: str, epochs: int = 60,
                 batch: int = 8, deploy: bool = False,
                 skip_convert: bool = False):
        self.data = data
        self.name = name
        self.epochs = epochs
        self.batch = batch
        self.deploy = deploy
        self.skip_convert = skip_convert
        self.events: queue.Queue = queue.Queue()
        self.proc: subprocess.Popen | None = None
        self._thread: threading.Thread | None = None

    @property
    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        cmd = [sys.executable, _TRAIN_SCRIPT,
               "--data", self.data, "--name", self.name,
               "--epochs", str(self.epochs), "--batch", str(self.batch)]
        if self.deploy:
            cmd.append("--deploy")
        if self.skip_convert:
            cmd.append("--skip-convert")
        self.proc = subprocess.Popen(
            cmd, cwd=_ROOT,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, encoding="utf-8", errors="replace", bufsize=1,
            env={**os.environ, "PYTHONIOENCODING": "utf-8",
                 "PYTHONUTF8": "1"},
            creationflags=CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP)
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def stop(self):
        if not self.running:
            return
        # 结束整棵进程树（训练/WSL 转换可能带子进程）
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(self.proc.pid)],
                       capture_output=True,
                       creationflags=CREATE_NO_WINDOW)

    def _reader(self):
        for raw in self.proc.stdout:
            line = raw.rstrip("\r\n")
            self.events.put(("log", line))
            m = STAGE_RE.search(line)
            if m:
                self.events.put(("stage", int(m.group(1)),
                                 m.group(2).strip()))
        rc = self.proc.wait()
        self.events.put(("done", rc))
