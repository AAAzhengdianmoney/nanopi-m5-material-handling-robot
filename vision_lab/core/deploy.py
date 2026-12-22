# -*- coding: utf-8 -*-
"""部署：模型 / 参数文件上传到 M5（备份 → 临时文件 → 原子替换 → 重启服务）。"""
from __future__ import annotations

import json
import os
import subprocess
import tempfile

from ..core.params import Project

_CREATE_NO_WINDOW = 0x08000000


class Deployer:
    def __init__(self, host: str | None = None):
        self.host = host or os.environ.get("M5_HOST", "127.0.0.1")
        self.remote_dir = "/home/pi/vision/npu"
        self.params_remote = "/home/pi/vision_params.json"

    # ---- 基础执行 ----
    def _ssh(self, cmd: str, timeout: int = 30) -> str:
        r = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
             self.host, cmd],
            capture_output=True, text=True, timeout=timeout,
            encoding="utf-8", errors="replace",
            creationflags=_CREATE_NO_WINDOW)
        if r.returncode != 0:
            raise RuntimeError((r.stderr or r.stdout).strip()
                               or f"ssh rc={r.returncode}")
        return r.stdout.strip()

    def _scp(self, local: str, remote: str, timeout: int = 120):
        r = subprocess.run(
            ["scp", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
             local, f"{self.host}:{remote}"],
            capture_output=True, text=True, timeout=timeout,
            encoding="utf-8", errors="replace",
            creationflags=_CREATE_NO_WINDOW)
        if r.returncode != 0:
            raise RuntimeError((r.stderr or r.stdout).strip()
                               or "scp failed")

    # ---- 动作 ----
    def deploy_model(self, local_path: str) -> str:
        if not os.path.isfile(local_path):
            raise RuntimeError(f"模型文件不存在: {local_path}")
        remote = f"{self.remote_dir}/best.rknn"
        self._ssh(f"cp -f {remote} {remote}.bak 2>/dev/null || true")
        tmp = remote + ".tmp"
        self._scp(local_path, tmp)
        self._ssh(f"mv -f {tmp} {remote}")
        return remote

    def push_params(self, project: Project) -> str:
        fd, tmp_local = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            data = self._board_dict(project)
            with open(tmp_local, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            self._ssh(f"cp -f {self.params_remote} "
                      f"{self.params_remote}.bak 2>/dev/null || true")
            self._scp(tmp_local, self.params_remote + ".tmp")
            self._ssh(f"mv -f {self.params_remote}.tmp {self.params_remote}")
        finally:
            os.remove(tmp_local)
        return self.params_remote

    @staticmethod
    def _board_dict(project: Project) -> dict:
        """板端参数：color_lab 的原型文件路径 → 内联为原型字典。"""
        data = project.to_dict()
        for inst in data.get("plugins", []):
            if inst.get("type") != "color_lab":
                continue
            params = inst.setdefault("params", {})
            path = params.get("protos")
            if isinstance(path, str) and path and os.path.isfile(path):
                try:
                    with open(path, encoding="utf-8") as f:
                        protos = json.load(f)
                    if isinstance(protos, dict) and "protos" in protos:
                        protos = protos["protos"]
                    params["protos"] = protos
                except Exception:
                    pass
        return data

    def restart(self, unit: str = "gridmap") -> str:
        # --no-block：应用不响应 SIGTERM 时 systemd 要等 90s，不能阻塞部署流程
        self._ssh(f"systemctl restart --no-block {unit}")
        return unit

    def rollback_model(self) -> str:
        remote = f"{self.remote_dir}/best.rknn"
        out = self._ssh(
            f"if [ -f {remote}.bak ]; then mv -f {remote}.bak {remote} "
            f"&& echo ROLLED_BACK; else echo NO_BACKUP; fi")
        return out
