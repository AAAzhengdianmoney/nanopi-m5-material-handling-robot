#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""M5 部署：探测在线 → SFTP 上传模型 → 改 npu_detect.py CLASSES/COLORS → 重启服务。

M5 离线时优雅降级：返回 {deployed: False, reason: "offline"}，不抛异常。
"""
import os
import re

# npu_detect.py 里的 CLASSES / COLORS 定义，正则替换
_CLASSES_RE = re.compile(r'CLASSES\s*=\s*\[[^\]]*\]')
_COLORS_RE = re.compile(r'COLORS\s*=\s*\{[^}]*\}')

# 常用类别 → BGR 颜色（检测框颜色）
_DEFAULT_COLORS = {
    "red": "(0, 0, 255)", "blue": "(255, 0, 0)", "green": "(0, 255, 0)",
    "yellow": "(0, 255, 255)", "white": "(255, 255, 255)",
    "black": "(0, 0, 0)", "orange": "(0, 165, 255)",
}


def _color_for(name: str) -> str:
    """按类名 hash 到稳定的 BGR 色，避免全靠默认色。"""
    if name in _DEFAULT_COLORS:
        return _DEFAULT_COLORS[name]
    h = sum(ord(c) * 31 for c in name) % 360
    r, g, b = h % 256, (h * 3) % 256, (h * 7) % 256
    return f"({b}, {g}, {r})"


def _patch_npu_detect(content: str, classes: list[str]) -> str:
    """替换 npu_detect.py 的 CLASSES 和 COLORS。"""
    colors = ", ".join(f'"{c}": {_color_for(c)}' for c in classes)
    content = _CLASSES_RE.sub(f"CLASSES = {classes}", content)
    content = _COLORS_RE.sub(f"COLORS = {{{colors}}}", content)
    return content


def _probe(host: str, user: str, pwd: str, port: int = 22, timeout: float = 5.0) -> bool:
    """探测 M5 SSH 是否可达。"""
    import paramiko
    try:
        cli = paramiko.SSHClient()
        cli.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        cli.connect(host, port=port, username=user, password=pwd,
                    timeout=timeout, banner_timeout=timeout,
                    auth_timeout=timeout)
        cli.close()
        return True
    except Exception:
        return False


def deploy_to_m5(cfg, rknn_path, classes, log_fn=print) -> dict:
    """部署到 M5。cfg 需含 m5_host/m5_user/m5_pwd/m5_remote_dir。

    返回 dict：{deployed: bool, reason: str, remote: str}
    """
    import paramiko
    from paramiko import SSHException

    host, user, pwd = cfg.m5_host, cfg.m5_user, cfg.m5_pwd
    remote_dir = cfg.m5_remote_dir
    remote_path = f"{remote_dir}/best.rknn"
    npu_script = f"{remote_dir}/npu_detect.py"

    if not _probe(host, user, pwd):
        log_fn(f"[部署] M5 离线（{host}:22 不可达），跳过部署。模型保留在 {rknn_path}")
        return {"deployed": False, "reason": "M5 offline", "remote": remote_path}

    cli = paramiko.SSHClient()
    cli.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        cli.connect(host, port=22, username=user, password=pwd, timeout=10)
    except SSHException as e:
        log_fn(f"[部署] SSH 连接失败: {e}")
        return {"deployed": False, "reason": f"ssh: {e}", "remote": remote_path}

    try:
        # 1. SFTP 上传模型
        sftp = cli.open_sftp()
        try:
            sftp.stat(remote_dir)
        except IOError:
            _makedirs(sftp, remote_dir)
        sftp.put(str(rknn_path), remote_path)
        log_fn(f"[部署] 模型已上传: {remote_path} ({rknn_path.stat().st_size} bytes)")

        # 2. 读取并修补 npu_detect.py CLASSES/COLORS
        try:
            with sftp.open(npu_script, "r") as f:
                content = f.read().decode("utf-8")
            new_content = _patch_npu_detect(content, classes)
            if new_content != content:
                with sftp.open(npu_script, "w") as f:
                    f.write(new_content.encode("utf-8"))
                log_fn(f"[部署] npu_detect.py CLASSES/COLORS 已更新: {classes}")
            else:
                log_fn(f"[部署] npu_detect.py 无需修改（已是 {classes}）")
        except IOError:
            log_fn(f"[部署] 未找到 {npu_script}，跳过脚本修改")
        sftp.close()

        # 3. 重启 NPU 检测服务（有才执行）
        _, out, err = cli.exec_command("systemctl restart npu-detect 2>&1; "
                                       "systemctl is-active npu-detect 2>&1")
        status = (out.read() + err.read()).decode().strip()
        log_fn(f"[部署] npu-detect 服务状态: {status or '未找到服务（手动重启 HDMI 程序）'}")

        cli.close()
        return {"deployed": True, "reason": "ok", "remote": remote_path}
    except Exception as e:
        cli.close()
        log_fn(f"[部署] 部署失败: {e}")
        return {"deployed": False, "reason": f"deploy: {e}", "remote": remote_path}


def _makedirs(sftp, remote_dir: str):
    """递归创建远端目录。"""
    parts = remote_dir.strip("/").split("/")
    cur = ""
    for p in parts:
        cur = cur + "/" + p
        try:
            sftp.stat(cur)
        except IOError:
            sftp.mkdir(cur)


if __name__ == "__main__":
    import sys
    # 独立测试：python m5_deploy.py <rknn路径> <class1,class2>
    if len(sys.argv) < 3:
        print("用法: python m5_deploy.py <rknn路径> <class1,class2>")
        sys.exit(1)
    from dataclasses import dataclass

    @dataclass
    class Cfg:
        m5_host: str = os.environ.get("M5_HOST", "")
        m5_user: str = os.environ.get("M5_USER", "pi")
        m5_pwd: str = os.environ.get("M5_PASSWORD", "")
        m5_remote_dir: str = "/home/pi/vision/npu"

    from pathlib import Path
    r = deploy_to_m5(Cfg(), Path(sys.argv[1]), sys.argv[2].split(","))
    print(r)
