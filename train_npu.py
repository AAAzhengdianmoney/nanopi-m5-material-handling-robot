#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉素材 → NPU 模型 一键训练接口（命令行入口）。

把 LabelMe 素材目录自动转成 YOLO 数据集，用 GPU 训练 YOLOv8，
导出 ONNX，经 WSL rknn-toolkit2 转成 FP16 RKNN 模型，可选部署到 M5。

用法:
  python train_npu.py --data D:\\素材 --classes red,blue --name mydet
  python train_npu.py --data D:\\素材 --name mydet --deploy     # 自动发现类
  python train_npu.py --data D:\\素材 --name mydet --skip-convert  # 只到 ONNX

五阶段:
  1. 标注转换  素材 → yolo_dataset/ (dataset_builder)
  2. GPU训练   → runs/{name}/weights/best.pt
  3. 导出ONNX  → runs/{name}/weights/best.onnx
  4. RKNN转换  → runs/{name}/weights/best.rknn (WSL, fp16)
  5. 部署M5(可选) → scp + 改 npu_detect.py CLASSES/COLORS
"""
import argparse
import os
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

from dataset_builder import build_dataset, wsl_path

# 训练关键：RTX 5060 Blackwell 必须禁 cuDNN autotune + TF32 + amp，否则崩溃
# （成功方案见 train_gpu_fix.py：benchmark=False, tf32=False, amp=False, cache=ram）
try:
    import torch
except ModuleNotFoundError:
    print("[错误] 未找到 torch。请用 GPU 训练环境 Python 3.12 运行：")
    print("        请使用已安装 PyTorch/CUDA 的 Python 3.12 环境运行")
    print("   或双击 启动训练GUI.bat（自动定位 Python 3.12）")
    raise
torch.backends.cudnn.benchmark = False
torch.backends.cudnn.enabled = True
torch.backends.cuda.matmul.allow_tf32 = False

PROJECT = Path(__file__).resolve().parent
WSL_DIST = "Ubuntu-22.04"
WSL_PY = "/opt/rknn_env/bin/python"
WSL_CFG = {
    "mean_values": [[0, 0, 0]],
    "std_values": [[255, 255, 255]],
    "target_platform": "rk3576",
    "optimization_level": 3,
}


class StageError(Exception):
    """某阶段失败。"""

    def __init__(self, stage: str, cause: str):
        self.stage = stage
        self.cause = cause
        super().__init__(f"[{stage}] {cause}")


@dataclass
class Config:
    src: str                      # LabelMe 素材根目录
    model_name: str               # 模型名 → runs/{name}/
    out_root: str = None          # 输出根（默认项目目录）
    epochs: int = 60
    imgsz: int = 640
    batch: int = 8
    classes: list = field(default_factory=list)  # 空 = 自动发现
    deploy: bool = False
    skip_convert: bool = False    # True = 只到 ONNX，跳过 RKNN 转换
    m5_host: str = field(default_factory=lambda: os.environ.get("M5_HOST", ""))
    m5_user: str = field(default_factory=lambda: os.environ.get("M5_USER", "pi"))
    m5_pwd: str = field(default_factory=lambda: os.environ.get("M5_PASSWORD", ""))
    m5_remote_dir: str = "/home/pi/vision/npu"


def _log(msg: str):
    print(msg, flush=True)


def _stage(name: str):
    _log(f"\n{'='*50}\n[{name}]\n{'='*50}")


# ---------------- 阶段 1：数据转换 ----------------
def stage_dataset(cfg: Config) -> dict:
    _stage("1/5 标注转换 (LabelMe → YOLO)")
    info = build_dataset(cfg.src, cfg.out_root, cfg.classes or None)
    _log(f"训练 {info['n_train']} / 验证 {info['n_val']} / 类别 {info['classes']}")
    return info


# ---------------- 阶段 2：GPU 训练 ----------------
def stage_train(cfg: Config, data_yaml: str, log_fn=_log) -> Path:
    _stage("2/5 GPU 训练 YOLOv8")
    from ultralytics import YOLO
    torch.backends.cudnn.benchmark = False  # 保险：训练前再确认
    torch.backends.cuda.matmul.allow_tf32 = False
    log_fn(f"设备: {torch.cuda.get_device_name(0) if torch.cuda.is_available() else '无CUDA!'}")
    m = YOLO(str(PROJECT / "yolov8n.pt"))
    m.train(
        data=data_yaml, epochs=cfg.epochs, imgsz=cfg.imgsz, device=0,
        project=str(PROJECT / "runs"), name=cfg.model_name,
        batch=cfg.batch, workers=0, amp=False, cache="ram",
        plots=False,  # Windows 下 PIL 字体渲染会 access violation 崩溃
        verbose=True,
    )
    best = PROJECT / "runs" / cfg.model_name / "weights" / "best.pt"
    if not best.exists():
        raise StageError("GPU训练", f"训练结束但 best.pt 不存在: {best}")
    log_fn(f"best.pt: {best}")
    return best


# ---------------- 阶段 3：导出 ONNX ----------------
def stage_export(best_pt: Path, log_fn=_log) -> Path:
    _stage("3/5 导出 ONNX")
    from ultralytics import YOLO
    out = YOLO(str(best_pt)).export(
        format="onnx", imgsz=640, opset=12, simplify=True, dynamic=False)
    log_fn(f"best.onnx: {out}")
    return Path(out)


# ---------------- 阶段 4：RKNN 转换（WSL, fp16）----------------
def _make_convert_script(onnx: Path, out_rknn: Path, script_path: Path) -> str:
    """生成 WSL 端转换脚本内容（fp16, do_quantization=False）。"""
    mean = WSL_CFG["mean_values"]; std = WSL_CFG["std_values"]
    return f'''# -*- coding: utf-8 -*-
# 自动生成的 RKNN 转换脚本 (fp16)
from rknn.api import RKNN

ONNX = r"{wsl_path(str(onnx))}"
OUT  = r"{wsl_path(str(out_rknn))}"
TARGET = "{WSL_CFG['target_platform']}"
OPT = {WSL_CFG['optimization_level']}

rknn = RKNN(verbose=True)
ret = rknn.config(mean_values={mean}, std_values={std},
                  target_platform=TARGET, optimization_level=OPT)
assert ret == 0, f"config failed: {{ret}}"
ret = rknn.load_onnx(model=ONNX, outputs=None)
assert ret == 0, f"load_onnx failed: {{ret}}"
# 必须 fp16：int8 会破坏分类输出通道
ret = rknn.build(do_quantization=False)
assert ret == 0, f"build failed: {{ret}}"
ret = rknn.export_rknn(OUT)
assert ret == 0, f"export failed: {{ret}}"
print("[OK] RKNN saved:", OUT)
rknn.release()
'''


def stage_convert(onnx: Path, cfg: Config, log_fn=_log) -> Path:
    _stage("4/5 RKNN 转换 (WSL, fp16)")
    out_rknn = onnx.parent / "best.rknn"
    script_path = onnx.parent / "run_rknn.py"
    script_path.write_text(_make_convert_script(onnx, out_rknn, script_path),
                           encoding="utf-8", newline="\n")
    cmd = ["wsl.exe", "-d", WSL_DIST, "--", WSL_PY, wsl_path(str(script_path))]
    log_fn("执行: " + " ".join(cmd))
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
    if r.stdout:
        log_fn(r.stdout)
    if r.stderr:
        log_fn("WSL stderr: " + r.stderr[-2000:])
    if r.returncode != 0 or not out_rknn.exists():
        raise StageError("RKNN转换", f"wsl 退出码 {r.returncode}, 产物缺失 {out_rknn}\n"
                        f"脚本保留在 {script_path} 供排查")
    log_fn(f"best.rknn: {out_rknn}")
    return out_rknn


# ---------------- 阶段 5：部署 M5 ----------------
def stage_deploy(cfg: Config, rknn: Path, classes: list, log_fn=_log) -> dict:
    _stage("5/5 部署 M5")
    from m5_deploy import deploy_to_m5
    return deploy_to_m5(cfg, rknn, classes, log_fn)


# ---------------- 全流程 ----------------
def run_pipeline(cfg: Config, log_fn=_log, deploy: bool | None = None,
                 cancel_evt=None) -> dict:
    """执行五阶段。返回 {classes, best_pt, best_onnx, best_rknn, deploy}。"""
    if cfg.out_root is None:
        cfg.out_root = str(PROJECT)
    if deploy is not None:
        cfg.deploy = deploy
    t0 = time.time()

    info = stage_dataset(cfg)
    best_pt = stage_train(cfg, info["data_yaml"], log_fn)
    best_onnx = stage_export(best_pt, log_fn)
    if cfg.skip_convert:
        log_fn("\n[跳过] 4/5 RKNN 转换 (skip_convert)")
        best_rknn = None
    else:
        best_rknn = stage_convert(best_onnx, cfg, log_fn)

    deploy_result = {"deployed": False, "reason": "未请求部署"}
    if cfg.deploy:
        if best_rknn is None:
            deploy_result = {"deployed": False,
                             "reason": "已跳过 RKNN 转换，无法部署"}
        else:
            deploy_result = stage_deploy(cfg, best_rknn, info["classes"],
                                         log_fn)

    log_fn(f"\n{'='*50}\n完成！用时 {time.time()-t0:.0f}s")
    log_fn(f"模型: {best_rknn or best_onnx}  (类别: {info['classes']})")
    return {
        "classes": info["classes"], "best_pt": str(best_pt),
        "best_onnx": str(best_onnx),
        "best_rknn": str(best_rknn) if best_rknn else None,
        "deploy": deploy_result,
    }


def main():
    ap = argparse.ArgumentParser(description="视觉素材 → NPU 模型一键训练")
    ap.add_argument("--data", required=True, help="LabelMe 素材根目录")
    ap.add_argument("--name", required=True, help="模型名 → runs/{name}/")
    ap.add_argument("--classes", default="", help="逗号分隔类名；留空自动发现")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--deploy", action="store_true", help="部署到 M5")
    ap.add_argument("--skip-convert", action="store_true",
                    help="只训练到 ONNX，跳过 RKNN 转换")
    args = ap.parse_args()

    cfg = Config(
        src=args.data, model_name=args.name,
        epochs=args.epochs, batch=args.batch,
        classes=[c for c in args.classes.split(",") if c],
        deploy=args.deploy,
        skip_convert=args.skip_convert,
    )
    try:
        result = run_pipeline(cfg, _log, deploy=args.deploy)
        if not result["deploy"]["deployed"]:
            print(f"\n[提示] 部署未执行: {result['deploy'].get('reason','')}。"
                  f"模型在 {result['best_rknn'] or result['best_onnx']}")
    except KeyboardInterrupt:
        print("\n[中断] 已保留已生成产物（best.pt 等），可重跑续传")
        sys.exit(1)
    except StageError as e:
        print(f"\n[失败] {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
