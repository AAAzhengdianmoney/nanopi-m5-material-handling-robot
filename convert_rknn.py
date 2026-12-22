"""
ONNX → RKNN 模型转换（用于 RK3576 NPU）
需要在安装了 RKNN-Toolkit2 的 Python 3.10 环境中运行

安装 RKNN-Toolkit2（Python 3.10 venv）:
  git clone https://github.com/airockchip/rknn-toolkit2
  cd rknn-toolkit2
  pip install -r packages/requirements_cp310-<version>.txt
  pip install packages/rknn_toolkit2-<version>-cp310-cp310-linux_x86_64.whl

用法:
  python convert_rknn.py --onnx export/circle_block_detect.onnx --target rk3576
"""
import argparse
from pathlib import Path


def create_convert_script():
    """生成可在 RKNN 环境中独立运行的转换脚本"""
    return '''
import sys
from rknn.api import RKNN

ONNX_PATH = "{onnx}"
RKNN_PATH = "{rknn}"
TARGET = "{target}"
DATASET = "{dataset}"  # 量化校准数据集目录

rknn = RKNN(verbose=True)

# Step 1: 配置
print("[1/5] Config...")
rknn.config(
    mean_values=[[0, 0, 0]],
    std_values=[[255, 255, 255]],
    target_platform=TARGET,
    quantized_dtype="w8a8",          # INT8 量化
    optimization_level=3,
    # RK3576 支持混合精度
    quantized_algorithm="normal",
)

# Step 2: 加载 ONNX
print("[2/5] Loading ONNX...")
ret = rknn.load_onnx(model=ONNX_PATH)
if ret != 0:
    print("Failed to load ONNX")
    sys.exit(1)

# Step 3: 构建 RKNN（INT8 量化）
print("[3/5] Building RKNN...")
ret = rknn.build(
    do_quantization=True,
    dataset=DATASET,
    # 混合量化：前几层用 FP16 保精度
    # quantized_dtype="mixed",
)
if ret != 0:
    print("Build failed, trying FP16 fallback...")
    ret = rknn.build(do_quantization=False)
    if ret != 0:
        print("Build FP16 also failed")
        sys.exit(1)

# Step 4: 精度分析
print("[4/5] Accuracy analysis...")
ret = rknn.accuracy_analysis(
    inputs=["{dataset}/calib_0.jpg"],
    target=TARGET,
)
if ret is not None:
    print(f"Cosine similarity: {ret}")

# Step 5: 导出
print("[5/5] Exporting...")
ret = rknn.export_rknn(RKNN_PATH)
print(f"[OK] RKNN model saved to {RKNN_PATH}")

# 性能评估
print("\\n[Perf] Evaluating on RK3576 NPU...")
perf = rknn.eval_perf(inputs=["{dataset}/calib_0.jpg"])
if perf:
    print(f"  Inference time: {perf.get('total_time', 'N/A')} ms")

rknn.release()
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--onnx", required=True, help="ONNX model path")
    parser.add_argument("--target", default="rk3576")
    parser.add_argument("--dataset", default="data/calibration",
                        help="Calibration images for INT8 quantization")
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    onnx = Path(args.onnx)
    rknn_out = args.output or str(onnx.with_suffix(".rknn"))

    script = create_convert_script().format(
        onnx=onnx.absolute().as_posix(),
        rknn=Path(rknn_out).absolute().as_posix(),
        target=args.target,
        dataset=Path(args.dataset).absolute().as_posix(),
    )

    script_path = onnx.parent / "run_convert.py"
    script_path.write_text(script)
    print(f"[OK] Conversion script: {script_path}")
    print(f"\nRun in RKNN environment:")
    print(f"  python {script_path}")


if __name__ == "__main__":
    main()
