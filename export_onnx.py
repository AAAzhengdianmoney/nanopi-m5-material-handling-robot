"""
模型导出：PyTorch → ONNX
用法:
  python export_onnx.py --weights models/circle_block_detect/weights/best.pt
"""
import argparse
from pathlib import Path
from ultralytics import YOLO


def export_to_onnx(weights: str, imgsz: int = 640, half: bool = False,
                   simplify: bool = True, opset: int = 12):
    """
    导出 YOLO 模型到 ONNX
    opset=12 兼容 RKNN 转换
    """
    model = YOLO(weights)
    out_dir = Path("export")
    out_dir.mkdir(exist_ok=True)

    # ONNX 导出
    onnx_path = model.export(
        format="onnx",
        imgsz=imgsz,
        half=half,           # FP16（推荐用于 NPU）
        simplify=simplify,   # 简化图结构
        opset=optset,
        dynamic=False,       # RKNN 需要静态尺寸
    )

    print(f"[OK] ONNX exported: {onnx_path}")

    # 同时导出 NCNN 格式（备选）
    try:
        ncnn_path = model.export(format="ncnn", imgsz=imgsz)
        print(f"[OK] NCNN exported: {ncnn_path}")
    except Exception as e:
        print(f"[WARN] NCNN export failed: {e}")

    return str(onnx_path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", required=True)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--half", action="store_true",
                        help="FP16 export (for NPU)")
    parser.add_argument("--no-simplify", action="store_true")
    parser.add_argument("--opset", type=int, default=12)
    args = parser.parse_args()

    export_to_onnx(args.weights, args.imgsz, args.half,
                   not args.no_simplify, args.opset)
