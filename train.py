"""
YOLOv8 训练管线 — 同心圆 + 色块检测
用法:
  python train.py --data ./data/dataset.yaml --epochs 100
"""
import argparse
from pathlib import Path
from ultralytics import YOLO
from config import YOLO as cfg


def create_dataset_yaml(data_dir: str):
    """根据 X-AnyLabeling 标注生成 YOLO dataset.yaml"""
    data_path = Path(data_dir)
    yaml_path = data_path / "dataset.yaml"

    if yaml_path.exists():
        return str(yaml_path)

    names = {v: k for k, v in cfg["classes"].items()}

    yaml_content = f"""# Auto-generated dataset config
path: {data_path.absolute().as_posix()}
train: images/train
val: images/val
nc: {len(cfg['classes'])}
names: {names}
"""
    yaml_path.write_text(yaml_content)
    print(f"[INFO] Created {yaml_path}")
    return str(yaml_path)


def train(data: str, epochs: int = None, model_name: str = None,
          resume: str = None):
    epochs = epochs or cfg["epochs"]
    model_name = model_name or cfg["model"]

    # 数据路径
    data_yaml = create_dataset_yaml(data)

    # 加载模型
    if resume:
        model = YOLO(resume)
        print(f"[INFO] Resuming from {resume}")
    else:
        model = YOLO(model_name)
        print(f"[INFO] Starting from {model_name}")

    # 训练
    results = model.train(
        data=data_yaml,
        epochs=epochs,
        imgsz=cfg["image_size"],
        batch=cfg["batch_size"],
        device=cfg["device"],
        workers=cfg["workers"],
        # 数据增强
        hsv_h=0.015,
        hsv_s=0.7,
        hsv_v=0.4,
        degrees=10.0,
        translate=0.1,
        scale=0.5,
        fliplr=0.5,
        # 优化
        optimizer="AdamW",
        lr0=0.001,
        lrf=0.01,
        momentum=0.937,
        weight_decay=0.0005,
        warmup_epochs=3,
        # 早停
        patience=20,
        # 保存
        save=True,
        save_period=10,
        project="models",
        name="circle_block_detect",
    )

    # 验证
    metrics = model.val()
    print(f"\n[RESULT] mAP50: {metrics.box.map50:.4f}")
    print(f"[RESULT] mAP50-95: {metrics.box.map:.4f}")

    return model, results


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", required=True, help="Dataset directory")
    parser.add_argument("--epochs", type=int, default=cfg["epochs"])
    parser.add_argument("--model", default=cfg["model"])
    parser.add_argument("--resume", default=None, help="Resume from checkpoint")
    args = parser.parse_args()

    model, results = train(args.data, args.epochs, args.model, args.resume)
