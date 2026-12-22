import torch
# 禁用 cuDNN autotune（Blackwell 崩溃常见原因）
torch.backends.cudnn.benchmark = False
torch.backends.cudnn.enabled = True
torch.backends.cuda.matmul.allow_tf32 = False
from ultralytics import YOLO
m = YOLO("yolov8n.pt")
m.train(data="yolo_dataset/data.yaml", epochs=60, imgsz=640, device=0,
        project="runs", name="gpu_fix", batch=8, workers=0,
        verbose=True, amp=False, cache="ram")
