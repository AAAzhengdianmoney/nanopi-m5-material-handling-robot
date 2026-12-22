import torch
# 完全禁用 cuDNN，用原生 CUDA 卷积
torch.backends.cudnn.enabled = False
from ultralytics import YOLO
m = YOLO("yolov8n.pt")
m.train(data="yolo_dataset/data.yaml", epochs=60, imgsz=640, device=0,
        project="runs", name="gpu_nocudnn", batch=8, workers=0,
        verbose=True, amp=False)
