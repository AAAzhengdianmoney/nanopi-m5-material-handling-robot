import os
os.environ["YOLO_OFFLINE"] = "1"
from ultralytics import YOLO
m = YOLO("/mnt/d/Projects/nano-pi5-vision/yolov8n.pt")
m.train(
    data="/mnt/d/Projects/nano-pi5-vision/yolo_dataset/data.yaml",
    epochs=60, imgsz=640, device=0,
    project="/mnt/d/Projects/nano-pi5-vision/runs_wsl",
    name="npu_color", batch=16, workers=4,
    verbose=True,
)
print("训练完成")
