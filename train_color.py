from ultralytics import YOLO
import os
os.environ["YOLO_OFFLINE"] = "1"  # 离线模式，避免联网
m = YOLO("yolov8n.pt")
results = m.train(data="yolo_dataset/data.yaml", epochs=60, imgsz=640, device=0,
        project="runs", name="npu_color3", batch=16, workers=0, verbose=True)
print("训练完成")
