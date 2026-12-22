import time, os
os.environ["YOLO_OFFLINE"] = "1"
from ultralytics import YOLO
t0 = time.time()
m = YOLO("yolov8n.pt")
m.train(data="yolo_dataset/data.yaml", epochs=60, imgsz=640, device="cpu",
        project="runs", name="cpu_final", batch=16, workers=4, verbose=True)
t1 = time.time()
print(f"\n=== 训练完成, 耗时 {(t1-t0)/60:.1f} 分钟 ===")
