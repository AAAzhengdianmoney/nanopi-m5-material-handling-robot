from ultralytics import YOLO
m = YOLO("yolov8n.pt")
m.train(data="yolo_dataset/data.yaml", epochs=2, imgsz=640, device="cpu",
        project="runs", name="cpu_speed", batch=8, workers=0, verbose=False)
