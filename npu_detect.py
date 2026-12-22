#!/usr/bin/env python3
"""M5 NPU YOLO 颜色检测 -> PyQt5 显示到 HDMI
用 rknn-toolkit-lite2 跑 best.rknn (YOLOv8, 2类: red/blue)
"""
import cv2, numpy as np, threading, time, sys, os
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import QApplication, QLabel, QWidget, QVBoxLayout

MODEL = "/home/pi/vision/npu/best.rknn"
DEV = "/dev/video-camera1"
W, H = 640, 480        # 显示分辨率
INF_W, INF_H = 640, 640 # 推理分辨率
CONF_THRES = 0.5
NMS_THRES = 0.45
CLASSES = ["red", "blue"]
COLORS = {"red": (0, 0, 255), "blue": (255, 0, 0)}

try:
    from rknnlite.api import RKNNLite
except ImportError:
    print("需要 rknn-toolkit-lite2, 用: /home/pi/npu_env/bin/pip install rknn-toolkit-lite2==2.3.2")
    sys.exit(1)

# ---------------- NPU 初始化 ----------------
def load_rknn():
    rknn = RKNNLite()
    if rknn.load_rknn(MODEL) != 0:
        print("加载模型失败"); sys.exit(1)
    if rknn.init_runtime(core_mask=RKNNLite.NPU_CORE_0) != 0:
        print("初始化 runtime 失败"); sys.exit(1)
    return rknn

# ---------------- YOLOv8 后处理 ----------------
def xywh2xyxy(x):
    y = np.copy(x)
    y[..., 0] = x[..., 0] - x[..., 2] / 2
    y[..., 1] = x[..., 1] - x[..., 3] / 2
    y[..., 2] = x[..., 0] + x[..., 2] / 2
    y[..., 3] = x[..., 1] + x[..., 3] / 2
    return y

def nms(boxes, scores, iou_thres):
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        w = np.maximum(0, xx2 - xx1); h = np.maximum(0, yy2 - yy1)
        inter = w * h
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-6)
        order = order[np.where(iou <= iou_thres)[0] + 1]
    return keep

def postprocess(output, conf_thres=0.35, iou_thres=0.45):
    """YOLOv8 输出 [1, 6, 8400] -> [(class_id, conf, x1,y1,x2,y2)] 像素坐标
    RKNN 输出: box 通道为 0-640 像素坐标, 分类通道已 sigmoid (0-1)"""
    pred = np.transpose(output[0][0], (1, 0))  # (8400, 6)
    boxes, scores, class_ids = [], [], []
    for i in range(pred.shape[0]):
        row = pred[i]
        class_scores = row[4:]
        cls = np.argmax(class_scores)
        score = float(class_scores[cls])
        if score < conf_thres:
            continue
        xc, yc, w, h = row[0], row[1], row[2], row[3]
        boxes.append([xc - w/2, yc - h/2, xc + w/2, yc + h/2])
        scores.append(score)
        class_ids.append(cls)
    if not boxes:
        return []
    boxes = np.array(boxes)
    scores = np.array(scores)
    class_ids = np.array(class_ids)
    keep = nms(boxes, scores, iou_thres)
    return [(CLASSES[class_ids[i]], scores[i], boxes[i]) for i in keep]

def letterbox(img, new_shape=(640, 640), color=(114, 114, 114)):
    shape = img.shape[:2]
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
    dw, dh = dw // 2, dh // 2
    img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = dh, dh
    left, right = dw, dw
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, r, (dw, dh)

# ---------------- 摄像头 + 推理线程 ----------------
class CamThread(threading.Thread):
    def __init__(self, rknn):
        super().__init__(daemon=True)
        self.rknn = rknn
        self.frame = np.zeros((H, W, 3), np.uint8)
        self.lock = threading.Lock(); self.stop = False
        self.fps = 0; self.fc = 0; self.t0 = time.time()
        self.infer_time = 0
    def run(self):
        # 用 V4L2 直连 (npu_env 的 OpenCV 无 GStreamer 支持, 但 V4L2 可用)
        cap = cv2.VideoCapture(DEV, cv2.CAP_V4L2)
        if not cap.isOpened(): print("CAM FAIL"); return
        while not self.stop:
            ret, fr = cap.read()
            if not ret: continue
            self.fc += 1
            if self.fc % 10 == 0:
                self.fps = 10/(time.time()-self.t0); self.t0 = time.time()
            # 推理
            t_infer = time.time()
            img, ratio, (dw, dh) = letterbox(fr, (INF_W, INF_H))
            img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            outputs = self.rknn.inference(inputs=[img_rgb[None, ...]], data_format="nhwc")
            dets = postprocess(outputs, CONF_THRES, NMS_THRES)
            self.infer_time = time.time() - t_infer
            # 画框（还原坐标）
            vis = fr.copy()
            for cls, conf, box in dets:
                x1, y1, x2, y2 = box
                # 去掉 letterbox 偏移并还原
                x1 = (x1 - dw) / ratio; y1 = (y1 - dh) / ratio
                x2 = (x2 - dw) / ratio; y2 = (y2 - dh) / ratio
                x1, y1, x2, y2 = map(int, (x1, y1, x2, y2))
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(W, x2), min(H, y2)
                cl = COLORS.get(cls, (0, 255, 0))
                cv2.rectangle(vis, (x1, y1), (x2, y2), cl, 3)
                label = f"{cls} {conf:.2f}"
                cv2.putText(vis, label, (x1, y1-8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, cl, 2)
            cv2.putText(vis, f"NPU {int(self.fps)}fps infer {self.infer_time*1000:.0f}ms",
                        (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            with self.lock: self.frame = vis
        cap.release()
    def get(self):
        with self.lock: return self.frame.copy(), self.fps

class App(QWidget):
    def __init__(self, rknn):
        super().__init__()
        self.setWindowTitle("M5 NPU YOLO Detect")
        self.label = QLabel()
        lay = QVBoxLayout(self); lay.addWidget(self.label)
        self.cam = CamThread(rknn); self.cam.start()
        self.timer = QTimer(); self.timer.timeout.connect(self.upd); self.timer.start(33)
        self.grabKeyboard()
    def upd(self):
        fr, fps = self.cam.get()
        img = QImage(fr.data, fr.shape[1], fr.shape[0], fr.strides[0], QImage.Format.Format_BGR888).copy()
        self.label.setPixmap(QPixmap.fromImage(img))
    def keyPressEvent(self, e):
        if e.key() == Qt.Key_Q: self.close()
    def closeEvent(self, e): self.cam.stop=True; self.timer.stop(); e.accept()

def main():
    rknn = load_rknn()
    app = QApplication(sys.argv)
    app.setOverrideCursor(Qt.BlankCursor)
    win = App(rknn); win.showFullScreen()
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()
