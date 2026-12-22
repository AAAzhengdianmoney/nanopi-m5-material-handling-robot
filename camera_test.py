import cv2, time

# IMPORTANT: the sensor is on CSI1 port, routes to video-camera1 (NOT camera0!)
# camera0 = rkisp-vir0 (no sensor connected)
# camera1 = rkisp-vir1 (IMX415 sensor on CSI1)

DEVICE = "/dev/video-camera1"

def init_camera(width=1920, height=1080, fps=30):
    """Open camera via GStreamer pipeline (required for Rockchip ISP)"""
    pipeline = (
        f"v4l2src device={DEVICE} ! "
        f"video/x-raw,format=NV12,width={width},height={height},framerate={fps}/1 ! "
        f"videoconvert ! appsink"
    )
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {DEVICE}")
    return cap

def capture_frame(cap):
    ret, frame = cap.read()
    if not ret:
        return None
    return frame  # BGR format

if __name__ == "__main__":
    cap = init_camera()
    print(f"Camera opened: {DEVICE}")

    # Warm up
    for _ in range(10):
        cap.read()

    t0 = time.time()
    frame = capture_frame(cap)
    dt = time.time() - t0

    if frame is not None:
        h, w = frame.shape[:2]
        print(f"Frame: {w}x{h}, mean={frame.mean():.1f}, latency={dt*1000:.0f}ms")
        cv2.imwrite("/tmp/test_frame.jpg", frame)
        print("Saved to /tmp/test_frame.jpg")

    cap.release()
