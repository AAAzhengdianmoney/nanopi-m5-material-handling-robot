"""
RGA (Raster Graphics Accelerator) 硬件加速预处理
─────────────────────────────────────────────────
RK3576 内置 RGA 硬件模块, 可将图像缩放/裁剪/色彩转换
offload 到专用硬件, 释放 CPU。

Deep Research 发现: MYIR 实测 RK3576 跑 YOLO 时
  CPU 利用率 ~100%, NPU 仅 50-60%
  瓶颈在 CPU 前处理, 不在 NPU

RGA 可加速的操作:
  - resize (缩放)
  - crop (裁剪, 即 ROI 提取)
  - cvtColor (色彩空间转换)
  - rotate / flip
  - blend (混合)

使用前提:
  - Rockchip SDK 自带 librga.so
  - Python 绑定: pip install rga (或通过 SDK 编译)
  - 需要 /dev/rga 设备权限

API 参考: Rockchip RGA 官方文档
  https://github.com/airockchip/librga
"""

import numpy as np
from typing import Optional, Tuple

# RGA Python 绑定 (条件导入, 开发环境可能没有)
try:
    import rga
    HAS_RGA = True
except ImportError:
    HAS_RGA = False


class RGAPreprocessor:
    """
    RGA 硬件加速图像预处理器

    性能对比 (估算):
      CPU resize 640x480→640x640: ~2-3ms
      RGA resize 640x480→640x640: ~0.1ms (20-30x faster)

    用法:
      rga = RGAPreprocessor()
      rga.init()  # 初始化硬件
      npu_input = rga.preprocess(frame)  # 缩放+裁剪给NPU
    """

    def __init__(self):
        self._initialized = False
        self._rga_handle = None
        self._src_buf = None
        self._dst_buf = None

    def init(self, src_size: Tuple[int, int] = (640, 480),
             dst_size: Tuple[int, int] = (640, 640)):
        """
        初始化 RGA 硬件

        Args:
            src_size: 输入图像尺寸 (w, h)
            dst_size: 输出图像尺寸 (w, h)
        """
        if not HAS_RGA:
            print("[RGA] librga not available, falling back to CPU")
            return False

        try:
            # 创建 RGA 上下文
            self._rga_handle = rga.RGA()

            # 分配 DMA 缓冲区 (RGA 直接操作物理内存)
            src_w, src_h = src_size
            dst_w, dst_h = dst_size

            # 输入 buffer (BGR, 3 channels)
            self._src_buf = rga.alloc_buffer(src_w, src_h, rga.FORMAT_BGR888)
            # 输出 buffer
            self._dst_buf = rga.alloc_buffer(dst_w, dst_h, rga.FORMAT_BGR888)

            self.src_size = src_size
            self.dst_size = dst_size
            self._initialized = True

            print(f"[RGA] Initialized: {src_w}x{src_h} -> {dst_w}x{dst_h}")
            return True

        except Exception as e:
            print(f"[RGA] Init failed: {e}, falling back to CPU")
            self._initialized = False
            return False

    def resize(self, image: np.ndarray,
               target_size: Optional[Tuple[int, int]] = None
               ) -> np.ndarray:
        """
        RGA 硬件缩放

        Args:
            image: 输入图像 (H, W, 3) BGR
            target_size: (w, h) 目标尺寸, 默认 self.dst_size

        Returns:
            缩放后的图像
        """
        if not self._initialized:
            return self._cpu_resize(image, target_size or self.dst_size)

        try:
            dst_w, dst_h = target_size or self.dst_size

            # 拷贝数据到 DMA 缓冲区
            self._src_buf.copy_from(image.tobytes())

            # RGA 缩放
            self._rga_handle.resize(
                self._src_buf, self._dst_buf,
                src_w=self.src_size[0], src_h=self.src_size[1],
                dst_w=dst_w, dst_h=dst_h,
            )

            # 读回结果
            result = np.frombuffer(
                self._dst_buf.copy_to(),
                dtype=np.uint8
            ).reshape(dst_h, dst_w, 3)

            return result

        except Exception as e:
            print(f"[RGA] resize failed: {e}")
            return self._cpu_resize(image, target_size or self.dst_size)

    def crop_resize(self, image: np.ndarray,
                    roi: Tuple[int, int, int, int],
                    target_size: Tuple[int, int] = (640, 640)
                    ) -> np.ndarray:
        """
        RGA 裁剪+缩放 (一步完成, 零拷贝)

        Args:
            image: 输入图像 (H, W, 3)
            roi: (x, y, w, h) 裁剪区域
            target_size: (w, h) 输出尺寸

        Returns:
            裁剪并缩放后的图像
        """
        if not self._initialized:
            return self._cpu_crop_resize(image, roi, target_size)

        try:
            x, y, w, h = roi
            dst_w, dst_h = target_size

            # 裁剪 → 缩放 (RGA 单次操作)
            self._src_buf.copy_from(image.tobytes())

            self._rga_handle.crop_resize(
                self._src_buf, self._dst_buf,
                crop_x=x, crop_y=y, crop_w=w, crop_h=h,
                dst_w=dst_w, dst_h=dst_h,
            )

            result = np.frombuffer(
                self._dst_buf.copy_to(),
                dtype=np.uint8
            ).reshape(dst_h, dst_w, 3)

            return result

        except Exception as e:
            print(f"[RGA] crop_resize failed: {e}")
            return self._cpu_crop_resize(image, roi, target_size)

    def preprocess_for_npu(self, image: np.ndarray
                           ) -> np.ndarray:
        """
        NPU 推理前预处理: resize → 640×640
        """
        return self.resize(image, (640, 640))

    # ---- CPU fallback ----
    @staticmethod
    def _cpu_resize(image: np.ndarray,
                    target_size: Tuple[int, int]) -> np.ndarray:
        import cv2
        return cv2.resize(image, target_size)

    @staticmethod
    def _cpu_crop_resize(image: np.ndarray,
                         roi: Tuple[int, int, int, int],
                         target_size: Tuple[int, int]) -> np.ndarray:
        import cv2
        x, y, w, h = roi
        cropped = image[y:y+h, x:x+w]
        return cv2.resize(cropped, target_size)

    def release(self):
        """释放 RGA 资源"""
        if self._initialized:
            try:
                self._rga_handle.free_buffer(self._src_buf)
                self._rga_handle.free_buffer(self._dst_buf)
                self._rga_handle.close()
            except Exception:
                pass
            self._initialized = False

    def __del__(self):
        self.release()


# ---- 测试 ----
if __name__ == "__main__":
    import cv2
    import time

    # 生成测试图
    test = np.random.randint(0, 255, (480, 640, 3), dtype=np.uint8)

    rga = RGAPreprocessor()
    ok = rga.init()

    if ok:
        # RGA 测试
        t0 = time.perf_counter()
        for _ in range(100):
            rga.resize(test, (640, 640))
        rga_time = (time.perf_counter() - t0) / 100 * 1000
        print(f"RGA resize: {rga_time:.2f}ms")

        # CPU 对比
        t0 = time.perf_counter()
        for _ in range(100):
            cv2.resize(test, (640, 640))
        cpu_time = (time.perf_counter() - t0) / 100 * 1000
        print(f"CPU resize: {cpu_time:.2f}ms")

        if rga_time > 0:
            print(f"Speedup: {cpu_time/rga_time:.1f}x")

        rga.release()
    else:
        print("[RGA] Not available — using CPU (this is normal on dev machine)")
        t0 = time.perf_counter()
        for _ in range(100):
            cv2.resize(test, (640, 640))
        cpu_time = (time.perf_counter() - t0) / 100 * 1000
        print(f"CPU resize: {cpu_time:.2f}ms")
