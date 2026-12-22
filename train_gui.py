#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉素材 → NPU 模型 一键训练接口 (Tkinter GUI)。

选素材目录 → 填类名 → 选模型名 → 点"开始训练"。
后台线程跑 train_npu.run_pipeline，日志滚动显示，进度条按 5 阶段推进。
"""
import os
import sys
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

# 确保能 import 同目录模块
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from train_npu import Config, StageError, run_pipeline  # noqa: E402

STAGES = ["1 数据转换", "2 GPU训练", "3 导出ONNX", "4 RKNN转换", "5 部署M5"]
CANCEL_EVT = threading.Event()


class TrainApp:
    def __init__(self, root):
        self.root = root
        root.title("视觉素材 → NPU 模型 一键训练")
        root.geometry("720x560")
        root.minsize(640, 480)

        frm = ttk.Frame(root, padding=10)
        frm.pack(fill=tk.BOTH, expand=True)

        # ---- 输入区 ----
        r0 = ttk.Frame(frm)
        r0.pack(fill=tk.X, pady=2)
        ttk.Label(r0, text="素材目录:").pack(side=tk.LEFT)
        self.src_var = tk.StringVar()
        ttk.Entry(r0, textvariable=self.src_var, width=40).pack(side=tk.LEFT, padx=4)
        ttk.Button(r0, text="浏览…", command=self._pick_src).pack(side=tk.LEFT)

        r1 = ttk.Frame(frm)
        r1.pack(fill=tk.X, pady=2)
        ttk.Label(r1, text="类名:").pack(side=tk.LEFT)
        self.classes_var = tk.StringVar()
        ttk.Entry(r1, textvariable=self.classes_var, width=40).pack(side=tk.LEFT, padx=4)
        ttk.Label(r1, text="(逗号分隔，留空自动按子目录)").pack(side=tk.LEFT)

        r2 = ttk.Frame(frm)
        r2.pack(fill=tk.X, pady=2)
        ttk.Label(r2, text="模型名:").pack(side=tk.LEFT)
        self.name_var = tk.StringVar()
        ttk.Entry(r2, textvariable=self.name_var, width=20).pack(side=tk.LEFT, padx=4)
        ttk.Label(r2, text="epochs:").pack(side=tk.LEFT, padx=(16, 0))
        self.epochs_var = tk.IntVar(value=60)
        ttk.Spinbox(r2, from_=10, to=300, textvariable=self.epochs_var, width=6).pack(side=tk.LEFT)
        ttk.Label(r2, text="batch:").pack(side=tk.LEFT, padx=(8, 0))
        self.batch_var = tk.IntVar(value=8)
        ttk.Spinbox(r2, from_=2, to=32, textvariable=self.batch_var, width=6).pack(side=tk.LEFT)

        r3 = ttk.Frame(frm)
        r3.pack(fill=tk.X, pady=2)
        self.deploy_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(r3, text="训练完成后部署到 M5", variable=self.deploy_var).pack(side=tk.LEFT)
        self.skip_conv_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(r3, text="跳过 RKNN 转换（只到 ONNX）",
                        variable=self.skip_conv_var).pack(side=tk.LEFT, padx=12)

        # ---- 进度 ----
        self.prog = ttk.Progressbar(frm, mode="determinate", maximum=100)
        self.prog.pack(fill=tk.X, pady=6)
        self.stage_lbl = tk.Label(frm, text="就绪", anchor="w", fg="#333")
        self.stage_lbl.pack(fill=tk.X)

        # ---- 日志 ----
        log_frm = ttk.LabelFrame(frm, text="日志", padding=4)
        log_frm.pack(fill=tk.BOTH, expand=True)
        self.txt = tk.Text(log_frm, height=14, state="disabled",
                           font=("Consolas", 9), wrap="word")
        sb = ttk.Scrollbar(log_frm, command=self.txt.yview)
        self.txt.configure(yscrollcommand=sb.set)
        self.txt.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        # ---- 按钮 ----
        btns = ttk.Frame(frm)
        btns.pack(fill=tk.X, pady=6)
        self.start_btn = ttk.Button(btns, text="开始训练", command=self.start)
        self.start_btn.pack(side=tk.LEFT)
        self.stop_btn = ttk.Button(btns, text="停止", command=self.stop,
                                   state="disabled")
        self.stop_btn.pack(side=tk.LEFT, padx=8)

    # ---- 交互 ----
    def _pick_src(self):
        d = filedialog.askdirectory(title="选择 LabelMe 素材目录")
        if d:
            self.src_var.set(d)
            # 自动填类名（子目录）
            try:
                from dataset_builder import discover_classes
                cls = discover_classes(d)
                if cls:
                    self.classes_var.set(",".join(cls))
            except Exception:
                pass

    def _log(self, msg):
        self.root.after(0, lambda: (self.txt.configure(state="normal"),
                                    self.txt.insert(tk.END, msg + "\n"),
                                    self.txt.see(tk.END),
                                    self.txt.configure(state="disabled")))

    def _stage_cb(self, stage_name):
        self.root.after(0, lambda: self.stage_lbl.configure(text=stage_name))

    def start(self):
        src = self.src_var.get().strip()
        name = self.name_var.get().strip()
        if not src or not os.path.isdir(src):
            messagebox.showerror("错误", "请选择有效的素材目录")
            return
        if not name:
            messagebox.showerror("错误", "请填模型名")
            return
        classes = [c.strip() for c in self.classes_var.get().split(",") if c.strip()]
        cfg = Config(
            src=src, model_name=name, epochs=self.epochs_var.get(),
            batch=self.batch_var.get(), classes=classes,
            deploy=self.deploy_var.get() and not self.skip_conv_var.get(),
        )
        CANCEL_EVT.clear()
        self.start_btn.configure(state="disabled")
        self.stop_btn.configure(state="normal")
        self.prog.configure(value=0)
        self._log(f"开始: 素材={src} 类名={classes or '自动'} 模型={name}")

        def worker():
            try:
                result = run_pipeline(cfg, log_fn=self._log, cancel_evt=CANCEL_EVT)
                self._log("\n===== 全部完成 =====")
                if not result["deploy"]["deployed"]:
                    self._log(f"部署未执行: {result['deploy'].get('reason','')}")
                self._log(f"模型: {result['best_rknn']}")
                self.root.after(0, lambda: (self.prog.configure(value=100),
                                            messagebox.showinfo("完成",
                                                f"训练完成！模型在:\n{result['best_rknn']}")))
            except StageError as e:
                self._log(f"\n[失败] {e}")
                self.root.after(0, lambda: messagebox.showerror("失败", str(e)))
            except Exception as e:
                self._log(f"\n[异常] {type(e).__name__}: {e}")
                self.root.after(0, lambda: messagebox.showerror("异常", str(e)))
            finally:
                self.root.after(0, lambda: (self.start_btn.configure(state="normal"),
                                            self.stop_btn.configure(state="disabled")))

        threading.Thread(target=worker, daemon=True).start()

    def stop(self):
        CANCEL_EVT.set()
        self._log("\n[停止] 请求中止，当前阶段结束后退出")
        self.stop_btn.configure(state="disabled")


def main():
    root = tk.Tk()
    TrainApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
