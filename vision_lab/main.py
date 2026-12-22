# -*- coding: utf-8 -*-
"""VisionLab 入口。运行：python -m vision_lab（需 Python 3.12 环境）。"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PySide6.QtWidgets import QApplication  # noqa: E402

from vision_lab.theme import stylesheet  # noqa: E402
from vision_lab.ui.main_window import MainWindow  # noqa: E402


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("VisionLab")
    app.setStyleSheet(stylesheet())
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
