# -*- coding: utf-8 -*-
"""视觉规范（风格 C · 深色赛博）。

设计文档第 6.1 节的 Token 在这里集中定义，界面代码不写死颜色。
"""
from __future__ import annotations

COLORS = {
    "bg": "#0d0f14",          # 窗口底色
    "panel": "#11141b",       # 面板/侧栏
    "panel2": "#1a1e27",      # 控件底色
    "border": "#262a35",      # 分隔线/描边
    "accent": "#ff8a00",      # 主操作（橙）
    "accent2": "#00e5ff",     # 状态/高亮（青）
    "text": "#e5e7eb",
    "text_dim": "#8b93a7",
    "ok": "#22c55e",
    "warn": "#fbbf24",
    "err": "#ef4444",
}

FONT_UI = '"Microsoft YaHei UI", "Segoe UI", sans-serif'
FONT_MONO = 'Consolas, "Cascadia Mono", monospace'

_C = COLORS


def stylesheet() -> str:
    """全局 QSS。"""
    return f"""
    QMainWindow, QWidget {{
        background: {_C['bg']};
        color: {_C['text']};
        font-family: {FONT_UI};
        font-size: 10pt;
    }}
    QFrame#TopBar {{
        background: {_C['panel']};
        border-bottom: 1px solid {_C['border']};
    }}
    QLabel#Dim {{ color: {_C['text_dim']}; }}
    QLabel#Status {{ color: {_C['text_dim']}; font-weight: 600; }}

    QPushButton {{
        background: {_C['panel2']};
        color: {_C['text']};
        border: 1px solid {_C['border']};
        border-radius: 6px;
        padding: 6px 14px;
    }}
    QPushButton:hover {{ border-color: {_C['accent']}; }}
    QPushButton:pressed {{ background: #222734; }}
    QPushButton:disabled {{ color: #5f6b80; border-color: #1d212b; }}
    QPushButton#Primary {{
        background: {_C['accent']};
        color: #111318;
        border: none;
        font-weight: 600;
    }}
    QPushButton#Primary:hover {{ background: #ffa033; }}

    QComboBox {{
        background: {_C['panel2']};
        border: 1px solid {_C['border']};
        border-radius: 6px;
        padding: 5px 10px;
        min-width: 140px;
    }}
    QComboBox::drop-down {{ border: none; width: 20px; }}
    QComboBox QAbstractItemView {{
        background: {_C['panel']};
        border: 1px solid {_C['border']};
        selection-background-color: #2a3040;
    }}

    QGroupBox {{
        border: 1px solid {_C['border']};
        border-radius: 8px;
        margin-top: 10px;
        padding: 8px 6px 6px 6px;
        font-weight: 600;
    }}
    QGroupBox::title {{
        subcontrol-origin: margin;
        left: 10px;
        padding: 0 4px;
        color: {_C['text_dim']};
    }}
    QCheckBox {{ spacing: 6px; }}
    QLineEdit {{
        background: {_C['panel2']};
        border: 1px solid {_C['border']};
        border-radius: 6px;
        padding: 4px 8px;
        color: {_C['text']};
    }}
    QLineEdit:focus {{ border-color: {_C['accent2']}; }}
    QSpinBox {{
        background: {_C['panel2']};
        border: 1px solid {_C['border']};
        border-radius: 6px;
        padding: 4px 8px;
        color: {_C['text']};
    }}
    QProgressBar {{
        background: {_C['panel2']};
        border: 1px solid {_C['border']};
        border-radius: 6px;
        height: 16px;
        text-align: center;
        color: {_C['text']};
    }}
    QProgressBar::chunk {{
        background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                    stop:0 {_C['accent2']}, stop:1 {_C['accent']});
        border-radius: 5px;
    }}

    QTabWidget::pane {{
        border: 1px solid {_C['border']};
        border-radius: 8px;
        top: -1px;
    }}
    QTabBar::tab {{
        background: transparent;
        color: {_C['text_dim']};
        padding: 7px 16px;
        border: none;
    }}
    QTabBar::tab:selected {{ color: {_C['accent2']}; border-bottom: 2px solid {_C['accent2']}; }}
    QTabBar::tab:hover {{ color: {_C['text']}; }}

    QSlider::groove:horizontal {{
        height: 3px;
        background: {_C['border']};
        border-radius: 2px;
    }}
    QSlider::sub-page:horizontal {{
        background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                    stop:0 {_C['accent2']}, stop:1 {_C['accent']});
        border-radius: 2px;
    }}
    QSlider::handle:horizontal {{
        width: 12px; height: 12px; margin: -5px 0;
        border-radius: 6px; background: #ffffff;
    }}

    QPlainTextEdit#Log {{
        background: #0a0c10;
        color: {_C['text_dim']};
        border: 1px solid {_C['border']};
        border-radius: 6px;
        font-family: {FONT_MONO};
        font-size: 9pt;
        padding: 6px;
    }}
    QLabel#VideoArea {{
        background: #0a0c10;
        border: 1px solid {_C['border']};
        border-radius: 8px;
        color: {_C['text_dim']};
    }}
    """
