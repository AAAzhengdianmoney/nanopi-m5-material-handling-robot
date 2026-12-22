#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""串口收发面板（供 grid_map.py 复用）。

对接 M5 的 UART3 (/dev/ttyS3, 115200-8N1)，与 H750 控制板通信。
提供：连接/断开、文本收发、收发日志、路径点发送、车体移动指令。

后端：优先用 pyserial；没有则用 Python 标准库 termios/os/select
（Linux 专用），这样 M5 无需安装任何额外包。
C 对端程序参考：H750 侧 UART3 固件（见 docs/M5_H750_UART_Protocol.md）
"""
import os
import select
import threading
import time

# Qt 兼容层：优先 PyQt5，无则 PySide6（npu_env 只有 PySide6）
try:
    from PyQt5 import QtCore, QtWidgets
    _qt_meta = QtCore.QMetaObject
except ImportError:
    from PySide6 import QtCore, QtWidgets
    _qt_meta = QtCore.QMetaObject
    # Qt6 差异：Signal/Slot 命名；invokeMethod 直接传值，Q_ARG 变普通函数
    QtCore.pyqtSignal = QtCore.Signal
    QtCore.pyqtSlot = QtCore.Slot

    def _q_arg(_t, v):
        return v
    QtCore.Q_ARG = _q_arg

try:
    import serial as _pyserial
    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False

if os.name == "posix":
    import fcntl
    import termios
    import tty as _tty
    HAS_TERMIOS = True
else:
    HAS_TERMIOS = False

HAS_BACKEND = HAS_PYSERIAL or HAS_TERMIOS

# 默认串口（M5 UART3 = /dev/ttyS3，接 H750），无 pyserial 时也允许 UI 存在
DEFAULT_PORT = "/dev/ttyS3"
DEFAULT_BAUD = 115200

# 波特率 → termios 常量
_BAUD_TABLE = {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
    460800: termios.B460800, 921600: termios.B921600,
} if HAS_TERMIOS else {}


class TermiosSerial:
    """基于标准库 termios/os/select 的串口后端（Linux 专用，无需 pyserial）。
    接口仿照 pyserial 的最小子集：is_open / open / close / read / write。"""

    def __init__(self, port, baudrate, timeout=0.2):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.fd = -1

    @property
    def is_open(self):
        return self.fd >= 0

    def open(self):
        if self.fd >= 0:
            return
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        # 保存原始 termios
        orig = termios.tcgetattr(fd)
        try:
            # 基于当前设置复制一份再改
            tty = termios.tcgetattr(fd)
            iflag, oflag, cflag, lflag, ispeed, ospeed, cc = tty
            # 8N1: 8 数据位、无校验、1 停止位
            cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE)
            cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
            # 禁用软件流控、回显、规范模式
            iflag &= ~(termios.IXON | termios.IXOFF | termios.IXANY |
                       termios.IGNBRK | termios.BRKINT | termios.PARMRK |
                       termios.ISTRIP | termios.INLCR | termios.IGNCR | termios.ICRNL)
            oflag &= ~termios.OPOST
            lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON |
                       termios.ISIG | termios.IEXTEN)
            # 非规范模式：读立即返回
            cc[termios.VMIN] = 0
            cc[termios.VTIME] = 1
            speed = _BAUD_TABLE.get(self.baudrate, termios.B115200)
            termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag,
                                                    speed, speed, cc])
        finally:
            self._orig = orig
        self.fd = fd

    def close(self):
        if self.fd >= 0:
            try:
                termios.tcsetattr(self.fd, termios.TCSANOW, self._orig)
            except Exception:
                pass
            os.close(self.fd)
            self.fd = -1

    def read(self, size=256):
        if self.fd < 0:
            return b""
        r, _, _ = select.select([self.fd], [], [], self.timeout)
        if not r:
            return b""
        return os.read(self.fd, size)

    def write(self, data):
        if self.fd < 0:
            raise OSError("serial port not open")
        if isinstance(data, str):
            data = data.encode("utf-8")
        written = 0
        while written < len(data):
            try:
                written += os.write(self.fd, data[written:])
            except BlockingIOError:
                time.sleep(0.01)
        return written


class SerialPanel(QtWidgets.QWidget):
    """串口收发面板。带连接状态、发送框、日志区、常用指令。"""

    # 自定义信号：收到一行数据（供外部对接，如解析到指令时）
    rx_line = QtCore.pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.ser = None
        self._rx_thread = None
        self._stop = False
        self._build_ui()

    # ---------------- UI ----------------
    def _build_ui(self):
        v = QtWidgets.QVBoxLayout(self)

        # 连接栏
        conn = QtWidgets.QHBoxLayout()
        conn.addWidget(QtWidgets.QLabel("串口:"))
        self.port_edit = QtWidgets.QLineEdit(DEFAULT_PORT)
        self.port_edit.setMinimumWidth(120)
        conn.addWidget(self.port_edit)

        conn.addWidget(QtWidgets.QLabel("波特率:"))
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.addItems(["9600", "19200", "38400", "57600",
                                  "115200", "230400", "460800", "921600"])
        self.baud_combo.setCurrentText(str(DEFAULT_BAUD))
        conn.addWidget(self.baud_combo)

        self.scan_btn = QtWidgets.QPushButton("扫描")
        self.scan_btn.setToolTip("扫描可用的串口设备（Windows COM / Linux ttyS）")
        self.scan_btn.clicked.connect(self._scan_ports)
        conn.addWidget(self.scan_btn)

        self.connect_btn = QtWidgets.QPushButton("连接")
        self.connect_btn.clicked.connect(self.toggle_connect)
        conn.addWidget(self.connect_btn)

        self.status_label = QtWidgets.QLabel("未连接")
        self.status_label.setStyleSheet("color:#999;")
        conn.addWidget(self.status_label)
        conn.addStretch(1)
        v.addLayout(conn)

        # 发送栏
        send = QtWidgets.QHBoxLayout()
        self.send_edit = QtWidgets.QLineEdit()
        self.send_edit.setPlaceholderText("输入要发送的指令，回车发送")
        self.send_edit.returnPressed.connect(self.send_text)
        send.addWidget(self.send_edit, 1)

        self.auto_enter = QtWidgets.QCheckBox("\\r\\n")
        self.auto_enter.setChecked(True)
        self.auto_enter.setToolTip("发送时自动追加 CR+LF")
        send.addWidget(self.auto_enter)

        self.send_btn = QtWidgets.QPushButton("发送")
        self.send_btn.clicked.connect(self.send_text)
        send.addWidget(self.send_btn)
        v.addLayout(send)

        # 常用指令（预设按钮，可按需改）
        presets = QtWidgets.QHBoxLayout()
        presets.addWidget(QtWidgets.QLabel("预设:"))
        for label, cmd in [
            ("心跳", "[heartbeat]"),
            ("开始", "START"),
            ("停止", "STOP"),
            ("复位", "RESET"),
        ]:
            b = QtWidgets.QPushButton(label)
            b.setToolTip(f"发送: {cmd}")
            b.clicked.connect(lambda _=False, c=cmd: self.send_raw(c))
            presets.addWidget(b)
        presets.addStretch(1)
        v.addLayout(presets)

        # 日志区
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        self.log.setStyleSheet(
            "font-family:monospace; font-size:12px; background:#111; color:#0f0;")
        v.addWidget(self.log, 1)

        # 底部按钮
        btns = QtWidgets.QHBoxLayout()
        self.clear_btn = QtWidgets.QPushButton("清空日志")
        self.clear_btn.clicked.connect(self.log.clear)
        btns.addWidget(self.clear_btn)
        self.export_btn = QtWidgets.QPushButton("导出日志")
        self.export_btn.clicked.connect(self.export_log)
        btns.addWidget(self.export_btn)
        btns.addStretch(1)
        v.addLayout(btns)

        if not HAS_BACKEND:
            self.status_label.setText("无串口后端 (需 pyserial 或 Linux termios)")
            self.connect_btn.setEnabled(False)

    # ---------------- 连接管理 ----------------
    def _scan_ports(self):
        ports = []
        if HAS_PYSERIAL:
            from serial.tools import list_ports
            ports = list(list_ports.comports())
        if HAS_TERMIOS:
            # Linux：扫描常见的 ttyS*/ttyUSB*/ttyAMA*
            import glob
            for pat in ("/dev/ttyS*", "/dev/ttyUSB*", "/dev/ttyAMA*",
                        "/dev/ttyACM*", "/dev/ttyTHS*"):
                ports += [__import__("types").SimpleNamespace(
                    device=p, description="") for p in glob.glob(pat)]
        if not ports:
            self._log("(扫描) 未发现串口设备")
            return
        for p in ports:
            self._log(f"(扫描) {p.device}  {getattr(p, 'description', '')}")
        if self.port_edit.text() in (DEFAULT_PORT, "") and ports:
            self.port_edit.setText(ports[0].device)

    def toggle_connect(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
        else:
            self.connect_serial()

    def connect_serial(self):
        if not HAS_BACKEND:
            self._log("错误: 无可用串口后端")
            return
        port = self.port_edit.text().strip()
        baud = int(self.baud_combo.currentText())
        try:
            if HAS_PYSERIAL:
                self.ser = _pyserial.Serial(
                    port, baud, timeout=0.2, write_timeout=0.5)
            else:
                self.ser = TermiosSerial(port, baud)
                self.ser.open()
        except Exception as ex:
            self._log(f"打开 {port} 失败: {ex}")
            self.ser = None
            return
        self._stop = False
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        self.connect_btn.setText("断开")
        self.status_label.setText(f"已连接 {port} @ {baud}")
        self.status_label.setStyleSheet("color:#0a0;")
        self._log(f"已连接 {port} @ {baud}")

    def disconnect(self):
        if self.ser and self.ser.is_open:
            self._log("断开连接")
        self._stop = True
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.connect_btn.setText("连接")
        self.status_label.setText("未连接")
        self.status_label.setStyleSheet("color:#999;")

    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    # ---------------- 收发 ----------------
    def _rx_loop(self):
        while not self._stop and self.ser and self.ser.is_open:
            try:
                data = self.ser.read(256)
                if data:
                    text = data.decode("utf-8", "replace")
                    self._log(f"RX: {text}", rx=True)
                    for line in text.splitlines():
                        if line.strip():
                            self.rx_line.emit(line.strip())
            except Exception:
                break

    def send_text(self):
        text = self.send_edit.text()
        if not text:
            return
        if self.auto_enter.isChecked():
            text += "\r\n"
        self.send_raw(text)
        self.send_edit.clear()

    def send_raw(self, data):
        if not self.is_connected():
            self._log("(未连接，无法发送)")
            return
        if isinstance(data, str):
            data = data.encode("utf-8")
        try:
            n = self.ser.write(data)
            self._log(f"TX: {data.decode('utf-8','replace').strip()}")
        except Exception as ex:
            self._log(f"发送失败: {ex}")

    def send_move(self, x_mm, y_mm):
        """下发车体移动目标：MOVE x,y（世界 mm）。"""
        self.send_raw(f"MOVE {x_mm:.1f},{y_mm:.1f}\r\n")

    def send_waypoints(self, waypoints):
        """把路径点列表 [(x_mm,y_mm),...] 逐点发送，每点一行: x,y"""
        if not waypoints:
            self._log("(无路径点可发送)")
            return
        for x, y in waypoints:
            line = f"{x:.1f},{y:.1f}\r\n"
            self.send_raw(line)
        self._log(f"已发送 {len(waypoints)} 个路径点")

    # ---------------- 日志 ----------------
    def _log(self, msg, rx=False):
        QtCore.QMetaObject.invokeMethod(
            self, "_append_log", QtCore.Qt.QueuedConnection,
            QtCore.Q_ARG(str, msg), QtCore.Q_ARG(bool, rx))

    @QtCore.pyqtSlot(str, bool)
    def _append_log(self, msg, rx):
        color = "#0f0" if rx else "#fff"
        self.log.appendHtml(f'<span style="color:{color}">{msg}</span>')

    def export_log(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "导出串口日志", os.path.expanduser("~/uart_log.txt"),
            "Text (*.txt)")
        if not path:
            return
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.log.toPlainText())
        self._log(f"日志已导出: {path}")

    def closeEvent(self, e):
        self.disconnect()
        super().closeEvent(e)
