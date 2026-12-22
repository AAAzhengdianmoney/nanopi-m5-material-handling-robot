# -*- coding: utf-8 -*-
"""检测器参数面板：多实例，按插件 param_schema() 自动生成控件。"""
from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QPushButton, QScrollArea, QSlider, QVBoxLayout, QWidget,
)

from ..core.params import ParamSpec, Project
from ..plugins.base import DetectorPlugin


class _ParamRow(QWidget):
    """一个参数：数值→滑块，字符串→输入框。"""

    def __init__(self, spec: ParamSpec, get, set_):
        super().__init__()
        self.spec = spec
        self._set = set_
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        lbl = QLabel(spec.label)
        lbl.setObjectName("Dim")
        lbl.setFixedWidth(110)
        row.addWidget(lbl)

        if spec.kind in ("float", "int"):
            self.steps = max(1, int(round((spec.max - spec.min) / spec.step)))
            self.slider = QSlider(Qt.Orientation.Horizontal)
            self.slider.setRange(0, self.steps)
            self.value_lbl = QLabel()
            self.value_lbl.setFixedWidth(56)
            self.value_lbl.setAlignment(Qt.AlignmentFlag.AlignRight
                                        | Qt.AlignmentFlag.AlignVCenter)
            v = float(get())
            self.slider.setValue(self._to_slider(v))
            self._update_label(v)
            self.slider.valueChanged.connect(self._on_change)
            row.addWidget(self.slider, 1)
            row.addWidget(self.value_lbl)
        else:
            self.edit = QLineEdit(str(get()))
            self.edit.editingFinished.connect(self._on_edit)
            row.addWidget(self.edit, 1)

    def _to_slider(self, v: float) -> int:
        return int(round((v - self.spec.min) / self.spec.step))

    def _from_slider(self, i: int) -> float:
        v = self.spec.min + i * self.spec.step
        return int(round(v)) if self.spec.kind == "int" else round(v, 3)

    def _update_label(self, v: float):
        self.value_lbl.setText(f"{v:.2f}" if self.spec.kind == "float"
                               else str(int(v)))

    def _on_change(self, i: int):
        v = self._from_slider(i)
        self._update_label(v)
        self._set(v)

    def _on_edit(self):
        self._set(self.edit.text())


class DetectorPanel(QWidget):
    def __init__(self, project: Project, plugins: dict[str, DetectorPlugin]):
        super().__init__()
        self.project = project
        self.plugins = plugins

        outer = QVBoxLayout(self)
        outer.setContentsMargins(8, 8, 8, 8)
        outer.setSpacing(8)

        top = QHBoxLayout()
        top.addWidget(self._dim("添加检测器"))
        self.type_combo = QComboBox()
        for type_name, plugin in sorted(plugins.items(),
                                        key=lambda kv: kv[1].title):
            self.type_combo.addItem(plugin.title, type_name)
        top.addWidget(self.type_combo, 1)
        add_btn = QPushButton("添加")
        add_btn.clicked.connect(self._add)
        top.addWidget(add_btn)
        outer.addLayout(top)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        self.content = QWidget()
        self.content_lay = QVBoxLayout(self.content)
        self.content_lay.setSpacing(8)
        scroll.setWidget(self.content)
        outer.addWidget(scroll, 1)

        self._rebuild()

    # ---- 构建 ----
    def _rebuild(self):
        while self.content_lay.count():
            item = self.content_lay.takeAt(0)
            w = item.widget()
            if w:
                w.deleteLater()
        for inst in self.project.instances:
            plugin = self.plugins.get(inst.type)
            if plugin is None:
                continue
            schema = plugin.param_schema()
            Project.ensure_defaults(inst, schema)
            group = QGroupBox(f"{plugin.title} · {inst.id}")
            g = QVBoxLayout(group)
            g.setSpacing(6)

            header = QHBoxLayout()
            cb = QCheckBox("启用")
            cb.setChecked(inst.enabled)
            cb.stateChanged.connect(
                lambda state, i=inst: setattr(i, "enabled", bool(state)))
            del_btn = QPushButton("删除")
            del_btn.clicked.connect(
                lambda _=False, iid=inst.id: self._remove(iid))
            header.addWidget(cb)
            header.addStretch(1)
            header.addWidget(del_btn)
            g.addLayout(header)

            for spec in schema:
                row = _ParamRow(
                    spec,
                    get=lambda i=inst, k=spec.key, d=spec.default:
                        i.params.get(k, d),
                    set_=lambda v, i=inst, k=spec.key:
                        i.params.__setitem__(k, v))
                g.addWidget(row)
            self.content_lay.addWidget(group)
        self.content_lay.addStretch(1)

    # ---- 操作 ----
    def _add(self):
        type_name = self.type_combo.currentData()
        if not type_name:
            return
        self.project.add_instance(type_name,
                                  self.plugins[type_name].param_schema())
        self._rebuild()

    def _remove(self, inst_id: str):
        self.project.remove_instance(inst_id)
        self._rebuild()

    @staticmethod
    def _dim(text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setObjectName("Dim")
        return lbl
