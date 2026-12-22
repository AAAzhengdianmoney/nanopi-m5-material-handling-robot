# -*- coding: utf-8 -*-
"""参数体系：ParamSpec / Detection / DetectorInstance / Project。

项目 = 类别 + 若干"检测器实例"。同一类型的插件可以开多个实例
（如两个 HSV 阈值检测不同颜色），每个实例有独立参数。
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field
from typing import Any


@dataclass
class ParamSpec:
    """一个可调参数。界面根据它自动生成控件。"""
    key: str
    label: str
    kind: str            # float | int | bool | str
    default: Any
    min: float = 0.0
    max: float = 1.0
    step: float = 0.01
    hint: str = ""


@dataclass
class Detection:
    """一次检测结果，坐标均为原图像素。"""
    label: str
    score: float
    box: tuple[float, float, float, float]   # x1, y1, x2, y2
    extra: dict = field(default_factory=dict)


@dataclass
class DetectorInstance:
    id: str                  # 如 "color_hsv#1"（唯一）
    type: str                # 插件名，如 "color_hsv"
    enabled: bool = True
    params: dict = field(default_factory=dict)


@dataclass
class Project:
    """一个项目：类别集合 + 检测器实例列表。"""
    name: str
    classes: list[str] = field(default_factory=list)
    instances: list[DetectorInstance] = field(default_factory=list)

    # ---- 实例管理 ----
    def add_instance(self, type_name: str, schema: list[ParamSpec],
                     enabled: bool = True) -> DetectorInstance:
        n = 1
        while any(i.id == f"{type_name}#{n}" for i in self.instances):
            n += 1
        inst = DetectorInstance(id=f"{type_name}#{n}", type=type_name,
                                enabled=enabled)
        for spec in schema:
            inst.params[spec.key] = spec.default
        self.instances.append(inst)
        return inst

    def remove_instance(self, inst_id: str):
        self.instances = [i for i in self.instances if i.id != inst_id]

    def get_instance(self, inst_id: str) -> DetectorInstance | None:
        for i in self.instances:
            if i.id == inst_id:
                return i
        return None

    @staticmethod
    def ensure_defaults(inst: DetectorInstance, schema: list[ParamSpec]):
        for spec in schema:
            if spec.key not in inst.params:
                inst.params[spec.key] = spec.default

    # ---- 存取 ----
    def to_dict(self) -> dict:
        return {
            "version": 2,
            "name": self.name,
            "classes": self.classes,
            "plugins": [
                {"id": i.id, "type": i.type, "enabled": i.enabled,
                 "params": i.params}
                for i in self.instances
            ],
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, indent=2)

    def save(self, path: str):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.to_json())

    @classmethod
    def load(cls, path: str) -> "Project":
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        p = cls(name=data.get("name", os.path.basename(path)),
                classes=list(data.get("classes", [])))
        if "plugins" in data:                       # v2
            for d in data["plugins"]:
                p.instances.append(DetectorInstance(
                    id=d.get("id", d.get("type", "plugin")),
                    type=d.get("type", ""),
                    enabled=bool(d.get("enabled", True)),
                    params=dict(d.get("params", {}))))
        else:                                        # v1 兼容
            for name, d in data.get("detectors", {}).items():
                p.instances.append(DetectorInstance(
                    id=f"{name}#1", type=name,
                    enabled=bool(d.get("enabled", False)),
                    params=dict(d.get("params", {}))))
        return p
