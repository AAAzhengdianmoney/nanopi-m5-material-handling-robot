# -*- coding: utf-8 -*-
"""检测器插件基类与注册表。"""
from __future__ import annotations

import importlib
import pkgutil
from abc import ABC, abstractmethod

import numpy as np

from ..core.params import Detection, ParamSpec


class DetectorPlugin(ABC):
    name: str = ""          # 唯一标识（参数文件里的键）
    title: str = ""         # 界面显示名

    @abstractmethod
    def param_schema(self) -> list[ParamSpec]:
        ...

    @abstractmethod
    def detect(self, frame: np.ndarray, params: dict) -> list[Detection]:
        ...


_REGISTRY: dict[str, DetectorPlugin] = {}


def register(plugin: DetectorPlugin):
    if not plugin.name:
        raise ValueError("plugin.name 不能为空")
    _REGISTRY[plugin.name] = plugin


def discover() -> dict[str, DetectorPlugin]:
    """扫描 vision_lab.plugins 包，导入所有模块，收集已注册插件。"""
    from .. import plugins as pkg
    for mod in pkgutil.iter_modules(pkg.__path__):
        if mod.name.startswith("_"):
            continue
        try:
            importlib.import_module(f"{pkg.__name__}.{mod.name}")
        except Exception as e:  # noqa: BLE001 单插件失败不影响整体
            print(f"[plugins] 加载 {mod.name} 失败: {e}")
    return dict(_REGISTRY)
