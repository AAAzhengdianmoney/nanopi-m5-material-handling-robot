#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""统一参数加载器：读 /home/pi/vision_params.json（PC 部署生成）。

文件结构（v2，与 VisionLab 项目文件一致）:
  {"version":2, "name":..., "classes":[...],
   "plugins":[{"id":"yolo#1","type":"yolo","enabled":true,"params":{...}}, ...]}

板端运行时按需读取；任何键缺失都回落到调用方传入的默认值。
"""
from __future__ import annotations

import json
import os

PATH = os.environ.get("VISION_PARAMS", "/home/pi/vision_params.json")


def load(path: str = PATH) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def instances(data: dict | None = None) -> list[dict]:
    if data is None:
        data = load()
    return list(data.get("plugins", []))


def find(type_or_id: str, data: dict | None = None) -> dict | None:
    """按实例 id 或插件 type 查找；优先精确 id，其次第一个该 type 实例。"""
    insts = instances(data)
    for i in insts:
        if i.get("id") == type_or_id:
            return i
    for i in insts:
        if i.get("type") == type_or_id:
            return i
    return None


def get(type_or_id: str, key: str, default=None,
        data: dict | None = None):
    inst = find(type_or_id, data)
    if not inst:
        return default
    return inst.get("params", {}).get(key, default)


def classes(data: dict | None = None) -> list[str]:
    if data is None:
        data = load()
    return list(data.get("classes", []))
