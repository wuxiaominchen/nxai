"""nxai/kernel/base.py — 内核适配层接口（L1）。

任何几何内核（OCCT / Parasolid / ACIS / 真 NX）实现这 14 个方法，
上层的特征图引擎（L3）就完全不感知内核差异。这是"换内核不用改上层"的关键。
"""
from __future__ import annotations

from typing import Any, Dict, List


class KernelError(Exception):
    def __init__(self, code: str, msg: str, **kw: Any):
        super().__init__(msg)
        self.code = code
        self.msg = msg
        self.extra = kw


class Kernel:
    name = "abstract"
    supports: List[str] = []

    # --- lifecycle
    def new(self) -> Any:
        raise NotImplementedError

    # --- primitives (返回一个 solid)
    def box(self, origin, length, width, height) -> Any:
        raise NotImplementedError

    def cylinder(self, base_center, diameter, height) -> Any:
        raise NotImplementedError

    def sphere(self, center, diameter) -> Any:
        raise NotImplementedError

    def cone(self, base_center, bottom_diameter, top_diameter, height) -> Any:
        raise NotImplementedError

    # --- 2D -> 3D
    def extrude(self, profile, plane, distance, symmetric=False) -> Any:
        raise NotImplementedError

    def revolve(self, profile, plane, axis_point, axis_dir, angle_deg) -> Any:
        raise NotImplementedError

    # --- 布尔
    def boolean(self, op, target, tool) -> Any:
        raise NotImplementedError

    # --- 修饰
    def fillet(self, shape, edges, radius) -> Any:
        raise NotImplementedError

    def chamfer(self, shape, edges, distance) -> Any:
        raise NotImplementedError

    def shell(self, shape, faces, thickness) -> Any:
        raise NotImplementedError

    def pattern(self, shape, kind, params) -> List[Any]:
        raise NotImplementedError

    # --- 查询 / IO
    def topo(self, shape) -> Any:
        raise NotImplementedError

    def measure(self, shape) -> Dict[str, Any]:
        raise NotImplementedError

    def export(self, shape, fmt, path) -> Dict[str, Any]:
        raise NotImplementedError

    def valid(self, shape) -> bool:
        raise NotImplementedError
