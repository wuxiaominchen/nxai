"""nxai/topo.py — 拓扑索引与 selector 解析。

这是整个系统解决 "NX Tag 失效" 的地方：
每次几何变化后重建一份 TopoIndex（面/边 + 几何指纹 + 语义标签），
selector 在这份索引上做纯数据查询，因此与内核对象句柄完全解耦。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from .schema import Selector, SpecError

TOL_CENTROID = 1e-3
TOL_AREA_REL = 1e-3


def _vclose(a, b, tol=1e-6):
    return all(abs(a[i] - b[i]) <= tol for i in range(3))


@dataclass
class TopoItem:
    idx: int
    kind: str                       # face | edge | body
    handle: Any = None              # 内核对象（仅本步有效，不对外暴露）
    geom: str = "unknown"           # plane|cylinder|cone|sphere|torus|bspline|line|circle|other
    centroid: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    normal: Optional[Tuple[float, float, float]] = None
    area: Optional[float] = None
    radius: Optional[float] = None
    length: Optional[float] = None
    closed: Optional[bool] = None
    bbox: Optional[Tuple[float, ...]] = None
    tags: List[str] = field(default_factory=list)   # 自动语义标签：top/bottom/outer/inner/vertical...

    def fingerprint(self) -> Dict[str, Any]:
        return {
            "kind": self.kind,
            "surface": self.geom,
            "radius": None if self.radius is None else round(self.radius, 4),
            "normal": None if self.normal is None else [round(x, 4) for x in self.normal],
            "centroid": [round(x, 3) for x in self.centroid],
            "area": None if self.area is None else round(self.area, 4),
            "length": None if self.length is None else round(self.length, 4),
        }

    def public(self) -> Dict[str, Any]:
        d = {"id": f"{self.kind[0]}{self.idx}", **self.fingerprint(), "tags": self.tags}
        return d


@dataclass
class TopoIndex:
    items: List[TopoItem] = field(default_factory=list)
    bbox: Tuple[float, ...] = (0.0,) * 6
    volume: float = 0.0

    def by_kind(self, kind: str) -> List[TopoItem]:
        return [i for i in self.items if i.kind == kind]

    def resolve(self, sel: Selector, step: str = "") -> List[TopoItem]:
        pool = self.by_kind(sel.kind)
        kept = [i for i in pool if _match(i, sel.where)]
        if not kept:
            raise SpecError("REF_NOT_FOUND",
                            f"selector matched nothing at step '{step}'",
                            selector={"kind": sel.kind, "where": sel.where},
                            available={k: len(self.by_kind(k)) for k in ("face", "edge", "body")})
        if sel.pick == "first":
            kept = kept[:1]
        elif sel.pick == "largest":
            key = (lambda i: i.area or 0.0) if sel.kind == "face" else (lambda i: i.length or 0.0)
            kept = [max(kept, key=key)]
        elif sel.pick == "smallest":
            key = (lambda i: i.area or 0.0) if sel.kind == "face" else (lambda i: i.length or 0.0)
            kept = [min(kept, key=key)]
        elif sel.pick == "nearest":
            ref = sel.near
            if ref is None:
                ref = [(self.bbox[0] + self.bbox[3]) / 2.0, (self.bbox[1] + self.bbox[4]) / 2.0,
                       (self.bbox[2] + self.bbox[5]) / 2.0]
            ref = [float(v) for v in ref]
            def _dist(i):
                c = i.centroid or (0.0, 0.0, 0.0)
                return sum((c[a] - ref[a]) ** 2 for a in range(3))
            kept = [min(kept, key=_dist)]
        elif sel.pick == "index":
            if sel.index is None or not (0 <= sel.index < len(kept)):
                raise SpecError("PARAM_INVALID",
                                f"selector.index {sel.index} out of range (0..{len(kept)-1})")
            kept = [kept[sel.index]]
        return kept

    def one(self, sel: Selector, step: str = "") -> TopoItem:
        got = self.resolve(sel, step)
        if len(got) != 1:
            raise SpecError("AMBIGUOUS_REF",
                            f"selector expected 1 item at step '{step}', got {len(got)}",
                            candidates=[g.public() for g in got[:6]])
        return got[0]


def _match(item: TopoItem, where: Dict[str, Any]) -> bool:
    if not where:
        return True
    for key, want in where.items():
        if key == "surface":
            if item.geom != want:
                return False
        elif key == "normal":
            if item.normal is None or not _vclose(_norm(item.normal), _norm(tuple(want)), 1e-3):
                return False
        elif key == "normal_z":
            if item.normal is None or abs(_norm(item.normal)[2] - float(want)) > 1e-3:
                return False
        elif key == "radius":
            if item.radius is None:
                return False
            if isinstance(want, (list, tuple)):
                lo, hi = float(want[0]), float(want[1])
                if not (lo - 1e-6 <= item.radius <= hi + 1e-6):
                    return False
            elif abs(item.radius - float(want)) > 1e-3:
                return False
        elif key == "area_min":
            if item.area is None or item.area < float(want):
                return False
        elif key == "length_min":
            if item.length is None or item.length < float(want):
                return False
        elif key == "closed":
            if bool(item.closed) != bool(want):
                return False
        elif key == "tag":
            if str(want) not in item.tags:
                return False
        elif key == "tags_any":
            if not any(t in item.tags for t in want):
                return False
        elif key == "centroid_z":
            if abs(item.centroid[2] - float(want)) > 1e-3:
                return False
        elif key == "centroid_near":
            if not _vclose(item.centroid, tuple(float(x) for x in want), 1e-2):
                return False
        else:
            raise SpecError("PARAM_INVALID", f"unknown selector.where key: {key}")
    return True


def _norm(v) -> Tuple[float, float, float]:
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return (v[0] / n, v[1] / n, v[2] / n)
