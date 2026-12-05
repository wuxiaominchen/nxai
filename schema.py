"""nxai/schema.py — 特征图（feature graph）的规范与校验。

设计要点（给 AI 读）：
1. 模型 = 有序的特征列表（JSON）。不持久化几何对象，只持久化"怎么建"。
2. 特征之间不传句柄，只传 **selector**（语义查询）或 **fingerprint**（几何指纹）。
   这解决了 NX 的 Tag 失效问题：任何一步重建后，引用都能重新解析。
3. 每个 mutate 特征可带 assertions，引擎在提交前必须全部通过，否则回滚。
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, asdict
from typing import Any, Dict, List, Optional

SCHEMA_VERSION = "nxai/1"


class SpecError(Exception):
    def __init__(self, code: str, msg: str, **kw: Any):
        super().__init__(msg)
        self.code = code
        self.msg = msg
        self.extra = kw


def _num(v, name, allow_zero=True, positive=False):
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        raise SpecError("PARAM_INVALID", f"{name} must be a number, got {type(v).__name__}")
    if not math.isfinite(v):
        raise SpecError("PARAM_INVALID", f"{name} is not finite")
    if positive and v <= 0:
        raise SpecError("PARAM_INVALID", f"{name} must be > 0, got {v}")
    if not allow_zero and v == 0:
        raise SpecError("PARAM_INVALID", f"{name} must be non-zero")
    return float(v)


def vec3(v, name):
    if not isinstance(v, (list, tuple)) or len(v) != 3:
        raise SpecError("PARAM_INVALID", f"{name} must be [x,y,z], got {v!r}")
    return tuple(_num(x, f"{name}[{i}]") for i, x in enumerate(v))


# ---------------------------------------------------------------- selector DSL
# selector 是"在这个模型当前拓扑里找出对象"的声明式查询。
# 形如 {"kind":"face","where":{"surface":"plane","normal":[0,0,1]},"pick":"largest"}
# 或   {"kind":"edge","where":{"closed":true,"radius":5.5},"pick":"all"}
@dataclass
class Selector:
    kind: str                     # face | edge | body
    where: Dict[str, Any] = field(default_factory=dict)
    pick: str = "all"             # all | first | largest | smallest | index | nearest
    index: Optional[int] = None
    near: Optional[List[float]] = None     # pick="nearest" 时的参考点 [x,y,z]

    @staticmethod
    def parse(d: Any) -> "Selector":
        if d is None:
            return Selector(kind="body")
        if isinstance(d, Selector):
            return d
        if not isinstance(d, dict):
            raise SpecError("PARAM_INVALID", f"selector must be object, got {type(d).__name__}")
        kind = d.get("kind", "face")
        if kind not in ("face", "edge", "body"):
            raise SpecError("PARAM_INVALID", f"selector.kind must be face|edge|body, got {kind}")
        pick = d.get("pick", "all")
        if pick not in ("all", "first", "largest", "smallest", "index", "nearest"):
            raise SpecError("PARAM_INVALID", f"selector.pick invalid: {pick}")
        where = d.get("where") or {}
        if not isinstance(where, dict):
            raise SpecError("PARAM_INVALID", "selector.where must be object")
        return Selector(kind=kind, where=where, pick=pick, index=d.get("index"),
                        near=d.get("near"))


# ---------------------------------------------------------------- assertion
@dataclass
class Assertion:
    kind: str                      # bbox | volume | distance | face_count | edge_count | watertight
    expected: Any = None
    tol: float = 1e-3
    refs: List[Selector] = field(default_factory=list)

    @staticmethod
    def parse(d: Any) -> "Assertion":
        if not isinstance(d, dict):
            raise SpecError("PARAM_INVALID", "assertion must be object")
        kind = d.get("kind")
        if kind not in ("bbox", "volume", "distance", "face_count", "edge_count", "watertight"):
            raise SpecError("PARAM_INVALID", f"assertion.kind invalid: {kind}")
        return Assertion(kind=kind, expected=d.get("expected"),
                         tol=float(d.get("tol", 1e-3)),
                         refs=[Selector.parse(r) for r in (d.get("refs") or [])])


# ---------------------------------------------------------------- feature
@dataclass
class Feature:
    id: str
    op: str
    params: Dict[str, Any] = field(default_factory=dict)
    boolean: Optional[Dict[str, Any]] = None   # {"op":"unite|subtract|intersect","target":selector}
    assertions: List[Assertion] = field(default_factory=list)
    label: Optional[str] = None
    suppressed: bool = False

    @staticmethod
    def parse(d: Any, idx: int) -> "Feature":
        if not isinstance(d, dict):
            raise SpecError("PARAM_INVALID", f"feature[{idx}] must be object")
        fid = d.get("id") or f"f{idx+1:02d}"
        op = d.get("op")
        if not op:
            raise SpecError("PARAM_INVALID", f"feature[{fid}] missing op")
        params = d.get("params") or {}
        if not isinstance(params, dict):
            raise SpecError("PARAM_INVALID", f"feature[{fid}].params must be object")
        boolean = d.get("boolean")
        if boolean is not None and not isinstance(boolean, dict):
            raise SpecError("PARAM_INVALID", f"feature[{fid}].boolean must be object")
        return Feature(
            id=str(fid), op=str(op), params=params, boolean=boolean,
            assertions=[Assertion.parse(a) for a in (d.get("assertions") or [])],
            label=d.get("label"), suppressed=bool(d.get("suppressed", False)),
        )


# ---------------------------------------------------------------- model
@dataclass
class ModelSpec:
    name: str
    units: str = "mm"
    features: List[Feature] = field(default_factory=list)
    assertions: List[Assertion] = field(default_factory=list)   # 全局断言
    meta: Dict[str, Any] = field(default_factory=dict)
    schema: str = SCHEMA_VERSION

    def validate(self) -> None:
        if self.units not in ("mm", "inch"):
            raise SpecError("PARAM_INVALID", f"units must be mm|inch, got {self.units}")
        seen = set()
        # op 名单以 engine.OPS 为唯一真源（延迟导入：engine 反过来 import schema）。
        # 放在结构校验里，AI 写错 op 名在建几何之前就能被 cad.validate 拦下。
        try:
            from .engine import OPS as _OPS
        except Exception:            # 单独使用 schema（如单元测试）时不强求
            _OPS = ()
        for f in self.features:
            if f.id in seen:
                raise SpecError("PARAM_INVALID", f"duplicate feature id {f.id}")
            seen.add(f.id)
            if _OPS and f.op not in _OPS:
                import difflib
                near = difflib.get_close_matches(f.op, list(_OPS), n=3, cutoff=0.5)
                hint = ("；相近的有 " + " / ".join(near)) if near else ""
                raise SpecError("PARAM_INVALID",
                                "unknown op '%s'%s（共 %d 个 op，见 cad.describe 的 ops）"
                                % (f.op, hint, len(_OPS)))

    @staticmethod
    def parse(d: Any) -> "ModelSpec":
        if not isinstance(d, dict):
            raise SpecError("PARAM_INVALID", "model must be object")
        return ModelSpec(
            name=str(d.get("name") or "unnamed"),
            units=str(d.get("units") or "mm"),
            features=[Feature.parse(x, i) for i, x in enumerate(d.get("features") or [])],
            assertions=[Assertion.parse(a) for a in (d.get("assertions") or [])],
            meta=d.get("meta") or {},
        )

    @staticmethod
    def load(path: str) -> "ModelSpec":
        with open(path, "r", encoding="utf-8-sig") as fh:   # Windows 上另存的 spec 常带 BOM
            return ModelSpec.parse(json.load(fh))

    def to_dict(self) -> Dict[str, Any]:
        def strip(o):
            if isinstance(o, Selector):
                d = {"kind": o.kind, "where": o.where, "pick": o.pick}
                if o.near is not None:
                    d["near"] = o.near
                if o.index is not None:
                    d["index"] = o.index
                if o.index is not None:
                    d["index"] = o.index
                return d
            if isinstance(o, Assertion):
                return {"kind": o.kind, "expected": o.expected, "tol": o.tol,
                        "refs": [strip(r) for r in o.refs]}
            if isinstance(o, Feature):
                d = {"id": o.id, "op": o.op, "params": o.params}
                if o.boolean:
                    d["boolean"] = o.boolean
                if o.assertions:
                    d["assertions"] = [strip(a) for a in o.assertions]
                if o.label:
                    d["label"] = o.label
                return d
            return o
        return {
            "schema": self.schema, "name": self.name, "units": self.units,
            "features": [strip(f) for f in self.features],
            "assertions": [strip(a) for a in self.assertions],
            "meta": self.meta,
        }
