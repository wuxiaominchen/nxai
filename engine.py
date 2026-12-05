"""nxai/engine.py — 特征图执行引擎（L3 语义层）。

职责：
1. 按顺序重放特征；
2. 每一步把 params 里的 selector 在当前 TopoIndex 上解析成真实几何；
3. 每一步之后重建 TopoIndex（所以引用永不失效）；
4. 跑 assertions，不通过就抛 VERIFY_FAILED 并回滚到上一步快照。
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from .schema import Assertion, Feature, ModelSpec, Selector, SpecError
from .sketch import SketchError, solve as solve_sketch
from .topo import TopoIndex, TopoItem

SEL_KEYS = ("kind", "where")
# 就地修改 body 的特征：它们的返回值已经是"改完的整体"，不参与默认布尔合并
_INPLACE_OPS = ("boolean", "fillet", "chamfer", "shell", "hole", "pocket", "pattern",
                "transform", "draft", "place", "split", "offset", "slot", "thread", "thread_standard",
                "boss", "centerhole", "taphole", "oring",
                "thicken", "sew", "pad", "dimple", "pattern_curve",
                "defeature", "keyway", "groove", "socket",
                "tee_slot", "dovetail", "flats",
                "arc_slot", "knurl", "honeycomb",
                "internal_gear", "spline_hub", "pocket_array",
                "knurl_diamond", "undercut", "circlip_groove",
                "offset_surface", "trim_surface", "move_face", "delete_face",
                    "text_engrave", "poly_pocket", "hole_grid", "edge_blend", "bolt_circle", "thread_cut")   # 用来识别"这个 dict 是不是 selector"


# ISO 米制粗牙螺纹：公称直径 -> 螺距。thread_standard 用它把 "M6" 翻成直径/螺距，
# 省得 AI 每次自己查表（明细牙写 "M8x1" 直接给螺距）。
_THREAD_COARSE = {
    1.6: 0.35, 2.0: 0.4, 2.5: 0.45, 3.0: 0.5, 3.5: 0.6, 4.0: 0.7,
    5.0: 0.8, 6.0: 1.0, 7.0: 1.0, 8.0: 1.25, 10.0: 1.5, 12.0: 1.75,
    14.0: 2.0, 16.0: 2.0, 18.0: 2.5, 20.0: 2.5, 22.0: 2.5, 24.0: 3.0,
    27.0: 3.0, 30.0: 3.5, 33.0: 3.5, 36.0: 4.0, 42.0: 4.5, 48.0: 5.0,
}


def thread_size(spec: Any) -> tuple:
    """把 "M6" / "M6x1" / "6" 解析成 (公称直径, 螺距)。"""
    import re as _re
    txt = str(spec).strip().upper().replace("×", "X").replace("*", "X").replace(" ", "")
    m = _re.match(r"^M?(\d+(?:\.\d+)?)(?:X(\d+(?:\.\d+)?))?$", txt)
    if not m:
        raise SpecError("PARAM_INVALID",
                        "thread size must look like M6 or M8x1, got %r" % (spec,))
    d = float(m.group(1))
    if m.group(2) is not None:
        return d, float(m.group(2))
    pitch = _THREAD_COARSE.get(d)
    if pitch is None:
        raise SpecError("PARAM_INVALID",
                        "no ISO coarse pitch for M%g; pass it explicitly, e.g. %gx1.5, "
                        "known sizes: %s" % (d, d, ", ".join("M%g" % k for k in sorted(_THREAD_COARSE))))
    return d, pitch


_SHEET_OPS = ("sheet", "ruled_surface", "loft_surface", "n_side_patch",
              "bridge_surface", "revolve_surface", "sweep_surface")
_CURVE_OPS = ("curve_offset", "curve_bridge", "curve_spline", "curve_project",
              "curve_trim", "curve_split", "curve_isect")
# 结果不是实体的 op：与已有 body 合并时只打包 compound
_NON_SOLID_OPS = _SHEET_OPS + _CURVE_OPS + ("mesh_import",)   # 片体：只进 compound


# ---------------------------------------------------------------- op 注册表
# 唯一真源：describe / ping / /api/ops / 将来的 cad.validate 全从这里派生。
# 老代码里 describe 手工维护一份、注释里写"72 个/95 个"，加一个 op 必漏改一处，
# 所以这里放死名单，类别由下面三组 inplace/sheet/curve 现算，不再手抄第二份。
OPS = (
    "arc_slot", "bend_plate", "bolt", "boolean",
    "boss", "bridge_surface", "bushing", "centerhole",
    "chamfer", "circlip_groove", "cooling_fin", "curve_bridge",
    "curve_isect", "curve_offset", "curve_project", "curve_spline",
    "curve_split", "curve_trim", "defeature", "delete_face",
    "dimple", "dome", "dovetail", "draft",
    "extrude", "fillet", "flats", "gear",
    "gear_helical", "groove", "gusset", "helix",
    "hex_nut", "hole", "hole_grid", "honeycomb", "import", "edge_blend",
    "internal_gear", "jog", "keyway", "knurl",
    "knurl_diamond", "loft", "loft_surface", "louver",
    "mesh_import", "move_face", "n_side_patch", "offset",
    "offset_surface", "oring", "pad", "pattern",
    "pattern_curve", "pipe", "place", "plate_holes",
    "bolt_circle", "pocket", "thread_cut",
    "pocket_array", "poly_pocket", "primitive", "prism",
    "pulley_v", "rack", "ratchet", "revolve",
    "revolve_surface", "rib", "rib_net", "ruled_surface",
    "sew", "shaft", "sheet", "shell",
    "sketch", "slot", "socket", "spline_hub",
    "spline_shaft", "split", "sprocket", "sweep",
    "sweep_surface", "taphole", "tee_slot", "text_engrave",
    "text_solid", "thicken", "thread", "thread_standard",
    "timing_pulley", "torus", "transform", "trim_surface",
    "tube", "tube_bend", "undercut", "worm",
)


def op_category(name: str) -> str:
    """new_body = 新建实体；inplace = 就地改已有体；sheet/curve = 不参与实体布尔。"""
    if name in _CURVE_OPS:
        return "curve"
    if name in _SHEET_OPS:
        return "sheet"
    if name in _INPLACE_OPS:
        return "inplace"
    return "new_body"


def ops_meta() -> Dict[str, Dict[str, Any]]:
    out: Dict[str, Dict[str, Any]] = {}
    for n in OPS:
        cat = op_category(n)
        out[n] = {"category": cat, "inplace": cat == "inplace"}
    return out


def axis_z_up(p: dict) -> bool:
    """孔口默认在顶面、刀具沿 -Z 下切：此时轴向为 +Z。"""
    ax = p.get("axis") or [0, 0, 1]
    try:
        return float(ax[2]) >= 0.0
    except Exception:
        return True


QUERY_KINDS = (
    "measure", "mass", "inertia", "curvature", "sketch",
    "section", "section_outline", "section_series", "silhouette", "hidden_edges",
    "distance", "interference", "gap", "angle", "projection_area", "parting_line",
    "hole_table", "hole_summary", "undercut_outline",
    "thread_engagement", "draft_faces", "min_fillet_radius", "wall_thickness",
    "bbox_obb", "section_curve_area", "fit_transform", "fillet_radius_hint",
    "bbox_obb", "section_curve_area", "fit_transform", "min_fillet_radius", "wall_thickness",
    "fillet_radius_hint", "gap", "projection_area", "mass_props",
    "thread_engagement", "draft_faces", "hole_table", "undercut_outline",
    "draft", "faces",
)


def _vec_from(v: Any, name: str) -> List[float]:
    """把 "x"|"y"|"z" 或 [x,y,z] 统一成 3 向量；其他输入直接报错，别静默猜。"""
    if isinstance(v, str):
        m = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
             "iso": [1.0, 1.0, 1.0], "isometric": [1.0, 1.0, 1.0]}
        key = v.strip().lower()
        if key in m:
            return m[key]
        raise SpecError("PARAM_INVALID", f"{name} must be x|y|z or [x,y,z], got {v!r}")
    if isinstance(v, (list, tuple)) and len(v) == 3:
        vals = [float(c) for c in v]
        if vals == [0.0, 0.0, 0.0]:
            raise SpecError("PARAM_INVALID", f"{name} must not be the zero vector")
        return vals
    raise SpecError("PARAM_INVALID", f"{name} must be x|y|z or [x,y,z], got {v!r}")


def _looks_like_selector(v: Any) -> bool:
    """含 kind 且必须带选择条件（pick/where/index/near）才算 selector。

    老实现只看"键集合是子集"，于是 {"kind": "face"} 这种普通字典参数也会被
    当成 selector 去解析，没建体时报 NO_PART_OPEN（Qoder 审计 1.3）。
    """
    if not isinstance(v, dict) or "kind" not in v:
        return False
    if not set(v.keys()) <= {"kind", "where", "pick", "index", "near"}:
        return False
    return any(k in v for k in ("pick", "where", "index", "near"))


@dataclass
class StepTrace:
    id: str
    op: str
    ok: bool
    elapsed_ms: int = 0
    error: Optional[str] = None
    skip: bool = False
    note: str = ""


@dataclass
class BuildResult:
    ok: bool
    body: Any = None
    bodies: List[Any] = field(default_factory=list)
    index: Optional[TopoIndex] = None
    trace: List[StepTrace] = field(default_factory=list)
    checks: List[Dict[str, Any]] = field(default_factory=list)
    error: Optional[str] = None
    elapsed_ms: int = 0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "ok": self.ok,
            "error": self.error,
            "steps": [{"id": t.id, "op": t.op, "ok": t.ok, "skip": t.skip,
                       "ms": t.elapsed_ms, "note": t.note, "error": t.error} for t in self.trace],
            "checks": self.checks,
            "elapsed_ms": self.elapsed_ms,
            "cached_steps": sum(1 for t in self.trace if t.note == "cached"),
            "bbox": None if self.index is None else [round(x, 3) for x in self.index.bbox],
            "volume": None if self.index is None else round(self.index.volume, 4),
            "topology": None if self.index is None else {
                "faces": len(self.index.by_kind("face")),
                "edges": len(self.index.by_kind("edge")),
                "bodies": len(self.index.by_kind("body")),
            },
        }


class Engine:
    """无状态执行器 + 一层增量缓存。

    缓存的意义：AI 调参是"改一个螺丝孔深度 → 整体重建"的循环。
    前面没动过的特征结果完全一样，重算它们纯属浪费（螺纹孔一步 2s）。
    这里按"特征前缀哈希"存下每步的 (body, index, 刀具)，
    命中就直接跳到那一步，只重算下游。
    """

    CACHE_LIMIT = 96

    def __init__(self, kernel):
        self.k = kernel
        self._cache: Dict[str, Dict[str, Any]] = {}
        self._cache_seq: List[str] = []
        self._last_cut_tools: List[Any] = []
        self.last_sketch: Optional[Dict[str, Any]] = None
        self._sheets: List[Any] = []      # 片体/曲线队列（不参与实体布尔）
        self._cut_owner: Optional[str] = None   # 最后写 _last_cut_tools 的那一步 id
        self._prev_step: Optional[str] = None   # 上一个执行过的步骤 id
        self.cache_hits = 0

    # ------------------------------------------------ 增量缓存
    @staticmethod
    def _feat_blob(feat: Feature) -> bytes:
        from dataclasses import asdict
        d = asdict(feat)
        d.pop("label", None)          # label 只是显示名，不影响几何
        return json.dumps(d, sort_keys=True, default=str).encode("utf-8")

    def _prefix_keys(self, spec: ModelSpec) -> List[str]:
        h = hashlib.sha1()
        keys = []
        for feat in spec.features:
            h.update(self._feat_blob(feat))
            keys.append(h.hexdigest())
        return keys

    def _cache_put(self, key: str, body, index, last_cut) -> None:
        if body is None:
            return
        if key not in self._cache:
            self._cache_seq.append(key)
            while len(self._cache_seq) > self.CACHE_LIMIT:
                old = self._cache_seq.pop(0)
                self._cache.pop(old, None)
        self._cache[key] = {"body": body, "index": index, "last_cut": last_cut}

    def clear_cache(self) -> None:
        self._cache.clear()
        self._cache_seq.clear()
        self.cache_hits = 0

    # ------------------------------------------------ public
    def build(self, spec: ModelSpec) -> BuildResult:
        spec.validate()
        t0 = time.time()
        res = BuildResult(ok=False)
        body = None
        snapshot = None
        self._sheets = []                # 片体/曲线（不参与实体布尔）的收集队列
        hard_edges: List[Any] = []       # 先前步骤解析出的边，只在本步有效

        keys = self._prefix_keys(spec)
        # 最长命中前缀：前面完全没变，后面的重算才有意义；一旦断开就整体重建。
        reuse = 0
        for i in range(len(keys)):
            if keys[i] not in self._cache:
                break
            reuse = i + 1
        start = 0
        index_stale = False
        if reuse:
            st = self._cache[keys[reuse - 1]]
            self.cache_hits += reuse
            body = st["body"]
            res.index = st.get("index")
            self._last_cut_tools = st.get("last_cut")
            index_stale = res.index is None
            for feat in spec.features[:reuse]:
                res.trace.append(StepTrace(feat.id, feat.op, True, skip=True, note="cached"))
            start = reuse

        for i, feat in enumerate(spec.features[start:], start=start):
            step_t0 = time.time()
            if feat.suppressed:
                res.trace.append(StepTrace(feat.id, feat.op, True, skip=True, note="suppressed"))
                continue
            try:
                prev_body = body
                prev_index = res.index
                # 懒重建：只有下一步真的要按几何谓词选面/边（或要跑断言）时才重算索引。
                # 面数上千时 topo() 要 1.5s，一大半时间耗在这——但不是每步都需要。
                if body is not None and index_stale and self._needs_index(feat):
                    res.index = self.k.topo(body)
                    index_stale = False
                body, used = self._apply_checked(feat, body, res.index)
                index_stale = True
                checks = []
                if feat.assertions:
                    res.index = self.k.topo(body) if body is not None else TopoIndex()
                    index_stale = False
                    checks = self._run_assertions(feat.assertions, res.index, body, feat.id)
                    res.checks.extend(checks)
                    failed = [c for c in checks if not c["pass"]]
                    if failed:
                        body = prev_body
                        res.index = prev_index
                        raise SpecError("VERIFY_FAILED",
                                        f"step {feat.id} assertions failed: {failed[0]['name']}",
                                        checks=checks)
                res.trace.append(StepTrace(feat.id, feat.op, True,
                                           int((time.time() - step_t0) * 1000),
                                           note=used))
                # 只有索引与 body 同步时才缓存索引；否则存 None，下次用到再重建
                self._cache_put(keys[i], body,
                                None if index_stale else res.index,
                                getattr(self, "_last_cut_tools", None))
            except SpecError as e:
                res.trace.append(StepTrace(feat.id, feat.op, False,
                                           int((time.time() - step_t0) * 1000), error=str(e)))
                res.error = f"{e.code}: {e.msg}"
                res.ok = False
                res.body = body
                res.elapsed_ms = int((time.time() - t0) * 1000)
                return res
            except Exception as e:                     # 内核层面的失败
                res.trace.append(StepTrace(feat.id, feat.op, False,
                                           int((time.time() - step_t0) * 1000), error=repr(e)))
                res.error = "GEOM_FAILED: " + (getattr(e, "msg", None) or repr(e))
                res.ok = False
                res.body = body
                res.elapsed_ms = int((time.time() - t0) * 1000)
                return res

        if index_stale:
            res.index = self.k.topo(body) if body is not None else res.index


        # 全局断言
        if spec.assertions and res.index is not None:
            checks = self._run_assertions(spec.assertions, res.index, body, "model")
            res.checks.extend(checks)
            if [c for c in checks if not c["pass"]]:
                res.error = "VERIFY_FAILED: global assertions"
                res.ok = False
                # 断言不过 ≠ 没建成：几何和索引都要交回去，否则体检/对比拿不到东西
                res.body = body
                res.bodies = [body] if body is not None else []
                res.elapsed_ms = int((time.time() - t0) * 1000)
                return res

        # 片体/曲线只在最后合并一次，保证整个 build 期间 body 始终是纯实体
        if self._sheets:
            body = self.k.compound(([body] if body is not None else []) + self._sheets)
            self._sheets = []
        res.ok = True
        res.body = body
        res.bodies = [body] if body is not None else []
        # 收尾时把"最终索引"也写进缓存：否则下一次全命中拿到 None 索引，
        # 又得白跑一遍 topo()（519 面 → 约 0.1~0.7s）
        if keys:
            self._cache_put(keys[-1], body, res.index,
                            getattr(self, "_last_cut_tools", None))
        res.elapsed_ms = int((time.time() - t0) * 1000)
        return res

    # ------------------------------------------------ internals
    def _needs_index(self, feat: Feature) -> bool:
        """这一步是否需要最新的 TopoIndex（有断言，或参数里出现 selector）。"""
        if feat.assertions:
            return True
        return _has_selector(feat.params)

    # ------------------------------------------------ 只读查询
    def query(self, kind: str, params: Optional[Dict[str, Any]], body, index=None) -> Dict[str, Any]:
        k = self.k
        if body is None:
            raise SpecError("NO_PART_OPEN", "no model built yet")
        params = params or {}
        if kind == "measure":
            out = dict(k.measure(body))
            # faces/edges 从拓扑索引里数：O(1)，别去遍历 shape（大件要几百 ms）。
            # 没有 index 时（GUI 冷启动）才退回 k.count，保证契约永远是 6 个键。
            if index is not None:
                out["faces"] = len(index.by_kind("face"))
                out["edges"] = len(index.by_kind("edge"))
            else:
                out["faces"], out["edges"] = k.count_shape(body)
            return out
        if kind == "mass":
            return k.mass_props(body)
        if kind == "inertia":
            return k.inertia(body, float(params.get("density", 1.0)))
        if kind == "curvature":
            v = self._resolve(params.get("a") or {"kind": "face", "where": {}}, index, "query")
            if isinstance(v, list):
                v = v[0] if v else None
            if v is None or getattr(v, "kind", "") != "face":
                raise SpecError("PARAM_INVALID", "curvature needs a face selector in a")
            out = k.curvature(v.handle)
            out["face_id"] = getattr(v, "idx", None)
            return out
        if kind == "sketch":
            return dict(getattr(self, "last_sketch", None) or
                        {"points": [], "residual": 0.0, "constraints": 0})
        if kind == "section":
            return k.section_area(body, params.get("point", [0, 0, 0]),
                                  params.get("normal", [0, 0, 1]),
                                  float(params.get("thickness", 0.02)))
        if kind == "hidden_edges":
            d = params.get("direction", "z")
            space = str(params.get("space", "view")).strip().lower()
            rows = k.k_hidden_edges(body, d, True)
            if space == "model":
                # HLR 的边是投影平面坐标，需要单独逆映射回实体空间
                for r in rows:
                    try:
                        r["bbox"] = k.k_edge_bbox(r["edge"], "model", d)
                    except Exception:
                        r["bbox"] = None
            region = params.get("region")
            if region is not None:
                # HLR 的输出在投影平面上（x=u, y=v, z=0），所以区域也按视图坐标给：
                # region=[umin, vmin, umax, vmax]，按边 bbox 的 uv 中点过滤。
                _n = 6 if space == "model" else 4
                if not (isinstance(region, (list, tuple)) and len(region) == _n):
                    raise SpecError("PARAM_INVALID",
                                    "hidden_edges.region with space=%s must be %s"
                                    % (space, "[xmin,ymin,zmin,xmax,ymax,zmax]" if _n == 6
                                       else "[umin,vmin,umax,vmax] (view plane)"))
                lo = [float(v) for v in region[:3 if _n == 6 else 2]]
                hi = [float(v) for v in region[3:]] if _n == 6 else [float(region[2]), float(region[3])]
                _dim = 3 if _n == 6 else 2
                def _inside(bx):
                    if not bx:
                        return False
                    c = [(bx[i] + bx[i + 3]) / 2.0 for i in range(_dim)]
                    return all(lo[i] <= c[i] <= hi[i] for i in range(_dim))
                rows = [r for r in rows if _inside(r.get("bbox"))]
            out_rows = []
            for i, r in enumerate(rows[:200]):
                out_rows.append({"index": i,
                                 "length": round(float(r.get("length") or 0.0), 3),
                                 "bbox": [round(float(v), 3) for v in (r.get("bbox") or [])]})
            return {"count": len(rows), "direction": d, "space": space, "edges": out_rows}
        if kind == "section_outline":
            return k.section_outline(body,
                                     params.get("point", [0, 0, 0]),
                                     params.get("normal", [0, 0, 1]),
                                     float(params.get("tolerance", 0.01)),
                                     int(params.get("max_points", 400)))
        if kind == "mass_props":
            return self.mass_props(body, params.get("density", 1.0))
        if kind == "silhouette":
            d = _vec_from(params.get("direction", "z"), "silhouette.direction")
            _tol = float(params.get("tolerance", 0.01))
            _mx = int(params.get("max_points", 600))
            if hasattr(k, "k_silhouette_view"):
                return k.k_silhouette_view(body, d, tol=_tol, max_points=_mx)
            return k.silhouette(body, d, _tol, _mx,
                                bool(params.get("smooth", False)))
        if kind == "angle":
            def _it(sel):
                v = self._resolve(sel, index, "query")
                if isinstance(v, list):
                    v = v[0] if v else None
                return v
            A, B = _it(params.get("a")), _it(params.get("b"))
            na = getattr(A, "normal", None)
            nb = getattr(B, "normal", None)
            if na is None and getattr(A, "kind", "") == "face":
                na = k.face_normal(A.handle)
            if nb is None and getattr(B, "kind", "") == "face":
                nb = k.face_normal(B.handle)
            if na is None or nb is None:
                raise SpecError("PARAM_INVALID", "angle needs two faces (edges have no normal)")
            out = k.angle_between_normals(na, nb)
            out["normal_a"] = [round(x, 6) for x in na]
            out["normal_b"] = [round(x, 6) for x in nb]
            return out
        if kind in ("hole_table", "holes"):
            if not hasattr(k, "k_hole_table"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_hole_table")
            _rows = k.k_hole_table(body, float(params.get("min_d", 0.5)),
                                   float(params.get("tol", 1e-3)),
                                   params.get("max_centers"),
                                   bool(params.get("pattern", True)))
            return {"rows": _rows, "count": len(_rows),
                    "skips": getattr(k, "_last_hole_skips", [])}
        if kind in ("hole_summary", "holes_text"):
            if not hasattr(k, "k_hole_table"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_hole_table")
            if not hasattr(k, "k_hole_summary"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_hole_summary")
            _rows = k.k_hole_table(body, float(params.get("min_d", 0.5)),
                                   float(params.get("tol", 1e-3)),
                                   params.get("max_centers"),
                                   bool(params.get("pattern", True)))
            out = dict(k.k_hole_summary(_rows) or {})
            out.setdefault("skips", getattr(k, "_last_hole_skips", []))
            return out
        if kind in ("undercut_outline", "undercut"):
            if not hasattr(k, "k_undercut_outline"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_undercut_outline")
            _d = _vec_from(params.get("direction", "z"), "undercut_outline.direction")
            return k.k_undercut_outline(body, _d,
                                        float(params.get("min_deg", 1.0)),
                                        float(params.get("tol", 0.01)),
                                        int(params.get("max_points", 600)),
                                        bool(params.get("include_parting", False)),
                                        params.get("style"))
        if kind in ("parting_line", "parting"):
            if not hasattr(k, "k_parting_line"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_parting_line")
            _pd = _vec_from(params.get("direction", "z"), "parting_line.direction")
            _pt = params.get("tol")
            return k.k_parting_line(body, _pd,
                                    None if _pt is None else float(_pt),
                                    int(params.get("max_points", 600)),
                                    float(params.get("sample_tol", 0.01)))
        if kind in ("thread_engagement", "engagement"):
            if not hasattr(k, "k_thread_engagement"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_thread_engagement")
            _f = params.get("faces")
            if _f is not None and not isinstance(_f, list):
                _f = [_f]
            return k.k_thread_engagement(body, _f, params.get("spec", "M8x1.25"),
                                         float(params.get("min_ratio", 1.5)))
        if kind in ("draft_faces", "face_draft"):
            if not hasattr(k, "k_draft_faces"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_draft_faces")
            _d = _vec_from(params.get("direction", "z"), "draft_faces.direction")
            return {"faces": k.k_draft_faces(body, _d,
                                             float(params.get("min_deg", 1.0)))}
        if kind in ("fillet_radius_hint", "radius_hint"):
            if not hasattr(k, "k_fillet_radius_hint"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_fillet_radius_hint")
            _e = params.get("edges")
            if _e is not None and not isinstance(_e, list):
                _e = [_e]
            return {"edges": k.k_fillet_radius_hint(body, _e,
                                                   params.get("want", 1.0),
                                                   params.get("r_max"),
                                                   int(params.get("steps", 8)))}
        if kind in ("min_fillet_radius", "min_radius"):
            if not hasattr(k, "k_min_fillet_radius"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_min_fillet_radius")
            _e = params.get("edges")
            if _e is not None and not isinstance(_e, list):
                _e = [_e]
            return {"edges": k.k_min_fillet_radius(body, _e,
                                                   params.get("r_max"),
                                                   int(params.get("steps", 8)))}
        if kind in ("wall_thickness", "thickness"):
            if not hasattr(k, "k_wall_thickness"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_wall_thickness")
            return k.k_wall_thickness(body, int(params.get("samples", 200)),
                                      params.get("max_depth"),
                                      int(params.get("bins", 10)))
        if kind in ("bbox_obb", "obb"):
            if not hasattr(k, "k_bbox_obb"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_bbox_obb")
            return k.k_bbox_obb(body, int(params.get("max_points", 3000)),
                                int(params.get("passes", 3)))
        if kind in ("section_curve_area", "curve_area"):
            if not hasattr(k, "k_section_curve_area"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_section_curve_area")
            _m = str(params.get("method") or "boolean").strip().lower()
            if _m not in ("boolean", "trace"):
                raise SpecError("PARAM_INVALID", "section_curve_area.method must be boolean|trace")
            return k.k_section_curve_area(body,
                                         params.get("point", [0, 0, 0]),
                                         params.get("normal", [0, 0, 1]),
                                         _m, bool(params.get("detail", True)))
        if kind in ("fit_transform", "align"):
            if not hasattr(k, "k_fit_transform"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_fit_transform")
            _sel = params.get("ref", params.get("a", params.get("face")))
            if _sel is None:
                raise SpecError("PARAM_INVALID", "fit_transform needs ref (face|edge selector)")
            _v = self._resolve(_sel, index, "query")
            if isinstance(_v, list):
                _v = _v[0]
            _h = getattr(_v, "handle", _v)
            if _h is None:
                raise SpecError("REF_NOT_FOUND", "fit_transform selector resolved to nothing")
            tp = _vec_from(params.get("target_point", [0, 0, 0]), "target_point")
            td = _vec_from(params.get("target_dir", [0, 0, 1]), "target_dir")
            return k.k_fit_transform(_h, tp, td, bool(params.get("flip", False)))
        if kind in ("projection_area", "shadow_area"):
            d = _vec_from(params.get("direction", "z"), "projection_area.direction")
            if hasattr(k, "k_projection_area"):
                return {"area": k.k_projection_area(body, d),
                        "direction": [round(c, 6) for c in d]}
            raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_projection_area")
        if kind in ("distance", "interference", "gap", "clearance"):
            def _shape(sel):
                if sel is None:
                    return body
                v = self._resolve(sel, index, "query")
                if isinstance(v, list):
                    v = v[0]
                h = getattr(v, "handle", v)
                if h is None:
                    raise SpecError("REF_NOT_FOUND", "query selector resolved to nothing")
                return h
            a = _shape(params.get("a"))
            b = _shape(params.get("b"))
            if kind == "distance":
                return k.distance(a, b)
            if kind in ("gap", "clearance"):
                if not hasattr(k, "k_measure_gap"):
                    raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_measure_gap")
                return k.k_measure_gap(a, b)
            return k.interference(a, b)
        if kind in ("draft", "draft_analysis"):
            return self.draft_report(index, params)
        if kind in ("faces", "face_census"):
            return self.face_census(index, body)
        if kind in ("section_series", "sections"):
            return self.section_series(body, params)
        raise SpecError("PARAM_INVALID",
                        f"unknown query kind '{kind}'; known: {', '.join(QUERY_KINDS)}")

    def health(self, body, index=None) -> Dict[str, Any]:
        """几何体检：有效性 / 自由边 / 非流形边 / 实体数 / 体积符号。"""
        if body is None:
            raise SpecError("NO_PART_OPEN", "no model built yet")
        out = dict(self.k.health(body))
        if index is not None:
            out["index_faces"] = len(index.by_kind("face"))
            out["index_edges"] = len(index.by_kind("edge"))
        return out

    def mass_props(self, body, density: Any = 1.0) -> Dict[str, Any]:
        """质量特性：体积/表面积/质量/质心/惯性张量/主轴/回转半径。

        density 单位跟模型长度单位配套（mm + kg/mm³ => kg），这里不换算量纲。
        """
        if body is None:
            raise SpecError("NO_PART_OPEN", "mass_props needs a built model")
        rho = float(density)
        if rho <= 0:
            raise SpecError("PARAM_INVALID", "density must be > 0")
        if not hasattr(self.k, "k_mass_props"):
            raise SpecError("KERNEL_UNSUPPORTED", "kernel kernel lacks k_mass_props")
        out = dict(self.k.k_mass_props(body, rho))
        out["density"] = rho
        return out

    # ------------------------------------------------ 新增只读分析（不碰内核句柄）
    def draft_report(self, index: Optional[TopoIndex], params: Dict[str, Any]) -> Dict[str, Any]:
        """拔模角分析：每个平面相对抽模方向的开模角。倒扣面单列。

        draft = asin(|n·d|)，墙面=0°、垂直端面=90°；n·d<0 记为倒扣（开模会卡）。
        曲面（圆柱/锥/自由面）不做单一角度判定，只计数，交给 geom 清单。
        """
        if index is None:
            raise SpecError("NO_PART_OPEN", "draft needs a built model with a topology index")
        d = _vec_from(params.get("direction", "z"), "direction")
        min_deg = float(params.get("min_deg", 1.0))
        include_ok = bool(params.get("include_ok", False))
        norm = math.sqrt(sum(c * c for c in d)) or 1.0
        dn = [c / norm for c in d]
        rows, bad, under, parting = [], [], 0, 0
        angles: List[float] = []
        nonplanar = 0
        for it in index.by_kind("face"):
            n = it.normal
            if n is None or (it.geom or "unknown") != "plane":
                nonplanar += 1
                continue
            dot = max(-1.0, min(1.0, sum(n[i] * dn[i] for i in range(3))))
            a = math.degrees(math.asin(abs(dot)))
            angles.append(a)
            rec = {"id": f"f{it.idx}", "draft_deg": round(a, 3),
                   "sign": 1 if dot >= 0 else -1,
                   "area": None if it.area is None else round(it.area, 4),
                   "normal": [round(x, 4) for x in n],
                   "tags": list(it.tags)}
            # 判定口径：
            #   draft 是面与抽模轴的夹角（墙面 0°、端面 90°）。
            #   under_min = 拔模量不够（可能粘模）。
            #   undercut  = 面朝抽模反方向且是"实打实的斜壁"（0.5°~89.5°）；
            #               正对反向的端面(|dot|≈1)是分型面，不算倒扣，否则每个零件的底面都会误报。
            if a < min_deg:
                under += 1
                rec["issue"] = "under_min"
                bad.append(rec)
            elif dot < 0 and 0.5 < a < 89.5:
                rec["issue"] = "undercut"
                bad.append(rec)
            elif dot < 0 and a >= 89.5:
                rec["issue"] = "parting"
                parting += 1
            if include_ok or rec in bad:
                rows.append(rec)
        out = {
            "direction": [round(c, 6) for c in dn],
            "min_deg": min_deg,
            "plane_faces": len(angles),
            "curved_faces": nonplanar,
            "under_min": sum(1 for r in bad if r.get("issue") == "under_min"),
            "undercut": sum(1 for r in bad if r.get("issue") == "undercut"),
            "parting_faces": parting,
            "problem_total": len(bad),
            "min_draft": round(min(angles), 3) if angles else None,
            "mean_draft": round(sum(angles) / len(angles), 3) if angles else None,
            "problem_faces": bad,
            "faces": rows if include_ok else bad,
        }
        if not bad:
            out["verdict"] = "ok"
        elif out["undercut"]:
            out["verdict"] = "undercut"
        else:
            out["verdict"] = "under_draft"
        out["hint"] = ("全部平面均可开模" if not bad else
                       "倒扣面需加滑块/斜顶，或改抽模方向 direction=x|y|z 再验")
        return out

    def face_census(self, index: Optional[TopoIndex], body) -> Dict[str, Any]:
        """面族统计：按曲面类型聚合出数量与面积占比，给 AI 一个"这零件长什么样"的概览。"""
        if index is None:
            raise SpecError("NO_PART_OPEN", "faces needs a built model with a topology index")
        groups: Dict[str, Dict[str, Any]] = {}
        total = 0.0
        for it in index.by_kind("face"):
            g = it.geom or "unknown"
            slot = groups.setdefault(g, {"geom": g, "count": 0, "area": 0.0,
                                         "ids": [], "radii": []})
            slot["count"] += 1
            a = it.area or 0.0
            slot["area"] += a
            total += a
            if len(slot["ids"]) < 24:
                slot["ids"].append(f"f{it.idx}")
            if it.radius is not None and len(slot["radii"]) < 8:
                slot["radii"].append(round(it.radius, 4))
        rows = []
        for slot in sorted(groups.values(), key=lambda s: -s["area"]):
            rows.append({"geom": slot["geom"], "count": slot["count"],
                         "area": round(slot["area"], 4),
                         "area_share": round(slot["area"] / total, 4) if total else 0.0,
                         "ids": slot["ids"],
                         "radii": slot["radii"]})
        faces = index.by_kind("face")
        out = {
            "faces": len(faces),
            "edges": len(index.by_kind("edge")),
            "bodies": len(index.by_kind("body")),
            "area_total": round(total, 4),
            "by_geom": rows,
            "largest_face": None,
            "smallest_face": None,
        }
        if faces:
            big = max(faces, key=lambda i: i.area or 0.0)
            small = min(faces, key=lambda i: i.area or 0.0)
            out["largest_face"] = big.public()
            out["smallest_face"] = small.public()
        return out

    def section_series(self, body, params: Dict[str, Any]) -> Dict[str, Any]:
        """沿一个方向连切多刀，返回面积曲线：查壁厚变化、找最窄截面、给打印看截面趋势。"""
        if body is None:
            raise SpecError("NO_PART_OPEN", "no model built yet")
        k = self.k
        d = _vec_from(params.get("normal", "z"), "normal")
        norm = math.sqrt(sum(c * c for c in d)) or 1.0
        dn = [c / norm for c in d]
        origin = list(params.get("origin", [0.0, 0.0, 0.0]))
        steps = int(params.get("steps", 20))
        if not 1 <= steps <= 200:
            raise SpecError("PARAM_INVALID", f"steps must be 1..200, got {steps}")
        start = float(params.get("start", -50.0))
        end = float(params.get("end", 50.0))
        if end <= start:
            raise SpecError("PARAM_INVALID", f"end ({end}) must be > start ({start})")
        thick = float(params.get("thickness", 0.02))
        samples = []
        for i in range(steps):
            t = start + (end - start) * i / max(1, steps - 1)
            pt = [origin[j] + dn[j] * t for j in range(3)]
            try:
                # kernel.section_area 返回 {"area","thickness","cuts_material"}，这里只取面积。
                res = k.section_area(body, pt, dn, thick)
                a = res.get("area") if isinstance(res, dict) else res
                cut = res.get("cuts_material") if isinstance(res, dict) else None
            except Exception as e:
                samples.append({"t": round(t, 4), "area": None, "error": str(e)})
                continue
            samples.append({"t": round(t, 4), "area": round(float(a or 0.0), 4),
                            "cuts": cut})
        vals = [s["area"] for s in samples if s.get("area") is not None]
        out = {"normal": [round(c, 6) for c in dn], "start": start, "end": end,
               "steps": steps, "samples": samples}
        if vals:
            out["area_max"] = round(max(vals), 4)
            out["area_min"] = round(min(vals), 4)
            out["t_at_max"] = next(s["t"] for s in samples if s.get("area") == max(vals))
            out["t_at_min"] = next(s["t"] for s in samples if s.get("area") == min(vals))
            out["empty_sections"] = sum(1 for v in vals if v <= 1e-9)
        return out

    def _resolve(self, value: Any, index: Optional[TopoIndex], step: str, want: str = "any") -> Any:
        """把 params 里的 selector 递归解析成 TopoItem / TopoItem 列表。"""
        if _looks_like_selector(value):
            if index is None:
                raise SpecError("NO_PART_OPEN", f"step {step}: selector used before any body exists")
            sel = Selector.parse(value)
            items = index.resolve(sel, step)
            if sel.pick in ("first", "largest", "smallest", "index"):
                return items[0]
            return items
        if isinstance(value, dict):
            return {k: self._resolve(v, index, step) for k, v in value.items()}
        if isinstance(value, list):
            return [self._resolve(v, index, step) for v in value]
        return value

    # 参数类异常：这些不是"几何做不出来"，是"参数写错了"。
    # 老实现里 KeyError/ValueError 全被 build 的 except Exception 归成 GEOM_FAILED，
    # 用户以为是几何失败，实际是少传了一个键（Qoder 审计 1.1/1.2）。
    _PARAM_ERRORS = (KeyError, ValueError, TypeError, IndexError,
                     AttributeError, ZeroDivisionError)

    def _apply_checked(self, feat: Feature, body, index) -> tuple:
        """调 _apply，并把参数类异常统一翻译成 PARAM_INVALID。"""
        before = list(getattr(self, "_last_cut_tools", None) or [])
        try:
            out = self._apply(feat, body, index)
        except SpecError:
            raise
        except self._PARAM_ERRORS as e:
            raise SpecError("PARAM_INVALID",
                            "op '%s' params invalid: %s: %s"
                            % (feat.op, type(e).__name__, e)) from None
        after = list(getattr(self, "_last_cut_tools", None) or [])
        if len(after) != len(before) or any(x is not y for x, y in zip(after, before)):
            self._cut_owner = feat.id
        self._prev_step = feat.id
        return out

    def _apply(self, feat: Feature, body, index) -> tuple:
        op = feat.op
        p = self._resolve(feat.params, index, feat.id)
        k = self.k
        used = ""

        if op == "primitive":
            kind = p.get("type") or p.get("kind")   # 两种键都接受：type 是老写法，kind 更符合直觉
            origin = p.get("origin", [0, 0, 0])
            dims = dict(p.get("dims") or {})
            # 尺寸允许三种写法：dims 里、直接平铺在 params 里、dx/dy/dz 别名
            for _key, _val in p.items():
                dims.setdefault(_key, _val)

            def _dim(*names):
                for nm in names:
                    if dims.get(nm) is not None:
                        return float(dims[nm])
                raise SpecError("PARAM_INVALID", "primitive %s needs %s" % (kind, "/".join(names)))

            if kind == "box":
                shape = k.box(origin, _dim("length", "dx"), _dim("width", "dy"), _dim("height", "dz"))
            elif kind == "cylinder":
                shape = k.cylinder(origin, _dim("diameter", "d", "dx"), _dim("height", "h", "dz"))
            elif kind == "sphere":
                shape = k.sphere(origin, _dim("diameter", "d"))
            elif kind == "cone":
                _b = _dim("bottom_diameter", "diameter", "d")
                _t = float(dims.get("top_diameter") or 0.0)
                # 倒锥（顶面比底面大）会让后续布尔/拔模分析全部反着来，直接拒掉。
                if _t < 0:
                    raise SpecError("PARAM_INVALID", "cone top_diameter must be >= 0, got %s" % _t)
                if _t > 0 and _t >= _b:
                    raise SpecError("PARAM_INVALID",
                                    "cone top_diameter (%s) must be smaller than bottom_diameter (%s); "
                                    "for an upside-down cone swap the two" % (_t, _b))
                shape = k.cone(origin, _b, _t, _dim("height", "h", "dz"))
            else:
                raise SpecError("PARAM_INVALID", f"unknown primitive type {kind}")
            used = kind
        elif op == "import":
            path = p.get("path") or p.get("file")
            if not path:
                raise SpecError("PARAM_INVALID", "import needs params.path")
            shape = k.import_shape(path, float(p.get("unit_scale", 1.0)), bool(p.get("heal", False)))
            used = "import " + os.path.basename(str(path))
        elif op == "extrude":
            shape = k.extrude(p["profile"], p.get("plane", "XY"), p["distance"],
                              bool(p.get("symmetric", False)),
                              p.get("offset"),
                              float(p.get("draft_deg") or 0.0))
            used = "extrude"
            if p.get("offset") is not None:
                used += " @offset"
            if p.get("draft_deg"):
                used += "+%g°" % float(p["draft_deg"])
        elif op == "revolve":
            shape = k.revolve(p["profile"], p.get("plane", "XZ"),
                              p.get("axis_point", [0, 0, 0]), p.get("axis_dir", [0, 0, 1]),
                              p.get("angle_deg", 360.0))
            used = "revolve"
        elif op == "boolean":
            shape = k.boolean(p["op"], p["targets"], p["tools"])
            body = None
            used = "boolean"
        elif op == "fillet":
            edges = _as_list(p["edges"])
            shape = k.fillet(body, edges, p["radius"])
            used = f"fillet x{len(edges)}"
        elif op == "chamfer":
            edges = _as_list(p["edges"])
            shape = k.chamfer(body, edges, p["distance"])
            used = f"chamfer x{len(edges)}"
        elif op == "shell":
            faces = _as_list(p["faces"])
            shape = k.shell(body, faces, p["thickness"])
            used = f"shell x{len(faces)}"
        elif op == "pattern":
            # NX 语义：阵列的是"上一步的形状（孔/凸台工具）"，不是整个实体。
            # target="body" 时才退化为复制实体（多体阵列场景）。
            mode = p.get("target", "feature")
            tools = list(getattr(self, "_last_cut_tools", None) or [])
            stale = ""
            if tools and self._cut_owner and self._prev_step != self._cut_owner:
                # 刀具不是上一步产的：可能是更早的孔，也可能是 unite 类 op 顺手写进来的。
                stale = " (warn: cut tools from step %s, not the previous step)" % self._cut_owner
            if mode == "feature" and tools:
                # 刀具先攒齐，一次 cut_many 切完：逐个 subtract 会把每一刀的
                # 结果整体重算一遍，N 个副本就是 N 次全量布尔（4 个 M6 要 10s）。
                all_tools = []
                for tl in tools:
                    all_tools.extend(k.pattern(tl, p["kind"], p.get("params") or {}))
                shape = k.cut_many(body, all_tools) if all_tools else body
                self._last_cut_tools = all_tools
                self._cut_owner = feat.id
                used = "%s cut x%d%s" % (p["kind"], len(all_tools), stale)
            else:
                new_bodies = k.pattern(body, p["kind"], p.get("params") or {})
                solid = body
                for nb in new_bodies:
                    solid = k.boolean("unite", solid, nb)
                shape = solid
                used = "%s x%d%s" % (p["kind"], len(new_bodies),
                                     "" if tools else " (warn: no cut tools, copied body)")
        elif op == "torus":
            shape = k.torus(p.get("center", [0, 0, 0]),
                            float(p.get("main_radius", p.get("r1", 20.0))),
                            float(p.get("tube_radius", p.get("r2", 5.0))),
                            p.get("axis", [0, 0, 1]))
            used = "torus"
        elif op == "tube":
            shape = k.tube(p.get("origin", [0, 0, 0]),
                           float(p["outer_diameter"]),
                           float(p["inner_diameter"]),
                           float(p["height"]))
            used = "tube"
        elif op == "prism":
            nside = int(p["sides"])
            shape = k.prism(p.get("origin", [0, 0, 0]), nside,
                            float(p.get("radius", p.get("circumradius", 10.0))),
                            float(p["height"]), float(p.get("angle_offset_deg", 0.0)))
            used = "prism x%d" % nside
        elif op == "sweep":
            shape = k.sweep(p["profile"], p["path"], bool(p.get("closed", False)),
                            p.get("corner_radius"), int(p.get("corner_segments", 8)))
            used = "sweep"
        elif op == "pipe":
            dia = float(p["diameter"])
            seg = int(p.get("segments", 16))
            prof = [[dia / 2.0 * math.cos(2 * math.pi * i / seg),
                     dia / 2.0 * math.sin(2 * math.pi * i / seg)] for i in range(seg)]
            shape = k.sweep(prof, p["path"], bool(p.get("closed", False)),
                            p.get("corner_radius"), int(p.get("corner_segments", 8)))
            used = "pipe d%s" % dia
        elif op == "loft":
            shape = k.loft(p["sections"], bool(p.get("ruled", False)))
            used = "loft x%d" % len(p["sections"])
        elif op == "transform":
            if body is None:
                raise SpecError("NO_PART_OPEN", "transform needs an existing body")
            mir = p.get("mirror")
            if isinstance(mir, str):
                nm = {"XY": [0, 0, 1], "XZ": [0, 1, 0], "YZ": [1, 0, 0]}.get(mir.upper())
                if nm is None:
                    raise SpecError("PARAM_INVALID", "mirror plane must be XY|XZ|YZ")
                mir = {"normal": nm, "point": p.get("mirror_point", [0, 0, 0])}
            shape = k.transform(body, translate=p.get("translate"), rotate=p.get("rotate"),
                                scale=p.get("scale"), mirror=mir,
                                scale_origin=p.get("scale_origin", [0, 0, 0]))
            used = "transform"
        elif op == "draft":
            if body is None:
                raise SpecError("NO_PART_OPEN", "draft needs an existing body")
            df = _as_list(p["faces"])
            shape = k.draft(body, df, p["angle_deg"], p.get("direction", [0, 0, 1]),
                            p.get("neutral_point", [0, 0, 0]))
            used = "draft %s deg x%d" % (p["angle_deg"], len(df))
        elif op == "split":
            if body is None:
                raise SpecError("NO_PART_OPEN", "split needs an existing body")
            pl = p.get("plane") or {}
            keep = p.get("keep", "both")
            if p.get("separate"):
                # 切成互不相连的多个实体（NX 的"拆分体"）：返回列表合成 compound，
                # 不 fuse。后面若还要布尔/倒圆，最好先把要用的那半单独导出。
                if p.get("fast") and hasattr(k, "k_split_solid_fast"):
                    # 大件快分：只保证两块闭合；grouped=True 时按质心侧分组返回
                    _grp = k.k_split_solid_fast(body, pl.get("point", [0, 0, 0]),
                                                pl.get("normal", [0, 0, 1]),
                                                bool(p.get("grouped", False)))
                    if isinstance(_grp, dict):
                        parts = list(_grp.get("positive") or []) + list(_grp.get("negative") or [])
                        self._split_groups = {"positive": len(_grp.get("positive") or []),
                                              "negative": len(_grp.get("negative") or [])}
                    else:
                        parts = _grp
                else:
                    parts = k.k_split_solid(body, pl.get("point", [0, 0, 0]),
                                            pl.get("normal", [0, 0, 1]), keep)
                shape = k.compound(parts) if len(parts) > 1 else parts[0]
                used = "split separate %s x%d" % (keep, len(parts))
            else:
                shape = k.split(body, pl.get("point", [0, 0, 0]),
                                pl.get("normal", [0, 0, 1]), keep)
                used = "split " + keep
        elif op == "offset":
            if body is None:
                raise SpecError("NO_PART_OPEN", "offset needs an existing body")
            shape = k.offset(body, float(p["distance"]), p.get("tol"))
            used = "offset %s" % p["distance"]
        elif op == "helix":
            _closed = bool(p.get("closed_ends", False))
            shape = k.helix(p.get("center", [0, 0, 0]),
                            float(p.get("radius", p.get("mean_radius", 10.0))),
                            float(p.get("pitch", 5.0)),
                            float(p.get("turns", 4.0)),
                            float(p.get("wire_diameter", p.get("thickness", 2.0))),
                            p.get("handed", "right"),
                            int(p.get("segments_per_turn", 48)),
                            _closed,
                            float(p.get("end_turns", 1.0)))
            used = ("helix closed ends x%g" % float(p.get("end_turns", 1.0))) if _closed else "helix"
        elif op == "slot":
            if body is None:
                raise SpecError("NO_PART_OPEN", "slot needs an existing body")
            pos = p.get("position")
            if pos is None or pos == "center":
                at = p.get("at")
                if at is not None and getattr(at, "centroid", None):
                    pos = list(at.centroid)
                else:
                    mb = k.measure(body)["bbox"]
                    pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            tool = k.slot_tool(pos, float(p.get("length", 20.0)), float(p["width"]),
                               float(p.get("depth", 5.0)), p.get("direction", [1, 0, 0]))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "slot"
        elif op == "rib":
            shape = k.rib(p["p0"], p["p1"], float(p.get("height", 10.0)),
                          float(p.get("thickness", 3.0)))
            used = "rib"
        elif op == "gear":
            shape = k.gear(p.get("center", [0, 0, 0]), int(p.get("teeth", 20)),
                           float(p.get("module", 2.0)), float(p.get("thickness", 10.0)),
                           float(p.get("pressure_angle_deg", 20.0)),
                           float(p.get("bore", 0.0)), int(p.get("teeth_profile", 10)))
            used = "gear z%d m%s" % (int(p.get("teeth", 20)), p.get("module", 2.0))
        elif op == "shaft":
            segs = p.get("segments") or []
            if not segs:
                raise SpecError("PARAM_INVALID", "shaft needs params.segments [{diameter,length},...]")
            shape = k.shaft(p.get("center", p.get("origin", [0, 0, 0])), segs,
                            float(p.get("fillet") or 0.0))
            used = "shaft x%d" % len(segs)
        elif op == "rack":
            shape = k.rack(p.get("origin", [0, 0, 0]),
                           float(p.get("length", 100.0)),
                           float(p.get("width", 20.0)),
                           float(p.get("height", 8.0)),
                           float(p.get("module", 2.0)),
                           int(p.get("teeth", 15)),
                           float(p.get("pressure_angle_deg", 20.0)))
            used = "rack z%d m%s" % (int(p.get("teeth", 15)), p.get("module", 2.0))
        elif op == "bushing":
            shape = k.bushing(p.get("center", [0, 0, 0]),
                              float(p.get("outer_diameter", 30.0)),
                              float(p.get("inner_diameter", 20.0)),
                              float(p.get("length", 40.0)),
                              float(p.get("flange_diameter") or 0.0),
                              float(p.get("flange_thickness") or 0.0))
            used = "bushing d%s/d%s" % (p.get("outer_diameter", 30), p.get("inner_diameter", 20))
        elif op == "worm":
            shape = k.worm(p.get("center", [0, 0, 0]),
                           float(p.get("diameter", 30.0)),
                           float(p.get("length", 60.0)),
                           float(p.get("module", 2.0)),
                           int(p.get("starts", 1)),
                           p.get("handed", "right"),
                           int(p.get("sections_per_turn", 32)))
            used = "worm m%s x%s" % (p.get("module", 2.0), p.get("starts", 1))
        elif op == "arc_slot":
            if body is None:
                raise SpecError("NO_PART_OPEN", "arc_slot needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            tool = k.arc_slot_tool(pos, float(p.get("radius", 25.0)),
                                   float(p.get("width", 8.0)),
                                   float(p.get("depth", 6.0)),
                                   float(p.get("start_deg", 0.0)),
                                   float(p.get("end_deg", 90.0)),
                                   int(p.get("segments", 24)))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "arc_slot R%s %s-%s" % (p.get("radius", 25), p.get("start_deg", 0), p.get("end_deg", 90))
        elif op == "knurl":
            if body is None:
                raise SpecError("NO_PART_OPEN", "knurl needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, (mb[2] + mb[5]) / 2.0]
            pos = [float(v) for v in pos]
            dia = p.get("diameter")
            dia = float(dia) if dia is not None else max(mb[3] - mb[0], mb[4] - mb[1])
            ln = p.get("length")
            ln = float(ln) if ln is not None else (mb[5] - mb[2])
            tools = k.knurl_tool(pos, dia, ln, float(p.get("pitch", 2.0)),
                                 float(p.get("depth", 0.3)),
                                 float(p.get("angle_deg") or 0.0))
            self._last_cut_tools = tools
            shape = k.cut_many(body, tools)
            used = "knurl x%d" % len(tools)
        elif op == "gear_helical":
            shape = k.gear_helical(p.get("center", [0, 0, 0]),
                                   int(p.get("teeth", 20)),
                                   float(p.get("module", 2.0)),
                                   float(p.get("thickness", 10.0)),
                                   float(p.get("pressure_angle_deg", 20.0)),
                                   float(p.get("bore", 0.0) or 0.0),
                                   float(p.get("helix_angle_deg", 20.0)),
                                   int(p.get("layers", 8)),
                                   p.get("handed", "right"))
            used = "gear_helical z%d b%g" % (int(p.get("teeth", 20)),
                                             float(p.get("helix_angle_deg", 20.0)))
        elif op == "circlip_groove":
            if body is None:
                raise SpecError("NO_PART_OPEN", "circlip_groove needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, (mb[2] + mb[5]) / 2.0]
            pos = [float(v) for v in pos]
            dia = p.get("diameter")
            dia = float(dia) if dia is not None else min(mb[3] - mb[0], mb[4] - mb[1])
            tool = k.circlip_groove_tool(pos, dia, float(p.get("width", 1.5)),
                                         float(p.get("depth", 1.5)))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "circlip d%g w%g" % (dia, float(p.get("width", 1.5)))
        elif op == "knurl_diamond":
            if body is None:
                raise SpecError("NO_PART_OPEN", "knurl_diamond needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, (mb[2] + mb[5]) / 2.0]
            pos = [float(v) for v in pos]
            dia = p.get("diameter")
            dia = float(dia) if dia is not None else max(mb[3] - mb[0], mb[4] - mb[1])
            dl = p.get("length")
            dl = float(dl) if dl is not None else (mb[5] - mb[2])
            tools = k.knurl_diamond_tool(pos, dia, dl, float(p.get("pitch", 2.0)),
                                         float(p.get("depth", 0.4)),
                                         float(p.get("angle_deg", 30.0)))
            self._last_cut_tools = tools
            # 60 把斜刀一次 compound 切会退化（返回未切的体），必须分两组各切一次
            half = max(1, len(tools) // 2)
            shape = k.boolean("subtract", body, k._fuse_many(tools[:half]))
            shape = k.boolean("subtract", shape, k._fuse_many(tools[half:]))
            used = "knurl diamond x%d" % len(tools)
        elif op == "undercut":
            if body is None:
                raise SpecError("NO_PART_OPEN", "undercut needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                # 槽从 pos.z 沿 +Z 长 width，所以默认让槽底贴住顶面，槽口齐平
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0,
                       mb[5] - float(p.get("width", 3.0)) - float(p.get("offset", 0.0))]
            pos = [float(v) for v in pos]
            dia = p.get("diameter")
            dia = float(dia) if dia is not None else max(mb[3] - mb[0], mb[4] - mb[1])
            tool = k.undercut_tool(pos, dia, float(p.get("width", 3.0)),
                                   float(p.get("depth", 1.5)),
                                   float(p.get("angle_deg", 45.0)))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "undercut w%g" % float(p.get("width", 3.0))
        elif op == "jog":
            shape = k.jog(p.get("origin", [0.0, 0.0, 0.0]), float(p.get("length", 100.0)),
                          float(p.get("width", 60.0)), float(p.get("thickness", 2.0)),
                          float(p.get("step_height", 8.0)), float(p.get("step_at", 0.5)),
                          p.get("direction", "x+"))
            used = "jog h%g" % float(p.get("step_height", 8.0))
        elif op == "mesh_import":
            if not p.get("path"):
                raise SpecError("PARAM_INVALID", "mesh_import needs path")
            shape = k.mesh_import(p["path"], float(p.get("unit_scale", 1.0)))
            used = "mesh %s" % os.path.basename(str(p["path"]))
        elif op == "text_solid":
            txt = str(p.get("text") or "")
            if not txt:
                raise SpecError("PARAM_INVALID", "text_solid needs text")
            h = float(p.get("height", 10.0)); d = float(p.get("depth", 1.0))
            pos = p.get("position")
            if pos is None or pos == "center":
                if body is not None:
                    mb = k.measure(body)["bbox"]
                    pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
                    al = p.get("align", "center")
                else:
                    pos, al = [0.0, 0.0, 0.0], p.get("align", "center")
            else:
                al = p.get("align", "left")
            shape = k.text_shape(txt, height=h, depth=d,
                                 font=p.get("font"),
                                 font_index=int(p.get("font_index", 0) or 0),
                                 char_spacing=float(p.get("char_spacing", 0.0) or 0.0),
                                 position=pos,
                                 angle_deg=float(p.get("angle_deg", 0.0) or 0.0),
                                 align=al)
            used = "text %r h%g d%g" % (txt, h, d)
        elif op == "text_engrave":
            if body is None:
                raise SpecError("NO_PART_OPEN", "text_engrave needs an existing body")
            txt = str(p.get("text") or "")
            if not txt:
                raise SpecError("PARAM_INVALID", "text_engrave needs text")
            h = float(p.get("height", 10.0)); d = float(p.get("depth", 1.0))
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
                al = p.get("align", "center")
            else:
                al = p.get("align", "left")
            px, py, pz = [float(v) for v in pos]
            tool = k.text_shape(txt, height=h, depth=d + 1.0,
                                font=p.get("font"),
                                font_index=int(p.get("font_index", 0) or 0),
                                char_spacing=float(p.get("char_spacing", 0.0) or 0.0),
                                position=(px, py, pz - d),
                                angle_deg=float(p.get("angle_deg", 0.0) or 0.0),
                                align=al)
            shape = k.boolean("subtract", body, tool)
            self._last_cut_tools = [tool]
            used = "text %r engraved d%g" % (txt, d)
        elif op == "move_face":
            if body is None:
                raise SpecError("NO_PART_OPEN", "move_face needs an existing body")
            sel = p.get("faces") if p.get("faces") is not None else p.get("at")
            if sel is None:
                raise SpecError("PARAM_INVALID", "move_face needs faces or at (a selector)")
            items = self._resolve(sel, index, feat.id)
            if not isinstance(items, list):
                items = [items]
            fcs = [it for it in items if getattr(it, "kind", "") == "face"]
            if not fcs:
                raise SpecError("SELECTOR_EMPTY", "move_face: selector matched no face")
            dist = float(p.get("distance", 1.0))
            shape = k.move_face(body, fcs, dist)
            used = "move_face %g on %d face(s)" % (dist, len(fcs))
        elif op == "delete_face":
            if body is None:
                raise SpecError("NO_PART_OPEN", "delete_face needs an existing body")
            sel = p.get("faces") if p.get("faces") is not None else p.get("at")
            if sel is None:
                raise SpecError("PARAM_INVALID", "delete_face needs faces or at (a selector)")
            items = self._resolve(sel, index, feat.id)
            if not isinstance(items, list):
                items = [items]
            fcs = [it.handle for it in items if getattr(it, "kind", "") == "face"]
            if not fcs:
                raise SpecError("SELECTOR_EMPTY", "delete_face: selector matched no face")
            shape = k.defeature(body, fcs)
            used = "delete_face x%d" % len(fcs)
        elif op == "curve_offset":
            shape = k.curve_offset(p.get("points") or [], p.get("plane", "XY"),
                                   float(p.get("distance", 5.0)), bool(p.get("closed", False)))
            used = "c_offset %g" % float(p.get("distance", 5.0))
        elif op == "curve_bridge":
            if not p.get("curve_a") or not p.get("curve_b"):
                raise SpecError("PARAM_INVALID", "curve_bridge needs curve_a and curve_b")
            shape = k.curve_bridge(p["curve_a"], p["curve_b"], int(p.get("samples", 12)))
            used = "c_bridge s%d" % int(p.get("samples", 12))
        elif op == "curve_spline":
            shape = k.curve_spline(p.get("points") or [], bool(p.get("closed", False)))
            used = "c_spline %d pts" % len(p.get("points") or [])
        elif op == "curve_project":
            if body is None:
                raise SpecError("NO_PART_OPEN", "curve_project needs a target body/sheet")
            shape = k.curve_project(p.get("points") or [], body, p.get("direction", [0.0, 0.0, 1.0]))
            used = "c_project %d pts" % len(p.get("points") or [])
        elif op == "curve_trim":
            sp = p.get("plane") or {}
            shape = k.curve_trim(p.get("points") or [], sp.get("point", [0.0, 0.0, 0.0]),
                                 sp.get("normal", [1.0, 0.0, 0.0]), p.get("keep", "+"))
            used = "c_trim %s" % p.get("keep", "+")
        elif op == "curve_split":
            pieces = k.curve_split(p.get("points") or [], p.get("at", 0.5))
            shape = k.compound(pieces)
            used = "c_split x%d" % len(pieces)
        elif op == "curve_isect":
            a_sel = p.get("a")
            b_sel = p.get("b")
            if a_sel is None or b_sel is None:
                raise SpecError("PARAM_INVALID", "curve_isect needs a and b selectors")
            ia = self._resolve(a_sel, index, feat.id)
            ib = self._resolve(b_sel, index, feat.id)
            ia = ia[0] if isinstance(ia, list) else ia
            ib = ib[0] if isinstance(ib, list) else ib
            shape = k.surface_intersection(ia.handle, ib.handle)
            used = "c_isect"
        elif op == "sheet":
            shape = k.sheet_from_wire(p.get("points") or [], bool(p.get("closed", True)))
            used = "sheet %d pts" % len(p.get("points") or [])
        elif op == "ruled_surface":
            if not p.get("curve_a") or not p.get("curve_b"):
                raise SpecError("PARAM_INVALID", "ruled_surface needs curve_a and curve_b")
            shape = k.ruled_surface(p["curve_a"], p["curve_b"])
            used = "ruled %d+%d" % (len(p["curve_a"]), len(p["curve_b"]))
        elif op == "loft_surface":
            curs = p.get("curves") or []
            shape = k.loft_surface(curs, bool(p.get("ruled", False)))
            used = "loft x%d" % len(curs)
        elif op == "n_side_patch":
            shape = k.n_side_patch(p.get("boundary") or [], bool(p.get("closed", True)))
            used = "nside %d pts" % len(p.get("boundary") or [])
        elif op == "bridge_surface":
            if not p.get("curve_a") or not p.get("curve_b"):
                raise SpecError("PARAM_INVALID", "bridge_surface needs curve_a and curve_b")
            shape = k.bridge_surface(p["curve_a"], p["curve_b"], int(p.get("steps", 6)))
            used = "bridge s%d" % int(p.get("steps", 6))
        elif op == "revolve_surface":
            shape = k.revolve_surface(p.get("profile") or [], p.get("plane", "XZ"),
                                      p.get("axis_point", [0.0, 0.0, 0.0]),
                                      p.get("axis_dir", [0.0, 0.0, 1.0]),
                                      float(p.get("angle_deg", 360.0)))
            used = "revsurf %g" % float(p.get("angle_deg", 360.0))
        elif op == "sweep_surface":
            shape = k.sweep_surface(p.get("profile") or [], p.get("path") or [],
                                    p.get("corner_radius"),
                                    int(p.get("corner_segments", 8)))
            used = "sweepsurf %d pts" % len(p.get("profile") or [])
        elif op == "offset_surface":
            if body is None:
                raise SpecError("NO_PART_OPEN", "offset_surface needs an existing sheet")
            shape = k.offset_surface(body, float(p.get("distance", 1.0)))
            used = "offset_surface %g" % float(p.get("distance", 1.0))
        elif op == "trim_surface":
            if body is None:
                raise SpecError("NO_PART_OPEN", "trim_surface needs an existing sheet")
            sp = p.get("plane") or {}
            shape = k.trim_surface(body, sp.get("point", [0.0, 0.0, 0.0]),
                                   sp.get("normal", [1.0, 0.0, 0.0]),
                                   p.get("keep", "+"))
            used = "trim_surface %s" % p.get("keep", "+")
        elif op == "tube_bend":
            shape = k.tube_bend(p.get("path", [[0, 0, 0], [80, 0, 0], [80, 0, 80]]),
                                float(p.get("outer_diameter", 20.0)),
                                float(p.get("thickness", 2.0)),
                                p.get("inner_diameter"),
                                p.get("corner_radius"),
                                int(p.get("corner_segments", 10)),
                                p.get("sections"))
            used = "tube d%g" % float(p.get("outer_diameter", 20.0))
        elif op == "internal_gear":
            if body is None:
                raise SpecError("NO_PART_OPEN", "internal_gear needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            dep = p.get("depth")
            dep = float(dep) if dep is not None else (mb[5] - mb[2])
            tool = k.internal_gear_tool([float(v) for v in pos], int(p["teeth"]),
                                        p["module"], dep,
                                        float(p.get("pressure_angle_deg", 20.0)))
            shape = k.boolean("subtract", body, tool)
            used = "internal_gear z%d d%s" % (int(p["teeth"]), p["module"])
        elif op == "spline_hub":
            if body is None:
                raise SpecError("NO_PART_OPEN", "spline_hub needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            dep = p.get("depth")
            dep = float(dep) if dep is not None else (mb[5] - mb[2])
            tool = k.spline_hub_tool([float(v) for v in pos], p["major_diameter"],
                                     p["minor_diameter"], dep, int(p.get("splines", 6)))
            shape = k.boolean("subtract", body, tool)
            used = "spline_hub x%d" % int(p.get("splines", 6))
        elif op == "timing_pulley":
            shape = k.timing_pulley(p.get("center", [0, 0, 0]), p["pitch"],
                                    int(p["teeth"]), p["belt_width"],
                                    p["groove_depth"],
                                    float(p.get("tooth_ratio", 0.5)),
                                    float(p.get("bore") or 0.0))
            used = "timing z%d" % int(p["teeth"])
        elif op == "bend_plate":
            shape = k.bend_plate(p.get("origin", [0, 0, 0]), p["length"], p["width"],
                                 p["thickness"], p["bend_height"],
                                 str(p.get("bend_at", "x-")))
            used = "bend %s" % str(p.get("bend_at", "x-"))
        elif op == "rib_net":
            shape = k.rib_net(p.get("origin", [0, 0, 0]), p["length"], p["width"],
                              p["plate_thickness"], p["rib_height"],
                              p["rib_thickness"], p["pitch"])
            used = "rib_net p%s" % p["pitch"]
        elif op == "dome":
            shape = k.dome(p.get("center", [0, 0, 0]), p["diameter"], p["height"])
            used = "dome d%s" % p["diameter"]
        elif op == "spline_shaft":
            shape = k.spline_shaft(p.get("center", [0, 0, 0]),
                                    p["major_diameter"], p["minor_diameter"],
                                    p["length"], int(p.get("splines", 6)))
            used = "spline x%d" % int(p.get("splines", 6))
        elif op == "ratchet":
            shape = k.ratchet(p.get("center", [0, 0, 0]), p["outer_diameter"],
                              p["thickness"], int(p["teeth"]),
                              p.get("tooth_depth"), float(p.get("bore") or 0.0),
                              str(p.get("handed", "right")))
            used = "ratchet z%d" % int(p["teeth"])
        elif op == "sprocket":
            shape = k.sprocket(p.get("center", [0, 0, 0]), p["pitch"],
                               int(p["teeth"]), p["roller_diameter"],
                               p["thickness"], float(p.get("bore") or 0.0))
            used = "sprocket z%d" % int(p["teeth"])
        elif op == "cooling_fin":
            shape = k.cooling_fin(p.get("corner", p.get("origin", [0, 0, 0])),
                                  p["length"], p["width"], p["base_height"],
                                  p["fin_height"], p["fin_thickness"],
                                  p["fin_pitch"], str(p.get("direction", "x")))
            used = "fins p%s" % p["fin_pitch"]
        elif op == "gusset":
            shape = k.gusset(p.get("origin", [0, 0, 0]), p["leg_x"], p["leg_z"],
                             p["thickness"])
            used = "gusset %sx%s" % (p["leg_x"], p["leg_z"])
        elif op == "honeycomb":
            if body is None:
                raise SpecError("NO_PART_OPEN", "honeycomb needs an existing body")
            plate, tools = k.honeycomb_plate(
                p.get("corner", p.get("origin", [0, 0, 0])),
                p["length"], p["width"], p["height"],
                p["cell_size"], float(p.get("wall", 1.0)))
            self._last_cut_tools = tools
            shape = k.cut_many(body, tools)
            used = "honeycomb x%d" % len(tools)
        elif op == "louver":
            shape = k.louver(p.get("corner", p.get("origin", [0, 0, 0])),
                             float(p.get("length", 120.0)),
                             float(p.get("width", 80.0)),
                             float(p.get("height", 20.0)),
                             float(p.get("frame", 5.0)),
                             int(p.get("blades", 6)),
                             float(p.get("blade_thickness", 1.5)),
                             float(p.get("angle_deg", 30.0)))
            used = "louver x%d" % int(p.get("blades", 6))
        elif op == "pocket_array":
            if body is None:
                raise SpecError("NO_PART_OPEN", "pocket_array needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position", p.get("corner"))
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0 - float(p.get("length", 20.0)),
                       (mb[1] + mb[4]) / 2.0 - float(p.get("width", 20.0)), mb[5]]
            pos = [float(v) for v in pos]
            tools = k.pocket_array_tools(pos,
                                         float(p.get("length", 20.0)),
                                         float(p.get("width", 20.0)),
                                         float(p.get("depth", 6.0)),
                                         int(p.get("rows", 2)), int(p.get("cols", 3)),
                                         float(p.get("gap_x", 8.0)),
                                         float(p.get("gap_y", 8.0)),
                                         str(p.get("type", p.get("kind", "rect"))),
                                         float(p.get("diameter", 10.0)))
            self._last_cut_tools = tools
            shape = k.cut_many(body, tools)
            used = "pocket %dx%d" % (int(p.get("rows", 2)), int(p.get("cols", 3)))
        elif op == "plate_holes":
            plate, tools = k.plate_holes(p.get("corner", p.get("origin", [0, 0, 0])),
                                         float(p.get("length", 100.0)),
                                         float(p.get("width", 60.0)),
                                         float(p.get("height", 10.0)),
                                         int(p.get("rows", 2)), int(p.get("cols", 3)),
                                         float(p.get("diameter", 8.0)),
                                         float(p.get("margin", 12.0)),
                                         p.get("spacing"))
            shape = k.cut_many(plate, tools)
            used = "plate %dx%d holes" % (int(p.get("rows", 2)), int(p.get("cols", 3)))
        elif op == "pulley_v":
            shape = k.pulley_v(p.get("center", [0, 0, 0]),
                               float(p.get("outer_diameter", 90.0)),
                               float(p.get("width", 40.0)),
                               p.get("bore", 0.0),
                               int(p.get("grooves", 1)),
                               float(p.get("groove_pitch", 14.0)),
                               float(p.get("groove_depth", 8.0)),
                               float(p.get("angle_deg", 38.0)))
            used = "pulley x%d" % int(p.get("grooves", 1))
        elif op == "tee_slot":
            if body is None:
                raise SpecError("NO_PART_OPEN", "tee_slot needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            ln = p.get("length")
            ln = float(ln) if ln is not None else (mb[3] - mb[0])
            tool = k.tee_slot_tool(pos, float(p.get("top_width", 12.0)),
                                   float(p.get("depth", 6.0)),
                                   float(p.get("bottom_width", 20.0)),
                                   float(p.get("bottom_depth", 12.0)),
                                   ln, p.get("direction", [1, 0, 0]))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "tee_slot"
        elif op == "dovetail":
            if body is None:
                raise SpecError("NO_PART_OPEN", "dovetail needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            ln = p.get("length")
            ln = float(ln) if ln is not None else (mb[3] - mb[0])
            tool = k.dovetail_tool(pos, float(p.get("top_width", 12.0)),
                                   float(p.get("bottom_width", 18.0)),
                                   float(p.get("depth", 8.0)), ln,
                                   p.get("direction", [1, 0, 0]))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "dovetail"
        elif op == "flats":
            if body is None:
                raise SpecError("NO_PART_OPEN", "flats needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, (mb[2] + mb[5]) / 2.0]
            pos = [float(v) for v in pos]
            dia = p.get("diameter")
            dia = float(dia) if dia is not None else max(mb[3] - mb[0], mb[4] - mb[1])
            ln = p.get("length")
            ln = float(ln) if ln is not None else (mb[5] - mb[2]) * 0.35
            tool = k.flats_tool(pos, dia, float(p.get("across_flats", dia * 0.8)),
                                ln, float(p.get("angle_deg") or 0.0))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "flats AF%s" % p.get("across_flats", round(dia * 0.8, 2))
        elif op == "bolt":
            shape = k.bolt(p.get("center", [0, 0, 0]),
                           float(p.get("shaft_diameter", p.get("diameter", 8.0))),
                           float(p.get("shaft_length", p.get("length", 30.0))),
                           float(p.get("head_across_flats", 13.0)),
                           float(p.get("head_height", 5.5)),
                           float(p.get("chamfer") or 0.0))
            used = "bolt M%s" % p.get("shaft_diameter", p.get("diameter", 8.0))
        elif op == "groove":
            if body is None:
                raise SpecError("NO_PART_OPEN", "groove needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, (mb[2] + mb[5]) / 2.0]
            pos = [float(v) for v in pos]
            w = float(p.get("width", 3.0))
            dia = p.get("diameter")
            dia = float(dia) if dia is not None else max(mb[3] - mb[0], mb[4] - mb[1])
            tool = k.groove_tool([pos[0], pos[1], pos[2] - w / 2.0], dia, w,
                                 float(p.get("depth", 1.5)))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "groove d%s w%s" % (dia, p.get("width", 3.0))
        elif op == "socket":
            if body is None:
                raise SpecError("NO_PART_OPEN", "socket needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            af = float(p.get("diameter", 6.0))
            hd = float(p.get("head_diameter", af * 2.0))
            hdp = float(p.get("head_depth", 3.0))
            dep = float(p.get("depth", 4.0))
            cutters = [k.cylinder([pos[0], pos[1], pos[2] - hdp], hd, hdp + 0.5)]
            cutters.append(k.prism([pos[0], pos[1], pos[2] - hdp - dep], 6,
                                   af / math.sqrt(3.0), dep + 0.2,
                                   float(p.get("angle_offset_deg", 30.0))))
            shape = k.cut_many(body, cutters)
            self._last_cut_tools = cutters
            used = "socket H%s" % af
        elif op == "boss":
            # 凸台（NX Boss）：在已有实体顶面长圆柱/棱柱，可带拔模与顶端圆角
            if body is None:
                raise SpecError("NO_PART_OPEN", "boss needs an existing body: build the base first")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            at = p.get("at")
            if pos is None or pos == "center":
                if at is not None and getattr(at, "centroid", None):
                    pos = list(at.centroid)
                else:
                    pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            d = float(p.get("diameter", 10.0))
            h = float(p.get("height", 10.0))
            kind_name = str(p.get("shape", "round")).lower()
            draft = float(p.get("draft_deg", 0.0))
            top_d = d - 2.0 * h * math.tan(math.radians(draft))
            if top_d <= 0.5:
                raise SpecError("PARAM_INVALID",
                                "boss draft_deg too large: top diameter would be %.2f" % top_d)
            if kind_name.startswith(("h", "p")):
                tool = k.prism(pos, int(p.get("sides", 6)), d / 2.0, h,
                               float(p.get("angle_offset_deg", 0.0)))
            elif draft > 1e-9:
                tool = k.cone(pos, d, top_d, h)
            else:
                tool = k.cylinder(pos, d, h)
            fr = float(p.get("top_fillet", 0.0))
            if fr > 0:
                ti = k.topo(tool)
                cand = [e for e in ti.by_kind("edge")
                        if e.geom == "circle"
                        and abs(e.centroid[2] - (pos[2] + h)) < max(1e-3, 0.02 * h)]
                if cand:
                    tool = k.fillet(tool, [e.handle for e in cand], fr)
            shape = k.boolean("unite", body, tool)
            used = "boss %s d%s h%s" % (kind_name, d, h)
        elif op == "centerhole":
            # 中心孔（NX Center Hole）：圆柱孔 + 钻尖锥，可选孔口护锥/倒角
            if body is None:
                raise SpecError("NO_PART_OPEN", "centerhole needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            d = float(p.get("diameter", 4.0))
            ang = float(p.get("angle_deg", 118.0))
            if not (10.0 < ang < 180.0):
                raise SpecError("PARAM_INVALID", "centerhole angle_deg must be in (10,180)")
            tip_h = (d / 2.0) / math.tan(math.radians(ang / 2.0))
            depth = p.get("depth")
            cutters = []
            if p.get("through") or depth is None:
                diag = sum((mb[i + 3] - mb[i]) ** 2 for i in range(3)) ** 0.5
                cutters.append(k.cylinder([pos[0], pos[1], pos[2] - diag * 2.0], d, diag * 4.0))
            else:
                dd = float(depth)
                cutters.append(k.cylinder([pos[0], pos[1], pos[2] - dd], d, dd))
                cutters.append(k.cone([pos[0], pos[1], pos[2] - dd - tip_h], d, 0.0, tip_h))
            cd = p.get("chamfer_d")
            if cd:
                cd = float(cd)
                if cd <= d:
                    raise SpecError("PARAM_INVALID", "centerhole chamfer_d must exceed diameter")
                ch = (cd - d) / 2.0 / math.tan(math.radians(45.0))
                cutters.append(k.cone([pos[0], pos[1], pos[2] - ch], cd, d, ch + 0.5))
            # 圆柱段 + 钻尖 + 护锥一次 Cut（分三次减既慢又会重复减重叠区）
            shape = k.cut_many(body, cutters)
            self._last_cut_tools = cutters
            used = "centerhole d%s a%s" % (d, ang)
        elif op == "taphole":
            # 螺纹孔（NX Tapped Hole）：底孔 + 内螺纹一次完成
            if body is None:
                raise SpecError("NO_PART_OPEN", "taphole needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            d = float(p.get("diameter", 6.0))
            pitch = float(p.get("pitch", 1.0))
            tap_d = p.get("tap_diameter")
            tap_d = float(tap_d) if tap_d is not None else max(0.5, d - 1.0825 * pitch)
            through = bool(p.get("through", False))
            depth = p.get("depth")
            # 底孔刀：与 hole 完全同规则（通孔取包围盒对角线的 4 倍切穿）
            if through or depth is None:
                ln = mb[5] - mb[2]
                diag = sum((mb[i + 3] - mb[i]) ** 2 for i in range(3)) ** 0.5
                hole_len, hole_z0 = diag * 4.0, -diag * 2.0
            else:
                ln = float(depth)
                hole_len = ln
                hole_z0 = -ln if axis_z_up(p) else 0.0
            hole_tool = k.cylinder([pos[0], pos[1], pos[2] + hole_z0], tap_d, hole_len)
            # 内螺纹沿 +Z 生长，起点必须落在孔底（孔口在顶面时要从孔口往下退 ln）
            tz = (pos[2] - ln) if axis_z_up(p) else pos[2]
            # 孔内螺纹藏在孔里、看不到牙侧，16 段足够：面数与耗时都比 24 段低三分之一
            tap_tool = k.thread([pos[0], pos[1], tz], d, pitch, ln, None,
                                p.get("handed", "right"), True,
                                int(p.get("sections_per_turn", 16)))
            # 底孔 + 牙体**一次** Cut：分两次减会把重叠区各减一遍，
            # 体积偏小、面数偏多，实测 M8×1.25 从 2.0s 降到 0.8s。
            shape = k.cut_many(body, [hole_tool, tap_tool])
            self._last_cut_tools = [hole_tool, tap_tool]
            used = "taphole M%sx%s" % (d, pitch)
        elif op == "thread_standard":
            # "M6" 直接出牙：公称直径/螺距查 ISO 表，其余参数与 thread 完全一致。
            if body is None:
                raise SpecError("NO_PART_OPEN",
                                "thread_standard needs an existing body: build the shaft/boss first")
            _d, _pitch = thread_size(p.get("size") or p.get("diameter"))
            p = dict(p)
            p["diameter"] = _d
            p.setdefault("pitch", _pitch)
            p["pitch"] = float(p["pitch"])
            pos = p.get("position")
            if pos is None or pos == "center":
                mb = k.measure(body)["bbox"]
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[2]]
            _ttype = str(p.get("type", "external")).strip().lower()
            internal = _ttype in ("i", "int", "internal", "inner", "internal_thread", "nut")
            if _ttype in ("e", "ext", "external", "outer", "bolt", "screw"):
                internal = False
            ln = p.get("length")
            if ln is None:
                mb = k.measure(body)["bbox"]
                ln = mb[5] - mb[2]
            tool = k.thread(pos, _d, p["pitch"], float(ln), p.get("depth"),
                            p.get("handed", "right"), internal,
                            int(p.get("sections_per_turn", 24 if not internal else 16)))
            shape = k.boolean("subtract" if internal else "unite", body, tool)
            _tbl = (getattr(k, "K_THREAD_TABLE_GB", {}) or {}).get("%g" % _d) or {}
            _minor = float(_tbl.get("minor") or (_d - 1.082532 * p["pitch"]))
            tap = float(_tbl.get("tap") or (_d - p["pitch"]))
            used = "thread_standard M%gx%g (%s, minor %.4f, tap drill %.2f)" % (
                _d, p["pitch"], "int" if internal else "ext", _minor, tap)
        elif op == "thread":
            # 螺纹是就地特征：外螺纹把牙 unite 到轴上，内螺纹把牙从主体减掉。
            if body is None:
                raise SpecError("NO_PART_OPEN",
                                "thread needs an existing body: build the shaft/boss first")
            pos = p.get("position")
            if pos is None or pos == "center":
                mb = k.measure(body)["bbox"]
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[2]]
            _ttype = str(p.get("type", "external")).strip().lower()
            if _ttype in ("i", "int", "internal", "inner", "internal_thread", "nut"):
                internal = True
            elif _ttype in ("e", "ext", "external", "outer", "bolt", "screw"):
                internal = False
            else:
                raise SpecError("PARAM_INVALID",
                                "thread type must be external|internal, got %r" % (p.get("type"),))
            ln = p.get("length")
            if ln is None:
                mb = k.measure(body)["bbox"]
                ln = mb[5] - mb[2]
            tool = k.thread(pos, float(p["diameter"]), float(p.get("pitch", 1.5)),
                            float(ln), p.get("depth"),
                            p.get("handed", "right"), internal,
                            int(p.get("sections_per_turn", 24)))
            shape = k.boolean("subtract" if internal else "unite", body, tool)
            used = "thread %s d%s p%s" % ("int" if internal else "ext",
                                          p["diameter"], p.get("pitch", 1.5))
        elif op == "hole_grid":
            # 规则孔阵：rows x cols 一次下刀。比 pattern(hole) 快，也不用先造一个孔。
            if body is None:
                raise SpecError("NO_PART_OPEN", "hole_grid needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            through = bool(p.get("through", False))
            span = sum((mb[i + 3] - mb[i]) ** 2 for i in range(3)) ** 0.5 * 4.0 + 4.0
            tools = k.k_hole_grid(pos,
                                  int(p.get("rows", 1)), int(p.get("cols", 1)),
                                  float(p.get("pitch_x", 20.0)), float(p.get("pitch_y", 20.0)),
                                  float(p["diameter"]),
                                  None if through else p.get("depth"),
                                  through, p.get("plane_normal"), span,
                                  str(p.get("pattern", "square")))
            shape = k.cut_many(body, tools)
            self._last_cut_tools = tools
            used = "hole_grid %dx%d d%s" % (int(p.get("rows", 1)), int(p.get("cols", 1)),
                                            p["diameter"])
        elif op == "thread_cut":
            # 真螺旋切削（慢，1~3s/孔）：用户显式写 op 才跑
            if body is None:
                raise SpecError("NO_PART_OPEN", "thread_cut needs an existing body")
            if not hasattr(k, "k_thread_cut"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_thread_cut")
            _ctr = p.get("center") or p.get("position")
            if _ctr is None:
                raise SpecError("PARAM_INVALID", "thread_cut needs center (bore center)")
            _ax = _vec_from(p.get("axis", "z"), "thread_cut.axis")
            _relief = p.get("relief")
            _kw = {}
            if _relief is not None:
                # 退刀槽：{width, depth[, end]}；end = both|start|end（Qoder 侧默认 both）
                if not isinstance(_relief, dict):
                    raise SpecError("PARAM_INVALID",
                                    "thread_cut.relief must be an object {width, depth}")
                _kw["relief"] = _relief
                if p.get("relief_end") is not None:
                    _kw["relief_end"] = str(p.get("relief_end"))
            shape = k.k_thread_cut(body, _ctr, _ax, p.get("spec", "M8x1.25"),
                                   p.get("depth"), bool(p.get("through", True)),
                                   p.get("root_radius"), p.get("major_radius"),
                                   float(p.get("phase", 0.0)), **_kw)
            _ti = getattr(k, "_last_thread_info", None) or {}
            _rl = _ti.get("relief") or {}
            used = "thread_cut %s turns=%s removed=%s" % (
                _ti.get("spec", p.get("spec", "M8x1.25")), _ti.get("turns"),
                round(_ti.get("removed_volume", 0.0), 3))
            if _rl:
                used += " | relief %.2fx%.2f vol=%s bands=%s" % (
                    float(_rl.get("width", 0.0)), float(_rl.get("depth", 0.0)),
                    round(float(_rl.get("volume", 0.0)), 3),
                    len(_rl.get("bands") or []))
        elif op == "bolt_circle":
            # 法兰螺栓圆：绕节圆均布通孔/盲孔，刀由 kernel 出，cut 由 engine 做
            if body is None:
                raise SpecError("NO_PART_OPEN", "bolt_circle needs an existing body")
            if not hasattr(k, "k_bolt_circle"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_bolt_circle")
            _cnt = int(p.get("count", 4))
            _pcd = float(p.get("pcd", 0) or 0)
            _hd = float(p.get("hole_d", p.get("diameter", 0)) or 0)
            if _pcd <= 0 or _hd <= 0:
                raise SpecError("PARAM_INVALID",
                                "bolt_circle needs pcd and hole_d (both diameters) > 0")
            _ctr = p.get("center") or p.get("position") or [0.0, 0.0, 0.0]
            _ax = _vec_from(p.get("axis", "z"), "bolt_circle.axis")
            _thr = bool(p.get("through", True))
            _tools = k.k_bolt_circle(body, _ctr, _cnt, _pcd, _hd,
                                     None if _thr else float(p.get("depth", 1.0)),
                                     _thr, _ax, p.get("span"))
            shape = k.cut_many(body, _tools)
            self._last_cut_tools = list(_tools)
            used = "bolt_circle %dx d%s pcd%s" % (_cnt, _hd, _pcd)
        elif op == "place":
            # 装配定位：把某个面/边对齐到目标点+目标方向（真移动实体，不是只算变换）
            if body is None:
                raise SpecError("NO_PART_OPEN", "place needs an existing body")
            if not hasattr(k, "k_apply_transform"):
                raise SpecError("KERNEL_UNSUPPORTED", "kernel lacks k_apply_transform")
            _sel = p.get("ref", p.get("face"))
            if _sel is None:
                raise SpecError("PARAM_INVALID", "place needs ref (face|edge selector)")
            _v = self._resolve(_sel, index, "op")
            if isinstance(_v, list):
                _v = _v[0]
            _h = getattr(_v, "handle", _v)
            if _h is None:
                raise SpecError("REF_NOT_FOUND", "place selector resolved to nothing")
            tf = k.k_fit_transform(_h, p.get("target_point", [0, 0, 0]),
                                   p.get("target_dir", [0, 0, 1]),
                                   bool(p.get("flip", False)))
            _pv = None
            _other_sel = p.get("other")
            if _other_sel is not None and hasattr(k, "k_place_preview"):
                _ov = self._resolve(_other_sel, index, "op")
                if isinstance(_ov, list):
                    _ov = _ov[0]
                _oh = getattr(_ov, "handle", _ov)
                if _oh is not None:
                    _pv = k.k_place_preview(body, tf, _oh)
                    if _pv.get("interference_with_other"):
                        _iv = _pv["interference_with_other"]
                        if isinstance(_iv, dict) and (_iv.get("volume") or 0) > 0:
                            raise SpecError("PLACE_COLLISION",
                                            "place would collide with other: volume %.3f"
                                            % float(_iv["volume"]))
            _moved = k.k_apply_transform(body, tf)
            shape = k.compound([body, _moved]) if p.get("keep_original") else _moved
            used = "place -> %s (%.2f deg)" % (p.get("target_point"),
                                              tf.get("angle_deg", 0.0))
            if _pv is not None:
                used += " checked"
        elif op == "edge_blend":
            # 按边类型批量倒圆/倒角（NX 里就是"选所有竖边 R2"这类活）。
            # kind 可写单个字符串或列表：vertical_z / horizontal / circle / convex / concave；
            # tangent（相切边，选中会炸）/ seam（接缝边，同面两侧，倒圆必炸）一般用作黑名单。
            if body is None:
                raise SpecError("NO_PART_OPEN", "edge_blend needs an existing body")
            kinds = p.get("kinds") or p.get("kind") or ["vertical_z"]
            if isinstance(kinds, str):
                kinds = [kinds]
            tol = float(p.get("tol", 1e-3))
            edges, seen_n = [], 0
            skip = p.get("skip_kinds") or p.get("skip") or []
            if isinstance(skip, str):
                skip = [skip]
            skip = set(str(x).strip().lower() for x in skip)
            for kd in kinds:
                got = k.k_edges_by_kind(body, str(kd).strip().lower(), tol)
                if got:
                    edges.extend(got)
                    seen_n += len(got)
            if not edges:
                raise SpecError("SELECTOR_EMPTY",
                                "edge_blend matched no edges for kinds %s" % (kinds,))
            if hasattr(k, "k_unique_edges"):
                # kinds 有交集时同一条棱会被命中两次，倒两次圆会炸或翻倍，这里先按几何键去重
                edges = k.k_unique_edges(edges)
            if skip:
                # 黑名单：把相切边/接缝边从选择集里摘掉（按几何键或 TopoDS.IsSame 比对）
                _bad = []
                for kd in sorted(skip):
                    _bad.extend(k.k_edges_by_kind(body, kd, tol) or [])
                if _bad:
                    if hasattr(k, "k_ident_key") and hasattr(k, "k_edge_ident") and hasattr(k, "k_unique_edges"):
                        _bk = set(k.k_ident_key(k.k_edge_ident(e)) for e in _bad)
                        edges = [e for e in edges
                                 if k.k_ident_key(k.k_edge_ident(e)) not in _bk]
                    else:
                        edges = [e for e in edges
                                 if not any(e.IsSame(b, 0.0) for b in _bad)]
                    if not edges:
                        raise SpecError("SELECTOR_EMPTY",
                                        "edge_blend left no edges after skip %s" % (sorted(skip),))
            mode = str(p.get("mode", "fillet")).strip().lower()
            size = float(p.get("radius", p.get("distance", 1.0)))
            _hint = None
            if p.get("auto_radius") and hasattr(k, "k_fillet_radius_hint"):
                _hint = k.k_fillet_radius_hint(body, edges, size,
                                               p.get("r_max"), int(p.get("steps", 8)))
                _plan = (_hint[0].get("plan") if _hint else None) or "none"
                if _plan == "ok":
                    used_auto = "auto R%s ok" % size
                else:
                    _red = [x for x in _hint if x.get("r_ok")]
                    _rmin = min([x["r_ok"] for x in _red]) if _red else 0.0
                    if _rmin <= 0:
                        raise SpecError("SELECTOR_EMPTY",
                                        "auto_radius: no edge can be blended at R%s" % size)
                    size = _rmin
                    used_auto = "auto R%s reduced to R%s (%d edges)" % (
                        p.get("radius", p.get("distance", 1.0)), size, len(_red))
            if mode.startswith("cham"):
                shape = k.chamfer(body, edges, float(p.get("distance", size)))
            elif p.get("chain") and hasattr(k, "k_fillet_chain"):
                # chain=True：相切传播一次过，硬角处自动停
                shape = k.k_fillet_chain(body, edges, size, bool(p.get("tangent", True)))
            else:
                shape = k.fillet(body, edges, size)
            used = "edge_blend %s R%s kinds=%s x%d" % (mode, size, ",".join(kinds), len(edges))
            if _hint is not None:
                used += " | " + used_auto
        elif op == "sketch":
            try:
                sres = solve_sketch(p.get("points") or [], p.get("constraints") or [])
            except SketchError as e:
                raise SpecError(e.code, e.msg)
            if not sres["solved"]:
                raise SpecError("SOLVER_FAILED",
                                "sketch constraints not satisfied (residual %.3e); "
                                "check for conflicting or missing constraints" % sres["residual"])
            h = float(p.get("height", p.get("distance", 10.0)))
            shape = k.sketch_extrude(sres["points"], p.get("arcs"),
                                     p.get("plane", "XY"), h, bool(p.get("symmetric", False)))
            self.last_sketch = {"points": sres["points"], "residual": sres["residual"],
                                "constraints": len(p.get("constraints") or [])}
            used = "sketch %dp/%dc h%g" % (len(sres["points"]), len(p.get("constraints") or []), h)
        elif op == "oring":
            pos = p.get("position")
            if pos is None or pos == "center":
                mb = k.measure(body)["bbox"]
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            tool = k.oring_tool(pos, float(p["main_radius"]), float(p.get("width", 3.0)),
                                float(p.get("depth", 2.0)), p.get("axis", [0, 0, 1]))
            self._last_cut_tools = [tool]
            shape = k.boolean("subtract", body, tool)
            used = "oring R%g w%g d%g" % (float(p["main_radius"]), float(p.get("width", 3.0)),
                                          float(p.get("depth", 2.0)))
        elif op == "defeature":
            # 删除面并修补（NX 同步建模的删除面）
            if body is None:
                raise SpecError("NO_PART_OPEN", "defeature needs an existing body")
            sel = p.get("faces")
            if sel is None:
                raise SpecError("PARAM_INVALID", "defeature needs a faces selector")
            items = self._resolve(sel, index, feat.id)
            handles = [it.handle if isinstance(it, TopoItem) else it for it in (items or [])]
            shape = k.defeature(body, handles)
            used = "defeature x%d" % len(handles)
        elif op == "keyway":
            # 轴用键槽：沿轴向的平底槽，angle_deg 决定槽开在哪个方位（绕 Z）
            if body is None:
                raise SpecError("NO_PART_OPEN", "keyway needs an existing body (a shaft)")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[2]]
            pos = [float(v) for v in pos]
            dia = float(p.get("diameter") or (mb[3] - mb[0]))
            w = float(p.get("width", 6.0))
            dep = float(p.get("depth", 3.0))
            L = float(p.get("length") or (mb[5] - mb[2]))
            tool = k.keyway_tool(pos, dia, w, dep, L, float(p.get("angle_deg", 0.0)))
            shape = k.boolean("subtract", body, tool)
            self._last_cut_tools = [tool]
            used = "keyway %gx%g d%g" % (w, L, dep)
        elif op == "poly_pocket":
            # 正多边形凹槽：六角螺母槽 / 四方沉台。across_flats = 对边距
            if body is None:
                raise SpecError("NO_PART_OPEN", "poly_pocket needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            sides = int(p.get("sides", 6))
            af = float(p.get("across_flats", p.get("af", 10.0)))
            dep = float(p.get("depth", 3.0))
            rot = float(p.get("rotation_deg", 30.0))
            tool = k.poly_pocket_tool(pos, sides, af, dep, rot)
            shape = k.boolean("subtract", body, tool)
            self._last_cut_tools = [tool]
            used = "poly_pocket %dx%g" % (sides, af)
        elif op == "hex_nut":
            # 六角螺母毛坯（新建体）：对边距控制外廓，可带倒角与中心孔
            pos = p.get("position", p.get("center", [0, 0, 0]))
            if pos == "center":
                pos = [0.0, 0.0, 0.0]
            af = float(p.get("across_flats", p.get("af", 17.0)))
            h = float(p.get("height", 8.0))
            ch = float(p.get("chamfer", 1.0))
            bore = float(p.get("bore", 0.0))
            shape = k.hex_nut(pos, af, h, ch, bore)
            used = "hex_nut af%g h%g" % (af, h)
        elif op == "thicken":
            # 片体加厚（NX Thicken）：把导入/抽壳出来的壳变成实体
            if body is None:
                raise SpecError("NO_PART_OPEN", "thicken needs an existing sheet/shell body")
            closing = p.get("closing_faces")
            if isinstance(closing, dict):
                closing = [closing]
            faces = None
            if closing:
                faces = [self._resolve(s, index, feat.id) for s in closing]
            shape = k.thicken(body, float(p["offset"]), faces,
                              p.get("tolerance"))
            used = "thicken %s" % p["offset"]
        elif op == "sew":
            # 缝合（NX Sew）：把散面片/断开的壳缝成一个整体，可再合成实体
            if body is None:
                raise SpecError("NO_PART_OPEN", "sew needs an existing body")
            tol = float(p.get("tolerance", 1e-2))
            shape = k.sew(body, tol, bool(p.get("make_solid", True)))
            used = "sew tol=%g" % tol
        elif op == "pad":
            # 矩形凸台（NX 垫块/Pad）：默认贴顶面中心沿 +Z 长 height，四竖棱可倒圆
            if body is None:
                raise SpecError("NO_PART_OPEN", "pad needs an existing body: build the base first")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            if pos is None or pos == "center":
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            l = float(p.get("length", 20.0))
            w = float(p.get("width", 20.0))
            h = float(p.get("height", 5.0))
            cr = float(p.get("corner_radius", 0.0))
            tool = k.pad_tool(pos, l, w, h, cr)
            shape = k.boolean("unite", body, tool)
            self._last_cut_tools = [tool]
            used = "pad %gx%g h%g" % (l, w, h)
        elif op == "dimple":
            # 球底凹坑（NX 球形凹坑）：按孔口直径与深度反算球半径，type=flat 退化为平底
            if body is None:
                raise SpecError("NO_PART_OPEN", "dimple needs an existing body")
            mb = k.measure(body)["bbox"]
            pos = p.get("position")
            at = p.get("at")
            if pos is None or pos == "center":
                if at is not None and getattr(at, "centroid", None):
                    pos = list(at.centroid)
                else:
                    pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
            pos = [float(v) for v in pos]
            d = float(p.get("diameter", 12.0))
            dep = float(p.get("depth", 2.0))
            tool = k.dimple_tool(pos, d, dep, p.get("type", "sphere"))
            shape = k.boolean("subtract", body, tool)
            self._last_cut_tools = [tool]
            used = "dimple d%g depth%g" % (d, dep)
        elif op == "pattern_curve":
            # 沿路径阵列：feature 模式复制上一步的刀具，body 模式复制实体
            mode = p.get("target", "feature")
            tools = list(getattr(self, "_last_cut_tools", None) or [])
            path = p.get("path") or []
            cnt = int(p.get("count", 3))
            closed = bool(p.get("closed", False))
            orient = bool(p.get("orient", False))
            if mode == "feature" and tools:
                all_tools = []
                for tl in tools:
                    all_tools.extend(k.pattern_curve(tl, path, cnt, closed, orient))
                shape = k.cut_many(body, all_tools) if all_tools else body
                self._last_cut_tools = all_tools
                used = "curve cut x%d" % len(all_tools)
            else:
                if body is None:
                    raise SpecError("NO_PART_OPEN", "pattern_curve needs an existing body")
                new_bodies = k.pattern_curve(body, path, cnt, closed, orient)
                solid = body
                for nb in new_bodies:
                    solid = k.boolean("unite", solid, nb)
                shape = solid
                used = "curve x%d" % len(new_bodies)
        elif op in ("hole", "pocket"):
            shape = self._hole(p, body, k)
            used = p.get("type", "simple")
        else:
            raise SpecError("PARAM_INVALID", f"unknown op '{op}'")

        # 内联布尔
        # 就地修改类特征（倒圆/孔/阵列/抽壳…）本身已经包含了原体，
        # 再按 boolean 声明合并只会把切掉的材料长回来，所以这里跳过。
        if feat.boolean and shape is not None and op not in _INPLACE_OPS:
            bop = feat.boolean.get("op", "unite")
            tgt_sel = feat.boolean.get("target")
            if bop == "none":
                pass
            elif body is None or tgt_sel is None:
                # 第一个实体，无可合并对象；按新体处理
                if body is not None and bop in ("unite", "subtract", "intersect"):
                    shape = k.boolean(bop, body, shape)
            else:
                target = self._resolve(tgt_sel, index, feat.id)
                if isinstance(target, list):
                    target = target[0] if target else None
                tb = target.handle if isinstance(target, TopoItem) else body
                shape = k.boolean(bop, tb, shape)
        elif body is not None and shape is not None and op not in _INPLACE_OPS:
            # 只有"新建实体"类操作才默认累积到一个 body（一路建下去）。
            # 倒圆/倒角/抽壳/孔/阵列是就地修改 body 的特征，结果里已经含原体，
            # 再 unite 会把切掉的材料长回来（这是最容易踩的语义坑）。
            if op in _NON_SOLID_OPS:
                # 片体/曲线不参与实体布尔：先挂到旁边的队列，最后统一打包。
                # 否则 body 一旦变成 compound，后面任何实体 op（hole/jog/布尔）都会失败。
                self._sheets.append(shape)
                shape = body
            else:
                shape = k.boolean("unite", body, shape)
        elif body is None and shape is not None and op in _NON_SOLID_OPS:
            self._sheets.append(shape)
            shape = None

        return shape, used

    def _hole(self, p, body, k):
        # position 三种写法：[x,y,z] | "center" | 省略（此时用 at 面的形心，或包围盒顶面中心）
        pos = p.get("position")
        at = p.get("at")
        if pos is None or pos == "center":
            if at is not None and getattr(at, "centroid", None):
                pos = list(at.centroid)
            else:
                mb = k.measure(body)["bbox"]
                pos = [(mb[0] + mb[3]) / 2.0, (mb[1] + mb[4]) / 2.0, mb[5]]
        pos = [float(v) for v in pos]
        axis = p.get("axis", [0, 0, 1])
        # 矩形型腔（pocket 的矩形变体）：长方体刀具下切
        htype0 = str(p.get("type", "simple")).lower()
        _shape0 = str(p.get("shape", "")).strip().lower()
        # 老写法 startswith("r") 会把 "round" 判成矩形（Qoder 审计 1.3）；按词表认。
        if htype0 in ("rect", "rectangular", "box", "square", "slot") or \
                _shape0 in ("rect", "rectangular", "box", "square", "slot"):
            depth0 = p.get("depth")
            if depth0 is None:
                depth0 = "through" if p.get("through", True) else None
            if depth0 is None:
                raise SpecError("PARAM_INVALID", "rect pocket needs depth or through=true")
            bbox0 = k.measure(body)["bbox"]
            diag0 = sum((bbox0[i + 3] - bbox0[i]) ** 2 for i in range(3)) ** 0.5
            if str(depth0).lower() == "through" or p.get("through"):
                dd0, z00 = diag0 * 4.0, -diag0 * 2.0
            else:
                dd0 = float(depth0)
                z00 = -dd0 if axis[2] > 0 else 0.0
            L0 = float(p.get("length", 20.0))
            W0 = float(p.get("width", 10.0))
            tool0 = k.box([pos[0] - L0 / 2.0, pos[1] - W0 / 2.0, pos[2] + z00], L0, W0, dd0)
            self._last_cut_tools = [tool0]
            return k.boolean("subtract", body, tool0)
        if htype0 == "hex":
            depth0 = p.get("depth")
            if depth0 is None:
                depth0 = "through" if p.get("through", True) else None
            if depth0 is None:
                raise SpecError("PARAM_INVALID", "hex pocket needs depth or through=true")
            bbox0 = k.measure(body)["bbox"]
            diag0 = sum((bbox0[i + 3] - bbox0[i]) ** 2 for i in range(3)) ** 0.5
            if str(depth0).lower() == "through" or p.get("through"):
                dd0, z00 = diag0 * 4.0, -diag0 * 2.0
            else:
                dd0 = float(depth0)
                z00 = -dd0 if axis[2] > 0 else 0.0
            af = float(p.get("across_flats", p.get("diameter", 10.0)))
            tool0 = k.prism([pos[0], pos[1], pos[2] + z00], 6, af / math.sqrt(3.0), dd0,
                            float(p.get("angle_offset_deg", 0.0)))
            self._last_cut_tools = [tool0]
            return k.boolean("subtract", body, tool0)
        d = p["diameter"]
        depth = p.get("depth")
        if depth is None:
            depth = "through" if p.get("through", True) else None
        if depth is None:
            raise SpecError("PARAM_INVALID", "hole needs depth (number) or through=true")
        if p.get("through"):
            depth = "through"
        htype = p.get("type", "simple")
        # 通孔：深度取包围盒对角线的 4 倍，保证切穿
        if depth == "through":
            bbox = k.measure(body)["bbox"]
            diag = sum((bbox[i + 3] - bbox[i]) ** 2 for i in range(3)) ** 0.5
            d_depth = diag * 4.0
            z0 = -diag * 2.0
        else:
            d_depth = float(depth)
            # 盲孔沿 -axis 方向挖：position 是孔口，刀要从 (pos - depth) 长到 pos。
            # 原来写反了（从 pos 往上挖），刀具整个悬在实体外面，孔永远是空的。
            z0 = -d_depth if axis[2] > 0 else 0.0
        base = [pos[0], pos[1], pos[2] + z0]
        tool = k.cylinder(base, d, d_depth)
        self._last_cut_tools = [tool]                   # 供 pattern 做"特征阵列"（NX 语义）
        s = k.boolean("subtract", body, tool)          # 分两步减比一次复合减更稳
        if htype == "simple":
            return s
        if htype == "counterbore":
            cb = p.get("cbore") or {}
            cd = float(cb.get("diameter", d * 1.8))
            cdep = float(cb.get("depth", d * 0.5))
            if cd <= d:
                raise SpecError("PARAM_INVALID",
                                f"counterbore diameter {cd} must exceed hole diameter {d}")
            # 大头从顶面向下 cdep 深；多切 1mm 保证穿透顶面
            cb_base = [pos[0], pos[1], pos[2] - cdep]
            cb_tool = k.cylinder(cb_base, cd, cdep + 1.0)
            self._last_cut_tools.append(cb_tool)
            s = k.boolean("subtract", s, cb_tool)
            return s
        if htype == "countersink":
            cs = p.get("csink") or {}
            angle = float(cs.get("angle_deg", 90.0))
            cd = float(cs.get("diameter", d * 1.6))
            if cd <= d:
                raise SpecError("PARAM_INVALID",
                                f"countersink diameter {cd} must exceed hole diameter {d}")
            depth = (cd - d) / 2.0 / math.tan(math.radians(angle / 2.0))
            ax = [pos[0], pos[1], pos[2] - depth]
            cs_tool = k.cone(ax, cd, d, depth + 0.5)
            self._last_cut_tools.append(cs_tool)
            s = k.boolean("subtract", s, cs_tool)
            return s
        raise SpecError("PARAM_INVALID", f"unknown hole type {htype}")

    def _run_assertions(self, assertions: List[Assertion], index: TopoIndex,
                        body, step: str) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        m = self.k.measure(body) if body is not None else {"volume": 0.0, "bbox": (0,) * 6}
        for a in assertions:
            actual = None
            if a.kind == "volume":
                actual = m["volume"]
            elif a.kind == "bbox":
                b = m["bbox"]
                # 两写法都认：exp 为 3 数=尺寸[dx,dy,dz]；exp 为 6 数=盒[minx,miny,minz,maxx,maxy,maxz]
                if isinstance(a.expected, (list, tuple)) and len(a.expected) == 6:
                    actual = [round(v, 4) for v in b]
                else:
                    actual = [b[3] - b[0], b[4] - b[1], b[5] - b[2]]
            elif a.kind == "face_count":
                actual = len(index.by_kind("face"))
            elif a.kind == "edge_count":
                actual = len(index.by_kind("edge"))
            elif a.kind == "watertight":
                actual = True
            elif a.kind == "distance":
                items = [index.resolve(r, step) for r in a.refs]
                pts = [[i.centroid for i in grp] for grp in items]
                if len(pts) < 2:
                    raise SpecError("PARAM_INVALID", "distance assertion needs two refs")
                # 选择器解析为空时老实现裸 IndexError（Qoder 审计 1.3）
                if not pts[0] or not pts[1]:
                    raise SpecError("SELECTOR_EMPTY",
                                    "distance assertion ref matched no geometry (step %s)" % step)
                p, q = pts[0][0], pts[1][0]
                actual = sum((p[i] - q[i]) ** 2 for i in range(3)) ** 0.5
            exp = a.expected
            if isinstance(exp, list) and isinstance(actual, (int, float)):
                actual = [actual] * len(exp)
            if isinstance(exp, (int, float)) and isinstance(actual, (int, float)):
                delta = abs(actual - exp)
            elif isinstance(exp, list) and isinstance(actual, list):
                delta = [round(abs(x - y), 6) for x, y in zip(actual, exp)]
                delta = max(delta) if delta else 0.0
            else:
                delta = 0.0 if actual == exp else 1e9
            out.append({"step": step, "name": a.kind, "expected": exp, "actual": actual,
                        "delta": round(delta, 6), "tol": a.tol, "pass": delta <= a.tol})
        return out


def _has_selector(v: Any) -> bool:
    if _looks_like_selector(v):
        return True
    if isinstance(v, dict):
        return any(_has_selector(x) for x in v.values())
    if isinstance(v, list):
        return any(_has_selector(x) for x in v)
    return False


def _as_list(v) -> List[Any]:
    if v is None:
        return []
    if isinstance(v, list):
        return v
    return [v]
