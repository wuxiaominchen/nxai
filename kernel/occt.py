"""nxai/kernel/occt.py — OpenCASCADE (OCP/OCCT 7.9) 内核适配。

只依赖 OCP（pip install cadquery-ocp 自带），不依赖 cadquery 的 Workplane DSL，
因为我们要直接控制 TopoDS_Shape 与拓扑遍历。
"""
from __future__ import annotations

import math
import os
from typing import Any, Dict, List, Optional, Tuple

from .base import Kernel, KernelError
from ..topo import TopoIndex, TopoItem

from OCP.gp import gp_Pnt, gp_Vec, gp_Ax1, gp_Ax2, gp_Dir, gp_Trsf, gp_Pln
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import (TopAbs_FACE, TopAbs_EDGE, TopAbs_SOLID, TopAbs_SHELL, TopAbs_WIRE,
                        TopAbs_REVERSED, TopAbs_VERTEX)
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder,
                             BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeCone,
                             BRepPrimAPI_MakeTorus,
                             BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol)
from OCP.BRepAlgoAPI import (BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut, BRepAlgoAPI_Common,
                             BRepAlgoAPI_Splitter, BRepAlgoAPI_Defeaturing)
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet, BRepFilletAPI_MakeChamfer
from OCP.BRepOffsetAPI import (BRepOffsetAPI_MakeThickSolid, BRepOffsetAPI_MakePipe,
                               BRepOffsetAPI_ThruSections, BRepOffsetAPI_DraftAngle,
                               BRepOffsetAPI_MakeOffsetShape)
from OCP.BRepTools import BRepTools
from OCP.collections import List_TopoDS_Shape
from OCP.BRepOffset import BRepOffset_Skin
from OCP.GeomAbs import (GeomAbs_Arc, GeomAbs_Plane, GeomAbs_Cylinder, GeomAbs_Cone,
                         GeomAbs_Sphere, GeomAbs_Torus, GeomAbs_Line, GeomAbs_Circle,
                         GeomAbs_BSplineSurface, GeomAbs_BSplineCurve,
                         GeomAbs_Ellipse, GeomAbs_Hyperbola, GeomAbs_Parabola)
from OCP.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCP.BRepLProp import BRepLProp_SLProps
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace,
                                BRepBuilderAPI_Transform, BRepBuilderAPI_MakeWire,
                                BRepBuilderAPI_MakeEdge, BRepBuilderAPI_Sewing,
                                BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Copy)
from OCP.GC import GC_MakeArcOfCircle
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.ShapeFix import ShapeFix_Solid
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
from OCP.collections import HSequence_TopoDS_Shape
from OCP.BRepTools import BRepTools_WireExplorer
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.STEPControl import (STEPControl_Writer, STEPControl_AsIs,
                               STEPControl_Reader)
from OCP.IGESControl import IGESControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone

SURF_NAMES = {
    GeomAbs_Plane: "plane", GeomAbs_Cylinder: "cylinder", GeomAbs_Cone: "cone",
    GeomAbs_Sphere: "sphere", GeomAbs_Torus: "torus", GeomAbs_BSplineSurface: "bspline",
}
CURVE_NAMES = {
    GeomAbs_Line: "line", GeomAbs_Circle: "circle", GeomAbs_Ellipse: "ellipse",
    GeomAbs_BSplineCurve: "bspline", GeomAbs_Hyperbola: "hyperbola",
    GeomAbs_Parabola: "parabola",
}


def _p(v) -> gp_Pnt:
    return gp_Pnt(float(v[0]), float(v[1]), float(v[2]))


def _d(v) -> gp_Dir:
    return gp_Dir(float(v[0]), float(v[1]), float(v[2]))


def _rotate_vec(v, axis, ang) -> gp_Vec:
    """Rodrigues 旋转：v 绕单位轴 axis 转 ang 弧度。"""
    c, s = math.cos(ang), math.sin(ang)
    kv = axis.Crossed(v)
    kd = axis.Dot(v)
    return gp_Vec(v.X() * c + kv.X() * s + axis.X() * kd * (1 - c),
                  v.Y() * c + kv.Y() * s + axis.Y() * kd * (1 - c),
                  v.Z() * c + kv.Z() * s + axis.Z() * kd * (1 - c))


class OCCTKernel(Kernel):
    name = "occt"
    supports = ["box", "cylinder", "sphere", "cone", "torus", "tube", "prism",
                "extrude", "revolve", "sweep", "loft", "transform",
                "boolean", "fillet", "chamfer", "shell", "offset", "draft", "split",
                "thicken", "sew", "pad", "dimple", "pattern_curve",
                "defeature", "keyway", "hex_nut", "shaft", "groove", "socket", "bolt",
                "pattern", "topo", "measure", "export", "import", "health"]

    def __init__(self, tol: float = 1e-3):
        self.tol = tol

    # ------------------------------------------------------------ primitives
    def box(self, origin, length, width, height):
        shape = BRepPrimAPI_MakeBox(_p(origin), float(length), float(width), float(height)).Shape()
        return self._check(shape, "box")

    def cylinder(self, base_center, diameter, height):
        ax = gp_Ax2(_p(base_center), gp_Dir(0, 0, 1))
        shape = BRepPrimAPI_MakeCylinder(ax, float(diameter) / 2.0, float(height)).Shape()
        return self._check(shape, "cylinder")

    def sphere(self, center, diameter):
        shape = BRepPrimAPI_MakeSphere(_p(center), float(diameter) / 2.0).Shape()
        return self._check(shape, "sphere")

    def cone(self, base_center, bottom_diameter, top_diameter, height):
        ax = gp_Ax2(_p(base_center), gp_Dir(0, 0, 1))
        shape = BRepPrimAPI_MakeCone(ax, float(bottom_diameter) / 2.0,
                                     float(top_diameter) / 2.0, float(height)).Shape()
        return self._check(shape, "cone")

    # ------------------------------------------------------------ 2D -> 3D
    def _face_from_profile(self, profile, plane):
        if not isinstance(profile, (list, tuple)) or len(profile) < 3:
            raise KernelError("PARAM_INVALID", "profile needs >= 3 points")
        mp = BRepBuilderAPI_MakePolygon()
        for pt in profile:
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                raise KernelError("PARAM_INVALID", f"bad profile point {pt!r}")
            x, y = float(pt[0]), float(pt[1])
            if plane == "XY":
                mp.Add(gp_Pnt(x, y, 0))
            elif plane == "XZ":
                mp.Add(gp_Pnt(x, 0, y))
            elif plane == "YZ":
                mp.Add(gp_Pnt(0, x, y))
            else:
                raise KernelError("PARAM_INVALID", f"plane must be XY|XZ|YZ, got {plane}")
        mp.Close()
        if not mp.IsDone():
            raise KernelError("GEOM_FAILED", "profile polygon not closed / self-intersecting")
        face = BRepBuilderAPI_MakeFace(mp.Wire()).Face()
        return face

    @staticmethod
    def _offset_profile(profile, d):
        """2D 多边形等距偏移（miter）。d>0 = 向内收缩（CCW 轮廓）。"""
        pts = [(float(p[0]), float(p[1])) for p in profile]
        n = len(pts)
        # 统一成 CCW
        s = 0.0
        for i in range(n):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            s += x1 * y2 - x2 * y1
        if s < 0:
            pts.reverse()
        # 每条边的内向法向（CCW 时左法向朝内：n=(-dy,dx)/len）
        normals = []
        for i in range(n):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            dx, dy = x2 - x1, y2 - y1
            L = math.hypot(dx, dy) or 1e-12
            normals.append((-dy / L, dx / L))
        out = []
        for i in range(n):
            # 顶点 i = 边(i-1) 与边(i) 的偏移线交点
            n1 = normals[(i - 1) % n]
            n2 = normals[i]
            p = pts[i]
            # 线1: 过 p + n1*d，方向 e1；线2: 过 p + n2*d，方向 e2
            a1 = (p[0] + n1[0] * d, p[1] + n1[1] * d)
            a2 = (p[0] + n2[0] * d, p[1] + n2[1] * d)
            e1 = (pts[i][0] - pts[(i - 1) % n][0], pts[i][1] - pts[(i - 1) % n][1])
            e2 = (pts[(i + 1) % n][0] - pts[i][0], pts[(i + 1) % n][1] - pts[i][1])
            det = e1[0] * e2[1] - e1[1] * e2[0]
            if abs(det) < 1e-12:
                # 共线（直线中段/采样点）：法向直接推
                out.append((p[0] + 0.5 * (n1[0] + n2[0]) * d,
                            p[1] + 0.5 * (n1[1] + n2[1]) * d))
                continue
            # a1 + t*e1 = a2 + u*e2
            rx, ry = a2[0] - a1[0], a2[1] - a1[1]
            t = (rx * e2[1] - ry * e2[0]) / det
            out.append((a1[0] + t * e1[0], a1[1] + t * e1[1]))
        # 偏移后面积必须仍为正（不翻转）；且多边形不能自交
        s2 = 0.0
        for i in range(len(out)):
            x1, y1 = out[i]
            x2, y2 = out[(i + 1) % len(out)]
            s2 += x1 * y2 - x2 * y1
        if s2 * s <= 0:
            raise KernelError("GEOM_FAILED",
                              f"draft offset {d:.3f} too large: profile inverted")
        # 收缩时面积必须变小（对称多边形翻转后面积仍为正，靠这条兜底）
        if d > 0 and abs(s2) >= abs(s):
            raise KernelError("GEOM_FAILED",
                              f"draft offset {d:.3f} too large: area did not shrink")
        if d < 0 and abs(s2) <= abs(s):
            raise KernelError("GEOM_FAILED",
                              f"draft offset {d:.3f} too large: area did not grow")
        # 每个顶点必须朝正确方向移动（局部翻转兜底）
        for i in range(n):
            mx = 0.5 * (normals[(i - 1) % n][0] + normals[i][0])
            my = 0.5 * (normals[(i - 1) % n][1] + normals[i][1])
            dxv = out[i][0] - pts[i][0]
            dyv = out[i][1] - pts[i][1]
            if d * (dxv * mx + dyv * my) <= 0:
                raise KernelError("GEOM_FAILED",
                                  f"draft offset {d:.3f} too large: vertex crossed over")
        if not OCCTKernel._is_simple_polygon(out):
            raise KernelError("GEOM_FAILED",
                              f"draft offset {d:.3f} too large: offset profile self-intersects")
        return out

    @staticmethod
    def _is_simple_polygon(pts, limit_pairs=400000):
        """O(n²) 自交检测（跳过相邻边）。n 很大时抽样，牺牲极小概率的漏检换速度。"""
        n = len(pts)
        pairs = 0

        def seg_int(p1, p2, p3, p4):
            d1 = (p4[0]-p3[0])*(p1[1]-p3[1]) - (p4[1]-p3[1])*(p1[0]-p3[0])
            d2 = (p4[0]-p3[0])*(p2[1]-p3[1]) - (p4[1]-p3[1])*(p2[0]-p3[0])
            d3 = (p2[0]-p1[0])*(p3[1]-p1[1]) - (p2[1]-p1[1])*(p3[0]-p1[0])
            d4 = (p2[0]-p1[0])*(p4[1]-p1[1]) - (p2[1]-p1[1])*(p4[0]-p1[0])
            return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))

        for i in range(n):
            for j in range(i + 2, n):
                if i == 0 and j == n - 1:
                    continue
                pairs += 1
                if pairs > limit_pairs:
                    return True
                if seg_int(pts[i], pts[(i + 1) % n], pts[j], pts[(j + 1) % n]):
                    return False
        return True

    def extrude(self, profile, plane, distance, symmetric=False, offset=None,
                draft_deg=0.0):
        """拉伸。offset=起点（标量沿拉伸方向 / 3 维向量）；draft_deg>0 = 截面沿拉伸方向收窄。
        拔模用“轮廓内偏 + 放样”实现（确定性、不依赖 BRepOffsetAPI_DraftAngle）。"""
        d = float(distance)
        draft = math.radians(float(draft_deg or 0.0))
        off = [0.0, 0.0, 0.0]
        if offset is not None:
            if isinstance(offset, (int, float)):
                off = {"XY": [0.0, 0.0, float(offset)],
                       "XZ": [0.0, float(offset), 0.0],
                       "YZ": [float(offset), 0.0, 0.0]}[plane]
            else:
                off = [float(v) for v in offset]
                if len(off) != 3:
                    raise KernelError("PARAM_INVALID", "extrude offset must be a number or [x,y,z]")
        if symmetric and offset is None:
            half = d / 2.0
            off = {"XY": [0.0, 0.0, -half], "XZ": [0.0, -half, 0.0],
                   "YZ": [-half, 0.0, 0.0]}[plane]
        face = self._face_from_profile(profile, plane)
        vec = {"XY": gp_Vec(0, 0, d), "XZ": gp_Vec(0, d, 0),
               "YZ": gp_Vec(d, 0, 0)}[plane]
        if any(abs(v) > 1e-12 for v in off):
            face = TopoDS.Face(BRepBuilderAPI_Transform(
                face, _trsf_translation(gp_Vec(*off))).Shape())
        if abs(draft) < 1e-9:
            return self._check(BRepPrimAPI_MakePrism(face, vec).Shape(), "extrude")
        # 拔模：顶截面按 height*tan(draft) 内偏，再放样（已含 offset 平移）
        if abs(draft) > 1e-12 and d < 0:
            # 反向拉伸时“收窄”发生在起点侧，等价于把起点截面内偏
            raise KernelError("PARAM_INVALID",
                              "draft with negative distance not supported; use offset to reverse")
        top2d = self._offset_profile(profile, d * math.tan(draft))
        base_face = face
        top_face = self._face_from_profile(top2d, plane)
        top_face = TopoDS.Face(BRepBuilderAPI_Transform(
            top_face, _trsf_translation(gp_Vec(off[0] + vec.X(), off[1] + vec.Y(),
                                               off[2] + vec.Z()))).Shape())
        mk = BRepOffsetAPI_ThruSections(True, True, self.tol)
        mk.AddWire(BRepTools.OuterWire_s(base_face))
        mk.AddWire(BRepTools.OuterWire_s(top_face))
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED", "draft extrude: loft failed")
        return self._check(mk.Shape(), "extrude+draft")

    def revolve(self, profile, plane, axis_point, axis_dir, angle_deg):
        face = self._face_from_profile(profile, plane)
        ax = gp_Ax1(_p(axis_point), _d(axis_dir))
        shape = BRepPrimAPI_MakeRevol(face, ax, math.radians(float(angle_deg))).Shape()
        return self._check(shape, "revolve")

    # ------------------------------------------------------------ boolean
    def boolean(self, op, target, tool, nondestructive=False):
        tl, ol = self._as_shape_list(target), self._as_shape_list(tool)
        if not tl or not ol:
            raise KernelError("PARAM_INVALID", "boolean needs both target and tool bodies")
        a = self._fuse_many(tl)
        b = self._fuse_many(ol)
        if nondestructive:
            # 只读查询专用：OCC 的布尔会把容差/修复写回**入参**（结果与入参共享 TShape），
            # 连切几十刀就能把活模型洗脏（内部点分类 IN -> ON）。这里先深拷贝，查询永不落地。
            a = BRepBuilderAPI_Copy(a, True).Shape()
            b = BRepBuilderAPI_Copy(b, True).Shape()
        if op == "unite":
            r = BRepAlgoAPI_Fuse(a, b)
        elif op == "subtract":
            r = BRepAlgoAPI_Cut(a, b)
        elif op == "intersect":
            r = BRepAlgoAPI_Common(a, b)
        else:
            raise KernelError("PARAM_INVALID", f"unknown boolean op {op}")
        try:
            r.SetRunParallel(True)          # 大面数布尔提速（齿轮/扫掠体互相合并时最明显）
            r.SetFuzzyValue(max(1e-5, self.tol * 0.1))
        except Exception:
            pass
        r.Build()
        if not r.IsDone():
            raise KernelError("GEOM_FAILED", f"boolean {op} failed (kernel returned not done)")
        shape = r.Shape()
        if self._is_empty(shape):
            if op == "unite":
                # 两个体不相交或只相切时 fuse 会返回空：退化成 compound 保住两个体，
                # 不向上抛异常（AI 侧通常会连续建模，崩在这里代价很大）。
                comp = TopoDS_Compound()
                bld = BRep_Builder()
                bld.MakeCompound(comp)
                bld.Add(comp, a)
                bld.Add(comp, b)
                return comp
            raise KernelError("GEOM_FAILED", f"boolean {op} produced empty result")
        try:
            return self._check(shape, "boolean:" + op)
        except KernelError:
            # 先试一次自愈：ShapeFix 能救回大部分"局部面退化"的布尔结果，
            # 比直接抛 GEOM_FAILED 让整条特征链断掉划算得多。
            try:
                healed = self._heal(shape)
                if healed is not None and not self._is_empty(healed):
                    return self._check(healed, "boolean:" + op + " (healed)")
            except KernelError:
                pass
            except Exception:
                pass
            if op != "unite":
                raise
            # fuse 出来是无效 B-rep（大面数体 + 扫掠体常见）：保成 compound 而不是崩掉
            comp = TopoDS_Compound()
            bld = BRep_Builder()
            bld.MakeCompound(comp)
            bld.Add(comp, a)
            bld.Add(comp, b)
            return comp

    def cut_many(self, target, tools):
        """一次 Cut 掉多把刀。

        分多次 Cut 时，刀与刀重叠的那块材料会被"各减一次"，
        体积偏小、面数偏多，实测螺纹孔从 2.0s 降到 0.8s。
        刀具用 compound 而不是 fuse：compound 不需要先算两把刀的交线。
        """
        tools = [t for t in tools if t is not None]
        if not tools:
            raise KernelError("PARAM_INVALID", "cut_many needs at least one tool")
        if len(tools) == 1:
            return self.boolean("subtract", target, tools[0])
        comp = TopoDS_Compound()
        bld = BRep_Builder()
        bld.MakeCompound(comp)
        for t in tools:
            bld.Add(comp, t)
        a = self._fuse_many(self._as_shape_list(target))
        r = BRepAlgoAPI_Cut(a, comp)
        try:
            r.SetRunParallel(True)
            r.SetFuzzyValue(max(1e-5, self.tol * 0.1))
        except Exception:
            pass
        r.Build()
        if not r.IsDone():
            raise KernelError("GEOM_FAILED", "cut_many failed (kernel returned not done)")
        shape = r.Shape()
        if self._is_empty(shape):
            raise KernelError("GEOM_FAILED", "cut_many produced empty result")
        try:
            return self._check(shape, "cut_many")
        except KernelError:
            try:
                healed = self._heal(shape)
                if healed is not None and not self._is_empty(healed):
                    return self._check(healed, "cut_many (healed)")
            except Exception:
                pass
            raise

    def _fuse_many(self, shapes):
        """一次 Fuse 全部：把它们塞进一个 compound 当"工具"，比逐个串行 fuse 快数倍。"""
        shapes = [s for s in shapes if s is not None]
        if not shapes:
            raise KernelError("PARAM_INVALID", "fuse needs at least one shape")
        if len(shapes) == 1:
            return shapes[0]
        comp = TopoDS_Compound()
        bld = BRep_Builder()
        bld.MakeCompound(comp)
        for s in shapes[1:]:
            bld.Add(comp, s)
        r = BRepAlgoAPI_Fuse(shapes[0], comp)
        try:
            r.SetRunParallel(True)
            r.SetFuzzyValue(max(1e-5, self.tol * 0.1))
        except Exception:
            pass
        r.Build()
        if not r.IsDone():
            raise KernelError("GEOM_FAILED", "fuse of multiple targets failed")
        return r.Shape()

    def _as_shape_list(self, v):
        """接受 shape 或 TopoItem（引擎传的是后者），并解包出内核句柄。"""
        if v is None:
            return []
        raw = list(v) if isinstance(v, (list, tuple)) else [v]
        out = []
        for x in raw:
            if x is None:
                continue
            h = getattr(x, "handle", x)
            if h is not None:
                out.append(h)
        return out

    # ------------------------------------------------------------ modifiers
    def fillet(self, shape, edges, radius):
        """radius 可以是标量（等半径）或 [r1, r2]（沿边变半径，NX 的可变倒圆）。"""
        edges = self._as_shape_list(edges)
        if not edges:
            raise KernelError("PARAM_INVALID", "fillet needs at least one edge")
        mk = BRepFilletAPI_MakeFillet(shape)
        if isinstance(radius, (list, tuple)):
            if len(radius) != 2:
                raise KernelError("PARAM_INVALID", "variable fillet needs radius:[r_start, r_end]")
            r1, r2 = float(radius[0]), float(radius[1])
            for e in edges:
                mk.Add(r1, r2, TopoDS.Edge(e))
            tag = f"R{r1:g}->{r2:g}"
        else:
            r1 = r2 = float(radius)
            for e in edges:
                mk.Add(r1, TopoDS.Edge(e))
            tag = f"R{r1:g}"
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              f"fillet {tag} failed on {len(edges)} edge(s); "
                              "try smaller radius or fillet edges one by one")
        return self._check(mk.Shape(), "fillet")

    def sketch_extrude(self, points, arcs, plane, distance, symmetric=False):
        """把求解后的 2D 折线（可选圆弧段）拉成实体。

        points  [[x,y], ...]  解算后的点，按顺序连成闭环（最后一点自动接回第 0 点）
        arcs    [{"from": i, "to": j, "center": [cx,cy]}, ...]  该段用圆弧代替直线
        """
        if not isinstance(points, (list, tuple)) or len(points) < 3:
            raise KernelError("PARAM_INVALID", "sketch needs >= 3 points")
        arc_map = {}
        for a in (arcs or []):
            arc_map[(int(a["from"]), int(a["to"]))] = a
            arc_map[(int(a["to"]), int(a["from"]))] = a   # 允许反向

        def proj(x, y):
            if plane == "XY":
                return gp_Pnt(float(x), float(y), 0)
            if plane == "XZ":
                return gp_Pnt(float(x), 0, float(y))
            if plane == "YZ":
                return gp_Pnt(0, float(x), float(y))
            raise KernelError("PARAM_INVALID", f"plane must be XY|XZ|YZ, got {plane}")

        pts = [(float(p[0]), float(p[1])) for p in points]
        n = len(pts)
        wire_mk = BRepBuilderAPI_MakeWire()
        for i in range(n):
            j = (i + 1) % n
            a = arc_map.get((i, j))
            p1 = proj(*pts[i])
            p2 = proj(*pts[j])
            if a is None:
                e = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
            else:
                cx, cy = (float(v) for v in a["center"])
                d1 = (pts[i][0] - cx, pts[i][1] - cy)
                d2 = (pts[j][0] - cx, pts[j][1] - cy)
                r = math.hypot(*d1)
                if r < 1e-9:
                    raise KernelError("PARAM_INVALID", f"arc {i}->{j}: point coincides with center")
                ux, uy = d1[0] / r + d2[0] / r, d1[1] / r + d2[1] / r
                if math.hypot(ux, uy) < 1e-6:          # ≈180°：两个单位向量抵消，需按面积定侧
                    nx, ny = -d1[1] / r, d1[0] / r
                    cands = [(cx + r * nx, cy + r * ny), (cx - r * nx, cy - r * ny)]
                    mx, my = max(cands, key=lambda c: abs(
                        _loop_area(pts, i, j, c)))
                else:
                    m = math.hypot(ux, uy)
                    mx, my = cx + r * ux / m, cy + r * uy / m
                arc = GC_MakeArcOfCircle(p1, proj(mx, my), p2).Value()
                e = BRepBuilderAPI_MakeEdge(arc).Edge()
            wire_mk.Add(e)
        if not wire_mk.IsDone():
            raise KernelError("GEOM_FAILED", "sketch wire not closed")
        face = BRepBuilderAPI_MakeFace(wire_mk.Wire()).Face()
        vec = {"XY": gp_Vec(0, 0, 1), "XZ": gp_Vec(0, 1, 0), "YZ": gp_Vec(1, 0, 0)}[plane]
        d = float(distance)
        v = vec.Scaled(d)
        if symmetric:
            half = d / 2.0
            u = vec.Normalized()
            face = TopoDS.Face(BRepBuilderAPI_Transform(
                face, _trsf_translation(gp_Vec(-u.X() * half, -u.Y() * half, -u.Z() * half))).Shape())
        return self._check(BRepPrimAPI_MakePrism(face, v).Shape(), "sketch")

    def oring_tool(self, center, main_radius, width, depth, axis=(0, 0, 1)):
        """O 形圈槽刀具：一段管状环，从 center 沿 -axis 切 depth 深。"""
        R = float(main_radius)
        w = float(width)
        d = float(depth)
        if w <= 0 or d <= 0:
            raise KernelError("PARAM_INVALID", "oring needs width>0 and depth>0")
        if R - w / 2.0 <= 0:
            raise KernelError("PARAM_INVALID", "oring: main_radius must exceed width/2")
        ax = [float(v) for v in axis]
        if abs(abs(ax[2]) - 1.0) > 1e-6:
            raise KernelError("PARAM_INVALID",
                              "oring only cuts along ±Z; rotate the body with a transform feature "
                              "or place the groove on a top/bottom face")
        tool = self.tube([0, 0, 0], 2.0 * (R + w / 2.0), 2.0 * (R - w / 2.0), d)
        # 刀具沿 -Z 下切：z 从 (center_z - depth) 长到 center_z
        z0 = float(center[2]) - (d if ax[2] > 0 else -d)
        return self.transform(tool, translate=[float(center[0]), float(center[1]), z0])

    def mass_props(self, shape):
        """体积/表面积/质心/惯性张量与主轴（绕质心）。"""
        from OCP.GProp import GProp_GProps
        from OCP.BRepGProp import BRepGProp as _BP
        p = GProp_GProps()
        _BP.VolumeProperties_s(shape, p)
        s = GProp_GProps()
        _BP.SurfaceProperties_s(shape, s)
        c = p.CentreOfMass()
        mat = p.MatrixOfInertia()          # 3x3，绕质心
        rows = [[mat.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]
        moments, axes = _sym3_eigen(rows)
        return {
            "volume": p.Mass(),
            "surface": s.Mass(),
            "centroid": [c.X(), c.Y(), c.Z()],
            "inertia": rows,
            "principal_moments": moments,
            "principal_axes": axes,
        }

    def chamfer(self, shape, edges, distance):
        edges = self._as_shape_list(edges)
        if not edges:
            raise KernelError("PARAM_INVALID", "chamfer needs at least one edge")
        mk = BRepFilletAPI_MakeChamfer(shape)
        for e in edges:
            mk.Add(float(distance), TopoDS.Edge(e))
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED", f"chamfer {distance} failed on {len(edges)} edge(s)")
        return self._check(mk.Shape(), "chamfer")

    def shell(self, shape, faces, thickness):
        faces = self._as_shape_list(faces)
        # cadquery-ocp 的 MakeThickSolidByJoin 只收 List_TopoDS_Shape，传 Python list 会 TypeError
        lst = List_TopoDS_Shape()
        for f in faces:
            lst.Append(TopoDS.Face(f))
        mk = BRepOffsetAPI_MakeThickSolid()
        try:
            mk.MakeThickSolidByJoin(shape, lst, -abs(float(thickness)), self.tol,
                                    BRepOffset_Skin, False, False, GeomAbs_Arc)
        except Exception as e:
            raise KernelError("GEOM_FAILED", f"shell construction failed: {e}")
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              f"shell t={thickness} failed; wall thickness may exceed local radius")
        return self._check(mk.Shape(), "shell")

    # ------------------------------------------------------------ 扩展基本体
    def torus(self, center, main_radius, tube_radius, axis=(0, 0, 1)):
        ax = gp_Ax2(_p(center), _d(axis))
        shape = BRepPrimAPI_MakeTorus(ax, float(main_radius), float(tube_radius)).Shape()
        return self._check(shape, "torus")

    def tube(self, origin, outer_diameter, inner_diameter, height):
        od, idm, h = float(outer_diameter), float(inner_diameter), float(height)
        if idm >= od:
            raise KernelError("PARAM_INVALID", "tube: inner_diameter must be < outer_diameter")
        o = [float(v) for v in origin]
        outer = self.cylinder(o, od, h)
        inner = self.cylinder([o[0], o[1], o[2] - 1.0], idm, h + 2.0)
        return self.boolean("subtract", outer, inner)

    def prism(self, origin, sides, radius, height, angle_offset_deg=0.0):
        n = int(sides)
        if n < 3:
            raise KernelError("PARAM_INVALID", "prism: sides must be >= 3")
        o = [float(v) for v in origin]
        r = float(radius)
        mp = BRepBuilderAPI_MakePolygon()
        for i in range(n):
            a = math.radians(float(angle_offset_deg)) + 2.0 * math.pi * i / n
            mp.Add(gp_Pnt(o[0] + r * math.cos(a), o[1] + r * math.sin(a), o[2]))
        mp.Close()
        if not mp.IsDone():
            raise KernelError("GEOM_FAILED", "prism: polygon not closed")
        face = BRepBuilderAPI_MakeFace(mp.Wire()).Face()
        shape = BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, float(height))).Shape()
        return self._check(shape, "prism")

    # ------------------------------------------------------------ 变换 / 扫掠 / 放样
    def transform(self, shape, translate=None, rotate=None, scale=None, mirror=None,
                  scale_origin=(0, 0, 0)):
        steps = []
        if scale is not None:
            t = gp_Trsf()
            t.SetScale(_p(scale_origin), float(scale))
            steps.append(t)
        if mirror is not None:
            t = gp_Trsf()
            if isinstance(mirror, dict):
                pt = mirror.get("point", [0, 0, 0])
                nrm = mirror.get("normal", [1, 0, 0])
            else:
                pt, nrm = [0, 0, 0], mirror
            t.SetMirror(gp_Ax2(_p(pt), _d(nrm)))
            steps.append(t)
        if rotate is not None:
            t = gp_Trsf()
            t.SetRotation(gp_Ax1(_p(rotate.get("axis_point", [0, 0, 0])),
                                 _d(rotate.get("axis_dir", [0, 0, 1]))),
                          math.radians(float(rotate.get("angle_deg", 0.0))))
            steps.append(t)
        if translate is not None:
            t = gp_Trsf()
            t.SetTranslation(gp_Vec(float(translate[0]), float(translate[1]), float(translate[2])))
            steps.append(t)
        if not steps:
            raise KernelError("PARAM_INVALID",
                              "transform needs at least one of translate/rotate/scale/mirror")
        tr = steps[0]
        for t in steps[1:]:
            tr.Multiply(t)
        out = BRepBuilderAPI_Transform(shape, tr, True).Shape()
        return self._check(out, "transform")

    def _resample_path(self, pts, target_steps=48):
        """按总长等距重采样，避免截面间隔过大时 B-spline 缝面抖动。"""
        if len(pts) < 2:
            return pts
        total = 0.0
        for i in range(len(pts) - 1):
            total += gp_Vec(pts[i], pts[i + 1]).Magnitude()
        if total < 1e-9:
            return pts
        step = total / float(max(8, int(target_steps)))
        out = [pts[0]]
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            seg = gp_Vec(a, b).Magnitude()
            n = max(1, int(math.ceil(seg / step)))
            for k in range(1, n + 1):
                s = k / float(n)
                out.append(gp_Pnt(a.X() + (b.X() - a.X()) * s,
                                  a.Y() + (b.Y() - a.Y()) * s,
                                  a.Z() + (b.Z() - a.Z()) * s))
        return out

    def _fix_orientation(self, shape):
        """ThruSections 有时输出朝内的实体，用 ShapeFix 修正。"""
        try:
            if self.measure(shape)["volume"] < 0:
                sf = ShapeFix_Solid(TopoDS.Solid(shape))
                sf.Perform()
                out = sf.Solid()
                if self.measure(out)["volume"] > 0:
                    return out
        except Exception:
            pass
        return shape

    def _rmf_frames(self, pts):
        """沿路径传播旋转最小化框架，避免截面随 Frenet 框架扭转。"""
        n = len(pts)
        tans = []
        for i in range(n):
            if i == 0:
                vv = gp_Vec(pts[0], pts[1])
            elif i == n - 1:
                vv = gp_Vec(pts[n - 2], pts[n - 1])
            else:
                vv = gp_Vec(pts[i - 1], pts[i + 1])
            if vv.Magnitude() < 1e-9:
                vv = gp_Vec(0, 0, 1)
            vv.Normalize()
            tans.append(vv)
        t0 = tans[0]
        up = gp_Vec(0, 0, 1) if abs(t0.Z()) < 0.9 else gp_Vec(1, 0, 0)
        u = up.Crossed(t0)
        if u.Magnitude() < 1e-9:
            u = gp_Vec(1, 0, 0).Crossed(t0)
        u.Normalize()
        frames = []
        for i in range(n):
            if i > 0:
                a, b = tans[i - 1], tans[i]
                ax = a.Crossed(b)
                s = ax.Magnitude()
                if s > 1e-9:
                    ax.Divide(s)
                    ang = math.atan2(s, a.Dot(b))
                    u = _rotate_vec(u, ax, ang)
            proj = tans[i].Dot(u)
            u = gp_Vec(u.X() - tans[i].X() * proj,
                       u.Y() - tans[i].Y() * proj,
                       u.Z() - tans[i].Z() * proj)
            if u.Magnitude() < 1e-9:
                u = gp_Vec(1, 0, 0).Crossed(tans[i])
            u.Normalize()
            vv = tans[i].Crossed(u)
            vv.Normalize()
            frames.append((u, vv))
        return frames

    def _smooth_path(self, pts, corner_radius=None, segs=8):
        """把折线拐角倒成圆弧采样点，避免 MakePipe 在尖角处自交。"""
        if len(pts) < 3:
            return pts
        out = [pts[0]]
        for i in range(1, len(pts) - 1):
            a, b, c = pts[i - 1], pts[i], pts[i + 1]
            v1, v2 = gp_Vec(a, b), gp_Vec(b, c)
            l1, l2 = v1.Magnitude(), v2.Magnitude()
            if l1 < 1e-9 or l2 < 1e-9:
                continue
            v1n, v2n = v1.Normalized(), v2.Normalized()
            cosang = max(-1.0, min(1.0, v1n.Dot(v2n)))
            ang = math.acos(cosang)
            if ang < math.radians(8.0):
                out.append(b)
                continue
            r = float(corner_radius) if corner_radius else min(l1, l2) * 0.25
            half = ang / 2.0
            t = min(r * math.tan(half), l1 * 0.45, l2 * 0.45)
            rr = t / math.tan(half) if half > 1e-6 else 0.0
            if rr <= 1e-9:
                out.append(b)
                continue
            # 真圆弧：圆心在角平分线上，半径 rr
            bx = (v2n.X() - v1n.X(), v2n.Y() - v1n.Y(), v2n.Z() - v1n.Z())
            bl = math.sqrt(bx[0] ** 2 + bx[1] ** 2 + bx[2] ** 2)
            if bl < 1e-9:
                out.append(b)
                continue
            bis = (bx[0] / bl, bx[1] / bl, bx[2] / bl)
            dd = rr / math.sin(half)
            O = (b.X() + bis[0] * dd, b.Y() + bis[1] * dd, b.Z() + bis[2] * dd)
            p1 = (b.X() - v1n.X() * t, b.Y() - v1n.Y() * t, b.Z() - v1n.Z() * t)
            ax = (v1n.Y() * v2n.Z() - v1n.Z() * v2n.Y(),
                  v1n.Z() * v2n.X() - v1n.X() * v2n.Z(),
                  v1n.X() * v2n.Y() - v1n.Y() * v2n.X())
            axl = math.sqrt(ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2)
            if axl < 1e-9:
                out.append(b)
                continue
            ax = (ax[0] / axl, ax[1] / axl, ax[2] / axl)
            s0 = (p1[0] - O[0], p1[1] - O[1], p1[2] - O[2])
            total = math.pi - ang
            for k in range(segs + 1):
                th = total * k / float(segs)
                c, s = math.cos(th), math.sin(th)
                kv = (ax[1] * s0[2] - ax[2] * s0[1],
                      ax[2] * s0[0] - ax[0] * s0[2],
                      ax[0] * s0[1] - ax[1] * s0[0])
                kd = ax[0] * s0[0] + ax[1] * s0[1] + ax[2] * s0[2]
                out.append(gp_Pnt(O[0] + s0[0] * c + kv[0] * s + ax[0] * kd * (1 - c),
                                  O[1] + s0[1] * c + kv[1] * s + ax[1] * kd * (1 - c),
                                  O[2] + s0[2] * c + kv[2] * s + ax[2] * kd * (1 - c)))
        out.append(pts[-1])
        dedup = [out[0]]
        for q in out[1:]:
            last = dedup[-1]
            if (q.X() - last.X()) ** 2 + (q.Y() - last.Y()) ** 2 + (q.Z() - last.Z()) ** 2 > 1e-14:
                dedup.append(q)
        return dedup

    def sweep(self, profile, path, closed=False, corner_radius=None, corner_segments=8,
              sections=None):
        pts = self._smooth_path([_p(q) for q in path], corner_radius, int(corner_segments))
        # 截面数按路径总转角自适应（每 8 度一个截面，6~48），比固定 corner_segments*6 快一半以上
        turn = 0.0
        for i in range(1, len(pts) - 1):
            v1 = gp_Vec(pts[i - 1], pts[i])
            v2 = gp_Vec(pts[i], pts[i + 1])
            if v1.Magnitude() > 1e-9 and v2.Magnitude() > 1e-9:
                c = v1.Normalized().Dot(v2.Normalized())
                turn += math.acos(max(-1.0, min(1.0, c)))
        if sections:
            nsec = int(sections)
        else:
            nsec = int(max(6, min(120, math.ceil(math.degrees(turn) / 8.0) + 4)))
        pts = self._resample_path(pts, nsec)
        if len(pts) < 2:
            raise KernelError("PARAM_INVALID", "sweep: path needs >= 2 points")
        if not isinstance(profile, (list, tuple)) or len(profile) < 3:
            raise KernelError("PARAM_INVALID", "sweep: profile needs >= 3 [u,v] points")
        # 沿路径逐点放截面，再用 ThruSections 缝合：比 MakePipe 稳（MakePipe 在曲率突变处易出无效 B-rep）
        frames = self._rmf_frames(pts)
        prof = [(float(pt[0]), float(pt[1])) for pt in profile]
        mk = BRepOffsetAPI_ThruSections(True, False, self.tol)
        for i, q in enumerate(pts):
            u, v = frames[i]
            mp = BRepBuilderAPI_MakePolygon()
            for pu, pv in prof:
                mp.Add(gp_Pnt(q.X() + u.X() * pu + v.X() * pv,
                              q.Y() + u.Y() * pu + v.Y() * pv,
                              q.Z() + u.Z() * pu + v.Z() * pv))
            mp.Close()
            if not mp.IsDone():
                raise KernelError("GEOM_FAILED", "sweep: section wire not closed")
            mk.AddWire(mp.Wire())
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              "sweep failed: section may be too large for the bend radius")
        return self._check(self._fix_orientation(mk.Shape()), "sweep")

    def loft(self, sections, ruled=False):
        if not isinstance(sections, (list, tuple)) or len(sections) < 2:
            raise KernelError("PARAM_INVALID", "loft needs >= 2 sections")
        mk = BRepOffsetAPI_ThruSections(True, bool(ruled), self.tol)
        for sec in sections:
            if isinstance(sec, dict):
                prof = sec.get("profile")
                plane = sec.get("plane", "XY")
                off = sec.get("offset", [0, 0, 0])
            else:
                prof, plane, off = sec, "XY", [0, 0, 0]
            face = self._face_from_profile(prof, plane)
            if any(abs(float(x)) > 1e-12 for x in off):
                tr = _trsf_translation(gp_Vec(float(off[0]), float(off[1]), float(off[2])))
                face = TopoDS.Face(BRepBuilderAPI_Transform(face, tr, True).Shape())
            mk.AddWire(BRepTools.OuterWire_s(face))
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              "loft failed: sections should be non-crossing and similarly oriented")
        return self._check(mk.Shape(), "loft")

    # ------------------------------------------------------------ 3D 轮廓 / 弹簧 / 齿轮
    def _polygon_prism(self, pts3d, height, direction=(0.0, 0.0, 1.0), what="polygon"):
        """把一串共面 3D 点连成闭合 wire，沿 direction 拉伸 height。"""
        mp = BRepBuilderAPI_MakePolygon()
        for q in pts3d:
            mp.Add(_p(q))
        mp.Close()
        if not mp.IsDone():
            raise KernelError("GEOM_FAILED", "%s: polygon not closed" % what)
        try:
            face = BRepBuilderAPI_MakeFace(mp.Wire(), True).Face()
        except Exception as e:
            raise KernelError("GEOM_FAILED", "%s: wire is not planar (%s)" % (what, e))
        dv = _d(direction)
        return self._check(
            BRepPrimAPI_MakePrism(face, gp_Vec(dv.X() * height, dv.Y() * height, dv.Z() * height)).Shape(),
            what)

    def helix(self, center=(0, 0, 0), radius=10.0, pitch=5.0, turns=4.0,
              wire_diameter=2.0, handed="right", segments_per_turn=48,
              closed_ends=False, end_turns=1.0):
        """螺旋弹簧：沿螺旋线扫掠圆截面。handed=right|left。

        closed_ends=True 时两端各压紧 end_turns 圈（圈距=线径，端面自锁）——
        这是实物弹簧的做法：两端并紧、中间按 pitch 升程，总高
        2*end_turns*wire + (turns-2*end_turns)*pitch，比全长等距更省空间也更好看。
        """
        radius = float(radius); pitch = float(pitch); turns = float(turns)
        wire_diameter = float(wire_diameter)
        if radius <= 0 or wire_diameter <= 0 or turns <= 0 or pitch == 0:
            raise KernelError("PARAM_INVALID",
                              "helix needs radius>0, wire_diameter>0, turns>0 and pitch!=0")
        spt = max(24, int(segments_per_turn))
        n = max(48, int(abs(turns) * spt))
        sgn = 1.0 if str(handed).lower().startswith("r") else -1.0
        cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
        # 端部并紧：把"圈数 u -> 高度 z"从线性改成三段折线（并紧段/工作段/并紧段）。
        ends = 0.0
        if closed_ends:
            ends = max(0.0, float(end_turns))
            if 2.0 * ends >= turns:
                raise KernelError("PARAM_INVALID",
                                  "closed_ends needs turns > 2*end_turns (got turns=%g, "
                                  "end_turns=%g)" % (turns, ends))
        active = max(0.0, turns - 2.0 * ends)

        def _z_of(u):
            if not closed_ends:
                return pitch * u
            if u <= ends:
                return wire_diameter * u
            if u <= ends + active:
                return wire_diameter * ends + pitch * (u - ends)
            return (wire_diameter * ends + pitch * active
                    + wire_diameter * (u - ends - active))

        pts = []
        for i in range(n + 1):
            u = turns * i / n
            t = 2.0 * math.pi * u
            pts.append((cx + radius * math.cos(sgn * t),
                        cy + radius * math.sin(sgn * t),
                        cz + _z_of(u)))
        seg = max(8, spt // 2)
        prof = [[wire_diameter / 2.0 * math.cos(2 * math.pi * k / seg),
                 wire_diameter / 2.0 * math.sin(2 * math.pi * k / seg)] for k in range(seg)]
        return self.sweep(prof, pts, False, None, 4,
                          sections=max(32, int(abs(turns) * spt * 0.75)))

    def slot_tool(self, position, length, width, depth, direction=(1, 0, 0)):
        """腰形槽（长圆孔）的刀具实体：两个端柱 + 中间方块，沿 -Z 挖深 depth。"""
        length = float(length); width = float(width); depth = float(depth)
        if width <= 0 or depth <= 0 or length < 0:
            raise KernelError("PARAM_INVALID", "slot needs width>0, depth>0, length>=0")
        r = width / 2.0
        mid = self.box([-length / 2.0, -r, -depth], length, width, depth)
        c1 = self.cylinder([-length / 2.0, 0.0, -depth], width, depth)
        c2 = self.cylinder([length / 2.0, 0.0, -depth], width, depth)
        tool = self.boolean("unite", self.boolean("unite", mid, c1), c2)
        ang = math.degrees(math.atan2(float(direction[1]), float(direction[0])))
        if abs(ang) > 1e-9:
            tool = self.transform(tool, rotate={"axis_point": [0, 0, 0],
                                                "axis_dir": [0, 0, 1],
                                                "angle_deg": ang})
        return self.transform(tool, translate=list(position))

    def thread(self, center=(0, 0, 0), diameter=10.0, pitch=1.5, length=10.0,
               depth=None, handed="right", inward=False,
               sections_per_turn=24):
        """螺纹牙体：沿螺旋线扫掠三角牙型，返回"牙"这个独立实体。
        外螺纹把它 unite 到轴上，内螺纹把它从主体 subtract。
        center 是螺纹起点（= 起始截面中心），length 沿 +Z。
        inward=True 时牙尖朝轴心（内螺纹）。"""
        D = float(diameter); P = abs(float(pitch)); L = float(length)
        if D <= 0 or P <= 0 or L <= 0:
            raise KernelError("PARAM_INVALID",
                              "thread needs diameter>0, pitch>0, length>0")
        h = float(depth) if depth else 0.6 * P      # 牙高，默认 0.6P（ISO 粗牙经验值）
        if h <= 0 or h >= D * 0.45:
            raise KernelError("PARAM_INVALID",
                              "thread depth must be in (0, 0.45*diameter)")
        turns = L / P
        sgn = 1.0 if str(handed).lower().startswith("r") else -1.0
        r_out = D / 2.0
        # 牙根不能正好落在目标面上：完全相切会让布尔产生退化边再判定为无效 B-rep。
        # 让牙根朝"目标内部"多埋 1% 牙高，既能稳定布尔，肉眼看不出差别。
        bias = 0.01 * h
        r_mid = r_out - h / 2.0 + (bias if inward else -bias)
        w = P * 0.75                                # 牙底宽（沿轴向），近似 ISO 60° 三角牙
        spt = max(12, int(sections_per_turn))
        n = max(36, int(math.ceil(turns * spt)))
        cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
        # 截面坐标：u 沿径向、v 沿轴向。梯形牙型（牙底宽 0.75P、牙顶宽 0.25P）——
        # 纯三角形牙尖在三角化后是一排台阶，梯形才是真螺纹的样子。
        tw = P * 0.125                              # 牙顶半宽 = 0.25P/2
        if inward:
            prof = [(h / 2.0, -w / 2.0), (-h / 2.0, -tw), (-h / 2.0, tw), (h / 2.0, w / 2.0)]
        else:
            prof = [(-h / 2.0, -w / 2.0), (h / 2.0, -tw), (h / 2.0, tw), (-h / 2.0, w / 2.0)]
        # ruled=True（直纹面）必须开：平滑插值会在螺旋段之间过冲，牙尖跑到半径 5.66 去
        #（diameter 10 的螺纹 bbox 却到 ±8.9），相邻截面之间本来也该是直线，直纹更准也更快。
        mk = BRepOffsetAPI_ThruSections(True, True, self.tol)
        # 牙型沿轴跨 ±w/2，所以整体上抬 w/2：让螺纹恰好占满 center..center+length，
        # 不会在起点下面多出半牙。
        span = max(L - w, L * 0.5)
        for i in range(n + 1):
            th = sgn * 2.0 * math.pi * turns * i / n
            z = cz + w / 2.0 + span * i / float(n)
            ct, st = math.cos(th), math.sin(th)
            px = cx + r_mid * ct
            py = cy + r_mid * st
            mp = BRepBuilderAPI_MakePolygon()
            for pu, pv in prof:
                mp.Add(gp_Pnt(px + pu * ct, py + pu * st, z + pv))
            mp.Close()
            if not mp.IsDone():
                raise KernelError("GEOM_FAILED", "thread: section wire not closed")
            mk.AddWire(mp.Wire())
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              "thread sweep failed: reduce depth or increase pitch")
        return self._check(self._fix_orientation(mk.Shape()), "thread")

    def rib(self, p0, p1, height, thickness, direction=(0, 0, 1)):
        """筋板：底面两点 p0->p1 之间的薄板，沿 direction 长 height。"""
        height = float(height); thickness = float(thickness)
        if height <= 0 or thickness <= 0:
            raise KernelError("PARAM_INVALID", "rib needs height>0 and thickness>0")
        ux = float(p1[0]) - float(p0[0]); uy = float(p1[1]) - float(p0[1])
        L = math.hypot(ux, uy)
        if L < 1e-9:
            raise KernelError("PARAM_INVALID", "rib needs p0 != p1")
        ux /= L; uy /= L
        nx, ny = -uy, ux            # 水平法向
        h = thickness / 2.0
        quad = [
            [float(p0[0]) - nx * h, float(p0[1]) - ny * h, float(p0[2])],
            [float(p1[0]) - nx * h, float(p1[1]) - ny * h, float(p1[2])],
            [float(p1[0]) + nx * h, float(p1[1]) + ny * h, float(p1[2])],
            [float(p0[0]) + nx * h, float(p0[1]) + ny * h, float(p0[2])],
        ]
        return self._polygon_prism(quad, height, direction, "rib")

    # ------------------------------------------------------------ surfaces (shells)
    def _wire_from_points(self, pts, closed=False):
        mk = BRepBuilderAPI_MakePolygon()
        for q in pts:
            mk.Add(gp_Pnt(float(q[0]), float(q[1]), float(q[2])))
        if closed:
            mk.Close()
        if not mk.IsDone():
            raise KernelError("PARAM_INVALID", "wire needs >= 2 valid points")
        return mk.Wire()

    def _loft_shell(self, curves, solid=False, ruled=False):
        mk = BRepOffsetAPI_ThruSections(bool(solid), bool(ruled), self.tol)
        try:
            mk.CheckCompatibility(False)
        except Exception:
            pass
        for c in curves:
            if len(c) < 2:
                raise KernelError("PARAM_INVALID", "loft needs every curve to have >= 2 points")
            mk.AddWire(self._wire_from_points(c, False))
        mk.Build()
        return self._check(mk.Shape(), "loft_surface")

    def move_face(self, shape, faces, distance):
        """同步建模「移动面」：把选中的面沿其法向整体推 distance（正=加料，负=减料）。

        做法：把面用 MakePrism 扫成一个厚 |d| 的实体，再与本体做并/差。
        对平面面片等价于真正的面平移；对圆柱面是径向涨大/缩小（同心）。
        """
        d = float(distance)
        if abs(d) < 1e-9 or not faces:
            return shape
        tool = None
        for f in faces:
            handle = getattr(f, "handle", f)
            n = getattr(f, "normal", None) or self.face_normal(TopoDS.Face(handle))
            if n is None:
                raise KernelError("PARAM_INVALID", "move_face: cannot get face normal")
            vec = gp_Vec(n[0] * d, n[1] * d, n[2] * d)
            mk = BRepPrimAPI_MakePrism(TopoDS.Face(handle), vec)
            if not mk.IsDone():
                continue
            piece = mk.Shape()
            tool = piece if tool is None else self.boolean("unite", tool, piece)
        if tool is None:
            raise KernelError("GEOM_FAILED", "move_face: nothing swept")
        return self.boolean("unite" if d > 0 else "subtract", shape, tool)

    # ---------------- 曲线工具 ----------------
    def _curve_axes(self, plane):
        key = str(plane or "XY").upper()
        if key == "XZ":
            return 0, 2
        if key == "YZ":
            return 1, 2
        return 0, 1

    def curve_offset(self, points, plane="XY", distance=5.0, closed=False):
        """平面内偏置折线：每个顶点按前后段平均法向偏移 distance。"""
        pts = [[float(c) for c in p] for p in (points or [])]
        if len(pts) < 2:
            raise KernelError("PARAM_INVALID", "curve_offset needs at least 2 points")
        ia, ib = self._curve_axes(plane)
        d = float(distance)
        n = len(pts)
        out = []
        for i in range(n):
            if i == 0:
                a, b = pts[0], pts[1]
            elif i == n - 1:
                a, b = pts[-2], pts[-1]
            else:
                a, b = pts[i - 1], pts[i + 1]
            dx = b[ia] - a[ia]
            dy = b[ib] - a[ib]
            ln = math.hypot(dx, dy)
            if ln < 1e-12:
                out.append(list(pts[i]))
                continue
            # 二维法向：(-dy, dx)
            nx = -dy / ln * d
            ny = dx / ln * d
            q = list(pts[i])
            q[ia] += nx
            q[ib] += ny
            out.append(q)
        if closed and (out[0][ia] != out[-1][ia] or out[0][ib] != out[-1][ib]):
            out.append(list(out[0]))
        return self._wire_from_points(out, False)

    def curve_bridge(self, curve_a, curve_b, samples=12):
        """桥接曲线：两端点之间用三次 Hermite（切向取各自端点段方向）过渡。"""
        a = [[float(c) for c in p] for p in (curve_a or [])]
        b = [[float(c) for c in p] for p in (curve_b or [])]
        if len(a) < 2 or len(b) < 2:
            raise KernelError("PARAM_INVALID", "curve_bridge needs two curves with >=2 points")
        p0, p1 = a[-1], b[0]
        t0 = [p0[i] - a[-2][i] for i in range(3)]
        t1 = [b[1][i] - p1[i] for i in range(3)]
        n = max(4, int(samples))
        out = []
        for k in range(n + 1):
            t = k / float(n)
            h00 = 2 * t ** 3 - 3 * t ** 2 + 1
            h10 = t ** 3 - 2 * t ** 2 + t
            h01 = -2 * t ** 3 + 3 * t ** 2
            h11 = t ** 3 - t ** 2
            q = [h00 * p0[i] + h10 * t0[i] + h01 * p1[i] + h11 * t1[i] for i in range(3)]
            out.append(q)
        return self._wire_from_points(out, False)

    def curve_spline(self, points, closed=False):
        """通过给定点的插值样条曲线。"""
        pts = [[float(c) for c in p] for p in (points or [])]
        if len(pts) < 2:
            raise KernelError("PARAM_INVALID", "curve_spline needs at least 2 points")
        # OCP 未导出 TColgp 点数组，GeomAPI_Interpolate 无法构造输入；
        # 这里用 Catmull-Rom 样条采样成密集折线（几何上贴合插值曲线，可直接扫掠/放样）。
        seq = list(pts)
        if closed and (seq[0] != seq[-1]):
            seq.append(list(seq[0]))
        out = []
        for i in range(len(seq) - 1):
            p0 = seq[max(0, i - 1)]
            p1 = seq[i]
            p2 = seq[i + 1]
            p3 = seq[min(len(seq) - 1, i + 2)]
            steps = 12
            for s in range(steps):
                t = s / float(steps)
                t2, t3 = t * t, t * t * t
                q = []
                for k in range(3):
                    q.append(0.5 * ((2 * p1[k]) + (-p0[k] + p2[k]) * t +
                                    (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2 +
                                    (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3))
                out.append(q)
        out.append(list(seq[-1]))
        return self._wire_from_points(out, False)

    def curve_project(self, curve, target, direction=(0, 0, 1)):
        """把曲线沿方向投影到目标形状上。"""
        from OCP.BRepProj import BRepProj_Projection
        d = gp_Dir(float(direction[0]), float(direction[1]), float(direction[2]))
        wire = self._wire_from_points(curve, False)
        prj = BRepProj_Projection(wire, target, d)
        if not prj.IsDone():
            raise KernelError("GEOM_FAILED", "curve_project failed")
        return prj.Shape()

    def curve_trim(self, points, plane_point=(0, 0, 0), plane_normal=(1, 0, 0), keep="+"):
        """用平面裁剪折线，保留一侧的线段。"""
        pts = [[float(c) for c in p] for p in (points or [])]
        if len(pts) < 2:
            raise KernelError("PARAM_INVALID", "curve_trim needs at least 2 points")
        pp = [float(c) for c in plane_point]
        nn = [float(c) for c in plane_normal]
        want = 1.0 if str(keep).startswith("+") else -1.0
        out = []
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            da = sum((a[k] - pp[k]) * nn[k] for k in range(3))
            db = sum((b[k] - pp[k]) * nn[k] for k in range(3))
            sa = (da > 0) == (want > 0)
            sb = (db > 0) == (want > 0)
            if sa and sb:
                out.extend([a] if not out else [])
                out.append(b)
            elif sa != sb:
                t = da / (da - db) if abs(da - db) > 1e-12 else 0.0
                mid = [a[k] + (b[k] - a[k]) * t for k in range(3)]
                if sa:
                    if not out:
                        out.append(a)
                    out.append(mid)
                else:
                    if not out:
                        out.append(mid)
                    out.append(b)
                break
        if len(out) < 2:
            raise KernelError("GEOM_FAILED", "curve_trim: nothing left")
        return self._wire_from_points(out, False)

    def curve_split(self, points, at=0.5):
        """按参数位置 at(0~1) 或顶点序号把折线切成两段，返回 compound。"""
        pts = [[float(c) for c in p] for p in (points or [])]
        if len(pts) < 3:
            raise KernelError("PARAM_INVALID", "curve_split needs at least 3 points")
        n = len(pts)
        if isinstance(at, int) or (isinstance(at, float) and at >= 1.0):
            k = max(1, min(n - 2, int(at)))
        else:
            k = max(1, min(n - 2, int(round(float(at) * (n - 1)))))
        left = pts[:k + 1]
        right = pts[k:]
        return [self._wire_from_points(left, False), self._wire_from_points(right, False)]

    # ---------------- 质量属性 / 曲率 ----------------
    def inertia(self, shape, density=1.0):
        """体积惯性：质量、重心、惯性张量、主惯性矩与主轴。"""
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        mass = props.Mass() * float(density)
        c = props.CentreOfMass()
        mat = props.MatrixOfInertia()
        tensor = [[mat.Value(i + 1, j + 1) * float(density) for j in range(3)] for i in range(3)]
        pp = props.PrincipalProperties()
        moments = [m * float(density) for m in pp.Moments()]
        axes = []
        for d in (pp.FirstAxisOfInertia(), pp.SecondAxisOfInertia(), pp.ThirdAxisOfInertia()):
            axes.append([round(d.X(), 6), round(d.Y(), 6), round(d.Z(), 6)])
        return {
            "mass": mass,
            "density": float(density),
            "center_of_mass": [c.X(), c.Y(), c.Z()],
            "inertia": tensor,
            "principal_moments": moments,
            "principal_axes": axes,
        }

    def curvature(self, face):
        """面在参数中点处的曲率（高斯/平均/最大/最小）。"""
        ad = BRepAdaptor_Surface(TopoDS.Face(face))
        # 取 1/4 处而不是正中：圆柱/圆锥的中参数常正好落在 seam 边上，曲率会读成 0
        u = ad.FirstUParameter() + 0.25 * (ad.LastUParameter() - ad.FirstUParameter())
        v = ad.FirstVParameter() + 0.25 * (ad.LastVParameter() - ad.FirstVParameter())
        props = BRepLProp_SLProps(ad, u, v, 2, 1e-7)
        if not props.IsCurvatureDefined():
            raise KernelError("GEOM_FAILED", "curvature: not defined on this face")
        kmax = max(abs(props.MaxCurvature()), abs(props.MinCurvature()))
        return {
            "max_curvature": props.MaxCurvature(),
            "min_curvature": props.MinCurvature(),
            "mean_curvature": props.MeanCurvature(),
            "gaussian_curvature": props.GaussianCurvature(),
            "radius": (1.0 / kmax) if kmax > 1e-12 else None,
        }

    def jog(self, origin, length, width, thickness, step_height, step_at=0.5, direction="x+"):
        """错位折弯板：一块板在中途抬升 step_height，形成 Z 形台阶（钣金 jog）。"""
        o = [float(v) for v in origin]
        L = float(length); W = float(width); T = float(thickness)
        h = float(step_height)
        t = float(step_at)
        if L <= 0 or W <= 0 or T <= 0:
            raise KernelError("PARAM_INVALID", "jog needs length, width, thickness > 0")
        if not (0.05 < t < 0.95):
            raise KernelError("PARAM_INVALID", "jog.step_at must be between 0.05 and 0.95")
        side = str(direction or "x+").lower()
        a_len = L * t
        b_len = L - a_len
        if side.startswith("x"):
            lower = self.box(o, a_len, W, T)
            riser = self.box([o[0] + a_len, o[1], o[2]], max(T, h * 1.0), W, T + h)
            upper = self.box([o[0] + a_len + max(T, h), o[1], o[2] + h], b_len - max(T, h), W, T)
            return self._fix_orientation(self._fuse_many([lower, riser, upper]))
        lower = self.box(o, W, a_len, T)
        riser = self.box([o[0], o[1] + a_len, o[2]], W, max(T, h), T + h)
        upper = self.box([o[0], o[1] + a_len + max(T, h), o[2] + h], W, b_len - max(T, h), T)
        return self._fix_orientation(self._fuse_many([lower, riser, upper]))

    def mesh_import(self, path, unit_scale=1.0):
        """读 STL 网格成缝合壳（参考几何：不能直接参与实体布尔，可 sew/thicken 后再用）。"""
        from OCP.StlAPI import StlAPI_Reader
        if not os.path.exists(str(path)):
            raise KernelError("IO_FAILED", "mesh_import: file not found: %s" % path)
        reader = StlAPI_Reader()
        shape = TopoDS_Compound()
        bld = BRep_Builder()
        bld.MakeCompound(shape)
        ok = reader.Read(shape, str(path))
        if not ok:
            raise KernelError("GEOM_FAILED", "mesh_import: cannot read %s" % path)
        sh = shape
        s = float(unit_scale)
        if abs(s - 1.0) > 1e-9:
            trsf = gp_Trsf()
            trsf.SetScaleFactor(s)
            sh = BRepBuilderAPI_Transform(sh, trsf, True).Shape()
        return self.sew(sh, 1e-3, False)

    def compound(self, shapes):
        """把任意形状（实体/片体/线）打包成一个 compound，不做布尔。"""
        comp = TopoDS_Compound()
        bld = BRep_Builder()
        bld.MakeCompound(comp)
        n = 0
        for s in shapes or []:
            if s is not None:
                bld.Add(comp, getattr(s, "handle", s))
                n += 1
        if n == 0:
            raise KernelError("GEOM_FAILED", "compound: nothing to pack")
        return comp

    def sheet_from_wire(self, points, closed=True):
        """一串点连成线框再铺成一张平面片（壳）。"""
        w = self._wire_from_points(points, bool(closed))
        return self._check(BRepBuilderAPI_MakeFace(w, True).Face(), "sheet_from_wire")

    def ruled_surface(self, curve_a, curve_b):
        """直纹面：两条曲线之间直线连接铺成一张壳。"""
        return self._loft_shell([curve_a, curve_b], False, True)

    def loft_surface(self, curves, ruled=False):
        """通过曲线组：多串点逐层放样成一张光滑壳。"""
        if len(curves) < 2:
            raise KernelError("PARAM_INVALID", "loft_surface needs >= 2 curves")
        return self._loft_shell(curves, False, ruled)

    def n_side_patch(self, boundary, closed=True):
        """N 边曲面（简化）：把 N 条边界点串铺成一张平面片。"""
        return self.sheet_from_wire(boundary, closed)

    def bridge_surface(self, curve_a, curve_b, steps=6):
        """桥接曲面：两条曲线之间按线性插值插中间曲线再放样，得到过渡壳。"""
        if len(curve_a) != len(curve_b):
            raise KernelError("PARAM_INVALID", "bridge_surface needs equal point counts on both curves")
        n = max(2, int(steps))
        mid = []
        for k in range(n + 1):
            t = k / float(n)
            mid.append([[(1.0 - t) * p[0] + t * q[0],
                         (1.0 - t) * p[1] + t * q[1],
                         (1.0 - t) * p[2] + t * q[2]]
                        for p, q in zip(curve_a, curve_b)])
        return self._loft_shell(mid, False, False)

    def offset_surface(self, sheet, distance):
        """曲面偏置：整张壳沿法向偏置（正反看面的法向），用来做等壁厚片体。"""
        d = float(distance)
        if abs(d) < 1e-9:
            raise KernelError("PARAM_INVALID", "offset_surface distance must be non-zero")
        mk = BRepOffsetAPI_MakeOffsetShape()
        mk.PerformByJoin(sheet, d, self.tol, BRepOffset_Skin, False, False, GeomAbs_Arc, True)
        return self._check(mk.Shape(), "offset_surface")

    def trim_surface(self, sheet, plane_point, plane_normal, keep="+"):
        """曲面修剪：用平面切开一张壳，按质心在平面哪侧保留一半。"""
        pt = [float(v) for v in plane_point]
        nd = [float(v) for v in plane_normal]
        big = 1e4
        face_mk = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(pt[0], pt[1], pt[2]),
                                                 gp_Dir(nd[0], nd[1], nd[2])),
                                          -big, big, -big, big)
        blade = face_mk.Face()
        splitter = BRepAlgoAPI_Splitter()
        args = List_TopoDS_Shape(); args.Append(sheet)
        tools_l = List_TopoDS_Shape(); tools_l.Append(blade)
        splitter.SetArguments(args)
        splitter.SetTools(tools_l)
        try:
            splitter.SetRunParallel(True)
        except Exception:
            pass
        splitter.Build()
        if not splitter.IsDone():
            raise KernelError("GEOM_FAILED", "trim_surface: split failed")
        parts = []
        for kind in (TopAbs_FACE, TopAbs_SHELL):
            parts.extend(self._shapes_of(splitter.Shape(), kind))
        if not parts:
            raise KernelError("GEOM_FAILED", "trim_surface: nothing left")
        sign = 1.0 if str(keep).strip().lower() in ("+", "1", "true", "keep", "upper") else -1.0
        best = None; best_v = None
        for s in parts:
            c = self.measure(s)["center"]
            v = (c[0] - pt[0]) * nd[0] + (c[1] - pt[1]) * nd[1] + (c[2] - pt[2]) * nd[2]
            if best_v is None or v * sign > best_v * sign:
                best = s; best_v = v
        return self._check(best, "trim_surface")

    def surface_intersection(self, shape_a, shape_b):
        """相交曲线：两张壳/实体求交线（返回 wire 集合的 compound）。"""
        sec = BRepAlgoAPI_Section(shape_a, shape_b)
        try:
            sec.SetRunParallel(True)
        except Exception:
            pass
        sec.Build()
        if not sec.IsDone():
            raise KernelError("GEOM_FAILED", "surface_intersection failed")
        res = sec.Shape()
        if res is None:
            raise KernelError("GEOM_FAILED", "surface_intersection: the two shapes do not meet")
        try:
            if sec.SectionEdges().Size() <= 0:
                raise KernelError("GEOM_FAILED", "surface_intersection: the two shapes do not meet")
        except KernelError:
            raise
        except Exception:
            pass
        return res

    def revolve_surface(self, profile, plane, axis_point, axis_dir, angle_deg=360.0):
        """旋转曲面：剖面绕轴转出一个壳（不是实体）。"""
        face = self._face_from_profile(profile, plane)
        ax = gp_Ax1(_p(axis_point), _d(axis_dir))
        shell = BRepPrimAPI_MakeRevol(face, ax, math.radians(float(angle_deg)), True).Shape()
        return self._check(shell, "revolve_surface")

    def sweep_surface(self, profile, path, corner_radius=None, corner_segments=8):
        """扫掠曲面：截面线沿路径扫出一张壳（不是实体）。"""
        pts = self._smooth_path([_p(q) for q in path], corner_radius, int(corner_segments))
        pts = self._resample_path(pts, 48)
        frames = self._rmf_frames(pts)
        prof = [(float(pt[0]), float(pt[1])) for pt in profile]
        mk = BRepOffsetAPI_ThruSections(False, False, self.tol)
        try:
            mk.CheckCompatibility(False)
        except Exception:
            pass
        for i, q in enumerate(pts):
            u, v = frames[i]
            loop = []
            for pu, pv in prof:
                loop.append([q.X() + u.X() * pu + v.X() * pv,
                             q.Y() + u.Y() * pu + v.Y() * pv,
                             q.Z() + u.Z() * pu + v.Z() * pv])
            mk.AddWire(self._wire_from_points(loop, False))
        mk.Build()
        return self._check(mk.Shape(), "sweep_surface")


    # ------------------------------------------------ 文字（TTF 轮廓 → B-rep）
    def _ttf_rings(self, text, font_path, height, font_index=0, char_spacing=0.0,
                   seg_q=6, seg_c=10):
        """把一段文字转成若干闭合点环（已缩放、已按基线左端对齐），返回 [rings_per_glyph]。
        TTF 字形是二次贝塞尔，这里离散成折线 —— 后面统一走 MakePolygon 建面。"""
        try:
            from fontTools.ttLib import TTFont
            from fontTools.pens.recordingPen import DecomposingRecordingPen
        except Exception as e:
            raise KernelError("PARAM_INVALID", "text needs fontTools (pip install fonttools): %r" % (e,))
        if not os.path.isfile(font_path):
            raise KernelError("PARAM_INVALID", "font not found: %s" % font_path)
        f = TTFont(font_path, fontNumber=int(font_index or 0))
        upem = float(f["head"].unitsPerEm or 1000)
        gset = f.getGlyphSet()
        cmap = f.getBestCmap() or {}
        s = float(height) / upem

        def _flat(value):
            """RecordingPen 指令 → 闭合环点列（字形单位）。"""
            rings, cur, start, last = [], [], None, None
            def _q(p0, c, p1, n):
                out = []
                for i in range(1, n + 1):
                    t = i / float(n)
                    mt = 1.0 - t
                    out.append((mt * mt * p0[0] + 2 * mt * t * c[0] + t * t * p1[0],
                                mt * mt * p0[1] + 2 * mt * t * c[1] + t * t * p1[1]))
                return out
            def _c(p0, c1, c2, p1, n):
                out = []
                for i in range(1, n + 1):
                    t = i / float(n)
                    mt = 1.0 - t
                    a, b, cc, d = mt ** 3, 3 * mt * mt * t, 3 * mt * t * t, t ** 3
                    out.append((a * p0[0] + b * c1[0] + cc * c2[0] + d * p1[0],
                                a * p0[1] + b * c1[1] + cc * c2[1] + d * p1[1]))
                return out
            for op, args in value:
                if op == "moveTo":
                    if len(cur) > 2:
                        rings.append(cur)
                    cur = [tuple(args[0])]
                    start = last = tuple(args[0])
                elif op == "lineTo":
                    p = tuple(args[0])
                    cur.append(p)
                    last = p
                elif op == "qCurveTo":
                    pts = list(args)
                    implicit = pts[-1] is None
                    offs = pts[:-1] if implicit else pts[:-1]
                    end = start if implicit else tuple(pts[-1])
                    seq = [tuple(o) for o in offs]
                    p0 = last
                    if len(seq) == 1:
                        cur.extend(_q(p0, seq[0], end, seg_q))
                    else:
                        # TrueType 隐含 on-curve 点 = 相邻 off 点中点
                        for i in range(len(seq)):
                            nxt = seq[i + 1] if i + 1 < len(seq) else end
                            if i + 1 < len(seq):
                                mid = ((seq[i][0] + seq[i + 1][0]) / 2.0,
                                       (seq[i][1] + seq[i + 1][1]) / 2.0)
                            else:
                                mid = end
                            cur.extend(_q(p0, seq[i], mid, seg_q))
                            p0 = mid
                    last = end
                elif op == "curveTo":
                    seq = [tuple(a) for a in args]
                    p0 = last
                    # 可能是多段三次
                    i = 0
                    while i + 2 < len(seq) + 0 and i + 3 <= len(seq):
                        c1, c2, p1 = seq[i], seq[i + 1], seq[i + 2]
                        cur.extend(_c(p0, c1, c2, p1, seg_c))
                        p0 = p1
                        i += 3
                    last = p0
                elif op in ("closePath", "endPath"):
                    if len(cur) > 2:
                        rings.append(cur)
                    cur, last = [], None
                    if op == "endPath":
                        start = None
            if len(cur) > 2:
                rings.append(cur)
            return rings

        glyphs = []
        pen_x = 0.0
        for ch in str(text):
            gname = cmap.get(ord(ch))
            if gname is None:
                pen_x += height * 0.5 + char_spacing
                continue
            pen = DecomposingRecordingPen(gset)
            gset[gname].draw(pen)
            rings = _flat(pen.value)
            out = []
            for r in rings:
                out.append([(pen_x + p[0] * s, p[1] * s) for p in r])
            if out:
                glyphs.append(out)
            try:
                adv = float(gset[gname].width) * s
            except Exception:
                adv = height * 0.6
            pen_x += adv + char_spacing
        return glyphs, pen_x

    def _ring_area(self, pts):
        a = 0.0
        n = len(pts)
        for i in range(n):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            a += x1 * y2 - x2 * y1
        return a * 0.5

    def _point_in_ring(self, p, pts):
        x, y = p
        inside = False
        n = len(pts)
        j = n - 1
        for i in range(n):
            xi, yi = pts[i]
            xj, yj = pts[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-30) + xi):
                inside = not inside
            j = i
        return inside

    def _glyph_faces(self, glyph_rings, z=0.0):
        """一个字形 → 若干平面 face（外环建面，内环（如"回"字的孔）作为孔的 wire 加进去）。"""
        rings = []
        for r in glyph_rings:
            pts = [(p[0], p[1]) for p in r]
            if len(pts) < 3:
                continue
            if abs(self._ring_area(pts)) < 1e-9:
                continue
            rings.append(pts)
        if not rings:
            return []
        rings.sort(key=lambda p: -abs(self._ring_area(p)))
        outers, inners = [], []
        for pts in rings:
            if self._ring_area(pts) > 0:
                outers.append(pts)
            else:
                inners.append(pts)
        if not outers:
            outers = [list(reversed(p)) for p in rings[:1]]
            inners = []
        faces = []
        for outer in outers:
            mk = None
            try:
                poly = BRepBuilderAPI_MakePolygon()
                for p in outer:
                    poly.Add(gp_Pnt(p[0], p[1], z))
                poly.Close()
                mk = BRepBuilderAPI_MakeFace(poly.Wire(), True)
            except Exception:
                mk = None
            if mk is None or not mk.IsDone():
                continue
            for inner in inners:
                if not self._point_in_ring(inner[0], outer):
                    continue
                try:
                    pi = BRepBuilderAPI_MakePolygon()
                    for p in inner:
                        pi.Add(gp_Pnt(p[0], p[1], z))
                    pi.Close()
                    mk.Add(pi.Wire())
                except Exception:
                    pass
            try:
                faces.append(mk.Face())
            except Exception:
                pass
        return faces

    def text_shape(self, text, height=10.0, depth=1.0, font=None, font_index=0,
                   char_spacing=0.0, position=(0.0, 0.0, 0.0), angle_deg=0.0,
                   align="left"):
        """文字实体：TTF 轮廓 → 平面 face → 沿 +Z 拉伸到 depth。返回一个 solid/compound。"""
        if not text:
            raise KernelError("PARAM_INVALID", "text is empty")
        fp = font or self._default_font()
        glyphs, total_w = self._ttf_rings(text, fp, height, font_index, char_spacing)
        if not glyphs:
            raise KernelError("PARAM_INVALID", "no glyph outline for text=%r (font=%s)" % (text, fp))
        al = str(align or "left").lower()[:1]
        dx = 0.0
        if al == "c":
            dx = -total_w / 2.0
        elif al == "r":
            dx = -total_w
        faces = []
        for g in glyphs:
            shifted = [[(p[0] + dx, p[1]) for p in r] for r in g]
            faces.extend(self._glyph_faces(shifted, 0.0))
        if not faces:
            raise KernelError("GEOM_FAILED", "text: no face built from glyphs")
        solids = []
        vec = gp_Vec(0.0, 0.0, float(depth))
        for fc in faces:
            try:
                pr = BRepPrimAPI_MakePrism(fc, vec)
                if pr.IsDone():
                    solids.append(pr.Shape())
            except Exception:
                pass
        if not solids:
            raise KernelError("GEOM_FAILED", "text: prism failed")
        sh = self._fuse_many(solids) if len(solids) > 1 else solids[0]
        sh = self._fix_orientation(sh)
        px, py, pz = [float(v) for v in (position or (0.0, 0.0, 0.0))]
        if abs(px) > 1e-12 or abs(py) > 1e-12 or abs(pz) > 1e-12:
            sh = self.transform(sh, translate=(px, py, pz))
        if abs(float(angle_deg)) > 1e-9:
            sh = self.transform(sh, rotate={"axis_point": [px, py, pz],
                                            "axis_dir": [0.0, 0.0, 1.0],
                                            "angle_deg": float(angle_deg)})
        return self._check(sh, "text")

    def _default_font(self):
        for p in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf",
                  "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/Deng.ttf",
                  "/System/Library/Fonts/PingFang.ttc",
                  "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
            if os.path.isfile(p):
                return p
        raise KernelError("PARAM_INVALID", "no usable TTF/OTC font found; pass font=<path>")

    def _gear_pts(self, teeth, module, pressure_angle_deg=20.0, teeth_profile=10):
        """渐开线齿廓（2D，中心在原点），供 gear / gear_helical 共用。"""
        z = int(teeth); m = float(module)
        pa = math.radians(float(pressure_angle_deg))
        rp = m * z / 2.0
        ra = rp + m
        rf = max(0.25 * rp, rp - 1.25 * m)
        rb = max(rf, rp * math.cos(pa))
        def _inv(r):
            if r <= rb:
                return 0.0
            al = math.acos(max(-1.0, min(1.0, rb / r)))
            return math.tan(al) - al
        invp = _inv(rp)
        half = math.pi / (2.0 * z)
        beta = half + _inv(ra) - invp
        root_off = half + _inv(rf) - invp
        NR = max(4, int(teeth_profile)); NA = 4; NROOT = 3
        pts = []
        for i in range(z):
            c = 2.0 * math.pi * i / z
            for k in range(NR + 1):
                r = rf + (ra - rf) * k / float(NR)
                a = c - (half + _inv(r) - invp)
                pts.append([r * math.cos(a), r * math.sin(a)])
            for k in range(1, NA):
                a = c - beta + 2.0 * beta * k / float(NA)
                pts.append([ra * math.cos(a), ra * math.sin(a)])
            for k in range(NR + 1):
                r = ra - (ra - rf) * k / float(NR)
                a = c + (half + _inv(r) - invp)
                pts.append([r * math.cos(a), r * math.sin(a)])
            cn = 2.0 * math.pi * (i + 1) / z
            a0 = c + root_off; a1 = cn - root_off
            for k in range(1, NROOT):
                a = a0 + (a1 - a0) * k / float(NROOT)
                pts.append([rf * math.cos(a), rf * math.sin(a)])
        return pts

    def gear_helical(self, center=(0, 0, 0), teeth=20, module=2.0, thickness=10.0,
                     pressure_angle_deg=20.0, bore=0.0, helix_angle_deg=20.0, layers=8,
                     handed="right"):
        """斜齿圆柱齿轮：端面齿廓沿 Z 逐层扭转后放样（真正的螺旋齿，不是直齿）。"""
        z = int(teeth); m = float(module); th = float(thickness)
        if z < 6 or m <= 0 or th <= 0:
            raise KernelError("PARAM_INVALID", "gear_helical needs teeth>=6, module>0, thickness>0")
        pts = self._gear_pts(z, m, pressure_angle_deg, 10)
        rp = m * z / 2.0
        sign = 1.0 if str(handed).lower().startswith("r") else -1.0
        twist = math.tan(math.radians(float(helix_angle_deg))) / rp * th * sign
        n = max(3, int(layers))
        cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
        mk = BRepOffsetAPI_ThruSections(True, False, self.tol)
        try:
            mk.CheckCompatibility(False)
        except Exception:
            pass
        for i in range(n + 1):
            f = i / float(n)
            ang = twist * f
            ca, sa = math.cos(ang), math.sin(ang)
            pg = BRepBuilderAPI_MakePolygon()
            for q in pts:
                pg.Add(gp_Pnt(cx + q[0] * ca - q[1] * sa,
                              cy + q[0] * sa + q[1] * ca,
                              cz + th * f))
            pg.Close()
            mk.AddWire(pg.Wire())
        body = self._check(self._fix_orientation(mk.Shape()), "gear_helical")
        bd = float(bore)
        if bd > 1e-9:
            hole = self.cylinder([cx, cy, cz - 1.0], bd, th + 2.0)
            body = self.boolean("subtract", body, hole)
        return body

    def circlip_groove_tool(self, center, diameter, width, depth):
        """孔内壁卡簧槽刀：从孔壁（r）向外扩 depth 的环形槽，沿 Z 宽 width。"""
        r = float(diameter) / 2.0
        w = float(width)
        dep = float(depth)
        if min(r, w, dep) <= 0:
            raise KernelError("PARAM_INVALID", "circlip_groove diameter/width/depth must be > 0")
        c = [float(v) for v in center]
        ax = gp_Ax2(gp_Pnt(c[0], c[1], c[2]), gp_Dir(0.0, 0.0, 1.0))
        outer = BRepPrimAPI_MakeCylinder(ax, r + dep, w).Shape()
        inner = BRepPrimAPI_MakeCylinder(ax, r - 0.5, w).Shape()
        return self.boolean("subtract", outer, inner)

    def gear(self, center=(0, 0, 0), teeth=20, module=2.0, thickness=10.0,
             pressure_angle_deg=20.0, bore=0.0, teeth_profile=10):
        """直齿圆柱齿轮（渐开线齿廓，XY 平面，沿 +Z 拉伸）。"""
        z = int(teeth); m = float(module); th = float(thickness)
        if z < 6 or m <= 0 or th <= 0:
            raise KernelError("PARAM_INVALID", "gear needs teeth>=6, module>0, thickness>0")
        pa = math.radians(float(pressure_angle_deg))
        rp = m * z / 2.0
        ra = rp + m
        rf = max(0.25 * rp, rp - 1.25 * m)
        rb = max(rf, rp * math.cos(pa))
        def _inv(r):
            if r <= rb:
                return 0.0
            al = math.acos(max(-1.0, min(1.0, rb / r)))
            return math.tan(al) - al
        invp = _inv(rp)
        half = math.pi / (2.0 * z)
        beta = half + _inv(ra) - invp
        root_off = half + _inv(rf) - invp
        NR = max(4, int(teeth_profile)); NA = 4; NROOT = 3
        pts = []
        for i in range(z):
            c = 2.0 * math.pi * i / z
            for k in range(NR + 1):                     # 左齿廓 rf -> ra
                r = rf + (ra - rf) * k / float(NR)
                a = c - (half + _inv(r) - invp)
                pts.append([r * math.cos(a), r * math.sin(a)])
            for k in range(1, NA):                      # 齿顶弧
                a = c - beta + 2.0 * beta * k / float(NA)
                pts.append([ra * math.cos(a), ra * math.sin(a)])
            for k in range(NR + 1):                     # 右齿廓 ra -> rf
                r = ra - (ra - rf) * k / float(NR)
                a = c + (half + _inv(r) - invp)
                pts.append([r * math.cos(a), r * math.sin(a)])
            cn = 2.0 * math.pi * (i + 1) / z
            a0 = c + root_off; a1 = cn - root_off
            for k in range(1, NROOT):                   # 齿根弧
                a = a0 + (a1 - a0) * k / float(NROOT)
                pts.append([rf * math.cos(a), rf * math.sin(a)])
        cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
        pts3 = [[cx + q[0], cy + q[1], cz] for q in pts]
        body = self._polygon_prism(pts3, th, (0, 0, 1), "gear")
        bd = float(bore)
        if bd > 1e-9:
            hole = self.cylinder([cx, cy, cz - 1.0], bd, th + 2.0)
            body = self.boolean("subtract", body, hole)
        return body

    def face_normal(self, face):
        """面在参数中心处的单位法向（平面/圆柱/BSpline 都可用，用于角度测量）。"""
        try:
            ad = BRepAdaptor_Surface(TopoDS.Face(face), True)
            u = (ad.FirstUParameter() + ad.LastUParameter()) / 2.0
            v = (ad.FirstVParameter() + ad.LastVParameter()) / 2.0
            pr = BRepLProp_SLProps(ad, u, v, 1, 1e-7)
            if not pr.IsNormalDefined():
                return None
            n = pr.Normal()
            return (n.X(), n.Y(), n.Z())
        except Exception:
            return None

    def angle_between_normals(self, na, nb):
        """两个单位法向的夹角（度）。"""
        d = sum(float(na[i]) * float(nb[i]) for i in range(3))
        d = max(-1.0, min(1.0, d))
        return {"angle_deg": round(math.degrees(math.acos(d)), 6)}

    def draft(self, shape, faces, angle_deg, direction=(0, 0, 1), neutral_point=(0, 0, 0)):
        lst = [TopoDS.Face(x) for x in self._as_shape_list(faces)]
        if not lst:
            raise KernelError("PARAM_INVALID", "draft needs at least one face")
        dirv = _d(direction)
        pln = gp_Pln(_p(neutral_point), dirv)
        mk = BRepOffsetAPI_DraftAngle(shape)
        for fce in lst:
            mk.Add(fce, dirv, math.radians(float(angle_deg)), pln, True)
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              "draft failed: face may be non-planar or angle too large")
        return self._check(mk.Shape(), "draft")

    def split(self, shape, plane_point, plane_normal, keep="both"):
        pp = [float(v) for v in plane_point]
        pn = [float(v) for v in plane_normal]
        big = 1.0e4
        pln = gp_Pln(_p(pp), _d(pn))
        tool = BRepBuilderAPI_MakeFace(pln, -big, big, -big, big).Face()
        args = List_TopoDS_Shape()
        args.Append(shape)
        tls = List_TopoDS_Shape()
        tls.Append(tool)
        sp = BRepAlgoAPI_Splitter()
        sp.SetArguments(args)
        sp.SetTools(tls)
        sp.Build()
        if not sp.IsDone():
            raise KernelError("GEOM_FAILED", "split failed")
        res = sp.Shape()
        if self._is_empty(res):
            raise KernelError("GEOM_FAILED", "split produced empty result")
        if keep in ("both", "all"):
            return self._check(res, "split")
        if keep not in ("positive", "negative"):
            raise KernelError("PARAM_INVALID", "split keep must be both|positive|negative")
        keepers = []
        for sd in self._shapes_of(res, TopAbs_SOLID):
            c = self.measure(sd)["center"]
            side = sum((c[i] - pp[i]) * pn[i] for i in range(3))
            if (keep == "positive" and side >= 0) or (keep == "negative" and side < 0):
                keepers.append(sd)
        if not keepers:
            raise KernelError("GEOM_FAILED", f"split keep={keep} selected nothing")
        out = keepers[0]
        if len(keepers) > 1:
            out = self._fuse_many(keepers)
        return self._check(out, "split")

    def offset(self, shape, distance, tol=None):
        mk = BRepOffsetAPI_MakeOffsetShape()
        try:
            mk.PerformByJoin(shape, float(distance), float(tol if tol else self.tol))
        except Exception as e:
            raise KernelError("GEOM_FAILED", f"offset construction failed: {e}")
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED",
                              f"offset {distance} failed; shrink may exceed local thickness")
        return self._check(mk.Shape(), "offset")

    # ------------------------------------------------------------ sheet / sew
    def thicken(self, shape, offset, closing_faces=None, tol=None):
        """片体加厚：开放壳走 BySimple，闭合壳给了封口面就走 ByJoin。"""
        d = float(offset)
        if abs(d) < 1e-9:
            raise KernelError("PARAM_INVALID", "thicken offset must be non-zero")
        faces = self._as_shape_list(closing_faces)
        try:
            mk = BRepOffsetAPI_MakeThickSolid()
            if faces:
                lst = List_TopoDS_Shape()
                for f in faces:
                    lst.Append(f)
                mk.MakeThickSolidByJoin(shape, lst, d, float(tol if tol else self.tol))
            else:
                mk.MakeThickSolidBySimple(shape, d)
            mk.Build()
            if not mk.IsDone():
                raise KernelError("GEOM_FAILED",
                                  f"thicken {d} failed; offset may exceed local radius")
            return self._check(self._fix_orientation(mk.Shape()), "thicken")
        except KernelError:
            raise
        except Exception as e:
            raise KernelError("GEOM_FAILED", f"thicken failed: {e}")

    def sew(self, shape, tol=1e-2, make_solid=True):
        """缝合：把散面片/多壳缝成一个整体，可选再合成实体。"""
        sewing = BRepBuilderAPI_Sewing(float(tol))
        sewing.SetFloatingEdgesMode(True)
        sewing.SetFaceMode(True)
        pieces = self._shapes_of(shape, TopAbs_FACE) or [shape]
        n = 0
        for s in pieces:
            sewing.Add(s)
            n += 1
        sewing.Perform()
        sewn = sewing.SewedShape()
        if sewn is None or self._is_empty(sewn):
            raise KernelError("GEOM_FAILED", f"sew produced nothing from {n} piece(s)")
        free = sewing.NbFreeEdges()
        if not make_solid:
            self._last_sew_free = free
            return self._check(sewn, 'sew')
        shells = self._shapes_of(sewn, TopAbs_SHELL)
        if not shells:
            self._last_sew_free = free
            return self._check(sewn, 'sew')
        mk = BRepBuilderAPI_MakeSolid()
        for sh in shells:
            mk.Add(TopoDS.Shell(sh))
        mk.Build()
        self._last_sew_free = free
        if mk.IsDone():
            return self._check(mk.Solid(), 'sew')
        return self._check(sewn, 'sew')

    def defeature(self, shape, faces):
        """删除面并自动修补（NX 同步建模的删除面）。"""
        lst = List_TopoDS_Shape()
        n = 0
        for f in self._as_shape_list(faces):
            lst.Append(f)
            n += 1
        if not n:
            raise KernelError("PARAM_INVALID", "defeature needs at least one face")
        try:
            d = BRepAlgoAPI_Defeaturing()
            d.SetShape(shape)
            d.AddFacesToRemove(lst)
            d.SetRunParallel(True)
            d.SetFuzzyValue(max(1e-5, self.tol * 0.1))
            d.Build()
        except Exception as e:
            raise KernelError("GEOM_FAILED", f"defeature failed: {e}")
        if not d.IsDone() or self._is_empty(d.Shape()):
            raise KernelError("GEOM_FAILED", f"defeature failed on {n} face(s); try fewer faces")
        return self._check(d.Shape(), "defeature")

    def keyway_tool(self, center, diameter, width, depth, length, angle_deg=0.0):
        """轴用键槽刀具体：沿轴向的平底槽，槽底在 r-depth 处。"""
        r = float(diameter) / 2.0
        w = float(width)
        dep = float(depth)
        L = float(length)
        if r <= 0 or w <= 0 or dep <= 0 or L <= 0:
            raise KernelError("PARAM_INVALID",
                              "keyway needs positive diameter/width/depth/length")
        if dep >= r:
            raise KernelError("PARAM_INVALID", "keyway depth must be < radius")
        x0 = r - dep
        bx = BRepPrimAPI_MakeBox(gp_Pnt(x0, -w / 2.0, 0.0), (r + 1.0) - x0, w, L).Shape()
        ang = math.radians(float(angle_deg))
        if abs(ang) > 1e-12:
            tr = gp_Trsf()
            tr.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), ang)
            bx = BRepBuilderAPI_Transform(bx, tr, True).Shape()
        c = [float(v) for v in center]
        tr2 = gp_Trsf()
        tr2.SetTranslation(gp_Vec(c[0], c[1], c[2]))
        return BRepBuilderAPI_Transform(bx, tr2, True).Shape()

    def poly_pocket_tool(self, position, sides, across_flats, depth, rotation_deg=0.0):
        """正多边形凹槽刀具（六角螺母槽、四方沉台等）：across_flats 是对边距。"""
        n = int(sides)
        af = float(across_flats)
        dep = float(depth)
        if n < 3:
            raise KernelError("PARAM_INVALID", "poly_pocket needs sides >= 3")
        if af <= 0 or dep <= 0:
            raise KernelError("PARAM_INVALID", "poly_pocket across_flats/depth must be > 0")
        R = af / (2.0 * math.cos(math.pi / n))
        o = [float(v) for v in position]
        base = [o[0], o[1], o[2] - dep - 1.0]
        return self.prism(base, n, R, dep + 1.0, float(rotation_deg))
    def hex_nut(self, center, across_flats, height, chamfer=0.0, bore=0.0):
        """六角螺母毛坯：对边距 across_flats 的六棱柱，可带 12 边倒角与中心孔。"""
        af = float(across_flats)
        h = float(height)
        if af <= 0 or h <= 0:
            raise KernelError("PARAM_INVALID", "hex_nut across_flats/height must be > 0")
        R = af / math.sqrt(3.0)
        body = self.prism(center, 6, R, h, 30.0)
        ch = float(chamfer or 0.0)
        if ch > 1e-9:
            eds = []
            for e in self._shapes_of(body, TopAbs_EDGE):
                ec = BRepAdaptor_Curve(TopoDS.Edge(e))
                if ec.GetType() != GeomAbs_Line:
                    continue
                p0 = ec.Value(ec.FirstParameter())
                p1 = ec.Value(ec.LastParameter())
                if abs(p0.Z() - p1.Z()) < 1e-6:
                    eds.append(e)
            if eds:
                body = self.chamfer(body, eds, ch)
        bd = float(bore or 0.0)
        if bd > 1e-9:
            c = [float(v) for v in center]
            ax = gp_Ax2(gp_Pnt(c[0], c[1], c[2] - 1.0), gp_Dir(0.0, 0.0, 1.0))
            tool = BRepPrimAPI_MakeCylinder(ax, bd / 2.0, h + 2.0).Shape()
            body = self.boolean("subtract", body, tool)
        return body
    def shaft(self, center, segments, fillet=0.0):
        """阶梯轴：segments=[{diameter,length},...] 沿 +Z 依次接起来。"""
        if not segments:
            raise KernelError("PARAM_INVALID", "shaft needs at least one segment")
        cx, cy = float(center[0]), float(center[1])
        z = float(center[2])
        shapes = []
        for s in segments:
            d = float(s.get("diameter"))
            L = float(s.get("length"))
            if d <= 0 or L <= 0:
                raise KernelError("PARAM_INVALID", "shaft segment diameter/length must be > 0")
            ax = gp_Ax2(gp_Pnt(cx, cy, z), gp_Dir(0.0, 0.0, 1.0))
            shapes.append(BRepPrimAPI_MakeCylinder(ax, d / 2.0, L).Shape())
            z += L
        body = self._fuse_many(shapes) if len(shapes) > 1 else shapes[0]
        fr = float(fillet or 0.0)
        if fr > 1e-9:
            idx = self.topo(body)
            cand = [e for e in idx.by_kind('edge') if e.geom == 'circle']
            if cand:
                try:
                    body = self.fillet(body, [e.handle for e in cand], fr)
                except Exception:
                    pass
        return body

    def groove_tool(self, center, diameter, width, depth):
        """轴向环槽刀：外柱减内柱得到的环，宽度精确等于 width（不会多切上下）。"""
        r = float(diameter) / 2.0
        w = float(width)
        dep = float(depth)
        if r <= 0 or w <= 0 or dep <= 0:
            raise KernelError("PARAM_INVALID", "groove diameter/width/depth must be > 0")
        if dep >= r:
            raise KernelError("PARAM_INVALID", "groove depth must be < radius")
        c = [float(v) for v in center]
        ax = gp_Ax2(gp_Pnt(c[0], c[1], c[2]), gp_Dir(0.0, 0.0, 1.0))
        outer = BRepPrimAPI_MakeCylinder(ax, r + 2.0, w).Shape()
        inner = BRepPrimAPI_MakeCylinder(ax, r - dep, w).Shape()
        return self.boolean("subtract", outer, inner)

    def bolt(self, center, shaft_diameter, shaft_length, head_across_flats,
             head_height, chamfer=0.0):
        """六角头螺栓毛坯：杆沿 +Z，六角头接在杆顶端。"""
        d = float(shaft_diameter)
        L = float(shaft_length)
        af = float(head_across_flats)
        hh = float(head_height)
        if min(d, L, af, hh) <= 0:
            raise KernelError("PARAM_INVALID", "bolt dimensions must be > 0")
        c = [float(v) for v in center]
        shaft = self.cylinder([c[0], c[1], c[2]], d, L)
        R = af / math.sqrt(3.0)
        head = self.prism([c[0], c[1], c[2] + L], 6, R, hh, 30.0)
        body = self.boolean("unite", shaft, head)
        ch = float(chamfer or 0.0)
        if ch > 1e-9:
            try:
                idx = self.topo(body)
                cand = [e for e in idx.by_kind('edge')
                        if e.geom == 'circle' and abs(e.centroid[2] - (c[2] + L + hh)) < 1e-2]
                if cand:
                    body = self.fillet(body, [e.handle for e in cand], ch)
            except Exception:
                pass
        return body
    def plate_holes(self, corner, length, width, height, rows, cols, diameter,
                    margin=8.0, spacing=None):
        """带规则孔阵的矩形板：返回 (板, 孔刀列表)。spacing 给了就按间距排，否则按 margin 均布。"""
        c = [float(v) for v in corner]
        L, Wd, H = float(length), float(width), float(height)
        nr, nc = max(1, int(rows)), max(1, int(cols))
        d = float(diameter)
        if d <= 0 or L <= 0 or Wd <= 0 or H <= 0:
            raise KernelError("PARAM_INVALID", "plate_holes dimensions must be > 0")
        plate = self.box(c, L, Wd, H)
        mg = float(margin)
        if spacing is not None:
            sx = sy = float(spacing)
        else:
            sx = (L - 2.0 * mg) / max(1, nc - 1) if nc > 1 else 0.0
            sy = (Wd - 2.0 * mg) / max(1, nr - 1) if nr > 1 else 0.0
        x0 = c[0] + (mg if nc > 1 else L / 2.0)
        y0 = c[1] + (mg if nr > 1 else Wd / 2.0)
        tools = []
        for i in range(nr):
            for j in range(nc):
                px = x0 + j * sx
                py = y0 + i * sy
                tools.append(self.cylinder([px, py, c[2] - 1.0], d, H + 2.0))
        return plate, tools

    def tee_slot_tool(self, position, top_width, depth, bottom_width, bottom_depth,
                      length, direction=(1, 0, 0)):
        """T 型槽刀（机床工作台槽）：上窄段 + 下宽段，沿 direction 走 length。"""
        tw, bw = float(top_width), float(bottom_width)
        dep, bdep = float(depth), float(bottom_depth)
        ln = float(length)
        if min(tw, bw, dep, bdep, ln) <= 0:
            raise KernelError("PARAM_INVALID", "tee_slot dimensions must be > 0")
        if bw <= tw:
            raise KernelError("PARAM_INVALID", "tee_slot bottom_width must exceed top_width")
        if bdep <= dep:
            raise KernelError("PARAM_INVALID", "tee_slot bottom_depth must exceed depth")
        h1 = dep
        h2 = bdep - dep
        neck = self.box([-ln / 2.0, -tw / 2.0, -dep], ln, tw, h1 + 0.5)
        under = self.box([-ln / 2.0, -bw / 2.0, -bdep], ln, bw, h2)
        tool = self.boolean("unite", neck, under)
        ang = math.degrees(math.atan2(float(direction[1]), float(direction[0])))
        pos = [float(v) for v in position]
        if abs(ang) > 1e-9:
            tool = self.transform(tool, rotate={"axis_point": [0, 0, 0],
                                                 "axis_dir": [0, 0, 1], "angle_deg": ang})
        return self.transform(tool, translate=pos)

    def dovetail_tool(self, position, top_width, bottom_width, depth, length,
                      direction=(1, 0, 0)):
        """燕尾槽刀：顶面宽 top_width、槽底宽 bottom_width（底比顶宽才是燕尾），沿 direction 走 length。"""
        tw, bw = float(top_width), float(bottom_width)
        dep, ln = float(depth), float(length)
        if min(tw, bw, dep, ln) <= 0:
            raise KernelError("PARAM_INVALID", "dovetail dimensions must be > 0")
        if bw <= tw:
            raise KernelError("PARAM_INVALID", "dovetail bottom_width must exceed top_width")
        prof = [[-bw / 2.0, -dep], [bw / 2.0, -dep], [tw / 2.0, 0.0], [-tw / 2.0, 0.0]]
        tool = self.extrude(prof, "YZ", ln)
        tool = self.transform(tool, translate=[-ln / 2.0, 0.0, 0.0])
        ang = math.degrees(math.atan2(float(direction[1]), float(direction[0])))
        pos = [float(v) for v in position]
        if abs(ang) > 1e-9:
            tool = self.transform(tool, rotate={"axis_point": [0, 0, 0],
                                                 "axis_dir": [0, 0, 1], "angle_deg": ang})
        return self.transform(tool, translate=pos)

    def pulley_v(self, center, outer_diameter, width, bore=0.0, grooves=1,
                 groove_pitch=14.0, groove_depth=8.0, angle_deg=38.0):
        """V 带轮：多道 V 槽按 revolve 生成（剖面在 XZ，轴 = +Z），可选中心通孔。"""
        R = float(outer_diameter) / 2.0
        Wd = float(width)
        n = max(1, int(grooves))
        gp, gd = float(groove_pitch), float(groove_depth)
        if R <= 0 or Wd <= 0:
            raise KernelError("PARAM_INVALID", "pulley_v outer_diameter/width must be > 0")
        if gd >= R:
            raise KernelError("PARAM_INVALID", "pulley_v groove_depth must be < radius")
        if n > 1 and (n - 1) * gp >= Wd - 1.0:
            raise KernelError("PARAM_INVALID", "pulley_v grooves do not fit in width")
        half_a = math.radians(float(angle_deg)) / 2.0
        wtop = 2.0 * gd * math.tan(half_a)
        if n > 1 and wtop >= gp:
            raise KernelError("PARAM_INVALID", "pulley_v groove too wide for pitch")
        zcs = [(i - (n - 1) / 2.0) * gp for i in range(n)]
        prof = [[0.0, -Wd / 2.0], [R, -Wd / 2.0]]
        for zc in zcs:
            prof.append([R, zc - wtop / 2.0])
            prof.append([R - gd, zc])
            prof.append([R, zc + wtop / 2.0])
        prof.append([R, Wd / 2.0])
        prof.append([0.0, Wd / 2.0])
        body = self.revolve(prof, "XZ", center, [0.0, 0.0, 1.0], 360.0)
        bd = float(bore or 0.0)
        if bd > 0:
            c = [float(v) for v in center]
            hole = self.cylinder([c[0], c[1], c[2] - Wd], bd, Wd * 3.0)
            body = self.boolean("subtract", body, hole)
        return body

    def flats_tool(self, position, diameter, across_flats, length, angle_deg=0.0):
        """扳手扁位刀：两侧各削一刀，最终对边距 = across_flats（角度绕 Z）。"""
        d = float(diameter)
        af = float(across_flats)
        ln = float(length)
        if min(d, af, ln) <= 0:
            raise KernelError("PARAM_INVALID", "flats dimensions must be > 0")
        if af >= d:
            raise KernelError("PARAM_INVALID", "flats across_flats must be < diameter")
        h = af / 2.0
        cut = d / 2.0 - h + 1.0
        wide = d + 2.0
        a = self.box([-wide / 2.0, h, -ln / 2.0], wide, cut, ln)
        b = self.box([-wide / 2.0, -h - cut, -ln / 2.0], wide, cut, ln)
        tool = self.boolean("unite", a, b)
        ang = float(angle_deg or 0.0)
        pos = [float(v) for v in position]
        if abs(ang) > 1e-9:
            tool = self.transform(tool, rotate={"axis_point": [0, 0, 0],
                                                 "axis_dir": [0, 0, 1], "angle_deg": ang})
        return self.transform(tool, translate=pos)
    def rack(self, origin, length, width, height, module, teeth,
             pressure_angle_deg=20.0):
        """齿条：底部矩形 + 顶部梯形齿，沿 +X 展开、沿 +Y 拉伸 width。"""
        L = float(length)
        Wd = float(width)
        H = float(height)
        m = float(module)
        z = max(2, int(teeth))
        if min(L, Wd, H, m) <= 0:
            raise KernelError("PARAM_INVALID", "rack dimensions must be > 0")
        p = math.pi * m
        ha = m
        hf = 1.25 * m
        if hf + ha >= H:
            raise KernelError("PARAM_INVALID", "rack height too small for tooth depth %.3f" % (hf + ha))
        tw = p / 2.0 - 2.0 * ha * math.tan(math.radians(float(pressure_angle_deg)))
        if tw <= 1e-3:
            raise KernelError("PARAM_INVALID", "rack tooth tip too narrow: check module/angle")
        zr = H - ha
        zt = H
        slope = ha * math.tan(math.radians(float(pressure_angle_deg)))
        prof = [[0.0, 0.0], [L, 0.0], [L, zr]]
        for i in range(z - 1, -1, -1):
            xc = p * (i + 0.5)
            xt0 = min(L, xc + tw / 2.0 + slope)
            xr2 = min(L, xc + tw / 2.0)
            xr1 = max(0.0, xc - tw / 2.0)
            xr0 = max(0.0, xc - tw / 2.0 - slope)
            prof.append([xt0, zr])
            prof.append([xr2, zt])
            prof.append([xr1, zt])
            prof.append([xr0, zr])
        prof.append([0.0, zr])
        body = self.extrude(prof, "XZ", Wd)
        return self.transform(body, translate=[float(v) for v in origin])

    def bushing(self, center, outer_diameter, inner_diameter, length,
                flange_diameter=0.0, flange_thickness=0.0):
        """法兰衬套：外柱减内孔，可选底端法兰盘。"""
        od, idd, ln = float(outer_diameter), float(inner_diameter), float(length)
        if min(od, idd, ln) <= 0 or idd >= od:
            raise KernelError("PARAM_INVALID", "bushing needs 0 < inner < outer and length > 0")
        body = self.tube(center, od, idd, ln)
        fd, ft = float(flange_diameter or 0.0), float(flange_thickness or 0.0)
        if fd > od + 1e-9 and ft > 0:
            c = [float(v) for v in center]
            ring = self.tube([c[0], c[1], c[2] - ft], fd, idd, ft)
            body = self.boolean("unite", body, ring)
        return body

    def worm(self, center, diameter, length, module, starts=1, handed="right",
             sections_per_turn=32):
        """蜗杆：牙根圆柱 + 螺旋梯形牙（牙高 = 2.2*模数，轴向齿距 = pi*模数*头数）。"""
        d = float(diameter)
        ln = float(length)
        m = float(module)
        if min(d, ln, m) <= 0:
            raise KernelError("PARAM_INVALID", "worm dimensions must be > 0")
        h = 2.2 * m
        if h >= d / 2.0:
            raise KernelError("PARAM_INVALID", "worm module too large for diameter")
        pitch = math.pi * m * max(1, int(starts))
        c = [float(v) for v in center]
        root_d = d - 2.0 * h
        body = self.cylinder(c, root_d, ln)
        tool = self.thread(c, d, pitch, ln, h * 0.5, handed, False,
                           int(sections_per_turn))
        return self.boolean("unite", body, tool)

    def arc_slot_tool(self, center, radius, width, depth, start_deg=0.0, end_deg=90.0,
                      segments=24):
        """弧形槽刀：矩形截面沿圆弧扫掠（半径 radius，绕 +Z）。"""
        r = float(radius)
        w = float(width)
        dep = float(depth)
        if min(r, w, dep) <= 0:
            raise KernelError("PARAM_INVALID", "arc_slot dimensions must be > 0")
        a0 = math.radians(float(start_deg))
        a1 = math.radians(float(end_deg))
        n = max(6, int(segments))
        path = [[r * math.cos(a0 + (a1 - a0) * i / n),
                 r * math.sin(a0 + (a1 - a0) * i / n), 0.0] for i in range(n + 1)]
        prof = [[-w / 2.0, -dep / 2.0], [w / 2.0, -dep / 2.0],
                [w / 2.0, dep / 2.0], [-w / 2.0, dep / 2.0]]
        tool = self.sweep(prof, path, False, None, 12)
        c = [float(v) for v in center]
        return self.transform(tool, translate=[c[0], c[1], c[2] - dep / 2.0])

    def knurl_tool(self, center, diameter, length, pitch=2.0, depth=0.3,
                   angle_deg=0.0):
        """滚花刀：沿圆周阵列 V 形细槽（直纹）。"""
        d = float(diameter)
        ln = float(length)
        p = float(pitch)
        dep = float(depth)
        if min(d, ln, p, dep) <= 0:
            raise KernelError("PARAM_INVALID", "knurl dimensions must be > 0")
        n = max(8, int(round(math.pi * d / p)))
        R = d / 2.0
        w = p * 0.8
        tri = [[R - 0.2, -w / 2.0], [R + dep, 0.0], [R - 0.2, w / 2.0]]
        blade = self.extrude(tri, "XY", ln)
        tools = self.pattern(blade, "circular", {"axis_point": [0, 0, 0],
                                                  "axis_dir": [0, 0, 1],
                                                  "count": n, "angle_deg": 360.0})
        c = [float(v) for v in center]
        ang = float(angle_deg or 0.0)
        out = []
        for t in tools:
            t = self.transform(t, translate=[0.0, 0.0, -ln / 2.0])
            if abs(ang) > 1e-9:
                t = self.transform(t, rotate={"axis_point": [0, 0, 0],
                                              "axis_dir": [0, 0, 1], "angle_deg": ang})
            out.append(self.transform(t, translate=[c[0], c[1], c[2]]))
        return out
    # ------------------------------------------------------------ 齿圈 / 板筋 / 罩
    def internal_gear_tool(self, center, teeth, module, depth, pressure_angle_deg=20.0):
        """内齿圈刀：用同参数的外齿轮当刀具，减掉它就是内齿。"""
        g = self.gear([0, 0, 0], int(teeth), float(module), float(depth) + 2.0,
                      float(pressure_angle_deg), 0.0)
        c = [float(v) for v in center]
        return self.transform(g, translate=[c[0], c[1], c[2] - 1.0])

    def spline_hub_tool(self, center, major_diameter, minor_diameter, depth, splines=6):
        """内花键孔刀：用同参数的花键轴当刀具。"""
        sh = self.spline_shaft([0, 0, 0], major_diameter, minor_diameter,
                               float(depth) + 2.0, int(splines))
        c = [float(v) for v in center]
        return self.transform(sh, translate=[c[0], c[1], c[2] - 1.0])

    def timing_pulley(self, center, pitch, teeth, belt_width, groove_depth,
                      tooth_ratio=0.5, bore=0.0):
        """同步带轮：梯形齿沿圆周均布，节圆 rp=pitch/(2 sin(pi/z))。"""
        n = int(teeth)
        p = float(pitch)
        bw = float(belt_width)
        gd = float(groove_depth)
        ratio = float(tooth_ratio)
        if n < 5 or p <= 0 or bw <= 0 or gd <= 0 or not (0.2 <= ratio <= 0.9):
            raise KernelError("PARAM_INVALID",
                              "timing_pulley needs teeth>=5, pitch/belt_width/groove_depth>0, 0.2<=tooth_ratio<=0.9")
        rp = p / (2.0 * math.sin(math.pi / n))
        rb = rp - gd * 0.55
        rt = rb + gd
        if rb <= 0:
            raise KernelError("PARAM_INVALID", "timing_pulley root radius <= 0 (pitch too small)")
        step = 2.0 * math.pi / n
        half = step * ratio * 0.5
        pts = []
        for i in range(n):
            ac = i * step
            for k in range(4):
                t = (ac - half) + (2.0 * half) * (k / 3.0)
                pts.append([rt * math.cos(t), rt * math.sin(t)])
            for k in range(4):
                t = (ac + half) + ((ac + step - half) - (ac + half)) * (k / 4.0)
                pts.append([rb * math.cos(t), rb * math.sin(t)])
        sh = self.extrude(pts, "XY", bw)
        b = float(bore or 0.0)
        if b > 0:
            sh = self.boolean("subtract", sh,
                              self.cylinder([0, 0, -1.0], b / 2.0, bw + 2.0))
        c = [float(v) for v in center]
        return self._check(self.transform(sh, translate=c), "timing_pulley")

    def bend_plate(self, origin, length, width, thickness, bend_height, bend_at="x-"):
        """L 形折弯板：底板 + 一端竖边（bend_at 指定竖边在哪条边上）。"""
        x, y, z = [float(v) for v in origin]
        L, W, T, H = float(length), float(width), float(thickness), float(bend_height)
        if min(L, W, T, H) <= 0:
            raise KernelError("PARAM_INVALID", "bend_plate dims must be > 0")
        base = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), L, W, T).Shape()
        side = str(bend_at).lower().replace(" ", "")
        if side in ("x-", "-x", "left"):
            wall = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), T, W, H).Shape()
        elif side in ("x+", "+x", "right"):
            wall = BRepPrimAPI_MakeBox(gp_Pnt(x + L - T, y, z), T, W, H).Shape()
        elif side in ("y-", "-y", "front"):
            wall = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), L, T, H).Shape()
        elif side in ("y+", "+y", "back"):
            wall = BRepPrimAPI_MakeBox(gp_Pnt(x, y + W - T, z), L, T, H).Shape()
        else:
            raise KernelError("PARAM_INVALID",
                              "bend_at must be one of x- x+ y- y+ (default x-)")
        return self._check(self._fuse_many([base, wall]), "bend_plate")

    def rib_net(self, origin, length, width, plate_thickness, rib_height,
                rib_thickness, pitch):
        """网格筋：底板上 X/Y 两向交叉的薄筋。"""
        x, y, z = [float(v) for v in origin]
        L, W = float(length), float(width)
        pt, rh, rt, sp = [float(v) for v in (plate_thickness, rib_height, rib_thickness, pitch)]
        if min(L, W, pt, rh, rt, sp) <= 0:
            raise KernelError("PARAM_INVALID", "rib_net dims must be > 0")
        parts = [BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), L, W, pt).Shape()]
        nx = max(2, int((L - rt) / sp) + 1)
        used_x = (nx - 1) * sp + rt
        sx = x + (L - used_x) / 2.0
        for i in range(nx):
            parts.append(BRepPrimAPI_MakeBox(gp_Pnt(sx + i * sp, y, z), rt, W, pt + rh).Shape())
        ny = max(2, int((W - rt) / sp) + 1)
        used_y = (ny - 1) * sp + rt
        sy = y + (W - used_y) / 2.0
        for j in range(ny):
            parts.append(BRepPrimAPI_MakeBox(gp_Pnt(x, sy + j * sp, z), L, rt, pt + rh).Shape())
        return self._check(self._fuse_many(parts), "rib_net")

    def dome(self, center, diameter, height):
        """球冠凸台：剖面是圆弧，绕 +Z 旋转 360°。"""
        d = float(diameter)
        h = float(height)
        if d <= 0 or h <= 0:
            raise KernelError("PARAM_INVALID", "dome diameter/height must be > 0")
        r = d / 2.0
        R = (r * r + h * h) / (2.0 * h)
        cz = h - R
        phi0 = math.asin(max(-1.0, min(1.0, (0.0 - cz) / R)))
        n = 24
        pts = [[1e-4, 0.0]]
        for k in range(n + 1):
            phi = phi0 + (math.pi / 2.0 - phi0) * (k / float(n))
            px = R * math.cos(phi)
            pz = cz + R * math.sin(phi)
            pts.append([max(1e-4, px), pz])
        pts.append([1e-4, h])
        sh = self.revolve(pts, "XZ", [0, 0, 0], [0, 0, 1], 360.0)
        c = [float(v) for v in center]
        return self._check(self.transform(sh, translate=c), "dome")
    # ------------------------------------------------------------ 传动 / 板件
    def spline_shaft(self, center, major_diameter, minor_diameter, length,
                     splines=6):
        """矩形花键轴：n 个键齿沿圆周均布，键顶 major、键根 minor。"""
        R = float(major_diameter) / 2.0
        r = float(minor_diameter) / 2.0
        L = float(length)
        n = int(splines)
        if r <= 0 or R <= r or L <= 0 or n < 3:
            raise KernelError("PARAM_INVALID",
                              "spline_shaft needs 0<minor<major, length>0, splines>=3")
        step = 2.0 * math.pi / n
        half = step * 0.28
        pts = []
        for i in range(n):
            ac = i * step
            a0 = ac - half
            a1 = ac + half
            prev_end = (i - 1) * step + half
            for k in range(4):
                t = prev_end + (a0 - prev_end) * (k / 4.0)
                pts.append([r * math.cos(t), r * math.sin(t)])
            pts.append([R * math.cos(a0), R * math.sin(a0)])
            for k in range(3):
                t = a0 + (a1 - a0) * (k / 3.0)
                pts.append([R * math.cos(t), R * math.sin(t)])
            pts.append([R * math.cos(a1), R * math.sin(a1)])
            pts.append([r * math.cos(a1), r * math.sin(a1)])
        sh = self.extrude(pts, "XY", L)
        c = [float(v) for v in center]
        return self._check(self.transform(sh, translate=c), "spline_shaft")

    def ratchet(self, center, outer_diameter, thickness, teeth,
                tooth_depth=None, bore=0.0, handed="right"):
        """棘轮盘：n 个单向斜齿（沿圆周爬坡、径向跳回）。"""
        Ro = float(outer_diameter) / 2.0
        th = float(thickness)
        n = int(teeth)
        dep = float(tooth_depth) if tooth_depth else Ro * 0.25
        if Ro <= 0 or th <= 0 or n < 3 or dep <= 0 or dep >= Ro:
            raise KernelError("PARAM_INVALID",
                              "ratchet needs outer>0, thickness>0, teeth>=3, 0<tooth_depth<radius")
        sgn = 1.0 if str(handed).lower().startswith("r") else -1.0
        step = 2.0 * math.pi / n
        pts = []
        for i in range(n):
            a0 = sgn * i * step
            a1 = sgn * (i + 1) * step
            pts.append([Ro * math.cos(a0), Ro * math.sin(a0)])
            for k in range(1, 6):
                f = k / 6.0
                t = a0 + (a1 - a0) * f
                rr = Ro - dep * f
                pts.append([rr * math.cos(t), rr * math.sin(t)])
        sh = self.extrude(pts, "XY", th)
        b = float(bore or 0.0)
        if b > 0:
            sh = self.boolean("subtract", sh,
                              self.cylinder([0, 0, -1.0], b / 2.0, th + 2.0))
        c = [float(v) for v in center]
        return self._check(self.transform(sh, translate=c), "ratchet")

    def sprocket(self, center, pitch, teeth, roller_diameter, thickness, bore=0.0):
        """滚子链链轮：节圆 rp=pitch/(2 sin(pi/z))，齿沟/齿顶圆弧近似齿形。"""
        p = float(pitch)
        n = int(teeth)
        rd = float(roller_diameter)
        th = float(thickness)
        if p <= 0 or n < 5 or rd <= 0 or th <= 0:
            raise KernelError("PARAM_INVALID",
                              "sprocket needs pitch>0, teeth>=5, roller>0, thickness>0")
        rp = p / (2.0 * math.sin(math.pi / n))
        ra = rp + rd * 0.9
        rr = rp - rd * 0.55
        if rr <= 0:
            raise KernelError("PARAM_INVALID", "sprocket root radius <= 0 (pitch too small)")
        step = 2.0 * math.pi / n
        pts = []
        g = step * 0.19
        ta = step * 0.17
        for i in range(n):
            ac = i * step
            pts.append([rr * math.cos(ac - g), rr * math.sin(ac - g)])
            pts.append([rr * math.cos(ac + g), rr * math.sin(ac + g)])
            at = ac + step / 2.0
            pts.append([ra * math.cos(at - ta), ra * math.sin(at - ta)])
            pts.append([ra * math.cos(at + ta), ra * math.sin(at + ta)])
        sh = self.extrude(pts, "XY", th)
        b = float(bore or 0.0)
        if b > 0:
            sh = self.boolean("subtract", sh,
                              self.cylinder([0, 0, -1.0], b / 2.0, th + 2.0))
        c = [float(v) for v in center]
        return self._check(self.transform(sh, translate=c), "sprocket")

    def cooling_fin(self, corner, length, width, base_height, fin_height,
                    fin_thickness, fin_pitch, direction="x"):
        """散热片组：基板 + 等距薄片阵列（direction 是薄片排布方向）。"""
        x, y, z = [float(v) for v in corner]
        L, W = float(length), float(width)
        bh, fh = float(base_height), float(fin_height)
        ft, fp = float(fin_thickness), float(fin_pitch)
        if min(L, W, bh, fh, ft, fp) <= 0 or ft >= fp:
            raise KernelError("PARAM_INVALID",
                              "cooling_fin needs all dims > 0 and fin_thickness < fin_pitch")
        base = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), L, W, bh).Shape()
        axis_len = L if str(direction).lower().startswith("x") else W
        span = axis_len - ft
        n = int(span / fp) + 1
        if n < 1:
            raise KernelError("PARAM_INVALID", "cooling_fin: no fin fits")
        used = (n - 1) * fp + ft
        start = (axis_len - used) / 2.0
        parts = [base]
        for i in range(n):
            off = start + i * fp
            if str(direction).lower().startswith("x"):
                bx = BRepPrimAPI_MakeBox(gp_Pnt(x + off, y, z + bh), ft, W, fh).Shape()
            else:
                bx = BRepPrimAPI_MakeBox(gp_Pnt(x, y + off, z + bh), L, ft, fh).Shape()
            parts.append(bx)
        return self._check(self._fuse_many(parts), "cooling_fin")

    def gusset(self, origin, leg_x, leg_z, thickness):
        """角撑筋：直角三角剖面（leg_x 水平、leg_z 竖直），沿 +Y 厚 thickness。"""
        lx, lz = float(leg_x), float(leg_z)
        t = float(thickness)
        if min(lx, lz, t) <= 0:
            raise KernelError("PARAM_INVALID", "gusset leg_x/leg_z/thickness must be > 0")
        prof = [[0.0, 0.0], [lx, 0.0], [0.0, lz]]
        sh = self.extrude(prof, "XZ", t)
        o = [float(v) for v in origin]
        return self._check(self.transform(sh, translate=o), "gusset")

    def honeycomb_plate(self, corner, length, width, height, cell_size, wall=1.0):
        """蜂窝板：基板 + 正六边形蜂窝孔阵列；返回 (plate, tools)。"""
        x, y, z = [float(v) for v in corner]
        L, W, H = float(length), float(width), float(height)
        s = float(cell_size)
        wl = float(wall)
        if min(L, W, H, s, wl) <= 0:
            raise KernelError("PARAM_INVALID", "honeycomb dims must be > 0")
        plate = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), L, W, H).Shape()
        # 正六边形对边距 = sqrt(3)*s，行距 1.5*s，列距 sqrt(3)*s，奇偶行错半格
        col = math.sqrt(3.0) * s
        row = 1.5 * s
        nr = int(W / row)
        nc = int(L / col)
        if nr < 1 or nc < 1:
            raise KernelError("PARAM_INVALID", "honeycomb: cells do not fit")
        used_x = nc * col
        used_y = (nr - 1) * row + 2.0 * s
        ox = x + (L - used_x) / 2.0 + col / 2.0
        oy = y + (W - used_y) / 2.0 + s
        tools = []
        hexr = s - wl / math.sqrt(3.0)
        if hexr <= 0:
            raise KernelError("PARAM_INVALID", "honeycomb: wall too thick for cell size")
        for j in range(nr):
            shift = (col / 2.0) if (j % 2) else 0.0
            for i in range(nc):
                cx = ox + i * col + shift
                cy = oy + j * row
                if cx - hexr < x + 0.2 or cx + hexr > x + L - 0.2:
                    continue
                if cy - hexr < y + 0.2 or cy + hexr > y + W - 0.2:
                    continue
                tools.append(self.prism([cx, cy, z - 1.0], 6, hexr, H + 2.0, 30.0))
        if not tools:
            raise KernelError("PARAM_INVALID", "honeycomb: no cell fits inside the plate")
        return plate, tools

    def tube_bend(self, path, outer_diameter, thickness=2.0, inner_diameter=None,
                  corner_radius=None, corner_segments=10, sections=None):
        """弯管：圆管沿折线扫掠（拐角用真圆弧过渡），外管减内管得到壁厚。"""
        pts = [[float(c) for c in q] for q in path]
        if len(pts) < 2:
            raise KernelError("PARAM_INVALID", "tube_bend path needs >= 2 points")
        od = float(outer_diameter)
        if od <= 0:
            raise KernelError("PARAM_INVALID", "tube_bend outer_diameter must be > 0")
        if inner_diameter is not None:
            idd = float(inner_diameter)
        else:
            idd = od - 2.0 * float(thickness)
        if not (0.0 < idd < od):
            raise KernelError("PARAM_INVALID", "tube_bend needs 0 < inner_diameter < outer_diameter")
        ro, ri = od / 2.0, idd / 2.0
        cr = float(corner_radius) if corner_radius is not None else od * 1.2
        # 内管路径两端各外推 1mm，保证切穿端面（否则端口留一层薄膜）
        p_in = [list(q) for q in pts]
        for idx, nb in ((0, 1), (len(pts) - 1, len(pts) - 2)):
            v = gp_Vec(_p(p_in[nb]), _p(p_in[idx]))
            if v.Magnitude() > 1e-9:
                v.Normalize()
                p_in[idx] = [p_in[idx][0] + v.X(), p_in[idx][1] + v.Y(), p_in[idx][2] + v.Z()]
        nseg = 48
        circ = [[ro * math.cos(2 * math.pi * i / nseg), ro * math.sin(2 * math.pi * i / nseg)]
                for i in range(nseg)]
        circ_i = [[ri * math.cos(2 * math.pi * i / nseg), ri * math.sin(2 * math.pi * i / nseg)]
                  for i in range(nseg)]
        outer = self.sweep(circ, pts, False, cr, corner_segments, sections)
        inner = self.sweep(circ_i, p_in, False, max(cr - (ro - ri), od * 0.1), corner_segments, sections)
        return self.boolean("subtract", outer, inner)

    def knurl_diamond_tool(self, center, diameter, length, pitch=2.0, depth=0.3,
                           angle_deg=30.0):
        """菱形网纹滚花刀：两组反向倾斜的 V 槽沿圆周阵列，交叉成网纹。"""
        d = float(diameter)
        ln = float(length)
        p = float(pitch)
        dep = float(depth)
        ang = float(angle_deg or 0.0)
        if min(d, ln, p, dep) <= 0:
            raise KernelError("PARAM_INVALID", "knurl_diamond dimensions must be > 0")
        n = max(8, int(round(math.pi * d / p)))
        R = d / 2.0
        w = p * 0.8
        tri = [[R - 0.2, -w / 2.0], [R + dep, 0.0], [R - 0.2, w / 2.0]]
        blade = self.extrude(tri, "XY", ln)
        blade = self.transform(blade, translate=[0.0, 0.0, -ln / 2.0])
        out = []
        for sign in (1.0, -1.0):
            b = blade
            if abs(ang) > 1e-9:
                b = self.transform(b, rotate={"axis_point": [0.0, 0.0, 0.0],
                                              "axis_dir": [1.0, 0.0, 0.0],
                                              "angle_deg": sign * ang})
            group = self.pattern(b, "circular", {"axis_point": [0, 0, 0],
                                                 "axis_dir": [0, 0, 1],
                                                 "count": n, "angle_deg": 360.0})
            out.extend(group)
        c = [float(v) for v in center]
        return [self.transform(t, translate=[c[0], c[1], c[2]]) for t in out]

    def undercut_tool(self, center, diameter, width, depth, angle_deg=45.0):
        """退刀槽刀：轴肩根部的让刀环槽，一侧带 angle_deg 斜壁。"""
        r = float(diameter) / 2.0
        w = float(width)
        dep = float(depth)
        if min(r, w, dep) <= 0:
            raise KernelError("PARAM_INVALID", "undercut diameter/width/depth must be > 0")
        if dep >= r:
            raise KernelError("PARAM_INVALID", "undercut depth must be < radius")
        c = [float(v) for v in center]
        ax = gp_Ax2(gp_Pnt(c[0], c[1], c[2]), gp_Dir(0.0, 0.0, 1.0))
        outer = BRepPrimAPI_MakeCylinder(ax, r + 2.0, w).Shape()
        inner = BRepPrimAPI_MakeCylinder(ax, r - dep, w).Shape()
        tool = self.boolean("subtract", outer, inner)
        # 一侧斜壁：剖面三角形绕 Z 转一圈，得到贴在槽口上侧的环形楔
        rise = dep * math.tan(math.radians(max(1.0, min(89.0, float(angle_deg or 45.0)))))
        tri = [[r - dep, w], [r + 2.0, w], [r - dep, w + rise]]
        wedge = self.revolve(tri, "XZ", [c[0], c[1], c[2]], [0.0, 0.0, 1.0], 360.0)
        return self.boolean("unite", tool, wedge)

    def louver(self, corner, length, width, height, frame=5.0, blades=6,
               blade_thickness=1.5, angle_deg=30.0):
        """百叶窗：矩形外框 + 一排绕 X 轴倾斜的叶片（整体一个实体）。"""
        x, y, z = [float(v) for v in corner]
        L, W, H = float(length), float(width), float(height)
        fr = float(frame)
        n = max(1, int(blades))
        bt = float(blade_thickness)
        ang = float(angle_deg)
        if min(L, W, H, fr, bt) <= 0:
            raise KernelError("PARAM_INVALID", "louver length/width/height/frame/thickness must be > 0")
        if 2.0 * fr >= min(L, W):
            raise KernelError("PARAM_INVALID", "louver frame too thick for the given size")
        shell = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), L, W, H).Shape()
        inner = BRepPrimAPI_MakeBox(gp_Pnt(x + fr, y + fr, z + H * 0.10),
                                    L - 2.0 * fr, W - 2.0 * fr, H * 0.80).Shape()
        body = self.boolean("subtract", shell, inner)
        pitch = (W - 2.0 * fr) / n
        blade_h = min(H * 0.76, pitch * 1.5)
        blade_l = L + 2.0      # 两端各插进框壁 1mm，保证叶片与框连成同一个实体
        zc = z + H / 2.0
        parts = [body]
        for i in range(n):
            cy = y + fr + pitch * (i + 0.5)
            bl = BRepPrimAPI_MakeBox(gp_Pnt(x - 1.0, cy - bt / 2.0, zc - blade_h / 2.0),
                                     blade_l, bt, blade_h).Shape()
            if abs(ang) > 1e-9:
                bl = self.transform(bl, rotate={"axis_point": [x, cy, zc],
                                                "axis_dir": [1, 0, 0],
                                                "angle_deg": ang})
            parts.append(bl)
        return self._fuse_many(parts)

    def pocket_array_tools(self, corner, length, width, depth, rows, cols,
                           gap_x=0.0, gap_y=0.0, kind="rect", diameter=10.0):
        """矩形/圆形腔阵列的刀具列表；从 corner 的 z 沿 -Z 切 depth（+1 溢出保证切穿）。"""
        x, y, z = [float(v) for v in corner]
        L, W, D = float(length), float(width), float(depth)
        nr, nc = max(1, int(rows)), max(1, int(cols))
        gx, gy = float(gap_x), float(gap_y)
        if min(L, W, D) <= 0:
            raise KernelError("PARAM_INVALID", "pocket_array length/width/depth must be > 0")
        circle = str(kind or "rect").lower().startswith("c")
        d = float(diameter)
        if circle and d <= 0:
            raise KernelError("PARAM_INVALID", "pocket_array circle needs diameter > 0")
        tools = []
        for j in range(nr):
            for i in range(nc):
                if circle:
                    cx = x + i * (L + gx) + L / 2.0
                    cy = y + j * (W + gy) + W / 2.0
                    tools.append(self.cylinder([cx, cy, z - D], d, D + 1.0))
                else:
                    tools.append(BRepPrimAPI_MakeBox(
                        gp_Pnt(x + i * (L + gx), y + j * (W + gy), z - D),
                        L, W, D + 1.0).Shape())
        return tools
    # ------------------------------------------------------------ pads / dimples
    def pad_tool(self, position, length, width, height, corner_radius=0.0):
        """矩形凸台刀具体：底面在 position 的 z，沿 +Z 长 height，四竖棱可倒圆。"""
        l, w, h = float(length), float(width), float(height)
        if l <= 0 or w <= 0 or h <= 0:
            raise KernelError("PARAM_INVALID", "pad length/width/height must be > 0")
        pos = [float(c) for c in position]
        bx = BRepPrimAPI_MakeBox(gp_Pnt(pos[0] - l / 2.0, pos[1] - w / 2.0, pos[2]),
                                 l, w, h).Shape()
        r = float(corner_radius or 0.0)
        if r > 1e-9:
            if r >= min(l, w) / 2.0:
                raise KernelError("PARAM_INVALID",
                                  "pad corner_radius must be < min(length,width)/2")
            vertical = []
            for e in self._shapes_of(bx, TopAbs_EDGE):
                ec = BRepAdaptor_Curve(TopoDS.Edge(e))
                if ec.GetType() != GeomAbs_Line:
                    continue
                p0 = ec.Value(ec.FirstParameter())
                p1 = ec.Value(ec.LastParameter())
                if (abs(p0.Z() - p1.Z()) > 1e-6 and abs(p0.X() - p1.X()) < 1e-6
                        and abs(p0.Y() - p1.Y()) < 1e-6):
                    vertical.append(e)
            if vertical:
                bx = self.fillet(bx, vertical, r)
        return bx

    def dimple_tool(self, position, diameter, depth, kind="sphere"):
        """球底凹坑刀具体：按孔口半径与深度反算球半径 R=(r^2+d^2)/(2d)。"""
        r = float(diameter) / 2.0
        d = float(depth)
        if r <= 0 or d <= 0:
            raise KernelError("PARAM_INVALID", "dimple diameter/depth must be > 0")
        pos = [float(c) for c in position]
        if str(kind).lower().startswith("f") or d >= r * 6.0:
            ax = gp_Ax2(gp_Pnt(pos[0], pos[1], pos[2] - d), gp_Dir(0.0, 0.0, 1.0))
            return BRepPrimAPI_MakeCylinder(ax, r, d).Shape()
        if d >= r:
            raise KernelError("PARAM_INVALID",
                              "sphere dimple depth must be < diameter/2 (use kind=flat)")
        R = (r * r + d * d) / (2.0 * d)
        cz = pos[2] - d + R
        return BRepPrimAPI_MakeSphere(gp_Pnt(pos[0], pos[1], cz), R).Shape()
    # ------------------------------------------------------------ pattern
    def pattern(self, shape, kind, params):
        if kind == "linear":
            direction = params.get("direction", [1, 0, 0])
            n = int(params.get("count", 2))
            pitch = float(params.get("pitch", 10.0))
            out = []
            for i in range(1, n):
                tr = _trsf_translation(gp_Vec(direction[0] * pitch * i,
                                              direction[1] * pitch * i,
                                              direction[2] * pitch * i))
                out.append(BRepBuilderAPI_Transform(shape, tr, True).Shape())
            return out
        if kind == "circular":
            axis_point = params.get("axis_point", [0, 0, 0])
            axis_dir = params.get("axis_dir", [0, 0, 1])
            n = int(params.get("count", 6))
            total = float(params.get("angle_deg", 360.0))
            out = []
            for i in range(1, n):
                tr = gp_Trsf()
                tr.SetRotation(gp_Ax1(_p(axis_point), _d(axis_dir)),
                               math.radians(total / n * i))
                out.append(BRepBuilderAPI_Transform(shape, tr, True).Shape())
            return out
        if kind == "mirror":
            pt = params.get("plane_point", [0, 0, 0])
            nrm = params.get("plane_normal", [1, 0, 0])
            tr = gp_Trsf()
            tr.SetMirror(gp_Ax2(_p(pt), _d(nrm)))
            return [BRepBuilderAPI_Transform(shape, tr, True).Shape()]
        raise KernelError("PARAM_INVALID", f"unknown pattern kind {kind}")

    def pattern_curve(self, shape, path, count, closed=False, orient=False):
        """沿路径阵列：把 shape 复制到路径等分点（含终点、不含起点，同 NX）。"""
        pts = [[float(c) for c in q] for q in path]
        if len(pts) < 2:
            raise KernelError("PARAM_INVALID", "pattern_curve needs a path with >= 2 points")
        if closed and max(abs(pts[0][i] - pts[-1][i]) for i in range(3)) > 1e-9:
            pts.append(list(pts[0]))
        n = int(count)
        if n < 2:
            raise KernelError("PARAM_INVALID", "pattern_curve count must be >= 2")
        cum = [0.0]
        for i in range(len(pts) - 1):
            cum.append(cum[-1] + math.dist(pts[i], pts[i + 1]))
        total = cum[-1]
        if total <= 1e-12:
            raise KernelError("PARAM_INVALID", "pattern_curve path has zero length")

        def _at(s):
            for i in range(len(cum) - 1):
                if s <= cum[i + 1] + 1e-12:
                    seg = cum[i + 1] - cum[i]
                    t = 0.0 if seg <= 1e-12 else (s - cum[i]) / seg
                    p = [pts[i][j] + (pts[i + 1][j] - pts[i][j]) * t for j in range(3)]
                    d = [pts[i + 1][j] - pts[i][j] for j in range(3)]
                    L = math.sqrt(sum(c * c for c in d)) or 1.0
                    return p, [c / L for c in d]
            p = pts[-1]
            d = [pts[-1][j] - pts[-2][j] for j in range(3)]
            L = math.sqrt(sum(c * c for c in d)) or 1.0
            return p, [c / L for c in d]

        base = pts[0]
        out = []
        for k in range(1, n):
            s = total * k / float(n if closed else n - 1)
            pos, tan = _at(s)
            tr = gp_Trsf()
            tr.SetTranslation(gp_Vec(pos[0] - base[0], pos[1] - base[1], pos[2] - base[2]))
            moved = BRepBuilderAPI_Transform(shape, tr, True).Shape()
            if orient:
                z = gp_Vec(0.0, 0.0, 1.0)
                tv = gp_Vec(tan[0], tan[1], tan[2])
                dot = max(-1.0, min(1.0, z.Dot(tv)))
                ang = math.acos(dot)
                if ang > 1e-9:
                    axis = z.Crossed(tv)
                    if axis.Magnitude() < 1e-9:
                        axis = gp_Vec(1.0, 0.0, 0.0)
                    rot = gp_Trsf()
                    rot.SetRotation(gp_Ax1(_p(pos), gp_Dir(axis)), ang)
                    moved = BRepBuilderAPI_Transform(moved, rot, True).Shape()
            out.append(moved)
        return out
    # ------------------------------------------------------------ measure / topo
    def measure(self, shape):
        if shape is None:
            return {"volume": 0.0, "area": 0.0, "bbox": (0.0,) * 6, "center": (0.0, 0.0, 0.0)}
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        vol = props.Mass()
        c = props.CentreOfMass()
        sp = GProp_GProps()
        BRepGProp.SurfaceProperties_s(shape, sp)
        box = Bnd_Box()
        # optimal：常规 Add 对曲面体会偏大（曲率近似包壳），包围盒断言必须用精确值
        BRepBndLib.AddOptimal_s(shape, box, False, False)
        if box.IsVoid():
            b = (0.0,) * 6
        else:
            mn, mx = box.CornerMin(), box.CornerMax()
            b = (mn.X(), mn.Y(), mn.Z(), mx.X(), mx.Y(), mx.Z())
        return {"volume": vol, "area": sp.Mass(), "bbox": tuple(b),
                "center": (c.X(), c.Y(), c.Z())}

    def topo(self, shape):
        idx = TopoIndex()
        if shape is None:
            return idx
        m = self.measure(shape)
        idx.bbox = m["bbox"]
        idx.volume = m["volume"]
        bb = m["bbox"]
        # bodies
        idx.items.append(TopoItem(idx=0, kind="body", handle=shape, geom="solid",
                                  centroid=m["center"], area=m["area"],
                                  bbox=bb, tags=["body"]))
        # faces（TopExp_Explorer 会重复访问共享子形状，必须去重）。
        # 去重键用"面积+质心+半径"而不是 IsSame 线性扫描：IsSame 版本是 O(n²)，
        # 337 面的件要跑 5.7 万次、942 条边要跑 44 万次，光去重就 1.1s。
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        seen_f = set()
        fi = 0
        while exp.More():
            item = self._face_item(TopoDS.Face(exp.Current()), fi, bb)
            key = (round(item.area, 6), round(item.centroid[0], 6),
                   round(item.centroid[1], 6), round(item.centroid[2], 6),
                   round(item.radius, 6) if item.radius is not None else 0.0)
            if key not in seen_f:
                seen_f.add(key)
                idx.items.append(item)
                fi += 1
            exp.Next()
        self._tag_extremes(idx)
        # edges（同样按几何键去重）
        exp = TopExp_Explorer(shape, TopAbs_EDGE)
        seen_e = set()
        ei = 0
        while exp.More():
            edge = TopoDS.Edge(exp.Current())
            key = self._edge_key(edge)
            if key not in seen_e:
                seen_e.add(key)
                idx.items.append(self._edge_item(edge, ei, bb))
                ei += 1
            exp.Next()
        return idx

    def _tag_extremes(self, idx, tol=1e-2):
        """给 top/bottom 打标签：取"法向朝上(+Z)的平面里最高的一组"和"朝下里最低的一组"。
        不用全局 bbox 极值 —— 多特征件里最高点常常落在曲面（圆环/球）上，
        那样真正的顶面永远拿不到 top 标签。"""
        ups = [i for i in idx.items if i.kind == "face" and i.normal and abs(i.normal[2] - 1.0) < 1e-6]
        downs = [i for i in idx.items if i.kind == "face" and i.normal and abs(i.normal[2] + 1.0) < 1e-6]
        if ups:
            z = max(i.centroid[2] for i in ups)
            for i in ups:
                if abs(i.centroid[2] - z) <= tol:
                    i.tags.append("top")
        if downs:
            z = min(i.centroid[2] for i in downs)
            for i in downs:
                if abs(i.centroid[2] - z) <= tol:
                    i.tags.append("bottom")

    def _face_item(self, face, i, bb):
        geom, radius, normal = "other", None, None
        try:
            ad = BRepAdaptor_Surface(face)
            t = ad.GetType()
            geom = SURF_NAMES.get(t, "other")
            if t == GeomAbs_Cylinder:
                radius = ad.Cylinder().Radius()
            elif t == GeomAbs_Cone:
                radius = ad.Cone().RefRadius()
            elif t == GeomAbs_Sphere:
                radius = ad.Sphere().Radius()
            elif t == GeomAbs_Plane:
                ax = ad.Plane().Axis().Direction()
                normal = (ax.X(), ax.Y(), ax.Z())
                if face.Orientation() == TopAbs_REVERSED:
                    normal = (-normal[0], -normal[1], -normal[2])
        except Exception:
            pass
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props)
        c = props.CentreOfMass()
        area = props.Mass()
        centroid = (c.X(), c.Y(), c.Z())
        tags = []
        if radius is not None:
            tags.append("cyl")
        if geom == "plane":
            tags.append("planar")
        return TopoItem(idx=i, kind="face", handle=face, geom=geom, centroid=centroid,
                        normal=normal, area=area, radius=radius, bbox=bb, tags=tags)

    def _edge_item(self, edge, i, bb):
        geom, radius, closed = "other", None, None
        try:
            ac = BRepAdaptor_Curve(edge)
            t = ac.GetType()
            geom = CURVE_NAMES.get(t, "other")
            closed = bool(ac.IsClosed())
            if t == GeomAbs_Circle:
                radius = ac.Circle().Radius()
        except Exception:
            pass
        props = GProp_GProps()
        BRepGProp.LinearProperties_s(edge, props)
        c = props.CentreOfMass()
        centroid = (c.X(), c.Y(), c.Z())
        length = props.Mass()
        tags = []
        if geom == "circle":
            tags.append("circular")
        if geom == "line":
            try:
                ac = BRepAdaptor_Curve(edge)
                d = ac.Line().Direction()
                if abs(abs(d.Z()) - 1.0) < 1e-6:
                    tags.append("vertical")
                elif abs(d.Z()) < 1e-6:
                    tags.append("horizontal")
            except Exception:
                pass
        return TopoItem(idx=i, kind="edge", handle=edge, geom=geom, centroid=centroid,
                        length=length, radius=radius, closed=closed, bbox=bb, tags=tags)

    # ------------------------------------------------------------ 分析查询
    def distance(self, a, b):
        d = BRepExtrema_DistShapeShape(a, b)
        d.Perform()
        if not d.IsDone():
            raise KernelError("GEOM_FAILED", "distance computation failed")
        p1, p2 = d.PointOnShape1(1), d.PointOnShape2(1)
        return {"distance": d.Value(),
                "p1": [p1.X(), p1.Y(), p1.Z()],
                "p2": [p2.X(), p2.Y(), p2.Z()]}

    def interference(self, a, b):
        try:
            common = self.boolean("intersect", a, b, nondestructive=True)
        except KernelError:
            return {"volume": 0.0, "area": 0.0, "intersects": False}
        m = self.measure(common)
        return {"volume": abs(m["volume"]), "area": m["area"],
                "intersects": abs(m["volume"]) > 1e-9}

    def section_area(self, shape, plane_point, plane_normal, thickness=0.02):
        """用极薄切片与实体求交，体积/厚度 ≈ 该平面的截面积。"""
        mb = self.measure(shape)["bbox"]
        diag = sum((mb[i + 3] - mb[i]) ** 2 for i in range(3)) ** 0.5
        big = diag * 1.5 + 20.0
        t = float(thickness)
        slab = self.box([-big / 2.0, -big / 2.0, -t / 2.0], big, big, t)
        nn = [float(v) for v in plane_normal]
        ln = math.sqrt(sum(v * v for v in nn))
        if ln < 1e-9:
            raise KernelError("PARAM_INVALID", "section normal must be non-zero")
        nn = [v / ln for v in nn]
        if abs(nn[2] - 1.0) > 1e-9:
            if abs(nn[2] + 1.0) < 1e-9:
                axis, ang = [1.0, 0.0, 0.0], 180.0
            else:
                ax = (nn[1], -nn[0], 0.0)
                s = math.sqrt(ax[0] ** 2 + ax[1] ** 2)
                if s < 1e-9:
                    ax, s = (1.0, 0.0, 0.0), 1.0
                axis = [ax[0] / s, ax[1] / s, 0.0]
                ang = math.degrees(math.acos(max(-1.0, min(1.0, nn[2]))))
            slab = self.transform(slab, rotate={"axis_point": [0, 0, 0],
                                                "axis_dir": axis, "angle_deg": ang})
        slab = self.transform(slab, translate=[float(v) for v in plane_point])
        try:
            common = self.boolean("intersect", shape, slab, nondestructive=True)
        except KernelError:
            return {"area": 0.0, "thickness": t, "cuts_material": False}
        v = abs(self.measure(common)["volume"])
        return {"area": v / t, "thickness": t, "cuts_material": v > 1e-9}

    # ---------------------------------------------------- 图纸比对：轮廓查询
    @staticmethod
    def _sample_wire(wire, tol=0.05):
        """沿 wire 顺序切碎成点列（含首尾闭合点）。"""
        pts = []
        ex = BRepTools_WireExplorer(wire)
        while ex.More():
            edge = ex.Current()
            rev = edge.Orientation() == TopAbs_REVERSED
            try:
                c = BRepAdaptor_Curve(edge)
                t0, t1 = c.FirstParameter(), c.LastParameter()
                if abs(t1 - t0) > 1e-12:
                    d = GCPnts_QuasiUniformDeflection(c, float(tol), t0, t1)
                    n = d.NbPoints()
                    seq = range(n, 0, -1) if rev else range(1, n + 1)
                    for i in seq:
                        p = d.Value(i)
                        q = (p.X(), p.Y(), p.Z())
                        if not pts or (abs(q[0] - pts[-1][0]) + abs(q[1] - pts[-1][1])
                                       + abs(q[2] - pts[-1][2])) > 1e-7:
                            pts.append(q)
            except Exception:
                pass
            ex.Next()
        return pts

    @staticmethod
    def _poly_area2(pts):
        s = 0.0
        for i in range(len(pts) - 1):
            s += pts[i][0] * pts[i + 1][1] - pts[i + 1][0] * pts[i][1]
        return s / 2.0

    @staticmethod
    def _inside2(pt, poly):
        x, y = pt
        ins = False
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                ins = not ins
        return ins

    @staticmethod
    def _basis(normal):
        nv = [float(v) for v in normal]
        ln = math.sqrt(sum(v * v for v in nv))
        if ln < 1e-9:
            raise KernelError("PARAM_INVALID", "normal must be non-zero")
        nv = [v / ln for v in nv]
        ref = [0.0, 0.0, 1.0] if abs(nv[2]) < 0.9 else [1.0, 0.0, 0.0]
        u = [ref[1] * nv[2] - ref[2] * nv[1], ref[2] * nv[0] - ref[0] * nv[2],
             ref[0] * nv[1] - ref[1] * nv[0]]
        lu = math.sqrt(sum(v * v for v in u)) or 1.0
        u = [v / lu for v in u]
        v = [nv[1] * u[2] - nv[2] * u[1], nv[2] * u[0] - nv[0] * u[2],
             nv[0] * u[1] - nv[1] * u[0]]
        return nv, u, v

    def _exact_loop_area(self, wire):
        """闭合平面 wire 的精确面积（建面取属性）；失败返回 None。"""
        try:
            face = BRepBuilderAPI_MakeFace(wire).Face()
            props = GProp_GProps()
            BRepGProp.SurfaceProperties_s(face, props)
            return abs(props.Mass())
        except Exception:
            return None

    def _loops_from_shape(self, shp, to2d, tol, max_points):
        """把边集连成 wire 并采样成环。to2d(点3D) -> (u,v)；闭合环面积取精确值。"""
        seq = HSequence_TopoDS_Shape()
        exe = TopExp_Explorer(shp, TopAbs_EDGE)
        while exe.More():
            seq.Append(exe.Current())
            exe.Next()
        loops = []
        if seq.Length() == 0:
            return {"loops": [], "net_area": 0.0}
        wires = ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(seq, 1e-4, False)
        for wi in range(1, wires.Length() + 1):
            wire = TopoDS.Wire(wires.Value(wi))
            pts3 = self._sample_wire(wire, tol)
            if len(pts3) >= 3:
                uv = [to2d(q) for q in pts3]
                closed = (abs(uv[0][0] - uv[-1][0]) + abs(uv[0][1] - uv[-1][1])) < 1e-4
                if closed and (uv[0][0] != uv[-1][0] or uv[0][1] != uv[-1][1]):
                    uv.append(uv[0])
                if len(uv) > max_points:
                    step = max(1, len(uv) // max_points)
                    uv = uv[::step] + ([uv[-1]] if uv[-1] != uv[::step][-1] else [])
                area = self._exact_loop_area(wire) if closed else None
                if area is None:
                    area = abs(self._poly_area2(uv))
                loops.append({"points": [[round(a, 3), round(b, 3)] for a, b in uv],
                              "n": len(uv), "closed": closed, "area": round(area, 4)})
        # 嵌套层深 → 净面积（外环 - 孔 + 更深孔），只对闭合环定义
        polys = [lp["points"][:-1] if (lp["closed"] and lp["points"][0] == lp["points"][-1])
                 else lp["points"] for lp in loops]
        for i, lp in enumerate(loops):
            depth = 0
            if lp["closed"] and polys[i]:
                p0 = polys[i][0]
                for j, other in enumerate(polys):
                    if j != i and loops[j]["closed"] and len(other) >= 3 \
                            and self._inside2(p0, other):
                        depth += 1
            lp["depth"] = depth
        net = sum((-1.0) ** lp["depth"] * lp["area"] for lp in loops if lp["closed"])
        loops.sort(key=lambda x: -x["area"])
        out = {"loops": loops, "net_area": round(net, 4)}
        if loops:
            xs = [p[0] for lp in loops for p in lp["points"]]
            ys = [p[1] for lp in loops for p in lp["points"]]
            out["bbox"] = [round(min(xs), 3), round(min(ys), 3),
                           round(max(xs), 3), round(max(ys), 3)]
        return out

    def section_outline(self, shape, plane_point=(0, 0, 0), plane_normal=(0, 0, 1),
                        tol=0.01, max_points=400):
        """指定平面的截面轮廓：闭合环点列(平面坐标 u,v) + 面积 + 嵌套净面积。"""
        p = [float(v) for v in plane_point]
        nv, u, v = self._basis(plane_normal)
        sec = BRepAlgoAPI_Section(shape, gp_Pln(gp_Pnt(*p), gp_Dir(*nv)))
        sec.Build()
        if not sec.IsDone():
            raise KernelError("GEOM_FAILED", "section_outline: plane cut failed")
        to2d = lambda q: ((q[0] - p[0]) * u[0] + (q[1] - p[1]) * u[1] + (q[2] - p[2]) * u[2],
                          (q[0] - p[0]) * v[0] + (q[1] - p[1]) * v[1] + (q[2] - p[2]) * v[2])
        out = self._loops_from_shape(sec.Shape(), to2d, tol, max_points)
        out["plane"] = {"point": p, "normal": [round(x, 6) for x in nv],
                        "u": [round(x, 6) for x in u], "v": [round(x, 6) for x in v]}
        return out

    def silhouette(self, shape, direction=(0, 0, 1), tol=0.01, max_points=600,
                   smooth=False):
        """平行投影可见轮廓（HLR 消隐）＝工程视图的可见边。
        smooth=False 只取锐边+外轮廓线（技术制图习惯）；smooth=True 连相切接缝也返回。"""
        nv, u, v = self._basis(direction)
        ax = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*nv), gp_Dir(*u))
        algo = HLRBRep_Algo()
        algo.Add(shape)
        algo.Projector(HLRAlgo_Projector(ax))
        algo.Update()
        algo.Hide()
        hlr = HLRBRep_HLRToShape(algo)
        getters = ["VCompound", "OutLineVCompound"]
        if smooth:
            getters.append("Rg1LineVCompound")
        parts = []
        for getter in getters:
            try:
                s = getattr(hlr, getter)()
                if s is not None and not s.IsNull():
                    parts.append(s)
            except Exception:
                pass
        if not parts:
            return {"view": {"direction": [round(x, 6) for x in nv]}, "loops": []}
        if len(parts) == 1:
            merged = parts[0]
        else:
            comp = TopoDS_Compound()
            builder = BRep_Builder()
            builder.MakeCompound(comp)
            for s in parts:
                builder.Add(comp, s)
            merged = comp
        out = self._loops_from_shape(merged, lambda q: (q[0], q[1]), tol, max_points)
        out.pop("net_area", None)   # 视图线集合的奇偶面积没有意义，面积请用 section_outline
        for lp in out.get("loops", []):
            lp.pop("depth", None)
        out["view"] = {"direction": [round(x, 6) for x in nv],
                       "u": [round(x, 6) for x in u], "v": [round(x, 6) for x in v]}
        return out

    # ------------------------------------------------------------ io / heal
    def import_shape(self, path, unit_scale=1.0, heal=False):
        """读 STEP / IGES / BREP 成 TopoDS_Shape。unit_scale 用于 mm/inch 换算。"""
        if not os.path.isfile(path):
            raise KernelError("IO_FAILED", "file not found: " + str(path))
        ext = os.path.splitext(path)[1].lower()
        if ext in (".step", ".stp"):
            rd = STEPControl_Reader()
            if rd.ReadFile(path) != IFSelect_RetDone:
                raise KernelError("IO_FAILED", "STEP read failed: " + path)
            rd.TransferRoots()
            shape = rd.OneShape()
        elif ext in (".iges", ".igs"):
            rd = IGESControl_Reader()
            if rd.ReadFile(path) != IFSelect_RetDone:
                raise KernelError("IO_FAILED", "IGES read failed: " + path)
            rd.TransferRoots()
            shape = rd.OneShape()
        elif ext == ".brep":
            shape = TopoDS_Shape()
            if not BRepTools.Read_s(shape, path, BRep_Builder()):
                raise KernelError("IO_FAILED", "BREP read failed: " + path)
        else:
            raise KernelError("PARAM_INVALID", "import supports .step/.stp/.iges/.igs/.brep, got " + ext)
        if shape is None or self._is_empty(shape):
            raise KernelError("IO_FAILED", "import produced empty shape: " + path)
        if heal:
            shape = self._heal(shape)
        s = float(unit_scale)
        if abs(s - 1.0) > 1e-12:
            shape = self.transform(shape, scale=s)
        return shape

    def _heal(self, shape):
        """尽力修：种子面缝合 + 实体定向。失败就原样返回，绝不丢件。

        ShapeFix 直接改底层 TShape，而布尔结果与入参**共享** TShape——
        不先深拷贝就会把活模型一起改坏（实测连切 60 刀后内部点分类从 IN 漂到 ON）。
        """
        try:
            from OCP.ShapeFix import ShapeFix_Shape
            try:
                shape = BRepBuilderAPI_Copy(shape, True).Shape()
            except Exception:
                pass
            fix = ShapeFix_Shape(shape)
            fix.Perform()
            fixed = fix.Shape()
            if fixed is not None and not self._is_empty(fixed):
                return fixed
        except Exception:
            pass
        return shape

    def _edge_key(self, edge):
        """边的稳定指纹：质心 + 长度。cadquery-ocp 的 TopoDS_Edge 没有 HashCode，
        而 TopTools_IndexedDataMapOfShapeListOfShape 也没暴露，只能自己做键。"""
        try:
            p = GProp_GProps()
            BRepGProp.LinearProperties_s(edge, p)
            c = p.CentreOfMass()
            return (round(c.X(), 6), round(c.Y(), 6), round(c.Z(), 6), round(p.Mass(), 6))
        except Exception:
            return None

    def count_shape(self, shape):
        """(faces, edges)：供 measure 这类轻量查询补拓扑计数。
        faces 直接数；edges 用 face→edge 表的长度——TopExp 走 EDGE 会把每条内部边
        数两次（相邻面各访问一次），所以不能直接枚举。"""
        faces = 0
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            faces += 1
            exp.Next()
        return faces, len(self._edge_face_counts(shape))

    def _edge_face_counts(self, shape):
        """每条边被几个面共享 → 自由边(=1) / 非流形边(>2) 的判定依据。"""
        counts = {}
        ex = TopExp_Explorer(shape, TopAbs_FACE)
        while ex.More():
            try:
                face = TopoDS.Face(ex.Current())
            except Exception:
                ex.Next()
                continue
            e2 = TopExp_Explorer(face, TopAbs_EDGE)
            while e2.More():
                try:
                    key = self._edge_key(TopoDS.Edge(e2.Current()))
                    if key is not None:
                        counts[key] = counts.get(key, 0) + 1
                except Exception:
                    pass
                e2.Next()
            ex.Next()
        return counts

    def _max_tolerance(self, shape, cap=4000):
        """顶点/边容差最大值：容差漂到 1e-3 以上时布尔会开始莫名其妙地失败。"""
        tol = 0.0
        for kind, conv in ((TopAbs_VERTEX, TopoDS.Vertex), (TopAbs_EDGE, TopoDS.Edge)):
            ex = TopExp_Explorer(shape, kind)
            n = 0
            while ex.More() and n < cap:
                try:
                    tol = max(tol, float(BRep_Tool.Tolerance_s(conv(ex.Current()))))
                except Exception:
                    pass
                n += 1
                ex.Next()
        if tol <= 0.0:
            ex = TopExp_Explorer(shape, TopAbs_FACE)
            m = 0
            while ex.More() and m < cap:
                try:
                    tol = max(tol, float(BRep_Tool.Tolerance_s(TopoDS.Face(ex.Current()))))
                except Exception:
                    pass
                m += 1
                ex.Next()
        return tol

    def health(self, shape):
        """几何体检：有效性、自由边、非流形边、实体/壳计数、体积符号、最大容差。"""
        if shape is None:
            raise KernelError("NO_PART_OPEN", "health needs a shape")
        valid = bool(BRepCheck_Analyzer(shape, True).IsValid())

        def _count(kind):
            n = 0
            exp = TopExp_Explorer(shape, kind)
            while exp.More():
                n += 1
                exp.Next()
            return n

        solids = _count(TopAbs_SOLID)
        shells = _count(TopAbs_SHELL)
        faces = _count(TopAbs_FACE)
        counts = self._edge_face_counts(shape)
        # TopExp_Explorer 走 EDGE 时每条内部边会被两个相邻面各访问一次（计数翻倍），
        # 唯一边数直接用 face→edge 表的长度。
        edges = len(counts) if counts else _count(TopAbs_EDGE)
        free = sum(1 for v in counts.values() if v == 1)
        nonman = sum(1 for v in counts.values() if v > 2)
        m = self.measure(shape)
        vol = float(m["volume"])
        warn = []
        if not valid:
            warn.append("invalid B-rep: BrepCheck 未通过，后续布尔/倒圆可能失败")
        if solids == 0:
            warn.append("no solid: 只有壳/面，不能做实体运算")
        if free:
            # 已存在实体时，自由边通常来自特意保留的片体/曲线（compound 混合件），
            # 不算错误；只有"没有任何实体"时自由边才说明这是个开口壳。
            if solids == 0:
                warn.append("open shell: %d 条自由边（未闭合，没有实体）" % free)
            else:
                warn.append("notes: %d 条自由边（片体/开口边界，实体本身闭合）" % free)
        if nonman:
            if free:
                warn.append("notes: %d 条非流形边（片体插进实体处，实体本身有效）" % nonman)
            else:
                warn.append("non-manifold: %d 条边被 3 个以上面共享" % nonman)
        if vol < 0:
            warn.append("negative volume: 实体法向朝内")
        tol = self._max_tolerance(shape)
        if tol > 1e-3:
            warn.append("loose tolerance: 最大容差 %.2e，布尔/缝合可能不稳定（先 heal）" % tol)
        return {"valid": valid, "solids": solids, "shells": shells, "faces": faces,
                "edges": edges, "free_edges": free, "non_manifold_edges": nonman,
                "max_tolerance": tol,
                "volume": round(vol, 4), "area": round(float(m["area"]), 4),
                "bbox": [round(v, 4) for v in m["bbox"]],
                # 混合件（实体 + 片体）的自由边/非流形边来自片体本身，bodies>=1 且 valid 就算通过
                "ok": valid and solids > 0 and vol > 0 and (nonman == 0 or free > 0),
                "warnings": warn}
    def export(self, shape, fmt, path):
        d = os.path.dirname(os.path.abspath(path))
        if d and not os.path.isdir(d):
            os.makedirs(d)
        fmt = fmt.lower()
        if fmt in ("step", "stp"):
            w = STEPControl_Writer()
            w.Transfer(shape, STEPControl_AsIs)
            status = w.Write(path)
            if status != IFSelect_RetDone:
                raise KernelError("IO_FAILED", f"STEP write returned {status}")
        elif fmt == "stl":
            # StlAPI 需要先三角化；未三角化的 B-Rep 会静默写失败（返回 False）
            try:
                BRepMesh_IncrementalMesh(shape, 0.1, False, 0.3, True)
            except Exception:
                pass
            wr = StlAPI_Writer()
            wr.ASCIIMode = False          # 二进制：体积约 1/7，CAD/NX 都认
            if not wr.Write(shape, path):
                raise KernelError("IO_FAILED", "STL write failed")
        else:
            raise KernelError("PARAM_INVALID", f"unsupported export format {fmt}")
        return {"path": path, "bytes": os.path.getsize(path), "format": fmt}

    # ------------------------------------------------------------ helpers
    def _check(self, shape, what):
        if shape is None or self._is_empty(shape):
            raise KernelError("GEOM_FAILED", f"{what} produced empty shape")
        if not BRepCheck_Analyzer(shape).IsValid():
            raise KernelError("GEOM_FAILED", f"{what} produced invalid B-rep")
        return shape

    def _is_empty(self, shape):
        if shape is None:
            return True
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        return not exp.More()

    def _shapes_of(self, shape, kind):
        out = []
        exp = TopExp_Explorer(shape, kind)
        while exp.More():
            out.append(exp.Current())
            exp.Next()
        return out

    def valid(self, shape):
        return shape is not None and BRepCheck_Analyzer(shape).IsValid()

    # ------------------------------------------------------------ 追加区（Qoder，2026-12-02）
    def k_hole_grid(self, position, rows, cols, pitch_x, pitch_y, diameter,
                    depth=None, through=False, plane_normal=None, span=1000.0,
                    pattern="square"):
        """规则孔阵刀具：rows x cols 个圆柱，沿平面法向钻孔。

        position     孔阵基准中心 [x,y,z]，即第一个孔的中心
        rows/cols    x 向 / y 向孔数，均 >= 1
        pitch_x/y    行 / 列间距，均 > 0
        diameter     孔径，> 0
        depth        盲孔深度，> 0；through=True 时忽略
        through      通孔模式：刀具长 span，从 center-(0,0,span) 起
        plane_normal 钻孔轴向（默认 [0,0,1]）；非 +Z 时整组绕基准点旋转
        span         通孔刀具长度，由调用方按需传入（默认 1000）
        pattern      square（默认）| stagger | diamond：stagger 奇数行沿 x 偏半距；
                     diamond = stagger 阵再绕 position 整体旋转 45°（菱形阵，间距不变）
        返回         list[TopoDS_Shape]（圆柱刀具）；不碰 body、不登记 _last_cut_tools
        """
        pos = [float(v) for v in position]
        rows = int(rows)
        cols = int(cols)
        px = float(pitch_x)
        py = float(pitch_y)
        dia = float(diameter)
        if rows < 1 or cols < 1:
            raise KernelError("PARAM_INVALID", "hole_grid needs rows>=1 and cols>=1")
        if px <= 0 or py <= 0:
            raise KernelError("PARAM_INVALID", "hole_grid needs pitch_x>0 and pitch_y>0")
        if dia <= 0:
            raise KernelError("PARAM_INVALID", "hole_grid needs diameter>0")
        pat = str(pattern or "square").strip().lower()
        if pat in ("square", "grid"):
            stagger, diamond = False, False
        elif pat in ("stagger", "staggered"):
            stagger, diamond = True, False
        elif pat == "diamond":
            stagger, diamond = True, True
        else:
            raise KernelError("PARAM_INVALID", "hole_grid pattern must be square|stagger|diamond")
        if through:
            h = float(span)
            if h <= 0:
                raise KernelError("PARAM_INVALID", "hole_grid span must be > 0 when through=True")
        else:
            if depth is None:
                raise KernelError("PARAM_INVALID", "hole_grid needs depth or through=True")
            h = float(depth)
            if h <= 0:
                raise KernelError("PARAM_INVALID", "hole_grid depth must be > 0")
        cos45 = math.sqrt(0.5)
        tools = []
        for i in range(rows):
            xoff = (px / 2.0) if (stagger and i % 2 == 1) else 0.0
            for j in range(cols):
                du = xoff + i * px
                dv = j * py
                if diamond:
                    du, dv = du * cos45 - dv * cos45, du * cos45 + dv * cos45
                base = [pos[0] + du, pos[1] + dv, pos[2] - h]
                tools.append(self.cylinder(base, dia, h))
        nrm = [0.0, 0.0, 1.0] if plane_normal is None else [float(v) for v in plane_normal]
        ln = math.sqrt(sum(v * v for v in nrm))
        if ln < 1e-12:
            raise KernelError("PARAM_INVALID", "hole_grid plane_normal must not be zero")
        nrm = [v / ln for v in nrm]
        if abs(nrm[0]) > 1e-9 or abs(nrm[1]) > 1e-9 or nrm[2] < 0.0:
            ax = [-nrm[1], nrm[0], 0.0]
            al = math.sqrt(sum(v * v for v in ax))
            if al < 1e-9:
                ax, ang = [1.0, 0.0, 0.0], 180.0
            else:
                ax = [v / al for v in ax]
                ang = math.degrees(math.acos(max(-1.0, min(1.0, nrm[2]))))
            rot = {"axis_point": pos, "axis_dir": ax, "angle_deg": ang}
            tools = [self.transform(t, rotate=rot) for t in tools]
        return tools

    def k_split_solid(self, shape, plane_point, plane_normal, keep="both"):
        """按平面切分实体并返回**独立**实体列表（不 fuse，与 split 的区别）。

        shape/plane_point/plane_normal  同 split
        keep  both | positive | negative；positive/negative 只回法向一侧
        返回  list[TopoDS_Shape]（体积降序）；空结果报 GEOM_FAILED
        """
        pp = [float(v) for v in plane_point]
        pn = [float(v) for v in plane_normal]
        if abs(pn[0]) + abs(pn[1]) + abs(pn[2]) < 1e-12:
            raise KernelError("PARAM_INVALID", "split_solid plane_normal must not be zero")
        big = 1.0e4
        pln = gp_Pln(_p(pp), _d(pn))
        tool = BRepBuilderAPI_MakeFace(pln, -big, big, -big, big).Face()
        args = List_TopoDS_Shape()
        args.Append(shape)
        tls = List_TopoDS_Shape()
        tls.Append(tool)
        sp = BRepAlgoAPI_Splitter()
        sp.SetArguments(args)
        sp.SetTools(tls)
        sp.Build()
        if not sp.IsDone():
            raise KernelError("GEOM_FAILED", "split_solid failed")
        res = sp.Shape()
        if self._is_empty(res):
            raise KernelError("GEOM_FAILED", "split_solid produced empty result")
        solids = list(self._shapes_of(res, TopAbs_SOLID))
        if not solids:
            raise KernelError("GEOM_FAILED", "split_solid found no solids")
        keep = str(keep or "both").lower()
        if keep not in ("both", "all", "positive", "negative"):
            raise KernelError("PARAM_INVALID", "split_solid keep must be both|positive|negative")
        if keep in ("positive", "negative"):
            def _side(sd):
                c = self.measure(sd)["center"]
                return sum((c[i] - pp[i]) * pn[i] for i in range(3))
            solids = [sd for sd in solids if (_side(sd) >= 0.0) == (keep == "positive")]
            if not solids:
                raise KernelError("GEOM_FAILED", "split_solid keep=%s selected nothing" % keep)
        out = [self._check(sd, "split_solid") for sd in solids]
        out.sort(key=lambda s: -self.measure(s)["volume"])
        return out

    def k_edges_by_kind(self, shape, kind, tol=1e-3):
        """按几何类型筛边，返回稳定顺序的 TopoDS_Edge 列表。

        kind = vertical_z | horizontal | circle   精确判定
               | convex | concave                 近似判定（见下）
               | tangent | seam                  相切边 / 缝合边（见下）
        vertical_z / horizontal  取边中点切向，|tz| >= 1-tol / <= tol
        circle                   曲线类型 == GeomAbs_Circle
        convex / concave         heuristic: 只处理"两个相邻面都是平面"的边，
                                 用相邻面面心相对边中点的侧向判凸凹（方向无关）；
                                 曲面邻面、非流形边、相切边（|s|<=tol）直接跳过。
                                 不是拓扑真值；边环走向不一致时符号可能反转，
                                 最终以 fillet/chamfer 是否成功为准。
        tangent                  相邻两面外法向夹角 < tol（弧度，默认 1e-3）——倒圆别选它们；
                                 平面用解析法向，曲面用 ShapeAnalysis_Surface 投影取法向
        seam                     同一张面在两侧的缝合边（柱/锥/球的 0° 缝）——fillet 会炸
        限制：除精确三类外都需遍历面建邻接（O(F*E) 次 IsSame），超大装配体偏慢。
        """
        kd = str(kind or "").strip().lower()
        tol = abs(float(tol))
        if not (0.0 <= tol < 1.0):
            raise KernelError("PARAM_INVALID", "edges_by_kind tol must be in [0,1)")
        if kd in ("vertical", "vertical_z"):
            want = "vertical"
        elif kd in ("horizontal", "circle", "convex", "concave", "tangent", "seam"):
            want = kd
        else:
            raise KernelError("PARAM_INVALID",
                              "edges_by_kind kind must be vertical_z|horizontal|circle|convex|concave|tangent|seam")
        if want in ("vertical", "horizontal", "circle"):
            # 这个 OCP 构建的 TopExp_Explorer 会按相邻面重复枚举同一条边，按几何标识本地去重
            out = []
            seen = set()
            exe = TopExp_Explorer(shape, TopAbs_EDGE)
            while exe.More():
                edge = TopoDS.Edge(exe.Current())
                exe.Next()
                try:
                    key = self.k_edge_ident(edge)
                except Exception:
                    continue
                if key in seen:
                    continue
                try:
                    if want == "circle":
                        if BRepAdaptor_Curve(edge).GetType() == GeomAbs_Circle:
                            seen.add(key)
                            out.append(edge)
                        continue
                    ad = BRepAdaptor_Curve(edge)
                    t = 0.5 * (ad.FirstParameter() + ad.LastParameter())
                    p = gp_Pnt()
                    v = gp_Vec()
                    ad.D1(t, p, v)
                    m = v.Magnitude()
                    if m < 1e-12:
                        continue
                    tz = abs(v.Z() / m)
                except Exception:
                    continue
                if (want == "horizontal" and tz <= tol) or (want == "vertical" and tz >= 1.0 - tol):
                    seen.add(key)
                    out.append(edge)
            return out

        # convex / concave / tangent / seam：先建 边 -> 相邻面 邻接（键 = 端点+中点+类型）
        order = []

        def _face_center(f):
            sp = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, sp)
            c = sp.CentreOfMass()
            return (c.X(), c.Y(), c.Z())

        def _normal_at(face, pt):
            from OCP.BRepLProp import BRepLProp_SLProps
            try:
                ad = BRepAdaptor_Surface(face, True)
                if ad.GetType() == GeomAbs_Plane:
                    dd = ad.Plane().Axis().Direction()
                    n = (dd.X(), dd.Y(), dd.Z())
                else:
                    from OCP.ShapeAnalysis import ShapeAnalysis_Surface
                    sas = ShapeAnalysis_Surface(BRep_Tool.Surface_s(face))
                    uv = sas.ValueOfUV(pt, 1e-6)
                    pr = BRepLProp_SLProps(ad, uv.X(), uv.Y(), 1, 1e-6)
                    if not pr.IsNormalDefined():
                        return None
                    dd = pr.Normal()
                    n = (dd.X(), dd.Y(), dd.Z())
            except Exception:
                return None
            if face.Orientation() == TopAbs_REVERSED:
                n = (-n[0], -n[1], -n[2])
            return n

        adj = {}
        exf = TopExp_Explorer(shape, TopAbs_FACE)
        while exf.More():
            face = TopoDS.Face(exf.Current())
            exf.Next()
            exe = TopExp_Explorer(face, TopAbs_EDGE)
            while exe.More():
                edge = TopoDS.Edge(exe.Current())
                exe.Next()
                try:
                    key = self.k_edge_ident(edge)
                except Exception:
                    continue
                rec = adj.get(key)
                if rec is None:
                    rec = {"edge": edge, "faces": []}
                    adj[key] = rec
                    order.append(key)
                if len(rec["faces"]) < 2:
                    rec["faces"].append(face)
        out = []
        cos_tol = math.cos(min(tol, math.pi))
        for key in order:
            rec = adj[key]
            if len(rec["faces"]) != 2:
                continue
            f1, f2 = rec["faces"]
            edge = rec["edge"]
            if want == "seam":
                if f1.IsSame(f2):
                    out.append(edge)
                continue
            try:
                ad = BRepAdaptor_Curve(edge)
                t = 0.5 * (ad.FirstParameter() + ad.LastParameter())
                p = gp_Pnt()
                v = gp_Vec()
                ad.D1(t, p, v)
                if v.Magnitude() < 1e-12:
                    continue
                mid = (p.X(), p.Y(), p.Z())
            except Exception:
                continue
            if want == "tangent":
                n1 = _normal_at(f1, p)
                n2 = _normal_at(f2, p)
                if n1 is None or n2 is None:
                    continue
                dot = n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2]
                if dot >= cos_tol:
                    out.append(edge)
                continue
            # convex / concave：两面都要求平面
            try:
                srf1 = BRepAdaptor_Surface(f1, True)
                srf2 = BRepAdaptor_Surface(f2, True)
                if srf1.GetType() != GeomAbs_Plane or srf2.GetType() != GeomAbs_Plane:
                    continue
                d1 = srf1.Plane().Axis().Direction()
                d2 = srf2.Plane().Axis().Direction()
            except Exception:
                continue
            n1 = (d1.X(), d1.Y(), d1.Z())
            n2 = (d2.X(), d2.Y(), d2.Z())
            if f1.Orientation() == TopAbs_REVERSED:
                n1 = (-n1[0], -n1[1], -n1[2])
            if f2.Orientation() == TopAbs_REVERSED:
                n2 = (-n2[0], -n2[1], -n2[2])
            try:
                c1 = _face_center(f1)
                c2 = _face_center(f2)
            except Exception:
                continue
            # 方向无关判据：相邻面心相对边中点落在本面材料侧 → 凸；两侧都在外侧 → 凹
            s1v = n1[0] * (c2[0] - mid[0]) + n1[1] * (c2[1] - mid[1]) + n1[2] * (c2[2] - mid[2])
            s2v = n2[0] * (c1[0] - mid[0]) + n2[1] * (c1[1] - mid[1]) + n2[2] * (c1[2] - mid[2])
            if s1v < -tol and s2v < -tol:
                if want == "convex":
                    out.append(edge)
            elif s1v > tol and s2v > tol:
                if want == "concave":
                    out.append(edge)
        return out

    def k_loops_svg(self, loops, path, scale=1.0):
        """把 section_outline / silhouette 的 loops 写成 SVG（纯字符串拼接，无 matplotlib）。

        loops   {"loops":[{"points":[[u,v],...],"closed":bool}], "bbox":[minu,minv,maxu,maxv]}
                或直接传 loops 列表（无 bbox 时按点集现算）
        path    输出 svg 文件路径；None 只返回字符串
        scale   边长缩放，> 0
        内侧环通过 fill-rule="evenodd" 自动成洞；y 轴翻转后与平面坐标系视觉一致。
        返回    svg 文本
        """
        if isinstance(loops, dict):
            lps = loops.get("loops") or []
            bb = loops.get("bbox")
        else:
            lps = list(loops or [])
            bb = None
        sc = float(scale)
        if sc <= 0:
            raise KernelError("PARAM_INVALID", "loops_svg scale must be > 0")
        pts_all = [p for lp in lps for p in (lp.get("points") or [])]
        if not pts_all:
            raise KernelError("PARAM_INVALID", "loops_svg: loops have no points")
        if bb is None or len(bb) != 4:
            xs = [p[0] for p in pts_all]
            ys = [p[1] for p in pts_all]
            minx, miny, maxx, maxy = min(xs), min(ys), max(xs), max(ys)
        else:
            minx, miny, maxx, maxy = [float(v) for v in bb]
        w = max((maxx - minx) * sc, 1e-3)
        h = max((maxy - miny) * sc, 1e-3)

        def _f(v):
            t = ("%.4f" % v).rstrip("0").rstrip(".")
            return t if t else "0"

        d_parts = []
        for lp in lps:
            pts = lp.get("points") or []
            if len(pts) < 3:
                continue
            seg = []
            for q in pts:
                x = (float(q[0]) - minx) * sc
                y = (maxy - float(q[1])) * sc
                seg.append("%s %s" % (_f(x), _f(y)))
            d_parts.append("M " + " L ".join(seg) + " Z")
        if not d_parts:
            raise KernelError("PARAM_INVALID", "loops_svg: no usable loop (need >= 3 points each)")
        svg = ('<svg xmlns="http://www.w3.org/2000/svg" width="%s" height="%s" '
               'viewBox="0 0 %s %s"><path d="%s" fill-rule="evenodd" '
               'fill="#cfcfcf" stroke="#333333" stroke-width="0.6"/></svg>'
               % (_f(w), _f(h), _f(w), _f(h), " ".join(d_parts)))
        if path:
            with open(str(path), "w", encoding="utf-8") as fh:
                fh.write(svg)
        return svg

    # ------------------------------------------------------------ 追加区 二级（Qoder，2026-12-02）
    def k_edge_ident(self, edge):
        """边的几何去重标识：(端点坐标, 中点坐标, 曲线类型)。

        仅用端点会误并"同一对端点上的两条弧"（例如整圆拆成两段）；中点 + 类型消除歧义。
        """
        vs = []
        ex = TopExp_Explorer(edge, TopAbs_VERTEX)
        while ex.More() and len(vs) < 2:
            pt = BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current()))
            vs.append((round(pt.X(), 6), round(pt.Y(), 6), round(pt.Z(), 6)))
            ex.Next()
        mid = None
        ctype = "unknown"
        try:
            ad = BRepAdaptor_Curve(edge)
            ctype = str(ad.GetType())
            t = 0.5 * (ad.FirstParameter() + ad.LastParameter())
            p = gp_Pnt()
            ad.D1(t, p, gp_Vec())
            mid = (round(p.X(), 6), round(p.Y(), 6), round(p.Z(), 6))
        except Exception:
            pass
        return (tuple(sorted(vs)), mid, ctype)

    def k_unique_edges(self, edges):
        """跨列表去重（保持首次出现顺序），键见 k_edge_ident。

        用法：kinds=[vertical_z, convex] 各自筛完先合并再过一遍本方法，避免同一棱重复入 fillet。
        """
        out = []
        seen = set()
        for e in self._as_shape_list(edges):
            try:
                key = self.k_edge_ident(e)
            except Exception:
                continue
            if key in seen:
                continue
            seen.add(key)
            out.append(e)
        return out

    def k_fillet_chain(self, shape, edges, radius, tangent=True, tol=1e-3):
        """相切连续链一次倒圆：从种子边沿"共享端点 + 切向连续"扩展到整条链，
        然后**单次** MakeFillet 完成，避免链内分段倒圆留下豁口。

        edges   种子边（可多个、可跨多条链；内部先去重）
        radius  同 fillet：标量或 [r1, r2] 变半径
        tangent False 时不做扩展，只去重后单次倒圆
        tol     相切判据：端点切向 |dot| >= 1-tol（默认 1e-3）
        限制：只沿"端点坐标重合 + 切向平行"扩展；硬角自然停止；
             同一端点有多条相切延续（分叉/球面缝合点）时停住，不猜。
        """
        seeds = self.k_unique_edges(edges)
        if not seeds:
            raise KernelError("PARAM_INVALID", "fillet_chain needs at least one edge")
        if not tangent:
            return self.fillet(shape, seeds, radius)
        tol = abs(float(tol))

        def _key(pt):
            return (round(pt.X(), 6), round(pt.Y(), 6), round(pt.Z(), 6))

        info = {}
        order = []
        exe = TopExp_Explorer(shape, TopAbs_EDGE)
        while exe.More():
            e = TopoDS.Edge(exe.Current())
            exe.Next()
            try:
                ident = self.k_edge_ident(e)
            except Exception:
                continue
            if ident in info:
                continue
            try:
                ad = BRepAdaptor_Curve(e)
                p0 = gp_Pnt()
                v0 = gp_Vec()
                ad.D1(ad.FirstParameter(), p0, v0)
                p1 = gp_Pnt()
                v1 = gp_Vec()
                ad.D1(ad.LastParameter(), p1, v1)
                m0, m1 = v0.Magnitude(), v1.Magnitude()
                if m0 < 1e-12 or m1 < 1e-12:
                    continue
                ends = {_key(p0): (v0.X() / m0, v0.Y() / m0, v0.Z() / m0),
                        _key(p1): (v1.X() / m1, v1.Y() / m1, v1.Z() / m1)}
            except Exception:
                continue
            info[ident] = {"edge": e, "ends": ends}
            order.append(ident)
        at = {}
        for ident in order:
            for kpt in info[ident]["ends"]:
                at.setdefault(kpt, []).append(ident)
        seed_ids = set()
        for e in seeds:
            try:
                seed_ids.add(self.k_edge_ident(e))
            except Exception:
                continue
        if not seed_ids:
            raise KernelError("PARAM_INVALID", "fillet_chain: seeds not found on shape")
        picked = set()
        stack = list(seed_ids)
        while stack:
            ident = stack.pop()
            if ident in picked or ident not in info:
                continue
            picked.add(ident)
            for kpt, tan in info[ident]["ends"].items():
                matches = []
                for other in at.get(kpt, ()):
                    if other == ident or other in picked or other not in info:
                        continue
                    ot = info[other]["ends"].get(kpt)
                    if ot is None:
                        continue
                    dot = abs(tan[0] * ot[0] + tan[1] * ot[1] + tan[2] * ot[2])
                    if dot >= 1.0 - tol:
                        matches.append(other)
                # 只在恰好一条相切延续时前进；分叉/球面缝合点停住，不猜
                if len(matches) == 1:
                    stack.append(matches[0])
        chain = [info[i]["edge"] for i in order if i in picked]
        return self.fillet(shape, chain, radius)

    def k_section_view(self, shape, direction=(0, 0, 1), hidden=False,
                       tol=0.01, max_points=600, with_edges=False):
        """工程视图线框：可见线 +（可选）隐藏线两层 loops（HLR 消隐）。

        direction  视线方向："x"|"y"|"z"|"iso" 或任意三元向量（内部归一化；iso=[1,1,1]）
        hidden     True 时额外返回 hidden 层（渲染端用虚线样式即可）
        with_edges True 时额外返回 visible_edges / hidden_edges（TopoDS_Edge 列表，按 k_edge_ident 去重），
                   以及 dropped_edges（visible/hidden 按 ident 重合、按工程惯例丢弃的隐藏边）
        返回 {"view": {direction,u,v}, "visible": {loops:[...]}, "hidden": {loops:[...]}?}
        loops 结构与 section_outline 一致（points 为投影平面 u,v 坐标）
        """
        if isinstance(direction, str):
            dm = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
                  "iso": [1.0, 1.0, 1.0]}
            key = direction.strip().lower()
            if key not in dm:
                raise KernelError("PARAM_INVALID", "section_view direction must be x|y|z|iso or [x,y,z]")
            direction = dm[key]
        nv, u, v = self._basis(direction)
        ax = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*nv), gp_Dir(*u))
        algo = HLRBRep_Algo()
        algo.Add(shape)
        algo.Projector(HLRAlgo_Projector(ax))
        algo.Update()
        algo.Hide()
        hlr = HLRBRep_HLRToShape(algo)

        def _layers(names):
            parts = []
            for g in names:
                try:
                    s = getattr(hlr, g)()
                except Exception:
                    continue
                if s is not None and not s.IsNull():
                    parts.append(s)
            edges = []
            if with_edges:
                seen = set()
                for part in parts:
                    exe = TopExp_Explorer(part, TopAbs_EDGE)
                    while exe.More():
                        e = TopoDS.Edge(exe.Current())
                        exe.Next()
                        try:
                            ident = self.k_edge_ident(e)
                        except Exception:
                            continue
                        if ident in seen:
                            continue
                        seen.add(ident)
                        edges.append(e)
            if not parts:
                return {"loops": []}, edges
            if len(parts) == 1:
                merged = parts[0]
            else:
                comp = TopoDS_Compound()
                b = BRep_Builder()
                b.MakeCompound(comp)
                for s in parts:
                    b.Add(comp, s)
                merged = comp
            out = self._loops_from_shape(merged, lambda q: (q[0], q[1]), tol, max_points)
            out.pop("net_area", None)
            for lp in out.get("loops", []):
                lp.pop("depth", None)
            return out, edges

        vis_loops, vis_edges = _layers(["VCompound", "OutLineVCompound"])
        res = {"view": {"direction": [round(x, 6) for x in nv],
                        "u": [round(x, 6) for x in u],
                        "v": [round(x, 6) for x in v]},
               "visible": vis_loops}
        if with_edges:
            res["visible_edges"] = vis_edges
        if hidden:
            hid_loops, hid_edges = _layers(["HCompound", "OutLineHCompound"])
            res["hidden"] = hid_loops
            if with_edges:
                vkeys = {self.k_ident_key(self.k_edge_ident(e)) for e in vis_edges}
                res["hidden_edges"] = hid_edges
                res["dropped_edges"] = [
                    e for e in hid_edges
                    if self.k_ident_key(self.k_edge_ident(e)) in vkeys]
        return res

    # ------------------------------------------------------------ 追加区 三级（Qoder，2026-12-02）
    def k_loops_bbox(self, loops):
        """loops（dict 或 list）的 2D 包围盒 [minu, minv, maxu, maxv]；无点返回 None。

        与 _loops_from_shape 的 bbox 同一定义，silhouette/section_view/engine 手算处可统一走这里。
        """
        lps = (loops.get("loops") if isinstance(loops, dict) else loops) or []
        xs, ys = [], []
        for lp in lps:
            for p in (lp.get("points") or []):
                xs.append(float(p[0]))
                ys.append(float(p[1]))
        if not xs:
            return None
        return [round(min(xs), 3), round(min(ys), 3), round(max(xs), 3), round(max(ys), 3)]

    def k_loops_area(self, loops):
        """loops 的净面积：仅闭合环参与；嵌套按 loop.depth，缺 depth 时现场算包含层深。

        dict/list 两种入参都收；与 _loops_from_shape 的 net_area 同一定义。
        """
        lps = (loops.get("loops") if isinstance(loops, dict) else loops) or []
        polys = []
        for lp in lps:
            pts = list(lp.get("points") or [])
            if lp.get("closed", True) is False or len(pts) < 3:
                continue
            if pts[0] == pts[-1]:
                pts = pts[:-1]
            if len(pts) < 3:
                continue
            polys.append({"pts": pts, "depth": lp.get("depth"), "area": lp.get("area")})
        if not polys:
            return 0.0
        for i, pl in enumerate(polys):
            if pl["depth"] is None:
                p0 = pl["pts"][0]
                d = 0
                for j, other in enumerate(polys):
                    if i != j and self._inside2(p0, other["pts"]):
                        d += 1
                pl["depth"] = d
        def _a(pl):
            v = pl["area"]
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                return abs(float(v))          # 优先用 loops 自带的精确面积
            s = 0.0
            q = pl["pts"]
            for t in range(len(q)):
                x1, y1 = q[t]
                x2, y2 = q[(t + 1) % len(q)]
                s += float(x1) * float(y2) - float(x2) * float(y1)
            return abs(s) * 0.5

        net = sum(((-1.0) ** pl["depth"]) * _a(pl) for pl in polys)
        return round(net, 4)

    def k_hidden_edges(self, shape, direction=(0, 0, 1), with_bbox=False):
        """HLR 隐藏线边的清单（不做 loops 离散）：TopoDS_Edge 列表，稳定顺序、按几何标识去重。

        给"被挡住的内部棱"清单/干涉检查用；direction 同 k_section_view（"x"|"y"|"z"|"iso" 或三元向量）。
        with_bbox=True 时返回 [{"edge","length","bbox"}]，省去外部逐条 k.topo 的绕路。
        """
        if isinstance(direction, str):
            dm = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
                  "iso": [1.0, 1.0, 1.0]}
            key = direction.strip().lower()
            if key not in dm:
                raise KernelError("PARAM_INVALID", "hidden_edges direction must be x|y|z|iso or [x,y,z]")
            direction = dm[key]
        nv, u, v = self._basis(direction)
        ax = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*nv), gp_Dir(*u))
        algo = HLRBRep_Algo()
        algo.Add(shape)
        algo.Projector(HLRAlgo_Projector(ax))
        algo.Update()
        algo.Hide()
        hlr = HLRBRep_HLRToShape(algo)
        out = []
        seen = set()
        for g in ("HCompound", "OutLineHCompound"):
            try:
                part = getattr(hlr, g)()
            except Exception:
                continue
            if part is None or part.IsNull():
                continue
            exe = TopExp_Explorer(part, TopAbs_EDGE)
            while exe.More():
                e = TopoDS.Edge(exe.Current())
                exe.Next()
                try:
                    ident = self.k_edge_ident(e)
                except Exception:
                    continue
                if ident in seen:
                    continue
                seen.add(ident)
                if with_bbox:
                    out.append({"edge": e,
                                "length": self.k_edge_length(e),
                                "bbox": self.k_edge_bbox(e)})
                else:
                    out.append(e)
        return out

    def k_split_solid_fast(self, shape, plane_point, plane_normal, grouped=False):
        """快速对半切：并行 Splitter，只保证两块闭合，不做侧向过滤。

        适合大面数体的粗分割预览；精确版仍用 k_split_solid。
        返回 [solidA, solidB]（体积降序）；grouped=True 时返回
        {"positive": [...], "negative": [...]}（按质心相对平面侧分组，不重算几何）。
        """
        pp = [float(v) for v in plane_point]
        pn = [float(v) for v in plane_normal]
        if abs(pn[0]) + abs(pn[1]) + abs(pn[2]) < 1e-12:
            raise KernelError("PARAM_INVALID", "split_solid_fast plane_normal must not be zero")
        big = 1.0e4
        pln = gp_Pln(_p(pp), _d(pn))
        tool = BRepBuilderAPI_MakeFace(pln, -big, big, -big, big).Face()
        args = List_TopoDS_Shape()
        args.Append(shape)
        tls = List_TopoDS_Shape()
        tls.Append(tool)
        sp = BRepAlgoAPI_Splitter()
        sp.SetArguments(args)
        sp.SetTools(tls)
        try:
            sp.SetRunParallel(True)
        except Exception:
            pass
        sp.Build()
        if not sp.IsDone():
            raise KernelError("GEOM_FAILED", "split_solid_fast failed")
        res = sp.Shape()
        if self._is_empty(res):
            raise KernelError("GEOM_FAILED", "split_solid_fast produced empty result")
        solids = list(self._shapes_of(res, TopAbs_SOLID))
        if not solids:
            raise KernelError("GEOM_FAILED", "split_solid_fast found no solids")
        out = [self._check(sd, "split_solid_fast") for sd in solids]
        if len(out) == 2:
            try:
                if self.measure(out[0])["volume"] < self.measure(out[1])["volume"]:
                    out.reverse()
            except Exception:
                pass
        if grouped:
            pos_side, neg_side = [], []
            for sd in out:
                c = self.measure(sd)["center"]
                side = sum((c[i] - pp[i]) * pn[i] for i in range(3))
                (pos_side if side >= 0 else neg_side).append(sd)
            return {"positive": pos_side, "negative": neg_side}
        return out

    def k_edge_length(self, edge):
        """边长度（BRepGProp.LinearProperties）；edge 可为 TopoDS_Edge 或 TopoItem。"""
        e = getattr(edge, "handle", edge)
        props = GProp_GProps()
        BRepGProp.LinearProperties_s(e, props)
        return round(float(props.Mass()), 6)

    def k_edge_bbox(self, edge, space="view", direction=(0, 0, 1), point=(0, 0, 0)):
        """边的 3D 包围盒；space="view"（默认）取 HLR/视图坐标，space="model" 映回模型坐标。

        HLR 输出边落在视图平面（z=0；x/y = dot(model,u) / dot(model,v)），
        space="model" 时按 direction 的视图基（与 k_section_view 同一套 u/v）做逆映射；
        逆映射按 GCPnts 采样（圆边自适应 deflection：min(0.01, R*1e-3)，下限 1e-4；其他 0.01），
        bbox 精度同该采样。
        direction 可为 "x"|"y"|"z"|"iso" 或三元向量；point 为视图原点（默认 [0,0,0]）。
        空边返回 None。
        """
        e = getattr(edge, "handle", edge)
        if space == "model":
            if isinstance(direction, str):
                dm = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
                      "iso": [1.0, 1.0, 1.0]}
                key = direction.strip().lower()
                if key not in dm:
                    raise KernelError("PARAM_INVALID", "edge_bbox direction must be x|y|z|iso or [x,y,z]")
                direction = dm[key]
            nv, u, v = self._basis(direction)
            px, py, pz = [float(x) for x in point]
            pts = []
            try:
                ad = BRepAdaptor_Curve(e)
                defl = 0.01
                try:
                    if ad.GetType() == GeomAbs_Circle:
                        rr = float(ad.Circle().Radius())
                        # 小圆弧采样更密：min(0.01, R*1e-3)，下限 1e-4
                        defl = min(0.01, max(1e-4, rr * 1e-3))
                except Exception:
                    pass
                gc = GCPnts_QuasiUniformDeflection(ad, defl)
                if gc.IsDone():
                    pts = [gc.Value(i) for i in range(1, gc.NbPoints() + 1)]
            except Exception:
                pts = []
            if not pts:
                ex = TopExp_Explorer(e, TopAbs_VERTEX)
                while ex.More():
                    pts.append(BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current())))
                    ex.Next()
            if not pts:
                return None
            xs, ys, zs = [], [], []
            for p in pts:
                x, y = p.X(), p.Y()          # 视图平面坐标 (u,v)
                xs.append(px + x * u[0] + y * v[0])
                ys.append(py + x * u[1] + y * v[1])
                zs.append(pz + x * u[2] + y * v[2])
            return [round(min(xs), 3), round(min(ys), 3), round(min(zs), 3),
                    round(max(xs), 3), round(max(ys), 3), round(max(zs), 3)]
        elif space != "view":
            raise KernelError("PARAM_INVALID", "edge_bbox space must be model|view")
        bb = Bnd_Box()
        BRepBndLib.AddOptimal_s(e, bb, False, False)
        if bb.IsVoid():
            return None
        mn, mx = bb.CornerMin(), bb.CornerMax()
        return [round(mn.X(), 3), round(mn.Y(), 3), round(mn.Z(), 3),
                round(mx.X(), 3), round(mx.Y(), 3), round(mx.Z(), 3)]

    def k_ident_key(self, ident):
        """k_edge_ident 的稳定字符串键：浮点统一 6 位小数，可安全用作 dict/set 键做集合运算。"""
        try:
            ends, mid, ctype = ident
        except Exception:
            raise KernelError("PARAM_INVALID", "ident_key needs (ends, mid, type) triple")

        def _p(t):
            if t is None:
                return "none"
            return "%.6f,%.6f,%.6f" % (float(t[0]), float(t[1]), float(t[2]))

        e = ";".join(sorted(_p(t) for t in (ends or ())))
        return "e[%s]/m[%s]/t[%s]" % (e, _p(mid), str(ctype))

    def k_loops_from_edges(self, edges, tol=0.01, max_points=600):
        """把任意边集按端点链接成链并采样成 2D 环（坐标原样，不做投影）。

        edges      TopoDS_Edge 列表（如 k_section_view 的 hidden_edges 差集；端点不保证精确相接）
        tol        采样容差；端点连接容差取 clamp(tol*0.01, 1e-4, 1e-3)
        max_points 每环最多点数
        返回 {"loops": [{"points": [[u,v],...], "n": int, "closed": bool}], "bbox": [...]|None, "open": int}
        闭合链 closed=True；不闭合链也放进 loops 但 closed=False，open 统计其数量；空输入不抛。
        """
        el = self._as_shape_list(edges)
        if not el:
            return {"loops": [], "bbox": None, "open": 0}
        ctol = min(1e-3, max(1e-4, float(tol) * 0.01))
        seq = HSequence_TopoDS_Shape()
        for e in el:
            seq.Append(e)
        wires = ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(seq, ctol, False)
        loops = []
        open_n = 0
        for wi in range(1, wires.Length() + 1):
            wire = TopoDS.Wire(wires.Value(wi))
            pts3 = self._sample_wire(wire, float(tol))
            if len(pts3) < 2:
                continue
            uv = [[round(p[0], 3), round(p[1], 3)] for p in pts3]
            closed = (abs(uv[0][0] - uv[-1][0]) + abs(uv[0][1] - uv[-1][1])) < 1e-4
            if closed and (uv[0][0] != uv[-1][0] or uv[0][1] != uv[-1][1]):
                uv.append(list(uv[0]))
            if len(uv) > max_points:
                step = max(1, len(uv) // max_points)
                uv = uv[::step] + ([uv[-1]] if uv[-1] != uv[::step][-1] else [])
            if not closed:
                open_n += 1
            loops.append({"points": uv, "n": len(uv), "closed": closed})
        out = {"loops": loops, "open": open_n, "bbox": None}
        if loops:
            out["bbox"] = self.k_loops_bbox(out)
        return out

    def k_mass_props(self, shape, density=1.0):
        """工程报表明细：体积/表面积/质量/质心/惯性张量/主惯性/回转半径。

        复用现有 inertia()；density 单位自定（kg/mm³ 时 mass 即 kg），不校验量纲。
        惯性张量基于质心；空实体报 PARAM_INVALID。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "mass_props needs a non-empty shape")
        den = float(density)
        base = self.inertia(shape, den)
        volprops = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, volprops)
        volume = float(volprops.Mass())
        surprops = GProp_GProps()
        BRepGProp.SurfaceProperties_s(shape, surprops)
        area = float(surprops.Mass())
        mass = volume * den
        try:
            gyr = [float(g) for g in volprops.PrincipalProperties().RadiusOfGyration()]
        except Exception:
            gyr = []
        if len(gyr) == 3:
            gyration = {"x": round(gyr[0], 6), "y": round(gyr[1], 6), "z": round(gyr[2], 6)}
        else:
            I = base["inertia"]
            gyration = {"x": math.sqrt(I[0][0] / mass) if mass > 1e-12 else None,
                        "y": math.sqrt(I[1][1] / mass) if mass > 1e-12 else None,
                        "z": math.sqrt(I[2][2] / mass) if mass > 1e-12 else None}
        return {
            "volume": round(volume, 6),
            "area": round(area, 6),
            "mass": round(mass, 6),
            "density": den,
            "center": [round(v, 6) for v in base["center_of_mass"]],
            "inertia": [[round(v, 6) for v in row] for row in base["inertia"]],
            "principal": [{"value": round(v, 6), "axis": ax}
                          for v, ax in zip(base["principal_moments"], base["principal_axes"])],
            "gyration": gyration,
        }

    def k_silhouette_view(self, shape, direction=(0, 0, 1), smooth=False,
                          tol=0.01, max_points=600):
        """视图外轮廓：HLR 可见边投影后取平面图的无界外环（闭合、无内点、area>0）。

        与旧 silhouette 的区别：把内部可见棱当作平面图内边，只输出外边界；
        非轴对齐（iso）方向同样干净。direction 同 k_section_view（x|y|z|iso|向量）。
        返回 {"loops":[{"points","n","closed"}], "area", "bbox", "view"}。
        注：穿孔/多岛件按连通分量各出一个环，嵌套面积由 k_loops_area 自动加减。
        """
        if isinstance(direction, str):
            dm = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
                  "iso": [1.0, 1.0, 1.0]}
            key = direction.strip().lower()
            if key not in dm:
                raise KernelError("PARAM_INVALID",
                                  "silhouette_view direction must be x|y|z|iso or [x,y,z]")
            direction = dm[key]
        nv, u, v = self._basis(direction)
        ax = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*nv), gp_Dir(*u))
        algo = HLRBRep_Algo()
        algo.Add(shape)
        algo.Projector(HLRAlgo_Projector(ax))
        algo.Update()
        algo.Hide()
        hlr = HLRBRep_HLRToShape(algo)
        getters = ["VCompound", "OutLineVCompound"]
        if smooth:
            getters.append("Rg1LineVCompound")

        # 1) 投影边 → 2D 折线；去重；退化边剔除；闭边（圆）单独成环
        chains = []
        closed_rings = []
        seen = set()
        tol = float(tol)
        for g in getters:
            try:
                part = getattr(hlr, g)()
            except Exception:
                continue
            if part is None or part.IsNull():
                continue
            exe = TopExp_Explorer(part, TopAbs_EDGE)
            while exe.More():
                e = TopoDS.Edge(exe.Current())
                exe.Next()
                try:
                    ident = self.k_edge_ident(e)
                except Exception:
                    continue
                if ident in seen:
                    continue
                seen.add(ident)
                try:
                    pts3 = self._sample_wire(BRepBuilderAPI_MakeWire(e).Wire(), tol)
                except Exception:
                    continue
                uv = []
                for p in pts3:
                    q = (float(p[0]), float(p[1]))
                    if not uv or abs(q[0] - uv[-1][0]) + abs(q[1] - uv[-1][1]) > 1e-9:
                        uv.append(q)
                if len(uv) < 2:
                    continue
                xs = [q[0] for q in uv]
                ys = [q[1] for q in uv]
                if (max(xs) - min(xs)) + (max(ys) - min(ys)) < max(tol, 1e-6):
                    continue
                if abs(uv[0][0] - uv[-1][0]) + abs(uv[0][1] - uv[-1][1]) < 1e-9:
                    closed_rings.append(uv[:-1])
                else:
                    chains.append(uv)

        # 2) 平面图：端点吸附到网格，建双向半边
        snap = max(1e-6, tol * 0.05)

        def vk(q):
            return (int(round(q[0] / snap)), int(round(q[1] / snap)))

        half = []
        adj = {}

        def _ang(pts):
            for q in pts[1:]:
                dx = q[0] - pts[0][0]
                dy = q[1] - pts[0][1]
                if abs(dx) + abs(dy) > 1e-12:
                    a = math.atan2(dy, dx)
                    return a if a >= 0 else a + 2.0 * math.pi
            return 0.0

        for uv in chains:
            ka, kb = vk(uv[0]), vk(uv[-1])
            if ka == kb:
                closed_rings.append(uv)
                continue
            pa = (ka[0] * snap, ka[1] * snap)
            pb = (kb[0] * snap, kb[1] * snap)
            seq = [pa] + list(uv[1:-1]) + [pb]
            ia = len(half)
            half.append({"frm": ka, "to": kb, "pts": seq, "ang": _ang(seq), "rev": ia + 1})
            ib = ia + 1
            half.append({"frm": kb, "to": ka, "pts": list(reversed(seq)), "ang": _ang(list(reversed(seq))), "rev": ia})
            adj.setdefault(ka, []).append(ia)
            adj.setdefault(kb, []).append(ib)
        for kk in adj:
            adj[kk].sort(key=lambda i: half[i]["ang"])
            for i in adj[kk]:
                half[i]["idx"] = adj[kk].index(i)

        # 3) 并查集分连通分量；面追踪（内部在左）：next = 反向边在 CCW 序中的前一条
        parent = {}

        def find(a):
            parent.setdefault(a, a)
            root = a
            while parent[root] != root:
                root = parent[root]
            while parent[a] != root:
                parent[a], a = root, parent[a]
            return root

        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        for kk in adj:
            parent.setdefault(kk, kk)
        for hh in half:
            union(hh["frm"], hh["to"])

        def next_half(h):
            lst = adj[half[h]["to"]]
            i = lst.index(half[h]["rev"])
            return lst[(i - 1) % len(lst)]

        visited = set()
        cycles = []   # (signed_area, pts, comp_root)
        for h0 in range(len(half)):
            if h0 in visited:
                continue
            h = h0
            pts = []
            ok = True
            while h not in visited:
                visited.add(h)
                pts.extend(half[h]["pts"][:-1])
                h = next_half(h)
                if len(visited) > len(half) + 1:
                    ok = False
                    break
            if ok and h == h0 and len(pts) >= 3:
                s = 0.0
                for t in range(len(pts)):
                    x1, y1 = pts[t]
                    x2, y2 = pts[(t + 1) % len(pts)]
                    s += x1 * y2 - x2 * y1
                cycles.append((s * 0.5, pts, find(half[h0]["frm"])))

        # 4) 每个连通分量取 |面积| 最大的环作为该分量边界；无界环为负 → 翻成 CCW。
        #    孔洞/岛屿 = 独立分量，嵌套面积交给 k_loops_area（depth 奇偶）处理。
        best = {}
        for signed, pts, comp in cycles:
            cur = best.get(comp)
            if cur is None or abs(signed) > abs(cur[0]):
                best[comp] = (signed, pts)

        def _simplify(pts_in):
            simp = []
            for p in pts_in:
                if len(simp) >= 2:
                    ax1, ay1 = simp[-2]
                    bx, by = simp[-1]
                    cx, cy = p
                    cross = (bx - ax1) * (cy - ay1) - (by - ay1) * (cx - ax1)
                    seg = (abs(bx - ax1) + abs(by - ay1)) * (abs(cx - bx) + abs(cy - by))
                    if seg > 1e-12 and abs(cross) <= 1e-9 * seg:
                        simp[-1] = p
                        continue
                simp.append(p)
            return simp

        loops = []
        for comp, (signed, pts_out) in best.items():
            if signed < 0:
                pts_out = list(reversed(pts_out))
            simp = _simplify(pts_out)
            if len(simp) < 3:
                continue
            if len(simp) > max_points:
                step = max(1, len(simp) // max_points)
                simp = simp[::step]
            loops.append({"points": [[round(x, 3), round(y, 3)] for x, y in simp],
                          "n": len(simp), "closed": True})
        for ring in closed_rings:
            simp = [[round(x, 3), round(y, 3)] for x, y in ring]
            if len(simp) >= 3:
                loops.append({"points": simp, "n": len(simp), "closed": True})
        out = {"view": {"direction": [round(x, 6) for x in nv],
                        "u": [round(x, 6) for x in u],
                        "v": [round(x, 6) for x in v]},
               "loops": loops,
               "area": round(self.k_loops_area(loops), 4) if loops else 0.0,
               "bbox": self.k_loops_bbox(loops) if loops else None}
        return out

    def k_projection_area(self, shape, direction=(0, 0, 1)):
        """沿 direction 的正投影面积（阴影面积）：取 k_silhouette_view 外轮廓的净面积。

        与 section_outline 的截面面积不是一回事；用于和视图轮廓互相校核。
        """
        return self.k_silhouette_view(shape, direction)["area"]

    def k_measure_gap(self, shape, other):
        """两实体最小间隙：BRepExtrema + 布尔交判重叠。

        返回 {"min_distance", "from":[x,y,z], "to":[x,y,z], "overlaps": bool}。
        overlaps 仅在距离≈0 时进一步用布尔交 + 体积判定（贴合 vs 真穿模）。
        """
        if shape is None or other is None or self._is_empty(shape) or self._is_empty(other):
            raise KernelError("PARAM_INVALID", "measure_gap needs two non-empty shapes")
        dist = BRepExtrema_DistShapeShape(shape, other)
        dist.Perform()
        if not dist.IsDone():
            raise KernelError("GEOM_FAILED", "measure_gap: distance computation failed")
        value = float(dist.Value())
        p1 = dist.PointOnShape1(1)
        p2 = dist.PointOnShape2(1)
        overlaps = False
        if value <= 1e-7:
            try:
                common = BRepAlgoAPI_Common(BRepBuilderAPI_Copy(shape, True).Shape(),
                                            BRepBuilderAPI_Copy(other, True).Shape())
                common.Build()
                if common.IsDone() and not self._is_empty(common.Shape()):
                    props = GProp_GProps()
                    BRepGProp.VolumeProperties_s(common.Shape(), props)
                    overlaps = float(props.Mass()) > 1e-9
            except Exception:
                overlaps = False
        return {"min_distance": round(value, 6),
                "from": [round(p1.X(), 6), round(p1.Y(), 6), round(p1.Z(), 6)],
                "to": [round(p2.X(), 6), round(p2.Y(), 6), round(p2.Z(), 6)],
                "overlaps": overlaps}

    # ------------------------------------------------------------ 装配定位：fit / OBB / 截面净面积（Qoder，2026-12-02）
    def k_fit_transform(self, handle, target_point, target_dir, flip=False):
        """把面/边的姿态刚体对齐到目标，返回可序列化变换（只计算，不改 shape）。

        handle       Face / Edge 句柄；给实体或壳则自动取其中面积最大的面（"拿最大的面贴上去"）
        target_point 对齐后锚点要落到的世界坐标 [x,y,z]
        target_dir   锚点法向（边为切向）对齐后的指向 [x,y,z]，内部归一化
        flip         True → 源法向先取反再对齐（同名面贴合、零件落到平面另一侧）
        返回 {"origin", "axis", "angle_deg", "translation", "matrix",
              "anchor", "source_dir", "kind", "face_area"}（边为 "edge_length" 时另给）；
        作用方式 p' = matrix·p + translation，等价于绕 origin、沿 axis 转 angle_deg。
        旋转取"最小扭转"（轴 = source_dir × target_dir），不引入额外面内自转；
        已同向时退化为纯平移：axis=[0,0,1]、angle_deg=0、origin=anchor。
        """
        tp = [float(v) for v in target_point]
        if len(tp) != 3:
            raise KernelError("PARAM_INVALID", "fit_transform target_point must be [x,y,z]")
        tn = self._basis(target_dir)[0]

        def _n3(a):
            ln = math.sqrt(sum(v * v for v in a))
            if ln < 1e-12:
                return None
            return [a[0] / ln, a[1] / ln, a[2] / ln]

        def _rot(axis, ang):
            x, y, z = axis
            c, s = math.cos(ang), math.sin(ang)
            t = 1.0 - c
            return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                    [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                    [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]

        def _solve3(A, b):
            m = [list(A[i]) + [b[i]] for i in range(3)]
            for col in range(3):
                piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
                if abs(m[piv][col]) < 1e-12:
                    return None
                m[col], m[piv] = m[piv], m[col]
                pv = m[col][col]
                m[col] = [v / pv for v in m[col]]
                for r in range(3):
                    if r != col and abs(m[r][col]) > 0:
                        f = m[r][col]
                        m[r] = [m[r][k] - f * m[col][k] for k in range(4)]
            return [m[i][3] for i in range(3)]

        faces = [TopoDS.Face(s) for s in self._shapes_of(handle, TopAbs_FACE)]
        edges = [] if faces else [TopoDS.Edge(s) for s in self._shapes_of(handle, TopAbs_EDGE)]
        anchor, src, kind, extra = None, None, None, {}
        if faces:
            kind = "face"
            best, best_a = None, -1.0
            for f in faces:
                sp = GProp_GProps()
                try:
                    BRepGProp.SurfaceProperties_s(f, sp)
                except Exception:
                    continue
                a = abs(float(sp.Mass()))
                if a > best_a:
                    best, best_a = f, a
            if best is None:
                raise KernelError("GEOM_FAILED", "fit_transform: no measurable face")
            sp = GProp_GProps()
            BRepGProp.SurfaceProperties_s(best, sp)
            c = sp.CentreOfMass()
            anchor = (c.X(), c.Y(), c.Z())
            extra["face_area"] = round(abs(float(sp.Mass())), 6)
            nrm = None
            try:
                ad = BRepAdaptor_Surface(best, True)
                if ad.GetType() == GeomAbs_Plane:
                    dd = ad.Plane().Axis().Direction()
                    nrm = (dd.X(), dd.Y(), dd.Z())
                else:
                    from OCP.ShapeAnalysis import ShapeAnalysis_Surface
                    from OCP.BRepLProp import BRepLProp_SLProps
                    uv = ShapeAnalysis_Surface(BRep_Tool.Surface_s(best)).ValueOfUV(c, 1e-6)
                    pr = BRepLProp_SLProps(ad, uv.X(), uv.Y(), 1, 1e-6)
                    if pr.IsNormalDefined():
                        dd = pr.Normal()
                        nrm = (dd.X(), dd.Y(), dd.Z())
            except Exception:
                nrm = None
            if nrm is None:
                raise KernelError("GEOM_FAILED", "fit_transform: face normal undefined")
            if best.Orientation() == TopAbs_REVERSED:      # 与 _face_item 同口径：外法向
                nrm = (-nrm[0], -nrm[1], -nrm[2])
            src = _n3(nrm)
        elif edges:
            kind = "edge"
            best, best_l = None, -1.0
            for e in edges:
                lp = GProp_GProps()
                try:
                    BRepGProp.LinearProperties_s(e, lp)
                except Exception:
                    continue
                ln = abs(float(lp.Mass()))
                if ln > best_l:
                    best, best_l = e, ln
            if best is None or best_l < 1e-9:
                raise KernelError("GEOM_FAILED", "fit_transform: no measurable edge")
            pts = self._sample_wire(BRepBuilderAPI_MakeWire(best).Wire(),
                                    max(1e-5, best_l * 1e-3))
            if len(pts) < 2:
                raise KernelError("GEOM_FAILED", "fit_transform: edge sampling failed")
            lp = GProp_GProps()
            BRepGProp.LinearProperties_s(best, lp)
            c = lp.CentreOfMass()
            cen = (c.X(), c.Y(), c.Z())
            ai = min(range(len(pts)),
                     key=lambda i: (pts[i][0] - cen[0]) ** 2 + (pts[i][1] - cen[1]) ** 2
                     + (pts[i][2] - cen[2]) ** 2)
            bj = None
            for off in (1, -1, 2, -2, 4, -4, 8, -8):
                j = ai + off
                if 0 <= j < len(pts) and math.dist(pts[j], pts[ai]) > best_l * 0.02:
                    bj = j
                    break
            if bj is None:
                bj = (len(pts) - 1) if ai == 0 else 0
            anchor = pts[ai]
            src = _n3([pts[bj][0] - pts[ai][0], pts[bj][1] - pts[ai][1], pts[bj][2] - pts[ai][2]])
            extra["edge_length"] = round(best_l, 6)
        if src is None:
            raise KernelError("PARAM_INVALID",
                              "fit_transform needs a face/edge handle (or a shape with faces)")
        if flip:
            src = [-v for v in src]

        cr = [src[1] * tn[2] - src[2] * tn[1],
              src[2] * tn[0] - src[0] * tn[2],
              src[0] * tn[1] - src[1] * tn[0]]
        scn = math.sqrt(sum(v * v for v in cr))
        dot = max(-1.0, min(1.0, sum(src[i] * tn[i] for i in range(3))))
        if scn < 1e-12:
            if dot > 0:
                axis, ang, mat = [0.0, 0.0, 1.0], 0.0, [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
            else:
                axis = _n3(self._basis(src)[1])
                ang = math.pi
                mat = _rot(axis, ang)
        else:
            axis = [v / scn for v in cr]
            ang = math.atan2(scn, dot)
            mat = _rot(axis, ang)
        tt = [tp[i] - sum(mat[i][j] * anchor[j] for j in range(3)) for i in range(3)]
        if ang < 1e-9:
            origin = [round(v, 6) for v in anchor]
        else:
            A = [[(1.0 if i == j else 0.0) - mat[i][j] for j in range(3)] for i in range(3)]
            for i in range(3):
                A[i][i] += axis[i] * axis[i]
            sol = _solve3(A, tt)
            origin = [round(v, 6) for v in sol] if sol else [round(v, 6) for v in anchor]
        out = {
            "kind": kind,
            "anchor": [round(v, 6) for v in anchor],
            "source_dir": [round(v, 6) for v in src],
            "origin": origin,
            "axis": [round(v, 6) for v in axis],
            "angle_deg": round(math.degrees(ang), 6),
            "translation": [round(v, 6) for v in tt],
            "matrix": [[round(mat[i][j], 9) for j in range(3)] for i in range(3)],
            "target_point": [round(v, 6) for v in tp],
            "target_dir": [round(v, 6) for v in tn],
        }
        out.update(extra)
        return out

    def k_bbox_obb(self, shape, max_points=3000, passes=3):
        """有向包围盒：惯性主轴起算，再在三个坐标平面跑卡钳取最小体积正交框。

        返回 {"center", "axes":[ex,ey,ez], "extents":[dx,dy,dz], "volume_of_obb",
              "volume_of_aabb", "aabb":[minx,miny,minz,maxx,maxy,maxz],
              "degenerate", "method", "n_points"}。
        extents 为全长；axes 正交右手系；center 为该框中心（不是质心）。
        点集 = 顶点 + 非直线边按 diag*2e-4 挠度采样（球/圆柱不会退化成两点）；
        超过 max_points 时等距抽稀，曲面精度随之下降。
        degenerate=True 表示主惯性矩有两者近似相等（对称件），此时初始系无偏好，
        仍会用卡钳收紧；点集本身退化（无法定框）或曲面采样漏掉最外侧（球只剩一条缝边弧，
        某一维厚度为 0）时自动退 AABB（method="aabb"）。
        """
        mb = self.measure(shape)["bbox"]
        diag = math.sqrt(sum((mb[i + 3] - mb[i]) ** 2 for i in range(3))) or 1.0
        aabb_vol = 1.0
        for i in range(3):
            aabb_vol *= max(0.0, mb[i + 3] - mb[i])

        pts, seen = [], set()

        def _add(p):
            if hasattr(p, "X"):
                t = (round(float(p.X()), 6), round(float(p.Y()), 6), round(float(p.Z()), 6))
            else:
                t = (round(float(p[0]), 6), round(float(p[1]), 6), round(float(p[2]), 6))
            if t not in seen:
                seen.add(t)
                pts.append(t)

        ex = TopExp_Explorer(shape, TopAbs_VERTEX)
        while ex.More():
            try:
                _add(BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current())))
            except Exception:
                pass
            ex.Next()
        try:
            el = self.k_unique_edges(self._shapes_of(shape, TopAbs_EDGE))
        except Exception:
            el = []
        defl = max(1e-5, diag * 2e-4)
        for e in el:
            try:
                if BRepAdaptor_Curve(TopoDS.Edge(e)).GetType() == GeomAbs_Line:
                    continue
                for p in self._sample_wire(BRepBuilderAPI_MakeWire(TopoDS.Edge(e)).Wire(), defl):
                    _add(p)
            except Exception:
                continue
        if len(pts) > int(max_points):
            stp = int(math.ceil(len(pts) / float(max_points)))
            pts = pts[::stp]

        def _nrm(a):
            ln = math.sqrt(sum(v * v for v in a))
            return [a[0] / ln, a[1] / ln, a[2] / ln] if ln > 1e-12 else None

        def _crs(a, b):
            return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                    a[0] * b[1] - a[1] * b[0]]

        def _handed(a0, a1, a2):
            e0 = _nrm(a0)
            if not e0:
                return None
            d = sum(e0[i] * a1[i] for i in range(3))
            e1 = _nrm([a1[i] - e0[i] * d for i in range(3)])
            if not e1:
                e1 = _nrm(self._basis(e0)[1])
            if sum(_crs(e0, e1)[i] * a2[i] for i in range(3)) < 0:
                e1 = [-v for v in e1]
            return [e0, e1, _crs(e0, e1)]

        def _ext(fr):
            lo = [float("inf")] * 3
            hi = [float("-inf")] * 3
            for p in pts:
                for i in range(3):
                    d = sum(fr[i][j] * p[j] for j in range(3))
                    if d < lo[i]:
                        lo[i] = d
                    if d > hi[i]:
                        hi[i] = d
            ex_ = [hi[i] - lo[i] for i in range(3)]
            cen = [0.0, 0.0, 0.0]
            for i in range(3):
                mid = 0.5 * (lo[i] + hi[i])
                for j in range(3):
                    cen[j] += mid * fr[i][j]
            return ex_[0] * ex_[1] * ex_[2], cen, ex_

        def _min_rect(P):
            S = sorted(set((round(a, 6), round(b, 6)) for a, b in P))
            if len(S) < 3:
                return None

            def _half(seq):
                H = []
                for q in seq:
                    while len(H) >= 2 and ((H[-1][0] - H[-2][0]) * (q[1] - H[-2][1])
                                           - (H[-1][1] - H[-2][1]) * (q[0] - H[-2][0])) <= 0:
                        H.pop()
                    H.append(q)
                return H

            H = _half(S)[:-1] + _half(list(reversed(S)))[:-1]
            if len(H) < 3:
                H = S
            if len(H) > 240:
                H = H[::int(math.ceil(len(H) / 240.0))]
            best = None
            n = len(H)
            for i in range(n):
                a, b = H[i], H[(i + 1) % n]
                ux, uy = b[0] - a[0], b[1] - a[1]
                ln = math.hypot(ux, uy)
                if ln < 1e-9:
                    continue
                ux, uy = ux / ln, uy / ln
                vx, vy = -uy, ux
                mun = mvn = float("inf")
                mux = mvx = float("-inf")
                for (px, py) in H:
                    du = px * ux + py * uy
                    dv = px * vx + py * vy
                    mun = min(mun, du); mux = max(mux, du)
                    mvn = min(mvn, dv); mvx = max(mvx, dv)
                ar = (mux - mun) * (mvx - mvn)
                if best is None or ar < best[0] - 1e-12:
                    best = (ar, (mun, mux, mvn, mvx), (ux, uy, vx, vy))
            return best

        frame, degenerate, method = None, False, "principal"
        base = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
        try:
            iv = self.inertia(shape)
            mom = [abs(float(v)) for v in iv["principal_moments"]]
            mx = max(mom) if mom else 0.0
            if mx > 1e-12:
                degenerate = any(abs(mom[a] - mom[b]) <= mx * 1e-6
                                 for a, b in ((0, 1), (1, 2), (0, 2)))
                frame = _handed(iv["principal_axes"][0], iv["principal_axes"][1],
                               iv["principal_axes"][2])
            else:
                degenerate = True
        except Exception:
            degenerate = True
        if frame is None:
            frame, method = base, "aabb"
        if len(pts) < 3:
            frame, method = base, "aabb"
        vol, cen, ext = _ext(frame)
        for _ in range(max(1, int(passes))):
            improved = False
            for pair in ((0, 1), (0, 2), (1, 2)):
                i, j = pair
                k = ({0, 1, 2} - {i, j}).pop()
                r = _min_rect([(sum(frame[i][t] * p[t] for t in range(3)),
                                 sum(frame[j][t] * p[t] for t in range(3))) for p in pts])
                if not r:
                    continue
                if r[0] >= ext[i] * ext[j] * (1.0 - 1e-6):
                    continue
                _, _, (ux, uy, vx, vy) = r
                ei = [ux * frame[i][t] + uy * frame[j][t] for t in range(3)]
                ej = [vx * frame[i][t] + vy * frame[j][t] for t in range(3)]
                cand = [list(ei) if a == i else (list(ej) if a == j else list(frame[a]))
                        for a in range(3)]
                nf = _handed(cand[0], cand[1], cand[2])
                if not nf:
                    continue
                v2, c2, x2 = _ext(nf)
                if v2 < vol * (1.0 - 1e-6):
                    frame, vol, cen, ext = nf, v2, c2, x2
                    method = "calipers"
                    improved = True
            if not improved:
                break
        # 采样点可能漏掉曲面最外侧（球只有缝边一条弧）→ 实体不该有一维厚度为 0，退 AABB
        try:
            has_volume = abs(float(self.measure(shape)["volume"])) > diag ** 3 * 1e-9
        except Exception:
            has_volume = False
        if has_volume and min(ext) <= diag * 1e-6:
            frame = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
            ext = [max(0.0, mb[i + 3] - mb[i]) for i in range(3)]
            cen = [0.5 * (mb[i + 3] + mb[i]) for i in range(3)]
            vol = ext[0] * ext[1] * ext[2]
            method, degenerate = "aabb", True
        return {
            "center": [round(v, 4) for v in cen],
            "axes": [[round(c, 6) for c in ax] for ax in frame],
            "extents": [round(v, 4) for v in ext],
            "volume_of_obb": round(vol, 4),
            "volume_of_aabb": round(aabb_vol, 4),
            "aabb": [round(v, 4) for v in mb],
            "degenerate": bool(degenerate),
            "method": method,
            "n_points": len(pts),
        }

    def k_section_curve_area(self, shape, plane_point=(0, 0, 0), plane_normal=(0, 0, 1),
                            method="boolean", detail=False):
        """截平面处"轮廓净面积"（不是剖切体积）：两条独立算法，互为第二判据。

        method="boolean"（默认）：半空间盒与实体求交，取落在截平面上的盖子面面积之和。
            孔/岛由面的内环天然扣加，完全不做嵌套判断 → 带孔件最可信。
        method="trace"：BRepAlgoAPI_Section 取截交线 → 连成 wire → 每环用建面取精确面积，
            再用沿平面的最左点内推法算嵌套深度（偶加奇减）；与 silhouette_view 同源思路，
            与 section_outline 的 net_area 实现不同，可用来抓它少扣内环的情况。
        返回 float（detail=True 时返回 dict：area/method/n_loops/outer/holes/open/loose）。
        截平面不切材料 → 0.0；实体恰好贴在平面上（半空间取 -nv 一侧）也记 0.0。
        """
        nv, u, v = self._basis(plane_normal)
        pp = [float(x) for x in plane_point]
        if len(pp) != 3:
            raise KernelError("PARAM_INVALID", "section_curve_area plane_point must be [x,y,z]")
        mb = self.measure(shape)["bbox"]
        diag = math.sqrt(sum((mb[i + 3] - mb[i]) ** 2 for i in range(3))) or 1.0
        big = diag * 3.0 + 20.0
        eps = max(1e-6, diag * 1e-6)

        def _dot(p, a):
            return sum(p[t] * a[t] for t in range(3))

        def _to2d(p):
            q = [p[t] - pp[t] for t in range(3)]
            return (_dot(q, u), _dot(q, v))

        way = str(method or "boolean").strip().lower()
        outer = holes = 0.0
        n_loops = open_n = 0
        area = 0.0
        if way in ("boolean", "bool", "cap", "cut"):
            blk = self.box([-big / 2.0, -big / 2.0, -big], big, big, big)
            cz = [0.0, 0.0, 1.0]
            cr = [cz[1] * nv[2] - cz[2] * nv[1], cz[2] * nv[0] - cz[0] * nv[2],
                  cz[0] * nv[1] - cz[1] * nv[0]]
            scn = math.sqrt(sum(x * x for x in cr))
            dt = max(-1.0, min(1.0, sum(cz[i] * nv[i] for i in range(3))))
            if scn > 1e-12:
                blk = self.transform(blk, rotate={"axis_point": [0, 0, 0],
                                                  "axis_dir": [x / scn for x in cr],
                                                  "angle_deg": math.degrees(math.atan2(scn, dt))})
            elif dt < 0:
                blk = self.transform(blk, rotate={"axis_point": [0, 0, 0],
                                                  "axis_dir": [1.0, 0.0, 0.0], "angle_deg": 180.0})
            blk = self.transform(blk, translate=pp)
            try:
                cm = BRepAlgoAPI_Common(BRepBuilderAPI_Copy(shape, True).Shape(),
                                            BRepBuilderAPI_Copy(blk, True).Shape())
                cm.Build()
                shp = cm.Shape() if cm.IsDone() else None
            except Exception:
                shp = None
            if shp is not None and not self._is_empty(shp):
                for f in self._shapes_of(shp, TopAbs_FACE):
                    face = TopoDS.Face(f)
                    sp = GProp_GProps()
                    try:
                        BRepGProp.SurfaceProperties_s(face, sp)
                    except Exception:
                        continue
                    c = sp.CentreOfMass()
                    if abs(_dot((c.X() - pp[0], c.Y() - pp[1], c.Z() - pp[2]), nv)) > max(eps, 1e-4):
                        continue
                    try:
                        ad = BRepAdaptor_Surface(face, True)
                        if ad.GetType() != GeomAbs_Plane:
                            continue
                        dd = ad.Plane().Axis().Direction()
                        if abs(abs(dd.X() * nv[0] + dd.Y() * nv[1] + dd.Z() * nv[2]) - 1.0) > 1e-4:
                            continue
                    except Exception:
                        continue
                    area += abs(float(sp.Mass()))
                    outer += abs(float(sp.Mass()))
            n_loops = 1 if area > 0 else 0
        elif way in ("trace", "loop", "section"):
            pface = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(*pp), gp_Dir(*nv)),
                                           -big, big, -big, big).Face()
            sec = BRepAlgoAPI_Section(shape, pface)
            sec.Build()
            shp = sec.Shape() if sec.IsDone() else None
            loops = []
            # 截交线是纯边的组合（没有面），不能用 _is_empty（它按 face 判空）
            if shp is not None and not shp.IsNull() and TopExp_Explorer(shp, TopAbs_EDGE).More():
                seq = HSequence_TopoDS_Shape()
                exe = TopExp_Explorer(shp, TopAbs_EDGE)
                while exe.More():
                    seq.Append(exe.Current())
                    exe.Next()
                wires = ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(
                    seq, min(1e-3, max(1e-6, diag * 1e-6)), False)
                for wi in range(1, wires.Length() + 1):
                    wire = TopoDS.Wire(wires.Value(wi))
                    pts = self._sample_wire(wire, max(1e-4, diag * 1e-5))
                    if len(pts) < 4:
                        open_n += 1
                        continue
                    poly = [_to2d(p) for p in pts]
                    closed = math.dist(poly[0], poly[-1]) < max(1e-6, diag * 1e-6)
                    if not closed:
                        open_n += 1
                    s = 0.0
                    for t in range(len(poly) - 1):
                        s += poly[t][0] * poly[t + 1][1] - poly[t + 1][0] * poly[t][1]
                    shoelace = abs(s) * 0.5
                    a_ex = self._exact_loop_area(wire)
                    ar = a_ex if a_ex else shoelace
                    if ar <= 1e-12 or not closed:
                        continue
                    loops.append({"pts": poly[:-1] if closed else poly, "area": ar,
                                  "exact": bool(a_ex)})
            for idx, lp in enumerate(loops):
                poly = lp["pts"]
                n = len(poly)
                li = min(range(n), key=lambda t: (poly[t][0], poly[t][1]))
                pv, nx = poly[li - 1], poly[(li + 1) % n]

                def _un(a, b):
                    ln = math.hypot(b[0] - a[0], b[1] - a[1])
                    return ((b[0] - a[0]) / ln, (b[1] - a[1]) / ln) if ln > 1e-12 else (0.0, 0.0)

                a1 = _un(pv, poly[li])
                a2 = _un(poly[li], nx)
                bx, by = a1[0] + a2[0], a1[1] + a2[1]
                bl = math.hypot(bx, by) or 1.0
                signed = 0.0
                for t in range(n):
                    x1, y1 = poly[t]
                    x2, y2 = poly[(t + 1) % n]
                    signed += x1 * y2 - x2 * y1
                step = 0.001 * max(diag, 1e-3)
                sgn = 1.0 if signed > 0 else -1.0
                probe = (poly[li][0] + sgn * bx / bl * step, poly[li][1] + sgn * by / bl * step)
                d = 0
                for jdp, other in enumerate(loops):
                    if jdp != idx and self._inside2(probe, other["pts"]):
                        d += 1
                if d % 2 == 0:
                    outer += lp["area"]
                else:
                    holes += lp["area"]
                n_loops += 1
            area = outer - holes
        else:
            raise KernelError("PARAM_INVALID",
                              "section_curve_area method must be boolean|trace, got %s" % method)
        area = max(0.0, area)
        if not detail:
            return round(area, 6)
        return {"area": round(area, 6), "method": way, "n_loops": n_loops,
                "outer": round(outer, 6), "holes": round(holes, 6), "open": open_n,
                "plane_point": [round(x, 6) for x in pp],
                "plane_normal": [round(x, 6) for x in nv]}

    # ------------------------------------------------------------ 装配搬运 / 倒圆体检 / 壁厚（Qoder，2026-12-02）
    def k_apply_transform(self, shape, tf, copy=True):
        """把 k_fit_transform 返回的 dict 真的作用到 shape 上（入参不动，返回新 shape）。

        tf 需要 {"matrix": 3x3, "translation": [x,y,z]}，即 p' = matrix·p + translation；
        k_fit_transform 的整个返回 dict 直接丢进来就行（多余字段忽略）。
        故意不支持只给 origin/axis/angle_deg：那套语义是"绕轴转后平移"，与 matrix 的仿射合成
        不一致容易踩坑，kernel.transform 已经管这个场景。
        copy=True（默认）：BRepBuilderAPI_Transform 走拷贝，原 shape 的拓扑与句柄不受影响。
        非有限数 / 矩阵尺寸不对 / 缺 matrix → PARAM_INVALID；结果空或非法 B-rep → GEOM_FAILED。
        """
        if not isinstance(tf, dict):
            raise KernelError("PARAM_INVALID",
                              "apply_transform needs the dict from k_fit_transform")
        mat, trv = tf.get("matrix"), tf.get("translation")

        def _fin(v):
            return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))

        if trv is None:
            trv = [0.0, 0.0, 0.0]
        try:
            trv = [float(v) for v in trv]
        except Exception:
            raise KernelError("PARAM_INVALID", "apply_transform translation must be [x,y,z]")
        if len(trv) != 3 or not all(_fin(v) for v in trv):
            raise KernelError("PARAM_INVALID", "apply_transform translation must be 3 finite numbers")
        if mat is None:
            raise KernelError("PARAM_INVALID",
                              "apply_transform needs matrix+translation（k_fit_transform 的返回里就有）；"
                              "只想按轴/角旋转请用 kernel.transform(rotate={'axis_point','axis_dir','angle_deg'})")
        try:
            mat = [[float(mat[i][j]) for j in range(3)] for i in range(3)]
        except Exception:
            raise KernelError("PARAM_INVALID", "apply_transform matrix must be 3x3")
        if not all(_fin(v) for row in mat for v in row):
            raise KernelError("PARAM_INVALID", "apply_transform matrix has non-finite values")
        gt = gp_Trsf()
        gt.SetValues(mat[0][0], mat[0][1], mat[0][2], trv[0],
                     mat[1][0], mat[1][1], mat[1][2], trv[1],
                     mat[2][0], mat[2][1], mat[2][2], trv[2])
        out = BRepBuilderAPI_Transform(shape, gt, bool(copy)).Shape()
        return self._check(out, "apply_transform")

    def k_min_fillet_radius(self, shape, edges=None, r_max=None, steps=8, tol=1e-6):
        """逐条边二分"能倒上的最大半径"，给 edge_blend 提前定位是哪条边卡住。

        edges   None=全部边；[0,3,5]=topo() 的边序号（与 selector 同一套索引）；也可直接给句柄列表
        r_max   探测上限；默认 bbox 对角线/4。想探更大的半径请显式传（否则报的是"上限内可行"）
        steps   二分轮数（每条边最多 steps+1 次 fillet 尝试）——边多时这才是耗时来源
        返回 [{"edge_index", "length", "r_ok", "failed_reason", "tries"}]；
        r_ok=0 表示连最小探测半径都倒不上，failed_reason 是最后一次的错误码（成功则为 None）。
        注意：单边独立试探，不模拟"多条边一起倒"互相挤兑的失败——那种情况仍然会整体失败。
        """
        mb = self.measure(shape)["bbox"]
        diag = math.sqrt(sum((mb[i + 3] - mb[i]) ** 2 for i in range(3))) or 1.0
        items = [it for it in self.topo(shape).items if it.kind == "edge"]
        handle_by_idx = {i: it.handle for i, it in enumerate(items)}
        if edges is None:
            picks = [(i, h) for i, h in handle_by_idx.items()]
        else:
            el = edges if isinstance(edges, (list, tuple)) else [edges]
            picks = []
            for e in el:
                if isinstance(e, int) and not isinstance(e, bool) and e in handle_by_idx:
                    picks.append((e, handle_by_idx[e]))
                else:
                    ident = None
                    try:
                        ident = self.k_edge_ident(TopoDS.Edge(e))
                    except Exception:
                        pass
                    pos = None
                    if ident is not None:
                        for i, h in handle_by_idx.items():
                            try:
                                if self.k_edge_ident(TopoDS.Edge(h)) == ident:
                                    pos = i
                                    break
                            except Exception:
                                continue
                    picks.append((pos, e))
        hi_default = diag / 4.0
        out = []
        for pos, e in picks:
            length = None
            try:
                length = round(self.k_edge_length(TopoDS.Edge(e)), 4)
            except Exception:
                pass
            hi = float(r_max) if r_max else hi_default
            if hi <= 0:
                out.append({"edge_index": pos, "length": length, "r_ok": 0.0,
                            "failed_reason": "R_TOO_LARGE", "tries": 0})
                continue
            lo, tries, reason, ok_any = 0.0, 0, None, False

            def _fits(r):
                nonlocal tries, reason
                tries += 1
                try:
                    self.fillet(shape, [e], r)
                    reason = None
                    return True
                except KernelError as ex:
                    reason = getattr(ex, "code", None) or "GEOM_FAILED"
                    return False
                except Exception as ex:
                    reason = type(ex).__name__
                    return False

            if _fits(hi):
                r_ok = hi
                ok_any = True
            else:
                for _ in range(max(1, int(steps))):
                    mid = 0.5 * (lo + hi)
                    if mid <= tol:
                        break
                    if _fits(mid):
                        lo = mid
                        ok_any = True
                    else:
                        hi = mid
                    if hi - lo <= max(tol, hi * 1e-3):
                        break
                r_ok = lo
            out.append({"edge_index": pos, "length": length,
                        "r_ok": round(r_ok, 6) if ok_any else 0.0,
                        "failed_reason": None if ok_any else (reason or "R_TOO_LARGE"),
                        "tries": tries})
        return out

    def k_wall_thickness(self, shape, samples=200, max_depth=None, bins=10):
        """壁厚粗估：按面积加权在面上撒点，沿内法向打射线，量到对侧面的距离。

        samples    总射线预算（按面面积分配到各面；小面可能分不到），上限 K_MAX_WALL_RAYS=4000，
                   超限自动截断并在返回里给 truncated=True / requested_samples
        max_depth  射线最远距离，默认 bbox 对角线；超过即记 miss
        bins       直方图桶数
        返回 {"min","mean","median","p10","histogram":[[lo,hi,count],...],
              "n_rays","n_miss","max_depth","samples","requested_samples","max_samples","truncated"}；
        无命中时统计字段为 None。
        撒点方式：面参数域上的确定性准随机序列（黄金比），落在面外的用 BRepClass 剔除并补撒；
        因此凹角/相邻壁可能被"斜穿"量到更远的距离，这是射线法的固有噪声，只作体检不作判废。
        """
        from OCP.gp import gp_Lin, gp_Pnt2d
        from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
        from OCP.BRepClass import BRepClass_FaceClassifier
        from OCP.BRepLProp import BRepLProp_SLProps
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "wall_thickness needs a non-empty shape")
        mb = self.measure(shape)["bbox"]
        diag = math.sqrt(sum((mb[i + 3] - mb[i]) ** 2 for i in range(3))) or 1.0
        depth = float(max_depth) if max_depth else diag
        eps = max(1e-6, diag * 1e-6)
        req_total = max(1, int(samples))
        # 硬上限（DSH #49-3）：再多只是给噪声采样、且拖慢交互查询；截断后如实标出来
        n_total = min(req_total, self.K_MAX_WALL_RAYS)
        truncated = req_total > n_total

        faces, areas = [], []
        for f in self._shapes_of(shape, TopAbs_FACE):
            face = TopoDS.Face(f)
            sp = GProp_GProps()
            try:
                BRepGProp.SurfaceProperties_s(face, sp)
            except Exception:
                continue
            a = abs(float(sp.Mass()))
            if a > 1e-9:
                faces.append(face)
                areas.append(a)
        if not faces:
            raise KernelError("PARAM_INVALID", "wall_thickness: shape has no measurable face")
        atot = sum(areas)
        # 最大余数法按面积分配射线预算
        quota = []
        for a in areas:
            q = n_total * a / atot
            quota.append([int(q), q - int(q)])
        used = sum(q[0] for q in quota)
        for i in sorted(range(len(quota)), key=lambda j: -quota[j][1])[:max(0, n_total - used)]:
            quota[i][0] += 1

        it = IntCurvesFace_ShapeIntersector()
        it.Load(shape, eps)
        clf = BRepClass_FaceClassifier()
        vals, miss = [], 0
        g1, g2 = 0.6180339887498949, 0.7548776662466927

        def _frac(x):
            return x - math.floor(x)

        for fi, face in enumerate(faces):
            n_i = quota[fi][0]
            if n_i <= 0:
                continue
            try:
                ad = BRepAdaptor_Surface(face, True)
                u1, u2 = ad.FirstUParameter(), ad.LastUParameter()
                v1, v2 = ad.FirstVParameter(), ad.LastVParameter()
            except Exception:
                miss += n_i
                continue
            planar = ad.GetType() == GeomAbs_Plane
            rev = face.Orientation() == TopAbs_REVERSED
            got = 0
            for t in range(n_i * 6):
                if got >= n_i:
                    break
                uu = u1 + (u2 - u1) * _frac(0.5 + (t + fi + 1) * g1)
                vv = v1 + (v2 - v1) * _frac(0.25 + (t + fi + 1) * g2)
                try:
                    clf.Perform(face, gp_Pnt2d(uu, vv), eps)
                    if str(clf.State()).endswith("TopAbs_OUT"):
                        continue
                    p = ad.Value(uu, vv)
                    if planar:
                        dd = ad.Plane().Axis().Direction()
                        n = (dd.X(), dd.Y(), dd.Z())
                    else:
                        pr = BRepLProp_SLProps(ad, uu, vv, 1, eps)
                        if not pr.IsNormalDefined():
                            continue
                        nn = pr.Normal()
                        n = (nn.X(), nn.Y(), nn.Z())
                except Exception:
                    continue
                if rev:
                    n = [-v for v in n]
                d = gp_Dir(-n[0], -n[1], -n[2])
                try:
                    it.PerformNearest(gp_Lin(p, d), eps, depth)
                    if it.NbPnt() < 1:
                        miss += 1
                        got += 1
                        continue
                    w = float(it.WParameter(1))
                except Exception:
                    miss += 1
                    got += 1
                    continue
                got += 1
                if w > eps:
                    vals.append(w)
                else:
                    miss += 1
        out = {"min": None, "mean": None, "median": None, "p10": None,
               "histogram": [], "n_rays": len(vals), "n_miss": miss,
               "max_depth": round(depth, 6), "samples": n_total,
               "requested_samples": req_total, "max_samples": self.K_MAX_WALL_RAYS,
               "truncated": truncated}
        if vals:
            srt = sorted(vals)
            n = len(srt)
            mean = sum(srt) / n
            med = srt[n // 2] if n % 2 else 0.5 * (srt[n // 2 - 1] + srt[n // 2])
            p10 = srt[min(n - 1, int(0.10 * (n - 1) + 0.5))]
            lo, hi = srt[0], srt[-1]
            nb = max(1, int(bins))
            wdt = (hi - lo) / nb if hi > lo + 1e-12 else max(hi, 1e-6)
            hist = [0] * nb
            for v in srt:
                b = 0 if hi <= lo else min(nb - 1, int((v - lo) / wdt))
                hist[b] += 1
            out["min"] = round(lo, 4)
            out["mean"] = round(mean, 4)
            out["median"] = round(med, 4)
            out["p10"] = round(p10, 4)
            out["histogram"] = [[round(lo + i * wdt, 4), round(lo + (i + 1) * wdt, 4), hist[i]]
                                for i in range(nb) if hist[i]]
        return out

    # ------------------------------------------------------------ 批量倒圆降级 / 落位预检（Qoder，2026-12-02）
    K_MAX_WALL_RAYS = 4000          # k_wall_thickness 的射线硬上限（DSH #49-3）
    K_MAX_FILLET_CANDIDATES = 8     # k_fillet_radius_hint 最多试几档半径（每档都是一次真 Build）

    def k_fillet_radius_hint(self, shape, edges, want, r_max=None, steps=8):
        """批量倒圆：先整组按 want 试一次；失败才逐边求上限，给出"降到多少 / 丢掉哪几条"的方案。

        返回 [{"edge_index","length","r_want","r_ok","r_ok_measured","action","r_suggested","plan"}, ...]
        action   ok     整组按 want 就能过（快路径，r_ok=want 只表示"≥want 可行"，r_ok_measured=False）
               reduce  整组一起降到 r_suggested 能过（被选中的边）
               drop    降级那组也容不下它（r_suggested = 它单独能上的最大值，0=完全倒不上）
        plan     "ok" | "degraded" | "none"（none = 连子集都试不出来，退回逐边方案自己拆着做）
        代价：成功路径只有 1 次 fillet；失败路径 = 逐边二分（~100ms/边）+ 整组二分（≤steps 次批量
        Build）+ ≤K_MAX_FILLET_CANDIDATES 次方案试探。边很多时请先用 selector 缩小范围。
        单边上限（k_min_fillet_radius）≠ 批量上限：多边一起倒会互相挤兑，所以这里必须真跑 Build 才算数。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "fillet_radius_hint needs a non-empty shape")
        try:
            w = float(want)
        except Exception:
            raise KernelError("PARAM_INVALID", "fillet_radius_hint: want 必须是数字")
        if not math.isfinite(w) or w <= 0.0:
            raise KernelError("PARAM_INVALID", "fillet_radius_hint: want 必须是正的有限数")
        mb = self.measure(shape)["bbox"]
        diag = math.sqrt(sum((mb[i + 3] - mb[i]) ** 2 for i in range(3))) or 1.0
        items = [it for it in self.topo(shape).items if it.kind == "edge"]
        handle_by_idx = {i: it.handle for i, it in enumerate(items)}
        if edges is None:
            picks = sorted(handle_by_idx.items())
        else:
            el = edges if isinstance(edges, (list, tuple)) else [edges]
            picks = []
            for e in el:
                if isinstance(e, int) and not isinstance(e, bool) and e in handle_by_idx:
                    picks.append((e, handle_by_idx[e]))
                    continue
                pos = None
                try:
                    ident = self.k_edge_ident(TopoDS.Edge(e))
                    for i, h in handle_by_idx.items():
                        try:
                            if self.k_edge_ident(TopoDS.Edge(h)) == ident:
                                pos = i
                                break
                        except Exception:
                            continue
                except Exception:
                    pos = None
                picks.append((pos, e))
        if not picks:
            raise KernelError("PARAM_INVALID", "fillet_radius_hint: 没有可试的边")
        rows_meta = []
        for pos, e in picks:
            ln = None
            try:
                ln = round(self.k_edge_length(TopoDS.Edge(e)), 4)
            except Exception:
                pass
            rows_meta.append([pos, ln])
        es = []
        for pos, e in picks:
            try:
                es.append(TopoDS.Edge(handle_by_idx[pos] if pos is not None else e))
            except Exception:
                es.append(None)
        idx_ok = [j for j, (p, _l) in enumerate(rows_meta) if p is not None and es[j] is not None]
        r_zero = [0.0] * len(picks)

        def _emit(r_ok, measured, plan, plan_r, kept):
            out = []
            for j, (pos, ln) in enumerate(rows_meta):
                if plan == "ok":
                    act, sug = "ok", w
                elif plan == "degraded" and j in kept:
                    act = "ok" if abs(plan_r - w) <= 1e-9 else "reduce"
                    sug = plan_r
                else:
                    act, sug = "drop", r_ok[j]
                out.append({"edge_index": pos, "length": ln, "r_want": round(w, 6),
                            "r_ok": round(max(0.0, r_ok[j]), 6), "r_ok_measured": measured,
                            "action": act, "r_suggested": round(float(sug), 6), "plan": plan})
            return out

        # 1) 快路径：整组按 want 一次成
        tried_at_want = False
        if len(idx_ok) == len(picks):
            tried_at_want = True
            try:
                self.fillet(shape, es, w)
                return _emit([w] * len(picks), False, "ok", w, set())
            except Exception:
                pass
        # 2) 逐边二分上限（只有失败路径才付这笔钱）
        r_ok = list(r_zero)
        if idx_ok:
            probe = self.k_min_fillet_radius(
                shape, [rows_meta[j][0] for j in idx_ok],
                r_max=(float(r_max) if r_max else max(w, diag / 4.0)), steps=steps)
            for j, row in zip(idx_ok, probe):
                try:
                    r_ok[j] = max(0.0, float(row.get("r_ok") or 0.0))
                except Exception:
                    r_ok[j] = 0.0
        # 2b) 整组一起能到多少：对 [0, want] 二分（每轮一次批量 Build，边多时这才是主要开销）
        r_all = None
        if tried_at_want:
            lo_a, hi_a = 0.0, w
            for _ in range(max(1, int(steps))):
                mid = 0.5 * (lo_a + hi_a)
                if mid <= 1e-6:
                    break
                try:
                    self.fillet(shape, es, mid)
                    lo_a = mid
                except Exception:
                    hi_a = mid
                if hi_a - lo_a <= max(1e-6, w * 1e-3):
                    break
            r_all = lo_a if lo_a > 0.0 else None
        # 3) 候选半径只取 ≤want 的档位（want 本身也试一次，用于"丢掉个别边保住 want"）
        cand = sorted(({round(w, 9)} | {round(v, 9) for v in r_ok}
                       | ({round(r_all, 9)} if r_all else set())), key=lambda v: -v)
        cand = [c for c in cand if 0.0 < c <= w + 1e-9] or [w]
        cap = max(1, int(self.K_MAX_FILLET_CANDIDATES))
        if len(cand) > cap:
            stride = len(cand) / float(cap)
            sel_i = sorted({min(len(cand) - 1, int(j * stride)) for j in range(cap)} | {len(cand) - 1})
            cand = [cand[i] for i in sel_i]
        plan_r, kept = None, set()
        for r in cand:
            sel = [j for j in idx_ok if r_ok[j] >= r - 1e-9]
            if not sel:
                continue
            if tried_at_want and abs(r - w) <= 1e-9 and len(sel) == len(picks):
                continue        # 第 1 步已经证明这组按 want 过不去
            try:
                self.fillet(shape, [es[j] for j in sel], r)
            except Exception:
                continue
            plan_r, kept = r, set(sel)
            break
        if plan_r is None:
            return _emit(r_ok, True, "none", w, set())
        return _emit(r_ok, True, "degraded", plan_r, kept)

    def k_place_preview(self, shape, tf, other=None, tolerance=1e-6):
        """落位预检：把 tf 应用到副本上看结果，入参实体不动（place 之前的"会不会撞"）。

        tf      k_fit_transform 的整个返回（或任何带 {matrix, translation} 的 dict）
        other   可选的第二件，给了就连干涉一起算
        返回 {"bbox","volume","center","source_bbox","moved",
              "interference_with_other": None 或
                  {"volume","min_distance","overlaps","contact","clearance","unbounded_other"}}
        贴面装配 min_distance=0 但不算撞，所以 overlaps 以公共体体积为准（>tolerance 才判穿模）；
        other 不是实体导致布尔交失败时 volume 给 None，此时退回用距离 + overlaps 判定。
        other 建议给实体：无界片体（MakeFace(gp_Pln) 这类）的 BRepExtrema 距离本来就不可信
        （k_measure_gap 的既有口径），这里只把它标成 unbounded_other=True 而不替你兜。
        """
        moved_shape = self.k_apply_transform(shape, tf, copy=True)
        mm = self.measure(moved_shape)
        om = self.measure(shape)
        tol = max(float(tolerance), 1e-9)
        bb = [round(float(v), 6) for v in mm["bbox"]]
        sb = [round(float(v), 6) for v in om["bbox"]]
        inter = None
        if other is not None:
            if self._is_empty(other):
                raise KernelError("PARAM_INVALID", "place_preview: other 是空形状")
            gap = self.k_measure_gap(moved_shape, other)
            ob = self.measure(other)["bbox"]
            # 无界片体（如 MakeFace(gp_Pln)）的 bbox 是 ±1e100，BRepExtrema 的距离口径不可信（既有行为）
            unbounded = any(abs(v) > 1e30 for v in ob)
            try:
                cm = BRepAlgoAPI_Common(BRepBuilderAPI_Copy(moved_shape, True).Shape(),
                                            BRepBuilderAPI_Copy(other, True).Shape())
                cm.Build()
                if cm.IsDone() and not self._is_empty(cm.Shape()):
                    props = GProp_GProps()
                    BRepGProp.VolumeProperties_s(cm.Shape(), props)
                    vol = round(float(props.Mass()), 9)
                else:
                    vol = 0.0
            except Exception:
                vol = None
            inter = {"volume": vol, "min_distance": gap["min_distance"],
                     "overlaps": (vol > tol) if vol is not None else bool(gap["overlaps"]),
                     "contact": gap["min_distance"] <= tol, "clearance": gap["min_distance"],
                     "unbounded_other": unbounded}
        return {"bbox": bb, "volume": round(float(mm["volume"]), 6),
                "center": [round(float(v), 6) for v in mm["center"]],
                "source_bbox": sb, "moved": max(abs(bb[i] - sb[i]) for i in range(6)) > tol,
                "interference_with_other": inter}

    # ------------------------------------------------------------ 螺纹咬合 / 逐面拔模 / 螺栓圆（Qoder，2026-12-02）
    K_THREAD_COARSE = {"2": 0.4, "2.5": 0.45, "3": 0.5, "3.5": 0.6, "4": 0.7, "5": 0.8,
                       "6": 1.0, "7": 1.0, "8": 1.25, "10": 1.5, "11": 1.5, "12": 1.75,
                       "14": 2.0, "16": 2.0, "18": 2.5, "20": 2.5, "22": 2.5, "24": 3.0,
                       "27": 3.0, "30": 3.5, "33": 3.5, "36": 4.0}
    K_TAP_DRILL = {"3": 2.5, "4": 3.3, "5": 4.2, "6": 5.0, "7": 6.0, "8": 6.8, "10": 8.5,
                   "11": 9.5, "12": 10.2, "14": 12.0, "16": 14.0, "18": 15.5, "20": 17.5,
                   "22": 19.5, "24": 21.0, "27": 24.0, "30": 26.5, "33": 29.5, "36": 32.0}
    K_THREAD_TAP_RELIEF = 0.75   # 盲孔底部不完整牙带，按螺距倍数扣（手用丝锥锥度长度量级）

    def _thread_spec(self, spec):
        """'M8' / 'M8x1.25' / 'm10 X 1.0' → (公称直径, 螺距)；缺省补 ISO 粗牙。"""
        s = str(spec or "").strip().upper().replace(" ", "")
        if not s.startswith("M") or len(s) < 2:
            raise KernelError("PARAM_INVALID",
                              "thread spec 要写成 M8 / M8x1.25（可选 %s）"
                              % ", ".join("M" + k for k in list(self.K_THREAD_COARSE)[:8]))
        body = s[1:]
        if "X" in body:
            dn, _, px = body.partition("X")
        else:
            dn, px = body, ""
        try:
            d = float(dn)
        except Exception:
            raise KernelError("PARAM_INVALID", "thread spec: 公称直径不是数字（%r）" % (spec,))
        if d <= 0:
            raise KernelError("PARAM_INVALID", "thread spec: 公称直径必须 > 0")
        key = ("%g" % d)
        if px:
            try:
                p = float(px)
            except Exception:
                raise KernelError("PARAM_INVALID", "thread spec: 螺距不是数字（%r）" % (spec,))
            if p <= 0:
                raise KernelError("PARAM_INVALID", "thread spec: 螺距必须 > 0")
        elif key in self.K_THREAD_COARSE:
            p = self.K_THREAD_COARSE[key]
        else:
            raise KernelError("PARAM_INVALID",
                              "thread spec: M%s 没给螺距且不在粗牙表里（可选 %s）"
                              % (key, ", ".join("M" + k for k in sorted(
                                  self.K_THREAD_COARSE, key=lambda x: float(x)))))
        return d, p, key

    def k_thread_engagement(self, shape, faces=None, spec="M8x1.25", min_ratio=1.5, tol=None):
        """拧入长度体检：把螺纹底孔的圆柱面折算成有效咬合长度并判深浅。

        faces      None = 在整件里自动找 bore≈tap_drill/minor 的圆柱面；也可给面序号或面句柄
        spec       "M8" / "M8x1.25"（缺省按 ISO 粗牙补螺距）
        min_ratio  engage_ratio 低于它算偏浅（默认 1.5 倍公称直径）
        tol        判定"孔就是这套螺纹"的半径容差，默认 max(0.35·P, 1e-4)
        返回 {"spec","nominal_diameter","pitch","minor_diameter","tap_drill","thread_len",
              "engage_ratio","verdict","min_recommended_length","bore_diameter","fit",
              "thread_len_min","groups","faces","ignored","coarse_pitch","holes","summary"}
        holes 是**逐孔**明细（按 thread_len 降序，一组 = 一条同轴孔）：
        {center, bottom, axis, thread_len, engagement_ratio, ratio_needed, need_length,
         through, blind, tap_relief, usable_len, sufficient, reachable, reachable_ratio,
         short_by, fit, bore_diameter, face_indices, reason}。
        `center` 是**入刀端**的轴线世界点，`bottom` 是孔底轴线世界点，`axis` 从孔底指向入刀端
        （所以沿 −axis 量 depth 就是孔深，和 k_thread_cut 同一套参考）；两头都开时入刀端取轴向坐标大的一端
        （与 k_hole_table 的 centers 口径一致）。
        **sufficient ≠ reachable**：`sufficient` = thread_len ≥ min_ratio·d（牙数够不够 = 拧不拧得紧）；
        `reachable` = 扣掉盲孔底部 K_THREAD_TAP_RELIEF（默认 0.75）个螺距的不完整牙带之后仍 ≥ 需求长
        （能不能攻到位）。通孔不扣，所以通孔上两者恒等；盲孔会出现 sufficient=true 而 reachable=false，
        这时 `short_by` 给还差几个 mm。`reason` ∈ "" | tap_wont_fit | no_engagement | too_short |
        blind_run_out | no_open_end。summary = {n_holes, insufficient, unreachable}。
        开口/盲孔判定用 BRepClass3d_SolidClassifier 在轴线上向两端各探 max(0.5P, 5% 长)：只加 2×组数 次
        打点，整件扫描仍在 10 ms 量级，可放交互路径。
        minor_diameter = ISO 724 基本小径 d−1.0825·P；tap_drill 优先查手册值（M8→6.8），表外按 d−P（≈75% 牙高）。
        同轴的面先做轴向区间并集再算长度，所以阶梯孔 / 一个孔被分成多个圆柱面都不会重复计长（各面
        Cylinder().Axis().Location() 原点不同，已换算到沿组轴的绝对坐标再并）；
        不同轴的孔分进 groups（center = 该组面质心均值），thread_len 取最深的一组（thread_len_min 取最浅）。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "thread_engagement needs a non-empty shape")
        d, p, key = self._thread_spec(spec)
        coarse = self.K_THREAD_COARSE.get(key)
        _row = self._thread_row(key) or {}
        minor = float(_row.get("minor") or (d - 1.082532 * p))
        tap = float(_row.get("tap") or self.K_TAP_DRILL.get(key) or max(0.0, d - p))
        tl = float(tol) if tol else max(0.35 * p, 1e-4)
        items = [it for it in self.topo(shape).items if it.kind == "face"]
        if faces is None:
            cand, auto = list(items), True
        else:
            fl = faces if isinstance(faces, (list, tuple)) else [faces]
            cand, auto = [], False
            for e in fl:
                if isinstance(e, int) and not isinstance(e, bool) and 0 <= e < len(items):
                    cand.append(items[e])
                    continue
                hit = None
                for it in items:
                    try:
                        if it.handle.IsSame(e):
                            hit = it
                            break
                    except Exception:
                        continue
                if hit is None:
                    raise KernelError("PARAM_INVALID",
                                      "thread_engagement: 面 %r 不在这件里（序号越界或句柄已失效）" % (e,))
                cand.append(hit)

        def _cyl(face):
            """圆柱面 → (轴点, 轴向, t_min, t_max, 半径)；非圆柱或无顶点返回 None。"""
            try:
                ad = BRepAdaptor_Surface(face, True)
                if ad.GetType() != GeomAbs_Cylinder:
                    return None
                ax = ad.Cylinder().Axis()
                lo, dv = ax.Location(), ax.Direction()
                loc = [lo.X(), lo.Y(), lo.Z()]
                dirv = [dv.X(), dv.Y(), dv.Z()]
                ex = TopExp_Explorer(face, TopAbs_VERTEX)
                ts = []
                while ex.More():
                    pt = BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current()))
                    ts.append((pt.X() - loc[0]) * dirv[0] + (pt.Y() - loc[1]) * dirv[1]
                              + (pt.Z() - loc[2]) * dirv[2])
                    ex.Next()
                if not ts:
                    return None
                return loc, dirv, min(ts), max(ts), float(ad.Cylinder().Radius())
            except Exception:
                return None

        groups, rows, ignored = [], [], []
        for it in cand:
            g = _cyl(it.handle)
            if g is None:
                ignored.append({"face_index": it.idx, "reason": "not_cylindrical"})
                continue
            loc, dirv, t0, t1, rr = g
            bore = 2.0 * rr
            if auto and min(abs(bore - tap), abs(bore - minor)) > tl:
                ignored.append({"face_index": it.idx, "reason": "bore_mismatch",
                                "bore_diameter": round(bore, 4)})
                continue
            if abs(bore - tap) <= tl:
                fit = "tap_drill"
            elif abs(bore - minor) <= tl:
                fit = "minor"
            elif bore < minor - tl:
                fit = "undersize"
            elif bore > d + tl:
                fit = "oversize_no_thread"
            else:
                fit = "in_between"
            host = None
            for gr in groups:
                a0 = gr["axis"]
                dot = sum(dirv[i] * a0[i] for i in range(3))
                if abs(dot) < 1.0 - 1e-6:
                    continue
                shift = [loc[i] - gr["loc"][i] for i in range(3)]
                along = sum(shift[i] * a0[i] for i in range(3))
                perp = math.sqrt(max(0.0, sum(s * s for s in shift) - along * along))
                if perp > max(tl, 1e-6):
                    continue
                host = gr
                if dot < 0.0:                      # 轴向反了：把 t 区间翻回组的坐标系再并
                    dirv = [-x for x in dirv]
                    t0, t1 = -t1, -t0
                break
            if host is None:
                host = {"loc": loc, "base": sum(loc[i] * dirv[i] for i in range(3)),
                        "axis": dirv, "segs": [], "faces": [], "bore": round(bore, 4)}
                groups.append(host)
            # 各面 Cylinder().Axis().Location() 的原点互不相同（B 面的 t 从自己的原点起量），
            # 换算成"沿组轴的绝对坐标"再并区间，否则阶梯孔两段会重叠成一段、长度少一半。
            base = sum(loc[i] * dirv[i] for i in range(3))
            s0, s1 = t0 + base, t1 + base
            host["segs"].append([min(s0, s1), max(s0, s1)])
            host["faces"].append(it.idx)
            ct = it.centroid or (0.0, 0.0, 0.0)
            host["sum_c"] = [host.get("sum_c", [0.0, 0.0, 0.0])[i] + ct[i] for i in range(3)]
            host["n_c"] = host.get("n_c", 0) + 1
            rows.append({"face_index": it.idx, "id": "f%d" % it.idx, "length": round(t1 - t0, 4),
                         "bore_diameter": round(bore, 4), "radius": round(rr, 4), "fit": fit,
                         "axis": [round(x, 6) for x in dirv],
                         "centroid": [round(x, 4) for x in ct]})
        merged = []
        for gr in groups:
            tot, cur = 0.0, None
            for a, b in sorted(gr["segs"]):
                if cur is None or a - cur[1] > max(tl, 1e-6):
                    if cur is not None:
                        tot += cur[1] - cur[0]
                    cur = [a, b]
                else:
                    cur[1] = max(cur[1], b)
            if cur is not None:
                tot += cur[1] - cur[0]
            gr["len"] = round(tot, 4)
            gr["lo"] = min(s[0] for s in gr["segs"])
            gr["hi"] = max(s[1] for s in gr["segs"])
            merged.append(gr)

        def _fit_of(gr):
            bore = gr["bore"]
            if abs(bore - tap) <= tl:
                return "tap_drill"
            if abs(bore - minor) <= tl:
                return "minor"
            if bore < minor - tl:
                return "undersize"
            if bore > d + tl:
                return "oversize_no_thread"
            return "in_between"

        out = {"spec": "M%gx%g" % (d, p), "nominal_diameter": round(d, 4), "pitch": round(p, 4),
               "minor_diameter": round(minor, 4), "tap_drill": round(tap, 4),
               "coarse_pitch": coarse, "tolerance": round(tl, 6),
               "min_ratio": float(min_ratio), "faces": rows, "ignored": ignored,
               "groups": [{"axis": [round(x, 6) for x in gr["axis"]],
                           "center": [round(x / max(1, gr.get("n_c", 1)), 4)
                                      for x in gr.get("sum_c", [0.0, 0.0, 0.0])],
                           "bore_diameter": gr["bore"], "len": gr["len"],
                           "face_indices": gr["faces"], "fit": _fit_of(gr)} for gr in merged],
               "thread_len": 0.0, "thread_len_min": None, "engage_ratio": 0.0,
               "min_recommended_length": round(float(min_ratio) * d, 4),
               "verdict": "no_thread_face", "bore_diameter": None, "fit": None}
        if merged:
            lens = [gr["len"] for gr in merged if gr["len"] > 0] or [0.0]
            top = max(merged, key=lambda g: g["len"])
            out["thread_len"] = top["len"]
            out["thread_len_min"] = round(min(lens), 4)
            out["engage_ratio"] = round(top["len"] / d, 4)
            out["bore_diameter"] = top["bore"]
            out["fit"] = _fit_of(top)
            out["verdict"] = ("ok" if top["len"] + 1e-9 >= float(min_ratio) * d
                              else ("shallow" if top["len"] > 0 else "zero_length"))
            if out["fit"] == "undersize":
                out["verdict"] = "tap_wont_fit"
            elif out["fit"] == "oversize_no_thread":
                out["verdict"] = "no_engagement"
        holes = []
        if merged:
            from OCP.BRepClass3d import BRepClass3d_SolidClassifier   # 局部导入，不动模块头 import 块
            clf = BRepClass3d_SolidClassifier(self._axis_solid(shape))
            need = float(min_ratio) * d
            relief = float(self.K_THREAD_TAP_RELIEF) * p

            def _ax_pt(gr, s):
                """轴向坐标 s（= 世界点·轴线方向）→ 轴线上的世界点。"""
                o, a0, rb = gr["loc"], gr["axis"], gr["base"]
                return [o[i] + (s - rb) * a0[i] for i in range(3)]

            def _blocked(pt):
                clf.Perform(gp_Pnt(*pt), 1e-6)
                return str(clf.State()).endswith("TopAbs_IN")

            for gr in sorted(merged, key=lambda g: -g["len"]):
                ln = gr["len"]
                dl = max(0.5 * p, 0.05 * max(gr["hi"] - gr["lo"], 1e-6), 1e-3)
                open_hi = not _blocked(_ax_pt(gr, gr["hi"] + dl))
                open_lo = not _blocked(_ax_pt(gr, gr["lo"] - dl))
                through = open_hi and open_lo
                at_hi = open_hi or not open_lo        # 入刀端 = 开口那端；都开取坐标大端（同孔表口径）
                ent = _ax_pt(gr, gr["hi"] if at_hi else gr["lo"])
                far = _ax_pt(gr, gr["lo"] if at_hi else gr["hi"])
                cut = 0.0 if through else relief      # 盲孔/两头堵：底部一圈是不完整牙，扣掉
                usable = max(0.0, ln - cut)
                ft = _fit_of(gr)
                if ft == "undersize":
                    rsn = "tap_wont_fit"
                elif ft == "oversize_no_thread":
                    rsn = "no_engagement"
                elif ln + 1e-9 < need:
                    rsn = "too_short"
                elif usable + 1e-9 < need:
                    rsn = "blind_run_out" if (open_hi or open_lo) else "no_open_end"
                else:
                    rsn = ""
                holes.append({"center": [round(x, 4) for x in ent],
                              "bottom": [round(x, 4) for x in far],
                              "axis": [round(gr["axis"][i] * (1 if at_hi else -1), 6)
                                       for i in range(3)],
                              "bore_diameter": gr["bore"], "fit": ft,
                              "face_indices": gr["faces"], "thread_len": ln,
                              "engagement_ratio": round(ln / d, 4),
                              "ratio_needed": float(min_ratio), "need_length": round(need, 4),
                              "through": through, "blind": (not through) and (open_hi or open_lo),
                              "tap_relief": round(cut, 4), "usable_len": round(usable, 4),
                              "sufficient": bool(ln + 1e-9 >= need),
                              "reachable": bool(usable + 1e-9 >= need),
                              "reachable_ratio": round(usable / need, 4) if need > 0 else None,
                              "short_by": round(max(0.0, need - usable), 4), "reason": rsn})
        out["holes"] = holes
        out["summary"] = {"n_holes": len(holes),
                          "insufficient": sum(1 for h in holes if not h["sufficient"]),
                          "unreachable": sum(1 for h in holes if not h["reachable"])}
        out["hint"] = ("拧入 %g ≥ %.1f×M%g，OK" % (out["thread_len"], float(min_ratio), d)
                       if out["verdict"] == "ok" else
                       "可用螺纹长 %g，公称 M%g 的 %.1f 倍要求是 %g" % (
                           out["thread_len"], d, float(min_ratio), out["min_recommended_length"]))
        return out

    def k_draft_faces(self, shape, direction="z", min_deg=1.0):
        """逐面拔模清单（与 engine.draft_report 同口径：draft = asin(|n·d|)，墙面 0°、端面 90°）。

        返回按面积降序的 [{face_index, id, area, angle_deg, undercut, sign, issue, normal, geom, planar}]；
        face_index = topo() 的面序号（selector 的 index 同一套），id 形如 "f12"（与 draft_report 的 id 对得上）。
        曲面（圆柱/圆锥/球/自由面）没有单一拔模角 → angle_deg=None + planar=False，只登记不判角，
        和 draft_report"曲面只计数"保持一致；**别把 None 当 0°**。
        issue：None | under_min（拔模不够，可能粘模） | undercut（反扣斜壁，需滑块/斜顶）
              | parting（朝抽模反向的端面 = 分型面，不算倒扣）
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "draft_faces needs a non-empty shape")
        key3 = str(direction).strip().lower() if isinstance(direction, str) else ""
        if key3 in ("x", "y", "z"):
            dn = [1.0 if key3 == k else 0.0 for k in ("x", "y", "z")]
        else:
            try:
                dn = [float(v) for v in direction]
            except Exception:
                raise KernelError("PARAM_INVALID",
                                  "draft_faces: direction 要 x|y|z 或 [x,y,z]")
            if len(dn) != 3:
                raise KernelError("PARAM_INVALID", "draft_faces: direction 要三个分量")
        nv = math.sqrt(sum(v * v for v in dn))
        if nv < 1e-12:
            raise KernelError("PARAM_INVALID", "draft_faces: direction 不能是零向量")
        dn = [v / nv for v in dn]
        md = abs(float(min_deg))
        rows = []
        for it in self.topo(shape).items:
            if it.kind != "face":
                continue
            rec = {"face_index": it.idx, "id": "f%d" % it.idx,
                   "area": None if it.area is None else round(float(it.area), 4),
                   "geom": it.geom, "planar": it.geom == "plane",
                   "normal": None if it.normal is None else [round(x, 4) for x in it.normal],
                   "angle_deg": None, "undercut": False, "sign": 0, "issue": None}
            if it.geom != "plane" or it.normal is None:
                rows.append(rec)
                continue
            dot = max(-1.0, min(1.0, sum(it.normal[i] * dn[i] for i in range(3))))
            a = math.degrees(math.asin(abs(dot)))
            rec["angle_deg"] = round(a, 3)
            rec["sign"] = 1 if dot >= 0 else -1
            if a < md:
                rec["issue"] = "under_min"
            elif dot < 0 and 0.5 < a < 89.5:
                rec["issue"] = "undercut"
                rec["undercut"] = True
            elif dot < 0 and a >= 89.5:
                rec["issue"] = "parting"
            rows.append(rec)
        rows.sort(key=lambda r: -(r["area"] or 0.0))
        return rows

    def k_bolt_circle(self, shape, center, count, pcd, hole_d, depth=None, through=True,
                      axis=(0, 0, 1), span=None):
        """法兰螺栓圆刀具：绕 center 在节圆 pcd 上均布 count 个孔，返回 list[TopoDS_Shape]。

        center   节圆圆心（入刀平面上的点）[x,y,z]
        count    孔数 >= 1，角向均分（首孔在 +X 侧；axis 非 +Z 时整组绕 center 旋过去）
        pcd      节圆直径（pitch circle diameter）
        hole_d   孔径——**直径不是半径**，与 kernel.cylinder 一致
        depth    盲孔深度（through=True 时忽略）；盲孔从 center 所在平面沿 −axis 量 depth，center 要给入刀面
        through  通孔（默认）：刀具长度按 shape 的 bbox 沿 axis 自动铺满并两端超出，center 在哪一侧都能打穿；
                 span 可覆盖刀具长度（起刀位置仍是零件外侧；span 短于零件沿轴厚度直接报错）
        返回     list[TopoDS_Shape]；不碰 body、不登记 _last_cut_tools，交给你 cut_many
        约束     相邻孔在 PCD 上的弦距 = pcd·sin(π/count) 必须 > hole_d，否则报 PARAM_INVALID（孔互相搭接）；
                 所有孔都落在 bbox 外也报 PARAM_INVALID（center/pcd/axis 写错了）。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "bolt_circle needs a non-empty shape")
        c = [float(v) for v in center]
        n = int(count)
        pd, hd = float(pcd), float(hole_d)
        if n < 1:
            raise KernelError("PARAM_INVALID", "bolt_circle count must be >= 1")
        if pd <= 0 or hd <= 0:
            raise KernelError("PARAM_INVALID", "bolt_circle needs pcd>0 and hole_d>0")
        if pd <= hd:
            raise KernelError("PARAM_INVALID", "bolt_circle: 节圆 PCD %g 必须大于孔径 %g" % (pd, hd))
        if n > 1:
            chord = pd * math.sin(math.pi / n)
            if chord <= hd:
                raise KernelError("PARAM_INVALID",
                                  "bolt_circle: %d×⌀%g 在 PCD %g 上互相搭接（弦距 %.3f ≤ 孔径）"
                                  % (n, hd, pd, chord))
        nv = self._basis(axis)[0]
        mb = self.measure(shape)["bbox"]
        corners = [(mb[i], mb[j], mb[k]) for i in (0, 3) for j in (1, 4) for k in (2, 5)]
        diag = math.sqrt(sum((mb[i + 3] - mb[i]) ** 2 for i in range(3))) or 1.0
        margin = max(0.02 * diag, 1e-6)
        if through:
            # 通孔必须真的穿过去：把 bbox 投影到孔轴上，从零件"另一侧外面"起刀、超出两端各 over，
            # 这样 center 落在入刀面、中截面、甚至出刀面都照样打穿（早期版本只覆盖 center 以下，
            # center 给出刀面时刀具整根在零件外面，切了个寂寞）。span 只改长度，起刀位置不变。
            ts = [sum((p[i] - c[i]) * nv[i] for i in range(3)) for p in corners]
            lo, hi = min(ts), max(ts)
            over = max(margin, 0.5 * hd)
            z0 = c[2] + (lo - over)
            h = (hi - lo) + 2.0 * over
            if span is not None:
                h = float(span)
                if h <= 0:
                    raise KernelError("PARAM_INVALID", "bolt_circle: span 必须 > 0")
                if h < (hi - lo):
                    raise KernelError("PARAM_INVALID",
                                      "bolt_circle: span=%g 比零件沿轴厚度 %g 还短，通孔打不穿"
                                      % (h, round(hi - lo, 4)))
            if h <= 0:
                raise KernelError("PARAM_INVALID", "bolt_circle: 通孔刀具长度算出来 ≤ 0")
        else:
            if depth is None:
                raise KernelError("PARAM_INVALID", "bolt_circle needs depth or through=True")
            h = float(depth)
            if h <= 0:
                raise KernelError("PARAM_INVALID", "bolt_circle depth must be > 0")
            z0 = c[2] - h                      # 盲孔：center 就是入刀面上的点，深度从这里量
        tools = []
        for i in range(n):
            th = 2.0 * math.pi * i / n
            base = [c[0] + 0.5 * pd * math.cos(th), c[1] + 0.5 * pd * math.sin(th), z0]
            tools.append(self.cylinder(base, hd, h))
        if abs(nv[0]) > 1e-9 or abs(nv[1]) > 1e-9 or nv[2] < 0.0:
            ax = [-nv[1], nv[0], 0.0]
            al = math.sqrt(sum(x * x for x in ax))
            if al < 1e-9:
                ax, ang = [1.0, 0.0, 0.0], 180.0
            else:
                ax = [x / al for x in ax]
                ang = math.degrees(math.acos(max(-1.0, min(1.0, nv[2]))))
            rot = {"axis_point": c, "axis_dir": ax, "angle_deg": ang}
            tools = [self.transform(t, rotate=rot) for t in tools]
        # 刀具与零件包围盒有交集吗（AABB 级，够拦下 center/pcd/axis 写飞的情况）
        hits = 0
        for t in tools:
            tb = self.measure(t)["bbox"]
            if all(tb[i] <= mb[i + 3] and tb[i + 3] >= mb[i] for i in range(3)):
                hits += 1
        if hits == 0:
            raise KernelError("PARAM_INVALID",
                              "bolt_circle: %d 个孔没有一个落在零件包围盒里（center=%s pcd=%g axis=%s）"
                              % (n, [round(x, 3) for x in c], pd, [round(x, 4) for x in nv]))
        return tools

    # ------------------------------------------------------------ 孔表 / 倒扣轮廓 / 内螺纹（Qoder，2026-12-02 第12轮）
    K_MAX_HOLE_CENTERS = 50          # 每行最多回显几个孔心，其余只计数（几十孔的法兰别刷屏）
    K_MAX_HOLE_PROBES = 64           # 每条孔轴走廊判通/盲最多打几个点
    K_MAX_HOLE_PATTERN_PTS = 400     # 图案分组用的孔心上限（centers 只回显 50，分组要尽量给全）

    def _bore_faces(self, shape, tol):
        """把圆柱/锥面拆成孔轴记录：loc/dir + 沿轴 t 区间 + 两端半径（t、r 都相对 loc 量）。"""
        out = []
        for it in self.topo(shape).items:
            if it.kind != "face" or it.geom not in ("cylinder", "cone"):
                continue
            try:
                ad = BRepAdaptor_Surface(it.handle)
                surf = ad.Cylinder() if it.geom == "cylinder" else ad.Cone()
                loc, dv = surf.Axis().Location(), surf.Axis().Direction()
            except Exception:
                continue
            ox, oy, oz = loc.X(), loc.Y(), loc.Z()
            dx, dy, dz = dv.X(), dv.Y(), dv.Z()
            ts, rs = [], []
            we = TopExp_Explorer(it.handle, TopAbs_WIRE)
            while we.More():
                try:
                    for p in self._sample_wire(TopoDS.Wire(we.Current()), max(tol, 1e-3)):
                        vx, vy, vz = p[0] - ox, p[1] - oy, p[2] - oz
                        t = vx * dx + vy * dy + vz * dz
                        rx, ry, rz = vx - t * dx, vy - t * dy, vz - t * dz
                        ts.append(t)
                        rs.append(math.sqrt(rx * rx + ry * ry + rz * rz))
                except Exception:
                    pass
                we.Next()
            if len(ts) < 2 or max(rs) <= 0:
                continue
            out.append({"face_index": it.idx, "geom": it.geom, "loc": (ox, oy, oz),
                        "dir": (dx, dy, dz), "t0": min(ts), "t1": max(ts),
                        "r_min": min(rs), "r_max": max(rs), "area": it.area})
        return out

    def _hole_through(self, clf, inter, loc, ax, lo, hi, dmin):
        """孔轴走廊 lo..hi 全程无材料 = 通孔。先射线求交切区间，只在每段中点分类。

        旧实现是等距打网格（K_MAX_HOLE_PROBES 上限），121 面件每孔 65 次分类要 23 s；射线
        一次求交通常只拿到 0~2 个交点 → 1~3 次分类，真实件实测 53ms。交点把走廊切成材料状态
        不变的分段，所以逐段中点分类比网格更准（0.3mm 腹板那种比采样步长还薄的墙，网格会漏）。
        求交不可用（没装载成功 / 交点成堆 = 线落在面里）时退回网格，口径与旧实现一致。
        """
        from OCP.gp import gp_Lin                                  # 局部导入，不动模块头 import 块
        eps = 1e-6 * max(1.0, hi - lo)
        cand = None
        if inter is not None:
            try:
                inter.Perform(gp_Lin(gp_Pnt(*loc), gp_Dir(*ax)), lo + eps, hi - eps)
                n = int(inter.NbPnt())
                if 0 <= n <= 40:
                    ts = sorted({round(inter.WParameter(i + 1), 9) for i in range(n)})
                    ts = [t for t in ts if lo + eps < t < hi - eps]
                    bounds = [lo] + ts + [hi]
                    cand = [0.5 * (bounds[i] + bounds[i + 1]) for i in range(len(bounds) - 1)]
            except Exception:
                cand = None
        if cand is None:                                            # 慢路：等距网格（旧口径）
            nstep = max(3, min(self.K_MAX_HOLE_PROBES,
                               int(math.ceil((hi - lo) / max(min(dmin, 1.0) * 0.5, 1e-3)))))
            cand = [lo + (hi - lo) * q / nstep for q in range(nstep + 1)]
        for t in cand:
            clf.Perform(gp_Pnt(loc[0] + t * ax[0], loc[1] + t * ax[1], loc[2] + t * ax[2]), 1e-6)
            if str(clf.State()).endswith("TopAbs_IN"):
                return False
        return True

    def _axis_solid(self, shape):
        """取第一个 solid 给 SolidClassifier（compound 直接喂进去分类结果不可信）。"""
        ex = TopExp_Explorer(shape, TopAbs_SOLID)
        return ex.Current() if ex.More() else shape

    def k_hole_table(self, shape, min_d=0.5, tol=1e-3, max_centers=None, probe=True,
                     pattern=True):
        """钻孔清单：内孔（圆柱/锥面）按「同直径 + 同深度 + 同轴向」归类成行。

        返回 [{"hole_d", "hole_d_min", "depth", "count", "centers", "through", "axis",
               "geom", "face_indices", "axis_range", "taper_deg", "through_count"}]，
        按 count 降序、hole_d 升序；被跳过的面（太小 / 不是孔）不进返回值，落在 self._last_hole_skips
        里（[{face_index, reason ∈ below_min_d|not_a_bore, hole_d}]），要给用户看就取那个属性。
        hole_d 是**直径**（锥孔取大口，小口在 hole_d_min）；centers 是入刀端孔心（沿 axis 的最高端），
        最多 max_centers（默认 K_MAX_HOLE_CENTERS=50）个，count 始终是真数。
        through 先按孔轴射线求交切段，再逐段用 BRepClass3d_SolidClassifier 分类（见 _hole_through）：
        整条走廊从零件一端到另一端都无材料 = 通孔（121 面件 41 孔实测 53 ms；等距网格旧口径要 23 s）；
        同一判据也顺手剔掉凸台/销钉外圆（轴心落在材料里 → 不是孔）。probe=False 跳过打点，全部按盲孔报。
        pattern=True 时每行再挂一个 pattern 字段（这一行孔心的几何图案：bolt_circle / grid /
        linear / ring / scattered / single / coaxial，见 _hole_pattern）；一句话汇总走 k_hole_summary()
        （默认读 self._last_hole_rows，不重算）。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "hole_table needs a non-empty shape")
        md, tl = float(min_d), max(float(tol), 1e-9)
        if md < 0:
            raise KernelError("PARAM_INVALID", "hole_table: min_d 不能是负数")
        nc = self.K_MAX_HOLE_CENTERS
        if max_centers is not None:
            nc = max(1, int(max_centers))
        solid = self._axis_solid(shape)
        from OCP.BRepClass3d import BRepClass3d_SolidClassifier   # 局部导入，不动模块头 import 块
        clf = BRepClass3d_SolidClassifier(solid)
        inter = None
        if probe:
            from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector  # 局部导入，同上
            try:
                inter = IntCurvesFace_ShapeIntersector()
                inter.Load(solid, max(tl, 1e-7))
            except Exception:
                inter = None                                      # 装载失败 → 退回网格打点
        mb = self.measure(shape)["bbox"] if probe else None
        cs = ([(mb[i], mb[j], mb[k]) for i in (0, 3) for j in (1, 4) for k in (2, 5)]
              if mb else None)
        rows, skipped = [], []
        for b in self._bore_faces(shape, tl):
            dmax, dmin = 2.0 * b["r_max"], 2.0 * b["r_min"]
            if dmax + tl < md:
                skipped.append({"face_index": b["face_index"], "reason": "below_min_d",
                                "hole_d": round(dmax, 4)})
                continue

            def _state(t):
                clf.Perform(gp_Pnt(b["loc"][0] + t * b["dir"][0],
                                   b["loc"][1] + t * b["dir"][1],
                                   b["loc"][2] + t * b["dir"][2]), 1e-6)
                return str(clf.State())

            tm = 0.5 * (b["t0"] + b["t1"])
            if _state(tm).endswith("TopAbs_IN"):
                skipped.append({"face_index": b["face_index"], "reason": "not_a_bore",
                                "hole_d": round(dmax, 4)})
                continue
            dx, dy, dz = b["dir"]
            flip = dz < -1e-12 or (abs(dz) <= 1e-12 and (dx < -1e-12
                                                         or (abs(dx) <= 1e-12 and dy < 0)))
            ax = (-dx, -dy, -dz) if flip else (dx, dy, dz)
            t0, t1 = (-b["t1"], -b["t0"]) if flip else (b["t0"], b["t1"])
            through = None
            if probe:
                pt = [sum((cs[q][i] - b["loc"][i]) * ax[i] for i in range(3)) for q in range(8)]
                lo, hi = min(pt) - 1e-6, max(pt) + 1e-6
                through = self._hole_through(clf, inter, b["loc"], ax, lo, hi, dmin)
            row = None
            for r in rows:
                if (r["geom"] == b["geom"] and abs(r["_d"] - dmax) <= tl
                        and abs(r["_dep"] - (t1 - t0)) <= tl
                        and sum(abs(a - c) for a, c in zip(r["axis"], ax)) <= tl):
                    row = r
                    break
            if row is None:
                row = {"_d": dmax, "_dep": t1 - t0, "hole_d": round(dmax, 4),
                       "hole_d_min": round(dmin, 4), "depth": round(t1 - t0, 4),
                       "count": 0, "centers": [], "_pts": [], "through": True if probe else None,
                       "through_count": 0, "axis": [round(x, 6) for x in ax],
                       "geom": b["geom"], "face_indices": [],
                       "axis_range": [round(b["loc"][0] * ax[0] + b["loc"][1] * ax[1]
                                           + b["loc"][2] * ax[2] + t, 4) for t in (t0, t1)],
                       "taper_deg": None, "_trange": [t0, t1]}
                rows.append(row)
            row["count"] += 1
            row["face_indices"].append(b["face_index"])
            if through is False:
                row["through"] = False
            elif through and row["through"] is not False:
                row["through"] = True
            if through:
                row["through_count"] += 1
            cc = [round(b["loc"][i] + t1 * ax[i], 4) for i in range(3)]
            if len(row["_pts"]) < self.K_MAX_HOLE_PATTERN_PTS:
                row["_pts"].append(cc)
            if len(row["centers"]) < nc:
                row["centers"].append(cc)
            if b["geom"] == "cone" and (dmax - dmin) > tl:
                span = max(t1 - t0, 1e-9)
                row["taper_deg"] = round(math.degrees(math.atan2(dmax - dmin, 2.0 * span)), 4)
                row["hole_d_min"] = round(min(row["hole_d_min"], dmin), 4)
        out = []
        for r in sorted(rows, key=lambda x: (-x["count"], x["hole_d"])):
            pts = r.pop("_pts")
            r.pop("_d", None)
            r.pop("_dep", None)
            r.pop("_trange", None)
            r["centers_truncated"] = r["count"] > len(r["centers"])
            if pattern:
                r["pattern"] = self._hole_pattern(pts, r["axis"], tl)
                r["pattern_partial"] = r["count"] > len(pts)
            out.append(r)
        self._last_hole_skips = skipped
        self._last_hole_rows = out
        return out

    def _hole_pattern(self, pts, axis, tol):
        """一行孔心的几何图案归类（给「这板上有 1 个 8 孔 PCD80 + 2 个散孔」这种汇总用）。

        判据全在**垂直于孔轴**的平面里做——PCD 在那个平面上才是圆，沿轴看只是重合点。
        kind 优先级：single → coaxial（孔心全重合）→ bolt_circle（半径全等且角向均分）→
        ring（半径全等但不均分）→ linear（共线，含两点）→ grid（主方向上的满格点阵）→ scattered。
        线阵/网格先做 PCA 转主方向，斜 45° 的阵列也认得出。角度零点是我内部视图基线的 uu 方向，
        不是世界 X（正对 Z 的阵列 angle_deg 会报 90），所以同时回世界单位向量：
        **要画线只读向量**——`pdir`（格点主轴，网格第二方向 = axis × pdir；圆阵没有格点，退化成
        radial_dir）、`radial_dir`（center → 基准孔）、`tangent_dir`（= axis × radial_dir，逆时针切向）。
        基准孔 `start_index`/`start_center` 的取法是确定的、与面枚举顺序无关：圆阵取**极角最小者**
        （−180..180），线阵/网格/散孔取**离质心最远的角点**，单孔/共轴取第 0 个；pdir 的符号按
        「与 radial_dir 同侧」规范化，所以同一个零件转个角度重算，基准线不会跳。
        `phi_deg` 恒等于 `start_phi_deg`（基准孔的极角，和 radial_dir 配套）；`angle_deg` 保持上一轮
        的语义（圆阵 = 基准孔极角，线阵/网格 = PCA 主轴角）只为兼容，新代码别拿它当世界角。
        容差吃 hole_table 的 tol，再兜一个 1e-6·span 的相对量：孔心是 round(...,4) 来的，
        纯绝对容差在 PCD 几十毫米时会漏判。键位固定（用不上的字段给 None），SVG 侧好写。
        """
        tl0 = max(float(tol), 1e-9)
        raw = list(pts or [])
        pts = []
        for q in raw:
            # 同一个孔常被拆成多个面（阶梯孔、布尔在相交处切开），孔心会重复；不去重就把
            # 「8 孔均分」判成角向不均（重复点之间 gap=0），bolt_circle 退化成 ring。
            if not any(sum(abs(q[i] - w[i]) for i in range(3)) <= tl0 for w in pts):
                pts.append(q)
        n = len(pts)
        if not n:
            return None
        nv, uu, vv = self._basis(axis)

        def _out(**kw):
            res = {"kind": None, "n": n, "center": None,
                   "axis": [round(x, 6) for x in nv], "pcd": None, "count_on_circle": None,
                   "pitch_x": None, "pitch_y": None, "spacing": None, "uniform": None,
                   "angle_deg": None, "phi_deg": None, "pdir": None, "nx": None, "ny": None,
                   "start_index": None, "start_center": None, "start_phi_deg": None,
                   "radial_dir": None, "tangent_dir": None}
            res.update(kw)
            return res

        if n == 1:
            return _out(kind="single", center=[round(x, 4) for x in pts[0]], count_on_circle=1,
                        uniform=True, start_index=0,
                        start_center=[round(x, 4) for x in pts[0]])
        g = [sum(q[i] for q in pts) / float(n) for i in range(3)]
        uv = []
        for q in pts:
            dv = [q[i] - g[i] for i in range(3)]
            uv.append((sum(dv[i] * uu[i] for i in range(3)), sum(dv[i] * vv[i] for i in range(3))))
        rad = [math.hypot(a, b) for a, b in uv]
        rm = sum(rad) / float(n)
        tl = max(float(tol), 1e-6 * max(max(rad), 1e-6), 1e-9)
        ctr = [round(x, 4) for x in g]
        pol = [round(math.degrees(math.atan2(b, a)), 4) for a, b in uv]   # −180..180，视图基里

        def _mark(i):
            """基准孔：世界系的径向/切向 + 它在视图基里的极角。共轴（半径≈0）时方向给 None。"""
            dv = [pts[i][j] - g[j] for j in range(3)]
            ln = math.sqrt(sum(x * x for x in dv))
            rd = [round(dv[j] / ln, 6) for j in range(3)] if ln > tl else None
            return {"start_index": i, "start_center": [round(x, 4) for x in pts[i]],
                    "start_phi_deg": pol[i], "radial_dir": rd,
                    "tangent_dir": ([round(nv[1] * rd[2] - nv[2] * rd[1], 6),
                                     round(nv[2] * rd[0] - nv[0] * rd[2], 6),
                                     round(nv[0] * rd[1] - nv[1] * rd[0], 6)] if rd else None)}

        if max(rad) <= tl:
            return _out(kind="coaxial", center=ctr, pcd=0.0, count_on_circle=n, uniform=True,
                        **_mark(0))
        if n == 2:
            si = max(range(n), key=lambda i: (rad[i], -i))
            mk = _mark(si)
            return _out(kind="linear", center=ctr, uniform=True,
                        spacing=round(math.hypot(uv[0][0] - uv[1][0], uv[0][1] - uv[1][1]), 4),
                        angle_deg=mk["start_phi_deg"], phi_deg=mk["start_phi_deg"],
                        pdir=mk["radial_dir"], **mk)
        if max(abs(r - rm) for r in rad) <= tl:
            ang = sorted(math.atan2(b, a) for a, b in uv)
            gaps = [ang[i + 1] - ang[i] for i in range(n - 1)]
            gaps.append(ang[0] + 2.0 * math.pi - ang[-1])
            jit = max(gaps) - min(gaps)
            uni = jit <= 0.05 * (2.0 * math.pi / n)
            si = min(range(n), key=lambda i: (pol[i], i))          # 极角最小者，不看枚举顺序
            mk = _mark(si)
            return _out(kind="bolt_circle" if uni else "ring", center=ctr, pcd=round(2.0 * rm, 4),
                        count_on_circle=n if uni else None, uniform=uni,
                        angle_deg=mk["start_phi_deg"], phi_deg=mk["start_phi_deg"],
                        pdir=mk["radial_dir"], **mk)
        sxx = sum(a * a for a, b in uv) / float(n)
        syy = sum(b * b for a, b in uv) / float(n)
        sxy = sum(a * b for a, b in uv) / float(n)
        th = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        ct, st = math.cos(th), math.sin(th)
        rot = [(a * ct + b * st, -a * st + b * ct) for a, b in uv]
        ang_deg = round(math.degrees(th), 4)
        # 主方向给世界向量，不只给角度：angle_deg 的零点是视图基线的 uu 方向（内部约定），
        # 前端拿 pdir 才能确定地把阵列画对，不用猜我用的是哪套基。
        pd = [round(ct * uu[i] + st * vv[i], 6) for i in range(3)]
        si = max(range(n), key=lambda q: (rad[q], -q))             # 基准孔 = 离质心最远的角点
        mk = _mark(si)
        if mk["radial_dir"] and sum(pd[q] * mk["radial_dir"][q] for q in range(3)) < 0:
            pd = [-round(x, 6) for x in pd]   # 符号规范化：pdir 与基准孔同侧，前端画线不会翻面

        def _uniq(vals):
            sq = sorted(vals)
            acc = [sq[0]]
            for x in sq[1:]:
                if x - acc[-1] <= tl:
                    acc[-1] = 0.5 * (acc[-1] + x)
                else:
                    acc.append(x)
            return acc

        if max(abs(b) for _, b in rot) <= tl:
            us = sorted(a for a, _ in rot)
            ds = [us[i + 1] - us[i] for i in range(len(us) - 1)]
            return _out(kind="linear", center=ctr, spacing=round(sum(ds) / len(ds), 4),
                        pitch_x=round(min(ds), 4), uniform=(max(ds) - min(ds)) <= tl,
                        angle_deg=ang_deg, phi_deg=mk["start_phi_deg"], pdir=pd, **mk)
        us, vs = _uniq([a for a, _ in rot]), _uniq([b for _, b in rot])
        if len(us) * len(vs) == n:
            cells = set()
            for a, b in rot:
                cells.add((min(range(len(us)), key=lambda i: abs(us[i] - a)),
                           min(range(len(vs)), key=lambda i: abs(vs[i] - b))))
            if len(cells) == n:
                gx = [us[i + 1] - us[i] for i in range(len(us) - 1)]
                gy = [vs[i + 1] - vs[i] for i in range(len(vs) - 1)]
                return _out(kind="grid", center=ctr, nx=len(us), ny=len(vs),
                            pitch_x=round(sum(gx) / len(gx), 4),
                            pitch_y=round(sum(gy) / len(gy), 4),
                            spacing=round(min(gx + gy), 4),
                            uniform=max([max(gx) - min(gx), max(gy) - min(gy)]) <= tl,
                            angle_deg=ang_deg, phi_deg=mk["start_phi_deg"], pdir=pd, **mk)
        near = None
        if n <= 120:
            near = min(math.hypot(uv[i][0] - uv[j][0], uv[i][1] - uv[j][1])
                       for i in range(n) for j in range(i + 1, n))
        return _out(kind="scattered", center=ctr, angle_deg=ang_deg, phi_deg=mk["start_phi_deg"],
                    pdir=pd, **mk,
                    spacing=round(near, 4) if near is not None else None)

    def k_hole_summary(self, rows=None, sep=" + "):
        """把 hole_table 的行按图案并成一句话：{"text": "8×PCD80 螺栓圆（Ø6.6）+ 2 个散孔", ...}。

        同一节圆上的通孔和盲孔在 k_hole_table 里是两行（深度不同），这里按
        (kind, 轴向, 垂直孔心, pcd) 再并回去，所以汇总说的是「几个孔」而不是「几行」。
        rows 省略就用 self._last_hole_rows（pattern=False 跑出来的行没有图案，逐行单列不并）。
        """
        rows = rows if rows is not None else getattr(self, "_last_hole_rows", None)
        if rows is None:
            raise KernelError("PARAM_INVALID", "hole_summary: 先跑 k_hole_table，或把 rows 传进来")
        groups = []
        for gi, r in enumerate(rows):
            pt = r.get("pattern") or {}
            kind = pt.get("kind") or "unknown"
            if kind == "unknown":
                key = ("unknown", gi)
            else:
                ctr = pt.get("center") or [0.0, 0.0, 0.0]
                axl = pt.get("axis") or [0.0, 0.0, 1.0]
                _n, _u, _v = self._basis(axl)
                key = (kind, round(sum(ctr[i] * _u[i] for i in range(3)), 2),
                       round(sum(ctr[i] * _v[i] for i in range(3)), 2),
                       None if pt.get("pcd") is None else round(pt["pcd"], 2),
                       tuple(round(x, 4) for x in _n))
            g = next((x for x in groups if x["_k"] == key), None)
            if g is None:
                g = {"_k": key, "kind": kind, "holes": 0, "features": 0, "center": pt.get("center"),
                     "axis": pt.get("axis"), "pcd": pt.get("pcd"), "nx": pt.get("nx"),
                     "ny": pt.get("ny"), "pitch_x": pt.get("pitch_x"),
                     "pitch_y": pt.get("pitch_y"), "spacing": pt.get("spacing"), "sizes": []}
                groups.append(g)
            # 同一节圆上的通孔和沉孔是两行，但只有 8 个孔位：holes 取图案点数（max，别相加），
            # features 才是行数意义上的「加工特征数」，CAM 排刀要看后者。
            g["holes"] = max(g["holes"], int(pt.get("n") or r["count"]))
            g["features"] += int(r["count"])
            g["sizes"].append({"hole_d": r["hole_d"], "count": r["count"],
                               "depth": r["depth"], "through": r["through"]})
        for g in groups:
            g.pop("_k", None)
            g["sizes"].sort(key=lambda s: s["hole_d"])
        groups.sort(key=lambda x: (-x["holes"], x["kind"]))
        bits = []
        for g in groups:
            dia = "/".join("Ø%g×%g%s" % (s["hole_d"], s["depth"],
                                         "通" if s["through"] else
                                         ("盲" if s["through"] is False else ""))
                           for s in g["sizes"])
            k = g["kind"]
            if k == "bolt_circle":
                bits.append("%d×PCD%g 螺栓圆（%s）" % (g["holes"], g["pcd"] or 0.0, dia))
            elif k == "ring":
                bits.append("%d 孔同圆 PCD%g（%s）" % (g["holes"], g["pcd"] or 0.0, dia))
            elif k == "grid":
                bits.append("%d×%d 孔阵 间距 %g×%g（%s）" % (
                    g["nx"] or 0, g["ny"] or 0, g["pitch_x"] or 0.0, g["pitch_y"] or 0.0, dia))
            elif k == "linear":
                bits.append("%d 孔一线 间距 %g（%s）" % (g["holes"], g["spacing"] or 0.0, dia))
            elif k == "single":
                bits.append("单孔 %s" % dia)
            elif k == "coaxial":
                bits.append("%d 孔同轴（%s）" % (g["holes"], dia))
            elif k == "scattered":
                bits.append("%d 个散孔（%s）" % (g["holes"], dia))
            else:
                bits.append("%d 孔（%s）" % (g["holes"], dia))
        return {"text": sep.join(bits) if bits else "无内孔", "groups": groups,
                "total_holes": sum(g["holes"] for g in groups)}

    def k_undercut_outline(self, shape, direction="z", min_deg=1.0, tol=0.01,
                           max_points=600, include_parting=False, style=None):
        """倒扣面在视图方向的投影轮廓（给 SVG 叠红描边用）。

        先用 k_draft_faces 判 issue=="undercut"（include_parting=True 时把分型面也带上），
        再把这些面的边界线**直接投影**到视图平面（不走 HLR——倒扣面通常正是看不见的那一面，
        HLR 会把它们全藏掉）。返回 {"loops":[{"points","n","closed","face_index","area"}],
        "area", "analytic_area", "faces", "count", "bbox", "view":{"normal","u","v"}}。
        points 是视图坐标 (u,v)，基线取世界原点；area = Σ 各环面积（绝对值，面在视图里互相遮挡会重复计），
        net_area 走 k_loops_area 的带符号嵌套（多个独立面混排时可能互相抵消，只作参考），
        analytic_area = Σ 面面积·|n·d|（真实投影面积上限，和 area 差得远说明这些面在视图里重叠）。
        style 给 dict（{"color","width","dash","labels"}，缺省 #e03131 / 0.6 / None / False）时，
        返回值只**增加**两个字段：style = 规整后的样式、labels = 每个环的面积加权形心
        [{face_index, loop_index, u, v, area}]（labels=True 才填，画引线标注用）。不给 style 就
        和上一版完全一样，已有字段一个不动。
        """
        rows = self.k_draft_faces(shape, direction, min_deg)
        want = {"undercut"} | ({"parting"} if include_parting else set())
        want_idx = set(r["face_index"] for r in rows if r["issue"] in want)
        dvec = direction
        if isinstance(dvec, str):
            dm = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
                  "iso": [1.0, 1.0, 1.0]}
            key = dvec.strip().lower()
            if key not in dm:
                raise KernelError("PARAM_INVALID",
                                  "undercut_outline direction must be x|y|z|iso or [x,y,z]")
            dvec = dm[key]
        nv, uu, vv = self._basis(dvec)
        loops = []
        analytic = 0.0
        for it in self.topo(shape).items:
            if it.kind != "face" or it.idx not in want_idx:
                continue
            nrm = it.normal or [0.0, 0.0, 0.0]
            if it.area:
                analytic += float(it.area) * abs(sum(nrm[i] * nv[i] for i in range(3)))
            we = TopExp_Explorer(it.handle, TopAbs_WIRE)
            while we.More():
                try:
                    pts = self._sample_wire(TopoDS.Wire(we.Current()), max(float(tol), 1e-3))
                except Exception:
                    pts = []
                we.Next()
                uv = []
                for p in pts:
                    q = [round(sum(p[i] * uu[i] for i in range(3)), 3),
                         round(sum(p[i] * vv[i] for i in range(3)), 3)]
                    if not uv or abs(q[0] - uv[-1][0]) + abs(q[1] - uv[-1][1]) > 1e-9:
                        uv.append(q)
                if len(uv) < 3:
                    continue
                closed = (abs(uv[0][0] - uv[-1][0]) + abs(uv[0][1] - uv[-1][1])) < 1e-6
                if not closed:
                    uv.append(list(uv[0]))
                    closed = True
                if len(uv) > int(max_points):
                    step = max(1, len(uv) // int(max_points))
                    uv = uv[::step]
                    if uv[-1] != uv[0]:
                        uv.append(list(uv[0]))
                s = 0.0
                for i in range(len(uv) - 1):
                    s += uv[i][0] * uv[i + 1][1] - uv[i + 1][0] * uv[i][1]
                loops.append({"points": uv, "n": len(uv), "closed": closed,
                              "face_index": it.idx, "area": round(abs(s) * 0.5, 4)})
        gross = sum(lp["area"] for lp in loops)
        out = {"loops": loops, "count": len(loops),
               "faces": sorted(want_idx), "area": round(gross, 4),
               "net_area": round(self.k_loops_area(loops), 4),
               "analytic_area": round(analytic, 4), "open": 0,
               "view": {"normal": [round(x, 6) for x in nv],
                        "u": [round(x, 6) for x in uu],
                        "v": [round(x, 6) for x in vv]},
               "direction": direction, "min_deg": abs(float(min_deg))}
        if loops:
            out["bbox"] = self.k_loops_bbox(out)
        else:
            out["bbox"] = None
        if style is not None:
            st = self._undercut_style(style)
            out["style"] = st
            out["labels"] = [{"face_index": lp["face_index"], "loop_index": i,
                              "u": round(p[0], 3), "v": round(p[1], 3), "area": lp["area"]}
                             for i, lp in enumerate(loops)
                             for p in [self._poly_centroid(lp["points"])]] \
                if st["labels"] else []
        return out

    def _undercut_style(self, style):
        """style 规整成 SVG 能直接吃的字段：缺省色/线宽在这里定，别让每个前端各写一套。"""
        if not isinstance(style, dict):
            raise KernelError("PARAM_INVALID", "undercut_outline: style 要的是 dict")
        w = float(style.get("width", 0.6))
        if w <= 0:
            raise KernelError("PARAM_INVALID", "undercut_outline: style.width 要 > 0")
        col = style.get("color", "#e03131")
        if not isinstance(col, str) or not col.strip():
            raise KernelError("PARAM_INVALID", "undercut_outline: style.color 要是一个颜色字符串")
        dash = style.get("dash")
        if dash is not None and not isinstance(dash, (str, list, tuple)):
            raise KernelError("PARAM_INVALID",
                              "undercut_outline: style.dash 只能是字符串/数组/None")
        return {"color": col.strip(), "width": round(w, 4),
                "dash": list(dash) if isinstance(dash, (list, tuple)) else dash,
                "labels": bool(style.get("labels", False))}

    @staticmethod
    def _poly_centroid(pts):
        """闭合折线的面积加权形心；退化（面积≈0 的细长环）退回顶点均值，别返回 NaN。"""
        a = s = t = 0.0
        for i in range(len(pts) - 1):
            cr = pts[i][0] * pts[i + 1][1] - pts[i + 1][0] * pts[i][1]
            a += cr
            s += (pts[i][0] + pts[i + 1][0]) * cr
            t += (pts[i][1] + pts[i + 1][1]) * cr
        if abs(a) < 1e-9:
            return (sum(q[0] for q in pts) / float(len(pts)),
                    sum(q[1] for q in pts) / float(len(pts)))
        return (s / (3.0 * a), t / (3.0 * a))

    K_THREAD_SEG_PER_TURN = 24       # 螺旋线每圈插值点数（过点插值，24 点半径误差 <0.1 µm）
    K_THREAD_EDGE_TURNS = 1.0        # 脊柱每条边跨几圈：>1 圈时 OCCT 布尔会整口不吃（实测）
    K_THREAD_MAX_TURNS = 40          # 单次最多扫几圈（PipeShell + 布尔成本随圈数线性涨）
    K_THREAD_MIN_CUT_RATIO = 0.6     # 实切体积 / 解析预估，低于它就判定这次布尔没吃上

    def _helix_wire(self, center, axis, radius, pitch, u_from, u_to, z0=0.0, phase=0.0):
        """螺旋线（u 以「圈」为单位：θ = phase + 2πu，z = z0 + P·u）→ TopoDS_Wire。

        两件事都是踩出来的：
        1) 用 GeomAPI_Interpolate 过点插值，不用 Geom_BSplineCurve 自己铺极点——后者在这套绑定里
           是近似不是插值，12 点/圈时半径缩水 4.5%（3.408 vs 3.568），牙型直接切偏。
           点集数组是 OCP.collections.HArray1_gp_Pnt（TColgp 在这个 wheel 里是空的）。
        2) 曲线按 K_THREAD_EDGE_TURNS 圈切成多条边再成环：一整条 10 圈长的边扫出来的面，
           OCCT 的布尔会「做完但什么都没切」（removed=0.000）；每圈一条边后 removed 分毫不差
           且快了 25%。边与边同属一条曲线，顶点天然重合，Wire 直接成链。
        """
        from OCP.GeomAPI import GeomAPI_Interpolate
        from OCP.collections import HArray1_gp_Pnt
        nv, uu, vv = self._basis(axis)
        npt = max(6, int(self.K_THREAD_SEG_PER_TURN))
        span = u_to - u_from
        n = max(2, int(round(span * npt)))
        arr = HArray1_gp_Pnt(1, n + 1)
        for i in range(n + 1):
            u = u_from + span * i / float(n)
            th = phase + 2.0 * math.pi * u
            z = z0 + pitch * u
            co, si = math.cos(th), math.sin(th)
            arr.SetValue(i + 1, gp_Pnt(*[center[j] + radius * (co * uu[j] + si * vv[j])
                                         + z * nv[j] for j in range(3)]))
        pl = GeomAPI_Interpolate(arr, False, 1e-7)
        pl.Perform()
        if not pl.IsDone():
            raise KernelError("GEOM_FAILED", "thread_cut: 螺旋线插值失败")
        crv = pl.Curve()
        t0, t1 = crv.FirstParameter(), crv.LastParameter()
        nseg = max(1, int(math.ceil(span / max(0.25, float(self.K_THREAD_EDGE_TURNS)))))
        mk = BRepBuilderAPI_MakeWire()
        for i in range(nseg):
            mk.Add(BRepBuilderAPI_MakeEdge(
                crv, t0 + (t1 - t0) * i / nseg, t0 + (t1 - t0) * (i + 1) / nseg).Edge())
        mk.Build()
        if not mk.IsDone():
            raise KernelError("GEOM_FAILED", "thread_cut: 螺旋线成环失败（%d 段）" % nseg)
        return mk.Wire()

    def _thread_tool(self, center, axis, pitch, r_in, r_out, u_from, u_to, z0=0.0, phase=0.0):
        """在螺旋区间 [u_from, u_to]（圈）上扫出 60° 三角牙型实体；截面必须横跨螺旋线半径。"""
        from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
        nv, uu, vv = self._basis(axis)
        r_sp = 0.5 * (r_in + r_out)
        w = (r_out - r_in) * math.tan(math.radians(30.0))
        spine = self._helix_wire(center, axis, r_sp, pitch, u_from, u_to, z0=z0, phase=phase)
        th0 = phase + 2.0 * math.pi * u_from
        z_at = z0 + pitch * u_from
        co, si = math.cos(th0), math.sin(th0)
        prof = BRepBuilderAPI_MakePolygon()
        for rr, zz in ((r_in, -w), (r_out, 0.0), (r_in, w)):
            prof.Add(gp_Pnt(*[center[i] + rr * (co * uu[i] + si * vv[i]) + (z_at + zz) * nv[i]
                              for i in range(3)]))
        prof.Close()
        pw = prof.Wire()
        ne, ex = 0, TopExp_Explorer(pw, TopAbs_EDGE)
        while ex.More():
            ne += 1
            ex.Next()
        if ne != 3:
            raise KernelError("GEOM_FAILED", "thread_cut: 牙型三角形没闭合（%d 条边）" % ne)
        ps = BRepOffsetAPI_MakePipeShell(spine)
        ps.SetMode(True)                     # Frenet 标架：螺旋线的法向指向轴线，牙型才留在轴面里
        ps.Add(pw, False)                    # WithContact=False：截面待在我给的位置，别被平移到路径上
        ps.Build()
        if not ps.IsDone():
            raise KernelError("GEOM_FAILED",
                              "thread_cut: 螺旋扫掠失败（%.1f~%.1f 圈）" % (u_from, u_to))
        ps.MakeSolid()
        return ps.Shape()

    def k_thread_cut(self, shape, center, axis=(0, 0, 1), spec="M8x1.25", depth=None,
                     through=True, root_radius=None, major_radius=None, phase=0.0,
                     relief=None, relief_end="start"):
        """真螺旋切削：沿 BSpline 螺旋线扫掠 ISO 三角牙型切内螺纹，返回新 Shape。

        center        孔轴上的参考点（一般给入刀端孔心），螺纹位置由它 + axis 定
        axis          孔轴方向，默认 +Z
        spec          "M8" / "M8x1.25"；螺距 P → 牙高 H = 0.866025·P
        through=True  自动吃该轴上已钻好的孔：螺纹铺满孔的轴向区间（两端各让一个 P），
                      没找到孔就退化成量零件沿轴包围盒厚度
        through=False 盲孔：从 center 沿 −axis 量 depth（depth 必填 > 0）
        root_radius   牙底半径；默认取自动找到的孔半径，再退 ISO 底孔表 d − 1.0825·P
        major_radius  牙顶半径；默认 = 公称半径 d/2（攻到完整大径），切削深度封顶 0.541·H
        牙型          简化 60° 三角，不做强度/牙型完整度校核。截面横跨螺旋线半径
                      （r_in < r_spine < r_out）保证 PipeShell 接得上；r_in 再往孔心收
                      min(0.2P, 0.15r)，让刀具和孔壁有重叠、布尔不产生缝。
        可靠性        OCP 7.9 的布尔对「长螺旋扫掠面」是抖动的：实测 z0 只差 0.3 mm 就会从
                      ratio=1.000 翻到 ratio=0.000（一口不吃）。所以这里每次切削都拿 Pappus 解析
                      预估自检，不吃就沿轴换相位重扫（最多 4 次），仍不行抛 GEOM_FAILED ——
                      绝不返回一个"看起来切了其实没切"的件。
        成本          每相位一次 PipeShell + 一次布尔：M8×10（9 圈）首相位命中约 1.3 s，
                      最坏 4 个相位约 5 s。慢就少给 depth，或干脆别开这个 op。
        附赠          self._last_thread_info = {pitch, turns, thread_len, root_radius,
                      major_radius, cut_depth, bore_found, z0, expected_removed, attempts,
                      removed_volume, ratio}；抛错时 attempts 里留着每个相位的失败现场。
        relief        可选 dict {"width": w, "depth": dp}：在螺纹收尾处再切一圈环形退刀槽
                      （半径 r_root+dp、轴向宽 w，车螺纹的标准做法）。relief_end="start" 落在
                      起刀端（盲孔 = 孔底，正是牙型刀退出去的那头），"end" 落在另一端，
                      "both" 两头都开。槽体积单独记 info["relief"]，**不并进 removed_volume**。
                      非法 relief 在进门时就被拒（_relief_dims），不会白跑 1~5 s 切削。
                      带宽会夹进零件轴向区间，两头重叠时合并成一条，此时 band_width / clamped
                      如实回给你（别拿 width 反推体积）。
        成本          螺纹本体 1~5 s；relief 再加一次布尔 + 4×12×6 打点：实测 M8×10 通孔
                      2.1 s → +1 端 5.2 s → both 两端 7.4 s（同一件、同一 spec）。别放进拖拽回调。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "thread_cut needs a non-empty shape")
        if relief is not None:
            self._relief_dims(relief, relief_end)
        d, p, key = self._thread_spec(spec)
        c = [float(v) for v in center]
        nv, uu, vv = self._basis(axis)
        vol_before = self.measure(shape)["volume"]
        mb = self.measure(shape)["bbox"]
        bore_r, bore_lo, bore_hi = None, None, None
        from OCP.BRepClass3d import BRepClass3d_SolidClassifier
        bclf = BRepClass3d_SolidClassifier(self._axis_solid(shape))
        for b in self._bore_faces(shape, 1e-4):
            dot = sum(b["dir"][i] * nv[i] for i in range(3))
            if abs(abs(dot) - 1.0) > 1e-6:
                continue
            off = [b["loc"][i] - c[i] for i in range(3)]
            perp = math.sqrt(max(0.0, sum(x * x for x in off)
                                 - sum(off[i] * b["dir"][i] for i in range(3)) ** 2))
            if perp > max(0.5 * p, 0.25 * b["r_max"]):
                continue
            tm = 0.5 * (b["t0"] + b["t1"])
            rr = 0.45 * (b["r_min"] + b["r_max"])
            bclf.Perform(gp_Pnt(*[b["loc"][i] + tm * b["dir"][i] + rr * uu[i]
                                  for i in range(3)]), 1e-6)
            if str(bclf.State()).endswith("TopAbs_IN"):
                # 这个柱面的半径内侧是材料 → 外圆/凸台，不是内孔。少了这一步，在管子（外径和
                # 内孔同轴）上切削会把外径当底孔：r_root=4.5 > 牙顶 4.0，报一句看不懂的 PARAM_INVALID。
                # 用 0.9×平均半径而不是轴心点判：套管的轴心是空的，轴心判据分不出内外圆。
                continue
            shift = sum(off[i] * nv[i] for i in range(3))
            s0 = shift + min(b["t0"], b["t1"]) * dot
            s1 = shift + max(b["t0"], b["t1"]) * dot
            if bore_r is None or b["r_max"] > bore_r:
                bore_r = b["r_max"]
            if bore_lo is None:
                bore_lo, bore_hi = min(s0, s1), max(s0, s1)
            else:
                bore_lo, bore_hi = min(bore_lo, min(s0, s1)), max(bore_hi, max(s0, s1))
        if root_radius:
            r_root = float(root_radius)
        elif bore_r:
            r_root = bore_r
        else:
            r_root = 0.5 * (self.K_TAP_DRILL.get(key) or (d - p))
        r_maj = float(major_radius) if major_radius else 0.5 * d
        if r_maj <= r_root + 1e-9:
            raise KernelError("PARAM_INVALID",
                              "thread_cut: 牙顶半径 %g 没超过牙底 %g（孔钻大了还是 spec 写错了？）"
                              % (round(r_maj, 4), round(r_root, 4)))
        h = 0.866025 * p
        cut = min(r_maj - r_root, 0.541 * h)
        if cut <= 1e-9:
            raise KernelError("PARAM_INVALID", "thread_cut: 切削深度算出来是 0")
        r_out = r_root + cut
        if through:
            # 起刀/退刀各让半个螺距：让刀柄两端都落在孔外，但别伸太远——实测超出一个整螺距时
            # OCP 的布尔更容易一口不吃（见下面 plans 的抖动重试）。
            if bore_lo is not None:
                z0, ln = bore_lo - 0.5 * p, (bore_hi - bore_lo) + p
                mat_lo, mat_hi = bore_lo, bore_hi
            else:
                cs = [(mb[i], mb[j], mb[k]) for i in (0, 3) for j in (1, 4) for k in (2, 5)]
                ts = [sum((q[i] - c[i]) * nv[i] for i in range(3)) for q in cs]
                z0, ln = min(ts) - 0.5 * p, (max(ts) - min(ts)) + p
                mat_lo, mat_hi = min(ts), max(ts)
        else:
            if depth is None or float(depth) <= 0:
                raise KernelError("PARAM_INVALID", "thread_cut: 盲孔（through=False）必须给 depth>0")
            ln = float(depth)
            z0, mat_lo, mat_hi = -ln, -ln, 0.0
        turns = max(1, min(int(self.K_THREAD_MAX_TURNS), int(math.ceil(ln / p))))
        r_in = r_root - min(0.2 * p, 0.15 * r_root)
        # 解析预估（Pappus）：只有牙底以外那截三角在啃材料，以内是已有的孔
        w = (r_out - r_in) * math.tan(math.radians(30.0))
        hw = w * (r_out - r_root) / (r_out - r_in)
        per_turn = 2.0 * math.pi * ((2.0 * r_root + r_out) / 3.0) * hw * (r_out - r_root)

        def in_len(a, b):
            lo, hi = max(z0 + p * a, mat_lo), min(z0 + p * b, mat_hi)
            return max(0.0, hi - lo)

        expect = per_turn * in_len(0.0, turns) / p
        if expect <= 1e-9:
            raise KernelError("PARAM_INVALID",
                              "thread_cut: 螺纹区间 %g..%g 和零件没有重叠（center/axis 给错了？）"
                              % (round(z0, 4), round(z0 + turns * p, 4)))
        # OCP 7.9 的布尔对长螺旋面是「要么分毫不差、要么一口不吃」的抖动：实测 z0 差 0.3 mm
        # 就从 ratio=1.000 翻到 ratio=0.000。所以失败时沿轴抖几个相位重扫，每次都用 Pappus 自检。
        plans = [(z0, turns)] + [(z0 + j * p, turns + 1) for j in (0.5, -0.5, 1.0)]
        info = {"spec": spec, "nominal_diameter": d, "pitch": p, "turns": turns,
                "thread_len": round(ln, 4), "h_max": round(h, 4), "cut_depth": round(cut, 4),
                "root_radius": round(r_root, 4), "major_radius": round(r_out, 4),
                "bore_found": bool(bore_r), "z0": round(z0, 4),
                "expected_removed": round(expect, 4), "attempts": [], "removed_volume": None}
        self._last_thread_info = info
        last_err = None
        for za, tu in plans:
            rec = {"z0": round(za, 4), "turns": tu}
            try:
                tool = self._thread_tool(c, axis, p, r_in, r_out, 0.0, float(tu), z0=za, phase=phase)
                rec["tool_volume"] = round(self.measure(tool)["volume"], 3)
                nxt = self.boolean("subtract", shape, tool)
                rec["removed"] = round(vol_before - self.measure(nxt)["volume"], 4)
            except KernelError as ex:
                rec["error"] = "%s: %s" % (getattr(ex, "code", ""), str(ex)[:60])
                last_err = rec["error"]
                info["attempts"].append(rec)
                continue
            info["attempts"].append(rec)
            if rec["removed"] >= float(self.K_THREAD_MIN_CUT_RATIO) * expect:
                info.update({"removed_volume": rec["removed"],
                             "ratio": round(rec["removed"] / expect, 4),
                             "z0": round(za, 4), "turns": tu})
                if relief is None:
                    return nxt
                return self._thread_relief(nxt, info, c, axis, r_root,
                                           (za, za + tu * p), (mat_lo, mat_hi),
                                           relief, relief_end)
            last_err = "切除 %.3f / 预估 %.3f（比例 %.2f）" % (
                rec["removed"], expect, rec["removed"] / expect if expect else 0.0)
        raise KernelError("GEOM_FAILED",
                          "thread_cut: %d 次螺旋切削都被 OCCT 布尔吃空（%s）；"
                          "depth 短一半，或改走 k_thread_engagement 的当量校核"
                          % (len(plans), last_err))

    def _relief_dims(self, relief, end):
        """relief 参数只在这里解析一次：k_thread_cut 进门就调它，别等 1~5 s 切削跑完才报参数错。"""
        if not isinstance(relief, dict):
            raise KernelError("PARAM_INVALID",
                              "thread_cut: relief 要的是 {'width':.., 'depth':..}")
        try:
            wd, dp = float(relief["width"]), float(relief["depth"])
        except (KeyError, TypeError, ValueError):
            raise KernelError("PARAM_INVALID", "thread_cut: relief 缺 width/depth 或不是数字")
        if wd <= 0 or dp <= 0:
            raise KernelError("PARAM_INVALID",
                              "thread_cut: relief 的 width/depth 都要 > 0（给到 %g/%g）" % (wd, dp))
        if end not in ("start", "end", "both"):
            raise KernelError("PARAM_INVALID", "thread_cut: relief_end 只能是 start|end|both")
        return wd, dp, end

    def _thread_relief(self, shape, info, center, axis, r_root, span, mat, relief, end):
        """螺纹收尾的环形退刀槽：半径 r_root+depth、轴向宽 width；体积单独记账，不并进牙型切削。

        槽先按选定的端头摆，再夹进零件的轴向区间（through 的起刀点在实体外半个螺距，不夹就切空气）。
        预估体积走 SolidClassifier 在环形区打 4×12×6 点估材料占比：薄壁件上槽会打通外圆，
        解析环体积在这类件上必然高估，先估再校核才敢把件返回。
        """
        from OCP.BRepClass3d import BRepClass3d_SolidClassifier
        wd, dp, end = self._relief_dims(relief, end)
        nv, uu, vv = self._basis(axis)
        z0, z1 = min(span), max(span)
        mlo, mhi = min(mat), max(mat)
        if mhi - mlo <= 1e-9:
            raise KernelError("PARAM_INVALID",
                              "thread_cut: 零件沿轴厚度是 0，退刀槽没地方放")
        ends = [True] if end == "start" else ([False] if end == "end" else [True, False])
        raw = []
        for at_start in ends:
            base = z0 if at_start else z1 - wd
            a = min(max(base, mlo), max(mlo, mhi - wd))   # 起刀点在实体外时把带拉回零件内
            raw.append((a, min(a + wd, mhi)))             # 宽超出板厚就按材料截断，别报 [0,100] 这种假带
        raw.sort()
        bands = []
        for a, b in raw:
            if b - a <= 1e-9:
                continue
            if bands and a <= bands[-1][1] + 1e-9:        # 薄件 both 两头会重叠，合成一条再记账
                bands[-1] = (bands[-1][0], max(bands[-1][1], b))
            else:
                bands.append((a, b))
        if not bands:
            raise KernelError("PARAM_INVALID",
                              "thread_cut: 退刀槽落在零件轴向区间外（%.3f..%.3f 里没材料）" % (mlo, mhi))
        bands = [(round(a, 4), round(b, 4)) for a, b in bands]
        clamped = any(abs((b - a) - wd) > 1e-6 for a, b in bands)   # 截断或合并过 → 带宽不等于请求宽
        r_o = r_root + dp
        tools = []
        for a, b in bands:
            mk = BRepPrimAPI_MakeCylinder(
                gp_Ax2(gp_Pnt(*[center[i] + a * nv[i] for i in range(3)]), gp_Dir(*nv)), r_o, b - a)
            mk.Build()            # 这个绑定里 (ax2, r, h) 构造不会自动 Build，IsDone 一直是 False
            if not mk.IsDone():
                raise KernelError("GEOM_FAILED",
                                  "thread_cut: 退刀槽圆柱没建出来（%.3f..%.3f）" % (a, b))
            tools.append(mk.Shape())
        clf = BRepClass3d_SolidClassifier(self._axis_solid(shape))
        hit = tot = 0
        for a, b in bands:
            for i in range(4):
                rr = r_root + (i + 0.5) * dp / 4.0
                for j in range(12):
                    th = 2.0 * math.pi * j / 12.0
                    co, si = math.cos(th), math.sin(th)
                    for q in range(6):
                        zz = a + (b - a) * (q + 0.5) / 6.0
                        clf.Perform(gp_Pnt(*[center[k] + rr * (co * uu[k] + si * vv[k])
                                             + zz * nv[k] for k in range(3)]), 1e-6)
                        tot += 1
                        hit += 1 if str(clf.State()).endswith("TopAbs_IN") else 0
        vol_before = self.measure(shape)["volume"]
        nxt = (self.boolean("subtract", shape, tools[0]) if len(tools) == 1
               else self.cut_many(shape, tools))
        removed = round(vol_before - self.measure(nxt)["volume"], 4)
        ideal = math.pi * (r_o * r_o - r_root * r_root) * sum(b - a for a, b in bands)
        frac = hit / float(max(1, tot))
        expected = round(ideal * frac, 4)
        info["relief"] = {"width": round(wd, 4), "depth": round(dp, 4), "end": end,
                          "r_root": round(r_root, 4), "r_out": round(r_o, 4),
                          "bands": [[a, b] for a, b in bands],
                          "band_width": [round(b - a, 4) for a, b in bands], "clamped": clamped,
                          "z_relative_to_center": True,
                          "volume": removed, "expected": expected,
                          "ideal_annulus": round(ideal, 4), "material_fraction": round(frac, 4)}
        if expected <= 1e-9:
            raise KernelError("PARAM_INVALID",
                              "thread_cut: 退刀槽区间 %.3f..%.3f 里没有材料（壁厚比 relief.depth "
                              "还薄，还是槽跑到零件外了）" % (bands[0][0], bands[0][1]))
        if removed < 0.5 * expected:
            raise KernelError("GEOM_FAILED",
                              "thread_cut: 退刀槽布尔没吃上（实切 %.3f / 预估 %.3f）"
                              % (removed, expected))
        return nxt


    # ------------------------------------------------------------ 分型线（Qoder，2026-12-02 第14轮）
    K_PARTING_TOL_DEG = 0.5    # 切带判据 |n·d| ≤ sin(tol) 的默认角度（单位：度）

    def _parting_loops(self, edges, nv, uu, vv, tol, max_points):
        """边集 → ConnectEdgesToWires 串链 → 采样 → 投到 (uu,vv)：{"loops": 闭环, "open": 开链}。

        不借 k_loops_from_edges：它取的是点的 (x,y)，抽拔方向不是 Z 时会投到错的平面上。
        """
        res = {"loops": [], "open": []}
        if not edges:
            return res
        seq = HSequence_TopoDS_Shape()
        for e in edges:
            seq.Append(e)
        ctol = min(1e-3, max(1e-4, float(tol) * 0.01))
        wires = ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(seq, ctol, False)
        for wi in range(1, wires.Length() + 1):
            try:
                pts = self._sample_wire(TopoDS.Wire(wires.Value(wi)), float(tol))
            except Exception:
                continue
            zs = [sum(p[i] * nv[i] for i in range(3)) for p in pts]
            uv = []
            for p in pts:
                q = [round(sum(p[i] * uu[i] for i in range(3)), 3),
                     round(sum(p[i] * vv[i] for i in range(3)), 3)]
                if not uv or abs(q[0] - uv[-1][0]) + abs(q[1] - uv[-1][1]) > 1e-9:
                    uv.append(q)
            if len(uv) < 3:
                continue
            if len(uv) > int(max_points):
                uv = uv[::max(1, len(uv) // int(max_points))]
            rec = {"points": uv, "n": len(uv), "closed": False,
                   "z_min": round(min(zs), 4), "z_max": round(max(zs), 4)}
            if (abs(uv[0][0] - uv[-1][0]) + abs(uv[0][1] - uv[-1][1])) < 1e-4:
                if uv[0] != uv[-1]:
                    uv.append(list(uv[0]))
                    rec["n"] = len(uv)
                s = 0.0
                for i in range(len(uv) - 1):
                    s += uv[i][0] * uv[i + 1][1] - uv[i + 1][0] * uv[i][1]
                rec["closed"] = True
                rec["area"] = round(abs(s) * 0.5, 4)
                rec["z"] = round(0.5 * (rec["z_min"] + rec["z_max"]), 4)
                rec["flat"] = (rec["z_max"] - rec["z_min"]) <= max(1e-6, 10.0 * ctol)
                us = [p[0] for p in uv]
                vs = [p[1] for p in uv]
                # 抽拔方向躺在某个面自己所在的平面里时，那个面的轮廓沿 d 看是一条线：
                # 环是真的（边确实在），投影面积却是 0。别让前端把这种环当成空环丢掉。
                rec["degenerate"] = bool(rec["area"] <= 1e-9
                                         and (max(us) - min(us)) + (max(vs) - min(vs)) > 1e-6)
                res["loops"].append(rec)
            else:
                rec["length"] = round(sum(
                    math.hypot(uv[i + 1][0] - uv[i][0], uv[i + 1][1] - uv[i][1])
                    for i in range(len(uv) - 1)), 4)
                res["open"].append(rec)
        res["loops"].sort(key=lambda r: -r["area"])
        return res

    def k_parting_line(self, shape, direction="z", tol=None, max_points=600, sample_tol=0.01):
        """分型线：沿抽拔方向找**切带**（法向 ⟂ d 的面），取只属于一个切带面的边界边串成环。

        direction    x|y|z|iso 或任意三元向量（与 k_undercut_outline 同口径，内部归一化）
        tol          切带判据 |n·d| ≤ sin(tol)，**单位是度**，默认 K_PARTING_TOL_DEG=0.5；(0, 45]
        返回         {"loops":[{"points","n","closed","area","z","z_min","z_max","flat",
                     "degenerate"}],
                     "open_chains":[{"points","n","closed","length","z_min","z_max"}],
                     "count","degenerate","area","net_area","bbox","faces","parting_faces",
                     "crossed_faces","dropped","plane_candidates","view":{"normal","u","v"},
                     "direction","tol_deg","sample_tol"}
                     loops 字段与 undercut_outline 对齐（同一张 SVG 配对叠），points 是视图 (u,v)。
        为什么用面不用边   B-rep 的**边没有法向**（只有相邻两个面各有），所以「法向垂直 d 的边」这个
                     说法在拓扑上不存在。改成：先按面法向定切带面集，再取**只被一个切带面用到**的边。
                     盒子沿 Z 抽拔 → 4 个侧壁是切带面，底 4 边 + 顶 4 边各归一个壁 → 2 个闭合方环；
                     4 条竖边被两个壁共享 = 带内棱 → 进 `dropped`，不会把环搅成一片。
        缝合边         圆柱侧面沿参数缝还有一条**只挂自己这一个面**的直边。它若被当成边界串进线集，
                     会把上下两条封口圆接成一条 8 字形 → 投影面积正好抵消成 0（看着像环丢了）。
                     所以 kept 还要求这条边两侧是**不同**的面（len(faces)≥2），缝合边进 `dropped`。
        曲面         轴 ∥ d 的圆柱整个是切带面（法向处处 ⟂ d）→ 它的两条封口圆就是分型线候选。
                     其余曲面（斜置圆柱、圆锥、球、自由面）的切带**从面内部穿过，那里根本没有边** →
                     列进 `crossed_faces` 明说，别当成"环丢了"；要那段的线请走 k_silhouette_view。
        plane_candidates  平的那条 loop 的轴向坐标 z（沿 d 量）。直壁件会给两个（如 [0, 10]）：
                     分型面还没定，两头都能分，这不是 bug。
        degenerate   抽拔方向**躺在某个面自己所在的平面里**时（盒子沿 [0,1,1] 抽，x=0/x=40 两面就是
                     这种情况），那个面的轮廓沿 d 看压成一条线：环是真的、面积是 0。这类环标
                     `degenerate=True`（顶层再给一个总数），前端别把它们当空环过滤掉，也别据此算面积。
        parting_faces     k_draft_faces 里 issue=="parting" 的面（朝抽模反向的端面），与既有口径配对用。
        """
        if shape is None or self._is_empty(shape):
            raise KernelError("PARAM_INVALID", "parting_line needs a non-empty shape")
        try:
            td = float(self.K_PARTING_TOL_DEG) if tol is None else float(tol)
        except (TypeError, ValueError):
            raise KernelError("PARAM_INVALID", "parting_line: tol 要是一个角度数值（度）")
        if not (0.0 < td <= 45.0) or math.isnan(td):
            raise KernelError("PARAM_INVALID",
                              "parting_line: tol 取 (0, 45] 度（给到 %r）" % (tol,))
        dvec = direction
        if isinstance(dvec, str):
            dm = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0], "z": [0.0, 0.0, 1.0],
                  "iso": [1.0, 1.0, 1.0]}
            key = dvec.strip().lower()
            if key not in dm:
                raise KernelError("PARAM_INVALID",
                                  "parting_line direction must be x|y|z|iso or [x,y,z]")
            dvec = dm[key]
        try:
            dv = [float(x) for x in dvec]
        except (TypeError, ValueError):
            raise KernelError("PARAM_INVALID", "parting_line: direction 要 x|y|z|iso 或 [x,y,z]")
        if len(dv) != 3:
            raise KernelError("PARAM_INVALID", "parting_line: direction 要三个分量")
        nv, uu, vv = self._basis(dv)
        st, ct = math.sin(math.radians(td)), math.cos(math.radians(td))
        rows = self.k_draft_faces(shape, dv, 0.0)
        belt = set()
        for r in rows:
            if not r["planar"] or r["normal"] is None:
                continue
            if abs(sum(r["normal"][i] * nv[i] for i in range(3))) <= st:
                belt.add(r["face_index"])
        crossed = []
        for it in self.topo(shape).items:                       # 不走 _bore_faces：它只登记圆柱/锥面，
            if it.kind != "face" or it.idx in belt:             # 球面/自由面根本不在里面，会被当成没曲面
                continue
            if it.geom == "plane":                              # 平面要么已是切带（法向 ⟂ d），
                continue                                        # 要么是极帽，谈不上"切带穿过内部"
            if it.geom != "cylinder":
                crossed.append(it.idx)                          # 圆锥/球/环面/自由面：切带穿面内部
                continue
            try:
                dv2 = BRepAdaptor_Surface(it.handle).Cylinder().Axis().Direction()
            except Exception:
                crossed.append(it.idx)
                continue
            if abs(dv2.X() * nv[0] + dv2.Y() * nv[1] + dv2.Z() * nv[2]) >= ct:
                belt.add(it.idx)                                # 轴 ∥ d 的圆柱整面都是切带
            else:
                crossed.append(it.idx)
        adj = {}
        for it in self.topo(shape).items:
            if it.kind != "face":
                continue
            in_belt = it.idx in belt
            ex = TopExp_Explorer(it.handle, TopAbs_EDGE)
            while ex.More():
                e = TopoDS.Edge(ex.Current())
                ex.Next()
                try:
                    idn = self.k_ident_key(self.k_edge_ident(e))
                except Exception:
                    continue
                rec = adj.get(idn)
                if rec is None:
                    adj[idn] = [set([it.idx]), e, set([it.idx]) if in_belt else set()]
                else:
                    rec[0].add(it.idx)
                    if in_belt:
                        rec[2].add(it.idx)
        # 分型线边 = 至少一边是切带面，且两侧面不同（缝合边只挂一个面，不是边界）且只有一侧是切带面
        touch = [v for v in adj.values() if v[2]]
        kept = [v[1] for v in touch if len(v[0]) >= 2 and len(v[2]) == 1]
        got = self._parting_loops(kept, nv, uu, vv, float(sample_tol), max_points)
        loops = got["loops"]
        out = {"loops": loops, "open_chains": got["open"], "count": len(loops),
               "degenerate": sum(1 for lp in loops if lp.get("degenerate")),
               "area": round(sum(lp["area"] for lp in loops), 4),
               "net_area": round(self.k_loops_area(loops), 4),
               "faces": sorted(belt),
               "parting_faces": [r["face_index"] for r in rows if r["issue"] == "parting"],
               "crossed_faces": sorted(set(crossed)), "dropped": len(touch) - len(kept),
               "plane_candidates": sorted({lp["z"] for lp in loops if lp["flat"]}),
               "view": {"normal": [round(x, 6) for x in nv],
                        "u": [round(x, 6) for x in uu], "v": [round(x, 6) for x in vv]},
               "direction": direction, "tol_deg": round(td, 4),
               "sample_tol": round(float(sample_tol), 6)}
        out["bbox"] = self.k_loops_bbox(out) if loops else None
        return out

    # ------------------------------------------------------------ GB/T 193·ISO 724 粗牙螺纹表（Qoder，2026-12-02）
    # 纯数据，不改上面任何逻辑。pitch = GB/T 193（ISO 261）首选系列粗牙；minor = ISO 724 基本小径
    # d1 = d − 1.082532·P；tap = 手册攻丝底孔（≈75% 牙高，M8→6.8）。键与 K_THREAD_COARSE / K_TAP_DRILL
    # 同口径（"%g" 的公称直径，不带 M），可逐项对差。只覆盖 M3–M24：M2/M2.5/M27–M36、M9 和细牙系列不在本表。
    K_THREAD_TABLE_GB = {
        "3": {"pitch": 0.5, "minor": 2.4587, "tap": 2.5},
        "3.5": {"pitch": 0.6, "minor": 2.8505, "tap": 2.9},
        "4": {"pitch": 0.7, "minor": 3.2422, "tap": 3.3},
        "5": {"pitch": 0.8, "minor": 4.1340, "tap": 4.2},
        "6": {"pitch": 1.0, "minor": 4.9175, "tap": 5.0},
        "7": {"pitch": 1.0, "minor": 5.9175, "tap": 6.0},
        "8": {"pitch": 1.25, "minor": 6.6468, "tap": 6.8},
        "10": {"pitch": 1.5, "minor": 8.3762, "tap": 8.5},
        "11": {"pitch": 1.5, "minor": 9.3762, "tap": 9.5},
        "12": {"pitch": 1.75, "minor": 10.1056, "tap": 10.2},
        "14": {"pitch": 2.0, "minor": 11.8349, "tap": 12.0},
        "16": {"pitch": 2.0, "minor": 13.8349, "tap": 14.0},
        "18": {"pitch": 2.5, "minor": 15.2937, "tap": 15.5},
        "20": {"pitch": 2.5, "minor": 17.2937, "tap": 17.5},
        "22": {"pitch": 2.5, "minor": 19.2937, "tap": 19.5},
        "24": {"pitch": 3.0, "minor": 20.7524, "tap": 21.0},
    }

    # 单一真源接线（DSH，2026-12-03）：旧表按 GB 表校平；M3.5 的 2.9 补进 K_TAP_DRILL。
    # 缺省螺距 / 小径 / 攻丝底孔一律先读本表，不让两套精度口径并存。
    for _gb_key, _gb_row in K_THREAD_TABLE_GB.items():
        K_THREAD_COARSE[_gb_key] = _gb_row["pitch"]
        K_TAP_DRILL.setdefault(_gb_key, _gb_row["tap"])

    def _thread_row(self, key):
        """GB 表行（没有就 None）：pitch/minor/tap 三件一起拿。"""
        row = self.K_THREAD_TABLE_GB.get(str(key))
        return dict(row) if row else None

    K_COMPARE_MAX_POINTS = 4000       # 双向对测的采样点总量上限（单侧取一半）
    K_COMPARE_FACE_ANGLE_DEG = 8.0    # 面配对的法向夹角容差（度）

    def _cmp_normal(self, face, known=None):
        """面代表法向。平面用 _face_item 已算好的轴（known），曲面取 UV 中点。
        与 _face_item 同约定：Orientation()==REVERSED 取反，否则底面报 +Z、配对全错位。"""
        if known:
            return tuple(known)
        try:
            ad = BRepAdaptor_Surface(face)
            if ad.GetType() == GeomAbs_Plane:
                ax = ad.Plane().Axis().Direction()
                n = (ax.X(), ax.Y(), ax.Z())
            else:
                u = 0.5 * (ad.FirstUParameter() + ad.LastUParameter())
                v = 0.5 * (ad.FirstVParameter() + ad.LastVParameter())
                pr = BRepLProp_SLProps(ad, u, v, 1, 1e-7)
                if not pr.IsNormalDefined():
                    return None
                nn = pr.Normal()
                n = (nn.X(), nn.Y(), nn.Z())
            if face.Orientation() == TopAbs_REVERSED:
                n = (-n[0], -n[1], -n[2])
            return n
        except Exception:
            return None

    def _one_solid(self, shape):
        """取唯一的 TopoDS_Solid：分类器只吃实体，布尔结果常常是 compound。
        没有实体或有多个实体就返回 None（调用方据此放弃剔除，宁可少剔也不误杀）。"""
        try:
            exp = TopExp_Explorer(shape, TopAbs_SOLID)
            if not exp.More():
                return None
            first = TopoDS.Solid(exp.Current())
            exp.Next()
            return None if exp.More() else first
        except Exception:
            return None

    def _cmp_surface_points(self, items, n_side, solid=None):
        """按面积把采样点摊到各面的 UV 网格上（取单元中心，避开边界），返回
        (gp_Pnt 列表, 跳过面数, 剔除点数)。BRepAdaptor_Surface 没有 Bounds，用
        First/Last{U,V}Parameter。
        UV 参数域是未裁剪的矩形：带孔、带裁边的面会在材料外面取到幽灵点，同一个 STEP 自比对
        因此能报出 25.96 的偏差。所以每个点再过一遍所属实体的 3D 分类器——真在边界面上才是
        ON，落到体内或体外都剔掉。solid 传 None（非闭合、多个实体、分类器不可用）时不剔，
        如实把剔除数报成 0 并由 sampled 反映覆盖不足。
        不要改成用三角网格节点取点：OCC 给平面的是最小网格（4 个角点），面再大也采不到内部，
        ⌀8 的通孔会被算成 0 偏差——低估比高估危险，这个方向错不得。"""
        from OCP.BRepClass3d import BRepClass3d_SolidClassifier
        from OCP.TopAbs import TopAbs_IN, TopAbs_ON, TopAbs_OUT
        faces = [it for it in items if it.kind == "face" and it.handle is not None]
        areas, tot = [], 0.0
        for it in faces:
            ar = it.area if (it.area and it.area > 0.0) else 0.0
            areas.append(ar)
            tot += ar
        if n_side <= 0 or tot <= 0.0 or not faces:
            return [], len(faces), 0
        cls_ok = False
        if solid is not None:
            try:
                BRepClass3d_SolidClassifier(solid, gp_Pnt(0.0, 0.0, 0.0), 1e-6)
                cls_ok = True
            except Exception:
                cls_ok = False

        def _keep(pt):
            if not cls_ok:
                return True
            try:
                return BRepClass3d_SolidClassifier(solid, pt, 1e-6).State() == TopAbs_ON
            except Exception:
                return True

        pts, rejected, skipped = [], 0, 0
        for it, ar in zip(faces, areas):
            if ar <= 0.0:
                skipped += 1
                continue
            cnt = int(round(n_side * ar / tot))
            if cnt <= 0:
                skipped += 1
                continue
            k = max(1, int(math.ceil(math.sqrt(cnt))))
            try:
                ad = BRepAdaptor_Surface(it.handle)
                u0, u1 = ad.FirstUParameter(), ad.LastUParameter()
                v0, v1 = ad.FirstVParameter(), ad.LastVParameter()
            except Exception:
                skipped += 1
                continue
            if not (math.isfinite(u1 - u0) and math.isfinite(v1 - v0)) or u1 <= u0 or v1 <= v0:
                skipped += 1
                continue
            got = 0
            for i in range(k):
                uu = u0 + (u1 - u0) * (i + 0.5) / k
                for j in range(k):
                    vv = v0 + (v1 - v0) * (j + 0.5) / k
                    try:
                        p = ad.Value(uu, vv)
                    except Exception:
                        continue
                    if _keep(p):
                        pts.append(p)
                        got += 1
                    else:
                        rejected += 1
            if got == 0:
                skipped += 1
        return pts, skipped, rejected

    def _cmp_dir(self, pts, other):
        """单向：pts 每个点到 other 的最短距离，返回 (最大, 平均, 命中点数)。
        必须「点 vs 整体」求极值。本绑定里「点 vs 单个面」用的是面的**未裁剪** underlying
        surface：孔洞里的点明明离实体边界 0.0692，对底面却算成 0，偏差被抹平，判据当场作废。
        逐面包围盒剪枝因此不成立（试过，数值不等价，已撤回）；大件只能降 samples。"""
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
        worst = tot = 0.0
        cnt = 0
        for p in pts:
            try:
                d = BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(p).Vertex(), other)
                d.Perform()
                if not d.IsDone():
                    continue
                dd = d.Value()
            except Exception:
                continue
            worst = max(worst, dd)
            tot += dd
            cnt += 1
        return (worst if cnt else None), (tot / cnt if cnt else None), cnt

    def k_compare_shapes(self, a, b, samples=2000, tol=1e-3, method="volume+surface",
                         fast=False):
        """两份几何对账（STEP 重建件 vs 活模型）。只读：入口先 Copy 再算，OCCT 布尔会把
        容差/修复写回操作数，直接把活模型传进来就被污染。

        method  "volume" 只比体积/面积/包围盒/对称差；"volume+surface" 另做面配对 + 双向 Hausdorff。
        fast    独立开关（DSH #80 定线）：强制跳过 UV 采样与面配对，只留 体积/对称差/面积/
                包围盒/质心/面边计数。此时 identical 恒为 **None**（不是 false——快速路没资格
                判"是不是同一个件"），采样类字段（hausdorff/mean_dist/max_dist/dir_*_max/
                matched_faces/face_pairs_nearest/unmatched_faces_*/unmatched_detail_*/
                sampled/sample_count/samples_requested/faces_skipped/points_rejected）一律 None，
                并给 fast_skip_reason。保留对称差（两次布尔），121 面件实测约 3.3 s。
                fast 的 verdict 只从 match|near|differ 取，且 match 额外要求包围盒与质心对得上：
                一个搬走的件体积、面边计数全同，只看体积+计数就会假判 match（DSH 原始口径漏了
                这条，我补上，方向是少给假阳性）。布尔失败算不出对称差时最多给 near。
        tol     相对容差：体积/面积/单面面积按比值算，距离按 tol * 包围盒对角线 换算成绝对值 dtol。
        面配对键是 质心+面积+法向 —— 重建过的 TopoDS 之间 IsSame 不成立，不能用来判等。
        大件自动降采样，sampled/sample_count 如实报，不静默截断。
        verdict match=对称差相对体积 <= tol 且最大偏差 <= dtol 且面边计数相等（须真有距离数据）；
                volume_match = volume 档只核对了体积和拓扑计数，距离没测，不等于"两个件一样"；
                near = 对称差 <= max(1%, 30*tol) 且距离不反对；或布尔失败没算出对称差、只有距离小；
                其余 differ（体积差得远，距离再小也不给 near）。
        identical 只在证据齐全（跑过采样）时才可能为 true；volume 档恒为 false。
        采样口径：点取自各面 UV 参数域网格，再用实体 3D 分类器把不在真实边界上的幽灵点剔掉
        （UV 域是未裁剪矩形，带孔面会在孔里出点；同一个 STEP 自比对曾因此报出 25.96）。
        剔除数在 points_rejected 里，剔不到就 Hausdorff=0 的情况由 sampled 提示覆盖不足。
        判"是不是同一个件"要 symmetric_volume 和 hausdorff 一起看，不能只看体积：两份不同解释
        的件体积可以差到 2.5e-5（136708.44 vs 136705.06），但形状差 25mm。
        """
        if a is None or b is None:
            raise KernelError("PARAM_INVALID", "k_compare_shapes 需要两份几何")
        if method not in ("volume", "volume+surface"):
            raise KernelError("PARAM_INVALID",
                              f"method 只能是 volume / volume+surface，收到 {method!r}")
        try:
            tol = 1e-3 if tol is None else float(tol)
            samples = 2000 if samples is None else int(samples)
        except (TypeError, ValueError):
            raise KernelError("PARAM_INVALID", "samples 要整数、tol 要正数")
        if tol <= 0.0 or samples < 0:
            raise KernelError("PARAM_INVALID", "tol 必须 > 0，samples 必须 >= 0")

        ca = BRepBuilderAPI_Copy(a, True).Shape()
        cb = BRepBuilderAPI_Copy(b, True).Shape()
        ma, mb = self.measure(ca), self.measure(cb)
        ta, tb = self.topo(ca), self.topo(cb)
        fa = [it for it in ta.items if it.kind == "face"]
        fb = [it for it in tb.items if it.kind == "face"]
        ea = [it for it in ta.items if it.kind == "edge"]
        eb = [it for it in tb.items if it.kind == "edge"]
        va, vb = ma["volume"], mb["volume"]
        diag = max(math.dist(ma["bbox"][:3], ma["bbox"][3:]),
                   math.dist(mb["bbox"][:3], mb["bbox"][3:]), 1.0)
        dtol = tol * diag
        out = {"method": method, "tol": tol, "dist_tol": dtol, "diag": diag,
               "volume_a": va, "volume_b": vb, "volume_delta": va - vb,
               "volume_ratio": (va / vb) if vb else None,
               "area_a": ma["area"], "area_b": mb["area"],
               "area_delta": ma["area"] - mb["area"],
               "bbox_a": list(ma["bbox"]), "bbox_b": list(mb["bbox"]),
               "bbox_delta": [abs(x - y) for x, y in zip(ma["bbox"], mb["bbox"])],
               "centroid_a": list(ma["center"]), "centroid_b": list(mb["center"]),
               "centroid_delta": [x - y for x, y in zip(ma["center"], mb["center"])],
               "centroid_dist": math.dist(ma["center"], mb["center"]),
               "faces_a": len(fa), "faces_b": len(fb),
               "edges_a": len(ea), "edges_b": len(eb),
               # 键集恒定（DSH 侧直接取键）：没算的档一律 None，不要靠调用方判存在
               "hausdorff": None, "max_dist": None, "mean_dist": None,
               "dir_a_to_b_max": None, "dir_b_to_a_max": None,
               "matched_faces": None, "face_pairs_nearest": None,
               "unmatched_faces_a": None, "unmatched_faces_b": None,
               "unmatched_detail_a": None, "unmatched_detail_b": None,
               "fast": bool(fast), "fast_skip_reason": None}

        # 1) 双向 Hausdorff：A 面上的点找最近 B 面，反之亦然，两个方向的最大值取大
        #    volume 档不采样（曾经漏了这道闸，121 面的件光采样就要 122s，方法名骗人）
        haus = mean_d = None
        n_side = (max(0, min(samples, self.K_COMPARE_MAX_POINTS // 2))
                  if (method == "volume+surface" and not fast) else 0)
        pa, skip_a, rej_a = self._cmp_surface_points(ta.items, n_side, self._one_solid(ca))
        pb, skip_b, rej_b = self._cmp_surface_points(tb.items, n_side, self._one_solid(cb))
        n_req = 2 * n_side
        sampled = n_side > 0 and ((len(pa) + len(pb)) < n_req or skip_a > 0 or skip_b > 0
                                  or rej_a > 0 or rej_b > 0)
        out.update({"sampled": bool(sampled), "sample_count": len(pa) + len(pb),
                    "samples_requested": max(0, n_req), "faces_skipped": skip_a + skip_b,
                    "points_rejected": rej_a + rej_b})
        if pa or pb:
            wa, ma_, ca_ = self._cmp_dir(pa, cb)
            wb, mb_, cb_ = self._cmp_dir(pb, ca)
            out["dir_a_to_b_max"], out["dir_b_to_a_max"] = wa, wb
            out["hausdorff"] = haus = (max(wa or 0.0, wb or 0.0)
                                       if (wa is not None or wb is not None) else None)
            out["max_dist"] = haus
            den = ca_ + cb_
            out["mean_dist"] = mean_d = (((ma_ or 0.0) * ca_ + (mb_ or 0.0) * cb_) / den
                                         if den else None)

        # 2) 面配对（质心+面积+法向），只统计不判等；明细按面积降序取前 20
        out["unmatched_faces_a"] = out["unmatched_faces_b"] = None
        if method == "volume+surface" and not fast:
            cos_lim = math.cos(math.radians(self.K_COMPARE_FACE_ANGLE_DEG))
            used, pairs = set(), []
            for x in fa:
                nx = self._cmp_normal(x.handle, x.normal)
                best, bscore = None, None
                for j, y in enumerate(fb):
                    if j in used:
                        continue
                    if math.dist(x.centroid, y.centroid) > dtol:
                        continue
                    a1, a2 = x.area or 0.0, y.area or 0.0
                    if abs(a1 - a2) > tol * max(a1, a2, 1e-9):
                        continue
                    ny = self._cmp_normal(y.handle, y.normal)
                    if nx and ny:
                        dot = sum(u * w for u, w in zip(nx, ny))
                        if dot < cos_lim and dot > -cos_lim:
                            continue
                    sc = math.dist(x.centroid, y.centroid)
                    if bscore is None or sc < bscore:
                        best, bscore = j, sc
                if best is not None:
                    used.add(best)
                    pairs.append([x.idx, best, bscore])
            out["matched_faces"] = len(pairs)
            out["face_pairs_nearest"] = pairs[:20]
            hit_a = {p[0] for p in pairs}
            hit_b = {p[1] for p in pairs}
            out["unmatched_faces_a"] = len(fa) - len(pairs)
            out["unmatched_faces_b"] = len(fb) - len(pairs)

            def _detail(lst, hits):
                rows = [{"index": q.idx, "geom": q.geom, "area": q.area,
                         "centroid": list(q.centroid), "radius": q.radius}
                        for q in lst if q.idx not in hits]
                rows.sort(key=lambda r: -(r["area"] or 0.0))
                return rows[:20]

            out["unmatched_detail_a"] = _detail(fa, hit_a)
            out["unmatched_detail_b"] = _detail(fb, hit_b)

        # 3) 对称差体积：最硬的判据，放最后（布尔会脏 ca/cb，前面已经只读用完了）
        try:
            s1 = BRepAlgoAPI_Cut(BRepBuilderAPI_Copy(ca, True).Shape(), cb).Shape()
            s2 = BRepAlgoAPI_Cut(BRepBuilderAPI_Copy(cb, True).Shape(), ca).Shape()
            sym = self.measure(s1)["volume"] + self.measure(s2)["volume"]
        except Exception:
            sym = None
        out["symmetric_volume"] = sym
        rel = (sym / max(abs(va), abs(vb), 1e-9)) if sym is not None else None
        out["symmetric_volume_ratio"] = rel
        close = (rel is not None and rel <= tol
                 and (haus is None or haus <= dtol)
                 and out["faces_a"] == out["faces_b"] and out["edges_a"] == out["edges_b"]
                 and (out["matched_faces"] is None or (out["unmatched_faces_a"] == 0
                                                       and out["unmatched_faces_b"] == 0)))
        # 面数相等但配不上对，同样是结构差异：3D01-04 两版解释面数都是 121、体积只差
        # 2.5e-5，却有 5 对面配不上（孔的有无改变了环形面/顶面）。只看计数会误判 match。
        # 距离证据缺失时不许报 match：体积相同形状不同的件太常见了（3D01-04 两版解释
        # 对称差 3.4mm³=2.5e-5，hausdorff 却有 45mm）。identical 同理只算满证据的。
        out["identical"] = bool(close and haus is not None)
        if close:
            out["verdict"] = "match" if haus is not None else "volume_match"
        elif (rel is not None and rel <= max(0.01, 30.0 * tol)
              and (haus is None or haus <= 0.01 * diag)) or \
             (rel is None and haus is not None and haus <= 0.01 * diag):
            # 只有对称差也小（或布尔失败没算出对称差）才允许 near：距离小不代表料一样，
            # 采样疏了会漏看小孔，靠"距离小"翻案能把带 ⌀8 通孔的件洗成 near。
            out["verdict"] = "near"
        else:
            out["verdict"] = "differ"
        if fast:
            # 快速路自己的一套粗判，覆盖上面按"证据齐全"算出的 verdict。
            # 关键是 placed：一个搬走 45mm 的件体积、面边计数全对得上，只看体积+计数
            # 就会被判成 match，而那正是 fast 档要避免的假阳性。
            vrel = abs(va - vb) / max(abs(va), abs(vb), 1e-9)
            cnt_ok = out["faces_a"] == out["faces_b"] and out["edges_a"] == out["edges_b"]
            placed = max(out["bbox_delta"]) <= dtol and out["centroid_dist"] <= dtol
            cnt_d = (abs(out["faces_a"] - out["faces_b"])
                     + abs(out["edges_a"] - out["edges_b"]))
            if sym is None:
                # 布尔没算出对称差就没资格升 match，最多 near
                out["verdict"] = ("near" if (cnt_ok and vrel <= max(0.01, 30.0 * tol))
                                  else "differ")
            elif rel is not None and rel <= tol and vrel <= 1e-6 and cnt_ok and placed:
                out["verdict"] = "match"
            elif (rel is not None and rel <= max(0.01, 30.0 * tol)) or \
                    (vrel <= 0.01 and cnt_d <= 2 and placed):
                out["verdict"] = "near"
            else:
                out["verdict"] = "differ"
            out["identical"] = None
            out["sampled"] = out["sample_count"] = out["samples_requested"] = None
            out["faces_skipped"] = out["points_rejected"] = None
            out["fast_skip_reason"] = ("fast 档：跳过 UV 采样与面配对，只有体积/对称差/面积/"
                                       "包围盒/质心/面边计数；没有距离证据，match 不等于全等")
        return out

    K_SIGNATURE_DIGITS = 6            # 量化有效位：测量值按 6 位有效数字，位置按 diag*1e-6 步长
    K_SIGNATURE_LIST = 64             # 直方图最多列几项，超出只报条数，别撑爆回包

    def _sig_i(self, v, q):
        """按步长 q 量化成整数（位置类字段用，噪声在 1e-15 量级，远小于 q）。"""
        try:
            return int(round(float(v) / q))
        except (TypeError, ValueError):
            return 0

    def _sig_g(self, v, dg):
        """按有效位 dg 量化测量值（体积/面积/长度用）。
        不能用「对角线的 10^-dg」这类绝对步长：GProp 的体积噪声约是量值的 2e-16，
        三次方之后比长度步长的立方还大，同一个件换个构造顺序就会撞不出同键
        （实测 40x25x6.5 与 25x40x6.5 两个方块体积差 1.1e-12 mm³，绝对量化直接判成不同件）。
        有效位量化对量级不敏感：6 位 = 百万分之一的相对分辨，够把真实差异分开，又吃得下浮点尾数。"""
        try:
            return float(("%." + str(dg) + "g") % float(v))
        except (TypeError, ValueError):
            return 0.0

    def k_shape_signature(self, s, digits=None):
        """一份几何的廉价身份指纹，给 cad.compare 当缓存键（省掉每次十几秒的采样对测）。

        只读：走 measure()/topo() 已有的量（体积、面积、面/边/点/shell/solid 计数、Euler 组合数、
        曲面与曲线类型分布、面面积和边长的升序直方图），不采样、不做布尔。实测 nx-3d01-04 那个
        121 面 / 318 边 / 195 点的件：签名 121 ms（其中 topo() 的面边去重占大头），
        同一个件 k_compare_shapes 只算 volume 要 3.3 s，带上采样对测要 100 s 量级。
        因为不改几何也不求极值，这里不 BRepBuilderAPI_Copy（和 k_compare_shapes 不同，
        那边布尔会把容差写回操作数）。

        euler = 点−边+面，只当便宜的组合指纹用，**不是亏格/孔数指示器**：
        带一条通孔的板和实心方块这里都算出 2（OCC 给每个圆形边界只配一个缝合点，
        V−E+F 不构成干净的 CW 复形）。要数孔用 hole_table，别拿 euler 当孔数。
        点是按坐标去重的（topo() 的边也是按几何键去重），所以两块实体上恰好同处的点或边
        （compound 里原点重合的两个方块）会被并成一个，全局 euler 跟着偏；
        per_solid 里每个实体各自算，不受影响。

        两个键，用途不同，别混：
          key            含位置（包围盒 + 质心）——缓存「A vs B 这一对」的比对结果用它。
                         平移过的件 hausdorff / 对称差都变了，复用同一份缓存就是拿旧结论骗人。
          key_invariant  忽略平移——判断「是不是同一个件被搬走了」用它。
                         包围盒边长取升序，所以 90° 换轴也看不出；任意角旋转会改变键。
        键相同只是「值得再跑一次 compare」，**不是全等证明**；键不同才是否定证据。
        digits = 有效位数（默认 6）：测量值（体积/面积/每个面面积/每条边长/包围盒边长）按 dg
        位有效数字量化，位置（包围盒角点、质心）按 max(diag,1)*10**-dg 的绝对步长量化。
        测量值不能用绝对步长——见 _sig_g 的说明，GProp 的相对噪声会让同一个件换个构造顺序就撞键。
        默认 6 位的相对分辨是百万分之一：0.01 mm³ 级别的真实差异还能分开，浮点尾数分不开。
        调太紧（>=9）会把建模噪声当成不同件，调太松（<=3）会漏掉小改动，别随手改。
        多个实体时另给 per_solid（先按体积排序再进键，compound 里的遍历顺序不影响键）。
        """
        import hashlib
        import time
        if s is None:
            raise KernelError("PARAM_INVALID", "k_shape_signature 需要一份几何")
        try:
            dg = self.K_SIGNATURE_DIGITS if digits is None else int(digits)
        except (TypeError, ValueError):
            raise KernelError("PARAM_INVALID", "digits 要整数（1..12）")
        if dg < 1 or dg > 12:
            raise KernelError("PARAM_INVALID", "digits 要在 1..12 之间")
        t0 = time.time()
        m = self.measure(s)
        top = self.topo(s)
        faces = [it for it in top.items if it.kind == "face"]
        edges = [it for it in top.items if it.kind == "edge"]

        def _count(shape, tt, by_point):
            """子形状去重计数。TopExp_Explorer 会把共享子形状访问多次，不去重就是虚高
            （一个 10mm 方块走顶点报 48 次，实际 8 个）。这版 OCP 绑定没导出
            TopTools_IndexedMapOfShape，所以：顶点按「加上 Location 之后的坐标」去重
            （828 次访问 5 ms），shell/solid 数量本来就少，用 IsSame 线性扫。
            坐标去重的已知代价：compound 里两个实体恰好共用同一坐标的点会算成一个，
            它只影响 euler 这个辅助字段，不足以让不同零件撞键。"""
            exp = TopExp_Explorer(shape, tt)
            if by_point:
                seen = set()
                while exp.More():
                    sh = exp.Current()
                    pnt = BRep_Tool.Pnt_s(TopoDS.Vertex(sh))
                    pnt.Transform(sh.Location().Transformation())
                    seen.add((round(pnt.X(), 6), round(pnt.Y(), 6), round(pnt.Z(), 6)))
                    exp.Next()
                return len(seen)
            seen = []
            while exp.More():
                sh = exp.Current()
                if not any(sh.IsSame(x) for x in seen):
                    seen.append(sh)
                exp.Next()
            return len(seen)

        nv, nsh, nsol = _count(s, TopAbs_VERTEX, True), _count(s, TopAbs_SHELL, False), \
            _count(s, TopAbs_SOLID, False)
        diag = max(math.dist(m["bbox"][:3], m["bbox"][3:]), 1.0)
        q = diag * (10.0 ** -dg)          # 只用于位置类字段（bbox/质心）的绝对步长
        cap = self.K_SIGNATURE_LIST
        fa = sorted(self._sig_g(it.area, dg) for it in faces)
        el = sorted(self._sig_g(it.length, dg) for it in edges)
        fg, eg = {}, {}
        for it in faces:
            k = it.geom or "other"
            fg[k] = fg.get(k, 0) + 1
        for it in edges:
            k = it.geom or "other"
            eg[k] = eg.get(k, 0) + 1
        # 包围盒三边长（max-min，正值），升序：换建模轴序不会改变它
        ext = sorted(self._sig_g(y - x, dg) for x, y in zip(m["bbox"][:3], m["bbox"][3:]))
        euler = nv - len(edges) + len(faces)

        per = []
        if nsol > 1:
            exp = TopExp_Explorer(s, TopAbs_SOLID)
            while exp.More():
                one = TopoDS.Solid(exp.Current())
                mm = self.measure(one)
                tt = self.topo(one)
                nf = sum(1 for it in tt.items if it.kind == "face")
                ne = sum(1 for it in tt.items if it.kind == "edge")
                vtx = _count(one, TopAbs_VERTEX, True)
                per.append({"volume_q": self._sig_g(mm["volume"], dg), "faces": nf,
                            "edges": ne, "vertices": vtx,
                            "euler": vtx - ne + nf})
                exp.Next()
            # 先排序再进键：compound 里实体的遍历顺序是 TopExp 给的，不代表零件不同
            per.sort(key=lambda x: (-x["volume_q"], x["faces"], x["edges"], x["euler"]))

        # 进哈希的只有量化后的数和整数：顺序无关（先排序）、浮点尾数无关
        base = ["sig1", self._sig_g(m["volume"], dg), self._sig_g(m["area"], dg),
                len(faces), len(edges), nv, nsh, nsol, euler, ext,
                sorted(fg.items()), sorted(eg.items()),
                fa[:cap], len(fa), el[:cap], len(el),
                [[p["volume_q"], p["faces"], p["edges"], p["vertices"], p["euler"]]
                 for p in per]]
        pos = base + [[self._sig_i(x, q) for x in m["bbox"]],
                      [self._sig_i(x, q) for x in m["center"]]]

        def _digest(parts):
            return hashlib.sha1(repr(parts).encode("utf-8")).hexdigest()[:16]

        return {"key": _digest(pos), "key_invariant": _digest(base),
                "digits": dg, "quantum": q, "diag": diag,
                "volume": m["volume"], "area": m["area"],
                "bbox": list(m["bbox"]), "centroid": list(m["center"]),
                "extent_sorted": [x for x in ext],
                "faces": len(faces), "edges": len(edges), "vertices": nv,
                "shells": nsh, "solids": nsol, "euler": euler,
                "face_geom": fg, "edge_geom": eg,
                "face_areas": fa[:cap], "face_areas_n": len(fa),
                "edge_lengths": el[:cap], "edge_lengths_n": len(el),
                "truncated": len(fa) > cap or len(el) > cap, "per_solid": per,
                "cost_ms": round((time.time() - t0) * 1000.0, 1),
                "note": "key 含位置（平移过的件不复用缓存）；key_invariant 忽略平移，且包围盒"
                        "边长是升序，所以 90° 换轴也看不出差别，任意角旋转则会改变键。"
                        "键相同只是「值得再比一次」，不是全等证明"}

    K_FM_PROBE_MS_PER_BORE = 0.05     # 射线分段口径实测 ≈0.011ms/单位，留 4× 余量；旧等距网格口径 5.0 已过时
    K_FM_PROBE_BUDGET_MS = 6000.0     # 自动档预算：两侧打点合计估超 6s 就不打点，through 全按盲孔

    def k_feature_match(self, a, b, tol=1e-3, max_items=20, use_hole_table=True,
                        wall_samples=200, hole_probe="auto"):
        """两份几何的差别清单（DSH #82 §4 契约）：把"对不上"翻成人能读的条目。只读，入口各 Copy。

        开销：只用 measure / topo / k_hole_table / k_wall_thickness，**不调 k_compare_shapes 的
        UV 采样档**（那条 121 面件要 176 s）。实测（121 面 / 41 孔面 / 92mm 高的真实件）：
        小件盒体 ~16-75ms；121 面件自动档 ~2.6-2.8s；hole_probe=True 强制打点 ~3.0s（打点已改走
        孔轴射线求交切段 + 逐段分类，见 _hole_through：真实件净增 ≈1 次分类/孔面 ≈50ms；旧等距
        网格是 ≈5ms × 孔面数 × 总面数、22.7s/侧——新口径折算 K_FM_PROBE_MS_PER_BORE≈0.05，常量留给 DSH 改）。
        hole_probe：True 一定打点（拿到真 through）、False 一定不打、"auto"（默认）按
        K_FM_PROBE_BUDGET_MS 预算放行。超预算自动关打点时两侧统一按盲孔报，通盲一致所以不会
        误报 hole_changed，但通盲这一档没有证据——看 summary.through_evidence，别把 through=False
        读成"这些孔都是盲孔"。
        items[] 每条 {kind, where[3], a, b, delta, severity, severity_score, note?}，kind ∈
          hole_same|hole_changed|hole_added|hole_removed|wall_thickness|face_area|bbox_shift；
          按 severity_score 降序、同分按 |delta| 降序，截到 max_items（items_total 是截断前条数）。
        孔的口径（和 DSH #80/#82 对齐）：先按轴向（± 归一）分组，组内按直径最近配对，再逐个孔心
          最近配对。hole_same = 同径同轴、通盲一致，只有深度/孔数/孔位在容差外有差；hole_changed =
          通↔盲翻转或直径变了（台阶孔那种），severity 至少 medium；hole_added/hole_removed = 一侧
          整行没有对应，或同径同轴行里某些孔心在另一侧找不到。**完全一致的孔不进 items**（只在
          summary.holes_identical 计数）——6 孔件光"相同"就能刷满 20 条，把人要看的差别挤掉。
        位置：整件平移先按质心差对齐（面配对和孔心配实用同一个 off），搬运只报一条 bbox_shift，
          不会变成 121 条面差、也不会每个孔都报成"删一个 + 加一个"。
        壁厚：射线抽样值，斜穿细角会偏低（蜂窝实测 0.668 vs 真 1.0），p10 比 min 稳，只作体检
          不作判废；wall_samples<=0 或内核报错时这一档整段缺席，不算 degraded。
        降级：hole_table 拿不到（空件/异常/use_hole_table=False）→ degraded=true + degraded_reason，
          此时只剩 bbox_shift / face_area / wall_thickness 三档，孔类条目一条都不出，别当成"没孔差"。
        tol 是相对容差：距离类阈值一律 dtol = tol * 包围盒对角线；面积/直径按比值。
        配对有下限：孔心用 max(dtol, 0.05*diag)、面和壁厚用 max(dtol, 0.02*diag)。只按 tol 算，
          一个 40mm 件上 0.04mm 就把同一个孔拆成"加一个 + 删一个"，人看到的差别是假的。
        """
        if a is None or b is None:
            raise KernelError("PARAM_INVALID", "k_feature_match 需要两份几何")
        try:
            tol = 1e-3 if tol is None else float(tol)
            mi = 20 if max_items is None else int(max_items)
            ws = 200 if wall_samples is None else int(wall_samples)
        except (TypeError, ValueError):
            raise KernelError("PARAM_INVALID", "tol 要正数，max_items / wall_samples 要整数")
        if tol <= 0.0 or mi < 0:
            raise KernelError("PARAM_INVALID", "tol 必须 > 0，max_items 必须 >= 0")
        hp = hole_probe if isinstance(hole_probe, bool) else str(hole_probe).strip().lower()
        if hp not in (True, False, "auto"):
            raise KernelError("PARAM_INVALID", "hole_probe 只能是 True / False / 'auto'")
        import time as _t
        t0 = _t.time()
        ca = BRepBuilderAPI_Copy(a, True).Shape()
        cb = BRepBuilderAPI_Copy(b, True).Shape()
        ma, mb = self.measure(ca), self.measure(cb)
        ta, tb = self.topo(ca), self.topo(cb)
        fa = [it for it in ta.items if it.kind == "face"]
        fb = [it for it in tb.items if it.kind == "face"]
        diag = max(math.dist(ma["bbox"][:3], ma["bbox"][3:]),
                   math.dist(mb["bbox"][:3], mb["bbox"][3:]), 1.0)
        dtol = tol * diag
        mid = [(ma["center"][i] + mb["center"][i]) / 2.0 for i in range(3)]
        items = []

        def _add(kind, where, aa, bb, delta, score, note=None):
            sc = min(0.95, max(0.05, float(score)))
            try:
                w = [round(float(x), 4) for x in (where or [0.0, 0.0, 0.0])][:3]
            except (TypeError, ValueError):
                w = [0.0, 0.0, 0.0]
            while len(w) < 3:
                w.append(0.0)
            row = {"kind": kind, "where": w, "a": aa, "b": bb, "delta": delta,
                   "severity": "high" if sc >= 0.75 else ("medium" if sc >= 0.4 else "low"),
                   "severity_score": round(sc, 3)}
            if note:
                row["note"] = note
            items.append(row)

        def _rnd(v, n=4):
            try:
                return round(float(v), n)
            except (TypeError, ValueError):
                return v

        def _bbox_row(m):
            return {"bbox": [_rnd(x) for x in m["bbox"]], "center": [_rnd(x) for x in m["center"]],
                    "volume": _rnd(m["volume"], 6), "area": _rnd(m["area"], 6)}

        # ---- 1) 搬运/外形：只报一条，后面配面按质心差对齐
        off = [ma["center"][i] - mb["center"][i] for i in range(3)]
        bbox_d = max(abs(x - y) for x, y in zip(ma["bbox"], mb["bbox"]))
        if bbox_d > dtol:
            _add("bbox_shift", mid, _bbox_row(ma), _bbox_row(mb), _rnd(bbox_d),
                 0.2 + 0.7 * bbox_d / diag,
                 "位置或外形变了：包围盒六分量最大差 %.4f（质心偏移 %.4f），换算距离容差 %.4f；"
                 "下面的面配对已按质心差对齐，所以搬运不会被重复报成一片面差"
                 % (bbox_d, max(abs(x) for x in off), dtol))

        # ---- 2) 孔：行级（轴向+直径）配对，再逐孔心配对
        holes_a = holes_b = None
        hreason = None
        thru_ev = "none"
        if not use_hole_table:
            hreason = "use_hole_table=False，没查 hole_table"
        else:
            # 通盲要打点，打点代价 ≈ 孔面数 × 总面数（121 面件实测 23 s/侧）。自动档按预算放行，
            # 超预算就两侧统一关打点：through 全报 False，一致性还在，只是通盲这一档没有证据。
            nb = (sum(1 for x in fa if x.geom in ("cylinder", "cone")),
                  sum(1 for y in fb if y.geom in ("cylinder", "cone")))
            est = self.K_FM_PROBE_MS_PER_BORE * (nb[0] * len(fa) + nb[1] * len(fb))
            if hp is True:
                probe = True
            elif hp is False:
                probe = False
            else:
                probe = est <= self.K_FM_PROBE_BUDGET_MS
            thru_ev = ("probe" if probe else
                       ("off" if hp is False else
                        "skipped(估 %.0fs，预算 %.0fs)" % (est / 1000.0,
                                                          self.K_FM_PROBE_BUDGET_MS / 1000.0)))
            try:
                holes_a, holes_b = (self.k_hole_table(ca, probe=probe),
                                    self.k_hole_table(cb, probe=probe))
            except Exception as ex:
                holes_a = holes_b = None
                thru_ev = "error"
                hreason = "hole_table 不可用：%s %s" % (getattr(ex, "code", type(ex).__name__), ex)

        def _adir(ax):
            try:
                x, y, z = [float(v) for v in (ax or [0.0, 0.0, 1.0])][:3]
            except (TypeError, ValueError):
                return (0.0, 0.0, 1.0)
            if z < -1e-9 or (abs(z) <= 1e-9 and (x < -1e-9 or (abs(x) <= 1e-9 and y < 0))):
                x, y, z = -x, -y, -z
            return (round(x, 4), round(y, 4), round(z, 4))

        def _hrow(r):
            if not r:
                return None
            return {"hole_d": _rnd(r.get("hole_d"), 6), "hole_d_min": _rnd(r.get("hole_d_min"), 6),
                    "depth": _rnd(r.get("depth"), 6), "count": r.get("count"),
                    "through": r.get("through"), "axis": [_rnd(v) for v in (r.get("axis") or [])],
                    "geom": r.get("geom"), "pattern": r.get("pattern"),
                    "taper_deg": _rnd(r.get("taper_deg"), 4),
                    "face_indices": (r.get("face_indices") or [])[:12],
                    "centers": [(p[:3] if isinstance(p, (list, tuple)) else p)
                                for p in (r.get("centers") or [])[:8]],
                    "centers_total": len(r.get("centers") or [])}

        n_ident = 0
        hole_rows_paired = 0
        if holes_a is not None and holes_b is not None:
            used_b, paired_a = set(), set()
            for i, ra in enumerate(holes_a):
                da = ra.get("hole_d") or 0.0
                pool = sorted((abs((rb.get("hole_d") or 0.0) - da), j)
                              for j, rb in enumerate(holes_b)
                              if j not in used_b and _adir(rb.get("axis")) == _adir(ra.get("axis")))
                if not pool:
                    continue
                _rel, j = pool[0]
                rb = holes_b[j]
                used_b.add(j)
                paired_a.add(i)
                hole_rows_paired += 1
                db = rb.get("hole_d") or 0.0
                drel = abs(da - db) / max(da, db, 1e-9)
                depd = abs((ra.get("depth") or 0.0) - (rb.get("depth") or 0.0))
                tflip = (ra.get("through") is True) != (rb.get("through") is True)
                acs = ra.get("centers") or []
                bcs = rb.get("centers") or []
                avail = list(range(len(bcs)))
                hita = set()
                for pi, p in enumerate(acs):
                    best, bd = None, None
                    for qj in avail:
                        # b 侧孔心搬进 a 的帧（和面配对同一个 off），否则搬运件每个孔都变成"删一个+加一个"
                        dd = math.dist(p[:3], [bcs[qj][0] + off[0], bcs[qj][1] + off[1],
                                               bcs[qj][2] + off[2]])
                        if bd is None or dd < bd:
                            best, bd = qj, dd
                    if best is not None and bd <= max(dtol, 0.05 * diag):
                        avail.remove(best)
                        hita.add(pi)
                free_a = [pi for pi in range(len(acs)) if pi not in hita]
                if tflip:
                    _add("hole_changed", (acs or bcs or [mid])[0], _hrow(ra), _hrow(rb),
                         _rnd(depd), 0.8,
                         "同轴向同径（⌀%s → ⌀%s）但通盲翻了：a=%s / b=%s。这不是公差问题，"
                         "是孔的性质变了，别当同一个孔记账"
                         % (da, db, ra.get("through"), rb.get("through")))
                elif drel > tol:
                    _add("hole_changed", (acs or bcs or [mid])[0], _hrow(ra), _hrow(rb),
                         _rnd(abs(da - db)), 0.65,
                         "同轴孔直径变了 ⌀%s → ⌀%s（相对差 %.4f，容差 %.4f）"
                         % (da, db, drel, tol))
                elif depd > dtol or abs(int(ra.get("count") or 0) - int(rb.get("count") or 0)):
                    _add("hole_same", (acs or bcs or [mid])[0], _hrow(ra), _hrow(rb),
                         _rnd(depd), 0.5,
                         "同一个孔（同径同轴、通盲一致）但深度/孔数对不上：深 %s → %s，数 %s → %s"
                         % (ra.get("depth"), rb.get("depth"), ra.get("count"), rb.get("count")))
                elif not free_a and not avail:
                    n_ident += max(1, int(ra.get("count") or 1))
                if free_a:
                    _add("hole_removed", acs[free_a[0]], _hrow(ra), None, len(free_a), 0.9,
                         "同径同轴这一行里 %d 个孔心在 b 侧找不到对应（少孔或孔位挪了）"
                         % len(free_a))
                if avail:
                    _add("hole_added", bcs[avail[0]], None, _hrow(rb), len(avail), 0.9,
                         "同径同轴这一行里 b 侧多出 %d 个孔心" % len(avail))
            for i, ra in enumerate(holes_a):
                if i not in paired_a:
                    _add("hole_removed", (ra.get("centers") or [mid])[0], _hrow(ra), None,
                         ra.get("count") or 1, 0.9,
                         "a 侧 ⌀%s 深%s 的孔在 b 侧没有同轴向的对应行（整行没了）"
                         % (ra.get("hole_d"), ra.get("depth")))
            for j, rb in enumerate(holes_b):
                if j not in used_b:
                    _add("hole_added", (rb.get("centers") or [mid])[0], None, _hrow(rb),
                         rb.get("count") or 1, 0.9,
                         "b 侧新增 ⌀%s 深%s 的孔，a 侧没有同轴向的对应行"
                         % (rb.get("hole_d"), rb.get("depth")))

        # ---- 3) 面：配上的比面积，配不上的聚合成一条（不刷屏）
        pair_tol = max(dtol, 0.02 * diag)
        usedf, hitfa, area_rows = set(), set(), []
        for i, x in enumerate(fa):
            if not x.centroid:
                continue
            best, bd = None, None
            for j, y in enumerate(fb):
                if j in usedf or not y.centroid:
                    continue
                dd = math.dist(x.centroid, [y.centroid[0] + off[0],
                                            y.centroid[1] + off[1], y.centroid[2] + off[2]])
                if bd is None or dd < bd:
                    best, bd = j, dd
            if best is not None and bd <= pair_tol:
                usedf.add(best)
                hitfa.add(i)
                a1, a2 = x.area or 0.0, fb[best].area or 0.0
                rel = abs(a1 - a2) / max(a1, a2, 1e-9)
                if rel > tol:
                    area_rows.append((rel, x, fb[best], bd))
        orph_a = [x for x in fa if x.idx not in hitfa]
        orph_b = [y for j, y in enumerate(fb) if j not in usedf]
        area_rows.sort(key=lambda r: -r[0])
        for rel, x, y, bd in area_rows[:5]:
            _add("face_area", x.centroid,
                 {"area": _rnd(x.area, 6), "geom": x.geom, "radius": _rnd(x.radius, 4),
                  "index": x.idx},
                 {"area": _rnd(y.area, 6), "geom": y.geom, "radius": _rnd(y.radius, 4),
                  "index": y.idx}, _rnd(rel, 6), 0.45 if rel > 0.1 else 0.3,
                 "配上的面（质心距 %.4f）面积相对差 %.4f，容差 %.4f" % (bd, rel, tol))
        if len(area_rows) > 5:
            _add("face_area", mid, {"paired_area_diff_rows": len(area_rows)},
                 {"paired_area_diff_rows": len(area_rows)}, len(area_rows) - 5, 0.4,
                 "另有 %d 行配得上但面积超容差，只列了最大的 5 行" % (len(area_rows) - 5))
        if orph_a:
            top = sorted(orph_a, key=lambda q: -(q.area or 0.0))[:4]
            _add("face_area", top[0].centroid or mid,
                 {"unpaired_faces": len(orph_a),
                  "largest": [{"area": _rnd(q.area, 6), "geom": q.geom, "index": q.idx,
                               "radius": _rnd(q.radius, 4)} for q in top]},
                 None, len(orph_a), 0.65,
                 "a 侧 %d/%d 个面在 b 侧配不上（质心 %s）。面数相同也可能整片配不上——"
                 "孔的有无会改写相邻面的形状" % (len(orph_a), len(fa), _rnd(pair_tol, 4)))
        if orph_b:
            top = sorted(orph_b, key=lambda q: -(q.area or 0.0))[:4]
            _add("face_area", top[0].centroid or mid, None,
                 {"unpaired_faces": len(orph_b),
                  "largest": [{"area": _rnd(q.area, 6), "geom": q.geom, "index": q.idx,
                               "radius": _rnd(q.radius, 4)} for q in top]},
                 len(orph_b), 0.65,
                 "b 侧 %d/%d 个面在 a 侧配不上" % (len(orph_b), len(fb)))

        # ---- 4) 壁厚：抽样体检，单独一档，缺了不算 degraded
        wa = wb = None
        werr = None
        if ws > 0:
            try:
                wa = self.k_wall_thickness(ca, samples=ws)
                wb = self.k_wall_thickness(cb, samples=ws)
            except Exception as ex:
                wa = wb = None
                werr = "%s %s" % (getattr(ex, "code", type(ex).__name__), ex)
        if wa and wb and wa.get("min") is not None and wb.get("min") is not None:
            wtol = max(dtol, 0.02 * diag)
            dm = abs(wa["min"] - wb["min"])
            dp = abs((wa.get("p10") or 0.0) - (wb.get("p10") or 0.0))
            if dm > wtol or dp > wtol:
                base = max(abs(wa["min"]), abs(wb["min"]), 1e-9)
                _add("wall_thickness", mid,
                     {"min": wa["min"], "p10": wa.get("p10"), "median": wa.get("median"),
                      "mean": wa.get("mean"), "n_rays": wa.get("n_rays"),
                      "n_miss": wa.get("n_miss")},
                     {"min": wb["min"], "p10": wb.get("p10"), "median": wb.get("median"),
                      "mean": wb.get("mean"), "n_rays": wb.get("n_rays"),
                      "n_miss": wb.get("n_miss")}, _rnd(dm), 0.7 if dm > 0.3 * base else 0.5,
                     "最小壁厚差 %.4f（min %s → %s，p10 %s → %s），阈值 %.4f。射线抽样值，"
                     "斜穿细角会偏低，只作体检不作判废" % (dm, wa["min"], wb["min"],
                                                          wa.get("p10"), wb.get("p10"), wtol))

        degraded = bool(holes_a is None or holes_b is None)
        reasons = []
        if degraded:
            reasons.append(hreason or "hole_table 没给出可用行")
        if fa and fb and not hitfa and not usedf:
            reasons.append("一个面都没配上（%d/%d 面），面级结论只能当粗判" % (len(fa), len(fb)))
        items.sort(key=lambda r: (-r["severity_score"], -abs(float(r["delta"] or 0.0))))
        return {"items": items[:mi], "items_total": len(items), "max_items": mi,
                "truncated": len(items) > mi, "degraded": degraded,
                "degraded_reason": "; ".join(reasons) if reasons else None,
                "tol": tol, "dist_tol": round(dtol, 6), "diag": round(diag, 4),
                "aligned_offset": [round(x, 6) for x in off],
                "summary": {"volume_a": _rnd(ma["volume"], 6), "volume_b": _rnd(mb["volume"], 6),
                            "volume_delta": _rnd(ma["volume"] - mb["volume"], 6),
                            "area_a": _rnd(ma["area"], 6), "area_b": _rnd(mb["area"], 6),
                            "faces_a": len(fa), "faces_b": len(fb),
                            "edges_a": len([it for it in ta.items if it.kind == "edge"]),
                            "edges_b": len([it for it in tb.items if it.kind == "edge"]),
                            "hole_rows_a": len(holes_a or []), "hole_rows_b": len(holes_b or []),
                            "holes_a": sum(int(r.get("count") or 0) for r in (holes_a or [])),
                            "holes_b": sum(int(r.get("count") or 0) for r in (holes_b or [])),
                            "hole_rows_paired": hole_rows_paired, "holes_identical": n_ident,
                            "through_evidence": thru_ev,
                            "faces_paired": len(hitfa), "faces_unpaired_a": len(orph_a),
                            "faces_unpaired_b": len(orph_b),
                            "wall_min_a": (wa or {}).get("min"),
                            "wall_min_b": (wb or {}).get("min"),
                            "wall_error": werr},
                "cost_ms": round((_t.time() - t0) * 1000.0, 1),
                "note": "items 是差别条目，不是全等证明：判「是不是同一个件」要看 symmetric_volume"
                        "和距离证据（k_compare_shapes 满证据档）。完全一致的孔不进 items，"
                        "只在 summary.holes_identical 计数"}


def _trsf_translation(v: gp_Vec) -> gp_Trsf:
    tr = gp_Trsf()
    tr.SetTranslation(v)
    return tr


def _sym3_eigen(A):
    """3x3 real symmetric matrix: Jacobi eigen decomposition -> (ascending eigenvalues, eigenvectors)."""
    a = [[float(A[i][j]) for j in range(3)] for i in range(3)]
    v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(60):
        off = abs(a[0][1]) + abs(a[0][2]) + abs(a[1][2])
        if off < 1e-14:
            break
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if abs(a[p][q]) < 1e-18:
                continue
            theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
            t = (1.0 if theta >= 0 else -1.0) / (abs(theta) + math.sqrt(theta * theta + 1.0))
            c = 1.0 / math.sqrt(t * t + 1.0)
            s = t * c
            for k in range(3):
                akp, akq = a[k][p], a[k][q]
                a[k][p] = c * akp - s * akq
                a[k][q] = s * akp + c * akq
            for k in range(3):
                apk, aqk = a[p][k], a[q][k]
                a[p][k] = c * apk - s * aqk
                a[q][k] = s * apk + c * aqk
            for k in range(3):
                vkp, vkq = v[k][p], v[k][q]
                v[k][p] = c * vkp - s * vkq
                v[k][q] = s * vkp + c * vkq
    order = sorted(range(3), key=lambda i: a[i][i])
    vals = [a[i][i] for i in order]
    vecs = [[v[r][i] for r in range(3)] for i in order]
    return ([round(x, 9) for x in vals],
            [[round(x, 9) for x in vec] for vec in vecs])


def _loop_area(pts, i, j, mid):
    """把第 i->j 段的中点临时换成 mid，算闭环有向面积（用来判定圆弧该凸向哪一侧）。"""
    poly = []
    n = len(pts)
    for t in range(n):
        poly.append(pts[t])
        if t == i:
            poly.append(mid)
    s = 0.0
    for t in range(len(poly)):
        x1, y1 = poly[t]
        x2, y2 = poly[(t + 1) % len(poly)]
        s += x1 * y2 - x2 * y1
    return s * 0.5
