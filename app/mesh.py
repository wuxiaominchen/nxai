"""mesh.py -- 把 OCC 实体三角化成视口能直接吃的数组。

视口用 three.js，它的坐标系是 Y 向上；OCC 是 Z 向上。
这里不做坐标转换（数据保持原始），把 root 整体旋转交给 JS 侧，
这样点选回传的世界坐标仍是零件坐标，方便后续对齐。
"""

import math

from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS


def tessellate(shape, deflection=0.12, angular=0.35, edge_segments=20):
    """返回 {positions:[...], indices:[...], edges:[...]}，全部是扁平 float 列表。"""
    if shape is None:
        return {"positions": [], "indices": [], "edges": []}

    BRepMesh_IncrementalMesh(shape, float(deflection), False, float(angular), True)

    positions = []
    indices = []

    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face(ex.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            base = len(positions) // 3
            trsf = loc.Transformation()
            reversed_face = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(trsf)
                positions.extend((p.X(), p.Y(), p.Z()))
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                if reversed_face:
                    b, c = c, b
                indices.extend((base + a - 1, base + b - 1, base + c - 1))
        ex.Next()

    edges = []
    ee = TopExp_Explorer(shape, TopAbs_EDGE)
    while ee.More():
        edge = TopoDS.Edge(ee.Current())
        try:
            curve = BRepAdaptor_Curve(edge)
            t0 = curve.FirstParameter()
            t1 = curve.LastParameter()
            kind = curve.GetType()
            n = 32 if kind == GeomAbs_Circle else (2 if kind == GeomAbs_Line else edge_segments)
            if n < 2 or abs(t1 - t0) < 1e-12:
                ee.Next()
                continue
            prev = None
            for i in range(n):
                t = t0 + (t1 - t0) * i / float(n - 1)
                p = curve.Value(t)
                cur = (p.X(), p.Y(), p.Z())
                if prev is not None:
                    edges.extend((prev[0], prev[1], prev[2], cur[0], cur[1], cur[2]))
                prev = cur
        except Exception:
            pass
        ee.Next()

    return {"positions": positions, "indices": indices, "edges": edges}
