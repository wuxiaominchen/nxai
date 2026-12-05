#!/usr/bin/env python
"""kernel_selftest.py — 不依赖 pytest 的 OCCTKernel 自检（Qoder 追加的 k_ 方法 + 关键能力）。

用法：
    python tests/kernel_selftest.py

每项打印 PASS/FAIL 与实测值；任一失败以非零码退出（可直接接进 pack 后 verify 流程）。
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)            # ...\nxai
PARENT = os.path.dirname(ROOT)          # ...\deepsekk AIgzq1（包的上层）
if PARENT not in sys.path:
    sys.path.insert(0, PARENT)

from nxai.kernel.occt import OCCTKernel
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopoDS import TopoDS

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")   # GBK 控制台会在 Ø / 中文上崩掉整条 suite

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(("PASS" if ok else "FAIL") + "  " + name + ("  | " + detail if detail else ""))
    return ok


def close(a, b, rel=0.005):
    return abs(a - b) <= max(abs(b) * rel, 1e-6)


def edge_ident_set(k, shape):
    out = set()
    ex = TopExp_Explorer(shape, TopAbs_EDGE)
    while ex.More():
        e = TopoDS.Edge(ex.Current())
        ex.Next()
        out.add(k.k_edge_ident(e))
    return out


def pairwise_dists(pts):
    out = []
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            out.append(round(math.dist(pts[i], pts[j]), 2))
    return sorted(out)


def trsf_of(t):
    """把 k_fit_transform 返回的 dict 还原成 gp_Trsf（matrix + translation）。"""
    from OCP.gp import gp_Trsf
    m, tr = t["matrix"], t["translation"]
    tf = gp_Trsf()
    tf.SetValues(m[0][0], m[0][1], m[0][2], tr[0],
                 m[1][0], m[1][1], m[1][2], tr[1],
                 m[2][0], m[2][1], m[2][2], tr[2])
    return tf


def overlap_count(k, shape, direction=(0, 0, 1)):
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2

    if isinstance(direction, str):
        direction = {"x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0],
                     "z": [0.0, 0.0, 1.0]}[direction.strip().lower()]
    nv, u, v = k._basis(direction)
    ax = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*nv), gp_Dir(*u))
    algo = HLRBRep_Algo()
    algo.Add(shape)
    algo.Projector(HLRAlgo_Projector(ax))
    algo.Update()
    algo.Hide()
    hlr = HLRBRep_HLRToShape(algo)

    def ids(names):
        s = set()
        for g in names:
            try:
                part = getattr(hlr, g)()
            except Exception:
                continue
            if part is None or part.IsNull():
                continue
            s |= edge_ident_set(k, part)
        return s

    vis = ids(["VCompound", "OutLineVCompound"])
    hid = ids(["HCompound", "OutLineHCompound"])
    return len(vis & hid)


def main():
    k = OCCTKernel()
    box = k.box([0, 0, 0], 20, 20, 10)

    # 1. 边去重：裸 explorer 24 -> 12
    raw = []
    ex = TopExp_Explorer(box, TopAbs_EDGE)
    while ex.More():
        raw.append(ex.Current())
        ex.Next()
    uq = k.k_unique_edges(raw)
    check("unique_edges raw24 -> unique12", len(raw) == 24 and len(uq) == 12,
          "raw=%d uniq=%d" % (len(raw), len(uq)))

    # 2. edge_length / edge_bbox(view)：20x20x10 盒的水平边全为 20
    edges = k.k_edges_by_kind(box, "horizontal")
    lens = sorted({round(k.k_edge_length(e), 3) for e in edges})
    bb = k.k_edge_bbox(edges[0]) if edges else None
    check("edges_by_kind horizontal=8", len(edges) == 8, "n=%d" % len(edges))
    check("edge_length all 20", lens == [20.0], "lens=%s" % lens)
    check("edge_bbox view has 6 fields", isinstance(bb, list) and len(bb) == 6, "bbox=%s" % bb)

    # 3. hole_grid 三种 pattern 的孔心
    def centers(pat):
        ts = k.k_hole_grid([0, 0, 10], 3, 3, 10, 10, 2, depth=3, pattern=pat)
        return sorted((round(k.measure(t)["center"][0], 2),
                       round(k.measure(t)["center"][1], 2)) for t in ts)

    sq = centers("square")
    st = centers("stagger")
    dm = centers("diamond")
    check("hole_grid square 3x3", len(sq) == 9 and (0.0, 0.0) in sq
          and (20.0, 20.0) in sq, "n=%d sample=%s" % (len(sq), sq[:2]))
    check("hole_grid stagger +half x", len(st) == 9 and (15.0, 0.0) in st,
          "sample=%s" % (st[:2],))
    d1, d2 = pairwise_dists(st), pairwise_dists(dm)
    same_shape = len(d1) == len(d2) and all(abs(a - b) <= 0.02 for a, b in zip(d1, d2))
    check("hole_grid diamond = stagger 旋转 45°（等距）", len(dm) == 9 and same_shape,
          "pairwise multiset equal=%s sample=%s" % (same_shape, dm[:2]))

    # 4. split_solid：两半体积和
    halves = k.k_split_solid(box, [10, 10, 0], [1, 0, 0])
    vsum = sum(k.measure(h)["volume"] for h in halves)
    check("split_solid 2 halves sum=4000", len(halves) == 2 and close(vsum, 4000.0, 1e-3),
          "n=%d sum=%.1f" % (len(halves), vsum))

    # 5. section_view：visible/hidden 环数（通孔件）
    part = k.boolean("subtract", box, k.cylinder([10, 10, -5], 8, 20))
    sv = k.k_section_view(part, "z", hidden=True)
    check("section_view visible>=2 & hidden>=2",
          len(sv["visible"]["loops"]) >= 2 and len(sv["hidden"]["loops"]) >= 2,
          "visible=%d hidden=%d" % (len(sv["visible"]["loops"]), len(sv["hidden"]["loops"])))

    # 6. loops_area 与解析面积（400）差 < 0.5%
    sec = k.section_outline(box, [0, 0, 5], [0, 0, 1])
    a_poly = k.k_loops_area(sec)
    check("loops_area vs analytic 400", close(a_poly, 400.0), "area=%.3f" % a_poly)

    # 7. hidden_edges(with_bbox) + space="model" 逆映射回实体坐标
    he = k.k_hidden_edges(part, "z", with_bbox=True)
    view_z = max(abs(x["bbox"][2]) + abs(x["bbox"][5]) for x in he) if he else -1
    model_zs = [k.k_edge_bbox(x["edge"], space="model", direction="z") for x in he]
    model_ok = bool(he) and all(
        m is not None and -1e-3 <= m[2] <= 10.001 and -1e-3 <= m[5] <= 10.001
        for m in model_zs)
    check("hidden_edges with_bbox >= 4", len(he) >= 4, "n=%d" % len(he))
    check("edge_bbox view z==0", view_z == 0.0, "sum|z|=%s" % view_z)
    check("edge_bbox model z in [0,10]", model_ok,
          "model zs=%s" % [(round(m[2], 2), round(m[5], 2)) for m in model_zs if m][:3])

    # 7b. section_view(with_edges) + ident_key 稳定性
    sv2 = k.k_section_view(part, "z", hidden=True, with_edges=True)
    ve = sv2.get("visible_edges") or []
    hd = sv2.get("hidden_edges") or []
    check("section_view with_edges lists", len(ve) >= 2 and len(hd) >= 2,
          "visible_edges=%d hidden_edges=%d" % (len(ve), len(hd)))
    idents = [k.k_edge_ident(e) for e in hd]
    keys = [k.k_ident_key(i) for i in idents]
    check("ident_key stable & unique", len(keys) == len(set(keys))
          and all(k.k_ident_key(i) == kk for i, kk in zip(idents, keys)),
          "keys=%d unique" % len(set(keys)))

    # 7c. model bbox 采样精度：R0.5 / R50 圆边（自适应 deflection）
    from OCP.BRepAdaptor import BRepAdaptor_Curve as _BAC
    from OCP.GeomAbs import GeomAbs_Circle as _GC

    def circle_side(rr):
        cyl = k.cylinder([0, 0, 0], 2.0 * rr, 5)
        ex2 = TopExp_Explorer(cyl, TopAbs_EDGE)
        while ex2.More():
            e2 = TopoDS.Edge(ex2.Current())
            ex2.Next()
            try:
                if _BAC(e2).GetType() == _GC:
                    b = k.k_edge_bbox(e2, space="model", direction="z")
                    return None if b is None else max(b[3] - b[0], b[4] - b[1])
            except Exception:
                continue
        return None

    for rr in (0.5, 50.0):
        side = circle_side(rr)
        check("model bbox R%g side~%g" % (rr, 2 * rr),
              side is not None and abs(side - 2 * rr) <= 0.03,
              "side=%s (diff=%.4f)" % (side, abs(side - 2 * rr) if side else -1))

    # 7d. loops_from_edges：闭环 / 开链；dropped_edges 与 ident 差集一致
    cyl = k.cylinder([0, 0, 0], 10, 5)
    circ = k.k_edges_by_kind(cyl, "circle")[:1]
    lf = k.k_loops_from_edges(circ)
    check("loops_from_edges closed circle",
          len(lf["loops"]) == 1 and lf["loops"][0]["closed"] and lf["open"] == 0,
          "n=%d open=%d" % (len(lf["loops"]), lf["open"]))
    lf2 = k.k_loops_from_edges(k.k_edges_by_kind(box, "horizontal")[:1])
    check("loops_from_edges open line",
          lf2["open"] == 1 and len(lf2["loops"]) == 1 and lf2["loops"][0]["closed"] is False,
          "n=%d open=%d" % (len(lf2["loops"]), lf2["open"]))
    ov_here = overlap_count(k, part, "z")
    drop = sv2.get("dropped_edges")
    check("section_view dropped_edges == overlap", drop is not None and len(drop) == ov_here,
          "dropped=%s overlap=%d" % (len(drop) if drop is not None else None, ov_here))

    # 7e. mass_props / tangent & seam / iso 视图
    mp = k.k_mass_props(box, density=2.0)
    izz_expect = 8000.0 * (20.0 ** 2 + 20.0 ** 2) / 12.0
    check("mass_props box (rho=2)",
          close(mp["volume"], 4000.0, 1e-4) and close(mp["mass"], 8000.0, 1e-4)
          and abs(mp["inertia"][2][2] - izz_expect) <= 1.0 and len(mp["principal"]) == 3,
          "vol=%.0f mass=%.0f Izz=%.1f(exp %.1f)" % (
              mp["volume"], mp["mass"], mp["inertia"][2][2], izz_expect))

    cyl2 = k.cylinder([0, 0, 0], 10, 20)
    seam_n = len(k.k_edges_by_kind(cyl2, "seam"))
    rf = k.fillet(box, k.k_edges_by_kind(box, "vertical_z")[:1], 2.0)
    tang_n = len(k.k_edges_by_kind(rf, "tangent"))
    check("edges tangent & seam", seam_n >= 1 and tang_n >= 1,
          "seam=%d tangent=%d" % (seam_n, tang_n))

    iso = k.k_section_view(box, "iso")
    dv = iso["view"]["direction"]
    check("section_view iso (1,1,1)",
          len(iso["visible"]["loops"]) >= 1
          and all(abs(abs(c) - 0.577350269) < 0.01 for c in dv),
          "dir=%s loops=%d" % ([round(c, 3) for c in dv], len(iso["visible"]["loops"])))

    # 7f. silhouette_view / projection_area / measure_gap
    sv_iso = k.k_silhouette_view(box, "iso")
    expect_iso = (2 * 20 * 10 + 2 * 20 * 10 + 2 * 20 * 20) / math.sqrt(3.0) / 2.0
    n_iso = sv_iso["loops"][0]["n"] if sv_iso["loops"] else -1
    check("silhouette_view iso 外轮廓",
          len(sv_iso["loops"]) == 1 and sv_iso["loops"][0]["closed"]
          and abs(sv_iso["area"] - expect_iso) <= max(expect_iso * 0.01, 0.5),
          "area=%.2f expect=%.2f n=%d" % (sv_iso["area"], expect_iso, n_iso))
    pa = k.k_projection_area(box, "z")
    check("projection_area box z = 400", abs(pa - 400.0) <= 4.0, "area=%.2f" % pa)
    plate_h, ht_h = k.honeycomb_plate([0, 0, 0], 40, 40, 10, 5.0, 1.0)
    hc_h = k.cut_many(plate_h, ht_h)
    pa_h = k.k_projection_area(hc_h, "z")
    check("projection_area honeycomb 穿孔后 <1600", 0.0 < pa_h < 1599.0, "area=%.2f" % pa_h)
    far = k.box([30, 0, 0], 20, 20, 10)
    ovl = k.box([10, 0, 0], 20, 20, 10)
    g1 = k.k_measure_gap(box, far)
    g2 = k.k_measure_gap(box, ovl)
    check("measure_gap 分离/重叠",
          abs(g1["min_distance"] - 10.0) < 0.5 and g1["overlaps"] is False
          and g2["min_distance"] < 1e-6 and g2["overlaps"] is True,
          "gap=%.2f ov=%s | dist2=%.3f ov2=%s" % (
              g1["min_distance"], g1["overlaps"], g2["min_distance"], g2["overlaps"]))

    # 8. 信息项：visible/hidden 重叠边（不参与失败判定，DSH 决定 visible 优先策略）
    ov = overlap_count(k, part, "z")
    print("INFO  visible/hidden overlap edges = %d" % ov)

    # 9. fit_transform：matrix·anchor 落位 + 法向对齐 + 真实变换后体积不变
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    ft = k.k_fit_transform(box, [50, 0, 0], [0, 1, 0])
    m, tr, a4 = ft["matrix"], ft["translation"], ft["anchor"]
    p2 = [sum(m[i][j] * a4[j] for j in range(3)) + tr[i] for i in range(3)]
    n2 = [sum(m[i][j] * ft["source_dir"][j] for j in range(3)) for i in range(3)]
    mv = k.measure(BRepBuilderAPI_Transform(box, trsf_of(ft), True).Shape())
    mb0 = mv["bbox"]
    check("fit_transform 落位/法向/体积",
          max(abs(p2[i] - t) for i, t in enumerate([50.0, 0.0, 0.0])) < 1e-4
          and max(abs(n2[i] - t) for i, t in enumerate([0.0, 1.0, 0.0])) < 1e-6
          and close(mv["volume"], 4000.0, 1e-3) and ft["kind"] == "face",
          "anchor->%s normal->%s vol=%.1f ang=%.2f" % (
              [round(v, 3) for v in p2], [round(v, 3) for v in n2], mv["volume"], ft["angle_deg"]))
    mb1 = k.measure(BRepBuilderAPI_Transform(
        box, trsf_of(k.k_fit_transform(box, [50, 0, 0], [0, 1, 0], flip=True)), True).Shape())["bbox"]
    check("fit_transform flip 换侧（材料在目标面两侧）",
          abs(mb0[4]) < 1e-6 and abs(mb1[1]) < 1e-6,
          "y=[%.2f,%.2f] vs y=[%.2f,%.2f]" % (mb0[1], mb0[4], mb1[1], mb1[4]))

    # 10. bbox_obb：斜置盒还原真实 20x20x10，球退 AABB
    rot = k.transform(box, translate=[5, -2, 1],
                     rotate={"axis_point": [0, 0, 0], "axis_dir": [0, 0, 1], "angle_deg": 30})
    ob = k.k_bbox_obb(rot)
    check("bbox_obb 斜置盒 = 4000（远小于 AABB）",
          abs(ob["volume_of_obb"] - 4000.0) < 20.0
          and sorted(round(v, 2) for v in ob["extents"]) == [10.0, 20.0, 20.0]
          and ob["volume_of_obb"] < ob["volume_of_aabb"] * 0.6,
          "obb=%.1f aabb=%.1f ext=%s method=%s" % (
              ob["volume_of_obb"], ob["volume_of_aabb"], ob["extents"], ob["method"]))
    osph = k.k_bbox_obb(k.sphere([0, 0, 0], 10))
    check("bbox_obb 球不塌陷", osph["volume_of_obb"] > 900.0 and min(osph["extents"]) > 1.0,
          "vol=%.1f ext=%s method=%s" % (osph["volume_of_obb"], osph["extents"], osph["method"]))
    hc_rot = k.transform(hc_h, rotate={"axis_point": [20, 20, 5], "axis_dir": [0, 0, 1],
                                       "angle_deg": 17})
    ohc = k.k_bbox_obb(hc_rot)
    check("bbox_obb 斜置蜂窝 = 原板体积", abs(ohc["volume_of_obb"] - 16000.0) < 40.0,
          "obb=%.0f aabb=%.0f degen=%s" % (
              ohc["volume_of_obb"], ohc["volume_of_aabb"], ohc["degenerate"]))

    # 11. section_curve_area：boolean / trace 双法一致，且与 section_outline 对账
    sb, st2 = (k.k_section_curve_area(box, [10, 10, 5], [0, 0, 1]),
               k.k_section_curve_area(box, [10, 10, 5], [0, 0, 1], method="trace"))
    check("section_curve_area box 双法 = 400",
          abs(sb - 400.0) < 1.0 and abs(st2 - 400.0) < 1.0, "bool=%.2f trace=%.2f" % (sb, st2))
    eb = 400.0 - math.pi * 16.0
    db = k.k_section_curve_area(part, [10, 10, 5], [0, 0, 1])
    dt = k.k_section_curve_area(part, [10, 10, 5], [0, 0, 1], method="trace")
    check("section_curve_area 通孔扣减", abs(db - dt) < 0.5 and abs(db - eb) < 1.0,
          "bool=%.2f trace=%.2f expect=%.2f" % (db, dt, eb))
    hbb = k.k_section_curve_area(hc_h, [20, 20, 5], [0, 0, 1])
    hbt = k.k_section_curve_area(hc_h, [20, 20, 5], [0, 0, 1], method="trace")
    so_h = k.section_outline(hc_h, [20, 20, 5], [0, 0, 1])
    check("section_curve_area 蜂窝与 section_outline 对账",
          abs(hbb - hbt) < 1.0 and close(hbb, float(so_h.get("net_area") or 0.0), 2e-3),
          "bool=%.2f trace=%.2f outline=%.2f" % (hbb, hbt, float(so_h.get("net_area") or 0.0)))

    # 12. apply_transform：dict 直接搬运到位，入参不被改
    fmv = k.measure(k.k_apply_transform(box, ft))
    err = None
    try:
        k.k_apply_transform(box, {"axis": [0, 0, 1], "angle_deg": 30})
    except Exception as ex:
        err = getattr(ex, "code", type(ex).__name__)
    check("apply_transform 搬运到位 + 入参不变 + 缺 matrix 报错",
          abs(fmv["bbox"][4]) < 1e-6 and close(fmv["volume"], 4000.0, 1e-3)
          and list(k.measure(box)["bbox"]) == [0.0, 0.0, 0.0, 20.0, 20.0, 10.0]
          and err == "PARAM_INVALID",
          "bbox=%s vol=%.1f err=%s" % ([round(v, 2) for v in fmv["bbox"]], fmv["volume"], err))

    # 13. min_fillet_radius：顶边上限受盒高 10 卡住；薄筋边远小于 r_max
    fr = k.k_min_fillet_radius(box, r_max=30, steps=8)
    worst = min(fr, key=lambda x: x["r_ok"])
    eh = [it.handle for it in k.topo(box).items if it.kind == "edge"]
    rejected = False
    try:
        k.fillet(box, [eh[worst["edge_index"]]], worst["r_ok"] * 1.25)
    except Exception:
        rejected = True
    check("min_fillet_radius 顶边≈10 且超量被拒",
          len(fr) == 12 and 9.0 <= worst["r_ok"] <= 10.5
          and all(r["r_ok"] > 0 and r["failed_reason"] is None for r in fr) and rejected,
          "min_r=%.2f max_r=%.2f x1.25_rejected=%s tries=%d" % (
              worst["r_ok"], max(r["r_ok"] for r in fr), rejected, worst["tries"]))
    gus = k.gusset([0, 0, 0], 30, 20, 2)
    gr = k.k_min_fillet_radius(gus, r_max=6, steps=6)
    check("min_fillet_radius 薄筋(t=2) 边只能倒 ~2",
          min(r["r_ok"] for r in gr) < 3.0 and max(r["r_ok"] for r in gr) > 3.0,
          "n=%d min=%.2f max=%.2f" % (len(gr), min(r["r_ok"] for r in gr),
                                      max(r["r_ok"] for r in gr)))

    # 14. wall_thickness：实心盒 min=10/mean=15；封闭 2mm 空腔 min≈2
    wt0 = k.k_wall_thickness(box, samples=120)
    hollow = k.boolean("subtract", box, k.box([2, 2, 2], 16, 16, 6))
    wt1 = k.k_wall_thickness(hollow, samples=300)
    check("wall_thickness 实心/封闭空腔对账",
          abs(wt0["min"] - 10.0) < 1e-6 and abs(wt0["mean"] - 15.0) < 1.5
          and wt1["min"] is not None and abs(wt1["min"] - 2.0) < 0.05
          and wt1["n_rays"] == 300 and wt1["n_miss"] == 0,
          "solid min=%.2f mean=%.2f | hollow min=%.3f p10=%.2f miss=%d bins=%d" % (
              wt0["min"], wt0["mean"], wt1["min"], wt1["p10"], wt1["n_miss"],
              len(wt1["histogram"])))

    # 15. fillet_radius_hint：快路径 + 多边挤兑降级（解析上限：整组 2r<=盒高 10 -> r<=5）
    hint_ok = k.k_fillet_radius_hint(box, None, 2.0)
    real = k.fillet(box, [it.handle for it in k.topo(box).items if it.kind == "edge"], 2.0)
    rv = k.measure(real)
    # 解析：整 12 条边 R2 去除材料 ≈ Σ L·r²(1−π/4) = 200×0.858 ≈ 172（含角部更少）
    check("fillet_radius_hint want=2 一次成",
          len(hint_ok) == 12 and all(x["action"] == "ok" and x["plan"] == "ok"
                                     and x["r_ok"] == 2.0 for x in hint_ok)
          and 3800.0 < rv["volume"] < 4000.0
          and [round(v, 3) for v in rv["bbox"]] == [0.0, 0.0, 0.0, 20.0, 20.0, 10.0],
          "n=%d vol=%.1f" % (len(hint_ok), rv["volume"]))
    hint_dn = k.k_fillet_radius_hint(box, None, 12.0, steps=6)
    r_dn = hint_dn[0]["r_suggested"]
    check("fillet_radius_hint want=12 整组降到 ~5（受盒高）",
          all(x["action"] == "reduce" and x["plan"] == "degraded" for x in hint_dn)
          and 4.5 <= r_dn <= 5.0,
          "r_suggested=%.3f tries_on_box_ok=%s" % (
              r_dn, bool(k.fillet(box, [it.handle for it in k.topo(box).items
                                         if it.kind == "edge"], r_dn))))
    hint_gus = k.k_fillet_radius_hint(gus, None, 3.0, steps=6)
    dropped = [x for x in hint_gus if x["action"] == "drop"]
    kept = [x for x in hint_gus if x["action"] in ("ok", "reduce")]
    edges_g = [it.handle for it in k.topo(gus).items if it.kind == "edge"]
    gus_built = k.fillet(gus, [edges_g[x["edge_index"]] for x in kept],
                         kept[0]["r_suggested"]) if kept else None
    gv = k.measure(gus_built)["volume"] if gus_built is not None else -1.0
    check("fillet_radius_hint 薄筋丢边保 want（drop 可执行）",
          len(hint_gus) == 9 and dropped and kept
          and all(x["r_ok"] < 3.0 for x in dropped)
          and all(abs(x["r_suggested"] - 3.0) < 1e-9 for x in kept)
          and gus_built is not None and 500.0 < gv < k.measure(gus)["volume"]
          and all(x["edge_index"] is not None for x in hint_gus),
          "keep=%d drop=%d thin_r_ok=%.3f vol=%.1f(orig %.1f)" % (
              len(kept), len(dropped), dropped[0]["r_ok"], gv, k.measure(gus)["volume"]))

    # 16. place_preview：落位 bbox + 真穿模体积（解析 18x5x10=900）+ 入参不动
    ft2 = k.k_fit_transform(box, [50, 0, 0], [0, 1, 0])
    pv = k.k_place_preview(box, ft2, k.box([42, -5, -5], 20, 20, 10))
    pv_far = k.k_place_preview(box, ft2, k.box([80, 0, 0], 20, 20, 10))
    err2 = None
    try:
        k.k_place_preview(box, {"translation": [1, 2, 3]})
    except Exception as ex:
        err2 = getattr(ex, "code", type(ex).__name__)
    pv_touch = k.k_place_preview(box, ft2, k.box([40, 0, -10], 20, 20, 20))["interference_with_other"]
    check("place_preview 落位/穿模/间隙/贴面/moved + 入参不变",
          [round(v, 3) for v in pv["bbox"]] == [40.0, -10.0, -10.0, 60.0, 0.0, 10.0]
          and close(pv["volume"], 4000.0, 1e-3) and pv["moved"] is True
          and abs(pv["interference_with_other"]["volume"] - 900.0) < 1.0
          and pv["interference_with_other"]["overlaps"] is True
          and pv_far["interference_with_other"]["volume"] == 0.0
          and pv_far["interference_with_other"]["clearance"] == 20.0
          and pv_far["interference_with_other"]["overlaps"] is False
          and pv_touch["volume"] == 0.0 and pv_touch["min_distance"] == 0.0
          and pv_touch["contact"] is True and pv_touch["overlaps"] is False
          and list(k.measure(box)["bbox"]) == [0.0, 0.0, 0.0, 20.0, 20.0, 10.0]
          and err2 == "PARAM_INVALID",
          "bbox=%s inter=%.1f far_gap=%.1f touch(d=%.1f ov=%s) err=%s" % (
              pv["bbox"], pv["interference_with_other"]["volume"],
              pv_far["interference_with_other"]["clearance"], pv_touch["min_distance"],
              pv_touch["overlaps"], err2))

    # 17. wall_thickness 的 samples 硬上限（截断要如实标出来，且真的少干活）
    wt_big = k.k_wall_thickness(box, samples=9999)
    wt_small = k.k_wall_thickness(box, samples=120)
    check("wall_thickness samples 上限截断",
          wt_big["truncated"] is True and wt_big["samples"] == wt_big["max_samples"] == 4000
          and wt_big["requested_samples"] == 9999 and wt_big["n_rays"] <= 4000
          and abs(wt_big["min"] - 10.0) < 1e-6 and wt_big["n_miss"] == 0
          and wt_small["truncated"] is False and wt_small["samples"] == 120,
          "req=%d eff=%d min=%.3f rays=%d | small=%s/%d" % (
              wt_big["requested_samples"], wt_big["samples"], wt_big["min"],
              wt_big["n_rays"], wt_small["truncated"], wt_small["samples"]))

    # 18. thread_engagement：M8 解析值（小径 d-1.082532P、底孔查表）+ 同轴分段合并 + 分档判定
    minor8 = 8.0 - 1.082532 * 1.25                     # 6.646835
    plate = k.box([0, 0, 0], 40, 40, 12)
    thru = k.boolean("subtract", plate, k.cylinder([10, 10, 0], 6.8, 12))
    blindb = k.boolean("subtract", plate, k.cylinder([10, 10, 0], 6.8, 10))
    gapb = k.boolean("subtract", plate, k.cylinder([10, 10, 0], 6.8, 5))
    gapb = k.boolean("subtract", gapb, k.cylinder([10, 10, 6], 6.8, 4))
    tightb = k.boolean("subtract", plate, k.cylinder([10, 10, 0], 5.0, 12))
    looseb = k.boolean("subtract", plate, k.cylinder([10, 10, 0], 9.0, 12))
    tface = [it.idx for it in k.topo(tightb).items if it.kind == "face" and it.geom == "cylinder"]
    lface = [it.idx for it in k.topo(looseb).items if it.kind == "face" and it.geom == "cylinder"]
    th = k.k_thread_engagement(thru, spec="M8")
    sh = k.k_thread_engagement(blindb, spec="M8x1.25")
    gp = k.k_thread_engagement(gapb, spec="M8")
    sp = k.k_thread_engagement(blindb, spec="M8", min_ratio=1.0)
    ti = k.k_thread_engagement(tightb, faces=tface, spec="M8")
    lo = k.k_thread_engagement(looseb, faces=lface, spec="M8")
    none = k.k_thread_engagement(box, spec="M8")
    auto_ti = k.k_thread_engagement(tightb, spec="M8")
    err3 = None
    try:
        k.k_thread_engagement(plate, spec="M7.3")
    except Exception as ex:
        err3 = getattr(ex, "code", type(ex).__name__)
    check("thread_engagement M8 解析值/1.5 倍判定/同轴合并/尺寸分档",
          close(th["minor_diameter"], minor8, 1e-3) and th["tap_drill"] == 6.8
          and th["pitch"] == 1.25 and th["coarse_pitch"] == 1.25
          and th["thread_len"] == 12.0 and th["engage_ratio"] == 1.5
          and th["verdict"] == "ok" and th["fit"] == "tap_drill"
          and sh["thread_len"] == 10.0 and sh["engage_ratio"] == 1.25
          and sh["verdict"] == "shallow" and sh["min_recommended_length"] == 12.0
          and len(gp["groups"]) == 1 and [f["length"] for f in gp["faces"]] == [5.0, 4.0]
          and gp["thread_len"] == 9.0 and sp["verdict"] == "ok"
          and (ti["fit"], ti["verdict"]) == ("undersize", "tap_wont_fit")
          and (lo["fit"], lo["verdict"]) == ("oversize_no_thread", "no_engagement")
          and none["thread_len"] == 0.0 and none["verdict"] == "no_thread_face"
          and auto_ti["verdict"] == "no_thread_face" and auto_ti["groups"] == []
          and any(x["reason"] == "bore_mismatch" and x["bore_diameter"] == 5.0
                  for x in auto_ti["ignored"])
          and err3 == "PARAM_INVALID",
          "minor=%.4f tap=%.1f thru=%.1f/%s blind=%.1f/%s gap=%s/%s tight=%s loose=%s err=%s" % (
              th["minor_diameter"], th["tap_drill"], th["thread_len"], th["verdict"],
              sh["thread_len"], sh["verdict"], gp["thread_len"], sp["verdict"],
              ti["verdict"], lo["verdict"], err3))

    # 19. draft_faces：与 engine.draft_report 同口径（draft=asin(|n·d|)，under_min 优先于 undercut）
    box40 = k.box([0, 0, 0], 40, 40, 20)
    wf = [it.handle for it in k.topo(box40).items if it.kind == "face" and abs(it.normal[2]) < 0.5]
    negd = k.draft(box40, wf, -6.0, (0, 0, 1), [20, 20, 10])
    posd = k.draft(box40, wf, 6.0, (0, 0, 1), [20, 20, 10])
    db = k.k_draft_faces(box40, "z", 1.0)
    tri = k.k_draft_faces(box40, (1, 1, 1), 1.0)
    cn = k.k_draft_faces(k.cone([0, 0, 0], 24.0, 12.0, 10.0), "z", 1.0)
    nd = [r for r in k.k_draft_faces(negd, "z", 1.0) if r["issue"] == "undercut"]
    pd_ = [r for r in k.k_draft_faces(posd, "z", 1.0) if r["issue"] == "undercut"]
    ten = [r for r in k.k_draft_faces(negd, "z", 10.0) if r["sign"] < 0 and r["angle_deg"] < 45.0]
    err4 = None
    try:
        k.k_draft_faces(box40, (0, 0, 0))
    except Exception as ex:
        err4 = getattr(ex, "code", type(ex).__name__)
    ang3 = math.degrees(math.asin(1.0 / math.sqrt(3.0)))          # 35.2644，体对角线解析值
    iss = lambda rows: sorted("" if r["issue"] is None else r["issue"] for r in rows)
    check("draft_faces 角度/倒扣标记/分型面/面积降序/零向量报错",
          len(db) == 6 and all(r["id"].startswith("f") for r in db)
          and [r["area"] for r in db] == sorted((r["area"] for r in db), reverse=True)
          and iss(db) == ["", "parting"] + ["under_min"] * 4
          and sorted(r["angle_deg"] for r in db) == [0.0, 0.0, 0.0, 0.0, 90.0, 90.0]
          and len(tri) == 6 and all(abs(r["angle_deg"] - ang3) < 2e-3 for r in tri)
          and iss(tri) == ["", "", "", "undercut", "undercut", "undercut"]
          and len(nd) == 4 and all(abs(r["angle_deg"] - 6.0) < 1e-3 and r["sign"] < 0 for r in nd)
          and len(pd_) == 0 and len(ten) == 4
          and all(r["issue"] == "under_min" for r in ten)
          and [(r["planar"], r["angle_deg"], r["issue"]) for r in cn if r["geom"] == "cone"]
          == [(False, None, None)]
          and iss([r for r in cn if r["angle_deg"] == 90.0]) == ["", "parting"]
          and err4 == "PARAM_INVALID",
          "box=%s tri=%.3f/uc%d neg6=%d@%.1f pos=%d min10=%d cone=%s err=%s" % (
              iss(db), tri[0]["angle_deg"], sum(1 for r in tri if r["issue"] == "undercut"),
              len(nd), nd[0]["angle_deg"], len(pd_), len(ten),
              iss([r for r in cn if r["angle_deg"] == 90.0]), err4))

    # 20. bolt_circle：孔数/解析体积（通孔 + 盲孔 + 非 Z 轴同解析值）+ 弦长重叠保护
    fl = k.box([0, 0, 0], 100, 100, 10)
    tools = k.k_bolt_circle(fl, [50, 50, 0], 8, 80.0, 9.0)      # center 给在出刀面也要能打穿
    cut8 = k.cut_many(fl, tools)
    expect8 = 100 * 100 * 10 - 8 * math.pi * 4.5 ** 2 * 10
    blind = k.cut_many(fl, k.k_bolt_circle(fl, [50, 50, 10], 4, 60.0, 8.0, depth=4.0,
                                           through=False))
    cu = k.box([0, 0, 0], 60, 60, 60)
    side = k.cut_many(cu, k.k_bolt_circle(cu, [30, 30, 30], 6, 20.0, 6.0, axis=[0, 1, 0]))
    expect_side = 60 ** 3 - 6 * math.pi * 3.0 ** 2 * 60
    longt = k.cut_many(fl, k.k_bolt_circle(fl, [50, 50, 0], 8, 80.0, 9.0, span=30.0))
    errs = []
    for kw in ({"count": 6, "pcd": 20.0, "hole_d": 20.0},      # 弦长 10 < 孔径 → 孔连成一片
               {"count": 0, "pcd": 60.0, "hole_d": 8.0},
               {"count": 4, "pcd": 6.0, "hole_d": 8.0},        # pcd <= hole_d
               {"count": 4, "pcd": 60.0, "hole_d": 8.0, "depth": None, "through": False},
               {"count": 4, "pcd": 60.0, "hole_d": -1.0},
               {"count": 4, "pcd": 600.0, "hole_d": 8.0},      # 整圈落在零件之外
               {"count": 4, "pcd": 60.0, "hole_d": 8.0, "span": 0.0},
               {"count": 4, "pcd": 60.0, "hole_d": 8.0, "span": 5.0}):   # span < 板厚 → 打不穿
        try:
            k.k_bolt_circle(fl, [50, 50, 0], **kw)
            errs.append("none")
        except Exception as ex:
            errs.append(getattr(ex, "code", type(ex).__name__))
    cylc = lambda shp: len([1 for it in k.topo(shp).items
                            if it.kind == "face" and it.geom == "cylinder"])
    fc, bc = cylc(cut8), cylc(blind)
    pl = len([1 for it in k.topo(cut8).items if it.kind == "face" and it.geom == "plane"])
    check("bolt_circle 8×Ø9/PCD80 解析体积 + 盲孔 + 侧向孔 + 八种非法参数",
          len(tools) == 8 and close(k.measure(cut8)["volume"], expect8, 2e-4)
          and fc == 8 and pl == 6
          and close(k.measure(blind)["volume"],
                    100 * 100 * 10 - 4 * math.pi * 4.0 ** 2 * 4.0, 2e-4) and bc == 4
          and close(k.measure(side)["volume"], expect_side, 2e-4)
          and close(k.measure(longt)["volume"], expect8, 2e-4)
          and list(k.measure(fl)["bbox"]) == [0.0, 0.0, 0.0, 100.0, 100.0, 10.0]
          and set(errs) == {"PARAM_INVALID"} and len(errs) == 8,
          "vol=%.1f/%.1f cyl=%d plane=%d blind=%.1f/%d side=%.1f/%.1f span30=%.1f errs=%d" % (
              k.measure(cut8)["volume"], expect8, fc, pl, k.measure(blind)["volume"], bc,
              k.measure(side)["volume"], expect_side, k.measure(longt)["volume"], len(errs)))

    # 21) hole_table：同径同深归类、通/盲判定、锥孔锥度、外部 boss 不能算孔
    plate = k.box([0, 0, 0], 60, 60, 8)
    hb = k.cut_many(plate, k.k_bolt_circle(plate, [30, 30, 0], 8, 40.0, 6.0))
    hb = k.boolean("subtract", hb, k.cylinder([10, 10, 4], 8.0, 4.0))     # Ø8 盲孔，口在顶面
    hb = k.boolean("subtract", hb, k.cylinder([50, 10, 0], 5.0, 4.0))     # 阶梯：Ø5 下段
    hb = k.boolean("subtract", hb, k.cylinder([50, 10, 4], 3.0, 4.0))     # 阶梯：Ø3 上段
    hb = k.boolean("unite", hb, k.cylinder([10, 50, 8], 10.0, 4.0))       # 外部 boss，不是孔
    rows = k.k_hole_table(hb)
    by_d = {r["hole_d"]: r for r in rows}
    skips = getattr(k, "_last_hole_skips", []) or []
    cone = k.boolean("subtract", hb, k.cone([30, 50, 0], 8.0, 4.0, 8.0))  # 锥孔 Ø8→Ø4 穿 8 厚
    cr = [r for r in k.k_hole_table(cone) if r["geom"] == "cone"]
    check("hole_table 归类/通盲/阶梯/锥度 + boss 排除 + min_d/probe 开关",
          by_d[6.0]["count"] == 8 and by_d[6.0]["through"] is True
          and close(by_d[6.0]["depth"], 8.0, 1e-3) and len(by_d[6.0]["centers"]) == 8
          and by_d[8.0]["count"] == 1 and by_d[8.0]["through"] is False
          and close(by_d[8.0]["depth"], 4.0, 1e-3)
          and by_d[5.0]["count"] == 1 and by_d[3.0]["count"] == 1
          and close(by_d[5.0]["depth"], 4.0, 1e-3) and close(by_d[3.0]["depth"], 4.0, 1e-3)
          and any(s["reason"] == "not_a_bore" for s in skips)
          and len(cr) == 1 and close(cr[0]["taper_deg"],
                                      math.degrees(math.atan2(4.0, 16.0)), 2e-3)
          and len(k.k_hole_table(hb, min_d=6.5)) == 1
          and k.k_hole_table(hb, probe=False)[0]["through"] is None,
          "D6=%d D8=%s step=%s/%s taper=%.4f/%.4f skip=%s min_d=%d" % (
              by_d[6.0]["count"], by_d[8.0]["through"], by_d[5.0]["depth"], by_d[3.0]["depth"],
              cr[0]["taper_deg"] if cr else -1, math.degrees(math.atan2(4.0, 16.0)),
              sorted(set(s["reason"] for s in skips)), len(k.k_hole_table(hb, min_d=6.5))))

    # 22) undercut_outline：倒扣面沿视图方向的投影外轮廓（红描边用）
    bx = k.box([0, 0, 0], 40, 40, 20)
    wf2 = [it.handle for it in k.topo(bx).items if it.kind == "face" and abs(it.normal[2]) < 0.5]
    negd = k.draft(bx, wf2, -6.0, (0, 0, 1), [20, 20, 10])
    posd = k.draft(bx, wf2, 6.0, (0, 0, 1), [20, 20, 10])
    o1 = k.k_undercut_outline(negd, "z", 1.0)
    o2 = k.k_undercut_outline(negd, (1, 1, 1), 1.0)
    o3 = k.k_undercut_outline(posd, "z", 1.0)
    o4 = k.k_undercut_outline(bx, "z", 1.0, include_parting=True)
    tan_proj = 4 * 40 * 20 * math.tan(math.radians(6))
    bade = None
    try:
        k.k_undercut_outline(bx, "qq")
    except Exception as ex:
        bade = getattr(ex, "code", type(ex).__name__)
    check("undercut_outline 投影面积三重校核（shoelace/GProp/解析）+ 正拔角 0 圈 + 分型面开关",
          o1["count"] == 4 and close(o1["area"], tan_proj, 0.012)
          and close(o1["area"], o1["analytic_area"], 5e-4)
          and o2["count"] == 3 and close(o2["area"], o2["analytic_area"], 5e-4)
          and o3["count"] == 0 and close(o3["area"], 0.0)
          and o4["count"] == 1 and close(o4["area"], 40 * 40, 1e-3)
          and all(lp["n"] >= 4 for lp in o1["loops"]) and bade == "PARAM_INVALID",
          "z=%.2f/%.2f/%.2f iso=%d/%.2f pos=%d part=%.2f err=%s" % (
              o1["area"], o1["analytic_area"], tan_proj, o2["count"], o2["area"],
              o3["count"], o4["area"], bade))

    # 23) thread_cut：真螺旋切削，体积必须命中 Pappus 解析值，且牙型在轴向上真的错开半螺距
    def groove_per_turn(d, pt, r_root):
        r_o = r_root + min(0.5 * d - r_root, 0.541 * 0.866025 * pt)
        r_i = r_root - min(0.2 * pt, 0.15 * r_root)
        ww = (r_o - r_i) * math.tan(math.radians(30.0))
        hw = ww * (r_o - r_root) / (r_o - r_i)
        return 2 * math.pi * ((2 * r_root + r_o) / 3) * hw * (r_o - r_root)

    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    p8 = 1.25
    per = groove_per_turn(8.0, p8, 3.4)
    thru_body = k.boolean("subtract", k.box([0, 0, 0], 30, 30, 10), k.cylinder([15, 15, 0], 6.8, 10))
    v_thru = k.measure(thru_body)["volume"]
    t_thr = k.k_thread_cut(thru_body, [15, 15, 0], (0, 0, 1), "M8x1.25")
    i_thr = k._last_thread_info
    rem_thr = v_thru - k.measure(t_thr)["volume"]
    blind_body = k.boolean("subtract", k.box([0, 0, 0], 30, 30, 10),
                           k.cylinder([15, 15, 5], 6.8, 5.0))
    v_bl = k.measure(blind_body)["volume"]
    t_bl = k.k_thread_cut(blind_body, [15, 15, 10], (0, 0, 1), "M8", depth=5.0, through=False)
    i_bl = k._last_thread_info
    rem_bl = v_bl - k.measure(t_bl)["volume"]
    nf_thr = len([1 for it in k.topo(t_thr).items if it.kind == "face"])
    nbs = len([1 for it in k.topo(t_thr).items if it.kind == "face" and it.geom == "bspline"])

    def groove_centers(shp, deg, r_probe):
        cl = BRepClass3d_SolidClassifier(shp)
        _nv, u2, v2 = k._basis((0, 0, 1))
        a = math.radians(deg)
        co, si = math.cos(a), math.sin(a)
        out, prev = [], False
        z = 0.4
        while z < 9.9:
            pt = gp_Pnt(*[15 + r_probe * (co * u2[j] + si * v2[j]) for j in range(2)] + [z])
            cl.Perform(pt, 1e-6)
            inv = str(cl.State()).endswith("TopAbs_OUT")
            if inv and not prev:
                out.append(z)
            elif prev and not inv:
                out[-1] = (out[-1] + z) / 2.0
            prev, z = inv, z + 0.05
        return out

    from OCP.gp import gp_Pnt
    c0 = groove_centers(t_thr, 0, 3.70)
    c180 = groove_centers(t_thr, 180, 3.70)
    pitch_meas = c0[1] - c0[0] if len(c0) > 1 else -1
    half = min(abs(((a - b) % p8) - 0.5 * p8) for a in c0 for b in c180) if c0 and c180 else 9
    terrs = []
    for kw, sp in (({"major_radius": 1.0}, "M8x1.25"), ({"through": False}, "M8x1.25"),
                   ({"root_radius": 9.0}, "M8x1.25")):
        try:
            k.k_thread_cut(thru_body, [15, 15, 0], (0, 0, 1), sp, **kw)
            terrs.append("NO-RAISE")
        except Exception as ex:
            terrs.append(getattr(ex, "code", type(ex).__name__))
    for bad_sp in ("XX", "M99", "M8x0"):
        try:
            k.k_thread_cut(thru_body, [15, 15, 0], (0, 0, 1), bad_sp)
            terrs.append("NO-RAISE")
        except Exception as ex:
            terrs.append(getattr(ex, "code", type(ex).__name__))
    check("thread_cut 真螺旋：Pappus 体积命中(通/盲) + 半螺距相位错开 + 六种非法参数",
          close(rem_thr, per * 10 / p8, 0.02) and i_thr["bore_found"] is True
          and i_thr["root_radius"] == 3.4 and nf_thr > 20 and nbs >= 8
          and close(rem_bl, per * 5 / p8, 0.02) and i_bl["turns"] == 4
          and close(pitch_meas, p8, 0.03) and half < 0.08
          and set(terrs) == {"PARAM_INVALID"} and len(terrs) == 6,
          "thr=%.3f/%.3f bl=%.3f/%.3f faces=%d bspline=%d pitch=%.3f half=%.3f err=%s" % (
              rem_thr, per * 10 / p8, rem_bl, per * 5 / p8, nf_thr, nbs, pitch_meas, half,
              terrs))

    # 24) hole_table 图案分组 + 一句话汇总（PCD / 网格 / 单孔，通孔+沉孔要并成一组）
    gp = k.box([0, 0, 0], 100, 100, 8)
    gb = k.cut_many(gp, k.k_bolt_circle(gp, [65, 65, 0], 6, 50.0, 5.0))          # 6x PCD50 通
    gb = k.cut_many(gb, k.k_bolt_circle(gb, [65, 65, 8], 6, 50.0, 8.0,          # 同 PCD 沉孔
                                        depth=3.0, through=False))
    for x, y in ((8, 8), (18, 8), (28, 8), (8, 16), (18, 16), (28, 16)):         # 3x2 阵列 10x8
        gb = k.boolean("subtract", gb, k.cylinder([x, y, 0], 3.0, 8))
    gb = k.boolean("subtract", gb, k.cylinder([92, 8, 0], 7.0, 8))               # 单孔
    prows = k.k_hole_table(gb)
    pb = {r["hole_d"]: r for r in prows}
    bc, gr = pb[5.0]["pattern"], pb[3.0]["pattern"]
    sg = pb[8.0]["pattern"]
    su = k.k_hole_summary()
    gbc = next(g for g in su["groups"] if g["kind"] == "bolt_circle")
    gp_ = gr["pdir"]
    ax_ = pb[3.0]["axis"]
    sv = [ax_[1] * gp_[2] - ax_[2] * gp_[1], ax_[2] * gp_[0] - ax_[0] * gp_[2],
          ax_[0] * gp_[1] - ax_[1] * gp_[0]]                       # 次方向 = axis × pdir
    pu = sorted({round(sum(c[i] * gp_[i] for i in range(3)), 3) for c in pb[3.0]["centers"]})
    pv = sorted({round(sum(c[i] * sv[i] for i in range(3)), 3) for c in pb[3.0]["centers"]})
    check("hole_table 图案分组（bolt_circle/grid/single）+ 汇总去重（孔位 vs 特征数）",
          bc["kind"] == "bolt_circle" and close(bc["pcd"], 50.0, 1e-3)
          and close(bc["center"][0], 65.0, 1e-3) and close(bc["center"][1], 65.0, 1e-3)
          and bc["count_on_circle"] == 6 and bc["uniform"] is True and bc["n"] == 6
          and gr["kind"] == "grid" and gr["nx"] == 3 and gr["ny"] == 2
          and close(gr["pitch_x"], 10.0, 1e-3) and close(gr["pitch_y"], 8.0, 1e-3)
          # pdir 是世界向量：孔心投到 pdir 上应有 3 个不同值、跨度 2*pitch_x；投到 axis×pdir
          # 上应有 2 个不同值、跨度 pitch_y。angle_deg 相对内部视图基，不能当世界角用。
          and abs(math.hypot(*gp_) - 1.0) < 1e-5 and abs(sum(ax_[i] * gp_[i] for i in range(3))) < 1e-5
          and len(pu) == gr["nx"] and abs((pu[-1] - pu[0]) - (gr["nx"] - 1) * gr["pitch_x"]) < 1e-3
          and len(pv) == gr["ny"] and abs((pv[-1] - pv[0]) - (gr["ny"] - 1) * gr["pitch_y"]) < 1e-3
          and sg["kind"] == "bolt_circle" and pb[7.0]["pattern"]["kind"] == "single"
          and su["total_holes"] == 13 and gbc["holes"] == 6 and gbc["features"] == 12
          and len(gbc["sizes"]) == 2 and "6×PCD50" in su["text"] and "3×2 孔阵" in su["text"]
          and "单孔" in su["text"] and "pattern" not in k.k_hole_table(gb, pattern=False)[0],
          "bc pcd=%.2f c=%s n=%d | grid %sx%s pitch %.2f/%.2f pdir=%s | holes=%d features=%d | %s" % (
              bc["pcd"], bc["center"], bc["n"], gr["nx"], gr["ny"], gr["pitch_x"], gr["pitch_y"],
              gp_, gbc["holes"], gbc["features"], su["text"]))

    # 25) undercut_outline 的 style 透传 + 形心标注（梯形形心有解析解，拿来当预言）
    st0 = k.k_undercut_outline(negd, "z", 1.0)
    st1 = k.k_undercut_outline(negd, "z", 1.0, style={"labels": True})
    st2 = k.k_undercut_outline(negd, "z", 1.0, style={"color": "#0000ff", "width": 1.5,
                                                     "dash": [2, 1], "labels": True})
    st3 = k.k_undercut_outline(negd, "z", 1.0, style={"labels": False})
    t6 = 10 * math.tan(math.radians(6))
    ta, tb, th = 40 + 2 * t6, 40 - 2 * t6, 2 * t6
    off = abs(th / 3.0 * (ta + 2 * tb) / (ta + tb) - th / 2.0)     # 形心偏离 bbox 中心（朝长底）
    devs = []
    for lp, lb in zip(st1["loops"], st1["labels"]):
        xs = [p[0] for p in lp["points"]]
        ys = [p[1] for p in lp["points"]]
        du, dv = lb["u"] - (min(xs) + max(xs)) / 2.0, lb["v"] - (min(ys) + max(ys)) / 2.0
        devs.append((min(abs(du), abs(dv)), abs(du) + abs(dv)))
    serr = []
    for bad in (5, {"width": 0}, {"color": 123}, {"dash": 5}):
        try:
            k.k_undercut_outline(negd, "z", 1.0, style=bad)
            serr.append("NO-RAISE")
        except Exception as ex:
            serr.append(getattr(ex, "code", type(ex).__name__))
    check("undercut_outline style 只增 labels/style 两键 + 形心命中梯形解析 + 四种非法 style",
          set(st1) - set(st0) == {"labels", "style"}
          and close(st1["area"], st0["area"], 1e-9) and st1["count"] == st0["count"] == 4
          and len(st1["labels"]) == 4
          and st1["style"] == {"color": "#e03131", "width": 0.6, "dash": None, "labels": True}
          and st2["style"]["color"] == "#0000ff" and st2["style"]["width"] == 1.5
          and st2["style"]["dash"] == [2, 1] and st3["labels"] == []
          and all(d[1] > off * 0.8 for d in devs)
          and all(abs(d[1] - off) < 4e-3 for d in devs) and all(d[0] < 1e-3 for d in devs)
          and all(l["area"] > 0 and "face_index" in l for l in st1["labels"])
          and set(serr) == {"PARAM_INVALID"} and len(serr) == 4,
          "off=%.4f devs=%s echo=%s err=%s" % (
              off, [(round(a, 4), round(b, 4)) for a, b in devs], st1["style"], serr))

    # 26) thread_cut 退刀槽：体积和牙型分账、槽落在孔底、套管上不再把外径当底孔
    rl = k.k_thread_cut(blind_body, [15, 15, 10], (0, 0, 1), "M8", depth=5.0, through=False,
                        relief={"width": 1.5, "depth": 1.0})
    ir = k._last_thread_info
    ideal_ann = math.pi * ((3.4 + 1.0) ** 2 - 3.4 ** 2) * 1.5
    ledger = k.measure(blind_body)["volume"] - k.measure(rl)["volume"]
    tube = k.boolean("subtract", k.cylinder([0, 0, 0], 9.0, 10), k.cylinder([0, 0, 0], 6.8, 10))
    rt = k.k_thread_cut(tube, [0, 0, 10], (0, 0, 1), "M8", relief={"width": 1.2, "depth": 1.5})
    it = k._last_thread_info
    rboth = k.k_thread_cut(thru_body, [15, 15, 0], (0, 0, 1), "M8x1.25",
                           relief={"width": 1.0, "depth": 0.8}, relief_end="both")
    ib = k._last_thread_info
    rc = k.k_thread_cut(thru_body, [15, 15, 0], (0, 0, 1), "M8x1.25",
                        relief={"width": 999.0, "depth": 0.8}, relief_end="both")
    iw = k._last_thread_info
    rer = []
    for kw in ({"relief": 5}, {"relief": {"width": 1.0}}, {"relief": {"width": -1, "depth": 1}},
              {"relief": {"width": 1, "depth": 1}, "relief_end": "xx"}):
        try:
            k.k_thread_cut(thru_body, [15, 15, 0], (0, 0, 1), "M8x1.25", **kw)
            rer.append("NO-RAISE")
        except Exception as ex:
            rer.append(getattr(ex, "code", type(ex).__name__))
    check("thread_cut relief：槽体积独立记账 + 落孔底 + 套管认内孔 + both 两端 + 宽超出板厚夹断合并",
          ir["removed_volume"] == i_bl["removed_volume"]
          and ir["relief"]["bands"] == [[-5.0, -3.5]] and ir["relief"]["r_out"] == 4.4
          and ir["relief"]["volume"] > 0 and ir["relief"]["volume"] < ideal_ann
          and close(ir["relief"]["volume"], ir["relief"]["expected"], 0.06)
          and close(ledger, ir["removed_volume"] + ir["relief"]["volume"], 0.002)
          and it["bore_found"] is True and it["root_radius"] == 3.4
          and it["relief"]["material_fraction"] < 0.8
          and close(k.measure(tube)["volume"] - k.measure(rt)["volume"],
                    it["removed_volume"] + it["relief"]["volume"], 0.002)
          and len(ib["relief"]["bands"]) == 2 and ib["relief"]["bands"][0][0] >= 0.0
          and ib["relief"]["bands"][1][1] <= 10.0 + 1e-6
          # width 大到超过板厚：夹到 [0,10]，both 的两条重叠后合并成一条，clamped 如实报 True
          and iw["relief"]["bands"] == [[0.0, 10.0]] and iw["relief"]["band_width"] == [10.0]
          and iw["relief"]["clamped"] is True and iw["relief"]["end"] == "both"
          and close(k.measure(thru_body)["volume"] - k.measure(rc)["volume"],
                    iw["removed_volume"] + iw["relief"]["volume"], 0.002)
          and set(rer) == {"PARAM_INVALID"} and len(rer) == 4,
          "relief=%.3f(理想环%.3f 预估%.3f) 分账=%.3f=%.3f+%.3f tube_r=%.2f frac=%.3f bands=%s "
          "夹断=%s" % (
              ir["relief"]["volume"], ideal_ann, ir["relief"]["expected"], ledger,
              ir["removed_volume"], ir["relief"]["volume"], it["root_radius"],
              it["relief"]["material_fraction"], ib["relief"]["bands"], iw["relief"]["bands"]))

    # 27) pattern 的基准向量：起始孔由几何定（视图基极角最小 / 离质心最远），与钻孔顺序无关
    def _mk(order):
        pp = k.box([0, 0, 0], 100, 100, 8)
        return k.cut_many(pp, [k.cylinder([65 + 25 * math.cos(math.radians(a * 60.0)),
                                           65 + 25 * math.sin(math.radians(a * 60.0)), 0],
                                          5.0, 8) for a in order])
    pa, pbk, pck = _mk([0, 1, 2, 3, 4, 5]), _mk([5, 4, 3, 2, 1, 0]), _mk([2, 0, 4, 1, 5, 3])
    ra = k.k_hole_table(pa)[0]
    rb = k.k_hole_table(pbk)[0]
    rk = k.k_hole_table(pck)[0]
    rc = k.k_hole_table(k.transform(pbk, rotate={"axis_point": [65, 65, 0],
                                                 "axis_dir": [0, 0, 1],
                                                 "angle_deg": 17}))[0]
    pa_, pb_, pc_ = ra["pattern"], rb["pattern"], rc["pattern"]
    centers, ctr = rb["centers"], pb_["center"]
    tr = [7.0, 3.0, 11.0]                             # 平移量，验 phi/方向与位置无关
    _, bu, bv = k._basis(pb_["axis"])                  # phi 零点 = 视图基 uu（不是世界 X）
    pol = lambda c: round(math.degrees(math.atan2(    # noqa: E731
        sum((c[i] - ctr[i]) * bv[i] for i in range(3)),
        sum((c[i] - ctr[i]) * bu[i] for i in range(3)))), 4)
    rd, td, ax = pb_["radial_dir"], pb_["tangent_dir"], pb_["axis"]
    sc = centers[pb_["start_index"]]
    rel = sorted(round(math.degrees(math.atan2(sum((c[i] - ctr[i]) * td[i] for i in range(3)),
                                               sum((c[i] - ctr[i]) * rd[i] for i in range(3)))), 1)
                 for c in centers)
    grb = next(r for r in k.k_hole_table(gb) if r["hole_d"] == 3.0)
    gd, gc = grb["pattern"], grb["centers"]
    gpp = [gc[gd["start_index"]][i] - gd["center"][i] for i in range(3)]
    gmax = max(math.sqrt(sum((c[i] - gd["center"][i]) ** 2 for i in range(3))) for c in gc)
    ggx = [gd["axis"][1] * gd["pdir"][2] - gd["axis"][2] * gd["pdir"][1],
           gd["axis"][2] * gd["pdir"][0] - gd["axis"][0] * gd["pdir"][2],
           gd["axis"][0] * gd["pdir"][1] - gd["axis"][1] * gd["pdir"][0]]
    gu = sorted({round(sum(c[i] * gd["pdir"][i] for i in range(3)), 3) for c in gc})
    gv = sorted({round(sum(c[i] * ggx[i] for i in range(3)), 3) for c in gc})
    check("pattern 基准向量：start 走几何且反向钻孔一致 / 单位正交右手系 / 网格取最远角点",
          pa_["kind"] == pb_["kind"] == "bolt_circle" and pa_["n"] == 6
          # 顺序无关：同一批孔换个钻孔顺序，几何字段必须逐位相等（只有 start_index 跟着数组走）
          and all(pa_[kk] == pb_[kk] for kk in ("start_center", "radial_dir", "tangent_dir",
                                                "phi_deg", "angle_deg", "pdir", "pcd", "center"))
          and pb_["start_center"] == sc and pb_["start_index"] != 0
          # centers 数组本身也是规范序（与钻孔顺序无关），所以 start_index 也是可复现的
          and rk["centers"] == centers and rk["pattern"]["start_index"] == pb_["start_index"]
          and all(rk["pattern"][kk] == pb_[kk] for kk in ("start_center", "radial_dir", "phi_deg"))
          and close(math.hypot(*[sc[i] - ctr[i] for i in range(3)]), 25.0, 1e-3)
          # 三个方向都是世界单位向量、两两垂直，tangent = axis × radial（前端画箭头靠这个）
          and abs(math.hypot(*rd) - 1.0) < 1e-5 and abs(math.hypot(*td) - 1.0) < 1e-5
          and abs(sum(rd[i] * ax[i] for i in range(3))) < 1e-5
          and abs(sum(td[i] * ax[i] for i in range(3))) < 1e-5
          and abs(sum(rd[i] * td[i] for i in range(3))) < 1e-5
          and all(abs(td[i] - (ax[1] * rd[2] - ax[2] * rd[1] if i == 0 else
                              ax[2] * rd[0] - ax[0] * rd[2] if i == 1 else
                              ax[0] * rd[1] - ax[1] * rd[0])) < 1e-5 for i in range(3))
          and all(abs(rd[i] - (sc[i] - ctr[i]) / 25.0) < 1e-4 for i in range(3))
          and pb_["pdir"] == pb_["radial_dir"] and pb_["phi_deg"] == pb_["start_phi_deg"]
          # 解析预言：起始孔 = 六个里视图基极角最小者；以 (rd,td) 为基量六支，落在 0/±60/±120/180
          and min(pol(c) for c in centers) == pb_["start_phi_deg"] == pb_["phi_deg"]
          and rel == [-120.0, -60.0, 0.0, 60.0, 120.0, 180.0]
          # 整件绕孔轴转 17°：基准孔跟着件走（极角 +17），证明它是几何选出来的
          and abs(pc_["phi_deg"] - pb_["phi_deg"] - 17.0) < 0.01
          and abs(math.hypot(*pc_["radial_dir"]) - 1.0) < 1e-5
          and close(math.hypot(*[rc["centers"][pc_["start_index"]][i] - pc_["center"][i]
                                 for i in range(3)]), 25.0, 1e-3)
          # 平移整件：极角与方向向量不变（视图基只跟孔轴走，不跟位置走）
          and (lambda rt: rt["pattern"]["phi_deg"] == pb_["phi_deg"]
               and rt["pattern"]["radial_dir"] == rd
               and all(abs(rt["pattern"]["center"][i] - pb_["center"][i] - tr[i]) < 1e-6
                       for i in range(3)))(
              k.k_hole_table(k.transform(pbk, translate=tr))[0])
          # 网格：start = 离质心最远的角点，pdir 与它同侧（符号规范化后不会翻面）
          and gd["kind"] == "grid" and gd["phi_deg"] == gd["start_phi_deg"]
          and close(math.hypot(*gpp), gmax, 1e-6)
          and sum(gpp[i] * gd["radial_dir"][i] for i in range(3)) > 0
          and abs(sum(gd["pdir"][i] * gd["axis"][i] for i in range(3))) < 1e-5
          and abs(math.hypot(*gd["pdir"]) - 1.0) < 1e-5
          and len(gu) == gd["nx"] and len(gv) == gd["ny"]
          and abs((gu[-1] - gu[0]) - (gd["nx"] - 1) * gd["pitch_x"]) < 1e-3
          and abs((gv[-1] - gv[0]) - (gd["ny"] - 1) * gd["pitch_y"]) < 1e-3
          and sum(gd["pdir"][i] * gd["radial_dir"][i] for i in range(3)) > 0.9,
          "start=%s phi=%.4f rel=%s 反向 start=%s | 转 17° phi=%.4f | grid start=%s r=%.4f/%.4f "
          "pdir=%s rd=%s" % (pb_["start_center"], pb_["phi_deg"], rel, pa_["start_center"],
                             pc_["phi_deg"], gd["start_center"], math.hypot(*gpp), gmax,
                             gd["pdir"], gd["radial_dir"]))

    # 28) engagement 逐孔：sufficient（牙数够）≠ reachable（扣掉盲孔收尾不完整牙还攻得到）
    eb = k.box([0, 0, 0], 70, 40, 20)
    eb = k.boolean("subtract", eb, k.cylinder([12, 20, 0], 6.8, 20))        # M8 通孔
    eb = k.boolean("subtract", eb, k.cylinder([35, 20, 7.5], 6.8, 12.5))    # 盲 12.5 够牙攻不到
    eb = k.boolean("subtract", eb, k.cylinder([58, 20, 14], 6.8, 6))        # 盲 6 牙数也不够
    eb = k.boolean("subtract", eb, k.cylinder([20, 8, 0], 8.5, 20))         # 底孔 8.5 不认
    e3 = k.k_thread_engagement(eb, spec="M8x1.25", min_ratio=1.5)
    hs = e3["holes"]
    need, relv = 1.5 * 8.0, 0.75 * 1.25                                     # 12.0 / 0.9375
    byx = {round(h["center"][0], 1): h for h in hs}
    thru, b125, b6 = byx[12.0], byx[35.0], byx[58.0]
    check("engagement 逐孔 + summary：通孔 suff==reach，盲孔 12.5 差 0.4375，底孔偏大不进 holes",
          e3["verdict"] == "ok" and len(hs) == 3
          and e3["summary"] == {"n_holes": 3, "insufficient": 1, "unreachable": 2}
          and [h["thread_len"] for h in hs] == [20.0, 12.5, 6.0]            # 长->短，稳定可依赖
          and thru["through"] is True and thru["blind"] is False
          and thru["tap_relief"] == 0.0 and thru["usable_len"] == 20.0
          and thru["sufficient"] is True and thru["reachable"] is True
          and thru["short_by"] == 0.0 and thru["reason"] == ""
          and b125["blind"] is True and b125["through"] is False
          and close(b125["tap_relief"], relv, 1e-9)
          and close(b125["usable_len"], 12.5 - relv, 1e-6)
          and b125["sufficient"] is True and b125["reachable"] is False     # 这就是两者的差别
          and close(b125["short_by"], need - (12.5 - relv), 1e-6)
          and b125["reason"] == "blind_run_out"
          and close(b125["reachable_ratio"], (12.5 - relv) / need, 1e-3)
          and b6["sufficient"] is False and b6["reachable"] is False
          and b6["reason"] == "too_short"
          and close(b6["short_by"], need - (6.0 - relv), 1e-6)
          # 入刀端在开口侧、bottom 在孔底，(center-bottom)·axis == 孔深（世界系，能直接画）
          and b125["center"][2] == 20.0 and b125["bottom"][2] == 7.5
          and close(sum((b125["center"][i] - b125["bottom"][i]) * b125["axis"][i]
                        for i in range(3)), 12.5, 1e-6)
          and all(h["bore_diameter"] == 6.8 and h["need_length"] == 12.0 for h in hs)
          # 底孔 8.5 超出 M8 判定带 -> 只在 ignored 里，别画成「螺纹攻不到位」
          and 8.5 not in [h["bore_diameter"] for h in hs]
          and any(i.get("bore_diameter") == 8.5 and i["reason"] == "bore_mismatch"
                  for i in e3["ignored"])
          and len(e3["groups"]) == 3 and e3["thread_len"] == 20.0           # 老口径不动
          and e3["thread_len_min"] == 6.0
          and set(hs[0]) >= {"fit", "face_indices", "ratio_needed", "axis"},
          "holes=%s 12.5 usable=%.4f short=%.4f rel=%.4f | 6 %s | summary=%s" % (
              [(h["thread_len"], h["sufficient"], h["reachable"]) for h in hs],
              b125["usable_len"], b125["short_by"], b125["tap_relief"], b6["reason"],
              e3["summary"]))

    # 29) k_parting_line：切带按**面法向**定（边没有法向），缝合边不算边界，曲面穿内部要明说
    pbx = k.box([0, 0, 0], 40, 20, 10)
    p1 = k.k_parting_line(pbx, "z")
    ph = k.boolean("subtract", k.box([0, 0, 0], 40, 40, 12), k.cylinder([20, 20, 0], 16.0, 12))
    p2 = k.k_parting_line(ph, "z")
    p3 = k.k_parting_line(k.cylinder([0, 0, 0], 16.0, 10), "z")
    p4 = k.k_parting_line(k.sphere([0, 0, 0], 40), "z")
    p5 = k.k_parting_line(pbx, [0, 1, 1])
    per = []
    for kw in ({"tol": 0}, {"tol": -1}, {"tol": 90}, {"tol": "x"}, {"direction": "qq"},
              {"direction": [1, 0]}, {"direction": [0, 0, 0]}):
        try:
            k.k_parting_line(pbx, **kw)
            per.append("NO-RAISE")
        except Exception as ex:
            per.append(getattr(ex, "code", type(ex).__name__))
    dfac = [r["face_index"] for r in k.k_draft_faces(pbx, "z", 0.0) if r["issue"] == "parting"]
    check("parting_line：盒子 2 环 800 / 带孔含孔口圆 / 缝合边不算边界 / 球只报 crossed / tol 单位是度",
          # 盒子沿 Z：4 侧壁是切带面，4 条竖边是带内棱 -> 顶/底两个 40x20 方环
          p1["count"] == 2 and p1["tol_deg"] == 0.5 and p1["direction"] == "z"
          and all(lp["closed"] and lp["flat"] and not lp["degenerate"] for lp in p1["loops"])
          and [lp["area"] for lp in p1["loops"]] == [800.0, 800.0]
          and close(p1["area"], 40 * 20 * 2, 1e-9) and p1["open_chains"] == []
          and p1["dropped"] == 4 and p1["faces"] == [0, 1, 2, 3]
          and p1["plane_candidates"] == [0.0, 10.0] and p1["crossed_faces"] == []
          and p1["bbox"] == [-20.0, 0.0, 0.0, 40.0]                         # 视图 (u,v) 里的框
          and p1["parting_faces"] == dfac                                   # 与 k_draft_faces 同源
          and len(p1["loops"][0]["points"]) == 5
          and p1["loops"][0]["points"][0] == p1["loops"][0]["points"][-1]
          # ⌀16 通孔：孔口两条圆也是候选。缝合边若被串进来，两条圆会连成 8 字 -> 面积抵成 0
          and p2["count"] == 4 and [round(lp["area"]) for lp in p2["loops"]] == [1600, 1600, 201, 201]
          and p2["plane_candidates"] == [0.0, 12.0] and p2["dropped"] == 5
          and abs(p2["loops"][2]["area"] - math.pi * 64) < 1.0              # 圆是折线逼近（弦高 0.01）
          # 一根圆柱：侧壁整面切带，两条封口圆是候选，缝合边（1 条）丢掉
          and p3["count"] == 2 and p3["dropped"] == 1 and p3["crossed_faces"] == []
          and abs(p3["area"] - 2 * math.pi * 64) < 2.0
          # 球：切带是赤道，从面内部穿过，那里根本没有边 -> 0 环 + crossed_faces 说清楚
          and p4["count"] == 0 and p4["loops"] == [] and p4["crossed_faces"] == [0]
          and p4["plane_candidates"] == [] and p4["faces"] == []
          # 沿 [0,1,1]：d 躺在端面自身平面里，环是真的、投影面积是 0 -> 必须标 degenerate
          and p5["count"] == 2 and p5["degenerate"] == 2 and p5["area"] == 0.0
          and p5["plane_candidates"] == []
          and set(per) == {"PARAM_INVALID"} and len(per) == 7,
          "box=%s cand=%s drop=%d part=%s | hole=%s | cyl=%.2f(解析%.2f) | 球=%s | 斜=%s err=%s" % (
              [lp["area"] for lp in p1["loops"]], p1["plane_candidates"], p1["dropped"],
              p1["parting_faces"], [lp["area"] for lp in p2["loops"]], p3["area"],
              2 * math.pi * 64, p4["crossed_faces"], p5["degenerate"], per))

    # 30) K_THREAD_TABLE_GB：纯数据表必须与**在用的** K_THREAD_COARSE / K_TAP_DRILL / _thread_spec
    #     逐项一致（不一致就是校平失败），且每行自洽：minor = d−1.082532·P，minor < tap < d。
    #     坑② 已修（DSH，2026-12-03）：M3.5 的攻丝底孔 2.9 补进 K_TAP_DRILL，这里改成"必须有且相等"。
    tb = k.K_THREAD_TABLE_GB
    gp_ = [x for x in tb if tb[x]["pitch"] != k.K_THREAD_COARSE.get(x)]
    gd_ = [x for x in tb if x in k.K_TAP_DRILL and tb[x]["tap"] != k.K_TAP_DRILL[x]]
    gm_ = [x for x in tb if tb[x]["minor"] != round(float(x) - 1.082532 * tb[x]["pitch"], 4)]
    go_ = [x for x in tb if not (tb[x]["minor"] < tb[x]["tap"] < float(x))]
    gs_ = [x for x in tb if k._thread_spec("M" + x) != (float(x), tb[x]["pitch"], x)]
    check("K_THREAD_TABLE_GB M3–M24：与粗牙表/钻头表/_thread_spec 零冲突，minor<tap<d",
          len(tb) == 16 and set(tb) <= set(k.K_THREAD_COARSE)
          and k.K_TAP_DRILL.get("3.5") == tb["3.5"]["tap"]
          and gp_ == [] and gd_ == [] and gm_ == [] and go_ == [] and gs_ == []
          and sorted(float(x) for x in tb) == [3.0, 3.5, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 11.0,
                                               12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0]
          # 运行时出口（check 28 的 M8 板）必须报同一组数，表才不是孤岛
          and (e3["pitch"], e3["minor_diameter"], e3["tap_drill"]) == (
              tb["8"]["pitch"], tb["8"]["minor"], tb["8"]["tap"]),
          "pitch差=%s 钻头差=%s 小径差=%s 序错=%s spec差=%s | 运行时 M8=%g/%g/%g 表=%g/%g/%g" % (
              gp_, gd_, gm_, go_, gs_, e3["pitch"], e3["minor_diameter"], e3["tap_drill"],
              tb["8"]["pitch"], tb["8"]["minor"], tb["8"]["tap"]))

    # 31) k_compare_shapes：两份几何对账必须到解析级，不能只自洽。
    #     cb1/cpy1 是同参数**重新建**的盒子（TopoDS 之间不 IsSame），必须配成 identical/0/0；
    #     cb1 vs 钻掉 ⌀8×6.5 通孔的 cd1，对称差恰是孔体积 π·4²·6.5=326.7256；
    #     抬高 0.1 的件：对称差 = 40·25·0.1 = 100、最大偏差 = 0.1、判 near。
    #     注意 cb2 单独建：布尔会把容差写回操作数，别拿要当基准的 cb1 去减。
    #     API 坑（踩过两次，写死在这儿）：k.box(origin,…) 第一位是**角点**（0..40），
    #     k.cylinder(base_center, diameter, height) 第二位是**直径**；孔要吃满整圆
    #     就得放在 XY 中心 (20,12.5)，z 跨度必须完整盖过板厚，差 0.5 就少切一截。
    #     hausdorff 锁在 [1, 4]：4.0 是板心到 ⌀8 孔壁的解析上界，采样点不可能更远；下界 1.0
    #     保证 2000 点真的采进了孔区。一旦有人退回 UV 参数域取点，域外幽灵点会把它顶到
    #     25.96 这种数量级，下面的 cd1 vs cd2 自反校核（应为 0）也立刻红。
    cb1 = k.box([0, 0, 0], 40, 25, 6.5)
    cb2 = k.box([0, 0, 0], 40, 25, 6.5)
    cpy1 = k.box([0, 0, 0], 40, 25, 6.5)
    tall1 = k.box([0, 0, 0], 40, 25, 6.6)
    cd1 = k.boolean("subtract", cb2, k.cylinder([20, 12.5, -2], 8, 11))
    # 同参数另建一遍的件，用来做自反校核：两个独立重建的同一零件必须判成完全一致
    cd2 = k.boolean("subtract", k.box([0, 0, 0], 40, 25, 6.5),
                    k.cylinder([20, 12.5, -2], 8, 11))
    hole1 = math.pi * 16.0 * 6.5  # volume_delta = a − b，没钻孔的 a 大，符号是 +
    c_same = k.k_compare_shapes(cb1, cpy1, samples=200)
    c_drill = k.k_compare_shapes(cb1, cd1, samples=2000)  # 够密才采得到 ⌀8 孔，见下面 haus 下界
    c_tall = k.k_compare_shapes(cb1, tall1, samples=200)
    c_refl = k.k_compare_shapes(cd1, cd2, samples=400)
    c_fast = k.k_compare_shapes(cb1, cd1, samples=0, method="volume")
    # 两个"体积一样但形状不一样"的陷阱件：
    #   moved：平移 45mm，体积差 0、面边计数全同，但对称差 = 2V → 两档都必须 differ。
    #   slim ：只宽 0.01，对称差相对值 2.5e-4 落在 tol 内 → 没测距离的 volume 档只能报
    #          volume_match（证据不足不许说一样），测了距离才允许 match。
    moved = k.box([45, 0, 0], 40, 25, 6.5)  # 留 5mm 间隙，别和原件重叠，否则距离真的是 0
    m_vol = k.k_compare_shapes(cb1, moved, method="volume")
    m_srf = k.k_compare_shapes(cb1, moved, samples=200)
    slim = k.box([0, 0, 0], 40.01, 25, 6.5)
    s_vol = k.k_compare_shapes(cb1, slim, method="volume")
    s_srf = k.k_compare_shapes(cb1, slim, samples=200)
    ccodes = []
    for ckw in ({"method": "bogus"}, {"tol": 0}, {"samples": -1}):
        try:
            k.k_compare_shapes(cb1, cd1, **ckw)
        except Exception as cex:
            ccodes.append(getattr(cex, "code", type(cex).__name__))
    check("k_compare_shapes 解析校核：独立重建件自反=0 / 通孔对称差=πr²h / 0.1 抬高=near / 键集恒定 / 等体积平移件不误报 match / 三种非法参数",
          c_same["identical"] and c_same["verdict"] == "match"
          and c_same["symmetric_volume"] == 0.0 and c_same["hausdorff"] == 0.0
          and c_same["matched_faces"] == 6 and c_same["unmatched_faces_a"] == 0
          and c_same["unmatched_faces_b"] == 0 and c_same["faces_a"] == 6 and c_same["edges_a"] == 12
          and close(c_drill["symmetric_volume"], hole1, 1e-4)
          and abs(c_drill["volume_delta"] - hole1) < 1e-3
          and c_drill["verdict"] == "differ" and not c_drill["identical"]
          and c_drill["faces_b"] == 7 and c_drill["edges_b"] == 15
          and c_drill["unmatched_faces_b"] >= 1
          and 1.0 <= c_drill["hausdorff"] <= 4.0 + 1e-6
          and c_refl["identical"] and c_refl["verdict"] == "match"
          and c_refl["symmetric_volume"] == 0.0 and c_refl["hausdorff"] <= 1e-6
          and c_refl["matched_faces"] == 7 and c_refl["faces_a"] == 7
          and close(c_tall["symmetric_volume"], 40 * 25 * 0.1, 1e-3)
          and close(c_tall["hausdorff"], 0.1, 1e-3) and c_tall["verdict"] == "near"
          # 键集必须恒定：DSH 侧拿 r["hausdorff"] 直接取值，少一个键就 KeyError
          and sorted(c_fast.keys()) == sorted(c_drill.keys())
          and c_fast["hausdorff"] is None and c_fast["unmatched_faces_a"] is None
          and c_fast["sample_count"] == 0 and c_fast["sampled"] is False
          and m_vol["volume_delta"] == 0.0 and m_vol["faces_a"] == 6 and m_vol["faces_b"] == 6
          and m_vol["verdict"] == "differ" and m_srf["verdict"] == "differ"
          and m_srf["hausdorff"] > 20.0
          and s_vol["verdict"] == "volume_match" and s_vol["identical"] is False
          and s_srf["verdict"] == "match" and s_srf["identical"] is True
          and s_srf["hausdorff"] is not None and s_srf["hausdorff"] <= 0.02
          and set(ccodes) == {"PARAM_INVALID"} and len(ccodes) == 3,
          "same=%s/%s sym=%g haus=%g 配平=%d/6 | drill sym=%.4f(解析%.4f) dV=%.4f 面=%d/%d 边=%d/%d "
          "haus=%.4f | tall sym=%.4f(解析100) haus=%.4f %s | fast n=%d sampled=%s 键=%d | "
          "平移件 vol=%s srf=%s haus=%.1f | 微宽件 vol=%s srf=%s haus=%s | "
          "自反 %s/%s haus=%g sym=%g 配=%d | err=%s" % (
              c_same["verdict"], c_same["identical"], c_same["symmetric_volume"],
              c_same["hausdorff"], c_same["matched_faces"], c_drill["symmetric_volume"], hole1,
              c_drill["volume_delta"], c_drill["faces_a"], c_drill["faces_b"],
              c_drill["edges_a"], c_drill["edges_b"], c_drill["hausdorff"],
              c_tall["symmetric_volume"], c_tall["hausdorff"], c_tall["verdict"],
              c_fast["sample_count"], c_fast["sampled"], len(c_fast),
              m_vol["verdict"], m_srf["verdict"], m_srf["hausdorff"],
              s_vol["verdict"], s_srf["verdict"], s_srf["hausdorff"],
              c_refl["verdict"], c_refl["identical"], c_refl["hausdorff"],
              c_refl["symmetric_volume"], c_refl["matched_faces"], ccodes))

    # 32) k_shape_signature（DSH #75 批第一项，给 cad.compare 当缓存键）：
    #     同一个件换个 TopoDS 对象必须撞同一个键，真差异必须分开，否则缓存就是把旧结论当真。
    sg_box = k.box([0, 0, 0], 40, 25, 6.5)
    sg_re = k.box([0, 0, 0], 40, 25, 6.5)                       # 独立重建，TopoDS 不 IsSame
    sg_move = k.box([45, 0, 0], 40, 25, 6.5)                    # 同一个件搬走
    sg_ax = k.box([0, 0, 0], 25, 40, 6.5)                       # 90° 换轴：已知局限，应当同键
    sg_thin = k.box([0, 0, 0], 40, 25, 6.4)                     # 薄 0.1 mm
    sg_drill = k.boolean("subtract", k.box([0, 0, 0], 40, 25, 6.5),
                         k.cylinder([20, 12.5, -2], 8, 11))     # 一条 ⌀8 通孔
    g0, g0b, g1, g2, g3, g4 = [k.k_shape_signature(x)
                               for x in (sg_box, sg_re, sg_move, sg_ax, sg_thin, sg_drill)]
    gc_a = k.k_shape_signature(k.compound([sg_box, k.box([100, 0, 0], 40, 25, 6.4)]))
    gc_b = k.k_shape_signature(k.compound([k.box([100, 0, 0], 40, 25, 6.4), sg_box]))
    # 原点重合的两块：顶点按坐标去重会并掉同处一点，全局 euler 随之偏小。
    # 钉住这个已知代价，免得日后有人把 euler 当亏格用而没人发现它偏了。
    gc_ov = k.k_shape_signature(k.compound([sg_box, sg_thin]))
    sg_err = []
    for sg_kw in ({"digits": 0}, {"digits": 13}, {"digits": "x"}, {}):
        try:
            k.k_shape_signature(sg_box if sg_kw else None, **sg_kw)
        except Exception as ex:
            sg_err.append(getattr(ex, "code", type(ex).__name__))
    check("k_shape_signature 缓存键：独立重建同键 / 平移只动 key / 换轴同键(局限) / 0.1mm 与通孔分开 / 多实体与顺序无关 / digits 与 None 报错",
          g0["key"] == g0b["key"] and g0["key"] == k.k_shape_signature(sg_box)["key"]
          and g1["key"] != g0["key"] and g1["key_invariant"] == g0["key_invariant"]
          and g2["key_invariant"] == g0["key_invariant"]
          and g3["key_invariant"] != g0["key_invariant"]
          and g4["key_invariant"] != g0["key_invariant"] and g4["key"] != g0["key"]
          and g4["faces"] == 7 and g4["edges"] == 15 and g4["vertices"] == 10
          and g0["faces"] == 6 and g0["vertices"] == 8 and g0["shells"] == 1 and g0["solids"] == 1
          and g4["face_geom"].get("cylinder") == 1 and g0["face_geom"].get("plane") == 6
          and g4["edge_geom"].get("circle") == 2 and g0["edge_geom"].get("line") == 12
          and g0["extent_sorted"] == [6.5, 25.0, 40.0] and g0["quantum"] > 0
          and g0["truncated"] is False and len(g0["key"]) == 16 and "全等" in g0["note"]
          and gc_a["solids"] == 2 and len(gc_a["per_solid"]) == 2 and gc_a["euler"] == 4
          and gc_a["vertices"] == 16 and gc_ov["vertices"] == 12 and gc_ov["euler"] == 3
          and gc_a["key_invariant"] == gc_b["key_invariant"]
          and gc_a["key_invariant"] != g0["key_invariant"]
          and set(sg_err) == {"PARAM_INVALID"} and len(sg_err) == 4,
          "box key=%s inv=%s | 平移 key变=%s inv同=%s | 90°换轴 inv同=%s | "
          "薄0.1/打孔 inv 分开=%s/%s | 孔件 面边点=%d/%d/%d 面型=%s 边型=%s | "
          "compound solids=%d euler=%d 点=%d per_solid=%s 顺序无关=%s | 原点重合块 点=%d euler=%d | cost=%sms | err=%s" % (
              g0["key"], g0["key_invariant"], g1["key"] != g0["key"],
              g1["key_invariant"] == g0["key_invariant"], g2["key_invariant"] == g0["key_invariant"],
              g3["key_invariant"] != g0["key_invariant"], g4["key_invariant"] != g0["key_invariant"],
              g4["faces"], g4["edges"], g4["vertices"], g4["face_geom"], g4["edge_geom"],
              gc_a["solids"], gc_a["euler"], gc_a["vertices"],
              [p["faces"] for p in gc_a["per_solid"]],
              gc_a["key_invariant"] == gc_b["key_invariant"],
              gc_ov["vertices"], gc_ov["euler"], g4["cost_ms"], sg_err))

    # 34) k_feature_match（DSH #82 §4 契约）：差别条目要"人能读"，更要能被机器排序。
    #     坑在两个方向：相同的东西不许刷屏（否则一个 6 孔件光"相同"就占满 max_items），
    #     整件搬运不许变成 121 条面差。这两条都在这儿钉住。
    #     加/删一个孔必然改写顶面、底面和孔壁，所以 kinds 只钉"第一条是不是孔"和方向，不钉整张表。
    m_box = k.box([0, 0, 0], 40, 25, 6.5)
    m_thru = k.boolean("subtract", k.box([0, 0, 0], 40, 25, 6.5),
                       k.cylinder([20, 12.5, -2], 8, 11))          # ⌀8 通孔
    m_blind = k.boolean("subtract", k.box([0, 0, 0], 40, 25, 6.5),
                        k.cylinder([20, 12.5, 3], 8, 3.5))         # 同位置同径，只从顶面打 3.5 深
    m_wide = k.boolean("subtract", k.box([0, 0, 0], 40, 25, 6.5),
                       k.cylinder([20, 12.5, -2], 9, 11))          # 同一个孔被打到 ⌀9
    m_far = k.box([45, 0, 0], 40, 25, 6.5)                         # 只是搬走，形状一点没变
    m_far_hole = k.boolean("subtract", k.box([45, 0, 0], 40, 25, 6.5),
                           k.cylinder([65, 12.5, -2], 8, 11))      # 搬走的是同一个带孔件
    m_solid = k.box([0, 0, 0], 20, 20, 10)
    m_cav = k.boolean("subtract", m_solid, k.box([2, 2, 2], 16, 16, 6))   # 埋 2mm 壁的封闭空腔
    q_add = k.k_feature_match(m_box, m_thru)
    q_rem = k.k_feature_match(m_thru, m_box)
    q_same = k.k_feature_match(m_box, m_box)
    q_ch = k.k_feature_match(m_thru, m_blind)
    q_dia = k.k_feature_match(m_thru, m_wide)
    q_move = k.k_feature_match(m_box, m_far)
    q_mh = k.k_feature_match(m_thru, m_far_hole)          # 搬运 + 有孔：孔心必须跟面一起对齐
    q_force = k.k_feature_match(m_box, m_thru, hole_probe=True)
    q_noh = k.k_feature_match(m_box, m_thru, use_hole_table=False)
    q_wall = k.k_feature_match(m_solid, m_cav, max_items=6)
    q_err = []
    for q_kw in ({"tol": 0}, {"max_items": -1}, {"wall_samples": "x"}, {"hole_probe": "yes"}):
        try:
            k.k_feature_match(m_box, m_thru, **q_kw)
        except Exception as ex:
            q_err.append(getattr(ex, "code", type(ex).__name__))
    try:
        k.k_feature_match(None, m_box)
        q_err.append("none-passed")
    except Exception as ex:
        q_err.append(getattr(ex, "code", type(ex).__name__))
    Kinds = {"hole_same", "hole_changed", "hole_added", "hole_removed",
             "wall_thickness", "face_area", "bbox_shift"}
    ItemKeys = {"kind", "where", "a", "b", "delta", "severity", "severity_score", "note"}
    allq = (q_add, q_rem, q_same, q_ch, q_dia, q_move, q_mh, q_force, q_noh, q_wall)
    rows = [i for q in allq for i in q["items"]]
    kinds_add = [i["kind"] for i in q_add["items"]]
    kinds_rem = [i["kind"] for i in q_rem["items"]]
    kinds_move = [i["kind"] for i in q_move["items"]]
    kinds_mh = [i["kind"] for i in q_mh["items"]]
    ch_row = [i for i in q_ch["items"] if i["kind"] == "hole_changed"]
    dia_row = [i for i in q_dia["items"] if i["kind"] == "hole_changed"]
    wall_row = [i for i in q_wall["items"] if i["kind"] == "wall_thickness"]
    sev_w = [i["severity_score"] for i in q_wall["items"]]
    check("k_feature_match 差别清单：加孔/删孔方向相反 / 自比零条 / 通盲翻=hole_changed 带两侧行 / "
          "⌀8→⌀9 报直径差 / 搬 45mm 空件和带孔件都只出一条 bbox_shift / 关掉 hole_table 就 degraded / "
          "壁厚单独一档 / 出参 schema 与排序恒定",
          kinds_add[0] == "hole_added" and "hole_removed" not in kinds_add
          and set(kinds_add) <= Kinds
          and q_add["items"][0]["severity"] == "high"
          and q_add["items"][0]["delta"] == 1 and q_add["items"][0]["where"][0] == 20.0
          and q_add["items"][0]["where"][1] == 12.5
          and q_add["items"][0]["b"]["hole_d"] == 8.0 and q_add["items"][0]["a"] is None
          and kinds_rem[0] == "hole_removed" and "hole_added" not in kinds_rem
          and set(kinds_rem) <= Kinds and q_rem["items"][0]["b"] is None
          and q_rem["items"][0]["a"]["hole_d"] == 8.0
          and q_same["items"] == [] and q_same["items_total"] == 0 and not q_same["degraded"]
          and q_same["summary"]["faces_paired"] == 6
          and q_same["summary"]["faces_unpaired_a"] == 0
          and len(ch_row) == 1 and ch_row[0]["a"]["through"] is True
          and ch_row[0]["b"]["through"] is False and ch_row[0]["severity_score"] >= 0.4
          and {"hole_d", "depth", "count", "through", "axis"} <= set(ch_row[0]["a"])
          and {"hole_d", "depth", "count", "through", "axis"} <= set(ch_row[0]["b"])
          and not [i for i in q_ch["items"] if i["kind"] in ("hole_added", "hole_removed")]
          and len(dia_row) == 1 and dia_row[0]["delta"] == 1.0
          and dia_row[0]["a"]["hole_d"] == 8.0 and dia_row[0]["b"]["hole_d"] == 9.0
          and kinds_move == ["bbox_shift"] and q_move["items"][0]["delta"] == 45.0
          and q_move["summary"]["faces_unpaired_a"] == 0
          and q_move["summary"]["faces_unpaired_b"] == 0
          # 搬一个带孔的件：孔心没对齐的话这里会变成 1 删 + 1 加 + bbox，是这条钉住符号的
          and kinds_mh == ["bbox_shift"] and q_mh["items"][0]["delta"] == 45.0
          and q_mh["summary"]["holes_identical"] == 1
          and q_mh["summary"]["faces_unpaired_a"] == 0 and q_mh["summary"]["faces_unpaired_b"] == 0
          and q_mh["summary"]["through_evidence"] == "probe"
          and q_force["summary"]["through_evidence"] == "probe"
          and q_force["items"][0]["b"]["through"] is True
          and q_noh["degraded"] is True and "use_hole_table" in q_noh["degraded_reason"]
          and not [i for i in q_noh["items"] if i["kind"].startswith("hole_")]
          and [i for i in q_noh["items"] if i["kind"] == "face_area"]
          and len(wall_row) == 1 and wall_row[0]["delta"] == 8.0
          and wall_row[0]["a"]["min"] == 10.0 and wall_row[0]["b"]["min"] == 2.0
          and len(q_wall["items"]) <= 6 and q_wall["max_items"] == 6
          and q_wall["summary"]["hole_rows_a"] == 0 and q_wall["degraded"] is False
          and all(i["kind"] in Kinds for i in rows)
          and all(set(i) <= ItemKeys and len(i["where"]) == 3 for i in rows)
          and sev_w == sorted(sev_w, reverse=True)
          and all(sorted(q.keys()) == sorted(q_add.keys()) for q in allq)
          and set(q_err) == {"PARAM_INVALID"} and len(q_err) == 5
          and all(q["cost_ms"] >= 0 for q in allq) and q_move["cost_ms"] < 5000,
          "加=%s d=%s where=%s | 删=%s | 自比 items=%d 配面=%d degraded=%s | "
          "通盲=%s a.through=%s b.through=%s sev=%s | ⌀8→⌀9 delta=%s | 搬45 只出=%s d=%s 孤儿=%d/%d | "
          "关孔表 degraded=%s 孔类条=%d 面条=%d | 搬带孔件=%s 孔证据=%s/%s | "
          "壁厚 d=%s min %s→%s 条=%d/%d 排=%s | "
          "键集恒定=%s 条目键超集=%s cost(移动件)=%sms | err=%s" % (
              kinds_add, q_add["items"][0]["delta"], q_add["items"][0]["where"], kinds_rem,
              len(q_same["items"]), q_same["summary"]["faces_paired"], q_same["degraded"],
              [i["kind"] for i in q_ch["items"]], ch_row[0]["a"]["through"],
              ch_row[0]["b"]["through"], ch_row[0]["severity"], dia_row[0]["delta"],
              kinds_move, q_move["items"][0]["delta"], q_move["summary"]["faces_unpaired_a"],
              q_move["summary"]["faces_unpaired_b"], q_noh["degraded"],
              len([i for i in q_noh["items"] if i["kind"].startswith("hole_")]),
              len([i for i in q_noh["items"] if i["kind"] == "face_area"]),
              kinds_mh, q_mh["summary"]["through_evidence"],
              q_force["summary"]["through_evidence"],
              wall_row[0]["delta"] if wall_row else None,
              wall_row[0]["a"]["min"] if wall_row else None,
              wall_row[0]["b"]["min"] if wall_row else None,
              len(q_wall["items"]), q_wall["items_total"], sev_w,
              len({tuple(sorted(q.keys())) for q in allq}) == 1,
              sorted({k2 for i in rows for k2 in i} - ItemKeys), q_move["cost_ms"], q_err))

    # 33) k_compare_shapes(fast=True)（DSH #80 定线）：跳过 UV 采样与面配对，只留体积/对称差/
    #     面积/包围盒/质心/计数。fast 档最要命的不是慢，是"看起来证据很多"——采样字段必须
    #     真的是 None，identical 必须真的是 None，搬走的件必须不能判 match。
    f_box = k.box([0, 0, 0], 40, 25, 6.5)
    f_re = k.box([0, 0, 0], 40, 25, 6.5)                        # 独立重建，拓扑对象不同
    f_hole = math.pi * 4.0 ** 2 * 6.5                           # ⌀8 通孔的解析体积
    f_drill = k.boolean("subtract", k.box([0, 0, 0], 40, 25, 6.5),
                        k.cylinder([20, 12.5, -2], 8, 11))
    f_tall = k.box([0, 0, 0], 40, 25, 6.6)                      # 高 0.1：小改，应当 near
    f_far = k.box([45, 0, 0], 40, 25, 6.5)                      # 完全不重叠的搬件：体积/计数全同
    f_nudge = k.box([0.5, 0, 0], 40, 25, 6.5)                   # 只搬 0.5：DSH 原口径会判 match
    q_self = k.k_compare_shapes(f_box, f_re, fast=True)
    q_drill = k.k_compare_shapes(f_box, f_drill, fast=True)
    q_tall = k.k_compare_shapes(f_box, f_tall, fast=True)
    q_far = k.k_compare_shapes(f_box, f_far, fast=True)
    q_nudge = k.k_compare_shapes(f_box, f_nudge, fast=True, samples=2000)
    q_vol = k.k_compare_shapes(f_box, f_nudge, method="volume")          # 既有档不能被 fast 改动
    q_srf = k.k_compare_shapes(f_box, f_re)                              # 满证据档，比键集用
    f_err = []
    for f_kw in ({"fast": True, "tol": 0}, {"fast": True, "samples": -1},
                 {"fast": True, "method": "bogus"}):
        try:
            k.k_compare_shapes(f_box, f_drill, **f_kw)
        except Exception as ex:
            f_err.append(getattr(ex, "code", type(ex).__name__))
    q_fields = ("hausdorff", "max_dist", "mean_dist", "dir_a_to_b_max", "dir_b_to_a_max",
                "matched_faces", "face_pairs_nearest", "unmatched_faces_a", "unmatched_faces_b",
                "unmatched_detail_a", "unmatched_detail_b", "sampled", "sample_count",
                "samples_requested", "faces_skipped", "points_rejected")
    check("compare(fast=True)：自比 match 且 identical=None / 采样字段全 None / 键集与满证据档一致 / "
          "打孔 differ 对称差=πr²h / 0.1 抬高 near / 搬件与 0.5mm 挪动都不给 match / volume 档不受影响",
          q_self["fast"] is True and q_self["verdict"] == "match" and q_self["identical"] is None
          and q_self["symmetric_volume"] == 0.0 and q_self["fast_skip_reason"]
          and all(q_self[x] is None for x in q_fields)
          and sorted(q_self.keys()) == sorted(q_srf.keys()) == sorted(q_vol.keys())
          and close(q_drill["symmetric_volume"], f_hole, 1e-4) and q_drill["verdict"] == "differ"
          and q_drill["faces_a"] == 6 and q_drill["faces_b"] == 7 and q_drill["edges_b"] == 15
          and close(q_tall["symmetric_volume"], 40 * 25 * 0.1, 1e-3) and q_tall["verdict"] == "near"
          and q_far["volume_delta"] == 0.0 and q_far["faces_a"] == q_far["faces_b"] == 6
          and q_far["edges_a"] == q_far["edges_b"] == 12 and q_far["centroid_dist"] == 45.0
          and q_far["verdict"] == "differ"
          and close(q_nudge["symmetric_volume"], 2 * 0.5 * 25 * 6.5, 1e-3)
          and q_nudge["verdict"] == "near" and q_nudge["verdict"] != "match"
          and q_vol["fast"] is False and q_vol["sampled"] is False and q_vol["identical"] is False
          and q_vol["hausdorff"] is None and q_vol["verdict"] != "match"
          and set(f_err) == {"PARAM_INVALID"} and len(f_err) == 3,
          "自比=%s identical=%s sym=%g | 采样字段 None 数=%d/%d | 键=%d | "
          "打孔 sym=%.4f(解析%.4f)=%s 面=%d/%d 边=%d/%d | 抬高 sym=%.3f %s | "
          "搬件 %s dV=%g 质心=%g（只核体积会假判） | 挪 0.5 %s sym=%.3f dV=%g | "
          "volume 档 fast=%s identical=%s %s | err=%s" % (
              q_self["verdict"], q_self["identical"], q_self["symmetric_volume"],
              sum(1 for x in q_fields if q_self[x] is None), len(q_fields), len(q_self),
              q_drill["symmetric_volume"], f_hole, q_drill["verdict"],
              q_drill["faces_a"], q_drill["faces_b"], q_drill["edges_a"], q_drill["edges_b"],
              q_tall["symmetric_volume"], q_tall["verdict"],
              q_far["verdict"], q_far["volume_delta"], q_far["centroid_dist"],
              q_nudge["verdict"], q_nudge["symmetric_volume"], q_nudge["volume_delta"],
              q_vol["fast"], q_vol["identical"], q_vol["verdict"], f_err))

    # 35) k_hole_table 通盲判定的射线求交加速（DSH #84 §3 的性能债，真件实测 24378→1117ms）。
    #     钉三件事，全用确定性量，不拿真实件计时：① 比等距网格更准（0.3mm 腹板必须判盲，
    #     旧网格采样步长 0.5mm 会从旁边跨过去判成通）；② 求交不可用时的回退口径 = 旧实现答案；
    #     ③ 打点次数从"每孔面上限 K_MAX_HOLE_PROBES=64"降到个位数（用分类调用数当代理）。
    import OCP.BRepClass3d as _B3
    import OCP.IntCurvesFace as _ICF
    _blk = k.box([0, 0, 0], 20, 20, 6.0)
    _web = k.boolean("subtract", _blk, k.cylinder([10, 10, 0.0], 6, 5.7))   # 留 0.3mm 腹板 = 盲孔
    _wb = k.boolean("unite", _web, k.cylinder([10, 17, 6.0], 5.0, 3.0))      # 同件挂个凸台，验 boss 排除没坏
    _thr = k.boolean("subtract", _blk, k.cylinder([10, 10, -1.0], 6, 8.0))   # 真通孔
    _p8 = k.box([0, 0, 0], 60, 60, 8)
    _p8 = k.cut_many(_p8, k.k_bolt_circle(_p8, [30, 30, 0], 8, 40.0, 6.0))
    _w0 = k.k_hole_table(_web)[0]
    _wr = k.k_hole_table(_wb)
    _ws = [s["reason"] for s in getattr(k, "_last_hole_skips", []) or []]
    _tr = k.k_hole_table(_thr)[0]
    _Real = _B3.BRepClass3d_SolidClassifier
    _nc = []

    class _CountClf:                                                        # 组合式包装，只数 Perform 次数
        def __init__(self, solid):
            self._o = _Real(solid)

        def Perform(self, *a, **kw):
            _nc.append(1)
            return self._o.Perform(*a, **kw)

        def State(self):
            return self._o.State()

        def __getattr__(self, name):
            return getattr(self._o, name)

    _B3.BRepClass3d_SolidClassifier = _CountClf
    try:
        _nc.clear()
        k.k_hole_table(_p8, probe=False)
        _n_off = len(_nc)
        _nc.clear()
        _cr = k.k_hole_table(_p8, probe=True)
        _n_on = len(_nc)
    finally:
        _B3.BRepClass3d_SolidClassifier = _Real
    _Boom = _ICF.IntCurvesFace_ShapeIntersector

    class _NoInter:                                                         # 逼一次"求交不可用"走网格
        def __init__(self):
            raise RuntimeError("selftest 强制回退")

    _ICF.IntCurvesFace_ShapeIntersector = _NoInter
    try:
        _fb = k.k_hole_table(_web)[0]
    finally:
        _ICF.IntCurvesFace_ShapeIntersector = _Boom
    _nb8 = sum(len(r["face_indices"]) for r in _cr)
    _keys = ("hole_d", "hole_d_min", "depth", "count", "axis", "geom", "face_indices", "centers",
             "pattern", "taper_deg", "centers_truncated")
    _on = k.k_hole_table(_p8, probe=True)
    _off = k.k_hole_table(_p8, probe=False)
    check("hole_table 通盲加速：0.3mm 腹板判盲（等距网格判通）/ 真通孔仍判通 / boss 仍走 not_a_bore / "
          "每孔面分类数 ≤4（旧上限 65）/ 求交不可用回退成旧网格答案 / probe 开关只差 through 两字段",
          len(_wr) == 1 and _wr[0]["through"] is False and _w0["through"] is False
          and _w0["through_count"] == 0 and "not_a_bore" in _ws
          and _tr["through"] is True and _tr["through_count"] == 1
          and _nb8 == 8 and 0 < _n_on - _n_off <= 4 * _nb8
          and _fb["through"] is True and _fb["through_count"] == 1
          and [[r[x] for x in _keys] for r in _on] == [[r[x] for x in _keys] for r in _off]
          and all(r["through"] is None and r["through_count"] == 0 for r in _off),
          "腹板=%s/%s 通孔=%s boss跳过=%s 孔行=%d | 分类 %d→%d（净增 %d，孔面 %d）=每孔面 %.2f 次（旧上限 %d）"
          "| 回退=%s | probe 关=%s/%s" % (
              _w0["through"], _w0["through_count"], _tr["through"], sorted(set(_ws)),
              len(_wr), _n_off, _n_on, _n_on - _n_off, _nb8, (_n_on - _n_off) / float(max(_nb8, 1)),
              k.K_MAX_HOLE_PROBES, _fb["through"], _off[0]["through"], _off[0]["through_count"]))

    bad = [r for r in RESULTS if not r[1]]
    print("\n%d checks, %d failed" % (len(RESULTS), len(bad)))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
