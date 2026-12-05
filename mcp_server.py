"""nxai/mcp_server.py — 给 AI 直接接管建模的 MCP 服务（stdio JSON-RPC 2.0）。

设计目标：AI 不需要"点"任何东西，全部通过语义调用完成：
  cad.new -> cad.add_feature -> cad.build -> cad.topology -> cad.set_params -> cad.build -> cad.export

三种引用方式（对 AI 友好度从高到低）：
  1. selector  —— 语义查询（"所有竖直边"、"最上面的平面"），推荐
  2. feature id —— 按特征定位
  3. 几何指纹   —— 兜底（由 cad.topology 返回，可用于精确断言）

运行：python -m nxai.mcp_server
"""
from __future__ import annotations

import ast
import json
import os
import sys
import traceback
from typing import Any, Dict, List, Optional

from . import __version__
from .schema import ModelSpec, Feature, Selector, SpecError
from .engine import Engine, OPS, ops_meta
from .topo import TopoIndex

STATE: Dict[str, Any] = {"spec": None, "result": None, "kernel": None, "path": None,
                        "engine": None, "redo": []}


def _invalidate_redo():
    """任何非 undo/redo 的 spec 变更都会清空重做栈（和常规编辑器一致）。"""
    STATE["redo"] = []


def kernel():
    if STATE["kernel"] is None:
        from .kernel.occt import OCCTKernel
        STATE["kernel"] = OCCTKernel()
    return STATE["kernel"]


def engine() -> Engine:
    """单例：Engine 里带增量重建缓存，每次新建就等于把缓存扔掉。"""
    if STATE["engine"] is None:
        STATE["engine"] = Engine(kernel())
    return STATE["engine"]


# ---------------------------------------------------------------- tools
def t_ping(a):
    k = kernel()
    # ops 必须是 spec 的 72 个 op 名（AI 拿它去写 features）。
    # kernel_ops 才是内核底层能力，两套命名不同，别混。
    return {"ok": True, "data": {"server": "nxai", "version": __version__,
                                 "kernel": k.name,
                                 "ops": sorted(OPS),
                                 "kernel_ops": k.supports,
                                 "model_loaded": STATE["spec"] is not None}}


def t_describe(a):
    _d = {
        "schema": "nxai/1",
        "model_shape": {
            "name": "string", "units": "mm|inch",
            "features": [{"id": "f01", "op": "见 ops（%d 个，分 inplace_ops / new_body_ops / sheet_ops / curve_ops）" % len(OPS),
                          "params": "op-specific", "boolean": {"op": "unite|subtract|intersect|none", "target": "selector"},
                          "assertions": [{"kind": "bbox|volume|distance|face_count|edge_count|watertight",
                                          "expected": "number|[number]", "tol": 0.01}]}],
            "assertions": "global assertions"
        },
        "selector": {
            "shape": {"kind": "face|edge|body", "where": {"<key>": "<见 where_keys>"},
                      "pick": "all|first|largest|smallest|index|nearest", "index": 0, "near": "[x,y,z]"},
            "where_keys": {
                "surface": "face: plane|cylinder|cone|sphere|torus|bspline",
                "normal": "[x,y,z] 面法向（近似）",
                "normal_z": "-1|0|1 只要竖直方向的面",
                "radius": "number 或 [min,max]（圆柱/圆边）",
                "area_min": "number 面面积下限",
                "length_min": "number 边长下限",
                "closed": "true|false 边是否闭合",
                "tag": "top|bottom|cyl|planar|vertical|horizontal|circular",
                "tags_any": "[tag,...]",
                "centroid_z": "number Z 高度",
                "centroid_near": "[x,y,z] 形心近似"
            },
            "top_keys": {"near": "[x,y,z] 只在 pick=nearest 时用：按质心距离取最近的那个"},
            "examples": [
                {"kind": "face", "pick": "nearest", "near": [0, 0, 30]},
                {"kind": "face", "where": {"surface": "plane", "tag": "top"}, "pick": "largest"},
                {"kind": "edge", "where": {"tag": "vertical"}, "pick": "all"},
                {"kind": "edge", "where": {"surface": "circle", "radius": 4.5}, "pick": "all"}
            ]
        },
        "ops": {
            "primitive": {"type": "box|cylinder|sphere|cone", "origin": "[x,y,z]", "dims": {"box": "length/width/height", "cylinder": "diameter/height", "sphere": "diameter", "cone": "bottom_diameter/top_diameter/height"}},
            "extrude": {"profile": "[[x,y],...]", "plane": "XY|XZ|YZ", "distance": "number",
                        "offset": "起点：number 沿拉伸方向 或 [x,y,z]",
                        "draft_deg": "number 拔模角，>0 沿拉伸方向收窄（负值外扩）",
                        "symmetric": "bool 关于基准面对称拉伸"},
            "revolve": {"profile": "[[x,y],...]", "plane": "XY|XZ|YZ", "axis_point": "[x,y,z]", "axis_dir": "[x,y,z]", "angle_deg": "number"},
            "torus": {"center": "[x,y,z]", "main_radius": "number 中心到管心", "tube_radius": "number 管半径", "axis": "[x,y,z] 默认[0,0,1]"},
            "tube": {"origin": "[x,y,z]", "outer_diameter": "number", "inner_diameter": "number", "height": "number"},
            "prism": {"origin": "[x,y,z]", "sides": "int", "radius": "number 外接圆", "height": "number", "angle_offset_deg": "number"},
            "sweep": {"profile": "[[u,v],...]", "path": "[[x,y,z],...]", "closed": "bool", "corner_radius": "number?", "corner_segments": "int 默认8"},
            "pipe": {"path": "[[x,y,z],...]", "diameter": "number", "segments": "int 默认16", "corner_radius": "number?", "closed": "bool"},
            "loft": {"sections": "[{profile,plane,offset},...] 或 [[u,v],...]", "ruled": "bool"},
            "boolean": {"op": "unite|subtract|intersect", "targets": "selector|body", "tools": "selector|body"},
            "fillet": {"edges": "selector", "radius": "number 或 [r_start,r_end] 变半径（只适合开放边，整圈圆边会退化）"},
            "chamfer": {"edges": "selector", "distance": "number"},
            "shell": {"faces": "selector", "thickness": "number"},
            "hole": {"position": "[x,y,z]", "diameter": "number", "depth": "through|number", "type": "simple|counterbore|countersink", "cbore": {"diameter": 0, "depth": 0}, "csink": {"diameter": 0, "angle_deg": 90}},
            "pocket": {"position": "[x,y,z]", "diameter": "圆腔直径", "length": "矩形腔长（type=rect）", "width": "矩形腔宽", "depth": "through|number", "type": "simple|rect|hex|counterbore|countersink", "across_flats": "六角腔对边距（type=hex）", "note": "圆腔用 diameter；矩形腔写 type=rect + length/width；六角腔写 type=hex + across_flats；都沿 -Z 下切"},
            "boss": {"position": "[x,y,z]|center 底心", "diameter": "底径", "height": "沿 +Z", "shape": "round|hex|polygon", "sides": "棱数", "draft_deg": "拔模角 默认0", "top_fillet": "顶端圆角 默认0"},
            "centerhole": {"position": "[x,y,z]|center 孔口", "diameter": "number", "angle_deg": "钻尖角 默认118", "depth": "圆柱段深；省略或 through=true 为通孔", "chamfer_d": "孔口护锥直径（可选）"},
            "defeature": {"faces": "selector 要删掉的面（会自动延伸相邻面修补）"},
            "keyway": {"position": "[x,y,z]|center（轴端面中心）", "diameter": "轴径（省略取 bbox X 尺寸）", "width": "槽宽", "depth": "槽深（< 半径）", "length": "沿轴长度（省略取 bbox 高）", "angle_deg": "槽所在方位（绕 Z，0 = +X）"},
            "hex_nut": {"position": "[x,y,z]", "across_flats": "对边距 AF", "height": "厚度", "chamfer": "上下 12 边倒角", "bore": "中心通孔直径，0 = 不开"},
            "thicken": {"offset": "number 加厚厚度（正负都行，朝向自动修正）", "closing_faces": "[selector,...]? 闭合壳封口面", "tolerance": "number?"},
            "sew": {"tolerance": "number? 默认 1e-2", "make_solid": "bool? 默认 true"},
            "pad": {"position": "[x,y,z]|center（底面中心）", "length": "X 长", "width": "Y 宽", "height": "+Z 高", "corner_radius": "四竖棱圆角"},
            "dimple": {"position": "[x,y,z]|center|省略", "diameter": "孔口直径", "depth": "坑深 < diameter/2", "type": "sphere|flat"},
            "pattern_curve": {"path": "[[x,y,z],...]", "count": "整数（含原始那个）", "target": "feature|body", "closed": "bool?", "orient": "bool?"},
            "taphole": {"position": "[x,y,z]|center 孔口", "diameter": "公称直径(M8=8)", "pitch": "螺距 默认1.0", "depth": "number 或 through=true", "tap_diameter": "底孔直径（默认按 公称-1.0825*pitch）", "sections_per_turn": "默认16", "note": "一步完成：底孔与牙体一次 Cut（0.8s）"},
            "pattern": {"kind": "linear|circular|mirror", "params": {"linear": "direction/count/pitch", "circular": "axis_point/axis_dir/count/angle_deg", "mirror": "plane_point/plane_normal"}},
            "transform": {"translate": "[x,y,z]?", "rotate": "{axis_point,axis_dir,angle_deg}?", "scale": "number?", "mirror": "XY|XZ|YZ|{point,normal}", "scale_origin": "[x,y,z]"},
            "draft": {"faces": "selector", "angle_deg": "number", "direction": "[x,y,z] 默认[0,0,1]", "neutral_point": "[x,y,z]"},
            "split": {"plane": {"point": "[x,y,z]", "normal": "[x,y,z]"}, "keep": "positive|negative|both", "separate": "true 切成互不相连的多实体（返回 compound，后续不要再布尔）", "fast": "与 separate 同用：只要两块闭合、不排序（大件 10k 面约 3.5s 地板，fast 略快）"},
            "offset": {"distance": "number 正涨负缩", "tol": "number?"},
            "gear": {"center": "[x,y,z]", "teeth": "int>=6", "module": "number 模数", "thickness": "number", "pressure_angle_deg": "默认20", "bore": "中心孔直径 0=无孔", "teeth_profile": "每齿采样点数 默认10"},
            "hole_grid": {"position": "[x,y,z] 第一个孔位；省略取 bbox 顶面中心", "rows": "整数 行数", "cols": "整数 列数", "pitch_x": "number X 向孔距", "pitch_y": "number Y 向孔距", "diameter": "number 孔径", "depth": "number 盲孔深", "through": "true 通孔", "plane_normal": "[x,y,z] 孔轴，省略用 +Z"},
        "edge_blend": {"kinds": "vertical_z|horizontal|circle|convex|concave，可给数组", "skip_kinds": "黑名单类目（tangent 相切边 / seam 接缝边），命中即摘掉", "mode": "fillet（默认）| chamfer", "radius": "number 圆角半径", "distance": "number 倒角距离", "tol": "number 边类型判别容差，默认 1e-3", "chain": "true 沿相切链一次倒完", "auto_radius": "true 时用 fillet_radius_hint 自动降到可行半径", "steps": "auto_radius 的二分档数，默认 8（≥7 才可信）"},
        "thread_cut": {"center": "[x,y,z] 孔轴参考点（入刀端孔心）", "axis": "[x,y,z] 孔轴，默认 z", "spec": "'M8'|'M8x1.25' ISO 粗/细牙", "depth": "number 盲孔深（through=false 必填）", "through": "true 自动吃同轴已钻孔，铺满轴向区间", "phase": "number 起始角，默认 0", "root_radius": "number 覆盖底孔半径", "major_radius": "number 覆盖大径（牙深）", "relief": "{width,depth,end?} 退刀槽（车螺纹尾部环槽）；+1~5s，建议 UI 默认关", "relief_end": "'start'|'end'|'both' 退刀槽位置，默认跟随 relief.end"},
        "bolt_circle": {"center": "[x,y,z] 节圆圆心（入刀平面上的点）", "count": "int 孔数", "pcd": "number 节圆直径（PCD，不是半径）", "hole_d": "number 孔径——直径不是半径", "depth": "number 盲孔深（through=false 时按 center 面量）", "through": "true 通孔（刀具自动从件外起刀保证打穿）", "axis": "[x,y,z] 孔轴，默认 z", "span": "number 刀具总长，省略自动"},
        "place": {"ref": "face|edge selector：用哪个面/边当基准", "target_point": "[x,y,z] 基准要落到的位置", "target_dir": "[x,y,z] 基准要对齐的方向", "flip": "true 法向先取反再对齐", "keep_original": "true 保留原件，成复合体", "other": "另一个实体的 selector：给了就做 k_place_preview 干涉预检，撞上直接报 PLACE_COLLISION"},
        "helix": {"center": "[x,y,z] 轴线起点", "radius": "number 中径半径", "pitch": "number 螺距（工作段圈距）", "turns": "number 总圈数", "wire_diameter": "number 线径", "handed": "right|left", "segments_per_turn": "默认48", "closed_ends": "true 时两端各并紧 end_turns 圈（圈距=线径），总高 2*end_turns*wire+(turns-2*end_turns)*pitch", "end_turns": "number 每端并紧圈数，默认1，须使 turns>2*end_turns"},
            "rib": {"p0": "[x,y,z]", "p1": "[x,y,z]", "height": "number 沿 +Z", "thickness": "number"},
            "slot": {"position": "[x,y,z]|center", "length": "number 直段长（总长=length+width）", "width": "number 槽宽", "depth": "number 沿 -Z", "direction": "[x,y] 槽走向 默认[1,0]"},
            "thread_standard": {"size": "\"M6\"|\"M8x1\" ISO 米制螺纹代号", "position": "[x,y,z]|center 螺纹起点", "length": "轴向长度 默认取包围盒高", "type": "external|internal", "handed": "right|left", "sections_per_turn": "默认外24/内16", "note": "按 ISO 粗牙表自动取直径与螺距（也支持 M8x1 这种明细牙），省掉查表；返回值 used 里带底孔径"},
            "thread": {"position": "[x,y,z]|center 螺纹起点", "diameter": "公称直径", "pitch": "螺距 默认1.5", "length": "轴向长度 默认取包围盒高", "depth": "牙高 默认0.6*pitch", "type": "external|internal", "handed": "right|left", "sections_per_turn": "每圈截面数 默认24；降到 16 快约 30% 但牙侧出现直纹棱，32 更光滑、面数与耗时按比例涨"},
            "import": {"path": "STEP/IGES/BREP 文件路径", "unit_scale": "number? 单位缩放", "heal": "bool? 导入后修形"},
            "sketch": {"points": "[[x,y],...] 初始点（顺序即轮廓顺序，末点自动接回首点）", "constraints": "[{c,p,q,v},...] 约束，见 sketch_note", "arcs": "[{from,to,center},...] 该段用圆弧代替直线（单段<180°，180° 按面积自动定侧）", "plane": "XY|XZ|YZ", "height": "number 拉伸高度", "symmetric": "bool?"},
            "oring": {"position": "[x,y,z]|center 槽口中心", "main_radius": "槽中径 R", "width": "槽宽 w（R-w/2 必须 > 0）", "depth": "槽深 沿 -Z", "axis": "[0,0,±1] 只支持 ±Z"},
            "shaft": {"center": "[x,y,z] 第一段底面圆心", "segments": "[{diameter,length},...] 沿 +Z 依次相接", "fillet": "number? 所有圆形棱边倒圆（台阶根圆角）"},
            "bolt": {"center": "[x,y,z] 杆底心", "shaft_diameter": "杆径", "shaft_length": "杆长（沿 +Z）", "head_across_flats": "六角头对边距", "head_height": "头高", "chamfer": "头顶六角倒角 默认0"},
            "groove": {"position": "[x,y,z]|center 环槽中心", "diameter": "轴径（省略取 bbox 水平尺寸）", "width": "槽宽（沿 Z，精确等于该值，不多切上下）", "depth": "槽深 < 半径"},
            "socket": {"position": "[x,y,z]|center 孔口中心", "diameter": "内六角对边距", "depth": "六角深", "head_diameter": "沉孔直径（默认 2*diameter）", "head_depth": "沉孔深（默认 3）", "angle_offset_deg": "六角相位 默认30"},
            "plate_holes": {"corner": "[x,y,z] 最小角点", "length": "X 长", "width": "Y 宽", "height": "Z 厚", "rows": "行数", "cols": "列数", "diameter": "孔径", "margin": "边距 默认12", "spacing": "number? 给了就按间距排，忽略 margin"},
            "pulley_v": {"center": "[x,y,z] 轮心", "outer_diameter": "外径", "width": "轮宽（沿 Z）", "bore": "中心孔直径 0=无", "grooves": "V 槽数", "groove_pitch": "槽距", "groove_depth": "槽深", "angle_deg": "V 角 默认38"},
            "tee_slot": {"position": "[x,y,z]|center 槽口中心", "top_width": "上窄段宽", "depth": "上窄段深", "bottom_width": "下宽段宽（必须 > top_width）", "bottom_depth": "下宽段底深（必须 > depth）", "length": "沿走向长（省略取 bbox X）", "direction": "[x,y] 走向 默认[1,0]"},
            "dovetail": {"position": "[x,y,z]|center 槽口中心", "top_width": "槽口宽", "bottom_width": "槽底宽（必须 > top_width）", "depth": "槽深", "length": "沿走向长（省略取 bbox X）", "direction": "[x,y] 默认[1,0]"},
            "flats": {"position": "[x,y,z]|center 扁位段中心", "diameter": "轴径（省略取 bbox 水平尺寸）", "across_flats": "最终对边距（< diameter）", "length": "扁位段长（沿 Z，省略取 bbox 高 35%）", "angle_deg": "扁位法向绕 Z 角度 默认0（削 ±X 两侧）"},
            "timing_pulley": {"center": "[x,y,z] 底心", "pitch": "同步带节距", "teeth": "齿数（>=5）", "belt_width": "带宽（沿 Z）", "groove_depth": "齿高", "tooth_ratio": "齿顶占节距比例 0.2-0.9 默认0.5", "bore": "中心孔直径"},
            "bend_plate": {"origin": "[x,y,z] 底板最小角点", "length": "底板长X", "width": "宽Y", "thickness": "板厚", "bend_height": "竖边高（沿 Z）", "bend_at": "x-|x+|y-|y+ 竖边位置 默认x-"},
            "rib_net": {"origin": "[x,y,z] 底板最小角点", "length": "长X", "width": "宽Y", "plate_thickness": "底板厚", "rib_height": "筋高（在底板之上）", "rib_thickness": "筋厚", "pitch": "筋间距"},
            "dome": {"center": "[x,y,z] 底面圆心", "diameter": "底面圆直径", "height": "球冠高（必须小于半径才好，大于半径即超半球）"},
            "internal_gear": {"position": "[x,y,z]|center 孔口中心", "teeth": "齿数（>=6）", "module": "模数", "depth": "齿宽（沿 -Z 切深）", "pressure_angle_deg": "压力角 默认20"},
            "spline_hub": {"position": "[x,y,z]|center 孔口中心", "major_diameter": "键顶圆直径", "minor_diameter": "键根圆直径", "depth": "孔深（沿 -Z）", "splines": "键数 默认6"},
            "spline_shaft": {"center": "[x,y,z] 底心", "major_diameter": "键顶圆直径", "minor_diameter": "键根圆直径", "length": "长（沿 Z）", "splines": "键数 默认6（>=3）"},
            "ratchet": {"center": "[x,y,z] 底心", "outer_diameter": "齿顶圆直径", "thickness": "厚", "teeth": "齿数", "tooth_depth": "齿高（省略取半径 25%）", "bore": "中心孔直径 0=无", "handed": "right|left 棘向"},
            "sprocket": {"center": "[x,y,z] 底心", "pitch": "链条节距", "teeth": "齿数（>=5）", "roller_diameter": "滚子直径", "thickness": "厚", "bore": "中心孔直径"},
            "cooling_fin": {"corner": "[x,y,z] 基板最小角点", "length": "基板长X", "width": "宽Y", "base_height": "基板厚", "fin_height": "片高", "fin_thickness": "片厚", "fin_pitch": "片间距（必须大于片厚）", "direction": "x|y 排布方向 默认x"},
            "gusset": {"origin": "[x,y,z] 直角顶点", "leg_x": "水平直角边长X", "leg_z": "竖直直角边长Z", "thickness": "厚（沿 +Y）"},
            "honeycomb": {"corner": "[x,y,z] 板最小角点", "length": "板长X", "width": "宽Y", "height": "板厚Z", "cell_size": "蜂窝格边长", "wall": "格间壁厚 默认1"},
            "louver": {"corner": "[x,y,z] 框最小角点", "length": "框长X", "width": "宽Y", "height": "框高Z", "frame": "框壁厚 默认5", "blades": "叶片数 默认6", "blade_thickness": "叶片厚 默认1.5", "angle_deg": "叶片绕 X 轴倾角 默认30"},
            "gear_helical": {"center": "[x,y,z]", "teeth": "齿数>=6", "module": "模数", "thickness": "齿宽 沿 Z", "pressure_angle_deg": "压力角 默认20", "bore": "中心孔 0=无", "helix_angle_deg": "螺旋角 默认20", "layers": "扭转分层 默认8（>=3）", "handed": "right|left"},
            "circlip_groove": {"position": "[x,y,z] 槽中心|center", "diameter": "孔直径（省略取 bbox 最小水平尺寸）", "width": "槽宽 默认1.5", "depth": "槽深 默认1.5（从孔壁向外扩）"},
            "tube_bend": {"path": "[[x,y,z],...] 折线路径（>=2 点）", "outer_diameter": "外径", "thickness": "壁厚 默认2", "inner_diameter": "内径（给了就忽略 thickness）", "corner_radius": "拐角弯曲半径 默认1.2×外径", "corner_segments": "每拐角分段 默认10"},
            "knurl_diamond": {"position": "[x,y,z]|center 滚花段中心", "diameter": "外径（省略取 bbox 水平尺寸）", "length": "滚花长（省略取 bbox 高）", "pitch": "槽距 默认2", "depth": "槽深 默认0.4", "angle_deg": "网纹交叉半角 默认30（两组 ±angle 交叉）"},
            "undercut": {"position": "[x,y,z] 槽底 z|center 取顶面下 width", "diameter": "轴径（省略取 bbox 水平尺寸）", "width": "槽宽 默认3（从 position.z 沿 +Z）", "depth": "槽深 默认1.5", "angle_deg": "斜壁角 默认45"},
            "pocket_array": {"position": "[x,y,z] 阵列起点(左下角, 腔从该 z 沿 -Z 切)|center", "length": "单腔长X", "width": "单腔宽Y", "depth": "腔深", "rows": "行数", "cols": "列数", "gap_x": "X 向间距 默认8", "gap_y": "Y 向间距 默认8", "type": "rect|circle", "diameter": "圆腔直径（type=circle 时用）"},
            "rack": {"origin": "[x,y,z] 最小角点", "length": "齿条长（沿 X）", "width": "宽（沿 Y）", "height": "总高", "module": "模数", "teeth": "齿数", "pressure_angle_deg": "压力角 默认20"},
            "bushing": {"center": "[x,y,z] 底面圆心", "outer_diameter": "外径", "inner_diameter": "内径", "length": "长（沿 Z）", "flange_diameter": "法兰外径 0=无法兰", "flange_thickness": "法兰厚"},
            "worm": {"center": "[x,y,z] 起点", "diameter": "齿顶圆直径", "length": "轴向长", "module": "轴向模数（牙高=2.2m、轴向齿距=pi*m*头数）", "starts": "头数", "handed": "right|left", "sections_per_turn": "默认32"},
            "arc_slot": {"position": "[x,y,z]|center 槽所在高度", "radius": "弧半径", "width": "槽宽", "depth": "槽深", "start_deg": "起始角", "end_deg": "结束角（> start）", "segments": "圆弧分段 默认24"},
            "knurl": {"position": "[x,y,z]|center 滚花段中心", "diameter": "外径（省略取 bbox 水平尺寸）", "length": "滚花长（省略取 bbox 高）", "pitch": "槽距 默认2", "depth": "槽深 默认0.3", "angle_deg": "相位 默认0"},
            "sheet": {"points": "[[x,y,z],...] 闭环点列", "closed": "默认 true"},
            "ruled_surface": {"curve_a": "曲线 A 点列", "curve_b": "曲线 B 点列"},
            "loft_surface": {"curves": "[曲线点列, ...] 至少两条", "ruled": "true=直纹（不插值）"},
            "n_side_patch": {"boundary": "边界点列", "closed": "默认 true"},
            "bridge_surface": {"curve_a": "曲线 A 点列", "curve_b": "曲线 B 点列（点数必须相同）", "steps": "中间插值条数 默认6"},
            "revolve_surface": {"profile": "[[r,z],...] 2D 剖面（贴轴线起笔）", "plane": "XZ|XY|YZ", "axis_point": "[x,y,z]", "axis_dir": "轴向量", "angle_deg": "默认360"},
            "sweep_surface": {"profile": "[[u,v],...] 截面轮廓", "path": "路径点列", "corner_radius": "拐角圆弧半径", "corner_segments": "默认8"},
            "offset_surface": {"distance": "沿法向偏置距离（正负决定方向）"},
            "trim_surface": {"plane": "{point,normal} 裁剪平面", "keep": "+|- 保留哪一侧"},
            "move_face": {"faces": "面 selector（或用 at）", "distance": "正=沿面外法向加料，负=内缩减料"},
            "delete_face": {"faces": "面 selector（或用 at）"},
            "curve_offset": {"points": "折线点列", "plane": "XY|XZ|YZ（在哪个平面内偏置）", "distance": "偏置距离", "closed": "默认false"},
            "curve_bridge": {"curve_a": "前一条曲线点列", "curve_b": "后一条曲线点列", "samples": "点数 默认12"},
            "curve_spline": {"points": "通过点", "closed": "默认false"},
            "curve_trim": {"points": "折线点列", "plane": "{point,normal}", "keep": "+|-"},
            "curve_split": {"points": "折线点列", "at": "0..1 位置或顶点序号"},
            "curve_isect": {"a": "第一个形状 selector", "b": "第二个形状 selector"},
            "curve_project": {"points": "待投影点列", "direction": "[x,y,z] 投影方向"},
            "jog": {"origin": "[x,y,z]", "length": "总长", "width": "宽", "thickness": "板厚", "step_height": "抬升高度", "step_at": "台阶位置 0.05~0.95", "direction": "x+|y+"},
            "mesh_import": {"path": "STL 绝对路径", "unit_scale": "默认1.0"},
            "text_solid": {"text": "文字内容（支持中文）", "position": "[x,y,z] 基线左端|center", "height": "字高 默认10", "depth": "凸起厚度 默认1", "font": "TTF/OTC 绝对路径（默认微软雅黑）", "font_index": "ttc 内序号 默认0", "char_spacing": "字距 默认0", "angle_deg": "绕Z旋转", "align": "left|center|right"},
            "text_engrave": {"text": "文字内容", "position": "[x,y,z] 刻字面高度|center", "height": "字高", "depth": "刻深 默认1", "font": "同 text_solid", "angle_deg": "绕Z旋转", "align": "left|center|right"},
            "poly_pocket": {"position": "[x,y,z] 槽口高度|center", "sides": "边数 默认6", "across_flats": "对边距（六角螺母槽写对面尺寸）", "depth": "槽深", "rotation_deg": "绕Z转角 默认30（对面朝Y）"},
        },
        "sketch_note": "sketch 是唯一带约束求解的 op：你只写「要什么」（水平/垂直/长度），求解器（Levenberg-Marquardt + 数值雅可比）算出点坐标。约束 c 取值：fix{p} coincident{p:[i,j]} horizontal{p:[i,j]} vertical{p:[i,j]} distance{p,v} dx{p,v} dy{p,v} parallel{p,q} perp{p,q} equal{p,q} point_on_line{p:i,q:[j,k]} symmetric{p,q 轴两点} angle{p,q,v 度}。p/q 都是点下标对。欠约束时它停在初始形状附近（不会乱跑），过约束直接报 SOLVER_FAILED。",
        # 四类清单全部从 engine.ops_meta() 派生：加一个 op 只需动 engine.OPS 一处。
        "op_count": len(OPS),
        "inplace_ops": sorted(n for n, m in ops_meta().items() if m["category"] == "inplace"),
        "new_body_ops": sorted(n for n, m in ops_meta().items() if m["category"] == "new_body"),
        "sheet_ops": sorted(n for n, m in ops_meta().items() if m["category"] == "sheet"),
        "curve_ops": sorted(n for n, m in ops_meta().items() if m["category"] == "curve"),
        "op_rule": "inplace_ops 返回的是整体，绝不能再写 boolean；new_body_ops 默认 unite 进 body，要挖料写 boolean.subtract；第一个特征必须是 new_body_ops",
        "query_kinds": {
            "measure": "{} -> volume/area/center/bbox/faces/edges",
            "section": "{point,normal} -> 截面积",
        "section_outline": "{point,normal,tolerance?,max_points?} -> 剖切轮廓 loops[].points/area 与 net_area/bbox（图纸比对用）",
            "silhouette": "{direction:'x'|'y'|'z'|'iso'|[x,y,z],smooth?,tolerance?,max_points?} -> 视图轮廓 loops/area/bbox（非轴对齐也干净，走 silhouette_view）",
            "hidden_edges": "{direction:'x'|'y'|'z'|'iso'|[x,y,z],space?:'view'|'model',region?} -> 被遮挡的内部棱清单（count + edges[{index,length,bbox}]，最多 200 条）",
            "parting_line": "{direction,tol?:0.5(度),max_points?,sample_tol?} -> 切带面串成的分型线 loops/open_chains/degenerate；faces 是真判据切带面，parting_faces 只是 k_draft_faces 口径，两者不同义",
            "hole_table": "{min_d?,tol?,max_centers?} -> 钻孔清单 rows[{hole_d,hole_d_min,depth,count,centers,through,axis,geom,face_indices}] + skips（同径同深同轴归一行，hole_d 是直径）",
            "undercut_outline": "{direction,min_deg?,tol?,max_points?,include_parting?} -> 倒扣面投影轮廓 {loops[{points,face_index,area}],area,analytic_area,faces,count}（不走 HLR，看得见倒扣面）",
            "thread_engagement": "{faces?:int[]|handle[],spec:'M8x1.25',min_ratio?} -> 拧入长度体检 thread_len/tap_drill/minor_diameter/engage_ratio/verdict(ok|shallow|tap_wont_fit|no_engagement)",
            "draft_faces": "{direction,min_deg?} -> 逐面拔模清单 [{face_index,id,area,angle_deg,undercut,sign,issue}]，按面积降序",
            "fillet_radius_hint": "{edges?,want,r_max?,steps?} -> 批量方案 [{edge_index,r_want,r_ok,r_suggested,action:ok|reduce|drop,plan}]（失败路径很贵，只传命中边）",
            "min_fillet_radius": "{edges?:int[],r_max?,steps?} -> 每条边可倒出的最大半径 [{edge_index,length,r_ok,failed_reason,tries}]（逐边真跑 fillet，约 100ms/边）",
            "wall_thickness": "{samples?,max_depth?,bins?} -> 壁厚体检 min/mean/median/p10/histogram/n_rays/n_miss（射线法，只作体检不作判废）",
            "hole_table": "{min_d?,tol?,max_centers?,pattern?} -> rows[{hole_d,depth,count,centers,through,axis,pattern}] 同径同深同轴归一行；pattern=true 再识别 PCD/栅格/散孔",
            "hole_summary": "{...同上} -> {text, groups, total_holes} 一句话汇总（0.02ms，交互路径可随便调）",
            "undercut_outline": "{direction,min_deg?,tol?,max_points?,include_parting?,style?} -> 倒扣面轮廓 loops/area/labels；style={color,width,dash,labels}",
            "projection_area": "{direction} -> 沿方向正投影面积 area（与 silhouette 净面积同源）",
            "bbox_obb": "{max_points?,passes?} -> 定向包围盒 center/axes/extents/volume_of_obb/volume_of_aabb/degenerate",
            "section_curve_area": "{point,normal,method:'boolean'|'trace',detail?} -> 截平面轮廓净面积（两条独立算法互为第二判据）",
            "fit_transform": "{ref,target_point,target_dir,flip?} -> 基准面/边刚体对齐：origin/axis/angle_deg/translation/matrix",
            "gap": "{a,b} selector -> 两实体最小间隙 min_distance/from/to/overlaps",
            "mass_props": "{density?} -> volume/area/mass/center/inertia/principal/gyration",
            "distance": "{a,b} selector -> 最短距离与两端点",
            "interference": "{a,b} selector -> 干涉体积与 intersects",
            "angle": "{a,b} selector -> 两个面法向夹角 angle_deg（0..180），曲面用参数中心处法向",
            "mass": "{} -> volume/surface/centroid/inertia(3x3)/principal_moments/principal_axes",
            "inertia": "{density?} -> mass/center_of_mass/inertia(3x3)/principal_moments/principal_axes（按密度算质量属性）",
            "curvature": "{a: face selector} -> 该面在参数 1/4 处的 max/min/mean/gaussian 曲率与 radius",
            "sketch": "{} -> 最近一次 sketch 的解算结果 points 与残差 residual"
        },
        "workflow": ["cad.new 或 cad.load", "cad.add_feature 若干次（批量用 cad.batch）", "cad.build",
                     "cad.check 体检", "cad.topology 拿 selector 依据", "cad.set_params 改参数", "cad.build 重建",
                     "cad.query 量截面/距离/干涉", "cad.verify 断言", "cad.export 导出"],
        "hole_note": "三个孔系 op 的分工：hole 是几何孔（可带沉头/沉锥）；centerhole 是轴端中心孔（圆柱段+钻尖锥，可带护锥）；taphole 是螺纹孔（底孔+内螺纹一步到位）。三者都自动 subtract，不要再写 boolean。",
        "cache_note": "同一 Engine 实例内按「特征前缀哈希」复用上一步的结果：完全不改再 build 是 0ms；只改最后一个特征只重算它（5.4s 的件降到 1.0s）。多刀切削用 cut_many 一次 Cut，不做多次 subtract——分次减会重复减重叠区，体积偏小还慢一倍。",
        "sheet_note": "thicken/sew 是修片体的：导入的 STEP 常是开放壳，先 thicken 成实体（失败就先 sew），sew 也能把断开的多个壳缝成一个。pad 是矩形凸台（NX 垫块），dimple 是球底凹坑，pattern_curve 沿任意折线阵列（count 含原始那一个，路径 z 决定刀具高度）。",
        "stock_note": "shaft/bolt/groove/socket 是车削件与紧固件专用：shaft 用 segments 一次生成阶梯轴（后一段直径可大或小于前一段）；bolt 是六角头螺栓毛坯（杆沿 +Z、头接在顶端），要螺纹再加 thread、要通孔加 hole；groove 是轴用环槽（挡圈槽/退刀槽，宽度精确）；socket 是内六角沉头孔（圆柱沉孔 + 六角底，螺丝头用），四者都走几何谓词，不依赖 Tag。",
        "feature_note": "plate_holes 是孔阵板（一次给 rows/cols/margin 或 spacing，自动钻穿）；pulley_v 是多槽 V 带轮（revolve 剖面，槽距/槽深/V 角决定槽形）；tee_slot 是机床 T 型槽（上窄下宽，bottom_width 必须大于 top_width）；dovetail 是燕尾槽（槽底比槽口宽）；flats 是轴端扳手扁位（两侧各削一刀，across_flats 是最终对边距，不是每边削量）。",
        "trans5_note": "齿轮与孔槽：gear_helical 是真斜齿（端面齿廓按螺旋角逐层扭转后放样，体积与直齿相同但齿面是螺旋面）；circlip_groove 是**孔内壁**的卡簧槽（从孔壁向外扩 depth），与外圆的 groove / 轴肩的 undercut 不同。管件与工艺：tube_bend 是弯管（圆截面沿折线扫掠，外管减内管，拐角用真圆弧，corner_radius 不要小于 1.2×外径否则自交）；knurl_diamond 是菱形网纹滚花（两组 ±angle 斜槽交叉，**内部拆成两次布尔**，所以比直纹 knurl 慢）；undercut 是轴肩退刀槽（环形让刀槽 + 一侧斜壁，默认贴着顶面往下 width）。板件与百叶：louver 是百叶窗（矩形框 + 一排绕 X 轴倾斜的叶片，叶片两端插进框壁所以是一个实体）；pocket_array 是腔阵列（**就地切**，一次切 rows×cols 个矩形或圆形腔，position 是阵列左下角、腔从该点 z 往下切 depth，gap_x/gap_y 是腔与腔之间的留料）。齿圈与板筋：internal_gear / spline_hub 是**就地切孔**（需要已有 body），做法是拿同参数的外齿轮/花键轴当刀具减掉，所以减完就是内齿/内花键；timing_pulley 是同步带轮（梯形齿，节圆 rp=pitch/(2sin(pi/z))，齿根 = rp-0.55×齿高）；bend_plate 是 L 形折弯薄板（竖边可放在四条边任一侧）；rib_net 是底板上 X/Y 双向交叉短筋（两向筋各自居中排布）；dome 是球冠凸台（高度小于直径一半时是浅冠，大于半径会变成超半球）。",
        "trans2_note": "传动与板件件：spline_shaft 矩形花键轴（键数>=3，键顶/键根直径决定齿高）；ratchet 单向棘轮（沿圆周爬坡、径向跳回，handed 决定棘向）；sprocket 滚子链链轮（节圆 rp=pitch/(2sin(pi/z))，齿形是齿沟/齿顶圆弧近似）；cooling_fin 散热片组（基板+等距薄片，片距必须大于片厚）；gusset 三角角撑（直角顶点定 origin，沿 +Y 厚）；honeycomb 蜂窝孔板（就地 op，需要已有 body，孔数按板尺寸自动排布、放不下的格子会跳过）。",
        "trans_note": "rack 是齿条（梯形齿，沿 +X 展开、+Y 拉伸，齿数×模数不要超过 length）；worm 是蜗杆（牙高 2.2m、轴向齿距 pi*m*starts，用 thread 的螺旋牙 unite 到牙根圆柱上，面数大、2s 量级）；bushing 是法兰衬套（tube + 可选法兰盘，内径必须小于外径）；arc_slot 是弧形槽（矩形截面沿圆弧扫掠，绕 +Z，end_deg 必须大于 start_deg）；knurl 是直纹滚花（圆周上阵列 V 形细槽，条数 = pi*d/pitch，一次 cut_many 切完）。",
        "surface_note": "曲面类分两拨：sheet / ruled_surface / loft_surface / n_side_patch / bridge_surface / revolve_surface / sweep_surface 产**片体**（faces>0、volume≈0、solids=0），它们不与实体做布尔，只和已有实体一起打包进同一个 compound（一张特征图上可以既有实体又有片体）；offset_surface / trim_surface 是**就地**改片体。曲面偏置后面积不变是对的（只是沿法向平移），判断偏置成功要看 bbox 有没有沿法向移动。",
        "curve_note": "曲线类（curve_*）产的是 wire：curve_offset 在给定平面内按前后段平均法向偏置折线；curve_bridge 用三次 Hermite 在两条曲线端点间过渡；curve_spline 是 Catmull-Rom 采样折线（OCP 没导出 TColgp 点数组、构造不了 GeomAPI_Interpolate，几何上贴合插值曲线、可直接拿去扫掠）；curve_trim 用平面裁剪；curve_split 按位置切成两段；curve_isect 是两形状的相交线。线不能参与实体布尔，会和片体一样并进 compound。",
        "sync_note": "move_face / delete_face 属于同步建模：move_face 用 MakePrism 把选中的面沿**该面自己的外法向**扫成厚块再加/减料（多选面时逐面取法向，不用统一方向），所以 top 面 +5 是加料、bottom 面 +10 是往下加长；delete_face 就是 defeature（删面并自动补面，删掉孔壁面等于把孔填平）。",
        "text_note": "text_solid / text_engrave 用系统字体真出轮廓：fontTools 读 TTF/OTC 字形（二次贝塞尔离散成折线）→ MakePolygon 建平面 → MakePrism 拉伸。一个汉字约 100~200ms，含内环的字（回、国）会正确挖孔。text_engrave 自动沿 -Z 从 position.z 刻深 depth（刀具多伸 1mm 保证切穿），so 不要再写 boolean。position 给 \"center\" 或省略时：凸字落在包围盒顶面中心并居中，刻字落在顶面中心。字体默认 C:/Windows/Fonts/msyh.ttc（微软雅黑），换字体传 font=绝对路径。",
        "thread_note": "thread 是就地特征：先把轴做到牙根直径（= 公称直径 - 2*牙高），再 thread type=external 会 unite 牙；内螺纹先开底孔（直径 = 公称 + 2*牙高）再 type=internal 会 subtract 牙。牙型是梯形（牙底宽 0.75*pitch、牙顶宽 0.25*pitch）沿螺旋线扫掠出来，length 指定的一段螺纹恰好占满 position..position+length。"
    }
    # 参数表（"ops"）是手工维护的：漏写的 op 在这里自曝，免得靠人记。
    _d["params_missing"] = sorted(set(OPS) - set(_d["ops"]))
    return {"ok": True, "data": _d}


def _need_spec():
    if STATE["spec"] is None:
        raise SpecError("NO_PART_OPEN", "no model loaded; call cad.new or cad.load first")
    return STATE["spec"]


def t_new(a):
    spec = ModelSpec.parse({"name": a.get("name", "part"), "units": a.get("units", "mm"),
                            "features": a.get("features") or []})
    STATE["spec"] = spec
    STATE["result"] = None
    _invalidate_redo()
    return {"ok": True, "data": {"name": spec.name, "features": len(spec.features)}}


def t_load(a):
    path = a["path"]
    spec = ModelSpec.load(path)
    STATE["spec"] = spec
    STATE["path"] = path
    STATE["result"] = None
    _invalidate_redo()
    return {"ok": True, "data": {"path": path, "name": spec.name, "features": len(spec.features)}}


def t_save(a):
    spec = _need_spec()
    path = a.get("path") or STATE["path"]
    if not path:
        raise SpecError("PARAM_INVALID", "no path; pass path or load from a file first")
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(spec.to_dict(), fh, ensure_ascii=False, indent=2)
    STATE["path"] = path
    return {"ok": True, "data": {"path": path, "bytes": os.path.getsize(path)}}


def t_add_feature(a):
    spec = _need_spec()
    fa = a["feature"]
    idx = len(spec.features)
    feat = Feature.parse(fa, idx)
    if any(f.id == feat.id for f in spec.features):
        raise SpecError("PARAM_INVALID", f"feature id {feat.id} already exists")
    pos = a.get("insert_at")
    if pos is None or pos >= len(spec.features):
        spec.features.append(feat)
    else:
        spec.features.insert(int(pos), feat)
    _invalidate_redo()
    return {"ok": True, "data": {"added": feat.id, "op": feat.op, "total": len(spec.features)}}


def t_update_feature(a):
    spec = _need_spec()
    fid = a["id"]
    for i, f in enumerate(spec.features):
        if f.id == fid:
            merged = {"id": fid, "op": a.get("op", f.op),
                      "params": a.get("params", f.params),
                      "boolean": a.get("boolean", f.boolean),
                      "label": a.get("label", f.label)}
            if "assertions" in a:
                merged["assertions"] = a["assertions"]
            else:
                merged["assertions"] = [{"kind": x.kind, "expected": x.expected, "tol": x.tol}
                                        for x in f.assertions]
            spec.features[i] = Feature.parse(merged, i)
            _invalidate_redo()
            return {"ok": True, "data": {"updated": fid}}
    raise SpecError("PARAM_INVALID", f"feature {fid} not found")


def t_remove_feature(a):
    spec = _need_spec()
    fid = a["id"]
    before = len(spec.features)
    spec.features = [f for f in spec.features if f.id != fid]
    if len(spec.features) == before:
        raise SpecError("PARAM_INVALID", f"feature {fid} not found")
    _invalidate_redo()
    return {"ok": True, "data": {"removed": fid, "total": len(spec.features)}}


def t_set_params(a):
    """批量改参数：{"f01": {"dims": {"length": 80}}, "f03": {"diameter": 20}}"""
    spec = _need_spec()
    patch = a["patch"]
    changed = []
    for fid, fields in patch.items():
        hit = False
        for f in spec.features:
            if f.id != fid:
                continue
            hit = True
            for k, v in fields.items():
                if k == "params":
                    _deep_merge(f.params, v)
                else:
                    setattr(f, k, v)
            changed.append(fid)
        if not hit:
            raise SpecError("PARAM_INVALID", f"feature {fid} not found in patch")
    _invalidate_redo()
    return {"ok": True, "data": {"changed": changed}}


def _deep_merge(dst, src):
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _deep_merge(dst[k], v)
        else:
            dst[k] = v


def t_build(a):
    spec = _need_spec()
    eng = engine()
    res = eng.build(spec)
    STATE["result"] = res
    out = res.to_dict()
    out["failed_checks"] = [c for c in res.checks if not c["pass"]]
    return {"ok": res.ok, "data": out, "error": None if res.ok else res.error}


def t_topology(a):
    res = STATE.get("result")
    if res is None or res.index is None:
        res = _auto_build()
    kind = a.get("kind", "face")
    limit = int(a.get("limit", 200))
    items = [i.public() for i in res.index.by_kind(kind)][:limit]
    return {"ok": True, "data": {"kind": kind, "total": len(res.index.by_kind(kind)),
                                 "items": items,
                                 "bbox": [round(v, 3) for v in res.index.bbox],
                                 "volume": round(res.index.volume, 4)}}


def t_measure(a):
    eng = engine()
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    m = eng.k.measure(res.body)
    return {"ok": True, "data": {"volume": round(m["volume"], 4), "area": round(m["area"], 4),
                                 "bbox": [round(v, 3) for v in m["bbox"]],
                                 "center": [round(v, 3) for v in m["center"]],
                                 "faces": len(res.index.by_kind("face")),
                                 "edges": len(res.index.by_kind("edge"))}}


def t_query(a):
    """几何查询：measure | section | distance | interference。"""
    eng = engine()
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    kind = (a.get("kind") or "measure").strip()
    params = a.get("params") or {}
    if isinstance(params, str):
        params = json.loads(params) if params.strip() else {}
    out = eng.query(kind, params, res.body, res.index)
    return {"ok": True, "data": out}


def t_draft(a):
    """拔模角分析：给抽模方向，找出倒扣面与拔模不足的面。"""
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    params = {"direction": a.get("direction", "z")}
    if a.get("min_deg") is not None:
        params["min_deg"] = float(a["min_deg"])
    if a.get("include_ok") is not None:
        params["include_ok"] = bool(a["include_ok"])
    return {"ok": True, "data": engine().query("draft", params, res.body, res.index)}


def t_faces(a):
    """面族统计：按平面/柱面/锥面/自由曲面聚合数量与面积占比。"""
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    return {"ok": True, "data": engine().query("faces", {}, res.body, res.index)}


def t_section_series(a):
    """沿某方向连切多刀，返回面积曲线（查壁厚变化/最窄截面）。"""
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    params = {k: a[k] for k in ("normal", "origin", "steps", "start", "end", "thickness")
              if a.get(k) is not None}
    return {"ok": True, "data": engine().query("section_series", params, res.body, res.index)}


def t_verify(a):
    spec = _need_spec()
    if a.get("assertions"):
        spec.assertions = [SpecError and None][0] or spec.assertions
        from .schema import Assertion
        spec.assertions = [Assertion.parse(x) for x in a["assertions"]]
    res = engine().build(spec)
    STATE["result"] = res
    failed = [c for c in res.checks if not c["pass"]]
    return {"ok": res.ok and not failed, "data": {"checks": res.checks, "failed": failed},
            "error": res.error}


def t_export(a):
    path = a["path"]
    fmt = str(a.get("format") or a.get("fmt") or "").lower().strip()
    ext = os.path.splitext(str(path))[1].lstrip(".").lower()
    alias = {"step": "step", "stp": "step", "stl": "stl"}
    # 只给路径时按扩展名走；两个都给且矛盾就报错。曾经把键名写成 fmt，
    # 结果 STEP 内容静默写进 .stl——"导出成功"但文件打不开。
    if not fmt:
        fmt = alias.get(ext, "step")
    elif alias.get(fmt, fmt) != alias.get(ext, fmt):
        raise SpecError("PARAM_INVALID",
                        "export format=%s 与路径扩展名 .%s 不一致" % (fmt, ext))
    res = STATE.get("result") or _auto_build()
    if res.body is None:
        raise SpecError("GEOM_FAILED", "nothing to export")
    info = kernel().export(res.body, fmt, path)
    info["volume"] = round(res.index.volume, 4)
    info["bbox"] = [round(v, 3) for v in res.index.bbox]
    return {"ok": True, "data": info}


def t_import_geometry(a):
    """把 STEP/IGES/BREP 作为特征导入当前特征图（并立即重建）。"""
    spec = _need_spec()
    path = a.get("path") or a.get("file")
    if not path:
        raise SpecError("PARAM_INVALID", "import needs path")
    if not os.path.exists(path):
        raise SpecError("IO_FAILED", "file not found: " + str(path))
    params = {"path": path}
    if a.get("unit_scale") not in (None, 1, 1.0):
        params["unit_scale"] = float(a["unit_scale"])
    if a.get("heal"):
        params["heal"] = True
    feat = Feature.parse({"op": "import", "params": params}, len(spec.features))
    spec.features.append(feat)
    res = engine().build(spec)
    STATE["result"] = res
    out = {"imported": feat.id, "path": path, "total": len(spec.features),
           "ok": res.ok, "error": res.error}
    if res.body is not None:
        m = engine().k.measure(res.body)
        out["volume"] = round(m["volume"], 4)
        out["faces"] = len(res.index.by_kind("face")) if res.index else None
    return {"ok": res.ok, "data": out, "error": res.error}


def t_check(a):
    """几何体检：有效性 / 自由边 / 非流形边 / 实体数 / 体积符号 / 容差。"""
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    return {"ok": True, "data": engine().health(res.body, res.index)}


def t_batch(a):
    """一次追加多个特征再统一重建：{"features":[{op,params},...],"build":true}"""
    spec = _need_spec()
    items = a.get("features") or a.get("ops") or []
    if not isinstance(items, list) or not items:
        raise SpecError("PARAM_INVALID", "batch needs a non-empty features list")
    added = []
    for fa in items:
        feat = Feature.parse(fa, len(spec.features))
        if any(f.id == feat.id for f in spec.features):
            raise SpecError("PARAM_INVALID", f"feature id {feat.id} already exists")
        spec.features.append(feat)
        added.append(feat.id)
    out = {"added": added, "total": len(spec.features)}
    if a.get("build", True):
        res = engine().build(spec)
        STATE["result"] = res
        out["ok"] = res.ok
        out["error"] = res.error
        out["trace"] = [{"id": t.id, "op": t.op, "ok": t.ok, "ms": t.elapsed_ms,
                         "error": t.error, "skip": t.skip, "note": t.note}
                        for t in res.trace]
        if res.body is not None:
            m = engine().k.measure(res.body)
            out["volume"] = round(m["volume"], 4)
            out["bbox"] = [round(v, 3) for v in m["bbox"]]
            if res.index is not None:
                out["faces"] = len(res.index.by_kind("face"))
                out["edges"] = len(res.index.by_kind("edge"))
        return {"ok": res.ok, "data": out, "error": res.error}
    return {"ok": True, "data": out}


def t_solve_sketch(a):
    """纯求解：不建体，只把约束解成坐标。AI 可以先试算再决定要不要建特征。"""
    from .sketch import SketchError, solve as solve_sketch
    try:
        r = solve_sketch(a.get("points") or [], a.get("constraints") or [])
    except SketchError as e:
        raise SpecError(e.code, e.msg)
    return {"ok": True, "data": {
        "points": r["points"], "residual": r["residual"], "solved": r["solved"],
        "dof_hint": "residual≈0 且坐标还在初始值附近 = 欠约束（能解但不是唯一解）；报 SOLVER_FAILED = 过约束或初始形状离解太远",
    }}


def t_mass(a):
    res = STATE["result"]
    if STATE["spec"] is None or res is None or res.body is None:
        raise SpecError("NO_PART_OPEN", "no built model; call cad.build first")
    return {"ok": True, "data": engine().query("mass", {}, res.body, res.index)}


def t_undo(a):
    spec = _need_spec()
    if not spec.features:
        raise SpecError("PARAM_INVALID", "no features to undo")
    removed = spec.features.pop()
    STATE.setdefault("redo", []).append(removed)
    return {"ok": True, "data": {"removed": removed.id, "total": len(spec.features),
                                 "undo_left": len(STATE["redo"])}}


def t_redo(a):
    spec = _need_spec()
    stack = STATE.get("redo") or []
    if not stack:
        raise SpecError("PARAM_INVALID", "nothing to redo")
    feat = stack.pop()
    spec.features.append(feat)
    return {"ok": True, "data": {"restored": feat.id, "total": len(spec.features),
                                 "redo_left": len(stack)}}


def t_trace(a):
    """上一次 build 的分步耗时：哪一步慢、命中多少缓存、哪步被跳过。

    build 的 trace 一直埋在大 JSON 里，调参时想看"改了这一步贵不贵"要翻半天，
    这个工具只给时间线。
    """
    res = STATE.get("result")
    if res is None:
        res = _auto_build()
    steps = [{"id": t.id, "op": t.op, "ms": t.elapsed_ms, "ok": t.ok,
              "skip": t.skip, "note": t.note, "error": t.error} for t in res.trace]
    ran = [s for s in steps if not s["skip"]]
    slow = sorted(ran, key=lambda s: -s["ms"])[:5]
    total = res.elapsed_ms or sum(s["ms"] for s in steps)
    return {"ok": True, "data": {
        "ok": res.ok, "error": res.error, "total_ms": total,
        "step_count": len(steps), "ran": len(ran),
        "cached": sum(1 for s in steps if s["note"] == "cached"),
        "slowest": slow,
        "steps": steps,
        "hint": "cached 越多说明改的是靠后的特征；slowest 就是调参时最贵的几步",
    }}


def _spec_arg(a, key):
    """cad.diff 的入参：dict / 内联 JSON 文本 / 文件路径，三种都收。"""
    v = a.get(key)
    if v is None:
        return None
    if isinstance(v, dict):
        return ModelSpec.parse(v)
    if isinstance(v, str):
        if os.path.exists(v):
            return ModelSpec.load(v)
        txt = v.strip()
        if txt:
            return ModelSpec.parse(json.loads(txt))
    raise SpecError("PARAM_INVALID", "%s must be a spec object, JSON text or a file path" % key)


def _feat_sig(f):
    return {"op": f.op, "params": f.params, "boolean": f.boolean,
            "suppressed": bool(getattr(f, "suppressed", False))}


def t_diff(a):
    """两版特征图对比：拓扑/体积/包围盒差多少，哪些特征的哪些参数变了。

    调参回归用：改完一圈想知道"这一版跟上一版到底差在哪"，不用人工翻 JSON。
    不传 a/b 就是"当前 spec 跟自己比"（只报基线数字）。
    """
    base = _spec_arg(a, "a") or STATE.get("spec")
    other = _spec_arg(a, "b") or STATE.get("spec")
    if base is None or other is None:
        raise SpecError("NO_PART_OPEN", "no model loaded; call cad.new or cad.load first")

    def snapshot(spec):
        eng = Engine(kernel())           # 独立 Engine：不污染当前缓存
        r = eng.build(spec)
        idx = r.index
        return {
            "features": len(spec.features), "ok": r.ok, "error": r.error,
            "volume": None if idx is None else round(idx.volume, 4),
            "bbox": None if idx is None else [round(v, 3) for v in idx.bbox],
            "faces": None if idx is None else len(idx.by_kind("face")),
            "edges": None if idx is None else len(idx.by_kind("edge")),
            "ms": r.elapsed_ms,
            "failed_checks": [c["name"] for c in r.checks if not c["pass"]],
        }

    sa, sb = snapshot(base), snapshot(other)

    def tbl(spec):
        return {f.id: _feat_sig(f) for f in spec.features}

    ta, tb = tbl(base), tbl(other)
    added = [i for i in tb if i not in ta]
    removed = [i for i in ta if i not in tb]
    changed = []
    for i in tb:
        if i not in ta:
            continue
        x, y = ta[i], tb[i]
        keys = []
        if x["op"] != y["op"]:
            keys.append("op")
        for fld in ("params", "boolean"):
            a_k, b_k = x[fld] or {}, y[fld] or {}
            for kk in sorted(set(a_k) | set(b_k)):
                if a_k.get(kk) != b_k.get(kk):
                    keys.append("%s.%s" % (fld, kk))
        if x["suppressed"] != y["suppressed"]:
            keys.append("suppressed")
        if keys:
            changed.append({"id": i, "op": y["op"], "keys": keys})

    delta = {}
    if sa["volume"] is not None and sb["volume"] is not None:
        delta["volume"] = round(sb["volume"] - sa["volume"], 4)
        delta["volume_pct"] = (round((sb["volume"] - sa["volume"]) / sa["volume"] * 100.0, 3)
                               if sa["volume"] else None)
    if sa["bbox"] and sb["bbox"]:
        delta["bbox"] = [round(sb["bbox"][i] - sa["bbox"][i], 3) for i in range(6)]
    for kk in ("faces", "edges"):
        if sa[kk] is not None and sb[kk] is not None:
            delta[kk] = sb[kk] - sa[kk]
    return {"ok": True, "data": {
        "a": sa, "b": sb, "delta": delta,
        "features": {"added": added, "removed": removed, "changed": changed,
                     "same_count": len(ta) - len(removed) - len([c for c in changed])},
    }}


def t_spec(a):
    spec = _need_spec()
    return {"ok": True, "data": spec.to_dict()}


def _auto_build():
    spec = _need_spec()
    res = engine().build(spec)
    STATE["result"] = res
    if not res.ok:
        raise SpecError("GEOM_FAILED", res.error or "build failed")
    return res


def _svg_layers(layers, bbox, scale=1.0):
    """可见线（实线填充）+ 隐藏线（虚线）双层 SVG，两层共用同一 bbox/缩放。"""
    def _f(v):
        t = ("%.4f" % v).rstrip("0").rstrip(".")
        return t if t else "0"

    pts_all = [q for lay in layers for lp in (lay.get("loops") or [])
               for q in (lp.get("points") or [])]
    if not pts_all:
        raise SpecError("PARAM_INVALID", "svg layers have no points")
    if bbox and len(bbox) == 4:
        minx, miny, maxx, maxy = [float(v) for v in bbox]
    else:
        xs = [p[0] for p in pts_all]
        ys = [p[1] for p in pts_all]
        minx, miny, maxx, maxy = min(xs), min(ys), max(xs), max(ys)
    sc = float(scale)
    w = max((maxx - minx) * sc, 1e-3)
    h = max((maxy - miny) * sc, 1e-3)

    def _path(lps):
        segs = []
        for lp in lps:
            pts = lp.get("points") or []
            if len(pts) < 2:
                continue
            d = "M " + " L ".join("%s %s" % (_f((float(q[0]) - minx) * sc),
                                             _f((maxy - float(q[1])) * sc)) for q in pts)
            if lp.get("closed", True):
                d += " Z"
            segs.append(d)
        return " ".join(segs)

    head = ('<svg xmlns="http://www.w3.org/2000/svg" width="%s" height="%s" '
            'viewBox="0 0 %s %s">' % (_f(w), _f(h), _f(w), _f(h)))
    parts = [head]
    for lp in layers:
        d = _path(lp.get("loops") or [])
        if not d:
            continue
        if lp.get("dash"):
            parts.append('<path d="%s" fill="none" stroke="#7a7a7a" stroke-width="0.5" '
                         'stroke-dasharray="3 2"/>' % d)
        else:
            parts.append('<path d="%s" fill-rule="evenodd" fill="#dcdcdc" '
                         'stroke="#333333" stroke-width="0.6"/>' % d)
    parts.append("</svg>")
    return "".join(parts)


def t_export_svg(a):
    """把当前实体投影成 SVG：工程视图（silhouette）或剖切轮廓（section）。

    图纸比对、写文档、给前端预览都用得上；内侧环自动成洞（evenodd）。
    """
    res = STATE.get("result")
    if res is None or res.body is None:
        res = _auto_build()
    view = (a.get("view") or "silhouette").strip().lower()
    params = a.get("params") or {}
    if isinstance(params, str):
        params = json.loads(params) if params.strip() else {}
    hidden = bool(a.get("hidden", False))
    if view.startswith("sec"):
        kind = "section_outline"
        params.setdefault("point", [0, 0, 0])
        params.setdefault("normal", [0, 0, 1])
    else:
        kind = "silhouette"
        params.setdefault("direction", "z")
        if hidden:
            kind = "section_view"
    if a.get("tolerance") is not None:
        params["tolerance"] = float(a["tolerance"])
    if a.get("max_points") is not None:
        params["max_points"] = int(a["max_points"])
    scale = float(a.get("scale", 1.0))
    path = a.get("path")
    if path is not None:
        path = str(path).strip()
        if not path.lower().endswith(".svg"):
            raise SpecError("PARAM_INVALID", "export_svg path must end with .svg")
    if kind == "section_view":
        _kd = kernel()
        _tol = float(params.get("tolerance", 0.01))
        _mx = int(params.get("max_points", 600))
        _withe = hasattr(_kd, "k_ident_key")
        sv = _kd.k_section_view(res.body, params.get("direction", "z"), True,
                                _tol, _mx, _withe)
        _vis = dict(sv.get("visible") or {}, dash=False)

        def _lk(lp):
            pts = []
            for q in (lp.get("points") or []):
                pts.append((round(float(q[0]), 3), round(float(q[1]), 3)))
            pts.sort()
            return tuple(pts)

        _seen = set(_lk(lp) for lp in (_vis.get("loops") or []))
        layers = [_vis]
        _hid = sv.get("hidden") or {}
        _kept = [lp for lp in (_hid.get("loops") or []) if _lk(lp) not in _seen]
        _dropped = len((_hid.get("loops") or [])) - len(_kept)
        # 有 ident 差集能力时优先用它重算隐藏层：点集法在圆弧离散点数变化时会漏判
        if _withe:
            try:
                _vk = set(_kd.k_ident_key(_kd.k_edge_ident(e))
                          for e in (sv.get("visible_edges") or []))
                _hk = [e for e in (sv.get("hidden_edges") or [])
                       if _kd.k_ident_key(_kd.k_edge_ident(e)) not in _vk]
                if "dropped_edges" in sv:
                    _dropped = len(sv.get("dropped_edges") or [])
                else:
                    _dropped = len(sv.get("hidden_edges") or []) - len(_hk)
                if hasattr(_kd, "k_loops_from_edges"):
                    _hloops = _kd.k_loops_from_edges(_hk, _tol, _mx) if _hk else {"loops": []}
                    _kept = _hloops.get("loops") or []
                    _open = int(_hloops.get("open") or 0)
                else:
                    _kept = [lp for lp in (_hid.get("loops") or []) if _lk(lp) not in _seen]
            except Exception:
                pass
        _open = locals().get("_open", 0)
        if _kept:
            layers.append({"loops": _kept, "dash": True})
        out = {"loops": [lp for lay in layers for lp in (lay.get("loops") or [])]}
        svg = _svg_layers(layers, None, scale)
        if path:
            with open(str(path), "w", encoding="utf-8") as fh:
                fh.write(svg)
        return {"ok": True, "data": {
            "view": "section_view", "path": path, "bytes": len(svg.encode("utf-8")),
            "visible_loops": len((sv.get("visible") or {}).get("loops") or []),
            "hidden_loops": len(_kept), "hidden_dropped_overlap": _dropped,
            "hidden_open": _open,
            "svg": None if path else svg}}
    out = engine().query(kind, params, res.body, res.index)
    svg = kernel().k_loops_svg(out, path, scale)
    return {"ok": True, "data": {
        "view": view, "path": path, "bytes": len(svg.encode("utf-8")),
        "loops": len(out.get("loops") or []),
        "points": sum(len(lp.get("points") or []) for lp in (out.get("loops") or [])),
        "bbox": out.get("bbox"),
        "area": (round(float(kernel().k_loops_area(out)), 4)
                 if hasattr(kernel(), "k_loops_area") else None),
        "svg": None if path else svg,
    }}


def _contract_arg(raw, field="contract"):
    """契约入参：dict / JSON 文本 / 文件路径 / 省略=从 STATE 找最近的 contract。"""
    if isinstance(raw, dict):
        return raw
    if isinstance(raw, str) and raw.strip():
        txt = raw.strip()
        if txt.startswith("{") or txt.startswith("["):
            try:
                return json.loads(txt)
            except Exception as e:
                raise SpecError("PARAM_INVALID", "%s is not valid JSON: %s" % (field, e))
        if os.path.exists(txt):
            try:
                with open(txt, "r", encoding="utf-8") as fh:
                    return json.load(fh)
            except Exception as e:
                raise SpecError("PARAM_INVALID", "%s: cannot read %s: %s" % (field, txt, e))
        raise SpecError("PARAM_INVALID", "%s: neither JSON text nor an existing path" % field)
    raise SpecError("PARAM_INVALID", "%s is required (object / JSON text / file path)" % field)


_DIM_OK = (ast.Add, ast.Sub, ast.Mult, ast.Div, ast.USub, ast.UAdd)


def _dim_resolve(dims):
    """把 '@hole_pitch_hex/2' 这类派生尺寸求成数。只认 + - * / 与已解析的名字。

    返回 (resolved, derived, unresolved)；循环引用/未知名字进 unresolved，不抛。
    """
    resolved, derived, unresolved = {}, [], []
    raw = {}
    for key, val in (dims or {}).items():
        if isinstance(val, (int, float)) and not isinstance(val, bool):
            resolved[key] = float(val)
        elif isinstance(val, str) and val.strip().startswith("@"):
            raw[key] = val.strip()[1:]
        else:
            unresolved.append({"name": key, "expr": val, "why": "not numeric and not @expr"})

    def ev(expr, seen):
        tree = ast.parse(expr, mode="eval")

        def walk(node):
            if isinstance(node, ast.Expression):
                return walk(node.body)
            if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
                return float(node.value)
            if isinstance(node, ast.Name):
                nm = node.id
                if nm in resolved:
                    return resolved[nm]
                if nm in raw and nm not in seen:
                    return ev(raw[nm], seen | {nm})
                raise KeyError(nm)
            if isinstance(node, ast.BinOp) and isinstance(node.op, _DIM_OK):
                lft, rgt = walk(node.left), walk(node.right)
                if isinstance(node.op, ast.Add):
                    return lft + rgt
                if isinstance(node.op, ast.Sub):
                    return lft - rgt
                if isinstance(node.op, ast.Mult):
                    return lft * rgt
                return lft / rgt
            if isinstance(node, ast.UnaryOp) and isinstance(node.op, _DIM_OK):
                val = walk(node.operand)
                return -val if isinstance(node.op, ast.USub) else val
            raise ValueError(type(node).__name__)

        return walk(tree)

    for _round in range(len(raw) + 1):
        progressed = False
        for key in list(raw):
            if key in resolved:
                continue
            try:
                resolved[key] = ev(raw[key], {key})
                derived.append(key)
                del raw[key]
                progressed = True
            except KeyError as e:
                last = "unknown name %s" % e
            except ZeroDivisionError:
                last = "divide by zero"
            except Exception as e:                       # noqa: BLE001 - 语法/不支持节点
                last = "%s: %s" % (type(e).__name__, e)
            else:
                last = None
        if not progressed:
            break
    for key, expr in raw.items():
        unresolved.append({"name": key, "expr": "@" + expr, "why": "unresolved or circular"})
    return resolved, derived, unresolved


_CONTRACT_BOX = ("box", "block", "base", "housing", "plate", "body", "flange_base")
_CONTRACT_CYL = ("cylinder", "boss", "stud", "post", "shaft", "pin")
_CONTRACT_HOLE = ("hole", "bore", "mount_hole", "through_hole")
# 契约 slot / pocket：size 都是 {width,length,depth,thru,...}（v2 加法式新增，schema_version 仍 2）
_CONTRACT_SLOT = ("slot",)
_CONTRACT_POCKET = ("pocket", "cavity", "rect_pocket")


def _contract_size(f):
    """feature 的 size 只认 [dx,dy,dz] / {length,width,height} / {diameter,height}；文本一律 None。"""
    sz = f.get("size")
    if isinstance(sz, (list, tuple)) and len(sz) >= 2 and all(
            isinstance(v, (int, float)) for v in sz):
        return [float(v) for v in sz]
    if isinstance(sz, dict):
        d = {kk: vv for kk, vv in sz.items() if isinstance(vv, (int, float))}
        if d:
            return d
    d = f.get("depth")
    if isinstance(sz, (int, float)) and isinstance(d, (int, float)):
        return {"height": float(sz), "depth": float(d)}
    return None


def _contract_pos(f):
    for key in ("position", "origin", "center", "at"):
        v = f.get(key)
        if isinstance(v, (list, tuple)) and len(v) == 3 and all(
                isinstance(x, (int, float)) for x in v):
            return [float(x) for x in v]
    return None


def t_spec_from_contract(a):
    """把契约里**能下传**的那部分拼成 ModelSpec 骨架；不能下传的进 questions，一个尺寸都不猜。

    只映射有结构尺寸的基础形体（box/cylinder）与孔（有直径+位置的）。其余给问题清单。
    """
    try:
        c = _contract_arg(a.get("contract"))
    except SpecError as e:
        return {"ok": True, "data": {"ok": False, "error": e.msg}}
    intk = t_intake({"contract": c})["data"]
    feats, questions, mapped, skipped = [], list(intk.get("questions") or []), [], []
    blend_defaults = []
    len_defaults = []
    pos_assumed = []
    idx = 0
    # base：图纸只给了倒圆/倒角、基体要人工给时，从这里塞一个基体特征进来（不进契约，不改契约格式）。
    # 只认 {type, size, position}，与契约 feature 同形；给了就排在最前面，blend 才有实体可挂。
    _base = a.get("base")
    _base_from = "调用方 base 参数"
    if _base is None:
        # 闭环：契约 meta.base_confirmed（人工在确认表签认的基体）可直接当 base 用。
        # 只读 meta，不改契约结构；契约永不产 BASE feature 这条口径不动。
        _bc = (c.get("meta") or {}).get("base_confirmed") if isinstance(c.get("meta"), dict) else None
        if isinstance(_bc, dict) and str(_bc.get("type") or "").strip():
            _base, _base_from = _bc, "契约 meta.base_confirmed"
    _src = list(c.get("features") or [])
    if _base is not None:
        if not isinstance(_base, dict) or not str(_base.get("type") or "").strip():
            return {"ok": True, "data": {"ok": False,
                                          "error": "base 需要 {type:'box'|'cylinder', size, position}"}}
        _src = [dict(_base, id=_base.get("id") or "BASE-1")] + _src
        questions.append("基体来自%s（人工给定），不是图纸结论" % _base_from)
    # 单位门：nxai 一律按 mm 建体，绝不做隐式换算（inch→mm 乘 25.4 属于造数）。
    # 图纸不是 mm 时所有数值都不许直接进 params，只报一条 question。
    _tg = c.get("target") if isinstance(c.get("target"), dict) else {}
    _un = str(_tg.get("units") or c.get("units") or "mm").strip().lower()
    _un_ok = _un in ("mm", "millimeter", "millimetre", "millimeters", "millimetres", "")
    if not _un_ok:
        questions.append("图纸单位 %s：nxai 按 mm 建体、不做隐式换算，"
                         "需先换算并重建 spec（本轮不落任何数值）" % _un)
    for f in _src:
        ftype = str(f.get("type") or "").strip().lower()
        if not _un_ok:
            skipped.append({"id": f.get("id"), "type": ftype,
                            "why": "图纸单位 %s，不隐式换算（需换算后重建 spec）" % _un})
            continue
        size = _contract_size(f)
        pos = _contract_pos(f)
        conf = f.get("confidence")
        if isinstance(conf, (int, float)) and conf < 0.8:
            skipped.append({"id": f.get("id"), "type": ftype, "why": "confidence %.2f < 0.80" % conf})
            continue
        if size is None:
            skipped.append({"id": f.get("id"), "type": ftype, "why": "size 不是数值（自由文本/缺失）"})
            continue
        if ftype in _CONTRACT_BOX:
            if isinstance(size, dict):
                _l, _w, _h = size.get("length"), size.get("width"), size.get("height")
                if None in (_l, _w, _h):
                    skipped.append({"id": f.get("id"), "type": ftype, "why": "box 缺 length/width/height"})
                    continue
            elif len(size) >= 3:
                _l, _w, _h = size[0], size[1], size[2]
            else:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "box 尺寸不足 3 个"})
                continue
            if pos is None:
                pos_assumed.append(f.get("id"))
            idx += 1
            feats.append({"id": "s%02d" % idx, "op": "primitive",
                          "params": {"type": "box", "origin": pos or [0, 0, 0],
                                     "length": _l, "width": _w, "height": _h},
                          "note": "from %s (%s%s)" % (f.get("id"), ftype,
                                                      "" if pos is not None else
                                                      ", position unconfirmed → origin")})
            mapped.append(f.get("id"))
        elif ftype in _CONTRACT_CYL:
            _dia = size.get("diameter") if isinstance(size, dict) else None
            _h = size.get("height") if isinstance(size, dict) else None
            if isinstance(size, list) and len(size) >= 2:
                _dia, _h = size[0], size[1]
            if _dia is None or _h is None:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "cylinder 缺 diameter/height"})
                continue
            if pos is None:
                pos_assumed.append(f.get("id"))
            idx += 1
            feats.append({"id": "s%02d" % idx, "op": "primitive",
                          "params": {"type": "cylinder", "origin": pos or [0, 0, 0],
                                     "diameter": _dia, "height": _h},
                          "note": "from %s (%s%s)" % (f.get("id"), ftype,
                                                      "" if pos is not None else
                                                      ", position unconfirmed → origin")})
            mapped.append(f.get("id"))
        elif ftype in _CONTRACT_HOLE:
            _dia = size.get("diameter") if isinstance(size, dict) else None
            if _dia is None and isinstance(size, list) and size:
                _dia = size[0]
            if _dia is None or pos is None:
                skipped.append({"id": f.get("id"), "type": ftype,
                                "why": "孔缺直径或位置（位置是文本/没给）"})
                continue
            _dep = size.get("depth") if isinstance(size, dict) else f.get("depth")
            # 通盲：契约 v2 把标志放在 size.thru（bool），顶层 through 只是历史兼容
            _thru = None
            if isinstance(size, dict) and isinstance(size.get("thru"), bool):
                _thru = size["thru"]
            elif isinstance(f.get("through"), bool):
                _thru = f["through"]
            if _thru is None:
                _thru = _dep is None
            if not _thru and _dep is None:
                skipped.append({"id": f.get("id"), "type": ftype,
                                "why": "盲孔缺 depth（size.thru=false 但没深度）"})
                continue
            idx += 1
            feats.append({"id": "s%02d" % idx, "op": "hole",
                          "params": {"position": pos, "diameter": _dia,
                                     "depth": None if (_thru or _dep is None) else float(_dep),
                                     "through": bool(_thru)},
                          "note": "from %s (%s%s)" % (f.get("id"), ftype,
                                                      ", thru" if _thru else "")})
            mapped.append(f.get("id"))
        elif ftype in _CONTRACT_SLOT:
            _w = size.get("width") if isinstance(size, dict) else None
            _l = size.get("length") if isinstance(size, dict) else None
            _dep = size.get("depth") if isinstance(size, dict) else None
            _thru = bool(size.get("thru")) if isinstance(size, dict) else False
            _cnt = size.get("count") if isinstance(size, dict) else None
            if _w is None or _l is None:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "slot 缺 width/length"})
                continue
            if _cnt not in (None, 1):
                skipped.append({"id": f.get("id"), "type": ftype,
                                "why": "slot count=%s：多处槽没有布置信息，暂不下传" % _cnt})
                continue
            if _thru and _dep is None:
                # nxai 的 slot 只有显式深度，没有 thru 语义；拿板厚填等于造数
                skipped.append({"id": f.get("id"), "type": ftype,
                                "why": "槽 thru=true 但缺 depth（nxai slot 需显式深度，不按板厚反推）"})
                continue
            if _dep is None:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "盲槽缺 depth"})
                continue
            # length_kind：契约可能写 overall（整体长）或 center_distance（两圆心中距）。
            # nxai slot_tool 的 length 是两圆心距、总长 = length + width，所以 overall 要减 width。
            # 注意：_contract_size 会丢非数值键（它是数值白名单），length_kind 是字符串，
            # 所以必须回原始 f["size"] 读，不能读归一化后的 size。
            _rsz = f.get("size") if isinstance(f.get("size"), dict) else {}
            _lk = str((_rsz.get("length_kind") or "")).strip().lower()
            _ldef = float(_l)
            if _lk in ("overall", "total", ""):
                _ldef = max(0.0, float(_l) - float(_w))
                if _lk == "":
                    len_defaults.append(f.get("id"))
            if pos is None:
                pos_assumed.append(f.get("id"))
            idx += 1
            feats.append({"id": "s%02d" % idx, "op": "slot",
                          "params": {"position": pos or [0, 0, 0],
                                     "length": _ldef, "width": float(_w),
                                     "depth": float(_dep)},
                          "note": "from %s (%s%s)" % (f.get("id"), ftype,
                                                      "" if pos is not None else
                                                      ", position unconfirmed → origin")})
            mapped.append(f.get("id"))
        elif ftype in _CONTRACT_POCKET:
            _w = size.get("width") if isinstance(size, dict) else None
            _l = size.get("length") if isinstance(size, dict) else None
            _dep = size.get("depth") if isinstance(size, dict) else None
            _thru = bool(size.get("thru")) if isinstance(size, dict) else False
            if _w is None or _l is None:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "pocket 缺 width/length"})
                continue
            if not _thru and _dep is None:
                skipped.append({"id": f.get("id"), "type": ftype,
                                "why": "盲腔缺 depth（size.thru=false 但没深度）"})
                continue
            if pos is None:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "腔缺位置（不按原点猜腔位）"})
                continue
            idx += 1
            feats.append({"id": "s%02d" % idx, "op": "pocket",
                          "params": {"type": "rect", "position": pos,
                                     "length": float(_l), "width": float(_w),
                                     "depth": None if _thru else float(_dep),
                                     "through": bool(_thru)},
                          "note": "from %s (%s%s)" % (f.get("id"), ftype,
                                                      ", thru" if _thru else "")})
            mapped.append(f.get("id"))
        elif ftype in ("fillet", "chamfer", "round", "edge_blend"):
            if not any(x["op"] == "primitive" for x in feats):
                skipped.append({"id": f.get("id"), "type": ftype,
                                "why": "没有基体：倒圆/倒角只能在已建实体上做"})
                continue
            _r = size.get("radius") if isinstance(size, dict) else None
            if _r is None and isinstance(size, dict):
                # 倒角 v2 用 leg_size（单边尺寸）/ angle_deg，没有 radius
                _r = size.get("leg_size")
            if _r is None and isinstance(size, list) and size:
                _r = size[0]
            if _r is None:
                skipped.append({"id": f.get("id"), "type": ftype, "why": "缺 radius"})
                continue
            _bk = f.get("blend_kinds")
            _role_src = None
            if not (isinstance(_bk, list) and _bk):
                # 契约 v2：role 与 blend_kinds 同一闭集（vertical_z/convex/concave/circle），
                # 有 basis 时 edge_refs[].role 可当 kinds 用；词汇表外的值一律不认。
                _kinds_ok = ("vertical_z", "convex", "concave", "circle")
                _roles = []
                for _er in (f.get("edge_refs") or []):
                    _rv = str((_er or {}).get("role") or "").strip().lower()
                    if _rv in _kinds_ok and _rv not in _roles:
                        _roles.append(_rv)
                if _roles:
                    _bk = _roles
                    _role_src = "edge_refs.role"
            if not (isinstance(_bk, list) and _bk):
                _bk = ["vertical_z"]
                blend_defaults.append(f.get("id"))
            idx += 1
            feats.append({"id": "s%02d" % idx, "op": "edge_blend",
                          "params": {"kinds": list(_bk), "radius": float(_r),
                                     "mode": "chamfer" if ftype.startswith("cham") else "fillet"},
                          "note": "from %s (%s, kinds=%s%s)" % (f.get("id"), ftype,
                                                               ",".join(map(str, _bk)),
                                                               "" if not _role_src else " via " + _role_src)})
            mapped.append(f.get("id"))
        else:
            skipped.append({"id": f.get("id"), "type": ftype,
                            "why": "op 未覆盖该特征类型（需要人给几何做法）"})

    if blend_defaults:
        _msg = ("blend_kinds 未由图纸/人指定，按 vertical_z 候选处理（机器默认，不是图纸结论）：%s"
                % ", ".join(str(x) for x in blend_defaults))
        questions.append(_msg)
    spec = {"name": str(c.get("name") or "contract"), "units": "mm", "features": feats}
    for sk in skipped:
        questions.append("特征 %s（%s）没能下传：%s" % (sk["id"], sk["type"], sk["why"]))
    _asm = []
    if len_defaults:
        questions.append("槽长口径未标 length_kind，按 overall（整体长）处理 —— nxai slot 收的是两圆心距，已减 width：%s"
                         % ", ".join(str(x) for x in len_defaults))
    if len_defaults:
        _asm.append({"kind": "slot_length_kind", "ids": len_defaults,
                     "text": "slot length_kind 缺失，按 overall 处理（总长减 width 得圆心距）"})
    if blend_defaults:
        _asm.append({"kind": "blend_kind_unspecified", "ids": blend_defaults,
                     "text": "blend_kinds 按 vertical_z 候选"})
    if pos_assumed:
        _asm.append({"kind": "position_default", "ids": pos_assumed,
                     "text": "位置未经确认，按原点 [0,0,0] 候选放置；建出实体不等于原点确认通过"})
    # 位置是假设时不许报 complete：几何能建 ≠ 摆位已确认（验收报告要单列位置状态）
    if not feats:
        _comp = "failed"
    elif skipped or pos_assumed:
        _comp = "unverified"
    else:
        _comp = "complete"
    out = {"ok": True, "spec": spec, "mapped": mapped, "skipped": skipped,
           "assumptions": _asm,
           "position_assumed": list(pos_assumed),
           "questions": questions[:40],
           "completeness": _comp,
           # 口径提醒：这里的完整/不完整只描述"映射完整性（含位置假设门）"，
           # 不是图纸验收；位置、选边、证据三门要分开看。
           "completeness_note": "mapping completeness only（含位置假设门），不代表图纸验收通过",
           "position_status": "hold" if not feats else ("assumed" if pos_assumed else "confirmed"),
           "note": "骨架只含能下传的形体；尺寸一个字都没猜，缺的都在 questions 里"}
    if a.get("build"):
        out["validate"] = t_validate({"spec": spec, "build": True})["data"]
    return {"ok": True, "data": out}


_SIG_CACHE = {}
_SIG_CACHE_MAX = 64


def t_signature(a):
    """几何指纹：compare 的缓存键（不写 STATE）；key 含位置，key_invariant 忽略平移。"""
    k = kernel()
    if not hasattr(k, "k_shape_signature"):
        return {"ok": True, "data": {"ok": False, "code": "NOT_IMPLEMENTED",
                                     "error": "kernel lacks k_shape_signature（等 Qoder 交付）"}}
    raw = a.get("spec")
    try:
        spec = _need_spec() if raw is None else _spec_arg({"spec": raw}, "spec")
    except SpecError as e:
        return {"ok": True, "data": {"ok": False, "code": e.code, "error": e.msg}}
    r = Engine(k).build(spec)
    if r.body is None:
        return {"ok": True, "data": {"ok": False, "code": "BUILD_FAILED",
                                     "error": r.error, "failed_step": r.failed_step}}
    try:
        sg = k.k_shape_signature(r.body, digits=a.get("digits"))
    except Exception as e:                                   # noqa: BLE001
        return {"ok": True, "data": {"ok": False, "code": "PARAM_INVALID",
                                     "error": "%s: %s" % (type(e).__name__, e)}}
    out = {"ok": True, "source": "current" if raw is None else "argument",
           "volume": round(r.index.volume, 4) if r.index is not None else None}
    out.update(sg)
    return {"ok": True, "data": out}



def t_feature_diff(a):
    """两版模型的差异项（人话版）：哪多了孔、哪里壁厚变了、谁挪了位置。

    与 cad.compare 分工：compare 给判据（verdict/对称差），这里给可读清单；
    hole_probe 默认 auto —— 通盲打点很贵（真实件 22.7 s/侧），预算内才开。
    """
    k = kernel()
    if not hasattr(k, "k_feature_match"):
        return {"ok": True, "data": {"ok": False, "code": "NOT_IMPLEMENTED",
                                     "error": "kernel lacks k_feature_match（等 Qoder 交付）"}}
    try:
        sa = _spec_arg(a, "a")
        sb = _spec_arg(a, "b")
    except SpecError as e:
        return {"ok": True, "data": {"ok": False, "code": e.code, "error": e.msg}}
    ra = Engine(k).build(sa)
    rb = Engine(k).build(sb)
    out = {"ok": bool(ra.ok and rb.ok),
           "a": {"ok": ra.ok, "error": ra.error},
           "b": {"ok": rb.ok, "error": rb.error}}
    if ra.body is None or rb.body is None:
        out["error"] = "one side did not build; nothing to diff"
        return {"ok": True, "data": out}
    _probe = a.get("hole_probe", "auto")
    if isinstance(_probe, str) and _probe.lower() in ("auto", "true", "false"):
        _probe = _probe.lower() if _probe.lower() == "auto" else (_probe.lower() == "true")
    try:
        res = k.k_feature_match(ra.body, rb.body,
                                tol=float(a.get("tol", 1e-3)),
                                max_items=int(a.get("max_items", 20)),
                                use_hole_table=bool(a.get("use_hole_table", True)),
                                hole_probe=_probe)
    except Exception as e:                                   # noqa: BLE001
        out["error"] = "%s: %s" % (type(e).__name__, e)
        return {"ok": True, "data": out}
    out["diff"] = res
    return {"ok": True, "data": out}


def t_compare(a):
    """两个 spec 各建一次再比几何（不写 STATE）：给改型前后 / 两份图纸各建一次的对账用。

    内核侧要 k_compare_shapes；没装就明确报缺件，别静默退化成体积差。
    """
    k = kernel()
    if not hasattr(k, "k_compare_shapes"):
        return {"ok": True, "data": {"ok": False, "code": "NOT_IMPLEMENTED",
                                     "error": "kernel lacks k_compare_shapes（等 Qoder 交付）"}}
    try:
        sa = _spec_arg(a, "a")
        sb = _spec_arg(a, "b")
    except SpecError as e:
        return {"ok": True, "data": {"ok": False, "code": e.code, "error": e.msg}}
    ra = Engine(k).build(sa)
    rb = Engine(k).build(sb)
    out = {"ok": bool(ra.ok and rb.ok),
           "a": {"ok": ra.ok, "error": ra.error,
                 "volume": None if ra.index is None else round(ra.index.volume, 4)},
           "b": {"ok": rb.ok, "error": rb.error,
                 "volume": None if rb.index is None else round(rb.index.volume, 4)}}
    if ra.body is None or rb.body is None:
        out["error"] = "one side did not build; nothing to compare"
        return {"ok": True, "data": out}
    _samples = int(a.get("samples", 2000))
    _tol = float(a.get("tol", 1e-3))
    _fast = bool(a.get("fast"))
    sig = None
    if hasattr(k, "k_shape_signature"):
        try:
            sig = (k.k_shape_signature(ra.body)["key"],
                   k.k_shape_signature(rb.body)["key"], _samples, _tol, _fast)
        except Exception:                                    # noqa: BLE001
            sig = None
    out["signature"] = {"a": sig[0], "b": sig[1]} if sig else None
    if sig is not None and sig in _SIG_CACHE:
        out["diff"] = _SIG_CACHE[sig]
        out["cache"] = "hit"
        return {"ok": True, "data": out}
    out["cache"] = "miss"
    try:
        try:
            cmp_ = k.k_compare_shapes(ra.body, rb.body, samples=_samples, tol=_tol, fast=_fast)
        except TypeError:
            if _fast:
                raise
            cmp_ = k.k_compare_shapes(ra.body, rb.body, samples=_samples, tol=_tol)
    except Exception as e:                                   # noqa: BLE001
        out["error"] = "%s: %s" % (type(e).__name__, e)
        return {"ok": True, "data": out}
    if sig is not None:
        _SIG_CACHE[sig] = cmp_
        if len(_SIG_CACHE) > _SIG_CACHE_MAX:
            _SIG_CACHE.pop(next(iter(_SIG_CACHE)))
    out["diff"] = cmp_
    return {"ok": True, "data": out}


def t_intake(a):
    """识图契约入口：吃 drawing_contract（v1/v2）→ 三态验收 + 可下传子集 + 待确认问题。

    只读，不建几何、不改 STATE。规矩与 cad.validate 一套：
    只有"图纸明确 / 确定性推导"能进 downlink；暂定假设与缺失项进 hold/questions，
    容差没来源时一律不判通过（不许用实测误差反推）。
    """
    try:
        c = _contract_arg(a.get("contract"))
    except SpecError as e:
        return {"ok": True, "data": {"ok": False, "verdict": "failed",
                                     "completeness": "failed",
                                     "questions": [e.msg], "blockers": [{"kind": "input", "why": e.msg}]}}
    blockers, questions, hold = [], [], []
    stats = {}

    ver = c.get("schema_version")
    if ver not in (1, 2, "1", "2"):
        blockers.append({"kind": "schema", "why": "schema_version %r 不受支持（认 1 或 2）" % (ver,)})

    src = (c.get("source") or {})
    draws = src.get("drawings") or []
    stats["drawings"] = len(draws)
    for d in draws:
        if not d.get("authority"):
            blockers.append({"kind": "source", "id": d.get("id"),
                             "why": "图纸没有 authority（authoritative/supporting）"})
        if not d.get("sha256"):
            hold.append({"kind": "source", "id": d.get("id"),
                         "why": "没有 sha256，证据不可复核"})
    tb = src.get("title_block") or {}
    chk = c.get("check") or {}
    tol = tb.get("general_tolerance")
    tol_src = "title_block.general_tolerance" if tol else None
    _ctol = chk.get("tol")
    if isinstance(_ctol, (int, float)) and not isinstance(_ctol, bool):
        tol = float(_ctol)
        tol_src = chk.get("tol_source") or "contract.check.tol"
    elif isinstance(_ctol, str):
        try:
            tol = float(_ctol)
            tol_src = chk.get("tol_source") or "contract.check.tol"
        except ValueError:
            pass
    if tol is not None and not (chk.get("tol_basis") or chk.get("tol_source")
                                or tb.get("general_tolerance_basis")):
        # 数字没有出处：图面上可能只是"记录用的名义容差"，不能当验收依据
        tol_src = "%s（没有依据）" % (tol_src or "check.tol")
        questions.append("check.tol=%s 没给 tol_basis / tol_source：这个数字不算图纸依据，"
                         "验收仍按未验证处理" % (tol,))
    if not tol:
        questions.append("图纸没给一般公差：验收容差没有依据，任何尺寸结论都只能算"
                         "「未验证」——请给公差或明确接受名义值")

    _meta0 = c.get("meta") if isinstance(c.get("meta"), dict) else {}
    _mc = _meta0.get("confirm") if isinstance(_meta0.get("confirm"), dict) else {}
    _co = (c.get("credibility") or {}).get("confirmed_overlay") \
        if isinstance(c.get("credibility"), dict) else None
    _co = _co if isinstance(_co, dict) else {}
    _tr = _meta0.get("trace") if isinstance(_meta0.get("trace"), dict) else {}
    _conf_info = {
        "measures_confirmed": _mc.get("measures_confirmed", _tr.get("measures_confirmed")),
        "measures_applied": _mc.get("measures_applied"),
        "measures_rejected": _mc.get("measures_rejected"),
        "measures_unmatched": _mc.get("measures_unmatched"),
        "drawing_explicit_human": _co.get("drawing_explicit_human"),
        "drawing_explicit_machine": _co.get("drawing_explicit_machine"),
        "levels_after": _co.get("levels_after"),
        "pct_trustworthy_after": _co.get("pct_trustworthy_after"),
        "note": "provenance 判据是 dimension_evidence[].confirmed_by=='human_confirmation'；"
                "confirm.measures[] 只是输入回显（短名 by/at）",
    }
    _un_raw = str(((c.get("target") or {}).get("units") if isinstance(c.get("target"), dict)
                   else None) or c.get("units") or "mm")
    _un_ok = _un_raw.strip().lower() in ("mm", "millimeter", "millimetre",
                                         "millimeters", "millimetres", "")

    views = c.get("views") or []
    stats["views"] = len(views)
    v_down, v_hold = [], []
    for v in views:
        conf = v.get("confidence")
        row = {"id": v.get("id"), "kind": v.get("kind"), "name": v.get("name"),
               "confidence": conf, "status": v.get("status")}
        if v.get("status") not in (None, "verified", "confirmed"):
            v_hold.append(dict(row, why="status=%r 未确认" % (v.get("status"),)))
        elif isinstance(conf, (int, float)) and conf < 0.7:
            v_hold.append(dict(row, why="confidence %.2f < 0.70，只能算暂定假设" % conf))
        elif not v.get("orientation"):
            v_hold.append(dict(row, why="没有 orientation（视图方向/基准没定）"))
        else:
            v_down.append(row)
    if v_hold:
        hold.extend([dict(x, kind="view") for x in v_hold])
    if not v_down:
        blockers.append({"kind": "views", "why": "没有一张视图能下传（全部未确认/低置信/无方向）"})

    dims = c.get("dims") or {}
    resolved, derived, unresolved = _dim_resolve(dims)
    stats["dims"] = len(dims)
    stats["dims_numeric"] = len(resolved)
    stats["dims_derived"] = len(derived)
    if unresolved:
        hold.extend([dict(x, kind="dim") for x in unresolved])
        questions.extend(["尺寸 %s（%s）算不出来：%s" % (u["name"], u.get("expr"), u.get("why"))
                          for u in unresolved[:6]])

    feats = c.get("features") or []
    stats["features"] = len(feats)
    f_down, f_hold = [], []
    for f in feats:
        conf = f.get("confidence")
        row = {"id": f.get("id"), "type": f.get("type"), "count": f.get("count"),
               "size": f.get("size"), "depth": f.get("depth"), "confidence": conf}
        if not f.get("source"):
            f_hold.append(dict(row, why="没有尺寸出处（source 为空），无法追证据"))
        elif isinstance(conf, (int, float)) and conf < 0.8:
            f_hold.append(dict(row, why="confidence %.2f < 0.80，暂定假设不下传" % conf))
        elif isinstance(f.get("size"), str):
            # 自由文本尺寸（"24.8 x 15.8; depth 6.5"）不能被内核直接吃：进 hold，等人或上游结构化
            f_hold.append(dict(row, why="size 是自由文本，未结构化，不能直接映射成 op 参数"))
        else:
            f_down.append(row)
    if f_hold:
        hold.extend([dict(x, kind="feature") for x in f_hold])

    conflicts = c.get("conflicts") or []
    assumptions = c.get("assumptions") or []
    stats["conflicts"] = len(conflicts)
    stats["assumptions"] = len(assumptions)
    _open_cf = [cf for cf in conflicts
                if not isinstance(cf, dict) or str(cf.get("status", "")).lower()
                not in ("resolved", "closed", "accepted", "wontfix")]
    if _open_cf:
        stats["conflicts_open"] = len(_open_cf)
    for cf in _open_cf[:8]:
        questions.append("冲突未消解：%s" % (json.dumps(cf, ensure_ascii=False) if not isinstance(cf, str) else cf))
    for am in assumptions[:8]:
        questions.append("假设待确认：%s" % (json.dumps(am, ensure_ascii=False) if not isinstance(am, str) else am))

    # 基体（外形）状态：契约只在 meta 里给候选，绝不产 BASE feature；
    # 这里只做透传 + 未确认时提一条问题，不改 verdict/completeness（不许因为缺基体就判 failed）。
    _meta = c.get("meta") if isinstance(c.get("meta"), dict) else {}
    _bs = _meta.get("base_status")
    _bc = _meta.get("base_confirmed")
    _bcand = _meta.get("base_candidates") or []
    base_info = None
    if _bs is not None or _bc is not None:
        _ship = [x for x in _bcand if isinstance(x, dict) and x.get("shippable")]
        base_info = {"status": _bs,
                     "candidates": len(_bcand),
                     "shippable": len(_ship),
                     "confirmed": bool(isinstance(_bc, dict) and _bc.get("type")),
                     "semantics": _meta.get("base_semantics"),
                     "note": "候选不是结论：position 恒 null，d1..d3 是槽位不是 XYZ；"
                             "confirmed=true 表示人工在确认表签了基体，可直接作 cad.spec_from_contract 的 base"}
        stats["base_candidates"] = len(_bcand)
        if not base_info["confirmed"] and _bs != "single_shippable":
            questions.append("基体未确认：base_status=%s（候选 %d 条，可下传 %d 条）；"
                             "缺外形证据时人工给 base={type,size,position}，不为跑通造数"
                             % (_bs, len(_bcand), len(_ship)))

    failed = bool(blockers)
    needs_review = bool(hold or _open_cf or not tol)
    verdict = "failed" if failed else ("review" if needs_review else "ready")
    completeness = "failed" if failed else ("unverified" if needs_review else "complete")

    return {"ok": True, "data": {
        "ok": not failed, "verdict": verdict, "completeness": completeness,
        "name": c.get("name"), "schema_version": ver, "stats": stats,
        "acceptance": {"general_tolerance": tol,
                       "tolerance_state": ("missing" if tol is None else ("unsourced" if str(tol_src or "").endswith("（没有依据）") else ("numeric" if isinstance(tol, (int, float)) else "symbol"))),
                       "tolerance_source": tol_src,
                       "tolerance_basis": chk.get("tol_basis") or tb.get("general_tolerance_basis"),
                       "rule": "容差必须来自图纸或用户；缺失即 unverified，不许用实测误差反推"},
        "downlink": {"views": v_down, "dims": resolved, "derived": derived, "features": f_down},
        "hold": hold, "blockers": blockers, "questions": questions,
        "base": base_info,
        # 人工确认（contract confirm.measures 第 6 段）只做回显与统计，不改 verdict；
        # 人签认数与机器读到的 drawing_explicit 必须分开，levels 是机器账、不被确认表改写。
        "confirm": _conf_info,
        "units": {"drawing": _un_raw, "direct_ok": _un_ok,
                  "note": "nxai 按 mm 建体，不做隐式换算"},
    }}


def t_validate(a):
    """只验不改：结构校验 → 试建 → 几何体检，全程不写 STATE。

    提交/交付前的预检口：spec 可以先丢进来验一遍，验不过就不污染当前模型。
    build=false 时只做 schema 校验（毫秒级），用来快速筛 AI 生成的半成品。
    """
    raw = a.get("spec")
    if raw is None:
        spec = _need_spec()
        source = "current"
    else:
        try:
            spec = _spec_arg({"spec": raw}, "spec")
        except SpecError as e:
            return {"ok": True, "data": {"source": "argument", "ok": False,
                                         "schema": {"ok": False, "code": e.code, "error": e.msg}}}
        except Exception as e:
            return {"ok": True, "data": {"source": "argument", "ok": False,
                                         "verdict": "schema", "completeness": "failed",
                                         "unverified": ["spec 连结构都没读进来"],
                                         "questions": ["spec 读不进来：%s" % repr(e)],
                                         "schema": {"ok": False, "code": "SCHEMA_INVALID",
                                                    "error": repr(e)}}}
        source = "argument"
    out = {"source": source, "features": len(spec.features),
           "ops": sorted({f.op for f in spec.features})}

    # 1) 结构校验：字段/类型/必填项，不建几何
    try:
        spec.validate()
        out["schema"] = {"ok": True}
    except SpecError as e:
        out["schema"] = {"ok": False, "code": e.code, "error": e.msg}
        out["ok"] = False
        out["verdict"] = "schema"
        out["completeness"] = "failed"
        out["unverified"] = ["schema 阶段就停了，几何未验"]
        out["questions"] = ["先修结构：%s" % (out["schema"].get("error") or "")]
        return {"ok": True, "data": out}
    except Exception as e:                     # validate 内部的意外
        out["schema"] = {"ok": False, "code": "SCHEMA_INVALID", "error": repr(e)}
        out["ok"] = False
        out["verdict"] = "schema"
        return {"ok": True, "data": out}

    # 0) 空 spec：没有特征就没有可交付的东西。它既不是 build 失败（没有失败的步），
    # 也不是 geometry 不过（没有几何），单独给 empty，别让上层把空图当"建错了"。
    if not spec.features:
        out["ok"] = False
        out["verdict"] = "empty"
        out["completeness"] = "failed"
        out["build"] = {"ok": False, "error": "spec has no features", "ms": 0.0,
                        "step_count": 0, "failed_step": None,
                        "volume": None, "bbox": None, "warnings": []}
        out["unverified"] = ["空 spec：没有特征，几何与尺寸都无从验"]
        out["questions"] = ["spec 里一个 feature 都没有：先把识图/尺寸结论落成特征再来验"]
        return {"ok": True, "data": out}

    if a.get("build") is False:
        out["ok"] = True
        out["verdict"] = "ready"
        out["completeness"] = "unverified"
        out["unverified"] = ["build=false：只验了结构，几何与尺寸都没验"]
        out["questions"] = ["需要几何结论就带 build 再跑一次（或省略 build）"]
        return {"ok": True, "data": out}

    # 2) 试建：独立 Engine（不吃也不写当前缓存），失败也不影响 STATE["result"]
    k = kernel()
    res = Engine(k).build(spec)
    failed = [t for t in res.trace if not t.ok]
    warns = [t.note for t in res.trace if "warn:" in (t.note or "")]
    out["build"] = {
        "ok": res.ok, "error": res.error, "ms": res.elapsed_ms,
        "step_count": len(res.trace),
        "failed_step": None if not failed else {"id": failed[0].id, "op": failed[0].op,
                                                "error": failed[0].error},
        "volume": None if res.index is None else round(res.index.volume, 4),
        "bbox": None if res.index is None else [round(x, 3) for x in res.index.bbox],
        "warnings": warns,
    }
    if res.checks:
        out["assertions"] = {"total": len(res.checks),
                             "failed": [c for c in res.checks if not c["pass"]]}

    # 3) 体检：有效性/自由边/非流形/体积符号/容差
    if res.body is not None:
        # 断言不过 ≠ 没建成：几何在就得体检，别把断言失败误判成 geometry
        h = dict(k.health(res.body))
        h["passed"] = bool(h.get("ok"))
        out["health"] = h
        out["ok"] = bool(h.get("passed"))
    else:
        out["ok"] = False
    # 三档判定：ready 可以交付；build 是几何没建出来（错误已带 failed_step）；
    # geometry 建出来了但体检不过（自由边/非流形/负体积/容差松）。
    if not out.get("build", {}).get("ok", False):
        out["verdict"] = "build"
    elif out["ok"]:
        out["verdict"] = "ready"
    else:
        out["verdict"] = "geometry"

    # 三态验收（对齐工程图验收铁规）：通过 / 未完成 / 不通过。
    # 断言不过 = 不通过；没进 assertions 的关键尺寸一律算"未验证"，
    # 且容差必须来自图纸或用户 —— 不许用实测误差反推来凑通过。
    _built = res.index is not None and not failed
    qs, untested = [], []
    if not _built:
        _fs = (out.get("build") or {}).get("failed_step") or {}
        qs.append("建不出几何：第 %s 步 %s 失败 —— %s"
                  % (_fs.get("id"), _fs.get("op"), _fs.get("error")))
    elif not out.get("ok"):
        _h = out.get("health") or {}
        _bad = [k2 for k2 in ("free_edges", "non_manifold", "negative_volume", "tolerance")
                if _h.get(k2)]
        qs.append("几何体检不过：%s —— 先修面再谈尺寸"
                  % (", ".join(_bad) if _bad else "详见 health"))
    _asr = out.get("assertions") or {}
    if _built and out.get("ok"):
        if not _asr:
            untested.append("no assertions: 关键尺寸/公差未声明")
            qs.append("请给出关键尺寸与容差（必须来自图纸或用户，不要用实测误差反推），"
                      "我按 assertions 逐项验")
        elif _asr.get("failed"):
            qs.append("%d 条断言不过：%s" % (len(_asr["failed"]),
                      "; ".join(str(c.get("name") or c.get("step") or c) for c in _asr["failed"][:3])))
    if not _built:
        out["verdict"] = "build"
    elif not out.get("ok"):
        out["verdict"] = "geometry"
    elif _asr.get("failed"):
        out["verdict"] = "assertion"
    elif untested:
        out["verdict"] = "ready"
    else:
        out["verdict"] = "ready"
    if out["verdict"] == "ready" and not untested:
        out["completeness"] = "complete"
    elif out["verdict"] == "ready":
        out["completeness"] = "unverified"
    else:
        out["completeness"] = "failed"
    out["unverified"] = untested
    out["questions"] = qs
    return {"ok": True, "data": out}


TOOLS = [
    ("cad.ping", "探活：内核名、支持的 op、是否已载入模型", {}, t_ping),
    ("cad.describe", "返回完整 schema/selector/ops 说明（AI 第一步必读）", {}, t_describe),
    ("cad.new", "新建空模型", {"name": "str", "units": "mm|inch", "features": "list?"}, t_new),
    ("cad.load", "从 JSON 载入特征图", {"path": "str"}, t_load),
    ("cad.save", "保存特征图", {"path": "str?"}, t_save),
    ("cad.spec", "查看当前特征图 JSON", {}, t_spec),
    ("cad.add_feature", "追加/插入一个特征", {"feature": "obj", "insert_at": "int?"}, t_add_feature),
    ("cad.update_feature", "替换一个特征的定义", {"id": "str", "op": "str?", "params": "obj?", "boolean": "obj?", "assertions": "list?"}, t_update_feature),
    ("cad.remove_feature", "删除一个特征", {"id": "str"}, t_remove_feature),
    ("cad.set_params", "批量改参数（参数化改型核心）", {"patch": "obj"}, t_set_params),
    ("cad.undo", "回退最后一个特征（进重做栈）", {}, t_undo),
    ("cad.redo", "重做最近一次 undo 回退的特征", {}, t_redo),
    ("cad.build", "重放特征图，返回 trace/checks/bbox/volume/拓扑计数", {}, t_build),
    ("cad.topology", "列出 face/edge 及其指纹与标签（选 selector 的依据）", {"kind": "face|edge|body", "limit": "int"}, t_topology),
    ("cad.measure", "体积/面积/包围盒/中心/面边数", {}, t_measure),
    ("cad.query", "几何查询：kind=measure|mass|inertia|mass_props|curvature|section|section_outline|section_series|silhouette|hidden_edges|distance|interference|angle|draft|faces", {"kind": {"type": "string", "required": True, "description": "查询种类", "enum": ["measure", "mass", "inertia", "curvature", "section", "section_outline", "section_series", "silhouette", "hidden_edges", "distance", "interference", "gap", "angle", "draft", "faces", "mass_props", "projection_area", "bbox_obb", "section_curve_area", "fit_transform"]}, "params": {"type": "object", "description": "各 kind 自己的参数，见 cad.describe"}}, t_query),
    ("cad.draft", "拔模角分析：按抽模方向算每个平面的开模角，列出倒扣面(undercut)与拔模不足(<min_deg)的面", {"direction": {"type": "string", "description": "抽模方向 x|y|z，默认 z"}, "min_deg": {"type": "number", "description": "最小允许拔模角，默认 1.0"}, "include_ok": {"type": "boolean", "description": "true 时连合格面一起返回"}}, t_draft),
    ("cad.faces", "面族统计：平面/柱面/锥面/球面/环面/自由面各多少个、面积占比、最大最小面（一眼看懂零件构成）", {}, t_faces),
    ("cad.section_series", "沿方向连切多刀，返回截面面积曲线：找最窄截面、看壁厚趋势、判断打印朝向", {"normal": {"type": "string", "description": "切面法向 x|y|z，默认 z"}, "origin": {"type": "array", "items": {"type": "number"}, "description": "刀路原点 [x,y,z]，默认 [0,0,0]"}, "steps": {"type": "integer", "description": "切几刀 1..200，默认 20"}, "start": {"type": "number", "description": "起点偏移（沿法向），默认 -50"}, "end": {"type": "number", "description": "终点偏移，默认 50"}, "thickness": {"type": "number", "description": "截面厚度，默认 0.02"}}, t_section_series),
    ("cad.import_geometry", "导入 STEP/IGES/BREP 作为特征并重建（外部模型入口）", {"path": "str", "unit_scale": "float?", "heal": "bool?"}, t_import_geometry),
    ("cad.check", "几何体检：有效性/自由边/非流形边/实体数/体积符号/容差", {}, t_check),
    ("cad.batch", "一次追加多个特征再统一重建，返回逐步 trace（比逐个 add_feature 快）", {"features": "list", "build": "bool?"}, t_batch),
    ("cad.solve_sketch", "只解 2D 约束草图（不建体）：points+constraints -> 坐标与残差，用来先试算", {"points": "list", "constraints": "list"}, t_solve_sketch),
    ("cad.mass", "质量属性：体积/表面积/质心/惯性张量/主轴惯量（要质量需自己乘密度）", {}, t_mass),
    ("cad.trace", "上一次重建的分步耗时：哪步最贵、命中几成缓存、哪步被跳过（调参看它）", {}, t_trace),
    ("cad.diff", "两版特征图对比：体积/包围盒/面边数变化 + 哪些特征的哪些参数变了（调参回归）", {"a": {"type": "object", "description": "基线 spec（对象/JSON 文本/文件路径）；省略=当前 spec"}, "b": {"type": "object", "description": "对比 spec；省略=当前 spec"}}, t_diff),
    ("cad.validate", "只验不改：结构校验+试建+几何体检，返回 verdict=schema|empty|build|geometry|ready（schema 结构不过 / empty 无特征 / build 几何没建出来 / geometry 建了但体检不过 / ready 可交付）与失败步骤（提交前预检）", {"spec": {"type": "object", "description": "要验的特征图（对象/JSON 文本/文件路径）；省略=当前 spec"}, "build": {"type": "boolean", "description": "false 只做结构校验，不建几何"}}, t_validate),
    ("cad.feature_diff", "两版模型的差异清单（人话）：多了/少了孔、壁厚变化、面面积变化、整体位移；hole_probe=auto 按预算决定是否验通盲", {"a": {"type": "object", "description": "A 侧 spec（对象/JSON 文本/文件路径）"}, "b": {"type": "object", "description": "B 侧 spec"}, "tol": {"type": "number", "description": "配对容差，默认 1e-3"}, "max_items": {"type": "integer", "description": "最多返回几条，默认 20"}, "use_hole_table": {"type": "boolean", "description": "false 跳过孔对齐，降级到面/壁厚/bbox"}, "hole_probe": {"type": "string", "description": "auto（默认，按 6s 预算）/ true（一定验通盲，真实件可达 50s）/ false"}}, t_feature_diff),
    ("cad.signature", "几何指纹：同一件的 key/key_invariant，用来给 compare 做缓存键、判断是不是同一件被搬走了", {"spec": {"type": "object", "description": "特征图（对象/JSON 文本/文件路径）；省略=当前 spec"}, "digits": {"type": "integer", "description": "有效数字位，默认 6；>=9 会把建模噪声当不同件"}}, t_signature),
    ("cad.intake", "识图契约入口（只读）：吃 drawing_contract → 三态验收（ready/review/failed）、可下传子集、待确认问题；不解尺寸、不建几何", {"contract": {"type": "object", "description": "drawing_contract（对象 / JSON 文本 / 文件路径）"}}, t_intake),
    ("cad.compare", "两份 spec 各建一次再逐项对账（体积/包围盒/质心/面边/双向距离/对称差体积），不写 STATE", {"a": {"type": "object", "description": "A 侧 spec（对象/JSON 文本/文件路径）"}, "b": {"type": "object", "description": "B 侧 spec"}, "fast": {"type": "boolean", "description": "true 走快速档：只做体积/对称差/bbox/计数，不做采样距离；identical 恒为 null，match 还要求位置一致"}, "samples": {"type": "integer", "description": "采样点数，默认 2000"}, "tol": {"type": "number", "description": "面配对/距离容差，默认 1e-3"}}, t_compare),
    ("cad.spec_from_contract", "把识图契约里能下传的部分拼成 ModelSpec 骨架（不猜尺寸，缺的进 questions）；图纸只给倒圆/倒角而基体要人工给时，用 base 塞一个基体（不进契约）", {"contract": {"type": "object", "description": "drawing_contract（对象/JSON 文本/路径）"}, "base": {"type": "object", "description": "可选：人工基体 {type:'box'|'cylinder', size:[l,w,h]|{length,width,height}|{diameter,height}, position:[x,y,z]}；给了就排在特征最前，blend 才有实体可挂"}, "build": {"type": "boolean", "description": "true 顺手跑一次 cad.validate"}}, t_spec_from_contract),
 ("cad.export_svg", "把当前实体导出 SVG：view=silhouette 工程视图 / section 剖切轮廓，内侧环自动成洞", {"view": {"type": "string", "description": "silhouette（默认，工程视图）| section（剖切轮廓）"}, "params": {"type": "object", "description": "silhouette: {direction:x|y|z|iso|[x,y,z]}；section: {point,normal}"}, "path": {"type": "string", "description": "输出 .svg 路径；省略则只返回 svg 文本"}, "hidden": {"type": "boolean", "description": "true 时输出可见线（实线）+ 隐藏线（虚线）双层 SVG"}, "scale": {"type": "number", "description": "缩放，默认 1.0"}, "tolerance": {"type": "number", "description": "曲线离散容差，默认 0.01"}, "max_points": {"type": "integer", "description": "每条环最多点数"}}, t_export_svg),
    ("cad.verify", "跑断言，返回逐条通过情况", {"assertions": "list?"}, t_verify),
    ("cad.export", "导出 STEP/STL 并回读校验", {"format": "step|stl", "path": "str"}, t_export),
]


def _schema_of(tool):
    _, _, argmap, _ = tool
    if not argmap:
        return {"type": "object", "properties": {}, "required": []}
    props, req = {}, []
    for k, spec in argmap.items():
        # 两种写法都收：简写 "float?"（老写法）与 {"type":..,"description":..}（新写法）。
        if isinstance(spec, dict):
            spec = dict(spec)
            mandatory = bool(spec.pop("required", False))
            props[k] = spec
            if mandatory:
                req.append(k)
            continue
        optional = isinstance(spec, str) and spec.endswith("?")
        base = (spec[:-1] if optional else spec).strip()
        t, extra = "string", {}
        if base in ("int", "integer"):
            t = "integer"
        elif base in ("float", "number", "num"):
            t = "number"
        elif base in ("bool", "boolean"):
            t = "boolean"
        elif base.startswith("list"):
            t = "array"
        elif base.startswith("obj"):
            t = "object"
        elif base in ("face", "edge", "body"):
            t, extra = "string", {"enum": ["face", "edge", "body"]}
        elif "|" in base and " " not in base:
            t, extra = "string", {"enum": base.split("|")}
        props[k] = {"type": t, **extra}
        if not optional:
            req.append(k)
    return {"type": "object", "properties": props, "required": req}


def list_tools():
    return [{"name": n, "description": d, "inputSchema": _schema_of((n, d, am, fn))}
            for (n, d, am, fn) in TOOLS]


def call_tool(name, args):
    for (n, _d, _am, fn) in TOOLS:
        if n == name:
            try:
                return fn(args or {})
            except SpecError as e:
                return {"ok": False, "error": {"code": e.code, "message": e.msg, **e.extra}}
            except Exception as e:
                return {"ok": False, "error": {"code": "INTERNAL", "message": repr(e),
                                               "trace": traceback.format_exc(limit=4)}}
    return {"ok": False, "error": {"code": "PARAM_INVALID", "message": f"unknown tool {name}"}}


# ---------------------------------------------------------------- jsonrpc loop
def _ensure_utf8_stdio():
    """Windows 上 stdout 默认按 GBK 编码，中文描述会变乱码甚至抛 UnicodeEncodeError。
    MCP 通道必须是 UTF-8，进来先改掉。"""
    for stream in (sys.stdout, sys.stdin):
        try:
            stream.reconfigure(encoding="utf-8")
        except Exception:
            pass


def _send(obj):
    sys.stdout.write(json.dumps(obj, ensure_ascii=False) + "\n")
    sys.stdout.flush()


def _err(id_, code, msg):
    _send({"jsonrpc": "2.0", "id": id_, "error": {"code": code, "message": msg}})


def main():
    _ensure_utf8_stdio()
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except Exception:
            continue
        mid = req.get("id")
        method = req.get("method")
        params = req.get("params") or {}
        try:
            if method == "initialize":
                _send({"jsonrpc": "2.0", "id": mid, "result": {
                    "protocolVersion": params.get("protocolVersion", "2024-11-05"),
                    "capabilities": {"tools": {"listChanged": False}},
                    "serverInfo": {"name": "nxai", "version": __version__}}})
            elif method == "notifications/initialized":
                continue
            elif method == "tools/list":
                _send({"jsonrpc": "2.0", "id": mid, "result": {"tools": list_tools()}})
            elif method == "tools/call":
                name = params.get("name")
                args = params.get("arguments") or {}
                res = call_tool(name, args)
                _send({"jsonrpc": "2.0", "id": mid, "result": {
                    "content": [{"type": "text", "text": json.dumps(res, ensure_ascii=False)}],
                    "isError": not res.get("ok", False)}})
            elif method == "ping":
                _send({"jsonrpc": "2.0", "id": mid, "result": {}})
            else:
                _err(mid, -32601, f"method not found: {method}")
        except Exception as e:
            _err(mid, -32603, repr(e))


if __name__ == "__main__":
    main()
