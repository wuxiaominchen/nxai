"""window.py -- 主窗口：特征树 / 三维视口 / 参数面板 / AI 面板 / 日志。

一个窗口里同时提供三种入口，走的是同一个 doc + engine：
1. 鼠标点选、改参数；
2. AI 面板用自然语言生成 spec；
3. 本地 HTTP 控制面（api_server）被外部 AI 直接调用。
"""

from __future__ import annotations

import json
import os
import time
import traceback
from pathlib import Path

from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtGui import QAction, QFontDatabase, QKeySequence
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSplitter,
    QTabWidget,
    QToolBar,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..engine import Engine
from ..kernel.occt import OCCTKernel
from ..schema import ModelSpec
from .ai_client import AIClient
from .api_server import ApiServer
from .mesh import tessellate
from .viewport import Viewport

# 「保存 / 另存为」里可选的格式：(显示名, 内部 fmt, 后缀列表, 默认后缀)
# 顺序就是「保存类型」下拉的顺序，第一项为默认。特征图之外的都是几何导出，
# 要求已经有构建成功的模型。
SAVE_FILTERS = [
    ("nxai 特征图", "json", ["json"], "json"),
    ("STEP 模型 (*.step *.stp)", "step", ["step", "stp"], "step"),
    ("STL 网格 (*.stl)", "stl", ["stl"], "stl"),
    ("BREP 模型 (*.brep)", "brep", ["brep"], "brep"),
    ("IGES 模型 (*.igs *.iges)", "iges", ["igs", "iges"], "iges"),
]


def _save_filter_string():
    return ";;".join(
        "%s (%s)" % (label.split(" (")[0], " ".join("*." + e for e in exts))
        for label, _fmt, exts, _def in SAVE_FILTERS)


def _fmt_from_path(path, fallback="json"):
    ext = Path(path).suffix.lower().lstrip(".")
    for _label, fmt, exts, _def in SAVE_FILTERS:
        if ext in exts:
            return fmt, ext
    return fallback, fallback


def _fmt_from_filter(text, fallback="json"):
    """把用户在下拉里选中的 filter 文案映射回 fmt。"""
    t = (text or "").lower()
    for _label, fmt, exts, _def in SAVE_FILTERS:
        if any("*." + e in t for e in exts):
            return fmt
    return fallback


CFG_DIR = Path(os.path.expanduser("~")) / ".nxai"
CFG_FILE = CFG_DIR / "config.json"
DEFAULT_CFG = {
    "base_url": "https://api.deepseek.com",
    "api_key": "",
    "model": "deepseek-chat",
    "port": 8765,
    "serve_http": False,         # 当前网络状态（运行时写回，仅作记录）
    "auto_serve": False,         # 启动时是否自动开 HTTP；默认 False = 每次打开都不占端口
}

OPS = [
    ("primitive", "基本体"),
    ("torus", "圆环"),
    ("tube", "空心管"),
    ("prism", "正多边形柱"),
    ("gear", "齿轮"),
    ("helix", "螺旋弹簧"),
    ("rib", "筋板"),
    ("slot", "腰形槽"),
    ("oring", "O 形圈槽"),
    ("thread", "螺纹"),
    ("sketch", "约束草图"),
    ("extrude", "拉伸"),
    ("revolve", "旋转"),
    ("sweep", "沿路径扫掠"),
    ("pipe", "管道"),
    ("loft", "放样"),
    ("hole", "孔"),
    ("taphole", "螺纹孔"),
    ("centerhole", "中心孔"),
    ("boss", "凸台"),
    ("pocket", "沉台"),
    ("fillet", "边倒圆"),
    ("chamfer", "倒斜角"),
    ("shell", "抽壳"),
    ("draft", "拔模"),
    ("offset", "偏置"),
    ("split", "分割"),
    ("transform", "变换"),
    ("pattern", "阵列"),
    ("pattern_curve", "沿曲线阵列"),
    ("pad", "矩形凸台"),
    ("dimple", "球底凹坑"),
    ("thicken", "片体加厚"),
    ("sew", "缝合"),
    ("hex_nut", "六角螺母"),
    ("keyway", "键槽"),
    ("shaft", "阶梯轴"),
    ("bolt", "六角螺栓"),
    ("groove", "环槽"),
    ("socket", "内六角沉孔"),
    ("plate_holes", "孔阵板"),
    ("pulley_v", "V 带轮"),
    ("tee_slot", "T 型槽"),
    ("dovetail", "燕尾槽"),
    ("flats", "扳手扁位"),
    ("arc_slot", "弧形槽"),
    ("knurl", "滚花"),
    ("rack", "齿条"),
    ("bushing", "法兰衬套"),
    ("worm", "蜗杆"),
    ("spline_shaft", "花键轴"),
    ("ratchet", "棘轮"),
    ("sprocket", "链轮"),
    ("cooling_fin", "散热片"),
    ("gusset", "角撑"),
    ("honeycomb", "蜂窝孔板"),
    ("timing_pulley", "同步带轮"),
    ("bend_plate", "折弯板"),
    ("rib_net", "网格筋"),
    ("dome", "球冠"),
    ("internal_gear", "内齿圈"),
    ("spline_hub", "内花键孔"),
    ("louver", "百叶窗"),
    ("pocket_array", "腔阵列"),
    ("tube_bend", "弯管"),
    ("knurl_diamond", "网纹滚花"),
    ("undercut", "退刀槽"),
    ("gear_helical", "斜齿轮"),
    ("circlip_groove", "卡簧槽"),
    ("defeature", "删除面"),
    ("sheet", "平面片体"),
    ("ruled_surface", "直纹曲面"),
    ("loft_surface", "通过曲线组"),
    ("n_side_patch", "N 边曲面"),
    ("bridge_surface", "桥接曲面"),
    ("revolve_surface", "旋转曲面"),
    ("sweep_surface", "扫掠曲面"),
    ("offset_surface", "曲面偏置"),
    ("trim_surface", "曲面修剪"),
    ("move_face", "移动面"),
    ("delete_face", "删面替换"),
    ("curve_offset", "偏置曲线"),
    ("curve_bridge", "桥接曲线"),
    ("curve_spline", "样条曲线"),
    ("curve_trim", "修剪曲线"),
    ("curve_split", "分割曲线"),
    ("curve_isect", "相交曲线"),
    ("curve_project", "投影曲线"),
    ("jog", "错位折弯"),
    ("mesh_import", "导入网格"),
    ("text_solid", "凸字"),
    ("text_engrave", "刻字"),
    ("poly_pocket", "多边形槽"),
    ("boolean", "布尔"),
    ("import", "导入模型"),
]

TEMPLATES = {
    "primitive": {"op": "primitive", "params": {"type": "box", "origin": [0, 0, 0],
                  "dims": {"length": 60, "width": 40, "height": 12}}},
    "sketch": {"op": "sketch", "params": {
        "points": [[0, 0], [60, 0], [60, -40], [0, -40]],
        "constraints": [{"c": "fix", "p": 0},
                        {"c": "horizontal", "p": [0, 1]}, {"c": "distance", "p": [0, 1], "v": 60},
                        {"c": "vertical", "p": [1, 2]}, {"c": "distance", "p": [1, 2], "v": 40},
                        {"c": "horizontal", "p": [2, 3]}, {"c": "vertical", "p": [3, 0]}],
        "arcs": [{"from": 1, "to": 2, "center": [60, -20]}],
        "plane": "XY", "height": 8}},
    "extrude": {"op": "extrude", "params": {"profile": [[0, 0], [40, 0], [40, 30], [0, 30]],
                "plane": "XY", "distance": 10}},
    "revolve": {"op": "revolve", "params": {"profile": [[0, 0], [20, 0], [20, 10], [0, 10]],
                "plane": "XZ", "axis_point": [0, 0, 0], "axis_dir": [0, 0, 1], "angle_deg": 360}},
    "hole": {"op": "hole", "params": {"position": "center", "diameter": 12, "depth": "through"}},
    "pocket": {"op": "pocket", "params": {"position": "center", "diameter": 20, "depth": 6, "type": "simple"}},
    "taphole": {"op": "taphole", "params": {"position": "center", "diameter": 8, "pitch": 1.25,
                 "depth": 12, "through": False}},
    "centerhole": {"op": "centerhole", "params": {"position": "center", "diameter": 4, "angle_deg": 118,
                    "depth": 8, "chamfer_d": 6}},
    "boss": {"op": "boss", "params": {"position": "center", "diameter": 16, "height": 12,
             "shape": "round", "draft_deg": 0, "top_fillet": 2}},
    "gear": {"op": "gear", "params": {"center": [0, 0, 0], "teeth": 20, "module": 2, "thickness": 10,
             "pressure_angle_deg": 20, "bore": 8}},
    "helix": {"op": "helix", "params": {"center": [0, 0, 0], "radius": 10, "pitch": 5, "turns": 4,
              "wire_diameter": 2, "handed": "right"}},
    "rib": {"op": "rib", "params": {"p0": [-20, 0, 0], "p1": [20, 0, 0], "height": 15, "thickness": 3}},
    "slot": {"op": "slot", "params": {"position": "center", "length": 24, "width": 8, "depth": 5,
             "direction": [1, 0, 0]}},
    "oring": {"op": "oring", "params": {"position": "center", "main_radius": 14,
              "width": 3.5, "depth": 2}},
    "thread": {"op": "thread", "params": {"position": "center", "diameter": 10, "pitch": 1.5,
               "length": 20, "depth": 0.9, "type": "external", "handed": "right"}},
    "import": {"op": "import", "params": {"path": ""}},
    "sheet": {"op": "sheet", "params": {"points": [[0, 0, 0], [100, 0, 0], [100, 60, 0], [0, 60, 0]], "closed": True}},
    "ruled_surface": {"op": "ruled_surface", "params": {"curve_a": [[0, 0, 0], [50, 0, 0], [100, 0, 0]], "curve_b": [[0, 40, 20], [50, 40, 20], [100, 40, 20]]}},
    "loft_surface": {"op": "loft_surface", "params": {"curves": [[[40, 0, 0], [20, 34.6, 0], [-20, 34.6, 0], [-40, 0, 0], [-20, -34.6, 0], [20, -34.6, 0]], [[30, 0, 30], [15, 26, 30], [-15, 26, 30], [-30, 0, 30], [-15, -26, 30], [15, -26, 30]]], "ruled": False}},
    "n_side_patch": {"op": "n_side_patch", "params": {"boundary": [[0, 0, 0], [40, 0, 0], [40, 40, 0], [0, 40, 0]], "closed": True}},
    "bridge_surface": {"op": "bridge_surface", "params": {"curve_a": [[0, 0, 0], [50, 0, 0], [100, 0, 0]], "curve_b": [[0, 0, 60], [50, 20, 60], [100, 0, 60]], "steps": 6}},
    "revolve_surface": {"op": "revolve_surface", "params": {"profile": [[0.001, 0], [30, 0], [30, 20], [0.001, 20]], "plane": "XZ", "axis_point": [0, 0, 0], "axis_dir": [0, 0, 1], "angle_deg": 360}},
    "sweep_surface": {"op": "sweep_surface", "params": {"profile": [[10, 0], [7.07, 7.07], [0, 10], [-7.07, 7.07], [-10, 0], [-7.07, -7.07], [0, -10], [7.07, -7.07]], "path": [[0, 0, 0], [60, 0, 0], [60, 0, 60]], "corner_radius": 20, "corner_segments": 8}},
    "offset_surface": {"op": "offset_surface", "params": {"distance": 5}},
    "trim_surface": {"op": "trim_surface", "params": {"plane": {"point": [50, 30, 0], "normal": [1, 0, 0]}, "keep": "+"}},
    "move_face": {"op": "move_face", "params": {"faces": {"kind": "face", "where": {"tag": "top"}}, "distance": 4}},
    "delete_face": {"op": "delete_face", "params": {"faces": {"kind": "face", "where": {"radius": [4.9, 5.1]}}}},
    "curve_offset": {"op": "curve_offset", "params": {"points": [[0, 0, 0], [50, 0, 0], [100, 30, 0]], "plane": "XY", "distance": 5}},
    "curve_bridge": {"op": "curve_bridge", "params": {"curve_a": [[0, 0, 0], [40, 0, 0]], "curve_b": [[80, 40, 0], [120, 40, 0]], "samples": 12}},
    "curve_spline": {"op": "curve_spline", "params": {"points": [[0, 0, 0], [30, 20, 0], [60, -10, 0], [90, 10, 0]], "closed": False}},
    "curve_trim": {"op": "curve_trim", "params": {"points": [[0, 0, 0], [50, 0, 0], [100, 30, 0]], "plane": {"point": [50, 0, 0], "normal": [1, 0, 0]}, "keep": "+"}},
    "curve_split": {"op": "curve_split", "params": {"points": [[0, 0, 0], [50, 0, 0], [100, 30, 0], [150, 0, 0]], "at": 1}},
    "curve_isect": {"op": "curve_isect", "params": {"a": {"kind": "face", "where": {"tag": "top"}}, "b": {"kind": "face", "where": {"tag": "right"}}}},
    "curve_project": {"op": "curve_project", "params": {"points": [[0, 0, 0], [40, 20, 0], [80, -20, 0]], "direction": [0, 0, 1]}},
    "jog": {"op": "jog", "params": {"origin": [0, 0, 0], "length": 120, "width": 60, "thickness": 2, "step_height": 8, "step_at": 0.5, "direction": "x+"}},
    "mesh_import": {"op": "mesh_import", "params": {"path": "", "unit_scale": 1.0}},
    "text_solid": {"op": "text_solid", "params": {"text": "NXAI", "position": "center", "height": 10, "depth": 1.5, "font_index": 0, "char_spacing": 0, "angle_deg": 0, "align": "center"}},
    "text_engrave": {"op": "text_engrave", "params": {"text": "NXAI", "position": "center", "height": 8, "depth": 1.0, "font_index": 0, "char_spacing": 0, "angle_deg": 0, "align": "center"}},
    "poly_pocket": {"op": "poly_pocket", "params": {"position": "center", "sides": 6, "across_flats": 10, "depth": 3, "rotation_deg": 30}},
    "fillet": {"op": "fillet", "params": {"edges": {"kind": "edge", "where": {"tag": "vertical"}, "pick": "all"},
               "radius": 6}},
    "chamfer": {"op": "chamfer", "params": {"edges": {"kind": "edge", "where": {"tag": "top"}, "pick": "all"},
                 "distance": 2}},
    "shell": {"op": "shell", "params": {"faces": {"kind": "face", "where": {"tag": "top"}, "pick": "all"},
               "thickness": 3}},
    "pattern": {"op": "pattern", "params": {"kind": "linear", "params": {"count": 4, "pitch": 12, "axis_dir": [1, 0, 0]},
                 "target": "feature"}},
    "pattern_curve": {"op": "pattern_curve", "params": {
        "path": [[0, 0, 0], [20, 10, 0], [40, 0, 0]], "count": 3, "target": "feature"}},
    "pad": {"op": "pad", "params": {"position": "center", "length": 20, "width": 14,
            "height": 6, "corner_radius": 2}},
    "dimple": {"op": "dimple", "params": {"position": "center", "diameter": 12,
               "depth": 2, "type": "sphere"}},
    "thicken": {"op": "thicken", "params": {"offset": 2.0}},
    "hex_nut": {"op": "hex_nut", "params": {"position": [0, 0, 0], "across_flats": 17,
                "height": 8, "chamfer": 1, "bore": 10}},
    "keyway": {"op": "keyway", "params": {"position": "center", "width": 6, "depth": 3,
               "length": 30, "angle_deg": 0}},
    "shaft": {"op": "shaft", "params": {"center": [0, 0, 0], "segments": [
        {"diameter": 20, "length": 30}, {"diameter": 30, "length": 20}, {"diameter": 12, "length": 25}],
        "fillet": 0}},
    "bolt": {"op": "bolt", "params": {"center": [0, 0, 0], "shaft_diameter": 8, "shaft_length": 30,
             "head_across_flats": 13, "head_height": 5.5, "chamfer": 0.5}},
    "groove": {"op": "groove", "params": {"position": "center", "width": 3, "depth": 1.5}},
    "plate_holes": {"op": "plate_holes", "params": {"corner": [-40, -30, 0], "length": 80, "width": 60,
                    "height": 10, "rows": 2, "cols": 3, "diameter": 8, "margin": 12}},
    "pulley_v": {"op": "pulley_v", "params": {"center": [0, 0, 0], "outer_diameter": 70, "width": 36,
                 "bore": 18, "grooves": 3, "groove_pitch": 11, "groove_depth": 7, "angle_deg": 38}},
    "tee_slot": {"op": "tee_slot", "params": {"position": "center", "top_width": 12, "depth": 6,
                 "bottom_width": 20, "bottom_depth": 10, "length": 70, "direction": [1, 0]}},
    "dovetail": {"op": "dovetail", "params": {"position": "center", "top_width": 12, "bottom_width": 18,
                 "depth": 8, "length": 70, "direction": [1, 0]}},
    "flats": {"op": "flats", "params": {"position": "center", "diameter": 16,
              "across_flats": 13, "length": 12, "angle_deg": 0}},
    "arc_slot": {"op": "arc_slot", "params": {"position": "center", "radius": 18, "width": 8,
                  "depth": 5, "start_deg": 0, "end_deg": 120, "segments": 24}},
    "knurl": {"op": "knurl", "params": {"position": "center", "diameter": 20,
              "length": 16, "pitch": 2, "depth": 0.3, "angle_deg": 0}},
    "rack": {"op": "rack", "params": {"origin": [0, -10, 0], "length": 100, "width": 20,
             "height": 8, "module": 2, "teeth": 15, "pressure_angle_deg": 20}},
    "bushing": {"op": "bushing", "params": {"center": [0, 0, 0], "outer_diameter": 30,
                "inner_diameter": 20, "length": 40, "flange_diameter": 42, "flange_thickness": 6}},
    "worm": {"op": "worm", "params": {"center": [0, 0, 0], "diameter": 24, "length": 50,
             "module": 1.5, "starts": 1, "handed": "right"}},
    "spline_shaft": {"op": "spline_shaft", "params": {"center": [0, 0, 0], "major_diameter": 24,
                     "minor_diameter": 19, "length": 45, "splines": 6}},
    "ratchet": {"op": "ratchet", "params": {"center": [0, 0, 0], "outer_diameter": 56,
                "thickness": 8, "teeth": 12, "tooth_depth": 6, "bore": 10, "handed": "right"}},
    "sprocket": {"op": "sprocket", "params": {"center": [0, 0, 0], "pitch": 12.7, "teeth": 15,
                 "roller_diameter": 8.5, "thickness": 6, "bore": 12}},
    "cooling_fin": {"op": "cooling_fin", "params": {"corner": [0, 0, 0], "length": 80, "width": 70,
                    "base_height": 6, "fin_height": 22, "fin_thickness": 2.5, "fin_pitch": 9}},
    "gusset": {"op": "gusset", "params": {"origin": [0, 0, 0], "leg_x": 30, "leg_z": 26, "thickness": 6}},
    "louver": {"op": "louver", "params": {"corner": [0, 0, 0], "length": 120, "width": 80, "height": 20,
               "frame": 5, "blades": 6, "blade_thickness": 1.5, "angle_deg": 30}},
    "pocket_array": {"op": "pocket_array", "params": {"position": "center", "length": 16, "width": 12,
                     "depth": 6, "rows": 2, "cols": 3, "gap_x": 6, "gap_y": 6, "type": "rect", "diameter": 10}},
    "gear_helical": {"op": "gear_helical", "params": {"center": [0, 0, 0], "teeth": 20, "module": 2,
                      "thickness": 12, "pressure_angle_deg": 20, "bore": 10, "helix_angle_deg": 20,
                      "layers": 8, "handed": "right"}},
    "circlip_groove": {"op": "circlip_groove", "params": {"position": "center", "diameter": 40,
                       "width": 1.5, "depth": 1.5}},
    "tube_bend": {"op": "tube_bend", "params": {"path": [[0, 0, 0], [80, 0, 0], [80, 0, 80]],
                  "outer_diameter": 24, "thickness": 2.5, "corner_radius": 30}},
    "knurl_diamond": {"op": "knurl_diamond", "params": {"position": "center", "diameter": 24,
                      "length": 14, "pitch": 3, "depth": 0.35, "angle_deg": 30}},
    "undercut": {"op": "undercut", "params": {"position": "center", "diameter": 24,
                 "width": 3, "depth": 1.5, "angle_deg": 45}},
    "honeycomb": {"op": "honeycomb", "params": {"corner": [0, 0, 0], "length": 70, "width": 60,
                  "height": 12, "cell_size": 9, "wall": 1.2}},
    "timing_pulley": {"op": "timing_pulley", "params": {"center": [0, 0, 0], "pitch": 8, "teeth": 22,
                      "belt_width": 14, "groove_depth": 3, "tooth_ratio": 0.5, "bore": 10}},
    "bend_plate": {"op": "bend_plate", "params": {"origin": [0, 0, 0], "length": 80, "width": 60,
                   "thickness": 3, "bend_height": 28, "bend_at": "x-"}},
    "rib_net": {"op": "rib_net", "params": {"origin": [0, 0, 0], "length": 90, "width": 60,
                "plate_thickness": 3, "rib_height": 16, "rib_thickness": 3, "pitch": 22}},
    "dome": {"op": "dome", "params": {"center": [0, 0, 0], "diameter": 50, "height": 14}},
    "internal_gear": {"op": "internal_gear", "params": {"position": "center", "teeth": 18,
                      "module": 2.0, "depth": 12, "pressure_angle_deg": 20}},
    "spline_hub": {"op": "spline_hub", "params": {"position": "center", "major_diameter": 24,
                   "minor_diameter": 19, "depth": 20, "splines": 6}},
    "socket": {"op": "socket", "params": {"position": "center", "diameter": 6,
               "depth": 4, "head_diameter": 12, "head_depth": 3}},
    "defeature": {"op": "defeature", "params": {"faces": {"kind": "face", "where": {"tag": "top"},
                  "pick": "all"}}},
    "sew": {"op": "sew", "params": {"tolerance": 0.01, "make_solid": True}},
    "boolean": {"op": "boolean", "params": {"op": "unite"}},
    "torus": {"op": "torus", "params": {"center": [0, 0, 0], "main_radius": 30,
              "tube_radius": 8, "axis": [0, 0, 1]}},
    "tube": {"op": "tube", "params": {"origin": [0, 0, 0], "outer_diameter": 40,
             "inner_diameter": 30, "height": 20}},
    "prism": {"op": "prism", "params": {"origin": [0, 0, 0], "sides": 6, "radius": 20,
              "height": 15, "angle_offset_deg": 0}},
    "sweep": {"op": "sweep", "params": {"profile": [[-3, -3], [3, -3], [3, 3], [-3, 3]],
              "path": [[0, 0, 0], [40, 0, 0], [40, 40, 0], [40, 40, 40]], "corner_radius": 12}},
    "pipe": {"op": "pipe", "params": {"diameter": 12, "segments": 16,
             "path": [[0, 0, 0], [40, 0, 0], [40, 40, 0], [40, 40, 40]], "corner_radius": 12}},
    "loft": {"op": "loft", "params": {"ruled": False, "sections": [
        {"profile": [[-20, -20], [20, -20], [20, 20], [-20, 20]], "plane": "XY", "offset": [0, 0, 0]},
        {"profile": [[-10, -10], [10, -10], [10, 10], [-10, 10]], "plane": "XY", "offset": [0, 0, 30]}]}},
    "draft": {"op": "draft", "params": {"faces": {"kind": "face", "where": {"surface": "plane"},
              "pick": "nearest", "near": [20, 10, 15]}, "angle_deg": 6,
              "direction": [0, 0, 1], "neutral_point": [0, 0, 0]}},
    "offset": {"op": "offset", "params": {"distance": -2}},
    "split": {"op": "split", "params": {"plane": {"point": [0, 0, 0], "normal": [1, 0, 0]},
              "keep": "both"}},
    "transform": {"op": "transform", "params": {"translate": [0, 0, 10],
                  "rotate": {"axis_point": [0, 0, 0], "axis_dir": [0, 0, 1], "angle_deg": 45}}},
}


def blank_spec(name="part"):
    return {"schema": "nxai/1", "name": name, "units": "mm", "features": []}


def load_cfg():
    cfg = dict(DEFAULT_CFG)
    try:
        if CFG_FILE.exists():
            cfg.update(json.loads(CFG_FILE.read_text(encoding="utf-8")))
    except Exception:
        pass
    return cfg


def save_cfg(cfg):
    try:
        CFG_DIR.mkdir(parents=True, exist_ok=True)
        CFG_FILE.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    except Exception:
        pass


class _AIWorker(QThread):
    done = Signal(object, str)

    def __init__(self, client, prompt, spec, parent=None):
        super().__init__(parent)
        self.client = client
        self.prompt = prompt
        self.spec = spec

    def run(self):
        try:
            self.done.emit(self.client.spec_from_prompt(self.prompt, self.spec), "")
        except Exception as e:
            self.done.emit(None, "%s: %s" % (type(e).__name__, e))


class SettingsDialog(QDialog):
    def __init__(self, cfg, parent=None):
        super().__init__(parent)
        self.setWindowTitle("AI 设置")
        self.setMinimumWidth(520)
        form = QFormLayout()
        self.ed_base = QLineEdit(cfg.get("base_url", ""))
        self.ed_base.setPlaceholderText("https://api.deepseek.com  或  https://api.openai.com/v1")
        self.ed_key = QLineEdit(cfg.get("api_key", ""))
        self.ed_key.setEchoMode(QLineEdit.Password)
        self.ed_key.setPlaceholderText("sk-...")
        self.ed_model = QLineEdit(cfg.get("model", ""))
        self.ed_model.setPlaceholderText("deepseek-chat / gpt-4o / claude-...")
        form.addRow("Base URL", self.ed_base)
        form.addRow("API Key", self.ed_key)
        form.addRow("模型名", self.ed_model)
        hint = QLabel("任何 OpenAI 兼容端点都能用。只填 base（不要带 /chat/completions 也行）。")
        hint.setWordWrap(True)
        hint.setStyleSheet("color:#888")
        box = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        box.accepted.connect(self.accept)
        box.rejected.connect(self.reject)
        lay = QVBoxLayout(self)
        lay.addLayout(form)
        lay.addWidget(hint)
        lay.addWidget(box)

    def values(self):
        return {
            "base_url": self.ed_base.text().strip(),
            "api_key": self.ed_key.text().strip(),
            "model": self.ed_model.text().strip(),
        }


class MainWindow(QMainWindow):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("nxai Studio - AI 原生 CAD")
        self.resize(1520, 950)

        self.kernel = OCCTKernel()
        self.engine = Engine(self.kernel)
        self.cfg = load_cfg()
        self.ai = AIClient(self.cfg["base_url"], self.cfg["api_key"], self.cfg["model"])
        self.doc = {"spec": blank_spec(), "path": None}
        self.save_fmt = "json"          # Ctrl+S 走哪个格式，由「另存为」里选过的类型决定
        self.last = None
        self.shape = None
        self._jobs = []
        self._ai_busy = False
        self.api = None
        self._redo = []

        self._build_ui()
        if self.cfg.get("auto_serve", False):
            self._start_api()
        else:
            self._sync_net_ui()
            self._log("网络控制面未启动（F9 或工具栏「网络」按需开启；关闭软件时自动停止）")
        self._log("nxai Studio 就绪。几何内核：OCCT（cadquery-ocp）")
        if not self.ai.configured:
            self._log("AI 未配置：菜单「AI → 设置」填 Base URL / Key / 模型，之后就能用自然语言建模。")

    # ------------------------------------------------------------ UI
    def _build_ui(self):
        self._make_actions()
        tb = QToolBar("主")
        tb.setMovable(False)
        for a in (self.act_new, self.act_open, self.act_save, None,
                  self.act_build, None,
                  self.act_fit, self.act_front, self.act_top, self.act_right, self.act_iso, None,
                  self.act_wire, None, self.act_add, self.act_import, self.act_check, self.act_net,
                  self.act_ai):
            if a is None:
                tb.addSeparator()
            else:
                tb.addAction(a)
        self.addToolBar(tb)

        self.viewport = Viewport(self)
        self.viewport.console.connect(self._on_vp_console)

        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(6, 6, 6, 6)
        lv.addWidget(QLabel("特征树"))
        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(["特征", "类型"])
        self.tree.setColumnWidth(0, 150)
        self.tree.itemSelectionChanged.connect(self._on_tree_select)
        self.tree.setContextMenuPolicy(Qt.CustomContextMenu)
        self.tree.customContextMenuRequested.connect(self._tree_menu)
        lv.addWidget(self.tree, 1)

        right = QWidget()
        rv = QVBoxLayout(right)
        rv.setContentsMargins(6, 6, 6, 6)
        self.tabs = QTabWidget()
        # --- 参数页
        pw = QWidget()
        pv = QVBoxLayout(pw)
        pv.setContentsMargins(4, 4, 4, 4)
        self.param_title = QLabel("未选中特征")
        self.param_title.setStyleSheet("font-weight:600")
        self.param_edit = QPlainTextEdit()
        self.param_edit.setPlaceholderText("选中左侧特征后，这里显示它的 JSON，可直接改。")
        self.btn_apply = QPushButton("应用修改并重建")
        self.btn_apply.clicked.connect(self._apply_params)
        pv.addWidget(self.param_title)
        pv.addWidget(self.param_edit, 1)
        pv.addWidget(self.btn_apply)
        self.tabs.addTab(pw, "参数")
        # --- AI 页
        aw = QWidget()
        av = QVBoxLayout(aw)
        av.setContentsMargins(4, 4, 4, 4)
        self.ai_log = QPlainTextEdit()
        self.ai_log.setReadOnly(True)
        self.ai_log.setMaximumBlockCount(4000)
        self.ai_input = QPlainTextEdit()
        self.ai_input.setPlaceholderText("用中文说要做什么，例如：做一个 80x50x12 的板，四角 R8 倒圆，中心 Ø20 通孔")
        self.ai_input.setMaximumHeight(110)
        row = QHBoxLayout()
        self.chk_build = QCheckBox("生成后自动构建")
        self.chk_build.setChecked(True)
        self.btn_send = QPushButton("发送")
        self.btn_send.clicked.connect(self._ai_send)
        row.addWidget(self.chk_build)
        row.addStretch(1)
        row.addWidget(self.btn_send)
        av.addWidget(self.ai_log, 1)
        av.addWidget(self.ai_input)
        av.addLayout(row)
        self.tabs.addTab(aw, "AI")
        rv.addWidget(self.tabs, 1)

        hp = QSplitter(Qt.Horizontal)
        hp.addWidget(left)
        hp.addWidget(self.viewport)
        hp.addWidget(right)
        hp.setSizes([240, 940, 340])
        hp.setStretchFactor(1, 1)

        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(3000)
        self.log_view.setMaximumHeight(150)

        vp = QSplitter(Qt.Vertical)
        vp.addWidget(hp)
        vp.addWidget(self.log_view)
        vp.setSizes([760, 150])
        self.setCentralWidget(vp)

        self.status = QLabel("就绪")
        self.statusBar().addWidget(self.status)
        self.net_label = QLabel("网络：关（不占端口）")
        self.statusBar().addPermanentWidget(self.net_label)

    def _make_actions(self):
        self.act_new = QAction("新建", self, shortcut=QKeySequence.New, triggered=self._new)
        self.act_open = QAction("打开", self, shortcut=QKeySequence.Open, triggered=self._open)
        self.act_save = QAction("保存", self, shortcut=QKeySequence.Save, triggered=self._save)
        self.act_save_as = QAction("另存为…", self, shortcut=QKeySequence("Ctrl+Shift+S"),
                                   triggered=self._save_as)
        self.act_save.setToolTip("保存：按上次的格式直接覆盖（Ctrl+S）；要换格式用「另存为…」（Ctrl+Shift+S）")
        self.act_save_as.setToolTip("另存为：保存类型下拉可选 特征图/STEP/STL/BREP/IGES")
        self.act_build = QAction("构建", self, shortcut=QKeySequence("F5"), triggered=lambda: self.do_build())
        self.act_fit = QAction("适配", self, shortcut=QKeySequence("F"), triggered=lambda: self.viewport.fit())
        self.act_front = QAction("前视", self, triggered=lambda: self.viewport.set_view("front"))
        self.act_top = QAction("上视", self, triggered=lambda: self.viewport.set_view("top"))
        self.act_right = QAction("右视", self, triggered=lambda: self.viewport.set_view("right"))
        self.act_iso = QAction("等轴", self, triggered=lambda: self.viewport.set_view("iso"))
        self.act_wire = QAction("线框", self, shortcut=QKeySequence("W"), checkable=True,
                                toggled=lambda on: self.viewport.set_wireframe(on))
        self.act_add = QAction("添加特征", self, triggered=self._add_feature)
        self.act_import = QAction("导入", self, triggered=self._import_model)
        self.act_check = QAction("检查", self, triggered=self._check_geometry)
        self.act_ai = QAction("AI 设置", self, triggered=self._open_settings)
        self.act_net = QAction("网络·关", self, checkable=True, shortcut=QKeySequence("F9"),
                               toggled=self._toggle_net)
        self.act_net.setToolTip("开/关本地 HTTP 控制面（F9）。关 = 不监听任何端口")

        mb = self.menuBar()
        m_file = mb.addMenu("文件")
        for a in (self.act_new, self.act_open, self.act_save, self.act_save_as):
            m_file.addAction(a)
        m_file.addAction(self.act_import)
        m_file.addSeparator()
        m_file.addAction(QAction("导出 STEP", self, triggered=self._export_step))
        m_file.addAction(QAction("导出 STL", self, triggered=self._export_stl))
        m_file.addAction(QAction("导出…（可选 STEP / STL / BREP / IGES）", self,
                                 triggered=self._export_any))
        m_file.addSeparator()
        m_file.addAction(QAction("退出", self, triggered=self.close))

        m_edit = mb.addMenu("编辑")
        m_edit.addAction(self.act_build)
        m_edit.addAction(QAction("清空特征", self, triggered=self._clear_features))

        m_view = mb.addMenu("视图")
        for a in (self.act_fit, self.act_front, self.act_top, self.act_right, self.act_iso, self.act_wire):
            m_view.addAction(a)

        m_ai = mb.addMenu("AI")
        m_ai.addAction(self.act_ai)
        m_ai.addAction(QAction("用 AI 生成 spec", self, triggered=lambda: self.tabs.setCurrentIndex(1)))

        m_help = mb.addMenu("帮助")
        m_help.addAction(QAction("关于", self, triggered=self._about))

    # ------------------------------------------------------------ API
    def _start_api(self):
        if self.api is not None:
            return self.api
        try:
            self.api = ApiServer(self._api_dispatch, port=int(self.cfg.get("port", 8765)), parent=self)
            port = self.api.start()
            self._log("HTTP 控制面：http://127.0.0.1:%d/api/health" % port)
        except Exception as e:
            self.api = None
            self._log("HTTP 控制面启动失败：%s" % e)
        self._sync_net_ui()
        return self.api

    def _stop_api(self):
        if self.api is not None:
            try:
                self.api.stop()
            except Exception:
                pass
            self.api = None
            self._log("HTTP 控制面已停止，端口已释放")
        self._sync_net_ui()

    def _sync_net_ui(self):
        on = self.api is not None
        a = getattr(self, "act_net", None)
        if a is not None:
            if a.isChecked() != on:
                a.blockSignals(True)
                a.setChecked(on)
                a.blockSignals(False)
            a.setText("网络·开" if on else "网络·关")
        lbl = getattr(self, "net_label", None)
        if lbl is not None:
            lbl.setText(("网络：127.0.0.1:%d" % self.api.port) if on else "网络：关（不占端口）")

    def _toggle_net(self, on):
        if on:
            self._start_api()
            if self.api is None:
                self.cfg["serve_http"] = False
                save_cfg(self.cfg)
                self._sync_net_ui()
                return
        else:
            self._stop_api()
        self.cfg["serve_http"] = bool(on)   # 只记录状态，不影响下次启动（auto_serve 才决定）
        save_cfg(self.cfg)

    def _api_dispatch(self, action, payload):
        if action == "health":
            return {
                "app": "nxai",
                "version": "0.2",
                "spec_name": self.doc["spec"].get("name"),
                "feature_count": len(self.doc["spec"].get("features", [])),
                "built": bool(self.last is not None and self.last.ok),
                "port": None if self.api is None else self.api.port,
                "ai_configured": self.ai.configured,
            }
        if action == "get_spec":
            return self.doc["spec"]
        if action == "list_features":
            return self.doc["spec"].get("features", [])
        if action == "measure":
            return self.measure()
        if action == "ops":
            # 能力清单：GUI/脚本/AI 都靠这一个接口知道"现在能做什么"，不用读源码。
            from .. import mcp_server as _mcp
            from ..engine import QUERY_KINDS
            desc = _mcp.t_describe({})["data"]
            return {
                "ops": sorted(desc.get("ops", {}).keys()),
                "op_count": len(desc.get("ops", {})),
                "queries": list(QUERY_KINDS),
                "mcp_tools": [t[0] for t in _mcp.TOOLS],
                "mcp_tool_count": len(_mcp.TOOLS),
                "schema_version": desc.get("schema"),
            }
        if action == "query":
            kind = (payload.get("kind") or "measure").strip()
            params = payload.get("params") or {}
            if isinstance(params, str):
                params = json.loads(params) if params.strip() else {}
            if self.shape is None or self.last is None:
                raise RuntimeError("还没有构建出模型")
            index = getattr(self.last, "index", None)
            return self.engine.query(kind, params, self.shape, index)
        if action == "set_spec":
            spec = payload.get("spec") if isinstance(payload.get("spec"), dict) else payload
            if not isinstance(spec, dict) or "features" not in spec:
                raise ValueError("spec 必须是含 features 的对象")
            self.doc["spec"] = spec
            self._redo = []
            self._refresh_tree()
            if payload.get("build", True):
                return {"spec_ok": True, "build": self.do_build()}
            return {"spec_ok": True}
        if action == "undo":
            feats = self.doc["spec"].setdefault("features", [])
            if not feats:
                raise ValueError("没有可回退的特征")
            feat = feats.pop()
            self._redo.append(feat)
            self._refresh_tree()
            out = {"removed": feat.get("id"), "total": len(feats)}
            if payload.get("build", True):
                out["build"] = self.do_build()
            return out
        if action == "redo":
            if not self._redo:
                raise ValueError("没有可重做的特征")
            feat = self._redo.pop()
            feats = self.doc["spec"].setdefault("features", [])
            feats.append(feat)
            self._refresh_tree()
            out = {"restored": feat.get("id"), "total": len(feats)}
            if payload.get("build", True):
                out["build"] = self.do_build()
            return out
        if action == "build":
            return self.do_build()
        if action == "check":
            if self.shape is None:
                return {"ok": False, "valid": False, "reason": "还没有构建出模型",
                        "solids": 0, "shells": 0, "faces": 0, "edges": 0,
                        "free_edges": 0, "non_manifold_edges": 0,
                        "volume": 0.0, "area": 0.0, "bbox": None,
                        "max_tolerance": 0.0, "warnings": ["还没有构建出模型"]}
            return self.engine.health(self.shape, getattr(self.last, "index", None))
        if action == "import":
            path = payload.get("path") or ""
            if not path:
                raise ValueError("需要 path")
            feat = {"op": "import", "params": {"path": path}}
            if payload.get("unit_scale") not in (None, 1, 1.0):
                feat["params"]["unit_scale"] = float(payload["unit_scale"])
            if payload.get("heal"):
                feat["params"]["heal"] = True
            feats = self.doc["spec"].setdefault("features", [])
            feat["id"] = "f%02d" % (len(feats) + 1)
            feats.append(feat)
            self._refresh_tree()
            out = {"added": feat["id"], "path": path}
            if payload.get("build", True):
                out["build"] = self.do_build()
            return out
        if action == "nl":
            prompt = (payload.get("prompt") or payload.get("text") or "").strip()
            if not prompt:
                raise ValueError("需要 prompt")
            spec = self.ai.spec_from_prompt(prompt, self.doc["spec"])
            self.doc["spec"] = spec
            self._refresh_tree()
            self._append_ai("AI", json.dumps(spec, ensure_ascii=False)[:1200])
            out = {"spec": spec}
            if payload.get("build", True):
                out["build"] = self.do_build()
            return out
        if action == "export":
            fmt = (payload.get("format") or "step").lower()
            path = payload.get("path") or ""
            if not path:
                base = Path.home() / (self.doc["spec"].get("name") or "part")
                path = str(base.with_suffix(".step" if fmt == "step" else ".stl"))
            if self.shape is None:
                raise RuntimeError("还没有构建出模型")
            self._write_shape(path, fmt)
            return {"path": path, "format": fmt}
        raise ValueError("unknown action: %s" % action)

    # ------------------------------------------------------------ 构建
    def do_build(self, quiet=False):
        spec_dict = self.doc["spec"]
        try:
            spec = ModelSpec.parse(spec_dict)
        except Exception as e:
            self._log("spec 解析失败：%s" % e)
            self.status.setText("spec 错误")
            return {"ok": False, "error": "spec: %s" % e}

        QApplication.setOverrideCursor(Qt.WaitCursor)
        t0 = time.time()
        try:
            res = self.engine.build(spec)
        except Exception as e:
            QApplication.restoreOverrideCursor()
            self._log("构建异常：%s" % e)
            self._log(traceback.format_exc()[-1500:])
            return {"ok": False, "error": str(e)}
        finally:
            try:
                QApplication.restoreOverrideCursor()
            except Exception:
                pass
        self.last = res

        if not res.ok:
            self._log("构建失败：%s" % res.error)
            self.status.setText("构建失败")
            return {"ok": False, "error": res.error, "steps": res.to_dict().get("steps")}

        shape = res.body
        if shape is None and res.bodies:
            shape = res.bodies[0]
        self.shape = shape

        if not quiet:
            for st in res.trace:
                if st.skip:
                    continue
                self._log("  %s %-10s %s  %dms%s" % (
                    "OK " if st.ok else "ERR", st.op, st.id, st.elapsed_ms,
                    ("  " + st.note) if st.note else ""))
        cached_n = sum(1 for st in res.trace if st.note == "cached")
        self._log("构建完成 %dms%s" % (int((time.time() - t0) * 1000),
                                      ("（复用 %d 步，只重算下游）" % cached_n) if cached_n else ""))
        self._last_cached = cached_n

        try:
            data = tessellate(shape)
            self.viewport.load_model(data)
            self.viewport.fit()
        except Exception as e:
            self._log("三角化失败：%s" % e)

        m = self.measure()
        if isinstance(m, dict):
            m["cached_steps"] = cached_n
        self.status.setText("体积 %.2f mm3 | bbox %s | 面 %s | 边 %s" % (
            m.get("volume", 0), m.get("bbox"), m.get("faces"), m.get("edges")))
        return m

    def measure(self):
        if self.last is None or not self.last.ok or self.last.index is None:
            return {"ok": False, "error": "还没有成功构建的模型"}
        idx = self.last.index
        return {
            "ok": True,
            "bbox": [round(float(v), 3) for v in idx.bbox],
            "size": [round(float(idx.bbox[i + 3] - idx.bbox[i]), 3) for i in range(3)],
            "volume": round(float(idx.volume), 4),
            "faces": len(idx.by_kind("face")),
            "edges": len(idx.by_kind("edge")),
            "bodies": len(self.last.bodies),
        }

    # ------------------------------------------------------------ 特征
    def _refresh_tree(self, select=None):
        self.tree.blockSignals(True)
        self.tree.clear()
        for i, f in enumerate(self.doc["spec"].get("features", [])):
            it = QTreeWidgetItem([str(f.get("id") or ("f%02d" % (i + 1))), str(f.get("op", "?"))])
            it.setData(0, Qt.UserRole, i)
            self.tree.addTopLevelItem(it)
        self.tree.blockSignals(False)
        if select is not None and 0 <= select < self.tree.topLevelItemCount():
            self.tree.setCurrentItem(self.tree.topLevelItem(select))

    def _current_index(self):
        it = self.tree.currentItem()
        if it is None:
            return None
        v = it.data(0, Qt.UserRole)
        return int(v) if v is not None else None

    def _on_tree_select(self):
        i = self._current_index()
        feats = self.doc["spec"].get("features", [])
        if i is None or i >= len(feats):
            self.param_title.setText("未选中特征")
            self.param_edit.setPlainText("")
            return
        self.param_title.setText("特征 %s  (%s)" % (feats[i].get("id") or i, feats[i].get("op")))
        self.param_edit.setPlainText(json.dumps(feats[i], ensure_ascii=False, indent=2))

    def _apply_params(self):
        i = self._current_index()
        if i is None:
            return
        try:
            obj = json.loads(self.param_edit.toPlainText())
        except Exception as e:
            QMessageBox.warning(self, "JSON 错误", str(e))
            return
        if not isinstance(obj, dict) or "op" not in obj:
            QMessageBox.warning(self, "缺少字段", "特征必须是一个含 op 的对象")
            return
        self.doc["spec"]["features"][i] = obj
        self._log("已更新特征 %s" % i)
        self.do_build()

    def _tree_menu(self, pos):
        it = self.tree.itemAt(pos)
        menu = QMenu(self)
        if it is not None:
            self.tree.setCurrentItem(it)
            menu.addAction(QAction("上移", self, triggered=lambda: self._move(-1)))
            menu.addAction(QAction("下移", self, triggered=lambda: self._move(1)))
            menu.addSeparator()
            menu.addAction(QAction("删除此特征", self, triggered=self._delete_feature))
            menu.addSeparator()
        menu.addAction(QAction("添加特征…", self, triggered=self._add_feature))
        menu.exec(self.tree.viewport().mapToGlobal(pos))

    def _move(self, delta):
        i = self._current_index()
        feats = self.doc["spec"].get("features", [])
        if i is None:
            return
        j = i + delta
        if not (0 <= j < len(feats)):
            return
        feats[i], feats[j] = feats[j], feats[i]
        self._refresh_tree(select=j)
        self.do_build()

    def _delete_feature(self):
        i = self._current_index()
        feats = self.doc["spec"].get("features", [])
        if i is None or i >= len(feats):
            return
        feats.pop(i)
        self._refresh_tree()
        self._log("已删除特征 %s" % i)
        self.do_build()

    def _add_feature(self):
        menu = QMenu(self)
        for op, label in OPS:
            menu.addAction(QAction(label, self, triggered=lambda checked=False, o=op: self._insert(o)))
        menu.exec(self.cursor().pos())

    def _insert(self, op):
        tpl = json.loads(json.dumps(TEMPLATES[op]))
        feats = self.doc["spec"].setdefault("features", [])
        tpl["id"] = "f%02d" % (len(feats) + 1)
        feats.append(tpl)
        self._refresh_tree(select=len(feats) - 1)
        self._log("已添加特征 %s (%s)，改参数后点「应用修改并重建」" % (tpl["id"], op))

    def _clear_features(self):
        if QMessageBox.question(self, "清空", "清空所有特征？") != QMessageBox.Yes:
            return
        self.doc["spec"]["features"] = []
        self._refresh_tree()
        self.do_build()

    # ------------------------------------------------------------ 文件
    def _new(self):
        self.doc = {"spec": blank_spec(), "path": None}
        self.save_fmt = "json"
        self.last = None
        self.shape = None
        self._refresh_tree()
        self.viewport.load_model({"positions": [], "indices": [], "edges": []})
        self._log("新建空白 spec")

    def _open(self):
        path, _ = QFileDialog.getOpenFileName(self, "打开 spec", str(Path.home()), "nxai spec (*.json);;所有文件 (*.*)")
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8"))
        except Exception as e:
            QMessageBox.warning(self, "读取失败", str(e))
            return
        if "features" not in data:
            for k in ("spec", "model"):
                if isinstance(data.get(k), dict) and "features" in data[k]:
                    data = data[k]
                    break
        self.doc = {"spec": data, "path": path}
        self.save_fmt = "json"
        self._refresh_tree()
        self._log("已打开 %s" % path)
        self.do_build()

    def _save(self):
        """Ctrl+S：有路径就按上次的格式直接覆盖，没有就弹另存为（可选类型）。"""
        if not self.doc.get("path"):
            return self._save_as()
        self._write_any(self.doc["path"], self.save_fmt)

    def _save_as(self):
        name = self.doc["spec"].get("name") or "part"
        start = Path(self.doc["path"]).parent if self.doc.get("path") else Path.home()
        start = start / ("%s.%s" % (name, self.save_fmt))
        path, chosen = QFileDialog.getSaveFileName(
            self, "保存 / 另存为（保存类型可选）", str(start), _save_filter_string())
        if not path:
            return
        # 后缀优先（用户手打 .step 就按 STEP 写），否则看下拉里选的类型
        fmt, ext = _fmt_from_path(path, _fmt_from_filter(chosen, self.save_fmt))
        if not Path(path).suffix:
            path = "%s.%s" % (path, ext)
        if fmt == "json":
            # 只有特征图才是「这个文档」；导出 STEP/STL 不该改文档路径，
            # 否则 Ctrl+S 会变成反复覆盖几何文件、特征图反而没存。
            self.doc["path"] = path
            self.save_fmt = fmt
        self._write_any(path, fmt)

    def _write_any(self, path, fmt):
        """按 fmt 落盘：json 存特征图（设计意图），其余导出几何。"""
        if fmt == "json":
            try:
                Path(path).write_text(json.dumps(self.doc["spec"], ensure_ascii=False, indent=2),
                                      encoding="utf-8")
            except Exception as e:
                QMessageBox.warning(self, "保存失败", str(e))
                return
            self._log("已保存 spec %s" % path)
            return
        if self.shape is None:
            QMessageBox.information(self, "提示", "先构建出模型，再存 %s" % fmt.upper())
            return
        self._write_shape(path, fmt)

    def _import_model(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "导入模型", str(Path.home()),
            "CAD 模型 (*.step *.stp *.iges *.igs *.brep);;所有文件 (*)")
        if not path:
            return
        self._append_feature_dict({"op": "import", "params": {"path": path}})

    def _append_feature_dict(self, feat):
        feats = self.doc["spec"].setdefault("features", [])
        feat.setdefault("id", "f%02d" % (len(feats) + 1))
        feats.append(feat)
        self._refresh_tree()
        self._log("已加入特征 %s：%s" % (feat["id"], feat.get("op")))
        self.do_build()

    def _check_geometry(self):
        if self.shape is None:
            self._log("还没有模型，先构建")
            return
        try:
            out = self.engine.health(self.shape, getattr(self.last, "index", None))
        except Exception as e:
            self._log("体检失败：%s" % e)
            return
        self._log("体检：valid=%s 实体=%d 面=%d 边=%d 自由边=%d 非流形=%d 体积=%.3f 最大容差=%.2e" % (
            out["valid"], out["solids"], out["faces"], out["edges"],
            out["free_edges"], out["non_manifold_edges"], out["volume"],
            out.get("max_tolerance", 0.0)))
        for w in out.get("warnings", []):
            self._log("  ⚠ " + w)
        self.statusBar().showMessage("体检：%s" % ("通过" if out["ok"] else "有问题，见日志"))

    def _export_any(self):
        """导出几何：弹出同一个类型下拉，只是默认停在 STEP。"""
        if self.shape is None:
            QMessageBox.information(self, "提示", "先构建出模型")
            return
        name = (self.doc["spec"].get("name") or "part") + ".step"
        start = Path(self.doc["path"]).parent if self.doc.get("path") else Path.home()
        path, chosen = QFileDialog.getSaveFileName(
            self, "导出几何（选保存类型）", str(start / name),
            ";;".join("%s (%s)" % (l.split(" (")[0], " ".join("*." + e for e in exts))
                      for l, f, exts, d in SAVE_FILTERS if f != "json"))
        if not path:
            return
        fmt, ext = _fmt_from_path(path, "step")
        if not Path(path).suffix:
            path = "%s.%s" % (path, ext)
        self._write_any(path, fmt)

    def _export_step(self):
        if self.shape is None:
            QMessageBox.information(self, "提示", "先构建出模型")
            return
        name = (self.doc["spec"].get("name") or "part") + ".step"
        path, _ = QFileDialog.getSaveFileName(self, "导出 STEP", str(Path.home() / name), "STEP (*.step *.stp)")
        if path:
            self._write_shape(path, "step")

    def _export_stl(self):
        if self.shape is None:
            QMessageBox.information(self, "提示", "先构建出模型")
            return
        name = (self.doc["spec"].get("name") or "part") + ".stl"
        path, _ = QFileDialog.getSaveFileName(self, "导出 STL", str(Path.home() / name), "STL (*.stl)")
        if path:
            self._write_shape(path, "stl")

    def _write_shape(self, path, fmt):
        try:
            if fmt == "stl":
                from OCP.StlAPI import StlAPI_Writer
                w = StlAPI_Writer()
                w.ASCIIMode = False
                w.Write(self.shape, path)
            elif fmt == "brep":
                from OCP.BRepTools import BRepTools
                BRepTools.Write_s(self.shape, path)
            elif fmt == "iges":
                from OCP.IGESControl import IGESControl_Writer
                w = IGESControl_Writer()
                w.AddShape(self.shape)
                w.Write(path)
            else:
                from OCP.Interface import Interface_Static
                from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
                Interface_Static.SetCVal_s("write.step.unit", "MM")
                w = STEPControl_Writer()
                w.Transfer(self.shape, STEPControl_AsIs)
                w.Write(path)
            size = Path(path).stat().st_size
            self._log("已导出 %s (%d 字节)" % (path, size))
        except Exception as e:
            QMessageBox.warning(self, "导出失败", str(e))

    # ------------------------------------------------------------ AI
    def _open_settings(self):
        dlg = SettingsDialog(self.cfg, self)
        if dlg.exec() != QDialog.Accepted:
            return
        self.cfg.update(dlg.values())
        save_cfg(self.cfg)
        self.ai = AIClient(self.cfg["base_url"], self.cfg["api_key"], self.cfg["model"])
        self._log("AI 已更新：%s @ %s" % (self.cfg["model"], self.cfg["base_url"]))

    def _append_ai(self, who, text):
        self.ai_log.appendPlainText("[%s] %s" % (who, text))

    def _ai_send(self):
        if self._ai_busy:
            return
        prompt = self.ai_input.toPlainText().strip()
        if not prompt:
            return
        if not self.ai.configured:
            self._open_settings()
            if not self.ai.configured:
                return
        self._append_ai("你", prompt)
        self.ai_input.clear()
        self._ai_busy = True
        self.btn_send.setEnabled(False)
        self.status.setText("AI 生成中…")
        w = _AIWorker(self.ai, prompt, self.doc["spec"], self)
        w.done.connect(self._ai_done)
        w.finished.connect(lambda: self._jobs.remove(w) if w in self._jobs else None)
        self._jobs.append(w)
        w.start()

    def _ai_done(self, spec, err):
        self._ai_busy = False
        self.btn_send.setEnabled(True)
        if err:
            self._append_ai("错误", err)
            self.status.setText("AI 失败")
            return
        self._append_ai("AI", "已生成 spec，%d 个特征" % len(spec.get("features", [])))
        self.doc["spec"] = spec
        self._refresh_tree()
        if self.chk_build.isChecked():
            self.do_build()

    # ------------------------------------------------------------ 杂
    def _on_vp_console(self, msg):
        self._log("[web] " + msg[:300])

    def _log(self, msg):
        self.log_view.appendPlainText(msg)
        sb = self.log_view.verticalScrollBar()
        sb.setValue(sb.maximum())

    def _about(self):
        QMessageBox.about(self, "关于 nxai Studio",
                          "nxai Studio 0.2\n\nAI 原生参数化 CAD。\n几何内核 OCCT 8 / 视口 three.js / 界面 PySide6 / 智能层可插任何 OpenAI 兼容模型。")

    def closeEvent(self, ev):
        self._shutdown_net()
        super().closeEvent(ev)

    def _shutdown_net(self):
        """退出前把 HTTP 控制面彻底停掉：不再监听、线程回收、端口立刻释放。"""
        if self.api is None:
            return
        try:
            self.api.stop()
            self._log("退出：网络控制面已停止，端口已释放")
        except Exception as e:
            self._log("退出时停止网络控制面失败：%s" % e)
        finally:
            self.api = None
            self._sync_net_ui()


def run(argv=None):
    import sys
    app = QApplication.instance() or QApplication(argv or sys.argv)
    app.setApplicationName("nxai Studio")
    from PySide6.QtGui import QFont
    for fam in ("Microsoft YaHei UI", "Microsoft YaHei", "Segoe UI"):
        if fam in QFontDatabase.families():
            app.setFont(QFont(fam, 9))
            break
    w = MainWindow()
    w.show()
    # 兜底：无论从哪条路径退出（菜单退出、系统关机、异常 unwind），都先停掉网络控制面
    app.aboutToQuit.connect(w._shutdown_net)
    return app.exec()
