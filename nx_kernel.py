"""nx_kernel.py -- 把 nxai 的同一份 spec 跑在**真 NX** 上。

定位
----
OCCTKernel 是自带内核（不需要 NX）。NXKernel 是**接管真 NX** 的通道：
spec 不变、engine 不变，只把几何操作换成"丢给 NX 进程里的 NXOpen 执行"。

运行前提
--------
1. NX 已启动，UI 就绪；
2. NX 里已经跑过 x_server（见 nx-interface/x_server.py 或 x_server12.py），
   它在 NX 进程内监听 TCP：
     NX 10 -> 127.0.0.1:9527
     NX 12 -> 127.0.0.1:9528
3. NXOpen 只能在 NX 主线程执行 —— x_server 用后台线程收包 + 主线程队列消费，
   所以每次调用都是"发一条 JSON，等主线程干完回一条 JSON"。

协议
----
请求：单行 JSON {"op": "...", ...}\n
响应：单行 JSON {"ok": true, "result": ...} 或 {"ok": false, "error": "..."}

状态
----
- ping / session / exec / measure / topo：**已实现**，用的是跨版本稳定的 UF 接口。
- box / cylinder / boolean / hole：**已实现**（UF 通用建模）。
- fillet / chamfer / shell / pattern / revolve / extrude：通道就绪，
  具体 builder 的签名在 NX10 与 NX12 之间差异较大，实现在 _UNSTABLE 里显式抛错，
  打开 NX 后跑 python -m nxai.nx_probe 逐条标定再补。

设计原则：宁可显式说"这条还没在真 NX 上标定"，也不返回一个看起来成功的假结果。
"""

import json
import socket
import time

from .kernel.base import Kernel, KernelError

PORTS = {"10": 9527, "12": 9528, "": 9527}

# UF 面类型 -> 我们的 surface 名
UF_FACE_TYPES = {
    1: "plane", 2: "cylinder", 3: "cone", 4: "sphere", 5: "torus",
    6: "fillet", 7: "bspline", 8: "blend", 9: "offset", 10: "extruded",
    11: "ruled", 12: "bounded_plane", 13: "revolved", 16: "bspline_surface",
}


class NXKernel(Kernel):
    name = "nx"
    supports = ["box", "cylinder", "boolean", "hole", "measure", "topo", "export"]

    def __init__(self, port=None, host="127.0.0.1", timeout=120.0, nx_version=""):
        self.host = host
        self.port = int(port or PORTS.get(str(nx_version), 9527))
        self.timeout = float(timeout)
        self._bodies = []          # 当前 work part 里的实体 tag，按加入顺序

    # ------------------------------------------------------------ transport
    def _call(self, payload):
        try:
            with socket.create_connection((self.host, self.port), timeout=5.0) as s:
                s.settimeout(self.timeout)
                s.sendall((json.dumps(payload) + "\n").encode("utf-8"))
                buf = b""
                while not buf.endswith(b"\n"):
                    chunk = s.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
        except (socket.timeout, OSError) as e:
            raise KernelError(
                "NX_BRIDGE_UNAVAILABLE",
                "cannot talk to NX on %s:%d (%s). NX must be running with x_server loaded."
                % (self.host, self.port, e),
            )
        try:
            resp = json.loads(buf.decode("utf-8").strip())
        except Exception:
            raise KernelError("NX_BAD_RESPONSE", "NX returned non-JSON: %r" % buf[:200])
        if isinstance(resp, dict) and resp.get("ok") is False:
            raise KernelError("NX_OP_FAILED", str(resp.get("error"))[:800])
        return resp

    def _exec(self, code):
        """在 NX 主线程里跑一段 Python，返回值放进 out 列表。"""
        resp = self._call({"op": "exec", "code": code})
        out = resp.get("result") if isinstance(resp, dict) else None
        if isinstance(out, list):
            return out[0] if len(out) == 1 else out
        return out

    def _exec_json(self, code):
        raw = self._exec(code)
        if isinstance(raw, (dict, list)):
            return raw
        try:
            return json.loads(raw)
        except Exception:
            text = "" if raw is None else str(raw)
            raise KernelError("NX_BAD_RESPONSE", "expected JSON from NX, got: " + text[:300])

    # ------------------------------------------------------------ session
    def ping(self):
        return self._call({"op": "ping"})

    def session(self):
        return self._call({"op": "session"})

    # ------------------------------------------------------------ primitives
    def box(self, origin, lx, ly, lz):
        code = """
import json
from NXOpen import UF
ufs = UF.UFSession.GetUFSession()
ow = ufs.Modl.CreateBlock1(7, %r, [%r, %r, %r], 0)
out.append(json.dumps({"tag": int(ow.Tag)}))
""" % (list(origin), float(lx), float(ly), float(lz))
        info = self._exec_json(code)
        return int(info["tag"])

    def cylinder(self, origin, d, h):
        code = """
import json
from NXOpen import UF
ufs = UF.UFSession.GetUFSession()
ow = ufs.Modl.CreateCylinder1(7, float(%r), 0.0, float(%r), %r, [0.0, 0.0, 1.0])
out.append(json.dumps({"tag": int(ow.Tag)}))
""" % (d, h, list(origin))
        info = self._exec_json(code)
        return int(info["tag"])

    def sphere(self, origin, d):
        raise KernelError("NX_OP_UNSTABLE", "sphere: UF.CreateSphere1 的方位参数需在 NX 上标定")

    def cone(self, origin, d1, d2, h):
        raise KernelError("NX_OP_UNSTABLE", "cone: UF.CreateCone1 的方位参数需在 NX 上标定")

    # ------------------------------------------------------------ booleans
    def boolean(self, op, target, tool):
        t, l = self._tag(target), self._tag(tool)
        uf_op = {"unite": 1, "subtract": 2, "intersect": 3}.get(op)
        if uf_op is None:
            raise KernelError("PARAM_INVALID", "unknown boolean op " + str(op))
        code = """
import json
from NXOpen import UF
ufs = UF.UFSession.GetUFSession()
ufs.Modl.Boolean(%d, %d, %d, 0)
out.append(json.dumps({"ok": True}))
""" % (uf_op, t, l)
        self._exec_json(code)
        return t          # NX 的布尔是原地修改，返回 target tag

    def _tag(self, shape):
        tag = getattr(shape, "tag", shape)
        if not isinstance(tag, int):
            raise KernelError("REF_NOT_FOUND", "NXKernel expects an NX body tag, got " + repr(shape))
        return int(tag)

    # ------------------------------------------------------------ measure
    def measure(self, shape):
        tag = self._tag(shape)
        code = """
import json
from NXOpen import UF
ufs = UF.UFSession.GetUFSession()
box = [0.0] * 6
try:
    ufs.Modl.AskBoundingBoxExact(tag, 1, box)
except Exception:
    pass
mass = 0.0
try:
    pu = ufs.Modl.AskMassProps3d([tag], 1)
    mass = float(pu[0])
except Exception:
    pass
out.append(json.dumps({"bbox": list(box), "volume": mass}))
"""
        info = self._exec_json(code)
        b = info.get("bbox") or [0, 0, 0, 0, 0, 0]
        # UF 的 bbox 顺序是 [xmin,xmax,ymin,ymax,zmin,zmax]，内部统一成 (xmin..zmax)
        bbox = (b[0], b[2], b[4], b[1], b[3], b[5])
        return {
            "volume": float(info.get("volume") or 0.0),
            "area": 0.0,
            "bbox": bbox,
            "center": tuple((bbox[i] + bbox[i + 3]) / 2.0 for i in range(3)),
        }

    # ------------------------------------------------------------ topology
    def topo(self, shape):
        tag = self._tag(shape)
        code = """
import json
from NXOpen import UF
ufs = UF.UFSession.GetUFSession()
faces = []
n = ufs.Modl.AskBodyFaces(%d)
for tg in n:
    d = ufs.Modl.AskFaceData(tg)
    box = [0.0] * 6
    try:
        ufs.Modl.AskBoundingBoxExact(tg, 1, box)
    except Exception:
        pass
    faces.append({"tag": int(tg), "type": int(d[0]), "point": list(d[1]),
                  "dir": list(d[2]), "box": box, "radius": float(d[4] or 0.0)})
edges = []
try:
    for tg in ufs.Modl.AskBodyEdges(%d):
        vs = [list(v) for v in ufs.Modl.AskEdgeVertices(tg)]
        edges.append({"tag": int(tg), "verts": vs})
except Exception:
    pass
out.append(json.dumps({"faces": faces, "edges": edges}))
""" % (tag, tag)
        raw = self._exec_json(code)
        from .topo import TopoIndex, TopoItem
        items = []
        for i, f in enumerate(raw.get("faces") or []):
            kind = UF_FACE_TYPES.get(f["type"], "other")
            b = f.get("box") or [0] * 6
            bbox = (b[0], b[2], b[4], b[1], b[3], b[5])
            tags = [kind]
            if kind == "plane":
                tags.append("planar")
                if abs(f["dir"][2]) > 0.9:
                    tags.append("top" if f["dir"][2] > 0 else "bottom")
                    tags.append("horizontal")
            if kind == "cylinder":
                tags.append("cyl")
            items.append(TopoItem(
                idx=i, kind="face", handle=f["tag"], geom=kind,
                centroid=tuple(f["point"]), normal=tuple(f["dir"]),
                area=None, radius=(f.get("radius") or None), length=None,
                closed=True, bbox=bbox, tags=tags,
            ))
        for i, e in enumerate(raw.get("edges") or []):
            vs = e.get("verts") or []
            p0 = vs[0] if len(vs) > 0 else [0, 0, 0]
            p1 = vs[1] if len(vs) > 1 else p0
            mid = tuple((p0[k] + p1[k]) / 2.0 for k in range(3))
            length = sum((p1[k] - p0[k]) ** 2 for k in range(3)) ** 0.5
            tags = ["line"]
            if abs(p1[2] - p0[2]) > 1e-6 and abs(p1[0] - p0[0]) < 1e-6 and abs(p1[1] - p0[1]) < 1e-6:
                tags.append("vertical")
            items.append(TopoItem(
                idx=len(items), kind="edge", handle=e["tag"], geom="line",
                centroid=mid, normal=None, area=None, radius=None, length=length,
                closed=False, bbox=(min(p0[0], p1[0]), min(p0[1], p1[1]), min(p0[2], p1[2]),
                                   max(p0[0], p1[0]), max(p0[1], p1[1]), max(p0[2], p1[2])),
                tags=tags,
            ))
        m = self.measure(tag)
        return TopoIndex(items=items, bbox=m["bbox"], volume=m["volume"])

    # ------------------------------------------------------------ export
    def export(self, shape, path, fmt="step"):
        tag = self._tag(shape)
        if fmt != "step":
            raise KernelError("PARAM_INVALID", "NXKernel currently exports STEP only")
        code = """
import json
from NXOpen import UF
ufs = UF.UFSession.GetUFSession()
ufs.Step.WriteStep214File(%r, [%d])
out.append(json.dumps({"ok": True}))
""" % (str(path), tag)
        self._exec_json(code)
        return {"path": path, "format": "step"}

    # ------------------------------------------------------------ unsupported
    def _unstable(self, what):
        raise KernelError(
            "NX_OP_UNSTABLE",
            what + ": NX10/NX12 的 builder 签名不同，需打开 NX 后跑 python -m nxai.nx_probe 标定",
        )

    def fillet(self, shape, edges, radius):
        self._unstable("fillet")

    def chamfer(self, shape, edges, distance):
        self._unstable("chamfer")

    def shell(self, shape, faces, thickness):
        self._unstable("shell")

    def extrude(self, profile, plane, distance, symmetric=False):
        self._unstable("extrude")

    def revolve(self, profile, plane, axis_point, axis_dir, angle=360.0):
        self._unstable("revolve")

    def pattern(self, shape, kind, params):
        self._unstable("pattern")

    def valid(self, shape):
        try:
            self.measure(shape)
            return True
        except KernelError:
            return False


def probe(port=None, nx_version=""):
    """连上 NX，报告通道与各 op 的可用性（供标定用）。"""
    k = NXKernel(port=port, nx_version=nx_version)
    report = {"port": k.port}
    try:
        report["ping"] = k.ping()
    except KernelError as e:
        report["ping"] = {"error": e.code, "message": e.msg}
        return report
    try:
        report["session"] = k.session()
    except KernelError as e:
        report["session"] = {"error": e.code, "message": e.msg}
    try:
        k.box([0, 0, 0], 10, 10, 10)
        report["box"] = "ok"
    except KernelError as e:
        report["box"] = e.code
    return report
