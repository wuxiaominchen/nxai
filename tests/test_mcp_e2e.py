import json, subprocess, sys, os
PY = sys.executable
ROOT = r"D:\deepsekk AIgzq1"
# 子进程必须 -X utf8：Windows 下 python 默认按 GBK 写 stdout，中文会撞 utf-8 解码
_env = dict(os.environ, PYTHONIOENCODING="utf-8")
proc = subprocess.Popen([PY, "-X", "utf8", "-m", "nxai.mcp_server"], cwd=ROOT,
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
    text=True, encoding="utf-8", errors="replace", bufsize=1, env=_env)
n = [0]
def rpc(method, params=None, notify=False):
    msg = {"jsonrpc": "2.0", "method": method}
    if params is not None: msg["params"] = params
    if not notify:
        n[0] += 1; msg["id"] = n[0]
    proc.stdin.write(json.dumps(msg) + "\n"); proc.stdin.flush()
    if notify: return None
    while True:
        line = proc.stdout.readline()
        if not line:
            err = proc.stderr.read()
            raise RuntimeError("EOF. stderr=" + err[-2000:])
        line = line.strip()
        if not line: continue
        try: return json.loads(line)
        except Exception: continue

def call(name, args=None):
    r = rpc("tools/call", {"name": name, "arguments": args or {}})
    if "error" in r: return {"RPC_ERROR": r["error"]}
    c = r["result"]["content"][0]["text"]
    try: return json.loads(c)
    except Exception: return c

out = []
out.append(("initialize", rpc("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "t", "version": "0"}}).get("result", {}).get("serverInfo")))
rpc("notifications/initialized", notify=True)
tl = rpc("tools/list")
names = [t["name"] for t in tl["result"]["tools"]]
out.append(("tools", len(names), names))
out.append(("ping", call("cad.ping")))
out.append(("describe", call("cad.describe")))
out.append(("new", call("cad.new", {"name": "demo"})))
out.append(("add box", call("cad.add_feature", {"feature": {"id": "b1", "op": "primitive", "params": {"kind": "box", "dx": 80, "dy": 50, "dz": 15}}})))
out.append(("add fillet", call("cad.add_feature", {"feature": {"id": "f1", "op": "fillet", "params": {"radius": 6, "edges": {"kind": "edge", "where": {"tag": "vertical"}}}}})))
out.append(("add hole", call("cad.add_feature", {"feature": {"id": "h1", "op": "hole", "params": {"diameter": 20, "through": True, "at": {"kind": "face", "where": {"normal_z": 1}}, "position": "center"}}})))
out.append(("build", call("cad.build", {})))
out.append(("measure", call("cad.measure", {})))
out.append(("section_outline", call("cad.query", {"kind": "section_outline", "params": {"point": [0, 0, 7.5], "normal": [0, 0, 1]}})))
out.append(("silhouette", call("cad.query", {"kind": "silhouette", "params": {"direction": "z"}})))
_topo = call("cad.topology", {})
out.append(("topology", {k: _topo.get(k) for k in ("ok", "counts", "error")} if isinstance(_topo, dict) else _topo))
out.append(("undo", call("cad.undo", {"count": 1})))
out.append(("redo", call("cad.redo", {})))
out.append(("rebuild", call("cad.build", {})))
out.append(("export", call("cad.export", {"path": "out/mcp_demo.step", "format": "step"})))
out.append(("export_stl", call("cad.export", {"path": "out/mcp_demo.stl", "format": "stl"})))
out.append(("err_no_part", call("cad.measure", {})))
proc.stdin.close(); proc.terminate()
for o in out:
    print(json.dumps(o, ensure_ascii=False, default=str)[:400])
