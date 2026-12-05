"""nxai/cli.py — 命令行入口。

用法：
  python -m nxai.cli build  examples/bracket.json --out out/bracket.step
  python -m nxai.cli topo   examples/bracket.json
  python -m nxai.cli verify examples/bracket.json
  python -m nxai.cli query  examples/bracket.json section_outline --params '{"point":[0,0,6],"normal":[0,0,1]}'
  python -m nxai.cli init   mypart.json --name mypart
"""
from __future__ import annotations

import argparse
import json
import os
import sys

from .schema import ModelSpec
from .engine import Engine


def _kernel():
    from .kernel.occt import OCCTKernel
    return OCCTKernel()


def cmd_build(args) -> int:
    spec = ModelSpec.load(args.spec)
    eng = Engine(_kernel())
    res = eng.build(spec)
    print(json.dumps(res.to_dict(), ensure_ascii=False, indent=2))
    if not res.ok:
        return 2
    if args.out and res.body is not None:
        info = eng.k.export(res.body, os.path.splitext(args.out)[1].lstrip(".") or "step", args.out)
        print(json.dumps(info, ensure_ascii=False))
    return 0


def cmd_topo(args) -> int:
    spec = ModelSpec.load(args.spec)
    eng = Engine(_kernel())
    res = eng.build(spec)
    if not res.ok:
        print(json.dumps(res.to_dict(), ensure_ascii=False, indent=2))
        return 2
    items = [i.public() for i in res.index.items]
    print(json.dumps({"faces": [x for x in items if x["kind"] == "face"],
                      "edges": [x for x in items if x["kind"] == "edge"],
                      "bbox": [round(v, 3) for v in res.index.bbox],
                      "volume": round(res.index.volume, 4)}, ensure_ascii=False, indent=2))
    return 0


def cmd_verify(args) -> int:
    spec = ModelSpec.load(args.spec)
    eng = Engine(_kernel())
    res = eng.build(spec)
    failed = [c for c in res.checks if not c["pass"]]
    print(json.dumps({"ok": res.ok and not failed, "checks": res.checks,
                      "error": res.error}, ensure_ascii=False, indent=2))
    return 0 if (res.ok and not failed) else 3


def cmd_query(args) -> int:
    spec = ModelSpec.load(args.spec)
    eng = Engine(_kernel())
    res = eng.build(spec)
    if not res.ok or res.body is None:
        print(json.dumps(res.to_dict(), ensure_ascii=False, indent=2))
        return 2
    params = json.loads(args.params) if args.params else {}
    print(json.dumps(eng.query(args.kind, params, res.body, res.index),
                     ensure_ascii=False, indent=2))
    return 0


def cmd_check(args) -> int:
    spec = ModelSpec.load(args.spec)
    eng = Engine(_kernel())
    res = eng.build(spec)
    if not res.ok or res.body is None:
        print(json.dumps(res.to_dict(), ensure_ascii=False, indent=2))
        return 2
    out = eng.health(res.body, res.index)
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0 if out.get("ok") else 3


TEMPLATE = {
    "schema": "nxai/1",
    "name": "part",
    "units": "mm",
    "features": [
        {"id": "f01", "op": "primitive", "label": "base",
         "params": {"type": "box", "origin": [-30, -20, 0],
                    "dims": {"length": 60, "width": 40, "height": 12}}},
        {"id": "f02", "op": "fillet", "label": "corner rounds",
         "params": {"radius": 8,
                    "edges": {"kind": "edge", "where": {"surface": "line"}, "pick": "all"}},
         "assertions": [{"kind": "bbox", "expected": [60, 40, 12], "tol": 0.01}]}
    ],
    "assertions": [{"kind": "volume", "expected": 0, "tol": 1e9}]
}


def cmd_init(args) -> int:
    t = json.loads(json.dumps(TEMPLATE))
    t["name"] = args.name
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(t, fh, ensure_ascii=False, indent=2)
    print("written", args.out)
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="nxai")
    sub = ap.add_subparsers(dest="cmd", required=True)

    b = sub.add_parser("build", help="重放特征图并导出")
    b.add_argument("spec")
    b.add_argument("--out")
    b.set_defaults(func=cmd_build)

    t = sub.add_parser("topo", help="打印拓扑清单（AI 用来选 selector）")
    t.add_argument("spec")
    t.set_defaults(func=cmd_topo)

    v = sub.add_parser("verify", help="只跑断言")
    v.add_argument("spec")
    v.set_defaults(func=cmd_verify)

    q = sub.add_parser("query", help="几何查询（section_outline/silhouette/measure/...）")
    q.add_argument("spec")
    q.add_argument("kind")
    q.add_argument("--params", default="", help="JSON 字符串")
    q.set_defaults(func=cmd_query)

    c = sub.add_parser("check", help="几何体检（有效性/自由边/容差）")
    c.add_argument("spec")
    c.set_defaults(func=cmd_check)

    i = sub.add_parser("init", help="生成模板")
    i.add_argument("out")
    i.add_argument("--name", default="part")
    i.set_defaults(func=cmd_init)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
