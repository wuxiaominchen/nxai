"""nxai/sketch.py — 2D 约束草图求解器（纯 Python，无 numpy）。

模型：一组自由点 + 一组几何约束。求解 = 找一组点坐标让所有约束残差为零。
方法：带阻尼的高斯-牛顿（Levenberg-Marquardt），数值雅可比，自带小规模高斯消元。

为什么自己写：OCCT 没有约束求解器，而"AI 直接写约束、机器解出精确几何"
是 CAD 里最该被自动化的那一步 —— 不该让 LLM 去心算三角函数。

坐标：二维 (x, y)，最后由调用方决定投到哪个平面。
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple


class SketchError(ValueError):
    def __init__(self, code: str, msg: str):
        super().__init__(msg)
        self.code = code
        self.msg = msg


# ---------------------------------------------------------------- 向量小工具
def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _norm(a):
    return math.hypot(a[0], a[1])


def _unit(a):
    n = _norm(a)
    if n < 1e-12:
        return (0.0, 0.0)
    return (a[0] / n, a[1] / n)


# ---------------------------------------------------------------- 线性代数
def _gauss(A: List[List[float]], b: List[float]) -> List[float]:
    """部分主元高斯消元，就地解 A x = b（A 为 n×n 方阵）。"""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-14:
            raise SketchError("SOLVER_FAILED", "约束系统奇异（约束互相依赖或信息不足）")
        if piv != col:
            M[col], M[piv] = M[piv], M[col]
        pv = M[col][col]
        for r in range(col + 1, n):
            f = M[r][col] / pv
            if f == 0.0:
                continue
            for c in range(col, n + 1):
                M[r][c] -= f * M[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = M[r][n]
        for c in range(r + 1, n):
            s -= M[r][c] * x[c]
        x[r] = s / M[r][r]
    return x


# ---------------------------------------------------------------- 约束残差
def _pt(v: Sequence[float], i: int) -> Tuple[float, float]:
    return (v[2 * i], v[2 * i + 1])


def _residual(v: List[float], cons: Dict[str, Any], npts: int) -> List[float]:
    c = cons.get("c") or cons.get("type") or ""
    out: List[float] = []

    def P(i):
        i = int(i)
        if i < 0:
            i += npts
        if not (0 <= i < npts):
            raise SketchError("PARAM_INVALID", "constraint refers to point %s (only %d points)" % (i, npts))
        return _pt(v, i)

    def line(key):
        pr = cons.get(key) or cons.get("p")
        if not isinstance(pr, (list, tuple)) or len(pr) != 2:
            raise SketchError("PARAM_INVALID", "%s constraint needs %s:[i,j]" % (c, key))
        return P(pr[0]), P(pr[1])

    if c == "fix":
        i = cons.get("p", cons.get("i"))
        seed = cons.setdefault("_seed_pin", None)
        if seed is None:
            seed = P(i)
            cons["_seed_pin"] = seed
        p = P(i)
        out += [p[0] - seed[0], p[1] - seed[1]]
    elif c == "coincident":
        a, b = line("p")
        out += [a[0] - b[0], a[1] - b[1]]
    elif c == "horizontal":
        a, b = line("p")
        out.append(a[1] - b[1])
    elif c == "vertical":
        a, b = line("p")
        out.append(a[0] - b[0])
    elif c == "distance":
        a, b = line("p")
        out.append(_norm(_sub(b, a)) - float(cons["v"]))
    elif c == "dx":
        a, b = line("p")
        out.append((b[0] - a[0]) - float(cons["v"]))
    elif c == "dy":
        a, b = line("p")
        out.append((b[1] - a[1]) - float(cons["v"]))
    elif c == "parallel":
        a, b = line("p")
        d, e = line("q")
        out.append(_cross(_sub(b, a), _sub(e, d)))
    elif c == "perp":
        a, b = line("p")
        d, e = line("q")
        out.append(_dot(_sub(b, a), _sub(e, d)))
    elif c == "equal":
        a, b = line("p")
        d, e = line("q")
        out.append(_norm(_sub(b, a)) - _norm(_sub(e, d)))
    elif c == "point_on_line":
        i = cons.get("p", cons.get("i"))
        a, b = P(i), None
        pr = cons.get("q")
        if not isinstance(pr, (list, tuple)) or len(pr) != 2:
            raise SketchError("PARAM_INVALID", "point_on_line needs q:[i,j]")
        u = _unit(_sub(P(pr[1]), P(pr[0])))
        out.append(_cross(_sub(a, P(pr[0])), u))
    elif c == "symmetric":
        a, b = line("p")
        d, e = line("q")            # q 是轴的两端
        mid = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
        u = _unit(_sub(e, d))
        out.append(_cross(_sub(mid, d), u))          # 中点在轴上
        out.append(_dot(_sub(b, a), u))             # 对称点连线垂直于轴
    elif c == "angle":
        a, b = line("p")
        d, e = line("q")
        want = math.radians(float(cons["v"]))
        u, w = _unit(_sub(b, a)), _unit(_sub(e, d))
        out.append(math.acos(max(-1.0, min(1.0, _dot(u, w)))) - want)
    else:
        raise SketchError("PARAM_INVALID", f"unknown constraint type {c!r}")
    return out


def solve(points: Sequence[Sequence[float]],
          constraints: Optional[Sequence[Dict[str, Any]]] = None,
          iters: int = 200, tol: float = 1e-10) -> Dict[str, Any]:
    """解一个 2D 约束草图。

    points      初始点 [[x,y], ...]（解算结果从这里出发，所以初始值要"大致对"）
    constraints 约束列表，见模块说明
    返回 {"points": [...], "residual": r, "iterations": n, "solved": bool}
    """
    npts = len(points)
    if npts < 2:
        raise SketchError("PARAM_INVALID", "sketch needs at least 2 points")
    v: List[float] = []
    for i, p in enumerate(points):
        if not isinstance(p, (list, tuple)) or len(p) < 2:
            raise SketchError("PARAM_INVALID", f"bad point {p!r} at index {i}")
        v += [float(p[0]), float(p[1])]
    cons = [dict(c) for c in (constraints or [])]
    nv = len(v)
    if not cons:
        return {"points": [list(_pt(v, i)) for i in range(npts)], "residual": 0.0,
                "iterations": 0, "solved": True}

    lam = 1e-3
    r: List[float] = []
    for _ in range(iters):
        r = []
        for c in cons:
            r += _residual(v, c, npts)
        rn = math.sqrt(sum(x * x for x in r))
        if rn < tol:
            break
        # 数值雅可比
        m = len(r)
        J = [[0.0] * nv for _ in range(m)]
        for j in range(nv):
            h = 1e-7 * max(1.0, abs(v[j]))
            vj = v[j]
            v[j] = vj + h
            rp = []
            for c in cons:
                rp += _residual(v, c, npts)
            v[j] = vj
            inv = 1.0 / h
            for i in range(m):
                J[i][j] = (rp[i] - r[i]) * inv
        # 法方程 (JtJ + lam*diag) dx = -Jt r
        A = [[0.0] * nv for _ in range(nv)]
        g = [0.0] * nv
        for j in range(nv):
            jj = 0.0
            for i in range(m):
                jj += J[i][j] * J[i][j]
            for kk in range(nv):
                s = 0.0
                for i in range(m):
                    s += J[i][j] * J[i][kk]
                A[j][kk] = s
            A[j][j] = jj * (1.0 + lam) + 1e-12
            s = 0.0
            for i in range(m):
                s += J[i][j] * r[i]
            g[j] = -s
        try:
            dx = _gauss(A, g)
        except SketchError:
            lam *= 10.0
            if lam > 1e12:
                raise
            continue
        # 试探步长：残差下降才接受，否则加大阻尼
        cand = [v[i] + dx[i] for i in range(nv)]
        rc = []
        for c in cons:
            rc += _residual(cand, c, npts)
        rcn = math.sqrt(sum(x * x for x in rc))
        if rcn < rn:
            v = cand
            lam = max(lam * 0.3, 1e-12)
        else:
            lam *= 8.0
            if lam > 1e12:
                raise SketchError("SOLVER_FAILED", "约束无法满足（初始形状差太远或约束冲突）")

    r = []
    for c in cons:
        r += _residual(v, c, npts)
    rn = math.sqrt(sum(x * x for x in r))
    return {"points": [[round(_pt(v, i)[0], 9), round(_pt(v, i)[1], 9)] for i in range(npts)],
            "residual": rn, "iterations": iters, "solved": rn < max(tol * 100, 1e-6)}
