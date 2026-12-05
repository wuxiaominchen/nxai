> **⚠️ 未完成（WIP / work in progress）**
> 这个项目**还没做完**：API、spec 格式与几何结果都会变，**不保证向后兼容**，也**不要用于生产或关键设计**。
> 目前状态：101 个建模 op、35 个 MCP 工具、识图链路（图纸 → contract → spec → build）在跑但仍有未闭合项；
> 完整的能力与限制见下文「已知限制」。欢迎围观与提 issue，别当成品用。

# nxai

> **带界面的桌面版**：`python -m nxai.app.main`（PySide6 + three.js 视口 + 本地 HTTP 控制面 :8765）
> **AI 接口手册**（机读，先读这份）：[AI-GUIDE.md](AI-GUIDE.md) — 一台给 AI 直接开的 CAD

> 版本 0.5.0-dev · schema `nxai/1` · 内核 OpenCASCADE 8.0 (OCP) · 操作面 MCP stdio

这份文档写给**要动手建模的 AI**，不是写给人看的介绍。读完它，你应该能在不看任何截图、不问任何人的情况下，把一个零件从零建出来、改到对、导出 STEP。

---

## 0. 它是什么，和 NX 什么关系

本机装了 NX 10 和 NX 12。它们的建模能力在 NXOpen 里是 16 万个方法，其中 44.6% 是 P/Invoke 绑定壳——那是一套**为人手点按钮设计**的 API：要先选到具体的面（Tag），Tag 一改就失效，几何一变就得重修。

nxai 做的事情是：**保留 NX 的建模语义，换掉它的操作方式。**

| | NX | nxai |
|---|---|---|
| 选几何 | Tag / 对象 ID，重建即失效 | 几何指纹（面法向、半径、面积、位置），重建后自动重新匹配 |
| 建模方式 | 交互命令 + 对话框 | 声明式 JSON spec，一次 build 出全部 |
| 失败反馈 | 对话框红字 | 结构化错误码 + 断言检查表 |
| 谁来用 | 人 | AI（也可以人写 JSON） |

几何内核不是自己写的——用的是 OpenCASCADE，和 FreeCAD / CadQuery 同一个内核。所以精度、STEP 交换、B-rep 有效性都是工业级的。

---

## 1. 三十秒接入

启动服务（stdio，不要加任何参数）：

```bash
cd D:/deepsekk AIgzq1
python -m nxai.mcp_server
```

MCP 客户端配置：

```json
{
  "mcpServers": {
    "nxai": {
      "command": "C:/Users/58201/AppData/Local/Programs/Python/Python312/python.exe",
      "args": ["-m", "nxai.mcp_server"],
      "cwd": "D:/deepsekk AIgzq1"
    }
  }
}
```

连上后**第一件事永远是 `cad.describe`**——它返回完整的 op 表、selector 语法、可用 tag。不要凭记忆猜参数名。

---

## 2. 四条铁律

违反任何一条，你都会得到几何错误或者一个看起来对但其实错的零件。

### R1 — 不要「选中」，要「描述」

选择器不是索引，是几何谓词。它每一步都会重新求值，所以**重建后依然有效**。

```json
{"kind": "edge", "where": {"tag": "vertical"}, "pick": "all"}
```

这行的意思是「当前体上所有竖直边」。哪怕你刚改了底板高度、所有边都换了新 ID，它还是能找到正确的四条。

| 错误 | 正确 |
|---|---|
| `{"index": 7}` 硬编码第 7 条边 | `{"where": {"tag": "vertical"}}` |
| 先拓扑再记编号，改尺寸后沿用 | 每步重写选择器，让引擎自己找 |
| 用 `pick: "all"` 然后期望只有一条 | 拿不准就先 `cad.topology` 看命中数 |

### R2 — 一次 build，一个真相

`add_feature` 只改 spec，不碰几何。几何只在 `cad.build` 时从头重算。这意味着：

- 任何时候 `cad.spec` 拿到的都是权威设计意图，`cad.measure` 拿到的是权威几何。
- 想试参数？`set_params` → `build` → `measure`，不满意 `set_params` 回去。spec 里不留脏数据。
- **报错时不要慌**：build 失败会回退到上一个成功的体，`res.error` 告诉你哪一步、为什么。

### R3 — 就地特征不参与合并

这是最容易踩的坑，也是 nxai 和「一堆布尔运算」的根本区别。

| op | 语义 | 返回的是 |
|---|---|---|
| `primitive` `extrude` `revolve` | 新建实体 | 一个新体（默认与已有体 unite） |
| `fillet` `chamfer` `shell` `hole` `pattern` | **就地修改** | 改完的整体（不再合并） |

如果你给一个 `hole` 又写 `"boolean": {"op": "unite"}`，引擎会忽略它——否则刚挖的孔会被填回去。这是刻意设计，不是 bug。

### R4 — 用断言代替眼睛

你看不见模型。所以每个关键特征都挂断言，让引擎替你验：

```json
"assertions": [
  {"kind": "bbox", "expected": [60, 40, 12], "tol": 0.05},
  {"kind": "volume", "expected": 28800, "tol": 50},
  {"kind": "face_count", "expected": 6, "tol": 0},
  {"kind": "watertight", "expected": true}
]
```

断言失败会抛 `VERIFY_FAILED` 并**回退该步**，你能立刻知道是哪一步的哪个量不对，而不是等到导出才发现。

`volume` 最好自己先算一遍（长方体减去孔的体积）。`expected: 0` + `tol: 1e9` 是「先看看实际值」的写法，看一次之后请填真值。

---

## 3. 工具表

全部 16 个，前缀 `cad.`。返回统一是 `{ok: true, data: {...}}` 或 `{ok: false, error: {code, message}}`。

### 会话与文件

| 工具 | 参数 | 说明 |
|---|---|---|
| `cad.ping` | — | 健康检查，返回内核名、支持 op、是否有模型 |
| `cad.describe` | — | **必读**：完整 op / selector / tag 语法 |
| `cad.new` | `name` | 新建空 spec |
| `cad.load` | `path` | 从 JSON 文件载入 spec |
| `cad.save` | `path` | 存 spec（不含几何） |

### 编辑 spec

| 工具 | 参数 | 说明 |
|---|---|---|
| `cad.spec` | — | 返回当前完整 spec |
| `cad.add_feature` | `feature`, `insert_at?` | 追加一个特征 |
| `cad.update_feature` | `id`, `op?`, `params?`, `boolean?`, `assertions?` | 替换整个特征定义（只改参数用 `cad.set_params`） |
| `cad.set_params` | `id`, `params` | 只改参数（最常用） |
| `cad.remove_feature` | `id` | 删特征 |
| `cad.undo` | `count?` | 回退最后 N 个特征（可 `cad.redo` 找回） |
| `cad.redo` | — | 重做最近一次 undo 回退的特征 |

### 几何

| 工具 | 参数 | 说明 |
|---|---|---|
| `cad.build` | — | **重算全部几何**，返回每步耗时/note/断言表 |
| `cad.topology` | `kind?`, `where?`, `limit?` | 列出当前体的面/边及其几何属性——写选择器前先用它 |
| `cad.measure` | — | 体积/面积/包围盒/质心/面数/边数 |
| `cad.verify` | `assertions?` | 对当前体跑断言，不改 spec |
| `cad.export` | `path`, `format` | 导出 `step` 或 `stl` |

---

## 4. 建模范式（照这个顺序走）

```
① cad.new {name}
② cad.add_feature  primitive         ← 先出个毛坯
③ cad.build                          ← 确认毛坯对了（加 bbox 断言）
④ cad.topology {}                    ← 看实际有哪些面/边、tag 分布
⑤ cad.add_feature  {op:fillet,...}   ← 用 ④ 看到的谓词写选择器
⑥ cad.build                          ← 每加一个特征就 build 一次
⑦ cad.measure                        ← 核对体积
⑧ cad.export {path, format}
```

**为什么每步都 build**：build 只要几十毫秒，而带着错误几何继续建模要花十倍时间排查。

### 决策点：选择器写不出来时

```
cad.topology 返回空 / 命中数不对
  ├─ 先确认已经 build 过（没 build 就没有拓扑）
  ├─ 看 tag 分布：vertical / horizontal / top / bottom / cyl / planar / circular
  ├─ 加数值约束：radius: 4.5 或 area_min: 100
  └─ 还是不行 → pick: "largest" / "smallest" 兜底，再用断言验
```

### 决策点：报 AMBIGUOUS_REF

选择器命中了多个但你要一个。两种解：① 加 `where` 条件收窄；② 明确写 `pick: "all"` 然后接受列表（fillet/chamfer/shell 天然支持列表）。

---

## 5. NX 操作对照

| NX 里的名字 | nxai 写法 |
|---|---|
| 长方体 / 圆柱 / 球 / 圆锥 | `primitive` + `type: box\|cylinder\|sphere\|cone` |
| 拉伸（Extrude） | `extrude` + `profile: [[x,y],...]` + `distance` |
| 回转（Revolve） | `revolve` + `profile` + `axis_point/axis_dir/angle_deg` |
| 边倒圆（Edge Blend） | `fillet` + `edges` 选择器 + `radius` |
| 倒斜角（Chamfer） | `chamfer` + `edges` + `distance` |
| 抽壳（Shell） | `shell` + `faces`（要挖掉的面）+ `thickness` |
| 孔（Hole） | `hole` + `diameter` + `depth: through\|数值` + `type: simple\|counterbore\|countersink` |
| 布尔求和/求差/求交 | `boolean` + `op: unite\|subtract\|intersect` |
| 阵列特征（Pattern Feature） | `pattern` + `kind: linear\|circular\|mirror`（默认阵列上一步的形状） |
| 阵列几何体 | `pattern` + `target: body` |
| 测量体 | `measure` |
| 导出 STEP | `export` + `format: step` |

---

## 6. 错误码 → 立刻做什么

| code | 含义 | 你的动作 |
|---|---|---|
| `NO_PART_OPEN` | 还没有模型 | `cad.new` 或 `cad.load` |
| `PARAM_INVALID` | 参数缺/类型错 | 看 `message` 里点名的键；先 `cad.describe` |
| `REF_NOT_FOUND` | 选择器零命中 | 先 `cad.build`，再 `cad.topology` 看实际几何 |
| `AMBIGUOUS_REF` | 命中多个 | 收窄 `where`，或显式 `pick: all` |
| `GEOM_FAILED` | 内核拒绝（自交/退化/空结果） | 换尺寸（倒圆半径过大最常见）、拆成两步 |
| `VERIFY_FAILED` | 断言不过 | 看 `checks` 里 pass:false 那条的 expected/actual |
| `INTERNAL` | 未预期异常 | 把 message 反馈，不要重试同样参数 |

**倒圆失败的头号原因是半径超过相邻面尺寸**。R8 倒在一块 12 厚的板四角没问题，倒在一块 10 宽的窄边就会炸。

---

## 7. 能力边界（别浪费时间试）

**已有**：实体布尔、拉伸、回转、倒圆、倒角、抽壳、简单/沉头/锥沉孔、线性/圆周/镜像阵列、几何指纹选择、逐特征断言、STEP/STL 导出。

**没有**（写 spec 前先确认需求不落在这里）：

- 扫掠（Sweep）、放样（Loft）、螺旋——曲面类建模整体没做
- 曲面偏置、桥接面、N 边面
- 装配体、约束、干涉检查
- 工程图、公差标注、GD&T
- 参数表达式（`d1 = d2 * 2`），目前全是字面量
- 特征回滚到任意点（只能删最后一个 / 删指定 id）

缺口不是设计缺陷，是**还没写**。内核（OCCT）全都有，加 op 即可。

---

## 8. 文件布局

```
nxai/
  schema.py      spec 的解析与校验（ModelSpec / Feature / Selector / Assertion）
  select.py      几何指纹索引（TopoIndex.resolve）—— R1 的实现
  engine.py      特征流水线（_apply / _hole / pattern 语义）—— R2 R3 的实现
  kernel/
    base.py      内核抽象接口
    occt.py      OCCT 8.0 绑定（唯一实现）
  cli.py         build / topo / verify / init 四个命令
  mcp_server.py  16 个 MCP 工具
  examples/
    bracket.json 支架：长方体 → 四角倒圆 → 三孔 → 凸台
    flange.json  法兰：L 形轮廓回转 → 中心孔 → 螺栓孔 → 6 圆周阵列
```

命令行验证（不经过 MCP）：

```bash
python -m nxai.cli build nxai/examples/bracket.json --out out/bracket.step
python -m nxai.cli topo  nxai/examples/bracket.json
```

---

## 9. 已验证的事实

| 零件 | 特征链 | 结果 |
|---|---|---|
| bracket | box 60×40×12 → 4×R8 → Ø18 通孔 → 2×Ø6 → Ø24 h8 凸台 | 16 面 / 52 边，体积 28027.65（理论 28027.9），STEP 47.2 KB |
| flange | XZ 轮廓 360° 回转 → Ø60 中心孔 → Ø9 螺栓孔 → 6 圆周阵列 | 17 面，体积 85468.22，STEP 78.3 KB |
| MCP 链路 | new → add×3 → build → measure → undo → rebuild → export | 全通，54824.07 / 59536.46，STEP 32 KB |

体积对得上理论值，说明孔真的挖掉了、圆角真的减材料了——这类「看起来对」的错误（布尔合并把孔填回去）已经在本机踩过并修好。

---

## 10. 一句话总结

**你写设计意图（JSON spec），引擎负责每次都把它算成正确的几何，选择器保证改参数后引用还能对上。** 你不需要看模型，只需要看 `measure` 和 `checks`。

---

## 11. 双内核：同一个 spec，两个后端

nxai 的 spec 与 engine 不绑定内核。目前有两个实现：

| 内核 | 文件 | 需要什么 | 状态 |
|---|---|---|---|
| OCCTKernel | `nxai/kernel/occt.py` | 只装 `cadquery-ocp` | **可用**，两个示例零件全通 |
| NXKernel | `nxai/nx_kernel.py` | NX 正在运行 + NX 里跑着 `x_server`（10→9527 / 12→9528） | 通道与测量/拓扑/布尔已实现；builder 类 op 待标定 |

切换内核：

```python
from nxai.engine import Engine
from nxai.kernel.occt import OCCTKernel
from nxai.nx_kernel import NXKernel

k = NXKernel(nx_version="12")     # 或 OCCTKernel()
res = Engine(k).build(spec)
```

### NX 后端为什么这样设计

NXOpen 有一个硬约束：**对象只能在 NX 主线程上造、也只能在主线程上用**。所以 NX 里的桥必须是

```
后台线程收 socket ──► Queue ──► NX 主线程 Q.get() 执行 NXOpen ──► 原路回 JSON
```

（`nx-interface/x_server.py` 就是这么写的；`nx_server.py` 结构相同。）

NXKernel 只做两件事：把 op 翻成一段在 NX 里执行的 Python，把结果 JSON 解回来。
所有几何判断（选择器匹配、断言、特征顺序）仍在 engine 这一层，所以**换内核不换语义**。

### 现状与标定

```bash
python -m nxai.nx_probe            # NX 10 (9527)
python -m nxai.nx_probe 9528       # NX 12
```

| op | NX 后端 | 说明 |
|---|---|---|
| ping / session / exec | 已实现 | 通道自检 |
| box / cylinder | 已实现 | `UF.Modl.CreateBlock1` / `CreateCylinder1` |
| boolean | 已实现 | `UF.Modl.Boolean`，原地修改 target |
| hole | 已实现 | 由 cylinder + subtract 组合（同 OCCT 后端） |
| measure / topo | 已实现 | `AskBoundingBoxExact` / `AskMassProps3d` / `AskBodyFaces` + `AskFaceData` |
| export (step) | 已实现 | `UF.Step.WriteStep214File` |
| fillet / chamfer / shell / extrude / revolve / pattern | **显式抛 `NX_OP_UNSTABLE`** | NX10 与 NX12 的 builder 签名不同，必须在真 NX 上逐条标定 |

最后一行是刻意的：**通道没标定过就返回一个看起来成功的结果，比直接报错危险得多**。
NX 没开时 NXKernel 会返回 `NX_BRIDGE_UNAVAILABLE`，不会假装建模成功。

---

## 12. 自检命令

```bash
python -m nxai.cli build nxai/examples/bracket.json --out out/bracket.step
python -m nxai.cli build nxai/examples/flange.json  --out out/flange.step
python tests/test_mcp_e2e.py            # 走完整 MCP stdio 会话
```
