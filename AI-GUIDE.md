# nxai — AI 可读接口手册

> 这份文件是写给 **AI agent** 读的，不是给人读的说明书。
> 读完之后你应该能**不看源码**就驱动 nxai 建出零件。
> 版本：0.2 ｜ 更新：2026-12-01 ｜ 内核：OCCT 8 ｜ 界面：PySide6 + three.js

---

## 0. 30 秒上手

如果你只有 60 秒，按这个顺序做：

1. 起软件：`D:\deepsekk AIgzq1\nxai` 目录下 `python -m nxai.app.main`（GUI 会自己开 HTTP 控制面）。
2. 按 **F9**（或点工具栏「网络」）打开控制面，然后 `GET http://127.0.0.1:8765/api/health` 确认 `ok:true`。
3. `POST /api/spec` 丢一个 spec（见 §4），带 `{"build": true}`。
4. 读返回里的 `volume / bbox / faces / edges` 判断对不对。
5. 不对就 `POST /api/build` 重试、或改 spec 再 POST。

**不要用截图判断几何对不对。用 measure 的数字判断。**

---

## 1. 这是什么

nxai 是一个**参数化 CAD 软件**，和 NX / SolidWorks 同类，但所有操作面都朝 AI 打开：

| 层 | 技术 | 说明 |
|---|---|---|
| 几何内核 | OCCT 8（cadquery-ocp） | B-Rep 实体，STEP/STL 导出 |
| 特征引擎 | 纯 Python | spec → 重放 → 断言 → 拓扑索引 |
| 视口 | three.js（WebGL） | 三角化后渲染，边线叠加 |
| 界面 | PySide6 | 特征树 / 参数面板 / AI 面板 / 日志 |
| 智能 | 任意 OpenAI 兼容模型 | 自然语言 → spec |
| 控制面 | 本地 HTTP + MCP | 外部 AI 直接接管 |

**核心设计取舍：没有 Tag，只有几何谓词。**
NX 给你一个整数 Tag，几何一变就失效，AI 拿到的编号永远是过期的。
nxai 每一步重建一份 `TopoIndex`（面/边 + 面积/半径/法向/质心 + 语义标签），
selector 在这份索引上做**数据查询**，因此"第 3 个面"这种脆弱引用根本不存在。

---

## 2. 三种驱动方式，选哪个

| 场景 | 用哪个 | 为什么 |
|---|---|---|
| 外部 AI 全权接管（推荐） | **HTTP**（§8） | 无状态、能 curl、能并发、返回结构化 |
| 已经在 MCP 生态里（DSH/Claude Desktop） | **MCP**（§9） | 16 个 `cad.*` 工具，参数已校验 |
| 人在看、边聊边改 | **GUI**（§2.1） | 特征树 + 参数 JSON + AI 面板 |

### 2.1 GUI 里有什么
- 工具栏：新建/打开/保存 · 构建(F5) · 适配(F)/前/上/右/等轴 · 线框(W) · 添加特征 · 导入 · 检查 · **网络(F9)** · AI 设置
- 存盘：**保存**（Ctrl+S）按上次的格式直接覆盖；**另存为…**（Ctrl+Shift+S）的「保存类型」下拉可选
  "nxai 特征图(*.json)" / "STEP(*.step *.stp)" / "STL(*.stl)" / "BREP(*.brep)" / "IGES(*.igs *.iges)"。
  后缀优先于下拉（手打 .step 就按 STEP 写）。**只有存 json 才更新文档路径**，导出几何不会改它，
  所以 Ctrl+S 永远安全地存特征图；几何要反复导就用「文件 → 导出…」。
  （**添加特征** 有 95 个 op 的模板，含「约束草图」与「O 形圈槽」—— 选完直接改右侧 JSON 数值再构建）
  （**导入** = 选 STEP/IGES/BREP 追加一条 import 特征；**检查** = 跑一遍几何体检，结果写进日志与状态栏；
  **网络** = 一键起停本地 HTTP 控制面，按钮显示 `网络·开`/`网络·关`，状态栏右下角同步显示端口或「关（不占端口）」）
- 左：特征树（右键 = 上移/下移/删除/添加）
- 中：三维视口（左键转、中键/右键平移、滚轮缩放）
- 右：`参数` tab（选中特征后直接改 JSON → 应用修改并重建）、`AI` tab（自然语言 → spec）
- 下：执行日志（每步 ok/耗时）+ 状态栏（体积 / bbox / 面数 / 边数）

---

## 3. 启动、端口、配置

```powershell
cd "D:\deepsekk AIgzq1"
python -m nxai.app.main          # 需要 Python 3.12 + PySide6 + cadquery-ocp
```

- HTTP 端口默认 **8765**，被占用时自动往 8766…8776 试；实际端口看启动日志、状态栏或 `/api/health`。**先按 F9 才有端口。**
- 配置：`%USERPROFILE%\.nxai\config.json`
  ```json
  {"base_url":"https://api.deepseek.com","api_key":"sk-...","model":"deepseek-chat","port":8765,
   "auto_serve":false,"serve_http":false}
  ```
- **启动一律不监听端口**：`auto_serve` 默认 `false`，所以每次打开软件都是零端口（不占网络）。要用 HTTP 就按 **F9** 或点工具栏「网络」，用完再按一次即释放；`serve_http` 只是记录当前状态，不影响下次启动。
- **关闭软件即自动停网络**：点 X、Alt+F4、菜单「退出」都会先 `shutdown + server_close + 线程回收`再退出，端口立刻释放（并有 `aboutToQuit` 兜底）。实测关窗后 8765 立即查不到监听。
- 想让某次「启动即开」，把 `auto_serve` 设成 `true`。
- 关了 HTTP 时：GUI、MCP（`cad.*`，进程内直连几何内核）、STEP/STL 导出全都照常，只是没有 `http://127.0.0.1:8765` 那套 REST 入口。
- 只监听 `127.0.0.1`，不对外网开放。

---

## 4. spec 数据模型（唯一真相）

```json
{
  "schema": "nxai/1",
  "name": "bracket",
  "units": "mm",
  "features": [
    {
      "id": "f01",
      "op": "primitive",
      "label": "base plate",
      "params": {"type": "box", "origin": [-30,-20,0],
                 "dims": {"length": 60, "width": 40, "height": 12}},
      "boolean": {"op": "unite"},
      "assertions": [{"kind": "volume", "expected": 28800, "tol": 50}],
      "suppressed": false
    }
  ],
  "assertions": []
}
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `name` | 否 | 零件名，默认 `unnamed` |
| `units` | 否 | `mm`（默认）或 `inch` |
| `features[]` | 是 | 顺序即执行顺序，**顺序错了结果就错了** |
| `f.id` | 否 | 缺省 `f01,f02…`；**同 spec 内不可重复** |
| `f.op` | 是 | 见 §5 |
| `f.params` | 视 op | 见 §5 |
| `f.boolean` | 否 | `{"op":"unite|subtract|intersect","target":selector}` |
| `f.assertions` | 否 | 这一步之后立刻校验，失败**回滚到上一步** |
| `f.suppressed` | 否 | true = 跳过这一步（调试用） |
| `assertions[]` | 否 | 全局断言，建完最后跑 |

坐标系：**右手系，Z 向上，单位 mm**。

---

## 5. op 全表

95 个 op（51 新建 + 44 就地），分两类。**判断标准只有一条：它是在造新的实体，还是在改已经存在的实体。**

### 5.1 A 类：新建实体（默认自动并入当前 body）

| op | 关键 params | 行为 |
|---|---|---|
| `primitive` | `type`=`box|cylinder|sphere|cone`；box 用 `origin`+`dims{length,width,height}`；圆柱用 `diameter`/`radius`+`height`+`origin` | 新建实体。box 的 origin 是**最小角点** |
| `extrude` | `profile:[[x,y],...]`、`plane`=`XY|XZ|YZ`、`distance`、可选 `offset`（起点：数字沿拉伸方向或 [x,y,z]）、`draft_deg`（拔模角，>0 沿拉伸方向收窄）、`symmetric`（对称拉伸） | 2D 闭合轮廓拉伸；拔模用「轮廓内偏+放样」实现，内偏量 = distance·tan(draft)；收缩超过局部半径会报 `GEOM_FAILED: draft offset too large` |
| `revolve` | `profile`、`plane`、`axis_point`、`axis_dir`、`angle_deg` | 轮廓绕轴旋转 |
| `torus` | `center`、`main_radius`(中心到管心)、`tube_radius`(管半径)、`axis` | 圆环 |
| `tube` | `origin`、`outer_diameter`、`inner_diameter`、`height` | 空心管（内孔已自动挖通） |
| `prism` | `origin`、`sides`、`radius`(外接圆)、`height`、`angle_offset_deg` | 正多边形柱（六角柱=6） |
| `gear` | `center`、`teeth`(≥6)、`module`(模数)、`thickness`、`pressure_angle_deg?`(默认20)、`bore?`(中心孔直径，0=无)、`teeth_profile?`(每齿采样点，默认10) | **真渐开线齿轮**：齿根圆/基圆/齿顶圆按标准公式，渐开线展开角 `inv(r)=tan(acos(rb/r))-acos(rb/r)`，齿顶半角 `half+inv(ra)-invp`。齿数多会显著变慢（20 齿约 1~2s，面数 ~540） |
| `helix` | `center`(轴线起点)、`radius`(中径半径)、`pitch`(螺距)、`turns`(圈数)、`wire_diameter`(线径)、`handed?`=`right|left`、`segments_per_turn?`(默认48) | 螺旋弹簧（沿螺旋路径扫掠圆截面）。体积比理论值高约 3.5%，源于截面多边形化。`segments_per_turn` 调小会让路径太粗、与大面数实体布尔时退化，**别小于 32** |
| `rib` | `p0`、`p1`、`height`(沿 +Z)、`thickness` | 直筋板：p0→p1 一条线按厚度加宽后沿 Z 拉伸。给两端点即可，不用自己造四边形 |
| `sweep` | `profile:[[u,v],...]`、`path:[[x,y,z],...]`、`closed?`、`corner_radius?`、`corner_segments?` | 任意截面沿折线路径扫掠，`corner_radius` 给拐角补真圆弧。**截面尺寸必须小于最小弯曲半径**，否则自交失败 |
| `pipe` | `path`、`diameter`、`segments?`(默认16)、`corner_radius?` | 圆管沿路径（`sweep` 的圆截面糖） |
| `loft` | `sections:[{profile,plane?,offset?}]` 或 `[[u,v],...]`、`ruled?` | 多截面放样成实体。各截面不要交叉、朝向要一致 |
| `sketch` | `points:[[x,y],...]`、`constraints:[{c,p,q?,v?},...]`、`arcs?:[{from,to,center}]`、`plane`、`height`、`symmetric?` | **唯一带约束求解的 op**：你只写“水平/垂直/长度/平行”，求解器（LM + 数值雅可比，`nxai/sketch.py`）算出点坐标再拉伸。约束 13 种，见下 |
| `hex_nut` | `position`、`across_flats`(对边距 AF)、`height`、`chamfer?`、`bore?`(中心孔直径，0=不开) | 六角螺母毛坯：六棱柱（外接圆 R=AF/√3）+ 上下 12 条水平边倒角 + 可选中心通孔。**内螺纹再补一个 `thread type=internal` 上去** |
| `shaft` | `center`(第一段底面圆心)、`segments:[{diameter,length},...]`(沿 +Z 依次相接)、`fillet?`(所有圆形棱边倒圆) | **阶梯轴**：一次给出全部分段直径与长度，自动逐段 fuse；`fillet` 给台阶根圆角。车削件首选它，别堆一串 `primitive` |
| `bolt` | `center`(杆底心)、`shaft_diameter`、`shaft_length`、`head_across_flats`(六角头对边距)、`head_height`、`chamfer?` | 六角头螺栓毛坯：杆沿 +Z、六角头接在杆顶端（R=AF/√3、30° 相位）。要螺纹再加 `thread`，要通孔加 `hole` |
| `plate_holes` | `corner`(最小角点)、`length`/`width`/`height`、`rows`/`cols`、`diameter`、`margin?`(默认12)、`spacing?`(给了就按间距排) | **孔阵板**：一次生成带规则孔阵的矩形板，孔自动钻穿。比「板 + 6 个 hole + pattern」少写 8 个特征 |
| `pulley_v` | `center`、`outer_diameter`、`width`、`bore?`、`grooves`(槽数)、`groove_pitch`、`groove_depth`、`angle_deg?`(默认38) | **多槽 V 带轮**：剖面按 V 角算出槽顶宽再 revolve，中心孔单独减。槽深必须小于半径、多槽总宽必须落在轮宽内 |
| `timing_pulley` | `center`、`pitch`(带节距)、`teeth`(>=5)、`belt_width`、`groove_depth`(齿高)、`tooth_ratio?`(0.5)、`bore?` | **同步带轮**：节圆 rp=pitch/(2sin(π/z))，梯形齿沿圆周均布。`tooth_ratio` 是齿顶占节距的比例 |
| `bend_plate` | `origin`、`length`、`width`、`thickness`、`bend_height`、`bend_at?`(x-) | **L 形折弯板**：底板 + 一条边上的竖板。`bend_at` 选 `x-`/`x+`/`y-`/`y+` |
| `rib_net` | `origin`、`length`、`width`、`plate_thickness`、`rib_height`、`rib_thickness`、`pitch` | **网格筋板**：底板 + X/Y 双向交叉短筋，两向筋各自居中排布 |
| `dome` | `center`、`diameter`、`height` | **球冠凸台**：圆弧剖面绕 +Z 旋转。`height` 大于半径时是超半球 |
| `spline_shaft` | `center`(底心)、`major_diameter`(键顶圆)、`minor_diameter`(键根圆)、`length`、`splines?`(6) | **矩形花键轴**：n 键沿圆周均布，一次拉伸成多边形轮廓。键数>=3，键根必须小于键顶 |
| `ratchet` | `center`、`outer_diameter`、`thickness`、`teeth`、`tooth_depth?`(半径25%)、`bore?`、`handed?`(right) | **单向棘轮**：沿圆周爬坡、径向跳回。`handed` 决定棘向（right=逆时针爬坡） |
| `sprocket` | `center`、`pitch`(链条节距)、`teeth`(>=5)、`roller_diameter`、`thickness`、`bore?` | **滚子链链轮**：节圆 rp=pitch/(2sin(π/z))，齿沟/齿顶圆弧近似齿形 |
| `cooling_fin` | `corner`(基板最小角点)、`length`、`width`、`base_height`、`fin_height`、`fin_thickness`、`fin_pitch`、`direction?`(x) | **散热片组**：基板 + 等距薄片。`fin_pitch` 必须大于 `fin_thickness` |
| `gusset` | `origin`(直角顶点)、`leg_x`(水平边长)、`leg_z`(竖直边长)、`thickness`(沿 +Y) | **三角角撑筋**：直角三角形剖面拉伸，体积恒为 0.5×leg_x×leg_z×thickness |
| `rack` | `origin`(最小角点)、`length`(沿X)、`width`(沿Y)、`height`、`module`、`teeth`、`pressure_angle_deg?`(20) | **齿条**：底部实体 + 顶部梯形齿一次拉伸。齿高 = 模数、齿根高 = 1.25×模数，所以 `height` 必须大于 2.25m；`teeth×π×m` 别超过 `length` |
| `bushing` | `center`(底心)、`outer_diameter`、`inner_diameter`、`length`、`flange_diameter?`、`flange_thickness?` | **法兰衬套**：通孔筒 + 底端法兰盘。内径必须小于外径，法兰厚大于 0 才加法兰 |
| `worm` | `center`、`diameter`(齿顶圆)、`length`、`module`、`starts?`、`handed?`、`sections_per_turn?` | **蜗杆**：牙根圆柱 + 螺旋牙实体。牙高 2.2×模数、轴向齿距 π×m×starts，面数上千，单件 2s 量级 |
| `sheet` | `points:[[x,y,z],...]`、`closed?` | **曲面片体**：点列围成平面片。产片体（faces>0、volume≈0、solids=0） |
| `ruled_surface` | `curve_a`、`curve_b`（两串点列） | **直纹面**：两条曲线之间直线过渡。条数不必相同 |
| `loft_surface` | `curves:[点列,...]`(≥2)、`ruled?` | **通过曲线组**：多截面放样成片体 |
| `n_side_patch` | `boundary`（点列）、`closed?` | **N 边曲面**：任意闭合边界铺一张片 |
| `bridge_surface` | `curve_a`、`curve_b`、`steps?`(6) | **桥接曲面**：两曲线之间插值过渡。两条曲线**点数必须相等**，不等先重采样 |
| `revolve_surface` | `profile:[[r,z],...]`、`plane`、`axis_point`、`axis_dir`、`angle_deg?` | **旋转曲面**：剖面绕轴只转出壳（不出实体）。剖面要贴轴线起笔 |
| `sweep_surface` | `profile:[[u,v],...]`、`path`、`corner_radius?`、`corner_segments?` | **扫掠曲面**：开口截面沿路径扫出片体 |
| `curve_offset` | `points`、`plane`、`distance`、`closed?` | **偏置曲线**：折线在指定平面内按前后段平均法向偏移 |
| `curve_bridge` | `curve_a`、`curve_b`、`samples?`(12) | **桥接曲线**：三次 Hermite 在两端点间过渡，端点切向取各自端段方向 |
| `curve_spline` | `points`、`closed?` | **样条曲线**：过点采样成折线（Catmull-Rom；OCP 未导出 TColgp 点数组，构造不了 Interpolate）。可直接拿去 sweep |
| `curve_project` | `points`、`direction`、`target?` | **投影曲线**：沿方向投到目标面上 |
| `curve_trim` | `points`、`plane{point,normal}`、`keep` | **修剪曲线**：按平面切断 |
| `curve_split` | `points`、`at`(0..1 或顶点序号) | **分割曲线**：切成两段，两段并进 compound |
| `curve_isect` | `a`、`b` | **相交曲线**：两个形状的交线，片体/实体都行 |
| `jog` | `origin`、`length`、`width`、`thickness`、`step_height`、`step_at?`、`direction?` | **Z 形台阶板**：下板 + 竖板 + 上板三块 fuse。`step_at` 限 0.05~0.95 |
| `mesh_import` | `path`(STL)、`unit_scale?` | **网格导入**：读 STL 成片体并缝合。网格不是实体，布尔前先想清楚 |
| `text_solid` | `text`、`position`(`center`)、`height`、`depth`、`font?`、`font_index?`、`char_spacing?`、`angle_deg?`、`align?` | **凸字**：系统字体真出轮廓（fontTools 读 TTF，二次贝塞尔离散成折线 → 建面 → 拉伸）。中文可用，一个汉字约 100~200ms；含内环的字（回/国/四）孔会正确挖出来 |
| `import` | `path`(STEP/STP/IGES/IGS/BREP)、`unit_scale?`、`heal?` | **外部模型入口**：读 STEP/IGES/BREP 进 body（走 `STEPControl_Reader`/`IGESControl_Reader`/`BRepTools.Read`）。`heal:true` 会先跑 `ShapeFix_Shape` 修形；`unit_scale` 做整体缩放（inch→mm 填 25.4） |

A 类默认 `unite` 进当前 body；要挖材料就显式写 `"boolean":{"op":"subtract"}`。

### 5.2 B 类：就地修改（返回的已经是"改完的整体"，**绝不能再写 boolean**）

| op | 关键 params | 行为 |
|---|---|---|
| `boolean` | `op`=`unite|subtract|intersect`、可选 `target`(selector) | 手动布尔，只在对 body 整体做运算时用 |
| `text_engrave` | `text`、`position`(`center` 或面高度)、`height`、`depth`、`font?`、`angle_deg?`、`align?` | **刻字**：沿 -Z 从 `position.z` 往下刻 `depth`，刀具多伸 1mm 保证切穿，**自动 subtract** |
| `poly_pocket` | `sides`、`across_flats`(对边距)、`depth`、`position?`(`center`)、`rotation_deg?`(默认 30) | **正多边形槽**：六角螺母槽、四方沉台。刀具沿 -Z 从槽口下切，自动 subtract |
| `offset_surface` | `distance` | **片体偏置**：沿法向平移。面积不变是对的，判断成功看 bbox 有没有动 |
| `trim_surface` | `plane{point,normal}`、`keep`（`+` 或 `-`） | **片体裁剪**：按平面切掉一侧 |
| `move_face` | `faces`(selector)、`distance` | **同步建模-移动面**：沿该面**自己的外法向**扫厚度再加/减料，正=加料、负=减料。多选面逐面取法向 |
| `delete_face` | `faces`(selector) | **同步建模-删除面**：删面并自动补面，删孔壁等于把孔填平 |

| `fillet` | `edges`(selector)、`radius`(数字，或 `[r_start, r_end]` 变半径) | 边倒圆。变半径**只适合开放边**（整圈圆边首尾同点会退化失败），失败了就退回定半径 |
| `chamfer` | `edges`(selector)、`distance` | 倒斜角 |
| `shell` | `faces`(selector)、`thickness` | 抽壳（选中的面被挖掉） |
| `hole` | `position`=`[x,y,z]` 或 `"center"`、`diameter`、`depth`(数值=从 `position` 沿 -Z 往下挖的深度，或 `"through"`)、`type`=`simple|counterbore|countersink` | 打孔，**自动 subtract** |
| `pocket` | 同 `hole`；矩形腔写 `type`=`rect` + `length`/`width`；六角腔写 `type`=`hex` + `across_flats`(对边距) | 圆腔/矩形腔/六角腔，自动 subtract |
| `boss` | `position`、`diameter`(底径)、`height`、`shape`=`round\|hex\|polygon`、`draft_deg`、`top_fillet` | 凸台：顶面长圆柱/棱柱，可带拔模锥度与顶端圆角 |
| `centerhole` | `position`、`diameter`、`angle_deg`(默认118)、`depth` 或 `through`、`chamfer_d` | 轴端中心孔：圆柱段 + 钻尖锥（+可选护锥） |
| `taphole` | `position`、`diameter`(公称)、`pitch`、`depth` 或 `through`、`tap_diameter` | 螺纹孔：底孔 + 内螺纹一次完成 |
| `oring` | `position`、`main_radius`(槽中径 R)、`width`(槽宽 w)、`depth`、`axis`=`[0,0,±1]` | O 形圈槽：管状环刀沿 −Z 切一圈。**只支持 ±Z 轴向**，斜面上先 `transform` 摆正；要求 `R-w/2>0` |
| `groove` | `position`、`width`(沿 Z，精确)、`depth`、`diameter?`(轴径，省略取 bbox 水平尺寸) | 轴用**环槽**（挡圈槽/退刀槽）：外柱减内柱得到的环刀，宽度不会多切上下。`depth` 必须小于半径 |
| `tee_slot` | `position`、`top_width`(上窄段宽)、`depth`(上窄段深)、`bottom_width`(下宽段宽，必须更大)、`bottom_depth`(下段底深，必须更深)、`length?`、`direction?` | **机床 T 型槽**：上窄下宽两段合成一把刀。`bottom_depth` 大于板厚时下段会被裁掉，给合理值 |
| `dovetail` | `position`、`top_width`(槽口宽)、`bottom_width`(槽底宽，必须更大)、`depth`、`length?`、`direction?` | **燕尾槽**：梯形剖面挤出后当刀切。底比口宽才是燕尾 |
| `flats` | `position`(扁位段中心)、`diameter?`、`across_flats`(最终对边距)、`length?`(沿 Z，省略取高的 35%)、`angle_deg?` | **扳手扁位**：两侧各削一刀。`across_flats` 是切削后的成品对边距，**不是每边削量** |
| `arc_slot` | `position`(槽所在高度中心)、`radius`(弧半径)、`width`、`depth`、`start_deg`、`end_deg`、`segments?` | **弧形槽（腰形弧）**：矩形截面沿圆弧扫掠后 Cut，绕 +Z。`end_deg` 必须大于 `start_deg` |
| `internal_gear` | `position`(孔口中心)、`teeth`(>=6)、`module`、`depth`(沿 -Z 深)、`pressure_angle_deg?`(20) | **内齿圈**：拿同参数的外齿轮当刀具减掉。要求已有 body；`position` 省略时用 bbox 中心 + 顶面 |
| `spline_hub` | `position`(孔口中心)、`major_diameter`、`minor_diameter`、`depth`、`splines?`(6) | **内花键孔**：拿同参数的花键轴当刀具减掉。要求已有 body |
| `honeycomb` | `corner`(板最小角点)、`length`、`width`、`height`、`cell_size`(格边长)、`wall?`(1) | **蜂窝孔板**：正六边形孔阵，行距 1.5×s、列距 √3×s、奇偶行错半格；放不下的边缘格自动跳过 |
| `louver` | `corner`(框最小角点)、`length`、`width`、`height`、`frame?`(5)、`blades?`(6)、`blade_thickness?`(1.5)、`angle_deg?`(30) | **百叶窗**：矩形外框挖空 + 一排绕 X 轴倾斜的叶片，叶片两端插进框壁所以整体是一个实体 |
| `gear_helical` | `center`、`teeth`、`module`、`thickness`、`pressure_angle_deg?`(20)、`bore?`、`helix_angle_deg?`(20)、`layers?`(8)、`handed?`(right) | **斜齿圆柱齿轮**：同一渐开线齿廓按螺旋角逐层扭转后放样，齿面是螺旋面（体积与直齿相同，但侧面无竖直线） |
| `circlip_groove` | `position`(槽中心)|center、`diameter?`(孔)、`width?`(1.5)、`depth?`(1.5) | **孔内壁卡簧槽**：从孔壁向外扩 depth 的环形槽。与外圆 `groove`、轴肩 `undercut` 不是一回事 |
| `tube_bend` | `path`(折线 ≥2 点)、`outer_diameter`、`thickness?`(2)、`inner_diameter?`、`corner_radius?`(1.2×外径)、`corner_segments?`(10) | **弯管**：圆截面沿折线扫掠（拐角真圆弧），外管减内管。内管路径两端各外推 1mm 保证切穿端口 |
| `pocket_array` | `position`(阵列左下角，腔从该 z 沿 -Z 切)|center、`length`、`width`、`depth`、`rows`、`cols`、`gap_x?`(8)、`gap_y?`(8)、`type?`(rect|circle)、`diameter?` | **腔阵列**：一次 `cut_many` 切掉 rows×cols 个矩形或圆形腔；`gap_x/gap_y` 是腔与腔之间的留料 |
| `knurl` | `position`(段中心)、`diameter?`、`length?`、`pitch?`(2)、`depth?`(0.3)、`angle_deg?` | **直纹滚花**：圆周等分 V 形细槽，条数 = π×d/pitch，一次 `cut_many` 切完 |
| `knurl_diamond` | `position`(段中心)、`diameter?`、`length?`、`pitch?`(2)、`depth?`(0.4)、`angle_deg?`(30) | **菱形网纹滚花**：两组 ±angle 斜槽交叉成网纹，内部拆两次布尔（比直纹慢 3~5×） |
| `undercut` | `position`(槽底 z)|center、`diameter?`、`width?`(3)、`depth?`(1.5)、`angle_deg?`(45) | **退刀槽**：轴肩根部环形让刀槽 + 一侧 45° 斜壁，默认槽口齐平顶面 |
| `socket` | `position`、`diameter`(内六角对边距)、`depth`(六角深)、`head_diameter?`(默认 2×对边)、`head_depth?`(默认3)、`angle_offset_deg?`(默认30) | **内六角沉头孔**（螺丝头用）：圆柱沉孔 + 六角底一次 Cut |
| `pattern` | `kind`=`linear|circular|mirror`、`params{count,pitch,axis_point,axis_dir,angle_deg}`、`target`=`feature|body` | 阵列。`feature` = 复制上一次切孔的工具（NX 风格），`body` = 复制整个实体 |
| `transform` | `translate?`、`rotate?{axis_point,axis_dir,angle_deg}`、`scale?`、`mirror?`=`XY|XZ|YZ` 或 `{point,normal}`、`scale_origin?` | 平移/旋转/缩放/镜像。执行顺序 scale→mirror→rotate→translate |
| `draft` | `faces`(selector)、`angle_deg`、`direction?`(默认+Z)、`neutral_point?` | 拔模斜度 |
| `split` | `plane{point,normal}`、`keep`=`positive|negative|both` | 用无限平面切分，`keep` 决定留哪半 |
| `offset` | `distance`(正=涨大，负=缩小)、`tol?` | 整体偏置（等壁厚加/减料） |
| `slot` | `position`=`[x,y,z]` 或 `"center"`、`length`(直段长，**总长 = length + width**)、`width`(槽宽)、`depth`(沿 -Z)、`direction?`=`[x,y]` 默认 `[1,0]` | 腰形槽 / 键槽 / 长圆孔，圆柱+方柱合成的刀具**自动 subtract**，并记为 `_last_cut_tools` 供 `pattern` 复用 |
| `thicken` | `offset`(加厚厚度，正负皆可)、`closing_faces?`(闭合壳封口面 selector)、`tolerance?` | **片体加厚**：把导入的开放壳/抽壳片变成实体。朝向会自动修正（结果体积恒为正）。失败先 `sew` 再 `thicken` |
| `sew` | `tolerance?`(默认 1e-2)、`make_solid?`(默认 true) | **缝合**：把断开的散面/多壳缝成一个整体并合成实体。导入件修补的第一选择 |
| `pad` | `position`=`[x,y,z]` 或 `"center"`、`length`(X)、`width`(Y)、`height`(+Z)、`corner_radius?` | 矩形凸台（NX 垫块）：方料贴顶面长出来，四竖棱可倒圆。自动 unite，并记为 `_last_cut_tools` 供阵列复用 |
| `dimple` | `position`(省略=顶面中心)、`diameter`(孔口直径)、`depth`、`type?`=`sphere|flat` | 球底凹坑：球半径按 `R=(r²+d²)/(2d)` 反算，切出球冠。sphere 要求 `depth < diameter/2`，否则用 `flat`。自动 subtract |
| `pattern_curve` | `path:[[x,y,z],...]`、`count`(含原始那一个)、`target?`=`feature|body`、`closed?`、`orient?` | **沿任意折线阵列**：等弧长取点，`feature` 复制上一步刀具、`body` 复制实体。`orient:true` 时副本按切向旋转（路径点的 z 决定刀具高度） |
| `keyway` | `position`(轴端面中心，省略=bbox 中心)、`diameter?`(省略取 bbox X 尺寸)、`width`、`depth`(必须 < 半径)、`length?`、`angle_deg?`(0 = +X，绕 Z) | 轴用键槽：沿轴向的平底槽，自动 subtract，并记为 `_last_cut_tools` |
| `defeature` | `faces`(selector) | **删除面并自动修补**（NX 同步建模的删除面）：拿掉圆角/凸台/孔，相邻面自动延伸补上。面太多容易失败，一次删少点 |
| `thread` | `position`(螺纹起点，或 `"center"`=包围盒顶面中心)、`diameter`(公称直径)、`pitch?`(默认1.5)、`length?`(默认取包围盒高)、`depth?`(牙高，默认 0.6×pitch)、`type?`=`external|internal`、`handed?`=`right|left`、`sections_per_turn?`(默认24，降到 16 快 30%、牙侧略粗糙) | **真螺纹牙体**：沿螺旋线扫掠三角牙型。`external` 自动 unite 到轴上，`internal` 自动从主体 subtract。**先把轴做到牙根直径**（= 公称 − 2×牙高），内螺纹先开底孔（= 公称 + 2×牙高）。偏心摆放会让布尔变慢（1s→3s） |

### 5.3 `sketch` 的约束速查（13 种）

`points` 按顺序连成闭环（末点自动接回首点），`arcs` 把其中某一段换成圆弧。求解器在 `nxai/sketch.py`（LM + 前向差分雅可比），点下标 `p`/`q` 都是**数组下标**，`[i,j]` 表示第 i 与第 j 点。

| c | 写法 | 含义 |
|---|---|---|
| `fix` | `{c:"fix",p:0}` | 把点钉死在**初始坐标**（整图唯一的锚，几乎必写一条） |
| `coincident` | `{c:"coincident",p:[i,j]}` | 两点重合 |
| `horizontal` | `{c:"horizontal",p:[i,j]}` | 两点连线水平（dy=0） |
| `vertical` | `{c:"vertical",p:[i,j]}` | 两点连线竖直（dx=0） |
| `distance` | `{c:"distance",p:[i,j],v:40}` | 两点距离 = v |
| `dx` / `dy` | `{c:"dx",p:[i,j],v:8}` | 水平/竖直增量 = v（带符号） |
| `parallel` | `{c:"parallel",p:[i,j],q:[k,l]}` | 两条边平行 |
| `perp` | `{c:"perp",p:[i,j],q:[k,l]}` | 两条边垂直 |
| `equal` | `{c:"equal",p:[i,j],q:[k,l]}` | 两段等长 |
| `point_on_line` | `{c:"point_on_line",p:i,q:[j,k]}` | 点 i 落在 j-k 连线上 |
| `symmetric` | `{c:"symmetric",p:[i,j],q:[a,b]}` | 点 i、j 关于 a-b 连线对称 |
| `angle` | `{c:"angle",p:[i,j],q:[k,l],v:60}` | 两条边夹角 = v 度 |

配方：四角带 R8 的 80×80 板 = 8 个点 + 17 条约束 + 4 段圆弧，见 `examples/flange-cover.json` 的 `f01`。

### 5.4 片体与曲线：不参与布尔，但能一起打包

曲面（`sheet` / `ruled_surface` / `loft_surface` / `n_side_patch` / `bridge_surface` / `revolve_surface` / `sweep_surface`）和曲线（`curve_*`）产的是**片体 / 线框**，它们：

1. **不与实体做布尔**：engine 见到这些 op 会自动把结果和已有 body 打包进一个 compound，一张特征图上可以既有实体又有片体/曲线；
2. 所以 `measure` 的 `volume` 只统计实体部分，片体只贡献 `faces`；
3. 想变成实体：片体用 `thicken`（加厚）或 `sew` + `make_solid`（缝合封闭），曲线先 `sweep` / `extrude` 再处理；
4. `trim_surface` / `offset_surface` 只能作用在当前 body 是片体时，对实体要先用 `split` / `offset`（那是实体版）。

### 5.5 三条最容易踩的规则

1. **B 类 42 个 op 全是就地特征**：`boolean / fillet / chamfer / shell / hole / pocket / pattern / transform / draft / split / offset / slot / thread / boss / centerhole / taphole / oring / thicken / sew / pad / dimple / pattern_curve / defeature / keyway / groove / socket / tee_slot / dovetail / flats / arc_slot / knurl / honeycomb / internal_gear / spline_hub / pocket_array / knurl_diamond / undercut / circlip_groove / offset_surface / trim_surface / move_face / delete_face`。它们返回的就是最终整体，**不会**再被默认 unite。给 `hole` 又写 `"boolean":{"op":"unite"}`，孔会被填回去。
2. **A 类 50 个 op 默认合并**：`primitive / extrude / revolve / torus / tube / prism / gear / helix / rib / sweep / pipe / loft / sketch / import / hex_nut / shaft / bolt / plate_holes / pulley_v / rack / bushing / worm / spline_shaft / ratchet / sprocket / cooling_fin / gusset / timing_pulley / bend_plate / rib_net / dome / louver / tube_bend / gear_helical` 建完自动并进 body；**曲面 7 个 + 曲线 7 个 + `jog` / `mesh_import` 不并**，它们打包进 compound（见 §5.4）。
3. **第一个特征不能是 B 类**：body 还不存在时 `transform / draft / split / offset` 直接报 `NO_PART_OPEN`。

### 5.6 增量重建（改参不重跑全链）

引擎按**特征前缀哈希**缓存每一步的 `(body, index, 刀具)`。你只改最后一个特征的参数，前面几步直接命中缓存跳过：

```json
// 1) 全量
POST /api/spec  {"name":"p","features":[6 条]}      → 2855ms  cached_steps=0
// 2) 原样再来一次
POST /api/spec  （同一份 JSON）                          → 0ms     cached_steps=6
// 3) 只改最后一条的 diameter
POST /api/spec  （f06.diameter 14→16）                   → ~1.0s   cached_steps=5
```

- 返回体里 `cached_steps` 是被复用的步数，步骤里对应 `skip:true, note:"cached"`；GUI 日志写「复用 N 步，只重算下游」。
- 命中是**单调**的：一旦某步的特征变了，它后面的全部重算（后面的 body 已经不同），但再往后的调用会把新结果写回缓存，所以反复调同一处参数一直是快的。
- 缓存只活在**当前进程的 Engine 实例**里（GUI 窗口 / MCP 服务各一份），重启就冷启动；改 `label` 不影响命中（label 只是显示名）。

---

## 6. selector 语法

```json
{"kind": "face|edge|body", "where": {...}, "pick": "all|first|largest|smallest|index|nearest", "index": 0, "near": [x,y,z]}
```

### 6.1 where 支持的键（**只认这些，写别的直接 PARAM_INVALID**）

| 键 | 类型 | 含义 |
|---|---|---|
| `surface` | str | 面类型：`plane|cylinder|cone|sphere|torus|other` |
| `normal` | [x,y,z] | 法向（自动归一化后比较，容差 1e-3） |
| `normal_z` | -1 \| 0 \| 1 | 法向 Z 分量 |
| `radius` | 数 或 [lo,hi] | 圆柱面/圆弧半径 |
| `area_min` | 数 | 面积下限 |
| `length_min` | 数 | 边长下限 |
| `closed` | bool | 边是否闭合（整圆） |
| `tag` | str | 单个语义标签 |
| `tags_any` | [str] | 任一标签命中 |
| `centroid_z` | 数 | 质心 Z（容差 1e-3） |
| `centroid_near` | [x,y,z] | 质心近似（容差 1e-2） |

`near` 是 **selector 顶层键**，不属于 `where`：`{"kind":"face","pick":"nearest","near":[0,0,30]}` 读作"质心离 (0,0,30) 最近的那个面"。用户说"顶面 / 这个孔 / 右边那块"时首选它，比堆 `surface`+`normal`+`area_min` 稳。

### 6.2 自动标签（不用你算，内核已打好）

- 面：`top`（法向 +Z 且质心在最高处）、`bottom`（法向 -Z 且在最低处）、`cyl`（圆柱面）、`planar`（平面）
- 边：`circular`（圆）、`vertical`（直线且沿 Z）、`horizontal`（直线且垂直 Z）

### 6.3 选型建议

- 倒圆四条竖棱 → `{"kind":"edge","where":{"tag":"vertical"},"pick":"all"}`
- 挖顶面 → `{"kind":"face","where":{"tag":"top"},"pick":"all"}`
- 找 Ø8 以上所有孔壁 → `{"kind":"face","where":{"surface":"cylinder","area_min":60},"pick":"all"}`
- 用户指某个具体位置（"这个面倒角"/"这里挖个洞"）→ `{"kind":"face","pick":"nearest","near":[x,y,z]}`，先把近似坐标填进去
- **不要用 `pick:"index"`**，除非你刚读过 `cad.topology` 并且同一 spec 一步都没改。

---

## 7. 断言

```json
{"kind":"volume","expected":28027.6,"tol":50}
{"kind":"bbox","expected":[-30,-20,0,30,20,20],"tol":0.1}
{"kind":"bbox","expected":[60,40,20],"tol":0.1}
{"kind":"face_count","expected":16}
{"kind":"edge_count","expected":36}
{"kind":"distance","expected":42,"tol":0.5,"refs":[sel_a, sel_b]}
{"kind":"watertight","expected":true}
```

`bbox` 断言两种写法都认：6 个数 = 盒 `[minx,miny,minz,maxx,maxy,maxz]`，3 个数 = 尺寸 `[dx,dy,dz]`。

断言失败 → `step` 里标 `ok:false` → 整次 build 回滚到该步之前。
**这是给 AI 的"眼睛"：不要靠看渲染图判断，写断言。**

---

## 8. HTTP API 全表

统一响应包：成功 `{"ok":true,"data":...}`，失败 `{"ok":false,"error":"..."}`（HTTP 500）。
跨域已放开，可直接从浏览器 fetch。

| 方法 | 路径 | body | 返回 data |
|---|---|---|---|
| GET | `/api/health` | — | `{app,version,spec_name,feature_count,built,port,ai_configured}` |
| GET | `/api/spec` | — | 当前完整 spec |
| GET | `/api/features` | — | features 数组 |
| GET | `/api/measure` | — | `{ok,bbox[6],size[3],volume,faces,edges,bodies}` |
| POST | `/api/spec` | `{spec, build?:true}` | `{spec_ok, build:{...measure}}` |
| POST | `/api/build` | `{}` | measure 对象 |
| POST | `/api/nl` | `{prompt, build?:true}` | `{spec, build?}`（走已配置的大模型） |
| POST | `/api/export` | `{format:"step"|"stl", path}` | `{path,format}` |
| POST | `/api/query` | `{kind, params}` | 查询结果，见 §8.3 |
| GET | `/api/query` | `?kind=&params=<JSON 字符串>` | 同上（方便浏览器直接点） |
| GET/POST | `/api/check` | — | 几何体检：`{valid,solids,shells,faces,edges,free_edges,non_manifold_edges,volume,area,bbox,max_tolerance,ok,warnings[]}` |
| POST | `/api/undo` | `{build?:true}` | 回退最后一个特征（进重做栈）并重建 |
| POST | `/api/redo` | `{build?:true}` | 重做最近一次 undo 回退的特征并重建 |
| POST | `/api/import` | `{path, unit_scale?, heal?, build?:true}` | 追加一条 `op:"import"` 特征并重建，返回 `{added,path,build}` |

### 8.1 三个必知细节

1. **`bbox` 是 `[xmin,ymin,zmin,xmax,ymax,zmax]`**，`size` 是 `[dx,dy,dz]`。
2. `/api/spec` 的 `build` 默认 **true** —— 塞完 spec 就已经建好了，不用再 `/api/build`。
3. `/api/nl` 会阻塞到模型返回（几十秒），期间 GUI 冻结；批量操作优先用 `/api/spec`。

### 8.2 最小可用序列

```powershell
curl http://127.0.0.1:8765/api/health
curl -X POST http://127.0.0.1:8765/api/spec -H "Content-Type: application/json" -d '{"spec":{"name":"box","features":[{"id":"f01","op":"primitive","params":{"type":"box","origin":[0,0,0],"dims":{"length":20,"width":20,"height":10}}}]},"build":true}'
curl http://127.0.0.1:8765/api/measure
```

### 8.3 几何查询 `/api/query`

`kind` 九个（**图纸比对优先用 `section_outline` / `silhouette`，拿数字，不靠截图**）：

| kind | params | 返回 |
|---|---|---|
| `measure` | `{}` | `{volume, area, center, bbox, faces, edges}` |
| `section` | `{point:[x,y,z], normal:[x,y,z]}` | `{area, thickness, cuts_material}` —— 指定平面截面积 |
| `section_outline` | `{point:[x,y,z], normal:[x,y,z], tolerance?:0.05, max_points?:400}` | `{plane{point,normal,u,v}, loops:[{points:[[u,v],…], n, closed, area, depth}], net_area, bbox:[umin,vmin,umax,vmax]}` —— 平面截切轮廓：每条环的点列（平面坐标，沿 u/v 轴）、面积、嵌套层深（0=外环，1=孔…）。`net_area`=外环-孔+孔中孔（奇偶层）。对照图纸剖面视图用它 |
| `silhouette` | `{direction:"x"|"y"|"z" 或 [x,y,z], smooth?:false, tolerance?:0.01, max_points?:600}` | `{view{direction,u,v}, loops:[{points:[[u,v],…], n, closed, area}], bbox}` —— 平行投影**可见边**（HLR 消隐）：默认只给锐边+外轮廓线（=工程视图）；`smooth:true` 连相切接缝也返回。**不要拿它算面积**（可见棱线环会互相重叠），要面积用 `section_outline` |
| `distance` | `{a:selector, b?:selector}` | `{distance, p1, p2}`；只给 `a` 表示到整体 |
| `interference` | `{a:selector, b:selector}` | `{volume, area, intersects}` —— 干涉体积 |
| `angle` | `{a:selector, b:selector}` | `{angle_deg, normal_a, normal_b}` —— 两个面的法向夹角 0..180。平面直接取法向；曲面在参数中心处取切平面法向（`BRepLProp_SLProps`），退化面返回 null |
| `mass` | `{}` | `{volume, surface, centroid, inertia(3×3 绕质心), principal_moments(升序 I1≤I2≤I3), principal_axes}` —— 质量属性，惯量按密度 1 计（体积惯量），要真实质量乘材料密度 |
| `sketch` | `{}` | `{points, residual, constraints}` —— 最近一次 `sketch` 的求解结果。`residual` 小于 1e-8 才算解干净 |

selector 规则与 §6 完全一致（`near`+`nearest` 也认）。GET 版把 params 写成 JSON 字符串即可：

```powershell
curl 'http://127.0.0.1:8765/api/query?kind=section&params=%7B%22point%22%3A%5B0%2C0%2C15%5D%2C%22normal%22%3A%5B0%2C0%2C1%5D%7D'
curl -X POST http://127.0.0.1:8765/api/query -H "Content-Type: application/json" -d '{"kind":"section_outline","params":{"point":[0,0,1.0],"normal":[0,0,1]}}'
curl -X POST http://127.0.0.1:8765/api/query -H "Content-Type: application/json" -d '{"kind":"silhouette","params":{"direction":"z"}}'
curl -X POST http://127.0.0.1:8765/api/query -H "Content-Type: application/json" -d '{"kind":"distance","params":{"a":{"kind":"face","where":{"tag":"top"},"pick":"nearest","near":[0,0,30]},"b":{"kind":"face","where":{"tag":"bottom"}}}}'
```

---

## 9. MCP 工具全表（`nxai/mcp_server.py`，stdio，共 23 个）

推荐流程：`cad.describe` → `cad.new`/`cad.load` → `cad.add_feature` × N（批量用 `cad.batch`）→ `cad.build` → `cad.check` → `cad.topology` → `cad.set_params` → `cad.build` → `cad.verify` → `cad.export`

| 工具 | 参数 | 作用 |
|---|---|---|
| `cad.ping` | — | 探活：内核名、支持的 op、是否已载模型 |
| `cad.describe` | — | 完整 schema/selector/ops 说明（**AI 第一步必读**） |
| `cad.new` | name, units?, features? | 新建空模型 |
| `cad.load` | path | 从 JSON 载入特征图 |
| `cad.save` | path? | 保存 |
| `cad.spec` | — | 查看当前 spec |
| `cad.add_feature` | feature, insert_at? | 追加/插入特征 |
| `cad.update_feature` | id, op?, params?, boolean?, assertions? | 替换特征定义 |
| `cad.remove_feature` | id | 删除特征 |
| `cad.set_params` | patch | 批量改参数（参数化改型核心） |
| `cad.undo` | — | 回退最后一个特征（进重做栈） |
| `cad.redo` | — | 重做最近一次 undo 回退的特征 |
| `cad.build` | — | 重放特征图，返回 trace/checks/bbox/volume/拓扑计数 |
| `cad.topology` | kind, limit | 列 face/edge 的指纹与标签（**选 selector 的唯一依据**） |
| `cad.measure` | — | 体积/面积/包围盒/中心/面边数 |
| `cad.query` | kind, params? | 几何查询：`measure`/`section`/`section_outline`/`silhouette`/`distance`/`interference`/`angle`/`mass`/`sketch`，语义同 §8.3 |
| `cad.mass` | — | 质量属性：体积/表面/质心/惯量张量/主惯量/主轴，等价 `cad.query(kind="mass")` |
| `cad.solve_sketch` | points, constraints | **只解算不建体**：给点和约束，返回解出的坐标 + 残差。写 `sketch` 特征前先用它验证约束是否自洽 |
| `cad.verify` | assertions? | 跑断言，逐条返回 |
| `cad.export` | format, path | 导出 STEP/STL 并回读校验 |
| `cad.import_geometry` | path, unit_scale?, heal? | 导入 STEP/IGES/BREP 作为特征并立即重建 |
| `cad.check` | — | 几何体检（同 `GET /api/check`），建模后先跑它 |
| `cad.batch` | features[{op,params}], build? | 一次追加多个特征再统一重建，返回逐步 trace；比逐个 `add_feature` 少走 N-1 次构建 |

---

## 10. 错误码与处置

| code | 含义 | 你该做什么 |
|---|---|---|
| `PARAM_INVALID` | 字段类型/取值不对 | 照 §4/§6.1 改，别猜新键 |
| `REF_NOT_FOUND` | selector 一个都没选中 | 读 `cad.topology` / `GET /api/measure` 看实际面边，放宽条件 |
| `AMBIGUOUS_REF` | 期望 1 个却选中多个 | 加 `pick` 或收紧 `where` |
| `VERIFY_FAILED` | 断言不通过（已回滚） | 读 trace 定位哪一步错，别重试同样的 spec |
| `NX_BRIDGE_UNAVAILABLE` | 想走 NX 后端但 NX 没开 | 改用内置 OCCT 内核 |
| `KERNEL_ERROR` | 内核拒绝（自交、退化、布尔失败） | 拆简单：换布尔顺序 / 减小半径 / 先合并再倒圆 |

---

## 11. 配方

### 11.1 带四角倒圆的板 + 中心通孔
```json
{"name":"plate","features":[
 {"id":"f01","op":"primitive","params":{"type":"box","origin":[-40,-25,0],"dims":{"length":80,"width":50,"height":12}}},
 {"id":"f02","op":"fillet","params":{"edges":{"kind":"edge","where":{"tag":"vertical"},"pick":"all"},"radius":8}},
 {"id":"f03","op":"hole","params":{"position":"center","diameter":20,"depth":"through"}}
]}
```

### 11.1b 带倒圆的板：用约束草图而不是 fillet
四角 R8 的 80×80 板，别先建方板再 fillet（圆角会挑到孔口边）。直接用 `sketch` 把圆角画进轮廓：

```json
{"id":"f01","op":"sketch","params":{
  "points":[[8,0],[72,0],[80,-8],[80,-72],[72,-80],[8,-80],[0,-72],[0,-8]],
  "constraints":[{"c":"fix","p":0},
    {"c":"horizontal","p":[0,1]},{"c":"distance","p":[0,1],"v":64},
    {"c":"dx","p":[1,2],"v":8},{"c":"dy","p":[1,2],"v":-8},
    {"c":"vertical","p":[2,3]},{"c":"distance","p":[2,3],"v":64},
    {"c":"dx","p":[3,4],"v":-8},{"c":"dy","p":[3,4],"v":-8},
    {"c":"horizontal","p":[4,5]},{"c":"distance","p":[4,5],"v":64},
    {"c":"dx","p":[5,6],"v":-8},{"c":"dy","p":[5,6],"v":8},
    {"c":"vertical","p":[6,7]},{"c":"distance","p":[6,7],"v":64},
    {"c":"dx","p":[7,0],"v":8},{"c":"dy","p":[7,0],"v":8}],
  "arcs":[{"from":1,"to":2,"center":[72,-8]},{"from":3,"to":4,"center":[72,-72]},
          {"from":5,"to":6,"center":[8,-72]},{"from":7,"to":0,"center":[8,-8]}],
  "plane":"XY","height":10}}
```

要点：`points` 可以给**带误差的初始值**（求解器会拉回精确值），但 `fix` 的那个点必须给真值，因为它是锚。`arcs` 的 `center` 是圆心，求解器不移动圆心。

### 11.2 参数化改型（不改结构，只改数）
`POST /api/spec` 里把 `dims.length` 从 80 改 100，其他不动 → build 会自动跟着孔位/倒圆重算。

### 11.3 先摸清拓扑再选
```
cad.build → cad.topology {kind:"edge", limit:40} → 看到 tag:["vertical"] 的边 → 用它写 fillet 的 selector
```

### 11.4 让 AI 直接生成
GUI 的 `AI` tab，或 `POST /api/nl {"prompt":"80x50x12 的板，四角 R8，中心 Ø20 通孔"}`。
模型必须先在 `AI → 设置` 里配好 base_url / key / model。

### 11.5 拿到 NX 里继续用
`POST /api/export {"format":"step","path":"D:/out/bracket.step"}` → NX 里 File → Open 直接读。

### 11.6 失败重试的正确姿势
失败**不要原样重发**。按错误码分支：REF_NOT_FOUND → 放宽 where；VERIFY_FAILED → 看 trace 是哪步；KERNEL_ERROR → 拆小步骤。同一 spec 连续失败 2 次就换策略。

### 11.7 照图纸建模的核对流程（section_outline / silhouette）
1. 从图纸读出关键尺寸（外形、厚度、孔径、腔深）。
2. 建 spec，每步把关键尺寸写成 `assertions`（bbox 6 数=盒，3 数=尺寸；volume）。
3. 用 `section_outline` 在图纸剖切位置取值（例：`point:[0,0,1.5], normal:[0,0,1]`），拿 `net_area / bbox / loops[].area` 与图纸对：
   - 圆截面：`area ≈ π(D/2)²`；环形截面：`net_area = 外 - 孔`；
   - 剖视口径：`point` 在剖切面上、`normal` 沿剖切面法向（B-B 类视图：normal=[0,1,0]）。
4. 用 `silhouette` 对视图外形（默认只给锐边+轮廓线，等同工程视图）：`bbox` 对照视图分度尺寸；loops 数对照视图里的圆/槽数量。
5. 对不上就改 spec 再 `build` 重跑 3–4，**全程用数字，不用截图**。

---

## 12. AI 硬规则

- **R1 不要用编号选对象。** 只有几何谓词 + 语义标签。编号在几何变化后没有意义。
- **R2 一次 build 只认一个真相。** 判断对错用 `measure` 的数字 / `assertions`，不要用"看起来对不对"。
- **R3 就地特征不加 boolean。** hole/fillet/chamfer/shell/pattern/boolean 之后不要再 unite。
- **R4 断言代替眼睛。** 关键尺寸写成 `assertions`，失败自动回滚，比截图可靠。
- **R5 顺序即几何。** 先大后小、先合并后细化：primitive → boolean → fillet → hole。倒圆放在打孔前面通常更稳。
- **R6 输出只给 JSON。** 走 `/api/nl` 时让模型只吐 spec 对象，别吐解释。

---

## 13. 和 NX 的映射

| NX 里的说法 | nxai 里怎么写 |
|---|---|
| 拉伸一个矩形 | `primitive{type:"box"}` 或 `extrude{profile}` |
| 拔模拉伸 | `extrude{profile, distance, draft_deg}` |
| 从某个面开始的拉伸 | `extrude{profile, offset}` |
| 边倒圆（选 4 条竖棱） | `fillet{edges:{where:{tag:"vertical"}}}` |
| 孔 Ø20 通孔 | `hole{diameter:20, depth:"through"}` |
| 布尔求差 | 新建体 + `boolean{op:"subtract"}` |
| 特征阵列 | `pattern{kind:"linear", target:"feature"}` |
| 表达式/参数 | 直接改 spec 里的数字（spec 就是参数） |
| 测量体积 | `GET /api/measure` |
| 导出 STEP203/214 | `POST /api/export` |

---

## 14. 限制（别假设它有）

- `extrude` 的 `draft_deg` 是**轮廓逐点内偏 + 两截面放样**实现：点列轮廓（含已采样的圆弧）精度足够；内偏量超过局部最小曲率半径会直接报 `GEOM_FAILED`（不会产生坏面）；负距离+拔模不支持（用 `offset` 反向）。
- `sketch` 是**2D 几何约束求解器**（见 §5.5），但只解点集：没有尺寸驱动草图模板、没有参考几何、没有「自动补约束」。`extrude` 仍然吃**已算好的闭合点列**。
- **曲面/曲线不参与实体布尔**：`sheet / ruled_surface / loft_surface / n_side_patch / bridge_surface / revolve_surface / sweep_surface` 与 `curve_*` 产的是片体/线框，engine 会把它们和已有实体打包进一个 compound（见 §5.4）；想变实体得自己 `thicken` 或 `sew` + `make_solid`。
- `bridge_surface` 要求两条曲线**点数相等**（内部线性插值，不重采样）；不等就先把点补齐。
- `curve_spline` 是 Catmull-Rom 采样折线，不是真 B 样条：OCP 这份构建没导出 `TColgp_HArray1OfPnt`，`GeomAPI_Interpolate` 构造不了。几何贴合、可以直接拿去 sweep，但导出的 STEP 里是折线。
- `offset_surface` 后**面积不变是正常的**（只是沿法向平移），判断成功看 bbox 有没有沿法向移动；`trim_surface` / `offset_surface` 只能作用在片体 body 上。
- `move_face` 沿**每个面自己的外法向**加减料，多选面时逐面取法向（不会统一方向）；kernel 的 `face_normal` 对 bottom 面不做 orientation 反转，所以它拿的是 `TopoItem.normal`。
- `delete_face` 就是 `defeature`：删孔壁面等于填平孔，但删掉的面周边若有相切连续曲面，补出来的面可能不光滑。
- `query` 的 `inertia` 惰性张量是**质心坐标系**下的 3×3；`curvature` 在面参数 1/4 处取样（正中常落在 seam 上读 0），返回半径 = 1/max(|kmax|,|kmin|)。
- `mesh_import` 读 STL 成片体再 `sew`，网格不是实体，直接布尔基本不会成功；`jog` 的 `step_at` 限 0.05~0.95。
- `text_solid` / `text_engrave` 依赖 fontTools（已装）。默认字体 `C:/Windows/Fonts/msyh.ttc`（微软雅黑），换字体必须给**绝对路径**；`.ttc` 用 `font_index` 选字重。轮廓是**离散折线**（二次贝塞尔 6 段、三次 10 段），字高几十毫米会看出棱边。
- `revolve` 的剖面**不要留 x=0 的点**：轴上的点旋转后退化成 1 条自由边（体检 notes「1 条自由边」）。把轴心点写成 `[0.02, z]` 即可消除，体积不变。
- 文字只在 XY 平面内摆（旋转只绕 Z）：没有「沿曲面刻字」、没有 3D 摆放。
- **没有做**（本里程碑明确不做，别当成 bug）：装配 / 约束配合 / 运动仿真、工程图 / GD&T、钣金展平与弯边内核、CAM 刀路、有限元。这四块不是 op 能补的，属于体系级。
- `offset` 是**整体偏置**（等壁厚加/减料），不能按面局部加厚；负值缩小过快会自交失败。
- `split` 只接受**一张无限平面**（`plane{point,normal}`）；`keep:"both"` 返回 compound，后续倒圆/抽壳可能不认。
- `sweep` / `pipe` 的截面尺寸必须小于路径的最小弯曲半径，否则自交；`corner_radius` 要大于管半径。
- `loft` 各截面必须**朝向一致、互不交叉**，否则报 `GEOM_FAILED`。
- `interference` 比的是两个 selector **当前**解析出的 shape 的公共体积；中间特征体在 build 后已销毁，所以查不了"历史特征之间"的干涉。
- `tag:"top"` 是"所有朝上平面里最高的那一组"，不是"包围盒顶面"——圆环/球顶到最高处时，平面顶面照样能拿到 top；同高会有多个面都带 top。
- 三角化精度固定（deflection 0.12 / 角 0.35），改它要动 `nxai/app/mesh.py`。
- 面/边选择只在**当前拓扑**有效；改上游特征后旧索引作废（但 selector 会自动重新解析，所以仍是稳的）。
- `gear` 是**直齿圆柱齿轮**：真渐开线齿廓，但没有螺旋角、变位系数、齿根圆角、齿顶倒角；`teeth_profile` 越小齿廓越像多边形。齿数 × `teeth_profile` 直接决定面数（20 齿约 540 面），会让后续布尔与三角化明显变慢。
- `helix` 的体积比解析值高约 **3.5%**（截面多边形化导致，不是 bug）；`segments_per_turn` 低于 32 时螺旋路径太粗，与大面数实体做布尔会退化甚至产出无效 B-rep。
- `rib` 只沿 **+Z** 拉伸，斜筋/侧向筋要先建再 `transform` 转过去。
- `slot` 只在 XY 平面内定向（`direction:[x,y]`），总长恒等于 `length + width`；竖直方向的槽请用 `pocket` 或 `hole`。
- `thread` 是**几何螺纹**（真螺旋牙体），不是 NX 那种"装饰螺纹符号"：牙型是梯形（牙底宽 0.75×pitch、牙顶宽 0.25×pitch，近似 ISO 60° 三角牙），没有牙顶/牙底圆弧、没有公差带、没有退刀槽；圈数由 `length/pitch` 决定。`length` 那一段恰好占满 `position..position+length`，牙不会在起点下面多出半颗。`sections_per_turn` 默认 **24**（M10×1.5 长 18 约 880 面 / 6.5s），降到 16 快 30%（约 590 面）但牙侧会看到直纹棱；提到 32 更光滑、代价按比例涨。牙只能沿轴向，不能做锥螺纹。
- `boss` 顶面在 `position.z + height`；`top_fillet` 只倒顶端那一圈圆边（棱柱 hex/polygon 不适用），`draft_deg` 只对 shape="round" 生效。
- `centerhole` 的钻尖角 `angle_deg` 必须落在 (10,180)；`depth` 是**圆柱段**深度，总深 = depth + (diameter/2)/tan(angle/2)；`chamfer_d` 小于 diameter 时被忽略。
- `oring` 的环刀只能沿 **±Z** 下切；斜面上的密封槽先用 `transform` 把 body 摆平，切完再转回去。要 `R-w/2>0`，否则报 PARAM_INVALID。
- `sketch` 的圆弧走**三点法**（起/中/止），所以**单段弧必须 <180°**；正好 180° 时按闭环有向面积自动定侧，超过 180° 会被当成短弧，请拆成两段。
- `sketch` 欠约束时不会报错：求解器会停在初始点附近（这是特性，不是 bug）。想知道解没解干净看 `residual`（<1e-8 算干净），或直接 `cad.solve_sketch` 试算。过约束/初始形状离解太远才报 `SOLVER_FAILED`。
- `fillet` 的变半径（`radius:[r1,r2]`）只适合**开放边**（首尾不闭合）：整圈圆边首尾同点，会退化失败。失败就用定半径。
- `taphole` = 底孔 + 内螺纹两步，底孔默认 公称 - 1.0825×pitch；through:true 或不给 depth 走通孔。面数随 `sections_per_turn`（默认 24）线性增长，M8 通孔约 3–5s。
- `pocket` 的矩形腔（type="rect"）只沿 **-Z** 下切、不能旋转方向；别的朝向请先 `transform` 或改用 `slot`。
- `thicken` / `sew` 是**片体修补**用的：`thicken` 走 `MakeThickSolidBySimple`，对开放壳一次加厚一个方向（结果体积会被修正成正）；闭合壳要精确控制封口才传 `closing_faces`。`sew` 先按面缝、再合成实体，缝不上（自由边多）时返回的是壳，`GET /api/check` 会报 `free_edges>0`。
- `pad` 的 `height` 恒在 **+Z**；要往侧面长就先建再 `transform`。`corner_radius` 必须小于 `min(length,width)/2`。
- `dimple` 的 `sphere` 模式要求 `depth < diameter/2`（更深的洞请用 `hole`，或用 `type:"flat"` 得到平底圆柱坑）。
- `pattern_curve` 的 `count` **包含原始那一个**（`count:4` → 位置 0 + 3 个副本）；路径点的 z 直接决定刀具高度 —— 刀具不会自动吸附到实体表面，孔阵列时路径点要给在孔口所在的 z 上。`orient` 只把 `+Z` 对齐切向，不做完整 RMF 扭转。
- `keyway` 的槽底是**平底**（不是圆弧底），`depth` 必须小于轴半径；`angle_deg` 绕 Z 决定槽方位，轴不是立着（轴向 ≠ Z）时先用 `transform` 转正。
- `defeature`（删面）靠 OCCT 自动延伸相邻面修补：删圆角、删凸台、删孔都能用，但**一次删太多面、或删到主特征的侧面会失败**（`GEOM_FAILED`）。删凸台顶面的结果通常是「把凸台那块材料挖掉」而不是「削平」。
- `plate_holes` 的孔在 `margin` 均布；`rows=1` 或 `cols=1` 时该方向自动居中。给 `spacing` 就完全按间距排、忽略 `margin`，孔可能超出板边（自己保证范围内）。
- `pulley_v` 的槽是尖底 V（无槽底圆弧），带轮根圆由 `outer_diameter - groove_depth` 决定；`grooves>1` 时总宽必须小于 `width`。
- `tee_slot` / `dovetail` 的 `direction` 只控制绕 Z 的走向；`length` 省略时取 bbox 的 X 尺寸，斜向走时实际切长会超出件外（无害，但别指望它自动适配）。
- `internal_gear` / `spline_hub` 减掉的刀具是**齿顶圆**尺寸的实体，所以内齿的齿槽就是刀具的齿；配对件用同样的 `module`（或同样的 major/minor）就能啮合，但齿侧间隙为 0。
- `timing_pulley` 的齿是梯形（没有圆弧齿根），不是 GT2/HTD 标准齿形；用于示意与皮带占位。
- `bend_plate` 的内折角是直角（没有折弯半径 R），要圆角就再补一个 `fillet`。
- `rib_net` 的筋是等截面矩形（无拔模、无减重孔），筋高是**底板上方**的高度。
- `dome` 的底面是平面圆（贴在 z=center.z 上），不做底部倒角。
- `spline_shaft` 的键侧面是直边（矩形花键），不是渐开线花键；键顶是圆弧、键根是圆弧，中间用直边连。
- `ratchet` 的齿是直线斜坡 + 径向回跳，没有齿根圆角；`teeth` 过大时齿会细到自交。
- `sprocket` 的齿形是「齿沟两条圆弧 + 齿顶两条圆弧」的近似，不是 ISO 606 标准齿形；用于示意与链条占位，精确传动请按标准滚刀加工。
- `cooling_fin` 的片是矩形等截面（无拔模、无齿化），`fin_pitch` 决定片数，超出基板宽度的部分会自动居中裁掉片数。
- `gusset` 只有直角三角一种形状，斜边不做减重孔。
- `honeycomb` 的孔是正六棱柱贯通（无沉孔、无圆角），孔壁厚由 `wall` 决定，边缘不满一格的蜂窝会被跳过（体积略大于理论上限）。
- `louver` 的叶片只能在框内绕 X 轴倾斜（不能绕 Z 转成竖百叶），且叶片按框内宽均布、不能单独指定某一片的位置。
- `pocket_array` 是同尺寸腔的规则矩形阵列，不支持「每腔尺寸不同」或按圆周排布；超出 body 边界的腔会被自然裁掉（不是报错）。
- `rack` 的齿廓是梯形近似（无渐开线），用于示意与配合占位；真要啮合精度用 `gear`。
- `worm` 的牙是「三角/梯形牙的螺旋体」，不是真正的阿基米德蜗杆齿廓；与 `gear` 的啮合只保证节圆对得上，不保证共轭。
- `bushing` 的法兰是圆盘（无螺栓孔），要孔补 `hole` 或 `pattern`。
- `arc_slot` 的弧心默认在 `position` 的正下方（绕 +Z 在水平面内走弧），`position` 给的是槽的**中面高度**；弧半径太小时槽壁会自交。
- `knurl` 只有直纹（V 槽平行于轴）；槽条数由 `pitch` 决定，`depth` 过大会把轴削细。要网纹用 `knurl_diamond`。
- `knurl_diamond` 的两组斜槽**内部必须分两次布尔**：60 把斜刀一次 compound 切会静默退化（面数暴涨但一刀料没切）。所以它比直纹慢 3~5×，`angle_deg` 是交叉半角（30 最像标准网纹）。
- `undercut` 是轴肩根部的**环形让刀槽**（外圆环槽 + 一侧斜壁），不是端面槽；`position` 给槽底 z，省略时自动取「顶面 − width」，所以槽口刚好齐平顶面。槽深必须 < 半径。
- `gear_helical` 的体积和直齿 `gear` 一样（扭转是保体积变换），别拿体积判断有没有扭；要验证就看侧面：直齿轮有 `teeth×2` 条竖直线，斜齿轮一条都没有。`layers` 小于 6 时螺旋齿面会出现折棱。
- `circlip_groove` 切的是**孔壁外侧的料**，所以 `diameter` 必须等于孔的直径（省略时取 bbox 最小水平尺寸，方件上会切错）；槽深从孔壁算起，别给成半径。
- `tube_bend` 的 `corner_radius` 不要小于 1.2×外径（再小弯头内侧会自交）；内管路径两端各外推 1mm 来切穿端口，所以**端口是斜切开的**，要平端面再补一次 `split`。壁厚 = (outer − inner)/2，给 `inner_diameter` 时忽略 `thickness`。
- `flats` 的切刀横向覆盖整个圆径，所以只会影响 `length` 那一段的轴向范围，不会误伤别处；`angle_deg` 绕 Z 决定两平面的法向。
- `shaft` 的 `segments` 顺序就是 +Z 方向顺序，段与段直接对焊（同心）；`fillet` 只作用在圆形棱边，给了也不保证每处都倒得上（失败会静默跳过）。
- `groove` 的 `width` 精确等于值（环刀内外柱同高），**不会**像 `oring` 那样多切上下 1mm；`diameter` 省略时取 bbox 最大水平尺寸，方形件上会切出方形轮廓里的环槽。
- `socket` 的六角底是平底（无锥），沉孔深 + 六角深必须落在实体内部；`diameter` 是**对边距**不是对角。
- `bolt` 的六角头与杆同心、头顶无倒棱时是尖棱；`chamfer` 只倒头顶那一圈，六角侧棱不倒。
- `hex_nut` 是毛坯（六棱柱 + 12 条水平棱直倒角 + 可选通孔），倒角是逐棱直倒角而非 NX 的锥面包络，视觉近似；要内螺纹再补 `thread type=internal`。
- `import` 只认 STEP/IGES/BREP；导入体的 face 容差通常是 1e-7（正常），但**胎体若带装配体层级或只到壳级别**，布尔会退化成无效结果，先 `heal:true` 或 `cad.check` 看 `solids` 是不是 1。
- 布尔失败时会先自动跑一次 `ShapeFix_Shape` 自愈再抛错；若仍失败，先 `cad.check` 看 `free_edges`/`non_manifold_edges`/`max_tolerance`。
- `cad.check` 的 `edges` 是**唯一边数**，`free_edges` = 只被 1 个面用到的边（开口壳信号），`non_manifold_edges` = 被 3 个以上面共享；`max_tolerance` 正常是 1e-07，超过 1e-3 说明这个体已经"脏"了。
- **性能预期**（全部实测，OCCT 8 / cadquery-ocp 8.0.1.1.0）：
  - 布尔默认开并行 + fuzzy（`SetRunParallel(True)`）；`TopoIndex` 只在特征带断言或带 selector 时才重建；`sweep` 截面数按路径总转角自适应。
  - **索引重建去重已提速 12.7×**：`topo()` 的面/边去重从 `IsSame` 线性扫描（O(n²)）改成「面积+质心+半径」哈希键（O(n)）。543 面 1623 边的内齿圈件：**1104ms → 87ms**。
  - **最重的三类**：`tube_bend`（扫掠+布尔，2.5~3s）、`knurl_diamond`（两次大布尔，1.6~2.6s）、`worm`（1229 面，2s）。`undercut` 在 600 面以上的体上切也要 2s 级。70 op 演示件（弯管 Ø24 + 车削轴带退刀槽与菱形滚花）直跑 **8.1s**。
  - **多刀一次切**：`cut_many` 把底孔/牙体/钻尖/护锥合成 compound 只做一次 Cut。分次减会重复减重叠区，体积偏小、面数偏多。实测 M8×1.25 螺纹孔 **2118ms → 776ms**，中心孔 **937ms → 588ms**。
  - **阵列一次切**：`pattern` 的 `target:"feature"` 先把所有副本刀具攒齐再 `cut_many`，不是逐刀布尔。4×M6 螺纹孔阵列 **9925ms → 2693ms**。
  - **增量重建缓存**：同一 `Engine` 实例按「特征前缀哈希」记住每步的 `(body, index, 刀具)`。
    - 完全不改再 build：**0ms**（六特征件原本 2855ms）
    - 只改最后一个特征：**约 1.0s**（只重算它 + 收尾建一次索引）
    - 改中间特征（f03）：它之后的全部重算，f01–f02 仍命中
    - 命中情况在 `cad.build` 返回的 `cached_steps` 与步骤 `note:"cached"` 里，GUI 日志会写「复用 N 步」
  - 六特征件（60×40×12 板 + 六角凸台 Ø24h14 + M8 螺纹孔 + 中心孔 Ø4 带护锥 + 矩形腔 + 圆凸台 Ø14h8 带 R2）：**2855ms**、542 面；6 特征复杂件（齿轮+弹簧+筋板+腰槽）约 4.3s。纯实体运算（板+孔+倒圆）仍在 50ms 级。
- NX 后端（`nxai/nx_kernel.py`）只实现了 ping/box/cylinder/boolean/measure/topo/export；fillet/chamfer/shell/extrude/revolve/pattern 在 NX 上会抛 `NX_OP_UNSTABLE`（NX10/12 builder 签名不同，须真机标定）。走内置 OCCT 内核不受影响。

---

## 附：文件地图

```
nxai/
  schema.py      spec 数据模型（Feature/Selector/Assertion/ModelSpec）
  topo.py        拓扑索引 + selector 解析（**没有 Tag 的关键**）
  engine.py      特征重放 + 断言 + 回滚 + 增量缓存
  sketch.py      2D 几何约束求解器（LM + 数值雅可比，13 种约束）
  kernel/        occt.py（内置内核） / base.py（接口）
  nx_kernel.py   接真 NX 的后端（TCP 9527/9528）
  __init__.py    包标记 + __version__（缺了它 from nxai.xxx 会 ImportError）
  cli.py         python -m nxai.cli build/topo/verify/init
  mcp_server.py  22 个 cad.* MCP 工具（stdio）
  serve.py       不依赖 cwd 的 MCP 启动器
  app/
    main.py      入口：python -m nxai.app.main
    window.py    主窗口（树/视口/参数/AI/日志）
    viewport.py  QWebEngineView 封装 + console 事件通道
    mesh.py      OCC → 三角化数组
    ai_client.py 任意 OpenAI 兼容端点 + JSON 抽取
    api_server.py 本地 HTTP 控制面
    web/         index.html / app.js / three.min.js
  examples/      bracket.json / flange.json / five-ops.json / screw-M10.json
                 coupling-star.json / flange-cover.json（约束草图 + O 圈槽 + 螺纹孔阵列）
```
