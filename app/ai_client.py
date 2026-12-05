"""ai_client.py -- 任何 OpenAI 兼容端点（DeepSeek / OpenAI / 中转站）都能用。

软件里填 Base URL + API Key + 模型名即可，不需要改代码。
"""

import json
import re

import httpx

SYSTEM_PROMPT = """你是 nxai 的建模助手。nxai 是一个参数化 CAD，用一份 JSON spec 描述零件。

只输出一个 JSON 对象，不要解释、不要 markdown 代码块之外的内容。格式：

{
  "schema": "nxai/1",
  "name": "part_name",
  "units": "mm",
  "features": [
    {"id": "f01", "op": "primitive", "params": {"type": "box", "origin": [0,0,0], "dims": {"length": 60, "width": 40, "height": 12}}},
    {"id": "f02", "op": "fillet", "params": {"edges": {"kind":"edge","where":{"tag":"vertical"},"pick":"all"}, "radius": 8}},
    {"id": "f03", "op": "hole", "params": {"position": [30,20,12], "diameter": 18, "depth": "through"}}
  ]
}

可用 op（分为两类，分类决定要不要再写 boolean）：

【A 新建实体 —— 结果会自动并入当前 body】
- primitive: type(box|cylinder|sphere|cone), origin, dims{length,width,height} 或 diameter/height
- torus: center, main_radius(R), tube_radius(r), axis
- tube: origin, outer_diameter, inner_diameter, height      （空心管，一步到位）
- prism: origin, sides, radius(外接圆半径), height, angle_offset_deg
- extrude: profile[[x,y],...], plane("XY"|"XZ"|"YZ"), distance, symmetric
- revolve: profile, plane, axis_point, axis_dir, angle_deg
- sweep: profile[[u,v],...], path[[x,y,z],...], corner_radius, corner_segments, closed
- pipe: diameter, path[[x,y,z],...], segments, corner_radius   （沿路径的圆管）
- loft: sections[{"profile":[[x,y],...],"plane":"XY","offset":[0,0,z]}, ...], ruled

【B 就地修改当前 body —— 结果已含原体，绝不能再写 boolean】
- fillet: edges(selector), radius
- chamfer: edges(selector), distance
- shell: faces(selector), thickness
- hole / pocket: position 或 "center" 或 at(面 selector), diameter, depth(数值或 "through"), type(simple|counterbore|countersink), cbore{diameter,depth}, csink{diameter,angle_deg}
- pattern: kind(linear|circular|mirror), params{count,pitch,axis_point,axis_dir,angle_deg}, target(feature|body)
- transform: translate[x,y,z] / rotate{axis_point,axis_dir,angle_deg} / scale / mirror("XY"|"XZ"|"YZ") / scale_origin
- draft: faces(selector), angle_deg, direction(拔模方向), neutral_point(中性面点)
- split: plane{point[x,y,z],normal[x,y,z]}, keep(both|positive|negative)
- offset: distance（正=涨大，负=缩小；整体偏置实体）
- boolean: op(unite|subtract|intersect), targets(selector 或数组), tools(selector 或数组)

选择器（selector）一律用几何谓词，不要用编号：
{"kind":"face|edge|body", "where":{...}, "pick":"all|first|largest|smallest|index|nearest", "near":[x,y,z], "index":0}
where 可用键：surface(plane|cylinder|cone|sphere|torus|bspline)、tag(top|bottom|cyl|vertical|horizontal|planar|circular)、normal[x,y,z]、normal_z(-1|0|1)、radius、area_min、length_min、closed(true)、centroid_z、centroid_near[x,y,z]
选"用户说的那个面"首选 pick:"nearest" + near:[x,y,z]——比堆条件可靠得多。

规则：
1. 单位 mm，Z 向上。
2. B 类就地特征（fillet/chamfer/shell/hole/pocket/pattern/transform/draft/split/offset）不要再写 boolean。
3. 每个关键特征挂断言：{"kind":"bbox","expected":[x,y,z],"tol":0.1} 或 {"kind":"volume","expected":数值,"tol":50}。
4. 只输出 JSON。"""


class AIError(Exception):
    pass


def extract_json(text):
    """从模型回复里抠出第一个完整 JSON 对象。"""
    if not text:
        raise AIError("空回复")
    t = text.strip()
    fence = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", t, re.S)
    if fence:
        t = fence.group(1)
    start = t.find("{")
    if start < 0:
        raise AIError("回复里没有 JSON")
    depth = 0
    in_str = False
    esc = False
    for i in range(start, len(t)):
        ch = t[i]
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
            continue
        if ch == '"':
            in_str = True
        elif ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                raw = t[start:i + 1]
                try:
                    return json.loads(raw)
                except Exception as e:
                    raise AIError("JSON 解析失败: %s" % e)
    raise AIError("JSON 不完整")


class AIClient:
    def __init__(self, base_url="", api_key="", model="", timeout=180.0):
        self.base_url = (base_url or "").rstrip("/")
        self.api_key = api_key or ""
        self.model = model or ""
        self.timeout = float(timeout)

    @property
    def configured(self):
        return bool(self.base_url and self.api_key and self.model)

    def chat(self, messages, temperature=0.2):
        if not self.configured:
            raise AIError("还没配置 AI：请先在「AI → 设置」里填 Base URL / API Key / 模型名")
        url = self.base_url
        if not url.endswith("/chat/completions"):
            url = url + "/chat/completions"
        headers = {"Content-Type": "application/json"}
        if self.api_key:
            headers["Authorization"] = "Bearer " + self.api_key
        body = {"model": self.model, "messages": messages, "temperature": temperature, "stream": False}
        try:
            with httpx.Client(timeout=self.timeout) as c:
                r = c.post(url, headers=headers, json=body)
        except Exception as e:
            raise AIError("请求失败: %s" % e)
        if r.status_code >= 400:
            raise AIError("HTTP %s: %s" % (r.status_code, r.text[:400]))
        try:
            data = r.json()
        except Exception:
            raise AIError("响应不是 JSON: %s" % r.text[:300])
        try:
            return data["choices"][0]["message"]["content"]
        except Exception:
            raise AIError("响应结构不认识: %s" % json.dumps(data)[:300])

    def spec_from_prompt(self, prompt, current_spec=None):
        msgs = [{"role": "system", "content": SYSTEM_PROMPT}]
        if current_spec:
            msgs.append({
                "role": "user",
                "content": "当前 spec（在此基础上修改）：\n" + json.dumps(current_spec, ensure_ascii=False),
            })
        msgs.append({"role": "user", "content": prompt})
        return extract_json(self.chat(msgs))
