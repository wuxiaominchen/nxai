
    # ------------------------------------------------ 文字（TTF 轮廓 → B-rep）
    def _ttf_rings(self, text, font_path, height, font_index=0, char_spacing=0.0,
                   seg_q=6, seg_c=10):
        """把一段文字转成若干闭合点环（已缩放、已按基线左端对齐），返回 [rings_per_glyph]。
        TTF 字形是二次贝塞尔，这里离散成折线 —— 后面统一走 MakePolygon 建面。"""
        try:
            from fontTools.ttLib import TTFont
            from fontTools.pens.recordingPen import DecomposingRecordingPen
        except Exception as e:
            raise KernelError("PARAM_INVALID", "text needs fontTools (pip install fonttools): %r" % (e,))
        if not os.path.isfile(font_path):
            raise KernelError("PARAM_INVALID", "font not found: %s" % font_path)
        f = TTFont(font_path, fontNumber=int(font_index or 0))
        upem = float(f["head"].unitsPerEm or 1000)
        gset = f.getGlyphSet()
        cmap = f.getBestCmap() or {}
        s = float(height) / upem

        def _flat(value):
            """RecordingPen 指令 → 闭合环点列（字形单位）。"""
            rings, cur, start, last = [], [], None, None
            def _q(p0, c, p1, n):
                out = []
                for i in range(1, n + 1):
                    t = i / float(n)
                    mt = 1.0 - t
                    out.append((mt * mt * p0[0] + 2 * mt * t * c[0] + t * t * p1[0],
                                mt * mt * p0[1] + 2 * mt * t * c[1] + t * t * p1[1]))
                return out
            def _c(p0, c1, c2, p1, n):
                out = []
                for i in range(1, n + 1):
                    t = i / float(n)
                    mt = 1.0 - t
                    a, b, cc, d = mt ** 3, 3 * mt * mt * t, 3 * mt * t * t, t ** 3
                    out.append((a * p0[0] + b * c1[0] + cc * c2[0] + d * p1[0],
                                a * p0[1] + b * c1[1] + cc * c2[1] + d * p1[1]))
                return out
            for op, args in value:
                if op == "moveTo":
                    if len(cur) > 2:
                        rings.append(cur)
                    cur = [tuple(args[0])]
                    start = last = tuple(args[0])
                elif op == "lineTo":
                    p = tuple(args[0])
                    cur.append(p)
                    last = p
                elif op == "qCurveTo":
                    pts = list(args)
                    implicit = pts[-1] is None
                    offs = pts[:-1] if implicit else pts[:-1]
                    end = start if implicit else tuple(pts[-1])
                    seq = [tuple(o) for o in offs]
                    p0 = last
                    if len(seq) == 1:
                        cur.extend(_q(p0, seq[0], end, seg_q))
                    else:
                        # TrueType 隐含 on-curve 点 = 相邻 off 点中点
                        for i in range(len(seq)):
                            nxt = seq[i + 1] if i + 1 < len(seq) else end
                            if i + 1 < len(seq):
                                mid = ((seq[i][0] + seq[i + 1][0]) / 2.0,
                                       (seq[i][1] + seq[i + 1][1]) / 2.0)
                            else:
                                mid = end
                            cur.extend(_q(p0, seq[i], mid, seg_q))
                            p0 = mid
                    last = end
                elif op == "curveTo":
                    seq = [tuple(a) for a in args]
                    p0 = last
                    # 可能是多段三次
                    i = 0
                    while i + 2 < len(seq) + 0 and i + 3 <= len(seq):
                        c1, c2, p1 = seq[i], seq[i + 1], seq[i + 2]
                        cur.extend(_c(p0, c1, c2, p1, seg_c))
                        p0 = p1
                        i += 3
                    last = p0
                elif op in ("closePath", "endPath"):
                    if len(cur) > 2:
                        rings.append(cur)
                    cur, last = [], None
                    if op == "endPath":
                        start = None
            if len(cur) > 2:
                rings.append(cur)
            return rings

        glyphs = []
        pen_x = 0.0
        for ch in str(text):
            gname = cmap.get(ord(ch))
            if gname is None:
                pen_x += height * 0.5 + char_spacing
                continue
            pen = DecomposingRecordingPen(gset)
            gset[gname].draw(pen)
            rings = _flat(pen.value)
            out = []
            for r in rings:
                out.append([(pen_x + p[0] * s, p[1] * s) for p in r])
            if out:
                glyphs.append(out)
            try:
                adv = float(gset[gname].width) * s
            except Exception:
                adv = height * 0.6
            pen_x += adv + char_spacing
        return glyphs, pen_x

    def _ring_area(self, pts):
        a = 0.0
        n = len(pts)
        for i in range(n):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            a += x1 * y2 - x2 * y1
        return a * 0.5

    def _point_in_ring(self, p, pts):
        x, y = p
        inside = False
        n = len(pts)
        j = n - 1
        for i in range(n):
            xi, yi = pts[i]
            xj, yj = pts[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-30) + xi):
                inside = not inside
            j = i
        return inside

    def _glyph_faces(self, glyph_rings, z=0.0):
        """一个字形 → 若干平面 face（外环建面，内环（如"回"字的孔）作为孔的 wire 加进去）。"""
        rings = []
        for r in glyph_rings:
            pts = [(p[0], p[1]) for p in r]
            if len(pts) < 3:
                continue
            if abs(self._ring_area(pts)) < 1e-9:
                continue
            rings.append(pts)
        if not rings:
            return []
        rings.sort(key=lambda p: -abs(self._ring_area(p)))
        outers, inners = [], []
        for pts in rings:
            if self._ring_area(pts) > 0:
                outers.append(pts)
            else:
                inners.append(pts)
        if not outers:
            outers = [list(reversed(p)) for p in rings[:1]]
            inners = []
        faces = []
        for outer in outers:
            mk = None
            try:
                poly = BRepBuilderAPI_MakePolygon()
                for p in outer:
                    poly.Add(gp_Pnt(p[0], p[1], z))
                poly.Close()
                mk = BRepBuilderAPI_MakeFace(poly.Wire(), True)
            except Exception:
                mk = None
            if mk is None or not mk.IsDone():
                continue
            for inner in inners:
                if not self._point_in_ring(inner[0], outer):
                    continue
                try:
                    pi = BRepBuilderAPI_MakePolygon()
                    for p in inner:
                        pi.Add(gp_Pnt(p[0], p[1], z))
                    pi.Close()
                    mk.Add(pi.Wire())
                except Exception:
                    pass
            try:
                faces.append(mk.Face())
            except Exception:
                pass
        return faces

    def text_shape(self, text, height=10.0, depth=1.0, font=None, font_index=0,
                   char_spacing=0.0, position=(0.0, 0.0, 0.0), angle_deg=0.0,
                   align="left"):
        """文字实体：TTF 轮廓 → 平面 face → 沿 +Z 拉伸到 depth。返回一个 solid/compound。"""
        if not text:
            raise KernelError("PARAM_INVALID", "text is empty")
        fp = font or self._default_font()
        glyphs, total_w = self._ttf_rings(text, fp, height, font_index, char_spacing)
        if not glyphs:
            raise KernelError("PARAM_INVALID", "no glyph outline for text=%r (font=%s)" % (text, fp))
        al = str(align or "left").lower()[:1]
        dx = 0.0
        if al == "c":
            dx = -total_w / 2.0
        elif al == "r":
            dx = -total_w
        faces = []
        for g in glyphs:
            shifted = [[(p[0] + dx, p[1]) for p in r] for r in g]
            faces.extend(self._glyph_faces(shifted, 0.0))
        if not faces:
            raise KernelError("GEOM_FAILED", "text: no face built from glyphs")
        solids = []
        vec = gp_Vec(0.0, 0.0, float(depth))
        for fc in faces:
            try:
                pr = BRepPrimAPI_MakePrism(fc, vec)
                if pr.IsDone():
                    solids.append(pr.Shape())
            except Exception:
                pass
        if not solids:
            raise KernelError("GEOM_FAILED", "text: prism failed")
        sh = self._fuse_many(solids) if len(solids) > 1 else solids[0]
        sh = self._fix_orientation(sh)
        px, py, pz = [float(v) for v in (position or (0.0, 0.0, 0.0))]
        if abs(px) > 1e-12 or abs(py) > 1e-12 or abs(pz) > 1e-12:
            sh = self.transform(sh, translate=(px, py, pz))
        if abs(float(angle_deg)) > 1e-9:
            sh = self.transform(sh, rotate={"axis_point": [px, py, pz],
                                            "axis_dir": [0.0, 0.0, 1.0],
                                            "angle_deg": float(angle_deg)})
        return self._check(sh, "text")

    def _default_font(self):
        for p in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf",
                  "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/Deng.ttf",
                  "/System/Library/Fonts/PingFang.ttc",
                  "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
            if os.path.isfile(p):
                return p
        raise KernelError("PARAM_INVALID", "no usable TTF/OTC font found; pass font=<path>")

