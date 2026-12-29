# =====================================================================================
# 형상 엔진: 기능 목록 -> TemporaryBRepManager 바디 (스케치·피처를 안 만들어서 빠름)
# =====================================================================================
_tbm = adsk.fusion.TemporaryBRepManager.get()
_BT = adsk.fusion.BooleanTypes
HERE = os.path.dirname(os.path.abspath(__file__))


def cm(v):
    return v / 10.0


def _P(x, y, z):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def _xyz(axis, a, u, v):
    return {"x": (a, u, v), "y": (u, a, v), "z": (u, v, a)}[axis]


def _box_world(lo, hi, ang=0.0, c=None):
    """lo/hi (mm) 상자. ang 이 있으면 Z축으로 돌린 상자 (중심 c)"""
    cx, cy, cz = c if c else ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2)
    a = math.radians(ang)
    obb = adsk.core.OrientedBoundingBox3D.create(
        _P(cx, cy, cz), adsk.core.Vector3D.create(math.cos(a), math.sin(a), 0), adsk.core.Vector3D.create(-math.sin(a), math.cos(a), 0),
        cm(abs(hi[0] - lo[0])), cm(abs(hi[1] - lo[1])), cm(abs(hi[2] - lo[2])))
    return _tbm.createBox(obb)


def _union(a, b):
    if a is None:
        return b
    _tbm.booleanOperation(a, b, _BT.UnionBooleanType)
    return a


def _shape_tool(axis, a0, a1, sh):
    if sh[0] == "r":
        p, q = _xyz(axis, a0, sh[1], sh[2]), _xyz(axis, a1, sh[3], sh[4])
        lo = [min(p[i], q[i]) for i in range(3)]
        hi = [max(p[i], q[i]) for i in range(3)]
        return _box_world(lo, hi)
    if sh[0] == "c":
        return _tbm.createCylinderOrCone(_P(*_xyz(axis, a0, sh[1], sh[2])), cm(sh[3] / 2), _P(*_xyz(axis, a1, sh[1], sh[2])), cm(sh[3] / 2))
    if sh[0] == "rr":           # 둥근 사각형 = 상자 2 + 원기둥 4 (z 축)
        u0, v0, u1, v1, r = min(sh[1], sh[3]), min(sh[2], sh[4]), max(sh[1], sh[3]), max(sh[2], sh[4]), sh[5]
        t = _box_world((u0 + r, v0, a0), (u1 - r, v1, a1)) if u1 - u0 > 2 * r + 1e-3 else None
        if v1 - v0 > 2 * r + 1e-3:
            t = _union(t, _box_world((u0, v0 + r, a0), (u1, v1 - r, a1)))
        for u, v in ((u0 + r, v0 + r), (u1 - r, v0 + r), (u0 + r, v1 - r), (u1 - r, v1 - r)):
            t = _union(t, _shape_tool("z", a0, a1, ("c", u, v, 2 * r)))
        return t
    if sh[0] == "hex":          # 육각 = 회전한 상자 3개 (맞변 거리 sh[3])
        s = sh[3] / math.sqrt(3)
        t = None
        for ang in (0, 60, 120):
            t = _union(t, _box_world((0, 0, a0), (s, sh[3], a1), ang, (sh[1], sh[2], (a0 + a1) / 2)))
        return t
    raise ValueError(sh[0])


def build_bodies(features):
    """-> {바디 이름: [TemporaryBRep]}"""
    bodies = {}
    for f in features:
        op, tgt, name, axis, a0, a1, shapes = f[:7]
        tool = None
        for sh in shapes:
            tool = _union(tool, _shape_tool(axis, a0, a1, sh))
        if tool is None:
            continue
        if len(f) > 7 and f[7]:              # 기울인 좌표계 (전원 PCB 받침): T·Rz·Rx 로 옮김
            _tbm.transform(tool, matrix(*f[7]))
        if op == "new":
            if tgt in bodies:
                _union(bodies[tgt][0], tool)
            else:
                bodies[tgt] = [tool]
        else:
            for t in tgt.split("+"):
                for b in bodies.get(t, []):
                    _tbm.booleanOperation(b, _tbm.copy(tool), _BT.UnionBooleanType if op == "join" else _BT.DifferenceBooleanType)
    return bodies


# ---------------------------------------------------------------- 색
def look(des, rgba):
    key = "amb_" + "_".join("{:02x}".format(int(c * 255)) for c in rgba[:3])
    ap = des.appearances.itemByName(key)
    if ap:
        return ap
    base = None
    for libname in ("Fusion Appearance Library", "Fusion 360 Appearance Library"):
        lib = app.materialLibraries.itemByName(libname)
        if lib:
            for nm in ("Plastic - Matte (White)", "Paint - Enamel Glossy (White)", "Plastic - Glossy (White)"):
                base = lib.appearances.itemByName(nm)
                if base:
                    break
        if base:
            break
    if base is None:
        return None
    ap = des.appearances.addByCopy(base, key)
    for i in range(ap.appearanceProperties.count):
        cp = adsk.core.ColorProperty.cast(ap.appearanceProperties.item(i))
        if cp:
            cp.value = adsk.core.Color.create(int(rgba[0] * 255), int(rgba[1] * 255), int(rgba[2] * 255), 255)
            break
    return ap


def add_bodies(des, comp, bodies):
    for name, lst in bodies.items():
        if name.startswith("KEEPOUT_") and not SHOW_KEEPOUT:
            continue
        if name.startswith("MARK_") and not SHOW_MARK:
            continue
        try:
            ap = look(des, color_of(name))
        except Exception:
            ap = None
        for i, tb in enumerate(lst):
            b = comp.bRepBodies.add(tb)
            b.name = name if len(lst) == 1 else "{}_{}".format(name, i + 1)
            try:
                if ap:
                    b.appearance = ap
                if name.startswith("KEEPOUT_"):
                    b.opacity = 0.3
            except Exception:
                pass


# ---------------------------------------------------------------- 위치
def matrix(rz, rx, t):
    """배치 = T · Rz · Rx (먼저 X축 회전, 그다음 Z축 회전, 마지막 이동)"""
    m = adsk.core.Matrix3D.create()
    O = adsk.core.Point3D.create(0, 0, 0)
    if rx:
        m.setToRotation(math.radians(rx), adsk.core.Vector3D.create(1, 0, 0), O)
    if rz:
        r = adsk.core.Matrix3D.create()
        r.setToRotation(math.radians(rz), adsk.core.Vector3D.create(0, 0, 1), O)
        m.transformBy(r)
    tr = adsk.core.Matrix3D.create()
    tr.translation = adsk.core.Vector3D.create(cm(t[0]), cm(t[1]), cm(t[2]))
    m.transformBy(tr)
    return m


def import_step(comp, path, offset, name):
    im = app.importManager
    opt = im.createSTEPImportOptions(path)
    before = set(comp.occurrences.item(i).entityToken for i in range(comp.occurrences.count))
    im.importToTarget(opt, comp)
    for i in range(comp.occurrences.count):
        o = comp.occurrences.item(i)
        if o.entityToken in before:
            continue
        try:
            o.component.name = name
        except Exception:
            pass
        m = adsk.core.Matrix3D.create()
        m.translation = adsk.core.Vector3D.create(cm(offset[0]), cm(offset[1]), cm(offset[2]))
        o.transform = m


def new_comp(parent, name, m=None):
    occ = parent.occurrences.addNewComponent(m or adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def build_part(des, parent, key, title, m, skip=()):
    """구매 부품 하나: 부품 자기 좌표로 만들고 컴포넌트째 m 으로 옮김"""
    occ = new_comp(parent, title)
    comp = occ.component
    fn = {k: f for k, n, f in CATALOG}[key]
    feats = [f for f in fn() if not any(s in f[1] for s in skip)]
    for fname, off, bname in STEP_IMPORTS.get(key, []):
        path = os.path.join(HERE, fname)
        if USE_STEP and os.path.exists(path):
            import_step(comp, path, off, bname)
        elif fname in FALLBACK:
            feats = FALLBACK[fname]() + feats
    add_bodies(des, comp, build_bodies(feats))
    occ.transform = m
    return occ


# =====================================================================================
# 실행
# =====================================================================================
GROUPS = {"plates": "A 판 3장 (출력 6T, 열 삽입 너트)", "standoffs": "B 기둥·금속 서포트", "printed": "C 출력 부품",
          "0_drive": "0 구동 (판 아래)", "1_power": "1층 전원", "2_compute": "2층 연산·카메라", "3_sensor": "3층 센서"}


def build_all(des):
    root = des.rootComponent
    top = new_comp(root, ASM_TITLE).component
    sub = {}

    def group(g):
        nm = GROUPS.get(g, g)
        if nm not in sub:
            sub[nm] = new_comp(top, nm).component
        return sub[nm]
    for c in FRAME_DATA:                                   # 판·서포트·출력 부품: 로봇 좌표 그대로
        comp = new_comp(group(c["group"]), c["name"]).component
        add_bodies(des, comp, build_bodies([tuple(f) for f in c["features"]]))
    titles = {k: n for k, n, f in CATALOG}
    for p in PLACEMENTS_DATA:                              # 구매 부품: 층별
        build_part(des, group(p["group"]), p["key"], "{} ({})".format(titles[p["key"]], p["name"]),
                   matrix(p["rz"], p["rx"], p["t"]), p.get("skip", ()))
    ex = os.path.join(HERE, EXTRAS_STEP) if EXTRAS_STEP else ""
    if USE_STEP and ex and os.path.exists(ex):
        import_step(new_comp(top, "D 케이블·안테나 (참고)").component, ex, (0, 0, 0), "케이블·안테나")


def build_one(des, key):
    titles = {k: n for k, n, f in CATALOG}
    build_part(des, des.rootComponent, key, titles[key], adsk.core.Matrix3D.create())


def run(_context: str):
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        if not des:
            ui.messageBox("Design 작업공간에서 실행해 주세요.")
            return
        try:
            des.designType = adsk.fusion.DesignTypes.DirectDesignType   # 바디를 바로 넣으려면 직접 모델링 모드
        except Exception:
            pass
        if BUILD == "all":
            build_all(des)
        else:
            build_one(des, BUILD)
        app.activeViewport.fit()
        ui.messageBox("완료: " + (ASM_TITLE if BUILD == "all" else BUILD))
    except Exception:
        msg = "실패:\n" + traceback.format_exc()
        app.log(msg)
        ui.messageBox(msg)


def stop(_context: str):
    pass
