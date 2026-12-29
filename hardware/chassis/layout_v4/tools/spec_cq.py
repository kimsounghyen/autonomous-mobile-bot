"""parts_spec 기능 목록 -> CadQuery 바디"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cadquery as cq
import parts_spec as S

AX = {"x": (1, 2), "y": (0, 2), "z": (0, 1)}


def _solid(axis, a0, a1, sh):
    i = "xyz".index(axis); u, v = AX[axis]
    if sh[0] == "r":
        lo = [0, 0, 0]; hi = [0, 0, 0]
        lo[i], hi[i] = a0, a1
        lo[u], lo[v], hi[u], hi[v] = min(sh[1], sh[3]), min(sh[2], sh[4]), max(sh[1], sh[3]), max(sh[2], sh[4])
        return cq.Solid.makeBox(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], cq.Vector(*lo))
    if sh[0] in ("rr", "hex"):
        pl = {"z": "XY", "y": "XZ", "x": "YZ"}[axis]
        if sh[0] == "rr":
            u0, v0, u1, v1, r = min(sh[1], sh[3]), min(sh[2], sh[4]), max(sh[1], sh[3]), max(sh[2], sh[4]), sh[5]
            w = cq.Workplane("XY").rect(u1 - u0, v1 - v0).extrude(a1 - a0).edges("|Z").fillet(r).translate(((u0 + u1) / 2, (v0 + v1) / 2, a0))
        else:
            w = cq.Workplane("XY").polygon(6, sh[3] / 0.866025).extrude(a1 - a0).translate((sh[1], sh[2], a0))
        assert axis == "z", "rr/hex 는 z 축만"
        return w.val()
    p = [0, 0, 0]; p[i] = a0; p[u], p[v] = sh[1], sh[2]
    d = [0, 0, 0]; d[i] = 1
    return cq.Solid.makeCylinder(sh[3] / 2, a1 - a0, cq.Vector(*p), cq.Vector(*d))


def build(features):
    """-> {바디이름: Workplane} (만든 순서 유지)"""
    bodies = {}
    for f in features:
        op, tgt, name, axis, a0, a1, shapes = f[:7]
        tool = None
        for sh in shapes:
            s = cq.Workplane().add(_solid(axis, a0, a1, sh))
            tool = s if tool is None else tool.union(s)
        if len(f) > 7 and f[7]:              # 기울인 좌표계: 도구를 T·Rz·Rx 로 옮김
            rz, rx, t = f[7]
            if rx:
                tool = tool.rotate((0, 0, 0), (1, 0, 0), rx)
            if rz:
                tool = tool.rotate((0, 0, 0), (0, 0, 1), rz)
            tool = tool.translate(tuple(t))
        if op == "new":
            bodies[tgt] = tool if tgt not in bodies else bodies[tgt].union(tool)
        else:
            for t in tgt.split("+"):
                if t in bodies:
                    bodies[t] = bodies[t].union(tool) if op == "join" else bodies[t].cut(tool)
    return bodies


def part(key):
    """-> [(바디이름, Workplane, rgba)]"""
    fn = {k: f for k, n, f in S.CATALOG}[key]
    out = [(n, w, S.color_of(n)) for n, w in build(fn()).items()]
    here = os.path.dirname(os.path.abspath(__file__))
    for fname, off, bname in S.STEP_IMPORTS.get(key, []):
        for p in (os.path.join(here, fname), os.path.join(here, "../../../power_pcb", fname)):
            if os.path.exists(p):
                out.insert(0, (bname, cq.importers.importStep(p).translate(off), S.color_of(bname)))
                break
        else:
            print("STEP 없음:", fname)
    return out
