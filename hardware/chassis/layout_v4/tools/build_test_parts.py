"""테스트 출력 부품 2종 (2026-12-18 '테스트 부품 설계' PPT)

A 높이 테스트: 1층 판 조각(뒤 캐스터 구멍 2 + 오른쪽 모터 구멍 4를 이은 한 조각) + 뒤 캐스터 스페이서.
   확인용으로 오른쪽 XL430, 오른쪽 TB3 바퀴, 뒤 볼캐스터를 실제 자리(로봇 좌표)에 같이 넣음.
B 인서트 테스트: 2층·3층 판의 보스를 모양·높이 그대로 작은 시편 판에 모음 + 위 기둥 하나.
값은 모두 layout_v4_frame.json (배치 v4) 에서 그대로 가져옴.
사용: python build_test_parts.py <출력폴더>
"""
import os, sys, json, math, copy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import spec_cq as SC

OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True)
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # layout_v4/
FR = {c["name"].split()[0] + (" " + c["name"].split()[1] if c["name"].startswith(("COLUMN", "PRINT")) else ""): c for c in json.load(open(f"{L}/layout_v4_frame.json"))["components"]}
FRL = json.load(open(f"{L}/layout_v4_frame.json"))["components"]
PL = json.load(open(f"{L}/layout_v4_placements.json"))


def comp(prefix):
    return next(c for c in FRL if c["name"].startswith(prefix))


P1, T = 47.25, 6.0
P1T = P1 + T

# ================================================================ A 높이 테스트
MOT = [(x, -(46.5 + dy)) for x in (-28.0, -4.0) for dy in (-6.0, 6.0)]     # 오른쪽 모터 M2.5 탭 4
CST = [(-92.0, 0.0), (-52.0, 0.0)]                                         # 뒤 캐스터 스페이서 M3 2
fr = "PLATE1_test"
plate_piece = [
    ("new", fr, "판 조각: 캐스터 쪽 52x16", "z", P1, P1T, [("rr", -98, -8, -46, 8, 5.0)]),
    ("new", fr, "판 조각: 잇는 몸통 32x58 (캐스터 쪽·모터 쪽과 넓게 겹침)", "z", P1, P1T, [("rr", -56, -50, -24, 8, 5.0)]),
    ("new", fr, "판 조각: 모터 쪽 36x23", "z", P1, P1T, [("rr", -34, -58, 2, -35, 5.0)]),
    ("cut", fr, "모터 직결 M2.6x6 탭핑 Ø2.9", "z", P1 - 1, P1T + 1, [("c", x, y, 2.9) for x, y in MOT]),
    ("cut", fr, "M2.6 머리 자리 Ø5.5 깊이 3", "z", P1T - 3, P1T + 1, [("c", x, y, 5.5) for x, y in MOT]),
    ("cut", fr, "캐스터 스페이서 M3 Ø3.4", "z", P1 - 1, P1T + 1, [("c", x, y, 3.4) for x, y in CST]),
    ("cut", fr, "M3 머리 자리 Ø6.5 깊이 3.5", "z", P1T - 3.5, P1T + 1, [("c", x, y, 6.5) for x, y in CST]),
]
spacer = next(c for c in FRL if c["name"].startswith("PRINT 캐스터 스페이서 뒤"))
A_FRAME = [dict(name="출력 1: 1층 판 조각 (6T, 뒤 캐스터 구멍 2 + 오른쪽 모터 구멍 4)", group="printed", features=plate_piece),
           dict(name="출력 2: " + spacer["name"].replace("PRINT ", ""), group="printed", features=spacer["features"])]
A_PLACE = [p for p in PL if (p["key"] == "04_xl430_w250t" and p["name"] == "R") or (p["key"] == "05_tb3_wheel_isw01" and p["name"] == "R")
           or (p["key"] == "06_caster_fit0007" and p["name"] == "rear")]
assert len(A_PLACE) == 3, A_PLACE

# ================================================================ B 인서트 시편
def boss_coupon(plate, name, layout, box, zbase, comp_name):
    """plate 의 보스(join, 원) 와 그 보스 자리의 컷을 그대로 가져와 새 자리(layout)로 옮김. zbase = 원래 판 아랫면"""
    src = comp(plate)["features"]
    bosses = [(f, s) for f in src if f[0] == "join" for s in f[6] if s[0] == "c"]
    centers = [(s[1], s[2]) for f, s in bosses]
    assert len(centers) == len(layout), (plate, len(centers), len(layout))
    move = {c: (n[0] - c[0], n[1] - c[1]) for c, n in zip(centers, layout)}

    def near(u, v):
        c = min(centers, key=lambda q: math.hypot(q[0] - u, q[1] - v))
        return move[c] if math.hypot(c[0] - u, c[1] - v) < 8 else None
    F = [("new", name, "시편 판 6T", "z", 0.0, T, [("rr",) + tuple(box) + (4.0,)])]
    for f in src[1:]:
        op, b, nm, ax, a0, a1, shapes = f[:7]
        out = []
        for s in shapes:
            u, v = ((s[1] + s[3]) / 2, (s[2] + s[4]) / 2) if s[0] in ("r", "rr") else (s[1], s[2])
            d = near(u, v)
            if d is None:
                continue
            if s[0] == "c":
                out.append(("c", s[1] + d[0], s[2] + d[1], s[3]))
            else:
                out.append((s[0], s[1] + d[0], s[2] + d[1], s[3] + d[0], s[4] + d[1]) + tuple(s[5:]))
        if out:
            F.append((op, name, nm, ax, a0 - zbase, a1 - zbase, out))
    return dict(name=comp_name, group="printed", features=F)


P2, P3 = 115.25, 171.25
# 2층 보스 순서: 젯슨 4, IMU 2, OpenRB 4 (판 피처 순서). 간격 15
lay2 = [(10, 25), (25, 25), (40, 25), (55, 25), (70, 25), (85, 25), (10, 10), (25, 10), (40, 10), (55, 10)]
c2 = boss_coupon("PLATE2", "PLATE2_insert_test", lay2, (2, 3, 93, 33), P2,
                 "출력 3: 2층 보스 시편 (젯슨 Ø8x10 M2.5 4, IMU Ø8x12 M3 2, OpenRB Ø7x12: M2 인서트 2 + D컷 탭핑 2)")
# 3층: 라이다 3, 어댑터 4
lay3 = [(10, 10), (25, 10), (40, 10), (55, 8), (55, 21), (68, 8), (68, 21)]
c3 = boss_coupon("PLATE3", "PLATE3_insert_test", lay3, (3, 3, 75, 28), P3, "출력 4: 3층 보스 시편 (라이다 Ø10x8 M3 3, 어댑터 Ø7x5 M2 4)")
for f in c3["features"]:
    pass
col = comp("COLUMN 위 기둥")
z0 = col["features"][0][4]
cx, cy = col["features"][0][6][0][1], col["features"][0][6][0][2]
colf = []
for f in col["features"]:
    s = [sh for sh in f[6] if (sh[1], sh[2]) == (cx, cy)]
    colf.append((f[0], "COLUMN_test", f[2], f[3], f[4] - z0, f[5] - z0, [("c", 120.0, 18.0, sh[3]) for sh in s]))
c_col = dict(name="출력 5: " + col["name"].replace(" x4", "").replace("COLUMN ", "기둥 "), group="printed", features=colf)


def shift_y(c, dy):
    c = copy.deepcopy(c)
    F = []
    for f in c["features"]:
        sh = []
        for s in f[6]:
            if s[0] == "c":
                sh.append(("c", s[1], s[2] + dy, s[3]))
            else:
                sh.append((s[0], s[1], s[2] + dy, s[3], s[4] + dy) + tuple(s[5:]))
        F.append(tuple(f[:6]) + (sh,))
    c["features"] = F
    return c


B_FRAME = [c2, shift_y(c3, 45.0), c_col]

# ================================================================ 저장 + CadQuery 확인
for tag, frame, place in (("height", A_FRAME, A_PLACE), ("insert", B_FRAME, [])):
    json.dump(dict(components=frame), open(f"{OUT}/test_{tag}_frame.json", "w"), ensure_ascii=False, indent=0)
    json.dump(place, open(f"{OUT}/test_{tag}_placements.json", "w"), ensure_ascii=False, indent=1)
    for c in frame:
        for bn, w in SC.build([tuple(f) for f in c["features"]]).items():
            b = w.val().BoundingBox()
            print(tag, c["name"][:40], bn, "부피", round(w.val().Volume()), "mm3", "크기", round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1), "Z", round(b.zmin, 2), round(b.zmax, 2))
