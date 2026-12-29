"""판 구멍 검사 (v4): 관통 구멍-슬롯, 구멍-판 가장자리, 구멍-구멍 거리 (layout_v4_frame.json). 같은 중심(자리파기)은 한 구멍으로 봄"""
import json, math, sys
d = json.load(open(sys.argv[1]))["components"]
WASH = {3.4: 3.5, 2.9: 3.0, 2.4: 2.5, 6.5: 4.6}     # 나사 머리·와셔·너트 반지름
def rect_dist(x, y, r):
    x0, y0, x1, y1 = min(r[1], r[3]), min(r[2], r[4]), max(r[1], r[3]), max(r[2], r[4])
    dx = max(x0 - x, 0, x - x1); dy = max(y0 - y, 0, y - y1)
    return math.hypot(dx, dy) if dx or dy else -min(x - x0, x1 - x, y - y0, y1 - y)
bad = 0
for c in d:
    if c["group"] != "plates": continue
    holes, slots, outline = {}, [], None
    for f in c["features"]:
        op, b, nm, ax, a0, a1, shapes = f[:7]
        for s in shapes:
            if op == "new" and outline is None: outline = s; z0, z1 = a0, a1
            elif op == "cut" and ax == "z" and s[0] == "c" and s[3] < 10:
                k = (round(s[1], 2), round(s[2], 2)); holes[k] = max(holes.get(k, 0), WASH.get(s[3], s[3] / 2 + 1.0))
            elif op == "cut" and s[0] == "rr": slots.append(s)
            elif op == "cut" and s[0] == "r" and ax == "z" and a0 < z0 and a1 > z1: slots.append(("rr",) + tuple(s[1:5]) + (0,))   # 관통 컷만
    H = list(holes.items())
    for (x, y), w in H:
        e = min(x - outline[1], outline[3] - x, y - outline[2], outline[4] - y)
        if e < w + 1: print(c["name"][:6], "가장자리", (x, y), round(e, 1)); bad += 1
        for s in slots:
            g = rect_dist(x, y, s)
            if g < w + 1.5: print(c["name"][:6], "슬롯", (x, y), [round(v, 1) for v in s[1:5]], "여유", round(g - w, 1)); bad += 1
        for (x2, y2), w2 in H:
            if (x2, y2) > (x, y) and math.hypot(x - x2, y - y2) < w + w2 + 1: print(c["name"][:6], "구멍끼리", (x, y), (x2, y2), round(math.hypot(x - x2, y - y2), 1)); bad += 1
print("문제", bad)
