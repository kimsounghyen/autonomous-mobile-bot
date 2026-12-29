"""배치 v4 — 열 삽입 너트(황동 인서트) 기준으로 다시 짠 전체 조립 (2차 설계 검토 PPT 반영)

v3.1 대비
  - 판 3장 모두 출력(PETG) 6T. 부품 받침(보스)은 판과 한 몸으로 출력하고 열 삽입 너트를 넣음
  - 모터를 1층 판 아래에 바로 고정 (브래킷 없음). 캐스터 스페이서 26.75, 양 끝 인서트
  - 기둥: 출력 Ø10, 양 끝 M3 인서트. 아래 기둥(P1-P2) (±88, ±58), 위 기둥(P2-P3) (±74, ±58) 으로 엇갈림
  - XL4015·뒤판 없음. 라이다 어댑터 전원은 젯슨 USB 에서. SMA 2개는 3층 판 뒤 모서리
  - 배터리를 가운데(Y -21.5..21.5)로, 전원 PCB 는 왼쪽에 TILT 도 기울인 받침 위
  - 배터리 레일·뒤 멈춤턱은 1층 판과 한 몸
좌표: X 앞(+), Y 왼쪽(+), Z 위. 원점 = 두 바퀴 축 아래 바닥. 단위 mm.
사용: python build_layout_v4.py <출력폴더>
"""
import os, sys, json, math
import cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ref_parts as R
import spec_cq as SC
from ref_parts import B, ZC, CYL, union_all

OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True)
V = "v4"

# ---------------- 열 삽입 너트 (구매한 키트: 이름 = 나사 x 길이 x 바깥지름). 구멍 = 바깥지름 - 0.5, 깊이 = 길이 + 1
INS = {  # 키: (이름, 구멍 지름, 깊이)
    "M3": ("M3x5x5", 4.5, 6.0),        # 구조용 (기둥, 캐스터 스페이서, 받침 다리, 라이다 받침)
    "M3s": ("M3x4x4.5", 4.0, 5.0),     # 얇은 곳 (전원 PCB 받침 보스)
    "M2.5": ("M2.5x5x3.5", 3.2, 6.0),  # 젯슨
    "M2": ("M2x3x3.5", 3.2, 4.0),      # 라이다 어댑터, OpenRB
}
CLR = {"M3": 3.4, "M2.5": 2.9, "M2": 2.4}   # 나사 통과 구멍

# ---------------- 기준 치수
AXLE_Z = 33.0
XL_Y = 46.5
HORN_FACE = XL_Y + 19.0
TRACK = 2 * (HORN_FACE + 17.5 / 2)          # 148.5 (v3 와 같음)
T = 6.0                                       # 판 두께 (출력, 인서트가 들어가도록)
P1 = 47.25                                    # 1층 판 아랫면 = XL430 윗면 (모터 직결)
P1T = P1 + T
PL_L, PL_W, PL_R = 200.0, 136.0, 10.0
COL_D = 10.0
COL12 = [(x, y) for x in (-88, 88) for y in (-58, 58)]     # 아래 기둥
COL23 = [(x, y) for x in (-74, 74) for y in (-58, 58)]     # 위 기둥 (안쪽으로 14 엇갈림)
CASTER_LIFT = 0.5
CASTER_Z0 = 20.0 + CASTER_LIFT
CASTER_SPACER = P1 - CASTER_Z0                # 26.75
RAIL_H, RAIL_W = 12.0, 4.0
TILT = float(os.environ.get("TILT", "45"))   # 전원 PCB 기울기 (도)
JET_SO, RB_BOSS, RB_SO, ADP_SO, LID_MOUNT_H = 10.0, 2.0, 12.0, 5.0, 8.0
ORANGE, GREY = (0.98, 0.55, 0.15, 1), (0.85, 0.88, 0.90, 1)

items = []        # (그룹, 이름, Workplane, 색)
PLACEMENTS = []   # Fusion 용 구매 부품 배치
FRAME = []        # Fusion 용 출력 부품 (기능 목록)


def put(group, parts, rz=0.0, rx=0.0, t=(0, 0, 0), prefix="", key=None, skip=()):
    if key:
        PLACEMENTS.append(dict(key=key, name=prefix.rstrip(":_") or key, group=group, rz=rz, rx=rx, t=[round(v, 3) for v in t], skip=list(skip)))
    for nm, w, c in parts:
        if any(s in nm for s in skip):
            continue
        if rx:
            w = w.rotate((0, 0, 0), (1, 0, 0), rx)
        if rz:
            w = w.rotate((0, 0, 0), (0, 0, 1), rz)
        items.append((group, prefix + nm, w.translate(t), c))


def to_robot(local, rz, t):
    x, y = local[:2]
    a = math.radians(rz)
    return (round(x * math.cos(a) - y * math.sin(a) + t[0], 2), round(x * math.sin(a) + y * math.cos(a) + t[1], 2))


def to3(p, rz, rx, t):
    """부품 좌표 점 -> 로봇 좌표 (T·Rz·Rx)"""
    x, y, z = p
    a, b = math.radians(rx), math.radians(rz)
    y, z = y * math.cos(a) - z * math.sin(a), y * math.sin(a) + z * math.cos(a)
    x, y = x * math.cos(b) - y * math.sin(b), x * math.sin(b) + y * math.cos(b)
    return (round(x + t[0], 2), round(y + t[1], 2), round(z + t[2], 2))


def frame(name, group, feats, level):
    """출력 부품: 기능 목록 하나로 Fusion(FRAME)과 CadQuery(items) 둘 다 만듦"""
    FRAME.append(dict(name=name, group=group, features=feats))
    for bn, w in SC.build(feats).items():
        k = sum(1 for it in items if it[1] == bn or it[1].startswith(bn + "_#"))
        items.append(("frame_" + level, bn + (f"_#{k + 1}" if k else ""), w, GREY if bn.startswith("PLATE") else ORANGE))


def c(pts, d):
    return [("c", x, y, d) for x, y in pts]


def ins_top(body, pts, kind, ztop, label="", fr=None):
    nm, d, dep = INS[kind]
    return ("cut", body, f"인서트 {nm} Ø{d} 깊이 {dep:g} (위에서) {label}", "z", ztop - dep, ztop + 0.01, c(pts, d)) + ((fr,) if fr else ())


def ins_bot(body, pts, kind, zbot, label=""):
    nm, d, dep = INS[kind]
    return ("cut", body, f"인서트 {nm} Ø{d} 깊이 {dep:g} (아래에서) {label}", "z", zbot - 0.01, zbot + dep, c(pts, d))


# ================================================================ 0층 (판 아래): 구동부
put("0_drive", R.xl430(), t=(0, XL_Y, AXLE_Z), prefix="L:", key="04_xl430_w250t")
put("0_drive", R.xl430(), rx=180, t=(0, -XL_Y, AXLE_Z), prefix="R:", key="04_xl430_w250t")
put("0_drive", R.tb3_wheel(), t=(0, HORN_FACE, AXLE_Z), prefix="L:", key="05_tb3_wheel_isw01")
put("0_drive", R.tb3_wheel(), rx=180, t=(0, -HORN_FACE, AXLE_Z), prefix="R:", key="05_tb3_wheel_isw01")
for cx, nm in ((72, "front"), (-72, "rear")):
    put("0_drive", R.fit0007(), t=(cx, 0, CASTER_Z0), prefix=f"{nm}:", key="06_caster_fit0007")   # 2026-12-28 W420 -> DFRobot FIT0007 (높이 20 같음)
MOTOR_SCREWS = [(x, s * (XL_Y + dy)) for s in (1, -1) for x in (-28.0, -4.0) for dy in (-6.0, 6.0)]   # XL430 윗면 M2.5 탭
for cx, nm in ((72, "앞"), (-72, "뒤")):
    h = [(cx - 20, 0.0), (cx + 20, 0.0)]
    frame(f"PRINT 캐스터 스페이서 {nm} {CASTER_SPACER:.2f} (양 끝 M3 인서트)", "printed", [
        ("new", "PRINT_caster_spacer", "스페이서 52x14", "z", CASTER_Z0, P1, [("rr", cx - 26, -7, cx + 26, 7, 5.0)]),
        ins_bot("PRINT_caster_spacer", h, "M3", CASTER_Z0, "캐스터 쪽"),
        ins_top("PRINT_caster_spacer", h, "M3", P1, "판 쪽")], "0")

# ================================================================ 1층: 배터리 가운데 + 기울인 전원 PCB
BAT_T = (R.BAT_L / 2, R.BAT_W / 2, P1T)          # rz 180 -> X -68.5..68.5, Y -21.5..21.5 (가운데), 리드는 앞(+X)
put("1_power", R.battery_3s6000(), rz=180, t=BAT_T, prefix="BAT:", key="07_battery_3s_6000", skip=("BAT_wire", "BAT_XT60", "BAT_balance"))
put("1_power", R.c66_alarm(), rz=180, t=(60.0, 12.5, P1T + R.BAT_H), prefix="BAT:C66_", key="09_c66_alarm")

# 전원 PCB: rz 180 (J1 앞, J2/J3 뒤) + X 축으로 TILT 기울임. 부품 면이 바깥(+Y)·위를 봄, 안쪽 변이 높음
BOSS_H, CR_T, CR_M = 4.0, 4.0, 3.0                 # 받침 보스 높이, 받침 판 두께, 판 여백
CR_Z0 = -1.6 - BOSS_H - CR_T                       # 받침 판 아랫면 (PCB 좌표)
_ca, _sa = math.cos(math.radians(TILT)), math.sin(math.radians(TILT))
_pcb0 = [(n, w.rotate((0, 0, 0), (1, 0, 0), TILT).rotate((0, 0, 0), (0, 0, 1), 180), col) for n, w, col in R.power_pcb()]
_ymax = max(w.val().BoundingBox().ymax for n, w, col in _pcb0 if "KEEPOUT" not in n and "MARK" not in n)
_ymax = max(_ymax, -(-CR_M) * _ca + CR_Z0 * _sa)                 # 받침 바깥 아래 모서리
_zmin = (-CR_M) * _sa + CR_Z0 * _ca
PCB_FWD = 20.0                                                    # 앞 자리: 받침째 앞으로 20 (1층 판 구멍 4개 더)
PCB_SHIFT = float(os.environ.get("PCB_SHIFT", "0"))               # 0 = 기본 자리, 20 = 앞 자리 (검사용)
PCB_X = 48.2 + PCB_SHIFT                                          # 보드 X 48.2(J1 쪽) .. -46.8(J2/J3 쪽): XT60 플러그 자리가 앞·뒤 기둥(±88) 사이에 겨우 들어감
PCB_T = (PCB_X, round(62.0 - _ymax, 2), round(P1T + 3.0 - _zmin, 2))  # 가장 바깥 = Y 62 (바퀴 안쪽 65.5), 가장 낮은 곳 = 판 위 3
put("1_power", R.power_pcb(), rz=180, rx=TILT, t=PCB_T, prefix="PCB:", key="15_power_pcb_v1_2")
FR = [180.0, TILT, list(PCB_T)]                     # 받침의 기울인 좌표계 = PCB 좌표계
_LEGS0 = [(38.0, 48.0), (18.0, 28.0), (-46.0, -36.0)]   # 받침 다리 3장 (기본 자리 기준). 모터(X -35.2..11.2) 위에는 판 아래 볼트가 못 들어감
WALL_X = [(a + PCB_SHIFT, b + PCB_SHIFT) for a, b in _LEGS0]
#  기본 자리: 세 다리 모두 볼트 (X -41, 23, 43).  앞 자리(+20): 앞·가운데 다리 볼트 (X 63, 43), 뒤 다리(X -21)는 모터 위라 볼트 없이 얹힘
_outer = to3((0, -CR_M, CR_Z0), 180, TILT, PCB_T)  # 받침 바깥 아래 모서리 (로봇 좌표)
WALL_Y0 = 22.0 + RAIL_W + 1.0                        # 레일 바깥 + 1
WALL_Y1 = _outer[1]
plane_z = lambda y: _outer[2] + (_outer[1] - y) * math.tan(math.radians(TILT))   # 받침 아랫면 높이
WALL_BOLT = [(sum(xx) / 2, y) for xx in WALL_X for y in (WALL_Y0 + 4.0, WALL_Y1 - 8.0)]          # 받침 다리 인서트 (받침과 같이 움직임)
_by = (WALL_Y0 + 4.0, WALL_Y1 - 8.0)
P1_CRADLE_HOLES = [((a + b) / 2 + d, y) for d, legs in ((0.0, _LEGS0), (PCB_FWD, _LEGS0[:2])) for a, b in legs for y in _by]
P1_CRADLE_HOLES = sorted(set((round(x, 2), round(y, 2)) for x, y in P1_CRADLE_HOLES))      # X -41, 23, 43, 63 (8개)
cr = "PRINT_pcb_cradle"
frame(f"PRINT 전원 PCB 받침 (기울기 {TILT:g}°, M3 인서트)", "printed", [
    ("new", cr, "다리 3장 10T (로봇 좌표)", "z", P1T, plane_z(WALL_Y0) + 20, [("r", x0, WALL_Y0, x1, WALL_Y1) for x0, x1 in WALL_X]),
    ("cut", cr, "다리 윗부분을 받침 아랫면에 맞춰 자름", "z", CR_Z0, CR_Z0 + 80, [("r", -20, -40, 120, 130)], FR),
    ("join", cr, f"받침 판 {CR_T:g}T", "z", CR_Z0, CR_Z0 + CR_T, [("r", -CR_M, -CR_M, 95 + CR_M, 60 + CR_M)], FR),
    ("join", cr, f"보스 Ø8 x{BOSS_H:g}", "z", CR_Z0 + CR_T, -1.6, c(R.PWR_HOLES, 8.0), FR),
    ("cut", cr, "창 (무게·바람, 가운데 다리 자리는 남김)", "z", CR_Z0 - 1, CR_Z0 + CR_T + 0.01, [("r", 34, 10, 81, 50)], FR),
    ins_top(cr, R.PWR_HOLES, "M3s", -1.6, "PCB 나사 M3x6", FR),
    ("cut", cr, "나사 끝 여유 Ø3.4", "z", CR_Z0 - 1, -1.6, c(R.PWR_HOLES, 3.4), FR),
    ins_bot(cr, WALL_BOLT, "M3", P1T, "판 아래에서 M3x10"),
], "1")
pcb_bottom_z = round(plane_z(WALL_Y1 - 8.0) - P1T, 1)

# ================================================================ 높이: 1층 위 부품 꼭대기 + 3 = 2층 판 아랫면
_lv1 = [w.val().BoundingBox().zmax for g, n, w, col in items if (g == "1_power" or n == cr) and "KEEPOUT" not in n and "MARK" not in n]
S12 = math.ceil(max(_lv1) + 3.0 - P1T)
P2 = P1T + S12
P2T = P2 + T
JET_T = (-68.0, 50.0, P2T + JET_SO)
_jet_top = JET_T[2] + 29.87 + 10.0                 # 방열판 윗면 + 팬 흡기 10
S23 = math.ceil(_jet_top - P2T)
P3 = P2T + S23
P3T = P3 + T

# ================================================================ 2층
put("2_compute", R.jetson_j401(), rz=-90, t=JET_T, prefix="JET:", key="01_jetson_orin_nx_j401")
RB_T = (57.0, -33.0, P2T + RB_SO)
put("2_compute", R.openrb150(), rz=90, t=RB_T, prefix="RB:", key="02_openrb150")
put("2_compute", R.webcam(), t=(85.0, 0.0, P2T), prefix="CAM:", key="12_webcam_abko_apc850")
IMU_SO = RB_SO                                     # OpenRB 와 같은 높이 (사용자 그림: 판에서 띄워 OpenRB 옆에 나란히)
IMU_T = (30.0, 4.0, P2T + IMU_SO)                 # GY-521 (rz 90): 헤더가 OpenRB 쪽(+X, X 30), 구멍 2개가 젯슨 쪽(X 16.2). 보드 X 13.6..30, Y 4..25.2
put("2_compute", R.imu_gy521(), rz=90, t=IMU_T, prefix="IMU:", key="16_imu_gy521")
_e, _W = 2.6, 16.4
IMU_H = [to_robot(h, 90, IMU_T) for h in [(_e, _W - _e), (21.2 - _e, _W - _e)]]
jet_h = [to_robot(h, -90, JET_T) for h in R.J401_HOLES]
rb_h = [to_robot(h, 90, RB_T) for h in R.RB_HOLES]
SO = (0.75, 0.75, 0.72, 1)
RB_PIN = [rb_h[0], rb_h[2]]      # 아래로 나온 헤더 핀(보드 X 3.9 부터)이 구멍(2.25) 바로 옆 -> 인서트 못 넣음
RB_FREE = [rb_h[1], rb_h[3]]     # 핀 없는 쪽 -> M2 인서트
RB_PIN_Y = RB_T[1] + 3.5         # 핀 쪽 D 컷 경계 (보드 X 3.5 = 핀 바깥면에서 0.4)

# ================================================================ 3층
LID_T = (5.0, 0.0, P3T + LID_MOUNT_H)
put("3_sensor", R.ydlidar_x4pro(), t=LID_T, prefix="LID:", key="03_ydlidar_x4pro")
ADP_T = (-11.0, -62.0, P3T + ADP_SO)
put("3_sensor", R.lidar_usb_adapter(), rz=90, t=ADP_T, prefix="ADP:", key="13_lidar_usb_adapter")
ADP_H = [to_robot(h, 90, ADP_T) for h in [(2.5, 3.0), (27.5, 3.0), (2.5, 20.0), (27.5, 20.0)]]
lid_h = [(x + LID_T[0], y) for x, y in R.X4_HOLES]
SMA_XY = [(-90.0, 40.0), (-90.0, -40.0)]
for (x, y) in SMA_XY:
    s = "L" if y > 0 else "R"
    for nm, w, col in R.sma_antenna():
        if nm.startswith("MHF4"):
            continue
        if nm.startswith("ANT"):       # 판 위 14 높이로 뒤로 눕히고 바깥으로 35° -> 라이다 스캔면(판 위 25.6~) 아래
            w = w.translate((0, 0, -8)).rotate((0, 0, 0), (0, 1, 0), -90).translate((0, 0, 14)).rotate((0, 0, 0), (0, 0, 1), -35 if y > 0 else 35)
        items.append(("3_sensor", f"{nm}_{s}", w.translate((x, y, P3T)), col))

# ================================================================ 판 3장 (출력 6T) + 기둥
def plate_new(name, z):
    return [("new", name, f"판 {PL_L:g}x{PL_W:g}x{T:g} R{PL_R:g}", "z", z, z + T, [("rr", -PL_L / 2, -PL_W / 2, PL_L / 2, PL_W / 2, PL_R)])]


def thru(name, z, pts, d, label):
    return ("cut", name, f"{label} Ø{d}", "z", z - 1, z + T + 1, c(pts, d))


def slots(name, z, sl, label="케이블 슬롯"):
    return ("cut", name, label, "z", z - 1, z + T + 1, [("rr", x0, y0, x1, y1, min(x1 - x0, y1 - y0) / 2 - 0.01) for x0, x1, y0, y1 in sl])


SLOT_DXL_P1 = (80, 92, 18, 28)        # 1층 앞 왼쪽: OpenRB TTL -> 판 아래 모터 (배터리 앞길·J1 플러그 밖)
SLOT_DXL_P2 = (60, 70, -8, 0)         # 2층: OpenRB 앞 포트 -> 1층
SLOT_REAR_P2 = (-106, -76, 4, 46)     # 2층 뒤: J2 전원선이 올라오는 곳. 뒤 가장자리(X -100)까지 터서 위에서 선을 끼울 수 있음
SLOT_J3_P2 = (-32, -6, 50, 62)        # 2층 왼쪽, 젯슨 앞쪽 아래: 전원 PCB J3 선이 바로 올라와 젯슨 밑(판 위)으로 OpenRB 까지 감 (사용자 지정 자리)
SLOT_LID_USB_P3 = (-64, -50, -58, -34)   # 3층: 어댑터 USB 2가닥 -> 젯슨 USB-A
WHEEL_WELL = [(-37, 37, 64, 70), (-37, 37, -70, -64)]
CASTER_H = [(cx + dx, 0.0) for cx in (-72, 72) for dx in (-20, 20)]
RAILS = [(-66, 66, 22, 22 + RAIL_W), (-66, 66, -22 - RAIL_W, -22), (-72, -69, -22 - RAIL_W, 22 + RAIL_W)]
p1 = plate_new("PLATE1", P1) + [
    ("join", "PLATE1", f"배터리 레일 2줄 + 뒤 멈춤턱 (높이 {RAIL_H:g}, 판과 한 몸)", "z", P1T - 0.01, P1T + RAIL_H, [("r", x0, y0, x1, y1) for x0, x1, y0, y1 in RAILS]),
    ("cut", "PLATE1", "앞 벨크로 스트랩 창 16x3 (두 레일 관통)", "y", -27, 27, [("r", 46, P1T + RAIL_H - 6, 62, P1T + RAIL_H - 3)]),
    ("cut", "PLATE1", "바퀴 자리", "z", P1 - 1, P1T + 1, [("r", x0, y0, x1, y1) for x0, x1, y0, y1 in WHEEL_WELL]),
    thru("PLATE1", P1, COL12, CLR["M3"], "아래 기둥 M3 (판 아래에서 볼트)"),
    thru("PLATE1", P1, MOTOR_SCREWS, CLR["M2.5"], "모터 직결 M2.6x6 탭핑 x8 (로보티즈 PHS M2.6, XL430 윗면 구멍) Ø2.9"),
    ("cut", "PLATE1", "M2.6 머리 자리 Ø5.5 깊이 3", "z", P1T - 3, P1T + 1, c(MOTOR_SCREWS, 5.5)),
    thru("PLATE1", P1, CASTER_H, CLR["M3"], "캐스터 스페이서 M3"),
    ("cut", "PLATE1", "M3 머리 자리 Ø6.5 깊이 3.5 (배터리 밑 평평)", "z", P1T - 3.5, P1T + 1, c(CASTER_H, 6.5)),
    thru("PLATE1", P1, P1_CRADLE_HOLES, CLR["M3"], "전원 PCB 받침 M3 (판 아래에서, 기본 자리 6 + 앞 자리 2 + 같이 쓰는 2)"),
    slots("PLATE1", P1, [SLOT_DXL_P1]),
]
frame(f"PLATE1 아래판 (Z {P1:g}..{P1T:g}, 레일 포함)", "plates", p1, "1")
p2 = plate_new("PLATE2", P2) + [
    ("join", "PLATE2", f"젯슨 보스 Ø8 x{JET_SO:g}", "z", P2T - 0.01, P2T + JET_SO, c(jet_h, 8.0)),
    ins_top("PLATE2", jet_h, "M2.5", P2T + JET_SO, "젯슨 M2.5x6"),
    ("join", "PLATE2", f"IMU 보스 Ø8 x{IMU_SO:g}", "z", P2T - 0.01, P2T + IMU_SO, c(IMU_H, 8.0)),
    ins_top("PLATE2", IMU_H, "M3s", P2T + IMU_SO, "IMU M3x6"),
    ("join", "PLATE2", f"OpenRB 보스 Ø7 x{RB_SO:g}", "z", P2T - 0.01, P2T + RB_SO, c(rb_h, 7.0)),
    ins_top("PLATE2", RB_FREE, "M2", P2T + RB_SO, "OpenRB M2x4 (핀 없는 쪽 2개)"),
    ("cut", "PLATE2", "OpenRB 핀 쪽 보스 D 컷 (아래로 나온 헤더 핀 자리, 핀 끝 아래 0.65 까지)", "z", P2T + RB_SO - 9.5, P2T + RB_SO + 0.01,
     [("r", x - 4.5, RB_PIN_Y, x + 4.5, RB_PIN_Y + 5) for x, y in RB_PIN]),
    ("cut", "PLATE2", "OpenRB 핀 쪽 M2 셀프탭 Ø1.7 깊이 6 (M2x6 탭핑 나사)", "z", P2T + RB_SO - 6, P2T + RB_SO + 0.01, c(RB_PIN, 1.7)),
    thru("PLATE2", P2, COL12, CLR["M3"], "아래 기둥 M3 (위에서 볼트)"),
    thru("PLATE2", P2, COL23, CLR["M3"], "위 기둥 M3 (아래에서 볼트)"),
    slots("PLATE2", P2, [SLOT_DXL_P2, SLOT_J3_P2]),
    ("cut", "PLATE2", "뒤 케이블 홈 (가장자리까지 틈)", "z", P2 - 1, P2T + 1, [("rr", SLOT_REAR_P2[0], SLOT_REAR_P2[2], SLOT_REAR_P2[1], SLOT_REAR_P2[3], 5.0)]),
]
frame(f"PLATE2 가운데 판 (Z {P2:g}..{P2T:g}, 젯슨·OpenRB 보스 포함)", "plates", p2, "2")
motor_xy = (LID_T[0] + R.X4_MOTOR[0], 0.0)
p3 = plate_new("PLATE3", P3) + [
    ("join", "PLATE3", f"라이다 받침 Ø10 x{LID_MOUNT_H:g}", "z", P3T - 0.01, P3T + LID_MOUNT_H, c(lid_h, 10.0)),
    ins_top("PLATE3", lid_h, "M3", P3T + LID_MOUNT_H, "라이다 M3x10 (위에서)"),
    ("join", "PLATE3", f"어댑터 보스 Ø7 x{ADP_SO:g}", "z", P3T - 0.01, P3T + ADP_SO, c(ADP_H, 7.0)),
    ins_top("PLATE3", ADP_H, "M2", P3T + ADP_SO, "어댑터 M2x5"),
    thru("PLATE3", P3, COL23, CLR["M3"], "위 기둥 M3 (위에서 볼트)"),
    thru("PLATE3", P3, SMA_XY, 6.5, "SMA 벌크헤드"),
    slots("PLATE3", P3, [SLOT_LID_USB_P3]),
    ("cut", "PLATE3", "라이다 모터 구멍 Ø36", "z", P3 - 1, P3T + 1, [("c", motor_xy[0], motor_xy[1], R.X4_MOTOR[1] + 5)]),
]
frame(f"PLATE3 윗판 (Z {P3:g}..{P3T:g}, 라이다·어댑터 보스 포함)", "plates", p3, "3")
for lo, hi, pts, nm, lv in ((P1T, P2, COL12, "아래 기둥 P1-P2", "1"), (P2T, P3, COL23, "위 기둥 P2-P3", "2")):
    frame(f"COLUMN {nm} Ø{COL_D:g} x{hi - lo:g} x4 (양 끝 M3 인서트)", "standoffs", [
        ("new", "COLUMN", "기둥", "z", lo, hi, c(pts, COL_D)),
        ins_bot("COLUMN", pts, "M3", lo), ins_top("COLUMN", pts, "M3", hi)], lv)

# ================================================================ 케이블 (대략 경로)
J1m = to3((-1.35, 27.6, 4.2), 180, TILT, PCB_T)
J2m = to3((96.3, 43.9, 4.2), 180, TILT, PCB_T)
J3m = to3((96.3, 20.9, 4.2), 180, TILT, PCB_T)
U = P2T + 3          # 젯슨 보드 아래 (서포트 10 사이) 케이블 높이
CABLES = {
    "C1_BAT_main_to_J1": (5, (0.8, 0.1, 0.1, 1), [(72, -8, P1T + 12), (84, 6, P1T + 22), (J1m[0] + 42, J1m[1], J1m[2]), (J1m[0] + 30, J1m[1], J1m[2])], "배터리 XT60 -> 전원 PCB J1 (배터리 앞 리드)"),
    "C2_balance_to_C66": (3, (0.9, 0.9, 0.9, 1), [(72, 4, P1T + 10), (78, 4, P1T + 36), (68, 0, P1T + 36)], "밸런스 4P -> C66 (배터리 위)"),
    "C3_J2_to_Jetson_DC": (4.5, (0.15, 0.15, 0.15, 1), [(J2m[0] - 30, J2m[1], J2m[2]), (-85, 30, J2m[2] + 4), (-85, 30, P2T + 4), (-100, 43.5, P2T + 10), (-110, 43.5, P2T + 16)], "J2 -> XT60-DC5525 -> 젯슨 DC 잭 (2층 뒤 슬롯)"),
    "C4_J3_to_OpenRB_VIN": (4.5, (0.9, 0.2, 0.2, 1), [(J3m[0] - 30, J3m[1], J3m[2]), (J3m[0] - 34, 58, J3m[2] + 8), (-20, 57, P2 - 4), (-20, 56, P2T + 2.6), (-10, 30, P2T + 2.6), (25, -15, P2T + 2.6), (30, -40, P2T + 2.6), (44, -45, P2T + 6), (44, -38, P2T + RB_SO + 6)], "J3 -> 2층 J3 구멍 -> 젯슨 밑(판 위) -> OpenRB VIN"),
    "C6_DXL_OpenRB_to_L": (3, (0.95, 0.95, 0.9, 1), [(66, 0, P2T + 15), (65, -4, P2T + 2), (65, -4, P2 - 4), (86, 23, P1T + 30), (86, 23, P1T + 2), (86, 23, P1 - 4), (40, 22, 43), (-14, 22, 43)], "OpenRB TTL -> 2층·1층 DXL 슬롯 -> 판 아래 XL430 ID1 (왼쪽)"),
    "C7_DXL_L_to_R": (3, (0.95, 0.95, 0.9, 1), [(-14, 22, 40), (-14, 8, 38), (-14, -8, 38), (-14, -22, 40)], "XL430 ID1 -> ID2 (판 아래)"),
    "C8_USB_Jetson_to_OpenRB": (4, (0.2, 0.2, 0.25, 1), [(-108, 10, P2T + 22), (-108, 10, U), (-40, 30, U), (20, 38, U), (45, 40, P2T + 15)], "젯슨 USB-A -> OpenRB USB-C (젯슨 아래 통로)"),
    "C9_USB_webcam": (4, (0.2, 0.2, 0.25, 1), [(41, 0, P2T + 17), (30, 0, P2T + 26), (14, 0, P2T + 26), (14, 0, U), (-60, 2, U), (-110, 2, U + 4), (-108, 2, P2T + 22)], "웹캠 -> 젯슨 USB-A (OpenRB 위, 젯슨 아래)"),
    "C10_USB_adapter_DATA_to_Jetson": (4, (0.2, 0.2, 0.25, 1), [(-56, -41, P3T + 8), (-57, -41, P3 - 2), (-80, -25, P2T + 38), (-108, -8, P2T + 22)], "어댑터 USB_DATA -> 3층 슬롯 -> 젯슨 USB-A"),
    "C11_lidar_to_adapter": (3, (0.95, 0.95, 0.9, 1), [(27, -11, P3T + 4), (15, -30, P3T + 4), (-5, -47, P3T + 10), (-12, -47, P3T + 10)], "라이다 PH2.0-8P -> 어댑터 (동봉 케이블)"),
    "C12_USB_adapter_PWR_to_Jetson": (3, (0.6, 0.2, 0.2, 1), [(-56, -56, P3T + 8), (-60, -55, P3 - 2), (-84, -30, P2T + 36), (-108, -14, P2T + 22)], "어댑터 USB_PWR -> 젯슨 USB-A (5V, XL4015 대신)"),
    "C14_IMU_I2C_to_Jetson_40pin": (3, (0.3, 0.6, 0.9, 1), [(28, 14, P2T + 24), (28, 14, P2T + 25), (28, -38, P2T + 25), (16, -44, P2T + 25), (2, -46, P2T + 30), (-6, -46, P2T + 30)], "IMU VCC·GND·SCL·SDA -> 젯슨 40핀 1(3.3V)·3(SDA)·5(SCL)·6(GND), 듀폰 4가닥"),
    "C13_MHF4_x2": (1.5, (0.1, 0.1, 0.1, 1), [(-40, 0, P2T + 8), (-80, 30, P2T + 30), (-90, 40, P3T - 12)], "AX210 (젯슨 아래) -> 3층 SMA"),
}


def tube(pts, d):
    w = None
    for a, b in zip(pts[:-1], pts[1:]):
        v = [b[i] - a[i] for i in range(3)]
        L = math.sqrt(sum(q * q for q in v))
        if L < 0.1:
            continue
        s = CYL(a, tuple(q / L for q in v), d / 2, L)
        w = s if w is None else w.union(s)
        w = w.union(cq.Workplane("XY").sphere(d / 2).translate(b))
    return w


cable_len = {}
for nm, (d, col, pts, desc) in CABLES.items():
    items.append(("cables", "CABLE_" + nm, tube(pts, d), col))
    cable_len[nm] = (round(sum(math.dist(a, b) for a, b in zip(pts[:-1], pts[1:]))), desc)

# ================================================================ 간섭 검사
real = [(g, n, w) for g, n, w, col in items if g != "cables" and "KEEPOUT_" not in n and "MARK_" not in n]
keep = [(g, n, w) for g, n, w, col in items if "KEEPOUT_" in n]
hits = []


def vol(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin:
        return 0
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0


for i in range(len(real)):
    for j in range(i + 1, len(real)):
        a, b = real[i][1], real[j][1]
        if ":" in a and a.split(":")[0] == b.split(":")[0]:
            continue
        v = vol(real[i][2], real[j][2])
        if v > 2:
            hits.append(("REAL", a, b, round(v)))
for kg, kn, kw in keep:
    for rg, rn, rw in real:
        if ":" in kn and kn.split(":")[0] == rn.split(":")[0]:
            continue
        if rn.startswith(("PLATE", "STANDOFF")):
            continue                      # 판·기둥: 케이블 슬롯·구멍으로 따로 맞춤
        if rn.startswith("PRINT_") and any(k in kn for k in ("bottom", "FOV", "scan", "motor_below")):
            continue                      # 출력 받침이 자기 부품 아랫면 여유공간에 닿는 것 (보스 자리)
        v = vol(kw, rw)
        if v > 5:
            hits.append(("KEEPOUT", kn, rn, round(v)))

# ================================================================ 질량·무게중심
MASS = {
    ("L", "XL430"): (57.2, "A ROBOTIS"), ("R", "XL430"): (57.2, "A ROBOTIS"),
    ("L", "TB3"): (30, "D"), ("R", "TB3"): (30, "D"), ("front", "FIT0007"): (37, "B DFRobot"), ("rear", "FIT0007"): (37, "B DFRobot"),
    ("BAT", "C66"): (12, "D"), ("BAT", "BAT_body"): (321, "B 판매 페이지"), ("PCB", ""): (45, "D"),
    ("JET", ""): (245, "D 모듈+캐리어+방열판+SSD+AX210"), ("RB", ""): (13, "D"), ("CAM", ""): (75, "D"),
    ("LID", ""): (178, "A 데이터시트"), ("IMU", ""): (2, "D"), ("ADP", ""): (6, "D"),
    ("", "SMA_bulkhead_L"): (6, "D"), ("", "SMA_bulkhead_R"): (6, "D"), ("", "ANT_dipole_L"): (10, "D"), ("", "ANT_dipole_R"): (10, "D"),
}


def mass_key(n):
    pre = n.split(":")[0] if ":" in n else ""
    for k in MASS:
        if k[0] == pre and k[1] in n:
            return k
    return None


DENS = {"PLATE": 1.27e-3 * 0.5, "COLUMN": 1.27e-3 * 0.6, "PRINT": 1.27e-3 * 0.5, "STANDOFF_M2": 8.5e-3 * 0.55}   # PETG 벽 3줄+채움 약 25% -> 약 50%, 황동
groups = {}
for g, n, w, col in items:
    if "KEEPOUT_" in n or "MARK_" in n or g == "cables":
        continue
    key = mass_key(n)
    if key is None:
        key = next((k for k in DENS if n.startswith(k)), None)
        if key is None:
            print("no mass", n)
            continue
        key = n
    groups.setdefault(key, []).append(w.val())
mass_tab = []
for key, solids in groups.items():
    vols = [s.Volume() for s in solids]
    cs = [s.Center() for s in solids]
    Vv = sum(vols) or 1
    cx = sum(p.x * v for p, v in zip(cs, vols)) / Vv; cy = sum(p.y * v for p, v in zip(cs, vols)) / Vv; cz = sum(p.z * v for p, v in zip(cs, vols)) / Vv
    if key in MASS:
        m, src = MASS[key]
    else:
        dd = next(DENS[k] for k in DENS if key.startswith(k)); m, src = Vv * dd, "부피x밀도"
    mass_tab.append((key, round(m, 1), round(cx, 1), round(cy, 1), round(cz, 1), src))
for nm, (d, col, pts, desc) in CABLES.items():
    L = sum(math.dist(a, b) for a, b in zip(pts[:-1], pts[1:]))
    mid = [sum(p[i] for p in pts) / len(pts) for i in range(3)]
    mass_tab.append(("CABLE_" + nm, round(L * (0.035 if d >= 4 else 0.015), 1), round(mid[0], 1), round(mid[1], 1), round(mid[2], 1), "길이x선밀도"))
M = sum(r[1] for r in mass_tab)
COG = [round(sum(r[1] * r[2 + i] for r in mass_tab) / M, 1) for i in range(3)]

info = dict(TILT=TILT, P1=P1, P2=P2, P3=P3, T=T, S12=S12, S23=S23, caster_spacer=CASTER_SPACER, pcb_t=PCB_T, pcb_cradle_outer=_outer,
            wall_bolts=WALL_BOLT, imu_t=IMU_T, imu_holes=IMU_H, columns12=COL12, columns23=COL23, jetson_holes=jet_h, openrb_holes=rb_h, adapter_holes=ADP_H, lidar_holes=lid_h,
            lidar_center=LID_T, lidar_scan_z=round(LID_T[2] + R.X4_SCAN_Z, 2), track=TRACK,
            slots=dict(DXL_P1=SLOT_DXL_P1, DXL_P2=SLOT_DXL_P2, REAR_P2=SLOT_REAR_P2, J3_P2=SLOT_J3_P2, LID_USB_P3=SLOT_LID_USB_P3),
            cable_len_mm=cable_len, interference=hits, mass_total_g=round(M), cog=COG, mass_table=sorted(mass_tab, key=lambda r: -r[1]))
allb = [w.val().BoundingBox() for g, n, w, col in items if "KEEPOUT_" not in n and g != "cables" and not n.startswith(("ANT", "MARK"))]
info["overall"] = [round(min(b.xmin for b in allb), 1), round(max(b.xmax for b in allb), 1), round(min(b.ymin for b in allb), 1),
                   round(max(b.ymax for b in allb), 1), round(min(b.zmin for b in allb), 1), round(max(b.zmax for b in allb), 1)]
json.dump(info, open(f"{OUT}/layout_{V}_info.json", "w"), ensure_ascii=False, indent=1)
print(json.dumps({k: v for k, v in info.items() if k not in ("mass_table", "cable_len_mm")}, ensure_ascii=False, indent=1))

# ================================================================ 내보내기
asm = cq.Assembly(name=f"robot_layout_{V}")
asm_real = cq.Assembly(name=f"robot_layout_{V}_real_only")
for g, n, w, col in items:
    asm.add(w, name=f"{g}__{n}", color=cq.Color(*col))
    if "KEEPOUT_" not in n:
        asm_real.add(w, name=f"{g}__{n}", color=cq.Color(*col))
asm_real.save(f"{OUT}/layout_{V}_assembly.step", exportType="STEP")
asm.save(f"{OUT}/layout_{V}_with_keepout.step", exportType="STEP")
asm_real.save(f"{OUT}/layout_{V}.glb", exportType="GLTF", tolerance=0.1, angularTolerance=0.3)
asm.save(f"{OUT}/layout_{V}_with_keepout.glb", exportType="GLTF", tolerance=0.1, angularTolerance=0.3)
json.dump(PLACEMENTS, open(f"{OUT}/layout_{V}_placements.json", "w"), ensure_ascii=False, indent=1)
json.dump(dict(note=f"배치 {V} 판·기둥·출력 부품 (Fusion 스크립트가 직접 그림). 좌표 = 로봇 좌표 mm. 기능 8번째 값 = [rz, rx, t] 기울인 좌표계",
               inserts={k: v for k, v in INS.items()}, components=FRAME),
          open(f"{OUT}/layout_{V}_frame.json", "w"), ensure_ascii=False, indent=0)
extras = cq.Assembly(name=f"layout_{V}_extras")
for g, n, w, col in items:
    if n.startswith(("CABLE_", "GOLD_SMA", "ANT_")):
        extras.add(w, name=f"{g}__{n}", color=cq.Color(*col))
extras.save(f"{OUT}/layout_{V}_extras.step", exportType="STEP")
ref = cq.Assembly(name=f"layout_{V}_printed_parts")
for g, n, w, col in items:
    if g.startswith("frame_"):
        ref.add(w, name=f"{g}__{n}", color=cq.Color(*col))
ref.save(f"{OUT}/layout_{V}_printed_parts.step", exportType="STEP")
LIFT = {"0_drive": 0, "frame_0": 0, "1_power": 70, "frame_1": 70, "2_compute": 150, "frame_2": 150, "3_sensor": 230, "frame_3": 230}
ex = cq.Assembly(name=f"layout_{V}_exploded")
for g, n, w, col in items:
    if "KEEPOUT_" in n or g == "cables":
        continue
    ex.add(w.translate((0, 0, LIFT.get(g, 0))), name=f"{g}__{n}", color=cq.Color(*col))
ex.save(f"{OUT}/layout_{V}_exploded.glb", exportType="GLTF", tolerance=0.15, angularTolerance=0.35)

