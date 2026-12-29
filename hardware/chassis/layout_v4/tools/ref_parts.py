"""배치 스크립트용 래퍼: parts_spec(단일 출처) -> (이름, Workplane, 색) 목록"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import parts_spec as S
from spec_cq import part
import cadquery as cq
import math

V = S.V

# ---------------------------------------------------------------- 기본 도형
def B(x0, x1, y0, y1, z0, z1):
    """좌표 범위로 상자"""
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def CYL(p, d, r, h):
    """p 에서 방향 d 로 길이 h, 반지름 r 원기둥"""
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, h, cq.Vector(*p), cq.Vector(*d)))


def ZC(x, y, z0, z1, r):
    return CYL((x, y, min(z0, z1)), (0, 0, 1), r, abs(z1 - z0))


def rounded_plate(x0, x1, y0, y1, z0, z1, r):
    w = B(x0, x1, y0, y1, z0, z1)
    return w.edges("|Z").fillet(r) if r > 0 else w


def drill(w, pts, d, z0=-50, z1=50):
    for (x, y) in pts:
        w = w.cut(ZC(x, y, z0, z1, d / 2))
    return w


def union_all(ws):
    out = None
    for w in ws:
        out = w if out is None else out.union(w)
    return out


jetson_j401 = lambda: part("01_jetson_orin_nx_j401")
openrb150 = lambda: part("02_openrb150")
ydlidar_x4pro = lambda: part("03_ydlidar_x4pro")
xl430 = lambda: part("04_xl430_w250t")
tb3_wheel = lambda: part("05_tb3_wheel_isw01")
w420 = lambda: part("06_caster_w420")
fit0007 = lambda: part("06_caster_fit0007")
battery_3s6000 = lambda: part("07_battery_3s_6000")
xl4015 = lambda: part("08_xl4015")
c66_alarm = lambda: part("09_c66_alarm")
xt60_pair = lambda: part("10_xt60_pair")
webcam = lambda: part("12_webcam_abko_apc850")
lidar_usb_adapter = lambda: part("13_lidar_usb_adapter")
sma_antenna = lambda: part("14_sma_antenna")
power_pcb = lambda: part("15_power_pcb_v1_2")
imu_gy521 = lambda: part("16_imu_gy521")

BAT_L, BAT_W, BAT_H = V("battery_3s_6000", "len"), V("battery_3s_6000", "wid"), V("battery_3s_6000", "hgt")
J401_HOLES = [(V("jetson_j401", "hole_x1"), V("jetson_j401", "hole_y1")), (V("jetson_j401", "hole_x2"), V("jetson_j401", "hole_y1")),
              (V("jetson_j401", "hole_x1"), V("jetson_j401", "hole_y2")), (V("jetson_j401", "hole_x2"), V("jetson_j401", "hole_y2"))]
_il = (66 - V("openrb150", "hole_pitch_l")) / 2; _iw = (25 - V("openrb150", "hole_pitch_w")) / 2
RB_HOLES = [(_il, _iw), (66 - _il, _iw), (_il, 25 - _iw), (66 - _il, 25 - _iw)]
PWR_HOLES = [(4.0, 4.0), (91.0, 4.0), (4.0, 56.0), (91.0, 56.0)]
X4_SCAN_Z = V("ydlidar_x4pro", "top_h") - V("ydlidar_x4pro", "scan_from_top")
X4_HOLES = [(V("ydlidar_x4pro", f"hole{i}_x"), V("ydlidar_x4pro", f"hole{i}_y")) for i in (1, 2, 3)]
X4_MOTOR = (V("ydlidar_x4pro", "motor_x"), V("ydlidar_x4pro", "motor_housing_d"))
