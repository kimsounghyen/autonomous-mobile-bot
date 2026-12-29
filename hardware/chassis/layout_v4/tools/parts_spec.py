# -*- coding: utf-8 -*-
"""자율주행차 구매 부품 레퍼런스 형상 — 치수 파라미터 + 형상 정의 (단일 출처)

이 파일 하나를 Fusion 360 애드인(RobotRefParts)과 CadQuery STEP 생성(tools/spec_cq.py)이 같이 씁니다.
치수를 고치려면 아래 DIMS 의 숫자만 바꾸고 애드인에서 부품을 다시 넣으면 됩니다.

DIMS 항목 = (값 mm, 출처 등급, 메모)
  A  제조사 공식 도면·데이터시트
  B  판매 페이지 사양 / 커넥터 표준 규격
  C  제품 사진·도면 그림에서 잰 값 (±0.5~1.5)
  D  같은 종류 부품의 일반값으로 추정 → 캘리퍼스 실측 필요
  U  사용자 실측 (받으면 이 등급으로 바꿔 적기)

형상 = 기능(feature) 목록. 기능 하나 = (작업, 바디, 이름, 축, 시작, 끝, [도형])
  작업: new(새 바디) / join(그 바디에 더하기) / cut(그 바디에서 빼기, 바디는 + 로 여러 개)
  축: 돌출 방향 x / y / z, 시작·끝: 그 축 좌표(mm)
  도형: ("r", u0, v0, u1, v1) 사각형, ("c", u, v, 지름) 원
        축 x -> (u, v) = (y, z), 축 y -> (x, z), 축 z -> (x, y)
  바디 이름이 KEEPOUT_ 으로 시작하면 실물이 아니라 비워 둬야 할 공간(플러그+케이블 굽힘, 공구 접근).
  MARK_ 로 시작하면 위치 표시(구멍 중심 핀, 스캔면 등).
순수 파이썬만 씁니다 (Fusion 안에서도 돌아가야 하므로 cadquery 를 import 하지 않음).
"""
import math

# =====================================================================================
# 치수 파라미터
# =====================================================================================
DIMS = {
    "jetson_j401": {
        # NVIDIA 공식 Orin Nano 개발키트 STEP(P3768 캐리어 + P3767 모듈, 2023-02) 에서 직접 잰 값 = A.
        # Seeed J401 은 P3768 과 같은 외형·구멍·I/O 배치 (제품 사진 대조 ±1.5 이내 일치). 다른 점: DP -> HDMI, CAN·2x5 헤더 추가.
        "pcb_l": (100.0, "A", "P3768 STEP 100 x 79, 모서리 R0.6 (Seeed 판매 표기 100 x 80)"),
        "pcb_w": (79.0, "A", "P3768 STEP"),
        "pcb_t": (1.57, "A", "P3768 STEP"),
        "hole_x1": (4.0, "A", "고정 구멍 4개 = 86 x 58 패턴 (P3768 STEP)"),
        "hole_x2": (90.0, "A", ""),
        "hole_y1": (17.0, "A", "I/O 변에서 안쪽으로"),
        "hole_y2": (75.0, "A", ""),
        "hole_aux_x": (96.0, "A", "보조 구멍 2개 (96,17)(96,75), 고정에 써도 됨"),
        "hole_d": (2.75, "A", "M2.5 통과"),
        "module_l": (69.6, "A", "NVIDIA P3767 모듈 STEP"),
        "module_w": (45.0, "A", "금손가락 변이 SODIMM 쪽"),
        "module_top": (6.28, "A", "모듈 PCB 아랫면 ~ 윗면 부품 최고 높이"),
        "module_bottom": (1.40, "A", "모듈 PCB 아랫면 아래 부품 높이"),
        "module_x0": (13.2, "A", "모듈 왼쪽 끝 (P3768 STEP)"),
        "module_y0": (33.5, "A", "모듈 SODIMM 쪽 끝, 반대쪽 끝은 78.5"),
        "module_z": (8.14, "A", "캐리어 PCB 아랫면 ~ 모듈 PCB 아랫면 (모듈 서포트 6.57)"),
        "module_screw_x1": (16.2, "A", "모듈 고정 나사 (16.2,75.5)(79.8,75.5)"),
        "module_screw_x2": (79.8, "A", ""),
        "module_screw_y": (75.5, "A", ""),
        "hs_x0": (19.1, "A", "NVIDIA 기준 방열판 57.8 x 39 (P3767 TS1). 받은 방열판이 다르면 실측"),
        "hs_x1": (76.9, "A", ""),
        "hs_y0": (39.5, "A", ""),
        "hs_y1": (78.5, "A", ""),
        "hs_z0": (11.87, "A", "방열판 바닥"),
        "hs_top": (29.87, "A", "캐리어 PCB 아랫면 ~ 방열판 윗면 (팬 윗면 29.37)"),
        "fan_x0": (30.6, "A", "35 x 35 송풍 팬, 방열판에 묻힘"),
        "fan_x1": (65.5, "A", ""),
        "fan_y0": (41.5, "A", ""),
        "fan_y1": (76.55, "A", ""),
        "bottom_keepout": (5.0, "A", "아래 M.2 커넥터 -4.28, NVMe 2230 -4.76 -> 서포트 8 이상 권장"),
    },
    "openrb150": {
        "pcb_l": (66.0, "A", "ROBOTIS OpenRB-150 도면 2022/08/23"),
        "pcb_w": (25.0, "A", ""),
        "pcb_t": (1.6, "A", ""),
        "hole_pitch_l": (61.5, "A", "4-Ø2.5 관통"),
        "hole_pitch_w": (20.5, "A", ""),
        "hole_d": (2.5, "A", "절연 패드 Ø4.5 (서포트·와셔는 Ø4.5 이하)"),
        "pad_d": (4.5, "A", ""),
        "top_h_vin": (10.0, "A", "VIN 단자 쪽 부품 높이 (PCB 아랫면 기준 10)"),
        "top_h_usb": (4.81, "A", "USB-C 쪽 높이 (PCB 아랫면 기준)"),
        "pins_down": (8.85, "A", "헤더 핀이 PCB 아래로 튀어나온 길이 -> 서포트 12 이상"),
        "header_x0": (3.9, "C", "1x14 헤더 시작 (도면 그림)"),
        "dxl_x0": (41.5, "C", "DXL TTL 4포트 (JST B3B-EH, 위에서 꽂음)"),
        "dxl_x1": (51.4, "C", ""),
        "usb_x0": (54.5, "C", "USB-C 몸체 시작"),
    },
    "ydlidar_x4pro": {
        "head_d": (68.7, "A", "X4 PRO 설치 치수 도면 (판매 페이지 게재) Ø68.7"),
        "top_h": (32.7, "A", "장착면 ~ 헤드 윗면"),
        "total_h": (52.3, "A", "모터 바닥 ~ 헤드 윗면 -> 장착면 아래 19.6"),
        "scan_from_top": (9.8, "A", "헤드 윗면 ~ 창 중심(스캔면)"),
        "window_h": (10.5, "A", "창 높이"),
        "hole1_x": (-39.9, "A", "구멍 3-Ø3.2. 회전 중심 기준, +X = 모터(0°) 쪽"),
        "hole1_y": (-5.4, "A", ""),
        "hole2_x": (36.6, "A", "= -39.9 + 76.5"),
        "hole2_y": (28.1, "A", ""),
        "hole3_x": (39.7, "A", "= -39.9 + 79.6"),
        "hole3_y": (-27.7, "A", ""),
        "hole_d": (3.2, "A", "3-Ø3.2 (M3)"),
        "motor_x": (50.3, "C", "도면 그림에서 잰 모터 축 위치"),
        "motor_housing_d": (31.0, "C", "모터 하우징 지름"),
        "base_h": (12.7, "C", "장착면 ~ 회전 헤드 아래 (고정 베이스 높이)"),
        "pcb_block_drop": (7.0, "C", "가운데 아래 PCB 블록이 장착면 아래로 나온 길이"),
        "len": (110.6, "B", "판매처 외형 110.6 x 71.5 x 59.4 (도면 환산 약 110)"),
        "weight_g": (178.0, "A", "데이터시트 순중량"),
    },
    "tb3_wheel_isw01": {
        "rim_od": (62.0, "A", "ROBOTIS TB3 Wheel-ISW-01 도면"),
        "width": (17.5, "A", ""),
        "tire_od": (66.0, "A", "TurtleBot3 URDF 바퀴 반지름 0.033"),
        "hub_flange_d": (48.7, "A", ""),
        "pcd_m2": (16.0, "A", "4-Ø2.1 관통 (45° 배치, M2 너트) -> XL430 혼 PCD16"),
        "hole_m2_d": (2.1, "A", ""),
        "pcd_access": (24.0, "A", "4-Ø7 관통 + Ø9 깊이 2 (드라이버 구멍)"),
        "center_d": (7.0, "A", "가운데 Ø7 관통 + Ø9 깊이 2"),
        "cbore_d": (9.0, "A", ""),
        "cbore_depth": (2.0, "A", "Ø9 자리는 혼 쪽(안쪽) 면 — 혼 허브 끝이 혼 면보다 1 나와서 여기에 들어감 (C: 조립 관계로 판단)"),
    },
    "caster_w420": {
        "height": (20.0, "B", "판매 페이지: 전체 높이 20"),
        "ball_d": (15.0, "B", "강구 Φ15"),
        "pitch": (40.0, "B", "고정 구멍 간격 40"),
        "hole_d": (3.1, "B", "고정 구멍 Φ3.1"),
        "base_len": (52.0, "C", "제품 사진"),
        "base_wid": (22.0, "C", ""),
        "base_t": (3.0, "D", ""),
        "load_g": (100.0, "B", "판매처 권장 하중 100g 미만 (1.6kg 차량에는 약함 -> 주의)"),
    },
    "caster_fit0007": {
        # DFRobot 메탈 볼캐스터 FIT0007 (2026-12-28 W420 대신). 공식 사양: 몸체 높이 20, 공 돌출 4, 공 Φ15, 고정 구멍 Φ4 간격 40, 1T 강판, 37 g, 최대 15 kg
        "height": (20.0, "B", "공식 'Ball body height 20' = 장착면 ~ 공 바닥으로 해석 (공 돌출 4 를 포함). 받으면 꼭 재 주세요"),
        "ball_d": (15.0, "B", "강구 Φ15 (볼베어링 40개)"),
        "ball_out": (4.0, "B", "몸체 아래로 나온 공 높이 -> 몸체 바닥 = 바닥에서 4"),
        "pitch": (40.0, "B", "고정 구멍 중심 거리 40"),
        "hole_d": (4.0, "B", "고정 구멍 Φ4 (M3 + 와셔)"),
        "plate_t": (1.0, "B", "1T 강판 프레스"),
        "body_d": (26.0, "D", "둥근 몸체 지름 (사진 추정)"),
        "ear_w": (12.0, "D", "구멍 귀 폭 (사진 추정)"),
        "ear_len": (52.0, "D", "귀 끝 ~ 끝 (구멍 40 + 양쪽 6)"),
        "weight_g": (37.0, "B", ""),
    },
    "battery_3s_6000": {
        "len": (137.0, "B", "TERANTY 판매 이미지 137 x 43 x 31"),
        "wid": (43.0, "B", ""),
        "hgt": (31.0, "B", ""),
        "weight_g": (321.0, "B", ""),
        "lead_len": (100.0, "D", "주 전원선·밸런스선 길이 (리드가 같은 끝에서 나옴)"),
        "wire_d": (4.2, "D", "12AWG 실리콘선 바깥지름"),
    },
    "xl4015": {
        "len": (51.0, "B", "판매처 일반 사양 51 x 26.3 x 14"),
        "wid": (26.3, "B", ""),
        "hgt": (14.0, "B", ""),
        "hole_d": (3.0, "D", "대각 2구멍형으로 가정 -> 실물 확인"),
        "hole_inset": (3.0, "D", ""),
    },
    "c66_alarm": {
        "len": (40.0, "B", "아이씨뱅큐 [SZH-EKAD-143] 40 x 25 x 11"),
        "wid": (25.0, "B", ""),
        "hgt": (11.0, "B", ""),
        "pin_len": (6.0, "D", "9핀 헤더 (1~8S 밸런스 단자)"),
    },
    "xt60": {
        "housing_w": (15.6, "B", "Amass XT60 하우징 폭"),
        "housing_h": (8.1, "B", "두께"),
        "female_len": (16.3, "B", "XT60H-F 길이"),
        "male_len": (13.0, "B", "XT60H-M 맞물림 뒤 노출 길이"),
        "pin_pitch": (7.2, "B", "핀 간격 (KiCad AMASS 풋프린트)"),
    },
    "webcam_apc850": {
        "fov_diag": (110.0, "B", "앱코 APC850 시야각 110° (대각으로 가정)"),
        "cable_len": (1400.0, "B", "케이블 140cm"),
        "body_w": (92.0, "D", "본체 폭 — 판매처 미기재, 실측 필요"),
        "body_h": (30.0, "D", ""),
        "body_d": (28.0, "D", ""),
        "clip_h": (2.0, "U", "클립 대신 벨크로/양면테이프 두께 (사용자 결정: 판에 바로 붙임)"),
    },
    "lidar_usb_adapter": {
        # 사용자 실측 스케치 (2026-12-16): 보드 30 x 35, 구멍 4개 25 x 17, 아래 구멍 줄은 아랫변에서 3, 위 줄은 20
        "pcb_w": (30.0, "U", "가로 (구멍 25 간격 방향)"),
        "pcb_h": (35.0, "U", "세로. 윗변 = USB-C, 아랫변 쪽 = 라이다 신호선 커넥터"),
        "pcb_t": (1.6, "D", "일반 PCB 두께"),
        "hole_pitch_x": (25.0, "U", "구멍 가로 간격 -> 양옆 2.5"),
        "hole_pitch_y": (17.0, "U", "구멍 세로 간격"),
        "hole_y0": (3.0, "U", "아랫변 ~ 아래 구멍 중심 (스케치의 2cm = 아랫변 ~ 위 구멍 줄)"),
        "hole_d": (2.2, "D", "구멍 지름 미기재 -> M2 로 가정, 받으면 확인"),
        "usbc_cx": (21.0, "C", "윗변 USB-C 중심 (스케치 비율로 잰 값)"),
        "usbc_w": (9.0, "B", "USB Type-C 리셉터클 8.94 x 3.26"),
        "usbc_h": (3.3, "B", ""),
        "usbc_len": (7.5, "B", ""),
        "aux_x0": (2.7, "C", "윗변 왼쪽 부품 (스케치에 이름 없음: 보조 전원 USB 로 추정)"),
        "aux_x1": (9.9, "C", ""),
        "sig_x0": (8.8, "C", "아랫변 쪽 '신호선' 커넥터 (라이다 PH2.0-8P 추정)"),
        "sig_x1": (21.7, "C", ""),
        "sig_y1": (7.0, "C", "아랫변에서 커넥터 안쪽 끝까지"),
        "sig_h": (6.0, "D", "커넥터 높이"),
    },
    "imu_gy521": {
        # GY-521 (MPU-6050) 모듈. 사용자 사진(2026-12-17): 구멍 2개는 헤더 반대쪽 변 모서리, M3 나일론 육각 서포트로 고정, 헤더 미납땜
        "pcb_l": (21.2, "C", "흔히 쓰는 GY-521 도면 21.2 x 16.4 (판매처마다 20~21.5)"),
        "pcb_w": (16.4, "C", ""),
        "pcb_t": (1.6, "D", ""),
        "hole_d": (3.0, "C", "사진: M3 나사가 들어감"),
        "hole_edge": (2.6, "D", "구멍 중심 ~ 옆변·윗변 거리 -> 구멍 간격 약 16.0, 받으면 재 주세요"),
        "pin_n": (8, "B", "VCC GND SCL SDA XDA XCL AD0 INT, 2.54 간격, 헤더 반대쪽 변"),
        "pin_from_edge": (1.3, "C", "헤더 구멍 줄 ~ 아랫변"),
        "weight_g": (2.0, "D", ""),
    },
    "power_pcb_v1_2": {
        "pcb_l": (95.0, "A", "자체 설계 KiCad v1.2"),
        "pcb_w": (60.0, "A", ""),
        "hole_pitch_l": (87.0, "A", "M3, 모서리에서 4"),
        "hole_pitch_w": (52.0, "A", ""),
        "hole_d": (3.2, "A", ""),
    },
    "sma_antenna": {
        "hole_d": (6.5, "B", "SMA 벌크헤드 판 구멍 (1/4-36UNS)"),
        "ant_len": (108.0, "D", "접이식 다이폴 안테나"),
        "ant_d": (10.0, "D", ""),
    },
}


def V(part, key):
    return DIMS[part][key][0]


# =====================================================================================
# 기능 만들기 도우미
# =====================================================================================
def box(op, body, name, x0, x1, y0, y1, z0, z1):
    return (op, body, name, "z", min(z0, z1), max(z0, z1), [("r", min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))])


def zcyl(op, body, name, pts, d, z0, z1):
    return (op, body, name, "z", min(z0, z1), max(z0, z1), [("c", x, y, d) for x, y in pts])


def xcyl(op, body, name, pts_yz, d, x0, x1):
    return (op, body, name, "x", min(x0, x1), max(x0, x1), [("c", y, z, d) for y, z in pts_yz])


def ycyl(op, body, name, pts_xz, d, y0, y1):
    return (op, body, name, "y", min(y0, y1), max(y0, y1), [("c", x, z, d) for x, z in pts_xz])


def keep(name, x0, x1, y0, y1, z0, z1):
    return box("new", "KEEPOUT_" + name, name, x0, x1, y0, y1, z0, z1)


# 색 (바디 이름 앞부분으로)
COLORS = [
    ("PLATE", (0.85, 0.88, 0.90, 1)), ("PRINT", (0.98, 0.55, 0.15, 1)), ("COLUMN", (0.98, 0.55, 0.15, 1)),
    ("KEEPOUT_", (0.95, 0.15, 0.15, 0.25)), ("MARK_scan", (0.1, 0.8, 0.2, 0.4)), ("MARK_", (1.0, 0.0, 1.0, 1)),
    ("PCB_blue", (0.12, 0.25, 0.60, 1)), ("PCB_green", (0.15, 0.45, 0.25, 1)), ("PCB_red", (0.8, 0.15, 0.15, 1)), ("PCB", (0.10, 0.12, 0.14, 1)),
    ("METAL", (0.78, 0.79, 0.80, 1)), ("WHITE", (0.93, 0.93, 0.90, 1)), ("YELLOW", (0.95, 0.75, 0.10, 1)),
    ("GOLD", (0.85, 0.68, 0.25, 1)), ("BLUE", (0.2, 0.4, 0.9, 1)), ("RED", (0.75, 0.2, 0.2, 1)), ("TIRE", (0.1, 0.1, 0.11, 1)),
]


def color_of(body):
    for k, c in COLORS:
        if body.startswith(k) or ("_" + k) in body:
            return c
    return (0.08, 0.08, 0.09, 1)


# =====================================================================================
# 1. Jetson Orin NX + Seeed J401
# =====================================================================================
def jetson_j401():
    """원점 = 캐리어 PCB 아랫면의 왼쪽 앞 모서리. X = I/O 변 따라 (DC잭 0 -> USB-C 100), Y = I/O 변(0) -> 안쪽(79), Z 위.
    I/O 입구는 모두 -Y. 40핀 헤더는 X=100 변, CSI 2개는 X=0 변.
    캐리어 PCB 와 모듈+방열판+팬은 NVIDIA 공식 STEP 을 그대로 불러오고(STEP_IMPORTS), 커넥터는 공식 STEP 의 외곽 상자(A)."""
    P = "jetson_j401"
    L, W, T = V(P, "pcb_l"), V(P, "pcb_w"), V(P, "pcb_t")
    holes = [(V(P, "hole_x1"), V(P, "hole_y1")), (V(P, "hole_x2"), V(P, "hole_y1")), (V(P, "hole_x1"), V(P, "hole_y2")), (V(P, "hole_x2"), V(P, "hole_y2"))]
    F = [zcyl("new", "MARK_J401_holes", "고정 구멍 중심 (86x58)", holes, 0.8, -1, 0)]
    # (이름, x0, x1, y0, y1, 윗면 z) — P3768 STEP 외곽 상자 [A]. y0 음수 = 보드 변 밖으로 나온 만큼
    io = [("DC_jack_5.5x2.1", 1.35, 11.58, -1.65, 13.13, 12.57),
          ("METAL_USB3_A_x2_L", 34.12, 51.08, -1.83, 17.05, 18.49), ("METAL_USB3_A_x2_R", 51.12, 68.0, -1.83, 17.05, 18.49),
          ("METAL_RJ45", 68.05, 85.85, -1.88, 19.98, 15.22), ("METAL_USB_C_device", 86.93, 97.01, -1.64, 9.23, 5.08),
          ("40pin_2x20", 93.36, 98.64, 20.5, 71.5, 10.57), ("WHITE_fan_4pin", 84.36, 91.19, 68.15, 71.6, 5.87),
          ("button_header_1x12", 20.42, 51.0, 67.95, 78.75, 4.32),
          ("WHITE_CSI0_22pin", 0.28, 5.68, 50.15, 66.85, 2.95), ("WHITE_CSI1_22pin", 0.28, 5.68, 25.15, 41.85, 2.95),
          ("SODIMM_260", 9.25, 86.75, 28.38, 33.4, 11.1)]
    for nm, x0, x1, y0, y1, zt in io:
        F.append(box("new", "J401_" + nm, nm, x0, x1, y0, y1, T, zt))
    # J401 에만 있는 것 (Seeed 제품 사진 [C])
    F += [box("new", "J401_METAL_HDMI", "HDMI A (개발키트의 DP 자리)", 16.8, 31.6, -1.0, 11.0, T, T + 6.0),
          box("new", "J401_CAN_1x4", "CAN 1x4 (모듈 아래)", 55.8, 66.0, 71.3, 76.4, T, T + 4.5),
          box("new", "J401_header_2x5", "2x5 헤더", 7.5, 12.6, 68.0, 78.5, T, T + 6.0),
          box("new", "J401_WHITE_RTC_2pin", "RTC 배터리 2핀", 0.3, 3.8, 68.5, 72.0, T, T + 4.0)]
    F.append(zcyl("new", "MARK_J401_40pin_pin1", "40핀 1번 (사진 기준, 확인 필요)", [(97.3, 21.8)], 1.2, 10.6, 11.1))
    bk = V(P, "bottom_keepout")
    fx0, fx1, fy0, fy1, top = V(P, "fan_x0"), V(P, "fan_x1"), V(P, "fan_y0"), V(P, "fan_y1"), V(P, "hs_top")
    F += [keep("DC_plug_bend", 0.5, 12.5, -45, -1.65, T - 1, 13.5), keep("HDMI_plug", 14.5, 34, -45, -1, T - 1, T + 9),
          keep("USB_A_L_plugs", 34, 51.1, -45, -1.83, T - 1, 19.5), keep("USB_A_R_plugs", 51.1, 68.1, -45, -1.83, T - 1, 19.5),
          keep("RJ45_plug", 68, 86, -45, -1.88, T - 1, 16), keep("USB_C_plug", 86.5, 97.5, -40, -1.64, T - 1, 7),
          keep("40pin_dupont", 93, 99, 20.5, 71.5, 10.57, 27), keep("CSI_FPC_bend", -15, 0.28, 25, 67, T, T + 6),
          keep("bottom_M2_SSD", 0, L, 0, W, -bk, 0), keep("fan_air_intake", fx0, fx1, fy0, fy1, top, top + 10),
          keep("heatsink_side_exhaust", V(P, "hs_x0"), V(P, "hs_x1"), W, W + 10, V(P, "hs_z0"), top)]
    return F


# =====================================================================================
# 2. ROBOTIS OpenRB-150
# =====================================================================================
def openrb150():
    """원점 = PCB 아랫면 모서리 (도면 평면도 왼쪽 아래). X = 길이 (VIN 단자 끝 0 -> USB-C 끝 66), Y = 폭 25, Z 위."""
    P = "openrb150"
    L, W, T = V(P, "pcb_l"), V(P, "pcb_w"), V(P, "pcb_t")
    il, iw = (L - V(P, "hole_pitch_l")) / 2, (W - V(P, "hole_pitch_w")) / 2
    holes = [(il, iw), (L - il, iw), (il, W - iw), (L - il, W - iw)]
    hx0 = V(P, "header_x0"); hx1 = hx0 + 14 * 2.54
    F = [box("new", "PCB_blue_OpenRB", "보드 66x25", 0, L, 0, W, 0, T),
         zcyl("cut", "PCB_blue_OpenRB", "Ø2.5 구멍 4", holes, V(P, "hole_d"), -1, T + 1),
         zcyl("new", "MARK_OpenRB_holes", "구멍 중심", holes, 0.8, -1, 0)]
    for nm, y in (("top", W - 2.0), ("bottom", 2.0)):
        F.append(box("new", f"OpenRB_header_1x14_{nm}", "헤더 몸체", hx0, hx1, y - 1.3, y + 1.3, T, T + 2.5))
        F.append(box("new", f"GOLD_OpenRB_pins_down_{nm}", "아래로 나온 핀 8.85", hx0, hx1, y - 0.4, y + 0.4, -V(P, "pins_down"), 0))
    F.append(box("new", "PCB_green_OpenRB_VIN_terminal", "VIN 2P 단자 (전선은 -X 로)", 0.5, 8.5, 7.5, 17.5, T, V(P, "top_h_vin")))
    for i, (y0, y1) in enumerate(((0.4, 6.0), (6.6, 12.2), (12.8, 18.4), (19.0, 24.6))):
        F.append(box("new", f"WHITE_OpenRB_DXL_TTL{i + 1}", "JST EH 3P 위에서 꽂음", V(P, "dxl_x0"), V(P, "dxl_x1"), y0, y1, T, T + 6.0))
    F.append(box("new", "METAL_OpenRB_USB_C", "USB-C (+X 끝으로)", V(P, "usb_x0"), L + 0.3, 8.0, 17.0, T, V(P, "top_h_usb")))
    F.append(box("new", "WHITE_OpenRB_reset", "리셋 버튼", 56.0, 59.5, 0.3, 3.3, T, T + 2.0))
    F.append(box("new", "OpenRB_power_jumper", "전원 점퍼 (VIN(DXL) 쪽으로)", 8.5, 11.5, 15.5, 19.5, T, T + 6.0))
    F += [keep("USB_C_plug", L + 0.3, L + 36, 6.5, 18.5, T - 1, T + 7.5), keep("DXL_plugs_from_top", 41, 52, 0, W, T + 6, T + 26),
          keep("VIN_wires", -24, 0.5, 7, 18, T, 10), keep("screwdriver_VIN", 0.5, 8.5, 7.5, 17.5, 10, 40),
          keep("pins_below_standoff_12", 0, L, 0, W, -10, 0)]
    return F


# =====================================================================================
# 3. YDLIDAR X4 PRO
# =====================================================================================
def ydlidar_x4pro():
    """원점 = 회전 중심축과 장착면(구멍 귀 아랫면)의 교점. +X = 0° 방향(모터 쪽), +Y = 도면 평면도 위쪽, Z 위.
    모터 하우징이 장착면 아래로 19.6, 가운데 PCB 블록이 7 내려옴 -> 판에 구멍을 내거나 높이 20 이상으로 띄움."""
    P = "ydlidar_x4pro"
    hd, top, bh = V(P, "head_d"), V(P, "top_h"), V(P, "base_h")
    holes = [(V(P, "hole1_x"), V(P, "hole1_y")), (V(P, "hole2_x"), V(P, "hole2_y")), (V(P, "hole3_x"), V(P, "hole3_y"))]
    mx, md = V(P, "motor_x"), V(P, "motor_housing_d")
    drop = V(P, "total_h") - top
    sz = top - V(P, "scan_from_top"); wh = V(P, "window_h")
    F = [zcyl("new", "LID_base", "고정 베이스", [(0, 0)], hd + 2, 4, bh),
         ("join", "LID_base", "벨트 덮개 (중심 -> 모터)", "z", 4, bh, [("r", 0, -16, mx, 16)]),
         zcyl("join", "LID_base", "모터 쪽 끝", [(mx, 0)], md + 2, 4, bh),
         zcyl("join", "LID_base", "구멍 귀 3", holes, 8.5, 0, 4),
         ("join", "LID_base", "귀 연결", "z", 0, 4, [("r", holes[0][0], -8, 0, 2), ("r", 25, 18, holes[1][0], holes[1][1]), ("r", 25, holes[2][1], holes[2][0], -18)]),
         zcyl("join", "LID_base", "베이스 아래판", [(0, 0)], hd - 4, 0, 4),
         zcyl("cut", "LID_base", "3-Ø3.2 구멍", holes, V(P, "hole_d"), -1, bh + 1),
         zcyl("new", "MARK_LID_holes", "구멍 중심", holes, 1.0, -1, 0),
         zcyl("new", "METAL_LID_motor_housing", "모터 하우징 (장착면 아래 19.6)", [(mx, 0)], md, -drop, 4),
         box("new", "LID_pcb_block", "아래 PCB 블록 (추정 폭)", -16, 32, -14, 14, -V(P, "pcb_block_drop"), 0),
         zcyl("new", "LID_head", "회전 헤드 Ø68.7", [(0, 0)], hd, bh, top),
         box("cut", "LID_head", "레이저·수광 창", hd / 2 - 6, hd / 2 + 1, -20, 20, sz - wh / 2, sz + wh / 2),
         zcyl("new", "MARK_scan_plane", "스캔면 (창 중심)", [(0, 0)], hd + 8, sz - 0.1, sz + 0.1),
         box("new", "WHITE_LID_PH2.0_8P", "PH2.0-8P 단자 (위치 추정)", 14, 30, -14, -8, -V(P, "pcb_block_drop"), -1),
         keep("PH2.0_plug_cable", 10, 34, -40, -8, -V(P, "pcb_block_drop") - 6, 0),
         zcyl("new", "KEEPOUT_scan_ring", "스캔면 ±(창 높이/2 + 3) 비움 (반지름 120)", [(0, 0)], 240, sz - wh / 2 - 3, sz + wh / 2 + 3),
         zcyl("cut", "KEEPOUT_scan_ring", "헤드 자리", [(0, 0)], hd + 2, sz - wh / 2 - 4, sz + wh / 2 + 4),
         zcyl("new", "KEEPOUT_motor_below", "모터 하우징 둘레 2", [(mx, 0)], md + 4, -drop - 2, 0)]
    return F


# =====================================================================================
# 4. XL430-W250-T (xl430_geom.py: 공식 STEP 치수 + 실물 사진)
# =====================================================================================
def xl430():
    """원점 = 혼 축 위, 케이스 두께 가운데. X 길이(+11.25 혼 쪽 / -35.25), +Y 출력 혼 면, Z 폭 ±14.25."""
    from xl430_geom import xl430_features
    rename = {"case": "XL430_case", "horn": "XL430_horn", "idler": "XL430_idler", "label": "XL430_label", "brass": "GOLD_XL430_brass",
              "screw": "METAL_XL430_screw", "conn": "WHITE_XL430_conn", "pins": "GOLD_XL430_pins", "led": "WHITE_XL430_led"}
    F = []
    for op, tgt, name, axis, a0, a1, shapes in xl430_features():
        F.append((op, "+".join(rename.get(t, t) for t in tgt.split("+")), name, axis, a0, a1, shapes))
    F += [keep("DXL_plug_upper", -21, -7, -39, -17, 5, 14.25), keep("DXL_plug_lower", -21, -7, -39, -17, -14.25, -5)]
    return F


# =====================================================================================
# 5. TB3 바퀴 ISW-01
# =====================================================================================
def tb3_wheel():
    """원점 = 바퀴 축 위, 혼과 닿는 허브 안쪽 면. +Y = 바깥."""
    P = "tb3_wheel_isw01"
    Wd, ro, to = V(P, "width"), V(P, "rim_od"), V(P, "tire_od")
    pcd, pa = V(P, "pcd_m2") / 2, V(P, "pcd_access") / 2
    m2 = [(pcd * math.cos(math.radians(45 + 90 * k)), pcd * math.sin(math.radians(45 + 90 * k))) for k in range(4)]
    acc = [(0, 0)] + [(pa * math.cos(math.radians(90 * k)), pa * math.sin(math.radians(90 * k))) for k in range(4)]
    F = [ycyl("new", "TIRE_TB3", "타이어 Ø66", [(0, 0)], to, 0, Wd),
         ycyl("cut", "TIRE_TB3", "타이어 안쪽", [(0, 0)], ro, -1, Wd + 1),
         ycyl("new", "WHITE_TB3_rim", "림 Ø62", [(0, 0)], ro, 0, Wd),
         ycyl("cut", "WHITE_TB3_rim", "림 안쪽", [(0, 0)], ro - 8, -1, Wd + 1),
         ycyl("join", "WHITE_TB3_rim", "허브 원판", [(0, 0)], ro - 7, 0, 4.0),
         ycyl("cut", "WHITE_TB3_rim", "Ø7 관통 5", acc, V(P, "center_d"), -1, 5),
         ycyl("cut", "WHITE_TB3_rim", "Ø9 깊이 2 자리 5 (안쪽 면: XL430 혼 허브 끝 Ø7.9 x 1 이 들어감)", acc, V(P, "cbore_d"), -1, V(P, "cbore_depth")),
         ycyl("cut", "WHITE_TB3_rim", "M2 관통 4 (PCD16)", m2, V(P, "hole_m2_d"), -1, 5),
         ycyl("new", "MARK_TB3_M2_holes", "M2 구멍 중심", m2, 0.8, -1, 0)]
    return F


# =====================================================================================
# 6. 볼캐스터 W420
# =====================================================================================
def w420():
    """원점 = 장착면(위) 가운데. 공 바닥 Z = -20. 구멍 X ±20."""
    P = "caster_w420"
    h, bd, p, t = V(P, "height"), V(P, "ball_d"), V(P, "pitch") / 2, V(P, "base_t")
    F = [box("new", "WHITE_W420_body", "다리판", -p, p, -6, 6, -t, 0),
         zcyl("join", "WHITE_W420_body", "다리판 끝 둥글게", [(-p, 0), (p, 0)], 12, -t, 0),
         zcyl("join", "WHITE_W420_body", "다리판 가운데", [(0, 0)], V(P, "base_wid"), -t, 0),
         zcyl("join", "WHITE_W420_body", "공 집", [(0, 0)], bd + 4, -h + bd * 0.33, -t),
         zcyl("cut", "WHITE_W420_body", "공 자리", [(0, 0)], bd + 0.6, -h - 1, -t - 1),
         zcyl("cut", "WHITE_W420_body", "Φ3.1 구멍 2", [(-p, 0), (p, 0)], V(P, "hole_d"), -t - 1, 1),
         zcyl("new", "METAL_W420_ball", "강구 Φ15 (원기둥으로 표시)", [(0, 0)], bd, -h, -h + bd),
         zcyl("new", "MARK_W420_holes", "구멍 중심", [(-p, 0), (p, 0)], 0.8, 0, 1)]
    return F


def fit0007():
    """DFRobot FIT0007. 원점 = 장착면(위) 가운데. 공 바닥 Z = -20. 구멍 X ±20."""
    P = "caster_fit0007"
    h, bd, p, t = V(P, "height"), V(P, "ball_d"), V(P, "pitch") / 2, V(P, "plate_t")
    zb = -h + V(P, "ball_out")                       # 몸체 바닥
    ew, el = V(P, "ear_w"), V(P, "ear_len") / 2
    F = [box("new", "METAL_FIT0007_body", "귀 판 1T", -el + ew / 2, el - ew / 2, -ew / 2, ew / 2, -t, 0),
         zcyl("join", "METAL_FIT0007_body", "귀 끝 둥글게", [(-el + ew / 2, 0), (el - ew / 2, 0)], ew, -t, 0),
         zcyl("join", "METAL_FIT0007_body", "둥근 몸체", [(0, 0)], V(P, "body_d"), zb, -t),
         zcyl("cut", "METAL_FIT0007_body", "공 자리", [(0, 0)], bd + 0.4, zb - 1, zb + bd * 0.5),
         zcyl("cut", "METAL_FIT0007_body", "Φ4 구멍 2", [(-p, 0), (p, 0)], V(P, "hole_d"), -t - 1, 1),
         zcyl("new", "METAL_FIT0007_ball", "강구 Φ15 (원기둥으로 표시)", [(0, 0)], bd, -h, -h + bd),
         zcyl("new", "MARK_FIT0007_holes", "구멍 중심", [(-p, 0), (p, 0)], 0.8, 0, 1)]
    return F


# =====================================================================================
# 7. 배터리 3S 6000mAh
# =====================================================================================
def battery_3s6000(with_leads=True):
    """원점 = 아랫면 모서리, X = 길이 (리드가 나오는 끝 X=0), Y 폭, Z 높이. 리드는 -X 로 곧게 편 상태."""
    P = "battery_3s_6000"
    L, W, H, ll, wd = V(P, "len"), V(P, "wid"), V(P, "hgt"), V(P, "lead_len"), V(P, "wire_d")
    F = [box("new", "RED_BAT_body", "배터리 137x43x31", 0, L, 0, W, 0, H)]
    if with_leads:
        F += [xcyl("new", "BAT_wire_neg", "(-) 선", [(W / 2 - 3.5, H / 2)], wd, -ll, 0),
              xcyl("new", "RED_BAT_wire_pos", "(+) 선", [(W / 2 + 3.5, H / 2)], wd, -ll, 0),
              box("new", "YELLOW_BAT_XT60_F", "XT60(F)", -ll - V("xt60", "female_len"), -ll, W / 2 - 7.8, W / 2 + 7.8, H / 2 - 4.05, H / 2 + 4.05),
              box("new", "WHITE_BAT_balance_lead", "밸런스선", -ll, 0, 4, 9, H - 4, H - 2.5),
              box("new", "WHITE_BAT_balance_JST_XH4", "JST-XH 4P", -ll - 6, -ll, 1.5, 12.5, H - 6, H),
              keep("slide_out_front", -45, 0, -1, W + 1, -0.5, H + 3)]   # 교체할 때 리드 쪽(로봇 앞)으로 빼냄
    return F


# =====================================================================================
# 8. XL4015
# =====================================================================================
def xl4015():
    """원점 = PCB 아랫면 모서리. X = 51 (IN 단자 끝 0 -> OUT 끝 51), Y = 26.3, Z 위."""
    P = "xl4015"
    L, W, H, i = V(P, "len"), V(P, "wid"), V(P, "hgt"), V(P, "hole_inset")
    holes = [(i, i), (L - i, W - i)]
    return [box("new", "PCB_blue_XL4015", "보드", 0, L, 0, W, 0, 1.6),
            zcyl("cut", "PCB_blue_XL4015", "구멍 2 (대각, 추정)", holes, V(P, "hole_d"), -1, 3),
            zcyl("new", "MARK_XL4015_holes", "구멍 중심", holes, 0.8, -1, 0),
            box("new", "BLUE_XL4015_IN", "IN 단자 (-X 로 전선)", 0.5, 8, 4, W - 4, 1.6, 11.6),
            box("new", "BLUE_XL4015_OUT", "OUT 단자 (+X 로 전선)", L - 8, L - 0.5, 4, W - 4, 1.6, 11.6),
            zcyl("new", "YELLOW_XL4015_inductor", "인덕터", [(22, 13)], 13, 1.6, H),
            zcyl("new", "XL4015_caps", "전해 캡 2", [(12.5, 6), (36, 20)], 7, 1.6, 12.6),
            box("new", "BLUE_XL4015_pot", "전압 조정 VR", 32, 42, 3, 8.5, 1.6, 11.6),
            keep("IN_wires", -20, 0.5, 4, W - 4, 1.6, 11.6), keep("OUT_wires", L - 0.5, L + 20, 4, W - 4, 1.6, 11.6),
            keep("screwdriver", 0.5, L - 0.5, 4, W - 4, 11.6, 35), keep("bottom_solder", 0, L, 0, W, -2.5, 0)]


# =====================================================================================
# 9. C66 전압 알람
# =====================================================================================
def c66_alarm():
    """원점 = 아랫면 모서리. 9핀 헤더가 X=0 변에서 -X 로."""
    P = "c66_alarm"
    L, W, H = V(P, "len"), V(P, "wid"), V(P, "hgt")
    return [box("new", "PCB_C66", "보드", 0, L, 0, W, 0, 1.6),
            box("new", "C66_display", "3자리 표시창", 14, L - 2, 3, W - 3, 1.6, 8),
            zcyl("new", "C66_buzzers", "부저 2", [(7, 7), (7, W - 7)], 12, 1.6, H),
            box("new", "GOLD_C66_header_9p", "9핀 헤더", -V(P, "pin_len"), 0, 1, W - 1, 0, 2.6),
            keep("balance_plug", -26, -6, 0, W, -2, 6)]


# =====================================================================================
# 10~11. XT60
# =====================================================================================
def xt60_pair():
    """원점 = 맞물림 면 가운데, 결합 축 X. +X 쪽이 암(F), -X 쪽이 수(M)."""
    P = "xt60"
    w, h = V(P, "housing_w") / 2, V(P, "housing_h") / 2
    return [box("new", "YELLOW_XT60_female", "XT60(F)", 0, V(P, "female_len"), -w, w, -h, h),
            box("new", "YELLOW_XT60_male", "XT60(M)", -V(P, "male_len"), 2, -w, w, -h, h),
            keep("wires_bend", V(P, "female_len"), 40, -9, 9, -6, 6)]


def xt60_dc5525_adapter():
    """원점 = XT60 맞물림 면. 케이블 150 직선 (D)."""
    w, h, fl = V("xt60", "housing_w") / 2, V("xt60", "housing_h") / 2, V("xt60", "female_len")
    return [box("new", "YELLOW_ADP_XT60_F", "XT60(F)", 0, fl, -w, w, -h, h),
            xcyl("new", "ADP_cable", "18AWG 150", [(0, 0)], 4.4, fl, fl + 150),
            xcyl("new", "ADP_DC_overmold", "DC 플러그 몸체", [(0, 0)], 10, fl + 150, fl + 175),
            xcyl("new", "METAL_ADP_DC_5.5x2.5", "DC 5.5/2.5 핀", [(0, 0)], 5.5, fl + 175, fl + 184.5)]


# =====================================================================================
# 12. 웹캠 앱코 APC850
# =====================================================================================
def webcam():
    """원점 = 벨크로 바닥 가운데 (판 윗면), +X = 렌즈 방향. 클립은 접거나 떼고 벨크로·양면테이프로 판에 붙임."""
    P = "webcam_apc850"
    bw, bh, bd, ch = V(P, "body_w") / 2, V(P, "body_h"), V(P, "body_d") / 2, V(P, "clip_h")
    lz = ch + bh / 2
    return [box("new", "CAM_body", "본체", -bd, bd, -bw, bw, ch, ch + bh),
            xcyl("new", "BLUE_CAM_lens", "렌즈", [(0, lz)], 16, bd, bd + 3),
            box("new", "WHITE_CAM_velcro", "벨크로 (본체 밑면)", -bd + 2, bd - 2, -bw + 6, bw - 6, 0, ch),
            xcyl("new", "CAM_usb_exit", "USB 케이블 (뒤로)", [(0, lz)], 4, -bd - 30, -bd),
            keep("FOV_front_150", bd + 3, bd + 150, -150 * math.tan(math.radians(48)), 150 * math.tan(math.radians(48)), lz - 150 * math.tan(math.radians(31)), lz + 150 * math.tan(math.radians(31)))]


# =====================================================================================
# 13. USB-TTL 모듈
# =====================================================================================
def lidar_usb_adapter():
    """원점 = PCB 아랫면의 왼쪽 아래 모서리 (사용자 스케치 방향 그대로). X = 가로 30, Y = 세로 35 (Y=35 윗변에 USB-C, +Y 로 꽂음),
    아랫변(Y=0) 쪽에 라이다 신호선 커넥터 (-Y 로 꽂음). 구멍 4개 25 x 17."""
    P = "lidar_usb_adapter"
    W, H, T = V(P, "pcb_w"), V(P, "pcb_h"), V(P, "pcb_t")
    hx0 = (W - V(P, "hole_pitch_x")) / 2
    hy0 = V(P, "hole_y0")
    holes = [(hx0, hy0), (W - hx0, hy0), (hx0, hy0 + V(P, "hole_pitch_y")), (W - hx0, hy0 + V(P, "hole_pitch_y"))]
    cx, cw, chh, cl = V(P, "usbc_cx"), V(P, "usbc_w"), V(P, "usbc_h"), V(P, "usbc_len")
    a0, a1 = V(P, "aux_x0"), V(P, "aux_x1")
    s0, s1, sy, sh = V(P, "sig_x0"), V(P, "sig_x1"), V(P, "sig_y1"), V(P, "sig_h")
    return [box("new", "PCB_blue_LID_ADP", "어댑터 보드 30x35", 0, W, 0, H, 0, T),
            zcyl("cut", "PCB_blue_LID_ADP", "구멍 4 (25x17)", holes, V(P, "hole_d"), -1, T + 1),
            zcyl("new", "MARK_ADP_holes", "구멍 중심", holes, 0.8, -1, 0),
            box("new", "METAL_ADP_USB_C_DATA", "USB-C (젯슨 쪽)", cx - cw / 2, cx + cw / 2, H - cl + 0.8, H + 0.8, T, T + chh),
            box("new", "METAL_ADP_aux_power", "보조 전원 단자 (추정)", a0, a1, H - 5.0 + 0.8, H + 0.8, T, T + 3.0),
            box("new", "WHITE_ADP_signal_conn", "라이다 신호선 커넥터", s0, s1, -0.5, sy, T, T + sh),
            keep("USB_C_plug", cx - 6, cx + 6, H + 0.8, H + 30, T - 2.5, T + chh + 2.5),
            keep("aux_plug", a0 - 2, a1 + 2, H + 0.8, H + 25, T - 2, T + 5),
            keep("signal_plug", s0 - 1, s1 + 1, -20, -0.5, T, T + sh + 1)]


# =====================================================================================
# 16. IMU GY-521 (MPU-6050)
# =====================================================================================
def imu_gy521():
    """원점 = PCB 아랫면 왼쪽 아래 모서리. X = 긴 변 21.2, Y = 짧은 변 16.4. 헤더 8핀 줄은 Y=0 변, 고정 구멍 2개는 Y=16.4 변 양 모서리.
    칩 축: 보드 X = MPU-6050 X (실크 화살표 확인 필요). 헤더는 위로(+Z) 납땜해서 듀폰을 위에서 꽂는 것으로 가정."""
    P = "imu_gy521"
    L, W, T = V(P, "pcb_l"), V(P, "pcb_w"), V(P, "pcb_t")
    e = V(P, "hole_edge")
    holes = [(e, W - e), (L - e, W - e)]
    n, py = int(V(P, "pin_n")), V(P, "pin_from_edge")
    px0 = (L - (n - 1) * 2.54) / 2
    pins = [(px0 + i * 2.54, py) for i in range(n)]
    return [box("new", "PCB_blue_IMU_GY521", "GY-521 보드", 0, L, 0, W, 0, T),
            zcyl("cut", "PCB_blue_IMU_GY521", "고정 구멍 2", holes, V(P, "hole_d"), -1, T + 1),
            zcyl("new", "MARK_IMU_holes", "구멍 중심", holes, 0.8, -1, 0),
            box("new", "IMU_MPU6050", "MPU-6050 칩 4x4", L / 2 - 2, L / 2 + 2, W / 2 - 1, W / 2 + 3, T, T + 0.9),
            box("new", "IMU_header", "핀 헤더 8P (위로 납땜)", px0 - 1.27, px0 + (n - 1) * 2.54 + 1.27, py - 1.27, py + 1.27, T, T + 2.5),
            zcyl("new", "GOLD_IMU_pins", "핀", pins, 0.64, -2.0, T + 8.5),
            keep("dupont_plug", px0 - 2, px0 + (n - 1) * 2.54 + 2, py - 2, py + 2.5, T + 2.5, T + 25),
            keep("bottom_solder", 0, L, 0, 4, -2.5, 0)]


# =====================================================================================
# 14. SMA 벌크헤드 + 안테나
# =====================================================================================
def sma_antenna():
    """원점 = 판 윗면의 SMA 구멍 중심, 안테나는 +Z 로 세운 상태."""
    P = "sma_antenna"
    return [zcyl("new", "GOLD_SMA_bulkhead", "SMA 몸체", [(0, 0)], 6.2, -12, 8),
            zcyl("join", "GOLD_SMA_bulkhead", "너트", [(0, 0)], 9.2, 0, 2),
            zcyl("new", "ANT_dipole", "안테나", [(0, 0)], V(P, "ant_d"), 8, 8 + V(P, "ant_len"))]


# =====================================================================================
# 15. 전원 PCB v1.2 (KiCad STEP + 커넥터 몸체)
# =====================================================================================
PWR_STEP = "power_board.step"
PWR_STEP_OFFSET = (-100.0, 160.0, 0.0)   # KiCad STEP 좌표 -> 이 부품 원점

# 공식 STEP 을 그대로 불러오는 부분: 부품 -> [(파일, 이동(mm), 바디 이름)]
#  젯슨 STEP 두 개는 이미 J401 좌표 (원점 = 캐리어 PCB 아랫면 왼쪽 앞 모서리)
STEP_IMPORTS = {
    # P3768 개발키트 STEP 에서 잘라 J401 좌표로 옮긴 것 (tools/dk_extract.py)
    "01_jetson_orin_nx_j401": [("jetson_carrier_pcb_P3768_J401frame.step", (0.0, 0.0, 0.0), "PCB_J401_carrier_P3768_NVIDIA"),
                               ("jetson_module_heatsink_P3767_J401frame.step", (0.0, 0.0, 0.0), "PCB_green_OrinNX_module_heatsink_fan_NVIDIA")],
    "15_power_pcb_v1_2": [(PWR_STEP, PWR_STEP_OFFSET, "PCB_green_PWR_board_kicad")],
}


def power_pcb():
    """원점 = 보드 왼쪽 아래 모서리, PCB 윗면 Z=0. J1(배터리)은 X=0 변, J2(젯슨)/J3(OpenRB)는 X=95 변, SW1은 Y=60 변.
    보드 형상은 KiCad STEP 을 그대로 불러오고(애드인·STEP 생성 모두), 아래 기능은 그 위에 더하는 커넥터 몸체·여유공간."""
    P = "power_pcb_v1_2"
    L, W = V(P, "pcb_l"), V(P, "pcb_w")
    il, iw = (L - V(P, "hole_pitch_l")) / 2, (W - V(P, "hole_pitch_w")) / 2
    holes = [(il, iw), (L - il, iw), (il, W - iw), (L - il, W - iw)]
    return [zcyl("new", "MARK_PWR_holes", "M3 구멍 중심", holes, 1.0, -2.6, -1.6),
            box("new", "YELLOW_PWR_J1_XT60PW", "J1 배터리 입력", -1.35, 18.05, 19.35, 35.85, 0, 8.4),
            box("new", "YELLOW_PWR_J2_XT60PW", "J2 젯슨 출력", 76.95, 96.35, 35.65, 52.15, 0, 8.4),
            box("new", "YELLOW_PWR_J3_XT60PW", "J3 OpenRB 출력", 76.95, 96.35, 12.65, 29.15, 0, 8.4),
            box("new", "BLUE_PWR_F1_fuse", "ATO 퓨즈 홀더+퓨즈", 22.9, 43.9, 27.75, 34.75, 0, 9.0),
            box("join", "BLUE_PWR_F1_fuse", "퓨즈 머리", 26.5, 39.5, 29.3, 33.2, 9.0, 21.0),
            box("new", "PWR_SW1", "슬라이드 스위치", 52.9, 62.1, 53.3, 57.7, 0, 4.5),
            keep("J1_plug", -36, -1.35, 18.5, 36.7, -1.6, 9.5), keep("J2_plug", 96.35, 131, 34.8, 53, -1.6, 9.5),
            keep("J3_plug", 96.35, 131, 11.8, 30, -1.6, 9.5), keep("F1_fuse_pull", 22.9, 43.9, 27.75, 34.75, 21, 45),
            keep("SW1_finger", 52, 63, 57.7, 75, -1.6, 8), keep("bottom_THT", 0, L, 0, W, -4.6, -1.6)]


# =====================================================================================
# 목록
# =====================================================================================
CATALOG = [
    ("01_jetson_orin_nx_j401", "젯슨 Orin NX + J401", jetson_j401),
    ("02_openrb150", "OpenRB-150", openrb150),
    ("03_ydlidar_x4pro", "YDLIDAR X4 PRO", ydlidar_x4pro),
    ("04_xl430_w250t", "XL430-W250-T", xl430),
    ("05_tb3_wheel_isw01", "TB3 바퀴 ISW-01", tb3_wheel),
    ("06_caster_w420", "볼캐스터 W420 (이전)", w420),
    ("06_caster_fit0007", "볼캐스터 DFRobot FIT0007", fit0007),
    ("07_battery_3s_6000", "배터리 3S 6000mAh", battery_3s6000),
    ("08_xl4015", "XL4015 벅 컨버터", xl4015),
    ("09_c66_alarm", "C66 전압 알람", c66_alarm),
    ("10_xt60_pair", "XT60 암수 한 쌍", xt60_pair),
    ("11_xt60_dc5525_adapter", "XT60-DC5525 어댑터", xt60_dc5525_adapter),
    ("12_webcam_abko_apc850", "웹캠 APC850", webcam),
    ("13_lidar_usb_adapter", "라이다 USB 어댑터 (X4 PRO 동봉)", lidar_usb_adapter),
    ("14_sma_antenna", "SMA + 안테나", sma_antenna),
    ("15_power_pcb_v1_2", "전원 PCB v1.2", power_pcb),
    ("16_imu_gy521", "IMU GY-521 (MPU-6050)", imu_gy521),
]
