"""PARTS_REFERENCE.md 생성: parts_spec 의 DIMS + 각 바디 외곽(부품 좌표) 을 표로"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import parts_spec as S, spec_cq
DKEY = {"01_jetson_orin_nx_j401": "jetson_j401", "02_openrb150": "openrb150", "03_ydlidar_x4pro": "ydlidar_x4pro", "05_tb3_wheel_isw01": "tb3_wheel_isw01",
        "06_caster_w420": "caster_w420", "07_battery_3s_6000": "battery_3s_6000", "08_xl4015": "xl4015", "09_c66_alarm": "c66_alarm", "10_xt60_pair": "xt60",
        "11_xt60_dc5525_adapter": "xt60", "12_webcam_abko_apc850": "webcam_apc850", "13_lidar_usb_adapter": "lidar_usb_adapter", "14_sma_antenna": "sma",
        "15_power_pcb_v1_2": "power_pcb_v1_2", "04_xl430_w250t": None, "06_caster_fit0007": "caster_fit0007", "16_imu_gy521": "imu_gy521"}
MASS = {"01_jetson_orin_nx_j401": "245 g (D: 모듈 약 30 + 캐리어 + 방열판·팬 + SSD 추정, 저울로 재기)", "02_openrb150": "13 g (D)", "03_ydlidar_x4pro": "178 g (A 데이터시트)",
        "04_xl430_w250t": "57.2 g (A ROBOTIS)", "05_tb3_wheel_isw01": "30 g 타이어 포함 (D)", "06_caster_w420": "10 g (D)", "06_caster_fit0007": "37 g (B)", "07_battery_3s_6000": "321 g (B 판매 페이지)",
        "08_xl4015": "20 g (D)", "09_c66_alarm": "12 g (D)", "12_webcam_abko_apc850": "75 g (D)", "13_lidar_usb_adapter": "6 g (D)", "14_sma_antenna": "16 g 한 세트 (D)",
        "15_power_pcb_v1_2": "45 g (D)"}
NOTES = {"01_jetson_orin_nx_j401": [
    "**어디서 온 값인가**: NVIDIA 공식 Orin Nano 개발키트 STEP(`P3766-P3768SKU4-P3767ENVELOPE.stp`, 2023-02)의 P3768 캐리어에서 직접 잰 값입니다. "
    "Seeed J401 은 같은 외형(100 x 79), 같은 고정 구멍(86 x 58, M2.5), 같은 I/O 순서로 만든 호환 보드이고, 앞서 J401 제품 사진에서 잰 값과 ±1.5 안에서 맞습니다.",
    "",
    "**J401 이 개발키트와 다른 점 (사진 기준 C, 받으면 확인)**: DP 자리에 HDMI(x 16.8..31.6), 모듈 아래 CAN 1x4, 2x5 헤더, RTC 2핀. 40핀 1번 핀 위치 표시도 사진 기준.",
    "",
    "**방열판·팬**: NVIDIA 기준 방열판(57.8 x 39, 캐리어 PCB 아랫면에서 윗면까지 29.87, 35 x 35 송풍 팬)입니다. "
    "받은 키트의 방열판이 다르면 높이·크기를 재서 `hs_*`, `fan_*` 값을 고치세요. 2층과 3층 사이 여유는 이 높이 기준 15 mm 입니다.",
    "",
    "**고정 구멍 (부품 좌표)**: (4, 17), (90, 17), (4, 75), (90, 75) Ø2.75 + 보조 (96, 17), (96, 75). 아래 M.2 커넥터·NVMe 가 PCB 아랫면 아래로 4.8 나오므로 서포트는 8 이상(배치 v3 는 10).",
    "",
    "**I/O (모두 -Y 변, 왼쪽부터)**: DC 잭 x 1.35..11.58 → HDMI → USB3 A 2단 x 34.1..51.1 → USB3 A 2단 x 51.1..68.0 → RJ45 x 68.1..85.9 → USB-C x 86.9..97.0. "
    "CSI 2개는 X=0 변, 40핀은 X=100 변, 팬 4핀은 (84.4..91.2, 68.2..71.6)."]}
GRADE = {"A": "A 공식", "B": "B 판매처/규격", "C": "C 사진·그림 측정", "D": "**D 추정**", "U": "U 실측"}
out = ["# 구매 부품 치수 레퍼런스 (배치 v4 기준)", "",
       "모든 값은 `tools/parts_spec.py` 의 `DIMS` 에서 자동으로 뽑았습니다. 값을 고치면 이 문서, STEP, Fusion 애드인이 같은 값을 씁니다.", "",
       "**출처 등급**: A = 제조사 공식 도면·STEP·데이터시트, B = 판매 페이지 사양 또는 커넥터 표준, C = 제품 사진·도면 그림에서 잰 값(±0.5~1.5), "
       "**D = 같은 종류 부품의 일반값으로 추정(캘리퍼스 실측 필요)**, U = 사용자 실측.", "",
       "**바디 표**: 각 부품의 자기 좌표(원점·축은 부품마다 위에 적음)에서 본 외곽 상자 [x0..x1, y0..y1, z0..z1] mm. "
       "`KEEPOUT_` = 비워 둘 공간(플러그+케이블 굽힘, 공구), `MARK_` = 구멍 중심·스캔면 표시. 커넥터가 어느 쪽으로 꽂히는지는 KEEPOUT 상자가 튀어나온 방향으로 보면 됩니다.", ""]
summary = []
for key, title, fn in S.CATALOG:
    out += ["", "---", "", f"## {key[:2]}. {title}", "", f"STEP 이 필요하면 `python tools/export_parts.py <출력폴더>` 로 만듭니다 (`{key}.step`).", ""]
    doc = (fn.__doc__ or "").strip()
    if doc:
        out += ["**원점·축**: " + " ".join(l.strip() for l in doc.splitlines()), ""]
    out += [f"**무게**: {MASS.get(key, '-')}", ""]
    if key in NOTES:
        out += NOTES[key] + [""]
    imps = S.STEP_IMPORTS.get(key, [])
    if imps:
        out += ["**공식 STEP 그대로 쓰는 부분**: " + ", ".join(f"`{f}` (이동 {o})" for f, o, n in imps), ""]
    dk = DKEY.get(key)
    if dk and dk in S.DIMS:
        out += ["| 항목 | 값 (mm) | 등급 | 출처·메모 |", "|---|---:|---|---|"]
        cnt = {}
        for k, (v, g, note) in S.DIMS[dk].items():
            out.append(f"| {k} | {v:g} | {GRADE.get(g, g)} | {note} |"); cnt[g] = cnt.get(g, 0) + 1
        summary.append((key, title, cnt))
        out.append("")
    elif key == "04_xl430_w250t":
        out += ["치수는 `tools/xl430_geom.py` 의 `XL` (ROBOTIS 공식 STEP 실측 = A, 커넥터·나사·홈 = 실물 사진 C). 외형 46.5 x 34 x 28.5, 혼 PCD16 M2 x4, 옆면 M2.5 탭.", ""]
        summary.append((key, title, {"A": 1}))
    bodies = spec_cq.part(key)
    out += ["| 바디 | 외곽 x | 외곽 y | 외곽 z |", "|---|---|---|---|"]
    for nm, w, c in bodies:
        try:
            b = w.val().BoundingBox()
        except Exception:
            continue
        f = lambda a, b_: f"{a:.1f} .. {b_:.1f}"
        out.append(f"| {nm} | {f(b.xmin, b.xmax)} | {f(b.ymin, b.ymax)} | {f(b.zmin, b.zmax)} |")
    out.append("")
out[8:8] = ["## 등급 요약", "", "| 부품 | A | B | C | D | 메모 |", "|---|---:|---:|---:|---:|---|"] + \
    [f"| {t} | {c.get('A', 0)} | {c.get('B', 0)} | {c.get('C', 0)} | {c.get('D', 0)} | {'실측 필요' if c.get('D') else ''} |" for k, t, c in summary] + [""]
open(sys.argv[1], "w").write("\n".join(out))
print("ok", len(out))
