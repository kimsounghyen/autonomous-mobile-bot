"""스크립트 하나 버전 (TemporaryBRepManager): python make_single_script.py <출력.py>"""
import os, sys, json, re
T = os.path.dirname(os.path.abspath(__file__)); L = os.path.dirname(T)   # tools/, layout_v4/
# 선택 인자: <출력.py> [placements.json frame.json 제목 extras_step 머리말파일]
PJ = sys.argv[2] if len(sys.argv) > 2 else f"{L}/layout_v4_placements.json"
FJ = sys.argv[3] if len(sys.argv) > 3 else f"{L}/layout_v4_frame.json"
TITLE = sys.argv[4] if len(sys.argv) > 4 else "자율주행차 배치 v4 (전체 조립)"
EXTRAS = sys.argv[5] if len(sys.argv) > 5 else "layout_v4_extras.step"
DOC = open(sys.argv[6], encoding="utf-8").read() if len(sys.argv) > 6 else None
fallback = open(f"{T}/fallback_shapes.py.txt", encoding="utf-8").read()   # 공식 STEP 이 없을 때 그리는 단순 형상
xl = open(f"{T}/xl430_geom.py").read()
ps = open(f"{T}/parts_spec.py").read().replace("    from xl430_geom import xl430_features\n", "").split('"""', 2)[2]
place = json.load(open(PJ))
frame = json.load(open(FJ))["components"]
eng = open(f"{T}/tbm_engine.py").read()
head = '''# -*- coding: utf-8 -*-
"""자율주행차 배치 v4 전체 조립 + 구매 부품 (Fusion 360 스크립트, 파일 하나)

v4 (2차 설계 검토 반영): 판 3장 출력 6T + 열 삽입 너트, 모터를 1층 판 아래에 직결(브래킷 없음),
  기둥 위·아래 엇갈림 (아래 ±88,±58 / 위 ±74,±58), XL4015·뒤판 없음, 배터리 가운데 + 전원 PCB 45° 기울인 받침.
  열 삽입 너트 구멍: M3x5x5 Ø4.5 깊이 6 / M3x4x4.5 Ø4.0 깊이 5 / M2.5x5x3.5 Ø3.2 깊이 6 / M2x3(4)x3.5 Ø3.2 깊이 4(5)
    (구멍 = 바깥지름 - 0.5, 등급 D: 처음 출력 때 시험 조각으로 확인)

사용법: 이 파일 내용을 애드인/스크립트 폴더의 .py (예: 배터리/배터리.py) 에 통째로 붙여 넣고 저장 -> Fusion 에서 실행.
  바디는 TemporaryBRepManager 로 메모리에서 만든 뒤 컴포넌트마다 한 번에 넣습니다 (스케치·피처 없음, 직접 모델링 모드).

설정 (바로 아래 값만 바꾸면 됨)
  BUILD        "all" = 배치 v4 전체 조립. 부품 하나만: "01_jetson_orin_nx_j401" 처럼 CATALOG 의 키 (부품 자기 좌표 원점에 넣음)
  SHOW_KEEPOUT 비워 둘 공간(플러그+케이블 굽힘, 공구) 반투명 빨강 표시
  SHOW_MARK    구멍 중심·라이다 스캔면 표시
  USE_STEP     같은 폴더에 공식 STEP 이 있으면 불러옴 (없으면 같은 치수의 단순 형상):
                 jetson_carrier_pcb_P3768_J401frame.step, jetson_module_heatsink_P3767_J401frame.step,
                 power_board.step, layout_v4_extras.step (케이블·안테나)
               -> 젯슨 STEP 은 NVIDIA 파일이라 공개 저장소에 없음. power_board.step 은 hardware/power_pcb/, extras 는 hardware/chassis/layout_v4/

치수 고치기: 아래 DIMS 숫자를 고치고 다시 실행. 실측한 값은 등급을 "U" 로.
  등급: A 공식 / B 판매처·규격 / C 사진·도면 측정 / D 추정(실측 필요) / U 사용자 실측
좌표 (배치 v4): X 앞(+), Y 왼쪽(+), Z 위, mm. 원점은 두 바퀴 축 바로 아래 바닥.
"""
import traceback, math, os, json
import adsk.core
import adsk.fusion

app = adsk.core.Application.get()
ui = app.userInterface

BUILD = "all"
SHOW_KEEPOUT = False
SHOW_MARK = False
USE_STEP = True
ASM_TITLE = "@@TITLE@@"
EXTRAS_STEP = "@@EXTRAS@@"
'''
head = head.replace("@@TITLE@@", TITLE).replace("@@EXTRAS@@", EXTRAS)
if DOC:
    head = re.sub(r'"""자율주행차 배치 v4.*?"""', lambda m: '"""' + DOC + '"""', head, count=1, flags=re.S)
data = ("\n# =====================================================================================\n# 배치 v4 데이터 (tools/build_layout_v4.py 가 만든 값)\n"
        "# =====================================================================================\n"
        "PLACEMENTS_DATA = json.loads(r'''" + json.dumps(place, ensure_ascii=False) + "''')\n\n"
        "FRAME_DATA = json.loads(r'''" + json.dumps(frame, ensure_ascii=False) + "''')\n\n")
out = (head + "\n# =====================================================================================\n# XL430 형상 (xl430_geom.py)\n"
       "# =====================================================================================\n" + xl +
       "\n\n# =====================================================================================\n# 부품 치수·형상 (parts_spec.py)\n# =====================================================================================" +
       ps + fallback + data + eng)
open(sys.argv[1], "w", encoding="utf-8").write(out)
print(len(out))
