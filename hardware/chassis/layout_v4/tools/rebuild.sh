#!/usr/bin/env bash
# parts_spec.py / build_layout_v4.py 를 고친 뒤 실행: 배치 데이터, STEP, Fusion 스크립트 3개를 한 번에 다시 만듦
# 질량·무게중심(layout_v4_info.json)은 NVIDIA 젯슨 STEP 이 tools/ 에 있어야 맞게 나오므로 여기서는 덮어쓰지 않음
# 준비: pip install cadquery   사용: PY=python3 ./rebuild.sh
set -euo pipefail
cd "$(dirname "$0")"
PY=${PY:-python3}; L=..; F=../../fusion360; TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
"$PY" build_layout_v4.py "$TMP/v4"
cp "$TMP"/v4/layout_v4_{frame,placements}.json "$TMP"/v4/layout_v4_{printed_parts,extras}.step "$L/"
"$PY" check_plates.py "$L/layout_v4_frame.json"
"$PY" build_test_parts.py "$TMP/t"
cp "$TMP"/t/test_*.json "$F/"
"$PY" make_single_script.py "$F/배터리.py"
for t in 높이:height 인서트:insert; do
  out="$F/테스트_${t%%:*}.py"; tag=${t##*:}
  # 머리말(사용법)과 제목은 지금 있는 스크립트에서 그대로 가져옴
  "$PY" - "$out" "$TMP/doc.txt" "$TMP/title.txt" <<'PYEOF'
import re, sys
s = open(sys.argv[1], encoding="utf-8").read()
open(sys.argv[2], "w", encoding="utf-8").write(s.split('"""', 2)[1])
open(sys.argv[3], "w", encoding="utf-8").write(re.search(r'^ASM_TITLE = "(.*)"$', s, re.M).group(1))
PYEOF
  extras=$(sed -n 's/^EXTRAS_STEP = "\(.*\)"$/\1/p' "$out")
  "$PY" make_single_script.py "$out" "$F/test_${tag}_placements.json" "$F/test_${tag}_frame.json" "$(cat "$TMP/title.txt")" "$extras" "$TMP/doc.txt"
done
