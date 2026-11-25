#!/bin/bash
# 강도 한 벌: 하중(몬테카를로에서) → 완충 2D FEM(정적 + 시간 풀이) → 하중 다시(완충 동적 힘 반영) → 부품 복셀 FEM 7 건 → 안전율·피로 표
# 사용: ./run_strength.sh [case ...]   (case 를 주면 그것만 FEM 을 다시 돈다. mc/final_v3.jsonl·mc/final_v3_all.jsonl 이 있어야 함. 12 코어에서 약 8 분)
PY=${PY:-python3}
cd "$(dirname "$0")"
CASES=${@:-sled_bumper sled_hardstop sled_latch sled_push lever sear_hook sear_trip}
[ -f loads_v3.json ] || { $PY bumper_fem2d.py 0.2 > /dev/null; }      # 하중 파일이 없으면 완충 강성만 먼저
$PY stress_v3.py loads > /dev/null && $PY bumper_fem2d.py 0.2 > /dev/null && $PY stress_v3.py loads > /dev/null || exit 1
echo LOADS_DONE
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4
for c in $CASES; do echo $c; done | xargs -P 3 -I{} $PY fem_v3.py {} || exit 1
$PY stress_v3.py table
echo STRENGTH_DONE
