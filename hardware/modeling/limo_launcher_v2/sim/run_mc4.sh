#!/bin/bash
# V2.1 몬테카를로: 양쪽 걸쇠 + 롤러 Ø10.5 + 벽 2 mm 플런저, 받침 조임(강성 3 배 가정). 같은 씨앗 = 같은 조건.
PY=${PY:-python3}
cd "$(dirname "$0")"
jobs=()
for s in 31 32 33 34 35 36 37 38; do jobs+=("v21 25 $s mc/v21_s2s_mount3.jsonl 1 s2s 3"); done
for s in 1 2 3 4 5 6 7 8; do jobs+=("v21 25 $s mc/v21_mount3.jsonl 1 all 3"); done
printf '%s\n' "${jobs[@]}" | xargs -P 8 -L 1 bash -c '$0 sim_mc.py run $1 $2 $3 $4 $5 $6 $7' $PY
echo MC_DONE
