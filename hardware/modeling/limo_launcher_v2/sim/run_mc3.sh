#!/bin/bash
# 2 차 몬테카를로(V2-B(원본 걸쇠)). 같은 씨앗 = 같은 무작위 조건(짝 비교).
#  all : 모든 요인 무작위(고무줄 세기 ±10 % 등, 지시된 범위)   s2s : 한 번 맞춘 뒤 발마다 바뀌는 것만
PY=${PY:-python3}
cd "$(dirname "$0")"
mkdir -p mc
jobs=()
for s in 1 2 3 4 5 6 7 8; do jobs+=("v2b 25 $s mc/v2b.jsonl 1 all 1" "v2b 25 $((s+30)) mc/v2b_s2s.jsonl 1 s2s 1"); done
printf '%s\n' "${jobs[@]}" | xargs -P 11 -L 1 bash -c '$0 sim_mc.py run $1 $2 $3 $4 $5 $6 $7' $PY
echo MC_DONE
