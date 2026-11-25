#!/bin/bash
# 몬테카를로: 같은 씨앗(seed) = 같은 무작위 조건으로 판끼리 짝 비교. 11 개 동시.
PY=${PY:-python3}
cd "$(dirname "$0")"
mkdir -p mc
jobs=()
for s in 1 2 3 4 5 6 7 8; do jobs+=("cur 25 $s mc/cur.jsonl 1" "v2 25 $s mc/v2.jsonl 1"); done
for s in 1 2 3 4; do for v in cur_cone cur_fork cur_equal cur_bumper; do jobs+=("$v 25 $s mc/$v.jsonl 1"); done; done
for s in 21 22 23 24; do jobs+=("cur 25 $s mc/cur_hop5.jsonl 5" "v2 25 $s mc/v2_hop5.jsonl 5"); done
printf '%s\n' "${jobs[@]}" | xargs -P 11 -L 1 bash -c '$0 sim_mc.py run $1 $2 $3 $4 $5' $PY
echo MC_DONE
