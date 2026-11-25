#!/bin/bash
# 2 차 몬테카를로(V2 확정판). 같은 씨앗 = 같은 무작위 조건(짝 비교).
#  all : 모든 요인 무작위(고무줄 세기 ±10 % 등, 지시된 범위)   s2s : 한 번 맞춘 뒤 발마다 바뀌는 것만
PY=${PY:-python3}
cd "$(dirname "$0")"
mkdir -p mc
jobs=()
for s in 1 2 3 4 5 6 7 8; do jobs+=("v2 25 $s mc/v2.jsonl 1 all 1"); done
for s in 31 32 33 34 35 36 37 38; do jobs+=("cur 25 $s mc/cur_s2s.jsonl 1 s2s 1" "v2 25 $s mc/v2_s2s.jsonl 1 s2s 1"); done
for s in 31 32 33 34; do jobs+=("v2 25 $s mc/v2_s2s_mount3.jsonl 1 s2s 3" "cur 25 $s mc/cur_s2s_mount3.jsonl 1 s2s 3"); done
for s in 21 22 23 24; do jobs+=("v2 25 $s mc/v2_hop5.jsonl 5 all 1"); done
for s in 1 2 3 4; do jobs+=("v2_equal 25 $s mc/v2_equal.jsonl 1 all 1"); done
printf '%s\n' "${jobs[@]}" | xargs -P 11 -L 1 bash -c '$0 sim_mc.py run $1 $2 $3 $4 $5 $6 $7' $PY
echo MC_DONE
