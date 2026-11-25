#!/bin/bash
# 사용: run_set.sh <out 이름> <발/씨앗> <공 수> <all|s2s> <받침 배수> "<씨앗들>" [key=value ...]   — V3 (sim_v3.py)
PY=${PY:-python3}
cd "$(dirname "$0")"
out=mc/$1.jsonl; n=$2; nb=$3; mode=$4; mk=$5; seeds=$6; shift 6
rm -f "$out"
for s in $seeds; do echo "$n $s $out $nb $mode $mk $*" | sed "s/ *$//"; done | xargs -P 12 -L 1 $PY sim_v3.py run
echo MC_DONE $out $(wc -l < "$out")
