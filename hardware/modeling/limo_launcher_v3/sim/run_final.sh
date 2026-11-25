#!/bin/bash
# 최종 비교 몬테카를로 — 원본(cur)·V2.1(v21)은 sim_mc.py(7e3882e 그대로), V3 은 sim_v3.py. 같은 씨앗 = 같은 무작위 조건.
#   발마다(s2s) 300 발: 씨앗 51~62 x 25, 받침 강성 3 배(120 N·m/rad) — 원본은 지금 받침(40)으로도 한 번 더
#   탄창 공 1 개 vs 5 개: 씨앗 41~44 x 25 (받침 3 배)
#   모든 요인 200 발: 씨앗 1~8 x 25 (받침 3 배) — 강도 계산의 멈춤 속도(평균 + 2σ)용
# 사용: ./run_final.sh [base|v3|all]
PY=${PY:-python3}
cd "$(dirname "$0")"; what=${1:-all}
S1=$(seq 51 62); S5=$(seq 41 44); SA=$(seq 1 8)
old() {  # out variant nb mode mk seeds
  rm -f mc/$1.jsonl; for s in $6; do echo "sim_mc.py run $2 25 $s mc/$1.jsonl $3 $4 $5"; done | xargs -P 12 -L 1 $PY; echo DONE $1 $(wc -l < mc/$1.jsonl)
}
new() {  # out nb mode mk seeds
  rm -f mc/$1.jsonl; for s in $5; do echo "sim_v3.py run 25 $s mc/$1.jsonl $2 $3 $4"; done | xargs -P 12 -L 1 $PY; echo DONE $1 $(wc -l < mc/$1.jsonl)
}
if [ "$what" != "v3" ]; then
  old final_cur_m3 cur 1 s2s 3 "$S1"; old final_cur_m1 cur 1 s2s 1 "$S1"; old final_v21 v21 1 s2s 3 "$S1"
  old hop_cur_n1 cur 1 s2s 3 "$S5"; old hop_cur_n5 cur 5 s2s 3 "$S5"; old hop_v21_n1 v21 1 s2s 3 "$S5"; old hop_v21_n5 v21 5 s2s 3 "$S5"
  old all_cur cur 1 all 3 "$SA"; old all_v21 v21 1 all 3 "$SA"
fi
if [ "$what" != "base" ]; then
  new final_v3 1 s2s 3 "$S1"; new hop_v3_n1 1 s2s 3 "$S5"; new hop_v3_n5 5 s2s 3 "$S5"; new final_v3_all 1 all 3 "$SA"
fi
echo ALL_DONE
