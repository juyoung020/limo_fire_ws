"""보고서 표: 몬테카를로 묶음별 통계 + 요인 기여(회귀) + 총구 평균 상태 → results.json, results.md"""
import json, math, os, sys
import numpy as np
from analyze_mc import stats, load

SETS = [  # (파일, 이름, 설명)
    ("mc/v21_s2s_mount3.jsonl", "V2.1 s2s", "양쪽 걸쇠·롤러 Ø10.5·벽 2 mm·받침 조임(강성 3 배), 발마다 바뀌는 것만 200 발"),
    ("mc/v21_mount3.jsonl", "V2.1", "같은 V2.1, 모든 요인 무작위 200 발"),
    ("mc/v21_s2s_mount3.jsonl", "V2.1 s2s", "양쪽 걸쇠·롤러 Ø10.5·벽 2 mm·받침 조임(강성 3 배), 발마다 바뀌는 것만 200 발"),
    ("mc/v21_mount3.jsonl", "V2.1", "같은 V2.1, 모든 요인 무작위 200 발"),
    ("mc/cur.jsonl", "지금", "모든 요인 무작위 200 발"),
    ("mc/v2b.jsonl", "V2", "모든 요인 무작위 200 발"),
    ("mc/v2.jsonl", "V2-F(양쪽 걸쇠 선택)", "모든 요인 무작위 200 발"),
    ("mc/cur_s2s.jsonl", "지금 s2s", "발마다 바뀌는 것만 200 발"),
    ("mc/v2b_s2s.jsonl", "V2 s2s", "발마다 바뀌는 것만 200 발"),
    ("mc/v2_s2s.jsonl", "V2-F s2s", "발마다 바뀌는 것만 200 발"),
    ("mc/cur_s2s_mount3.jsonl", "지금 s2s 받침x3", "받침 강성 3 배 200 발"),
    ("mc/v2_s2s_mount3.jsonl", "V2-F s2s 받침x3", "받침 강성 3 배 100 발"),
    ("mc/cur_hop5.jsonl", "지금 공통5", "공 통에 5 개 100 발"),
    ("mc/v2_hop5.jsonl", "V2-F 공통5", "공 통에 5 개 100 발"),
    ("mc/cur_s1to4.jsonl", "지금(씨앗1-4)", "아래 하나씩 켬과 짝 100 발"),
    ("mc/cur_cone.jsonl", "+원뿔 앞면", "100 발"),
    ("mc/cur_fork.jsonl", "+양쪽 걸쇠·롤러", "100 발"),
    ("mc/cur_equal.jsonl", "+등장력 막대", "100 발"),
    ("mc/cur_bumper.jsonl", "+고무 완충", "100 발"),
    ("mc/v2_equal.jsonl", "V2-F+등장력 막대", "100 발"),
    ("mc/old/v2_noroller.jsonl", "V2 롤러 없는 포크(버림)", "200 발"),
    ("mc/v2_first.jsonl", "첫 안(원뿔·롤러·막대, 버림)", "200 발"),
]
KEYS = ["n", "D_m", "speed_mean", "speed_sd", "elev_mean", "elev_sd", "yaw_mean", "yaw_sd", "sidespin_sd_rps", "h_sd", "y_mean", "y_sd",
        "band_h", "band_both", "band_both_cal", "hit", "cock_peak", "cock_peak_max", "trip_N", "trip_N_max", "trip_ms", "mount_yaw_deg", "held", "pin_hold_mm"]
FAC = ['kL', 'kR', 'preL', 'preR', 'ball_m', 'ball_d', 'mu', 'cock_off', 'tau_s', 'w_s', 'mount', 'drop_x', 'drop_y', 'hyst']

def contrib(rows):
    """속도 분산을 요인별로(표준화 선형 회귀 계수² / 전체 분산)."""
    R = [r for r in rows if r.get("ok")]
    X = np.array([[r[k] for k in FAC] for r in R], float); sd = X.std(0); keep = sd > 1e-12
    X = (X[:, keep] - X[:, keep].mean(0)) / sd[keep]; names = [f for f, k in zip(FAC, keep) if k]
    y = np.array([r["speed"] for r in R]); A = np.c_[X, np.ones(len(X))]
    b, *_ = np.linalg.lstsq(A, y, rcond=None); var = y.var()
    share = {n: round(float(c * c / var), 3) for n, c in zip(names, b[:-1])}
    return dict(R2=round(float(1 - np.var(y - A @ b) / var), 2), share=dict(sorted(share.items(), key=lambda t: -t[1])[:6]))

out = {}
for f, name, note in SETS:
    if not os.path.exists(f):
        continue
    rows = load(f)
    if len(rows) < 20:
        continue
    s = stats(rows, name); s["note"] = note
    ok = [r for r in rows if r.get("ok")]
    s["exit_mean"] = dict(pos=np.mean([r["pos"] for r in ok], 0).tolist(), vel=np.mean([r["vel"] for r in ok], 0).tolist(), omega=np.mean([r["omega"] for r in ok], 0).tolist())
    s["speed_contrib"] = contrib(rows)
    out[name] = s
json.dump(out, open("results.json", "w"), ensure_ascii=False, indent=1)
names = list(out)
with open("results.md", "w") as fo:
    fo.write("| 항목 | " + " | ".join(names) + " |\n|---|" + "---|" * len(names) + "\n")
    for k in KEYS:
        fo.write(f"| {k} | " + " | ".join(str(out[n].get(k)) for n in names) + " |\n")
    fo.write("\n속도 분산 요인(표준화 회귀 계수² / 분산):\n")
    for n in names:
        fo.write(f"- {n}: {out[n]['speed_contrib']}\n")
print(open("results.md").read())
