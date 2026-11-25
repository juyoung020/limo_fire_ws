"""보고서 표: 원본 / V2.1 / V3 을 같은 무작위 조건(같은 씨앗)으로 비교 → results.json, results.md, impact_points.json(그림용).
묶음: s2s(한 번 맞춘 뒤 발마다 바뀌는 것만, 300 발, 받침 강성 3 배) · 원본은 지금 받침(1 배)도 · 공 통 1 개 vs 5 개(100 발) · 모든 요인(200 발).
탄착은 두 가지로: (a) 평균 높이가 넘어뜨림 띠 가운데(15.65 cm)가 되는 거리(analyze_mc.stats 와 같음) (b) 실물 시험 거리 1.2 m 고정.
사용: python final_tables.py"""
import json, math, os, sys
import numpy as np
from analyze_mc import stats, load, BAND, BAND_HALF_W
from sim_mc import fly

HERE = os.path.dirname(os.path.abspath(__file__))
SETS = [("final_cur_m3", "원본", "s2s 300 발, 받침 강성 3 배"), ("final_v21", "V2.1", "s2s 300 발, 받침 3 배"), ("final_v3", "V3", "s2s 300 발, 받침 3 배"),
        ("final_cur_m1", "원본(지금 받침)", "s2s 300 발, 받침 1 배 = 지금 실물 받침 어림"),
        ("hop_cur_n1", "원본 공 1", "100 발"), ("hop_cur_n5", "원본 공 5", "100 발"), ("hop_v21_n1", "V2.1 공 1", "100 발"), ("hop_v21_n5", "V2.1 공 5", "100 발"),
        ("hop_v3_n1", "V3 공 1", "100 발"), ("hop_v3_n5", "V3 공 5", "100 발"),
        ("all_cur", "원본 모든 요인", "200 발"), ("all_v21", "V2.1 모든 요인", "200 발"), ("final_v3_all", "V3 모든 요인", "200 발")]
FAC = ['kL', 'kR', 'preL', 'preR', 'ball_m', 'ball_d', 'mu', 'cock_off', 'tau_s', 'w_s', 'mount', 'drop_x', 'drop_y', 'hyst']
D_REAL = 1.2

def contrib(rows, key=lambda r: r["speed"]):
    R = [r for r in rows if r.get("ok")]
    X = np.array([[r[k] for k in FAC] for r in R], float); sd = X.std(0); keep = sd > 1e-12
    X = (X[:, keep] - X[:, keep].mean(0)) / sd[keep]; names = [f for f, k in zip(FAC, keep) if k]
    y = np.array([key(r) for r in R]); A = np.c_[X, np.ones(len(X))]
    b, *_ = np.linalg.lstsq(A, y, rcond=None); var = y.var()
    share = {n: round(float(c * c / var), 3) for n, c in zip(names, b[:-1])}
    return dict(R2=round(float(1 - np.var(y - A @ b) / var), 2), share=dict(sorted(share.items(), key=lambda t: -t[1])[:5]))

out = {}; pts = {}
for f, name, note in SETS:
    p = os.path.join(HERE, "mc", f + ".jsonl")
    if not os.path.exists(p): continue
    rows = load(p); s = stats(rows, name); s["note"] = note; s["file"] = f
    ok = [r for r in rows if r.get("ok")]
    yz = np.array([fly(r, [D_REAL]).get(D_REAL, (np.nan, np.nan)) for r in ok])
    s["at_1p2m"] = dict(h_mean=float(np.nanmean(yz[:, 1])), h_sd=float(np.nanstd(yz[:, 1], ddof=1)), y_mean=float(np.nanmean(yz[:, 0])), y_sd=float(np.nanstd(yz[:, 0], ddof=1)),
                        h_range=float(np.nanmax(yz[:, 1]) - np.nanmin(yz[:, 1])), y_range=float(np.nanmax(yz[:, 0]) - np.nanmin(yz[:, 0])),
                        in_3cm_wide_0p9cm_tall=float(np.mean((np.abs(yz[:, 1] - np.nanmean(yz[:, 1])) <= (BAND[1] - BAND[0]) / 2) & (np.abs(yz[:, 0] - np.nanmean(yz[:, 0])) <= BAND_HALF_W))))
    s["exit_mean"] = dict(pos=np.mean([r["pos"] for r in ok], 0).tolist(), vel=np.mean([r["vel"] for r in ok], 0).tolist(), omega=np.mean([r["omega"] for r in ok], 0).tolist())
    s["speed_contrib"] = contrib(rows)
    s["hold"] = dict(pos_sd_mm=float(np.std([r["pin_hold_mm"] for r in rows])), pos_mean_mm=float(np.mean([r["pin_hold_mm"] for r in rows])),
                     yaw_hold_mean_deg=float(np.mean([r["plunger_yaw_hold_deg"] for r in rows])), yaw_hold_sd_deg=float(np.std([r["plunger_yaw_hold_deg"] for r in rows])),
                     yaw_cock_max_mean_deg=float(np.mean([r["plunger_yaw_cock_max_deg"] for r in rows])))
    if ok and ok[0].get("ball_at_fire_mm"):
        bf = np.array([r["ball_at_fire_mm"] for r in ok]); s["ball_seat"] = dict(mean_mm=bf.mean(0).round(3).tolist(), sd_mm=bf.std(0).round(4).tolist())
        rel = [r["release"] for r in ok if r.get("release")]
        s["release"] = {k: [float(np.mean([x[k] for x in rel])), float(np.std([x[k] for x in rel]))] for k in ("sled_yaw_deg", "sled_pitch_deg", "sled_roll_deg", "mount_tilt_deg", "mount_yaw_deg")}
        s["bumper_mm"] = [float(np.mean([r["bump_max_mm"] for r in ok])), float(np.max([r["bump_max_mm"] for r in ok]))]
        s["hard_stop_max_N"] = float(np.max([r["hard_peak_N"] for r in ok])); s["sled_v"] = [float(np.mean([r["sled_vmax"] for r in ok])), float(np.std([r["sled_vmax"] for r in ok]))]
        if ok[0].get("ball2_gap_mm") is not None: s["ball2_gap_mm_min"] = float(np.min([r["ball2_gap_mm"] for r in ok]))
    s["stop_peak_N"] = [float(np.mean([r.get("stop_peak_N", 0) for r in ok])), float(np.max([r.get("stop_peak_N", 0) for r in ok]))]
    out[name] = s
    if f.startswith("final_") and f != "final_v3_all": pts[name] = np.round(yz, 4).tolist()
json.dump(out, open(os.path.join(HERE, "results.json"), "w"), ensure_ascii=False, indent=1)
json.dump(pts, open(os.path.join(HERE, "impact_points.json"), "w"))
ROWS = [("발 수 / 나간 수 / 걸린 수", lambda s: f'{s["n"]} / {s["fired"]} / {s["held"]}'),
        ("초속 평균 m/s", lambda s: f'{s["speed_mean"]:.3f}'), ("초속 σ m/s (%)", lambda s: f'{s["speed_sd"]:.3f} ({100 * s["speed_sd"] / s["speed_mean"]:.2f} %)'),
        ("나가는 각(상하) 평균 ± σ °", lambda s: f'{s["elev_mean"]:.2f} ± {s["elev_sd"]:.2f}'), ("나가는 각(좌우) 평균 ± σ °", lambda s: f'{s["yaw_mean"]:+.2f} ± {s["yaw_sd"]:.2f}'),
        ("옆 회전 평균 ± σ rps", lambda s: f'{s["sidespin_mean_rps"]:+.2f} ± {s["sidespin_sd_rps"]:.2f}'),
        ("1.2 m 탄착 높이 σ cm (범위)", lambda s: f'{100 * s["at_1p2m"]["h_sd"]:.2f} ({100 * s["at_1p2m"]["h_range"]:.1f})'),
        ("1.2 m 좌우 평균 cm (+ = 왼쪽)", lambda s: f'{100 * s["at_1p2m"]["y_mean"]:+.2f}'), ("1.2 m 좌우 σ cm (범위)", lambda s: f'{100 * s["at_1p2m"]["y_sd"]:.2f} ({100 * s["at_1p2m"]["y_range"]:.1f})'),
        ("1.2 m, 평균 둘레 높이 ±0.45·좌우 ±1.5 cm 안", lambda s: f'{100 * s["at_1p2m"]["in_3cm_wide_0p9cm_tall"]:.0f} %'),
        ("띠 가운데 맞는 거리 m", lambda s: f'{s["D_m"]:.3f}'), ("그 거리 높이 σ cm", lambda s: f'{100 * s["h_sd"]:.2f}'),
        ("넘어뜨림 높이 띠 안", lambda s: f'{100 * s["band_h"]:.0f} %'), ("높이 띠 + 좌우 3 cm(치우침 그대로)", lambda s: f'{100 * s["band_both"]:.0f} %'), ("〃 (좌우 평균 맞춘 뒤)", lambda s: f'{100 * s["band_both_cal"]:.0f} %'),
        ("걸린 자리 σ mm", lambda s: f'{s["hold"]["pos_sd_mm"]:.3f}'), ("걸린 동안 망치 좌우 틀어짐 °", lambda s: f'{s["hold"]["yaw_hold_mean_deg"]:+.2f} ± {s["hold"]["yaw_hold_sd_deg"]:.2f}'),
        ("장전 중 망치 좌우 틀어짐 최대 °", lambda s: f'{s["hold"]["yaw_cock_max_mean_deg"]:.2f}'),
        ("쏘는 순간 공 자리 σ mm (앞뒤·좌우·위아래)", lambda s: " · ".join(f"{v:.3f}" for v in s["ball_seat"]["sd_mm"]) if "ball_seat" in s else "— (시뮬에 기록 없음)"),
        ("장전 서보 토크 평균 / 최대(멈춤 토크 대비)", lambda s: f'{s["cock_peak"]:.2f} / {s["cock_peak_max"]:.2f}'), ("발사 때 걸쇠 푸는 힘 평균 / 최대 N", lambda s: f'{s["trip_N"]:.2f} / {s["trip_N_max"]:.2f}'),
        ("멈춤 힘 평균 / 최대 N", lambda s: f'{s["stop_peak_N"][0]:.0f} / {s["stop_peak_N"][1]:.0f}' if "bumper_mm" not in s else f'완충 눌림 {s["bumper_mm"][0]:.1f} / {s["bumper_mm"][1]:.1f} mm, 마지막 멈춤 {s["hard_stop_max_N"]:.0f} N')]
with open(os.path.join(HERE, "results.md"), "w") as fo:
    for grp, names in (("발마다 흩어짐 (s2s, 받침 3 배)", ["원본", "V2.1", "V3", "원본(지금 받침)"]), ("공 통에 1 개 vs 5 개", ["원본 공 1", "원본 공 5", "V2.1 공 1", "V2.1 공 5", "V3 공 1", "V3 공 5"]),
                       ("모든 요인(고무줄·마찰·받침까지)", ["원본 모든 요인", "V2.1 모든 요인", "V3 모든 요인"])):
        names = [n for n in names if n in out]
        fo.write(f"\n### {grp}\n\n| 항목 | " + " | ".join(names) + " |\n|---|" + "---|" * len(names) + "\n")
        for label, fn in ROWS:
            fo.write(f"| {label} | " + " | ".join(fn(out[n]) for n in names) + " |\n")
    fo.write("\n### 초속 흩어짐을 만드는 요인(표준화 회귀, 분산 몫)\n\n")
    for n in ("원본", "V2.1", "V3", "원본 모든 요인", "V2.1 모든 요인", "V3 모든 요인"):
        if n in out: fo.write(f"- {n}: R² {out[n]['speed_contrib']['R2']}, " + ", ".join(f"{k} {v:.2f}" for k, v in out[n]["speed_contrib"]["share"].items()) + "\n")
print(open(os.path.join(HERE, "results.md")).read())
