"""걸쇠·레버·플런저 비틀림(장력이 걸린 상태) — 원본 vs V2.1. 손계산 + MuJoCo 기록(mc_twist/*.jsonl).
장력: 걸쇠가 잡는 힘 = 양쪽 고무줄 합 F_hold. 설계 고리 78 N/m 한쪽 1 개, 걸린 자리 늘림 53 mm → 한쪽 4.1 N, 합 8.3 N.
      고무줄 실측이 없어 ±25 %(6.2~10.4 N)와 원본 durability.json 최대(10.3 N)까지 범위로 본다. 출력 PLA E 3000 MPa."""
import json, math, glob, os
import numpy as np
E = 3000.0
d = 5.0; I = math.pi * d ** 4 / 64            # 걸쇠 축 핀 Ø5
out = {}
rows = []
for F in (6.2, 8.3, 10.4):
    # 원본: 핀이 바깥 벽(y 34.8)에서 걸쇠 허브 끝(y 24.6)까지 외팔 L 10.2, 걸쇠 하나가 합 F 를 받음
    L = 10.2
    th_c = F * L ** 2 / (2 * E * I)            # 끝 기울기(rad)
    dl_c = F * L ** 3 / (3 * E * I)
    # V2.1: 핀이 바깥 벽과 안쪽 받침판(y 22.5~24.4) 양쪽에서 받쳐짐(경간 약 11.3), 걸쇠 둘(양쪽)이 F/2 씩
    Ls = 11.3; Fs = F / 2
    th_s = Fs * Ls ** 2 / (16 * E * I)          # 가운데 하중 단순보 끝 기울기
    dl_s = Fs * Ls ** 3 / (48 * E * I)
    rows.append(dict(F_hold_N=F, orig_pin_tilt_deg=round(math.degrees(th_c), 3), orig_pin_defl_mm=round(dl_c, 4),
                     v21_pin_tilt_deg=round(math.degrees(th_s), 4), v21_pin_defl_mm=round(dl_s, 5)))
out["sear_pin"] = rows
# 구멍 틈으로 생기는 걸쇠 기울기(장력 방향과 상관없이 허용되는 놀이): 원본 걸쇠 구멍 Ø5.5(핀 +0.25 한쪽)가 허브 길이 10 mm
#   V2.1(양쪽 걸쇠): 같은 몸의 허브 두 개가 y ±29.6(사이 59.2 mm)에서 같은 축 핀에 → 놀이 기울기 = 0.5 / 59.2
out["sear_play_tilt_deg"] = dict(orig=round(math.degrees(math.atan(0.5 / 10.0)), 2), v21=round(math.degrees(math.atan(0.5 / 59.2)), 2))
# 이빨(걸림면)이 축에서 x 30 mm → 옆(y) 밀림 = 30 x 기울기
for k in ("orig", "v21"):
    tilt = out["sear_play_tilt_deg"][k] + (rows[1]["orig_pin_tilt_deg"] if k == "orig" else rows[1]["v21_pin_tilt_deg"])
    out.setdefault("sear_tooth_side_shift_mm", {})[k] = round(30.0 * math.radians(tilt), 3)
# 걸린 힘이 한쪽(y +32.6)에만 걸려 생기는 플런저 요 모멘트: 원본 F x 32.6, V2.1(양쪽) 0 (좌우 고무줄 차 ±10 % 일 때 0.1 F x 32.6)
out["plunger_yaw_moment_Nmm"] = dict(orig=round(8.3 * 32.6, 0), v21_band_mismatch_10pct=round(0.1 * 4.15 * 38.1 * 2 / 2, 0))
# 레버: 장전 끝 힘 F_l = 토크 / 접촉 반지름(53 mm), 팔 층 가운데(y 27.1)가 혼 면(33.8)에서 6.7 mm → 혼·축에 걸리는 기울이는 모멘트
for name, Tkgcm in (("orig", 13.3), ("v2", 9.7)):
    T = Tkgcm * 0.0980665 * 1000; Fl = T / 53.0
    out.setdefault("lever", {})[name] = dict(cock_torque_max_kgcm=Tkgcm, push_force_N=round(Fl, 1), tilt_moment_Nmm=round(Fl * 6.7, 0))
out["lever"]["stub_tilt_limit_deg"] = round(math.degrees(math.atan(0.2 / 7.2)), 2)   # 받침 축 틈 0.2 / (혼 면 → 받침 축 가운데 7.2 mm)
# MuJoCo 기록(플런저가 총신 틈 안에서 기우는 각: 요, 옆 밀림)
sim = {}
for f in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mc_twist", "*.jsonl"))):
    R = [json.loads(l) for l in open(f)]
    sim[os.path.basename(f)[:-6]] = dict(n=len(R), yaw_hold_deg=round(float(np.mean([r["plunger_yaw_hold_deg"] for r in R])), 3),
                                        py_hold_mm=round(float(np.mean([r["plunger_py_hold_mm"] for r in R])), 3),
                                        yaw_cock_max_deg=round(float(np.max([r["plunger_yaw_cock_max_deg"] for r in R])), 3),
                                        mount_yaw_max_deg=round(float(np.mean([r["mount_yaw_max_deg"] for r in R])), 3))
out["sim_plunger"] = sim
json.dump(out, open("twist.json", "w"), indent=1, ensure_ascii=False)
print(json.dumps(out, indent=1, ensure_ascii=False))
