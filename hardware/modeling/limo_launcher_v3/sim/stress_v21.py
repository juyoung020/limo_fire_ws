"""하중을 받는 출력 부품 전부의 응력·안전율 — 지금(원본) vs V2.1. 손계산(한 자유도 충돌 + 보·단면). FEM 교차 확인은 fem.py.

하중 기준(사용자 지시 2026-11-24): 고무줄 최대 장력 x 1.5(바꿔 끼우는 편차) + 발사 멈춤 충격.
 - 고무줄 한쪽 최대 = 시뮬 장전 끝 4.9 N (설계 고리 78 N/m, 원본 sim_full) x 1.5 = 7.35 N, 걸쇠가 잡는 힘(양쪽 합) 8.3 x 1.5 = 12.5 N.
 - 멈춤 충격 속도 = 몬테카를로 공 초속 (평균 + 2σ, 모든 요인) x √1.5 (고무줄 에너지 1.5 배). 플런저는 멈추기 직전 공과 같은 속도.
 - 레버 힘 = 고무줄 1.5 배에서 장전 토크가 서보 멈춤 토크(DS3218 6 V 어림 20.3 kg·cm)를 넘으므로 멈춤 토크로 묶임 → 반지름 48 mm 에서 41 N.
강도(출력 시편, Prusament 기술 자료): PLA 수평(XY) 51 MPa · 세로(Z, 층 사이) 약 37 MPa, PETG XY 47 · Z 30. 압축 항복 약 60 MPa(원본 durability.py).
반복(매 발) 허용 = 정적 x 0.4 (잠정 — 출력 PLA 피로 자료를 못 찾음), 층 사이 전단 강도 = 층 사이 인장과 같다고 봄(잠정). 고무판 없음(V2.1 에서 뺌)."""
import math, json, os
import numpy as np

E, NU = 3000.0, 0.36
G = E / (2 * (1 + NU))
ser = lambda *k: 1 / sum(1 / x for x in k)
S = dict(PLA=dict(xy=51.0, z=37.0), PETG=dict(xy=47.0, z=30.0))
FAT = 0.4; COMP = 60.0
KGCM = 0.0980665
HERE = os.path.dirname(os.path.abspath(__file__))

def speed_hi(fn, default):
    p = os.path.join(HERE, "mc", fn)
    if not os.path.exists(p): return default
    v = [json.loads(l)["speed"] for l in open(p) if json.loads(l).get("ok")]
    return float(np.mean(v) + 2 * np.std(v))
V_HI_CUR = speed_hi("cur.jsonl", 4.42)                 # 지금, 모든 요인
V_HI_V21 = speed_hi("v21_mount3.jsonl", 4.0)           # V2.1, 모든 요인
V_IMP_15 = V_HI_CUR * math.sqrt(1.5)
V_IMP_15_V21 = V_HI_V21 * math.sqrt(1.5)
F_BAND_15 = 4.9 * 1.5
F_HOLD_15 = 8.3 * 1.5
F_LEVER = 20.3 * KGCM * 1000 / 48.0
PL = json.load(open(os.path.join(HERE, "v21_mass.json")))
M_CUR = (12.2 + 2.32) * 1.24; M_V21 = (PL["plunger_cm3"] + PL["pin_cm3"]) * 1.24

def impact(m_g, v, wall_front, lug_len):
    h, wall = 6.0, 2.4; Ac = wall * math.sqrt(2) * h
    k = ser(2 * ser(E * Ac / 9.0, G * lug_len * h / 3.0), E * (2 * math.pi * 20.0 * wall_front) / 28.0) * 1e3
    return v * math.sqrt(m_g / 1000 * k), Ac

rows = []
def add(part, where, mode, cur, v21, allow, note=""):
    rows.append(dict(part=part, where=where, mode=mode, cur_MPa=round(cur, 2), v21_MPa=round(v21, 2), allow_MPa=allow,
                     SF_cur=round(allow / cur, 2) if cur > 0 else None, SF_v21=round(allow / v21, 2) if v21 > 0 else None, note=note))

# 1) 플런저 — 멈춤 충격(층이 축에 수직: 귀 뿌리 = 층 사이 전단, 앞판-벽 = 층 사이 인장, 귀 면 = 압축)
Fc, Ac = impact(M_CUR, V_IMP_15, 1.0, 12.0); Fv, _ = impact(M_V21, V_IMP_15_V21, 2.0, 24.5)
add("플런저", "귀 뿌리(귀-통 이음)", "층 사이 전단(반복)", Fc / 2 / (12.0 * 6.0) * 1.5, Fv / 2 / (24.5 * 6.0) * 1.2, S["PLA"]["z"] * FAT,
    f"충격 {Fc:.0f} → {Fv:.0f} N (v {V_IMP_15:.2f} → {V_IMP_15_V21:.2f} m/s), 응력집중 1.5 → 1.2(뿌리 늘림·모서리)")
a_c = Fc / (M_CUR / 1000); a_v = Fv / (M_V21 / 1000)
add("플런저", "앞판 뒤 벽", "층 사이 인장(반복)", 1.76 * 1.24e-3 * a_c / 102.0 * 2.5, (1.76 * 1.24 + 0.4) * 1e-3 * a_v / (math.pi * (20.4 ** 2 - 18.4 ** 2)) * 1.3,
    S["PLA"]["z"] * FAT, "앞판 관성 / 벽 단면(102 → 243 mm²), 응력집중 2.5 → 1.3(모따기)")
Ac_v = (24.2 - 20.8) * math.sqrt(2) * 6.0          # V2.1: 귀 앞쪽·홈 끝 벽을 |y| 24.2~24.4 까지 넓힘 → 20.4 → 28.8 mm²
add("플런저", "귀 앞면", "압축(정적)", Fc / 2 / Ac, Fv / 2 / Ac_v, COMP, "닿는 면 20.4 → 28.8 mm²(귀·홈 끝 바깥으로). 압축이라 층 갈라짐이 아니라 눌림·닳음")
# 2) 레버 — 팔 뿌리 굽힘(팔 면을 판에: 층 안), 지금은 발사 각 -25° 에서 몸통에 닿아 매 발 서보 멈춤 토크
def lever_sig(T_Nmm, W, kt): return 6 * T_Nmm * (1 - 12.5 / 40.0) / (5.0 * W ** 2) * kt
Tst = 20.3 * KGCM * 1000
def cock_T_max(fn, default):
    p = os.path.join(HERE, "mc", fn)
    if not os.path.exists(p): return default
    R = [json.loads(l) for l in open(p)]
    return max(r["cock_peak_frac"] * 18 * r["tau_s"] for r in R) * KGCM * 1000      # N·mm (시뮬 서보 18 kg·cm x 힘 비)
T_cur15 = min(1.5 * cock_T_max("cur_s2s.jsonl", 13.3 * KGCM * 1000), Tst); T_v15 = min(1.5 * cock_T_max("v21_s2s_mount3.jsonl", 9.7 * KGCM * 1000), Tst)   # 고무줄 기준(설계 고리) 장전 최대 x 1.5
add("레버", "팔 뿌리(허브 끝)", "층 안 굽힘(반복)", lever_sig(Tst, 9.0, 1.8), lever_sig(T_v15, 13.0, 1.2), S["PLA"]["xy"] * FAT,
    f"지금: 발사 각 -25° 에서 몸통에 닿아 매 발 서보 멈춤 토크(장전도 1.5 배면 {T_cur15/KGCM/1000:.1f} kg·cm). V2.1: 장전 최대 x 1.5 = {T_v15/KGCM/1000:.1f} kg·cm(롤러), 팔 폭 13·45° 받침, 몸통을 레버 길만큼 깎아 발사 때 안 닿음")
add("레버", "팔 뿌리 — 어쩌다 걸려 서보 멈춤", "층 안 굽힘(정적)", lever_sig(Tst, 9.0, 1.8), lever_sig(Tst, 13.0, 1.2), S["PLA"]["xy"], "정적 한 번(매 발 아님)")
# 레버 받침(허브 → 혼, 층 쌓임 방향 = 축): 비틀림 + 힘이 혼 면에서 6.7 mm 떨어져 생기는 굽힘 — 층 사이
J = math.pi / 2 * (12.5 ** 4 - 3.5 ** 4) * 0.7; Zb = J / 2 / 12.5
t_cur = Tst * 12.5 / J + F_LEVER * 6.7 / Zb
add("레버", "허브 받침(혼 쪽 4.2 mm)", "층 사이 전단+인장(반복)", t_cur, t_cur * 0.5, S["PLA"]["z"] * FAT,
    "V2.1 은 받침 축(Ø6.6)이 반대쪽에서 받쳐 굽힘 몫을 나눔(절반으로 어림). 손계산은 너무 낮게 나옴 — FEM: 혼 가장자리 층 사이 전단 13.0 → 1.1 MPa(fem_lever_*.json)")
# 3) 걸쇠 — 이빨 뿌리(층 안), 걸쇠 축 핀 Ø5(눕혀 출력: 층 안), 축 구멍 둘레(지압)
add("걸쇠", "이빨 뿌리", "층 안 굽힘(반복)", 6 * F_HOLD_15 * 4.0 / (4.0 * 8.0 ** 2), 6 * (F_HOLD_15 / 2) * 6.5 / (4.0 * 8.0 ** 2), S["PLA"]["xy"] * FAT,
    "V2.1: 양쪽 이빨이 반씩, 팔이 2.5 mm 내려가 팔-힘선 거리 4 → 6.5")
d5 = 5.0
add("걸쇠 축 핀", "Ø5 핀(외팔 → 양쪽 받침)", "층 안 굽힘(반복)", 32 * F_HOLD_15 * 10.2 / (math.pi * d5 ** 3), 32 * (F_HOLD_15 / 2) * 11.3 / 4 / (math.pi * d5 ** 3), S["PLA"]["xy"] * FAT,
    "원본: 바깥 벽에서 외팔 10.2 mm, V2.1: 안쪽 받침판까지 단순보 11.3 mm, 힘 절반")
add("걸쇠", "축 구멍 둘레(허브)", "지압(정적)", F_HOLD_15 / (d5 * 10.0), (F_HOLD_15 / 2) / (d5 * 10.0), COMP, "구멍 둘레 살 2.25 → 이빨 층 5.3 mm")
# 4) 플런저 핀 Ø6(눕혀 출력: 층 안) — 고무줄(|y| 38.1)·걸쇠(|y| 32.6)·레버(y 27.1) 가 플런저 받침(|y| 23.4) 밖에서
Mc = max(F_BAND_15 * (38.1 - 23.4), F_LEVER * (27.1 - 23.4)); Mv = max(abs(F_BAND_15 * (38.1 - 23.4) - F_HOLD_15 / 2 * (32.6 - 23.4)), F_LEVER * (27.1 - 23.4))
add("핀", "Ø6 핀(플런저 받침 끝)", "층 안 굽힘(반복)", 32 * Mc / (math.pi * 216), 32 * Mv / (math.pi * 216), S["PLA"]["xy"] * FAT, "레버가 밀 때(41 N, 3.7 mm) 또는 고무줄 한쪽")
# 5) 몸통 — 고무줄 걸이(Ø6 외팔 17 mm, 층 안), 홈 끝 압축(충격), 걸쇠 받침판(새)
add("몸통", "고무줄 걸이 Ø6", "층 안 굽힘(반복)", 32 * F_BAND_15 * 17 / (math.pi * 216), 32 * F_BAND_15 * 17 / (math.pi * 216), S["PLA"]["xy"] * FAT, "걸이는 그대로(좌우 대칭 ±38.1)")
add("몸통", "홈 끝(멈춤 면)", "압축(정적)", Fc / 2 / Ac, Fv / 2 / Ac_v, COMP, "몸통은 축받이를 판에: 충격 방향이 층 안. 벽 바깥 덧살로 면 넓힘")
add("몸통", "레버 받침 기둥(새)", "층 사이 인장(반복)", 0.0, 0.3 * F_LEVER * 25 / (21 * 8.2 ** 2 / 6), S["PLA"]["z"] * FAT, "받침 축이 레버 힘의 30 % 를 받는다고 어림, 높이 25")
# 6) 받침 — 볼(4 mm, 세워 출력: 볼 굽힘 = 층 사이), 지붕 판. 몸통 반동 어림: 플런저 운동량 / 2 ms
Fm_c = M_CUR / 1000 * V_IMP_15 / 0.002; Fm_v = M_V21 / 1000 * V_IMP_15_V21 / 0.002
add("받침", "볼 밑동(지붕 위)", "층 사이 인장(반복)", Fm_c * 62 / 2 / (4 * 50 ** 2 / 6), Fm_v * 62 / 2 / (4 * 50 ** 2 / 6), S["PLA"]["z"] * FAT,
    f"반동 {Fm_c:.0f}/{Fm_v:.0f} N 이 축 높이 62 mm 에서, 볼 2 장. 원래 받침대는 각도 서보가 축을 잡던 구조라 같은 식으로 비교")
# 7) 롤러(벽 2 mm) — 레버 면과 선접촉(헤르츠)
Es = E / (2 * (1 - NU ** 2))
add("롤러", "레버 롤러 접촉", "압축(정적)", math.sqrt(F_LEVER / 4.4 * Es / (math.pi * 3.0)), math.sqrt(F_LEVER / 4.4 * Es / (math.pi * 5.25)), COMP, "지금은 핀(r 3)이 직접 닿음")

rows.sort(key=lambda r: min(x for x in (r["SF_cur"], r["SF_v21"]) if x is not None))
out = dict(load=dict(V_IMP_cur=round(V_IMP_15, 2), V_IMP_v21=round(V_IMP_15_V21, 2), F_band_side_N=F_BAND_15, F_hold_N=F_HOLD_15, F_lever_N=round(F_LEVER, 1),
                     mass_cur_g=round(M_CUR, 1), mass_v21_g=round(M_V21, 1), F_impact_cur_N=round(Fc), F_impact_v21_N=round(Fv)), rows=rows)
json.dump(out, open(os.path.join(HERE, "stress.json"), "w"), ensure_ascii=False, indent=1)
if __name__ == "__main__":
    print(json.dumps(out["load"], ensure_ascii=False))
    print("| 부품 | 자리 | 방식 | 지금 MPa · 안전율 | V2.1 MPa · 안전율 | 허용 | 메모 |")
    for r in sorted(rows, key=lambda r: r["SF_cur"] if r["SF_cur"] else 99):
        print(f"| {r['part']} | {r['where']} | {r['mode']} | {r['cur_MPa']} · {r['SF_cur']} | {r['v21_MPa']} · {r['SF_v21']} | {r['allow_MPa']} | {r['note']} |")
