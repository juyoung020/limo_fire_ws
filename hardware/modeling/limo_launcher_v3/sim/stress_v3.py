"""V3 강도 — 하중 정하기(loads) + 손계산·FEM 을 모아 안전율·피로 수명 표(table). 잣대는 V2.1(stress_v21.py = 7e3882e 의 stress.py)과 같다.

하중 기준(V2.1 과 같음): 고무줄 최대 장력 x 1.5 + 발사 멈춤. 멈춤 속도 = 몬테카를로 썰매 속도(평균 + 2σ, 모든 요인) x √1.5.
강도(출력 PLA, Prusament 기술 자료): 층 안 51 MPa · 층 사이 37 MPa, 압축 60.
  (1) 안전율: 반복(매 발) 허용 = 강도 x 0.4 → 층 안 20.4 · 층 사이 14.8 MPa — V2.1 표와 같은 잣대.
  (2) 피로 수명(이번에 더함): 출력 PLA 설계 곡선(Ezeh·Susmel, Int. J. Fatigue 2019 — 기울기 k 5.5, 2x10⁶ 회 한계 = 강도의 10 %, 살아남을 확률 90 % 이상, 최대 응력 기준)
      N = 2x10⁶ x (0.10 x 강도 / σ)^5.5.  평소 하중(1.5 배 하기 전)의 응력으로 센다. 강도 x 0.4 는 이 곡선에서 약 1000 발에 해당한다.
사용: python stress_v3.py loads   (loads_v3.json — fem_v3.py·bumper_fem2d.py 가 읽음)
      python stress_v3.py table   (stress_v3.json + 표 출력; fem_v3_*.json·bumper_fem2d.json 을 읽음)"""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(HERE, "..", "cad", "v3_params.json"), encoding="utf-8"))
M = json.load(open(os.path.join(HERE, "v3_mass.json")))
E = 3000.0; XY, ZZ, COMP, FAT = 51.0, 37.0, 60.0, 0.4
A_XY, A_Z = XY * FAT, ZZ * FAT
KGCM = 0.0980665; K_LOOP = 78.0
T_SERVO = 18.0 * KGCM * 1000          # 시뮬 서보 모델의 토크(18 kg·cm) — cock_peak_frac 의 기준
T_STALL = 20.3 * KGCM * 1000          # DS3218 6 V 어림(N·mm) — V2.1 과 같은 값
def life(sig, uts):
    """출력 PLA 설계 곡선(살아남을 확률 90 %): 발 수. 2x10⁶ 넘으면 그 값으로 자른다."""
    if not sig or sig <= 0.10 * uts: return 2e6
    return 2e6 * (0.10 * uts / sig) ** 5.5
def jl(name):
    p = os.path.join(HERE, name); return json.load(open(p)) if os.path.exists(p) else None
def mc(fn):
    p = os.path.join(HERE, "mc", fn)
    if not os.path.exists(p): return None
    R = [json.loads(l) for l in open(p)]; ok = [r for r in R if r.get("ok")]
    v = np.array([r["speed"] for r in ok]); vs = np.array([r.get("sled_vmax", r["speed"]) for r in ok])
    return dict(n=len(R), v_mean=float(v.mean()), v_sd=float(v.std()), vs_mean=float(vs.mean()), vs_hi=float(vs.mean() + 2 * vs.std()),
                cock_max=float(max(r["cock_peak_frac"] for r in R)), cock_mean=float(np.mean([r["cock_peak_frac"] for r in R])),
                trip_max=float(max(r["trip_finger_N"] for r in ok)), trip_mean=float(np.mean([r["trip_finger_N"] for r in ok])),
                bump_max=float(max(r.get("bump_max_mm", 0) for r in ok)), hard_max=float(max(r.get("hard_peak_N", 0) for r in ok)))

def loads():
    a = mc("final_v3_all.jsonl"); s = mc("final_v3.jsonl") or a
    m_s = M["sled"]["mass"]; v_imp = a["vs_hi"] * math.sqrt(1.5)
    fb = jl("bumper_fem2d.json"); k_side = fb["k_N_per_mm"]                # N/mm (한쪽)
    U = 0.5 * m_s * v_imp ** 2 * 1000.0                                  # N·mm (공이 떠난 뒤 썰매 운동 에너지)
    x = math.sqrt(U / k_side); F_side = k_side * x                       # 양쪽: U = k x²
    U_n = 0.5 * m_s * s["vs_mean"] ** 2 * 1000.0; x_n = math.sqrt(U_n / k_side)
    dyn = (fb.get("dynamic") or {})
    wf = lambda c: max(dyn.get(c, {}).get("wing_F_first_impact_N", 0.0), dyn.get(c, {}).get("wing_F_later_max_N", 0.0))
    F_side_d = max(F_side, wf("design"))                                 # 날개가 받는 힘: 받이에 처음 부딪히는 봉우리(받이·줄기 질량)와 그 뒤 용수철 힘 중 큰 쪽
    F_side_n = max(k_side * x_n, wf("normal"))
    U_dry = 1.5 * K_LOOP * ((P["DRAW"] - P["BAND_SLACK"]) / 1000) ** 2 * 1000.0   # 공 없이 쏨(고무줄 1.5 배 에너지가 모두 썰매로): N·mm
    x_dry = math.sqrt(U_dry / k_side)
    F_hold = 2 * K_LOOP * (P["DRAW"] - P["BAND_SLACK"]) / 1000 * 1.5     # 걸린 힘(양쪽 합) x 1.5
    cx, cz = -P["DRAW"] + P["BAR_X"][1] - 1.0, P["BRIDGE_Z"][1] - 1.0
    ux, uz = cx - P["SEAR_PIV"][0], cz - P["SEAR_PIV"][1]; Lu = math.hypot(ux, uz); ux, uz = ux / Lu, uz / Lu
    F_band_max = K_LOOP * (P["BACK_MAX"] + 2.2 - P["BAND_SLACK"]) / 1000 * 1.5     # 장전 끝(+2°) 한쪽 x 1.5
    T_cock15 = a["cock_max"] * T_SERVO * 1.5                             # 시뮬 장전 최대 토크 x 1.5 (N·mm)
    T_lever = min(T_cock15, T_STALL)
    k_hard = 1 / (1 / (2 * E * 2.7 * 5.0 / 3.0) + 1 / 4000.0)           # N/mm: 맞닿는 면 2 곳(2.7 x 5, 깊이 3) + 가로대 휨(어림 4000)
    F_hard = v_imp * math.sqrt(k_hard * 1000 * m_s)
    L = dict(meta=dict(v_ball_mean=s["v_mean"], v_sled_mean=s["vs_mean"], v_sled_hi_all=a["vs_hi"], v_imp=v_imp, m_sled_g=m_s * 1000, k_bumper_side_N_per_mm=k_side,
                       U_sled_design_mJ=U, bumper_x_design_mm=x, U_sled_normal_mJ=U_n, bumper_x_normal_mm=x_n, U_dry_mJ=U_dry, bumper_x_dry_mm=x_dry,
                       bumper_travel_mm=P["BUMP_TRAVEL"], cock_max=a["cock_max"], cock_mean=s["cock_mean"], T_cock15_Nmm=T_cock15, T_stall_Nmm=T_STALL,
                       F_band_max_15_N=F_band_max, trip_max_N=a["trip_max"], trip_mean_N=s["trip_mean"], sim_bump_max_mm=a["bump_max"], sim_hard_stop_max_N=a["hard_max"]),
             normal_over_design=dict(band=1 / 1.5, bumper=F_side_n / F_side_d, lever=s["cock_mean"] * T_SERVO / T_lever, trip=s["trip_mean"] / max(3.0, a["trip_max"] * 1.5)),
             sled_bumper=dict(F_total_N=2 * F_side_d, x_mm=x, F_static_side_N=F_side, F_normal_side_N=F_side_n, F_static_normal_side_N=k_side * x_n,
                              note="F_total = 날개가 받는 힘(양쪽 합, 설계): 첫 충격 봉우리 포함. F_static = 완충 용수철 힘(눌림 x 강성)"), sled_hardstop=dict(F_total_N=F_hard, k_N_per_mm=k_hard, note="완충이 없거나 부러졌을 때의 어림"),
             sled_latch=dict(F_x_N=F_hold, F_z_N=F_hold * uz / ux), sled_push=dict(F_band_each_N=F_hold / 2, sled_inertia_frac=m_s / (m_s + 0.0027)),
             lever=dict(F_N=T_lever / 57.5, T_Nmm=T_lever, r_mm=57.5), sear_hook=dict(F_N=F_hold / ux), sear_trip=dict(F_N=max(3.0, a["trip_max"] * 1.5)))
    json.dump(L, open(os.path.join(HERE, "loads_v3.json"), "w"), ensure_ascii=False, indent=1)
    print(json.dumps(L, ensure_ascii=False, indent=1))

def table():
    L = jl("loads_v3.json"); rows = []; R = L["normal_over_design"]
    LK = dict(sled_bumper="F_total_N", sled_hardstop="F_total_N", sled_latch="F_x_N", sled_push="F_band_each_N", lever="F_N", sear_hook="F_N", sear_trip="F_N")
    def fem(case, key="inlayer_tension"):
        """FEM 결과(선형)를 지금 하중으로 비례 환산 — FEM 을 돌린 뒤 하중만 조금 바뀐 경우(몬테카를로를 다시 돌림)에도 표가 맞게."""
        r = jl(f"fem_v3_{case}.json")
        if r is None: return None
        k = LK[case]; return r[key]["p995_away"] * (L[case][k] / r[k] if r.get(k) else 1.0)
    def add(part, where, mode, sig, allow, src, note="", nf=None, uts=None):
        """sig = 설계 하중(1.5 배) 응력. nf = 평소/설계 하중 비(반복 하중만) → 평소 응력·피로 수명."""
        row = dict(part=part, where=where, mode=mode, stress_MPa=None if sig is None else round(sig, 2), allow_MPa=allow,
                   SF=None if not sig else round(allow / sig, 2), src=src, note=note)
        if nf is not None and sig:
            sn = sig * nf; row.update(normal_MPa=round(sn, 2), life_shots=int(min(life(sn, uts), 2e6)), life_shots_at_design=int(min(life(sig, uts), 2e6)))
        rows.append(row)
    # ---- 썰매(망치) ----
    Fb = L["sled_bumper"]["F_total_N"] / 2
    add("썰매", "멈춤(완충에 받침) — 날개·가로대", "층 안(반복)", fem("sled_bumper"), A_XY, "FEM", f"완충 한쪽 {Fb:.1f} N (눌림 {L['sled_bumper']['x_mm']:.1f} mm)", R["bumper"], XY)
    add("썰매", "멈춤 — 층 사이 인장", "층 사이 인장(반복)", fem("sled_bumper", "interlayer_tension"), A_Z, "FEM", "", R["bumper"], ZZ)
    add("썰매", "멈춤 — 층 사이 전단", "층 사이 전단(반복)", fem("sled_bumper", "interlayer_shear"), A_Z, "FEM", "", R["bumper"], ZZ)
    arm = (P["BUMP_Y"][0] + P["BUMP_Y"][1]) / 2 - P["RUN_Y"][1]; Z = 5.0 * 5.0 ** 2 / 6
    dg = 5.0 + 5.0 * (38.0 - 31.5) / (38.0 - P["RUN_Y"][1]); Zg = 5.0 * dg ** 2 / 6                       # 닿는 띠 안쪽 끝(|y| 31.5)에서 덧살 포함 깊이
    add("썰매", "멈춤 — 가로대(닿는 띠 안쪽 끝 단면, 손계산)", "층 안 굽힘(반복)", Fb * 2.0 / Zg + 0 * arm, A_XY, "손", f"띠 가운데까지 팔 2 mm, 깊이 {dg:.1f}(덧살 포함) x 5 — 날 쪽 뿌리는 깊이 10 이라 더 낮다. FEM 이 기준", R["bumper"], XY)
    add("썰매", "발사 가속 — 고무줄 기둥·목·날개", "층 안(반복)", fem("sled_push"), A_XY, "FEM", f"고무줄 한쪽 {L['sled_push']['F_band_each_N']:.2f} N", R["band"], XY)
    add("썰매", "발사 가속 — 층 사이 인장", "층 사이 인장(반복)", fem("sled_push", "interlayer_tension"), A_Z, "FEM", "", R["band"], ZZ)
    add("썰매", "걸린 채 버팀 — 걸쇠 다리", "층 안(반복)", fem("sled_latch"), A_XY, "FEM", f"걸린 힘 {L['sled_latch']['F_x_N']:.1f} N", R["band"], XY)
    add("썰매", "걸린 채 버팀 — 층 사이 인장", "층 사이 인장(반복)", fem("sled_latch", "interlayer_tension"), A_Z, "FEM", "", R["band"], ZZ)
    r = jl("fem_v3_sled_hardstop.json")
    if r:
        add("썰매", "완충 없이 홈 앞끝에 부딪힘(비정상, 어림)", "층 안(1 회)", fem("sled_hardstop"), XY, "FEM", f"충격 {L['sled_hardstop']['F_total_N']:.0f} N — 정적 강도 대비. 완충이 있으면 일어나지 않는다(눌림 한계 {P['BUMP_TRAVEL']:.0f} mm, 공 없이 쏴도 {L['meta']['bumper_x_dry_mm']:.1f} mm)")
    # ---- 레버 ----
    add("레버", "갈래(장전 최대 토크 x 1.5, 서보 멈춤 토크로 묶임)", "층 안(반복)", fem("lever"), A_XY, "FEM", f"미는 힘 {L['lever']['F_N']:.1f} N @ r 57.5", R["lever"], XY)
    add("레버", "갈래 — 층 사이 전단(혼 나사 둘레)", "층 사이 전단(반복)", fem("lever", "interlayer_shear"), A_Z, "FEM", "", R["lever"], ZZ)
    T = L["lever"]["T_Nmm"]
    add("레버", "갈래 얇은 곳 시작(r 46, 3.2 x 11.2) 손계산", "층 안 굽힘(반복)", (T / 57.5) * (57.5 - 46) / (3.2 * 11.2 ** 2 / 6), A_XY, "손", "", R["lever"], XY)
    add("레버", "갈래 뿌리(r 12.5, 7.2 x 14.7) 손계산", "층 안 굽힘(반복)", (T / 57.5) * (57.5 - 12.5) / (7.2 * 14.7 ** 2 / 6), A_XY, "손", "", R["lever"], XY)
    add("레버", "못 Ø6 뿌리(걸쇠 꼬리 누름)", "층 사이 굽힘(반복)", 32 * L["sear_trip"]["F_N"] * 9.0 / (math.pi * 6.0 ** 3), A_Z, "손", "못은 세워 출력 → 층 사이. 뿌리는 원뿔로 Ø10", R["trip"], ZZ)
    # ---- 걸쇠 ----
    add("걸쇠", "갈고리·팔(걸린 힘)", "층 안(반복)", fem("sear_hook"), A_XY, "FEM", f"{L['sear_hook']['F_N']:.1f} N", R["band"], XY)
    add("걸쇠", "꼬리(발사 때 못이 누름)", "층 안(반복)", fem("sear_trip"), A_XY, "FEM", f"{L['sear_trip']['F_N']:.1f} N", R["trip"], XY)
    Fh = L["sear_hook"]["F_N"]
    add("걸쇠 축 핀 Ø5", "양쪽 안쪽 받침 사이(틈 0.3) 전단", "층 안 전단(반복)", Fh / 2 / (math.pi * 2.5 ** 2 - 0.5 * 4.0) * 4 / 3, A_XY / math.sqrt(3), "손", "받침이 걸쇠 양옆 0.3 mm 에 붙어 굽힘이 거의 없다. 갈라진 끝(y 17~)은 힘 받는 곳(|y| < 14) 밖", R["band"], XY / math.sqrt(3))
    add("걸쇠 축 핀 Ø5", "딸깍 끝 다리(끼울 때 0.45 mm 오므림)", "층 안 굽힘(조립 1 회)", 1.5 * 1.9 * 0.45 / (12.9 ** 2) * E, XY, "손", "다리 길이 12.9·두께 1.9 — 변형률 0.8 %")
    add("걸쇠", "축 구멍 눌림", "압축(정적)", Fh / (5.5 * 6.0), COMP, "손")
    Lf, t, b = 45.0, 1.35, 6.0; kleaf = E * b * t ** 3 / (4 * Lf ** 3)
    d0 = 1.5; dtrip = d0 + math.radians(8.0) * 27.0
    add("걸쇠", "판 용수철 — 쉴 때(늘 걸려 있는 값)", "층 안 굽힘(지속)", 6 * kleaf * d0 * Lf / (b * t ** 2), 10.0, "손", "PLA 는 오래 눌려 있으면 풀린다(크리프) — 10 MPa 아래로 둠")
    add("걸쇠", "판 용수철 — 발사 때", "층 안 굽힘(반복)", 6 * kleaf * dtrip * Lf / (b * t ** 2), A_XY, "손", "", 1.0, XY)
    # ---- 완충 ----
    fb = jl("bumper_fem2d.json")
    if fb:
        s1 = fb["sigma_per_N_MPa"]["p995"]; dyn = fb.get("dynamic") or {}
        df = dyn.get("design", {}).get("dyn_factor", 1.0); Fr_d = L["sled_bumper"]["F_static_side_N"] * df; Fr_n = L["sled_bumper"]["F_static_normal_side_N"] * df     # 꽂이·주머니가 받는 힘(용수철 힘 x 동적 배율)
        sd = max(s1 * L["sled_bumper"]["F_static_side_N"], dyn.get("design", {}).get("dyn_sigma_max_MPa", 0)); sn = max(s1 * L["sled_bumper"]["F_static_normal_side_N"], dyn.get("normal", {}).get("dyn_sigma_max_MPa", 0))
        add("완충", f"굽이 다리·이음(설계: 눌림 {L['sled_bumper']['x_mm']:.1f} mm)", "층 안 굽힘(반복)", sd, A_XY, "2D FEM(시간 풀이 최대)",
            f"강성 {fb['k_N_per_mm']:.2f} N/mm(한쪽), 정적 {s1 * L['sled_bumper']['F_static_side_N']:.1f} MPa x 동적 배율 {dyn.get('design', {}).get('dyn_factor', 1):.2f}", sn / sd, XY)
        xd = L["meta"]["bumper_x_dry_mm"]
        add("완충", f"공 없이 쏨(고무줄 1.5 배, 눌림 {xd:.1f} mm)", "층 안 굽힘(1 회)", s1 * fb["k_N_per_mm"] * xd * dyn.get("design", {}).get("dyn_factor", 1.0), XY, "2D FEM", "정적 강도 대비")
        add("완충", "꽂이(주머니 입구, 5.2 x 10)", "층 안 굽힘(반복)", 6 * Fr_d * (22.0 + 8.0) / (10.0 * 5.2 ** 2), A_XY, "손", f"힘선(z -8)에서 주머니 입구(z 22)까지 30 mm, 힘 {Fr_d:.1f} N", Fr_n / Fr_d, XY)
    # ---- 몸통 ----
    add("몸통", "고무줄 걸이 Ø6(뿌리)", "층 안 굽힘(반복)", 32 * L["meta"]["F_band_max_15_N"] * 3.5 / (math.pi * 6.0 ** 3), A_XY, "손", f"장전 끝 한쪽 {L['meta']['F_band_max_15_N']:.2f} N, 팔 3.5", R["band"], XY)
    Frb = L["sled_bumper"]["F_static_side_N"] * ((fb or {}).get("dynamic", {}).get("design", {}).get("dyn_factor", 1.0))
    add("몸통", "완충 주머니 벽(꽂이 밑이 미는 앞벽 4.5 mm)", "층 안 전단(반복)", Frb * (22.0 + 8.0) / 14.0 / (10.4 * 4.5), A_XY / math.sqrt(3), "손", "꽂이 짝힘 = 힘 x 30 / 14", L["sled_bumper"]["F_static_normal_side_N"] / L["sled_bumper"]["F_static_side_N"], XY / math.sqrt(3))
    add("몸통", "걸쇠 축 받침(레버가 장전 쪽으로 넘쳐 닿을 때, 서보 멈춤)", "층 안 전단(1 회)", (T_STALL / 54.5) / (math.pi * 4.6 ** 2 * 0.6), XY / math.sqrt(3), "손")
    add("몸통", "레버 멈춤 턱(서보 멈춤)", "층 안 전단(1 회)", (T_STALL / 51.0) / (8.0 * 6.0), XY / math.sqrt(3), "손")
    out = dict(loads=L, rows=rows, allow=dict(inlayer=A_XY, interlayer=A_Z, static_inlayer=XY, static_interlayer=ZZ),
               fatigue=dict(curve="N = 2e6 x (0.10 x UTS / σ)^5.5 (Ezeh·Susmel 2019, PS ≥ 90 %)", allow_at_5000_shots_MPa=dict(inlayer=round(0.10 * XY * (2e6 / 5000) ** (1 / 5.5), 1), interlayer=round(0.10 * ZZ * (2e6 / 5000) ** (1 / 5.5), 1))))
    json.dump(out, open(os.path.join(HERE, "stress_v3.json"), "w"), ensure_ascii=False, indent=1)
    for r in rows:
        lf = f'평소 {r["normal_MPa"]:5.2f} MPa → {r["life_shots"]:>8,d} 발' if "life_shots" in r else ""
        print(f'{r["part"]:6s} | {r["where"]:40s} | {r["mode"]:16s} | {str(r["stress_MPa"]):>6s} / {r["allow_MPa"]:<5.1f} | SF {str(r["SF"]):>6s} | {lf} | {r["src"]} | {r["note"]}')

if __name__ == "__main__":
    (loads if sys.argv[1] == "loads" else table)()
