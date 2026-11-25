"""완충(PLA 굽이 용수철) — 2 차원 평면응력 FEM(정사각 4 절점 요소, 칸 0.2 mm). 옆모습(x-z)을 그대로 민 부품이라 2 차원으로 푼다.
복셀 3 차원 FEM 은 이렇게 가늘고 무른 모양에서 수렴이 매우 느려(40 분에도 안 끝남) 2 차원 직접 풀이(희소 LU)로 바꿨다.
  static  : 받이에 +x 힘 1 N → 강성(N/mm)·응력/N·움직이는 몫 질량(유효 질량)
  dynamic : 썰매 반쪽(질량 m/2)이 속도 v 로 받이에 부딪힐 때의 시간 풀이(Newmark 평균 가속도, 감쇠 없음). 썰매는 '덩어리 질량 + 날개 용수철(날개가 휘는 강성)'로 받이에 닿고,
            떨어지면 힘 0(한쪽 접촉) → 가장 큰 응력·눌림, 정적 값과의 비(동적 배율), 날개가 받는 힘(첫 충격 봉우리·그 뒤)
  받이·줄기는 폭 가운데 4 mm 만 남긴 곳이라 그 요소들의 두께를 4/10 으로 준다.
잣대는 다른 부품 FEM 과 같다: 고정 경계(꽂이) 2 mm 밖 요소의 최대 주응력 99.5 백분위. 재료 E 3000 MPa, ν 0.36, 밀도 1.24 g/cm³, 두께 = 완충 폭.
사용: python bumper_fem2d.py [칸 mm]   → bumper_fem2d.json (+ bumper_fem2d.npz: 그림용)"""
import os, sys, json, math
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl
import shapely
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import build_v3 as B
E, NU, RHO = 3000.0, 0.36, 1.24e-9            # N/mm², -, t/mm³

def model(h):
    prof, info = B.bumper_profile(); P = B.P; b = P["BUMP_Y"][1] - P["BUMP_Y"][0]
    x0, z0, x1, z1 = prof.bounds
    xs = np.arange(x0 + h / 2, x1, h); zs = np.arange(z0 + h / 2, z1, h)
    XX, ZZ = np.meshgrid(xs, zs, indexing="ij")
    ins = shapely.contains_xy(prof, XX.ravel(), ZZ.ravel()).reshape(XX.shape)
    ij = np.argwhere(ins); nz = len(zs) + 1
    nid = lambda i, j: i * nz + j
    corners = np.stack([nid(ij[:, 0], ij[:, 1]), nid(ij[:, 0] + 1, ij[:, 1]), nid(ij[:, 0] + 1, ij[:, 1] + 1), nid(ij[:, 0], ij[:, 1] + 1)], 1)
    used, inv = np.unique(corners, return_inverse=True); inv = inv.reshape(corners.shape)
    X = np.stack([x0 + (used // nz) * h, z0 + (used % nz) * h], 1)           # 절점 좌표
    Xc = np.stack([x0 + (ij[:, 0] + 0.5) * h, z0 + (ij[:, 1] + 0.5) * h], 1)
    # 요소 강성(평면응력, 2x2 가우스)
    C = E / (1 - NU ** 2) * np.array([[1, NU, 0], [NU, 1, 0], [0, 0, (1 - NU) / 2]])
    def Bm(xi, et):
        dN = np.array([[-(1 - et), (1 - et), et, -et], [-(1 - xi), -xi, xi, (1 - xi)]]) / h
        Bq = np.zeros((3, 8)); Bq[0, 0::2] = dN[0]; Bq[1, 1::2] = dN[1]; Bq[2, 0::2] = dN[1]; Bq[2, 1::2] = dN[0]; return Bq
    g = (0.5 - 0.5 / math.sqrt(3), 0.5 + 0.5 / math.sqrt(3)); Ke = np.zeros((8, 8))
    for a in g:
        for c in g: Ke += Bm(a, c).T @ C @ Bm(a, c) * h * h / 4 * b
    edof = np.stack([2 * inv, 2 * inv + 1], 2).reshape(len(ij), 8)
    Bp = B.BUMP; xcut = Bp["legs_x"][0] - Bp["t_min"] / 2 - 0.2
    ts = np.where((Xc[:, 0] < xcut) & (Xc[:, 1] > Bp["pad_z"][0] - 0.5) & (Xc[:, 1] < Bp["pad_z"][1] + 0.5), Bp["pad_w"] / b, 1.0)   # 받이·줄기: 폭 4 / 10
    K = sp.csr_matrix((np.tile(Ke.ravel(), len(ij)) * np.repeat(ts, 64), (np.repeat(edof, 8, 1).ravel(), np.tile(edof, (1, 8)).ravel())), shape=(2 * len(used), 2 * len(used)))
    mnode = np.zeros(len(used)); np.add.at(mnode, inv.ravel(), np.repeat(RHO * h * h * b / 4 * ts, 4))
    return dict(prof=prof, info=info, b=b, h=h, X=X, Xc=Xc, K=K, edof=edof, B0=Bm(0.5, 0.5), C=C, mnode=mnode)

def run(h=0.2):
    M = model(h); X, Xc, K, edof, info = M["X"], M["Xc"], M["K"], M["edof"], M["info"]
    Bp = B.BUMP; zc = info["zc"]; tx0, tx1 = info["tongue_x"]; n = len(X)
    fixn = np.where((X[:, 0] > tx0 - 0.01) & (X[:, 1] < Bp["pocket_top"] + 1e-6))[0]                    # 꽂이: 주머니 안은 고정
    padn = np.where((X[:, 0] < Bp["pad_x"][0] + 0.45) & (np.abs(X[:, 1] - zc) < 1.5))[0]                 # 받이 면 가운데(볼록 면이 닿는 띠)
    fixd = np.concatenate([2 * fixn, 2 * fixn + 1]); free = np.setdiff1d(np.arange(2 * n), fixd)
    Kff = K[free][:, free].tocsc(); lu = spl.splu(Kff)
    f = np.zeros(2 * n); f[2 * padn] = 1.0 / len(padn)
    u = np.zeros(2 * n); u[free] = lu.solve(f[free])
    def stress(uu):
        sg = (M["C"] @ (M["B0"] @ uu[edof].T)).T; sx, sz, t = sg.T
        return 0.5 * (sx + sz) + np.sqrt((0.5 * (sx - sz)) ** 2 + t ** 2), 0.5 * (sx + sz) - np.sqrt((0.5 * (sx - sz)) ** 2 + t ** 2)
    from scipy.spatial import cKDTree
    far = cKDTree(X[fixn]).query(Xc)[0] > 2.0
    # 받이·줄기(누르는 곳 바로 옆)는 눌림 응력이라 뺌: 용수철(다리·이음)만
    spring = far & (Xc[:, 0] > Bp["legs_x"][0] - max(Bp["t_legs"]))
    s1, s2 = stress(u); st = np.maximum(s1, 0)
    disp = float(u[2 * padn].mean()); k = 1.0 / disp
    p995 = float(np.percentile(st[spring], 99.5)); smax = float(st[spring].max()); at = Xc[spring][int(np.argmax(st[spring]))].round(1).tolist()
    ux = u[0::2]; meff = float((M["mnode"] * (ux / disp) ** 2).sum() + (M["mnode"] * (u[1::2] / disp) ** 2).sum())
    # 구역별(다리 끝 / 이음 / 다리 가운데)
    zt = Bp["z"][1] - Bp["t_link"]; zb = Bp["z"][0] + Bp["t_link"]
    reg = dict(links=spring & ((Xc[:, 1] > zt) | (Xc[:, 1] < zb)), leg_ends=spring & (((Xc[:, 1] <= zt) & (Xc[:, 1] > zt - 8)) | ((Xc[:, 1] >= zb) & (Xc[:, 1] < zb + 8))),
               leg_mid=spring & (np.abs(Xc[:, 1] - zc) < 12))
    out = dict(voxel_mm=h, n_elem=int(len(Xc)), width_b=M["b"], k_N_per_mm=k, disp_per_N_mm=disp, sigma_per_N_MPa=dict(p995=p995, max=smax, at_xz=at),
               by_region_p995_per_N={kk: float(np.percentile(st[v], 99.5)) for kk, v in reg.items()}, mass_g=float(M["mnode"].sum() * 1e6), eff_mass_g=meff * 1e6)
    # 손계산 대조: 다리 끝 굽힘 6·F·H/(b·t²)
    out["hand_leg_end_per_N"] = 6 * info["H"] / (M["b"] * min(Bp["t_legs"]) ** 2)
    # 다리끼리 닿는 눌림: 힘 1 N 일 때 다리 사이가 좁아지는 양에서
    def ux_at(x, z): i = int(np.argmin((X[:, 0] - x) ** 2 + (X[:, 1] - z) ** 2)); return float(u[2 * i])
    x0, x1, x2 = Bp["legs_x"]; z1 = Bp["z"][1]; ta, tb = Bp["t_legs"][1] / 2, Bp["t_legs"][2] / 2
    close_top = ux_at(x1 + ta, z1 - 1) - ux_at(x2 - tb, z1 - 1); gap_top = (x2 - tb) - (x1 + ta)
    close_pad = ux_at(x0, zc) - ux_at(x1, zc); gap_pad = (x1 - x0) - Bp["t_min"]
    F_touch = min(gap_top / close_top, gap_pad / close_pad)
    out["self_contact"] = dict(gap_top_mm=gap_top, close_top_per_N=close_top, gap_pad_mm=gap_pad, close_pad_per_N=close_pad, F_touch_N=F_touch, x_touch_mm=F_touch * disp)
    # ---- 동적: 썰매 반쪽(덩어리) — 날개 용수철 — 받이. 한쪽 접촉 ----
    L = json.load(open(os.path.join(HERE, "loads_v3.json"))) if os.path.exists(os.path.join(HERE, "loads_v3.json")) else None
    cases = {}
    if L:
        ms = L["meta"]["m_sled_g"] * 1e-6 / 2                                # t (한쪽)
        # 날개 강성: 날 바깥 끝(|y| 23.9)에서 받이 가운데까지 외팔(5 x 5), 굽힘 + 전단
        Pp = B.P; arm = (Pp["BUMP_Y"][0] + Pp["BUMP_Y"][1]) / 2 - Pp["RUN_Y"][1]; Iw = 5.0 * 5.0 ** 3 / 12; G = E / (2 * (1 + NU))
        kw = 1.0 / (arm ** 3 / (3 * E * Iw) + 1.2 * arm / (G * 25.0))
        nf = len(free); idx = {d: i for i, d in enumerate(free)}; pidx = np.array([idx[2 * p] for p in padn]); npd = len(pidx)
        K0 = sp.bmat([[Kff, None], [None, sp.csc_matrix((1, 1))]], format="lil")
        K1 = K0.copy(); K1[nf, nf] = kw
        for i in pidx: K1[nf, i] = -kw / npd; K1[i, nf] = -kw / npd
        blk = sp.lil_matrix((nf + 1, nf + 1)); blk[np.ix_(pidx, pidx)] = kw / npd ** 2; K1 = (K1 + blk).tocsc(); K0 = K0.tocsc()
        mv = np.r_[np.repeat(M["mnode"], 2)[free], ms]; Mf = sp.diags(mv); dt = 2e-6
        lu1 = spl.splu((K1 + Mf * (4 / dt ** 2)).tocsc()); lu0 = spl.splu((K0 + Mf * (4 / dt ** 2)).tocsc())
        for name, v in (("normal", L["meta"]["v_sled_mean"]), ("design", L["meta"]["v_imp"])):
            v *= 1000.0                                                      # mm/s
            uu = np.zeros(nf + 1); vv = np.zeros(nf + 1); vv[nf] = v; aa = np.zeros(nf + 1)
            smax_t = 0.0; s_at = None; s_t = 0.0; xmax = 0.0; Fspike = 0.0; Flate = 0.0; t = 0.0; touching = True; t_sep = None; nstep = int(0.012 / dt)
            for it in range(nstep):
                Kc, lu = (K1, lu1) if touching else (K0, lu0)
                rhs = Mf @ (uu * (4 / dt ** 2) + vv * (4 / dt) + aa)
                un = lu.solve(rhs); an = (un - uu) * (4 / dt ** 2) - vv * (4 / dt) - aa; vn = vv + (aa + an) * dt / 2
                uu, vv, aa = un, vn, an; t += dt
                pen = uu[nf] - uu[pidx].mean(); Fc = kw * pen if touching else 0.0
                if touching and pen < 0: touching = False; aa = -(K0 @ uu) / mv
                elif (not touching) and pen > 0: touching = True; aa = -(K1 @ uu) / mv
                if t < 3e-4: Fspike = max(Fspike, Fc)
                else: Flate = max(Flate, Fc)
                if it % 25 == 0:
                    full = np.zeros(2 * n); full[free] = uu[:nf]; s1_, _ = stress(full); sv = np.maximum(s1_[spring], 0)
                    sp_ = float(np.percentile(sv, 99.5)); xp = float(uu[pidx].mean()); xmax = max(xmax, xp)
                    if sp_ > smax_t: smax_t = sp_; s_t = t; s_at = Xc[spring][int(np.argmax(sv))].round(1).tolist()
                if vv[nf] < 0 and not touching and t > 1e-3: t_sep = t; break
            Uin = 0.5 * ms * v ** 2; xs_ = math.sqrt(2 * Uin / k); Fs = k * xs_
            cases[name] = dict(v_m_s=v / 1000, U_mJ=Uin, static_x_mm=xs_, static_F_N=Fs, static_sigma_MPa=p995 * Fs, dyn_x_max_mm=xmax, dyn_sigma_max_MPa=smax_t, dyn_sigma_at_xz=s_at, dyn_sigma_t_ms=s_t * 1000,
                               dyn_factor=smax_t / (p995 * Fs), wing_F_first_impact_N=Fspike, wing_F_later_max_N=Flate, wing_k_N_per_mm=kw, wing_arm_mm=arm, sled_leaves_ms=None if t_sep is None else t_sep * 1000,
                               sled_rebound_m_s=float(-vv[nf] / 1000))
        out["dynamic"] = cases
    np.savez_compressed(os.path.join(HERE, "bumper_fem2d.npz"), Xc=Xc.astype(np.float32), s1=st.astype(np.float32), u=u.astype(np.float32), X=X.astype(np.float32))
    return out

if __name__ == "__main__":
    h = float(sys.argv[1]) if len(sys.argv) > 1 else 0.2
    r = run(h); json.dump(r, open(os.path.join(HERE, "bumper_fem2d.json"), "w"), ensure_ascii=False, indent=1)
    print(json.dumps(r, ensure_ascii=False, indent=1))
