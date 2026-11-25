"""간단 FEM 교차 확인 — 복셀(정육면체) 8 절점 요소, 선형 탄성, AMG 전처리 켤레기울기(pyamg). 손계산 최약 부위 3 곳:
플런저 귀(멈춤 충격 관성), 레버 팔 뿌리(서보 멈춤 토크), 걸쇠 이빨(걸린 힘). 원본과 V2.1 을 같은 방법·같은 크기 복셀로.
TetGen 사면체는 불리언으로 만든 STL 의 미세한 자기 교차에서 멈춰서(원본은 됨, V2 는 안 됨) 공정하게 둘 다 복셀로 했다.
메시는 출력 자세 STL — 층 = 출력 z 에 수직 → 층 사이 응력 = σzz(인장), τ = √(τxz²+τyz²). 층 안 = x-y 주응력.
재료: 출력 PLA 등방 E 3000 MPa, ν 0.36 (강성 이방성 무시, 강도에서만 층 방향을 봄). 단위 N·mm.
결과: 요소 응력의 99.5 백분위(복셀 계단 모서리 특이점 제외)와 그 자리(출력 좌표, 큰 값 상위 0.5 % 요소의 무게중심).
사용: python fem.py → fem.json"""
import os, json, math, sys
import numpy as np, trimesh, scipy.sparse as sp, pyamg

E, NU = 3000.0, 0.36
RHO = 1.24e-9                                            # t/mm³
ROOT = os.path.dirname(os.path.abspath(__file__))
V2 = os.path.join(ROOT, "..", "stl")
ACT = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws")) + "/sim/mujoco_ball_mvp/assets/actual_launcher"

def ke_brick(h):
    """정육면체(변 h) 8 절점 요소 강성 24x24 (2x2x2 가우스)."""
    lam = E * NU / ((1 + NU) * (1 - 2 * NU)); mu = E / (2 * (1 + NU))
    C = np.zeros((6, 6)); C[:3, :3] = lam; C[np.arange(3), np.arange(3)] += 2 * mu; C[3:, 3:] = np.eye(3) * mu
    nodes = np.array([[i, j, k] for k in (0, 1) for j in (0, 1) for i in (0, 1)], float)   # 절점 순서: x 가장 빠르게
    K = np.zeros((24, 24)); g = 0.5 - 0.5 / math.sqrt(3), 0.5 + 0.5 / math.sqrt(3)
    for a in g:
        for b in g:
            for c in g:
                B = Bmat(nodes, np.array([a, b, c]), h)
                K += B.T @ C @ B * (h ** 3) / 8
    return K, C, nodes

def Bmat(nodes, xi, h):
    dN = np.zeros((8, 3))
    for n, (i, j, k) in enumerate(nodes):
        fx = xi[0] if i else 1 - xi[0]; fy = xi[1] if j else 1 - xi[1]; fz = xi[2] if k else 1 - xi[2]
        sx = 1 if i else -1; sy = 1 if j else -1; sz = 1 if k else -1
        dN[n] = [sx * fy * fz, fx * sy * fz, fx * fy * sz]
    dN /= h
    B = np.zeros((6, 24))
    for n in range(8):
        B[0, 3 * n] = dN[n, 0]; B[1, 3 * n + 1] = dN[n, 1]; B[2, 3 * n + 2] = dN[n, 2]
        B[3, 3 * n] = dN[n, 1]; B[3, 3 * n + 1] = dN[n, 0]
        B[4, 3 * n + 1] = dN[n, 2]; B[4, 3 * n + 2] = dN[n, 1]
        B[5, 3 * n] = dN[n, 2]; B[5, 3 * n + 2] = dN[n, 0]
    return B

def voxel_model(path, h):
    m = trimesh.load(path)
    lo = m.bounds[0] - h; hi = m.bounds[1] + h
    xs = np.arange(lo[0] + h / 2, hi[0], h); ys = np.arange(lo[1] + h / 2, hi[1], h); zs = np.arange(lo[2] + h / 2, hi[2], h)
    G = np.stack(np.meshgrid(xs, ys, zs, indexing="ij"), -1).reshape(-1, 3)
    # 안팎: 광선 홀짝(trimesh contains) — 크면 나눠서
    inside = np.zeros(len(G), bool)
    for i in range(0, len(G), 50000):
        inside[i:i + 50000] = m.contains(G[i:i + 50000])
    shape = (len(xs), len(ys), len(zs))
    ijk = np.argwhere(inside.reshape(shape))
    return m, ijk, np.array([lo[0], lo[1], lo[2]]), h, shape

def assemble(ijk, h, shape):
    Ke, C, loc = ke_brick(h)
    nx, ny, nz = shape[0] + 1, shape[1] + 1, shape[2] + 1
    nid = lambda i, j, k: (i * ny + j) * nz + k
    corners = np.stack([nid(ijk[:, 0] + int(a), ijk[:, 1] + int(b), ijk[:, 2] + int(c)) for a, b, c in loc], 1)   # (ne, 8)
    used, inv = np.unique(corners, return_inverse=True); inv = inv.reshape(corners.shape)
    edof = (3 * inv[:, :, None] + np.arange(3)[None, None, :]).reshape(len(ijk), 24)
    rows = np.repeat(edof, 24, 1).ravel(); cols = np.tile(edof, (1, 24)).ravel()
    vals = np.tile(Ke.ravel(), len(ijk))
    K = sp.csr_matrix((vals, (rows, cols)), shape=(3 * len(used), 3 * len(used)))
    # 절점 좌표
    I = used // (ny * nz); J = (used // nz) % ny; Kk = used % nz
    return K, edof, used, np.stack([I, J, Kk], 1), C, loc

def solve_case(path, h, fix_fn, load_fn, name):
    m, ijk, lo, h, shape = voxel_model(path, h)
    K, edof, used, nijk, C, loc = assemble(ijk, h, shape)
    X = lo + nijk * h                                      # 절점 좌표(복셀 꼭짓점: 격자 원점이 첫 복셀 모서리)
    Xc = lo + (ijk + 0.5) * h                              # 요소 중심
    nn = len(used); f = np.zeros(3 * nn)
    fix = fix_fn(X)
    f = load_fn(X, Xc, f, h, edof)
    free = np.setdiff1d(np.arange(3 * nn), np.concatenate([3 * fix + k for k in range(3)]))
    Kf = K[free][:, free].tocsr(); ff = f[free]
    ml = pyamg.smoothed_aggregation_solver(Kf, B=None, max_coarse=500)
    res = []
    uf = ml.solve(ff, tol=1e-7, accel="cg", maxiter=3000, residuals=res)
    u = np.zeros(3 * nn); u[free] = uf
    # 요소 중심 응력
    B0 = Bmat(loc, np.array([0.5, 0.5, 0.5]), h)
    eps = (B0 @ u[edof].T).T                              # (ne, 6): xx yy zz xy yz xz (공학 전단)
    sig = (C @ eps.T).T
    sxx, syy, szz, txy, tyz, txz = sig.T
    vm = np.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2) + 3 * (txy ** 2 + tyz ** 2 + txz ** 2))
    tz = np.hypot(txz, tyz)
    inpl = 0.5 * (sxx + syy) + np.sqrt((0.5 * (sxx - syy)) ** 2 + txy ** 2)
    from scipy.spatial import cKDTree
    dfix = cKDTree(X[fix]).query(Xc)[0]                    # 요소 중심 ↔ 고정 절점 거리
    far = dfix > 2.0                                        # 고정 경계(맞닿음·클램프 가장자리) 2 mm 밖
    def stat(a):
        a = np.maximum(a, 0); p = float(np.percentile(a, 99.5)); sel = a >= p
        af = a[far]; pf = float(np.percentile(af, 99.5)) if af.size else 0.0
        top = Xc[far][af >= pf] if af.size else Xc[:1]
        return dict(p995=round(p, 2), max=round(float(a.max()), 2), at=np.round(Xc[sel].mean(0), 1).tolist(),
                    p995_away=round(pf, 2), at_away_first=np.round(top[0], 1).tolist(), n_away=int(af.size))
    return dict(name=name, voxel_mm=h, n_elem=int(len(ijk)), vol_cm3=round(len(ijk) * h ** 3 / 1000, 2), stl_vol_cm3=round(m.volume / 1000, 2),
                cg_iters=len(res), rel_residual=float(res[-1] / res[0]) if res else None, fixed_nodes=int(len(fix)), load_N=round(float(np.linalg.norm(f.reshape(-1, 3).sum(0))), 1),
                vonmises=stat(vm), interlayer_tension=stat(szz), interlayer_shear=stat(tz), inlayer_tension=stat(inpl))

# ---------- 경우 1: 플런저 멈춤(출력 자세: 앞면 z 0, 발사대 x = -z). 귀 앞 45° 면 고정, 관성(발사대 +x = 출력 -z) ----------
def plunger(path, name, F_imp, m_total_g, h=0.55):
    vol = trimesh.load(path).volume
    rho_eff = (m_total_g * 1e-6) / vol; a = F_imp / (m_total_g * 1e-6)
    def fix(X):
        # 귀 앞 45° 면: 발사대 x + |y| = -1.6 → 출력 z = |y| + 1.6 (귀 높이 |x| ≤ 3, 총신 밖 |y| > 20.4)
        ay = np.abs(X[:, 1])
        return np.where((ay > 20.4) & (np.abs(X[:, 0]) <= 3.2) & (np.abs(X[:, 2] - (ay + 1.6)) < 0.6))[0]
    def load(X, Xc, f, h, edof):
        # 관성(발사대 +x = 출력 -z): 요소 질량 x a 를 요소 꼭짓점 8 개에 1/8 씩
        fe = h ** 3 * rho_eff * a / 8.0
        np.add.at(f, edof[:, 2::3].ravel(), -fe)
        return f
    r = solve_case(path, h, fix, load, name)
    r.update(F_impact_N=round(F_imp), decel_g=round(a / 9810.0), mass_g=round(m_total_g, 1))
    return r

# ---------- 경우 2: 레버(출력 자세: 팔 층 z 0~5, 받침 z 5~9.2, 축 = 원점) — 혼 면 고정, 미는 면에 힘 ----------
def lever(path, name, F, h=0.35):
    ra = math.radians(50.0); d = np.array([math.cos(ra), math.sin(ra)]); nrm = np.array([math.sin(ra), -math.cos(ra)])   # 팔 몸 쪽 법선
    def fix(X):
        return np.where((X[:, 2] > 9.2 - h * 1.01) & (np.hypot(X[:, 0], X[:, 1]) < 10.0))[0]
    def load(X, Xc, f, h, edof):
        r = X[:, :2] @ d; dist = X[:, :2] @ nrm            # 팔 선에서 몸 쪽으로 + 거리
        sel = np.where((r > 44) & (r < 53) & (np.abs(dist) < h * 0.75) & (X[:, 2] < 5.0 + 1e-6))[0]
        for k, comp in enumerate((nrm[0], nrm[1], 0.0)):
            f[3 * sel + k] += F * comp / len(sel)
        return f
    return solve_case(path, h, fix, load, name) | dict(F_N=round(F, 1))

# ---------- 경우 3: 걸쇠(출력 자세: 발사대 (x, 34.6 - z, y)) — 축 구멍 고정, 이빨 걸림면(x -70.5)을 +x 로 ----------
def sear(path, name, F_tooth, h=0.45):
    def fix(X):
        return np.where(np.hypot(X[:, 0] + 100.0, X[:, 1] - 2.0) < 2.75 + h)[0]
    def load(X, Xc, f, h, edof):
        sel = np.where((np.abs(X[:, 0] + 70.5) < h * 0.6) & (X[:, 1] > -3.5) & (X[:, 1] < 2.0))[0]
        z = X[sel, 2]; groups = [z < 30, z >= 30]
        for g in groups:
            if g.any():
                s = sel[g]; f[3 * s] += F_tooth / len(s)
        return f
    return solve_case(path, h, fix, load, name) | dict(F_per_tooth_N=round(F_tooth, 2))

if __name__ == "__main__":
    sys.path.insert(0, ROOT)
    import importlib; S = importlib.import_module("stress")
    def F_imp(m_g, wall_front, lug_len, v):
        h, wall = 6.0, 2.4; Ac = wall * math.sqrt(2) * h
        k = S.ser(2 * S.ser(S.E * Ac / 9.0, S.G * lug_len * h / 3.0), S.E * (2 * math.pi * 20.0 * wall_front) / 28.0) * 1e3
        return math.sqrt(m_g / 1000 * k) * v
    vm = json.load(open(os.path.join(ROOT, "v21_mass.json")))
    m_o = (12.2 + 2.32) * 1.24; m_v = (vm["plunger_cm3"] + vm["pin_cm3"]) * 1.24
    v_o = S.V_IMP_15; v_v = S.V_IMP_15_V21
    cases = {
        "plunger_orig": lambda: plunger(os.path.join(ACT, "print_plunger.stl"), "플런저 원본", F_imp(m_o, 1.0, 12.0, v_o), m_o),
        "plunger_v21": lambda: plunger(os.path.join(V2, "print_plunger_v2.stl"), "플런저 V2.1", F_imp(m_v, 2.0, 24.5, v_v), m_v),
        "lever_orig": lambda: lever(os.path.join(ACT, "print_lever_M3.stl"), "레버 원본(M3), 서보 멈춤 토크", F_LEV_ORIG),
        "lever_v21": lambda: lever(os.path.join(V2, "print_lever_v2.stl"), "레버 V2.1, 장전 최대 x 1.5", F_LEV_V21),
        "sear_orig": lambda: sear(os.path.join(ACT, "print_sear.stl"), "걸쇠 원본(한쪽)", S.F_HOLD_15),
        "sear_v21": lambda: sear(os.path.join(V2, "print_sear_v2.stl"), "걸쇠 V2.1(양쪽)", S.F_HOLD_15 / 2),
    }
    F_LEV_ORIG = 20.3 * 0.0980665 * 1000 / 48.0                  # 지금: 발사 때 몸통에 닿아 서보 멈춤(매 발)
    F_LEV_V21 = S.T_v15 / 48.0                                    # V2.1: 장전 최대 토크 x 1.5 (stress.py)
    if len(sys.argv) > 1:
        r = cases[sys.argv[1]](); json.dump(r, open(os.path.join(ROOT, f"fem_{sys.argv[1]}.json"), "w"), ensure_ascii=False, indent=1)
        print(sys.argv[1], r["n_elem"], "res", r["rel_residual"], "load", r["load_N"], "VM", r["vonmises"]["p995"], "Zt", r["interlayer_tension"]["p995"], "Zs", r["interlayer_shear"]["p995"], "XY", r["inlayer_tension"]["p995"],
              "| 2mm밖 Zt", r["interlayer_tension"]["p995_away"], "Zs", r["interlayer_shear"]["p995_away"], "XY", r["inlayer_tension"]["p995_away"])
    else:
        out = {k: json.load(open(os.path.join(ROOT, f"fem_{k}.json"))) for k in cases if os.path.exists(os.path.join(ROOT, f"fem_{k}.json"))}
        json.dump(out, open(os.path.join(ROOT, "fem.json"), "w"), ensure_ascii=False, indent=1)
        print(json.dumps({k: (v["vonmises"]["p995"], v["interlayer_tension"]["p995"], v["interlayer_shear"]["p995"], v["inlayer_tension"]["p995"]) for k, v in out.items()}, ensure_ascii=False))
