"""V3 부품 복셀 FEM — V2.1 때와 같은 요소·재료(fem_core.py = 3d-modeling 7e3882e 의 fem.py: 8 절점 정육면체, 선형 탄성 E 3000·ν 0.36, AMG-CG). 풀이기 설정만 아래 solve_case 처럼 고쳤다.
같은 잣대: 응력은 고정 경계 2 mm 밖 요소의 99.5 백분위, 허용(반복) = 층 안 51 x 0.4 = 20.4 MPa · 층 사이 37 x 0.4 = 14.8 MPa.
메시는 CAD(build_v3.py)에서 바로 받아 '층이 쌓이는 방향 = z' 가 되게 돌려 놓고 푼다(썰매: 그대로, 레버·걸쇠: 옆면이 바닥 → 발사대 y 가 층 방향).
하중(stress_v3.py 가 정함)은 명령줄이 아니라 loads_v3.json 에서 읽는다.
완충(굽이 용수철)은 가늘고 물러 복셀 3 차원 풀이가 수렴하지 않아 2 차원 평면응력 FEM(bumper_fem2d.py)으로 따로 푼다.
사용: python fem_v3.py <case>   case: sled_bumper | sled_hardstop | sled_latch | sled_push | lever | sear_hook | sear_trip   → fem_v3_<case>.json"""
import os, sys, json, math, tempfile
import numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import fem_core as F
import build_v3 as B
P = B.P
L = json.load(open(os.path.join(HERE, "loads_v3.json")))

def solve_case(path, h, fix_fn, load_fn, name):
    """fem_core.solve_case 와 같은 요소·같은 응력 잣대. 다른 점 두 가지(얇은 틀 모양인 썰매가 원래 풀이로는 수렴하지 않아서 — 3000 번 돌고 잔차가 오히려 커짐):
    (1) 면으로 이어진 가장 큰 복셀 덩어리만 남긴다(모서리·꼭짓점으로만 닿은 복셀 조각은 강체처럼 떠서 강성 행렬을 특이하게 만든다)
    (2) AMG 에 강체 운동 6 개를 근사 영공간으로 주고 3x3 블록으로 푼다(탄성 문제의 표준 설정). 수렴 못 하면(상대 잔차 > 1e-6) 멈춘다."""
    import pyamg, scipy.sparse as sp
    from scipy import ndimage
    from scipy.spatial import cKDTree
    m, ijk, lo, h, shape = F.voxel_model(path, h)
    grid = np.zeros(shape, bool); grid[tuple(ijk.T)] = True
    lab, ncomp = ndimage.label(grid); n_all = int(grid.sum())
    if ncomp > 1:
        sizes = ndimage.sum(grid, lab, range(1, ncomp + 1)); grid = lab == (1 + int(np.argmax(sizes)))
    ijk = np.argwhere(grid)
    K, edof, used, nijk, C, loc = F.assemble(ijk, h, shape)
    X = lo + nijk * h; Xc = lo + (ijk + 0.5) * h; nn = len(used); f = np.zeros(3 * nn)
    fix = fix_fn(X); f = load_fn(X, Xc, f, h, edof)
    fixed = np.zeros(nn, bool); fixed[fix] = True; fn_ = np.where(~fixed)[0]
    free = (3 * fn_[:, None] + np.arange(3)[None, :]).ravel()
    Kf = K[free][:, free].tobsr(blocksize=(3, 3)); ff = f[free]
    xc = X[fn_] - X[fn_].mean(0); Bn = np.zeros((len(free), 6))
    Bn[0::3, 0] = 1; Bn[1::3, 1] = 1; Bn[2::3, 2] = 1
    Bn[1::3, 3] = -xc[:, 2]; Bn[2::3, 3] = xc[:, 1]; Bn[0::3, 4] = xc[:, 2]; Bn[2::3, 4] = -xc[:, 0]; Bn[0::3, 5] = -xc[:, 1]; Bn[1::3, 5] = xc[:, 0]
    ml = pyamg.smoothed_aggregation_solver(Kf, B=Bn, max_coarse=600)
    res = []; uf = ml.solve(ff, tol=1e-8, accel="cg", maxiter=1500, residuals=res)
    rel = float(res[-1] / res[0]) if res else None
    if rel is None or rel > 1e-6: raise SystemExit(f"{name}: 수렴 안 함 (상대 잔차 {rel}, {len(res)} 번)")
    u = np.zeros(3 * nn); u[free] = uf
    B0 = F.Bmat(loc, np.array([0.5, 0.5, 0.5]), h); sig = (C @ (B0 @ u[edof].T)).T
    sxx, syy, szz, txy, tyz, txz = sig.T
    vm = np.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2) + 3 * (txy ** 2 + tyz ** 2 + txz ** 2))
    tz = np.hypot(txz, tyz); inpl = 0.5 * (sxx + syy) + np.sqrt((0.5 * (sxx - syy)) ** 2 + txy ** 2)
    far = cKDTree(X[fix]).query(Xc)[0] > 2.0
    def stat(a):
        a = np.maximum(a, 0); p = float(np.percentile(a, 99.5)); af = a[far]; pf = float(np.percentile(af, 99.5)) if af.size else 0.0
        top = Xc[far][af >= pf] if af.size else Xc[:1]; imax = int(np.argmax(np.where(far, a, 0)))
        return dict(p995=round(p, 2), max=round(float(a.max()), 2), p995_away=round(pf, 2), max_away=round(float(af.max()), 2) if af.size else 0.0,
                    at_away_max=np.round(Xc[imax], 1).tolist(), at_away_p995_centroid=np.round(top.mean(0), 1).tolist(), n_away=int(af.size))
    return dict(name=name, voxel_mm=h, n_elem=int(len(ijk)), dropped_voxels=n_all - int(len(ijk)), voxel_pieces=int(ncomp), vol_cm3=round(len(ijk) * h ** 3 / 1000, 2), stl_vol_cm3=round(m.volume / 1000, 2),
                cg_iters=len(res), rel_residual=rel, fixed_nodes=int(len(fix)), load_N=round(float(np.linalg.norm(f.reshape(-1, 3).sum(0))), 2),
                max_disp_mm=round(float(np.abs(u).max()), 4), vonmises=stat(vm), interlayer_tension=stat(szz), interlayer_shear=stat(tz), inlayer_tension=stat(inpl))

def mesh_file(mf, layer_axis):
    """manifold → 임시 STL. layer_axis 'y' 면 (x, y, z) → (x, -z, y) 로 돌려 층 방향을 z 로."""
    tm = B.to_t(mf)
    if layer_axis == "y":
        tm.apply_transform(np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]]))
    p = os.path.join(tempfile.gettempdir(), f"fem_v3_{os.getpid()}.stl"); tm.export(p); return p
def near(a, b, h): return np.abs(a - b) < h * 0.76

PZ0, PZ1 = P["PLATE_Z"]; BX0, BX1 = P["BAR_X"]

def run(case):
    if case in ("sled_bumper", "sled_hardstop"):
        # 멈춤: 썰매가 +x 로 가다 완충(또는 완충이 없을 때 홈 앞끝)에 받쳐 멈춤 → 관성 +x. 고정 = 받치는 면
        path = mesh_file(B.build_sled(), "z"); h = 0.4
        Ftot = L[case]["F_total_N"]; vol = trimesh.load(path).volume; fe_per_mm3 = Ftot / vol
        byc = (P["BUMP_Y"][0] + P["BUMP_Y"][1]) / 2; by0, by1 = byc - B.BUMP["pad_w"] / 2, byc + B.BUMP["pad_w"] / 2      # 완충 받이가 닿는 띠(폭 4)
        def fix(X):
            ay = np.abs(X[:, 1])
            if case == "sled_bumper":
                return np.where(near(X[:, 0], BX1, h) & (ay > by0) & (ay < by1) & (X[:, 2] >= PZ0 - 0.1) & (X[:, 2] <= PZ1 + 0.1))[0]
            return np.where(near(X[:, 0], BX1, h) & (ay > P["GROOVE_Y"]) & (ay < P["WALL_OUT"]) & (X[:, 2] >= PZ0 - 0.1) & (X[:, 2] <= PZ1 + 0.1))[0]
        def load(X, Xc, f, h_, edof):
            np.add.at(f, edof[:, 0::3].ravel(), fe_per_mm3 * h_ ** 3 / 8.0); return f
        r = solve_case(path, h, fix, load, case); r.update(L[case]); return r
    if case == "sled_latch":
        # 걸린 채 버팀: 고무줄(기둥 뒷면 고정) ↔ 걸쇠가 다리 앞-위 모서리를 뒤-아래로
        path = mesh_file(B.build_sled(), "z"); h = 0.35
        Fx, Fz = L[case]["F_x_N"], L[case]["F_z_N"]; sx = P["SEAT_X"]
        def fix(X):
            return np.where(near(X[:, 0], sx - 2.0, h) & (np.abs(X[:, 1]) > P["SEAT_Y"][0] - 1.0))[0]
        def load(X, Xc, f, h_, edof):
            sel = np.where((X[:, 0] > BX1 - 1.0) & (X[:, 0] < BX1 + 0.1) & (np.abs(X[:, 1]) < P["BRIDGE_HW"] - 0.3) & (X[:, 2] > P["BRIDGE_Z"][1] - 1.0))[0]
            f[3 * sel] += -Fx / len(sel); f[3 * sel + 2] += -Fz / len(sel); return f
        r = solve_case(path, h, fix, load, case); r.update(L[case]); return r
    if case == "sled_push":
        # 발사 가속(고무줄 1.5 배): 고무줄이 두 기둥을 +x 로 당김 ↔ 썰매 관성 + 공(앞판 가운데 고정)
        path = mesh_file(B.build_sled(), "z"); h = 0.4
        Fb = L[case]["F_band_each_N"]; sx = P["SEAT_X"]; vol = trimesh.load(path).volume
        a_frac = L[case]["sled_inertia_frac"]                       # 고무줄 힘 중 썰매 관성이 받는 몫(나머지는 공)
        def fix(X):
            return np.where(near(X[:, 0], 0.0, h) & (np.abs(X[:, 1]) < 4.0) & (np.abs(X[:, 2]) < 4.0))[0]
        def load(X, Xc, f, h_, edof):
            for sg in (1, -1):
                sel = np.where(near(X[:, 0], sx - 2.0, h_) & (sg * X[:, 1] > P["SEAT_Y"][0]) & (sg * X[:, 1] < P["SEAT_Y"][1]))[0]
                f[3 * sel] += Fb / len(sel)
            np.add.at(f, edof[:, 0::3].ravel(), -2 * Fb * a_frac / vol * h_ ** 3 / 8.0); return f
        r = solve_case(path, h, fix, load, case); r.update(L[case]); return r
    if case == "lever":
        # 혼 면 고정, 미는 모서리(뒷변, 축에서 r 55~62)에 앞쪽 법선 방향 힘. 좌표 변환 뒤: X = x, Y = -z_L, Z = y_L
        path = mesh_file(B.build_lever(0.0), "y"); h = 0.4
        G = B.lever_geo(); dv, nf = G["dv"], G["nf"]; piv = np.array([B.LPX, B.LPZ]); Fp = L[case]["F_N"]; y1 = P["PRONG_Y"][1]
        def lz(X): return np.stack([X[:, 0], -X[:, 1]], 1)            # (x_L, z_L)
        def fix(X):
            q = lz(X) - piv
            return np.where((X[:, 2] > y1 - h * 1.01) & (np.hypot(q[:, 0], q[:, 1]) < 10.0))[0]
        def load(X, Xc, f, h_, edof):
            q = lz(X) - piv; r = q @ dv; d = q @ nf
            sel = np.where((r > 54) & (r < 61) & (np.abs(d) < h_ * 0.76) & (X[:, 2] > P["PRONG_Y"][0] - 0.1))[0]
            f[3 * sel] += Fp * nf[0] / len(sel); f[3 * sel + 1] += -Fp * nf[1] / len(sel); return f
        r = solve_case(path, h, fix, load, case); r.update(L[case]); return r
    if case in ("sear_hook", "sear_trip"):
        path = mesh_file(B.build_sear(0.0, leaf=False), "y"); h = 0.4
        G = B.sear_geo(); T = B.tail_geo(); Pp = G["P"]; u, t = G["u"], G["t"]
        def lz(X): return np.stack([X[:, 0], -X[:, 1]], 1)
        def on_hook(X):
            q = lz(X) - Pp; a = q @ u; b_ = q @ t
            return (np.abs(a - G["R"]) < h * 0.9) & (b_ > -1.5) & (b_ < P["TOOTH_TIP"])
        def fix(X):
            q = lz(X) - Pp; hub = np.hypot(q[:, 0], q[:, 1]) < 2.75 + h
            return np.where(hub | on_hook(X))[0] if case == "sear_trip" else np.where(hub)[0]
        def load(X, Xc, f, h_, edof):
            if case == "sear_hook":
                sel = np.where(on_hook(X))[0]; Fh = L[case]["F_N"]
                f[3 * sel] += Fh * u[0] / len(sel); f[3 * sel + 1] += -Fh * u[1] / len(sel)
            else:
                q = lz(X) - T["Q"]; a = q @ T["tv"]; b_ = q @ T["tn"]
                sel = np.where((np.abs(a) < 2.0) & (np.abs(b_) < h_ * 0.9))[0]; Ft = L[case]["F_N"]
                f[3 * sel] += -Ft * T["tn"][0] / len(sel); f[3 * sel + 1] += Ft * T["tn"][1] / len(sel)
            return f
        r = solve_case(path, h, fix, load, case); r.update(L[case]); return r
    raise SystemExit("unknown case")

if __name__ == "__main__":
    c = sys.argv[1]; r = run(c)
    json.dump(r, open(os.path.join(HERE, f"fem_v3_{c}.json"), "w"), ensure_ascii=False, indent=1)
    g = lambda k: r.get(k, {}).get("p995_away")
    print(c, "elem", r.get("n_elem"), "res", r.get("rel_residual"), "층안", g("inlayer_tension"), "층사이 인장", g("interlayer_tension"), "층사이 전단", g("interlayer_shear"), "k", r.get("k_N_per_mm"))
