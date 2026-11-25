"""LIMO 센서 고정대 v6(안장) 검사 — 받침대 좌표. 혼자 돌아감(build_saddle 에서 모양을 바로 만듦).
(a) 덩어리·무게  (b) 전체 조립 겹침(받침대·나사·카메라·센서 보드 + 핀·커넥터·듀폰)  (c) 육각 렌치 길
(d) 카메라 기울임 범위  (e) 센서 끼우는 길  (f) 시야(깊이 카메라·열화상·레이더)  (g) 고정 힘 손계산(나사 머리 밑 면압·마찰, 걸쇠 변형률)
(h) 출력 자세 서포트  (i) LIMO 몸체 거리·높이·공 길  (j) 끼움 틈 표
사용: python check_saddle.py  →  check_result.json"""
import json, math, os, sys, collections
import numpy as np, manifold3d as m3, trimesh
from scipy.spatial import cKDTree
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D)
import build_saddle as B
from build_saddle import box, cyl_y, cyl_x, prism_y, to_t, mirror_y

R = {}; FAIL = []
vol = lambda a: round(float(a.volume()), 3)
def judge(tag, ok):
    if not ok: FAIL.append(tag)
    return "통과" if ok else "실패"

sad = B.build_saddle(); brk = B.dummy_bracket(); fas = B.dummy_fasteners(); cam = B.dummy_camera()
th = B.dummy_thermal(); rd = B.dummy_radar(); th0 = B.dummy_thermal(False); rd0 = B.dummy_radar(False)

print("== (a) 덩어리·무게")
t = to_t(sad); pr = to_t(B.print_pose(sad))
comp = len(sad.decompose())
# 내보낸 STL 을 다시 읽어 manifold3d 로 닫힌 몸인지 확인(trimesh is_watertight 는 manifold3d 가 남기는 넓이 0 삼각형 때문에 False 로 나옴 — 기존 LIMO센서 STL 과 같음)
st = trimesh.load(os.path.join(D, "print", "print_sensor_saddle.stl"))
rt = m3.Manifold(m3.Mesh(np.asarray(st.vertices, np.float32), np.asarray(st.faces, np.uint32)))
ok_a = comp == 1 and str(sad.status()).endswith("NoError") and str(rt.status()).endswith("NoError") and abs(rt.volume() - sad.volume()) < 1.0 and len(rt.decompose()) == 1
R["a"] = dict(components=comp, manifold_status=str(sad.status()), stl_reload_status=str(rt.status()), stl_reload_volume=round(rt.volume() / 1000, 2), trimesh_watertight=bool(t.is_watertight),
              volume_cm3=round(sad.volume() / 1000, 2), mass_g_solid=round(sad.volume() / 1000 * 1.24, 1), mass_g_print_est=round(sad.volume() / 1000 * 1.24 * 0.6, 1), size_print=np.round(pr.extents, 1).tolist())
print(f"  덩어리 {comp}, manifold3d {sad.status()}, STL 다시 읽기 {rt.status()}·부피 {rt.volume() / 1000:.2f} cm³, 속 찬 무게 {R['a']['mass_g_solid']} g(벽 2·채움 15 % 로는 약 {R['a']['mass_g_print_est']} g), 출력 크기 {R['a']['size_print']}  {judge('a', ok_a)}")

print("== (b) 전체 조립 겹침 mm³ (0 이어야 함)")
pairs = {"고정대∩받침대": sad ^ brk, "고정대∩나사·너트": sad ^ fas, "고정대∩카메라": sad ^ cam, "고정대∩열화상(핀·듀폰 포함)": sad ^ th, "고정대∩레이더(소켓·핀·듀폰 포함)": sad ^ rd,
         "열화상∩카메라·받침대·나사": th ^ (cam + brk + fas), "레이더∩카메라·받침대·나사": rd ^ (cam + brk + fas), "열화상∩레이더": th ^ rd}
R["b"] = {}
for k, v in pairs.items():
    R["b"][k] = vol(v); print(f"  {k:34s} {vol(v):8.3f}  {judge('b ' + k, vol(v) < 0.02)}")
# 검사 함수 확인: 고정대를 0.5 mm 옮기면 겹쳐야 함
R["b"]["확인: 고정대 y +0.5 → 받침대·나사"] = vol(sad.translate([0, 0.5, 0]) ^ (brk + fas))
R["b"]["확인: 고정대 z −0.4 → 뒤 머리"] = vol(sad.translate([0, 0, -0.4]) ^ fas)
print(f"  (검사 확인) y +0.5 → {R['b']['확인: 고정대 y +0.5 → 받침대·나사']}, z −0.4 → {R['b']['확인: 고정대 z −0.4 → 뒤 머리']} (0 보다 커야 함)")

print("== (c) 육각 렌치·앞 나사 넣는 길 (Ø6.5 × 90, 바깥에서 나사 축으로)")
key = cyl_y(3.25, B.PITCH, 0, B.YO + B.HEAD_H, B.YO + B.HEAD_H + 90); key = key + mirror_y(key)
allp = sad + th + rd
R["c"] = dict(overlap_saddle_boards=vol(key ^ (sad + th0 + rd0)), overlap_wires=vol(key ^ (th + rd)))
print(f"  고정대·센서 보드(헤더까지)와 겹침 {R['c']['overlap_saddle_boards']}  {judge('c', R['c']['overlap_saddle_boards'] < 0.02)}")
print(f"  꽂힌 전선(듀폰 14 mm + 굽힘 8 mm 를 굳은 덩어리로 본 것)과 겹침 {R['c']['overlap_wires']} — 열화상 전선이 렌치 길을 지남 → 고정대를 먼저 조이고 센서를 끼움(전선은 손으로 젖혀짐)")

print("== (d) 카메라 기울임(가운데 나사 축 둘레) — 고정대·센서와 닿지 않는 범위")
ya0 = B.W_OUT / 2 - B.T_ARM
tiltg = cam + box(B.CAM_BACK - B.T_FL, B.CAM_BACK, -ya0, ya0, -10, 10)
for sy in (-1, 1):
    y0, y1 = sorted((sy * (ya0 - B.T_FL), sy * ya0)); tiltg += box(-B.PITCH - 3.5, B.CAM_BACK, y0, y1, -B.Z_PLATE_TOP, B.Z_PLATE_TOP)
rows = []
for a in range(-40, 41, 5):                      # + = 앞을 위로
    v = vol(tiltg.rotate([0, -a, 0]) ^ allp); rows.append((a, v))
ok = [a for a, v in rows if v < 0.02]
R["d"] = dict(rows=rows, free_range=[min(ok), max(ok)] if ok else None)
print("  각도(°, +위): 겹침", rows); print(f"  닿지 않는 범위 {R['d']['free_range']}  {judge('d', ok and min(ok) <= -20 and max(ok) >= 20)}")

print("== (e) 센서 끼우는 길 (전선 꽂은 채)")
rows = []
for d in np.arange(0, 16.01, 0.5):               # 열화상: 뒤(−x)로 d 만큼 뺀 자리
    m = th.translate([-float(d), 0, 0]); rows.append((float(d), vol(m ^ sad), vol(m ^ (cam + brk + fas))))
hook_only = [r for r in rows if r[1] > 0.02]
R["e_thermal"] = dict(max_saddle=max(r[1] for r in rows), where=[r[0] for r in hook_only], max_other=max(r[2] for r in rows))
print(f"  열화상 뒤로 0~16: 고정대와 겹침 최대 {R['e_thermal']['max_saddle']} mm³ (d = {R['e_thermal']['where']} — 걸쇠 턱이 벌어지는 구간), 카메라·받침대·나사와 최대 {R['e_thermal']['max_other']}  {judge('e 열화상', R['e_thermal']['max_saddle'] < 15 and max(R['e_thermal']['where'] or [0]) <= 3.5 and R['e_thermal']['max_other'] < 0.02)}")
rows = []
for d in np.arange(0, 50.01, 1.0):               # 레이더: 긴 축 위로 d
    m = rd.translate([float(x) for x in B.RD_C * d]); rows.append((float(d), vol(m ^ sad), vol(m ^ (cam + brk + fas + th))))
sad_nolatch = sad - box(B.LATCH_X0 - 0.01, B.LATCH_X1 + 0.01, B.EAR_Y1 + 0.01, B.LATCH_Y1 + 0.01, B.LATCH_Z0 - 0.01, B.Z_TOP + 1)
rows2 = [(float(d), vol(rd.translate([float(x) for x in B.RD_C * d]) ^ sad_nolatch)) for d in np.arange(0, 50.01, 1.0)]
R["e_radar"] = dict(max_saddle=max(r[1] for r in rows), max_saddle_latch_open=max(r[1] for r in rows2), max_other=max(r[2] for r in rows))
print(f"  레이더 위로 0~50: 고정대와 겹침 최대 {R['e_radar']['max_saddle']} mm³ (걸쇠가 보드 앞면에 눌리는 몫), 걸쇠를 젖힌 것으로 치면 최대 {R['e_radar']['max_saddle_latch_open']}, 다른 부품과 {R['e_radar']['max_other']}  {judge('e 레이더', R['e_radar']['max_saddle_latch_open'] < 0.3 and R['e_radar']['max_other'] < 0.02)}")
# 틀린 방향: 레이더를 위아래 뒤집으면(핀 쪽이 아래) 바닥에 핀·듀폰이 걸려 끝까지 안 들어가야 함
flip = B.local_to_world(B.box(-B.RD_T / 2, B.RD_T / 2, -B.RD_W / 2, B.RD_W / 2, -B.RD_L, 0) + B.box(-B.RD_T / 2 - 3.8, -B.RD_T / 2 - 1.0, -3.5, 3.5, -B.RD_L - 4.0, -B.RD_L + 5))
R["e_radar_flip"] = vol(flip ^ sad); print(f"  (틀린 방향) 핀 쪽을 아래로 넣으면 핀이 바닥과 겹침 {R['e_radar_flip']} mm³ → 끝까지 안 들어감  {judge('e 뒤집힘 막힘', R['e_radar_flip'] > 1)}")
flip2 = B.local_to_world(B.box(-B.RD_T / 2, B.RD_T / 2, -B.RD_W / 2, B.RD_W / 2, -B.RD_L, 0) + B.box(B.RD_T / 2, B.RD_T / 2 + 3.7, -4.5, 4.5, -B.RD_L + 0.3, -B.RD_L + 6.3))
R["e_radar_backfront"] = vol(flip2 ^ sad); print(f"  (틀린 방향) 앞뒤를 바꿔 넣으면 소켓이 앞 가로 턱과 겹침 {R['e_radar_backfront']} mm³  {judge('e 앞뒤 막힘', R['e_radar_backfront'] > 1)}")

print("== (f) 시야")
def hull(pts): return m3.Manifold.hull_points(np.asarray(pts, float))
def frustum(base_pts, n, u, w, hu, hw_, far=400.0):
    """base_pts 에서 n 쪽으로, u·w 방향 반각 hu·hw_(도)."""
    pts = list(base_pts)
    for p in base_pts:
        for su in (-1, 1):
            for sw in (-1, 1):
                pts.append(np.asarray(p) + far * (n + su * math.tan(math.radians(hu)) * u + sw * math.tan(math.radians(hw_)) * w))
    return hull(pts)
ex, ey, ez = np.eye(3)
camc = np.array([B.CAM_FRONT, B.CAM_YC, -B.CAM_ZC])
fov_cam = frustum([camc + [0.05, y, z] for y in (-40, 40) for z in (-4, 4)], ex, ey, ez, g := B.g("camera", "FOV_H") / 2 + 3, B.g("camera", "FOV_V") / 2 + 3)
tip = np.array([B.CAM_FRONT + 0.05, -B.TH_VC, B.TH_ZL])
fov_th = frustum([tip + [0, y, z] for y in (-2, 2) for z in (-2, 2)], ex, ey, ez, B.g("thermal", "FOV_H") / 2 + 3, B.g("thermal", "FOV_V") / 2 + 3)
rb = B.RD_PT + (B.RD_T / 2 + 0.05) * B.RD_B
fov_rd = frustum([rb + a * ey + c * B.RD_C for a in (-5.5, 5.5) for c in (-40, -4)], B.RD_B, ey, B.RD_C, B.g("radar", "FOV_AZ"), B.g("radar", "FOV_EL"), 300.0)
things = {"고정대": sad, "열화상 보드": th, "레이더 보드": rd, "카메라 몸통": cam, "받침대": brk + fas}
R["f"] = {}
for nm, f, skip in (("깊이 카메라(가로 %.1f°·세로 %.1f° + 3°, 렌즈는 앞면 가로 ±40 어디든)" % (B.g("camera", "FOV_H"), B.g("camera", "FOV_V")), fov_cam, ("카메라 몸통",)),
                    ("열화상(55°×35° + 3°)", fov_th, ("열화상 보드",)), ("레이더(±60°·±35°)", fov_rd, ("레이더 보드",))):
    R["f"][nm] = {k: vol(f ^ v) for k, v in things.items() if k not in skip}
    print(f"  {nm}: {R['f'][nm]}")
ok_f = all(v < 0.02 for v in R["f"][list(R["f"])[0]].values()) and all(v < 0.02 for v in R["f"][list(R["f"])[1]].values())
print(f"  깊이 카메라·열화상 시야 안에 아무것도 없음  {judge('f 카메라·열화상', ok_f)}")
rdv = R["f"][list(R["f"])[2]]; print(f"  레이더 ±60° 안: 고정대 {rdv['고정대']} mm³(앞 턱·귀 벽의 PLA — 전파 투과), 카메라(금속) {rdv['카메라 몸통']}  {judge('f 레이더 금속', rdv['카메라 몸통'] < 0.02 and rdv['받침대'] < 0.02)}")
# 레이더에서 카메라 앞 모서리가 보이는 방위각
c_corner = np.array([B.CAM_FRONT, B.CAM_YC + B.CAM_L / 2, 0.0])
angs = []
for a in (-5.5, 5.5):
    for c in (-40, -22, -4):
        p = rb + a * ey + c * B.RD_C; v = c_corner - p; v[2] = 0
        angs.append(math.degrees(math.atan2(abs(v @ ey), v @ B.RD_B)) if v @ B.RD_B > 0 else 90.0)
R["f"]["레이더에서 카메라 앞 모서리 방위각 최소(°)"] = round(min(angs), 1); print(f"  레이더 안테나에서 카메라 앞 모서리까지 방위각 최소 {min(angs):.1f}° (60° 넘으면 시야 밖)")

print("== (g) 고정 힘 손계산")
# 나사 머리 밑 면적: 머리 원(Ø5.5) ∩ 볼 단면
cp = B.cheek_profile(); head = B.circle(B.HEAD_D / 2, (B.PITCH, 0))
area = float((head ^ cp).area()); full = math.pi * ((B.HEAD_D / 2) ** 2 - B.HOLE_R ** 2)
E, SY_C, MU, K = 3300.0, 55.0, 0.3, 0.2          # PLA 탄성률 MPa, 압축 항복 MPa(잠정), 마찰, 너트 계수
g_ = {}
for T in (0.15, 0.25, 0.35):                     # 조임 토크 N·m
    F = T / (K * 0.003); g_[f"{T} N·m"] = dict(preload_N=round(F), bearing_MPa=round(F / area, 1), ratio_to_yield=round(F / area / SY_C, 2))
r_eff = (2 / 3) * ((B.HEAD_D / 2) ** 3 - B.HOLE_R ** 3) / ((B.HEAD_D / 2) ** 2 - B.HOLE_R ** 2)
mass_all = sad.volume() / 1000 * 1.24 * 0.6 + 3.0 + 2.5 + 6.0        # 고정대(벽 2·채움 15 % 가정 0.6) + 열화상 + 레이더 + 전선 몫, g
cg = to_t(sad).center_mass
arm = float(cg[0] - B.PITCH)                     # 앞 나사 축에서 무게중심까지 앞으로
M_g = mass_all / 1000 * 9.81 * arm               # N·mm
F_res = 250 * 0.5                                # 0.15 N·m 로 조이고 절반으로 풀렸다고 가정
M_fric = 2 * MU * F_res * r_eff
R["g"] = dict(head_bearing_area_mm2=round(area, 2), full_annulus_mm2=round(full, 2), by_torque=g_, friction_radius_mm=round(r_eff, 2),
              mass_total_g=round(mass_all, 1), cg=np.round(cg, 1).tolist(), nose_down_moment_static_Nmm=round(M_g, 1), nose_down_moment_10g_Nmm=round(10 * M_g, 1),
              friction_moment_at_half_relaxed_Nmm=round(M_fric, 1), shock_g_before_slip=round(M_fric / M_g, 1))
print(f"  앞 나사 머리 밑 PLA 면적 {area:.2f} mm² (온전한 고리 {full:.2f}) — 구멍이라 고리 전부가 닿음  {judge('g 면적', area > 0.95 * full)}")
for k, v in g_.items(): print(f"    조임 {k}: 축력 {v['preload_N']} N, 면압 {v['bearing_MPa']} MPa (PLA 압축 항복 {SY_C} 의 {v['ratio_to_yield']})")
print(f"  전체 무게 약 {mass_all:.0f} g, 무게중심 {np.round(cg, 1).tolist()}, 앞 나사 축 둘레 앞쪽 처짐 모멘트: 정지 {M_g:.1f}, 10 g 충격 {10 * M_g:.0f} N·mm")
print(f"  마찰이 버티는 모멘트(0.15 N·m 로 조인 뒤 축력이 절반으로 풀림, 양쪽 합): {M_fric:.0f} N·mm → 충격 {M_fric / M_g:.0f} g 까지 안 돎  {judge('g 마찰', M_fric > 10 * M_g)}")
# 볼 휨(층 사이): W_OUT 를 잘못 재서 나사가 볼을 d 만큼 당길 때
Lc = B.Z_DK - 0.0; tc = B.S["CHEEK_T"]
for dlt in (0.2, 0.45, 0.7):
    eps = 3 * dlt * tc / (2 * Lc ** 2); g_[f"cheek_{dlt}"] = round(eps * E, 1)
    print(f"    볼을 {dlt} mm 당김 → 뿌리 층 사이 응력 {eps * E:.1f} MPa (반복 허용 14.8, 강도 37)")
R["g"]["cheek_pull_stress_MPa"] = {k: v for k, v in g_.items() if k.startswith("cheek")}
# 열화상 걸쇠(층 안 휨)
Lf = (B.BLK_X1 - 1.5) - B.TH_XB; hf = B.Z_TOP - B.TH_FIN_Z0; dl = B.HOOK + 0.05
eps = 3 * dl * B.FIN_T / (2 * Lf ** 2); I = hf * B.FIN_T ** 3 / 12; P = 3 * E * I * dl / Lf ** 3
ins = 2 * P * (MU + math.tan(math.radians(30))) / (1 - MU * math.tan(math.radians(30)))
R["g"]["thermal_fin"] = dict(L=round(Lf, 2), t=B.FIN_T, h=hf, deflect=dl, strain_pct=round(eps * 100, 2), force_each_N=round(P, 1), insert_force_N=round(ins, 1),
                             stop_strain_pct=round(3 * B.SLIT * B.FIN_T / (2 * Lf ** 2) * 100, 2))
print(f"  열화상 옆 걸쇠: 길이 {Lf:.1f}·두께 {B.FIN_T}·높이 {hf}, 벌어짐 {dl} → 변형률 {eps * 100:.2f} % (층 안, 반복 허용 약 1 %), 걸쇠 하나 {P:.1f} N, 밀어 넣는 힘 약 {ins:.0f} N. 잡는 면 80° → 당겨서는 안 빠짐(걸쇠를 벌려야 빠짐). 안쪽 걸쇠는 귀 벽이 {B.SLIT} 에서 막아 최대 {R['g']['thermal_fin']['stop_strain_pct']} %  {judge('g 열화상 걸쇠', eps < 0.011)}")
# 레이더 걸쇠
Lb = B.LATCH_Y1 - (B.EAR_Y1 - 1.5) ; tb = B.LATCH_X1 - B.LATCH_X0; hb = B.Z_TOP - B.LATCH_Z0; dl = 0.9
eps = 3 * dl * tb / (2 * Lb ** 2); I = hb * tb ** 3 / 12; P = 3 * E * I * dl / Lb ** 3; Iz = tb * hb ** 3 / 12; kz = 3 * E * Iz / Lb ** 3
m_rd = 2.5 / 1000
R["g"]["radar_latch"] = dict(L=round(Lb, 2), t=round(tb, 2), h=round(hb, 2), deflect=dl, strain_pct=round(eps * 100, 2), force_N=round(P, 2), lift_stiffness_N_per_mm=round(kz, 2),
                             lift_at_30g_mm=round(30 * 9.81 * m_rd / kz, 3), travel_stop_strain_pct=round(3 * B.LATCH_TRAVEL * tb / (2 * Lb ** 2) * 100, 2))
print(f"  레이더 위 걸쇠: 길이 {Lb:.1f}·두께 {tb:.1f}·높이 {hb:.1f}, 젖힘 {dl} → 변형률 {eps * 100:.2f} %, 미는 힘 {P:.2f} N. 보드가 위로 30 g 로 치면 걸쇠 들림 {R['g']['radar_latch']['lift_at_30g_mm']} mm (보드 2.5 g)  {judge('g 레이더 걸쇠', eps < 0.011)}")

print("== (h) 출력 자세 서포트(아래를 45° 넘게 보는 면, 판 위 0.3 mm 보다 높은 것)")
n = pr.face_normals; c = pr.triangles_center; z0 = pr.bounds[0][2]
sel = (n[:, 2] < -math.cos(math.radians(45)) - 1e-6) & (c[:, 2] > z0 + 0.3)
by = collections.defaultdict(float)
for z, a in zip(np.round(c[sel, 2], 1), pr.area_faces[sel]): by[float(z)] += float(a)
R["h"] = dict(total_mm2=round(float(pr.area_faces[sel].sum()), 1), by_height=sorted([(z, round(a, 1)) for z, a in by.items() if a > 0.5]))
print(f"  합 {R['h']['total_mm2']} mm², 높이별(출력 높이 mm, mm²): {R['h']['by_height']}")

print("== (i) LIMO 위(지붕 좌표)")
link = np.array(B.g("camera", "LINK_ROOF")); org = link - np.array([B.CAM_FRONT, B.CAM_YC, -B.CAM_ZC])
R["i"] = dict(origin_roof=np.round(org, 1).tolist())
lp = os.path.join(D, "ref", "limo_roof_nocam.stl")
if os.path.exists(lp):
    lt = trimesh.load(lp); LP, _ = trimesh.sample.sample_surface(lt, 3000000, seed=1); KT = cKDTree(LP)
    for nm, m in (("고정대", sad), ("열화상", th), ("레이더", rd)):
        tm = to_t(m.translate([float(x) for x in org])); p, _ = trimesh.sample.sample_surface(tm, 200000, seed=1); p = np.r_[tm.vertices, p]
        d, _ = KT.query(p); k = d.argmin(); R["i"][nm + " LIMO 최소 거리"] = round(float(d[k]), 1)
        print(f"  {nm}: LIMO 몸체(옛 카메라 뺀 공식 메시)까지 최소 {d[k]:.1f} mm at {np.round(p[k], 0).tolist()}")
allt = to_t((sad + th + rd).translate([float(x) for x in org])); top = allt.bounds[1]; R["i"]["top_roof_z"] = round(float(top[2]), 1)
R["i"]["front_roof_x"] = round(float(allt.bounds[1][0]), 1); R["i"]["width"] = round(float(allt.extents[1]), 1)
# 발사대 V2.1 공 길(지붕 좌표): 총구 (23.2, 0, 121.5), 나가는 각 13.70 ± 1.68°, 공 반지름 20
mz = np.array([-25.0, 0, 62.0]) + np.array([62 * math.cos(math.radians(15)) - 45 * math.sin(math.radians(15)), 0, 62 * math.sin(math.radians(15)) + 45 * math.cos(math.radians(15))])
ang = math.radians(13.70 - 3 * 1.68); v = allt.vertices; v = v[np.abs(v[:, 1]) < 60]
gap = (mz[2] + (v[:, 0] - mz[0]) * math.tan(ang)) - 20 / math.cos(ang) - v[:, 2]
R["i"]["ball_path_gap_min"] = round(float(gap.min()), 1)
print(f"  가장 높은 곳 지붕 z {top[2]:.1f}(전선 굽힘 포함), 가장 앞 x {allt.bounds[1][0]:.1f}(LIMO 앞 범퍼 173), 폭 {allt.extents[1]:.1f}")
print(f"  발사대 V2.1 공 아랫면(나가는 각 −3σ)까지 최소 {gap.min():.1f} mm  {judge('i 공 길', gap.min() > 10)}")

print("== (j) 끼움 틈(한쪽, mm)")
J = [("볼 안쪽 면 ↔ 받침대 바깥면", B.S["CL_Y"], "핀 ↔ 홈 0.2~0.3"), ("앞 나사 구멍 Ø%.1f ↔ M3" % B.S["HOLE_D"], (B.S["HOLE_D"] - 3.0) / 2, "핀 ↔ 구멍 0.2~0.3"),
     ("뒤 머리 자리 ↔ 머리 Ø5.5", B.S["HEAD_CL"], "위치 잡는 면(0.15)"), ("너트 창 ↔ 너트 모서리 6.35", B.S["NUT_CL"], "사다 쓰는 부품 0.4"),
     ("렌즈 구멍 Ø%.1f ↔ 렌즈 통 Ø9.30 ± 0.15" % (2 * B.BORE_R), B.S["TH_BORE_CL"], "핀 ↔ 구멍 0.2~0.3"), ("열화상 보드 옆 변 ↔ 걸쇠 벽", B.S["TH_EDGE_CL"], "0.2~0.3"),
     ("열화상 보드 두께 ↔ 걸쇠 턱", 0.0, "쐐기 면이 0 까지 누름(+0.1 까지 흡수)"), ("레이더 보드 옆 변 ↔ 통 벽", B.S["RD_EDGE_CL"], "0.2~0.3"),
     ("레이더 보드 두께 ↔ 홈(앞 0.05 + 뒤 0.25)", B.S["RD_SLOT_CL"], "위 돌기가 0.05, 아래 쐐기가 0.02 까지 좁힘"), ("카메라 끝 ↔ 귀 벽", B.S["EAR_GAP"], "닿지 않는 틈(환기)")]
R["j"] = J
for a, b, c_ in J: print(f"  {a:40s} {b:5.2f}   기준: {c_}")
R["fail"] = FAIL
json.dump(R, open(os.path.join(D, "check_result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print("\n실패 항목:", FAIL if FAIL else "없음")
