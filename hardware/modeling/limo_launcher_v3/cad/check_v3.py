"""탁구공 발사대 V3 — 전체 조립·움직임 겹침 검사(저장소 CLAUDE.md 1·2·4 번).

모든 부품을 조립 자세로 놓고 움직이는 범위를 돌려 가며 겹침 부피(mm³)와 가장 가까운 틈(mm)을 잰다.
짝부품: DS3218(원본 build_launcher.py STEP 실측 덩어리)·원본 공 통/마개 메시·공(지름 40.0~40.55)·LIMO 몸체 메시·원본 받침대.
사용: python cad/check_v3.py  → cad/check_v3.json"""
import os, sys, json, math
import numpy as np, manifold3d as m3, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_v3 as B
P = B.P; D = B.D

def vol(a, b): return float((a ^ b).volume())
def gap(a, b, lim=3.0): return float(a.min_gap(b, lim))
def from_tm(tm):
    return m3.Manifold(m3.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
def unpose(m):
    return m.translate([-B.XAX, 0, -B.HAX]).rotate([0, B.TH, 0]).translate([B.AXL[0], 0, B.AXL[1]])

out = {}
body_W = B.build_body(); body = unpose(body_W)             # 몸통을 발사대 좌표로 되돌려 검사(움직임이 그 좌표에서 간단)
sled0 = B.build_sled(); bumpL = B.build_bumper(1); bumpR = B.build_bumper(-1); pin = B.build_sear_pin()
servo = unpose(B.servo_W())
BACK = P["BACK_MAX"] + 2.3                                  # 장전 각 +2° 까지

# ---- 1. 썰매 ↔ 몸통: 마지막 멈춤(홈 앞끝) ~ 장전 끝 ----
HARD = P["SLOT_X_END"] - P["BAR_X"][1]                      # 날개 앞면이 홈 앞끝에 닿는 썰매 자리(+14)
xs = np.arange(HARD - 0.1, -BACK - 0.01, -1.0)
v = [vol(body, sled0.translate([float(x), 0, 0])) for x in xs]
out["sled_body"] = dict(x_range=[float(xs[0]), float(xs[-1])], step=1.0, max_overlap_mm3=round(max(v), 3), at_x=float(xs[int(np.argmax(v))]),
                        hard_stop_x=HARD, hard_stop_overlap_0_3_past=round(vol(body, sled0.translate([HARD + 0.3, 0, 0])), 2),
                        min_gap_mm={f"x{int(x)}": round(gap(body, sled0.translate([float(x), 0, 0])), 3) for x in (0, -20, -39, -65)})
# 조립: 썰매를 뒤에서 넣는 길(뒤 고리 안으로) — 떼어내는 이음을 잘라 낸 몸통
xi = np.arange(-BACK, -175.01, -2.0)
vi = [vol(body, sled0.translate([float(x), 0, 0])) for x in xi]
out["sled_insert_from_rear"] = dict(x_range=[float(xi[0]), float(xi[-1])], step=2.0, max_overlap_mm3=round(max(vi), 3),
                                    min_gap_in_ring_mm=round(min(gap(body, sled0.translate([float(x), 0, 0]), 2.0) for x in (-80.0, -84.0, -96.0, -100.0)), 3),
                                    with_print_tabs_overlap_mm3=round(max(vol(unpose(B.build_body(tabs=True)), sled0.translate([float(x), 0, 0])) for x in np.arange(-70.0, -125.0, -3.0)), 2),
                                    note="떼어내는 이음(출력용) 2 개를 안 자르면 썰매가 안 들어간다(겹침 > 0 이 맞다)")
# ---- 2. 레버 ↔ 몸통·서보: 발사(-26°) ~ 장전(+89°) ----
qs = np.arange(P["LEVER_TRIP_DEG"] - 2, P["LEVER_COCK_DEG"] + 2.21, 1.0)
v = [vol(body, B.build_lever(float(q))) for q in qs]
vs = [vol(servo, B.build_lever(float(q))) for q in qs[::8]]
out["lever_body"] = dict(q_range=[float(qs[0]), float(qs[-1])], step=1.0, max_overlap_mm3=round(max(v), 3), at_q=float(qs[int(np.argmax(v))]),
                         min_gap_mm={f"q{int(q)}": round(gap(body, B.build_lever(float(q))), 3) for q in (P["LEVER_TRIP_DEG"], 0, 40, P["LEVER_COCK_DEG"])},
                         lever_vs_servo_max_mm3=round(max(vs), 3))
# ---- 3. 걸쇠 ↔ 몸통: 0(걸림) ~ 16°(풀림) ----
ths = np.arange(0, 10.01, 1.0)                              # 쓰는 범위: 장전 중 최대 5.75°, 발사 때 최대 8.75°
v = [vol(body, B.build_sear(float(t), leaf=False)) for t in ths]
out["sear_body"] = dict(th_range=[0, 10], first_touch_deg=next((float(t) for t in np.arange(10, 20.01, 0.5) if vol(body, B.build_sear(float(t), leaf=False)) > 0.05), None), max_overlap_mm3=round(max(v), 3), at_th=float(ths[int(np.argmax(v))]), each=[round(x, 2) for x in v],
                        note="판 용수철은 빼고 잼(용수철은 기둥에 얹혀 휘는 부품). 0° = 멈춤 코가 바닥에 앉은 자리",
                        leaf_on_post_overlap_mm3=round(vol(body, B.build_sear(0.0)), 3), leaf_gap_to_post=round(gap(body, B.build_sear(0.0)), 3))
out["sear_pin"] = dict(pin_vs_body_mm3=round(vol(body, pin), 2), pin_vs_sear_mm3=round(vol(B.build_sear(0), pin), 3),
                       pin_vs_sled_max_mm3=round(max(vol(pin, sled0.translate([float(x), 0, 0])) for x in xs), 3),
                       pin_vs_lever_max_mm3=round(max(vol(pin, B.build_lever(float(q))) for q in qs), 3),
                       gap_pin_body=round(gap(body, B.cyl_y(2.5, -B.PIN_Y + 0.3, B.PIN_Y + 0.2, B.SPX, B.SPZ, 64), 1.0), 3), head_seated_gap=round(gap(body, pin, 1.0), 3), gap_pin_sled_min=round(min(gap(pin, sled0.translate([float(x), 0, 0]), 5.0) for x in (-60, -64, -66, -68.3)), 2),
                       barb_overlap_hole_mm=round(2.5 + B.PIN["barb"] - B.PIN["hole_r"], 2),
                       note="벽 구멍 Ø5.4 / 핀 Ø5.0(한쪽 0.2). +y 끝 딸깍 턱은 벽 바깥에서 구멍보다 한쪽 0.4 mm 크게 벌어져 걸림 → 겹침 0 이어야 함")
# ---- 4. 레버 ↔ 걸쇠 ----
v = [vol(B.build_lever(float(q)), B.build_sear(0)) for q in np.arange(0, P["LEVER_COCK_DEG"] + 2.21, 1.0)]
vc = [vol(B.build_lever(float(q)), B.build_sear(6.0)) for q in np.arange(0, P["LEVER_COCK_DEG"] + 2.21, 1.0)]     # 장전 중 다리가 이빨을 눌러 걸쇠가 6° 내려간 채
out["lever_sear_up"] = dict(q_range=[0, P["LEVER_COCK_DEG"] + 2.2], max_overlap_mm3=round(max(v), 3), max_overlap_sear_cammed_6deg_mm3=round(max(vc), 3))
trip = []
for q in np.arange(0, P["LEVER_TRIP_DEG"] - 2.01, -2.0):       # 발사 쪽: 못이 꼬리를 누름 → 겹침 0 이 되는 걸쇠 각
    th = trip[-1][1] if trip else 0.0
    while vol(B.build_lever(float(q)), B.build_sear(th, leaf=False)) > 0.05 and th < 25: th += 0.25
    trip.append((float(q), th))
out["lever_trip_sear_angle"] = trip
# ---- 5. 썰매 ↔ 걸쇠: 장전 중 다리가 이빨을 누르는 각, 걸린 자리 ----
cam = []
for x in np.arange(0, -BACK - 0.01, -1.0):
    th = 0.0; s = sled0.translate([float(x), 0, 0])
    while vol(s, B.build_sear(th)) > 0.02 and th < 25: th += 0.25
    cam.append((float(x), th))
out["sled_sear_cam"] = dict(max_th=max(t for _, t in cam), at_x=[x for x, t in cam if t == max(t for _, t in cam)][0],
                            th_at_latch_x=dict(cam)[-float(int(P["DRAW"]))] if -float(int(P["DRAW"])) in dict(cam) else None)
G = B.sear_geo()
s_l = sled0.translate([-P["DRAW"], 0, 0])
out["latch"] = dict(overlap_at_latch_mm3=round(vol(s_l, B.build_sear(0)), 4), overlap_1mm_fwd=round(vol(sled0.translate([-P["DRAW"] + 1.0, 0, 0]), B.build_sear(0)), 3),
                    gap_at_latch_mm=round(gap(s_l, B.build_sear(0)), 3), tooth_tip=np.round(G["tip"], 2).tolist(),
                    release_th_deg=next(t for t in np.arange(0, 20, 0.25) if vol(sled0.translate([-P["DRAW"] + 3.0, 0, 0]), B.build_sear(float(t))) < 0.02))
# ---- 6. 썰매 ↔ 레버: 레버가 쉼·발사 자리일 때 썰매 길 전체, 장전 중 ----
v0 = max(vol(sled0.translate([float(x), 0, 0]), B.build_lever(0.0)) for x in np.arange(HARD - 0.1, -P["DRAW"] - 0.01, -1.0))
v1 = max(vol(sled0.translate([float(x), 0, 0]), B.build_lever(float(P["LEVER_TRIP_DEG"]))) for x in np.arange(HARD - 0.1, -P["DRAW"] - 0.01, -1.0))
push = []
for q in np.arange(0, P["LEVER_COCK_DEG"] + 2.21, 2.0):       # 레버 각마다 썰매가 밀려난 자리(겹침 0 이 되는 가장 앞 x)
    lev = B.build_lever(float(q)); x = push[-1][1] if push else 0.0
    while vol(sled0.translate([x, 0, 0]), lev) > 0.05 and x > -80: x -= 0.25
    push.append((float(q), x))
out["sled_lever"] = dict(park_max_overlap_mm3=round(v0, 3), trip_max_overlap_mm3=round(v1, 3), push_curve=push,
                         sled_x_at_cock=push[-2][1], sled_x_at_cock_plus2=push[-1][1], note="레버 각(2° 간격)마다 썰매가 밀려난 자리 — 마지막 두 값이 장전 명령·+2° 일 때")
# ---- 7. 완충·고무줄 걸이 ----
out["bumper"] = dict(bumper_vs_body_mm3=round(vol(body, bumpL) + vol(body, bumpR), 3), gap_bumper_body=round(gap(body, bumpL), 3),
                     sled_rest_vs_bumper_mm3=round(vol(sled0, bumpL) + vol(sled0, bumpR), 3), gap_sled_rest_bumper=round(gap(sled0, bumpL), 3),
                     sled_back_vs_bumper_mm3=round(max(vol(sled0.translate([float(x), 0, 0]), bumpL) for x in (-1, -20, -65)), 3))
# ---- 8. 서보·공 통 ----
tube = from_tm(B.hopper_tube_L()); cap = from_tm(B.hopper_cap_L())
out["servo"] = dict(servo_vs_body_mm3=round(vol(body, servo), 3), gap=round(gap(body, servo, 1.0), 3))
out["hopper"] = dict(tube_vs_body_mm3=round(vol(body, tube), 3), gap=round(gap(body, tube, 1.0), 3), cap_vs_tube_mm3=round(vol(tube, cap), 3))
# ---- 9. 공 길: 떨어지는 길 + 총신(공 지름 40.55 = ITTF 최대) ----
def ball(x, z, r=20.275): return m3.Manifold.sphere(r, 96).translate([x, 0, z])
drop = max(vol(body, ball(P["PORT_CX"], float(z))) for z in np.arange(60, 0.3, -2.0))
bore = [vol(body, ball(float(x), 0.275 * math.sqrt(2) + 0.02)) for x in np.arange(-(P["DRAW"] + P["OVER"]) + 20, 60, 2.0)]   # 큰 공은 V 면에 앉아 0.39 mm 높다
sm = ball(0, 0, 20.0)
out["ball"] = dict(drop_overlap_mm3=round(drop, 3), bore_max_overlap_mm3=round(max(bore), 3),
                   gap_nominal_ball_on_V=round(gap(body, sm.translate([10, 0, 0.05]), 2.0), 3),
                   ball_vs_lever_park_mm3=round(max(vol(B.build_lever(0.0), ball(float(x), 0)) for x in np.arange(-25, 30, 2.0)), 3),
                   gap_ball_lever_park=round(min(gap(B.build_lever(0.0), ball(float(x), 0, 20.0), 6.0) for x in np.arange(-25, 30, 2.0)), 2),
                   ball_vs_sear_mm3=round(max(vol(B.build_sear(0), ball(float(x), 0)) for x in np.arange(-45, 0, 3.0)), 3),
                   ball_vs_bumper_mm3=round(vol(bumpL, ball(0, 0)), 3))
# 장전 끝: 공이 15° 비탈을 굴러 썰매 앞면까지 온다 — 그 자리에서 걸쇠(올라와 있음)·레버와의 겹침
bc = {}
for nm, xf_ in (("cock", -P["BACK_MAX"] - 0.25), ("cock_plus2deg", -P["BACK_MAX"] - 2.75)):
    xb = xf_ + 20.0; x_stop = xb
    while vol(B.build_sear(0), ball(x_stop, 0, 20.0)) > 0.02 and x_stop < xb + 6: x_stop += 0.05       # 걸쇠 비탈에 먼저 닿으면 거기서 멈춤
    bc[nm] = dict(face_x=xf_, ball_x_at_face=round(xb, 2), overlap_sear_if_at_face_mm3=round(vol(B.build_sear(0), ball(xb, 0, 20.0)), 2), ball_rests_at_x=round(x_stop, 2),
                  gap_to_face_mm=round(x_stop - xb, 2), ball_vs_lever_mm3=round(vol(B.build_lever(float(P["LEVER_COCK_DEG"])), ball(x_stop, 0, 20.0)), 3))
out["ball_at_cock"] = dict(**bc, note="장전 끝에서 공은 썰매 앞면 또는 그 0~2.5 mm 앞 걸쇠 비탈 끝에 얹힌다(걸쇠 용수철 5 N·mm 는 공 무게로 안 눌림). 레버가 돌아오며 썰매가 걸림 자리로 나오면 앞면이 공을 밀어 걸쇠 앞을 벗어난다 — 쏘는 자리(걸림)에서는 겹침 0")
# 고무줄 고리 길이: 원본(Ø6 핀 두 개, 가운데 사이 31.7 에서 힘 0) 과 같은 고리가 V3 걸이에서 늘어나는 양
P0 = 2 * P["BAND_FREE_PIN"] + math.pi * 6.0
out["band_loop"] = dict(loop_free_mm=round(P0, 2), stretch_per_side_mm={nm: round((B.band_loop_len(float(x)) - P0) / 2, 2) for nm, x in (("rest", 0.0), ("first_pull", -P["BAND_SLACK"]), ("latch", -P["DRAW"]), ("cock", -P["BACK_MAX"]))},
                        sim_uses={nm: round(P["HOOK_X"] - (P["SEAT_X"] + x) - P["BAND_FREE"], 2) for nm, x in (("rest", 0.0), ("first_pull", -P["BAND_SLACK"]), ("latch", -P["DRAW"]), ("cock", -P["BACK_MAX"]))},
                        note="음수 = 느슨. 시뮬의 늘어남(가운데 사이 거리 - 29.10)과 0.1 mm 안에서 같아야 한다")
# 걸린 자리: 쏠 공(앞면에 붙음) ↔ 위 공(썰매 윗면·공 통 벽에 얹힘) 사이 틈
xf = -P["DRAW"]; b1 = np.array([xf + 20.0, 0.0])
s_l2 = sled0.translate([xf, 0, 0]); best = None
for dxc in (-0.8, 0.0, 0.8):                                     # 공 통 안에서 앞뒤로 0.8 까지 놀 수 있다
    xc = P["PORT_CX"] + dxc; z = 60.0
    while vol(s_l2, ball(xc, z, 20.0)) < 0.01 and z > 0: z -= 0.05
    d = math.hypot(xc - b1[0], z + 0.05 - b1[1]) - 40.0
    best = d if best is None else min(best, d)
out["stack_isolation"] = dict(gap_shot_ball_to_stack_ball_mm=round(best, 2), note="공 지름 40.0 기준, 40.55 면 0.55 줄어듦")
# ---- 10. LIMO: 메시 표면 점이 부품 안에 들어온 수(원본 받침대와 같은 잣대) ----
ws = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws"))
limo = trimesh.load(os.path.join(ws, "sim/mujoco_ball_mvp/assets/limo/limo_base_visual.stl"))
np.random.seed(1); pts, _ = trimesh.sample.sample_surface(limo, 300000)
pw = np.c_[-pts[:, 1] + 14.9, pts[:, 0], pts[:, 2] - 140.5]      # AgileX 메시 → 지붕 좌표(z 90° 돌림, base_link 14.9 앞, 지붕 윗면 140.5)
def inside_count(tm, pts):
    bb = tm.bounds; sel = np.all((pts > bb[0]) & (pts < bb[1]), axis=1)
    return int(tm.contains(pts[sel]).sum()) if sel.any() else 0
body_tm = B.to_t(body_W); cradle = trimesh.load(os.path.join(ws, "sim/mujoco_ball_mvp/assets/actual_launcher/roof_cradle.stl"))
moving = [B.pose_tm(B.to_t(m)) for m in (sled0.translate([-BACK, 0, 0]), B.build_lever(float(P["LEVER_COCK_DEG"] + 2)), B.build_lever(float(P["LEVER_TRIP_DEG"])), B.build_sear(14.0), bumpL, bumpR)]
out["limo"] = dict(points=len(pw), inside_body=inside_count(body_tm, pw), inside_original_cradle=inside_count(cradle, pw),
                   inside_moving_parts=sum(inside_count(t, pw) for t in moving), inside_servo=inside_count(B.to_t(B.servo_W()), pw),
                   inside_body_max_z=float(max([p[2] for p in pw[np.all((pw > body_tm.bounds[0]) & (pw < body_tm.bounds[1]), axis=1)][body_tm.contains(pw[np.all((pw > body_tm.bounds[0]) & (pw < body_tm.bounds[1]), axis=1)])]] or [0])),
                   inside_cradle_max_z=float(max([p[2] for p in pw[np.all((pw > cradle.bounds[0]) & (pw < cradle.bounds[1]), axis=1)][cradle.contains(pw[np.all((pw > cradle.bounds[0]) & (pw < cradle.bounds[1]), axis=1)])]] or [0])),
                   note="몸통 안에 든 LIMO 표면 점은 모두 z 5.03 아래(메시의 지붕 판이 가정한 지붕 면 140.5 보다 최대 5 mm 높게 그려진 띠) — 원본 받침대도 같은 띠가 같은 높이까지 잡힌다. 그 위로는 0",
                   body_min_z_behind_x_m70=float(body_tm.vertices[body_tm.vertices[:, 0] < -70.5][:, 2].min()),
                   limo_max_z_under_rear=float(pw[(pw[:, 0] < -70.5) & (pw[:, 0] > body_tm.bounds[0][0]) & (np.abs(pw[:, 1]) < 52)][:, 2].max()))
# 지붕 면(z ≤ 6)을 뺀 LIMO 표면(안테나·화면·뒤 턱)까지 가장 가까운 거리
np.random.seed(2); pts2, _ = trimesh.sample.sample_surface(limo, 600000)
pw2 = np.c_[-pts2[:, 1] + 14.9, pts2[:, 0], pts2[:, 2] - 140.5]; pw2 = pw2[pw2[:, 2] > 6.0]
near_parts = {"몸통": body_tm, "썰매(쉼)": B.pose_tm(B.to_t(sled0)), "썰매(장전 끝+2°)": B.pose_tm(B.to_t(sled0.translate([-BACK, 0, 0]))), "완충 L": B.pose_tm(B.to_t(bumpL)), "완충 R": B.pose_tm(B.to_t(bumpR)),
              "서보": B.to_t(B.servo_W()), "공 통": B.pose_tm(B.hopper_tube_L()), "레버(장전)": B.pose_tm(B.to_t(B.build_lever(float(P["LEVER_COCK_DEG"] + 2)))), "레버(발사)": B.pose_tm(B.to_t(B.build_lever(float(P["LEVER_TRIP_DEG"]))))}
clr = {}
for nm_, tm_ in near_parts.items():
    bb = tm_.bounds; q = pw2[np.all((pw2 > bb[0] - 25) & (pw2 < bb[1] + 25), axis=1)]
    clr[nm_] = None if len(q) == 0 else round(float(trimesh.proximity.closest_point(tm_, q)[1].min()), 1)
out["limo_clearance_mm_above_roof"] = dict(clr, note="지붕 면(z ≤ 6)을 뺀 LIMO 표면 점(안테나·화면·뒤 턱)까지 가장 가까운 거리. None = 25 mm 안에 없음")
# ---- 11. 밑면 나사 구멍: 원본 받침대 메시와 대조 ----
def holes_at(mesh, z):
    from shapely.geometry import Polygon as SP
    sec = mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1]); p2, T = sec.to_2D(); res = []
    for poly in p2.polygons_full:
        for it in poly.interiors:
            c = np.array(it.coords); c3 = trimesh.transform_points(np.c_[c, np.zeros(len(c))], T)
            ext = c3.max(0) - c3.min(0)
            if max(ext[0], ext[1]) < 4.5:
                res.append((round(float((c3[:, 0].max() + c3[:, 0].min()) / 2), 2), round(float((c3[:, 1].max() + c3[:, 1].min()) / 2), 2), round(float(max(ext[0], ext[1])), 2), round(float(2 * math.sqrt(SP(c).area / math.pi)), 2)))
    return sorted(res)
out["roof_holes"] = dict(v3=holes_at(body_tm, 1.5), original_cradle=holes_at(cradle, 1.5), columns="x, y, 가장 긴 지름, 넓이로 본 지름 (mm, 지붕 좌표)",
                         note="원본의 (-32.5,-26)·(-5,-36) 두 구멍은 각도 서보 주머니에 일부 깎여 있다(넓이 지름 3.31·2.84) — 설계 지름은 8 곳 모두 3.4")
# ---- 12. 끼움 틈(가장 가까운 거리로 실측) ----
ly = P["LAND_Y"]
out["fits"] = {
    "썰매 옆 받침 ↔ 옆벽 안쪽 면(좌우 안내)": round(P["SIDE"] - ly, 3),
    "썰매 판 ↔ 홈 아래·위(위아래)": [round(P["PLATE_Z"][0] - P["SLOT_Z"][0], 3), round(P["SLOT_Z"][1] - P["PLATE_Z"][1], 3)],
    "썰매 ↔ 몸통 가장 가까운 틈(쉼, 실측)": out["sled_body"]["min_gap_mm"]["x0"],
    "걸쇠 축 핀 Ø5 ↔ 걸쇠 구멍 Ø5.5": 0.25, "걸쇠 축 핀 ↔ 몸통 구멍 Ø5.4(실측)": out["sear_pin"]["gap_pin_body"],
    "걸쇠 ↔ 안쪽 받침(옆)": 0.3,
    "완충 꽂이 ↔ 주머니(실측)": out["bumper"]["gap_bumper_body"], "완충 딸깍 턱 ↔ 주머니 홈(걸리는 깊이)": round(B.BUMP["det"] - B.BUMP["fit"], 2),
    "걸쇠 축 핀 딸깍 턱 ↔ 벽 구멍(걸리는 깊이, 한쪽)": out["sear_pin"]["barb_overlap_hole_mm"], "걸쇠 축 핀 축 방향 놀이": B.PIN["axial"],
    "썰매 ↔ 뒤 고리(조립 때 지나감, 실측)": out["sled_insert_from_rear"]["min_gap_in_ring_mm"],
    "서보 몸통 ↔ 서보 자리(설계: 옆 0.4, 천장 +0.6 = 수평 다리 처짐 몫)": [0.4, 1.0], "서보 플랜지 ↔ 받침 면": "맞닿음(나사로 조임)",
    "공 통 소켓 ↔ 몸통 통(실측)": out["hopper"]["gap"],
    "공(40.0) ↔ 통로(위·옆, 한쪽)": 0.8, "공 ↔ 공 통 구멍(한쪽)": 0.8,
    "레버 ↔ 가운데 길 벽(실측, 쉼)": out["lever_body"]["min_gap_mm"]["q0"],
}
json.dump(out, open(os.path.join(D, "check_v3.json"), "w"), ensure_ascii=False, indent=1)
print(json.dumps(out, ensure_ascii=False, indent=1))
