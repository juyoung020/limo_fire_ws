"""탁구공 발사대 V3 — Blender 파일 + 그림. cad/asm/ 의 조립 자세 메시(지붕 좌표, mm)를 읽어 장면을 만들고 render/*.png 를 그린다.
실행: blender -b --python blender/make_blend.py        (Blender 4.5 LTS, EEVEE)
모양 자체는 cad/build_v3.py(manifold3d)가 만든다 — 이 파일은 조립·확인·그림용."""
import bpy, os, sys, math, json
from mathutils import Vector, Matrix

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
ASM = os.path.join(ROOT, "cad", "asm"); OUT = os.path.join(ROOT, "render"); os.makedirs(OUT, exist_ok=True)
WS = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws"))
COL = dict(body=(0.80, 0.80, 0.76), sled=(0.86, 0.20, 0.13), lever=(0.13, 0.42, 0.88), sear=(0.95, 0.68, 0.05), sear_pin=(0.25, 0.25, 0.25),
           bumper=(0.12, 0.66, 0.36), bands=(0.45, 0.05, 0.25), servo=(0.10, 0.10, 0.13), hopper=(0.55, 0.65, 0.88), balls=(1.0, 0.85, 0.25), limo=(0.16, 0.18, 0.21))

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.unit_settings.system = "METRIC"; sc.unit_settings.scale_length = 0.001; sc.unit_settings.length_unit = "MILLIMETERS"
def mat(name, rgb, alpha=1.0):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Base Color"].default_value = (*rgb, 1); b.inputs["Roughness"].default_value = 0.55; b.inputs["Alpha"].default_value = alpha
    if alpha < 1: m.blend_method = "BLEND"
    m.diffuse_color = (*rgb, alpha); return m
MAT = {k: mat(k, v) for k, v in COL.items()}
def coll(name, parent=None):
    c = bpy.data.collections.new(name); (parent or sc.collection).children.link(c); return c
def load(path, name, color, c, M=None):
    bpy.ops.wm.stl_import(filepath=path)
    o = bpy.context.selected_objects[0]; o.name = name; o.data.name = name
    if M is not None: o.data.transform(M)
    o.data.materials.append(MAT[color])
    for uc in list(o.users_collection): uc.objects.unlink(o)
    c.objects.link(o); return o

C_static = coll("V3_static"); C_ref = coll("reference"); C_pose = {p: coll(f"pose_{p}") for p in ("rest", "cock", "latch", "trip")}; C_cut = coll("cutaway"); C_print = coll("print_parts")
O = {}
for f, col in (("body", "body"), ("sear_pin", "sear_pin"), ("bumper_L", "bumper"), ("bumper_R", "bumper")):
    O[f] = load(os.path.join(ASM, "static", f + ".stl"), f, col, C_static)
for f, col in (("servo", "servo"), ("hopper_tube", "hopper"), ("hopper_cap", "hopper")):
    O[f] = load(os.path.join(ASM, "static", f + ".stl"), f, col, C_ref)
for f in ("body_cut_y0", "body_cut_y10", "body_print_tabs"):
    O[f] = load(os.path.join(ASM, "static", f + ".stl"), f, "body", C_cut)
limo_p = os.path.join(WS, "sim/mujoco_ball_mvp/assets/limo/limo_base_visual.stl")
if os.path.exists(limo_p):   # AgileX 메시 → 지붕 좌표: z 90° 돌림, base_link 가 지붕 원점보다 14.9 앞, 지붕 윗면 140.5
    O["limo"] = load(limo_p, "limo", "limo", C_ref, Matrix.Translation((14.9, 0, -140.5)) @ Matrix.Rotation(math.radians(90), 4, "Z"))
for p, c in C_pose.items():
    for f, col in (("sled", "sled"), ("lever", "lever"), ("sear", "sear"), ("balls", "balls"), ("bands", "bands")):
        O[f"{p}_{f}"] = load(os.path.join(ASM, p, f + ".stl"), f"{p}_{f}", col, c)
# 출력 자세 부품(옆으로 늘어놓음)
x = 0.0
for f, col in (("print_body_v3", "body"), ("print_sled_v3", "sled"), ("print_lever_v3", "lever"), ("print_sear_v3", "sear"), ("print_bumper_v3", "bumper"), ("print_sear_pin_v3", "sear_pin")):
    o = load(os.path.join(ROOT, "stl", f + ".stl"), f, col, C_print)
    w = o.dimensions.x; o.location = (400 + x + w / 2, 0, 0); x += w + 15; O[f] = o

# ---------- 그림 ----------
cam_d = bpy.data.cameras.new("cam"); cam_d.type = "ORTHO"; cam = bpy.data.objects.new("cam", cam_d); sc.collection.objects.link(cam); sc.camera = cam
for e, en in (((1, 1, 2), 1.6), ((-1, -0.5, 1), 0.9), ((0.3, -1, -0.2), 0.7), ((-0.6, 1, 0.4), 0.7)):
    ld = bpy.data.lights.new("sun", "SUN"); ld.energy = en; lo = bpy.data.objects.new("sun", ld); sc.collection.objects.link(lo)
    lo.rotation_euler = Vector(e).to_track_quat("Z", "Y").to_euler()
sc.world = bpy.data.worlds.new("w"); sc.world.use_nodes = True
sc.world.node_tree.nodes["Background"].inputs[0].default_value = (0.42, 0.43, 0.46, 1); sc.world.node_tree.nodes["Background"].inputs[1].default_value = 1.0
try: sc.render.engine = "BLENDER_EEVEE_NEXT"
except TypeError: sc.render.engine = "BLENDER_EEVEE"
sc.render.resolution_x = 1500; sc.render.resolution_y = 1100; sc.view_settings.view_transform = "Standard"; sc.render.film_transparent = False
sc.render.image_settings.file_format = "PNG"; sc.render.image_settings.color_mode = "RGB"; sc.render.image_settings.color_depth = "8"; sc.render.image_settings.compression = 100
ALL = list(O.values())
def shot(name, show, view, pad=1.06, res=(1500, 1100), box=None):
    """box = ((x0, y0, z0), (x1, y1, z1)): 이 상자(지붕 좌표)가 화면에 꽉 차게(가까이 보기). 없으면 보이는 물체 전체."""
    vis = set(show); bpy.context.view_layer.update()
    for o in ALL: o.hide_render = o not in vis; o.hide_viewport = o not in vis
    if box is None:
        corners = [o.matrix_world @ Vector(c) for o in vis for c in o.bound_box]
    else:
        (x0, y0, z0), (x1, y1, z1) = box; corners = [Vector((x, y, z)) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    mn = Vector((1e9,) * 3); mx = Vector((-1e9,) * 3)
    for w in corners: mn = Vector(map(min, mn, w)); mx = Vector(map(max, mx, w))
    ctr = (mn + mx) / 2; d = Vector(view).normalized()
    cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler(); bpy.context.view_layer.update()
    R = cam.matrix_world.to_3x3(); xs = []; ys = []
    for w0 in corners:
            w = w0 - ctr; xs.append(w.dot(R.col[0])); ys.append(w.dot(R.col[1]))
    wx, wy = max(xs) - min(xs), max(ys) - min(ys); asp = res[0] / res[1]
    cam_d.ortho_scale = max(wx, wy * asp) * pad
    off = R.col[0] * (max(xs) + min(xs)) / 2 + R.col[1] * (max(ys) + min(ys)) / 2
    cam.location = ctr + off + d * 2000; cam_d.clip_start = 1; cam_d.clip_end = 6000
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.render.filepath = os.path.join(OUT, name); bpy.ops.render.render(write_still=True)
def g(*names): return [O[n] for n in names if n in O]
static = g("body", "sear_pin", "bumper_L", "bumper_R"); ref = g("servo", "hopper_tube", "hopper_cap")
pose = lambda p: g(f"{p}_sled", f"{p}_lever", f"{p}_sear", f"{p}_balls", f"{p}_bands")
import json as _json
PP = _json.load(open(os.path.join(ROOT, "cad", "v3_params.json"), encoding="utf-8"))
_c, _s = math.cos(math.radians(PP["PITCH"])), math.sin(math.radians(PP["PITCH"]))
def Wp(x, y, z):   # 발사대 좌표 → 지붕 좌표
    dx, dz = x - PP["AX"][0], z - PP["AX"][1]; return (PP["X_AX"] + dx * _c - dz * _s, y, PP["H_AX"] + dx * _s + dz * _c)
def wbox(p0, p1):  # 발사대 좌표 상자 두 꼭짓점 → 지붕 좌표 상자(여덟 꼭짓점을 싸는)
    cs = [Wp(x, y, z) for x in (p0[0], p1[0]) for y in (p0[1], p1[1]) for z in (p0[2], p1[2])]
    return (tuple(min(c[i] for c in cs) for i in range(3)), tuple(max(c[i] for c in cs) for i in range(3)))
shot("v3_on_limo.png", static + ref + pose("latch") + g("limo"), (1.0, -1.3, 0.8))
shot("v3_iso_left.png", static + ref + pose("latch"), (1.0, -1.2, 0.7))
shot("v3_iso_right.png", static + ref + pose("latch"), (1.0, 1.25, 0.65))
shot("v3_side.png", static + ref + pose("latch"), (0.0, -1.0, 0.0))
shot("v3_rear.png", static + ref + pose("rest"), (-1.0, -0.45, 0.45))
shot("v3_front.png", static + ref + pose("latch"), (1.0, 0.0, 0.15))
shot("v3_bottom.png", static + g("servo"), (0.0, 0.0, -1.0))
shot("v3_top.png", static + g("servo") + pose("rest")[:3] + g("rest_bands"), (0.0, 0.0, 1.0))
inner = lambda p: g("body_cut_y0", "sear_pin", "bumper_R", "hopper_tube") + pose(p)
for p in ("rest", "cock", "latch", "trip"):
    shot(f"v3_cut_{p}.png", inner(p), (0.12, 1.0, 0.12))
shot("v3_cut_lever_lane.png", g("body_cut_y10", "sear_pin", "bumper_R") + pose("cock"), (0.12, 1.0, 0.12))
shot("v3_moving_parts.png", g("sear_pin", "bumper_L", "bumper_R") + pose("latch"), (0.8, -1.0, 0.75))
# 가까이: 걸쇠 축 핀 딸깍 끝(+y 벽 바깥) · 머리(-y) · 완충과 주머니 · 뒤 고리와 떼어내는 이음 · 걸린 걸쇠
spx, spz = PP["SEAR_PIV"]
shot("v3_pin_snap_end.png", g("body", "sear_pin") + pose("latch")[:3], (-0.5, 1.0, 0.55), box=wbox((spx - 14, 14, spz - 12), (spx + 14, 36, spz + 12)))
shot("v3_pin_head.png", g("body", "sear_pin") + pose("latch")[:3], (-0.5, -1.0, 0.55), box=wbox((spx - 14, -36, spz - 12), (spx + 14, -14, spz + 12)))
shot("v3_pin_and_sear.png", g("sear_pin", "latch_sear", "latch_sled", "latch_lever"), (0.35, 1.0, 0.45), box=wbox((spx - 12, -34, spz - 16), (-55, 34, 6)))
shot("v3_bumper_side.png", g("body_cut_y10", "bumper_R", "bumper_L", "rest_sled", "rest_bands"), (0.0, -1.0, 0.0), box=wbox((-40, -40, -48), (24, 0, 32)))
shot("v3_bumper_part.png", g("print_bumper_v3"), (0.0, -0.25, 1.0), res=(1100, 1300))
shot("v3_rear_ring.png", g("body", "servo") + pose("rest")[:3], (-1.0, 0.35, 0.2), box=wbox((-121, -56, -42), (-100, 56, 36)))
shot("v3_rear_print_tabs.png", g("body_print_tabs"), (-1.0, 0.12, 0.30), box=wbox((-121, 10, -18), (-112, 34, 6)))
shot("v3_latch_closeup.png", g("body_cut_y0", "sear_pin", "bumper_R") + pose("latch"), (0.12, 1.0, 0.12), box=wbox((-112, 0, -40), (-40, 0, 12)))
shot("v3_sled.png", g("rest_sled"), (0.9, -1.0, 0.8), res=(1300, 1000))
shot("v3_sled_under.png", g("rest_sled"), (-0.8, -1.0, -0.8), res=(1300, 1000))
shot("v3_print_parts.png", g("print_body_v3", "print_sled_v3", "print_lever_v3", "print_sear_v3", "print_bumper_v3", "print_sear_pin_v3"), (0.5, -1.0, 0.9), res=(1800, 900))
# 저장: 걸림 자세만 보이게
for o in ALL: o.hide_render = False; o.hide_viewport = False
for p, c in C_pose.items(): c.hide_viewport = c.hide_render = (p != "latch")
C_cut.hide_viewport = C_cut.hide_render = True
# 사용자 정의 속성: 치수·검사 요약(파일만 열어도 보이게)
sc["v3_params"] = _json.dumps({k: PP[k] for k in ("DRAW", "OVER", "BAND_FREE", "BAND_SLACK", "LEVER_PARK_DEG", "LEVER_COCK_DEG", "LEVER_TRIP_DEG", "PITCH")})
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(ROOT, "launcher_v3.blend"), compress=True)
print("BLEND_DONE")
