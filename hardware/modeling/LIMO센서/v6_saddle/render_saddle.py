"""blender -b --python render_saddle.py   (먼저 python make_scene.py)
scene/*.stl 을 불러 재질을 입히고 saddle_v6.blend 로 저장한 뒤 그림을 render/raw/ 에 그린다. 좌표 = 받침대 좌표(mm 를 그대로 블렌더 단위로).
글씨·붙이기는 compose_figs.py(PIL)."""
import bpy, math, os, sys
from mathutils import Vector

D = os.path.dirname(os.path.abspath(__file__))
SC = os.path.join(D, "scene"); RAW = os.path.join(D, "render", "raw"); os.makedirs(RAW, exist_ok=True)
RD_C = (-math.sin(math.radians(15)), 0.0, math.cos(math.radians(15)))

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene


def mat(name, rgb, metallic=0.0, rough=0.5, alpha=1.0):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Base Color"].default_value = (*rgb, 1); b.inputs["Metallic"].default_value = metallic; b.inputs["Roughness"].default_value = rough
    b.inputs["Alpha"].default_value = alpha
    m.diffuse_color = (*rgb, alpha)
    if alpha < 1:
        try: m.surface_render_method = "BLENDED"
        except Exception: m.blend_method = "BLEND"
    return m


M = dict(saddle=mat("PLA_red", (0.62, 0.03, 0.025), rough=0.5), limo=mat("limo", (0.03, 0.03, 0.035), rough=0.45),
         alu=mat("aluminium", (0.45, 0.46, 0.48), 0.2, 0.5), cam=mat("camera", (0.60, 0.61, 0.64), 0.2, 0.45), steel=mat("steel", (0.30, 0.30, 0.27), 0.3, 0.4),
         th=mat("thermal", (0.05, 0.38, 0.12)), rd=mat("radar", (0.05, 0.18, 0.62)), key=mat("hexkey", (0.9, 0.55, 0.05), 0.5, 0.4),
         fcam=mat("fov_camera", (1.0, 0.85, 0.1), alpha=0.22), fth=mat("fov_thermal", (1.0, 0.35, 0.05), alpha=0.25), frd=mat("fov_radar", (0.1, 0.5, 1.0), alpha=0.18),
         plate=mat("plate", (0.25, 0.25, 0.27), rough=0.8))
OBJ = {}
for nm, mk in (("limo_nocam", "limo"), ("bracket", "alu"), ("camera", "cam"), ("fasteners_fixed", "steel"), ("screw_front_L", "steel"), ("screw_front_R", "steel"),
               ("saddle", "saddle"), ("thermal", "th"), ("radar", "rd"), ("thermal_board", "th"), ("radar_board", "rd"), ("hexkey_L", "key"),
               ("fov_camera", "fcam"), ("fov_thermal", "fth"), ("fov_radar", "frd"), ("saddle_print", "saddle")):
    p = os.path.join(SC, nm + ".stl")
    if not os.path.exists(p): continue
    bpy.ops.wm.stl_import(filepath=p); o = bpy.context.selected_objects[0]; o.name = nm; o.data.materials.append(M[mk]); OBJ[nm] = o
    if nm == "limo_nocam":                       # 75 만 면 → 5 분의 1 (파일 크기)
        bpy.context.view_layer.objects.active = o; dm = o.modifiers.new("dec", "DECIMATE"); dm.ratio = 0.2; bpy.ops.object.modifier_apply(modifier="dec")
    if nm in ("saddle", "bracket", "camera", "saddle_print", "thermal", "radar", "thermal_board", "radar_board"):
        mod = o.modifiers.new("edge", "EDGE_SPLIT"); mod.split_angle = math.radians(35)
bpy.ops.mesh.primitive_plane_add(size=260); plate = bpy.context.object; plate.name = "print_plate"; plate.data.materials.append(M["plate"]); OBJ["print_plate"] = plate
plate.location = (25, 0, -0.02)

# 빛·배경·카메라
w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True; w.node_tree.nodes["Background"].inputs[0].default_value = (0.86, 0.87, 0.89, 1); w.node_tree.nodes["Background"].inputs[1].default_value = 1.0
for e, en in (((1, 0.6, 2), 2.6), ((-1, 1, 1), 1.3), ((0.3, -1, 0.4), 1.1), ((1, 0.2, -0.3), 0.5)):
    ld = bpy.data.lights.new("sun", "SUN"); ld.energy = en; lo = bpy.data.objects.new("sun", ld); sc.collection.objects.link(lo)
    lo.rotation_euler = Vector(e).to_track_quat("Z", "Y").to_euler()
cd = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cd); sc.collection.objects.link(cam); sc.camera = cam
try: sc.render.engine = "BLENDER_EEVEE_NEXT"
except TypeError: sc.render.engine = "BLENDER_EEVEE"
sc.view_settings.view_transform = "AgX"
try: sc.view_settings.look = "AgX - Medium High Contrast"
except Exception: pass
sc.render.film_transparent = False

for n_ in ("saddle_print", "print_plate", "thermal_board", "radar_board", "hexkey_L"): OBJ[n_].hide_viewport = True; OBJ[n_].hide_render = True
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(D, "saddle_v6.blend"), compress=True)
for n_ in OBJ: OBJ[n_].hide_viewport = False


def shot(name, eye, target, show, ortho=None, lens=50, res=(1500, 1100), move=None):
    for n, o in OBJ.items():
        o.hide_render = n not in show; o.location = (0, 0, 0)
    plate.location = (25, 0, -0.02)
    for n, dv in (move or {}).items(): OBJ[n].location = dv
    eye, target = Vector(eye), Vector(target); d = (target - eye).normalized()
    cam.location = eye; cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    if ortho: cd.type = "ORTHO"; cd.ortho_scale = ortho
    else: cd.type = "PERSP"; cd.lens = lens
    cd.clip_start = 1; cd.clip_end = 5000
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.render.filepath = os.path.join(RAW, name + ".png"); bpy.ops.render.render(write_still=True)


ASM = ["bracket", "camera", "fasteners_fixed", "screw_front_L", "screw_front_R", "saddle", "thermal", "radar"]
# 1 LIMO 위 조립
shot("on_limo_front", (300, 270, 170), (-45, 0, -50), ASM + ["limo_nocam"], lens=42)
shot("on_limo_rear", (-330, 250, 250), (-70, 0, -40), ASM + ["limo_nocam"], lens=45)
shot("on_limo_side", (-70, 600, -30), (-70, 0, -30), ASM + ["limo_nocam"], ortho=400, res=(1500, 900))
# 2 시야
FOV = ["fov_camera", "fov_thermal", "fov_radar"]
shot("fov_top", (60, 0, 600), (60, 0, 0), ASM + FOV, ortho=230, res=(1300, 1300))
shot("fov_side", (60, -600, 5), (60, 0, 5), ASM + FOV, ortho=230, res=(1300, 900))
shot("fov_front", (600, 0, 3), (0, 0, 3), ASM, ortho=165, res=(1500, 760))
shot("fov_persp", (175, -150, 120), (45, -10, 0), ASM + FOV, lens=45)
# 3 나사 자리 확대
shot("screw_closeup", (-34, 150, 46), (3, 42, 7), ["bracket", "camera", "fasteners_fixed", "screw_front_L", "saddle", "hexkey_L", "radar"], lens=60)
shot("screw_side", (2, 400, 6), (2, 0, 6), ["bracket", "fasteners_fixed", "screw_front_L", "saddle"], ortho=62, res=(1300, 1000))
shot("screw_side_bare", (2, 400, 6), (2, 0, 6), ["bracket", "fasteners_fixed", "screw_front_L"], ortho=62, res=(1300, 1000), move={"screw_front_L": (0, -2.4, 0)})
# 4 조립 순서
EYE, TGT = (175, 215, 150), (18, 2, 0)
base = ["bracket", "camera", "fasteners_fixed"]
shot("step1", EYE, TGT, base + ["screw_front_L", "screw_front_R", "hexkey_L"], move={"screw_front_L": (0, 18, 0), "screw_front_R": (0, -18, 0), "hexkey_L": (0, 18, 0)})
shot("step2", EYE, TGT, base + ["saddle"], move={"saddle": (0, 0, 30)})
shot("step3", EYE, TGT, base + ["saddle", "screw_front_L", "screw_front_R", "hexkey_L"], move={"screw_front_L": (0, 9, 0), "screw_front_R": (0, -9, 0), "hexkey_L": (0, 9, 0)})
shot("step4", EYE, TGT, base + ["saddle", "screw_front_L", "screw_front_R", "thermal", "radar"],
     move={"thermal": (-16, 0, 0), "radar": tuple(32 * c for c in RD_C)})
shot("step4_rear", (-95, -150, 95), (25, -45, 8), base + ["saddle", "screw_front_L", "screw_front_R", "thermal"], move={"thermal": (-16, 0, 0)}, lens=60)
shot("step5", EYE, TGT, base + ["saddle", "screw_front_L", "screw_front_R", "thermal", "radar"])
# 5 출력 자세·단품
shot("print_pose", (150, 170, 150), (22, 0, 18), ["saddle_print", "print_plate"], lens=50)
shot("part_front", (170, 110, 90), (22, 0, 5), ["saddle"], lens=60)
shot("part_rear", (-120, -120, 80), (22, 0, 5), ["saddle"], lens=60)
shot("part_under", (120, 90, -110), (22, 0, 5), ["saddle"], lens=60)
shot("part_top", (22, 0, 400), (22, 0, 0), ["saddle"], ortho=150, res=(1300, 1300))
shot("thermal_ear", (-10, -140, 70), (36, -58, 12), ["saddle", "thermal"], lens=70)
shot("radar_ear", (20, 110, 110), (40, 58, 12), ["saddle", "radar"], lens=70)
print("renders done")
