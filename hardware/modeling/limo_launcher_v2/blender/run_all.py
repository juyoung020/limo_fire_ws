"""V2 빌드 → 간섭 검사 → 출력 자세 STL·오버행 → 그림 → .blend. Blender MCP execute_blender_code 로:
    exec(open('<이 파일>').read(), {'__name__': 'v2', 'HERE': '<이 폴더>', 'OUT': '<출력 폴더>'})
또는 blender -b --python run_all.py -- <출력 폴더>"""
import bpy, os, sys, json, math
from mathutils import Matrix, Vector

HERE = globals().get("HERE") or os.path.dirname(os.path.abspath(__file__))
OUT = globals().get("OUT") or (sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "/tmp/launcher_v2_out")
os.environ["V2_OUT"] = OUT
os.environ["V2_HERE"] = HERE
G = {"__name__": "build_v2"}; exec(open(os.path.join(HERE, "build_v2.py")).read(), G)
C = {"__name__": "check_v2"}; exec(open(os.path.join(HERE, "check_v2.py")).read(), C)
Rn = {"__name__": "render_v2"}; exec(open(os.path.join(HERE, "render_v2.py")).read(), Rn)
STL = os.path.join(OUT, "stl"); IMG = os.path.join(OUT, "render"); os.makedirs(STL, exist_ok=True); os.makedirs(IMG, exist_ok=True)
G["OUT"] = STL

parts = G["build"]()
info = parts["info"]
# ---- 간섭 검사 ----
res = C["check"](parts, parts["src"], OUT)
res["v21"] = C["check_v21"](parts, G, OUT)
# 받침 조임 볼트·너트(tools/make_mount_bolt.py, 출력 자세 z 축) → 받침 축 자리(지붕 좌표): 머리는 −y 볼 바깥, 너트는 +y 볼 바깥
STL_DIR = os.path.join(HERE, "..", "stl")
def load_tf(fn, M, name):
    o = G["load_stl"](os.path.join(STL_DIR, fn), name); o.data.transform(M); return o
P = parts["P"]; ax = P @ Vector((G["AX"][0], 0, G["AX"][1]))
hh = 8.0 * 0.7                                                     # 볼트 머리 높이(라이브러리 기본 d x 0.7)
toY = Matrix.Rotation(math.radians(-90), 4, "X")                   # 출력 z → +y
bolt = load_tf("print_mount_bolt8.stl", Matrix.Translation((ax.x, -20.2 - hh, ax.z)) @ toY, "bolt8")
nut = load_tf("print_mount_nut8.stl", Matrix.Translation((ax.x, 20.2, ax.z)) @ toY, "nut8")
res["mount_bolt"] = dict(bolt_vs_mount=C["overlap"](bolt, parts["mount"]), bolt_vs_body=C["overlap"](bolt, parts["body"], Matrix.Identity(4), P),
                         nut_vs_mount=C["overlap"](nut, parts["mount"]), nut_vs_body=C["overlap"](nut, parts["body"], Matrix.Identity(4), P),
                         bolt_vs_limo_tris=None)
# ---- 출력 자세 · 오버행 · STL ----
TF = G
prints = {
    "print_body_v2.stl": (parts["body"], Matrix.Translation((0, 0, -TF["KEEL_Z0"]))),
    "print_mount_v2.stl": (parts["mount"], Matrix.Identity(4)),
    "print_sear_v2.stl": (parts["sear"], TF["TF_SEAR"].inverted()),
    "print_plunger_v2.stl": (parts["plunger"], TF["TF_PLUNGER"].inverted()),
    "print_roller_sear.stl": (parts["rs"], Matrix.Rotation(math.radians(90), 4, "X")),
    "print_roller_lever.stl": (parts["rl"], Matrix.Rotation(math.radians(90), 4, "X")),
    "print_mount_pin6.stl": (parts["p6"], Matrix.Identity(4)),
    "print_lever_v2.stl": (parts["lever_v2"], TF["TF_LEVER_PRINT_TO_SELF"].inverted()),     # 원본과 같은 자세(팔 면을 판에)
    "print_sear_pin_v2.stl": (parts["spin"], Matrix.Identity(4)),
    "print_lever_stub.stl": (parts["stub"], Matrix.Identity(4)),
}
ovh = {}
for fn, (o, M) in prints.items():
    c = o.copy(); c.data = o.data.copy(); bpy.context.scene.collection.objects.link(c); c.data.transform(M)
    ovh[fn] = C["overhang"](c)
    bpy.data.objects.remove(c, do_unlink=True)
    G["export"](o, fn, M)
# 원본 비교(같은 오버행 잣대)
for fn, (o, M) in {"orig_body": (parts["src"]["body"], Matrix.Translation((0, 0, -TF["KEEL_Z0"]))),
                   "orig_sear": (parts["src"]["sear"], TF["TF_SEAR"].inverted()),
                   "orig_plunger": (parts["src"]["plunger"], TF["TF_PLUNGER"].inverted()),
                   "orig_lever_M3": (parts["lever"], TF["TF_LEVER_PRINT_TO_SELF"].inverted())}.items():
    c = o.copy(); c.data = o.data.copy(); bpy.context.scene.collection.objects.link(c); c.data.transform(M)
    ovh[fn] = C["overhang"](c); bpy.data.objects.remove(c, do_unlink=True)
res["overhang_mm2_45deg"] = ovh
json.dump(dict(info=info, check=res), open(os.path.join(OUT, "check_v2.json"), "w"), indent=1, ensure_ascii=False)

# ---- 조립 자세(지붕 좌표)로 놓고 그림 ----
P = parts["P"]
def placed(o, M=Matrix.Identity(4), name=None):
    c = o.copy(); c.data = o.data.copy(); c.name = name or (o.name + "_asm"); bpy.context.scene.collection.objects.link(c)
    c.data.transform(P @ M); return c
pin = parts["pin"]; pin.data.transform(Matrix.Translation((-30.0, 0, -2.5)))   # 원본 핀 출력 자세 → 조립(핀 가운데 출력 z 2.5)
asm = dict(
    body=placed(parts["body"]), sear=placed(parts["sear"]), plunger=placed(parts["plunger"]), pin=placed(pin),
    rsP=placed(parts["rs"], Matrix.Translation((-30.0, 30.8, 0))), rsN=placed(parts["rs"], Matrix.Translation((-30.0, -34.4, 0))),
    rl=placed(parts["rl"], Matrix.Translation((-30.0, 24.9, 0))),
    p8=placed(parts["p8"], Matrix.Translation((TF["AX"][0], -21.2, TF["AX"][1]))), p6=placed(parts["p6"], Matrix.Translation((TF["PIN2"][0], -21.2, TF["PIN2"][1]))))
LP = TF["LEVER_PIV"]
asm["lever"] = placed(parts["lever_v2"], C["lever_pose"](G, 0.0), "lever_asm")
asm["servo"] = placed(parts["servo"], Matrix.Identity(4), "servo_asm")
asm["stub"] = placed(parts["stub"], Matrix.Translation((LP[0], 0, LP[1])), "stub_asm")
asm["spinP"] = placed(parts["spin"], Matrix.Translation((TF["SEAR_PIV"][0], 0, TF["SEAR_PIV"][1])), "spinP_asm")
asm["spinN"] = placed(parts["spin"], Matrix.Translation((TF["SEAR_PIV"][0], 0, TF["SEAR_PIV"][1])) @ Matrix.Scale(-1, 4, (0, 1, 0)), "spinN_asm")
asm["spinN"].data.flip_normals()
mount = parts["mount"]; limo = parts["limo"]
# MuJoCo 장면용 조립 자세 STL(지붕 좌표, mm): 장면 XML 이 0.001 배로 읽는다
ASM = os.path.join(OUT, "asm"); os.makedirs(ASM, exist_ok=True)
for k, o in list(asm.items()) + [("mount", mount)]:
    c = o.copy(); c.data = o.data.copy(); bpy.context.scene.collection.objects.link(c)
    bpy.ops.object.select_all(action="DESELECT"); c.select_set(True); bpy.context.view_layer.objects.active = c
    bpy.ops.wm.stl_export(filepath=os.path.join(ASM, f"asm_{k}.stl"), export_selected_objects=True, ascii_format=False)
    bpy.data.objects.remove(c, do_unlink=True)
COL = dict(body=(0.80, 0.82, 0.85, 1), sear=(0.20, 0.45, 0.85, 1), plunger=(0.95, 0.55, 0.15, 1), pin=(0.3, 0.3, 0.3, 1), lever=(0.85, 0.2, 0.6, 1), servo=(0.12, 0.12, 0.14, 1), stub=(0.9, 0.2, 0.2, 1), spinP=(0.9, 0.2, 0.2, 1), spinN=(0.9, 0.2, 0.2, 1), rsP=(0.1, 0.7, 0.3, 1), rsN=(0.1, 0.7, 0.3, 1),
           rl=(0.1, 0.7, 0.3, 1), p8=(0.9, 0.2, 0.2, 1), p6=(0.9, 0.2, 0.2, 1))
items = [(o, COL[k]) for k, o in asm.items()] + [(mount, (0.35, 0.38, 0.42, 1))]
Rn["render"](items + [(limo, (0.18, 0.2, 0.23, 1))], os.path.join(IMG, "v2_on_limo.png"), view=(1.0, -1.3, 0.8))
Rn["render"](items, os.path.join(IMG, "v2_assembly_iso.png"), view=(0.9, -1.0, 0.7))
Rn["render"](items, os.path.join(IMG, "v2_assembly_rear.png"), view=(-1.0, -0.9, 0.6))
Rn["render"](items, os.path.join(IMG, "v2_side_15deg.png"), view=(0, -1, 0.0))
# 걸쇠·핀·롤러·플런저만(포크 걸쇠가 핀 양쪽을 잡는 모습, 장전 걸림 자리)
held = Matrix.Translation((-45.0 + 0.0, 0, 0))   # 롤러가 걸린 자리: 핀 가운데 -75 = 쉼 -30 에서 -45
hs = [(placed(parts["sear"], name="s2"), COL["sear"]), (placed(parts["plunger"], held, "pl2"), COL["plunger"]), (placed(pin, held, "pin2"), COL["pin"]),
      (placed(parts["rs"], held @ Matrix.Translation((-30.0, 30.8, 0)), "r1"), COL["rsP"]), (placed(parts["rs"], held @ Matrix.Translation((-30.0, -34.4, 0)), "r2"), COL["rsN"]),
      (placed(parts["rl"], held @ Matrix.Translation((-30.0, 24.9, 0)), "r3"), COL["rl"])]
Rn["render"](hs, os.path.join(IMG, "v2_sear_fork_held.png"), view=(-0.7, -1.0, 0.9))
# 망치(플런저) 단면: 원본 vs V2 (y 0 에서 자름)
import bmesh
def cut_half(o, name, dx):
    c = o.copy(); c.data = o.data.copy(); c.name = name; bpy.context.scene.collection.objects.link(c)
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1); bmesh.ops.scale(bm, vec=(300, 100, 300), verts=bm.verts); bmesh.ops.translate(bm, vec=(0, -50, 0), verts=bm.verts)
    me = bpy.data.meshes.new("cut"); bm.to_mesh(me); cut = bpy.data.objects.new("cut", me); bpy.context.scene.collection.objects.link(cut)
    md = c.modifiers.new("b", "BOOLEAN"); md.operation = "DIFFERENCE"; md.object = cut; md.solver = "MANIFOLD"
    bpy.context.view_layer.objects.active = c; bpy.ops.object.modifier_apply(modifier="b"); bpy.data.objects.remove(cut)
    c.data.transform(Matrix.Translation((dx, 0, 0))); return c
a = cut_half(parts["src"]["plunger"], "orig_cut", -60.0); b = cut_half(parts["plunger"], "v2_cut", 0.0)
Rn["render"]([(a, (0.7, 0.7, 0.72, 1)), (b, COL["plunger"])], os.path.join(IMG, "plunger_section_orig_vs_v2.png"), view=(0, -1, 0.0))
Rn["render"]([(placed(mount, Matrix.Identity(4), "m2"), (0.35, 0.38, 0.42, 1))] if False else [(mount, (0.35, 0.38, 0.42, 1))], os.path.join(IMG, "v2_mount.png"), view=(1, -1, 0.9))
# ---- 원본 vs V2 비교 그림 ----
held = Matrix.Translation((-45.0, 0, 0))
src = parts["src"]
def tmp(o, M, name):
    c = o.copy(); c.data = o.data.copy(); c.name = name; bpy.context.scene.collection.objects.link(c); c.data.transform(M); return c
spin_orig = G["cyl_y"]("spin_orig", 2.5, 25.0, TF["LEVER_FLANGE_Y"], TF["SEAR_PIV"][0], TF["SEAR_PIV"][1], n=48)    # 원본 걸쇠 핀(y 25 까지, 외팔)
clip = G["box"]("clipbox", -120.0, -50.0, -60.0, 60.0, -30.0, 30.0)
def clipped(o, name):
    c = tmp(o, Matrix.Identity(4), name); G["boolean"](c, clip, "INTERSECT", keep=True); return c
o_items = [(clipped(src["body"], "cb_o"), (0.8, 0.82, 0.85, 1)), (tmp(src["sear"], Matrix.Identity(4), "cs_o"), COL["sear"]),
           (tmp(pin, held, "cp_o"), COL["pin"]), (tmp(src["plunger"], held, "cpl_o"), COL["plunger"]), (spin_orig, (0.9, 0.2, 0.2, 1)),
           (tmp(parts["lever"], C["lever_pose"](G, 0.0), "clv_o"), COL["lever"])]
v_items = [(clipped(parts["body"], "cb_v"), (0.8, 0.82, 0.85, 1)), (tmp(parts["sear"], Matrix.Identity(4), "cs_v"), COL["sear"]),
           (tmp(pin, held, "cp_v"), COL["pin"]), (tmp(parts["plunger"], held, "cpl_v"), COL["plunger"]),
           (tmp(parts["rs"], held @ Matrix.Translation((-30.0, 30.8, 0)), "crs1"), COL["rsP"]), (tmp(parts["rs"], held @ Matrix.Translation((-30.0, -34.4, 0)), "crs2"), COL["rsN"]),
           (tmp(parts["spin"], Matrix.Translation((TF["SEAR_PIV"][0], 0, TF["SEAR_PIV"][1])), "csp1"), (0.9, 0.2, 0.2, 1)),
           (tmp(parts["spin"], Matrix.Translation((TF["SEAR_PIV"][0], 0, TF["SEAR_PIV"][1])) @ Matrix.Scale(-1, 4, (0, 1, 0)), "csp2"), (0.9, 0.2, 0.2, 1)),
           (tmp(parts["lever_v2"], C["lever_pose"](G, 0.0), "clv_v"), COL["lever"]), (tmp(parts["stub"], Matrix.Translation((LP[0], 0, LP[1])), "cst"), (0.9, 0.2, 0.2, 1))]
for nm, its in (("compare_sear_orig.png", o_items), ("compare_sear_v2.png", v_items)):
    Rn["render"](its, os.path.join(IMG, nm), view=(-0.9, -0.6, 0.75))
    Rn["render"](its, os.path.join(IMG, nm.replace(".png", "_top.png")), view=(-0.05, 0.0, 1.0))
# 레버: 원본(왼쪽) vs V2(오른쪽), 자기 좌표에서 팔 면 쪽으로 봄 + 팔 뿌리 단면(z 2.5)
lo = tmp(parts["lever"], Matrix.Translation((-60.0, 0, 0)), "lev_o"); lv = tmp(parts["lever_v2"], Matrix.Identity(4), "lev_v")
Rn["render"]([(lo, (0.7, 0.7, 0.72, 1)), (lv, COL["lever"])], os.path.join(IMG, "lever_orig_vs_v2.png"), view=(0, 0, -1), up=(0, 1, 0))
bpy.data.objects.remove(clip, do_unlink=True)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "launcher_v2.blend"), compress=True)
print("RUN_ALL", json.dumps(dict(info=info, check=res), ensure_ascii=False))
