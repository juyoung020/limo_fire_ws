"""탁구공 발사대 V2 — 지금 실물 발사기(actual_launcher STL)를 바탕으로 고친 판. Blender 4.5 bpy(불리언 = Manifold 풀이기).

실행: Blender MCP(execute_blender_code 로 exec) 또는  blender -b --python build_v2.py -- <out_dir>
좌표: 발사대 자기 좌표(x 총신 앞, y 왼(+y 레버·서보 쪽), z 총신에 수직 위, mm, 총신 축 z 0, 플런저가 쉴 때 앞면 x 0) — 원본 build_launcher.py 와 같음.
     지붕 좌표(받침): 지붕 M3 구멍 65x52 사각형 가운데 지붕 윗면, x 앞, z 위. 발사대 → 지붕: Ry(-15°)(p - AX) + (X_AX, 0, H_AX).

바꾼 것(지금 → V2)
 1. 상하각 조절(받침대 + 각도 서보 자리 + 축 핀 1개) → 고정 받침 print_mount_v2: 몸통 축받이 밑면이 15° 경사 받침면에 통째로 앉고
    핀 두 개(기존 축 구멍 Ø8 + 새 구멍 Ø6)로 잡는다. 지붕 나사 구멍·환기창은 원래 받침대와 같다(원래 받침대 바닥판을 그대로 잘라 씀).
 2. 걸쇠 한쪽(+y) → 양쪽(포크) print_sear_v2: 원래 걸쇠 + 거울 복사(-y) + 총신 뒤 다리. 핀 양쪽 끝을 같이 잡아 놓는다.
    몸통에 -y 걸쇠 받침(원래 +y 받침을 거울 복사) + 아래 보강판을 더했다.
 3. 핀 롤러: 걸쇠 층 print_roller_sear(Ø9, 2개) + 레버 층 print_roller_lever(Ø10, v5 와 같은 치수). 미끄럼 → 구름.
    걸림면은 원본 자리 그대로(롤러 가운데 -75 에 걸림), 걸쇠 팔 윗면을 1.5 mm 내려 롤러와 1 mm 틈.
    (원뿔 앞면은 시뮬에서 흩어짐을 키워 뺐다 — README 참고)
 4. 플런저(망치) print_plunger_v2: 원본 모양(평평한 앞면) 그대로 + 앞판 뒤 벽 1.6 mm 덧벽 + 앞판-벽 모서리 2 mm 모따기.
 5. (V2.1) 멈춤 면 넓히기: 홈 앞끝 벽을 바깥으로 두껍게 + 귀 앞쪽을 바깥으로 — 고무판 없이(1 차의 고무판 주머니는 뺌).
"""
import bpy, bmesh, math, os, sys, json
from mathutils import Matrix, Vector

REPO = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws"))   # 원본 메시: juyoung020/limo_fire_ws (sim/mujoco_ball_mvp/assets)
ACT = os.path.join(REPO, "sim/mujoco_ball_mvp/assets/actual_launcher")
V5 = os.path.join(REPO, "hardware/modeling/탁구공발사대/v5/stl")
LIMO = os.path.join(REPO, "sim/mujoco_ball_mvp/assets/limo")
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
OUT = argv[0] if argv else os.environ.get("V2_OUT", "/tmp/launcher_v2_out")
HERE_DIR = os.environ.get("V2_HERE", "")
os.makedirs(OUT, exist_ok=True)

# ---------------- 치수 (원본 build_launcher.py / build_cradle.py / params.json) ----------------
BORE_R, WALL = 20.8, 2.4
BARREL_R = BORE_R + WALL
KEEL_Z0 = -56.0
AX = (-40.0, -45.0); X_AX, H_AX = -25.0, 62.0; THETA = 15.0
SEAR_PIV = (-100.0, 2.0)
LUG_C = -1.6; SLOT_W = 6.6
PIN_REST = -30.0
PIN2 = (-60.0, -48.0, 3.2)          # 새 받침 핀 구멍 (x, z, 반지름 = Ø6 핀 + 0.2)
AXLE_HOLE_R = 4.2                    # 기존 축 구멍(Ø8 핀 + 0.2)
BUMPER_T = 3.0                       # 완충 고무판 두께(홈 끝을 이만큼 판다)
SEAR_PIN_R = 2.5                     # 걸쇠 축 핀 Ø5 (원본)
LEVER_PIV = (-57.0, 48.0)            # 레버(서보) 축 (x, z) — 원본 build_launcher.py
LEVER_REST_DEG = -50.0; LEVER_LEN = 57.0; LEVER_W = 9.0; LEVER_T = 5.0
LEVER_HUB_R = 16.0                   # 레버 허브 반지름 12.5 → 16
LEVER_W_V2 = 13.0                    # 레버 팔 폭 9 → 13 (미는 면 반대쪽으로만 넓힘) — 고무줄 1.5 배 장전에서 팔 뿌리 반복 안전율 2 이상
STUB_R = 3.3                         # 레버 받침 축 Ø6.6 (기둥에 꽉, 레버 허브 Ø7 구멍과 0.2 틈)
LEVER_FLANGE_Y = 49.9                # 서보 플랜지 윗면 y (원본: 29.6 + 받침 4.2 + 혼 1.6 + 축 끝 14.5)
# DS3218MG 치수: 원본 build_launcher.py SERVO_L (공개 STEP 실측), DSSERVO DS3225 공식 도면(같은 몸체)과 구멍 49.5x10·플랜지 54.5·아래 27.7 일치
SERVO_L = dict(body_l=40.1, body_w=20.1, flange_l=54.7, flange_t=3.2, case_top=9.5, spline_end=14.5, below_h=27.7, shaft_off=10.4, horn_r=10.0)
HORN_TOP, HORN_T = 1.6, 3.0
# 레버 자기 좌표 ↔ 출력·발사대 (원본 build_lever: 자기 x-y = 발사대 x-z, z 0~5 = y 29.6→24.6, 출력은 x 축으로 180° 뒤집어 바닥으로)
TF_LEVER_PRINT_TO_SELF = Matrix(((1, 0, 0, 0), (0, -1, 0, 0), (0, 0, -1, 5.0), (0, 0, 0, 1)))
TF_LEVER_SELF_TO_L = Matrix(((1, 0, 0, LEVER_PIV[0]), (0, 0, -1, 29.6), (0, 1, 0, LEVER_PIV[1]), (0, 0, 0, 1)))

# ---------------- 도우미 ----------------
def clear():
    bpy.ops.object.select_all(action="SELECT"); bpy.ops.object.delete()
    for m in list(bpy.data.meshes): bpy.data.meshes.remove(m)

def link(obj):
    bpy.context.scene.collection.objects.link(obj); return obj

def mesh_obj(name, bm):
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    return link(bpy.data.objects.new(name, me))

def box(name, x0, x1, y0, y1, z0, z1):
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(x1 - x0, y1 - y0, z1 - z0), verts=bm.verts)
    bmesh.ops.translate(bm, vec=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), verts=bm.verts)
    return mesh_obj(name, bm)

def cyl(name, r, a0, a1, axis="x", c=(0, 0), n=96, r2=None):
    """축 방향 원기둥(또는 r2 를 주면 원뿔대). axis 위 a0~a1, 나머지 두 좌표 = c."""
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=n, radius1=r, radius2=r if r2 is None else r2, depth=a1 - a0)
    bmesh.ops.translate(bm, vec=(0, 0, (a0 + a1) / 2), verts=bm.verts)
    o = mesh_obj(name, bm)
    if axis == "x": o.matrix_world = Matrix(((0, 0, 1, 0), (0, 1, 0, c[0]), (-1, 0, 0, c[1]), (0, 0, 0, 1))) @ Matrix.Identity(4)
    elif axis == "y": o.matrix_world = Matrix(((1, 0, 0, c[0]), (0, 0, 1, 0), (0, -1, 0, c[1]), (0, 0, 0, 1)))
    else: o.matrix_world = Matrix.Translation((c[0], c[1], 0))
    apply_tf(o)
    return o

def cyl_x(name, r, x0, x1, y=0.0, z=0.0, n=96, r2=None):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=n, radius1=r, radius2=r if r2 is None else r2, depth=x1 - x0)
    # 원뿔 축(z) → x: z 축을 x 로 돌림
    bmesh.ops.rotate(bm, verts=bm.verts, cent=(0, 0, 0), matrix=Matrix.Rotation(math.radians(90), 3, "Y"))
    bmesh.ops.translate(bm, vec=((x0 + x1) / 2, y, z), verts=bm.verts)
    return mesh_obj(name, bm)

def cyl_y(name, r, y0, y1, x=0.0, z=0.0, n=64, tear=False):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=n, radius1=r, radius2=r, depth=y1 - y0)
    bmesh.ops.rotate(bm, verts=bm.verts, cent=(0, 0, 0), matrix=Matrix.Rotation(math.radians(-90), 3, "X"))
    bmesh.ops.translate(bm, vec=(x, (y0 + y1) / 2, z), verts=bm.verts)
    o = mesh_obj(name, bm)
    if tear:      # 위로 45° 지붕(눈물방울): 옆으로 뚫는 구멍 천장 서포트 없음
        t = box(name + "_t", x - r * math.sqrt(0.5), x + r * math.sqrt(0.5), y0, y1, z, z + r * math.sqrt(0.5))
        t.rotation_euler = (0, math.radians(45), 0); t.location = (x, (y0 + y1) / 2, z);
        bm2 = bmesh.new(); s = r * math.sqrt(0.5)
        bmesh.ops.create_cube(bm2, size=1.0); bmesh.ops.scale(bm2, vec=(2 * s, y1 - y0, 2 * s), verts=bm2.verts)
        bmesh.ops.rotate(bm2, verts=bm2.verts, cent=(0, 0, 0), matrix=Matrix.Rotation(math.radians(45), 3, "Y"))
        bmesh.ops.translate(bm2, vec=(x, (y0 + y1) / 2, z), verts=bm2.verts)
        bpy.data.objects.remove(t)
        t2 = mesh_obj(name + "_t2", bm2); boolean(o, t2, "UNION")
    return o

def cyl_z(name, r, z0, z1, x=0.0, y=0.0, n=64):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=n, radius1=r, radius2=r, depth=z1 - z0)
    bmesh.ops.translate(bm, vec=(x, y, (z0 + z1) / 2), verts=bm.verts)
    return mesh_obj(name, bm)

def apply_tf(o):
    o.data.transform(o.matrix_world); o.matrix_world = Matrix.Identity(4)

def boolean(a, b, op, keep=False):
    md = a.modifiers.new("b", "BOOLEAN"); md.operation = op; md.object = b; md.solver = "MANIFOLD"
    bpy.context.view_layer.objects.active = a
    bpy.ops.object.modifier_apply(modifier=md.name)
    if not keep: bpy.data.objects.remove(b, do_unlink=True)
    return a

def dup(o, name):
    c = o.copy(); c.data = o.data.copy(); c.name = name; return link(c)

def weld(o, dist=1e-4):
    """STL 은 삼각형 낱개라 꼭짓점이 겹쳐 있다 → 합쳐 닫힌 몸으로(불리언 입력은 닫힌 몸이어야 함), 넓이 0 면 지움."""
    bm = bmesh.new(); bm.from_mesh(o.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=dist)
    bmesh.ops.dissolve_degenerate(bm, dist=dist, edges=bm.edges)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(o.data); bm.free(); return o

def drop_islands(o, min_vol=20.0):
    """떨어진 작은 조각(불리언 찌꺼기, 부피 min_vol mm³ 미만) 지우기."""
    bm = bmesh.new(); bm.from_mesh(o.data); bm.faces.ensure_lookup_table()
    seen = set(); kill = []
    for f in bm.faces:
        if f.index in seen: continue
        stack = [f]; isl = []
        seen.add(f.index)
        while stack:
            g = stack.pop(); isl.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if h.index not in seen:
                        seen.add(h.index); stack.append(h)
        v = abs(sum((g.verts[0].co.dot(g.verts[1].co.cross(g.verts[2].co)) for g in isl if len(g.verts) == 3), 0.0) / 6.0)
        if v < min_vol: kill += isl
    bmesh.ops.delete(bm, geom=list(set(kill)), context="FACES")
    bm.to_mesh(o.data); bm.free(); return o

def load_stl(path, name):
    bpy.ops.wm.stl_import(filepath=path)
    o = bpy.context.selected_objects[0]; o.name = name; return weld(o)

def mirror_y(o):
    o.data.transform(Matrix.Scale(-1, 4, (0, 1, 0))); o.data.flip_normals(); return o

def volume(o):
    bm = bmesh.new(); bm.from_mesh(o.data); v = bm.calc_volume(signed=True); bm.free(); return abs(v)

def export(o, fname, print_tf=None):
    """print_tf: 출력 자세 행렬(없으면 조립 좌표 그대로). 바닥을 z 0 에 내림."""
    c = dup(o, o.name + "_exp")
    if print_tf is not None: c.data.transform(print_tf)
    bm = bmesh.new(); bm.from_mesh(c.data); bmesh.ops.triangulate(bm, faces=bm.faces); bm.to_mesh(c.data); bm.free()
    weld(c); drop_islands(c)
    zmin = min(v.co.z for v in c.data.vertices); c.data.transform(Matrix.Translation((0, 0, -zmin)))
    bpy.ops.object.select_all(action="DESELECT"); c.select_set(True); bpy.context.view_layer.objects.active = c
    bpy.ops.wm.stl_export(filepath=os.path.join(OUT, fname), export_selected_objects=True, ascii_format=False)
    bpy.data.objects.remove(c, do_unlink=True)

# 원본 출력 자세 → 발사대 자기 좌표 (각 부품 STL 의 바닥 자세를 원본 스크립트에서 역산)
TF_BODY = Matrix.Translation((0, 0, KEEL_Z0))                                       # 몸통: 축받이 밑면(z -56)이 바닥
TF_SEAR = Matrix(((1, 0, 0, 0), (0, 0, -1, 34.6), (0, 1, 0, 0), (0, 0, 0, 1)))     # 걸쇠: 이빨 층 면(y 34.6)이 바닥
TF_PLUNGER = Matrix(((0, 0, -1, 0), (0, 1, 0, 0), (1, 0, 0, 0), (0, 0, 0, 1)))     # 플런저: 앞면(x 0)이 바닥, 축 = 출력 z

def pose_launcher_to_roof():
    th = math.radians(THETA)
    R = Matrix.Rotation(-th, 4, "Y")       # Ry(-θ) 는 Blender 오른손 기준 +θ 가 총구를 내리므로 부호 확인: 아래 검사
    return Matrix.Translation((X_AX, 0, H_AX)) @ Matrix.Rotation(th, 4, Vector((0, -1, 0))) @ Matrix.Translation((-AX[0], 0, -AX[1]))

def build():
    clear()
    # ---- 원본 메시 ----
    body = load_stl(os.path.join(ACT, "print_body.stl"), "body_v2"); body.data.transform(TF_BODY)
    sear0 = load_stl(os.path.join(ACT, "print_sear.stl"), "sear_src"); sear0.data.transform(TF_SEAR)
    cradle = load_stl(os.path.join(ACT, "roof_cradle.stl"), "cradle_src")
    plunger0 = load_stl(os.path.join(ACT, "print_plunger.stl"), "plunger_src"); plunger0.data.transform(TF_PLUNGER)
    src = dict(body=dup(body, "body_orig"), sear=dup(sear0, "sear_orig"), plunger=dup(plunger0, "plunger_orig"))
    limo = load_stl(os.path.join(LIMO, "limo_base_visual.stl"), "limo")
    # LIMO 메시(AgileX limo_description, 바닥 원점) → 지붕 좌표: z 90° 돌림, base_link 가 지붕 원점보다 14.9 앞, 지붕 윗면 140.5
    limo.data.transform(Matrix.Translation((14.9, 0, -140.5)) @ Matrix.Rotation(math.radians(90), 4, "Z"))
    info = dict(src_volumes_cm3=dict(body=volume(body) / 1000, sear=volume(sear0) / 1000, plunger=volume(plunger0) / 1000, cradle=volume(cradle) / 1000))

    # ---- 1) 몸통 V2 ----
    # -y 걸쇠 받침: +y 쪽 걸쇠 축 받침·멈춤 턱·벽 뒤 연장 부분을 잘라 거울 복사
    part = dup(body, "mir_src"); keep = box("keep", -113.0, -76.0, 24.0, 51.0, -30.0, 16.0)
    boolean(part, keep, "INTERSECT"); mirror_y(part)
    boolean(body, part, "UNION")
    # 아래 보강판: -y 받침 벽 → 총신 밑(총신 뒤쪽, 축받이 뒤)
    web = box("web", -104.0, -80.0, -50.0, 10.0, -30.0, -21.5)
    web2 = box("web2", -104.0, -80.0, -50.0, -44.0, -30.0, -15.0); boolean(web, web2, "UNION")
    boolean(body, web, "UNION")
    # 새 받침 핀 구멍 Ø6.4 (y 방향, 위로 눈물방울)
    h2 = cyl_y("pin2hole", PIN2[2], -20.0, 20.0, PIN2[0], PIN2[1], tear=True); boolean(body, h2, "DIFFERENCE")
    # V2.1 축 구멍을 −y 끝까지 뚫음(원본은 +y 쪽만 — −y 면에는 각도 서보 혼이 붙었다): 받침 조임 볼트 M8 이 지나감
    boolean(body, cyl_y("axlethru", AXLE_HOLE_R, -20.0, 20.0, AX[0], AX[1], tear=True), "DIFFERENCE")
    # V2.1 멈춤 면 넓히기(고무판 없이): 홈 앞끝 45° 면(x + |y| = LUG_C) 앞의 총신 벽을 |y| 24.4 까지 바깥으로 두껍게 하고
    #   플런저 귀 앞쪽도 |y| 24.2 까지 늘려 닿는 면을 20.4 → 약 29 mm² 로. (V2 1 차의 고무판 주머니는 뺌 — 철물 확인 전)
    def face_frame(s_, ycen):
        fp = Vector((LUG_C - ycen, s_ * ycen, 0.0))
        n = Vector((1, s_, 0)).normalized(); t = Vector((-s_, 1, 0)).normalized()
        return Matrix(((n.x, t.x, 0, fp.x), (n.y, t.y, 0, fp.y), (0, 0, 1, 0), (0, 0, 0, 1)))
    for s in (1, -1):
        bb = box(f"stopboss{s}", 0.0, 6.0, -3.0, 3.0, -4.5, 4.5); bb.data.transform(face_frame(s, 23.2))
        yl0, yl1 = (22.0, 24.4) if s > 0 else (-24.4, -22.0)
        boolean(bb, box(f"sbband{s}", -60.0, 20.0, yl0, yl1, -4.5, 4.5), "INTERSECT")
        boolean(body, bb, "UNION")
    # V2.1 걸쇠 축 핀 안쪽 받침(양쪽): 원본은 걸쇠 핀(Ø5)이 바깥 벽에서만 잡힌 외팔이라 장력에 걸쇠가 기울었다.
    #   총신 바깥(|y| 22.5~24.4)에 판을 세워 핀 끝을 받친다 → 핀이 양쪽에서 받쳐지고, 걸쇠 허브(|y| 24.6~34.6)는
    #   이 판(24.4)과 바깥 받침(34.8)사이 홈(틈 0.2)에서만 돈다. 홈 높이(|z| ≤ 3.6)에서는 판을 |y| 23.6 부터 — 플런저 귀(23.4)가 지나감
    for s_ in (1, -1):
        yi, yo = (22.5, 24.4) if s_ > 0 else (-24.4, -22.5)
        pl = box(f"searplate{s_}", -104.0, -92.0, yi, yo, -8.0, 12.0)   # 뒤 -104: 걸쇠 다리(-106 ~ -111)가 25° 돌 때 -104.6 까지 옴. 앞·위·아래 구멍 둘레 살 ≥ 5(핀 지름)
        cy0, cy1 = (0.0, 23.6) if s_ > 0 else (-23.6, 0.0)
        boolean(pl, box(f"lugpath{s_}", -120.0, 0.0, cy0, cy1, -3.6, 3.6), "DIFFERENCE")
        boolean(body, pl, "UNION")
        boolean(body, cyl_y(f"spin_in{s_}", SEAR_PIN_R + 0.2, min(yi, yo) - 0.5, max(yi, yo) + 0.5, SEAR_PIV[0], SEAR_PIV[1], tear=True), "DIFFERENCE")
    # V2.1 레버 안쪽 받침 기둥: 서보 축과 같은 축(지붕 쪽 반대편, y 16~24.2)에 받침 축(Ø6.6)을 꽂아 레버 허브 가운데 구멍(Ø7)을 받친다
    #   → 레버가 서보 쪽(혼)과 총신 쪽 두 곳에서 받쳐져 장력에 옆으로 기울지 않음
    post = box("leverpost", LEVER_PIV[0] - 10.5, LEVER_PIV[0] + 10.5, 16.0, 24.2, 8.0, LEVER_PIV[1] + 10.5)   # 구멍(Ø6.6) 둘레 살 7.2 ≥ 6.6
    boolean(body, post, "UNION")
    boolean(body, cyl_y("stubhole", STUB_R, 14.0, 24.5, LEVER_PIV[0], LEVER_PIV[1], tear=True), "DIFFERENCE")
    # 총신 안(플런저 길)은 늘 비운다: 보강판 등이 총신 안으로 들어가지 않게
    bore = cyl_x("bore_clear", BORE_R, -115.0, 25.0, n=128); boolean(body, bore, "DIFFERENCE")
    info["body_v2_cm3"] = volume(body) / 1000

    # ---- 2) 고정 받침 V2 (지붕 좌표) ----
    plate = dup(cradle, "plate"); boolean(plate, box("pk", -100, 100, -100, 100, -1.0, 3.0), "INTERSECT")
    P = pose_launcher_to_roof()
    # 축받이(발사대 좌표 x -70~-2, |y| 16, 밑면 z -56)를 지붕 좌표로 옮긴 덩어리 → 그 밑을 채우는 받침
    keel = box("keel", -70.0, -2.0, -16.0, 16.0, KEEL_Z0, -24.0); keel.matrix_world = P; apply_tf(keel)
    seat = box("seat", -60.0, 5.0, -20.2, 20.2, 0.0, 80.0)                     # 환기창(x ≥ 6.6) 앞에서 멈춤. V2.1: 볼(|y| 16.2~20.2)까지 넓혀 한 몸
    under = box("under", -70.0, -2.0, -20.2, 20.2, KEEL_Z0 - 60.0, KEEL_Z0); under.matrix_world = P; apply_tf(under)
    boolean(seat, under, "INTERSECT")
    mount = plate; boolean(mount, seat, "UNION")
    # 볼(양쪽, |y| 16.2~20.2): 지붕에서 두 핀 구멍 높이 + 8 까지
    for s in (1, -1):
        y0, y1 = (16.2, 20.2) if s > 0 else (-20.2, -16.2)
        ch = box(f"cheek{s}", -60.0, -10.0, y0, y1, 0.0, 76.0)   # 축 구멍(Ø8.4, z 62) 위 살 9.8 ≥ 8
        boolean(mount, ch, "UNION")
    # 볼 바깥 45° 받침(지붕 판 → 볼)
    for s in (1, -1):
        for gx in (-58.0, -16.0):
            bm = bmesh.new()
            yi = 20.2 if s > 0 else -20.2; yo = (20.2 + 14.0) if s > 0 else (-20.2 - 14.0)
            vs = [bm.verts.new(v) for v in ((gx, yi, 0), (gx, yo, 0), (gx, yi, 14.0), (gx + 4, yi, 0), (gx + 4, yo, 0), (gx + 4, yi, 14.0))]
            bm.faces.new((vs[0], vs[1], vs[2])); bm.faces.new((vs[3], vs[5], vs[4]))
            bm.faces.new((vs[0], vs[3], vs[4], vs[1])); bm.faces.new((vs[1], vs[4], vs[5], vs[2])); bm.faces.new((vs[2], vs[5], vs[3], vs[0]))
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
            g = mesh_obj("gus", bm); boolean(mount, g, "UNION")
    # 몸통 자리를 받침에서 비움(몸통이 들어갈 자리, 0.2 틈): 몸통 축받이를 지붕 좌표로 옮겨 0.2 부풀림
    kc = box("keelclr", -71.0, 0.0, -16.2, 16.2, KEEL_Z0, 10.0); kc.matrix_world = P; apply_tf(kc)
    boolean(mount, kc, "DIFFERENCE")
    # 몸통 전체도 비움(몸통 다른 부분이 볼에 걸리는 곳)
    bpose = dup(body, "bpose"); bpose.matrix_world = P; apply_tf(bpose); boolean(mount, bpose, "DIFFERENCE")
    # 핀 구멍: 축 Ø8.4, 새 핀 Ø6.4 (지붕 좌표 y 방향, 눈물방울)
    for (x, z, r) in ((AX[0], AX[1], AXLE_HOLE_R), (PIN2[0], PIN2[1], PIN2[2])):
        pr = P @ Vector((x, 0, z))
        h = cyl_y("mh", r, -25.0, 25.0, pr.x, pr.z, tear=True); boolean(mount, h, "DIFFERENCE")
    # 지붕 나사 구멍 다시 뚫기(받침 덩어리가 덮은 경우)
    for (x, y) in [(sx * 32.5, sy * 26.0) for sx in (-1, 1) for sy in (-1, 1)] + [(sx * 5.0, sy * 36.0) for sx in (-1, 1) for sy in (-1, 1)]:
        boolean(mount, cyl_z("rh", 1.7, -1.0, 4.0, x, y, 24), "DIFFERENCE")
        boolean(mount, cyl_z("rhh", 3.2, 3.0, 90.0, x, y, 32), "DIFFERENCE")     # 나사 머리·드라이버 길
    mount.name = "mount_v2"; info["mount_v2_cm3"] = volume(mount) / 1000

    # ---- 3) 걸쇠 V2 (포크) ----
    sear = sear0; sear.name = "sear_v2"
    sm = dup(sear, "sear_m"); mirror_y(sm)
    # 거울 쪽 꼬리는 필요 없음(손가락은 +y 에만): 꼬리 부분(축에서 레버 쪽 위)을 잘라냄
    boolean(sm, box("tailcut", -100.0, -60.0, -40.0, -20.0, 6.0, 40.0), "DIFFERENCE")
    boolean(sear, sm, "UNION")
    bridge = box("bridge", -111.0, -106.0, -30.4, 30.4, -4.0, 4.0); boolean(sear, bridge, "UNION")
    # 걸쇠 층 롤러(Ø10.5, 벽 2 mm) 밑면(-5.25)과 1.25 mm 틈: 이빨 팔 윗면 -4 → -6.5 (롤러가 지나는 x -95 ~ -70.5, 장전 지나침 포함), 팔 두께는 아래로 1.5 덧대 유지
    for s_ in (1, -1):
        y0, y1 = (30.4, 34.8) if s_ > 0 else (-34.8, -30.4)
        boolean(sear, box(f"armcut{s_}", -95.0, -70.5, y0, y1, -6.5, -3.9), "DIFFERENCE")
        boolean(sear, box(f"armadd{s_}", -95.0, -70.5, y0 + 0.2, y1 - 0.2, -11.5, -8.9), "UNION")
    for s_ in (1, -1):
        y0, y1 = (30.6, 34.6) if s_ > 0 else (-34.6, -30.6)
        boolean(sear, cyl_y(f"hubring{s_}", 7.8, y0, y1, SEAR_PIV[0], SEAR_PIV[1], n=64), "UNION")
    boolean(sear, cyl_y("hubhole", SEAR_PIN_R + 0.25, -40.0, 40.0, SEAR_PIV[0], SEAR_PIV[1], n=48), "DIFFERENCE")
    info["sear_v2_cm3"] = volume(sear) / 1000

    # ---- 4) 플런저 V2 (망치) ----
    # 원본 플런저(평평한 앞면·귀·핀 받침)를 그대로 두고 약한 곳만 보강한다.
    #  - 앞판(1.8) 바로 뒤 벽(원본 약 0.8~1.0 mm, 단면 102 mm²): 멈춤 충격 때 층 사이로 당겨지는 곳 → 안쪽에 덧벽, 벽 1.6 mm(4 줄)
    #  - 앞판-벽 안쪽 모서리: 날카로운 직각 → 2 mm 45° 모따기(층 사이 응력 집중 줄임, 출력 때 위를 봐서 서포트 없음)
    #  - 귀(멈춤 면) 뿌리: 길이 12 → 24.5 mm (아래, V2.1: 고무판 없이도 안전율 2)
    PR = 20.4; t = 1.6
    plunger = dup(plunger0, "plunger_v2")
    sleeve = cyl_x("sleeve", PR - 0.6, -49.0, -1.0, n=128); boolean(sleeve, cyl_x("sl_in", PR - 2.0, -50.0, 0.0, n=128), "DIFFERENCE")   # V2.1: 전 길이 벽 2.0
    # 모따기 고리 = (반지름 PR-t+0.1 원기둥, x -3.9 ~ -1.5) − (45° 원뿔 빈 곳: 앞판 쪽 x -1.5 에서 반지름 16.5, 뒤 x -3.9 에서 18.9)
    #   → 앞판(x -1.8) 에서 안쪽으로 2 mm, 벽에서 뒤로 2 mm 인 45° 삼각 고리. 앞판 안으로 0.3 겹쳐 맞닿는 면이 없게
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=128, radius1=PR - t - 2.3, radius2=PR - t + 0.1, depth=2.4)
    bmesh.ops.rotate(bm, verts=bm.verts, cent=(0, 0, 0), matrix=Matrix.Rotation(math.radians(-90), 3, "Y"))   # 원뿔 아래(radius1) → +x(앞판 쪽)
    bmesh.ops.translate(bm, vec=(-2.7, 0, 0), verts=bm.verts)
    void = mesh_obj("fil_void", bm)
    fil = cyl_x("fil", PR - t + 0.1, -3.9, -1.5, n=128); boolean(fil, void, "DIFFERENCE")
    boolean(sleeve, fil, "UNION")
    # 원본 플런저 안쪽 빈 곳에만 더한다(아래 창·핀 받침 자리는 원본 그대로): 원본 바깥 원기둥 안 ∩
    boolean(sleeve, cyl_x("env", PR, -50.0, 0.0, n=128), "INTERSECT")
    boolean(plunger, sleeve, "UNION")
    for (x0, x1) in ((-48.0, -40.0), (-17.0, -6.0)):
        boolean(plunger, box(f"win{x0}", x0, x1, -10.0, 10.0, -25.0, -14.0), "DIFFERENCE")
    # V2.1 귀 앞쪽 바깥으로 |y| 24.2 까지(멈춤 면 넓히기, 몸통 쪽과 짝). 뒤(-30 보다 뒤)는 걸쇠 안쪽 받침판(|y| 23.6~24.4)을 지나야 해서 그대로
    for s_ in (1, -1):
        ye0, ye1 = (23.3, 24.2) if s_ > 0 else (-24.2, -23.3)
        le = box(f"lugout{s_}", -30.0, -20.0, ye0, ye1, -3.0, 3.0)
        cut = box(f"lugcut{s_}", 0.0, 20.0, -10.0, 10.0, -5.0, 5.0)
        fpm = Vector((LUG_C - 23.7, s_ * 23.7, 0.0)); n_ = Vector((1, s_, 0)).normalized(); t_ = Vector((-s_, 1, 0)).normalized()
        cut.data.transform(Matrix(((n_.x, t_.x, 0, fpm.x), (n_.y, t_.y, 0, fpm.y), (0, 0, 1, 0), (0, 0, 0, 1))))
        boolean(le, cut, "DIFFERENCE")
        boolean(plunger, le, "UNION")
    # 귀 뿌리 늘리기: 귀(멈춤 면)를 뒤로 12.5 mm(플런저 뒤끝 -49.5 까지) 늘려 귀-통 이음 면적을 키움(층 사이 전단 ↓). 홈은 총신 뒤끝까지 트여 있어 걸리지 않음
    for s_ in (1, -1):
        y0, y1 = (19.6, 23.4) if s_ > 0 else (-23.4, -19.6)
        boolean(plunger, box(f"lugext{s_}", -49.5, -36.0, y0, y1, -3.0, 3.0), "UNION")
    boolean(plunger, cyl_y("pinhole", 3.2, -30.0, 30.0, PIN_REST, 0.0, tear=False), "DIFFERENCE")
    info["plunger_v2_cm3"] = volume(plunger) / 1000

    # ---- 5) 작은 부품: 롤러·받침 핀 ----
    rs = cyl_y("roller_sear", 5.25, 0.0, 3.6, 0, 0, n=64); boolean(rs, cyl_y("rsi", 3.25, -1, 5, 0, 0, n=48), "DIFFERENCE")
    rl = cyl_y("roller_lever", 5.25, 0.0, 4.4, 0, 0, n=64); boolean(rl, cyl_y("rli", 3.25, -1, 6, 0, 0, n=48), "DIFFERENCE")
    p8 = cyl_y("pin8", 4.0, 0.0, 42.0, 0, 0, n=48); boolean(p8, cyl_y("p8h", 6.0, -2.0, 0.2, 0, 0, n=48), "UNION")
    p6 = cyl_y("pin6", 3.0, 0.0, 42.0, 0, 0, n=48); boolean(p6, cyl_y("p6h", 5.0, -2.0, 0.2, 0, 0, n=48), "UNION")
    for o in (p8, p6):     # 눕혀 출력: 바닥 0.5 mm 평면
        boolean(o, box("flat", -10, 10, -5, 50, -10, -(o.dimensions.x / 2) + 0.5), "DIFFERENCE")
    info["roller_lever_cm3"] = volume(rl) / 1000; info["roller_sear_cm3"] = volume(rs) / 1000

    # V2.1 걸쇠 축 핀(2 개, 길게): 바깥 벽(꽉) → 걸쇠 허브 → 안쪽 받침판(y 22.7 까지). 머리 Ø8 x 2.5, 눕혀 출력(바닥 0.5 평면)
    spin = cyl_y("sear_pin_v2", SEAR_PIN_R, 22.7, LEVER_FLANGE_Y, 0, 0, n=48); boolean(spin, cyl_y("sph", 4.0, LEVER_FLANGE_Y - 0.01, LEVER_FLANGE_Y + 2.5, 0, 0, n=48), "UNION")
    boolean(spin, box("spf", -6, 6, 20, 60, -6, -SEAR_PIN_R + 0.5), "DIFFERENCE")
    # V2.1 레버 받침 축: 기둥(y 16~24.2, 꽉) → 레버 허브 가운데 Ø7 구멍(y 24.6~28.6). 머리 Ø10 x 2 (y 14~16)
    stub = cyl_y("lever_stub", STUB_R, 15.9, 28.6, 0, 0, n=48); boolean(stub, cyl_y("sth", 5.0, 14.0, 16.0, 0, 0, n=48), "UNION")
    boolean(stub, box("stf", -6, 6, 10, 32, -6, -STUB_R + 0.5), "DIFFERENCE")
    info["sear_pin_v2_cm3"] = volume(spin) / 1000; info["lever_stub_cm3"] = volume(stub) / 1000

    # 원래 부품(그대로 쓰는 것): 핀·걸쇠 핀·공 통 — 조립 검사용으로 불러 둠
    pin = load_stl(os.path.join(ACT, "print_pin.stl"), "pin_src")
    lever = load_stl(os.path.join(ACT, "print_lever_M3.stl"), "lever_src"); lever.data.transform(TF_LEVER_PRINT_TO_SELF)   # 레버 자기 좌표
    # ---- 6) 레버 V2 (망치 후보 2): 팔 폭 9 → 11.5(미는 면 반대쪽), 허브-팔 뿌리 45° 받침. 자기 좌표에서 만든다 ----
    lever_v2 = dup(lever, "lever_v2")
    ra = math.radians(LEVER_REST_DEG); Rz = Matrix.Rotation(ra, 4, "Z")
    def hull_of(objs, name):
        bm = bmesh.new()
        for o in objs:
            for v in o.data.vertices: bm.verts.new(v.co)
        bmesh.ops.convex_hull(bm, input=bm.verts)
        o2 = mesh_obj(name, bm)
        for o in objs: bpy.data.objects.remove(o, do_unlink=True)
        return o2
    a1 = box("wa", 12.0, 46.0, 0.0, LEVER_W_V2, 0.0, LEVER_T); a1.data.transform(Rz)
    a2 = cyl_z("wt", LEVER_W / 2, 0.0, LEVER_T, LEVER_LEN, LEVER_W / 2, 32); a2.data.transform(Rz)
    widen = hull_of([a1, a2], "widen")
    g1 = cyl_z("gh", LEVER_HUB_R, 0.0, LEVER_T, 0, 0, 64); g2 = box("ga", 22.0, 26.0, 0.0, LEVER_W_V2, 0.0, LEVER_T); g2.data.transform(Rz)
    gus = hull_of([g1, g2], "gus")
    half = box("half", -40.0, 80.0, 0.0, 60.0, -1.0, LEVER_T + 1.0); half.data.transform(Rz)   # 미는 면(팔 자기 y 0) 바깥쪽만
    boolean(gus, half, "INTERSECT")
    boolean(widen, gus, "UNION")
    # 허브를 r 12.5 → LEVER_HUB_R 로(받침 4.2 mm 층 포함): 혼(r 10) 가장자리 밖 살을 늘려 혼 둘레 층 사이 전단을 줄임(FEM)
    boolean(widen, cyl_z("hubbig", LEVER_HUB_R, -4.2, LEVER_T, 0, 0, 96), "UNION")
    boolean(widen, cyl_z("hubclear", 7.0, -5.0, LEVER_T + 1.0, 0, 0, 48), "DIFFERENCE")       # 허브 가운데(나사·받침 축 자리)는 원본 그대로
    boolean(lever_v2, widen, "UNION")
    # 허브의 혼 나사 홈·머리 자리·가운데 구멍은 원본 그대로 다시 판다: (허브 원기둥 − 원본 레버) = 원본의 빈 곳
    hubvoid = cyl_z("hubvoid", 12.45, -4.3, LEVER_T + 0.1, 0, 0, 96)
    boolean(hubvoid, lever, "DIFFERENCE", keep=True)
    boolean(lever_v2, hubvoid, "DIFFERENCE")
    info["lever_v2_cm3"] = volume(lever_v2) / 1000; info["lever_orig_cm3"] = volume(lever) / 1000
    # 넓힌 레버가 지나가는 자리를 몸통에서 깎는다(원본도 레버 길 -22~+74° + 1 mm 를 깎아 둠).
    # 자리 = tools/make_lever_sweep.py 가 2D 로 돌려 합친 프리즘(-28~+78°, 0.5° 간격, 축 기준 1.03 배, 레버 층 y 24.4~34)
    sw = load_stl(os.path.join(os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else HERE_DIR, "lever_sweep.stl"), "lever_sweep")
    v0 = volume(body); boolean(body, sw, "DIFFERENCE"); info["lever_sweep_cut_mm3"] = round(v0 - volume(body), 1)
    # ---- DS3218 덩어리(조립 검사용, 서보 자기 좌표 u 몸통 길이·v 폭·w 혼 쪽) → 발사대 ----
    S = SERVO_L; u0, u1 = -S["shaft_off"], S["body_l"] - S["shaft_off"]; ex = (S["flange_l"] - S["body_l"]) / 2; w2 = S["body_w"] / 2
    servo = box("servo", u0 - ex, u1 + ex, -w2, w2, -S["flange_t"], 0.0)
    boolean(servo, box("sv_top", u0, u1, -w2, w2, -0.01, S["case_top"]), "UNION")
    boolean(servo, box("sv_bot", u0, u1, -w2, w2, -S["flange_t"] - S["below_h"], -S["flange_t"] + 0.01), "UNION")
    boolean(servo, cyl_z("sv_boss", 6.0, 0.0, S["spline_end"] - HORN_T + HORN_TOP, 0, 0, 48), "UNION")
    boolean(servo, cyl_z("sv_horn", S["horn_r"], S["spline_end"] + HORN_TOP - HORN_T, S["spline_end"] + HORN_TOP, 0, 0, 64), "UNION")
    servo.data.transform(Matrix(((1, 0, 0, LEVER_PIV[0]), (0, 0, -1, LEVER_FLANGE_Y), (0, 1, 0, LEVER_PIV[1]), (0, 0, 0, 1))))
    servo.name = "servo_ds3218"
    cradle.name = "cradle_ref"
    bpy.data.objects.remove(plunger0, do_unlink=True)
    json.dump(info, open(os.path.join(OUT, "build_info.json"), "w"), indent=1)
    return dict(body=body, mount=mount, sear=sear, plunger=plunger, rs=rs, rl=rl, p8=p8, p6=p6, info=info, src=src, limo=limo, P=P, pin=pin, lever=lever, cradle_ref=cradle,
                lever_v2=lever_v2, spin=spin, stub=stub, servo=servo)

if __name__ == "__main__" or "V2_RUN" in os.environ:
    parts = build()
    print("BUILD_INFO", json.dumps(parts["info"]))
