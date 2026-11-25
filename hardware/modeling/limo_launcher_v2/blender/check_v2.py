"""V2 조립 간섭 검사(Blender, Manifold 불리언 교집합 부피). build_v2.build() 뒤 같은 Blender 에서 check(parts) 를 부른다.
기준: 원본 조합(원래 플런저·걸쇠 ↔ 원래 몸통)에서 같은 검사로 나오는 값(축이 구멍에 든 정도 같은 원래 겹침)."""
import bpy, bmesh, math, json, os
from mathutils import Matrix, Vector

def _vol(o):
    bm = bmesh.new(); bm.from_mesh(o.data); v = bm.calc_volume(signed=True); bm.free(); return abs(v)

def overlap(a, b, Ma=Matrix.Identity(4), Mb=Matrix.Identity(4)):
    ca = a.copy(); ca.data = a.data.copy(); bpy.context.scene.collection.objects.link(ca); ca.data.transform(Ma)
    cb = b.copy(); cb.data = b.data.copy(); bpy.context.scene.collection.objects.link(cb); cb.data.transform(Mb)
    md = ca.modifiers.new("i", "BOOLEAN"); md.operation = "INTERSECT"; md.object = cb; md.solver = "MANIFOLD"
    bpy.context.view_layer.objects.active = ca; bpy.ops.object.modifier_apply(modifier="i")
    v = _vol(ca) if len(ca.data.polygons) else 0.0
    bpy.data.objects.remove(ca, do_unlink=True); bpy.data.objects.remove(cb, do_unlink=True)
    return round(v, 2)

def rot_y_about(deg, x, z):
    """걸쇠 회전: 축 (x, z) 둘레, + = 이빨이 내려감(열림). sim 과 같은 부호: Ry(+φ) 는 앞(+x) 점을 아래로."""
    return Matrix.Translation((x, 0, z)) @ Matrix.Rotation(math.radians(deg), 4, "Y") @ Matrix.Translation((-x, 0, -z))

def check(parts, src, out_dir):
    body, sear, plunger, mount = parts["body"], parts["sear"], parts["plunger"], parts["mount"]
    res = {}
    # 1) 플런저 미끄럼(쉼 0 ~ 장전 -55 mm): V2 와 원본
    res["plunger_slide"] = {}
    for dx in range(0, -57, -5):
        T = Matrix.Translation((dx, 0, 0))
        res["plunger_slide"][dx] = dict(v2=overlap(plunger, body, T), orig=overlap(src["plunger"], src["body"], T))
    # 2) 걸쇠 열림 0~25°
    res["sear_rot"] = {}
    for a in (0, 5, 10, 15, 21.6, 25):
        R = rot_y_about(a, -100.0, 2.0)
        res["sear_rot"][a] = dict(v2_body=overlap(sear, body, R), orig_body=overlap(src["sear"], src["body"], R))
    # 3) 걸쇠 ↔ 플런저(쉼·걸림 자리) — 걸쇠가 닫힌 채 플런저 길을 막는지
    for name, dx in (("rest", 0.0), ("held", -45.0)):
        res[f"sear_vs_plunger_{name}"] = overlap(sear, plunger, Matrix.Identity(4), Matrix.Translation((dx, 0, 0)))
    # 4) 받침 ↔ 몸통(15° 자세), 받침 ↔ LIMO
    P = parts["P"]
    res["mount_vs_body"] = overlap(mount, body, Matrix.Identity(4), P)
    # 핀(원본)·레버 롤러가 플런저와 함께 움직일 때 몸통·걸쇠와(걸쇠 비탈은 장전 때 닿는 것이 정상 — 걸린 자리 -43.5 에서 0 이어야 함)
    pinM = Matrix.Translation((-30.0, 0, -2.5)); rlM = Matrix.Translation((-30.0, 24.9, 0)); rsM = [Matrix.Translation((-30.0, 30.8, 0)), Matrix.Translation((-30.0, -34.4, 0))]
    res["pin_roller_slide"] = {}
    for dx in (0, -10, -20, -30, -40, -45, -50, -55):
        T = Matrix.Translation((dx, 0, 0))
        res["pin_roller_slide"][dx] = dict(pin_body=overlap(parts["pin"], body, T @ pinM), roller_body=overlap(parts["rl"], body, T @ rlM),
                                           pin_sear=overlap(parts["pin"], sear, T @ pinM), roller_sear=overlap(parts["rl"], sear, T @ rlM),
                                           sear_rollers_vs_sear=[overlap(parts["rs"], sear, T @ M) for M in rsM], sear_rollers_vs_body=[overlap(parts["rs"], body, T @ M) for M in rsM])
    # LIMO 메시는 닫힌 몸이 아니라 부피 교집합이 안 됨 → 삼각형 겹침 수(BVH). 받침은 원래 받침대와 같은 값이면 같은 끼움
    if "limo" in parts:
        from mathutils.bvhtree import BVHTree
        import bmesh as _bm
        def bvh(o, M=Matrix.Identity(4)):
            b = _bm.new(); b.from_mesh(o.data); b.transform(M); t = BVHTree.FromBMesh(b); b.free(); return t
        L = bvh(parts["limo"]); up = Matrix.Translation((0, 0, 0.3))
        res["limo_tri_overlap"] = dict(mount_v2=len(L.overlap(bvh(mount, up))), orig_cradle=len(L.overlap(bvh(parts["cradle_ref"], up))) if "cradle_ref" in parts else None,
                                       body_v2=len(L.overlap(bvh(body, P))), sear_v2=len(L.overlap(bvh(sear, P))), plunger_v2=len(L.overlap(bvh(plunger, P))))
    json.dump(res, open(os.path.join(out_dir, "check_v2.json"), "w"), indent=1)
    return res

def overhang(o, max_deg=45.0, z_floor_tol=0.3):
    """출력 자세(o 의 현재 좌표, z 위)에서 바닥(z 최소 + tol) 위에 떠 있고 아래를 45° 넘게 보는 면 넓이(mm²)."""
    me = o.data; zmin = min(v.co.z for v in me.vertices)
    lim = -math.cos(math.radians(90 - max_deg))
    a = 0.0
    for p in me.polygons:
        if p.normal.z < lim and p.center.z > zmin + z_floor_tol:
            a += p.area
    return round(a, 1)

def lever_pose(G, q_deg):
    """레버 자기 좌표 → 발사대, 서보 각 q(+ = 장전 쪽, MuJoCo 레버 관절과 같은 부호)."""
    lp = G["LEVER_PIV"]
    R = Matrix.Translation((lp[0], 0, lp[1])) @ Matrix.Rotation(math.radians(q_deg), 4, "Y") @ Matrix.Translation((-lp[0], 0, -lp[1]))
    return R @ G["TF_LEVER_SELF_TO_L"]

def check_v21(parts, G, out_dir):
    """V2.1 검사: 레버(원본 vs V2) 움직임 전체(-26°~+76°, 2° 간격) ↔ 몸통·걸쇠·서보, 서보 ↔ 몸통, 걸쇠 축 핀·레버 받침 축 끼움, 끼움 틈 실측."""
    src = parts["src"]; body, sear = parts["body"], parts["sear"]
    res = dict(lever_sweep={})
    lp = G["LEVER_PIV"]
    for q in range(-26, 77, 2):
        M = lever_pose(G, q)
        r = dict(v2_body=overlap(parts["lever_v2"], body, M), v2_sear=overlap(parts["lever_v2"], sear, M),
                 orig_body=overlap(parts["lever"], src["body"], M), orig_sear=overlap(parts["lever"], src["sear"], M))
        res["lever_sweep"][q] = r
    # 서보 ↔ 몸통(원본 서보 자리, 틈 0.4) · 서보 ↔ 레버(쉼, 혼 위에 얹힘)
    res["servo_vs_body"] = dict(v2=overlap(parts["servo"], body), orig=overlap(parts["servo"], src["body"]))
    res["servo_vs_lever_rest"] = dict(v2=overlap(parts["servo"], parts["lever_v2"], Matrix.Identity(4), lever_pose(G, 0)),
                                      orig=overlap(parts["servo"], parts["lever"], Matrix.Identity(4), lever_pose(G, 0)))
    # 받침 축(기둥에 꽉, 레버 허브 Ø7 에 0.2 틈) ↔ 몸통 · 레버(여러 각)
    stubM = Matrix.Translation((lp[0], 0, lp[1]))
    res["stub_vs_body"] = overlap(parts["stub"], body, stubM)
    res["stub_vs_lever"] = {q: overlap(parts["stub"], parts["lever_v2"], stubM, lever_pose(G, q)) for q in (-24, 0, 30, 70)}
    # 걸쇠 축 핀(V2, 길게) ↔ 몸통(바깥 벽은 꽉 = 원래 겹침) · 걸쇠
    spM = Matrix.Translation((G["SEAR_PIV"][0], 0, G["SEAR_PIV"][1]))
    res["sear_pin_vs_body"] = dict(v2=overlap(parts["spin"], body, spM))
    res["sear_pin_vs_sear"] = {a: overlap(parts["spin"], sear, spM, rot_y_about(a, -100.0, 2.0)) for a in (0, 10, 21.6)}
    # 끼움 틈 실측(메시에서): 총신 안 반지름(몸통 단면), 플런저 바깥 반지름, 홈 폭, 볼 축 구멍 등
    import bmesh as _bm
    def radial_extreme(o, x, M=Matrix.Identity(4), inner=True, rmax=30.0):
        """x 단면에서 축(y 0, z 0) 둘레 36 방향으로 몸이 시작/끝나는 반지름(광선 쏘기)."""
        from mathutils.bvhtree import BVHTree
        b = _bm.new(); b.from_mesh(o.data); b.transform(M); t = BVHTree.FromBMesh(b); b.free()
        rs = []
        for k in range(36):
            a = 2 * math.pi * k / 36; d = Vector((0, math.cos(a), math.sin(a)))
            if inner:
                hit = t.ray_cast(Vector((x, 0, 0)), d, rmax)
            else:
                hit = t.ray_cast(Vector((x, 0, 0)) + d * rmax, -d, rmax)
            if hit[0] is not None:
                rs.append((Vector(hit[0]) - Vector((x, 0, 0))).length)
        return rs
    bore = radial_extreme(body, -60.0); plg = radial_extreme(parts["plunger"], -10.0, inner=False)
    res["fit_measured"] = dict(bore_r_min=round(min(bore), 2) if bore else None, plunger_r_max=round(max(plg), 2) if plg else None)
    json.dump(res, open(os.path.join(out_dir, "check_v21.json"), "w"), indent=1)
    return res
