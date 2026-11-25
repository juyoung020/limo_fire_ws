"""조립 자세 메시(지붕 좌표) — Blender 파일·그림·MuJoCo 보기용. cad/asm/<자세>/*.stl + cad/asm/static/*.stl
자세: rest(쉼) · cock(장전 끝, 공 떨어짐) · latch(걸림, 발사 준비) · trip(발사 직후)"""
import os, sys, json, math
import numpy as np, manifold3d as m3, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_v3 as B
P = B.P; OUT = os.path.join(B.D, "asm")
def save(mf_or_tm, path):
    tm = mf_or_tm if isinstance(mf_or_tm, trimesh.Trimesh) else B.to_t(mf_or_tm)
    os.makedirs(os.path.dirname(path), exist_ok=True); tm.export(path)
def W(mf): return B.pose(mf)
def ball(x, z, r=20.0): return m3.Manifold.sphere(r, 64).translate([x, 0, z])
def rest_on(sled, xc, z0=70.0):
    """공(가운데 x = xc)을 위에서 내려 썰매 윗면에 닿는 높이."""
    z = z0
    while (sled ^ ball(xc, z)).volume() < 0.01 and z > -5: z -= 0.1
    return z + 0.1
from shapely.geometry import Polygon
from shapely.ops import unary_union
def bands(sled_x):
    """고무줄 2 개(보기용): 썰매 기둥과 몸통 걸이를 감싼 볼록 껍질 둘레를 따라 두께 1.2·폭 3.6 띠."""
    hull = unary_union([Polygon(B.seat_post_poly(P["SEAT_X"] + sled_x)), B.hook_poly(P["HOOK_X"])]).convex_hull
    ring = hull.buffer(1.2, 16).difference(hull.buffer(0.02))
    y0, y1 = P["SEAT_Y"][0] + 0.2, P["SEAT_Y"][1] - 0.2
    g = B.prism_xz(ring, y0, y1); return g + g.mirror([0, 1, 0])
body = B.build_body()
save(body, f"{OUT}/static/body.stl")
save(B.build_body(tabs=True), f"{OUT}/static/body_print_tabs.stl")
save(body ^ B.box(-400, 400, -400, 0.0, -10, 400), f"{OUT}/static/body_cut_y0.stl")            # 가운데로 자른 반쪽(-y 쪽)
save(body ^ B.box(-400, 400, -400, 10.8, -10, 400), f"{OUT}/static/body_cut_y10.stl")          # 레버 갈래 자리에서 자른 것
save(W(B.build_sear_pin()), f"{OUT}/static/sear_pin.stl")
save(W(B.build_bumper(1)), f"{OUT}/static/bumper_L.stl"); save(W(B.build_bumper(-1)), f"{OUT}/static/bumper_R.stl")
save(B.servo_W(), f"{OUT}/static/servo.stl")
save(B.pose_tm(B.hopper_tube_L()), f"{OUT}/static/hopper_tube.stl"); save(B.pose_tm(B.hopper_cap_L()), f"{OUT}/static/hopper_cap.stl")
POSES = dict(rest=dict(x=0.0, q=0.0, th=0.0), cock=dict(x=-P["BACK_MAX"] + 2.0, q=P["LEVER_COCK_DEG"] - 2.0, th=0.0),
             latch=dict(x=-P["DRAW"], q=0.0, th=0.0), trip=dict(x=-P["DRAW"] + 8.0, q=P["LEVER_TRIP_DEG"], th=8.0))
info = {}
for name, pp in POSES.items():
    sled = B.build_sled().translate([pp["x"], 0, 0])
    save(W(sled), f"{OUT}/{name}/sled.stl"); save(W(B.build_lever(pp["q"])), f"{OUT}/{name}/lever.stl"); save(W(B.build_sear(pp["th"])), f"{OUT}/{name}/sear.stl")
    balls = []
    if name == "rest":
        z = rest_on(sled, P["PORT_CX"]); balls = [(P["PORT_CX"], z + 40.2 * i) for i in range(4)]
    elif name == "cock":
        balls = [(pp["x"] + 20.0, 0.0)] + [(P["PORT_CX"], 39.7 + 40.2 * i) for i in range(3)]
    elif name in ("latch", "trip"):
        z = rest_on(B.build_sled().translate([-P["DRAW"], 0, 0]), P["PORT_CX"])
        balls = [(pp["x"] + 20.0 if name == "latch" else pp["x"] + 26.0, 0.0)] + [(P["PORT_CX"], z + 40.2 * i) for i in range(3)]
    bm = m3.Manifold()
    for (x, z) in balls: bm += ball(x, z)
    save(W(bm), f"{OUT}/{name}/balls.stl"); info[name] = dict(pose=pp, balls=balls)
    save(W(bands(pp["x"])), f"{OUT}/{name}/bands.stl")
json.dump(info, open(f"{OUT}/poses.json", "w"), indent=1)
print("exported", list(POSES))
