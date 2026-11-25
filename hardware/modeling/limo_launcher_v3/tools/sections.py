"""단면 그림용 자료: 조립(발사대 좌표)을 평면으로 잘라 선분을 JSON 으로. 그리기는 tools/draw_sections.py(시스템 파이썬 matplotlib).
사용: python tools/sections.py <out.json> [pose 이름]   pose: rest(쉼) | latch(걸림) | cock(장전 끝) | trip(발사)"""
import os, sys, json, math
import numpy as np, trimesh, manifold3d as m3
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
import build_v3 as B
P = B.P
def unpose(m): return m.translate([-B.XAX, 0, -B.HAX]).rotate([0, B.TH, 0]).translate([B.AXL[0], 0, B.AXL[1]])
def from_tm(tm): return m3.Manifold(m3.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))
POSES = dict(rest=dict(x=0.0, q=0.0, th=0.0), latch=dict(x=-P["DRAW"], q=0.0, th=0.0), cock=dict(x=-P["BACK_MAX"], q=P["LEVER_COCK_DEG"], th=0.0),
             trip=dict(x=-P["DRAW"] + 6.0, q=P["LEVER_TRIP_DEG"], th=9.0))
def parts(pose):
    pp = POSES[pose]
    d = dict(body=unpose(B.build_body()), sled=B.build_sled().translate([pp["x"], 0, 0]), lever=B.build_lever(pp["q"]), sear=B.build_sear(pp["th"]),
             pin=B.build_sear_pin(), bumper=B.build_bumper(1) + B.build_bumper(-1), servo=unpose(B.servo_W()), tube=from_tm(B.hopper_tube_L()))
    balls = m3.Manifold.sphere(20.0, 64).translate([pp["x"] + 20.0, 0, 0]) if pose in ("latch", "cock") else m3.Manifold()
    if pose == "latch": balls += m3.Manifold.sphere(20.0, 64).translate([P["PORT_CX"], 0, 38.4])
    d["ball"] = balls
    return d
def cut(mf, axis, val):
    """axis: 'y' → (x, z) 그림, 'x' → (y, z) 그림, 'z' → (x, y) 그림."""
    if mf.is_empty(): return []
    if axis == "z":
        polys = mf.slice(val).to_polygons()
    elif axis == "y":
        polys = mf.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0]]).slice(-val).to_polygons()      # (x, y, z) → (x, z, -y)
    else:
        polys = mf.transform([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]]).slice(val).to_polygons()       # (x, y, z) → (y, z, x)
    return [np.asarray(p).round(3).tolist() for p in polys]
if __name__ == "__main__":
    out = sys.argv[1]; poses = sys.argv[2:] or ["rest", "latch", "cock", "trip"]
    res = {}
    for pose in poses:
        pr = parts(pose); res[pose] = {}
        for name, (ax, val) in dict(y0=("y", 0.0), y10_8=("y", 10.8), y22=("y", 22.0), y32=("y", 32.5), y43=("y", 43.0), x_m20=("x", -20.0), x_m60=("x", -60.0), x_m103=("x", P["SEAR_PIV"][0]), x12=("x", 12.0),
                                    x_piv=("x", P["LEVER_PIV"][0]), z_m8=("z", -8.0)).items():
            res[pose][name] = {k: cut(m, ax, val) for k, m in pr.items()}
    json.dump(res, open(out, "w"))
    print("saved", out)
