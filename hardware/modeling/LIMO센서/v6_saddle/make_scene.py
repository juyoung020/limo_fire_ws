"""그림·검사용 짝 메시 내보내기(받침대 좌표). LIMO 공식 메시에서 옛 카메라(원래 LIMO 의 알약 카메라)를 빼고 받침대 좌표로 옮긴다.
사용: python make_scene.py   (LIMO 메시: $LIMO_FIRE_WS/src/external/wego_limo_pro/limo_ros2/limo_description/meshes/limo_base.stl)
큰 파일(scene/limo_nocam.stl, ref/limo_roof_nocam.stl)은 저장소에 넣지 않는다(.gitignore)."""
import math, os, sys
import numpy as np, manifold3d as m3, trimesh
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D)
import build_saddle as B
from build_saddle import box, cyl_y, mirror_y, to_t
SC = os.path.join(D, "scene"); os.makedirs(SC, exist_ok=True)
ex = lambda m, n: to_t(m).export(os.path.join(SC, n + ".stl"))

org = np.array(B.g("camera", "LINK_ROOF")) - np.array([B.CAM_FRONT, B.CAM_YC, -B.CAM_ZC])     # 받침대 좌표 원점의 지붕 좌표
ws = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws"))
lp = os.path.join(ws, "src/external/wego_limo_pro/limo_ros2/limo_description/meshes/limo_base.stl")
if os.path.exists(lp):
    lt = trimesh.load(lp); v = lt.vertices                                                              # 꼭짓점을 합쳐 읽어야 조각 나누기가 됨
    lt = trimesh.Trimesh(np.c_[-v[:, 1] + 14.5, v[:, 0], v[:, 2] - 145.5], lt.faces, process=False)      # 메시 → 지붕 좌표(탁구공발사대 check_full_limo.py 와 같음)
    parts = lt.split(only_watertight=False); keep = []
    for p in parts:
        b = p.bounds
        if b[0][2] >= 22.9 and b[0][0] >= 70 and b[1][0] <= 120.5 and abs(b[0][1]) <= 41 and abs(b[1][1]) <= 41: continue      # 옛 카메라·그 받침
        keep.append(p)
    nocam = trimesh.util.concatenate(keep)
    os.makedirs(os.path.join(D, "ref"), exist_ok=True)
    nocam.export(os.path.join(D, "ref", "limo_roof_nocam.stl"))
    h = nocam.copy(); h.apply_translation(-org); h.export(os.path.join(SC, "limo_nocam.stl"))
    print("LIMO 메시: 조각", len(parts), "→", len(keep), "(옛 카메라 뺌), 받침대 좌표 원점 = 지붕", np.round(org, 1).tolist())
else:
    print("LIMO 메시 없음:", lp)

sad = B.build_saddle()
ex(sad, "saddle"); ex(B.print_pose(sad), "saddle_print")
ex(B.dummy_bracket(), "bracket"); ex(B.dummy_camera(), "camera")
ex(B.dummy_fasteners(False), "fasteners_fixed")
fs = cyl_y(B.HEAD_D / 2, B.PITCH, 0, B.YO, B.YO + B.HEAD_H) - m3.Manifold.cylinder(2.2, 1.45, 1.45, 6).rotate([90, 0, 0]).translate([B.PITCH, B.YO + B.HEAD_H + 0.01, 0])
fs += cyl_y(1.5, B.PITCH, 0, B.YO - 8.0, B.YO)
ex(fs, "screw_front_L"); ex(mirror_y(fs), "screw_front_R")
ex(B.dummy_thermal(), "thermal"); ex(B.dummy_radar(), "radar"); ex(B.dummy_thermal(False), "thermal_board"); ex(B.dummy_radar(False), "radar_board")
# 육각 렌치(2.5 mm, ㄱ 자)
key = cyl_y(1.25, B.PITCH, 0, B.YO + 1.0, B.YO + 60) + box(B.PITCH - 1.25, B.PITCH + 1.25, B.YO + 57.5, B.YO + 60, 0, 22)
ex(key, "hexkey_L")
# 시야 뿔(짧게 잘라 그림용)
def hull(pts): return m3.Manifold.hull_points(np.asarray(pts, float))
def frustum(base_pts, n, u, w, hu, hw_, far):
    pts = list(base_pts)
    for p in base_pts:
        for su in (-1, 1):
            for sw in (-1, 1): pts.append(np.asarray(p) + far * (n + su * math.tan(math.radians(hu)) * u + sw * math.tan(math.radians(hw_)) * w))
    return hull(pts)
ex_, ey, ez = np.eye(3)
camc = np.array([B.CAM_FRONT, B.CAM_YC, -B.CAM_ZC])
ex(frustum([camc + [0.05, y, z] for y in (-40, 40) for z in (-4, 4)], ex_, ey, ez, B.g("camera", "FOV_H") / 2, B.g("camera", "FOV_V") / 2, 90.0), "fov_camera")
tip = np.array([B.CAM_FRONT + 0.05, -B.TH_VC, B.TH_ZL])
ex(frustum([tip + [0, y, z] for y in (-2, 2) for z in (-2, 2)], ex_, ey, ez, B.g("thermal", "FOV_H") / 2, B.g("thermal", "FOV_V") / 2, 90.0), "fov_thermal")
rb = B.RD_PT + (B.RD_T / 2 + 0.05) * B.RD_B
ex(frustum([rb + a * ey + c * B.RD_C for a in (-5.5, 5.5) for c in (-40, -4)], B.RD_B, ey, B.RD_C, B.g("radar", "FOV_AZ"), B.g("radar", "FOV_EL"), 45.0), "fov_radar")
print("scene/ 에 내보냄")
