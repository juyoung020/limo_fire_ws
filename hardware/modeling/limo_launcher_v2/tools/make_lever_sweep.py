"""V2.1 레버가 지나가는 자리(몸통에서 깎을 부피) → blender/lever_sweep.stl (발사대 좌표, mm).
레버는 팔 층(y 24.6~33.8)에서 납작한 판이라 2D(레버 자기 x-y = 발사대 x-z)에서 윤곽을 돌려 합친 뒤 y 로 밀어낸다.
윤곽 = 원본 print_lever_M3 투영 ∪ V2 넓힘(build_v2.py 와 같은 치수). 각 -28~+78°(0.5° 간격), 축 기준 1.03 배(끝에서 약 1.7 mm 여유).
원본 레버 길(-22~+74° + 1 mm, 원본 build_launcher.lever_sweep)보다 넓다 — 펌웨어 발사 각 -25° 에서 원본 레버가 몸통에 닿았다(check_v21.json)."""
import os, sys, math
import numpy as np, trimesh
from shapely.geometry import Polygon, Point, box
from shapely import affinity
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws"))
LP = (-57.0, 48.0); RA = -50.0; W, W2, LEN, T = 9.0, 13.0, 57.0, 5.0

m = trimesh.load(os.path.join(WS, "sim/mujoco_ball_mvp/assets/actual_launcher/print_lever_M3.stl"))
outline = trimesh.path.polygons.projected(m, normal=[0, 0, 1])          # 출력 x-y 로 투영
outline = affinity.scale(outline, 1.0, -1.0, origin=(0, 0))              # 출력 → 자기 좌표: y_s = -y_p
rot = lambda g: affinity.rotate(g, RA, origin=(0, 0))
widen = rot(unary_union([box(12.0, 0.0, 46.0, W2), Point(LEN, W / 2).buffer(W / 2, 32)]).convex_hull)
gus = unary_union([Point(0, 0).buffer(16.0, 64), rot(box(22.0, 0.0, 26.0, W2))]).convex_hull.intersection(rot(box(-40, 0, 80, 60)))
lever = unary_union([outline, widen, gus, Point(0, 0).buffer(16.0, 96)]).buffer(0)     # 허브 r 16
sweep = unary_union([affinity.scale(affinity.rotate(lever, -q, origin=(0, 0)), 1.03, 1.03, origin=(0, 0))
                     for q in np.arange(-28.0, 78.01, 0.5)]).buffer(0)
y0, y1 = 24.4, 34.0
prism = trimesh.creation.extrude_polygon(sweep, y1 - y0)
M = np.array([[1, 0, 0, LP[0]], [0, 0, 1, y0], [0, 1, 0, LP[1]], [0, 0, 0, 1.0]])     # (x_s, y_s, h) → (X, Y, Z)
prism.apply_transform(M)
if prism.volume < 0: prism.invert()
out = os.path.join(HERE, "..", "blender", "lever_sweep.stl")
prism.export(out)
print("lever outline area", round(lever.area, 1), "sweep area", round(sweep.area, 1), "watertight", prism.is_watertight, "vol", round(prism.volume, 1))
