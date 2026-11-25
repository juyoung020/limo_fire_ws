"""탁구공 발사대 V3 — 부품 모양(manifold3d). 치수는 cad/params.py → cad/v3_params.json.

부품(모두 PLA):
  body      몸통 + 15° 받침 + 밑받침 한 덩어리(지붕 좌표, 밑면 z 0 = 출력 자세 그대로). build_body(tabs=True) 는 출력용(옆 홈 뒤끝 떼어내는 이음 2 개 포함)
  sled      썰매(망치): 납작한 틀 + 앞판·지느러미 + 날개(고무줄 기둥·완충 받는 곳) — 판 밑면을 바닥에 대고 출력(층이 발사 방향과 나란)
  lever     레버(갈래 하나 + 혼 자리 + 걸쇠 꼬리를 누르는 못) — 혼 쪽 면을 바닥에
  sear      걸쇠(갈고리 + 꼬리 + 판 용수철) — 옆면을 바닥에
  sear_pin  걸쇠 축 핀 Ø5: 머리 + 갈라진 딸깍 끝(눕혀 출력)
  bumper    완충(굽이 용수철, 꽂이에 딸깍 턱) x2, 좌우 같은 부품 — 옆면을 바닥에
원본 그대로 쓰는 것: print_hopper_tube, print_hopper_cap (limo_fire_ws actual_launcher)

좌표: 발사대 자기 좌표 L(x 발사 방향, y 왼쪽, z 위) — pose() 로 지붕 좌표 W(원점 = 지붕 나사 65x52 가운데 윗면).
사용: python cad/build_v3.py   (stl/·cad/asm/·sim/v3_mass.json·cad/build_info.json 을 쓴다)"""
import os, sys, json, math
import numpy as np, manifold3d as m3, trimesh
from shapely.geometry import Polygon, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity

D = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(D)
P = json.load(open(os.path.join(D, "v3_params.json"), encoding="utf-8"))
SQ2 = math.sqrt(2.0)

# ---------------- 도우미 ----------------
def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
def cyl_z(r, z0, z1, x=0, y=0, n=96):
    return m3.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])
def cyl_y(r, y0, y1, x=0, z=0, n=64):
    return m3.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])
def tear_y(r, y0, y1, x, z, n=48):
    """y 축 구멍: 위로 45° 지붕(눕힌 구멍 천장 서포트 없음)."""
    return (cyl_y(r, y0, y1, x, z, n) + box(x - 0.01, x + 0.01, y0, y1, z + r * SQ2 - 0.02, z + r * SQ2)).hull()
def tear_y_down(r, y0, y1, x, z, n=48, k=2.5):
    """y 축 원기둥 + 아래로 뾰족한 용골(옆으로 튀어나온 원기둥 밑면 서포트 없음)."""
    return (cyl_y(r, y0, y1, x, z, n) + box(x - 0.01, x + 0.01, y0, y1, z - k * r, z - k * r + 0.02)).hull()
def keel_y(r, y0, y1, x, z, depth, n=48):
    """y 축 원기둥 + 출력 자세(지붕 좌표)에서 똑바로 아래를 보는 용골. 몸통은 15° 기운 채 출력되므로 발사대 좌표로는 뒤-아래(-sin15°, -cos15°) 쪽.
    양쪽 비탈이 같은 각(asin(r / depth))이 된다 — tear_y_down 은 발사대 좌표 아래라 출력 때 한쪽이 15° 더 눕는다."""
    c, s_ = math.cos(math.radians(P["PITCH"])), math.sin(math.radians(P["PITCH"]))
    tx, tz = x - depth * s_, z - depth * c
    return (cyl_y(r, y0, y1, x, z, n) + box(tx - 0.01, tx + 0.01, y0, y1, tz - 0.01, tz + 0.01)).hull()
def ccw(pts):
    a = 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]): a += x0 * y1 - x1 * y0
    return list(pts) if a > 0 else list(pts)[::-1]
def cs_from_shapely(g):
    polys = [g] if g.geom_type == "Polygon" else list(g.geoms)
    cont = []
    for p in polys:
        e = list(p.exterior.coords)[:-1]; cont.append(ccw([tuple(c) for c in e]))
        for h in p.interiors:
            cont.append(ccw([tuple(c) for c in list(h.coords)[:-1]])[::-1])
    return m3.CrossSection(cont, m3.FillRule.Positive)
def prism_yz(pts_or_geom, x0, x1):
    """(y, z) 단면을 x0~x1 로."""
    cs = cs_from_shapely(pts_or_geom) if hasattr(pts_or_geom, "geom_type") else m3.CrossSection([ccw(pts_or_geom)])
    return m3.Manifold.extrude(cs, x1 - x0).transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])
def prism_xz(pts_or_geom, y0, y1):
    """(x, z) 단면을 y0~y1 로."""
    cs = cs_from_shapely(pts_or_geom) if hasattr(pts_or_geom, "geom_type") else m3.CrossSection([ccw(pts_or_geom)])
    return m3.Manifold.extrude(cs, y1 - y0).transform([[1, 0, 0, 0], [0, 0, -1, y1], [0, 1, 0, 0]])
def prism_xy(pts_or_geom, z0, z1):
    cs = cs_from_shapely(pts_or_geom) if hasattr(pts_or_geom, "geom_type") else m3.CrossSection([ccw(pts_or_geom)])
    return m3.Manifold.extrude(cs, z1 - z0).translate([0, 0, z0])
def mirror_y(m): return m + m.mirror([0, 1, 0])
def to_t(mf):
    me = mf.to_mesh(); return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
def rot_y_about(m, deg, px, pz):
    """L 좌표에서 (px, pz) 를 지나는 y 축 둘레로 deg(+ = +y 축 오른손)."""
    return m.translate([-px, 0, -pz]).rotate([0, deg, 0]).translate([px, 0, pz])

TH = P["PITCH"]; AXL = P["AX"]; XAX, HAX = P["X_AX"], P["H_AX"]
def pose(m):
    """발사대 자기 좌표 → 지붕 좌표(원본 build_cradle.pose 와 같음)."""
    return m.translate([-AXL[0], 0, -AXL[1]]).rotate([0, -TH, 0]).translate([XAX, 0, HAX])
def pose_pt(x, y, z):
    c, s = math.cos(math.radians(TH)), math.sin(math.radians(TH)); dx, dz = x - AXL[0], z - AXL[1]
    return (XAX + dx * c - dz * s, y, HAX + dx * s + dz * c)

# ---------------- 서보 DS3218 (원본 build_launcher.py 의 STEP 실측값 그대로) ----------------
SERVO_L = dict(name="DS3218MG", body_l=40.1, body_w=20.1, flange_l=54.7, flange_t=3.2, hole_dl=49.4, hole_dw=10.0,
               hole_d=2.6, case_top=9.5, spline_end=14.5, below_h=27.7, shaft_off=10.4, horn_r=10.0,
               rib=dict(u=(-16.6, -10.4), v=0.8, h=2.0))
HORN_TOP, HORN_T = 1.6, 3.0
SERVO_CLR = 0.4
def servo_solid(S, horn=True, clr=0.0, ceil=0.0):
    """서보 자기 좌표 (u 몸통 길이: 축 → 먼 끝, v 폭, w 혼 쪽). 원점 = 축 중심선이 플랜지 윗면을 지나는 점. ceil = u 먼 끝(천장) 쪽 덧틈."""
    c = clr
    u0, u1 = -S["shaft_off"], S["body_l"] - S["shaft_off"]
    ex = (S["flange_l"] - S["body_l"]) / 2; w2 = S["body_w"] / 2
    s = box(u0 - ex - c, u1 + ex + c, -w2 - c, w2 + c, -S["flange_t"], 0)
    s += box(u0 - c, u1 + c + ceil, -w2 - c, w2 + c, 0, S["case_top"])
    s += box(u0 - c, u1 + c, -w2 - c, w2 + c, -S["flange_t"] - S["below_h"], -S["flange_t"])
    s += cyl_z(6.0 + c, 0, S["spline_end"] - HORN_T + HORN_TOP, 0, 0, 48)
    s += cyl_z(3.0 + c, 0, S["spline_end"], 0, 0, 32)
    if horn:
        s += cyl_z(S["horn_r"] + c, S["spline_end"] + HORN_TOP - HORN_T, S["spline_end"] + HORN_TOP, 0, 0, 64)
    if S.get("rib"):
        r = S["rib"]; s += box(r["u"][0] - c, r["u"][1] + c, -r["v"] - c, r["v"] + c, 0, r["h"] + c)
    return s
def servo_holes(S, depth=30, d=None):
    hs = m3.Manifold(); uc = S["body_l"] / 2 - S["shaft_off"]; d = d or S["hole_d"]
    for du in (-1, 1):
        for dv in (-1, 1):
            hs += cyl_z(d / 2, -depth, depth, uc + du * S["hole_dl"] / 2, dv * S["hole_dw"] / 2, 24)
    return hs
def place(m, origin, u, v, w):
    M = np.array([u, v, w], float).T
    return m.transform(np.c_[M, np.asarray(origin, float)].tolist())

# ---------------- 치수 ----------------
VD = P["V_DIST"] * SQ2; UD = P["UP_DIST"] * SQ2; SIDE = P["SIDE"]; ROOF = P["ROOF"]; FLOOR = P["FLOOR"]; WO = P["WALL_OUT"]
XR, XM = P["X_REAR"], P["X_MUZ"]
ZS0, ZS1 = P["SLOT_Z"]; CH = P["CH_HW"]; CHX0, CHX1 = P["CH_X"]
PCX, PR = P["PORT_CX"], P["PORT_R"]
SL = P["SLED_L"]; PZ0, PZ1 = P["PLATE_Z"]; BX0, BX1 = P["BAR_X"]
LPX, LPZ = P["LEVER_PIV"]; SPX, SPZ = P["SEAR_PIV"]
FLOOR_T = 3.0; BOT = -37.0            # 바닥 두께, 몸통 아래 상자 밑 z
WALL_Y = 18.0                         # 받침 벽 바깥 |y|
BLK_X = (7.5, 22.0); BLK_Y = 42.5     # 완충 주머니·고무줄 걸이 덩어리(앞끝 = 총구 면)
BUMP_T = P["BUMP_Y"][1] - P["BUMP_Y"][0]
ARCH_X = (XR, XR + 6.5); ARCH_Y = 52.3; RING_BOT = -16.0
BASE = dict(x=(-70.0, 37.0), y=(-44.0, 44.0), t=3.0)
ROOF_HOLES = [(sx * 32.5, sy * 26.0) for sx in (-1, 1) for sy in (-1, 1)] + [(sx * 5.0, sy * 36.0) for sx in (-1, 1) for sy in (-1, 1)]   # 원본 받침대와 같은 8 개
ROOF_HOLE_D = 3.4
VENT = (5.0, 48.0, -12.5, 12.5)
PIN_Y = 27.5                          # 걸쇠 축 핀 받침 바깥 면 |y|
LEVER_STOP_MARGIN = 5.5               # 레버 멈춤 턱: 발사 각보다 이만큼 더 가면 닿음(°)
HUMP = dict(x=-71.0, z=52.5)          # LIMO 지붕 뒤 턱(AgileX 메시: x < -70 에서 높이 41~49) 위로 띄움
POST_X = (-79.0, -71.0); POST_Z = -48.5
LEAF_T = 1.35; LEAF_PRE = 1.5          # 걸쇠 판 용수철 두께·예압(자유 모양이 기둥 윗면보다 이만큼 아래)

def bore_poly():
    yf = VD + FLOOR; zc = UD - SIDE; yr = UD - ROOF
    return [(-yf, FLOOR), (yf, FLOOR), (SIDE, SIDE - VD), (SIDE, zc), (yr, ROOF), (-yr, ROOF), (-SIDE, zc), (-SIDE, SIDE - VD)]
def outer_poly():
    return [(-17, BOT), (17, BOT), (17, -24), (WO, -14), (WO, 9), (5, 31), (-5, 31), (-WO, 9), (-WO, -14), (-17, -24)]

def sear_geo():
    cx, cz = -P["DRAW"] + BX1 - 1.0, P["BRIDGE_Z"][1] - 1.0
    u = np.array([cx - SPX, cz - SPZ]); L = float(np.linalg.norm(u)); u /= L; t = np.array([-u[1], u[0]]); R = L + 1.0
    Pp = np.array([SPX, SPZ])
    tip = Pp + u * R + t * P["TOOTH_TIP"]; base = Pp + u * R - t * P["TOOTH_BASE"]
    ra = math.radians(P["RAMP_DEG"]); s = (tip[1] - base[1]) / math.sin(ra)
    fwd = tip + np.array([math.cos(ra), -math.sin(ra)]) * s
    return dict(P=Pp, u=u, t=t, R=R, tip=tip, base=base, fwd=fwd, C=np.array([cx, cz]))
def lever_geo():
    park = math.radians(P["LEVER_PARK_DEG"])
    dv = np.array([math.sin(park), math.cos(park)]); nf = np.array([math.cos(park), -math.sin(park)])
    peg = np.array([LPX + P["PEG_R"][0], LPZ + P["PEG_R"][1]])
    return dict(dv=dv, nf=nf, peg=peg)
def tail_geo():
    """걸쇠 꼬리 윗면 줄(params.py 가 계산): A(걸쇠 축 위 2) → Q(레버 못 밑 0.6 틈) → B(12 더 앞)."""
    A = np.array(P["TAIL_A"]); Bp = np.array(P["TAIL_B"]); Q = np.array(P["TAIL_Q"])
    tv = (Bp - A) / np.linalg.norm(Bp - A); tn = np.array([-tv[1], tv[0]])
    return dict(A=A, B=Bp, Q=Q, tv=tv, tn=tn)

HOOK = dict(r=3.0, depth=6.6, flange_r=4.5)
def seat_post_poly(sx):
    z0, z1 = PZ0, 2 * P["SEAT_Z"] - PZ0; c = 1.0
    return [(sx - 2.0 + c, z0), (sx + 2.0 - c, z0), (sx + 2.0, z0 + c), (sx + 2.0, z1 - c), (sx + 2.0 - c, z1), (sx - 2.0 + c, z1), (sx - 2.0, z1 - c), (sx - 2.0, z0 + c)]
def hook_poly(hx):
    """몸통 고무줄 걸이 옆모습(발사대 좌표 x-z): 원 r 3 + 출력 자세에서 똑바로 아래를 보는 용골."""
    c, s_ = math.cos(math.radians(P["PITCH"])), math.sin(math.radians(P["PITCH"]))
    return Point(hx, P["HOOK_Z"]).buffer(HOOK["r"], 48).union(Point(hx - HOOK["depth"] * s_, P["HOOK_Z"] - HOOK["depth"] * c).buffer(0.01)).convex_hull
def band_loop_len(sled_x=0.0, hx=None):
    """고무줄 고리가 썰매 기둥과 몸통 걸이를 감싸는 길이(볼록 껍질 둘레, mm)."""
    hx = P["HOOK_X"] if hx is None else hx
    return unary_union([Polygon(seat_post_poly(P["SEAT_X"] + sled_x)), hook_poly(hx)]).convex_hull.length
# ---------------- 썰매 ----------------
def build_sled():
    s = box(BX0, BX1, -BLK_Y + 1.0, BLK_Y - 1.0, PZ0, PZ1)                                   # 가로대 + 날개(한 몸)
    ry0, ry1 = P["RUN_Y"]; pl = P["PAD_LEN"]; ly = P["LAND_Y"]; lz0, lz1 = P["LAND_Z"]
    st0, st1 = P["STRINGER_Y"]; fy0, fy1 = P["FIN_Y"]; fh = P["FACE_HW"]; ft = P["FACE_T"]; ftop = P["FIN_TOP"]
    half = m3.Manifold()
    half += box(-pl, 0, ry0, ry1, PZ0, PZ1) + box(-SL, -SL + pl, ry0, ry1, PZ0, PZ1)             # 날(앞·뒤 받침)
    half += box(-SL + pl, -pl, ry0, ry0 + 2.2, PZ0, PZ1)                                         # 날 가운데(좁게)
    half += box(-pl, 0, ry0, ly, lz0 - 0.01, lz1) + box(-SL, -SL + pl, ry0, ly, lz0 - 0.01, lz1)  # 옆 받침(옆벽 안쪽 면에 닿는 턱)
    half += box(-SL, 0, st0, st1, PZ0, PZ0 + 4.0)                                                # 가운데 세로대
    half += box(-SL, -SL + 3.0, st1, ry0, PZ0, PZ0 + 4.0)                                        # 뒤 가로 이음
    # 지느러미(위 공 받침): 앞이 가장 높고 뒤로 내려가기만 한다 + 가볍게 세모 창(천장 45°)
    prof = [(0.0, ftop), (-P["FIN_FLAT"], ftop - P["FIN_FLAT_DROP"]), (P["FIN_RAMP_END"], P["FIN_REAR_Z"]), (-SL, P["FIN_REAR_Z"]), (-SL, PZ0 + 3.9), (0.0, PZ0 + 3.9)]
    fin = Polygon(prof).difference(Polygon([(-4.0, -4.0), (-23.0, -4.0), (-4.0, 15.0)]))
    half += prism_xz(fin, fy0, fy1)
    # 고무줄 자리: 날개 끝에서 앞으로 목 + 세운 기둥(고무줄 힘선 z = 기둥 가운데)
    sx = P["SEAT_X"]; sy0, sy1 = P["SEAT_Y"]; sz = P["SEAT_Z"]
    half += box(BX1 - 0.01, sx + 2.0, BLK_Y - 3.0, BLK_Y, PZ0, PZ1)                              # 목(폭 3)
    half += prism_xz(seat_post_poly(sx), BLK_Y - 0.01, P["WING_Y"])                              # 기둥(모서리 1 mm 모따기 — 고무줄이 날에 안 닿게)
    half += box(sx - 3.0, sx + 3.0, sy1, P["WING_Y"], PZ0, 2 * sz - PZ0)                         # 끝 턱(고무줄이 안 빠짐)
    half += prism_xy([(BX0 + 0.01, ry1 - 0.01), (BX0 + 0.01, 38.0), (BX0 - 5.0, ry1 - 0.01)], PZ0, PZ1)   # 날개 뿌리 뒤 덧살: 완충이 닿는 띠(|y| 31.5~35.5) 뒤까지 — 멈출 때 가로대가 휘는 곳의 깊이를 5 → 6~7.3 mm 로
    s += mirror_y(half)
    # 앞판: 아래(공 닿는 곳) + 꼭대기 가로대(위 공 받침), 가운데 밑은 걸쇠 이빨이 지나가게 파냄
    s += box(-ft, 0, -fh, fh, PZ0, 6.0) + box(-ft, 0, -fh, fh, ftop - 2.6, ftop)
    s -= box(-ft - 1, 1, -P["BRIDGE_HW"], P["BRIDGE_HW"], PZ0 - 1, -2.5)
    s -= prism_xz([(0.01, ftop + 0.01), (0.01, ftop - 1.2), (-1.2, ftop + 0.01)], -fh - 1, fh + 1)   # 꼭대기 앞 모서리 모따기
    # 걸쇠 다리: 가로대 가운데 밑을 파냄, 앞-위 모서리(걸리는 곳)·뒤-아래 모서리(비탈 타는 곳) 모따기
    bh = P["BRIDGE_HW"]; bz0, bz1 = P["BRIDGE_Z"]
    s -= box(BX0 - 1, BX1 + 1, -bh, bh, PZ0 - 1, bz0)
    s -= prism_xz([(BX1 + 0.01, bz1 + 0.01), (BX1 + 0.01, bz1 - 0.6), (BX1 - 0.6, bz1 + 0.01)], -bh, bh)
    s -= prism_xz([(BX0 - 0.01, bz0 - 0.01), (BX0 + 0.8, bz0 - 0.01), (BX0 - 0.01, bz0 + 0.8)], -bh, bh)
    # 레버가 미는 모서리(가로대 앞-아래): 45° 1.5
    for sg in (1, -1):
        y0, y1 = sorted((sg * st1, sg * ry0))
        s -= prism_xz([(BX1 + 0.01, PZ0 - 0.01), (BX1 + 0.01, PZ0 + 1.5), (BX1 - 1.5, PZ0 - 0.01)], y0, y1)
    return s

# ---------------- 레버 ----------------
def build_lever(q_deg=0.0):
    """L 좌표, 레버 각 q(0 = 쉼(발사 준비), + = 장전 쪽: 갈래 끝이 뒤로)."""
    G = lever_geo(); dv, nf = G["dv"], G["nf"]; R, W = P["LEVER_R"], P["PRONG_W"]; y0, y1 = P["PRONG_Y"]
    piv = np.array([LPX, LPZ])
    a = piv; b = piv + dv * (R - W / 2); c = b + nf * W; d_ = a + nf * 16.0                 # 뒷변(미는 변)은 축을 지나는 곧은 줄, 앞변은 뿌리 16 → 끝 9
    prong = Polygon([tuple(a), tuple(b), tuple(c), tuple(d_)]).union(Point(*(piv + dv * (R - W / 2) + nf * W / 2)).buffer(W / 2, 32))
    thick = prong.intersection(Point(*piv).buffer(46.0, 64))                                  # 썰매 밑으로만 다니는 뿌리 쪽
    hub = Point(*piv).buffer(12.5, 48)
    pegc = G["peg"]
    web = unary_union([hub, Point(*pegc).buffer(5.0, 24)]).convex_hull
    plate = unary_union([prong, hub, web])
    lev = prism_xz(plate, y0, y1)
    lev += cyl_y(12.5, y0 - 4.0, y0 + 0.01, LPX, LPZ, 64) + prism_xz(thick, y0 - 4.0, y0 + 0.01)   # 허브·갈래 뿌리 덧살(가운데 쪽으로 4)
    lev += cyl_y(P["PEG_RAD"], P["PEG_Y"][0], y0 + 0.01, pegc[0], pegc[1], 32)          # 못(가운데로 뻗음)
    lev += m3.Manifold.cylinder(2.5, 5.0, P["PEG_RAD"], 32).rotate([90, 0, 0]).translate([pegc[0], y0 + 0.01, pegc[1]])   # 못 뿌리 굵게
    # 혼 자리(원본 print_lever_M3 와 같음): 가운데 Ø7, M3 홈 4 개(폭 3.4, r 6~10), 머리 자리 Ø6.2 를 혼 쪽 3 mm 남기고
    lev -= cyl_y(3.5, y0 - 5, y1 + 1, LPX, LPZ, 32)
    for k in range(4):
        th = math.radians(45 + 90 * k + P["LEVER_PARK_DEG"])
        p6 = piv + 6 * np.array([math.cos(th), math.sin(th)]); p10 = piv + 10 * np.array([math.cos(th), math.sin(th)])
        lev -= (cyl_y(1.7, y0 - 5, y1 + 1, p6[0], p6[1], 16) + cyl_y(1.7, y0 - 5, y1 + 1, p10[0], p10[1], 16)).hull()
        lev -= (cyl_y(3.1, y0 - 5, y1 - 3.0, p6[0], p6[1], 24) + cyl_y(3.1, y0 - 5, y1 - 3.0, p10[0], p10[1], 24)).hull()
    return rot_y_about(lev, -q_deg, LPX, LPZ) if q_deg else lev

# ---------------- 걸쇠 ----------------
def sear_profile(leaf_on=True):
    G = sear_geo(); T = tail_geo(); Pp = G["P"]
    hub = Point(*Pp).buffer(4.6, 48)
    tooth = Polygon([tuple(G["tip"]), tuple(G["base"]), tuple(G["fwd"])])
    arm = unary_union([hub, Point(G["base"][0] + 2.0, G["base"][1] - 2.2).buffer(2.4, 24), Point(G["fwd"][0] - 3.0, G["fwd"][1] - 2.2).buffer(2.4, 24)]).convex_hull
    arm = arm.intersection(sbox(Pp[0] - 20, -60, 0, G["base"][1] + 0.001)).union(hub)
    nose = unary_union([hub, sbox(Pp[0] - 10.0, FLOOR, Pp[0] - 3.0, FLOOR + 4.0)]).convex_hull          # 멈춤 코: 밑면이 총신 바닥(z FLOOR)에 앉는다
    tv, tn = T["tv"], T["tn"]; TH_ = 4.0                                                          # 꼬리 두께(옆모습)
    tail = Polygon([tuple(T["A"]), tuple(T["B"]), tuple(T["B"] - tn * TH_), tuple(T["A"] - tn * 5.5)])
    # 판 용수철: 꼬리 끝 밑에서 뒤로, 끝이 몸통 기둥(POST) 위에 얹힌다. 자유 모양은 기둥 윗면보다 1.5 아래(눌려 조립 = 예압)
    root = T["Q"] - tn * TH_ + tv * 1.0
    px_ = (POST_X[0] + POST_X[1]) / 2; end = np.array([px_ - 3.0, POST_Z + 0.5 - LEAF_PRE])
    lv = end - root; Ll = float(np.linalg.norm(lv)); lv /= Ll; ln = np.array([-lv[1], lv[0]])
    leaf = Polygon([tuple(root + ln * LEAF_T / 2), tuple(end + ln * LEAF_T / 2), tuple(end - ln * LEAF_T / 2), tuple(root - ln * LEAF_T / 2)])
    foot = Polygon([tuple(T["Q"] - tn * (TH_ - 1.0) + tv * 6.0), tuple(T["Q"] - tn * (TH_ - 1.0) - tv * 4.0), tuple(root - ln * LEAF_T / 2 - lv * 0.5), tuple(root + lv * 3.0 - ln * LEAF_T / 2)]).convex_hull
    if not leaf_on: leaf = Polygon(); foot = Polygon()
    prof = unary_union([g for g in (hub, tooth, arm, nose, tail, leaf, foot) if not g.is_empty]).buffer(0)
    prof = prof.difference(Point(*Pp).buffer(2.75, 48))
    # 장전 끝(썰매 앞면 x -66.25)에서 앞면에 닿은 공(가운데 x -46.25, 반지름 20.3 + 0.3)이 걸쇠 앞 비탈 아래쪽에 닿지 않게 깎는다.
    # 깎이는 곳은 비탈의 z < -7.7 부분(가로대 다리가 타는 높이보다 아래)이라 장전 때 다리가 비탈을 타는 데는 영향이 없다.
    prof = prof.difference(Point(-P["BACK_MAX"] - 0.25 + P["R_BALL"], 0.0).buffer(P["R_BALL"] + 0.6, 128))
    return prof, dict(leaf_len=Ll, leaf_end=end.tolist(), root=root.tolist())
def build_sear(th_deg=0.0, relax_leaf=False, leaf=True):
    prof, info = sear_profile(leaf)
    if not relax_leaf and leaf:        # 조립 자세: 판 용수철 끝이 기둥 윗면에 얹힌 모양(자유 모양에서 1.5 들림) — 겹침 검사용으로 끝을 잘라 맞춘다
        prof = prof.difference(sbox(POST_X[0] - 6, POST_Z - 3.0, POST_X[1] + 6, POST_Z + 0.02))
    s = prism_xz(prof, -P["SEAR_HW"], P["SEAR_HW"])
    return rot_y_about(s, th_deg, SPX, SPZ) if th_deg else s
PIN = dict(axial=0.4, barb=0.6, barb_len=2.2, lead=2.4, slit_w=1.2, slit_from=17.0, barb_hz=1.3, hole_r=2.7)
def build_sear_pin():
    """Ø5 핀: 몸통 양쪽 벽·안쪽 받침을 지나 걸쇠를 꿴다. -y 끝 머리 Ø8, +y 끝은 갈라진 딸깍 끝(두 다리가 오므라들며 구멍을 지나 벽 바깥에서 벌어져 걸림 → 빠지지 않는다).
    바닥 0.5 평면(눕혀 출력 — 층이 핀 길이 방향). 갈라진 틈은 출력 자세에서 세로(z) 방향이라 서포트 없음."""
    y0 = -PIN_Y; ya = PIN_Y + PIN["axial"]; yb = ya + PIN["barb_len"]; yt = yb + PIN["lead"]; rb = 2.5 + PIN["barb"]
    pin = cyl_y(2.5, y0, yb, SPX, SPZ, 48) + cyl_y(4.0, y0 - 2.0, y0, SPX, SPZ, 48)
    pin += m3.Manifold.cylinder(PIN["lead"], 2.5, 1.9, 48).rotate([-90, 0, 0]).translate([SPX, yb, SPZ])       # 끝 앞: 가늘어지는 길잡이
    barb = cyl_y(rb, ya, yb, SPX, SPZ, 48) + m3.Manifold.cylinder(PIN["lead"], rb, 1.9, 48).rotate([-90, 0, 0]).translate([SPX, yb, SPZ])
    pin += barb ^ box(SPX - 6, SPX + 6, ya, yt, SPZ - PIN["barb_hz"], SPZ + PIN["barb_hz"])               # 턱은 좌우(x)로만 튀어나옴
    pin -= box(SPX - PIN["slit_w"] / 2, SPX + PIN["slit_w"] / 2, PIN["slit_from"], yt + 1, SPZ - 6, SPZ + 6)   # 갈라진 틈
    pin -= box(SPX - 6, SPX + 6, y0 - 3, yt + 1, SPZ - 6, SPZ - 2.0)
    return pin

# ---------------- 완충(굽이 용수철) ----------------
# 굽이 다리의 굽힘 모멘트는 힘선(z = 가로대 가운데)에서 0, 위·아래 이음에서 최대 → 다리 두께를 √(거리)로 바꿔 겉면 응력을 고르게(같은 부피로 에너지 3 배 가까이).
# 다만 썰매가 부딪히는 동안은 완충 자체 질량 때문에 모멘트 0 자리가 움직여 허리(가운데 가는 곳)에 굽힘이 걸린다(시간 풀이) → 허리 두께를 1.6 이 아니라 2.8 로.
# 다리 2.5 개(반 + 2), 이음은 다리 끝보다 두껍게(모서리 응력집중 몫). 꽂이는 몸통 주머니에 위에서 꽂고 딸깍 턱(휘는 팔)이 주머니 홈에 걸린다.
BUMP = dict(z=(-44.0, 28.0), t_end=4.0, t_legs=(4.0, 4.0, 4.0), t_min=2.8, t_link=4.6, legs_x=(-23.0, -14.0, 2.0), fillet=2.0,
            pad_x=(BX1, BX1 + 2.0), pad_z=(-11.5, -4.5), crown=25.0, pad_w=4.0,
            tongue_w=7.0, tongue_z0=4.0, pocket_top=22.0, arm_t=1.2, arm_gap=0.6, det=0.6, det_z=17.0, fit=0.2)
def bumper_profile():
    B = BUMP; zc = (PZ0 + PZ1) / 2; z0, z1 = B["z"]; tl = B["t_link"]; H = z1 - tl - zc
    def leg(xc, za, zb, te_):
        zs = np.linspace(za, zb, 80)
        ht = np.minimum(te_, np.maximum(B["t_min"], te_ * np.sqrt(np.abs(zs - zc) / H))) / 2
        return Polygon([(xc - h, z) for h, z in zip(ht, zs)] + [(xc + h, z) for h, z in zip(ht[::-1], zs[::-1])])
    x0, x1, x2 = B["legs_x"]; t0, t1, t2 = B["t_legs"]; te = B["t_end"] / 2
    tx0 = BLK_X[0] + 1.8; tx1 = tx0 + B["tongue_w"]
    spring = unary_union([leg(x0, zc - 1.2, z1, t0), leg(x1, z0, z1, t1), leg(x2, z0, z1, t2),
                          sbox(x0 - t0 / 2, z1 - tl, x1 + t1 / 2, z1), sbox(x1 - t1 / 2, z0, x2 + t2 / 2, z0 + tl), sbox(x2 - t2 / 2, z1 - tl, tx0 + 0.01, z1)]).buffer(0)
    spring = spring.buffer(B["fillet"], 16).buffer(-B["fillet"], 16)                     # 안쪽 모서리(다리-이음)를 R 2 로
    # 받이: 썰매 날개 앞면에 닿는 곳. 닿는 면은 볼록(R 25) → 힘선이 늘 가로대 가운데 높이
    px0, px1 = B["pad_x"]; pz0, pz1 = B["pad_z"]
    pad = sbox(px0, pz0, px1, pz1).intersection(Point(px0 + B["crown"], zc).buffer(B["crown"], 256))
    stem = sbox(px1 - 0.3, zc - 1.2, x0 + 0.01, zc + 1.2)
    stem = stem.union(Polygon([(x0 - 2.4, zc - 1.2), (x0 + 0.01, zc - 2.6), (x0 + 0.01, zc + 2.6), (x0 - 2.4, zc + 1.2)]))    # 줄기-다리 이음 넓힘(폭 4 → 10 으로 힘이 퍼지는 곳)
    # 꽂이: 몸(뒤쪽) + 휘는 팔(앞쪽, 끝에 딸깍 턱)
    mw = B["tongue_w"] - B["arm_gap"] - B["arm_t"]; tz0 = B["tongue_z0"]; dz = B["det_z"]; d = B["det"]
    tongue = unary_union([sbox(tx0, tz0, tx0 + mw, z1), sbox(tx0, tz0, tx1, tz0 + 3.0), sbox(tx1 - B["arm_t"], tz0, tx1, dz + 2.0),
                          Polygon([(tx1 - 0.01, dz - 0.9), (tx1 + d, dz - 0.3), (tx1 + d, dz + 0.3), (tx1 - 0.01, dz + 0.65)])])
    prof = unary_union([spring, pad, stem, tongue]).buffer(0)
    return prof, dict(legs_x=[x0, x1, x2], tongue_x=(tx0, tx1), tongue_z=(tz0, z1), main_w=mw, H=H, zc=zc)
def build_bumper(side=1, compress=0.0):
    prof, info = bumper_profile()
    y0, y1 = P["BUMP_Y"]
    b = prism_xz(prof, y0, y1)
    # 받이·줄기는 폭 가운데 4 mm 만 남긴다: (1) 썰매 날개가 처음 부딪히는 덩어리(받이 + 줄기)를 0.12 g 으로 — 첫 충격 힘 ∝ √(부딪히는 질량)
    # (2) 힘이 완충 폭 가운데로 들어가 굽이 다리가 비틀리지 않는다.
    yc = (y0 + y1) / 2; hw = BUMP["pad_w"] / 2; xcut = BUMP["legs_x"][0] - BUMP["t_min"] / 2 - 0.2
    for ya, yb in ((y0 - 1, yc - hw), (yc + hw, y1 + 1)):
        b -= box(BUMP["pad_x"][0] - 1, xcut, ya, yb, BUMP["pad_z"][0] - 0.5, BUMP["pad_z"][1] + 0.5)
    # 줄기 밑·위 45° 받침(옆면을 바닥에 두고 뽑을 때 줄기가 허공에서 시작하지 않게; 위쪽도 같게 해 좌우 완충이 같은 부품)
    zc = (PZ0 + PZ1) / 2; wl = yc - hw - y0
    b += prism_xy([(xcut + 0.3, y0), (xcut + 0.3, yc - hw + 0.01), (xcut - wl, yc - hw + 0.01)], zc - 1.2, zc + 1.2)
    b += prism_xy([(xcut + 0.3, y1), (xcut - wl, yc + hw - 0.01), (xcut + 0.3, yc + hw - 0.01)], zc - 1.2, zc + 1.2)
    return b if side == 1 else b.mirror([0, 1, 0])

def lever_stop():
    """레버 멈춤 턱(+y 벽 안쪽): 발사 각을 약 5° 넘기면 갈래 앞변(축에서 47~55)이 여기 닿는다 → 서보가 멈춰도 걸쇠 꼬리·기둥이 아니라 벽이 받는다."""
    R, W = P["LEVER_R"], P["PRONG_W"]; piv = np.array([LPX, LPZ])
    ang = math.radians(P["LEVER_PARK_DEG"] - (P["LEVER_TRIP_DEG"] - LEVER_STOP_MARGIN))
    dq = np.array([math.sin(ang), math.cos(ang)]); nq = np.array([math.cos(ang), -math.sin(ang)])
    wid = lambda r: 16.0 - (16.0 - W) * r / (R - W / 2)
    p0 = piv + dq * 47.0 + nq * wid(47.0); p1 = piv + dq * 55.0 + nq * wid(55.0)
    top = Polygon([tuple(p0), tuple(p1), tuple(p1 + nq * 6.0), tuple(p0 + nq * 6.0)])
    low = Polygon([tuple(p0 + nq * 4.5), tuple(p1 + nq * 4.5), tuple(p1 + nq * 10.5), tuple(p0 + nq * 10.5)])
    return m3.Manifold.hull(prism_xz(top, 9.0, CH + 0.3) + prism_xz(low, CH + 0.2, CH + 0.3))

# ---------------- 몸통(한 덩어리) ----------------
def print_tabs():
    """출력용 떼어내는 이음(발사대 좌표): 옆 홈 뒤끝에서 홈 바닥(아래 몸통)과 홈 천장(위 몸통)을 잇는 얇은 판 2 개.
    몸통을 15° 기운 채 밑받침을 바닥에 두고 뽑으면 위 몸통(홈 위쪽)의 가장 낮은 곳이 뒤끝 홈 천장이라 허공에서 시작한다 → 이 판이 받쳐 준다. 출력 뒤 니퍼로 잘라 낸다
    (썰매가 가장 뒤로 가도 x -116.75 — 판 앞면 -118 보다 앞이라, 자국이 조금 남아도 닿지 않는다)."""
    t = m3.Manifold()
    for sg in (1, -1):
        prof = [(21.8, ZS0 - 0.3), (26.0, ZS0 - 0.3), (26.0, ZS1 + (26.0 - SIDE - 1.0) + 0.3), (SIDE + 1.0, ZS1 + 0.3), (21.8, ZS1 + 0.3)]
        g = prism_yz(prof, XR, XR + TAB_T); t += g if sg == 1 else g.mirror([0, 1, 0])
    return t
TAB_T = 1.0
def build_body(tabs=False):
    """tabs=True: 출력용(떼어내는 이음 2 개 포함). 조립·검사는 tabs=False."""
    # --- 총신(발사대 좌표) ---
    b = prism_yz(outer_poly(), XR, XM)
    b += cyl_z(P["STUB_R"], -5.0, P["STUB_TOP"], PCX, 0, 128)
    b -= prism_yz(bore_poly(), XR - 1, XM + 1)
    b -= cyl_z(PR, 3.0, P["STUB_TOP"] + 1, PCX, 0, 128)
    b -= m3.Manifold.cylinder(0.61, PR, PR + 0.6, 96).translate([PCX, 0, P["STUB_TOP"] - 0.6])       # 공 통 위 안쪽 모따기
    # 가운데 길: 바닥 아래는 뒤끝 ~ CH_FRONT 가 비고, CH_X 범위는 바닥도 트임
    b -= box(XR - 1, P["CH_FRONT"], -CH, CH, BOT - 1, FLOOR - FLOOR_T)
    b -= box(CHX0, CHX1, -CH, CH, FLOOR - FLOOR_T - 1, CH - VD + 0.6)
    # 옆 홈: 뚫린 홈(날개) + 앞 막힌 홈(날 앞 받침), 천장 바깥쪽 45° (눕힌 천장 서포트 없음)
    for sg in (1, -1):
        ys = sorted((sg * 15.0, sg * 60.0))
        b -= box(XR - 1, P["SLOT_X_END"], ys[0], ys[1], ZS0, ZS1)
        ys = sorted((sg * 15.0, sg * P["GROOVE_Y"]))
        b -= box(P["SLOT_X_END"] - 0.01, XM + 1, ys[0], ys[1], ZS0, ZS1)
        ch1 = [(SIDE + 1.0, ZS1 - 0.01), (WO + 0.5, ZS1 - 0.01), (WO + 0.5, ZS1 + (WO + 0.5 - SIDE - 1.0))]
        ch2 = [(SIDE + 1.0, ZS1 - 0.01), (P["GROOVE_Y"], ZS1 - 0.01), (P["GROOVE_Y"], ZS1 + (P["GROOVE_Y"] - SIDE - 1.0))]
        c1 = prism_yz(ch1, XR - 1, P["SLOT_X_END"]); c2 = prism_yz(ch2, P["SLOT_X_END"] - 0.01, XM + 1)
        b -= (c1 + c2) if sg == 1 else (c1 + c2).mirror([0, 1, 0])
    # 뒤 고리(위·아래 몸통을 잇는다. 날개는 고리 안으로 지나감 — 썰매를 뒤에서 넣는다)
    # 닫힌 고리: 위 가로대(위 몸통) — 바깥 기둥 — 아래 가로대(아래 몸통). 썰매는 조립 때만 이 고리 안으로 지나간다(쓰는 동안 날개는 x -104 까지만 온다).
    # 위 몸통은 앞쪽(x > 홈 앞끝)에서만 아래 몸통과 붙어 있어, 이 고리가 뒤끝에서 둘을 묶어 홈 높이(썰매 위아래 틈)와 좌우 어긋남을 잡는다.
    # 아래 가로대 밑면은 45° 로 못 만든다(썰매 지나갈 자리와 겹침) → 출력 때 바깥 기둥 발 밑에 판에서 올라오는 서포트, 가로대는 다리(브리지 24 mm).
    wy = P["WING_Y"] + 0.8; top = 2 * P["SEAT_Z"] - PZ0 + 1.5
    arch = Polygon([(24.5, RING_BOT), (ARCH_Y, RING_BOT), (ARCH_Y, top + 5.0), (WO - 0.5, top + 5.0), (WO - 0.5, -12.6), (24.5, -12.6)]).difference(sbox(WO - 1, -12.5, wy, top))
    arch = arch.union(sbox(wy, RING_BOT - 3.0, ARCH_Y, RING_BOT + 0.01))                              # 바깥 기둥 발(서포트가 닿는 평평한 밑면)
    b += mirror_y(prism_yz(arch, ARCH_X[0], ARCH_X[1]))
    # 완충 주머니·고무줄 걸이 덩어리: 받침 벽에서 45° 로 올라온 받침 위
    blk = Polygon([(16.5, -34.0), (BLK_Y, -34.0 + (BLK_Y - 16.5)), (BLK_Y, BUMP["pocket_top"]), (WO - 0.5, BUMP["pocket_top"]), (WO - 0.5, -14.0), (16.5, -24.0)])   # 안쪽 변이 총신 비탈·아래 상자 안 → 밑 끝이 허공에서 시작하지 않는다
    blkm = prism_yz(blk, BLK_X[0], BLK_X[1])
    _, bi = bumper_profile(); tx0, tx1 = bi["tongue_x"]; tz0 = bi["tongue_z"][0]
    by0, by1 = P["BUMP_Y"]
    ft = BUMP["fit"]; dz = BUMP["det_z"]; dd = BUMP["det"]
    blkm -= box(tx0 - ft, tx1 + ft, by0 - ft, by1 + ft, tz0 - ft, 40.0)                               # 꽂이 주머니(위에서 꽂음, 한쪽 틈 0.2)
    blkm -= prism_xz([(tx1 + ft - 0.01, dz - 1.3), (tx1 + ft + dd + 0.2, dz - 0.5), (tx1 + ft + dd + 0.2, dz + 0.5), (tx1 + ft - 0.01, dz + 0.9)], by0 - ft, by1 + ft)   # 딸깍 턱이 걸리는 홈
    for hx in (P["HOOK_X"], P["HOOK_X_STRONG"]):
        blkm += keel_y(HOOK["r"], 36.0, P["SEAT_Y"][1] + 0.5, hx, P["HOOK_Z"], HOOK["depth"])              # 덩어리 안(y 36)에서 시작 → 용골 끝이 덩어리 45° 밑면에서 자란다
        blkm += keel_y(HOOK["flange_r"], P["SEAT_Y"][1] + 0.5, P["SEAT_Y"][1] + 2.0, hx, P["HOOK_Z"], HOOK["depth"])        # 턱: 용골 끝이 걸이와 같은 높이 → 허공에서 시작하지 않는다
    b += mirror_y(blkm)
    # 걸쇠 축: 안쪽 받침(걸쇠를 가운데에 둠) + 바깥 머리 자리 + 구멍
    for sg in (1, -1):
        ys = sorted((sg * (P["SEAR_HW"] + 0.3), sg * (CH + 1.0)))
        b += tear_y_down(4.6, ys[0], ys[1], SPX, SPZ, k=1.9)
        ys = sorted((sg * 16.9, sg * PIN_Y))                                                         # 아래 상자 벽(|y| 17)까지 → 용골 끝이 벽에서 시작
        b += tear_y_down(6.0, ys[0], ys[1], SPX, SPZ, k=2.2)
    b -= cyl_y(PIN["hole_r"], -30, 30, SPX, SPZ, 32)                                                 # 핀 Ø5 ↔ 구멍 Ø5.4 (축 ↔ 축 구멍 한쪽 0.2)
    b += lever_stop()
    b = pose(b)
    # --- 받침(지붕 좌표) ---
    keep = box(BASE["x"][0], BASE["x"][1], -100, 100, 0, 300)
    walls = mirror_y(box(XR, XM, CH, WALL_Y, -150, BOT + 1))
    fr = box(16.0, XM, -CH - 0.1, CH + 0.1, -150, BOT + 1)
    post = box(POST_X[0], POST_X[1], -2.0, 2.0, -150, POST_Z)
    w = (pose(walls + fr + post)) ^ keep
    gab = prism_yz([(-CH - 0.2, -1.0), (CH + 0.2, -1.0), (CH + 0.2, 8.0), (0.0, 8.0 + CH + 0.2), (-CH - 0.2, 8.0)], 0.0, BASE["x"][1] + 1)     # 앞 가로벽 밑: 지붕 환기구 위를 45° 아치로 비움
    w -= gab
    b += w
    b += box(BASE["x"][0], BASE["x"][0] + 5.0, -CH - 0.1, CH + 0.1, 0, 20.0)                         # 뒤 아래 가로 이음
    for xr in (-60.0, -12.0, 22.0):                                                                  # 벽 바깥 45° 받침 날개
        g = prism_yz([(WALL_Y - 0.2, 0.0), (BASE["y"][1] - 4.0, 0.0), (WALL_Y - 0.2, BASE["y"][1] - 4.0 - WALL_Y + 0.2)], xr, xr + 4.0)
        b += mirror_y(g)
    base = box(BASE["x"][0], BASE["x"][1], BASE["y"][0], BASE["y"][1], 0, BASE["t"])
    b += base
    # 서보 자리(+y 바깥): 축은 레버 축, 몸통은 지붕 좌표로 곧게 위로 섬 → 천장이 수평 다리(폭 20.9)
    pw = pose_pt(LPX, 0, LPZ); horn_top_y = P["PRONG_Y"][1]
    fl_y = horn_top_y + HORN_TOP + SERVO_L["spline_end"]          # 플랜지 윗면(혼 쪽 면) y
    S = SERVO_L; ex = (S["flange_l"] - S["body_l"]) / 2
    bx0, bx1 = pw[0] - S["body_w"] / 2 - 5.0, pw[0] + S["body_w"] / 2 + 5.0
    bz0, bz1 = pw[2] - S["shaft_off"] - ex - 4.5, pw[2] + S["body_l"] - S["shaft_off"] + ex + 4.5
    br = box(bx0, bx1, WALL_Y - 0.2, fl_y, bz0, bz1)
    br += m3.Manifold.hull(box(bx0, bx1, WALL_Y - 0.2, WALL_Y - 0.1, bz0 - (fl_y - WALL_Y), bz0 + 0.1) + box(bx0, bx1, WALL_Y - 0.2, fl_y, bz0, bz0 + 0.1))
    b += br
    sv = lambda m: place(m, (pw[0], fl_y, pw[2]), (0, 0, 1), (-1, 0, 0), (0, -1, 0))
    b -= sv(servo_solid(S, horn=True, clr=SERVO_CLR, ceil=0.6))
    hr = S["horn_r"] + 1.0; w0, w1 = S["spline_end"] + HORN_TOP - HORN_T - 0.5, fl_y - CH + 0.3
    b -= sv((cyl_z(hr, w0, w1, 0, 0, 64) + box(hr * SQ2 - 0.02, hr * SQ2, -0.01, 0.01, w0, w1)).hull())               # 혼이 도는 자리(벽 안쪽 면에서 3.3 mm): 눕힌 Ø22 → 위(출력 z)로 45° 지붕
    b -= sv(servo_holes(S, depth=14, d=2.0))                                                          # 서보 동봉 나사(나사산은 PLA 에 직접)
    b -= tear_y(12.0, -WALL_Y - 1, -CH + 0.5, pw[0], pw[2])                                           # -y 벽: 혼 나사 드라이버 구멍
    # 지붕 나사 구멍(원본 받침대와 같은 8 곳 Ø3.4)·환기구
    for (x, y) in ROOF_HOLES:
        b -= cyl_z(ROOF_HOLE_D / 2, -1, BASE["t"] + 1, x, y, 32)
    b -= box(VENT[0], VENT[1], VENT[2], VENT[3], -1, BASE["t"] + 1)
    b -= box(-400, HUMP["x"], -200, 200, -50, HUMP["z"])                                              # LIMO 뒤 턱 위로 띄움
    if tabs: b += pose(print_tabs())
    b ^= box(-400, 400, -200, 200, 0, 400)
    return b

# ---------------- 조립 자세 ----------------
def sled_at(x): return build_sled().translate([x, 0, 0])
def orig_mesh(name):
    ws = os.path.expanduser(os.environ.get("LIMO_FIRE_WS", "~/limo_fire_ws"))
    return trimesh.load(os.path.join(ws, "sim/mujoco_ball_mvp/assets/actual_launcher", name))
def hopper_tube_L():
    """원본 공 통(자기 좌표: 가운데 x -19, 소켓 밑 z 0) → 발사대 좌표: 소켓이 몸통 통 위에 10 mm 끼워짐."""
    t = orig_mesh("print_hopper_tube.stl"); t.apply_translation([PCX + 19.0, 0, P["STUB_TOP"] - 10.0]); return t
def hopper_cap_L():
    c = orig_mesh("print_hopper_cap.stl"); c.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))
    c.apply_translation([PCX, 0, P["STUB_TOP"] - 10.0 + 164.8 + 2.0]); return c
def pose_tm(tm):
    c, s = math.cos(math.radians(TH)), math.sin(math.radians(TH))
    M = np.eye(4); M[:3, :3] = [[c, 0, -s], [0, 1, 0], [s, 0, c]]
    T0 = np.eye(4); T0[:3, 3] = [-AXL[0], 0, -AXL[1]]; T1 = np.eye(4); T1[:3, 3] = [XAX, 0, HAX]
    t = tm.copy(); t.apply_transform(T1 @ M @ T0); return t
def servo_W():
    pw = pose_pt(LPX, 0, LPZ); fl_y = P["PRONG_Y"][1] + HORN_TOP + SERVO_L["spline_end"]
    return place(servo_solid(SERVO_L, horn=True), (pw[0], fl_y, pw[2]), (0, 0, 1), (-1, 0, 0), (0, -1, 0))

def mass_props(tm, density=1.24e-6):
    """kg, mm 단위 무게중심, kg·m² 관성(무게중심 둘레, 좌표축)."""
    t = tm.copy(); t.density = density * 1e9 * 1e-9      # g/mm³ 로 맞추지 않고 부피로 직접
    vol = t.volume; m = vol * density
    c = t.center_mass; I = t.moment_inertia * (density / t.density) * 1e-6   # mm² → m²
    return m, c, I

if __name__ == "__main__":
    os.makedirs(os.path.join(ROOT, "stl"), exist_ok=True); os.makedirs(os.path.join(D, "asm"), exist_ok=True)
    info = {}
    parts = dict(body=build_body(tabs=True), sled=build_sled(), lever=build_lever(), sear=build_sear(relax_leaf=True), sear_pin=build_sear_pin(), bumper=build_bumper())
    for k, mf in parts.items():
        tm = to_t(mf)
        info[k] = dict(watertight=bool(tm.is_watertight), pieces=len(tm.split(only_watertight=False)), volume_cm3=round(tm.volume / 1000, 3), ext=np.round(tm.extents, 2).tolist())
        print(k, info[k])
    # --- 출력 자세 STL ---
    def save_print(mf, name, R=None):
        tm = to_t(mf)
        if R is not None: tm.apply_transform(R)
        tm.apply_translation([-tm.bounds[:, 0].mean(), -tm.bounds[:, 1].mean(), -tm.bounds[0][2]])
        tm.export(os.path.join(ROOT, "stl", name)); return tm
    rx = lambda deg: trimesh.transformations.rotation_matrix(math.radians(deg), [1, 0, 0])
    ry = lambda deg: trimesh.transformations.rotation_matrix(math.radians(deg), [0, 1, 0])
    save_print(parts["body"], "print_body_v3.stl")                                   # 밑받침이 바닥
    save_print(parts["sled"], "print_sled_v3.stl")                                   # 판 밑면이 바닥
    save_print(parts["lever"], "print_lever_v3.stl", rx(-90))                         # 혼 쪽 면(+y)이 바닥
    save_print(parts["sear"], "print_sear_v3.stl", rx(90))                            # 옆면이 바닥
    save_print(parts["sear_pin"], "print_sear_pin_v3.stl")                            # 눕혀(깎은 평면이 바닥)
    save_print(parts["bumper"], "print_bumper_v3.stl", rx(90))                        # 옆면이 바닥(양쪽 같은 것 2 개)
    # --- 조립 자세(지붕 좌표) ---
    body_asm = build_body()
    asm = dict(body=to_t(body_asm), sled=pose_tm(to_t(parts["sled"])), lever=pose_tm(to_t(parts["lever"])), sear=pose_tm(to_t(build_sear())),
               sear_pin=pose_tm(to_t(parts["sear_pin"])), bumper_L=pose_tm(to_t(build_bumper(1))), bumper_R=pose_tm(to_t(build_bumper(-1))),
               servo=to_t(servo_W()), hopper_tube=pose_tm(hopper_tube_L()), hopper_cap=pose_tm(hopper_cap_L()))
    for k, tm in asm.items():
        tm.export(os.path.join(D, "asm", f"asm_{k}.stl"))
    # --- 질량(시뮬용) ---
    rho = 1.24e-6
    def mp(tm, origin):
        vol = tm.volume; m = vol * rho; c = tm.center_mass - np.asarray(origin)
        I = tm.moment_inertia / tm.mass * m * 1e-6 if tm.mass > 0 else np.zeros((3, 3))
        return m, c, I
    sled_tm = to_t(parts["sled"]); lever_tm = to_t(parts["lever"]); sear_tm = to_t(build_sear()); bump_tm = to_t(parts["bumper"])
    ms, cs, Is = mp(sled_tm, (0, 0, 0)); ml, cl, Il = mp(lever_tm, (LPX, 0, LPZ)); mr, cr, Ir = mp(sear_tm, (SPX, 0, SPZ))
    # 고정부(발사대 좌표): 몸통(벽 3 줄 + 채움 15 % ≈ 속 찬 것의 0.5 로 어림) + 서보 60 g + 공 통·마개
    body_L = to_t(parts["body"]); c_, s_ = math.cos(math.radians(TH)), math.sin(math.radians(TH))
    Minv = np.eye(4); Minv[:3, :3] = [[c_, 0, s_], [0, 1, 0], [-s_, 0, c_]]
    T0 = np.eye(4); T0[:3, 3] = [-XAX, 0, -HAX]; T1 = np.eye(4); T1[:3, 3] = [AXL[0], 0, AXL[1]]
    body_L.apply_transform(T1 @ Minv @ T0)
    sv_L = to_t(servo_W()); sv_L.apply_transform(T1 @ Minv @ T0)
    items = [(body_L, 0.5 * rho), (sv_L, 0.060 / sv_L.volume), (hopper_tube_L(), rho), (hopper_cap_L(), rho)]
    mt = sum(t.volume * r_ for t, r_ in items); ct = sum(t.volume * r_ * t.center_mass for t, r_ in items) / mt
    It = np.zeros((3, 3))
    for t, r_ in items:
        m_ = t.volume * r_; dvec = t.center_mass - ct
        It += t.moment_inertia / t.mass * m_ + m_ * (np.dot(dvec, dvec) * np.eye(3) - np.outer(dvec, dvec))
    mass = dict(sled=dict(mass=float(ms), com=cs.tolist(), inertia=np.diag(Is).tolist()),
                lever=dict(mass=float(ml), com=cl.tolist(), inertia=np.diag(Il).tolist()),
                sear=dict(mass=float(mr), com=cr.tolist(), inertia=np.diag(Ir).tolist()),
                static=dict(mass=float(mt), com=ct.tolist(), inertia=(It * 1e-6).tolist()),
                bumper_g=float(bump_tm.volume * rho * 1000), body_g=float(to_t(parts["body"]).volume * rho * 1000 * 0.5), body_solid_cm3=float(to_t(parts["body"]).volume / 1000))
    json.dump(mass, open(os.path.join(ROOT, "sim", "v3_mass.json"), "w"), indent=1)
    info["grams"] = dict(sled=round(ms * 1000, 2), lever=round(ml * 1000, 2), sear=round(mr * 1000, 2), bumper=round(mass["bumper_g"], 2), body_at_50pct=round(mass["body_g"], 1),
                         sear_pin=round(to_t(parts["sear_pin"]).volume * rho * 1000, 2))
    info["sled_com"] = np.round(cs, 2).tolist()
    json.dump(info, open(os.path.join(D, "build_info.json"), "w"), ensure_ascii=False, indent=1)
    print(json.dumps(info["grams"]), "sled com", info["sled_com"])
