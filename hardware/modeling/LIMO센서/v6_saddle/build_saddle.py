"""LIMO 센서 고정대 v6 "안장" — 깊이 카메라 받침대(알루미늄 U자)의 기존 나사에 거는 한 덩어리.

- 붙는 곳: 받침대 양쪽 나사 줄(나사 3 개씩)의 바깥면. 앞 나사 1 개씩(총 2 개)만 뺐다가 같은 나사로 다시 조인다.
  가운데 너트와 뒤 나사 머리는 건드리지 않고, 고정대 볼의 아치 창이 그 위로 내려앉는다(뒤 머리 윗면에 닿아 자리 잡음).
- 열화상(GY-MCU90640): 오른쪽 귀. 렌즈 통을 구멍에 뒤에서 밀어 넣으면 옆 걸쇠 2 개가 보드 뒷면을 잡는다.
- 레이더(HLK-LD2450): 왼쪽 귀. 위에서 통에 밀어 내리면 맨 위 걸쇠가 보드 끝을 덮는다. 15° 위로.
- 출력: 윗면(띠)을 판에 대고 뒤집어서. 서포트 없음.

좌표 = 받침대 좌표(원점: 양쪽 가운데 나사 축의 한가운데, x 앞, y 왼, z 위), mm. 치수·출처는 params.json.
사용: python build_saddle.py  →  stl/*.stl, print/print_sensor_saddle.stl
"""
import json
import math
import os

import manifold3d as m3
import numpy as np
import trimesh

D = os.path.dirname(os.path.abspath(__file__))
PJ = json.load(open(os.path.join(D, "params.json"), encoding="utf-8"))
g = lambda grp, k: PJ[grp][k]["v"] if isinstance(PJ[grp][k], dict) else PJ[grp][k]
OUT = os.path.join(D, "stl"); PRN = os.path.join(D, "print")
SEG = 64


# ---------------- 도우미 ----------------
def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def _cs(pts):
    if isinstance(pts, m3.CrossSection): return pts
    p = np.asarray(pts, float)
    a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
    return m3.CrossSection([p if a > 0 else p[::-1]])


def prism_z(pts, z0, z1):
    return _cs(pts).extrude(z1 - z0).translate([0, 0, z0])


def prism_y(pts, y0, y1):
    """(x, z) 단면을 y0 → y1 로."""
    return _cs(pts).extrude(y1 - y0).transform([[1, 0, 0, 0], [0, 0, -1, y1], [0, 1, 0, 0]])


def prism_x(pts, x0, x1):
    """(y, z) 단면을 x0 → x1 로."""
    return _cs(pts).extrude(x1 - x0).transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])


def circle(r, c=(0, 0)):
    return m3.CrossSection.circle(r, SEG).translate(list(c))


def rect(u0, u1, v0, v1):
    return m3.CrossSection.square([u1 - u0, v1 - v0]).translate([u0, v0])


def cyl_y(r, x, z, y0, y1):
    return prism_y(circle(r, (x, z)), y0, y1)


def cyl_x(r, y, z, x0, x1):
    return prism_x(circle(r, (y, z)), x0, x1)


def to_t(mf):
    me = mf.to_mesh()
    return trimesh.Trimesh(me.vert_properties[:, :3], me.tri_verts)


mirror_y = lambda m: m.mirror([0, 1, 0])


# ---------------- 치수 ----------------
W_OUT, PITCH = g("bracket", "W_OUT"), g("bracket", "PITCH")
HEAD_D, HEAD_H = g("bracket", "HEAD_D"), g("bracket", "HEAD_H")
NUT_AF, NUT_H = g("bracket", "NUT_AF"), g("bracket", "NUT_H")
NUT_R = NUT_AF / math.cos(math.radians(30)) / 2          # 모서리 반지름 3.175
T_ARM, T_FL = g("bracket", "T_ARM"), g("bracket", "T_FLANGE")
Z_PLATE_TOP, ARM_FRONT_X = g("bracket", "Z_PLATE_TOP"), g("bracket", "ARM_FRONT_X")
CAM_L, CAM_D, CAM_H = g("camera", "L"), g("camera", "D"), g("camera", "H")
CAM_BACK, CAM_ZC, CAM_YC = g("camera", "BACK_X"), g("camera", "ZC"), g("camera", "YC")
CAM_FRONT = CAM_BACK + CAM_D
S = PJ["saddle"]
YI = W_OUT / 2 + S["CL_Y"]                                # 볼 안쪽 면
YO = YI + S["CHEEK_T"]                                    # 볼 바깥 면(나사 머리 밑)
Z_TOP = S["Z_TOP"]; Z_DK = Z_TOP - S["DECK_T"]           # 띠 윗면(= 출력 판 면) / 밑면
CX0, CX1, CBOT = S["CHEEK_X0"], S["CHEEK_X1"], S["CHEEK_BOT"]
HOLE_R = S["HOLE_D"] / 2
HEAD_R = HEAD_D / 2 + S["HEAD_CL"]                        # 뒤 머리 자리
NUTC_R = NUT_R + S["NUT_CL"]                              # 가운데 너트 자리
EAR_Y0 = CAM_L / 2 + S["EAR_GAP"]                         # 귀 벽 안쪽 면(카메라 끝에서 3 mm)
EAR_Y1 = EAR_Y0 + S["WEB_T"]
WEB_Z0 = Z_TOP - S["WEB_H"]

# 열화상(오른쪽, 아래는 v = −y 로 만들고 뒤집음)
TH_W, TH_H, TH_T = g("thermal", "W"), g("thermal", "H"), g("thermal", "T")
CAN_D, CAN_L = g("thermal", "CAN_D"), g("thermal", "CAN_L")
TH_LENS_TOP, TH_PAD_TOP, TH_PAD_OFF = g("thermal", "LENS_FROM_TOP"), g("thermal", "PAD_FROM_TOP"), g("thermal", "PAD_ROW_OFF")
TH_XF = CAM_FRONT - CAN_L                                 # 보드 앞면(렌즈 끝이 카메라 앞면과 나란히)
TH_XB = TH_XF - TH_T                                      # 보드 뒷면
TH_ZTOP = Z_DK + 0.7                                      # 보드 윗변
TH_ZL = TH_ZTOP - TH_LENS_TOP                             # 렌즈 축 높이
FIN_T, HOOK, SLIT = S["TH_FIN_T"], S["TH_HOOK"], S["TH_SLIT"]
TH_V0 = EAR_Y1 + SLIT + FIN_T + S["TH_EDGE_CL"]           # 보드 안쪽 변
TH_VC = TH_V0 + TH_W / 2                                  # 보드 가운데 = 렌즈 축
TH_V1 = TH_V0 + TH_W
BORE_R = CAN_D / 2 + S["TH_BORE_CL"]
BLK_X1 = TH_XF + S["TH_BLOCK"]                            # 렌즈 집 앞면
BLK_HALF = 6.5
TH_FIN_Z0 = Z_TOP - 9.5

# 레이더(왼쪽)
RD_W, RD_L, RD_T = g("radar", "W"), g("radar", "L"), g("radar", "T")
TILT = g("radar", "TILT"); _c, _s = math.cos(math.radians(TILT)), math.sin(math.radians(TILT))
RD_B = np.array([_c, 0, _s])                              # 보드 앞면 법선(앞·위)
RD_C = np.array([-_s, 0, _c])                             # 보드 긴 축(위·뒤)
RD_YC = EAR_Y1 + S["RD_EDGE_CL"] + RD_W / 2
RD_ZT = Z_DK + 0.8                                        # 보드 위 끝 가운데 높이
_xb = CAM_FRONT + S["RD_FRONT_PAST_CAM"] - RD_T / 2 * _c  # 보드 아래 끝 가운데 x
RD_PT = np.array([_xb - RD_L * _s, RD_YC, RD_ZT])         # 보드 위 끝 가운데(두께 가운데)
RD_SF = RD_T / 2 + 0.05                                   # 보드 홈 앞 면(앞 턱 뒷면): 보드 앞면에서 0.05
RD_SB = RD_T / 2 + 2 * S["RD_SLOT_CL"] - 0.05              # 보드 홈 뒤 면(뒤 턱 앞면): 보드 뒷면에서 0.25
RD_BACK = S["RD_BACK"]                                    # 보드 뒤 빈 깊이(소켓 3.7·듀폰 5.6)
RD_WALL_O, RD_WALL_B, RD_FLOOR, RD_LIPT = 1.5, 1.0, 1.5, 1.0
RD_CF = RD_PT + RD_T / 2 * RD_B                           # 보드 위 끝 앞 모서리
LATCH_X0, LATCH_X1 = RD_CF[0] - 0.8, RD_CF[0] + 0.8       # 걸쇠(쉬는 자리)
LATCH_Z0 = RD_CF[2] + 0.30                               # 바닥(다리 놓기) 처짐 몫
LATCH_Y0, LATCH_Y1 = EAR_Y1 - 1.5, RD_YC + RD_W / 2 - 0.1 - 0.25
LATCH_TRAVEL = 1.3
RIM_X0 = LATCH_X1 + LATCH_TRAVEL; RIM_X1 = RIM_X0 + 1.6


def local_to_world(m):
    """레이더 국소(X = 보드 법선 b, Y = 폭, Z = 긴 축 c, 원점 = 보드 위 끝 가운데) → 받침대 좌표."""
    return m.rotate([0, -TILT, 0]).translate([float(RD_PT[0]), float(RD_PT[1]), float(RD_PT[2])])


# ---------------- 고정대 ----------------
def cheek_profile():
    """볼 단면 (x, z): 앞 나사 구멍 + 가운데 너트·뒤 머리가 지나가는 아치 창(아래로 열림)."""
    p = rect(CX0, CX1, CBOT, Z_DK + 0.5)
    p -= circle(HOLE_R, (PITCH, 0))                                        # 앞 나사
    win = circle(NUTC_R, (0, 0)) + rect(-NUTC_R, NUTC_R, CBOT - 1, 0)      # 너트
    win += circle(HEAD_R, (-PITCH, 0)) + rect(-PITCH - HEAD_R, -PITCH + HEAD_R, CBOT - 1, 0)   # 뒤 머리(윗면이 머리 위에 닿음)
    win += rect(-PITCH, 0, CBOT - 1, HEAD_R)                               # 둘 사이 뾰족한 살 없앰
    # 들머리 모따기
    win += _cs([(-PITCH - HEAD_R - 0.8, CBOT), (-PITCH - HEAD_R, CBOT + 0.8), (-PITCH - HEAD_R, CBOT - 1), (-PITCH - HEAD_R - 0.8, CBOT - 1)])
    win += _cs([(NUTC_R + 0.8, CBOT), (NUTC_R, CBOT + 0.8), (NUTC_R, CBOT - 1), (NUTC_R + 0.8, CBOT - 1)])
    return p - win


def build_core():
    """띠 + 볼 2 + 바깥 살 + 선 홈."""
    core = box(CX0, CX1, -(YO + 2.5), YO + 2.5, Z_DK, Z_TOP)
    cp = cheek_profile()
    ch = prism_y(cp, YI, YO)
    ch -= prism_x([(YI - 0.01, CBOT - 0.01), (YI + 0.8, CBOT - 0.01), (YI - 0.01, CBOT + 0.8)], CX0 - 1, CX1 + 1)   # 안쪽 아래 들머리
    gus = prism_x([(YO - 0.5, Z_DK + 0.5), (YO + 2.5, Z_DK + 0.5), (YO + 2.5, Z_DK), (YO, Z_DK - 2.5), (YO - 0.5, Z_DK - 2.5)], CX0, CX1)       # 볼-띠 바깥 45° 살
    core += ch + gus + mirror_y(ch + gus)
    for sy in (-1, 1):                                                     # 전선 끼우는 열쇠 구멍 홈(뒤 변)
        y = sy * 24.0
        core -= prism_z(circle(2.75, (CX0 + 4.2, y)) + rect(CX0 - 1, CX0 + 4.2, y - 1.1, y + 1.1), Z_DK - 1, Z_TOP + 1)
    return core


def jog_web(x_end):
    """볼 앞 끝 → 카메라 끝 바깥(귀 벽)으로 꺾여 나가는 벽 (+y 쪽)."""
    pts = [(CX1 - 1.0, YI + 0.5), (19.5, EAR_Y0), (x_end, EAR_Y0), (x_end, EAR_Y1), (18.2, EAR_Y1), (8.5, YO - 0.5)]
    return prism_z(pts, WEB_Z0, Z_TOP)


def teardrop(r, c):
    """눕힌 구멍 단면 (y, z): 출력 때 천장이 되는 쪽(−z)이 45° 뾰족."""
    k = r / math.sqrt(2)
    return circle(r, c) + _cs([(c[0] - k, c[1] - k), (c[0], c[1] - r * math.sqrt(2)), (c[0] + k, c[1] - k)])


def thermal_ear():
    """열화상 귀(+v 로 만든 뒤 뒤집어 −y 로). 렌즈 집 + 옆 걸쇠 2 + 윗변 멈춤."""
    v0b, v1b = TH_VC - BLK_HALF, TH_VC + BLK_HALF
    fin_i = (TH_V0 - S["TH_EDGE_CL"] - FIN_T, TH_V0 - S["TH_EDGE_CL"])
    fin_o = (TH_V1 + S["TH_EDGE_CL"], TH_V1 + S["TH_EDGE_CL"] + FIN_T)
    zb = TH_ZL - BORE_R - 1.9                                   # 렌즈 집 옆 밑면(핀 줄 납땜보다 위)
    zs = TH_ZL - BORE_R * math.sqrt(2) - 1.7                    # 가운데 등뼈 밑면(눈물방울 꼭지 아래)
    e = jog_web(BLK_X1)
    e += box(BLK_X1 - 1.5, BLK_X1, EAR_Y0, fin_o[1], TH_FIN_Z0, Z_TOP)       # 앞 판(걸쇠 뿌리)
    e += box(TH_XF, BLK_X1, v0b, v1b, zb, Z_TOP)                             # 렌즈 집
    e += box(TH_XF, BLK_X1, TH_VC - 3.5, TH_VC + 3.5, zs, zb + 0.5)         # 등뼈(핀 줄 사이)
    e += box(TH_XB - 1.05, TH_XF + 0.5, v0b, v1b, TH_ZTOP + 0.2, Z_TOP)     # 윗변 멈춤
    # 걸쇠: 앞 판에서 뒤로 뻗은 얇은 벽, 끝의 턱이 보드 뒷면을 잡음(잡는 면 10° 쐐기, 들머리 30°)
    xt = TH_XB - 2.05
    hk = S["TH_EDGE_CL"] + HOOK
    for (a, b), sgn in ((fin_i, 1), (fin_o, -1)):
        face = b if sgn > 0 else a
        e += box(xt, BLK_X1 - 1.0, a, b, TH_FIN_Z0, Z_TOP)
        pts = [(TH_XB + 0.05, face - sgn * 0.4), (TH_XB + 0.05, face), (TH_XB - 0.10, face + sgn * hk), (TH_XB - 0.60, face + sgn * hk), (xt + 0.3, face), (xt + 0.3, face - sgn * 0.4)]
        e += prism_z(pts, TH_FIN_Z0, Z_TOP)
    # 렌즈 구멍(눈물방울) + 뒤쪽 밑동 자리(깊이 1)
    e -= prism_x(teardrop(BORE_R, (TH_VC, TH_ZL)), TH_XF - 1, BLK_X1 + 1)
    e -= prism_x(teardrop(BORE_R + 1.0, (TH_VC, TH_ZL)), TH_XF - 1, TH_XF + 1.0)
    return mirror_y(e)


def radar_ear():
    """레이더 귀(+y). 15° 누운 통: 보드 홈(앞 턱·뒤 턱) + 뒤 빈칸 + 바닥 + 맨 위 걸쇠."""
    hw = RD_W / 2 + S["RD_EDGE_CL"]                              # 안 반폭 7.75
    ai, ao = -(hw + S["WEB_T"]), hw + RD_WALL_O                  # 바깥 폭(안쪽 벽 = 귀 벽)
    b0, b1 = -(RD_SB + RD_BACK + RD_WALL_B), RD_SF + RD_LIPT
    c_bot = -(RD_L + 0.2)
    lip = S["RD_LIP"]
    t = m3.Manifold.cube([b1 - b0, ao - ai, RD_L + 0.2 + RD_FLOOR + 12]).translate([b0, ai, c_bot - RD_FLOOR])
    t -= box(-(RD_SB + RD_BACK), RD_SF, -hw, hw, c_bot, 20)                                  # 안(보드 홈 + 뒤 빈칸)
    t -= box(RD_SF - 0.01, b1 + 1, -(hw - lip), hw - lip, c_bot + 2.5, 20)                   # 앞 창(아래 2.5 는 가로 턱)
    t -= box(RD_SF - 0.01, b1 + 1, -hw - 0.01, hw + 0.01, -0.6, 20)                          # 앞 턱은 걸쇠 아래에서 끝
    for sy in (-1, 1):                                                                       # 뒤 턱(보드 뒷면 가장자리 0.8)
        a0, a1 = sorted((sy * (hw - lip), sy * (hw + 0.3)))
        rib = box(-(RD_SB + 1.0), -RD_SB, a0, a1, c_bot - 0.3, -1.5)
        rib += prism_y([(-RD_SB - 0.3, -3.6), (-RD_SB, -4.0), (-RD_SB + 0.2, -6.0), (-RD_SB, -8.0), (-RD_SB - 0.3, -8.4)], a0, a1)       # 위쪽 누름 돌기(보드 뒷면까지 0.05)
        rib += prism_y([(-RD_SB - 0.3, c_bot + 5.6), (-RD_SB, c_bot + 5.2), (-RD_SB + 0.23, c_bot), (-RD_SB + 0.23, c_bot - 0.3), (-RD_SB - 0.3, c_bot - 0.3)], a0, a1)   # 아래 쐐기 자리(0.02)
        rib -= prism_y([(-RD_SB - 1.5, -1.0), (-RD_SB + 0.5, -1.0), (-RD_SB - 1.5, -3.0)], a0 - 0.5, a1 + 0.5)                        # 들머리
        t += rib
    w = local_to_world(t)
    # 귀 벽은 통 앞면(레이더 앞 턱 면)보다 앞으로 나가지 않게 자름(걸쇠 층만 앞 테까지) — 레이더 ±60° 안에 벽이 서지 않게
    ahead = local_to_world(box(b1, 80, -40, 40, -90, 40)) - box(-200, 200, -200, 200, LATCH_Z0, 200)
    w += jog_web(RIM_X1) - ahead
    # 맨 위 걸쇠 층
    y_in, y_out = float(RD_PT[1]) - hw, float(RD_PT[1]) + hw
    w -= box(LATCH_X0 - 1.0, RIM_X0, LATCH_Y0, y_out + 0.01, LATCH_Z0 - 0.5, Z_TOP + 5)      # 걸쇠 둘레 빈칸
    w += box(RIM_X0, RIM_X1, EAR_Y0, y_out + RD_WALL_O, LATCH_Z0, Z_TOP)                     # 앞 테(걸쇠 멈춤)
    w += box(LATCH_X0 - 1.0, RIM_X1, y_out, y_out + RD_WALL_O, LATCH_Z0, Z_TOP)              # 바깥 벽 뿔
    beam = box(LATCH_X0, LATCH_X1, LATCH_Y0 - 0.5, LATCH_Y1, LATCH_Z0, Z_TOP)
    beam -= prism_y([(LATCH_X0 - 0.01, Z_TOP + 0.01), (LATCH_X0 + 1.0, Z_TOP + 0.01), (LATCH_X0 - 0.01, Z_TOP - 1.0)], LATCH_Y0 + 1.0, LATCH_Y1 + 1)   # 들머리 45°
    w += beam
    return w


def build_saddle():
    s = build_core() + thermal_ear() + radar_ear()
    s -= box(-200, 200, -200, 200, Z_TOP, Z_TOP + 100)          # 판 면 위로 나간 것 자름
    return s


def print_pose(m):
    """출력 자세: 윗면(z = Z_TOP)이 판."""
    return m.rotate([180, 0, 0]).translate([0, 0, Z_TOP])


# ---------------- 짝 모형(실물 치수) ----------------
def hexprism_y(af, x, z, y0, y1):
    r = af / math.cos(math.radians(30)) / 2
    return prism_y([(x + r * math.cos(math.radians(a)), z + r * math.sin(math.radians(a))) for a in range(0, 360, 60)], y0, y1)


def dummy_bracket():
    """받침대(사진 비례 추정): 바깥판(팔) + 안쪽판 + 카메라 뒤판 + 세움대 상자. 양쪽."""
    ya0, ya1 = W_OUT / 2 - T_ARM, W_OUT / 2
    yf0 = ya0 - T_FL
    arm = box(-58, ARM_FRONT_X - 6, ya0, ya1, -Z_PLATE_TOP, Z_PLATE_TOP) + cyl_y(6.0, ARM_FRONT_X - 6, 0, ya0, ya1)
    fl = box(-PITCH - 3.5, CAM_BACK, yf0, ya0, -Z_PLATE_TOP, Z_PLATE_TOP)
    side = arm + fl
    b = side + mirror_y(side)
    b += box(CAM_BACK - T_FL, CAM_BACK, -ya0, ya0, -10, 10)                       # 카메라 뒤판
    riser = box(-58, -11, -ya0, ya0, -41.5, -Z_PLATE_TOP) - box(-56, -13, -ya0 + 2, ya0 - 2, -45, -Z_PLATE_TOP - 2)
    riser -= box(-48, -22, -8, 8, -Z_PLATE_TOP - 3, 0)                            # 선 구멍
    return b + riser


def dummy_fasteners(front_in=True):
    """양쪽 나사: 앞 나사(머리가 볼 바깥 면 위), 가운데 너트, 뒤 나사 머리(바깥판 면에 그대로)."""
    one = m3.Manifold()
    if front_in:
        one += cyl_y(HEAD_D / 2, PITCH, 0, YO, YO + HEAD_H) + cyl_y(1.5, PITCH, 0, W_OUT / 2 - T_ARM - T_FL - 0.6, YO)
    one += hexprism_y(NUT_AF, 0, 0, W_OUT / 2, W_OUT / 2 + 4.0) + cyl_y(1.5, 0, 0, W_OUT / 2, W_OUT / 2 + NUT_H)
    one += cyl_y(HEAD_D / 2, -PITCH, 0, W_OUT / 2, W_OUT / 2 + HEAD_H)
    return one + mirror_y(one)


def dummy_camera():
    r = 4.0
    cs = rect(-CAM_H / 2 + r, CAM_H / 2 - r, -CAM_H / 2 + r, CAM_H / 2 - r).offset(r, m3.JoinType.Round, 2.0, SEG)   # (x, z) 둥근 네모
    cam = cs.extrude(CAM_L).transform([[1, 0, 0, 0], [0, 0, -1, CAM_L / 2], [0, 1, 0, 0]])
    return cam.translate([CAM_BACK + CAM_D / 2, CAM_YC, -CAM_ZC])


def dummy_thermal(plugs=True):
    """GY-MCU90640(+v 로 만든 뒤 뒤집음): 보드 + 렌즈 통 + 뒷면 납땜 + 양쪽 핀 줄(헤더·납땜·듀폰)."""
    zb = TH_ZTOP - TH_H
    t = box(TH_XB, TH_XF, TH_V0, TH_V1, zb, TH_ZTOP)
    t += cyl_x(CAN_D / 2, TH_VC, TH_ZL, TH_XF, TH_XF + CAN_L)
    t += cyl_x(3.3, TH_VC, TH_ZL, TH_XB - 1.5, TH_XB)                              # TO-39 다리 납땜
    z1 = TH_ZTOP - TH_PAD_TOP + 1.27; z0 = z1 - 4 * 2.54
    for sy in (-1, 1):
        v = TH_VC + sy * TH_PAD_OFF
        t += box(TH_XB - 2.54, TH_XB, v - 1.27, v + 1.27, z0, z1)                  # 헤더 플라스틱(뒷면)
        t += box(TH_XF, TH_XF + 1.5, v - 1.0, v + 1.0, z0 + 0.3, z1 - 0.3)         # 앞면 납땜 돌기
        if plugs:
            t += box(TH_XB - 2.54 - 14.0, TH_XB - 2.54, v - 1.3, v + 1.3, z0, z1)  # 듀폰 하우징 14
            t += box(TH_XB - 2.54 - 14.0 - 8.0, TH_XB - 2.54 - 14.0, v - 0.8, v + 0.8, z0 + 0.4, z1 - 0.4)   # 선 굽힘 8
    return mirror_y(t)


def dummy_radar(plugs=True):
    """HLK-LD2450(국소 → 받침대 좌표): 보드 + 뒷면 부품 + 아래 끝 소켓 + 위 끝 2×4 핀 + 듀폰 묶음."""
    sw, sl, sh = g("radar", "SOCKET"); hw_, hl, hh = g("radar", "HEADER"); pw, ph, pl = g("radar", "PLUG_ENV")
    t = box(-RD_T / 2, RD_T / 2, -RD_W / 2, RD_W / 2, -RD_L, 0)
    t += box(-RD_T / 2 - 1.6, -RD_T / 2, -RD_W / 2 + 1.2, RD_W / 2 - 1.2, -RD_L + 7, -7)        # 뒷면 부품 1.6
    t += box(-RD_T / 2 - sh, -RD_T / 2, -sw / 2, sw / 2, -RD_L + 0.3, -RD_L + 0.3 + sl)          # 소켓
    t += box(-RD_T / 2 - hh, -RD_T / 2, -hw_ / 2, hw_ / 2, -6.0, -2.0)                           # 핀 자리(끝에서 3·5)
    if plugs:
        t += box(-RD_T / 2 - ph, -RD_T / 2 - 0.3, -pw / 2, pw / 2, -5.0, pl)                     # 듀폰 묶음
        t += box(-RD_T / 2 - ph - 6, -RD_T / 2 - 0.3, -pw / 2 + 1, pw / 2 - 1, pl, pl + 6)       # 선 굽힘
    return local_to_world(t)


def main():
    os.makedirs(OUT, exist_ok=True); os.makedirs(PRN, exist_ok=True)
    s = build_saddle()
    parts = {"asm_saddle": s, "dum_bracket": dummy_bracket(), "dum_fasteners": dummy_fasteners(), "dum_camera": dummy_camera(),
             "dum_thermal": dummy_thermal(), "dum_radar": dummy_radar()}
    for n, m in parts.items():
        to_t(m).export(os.path.join(OUT, n + ".stl"))
    p = to_t(print_pose(s))
    for d in (OUT, PRN):
        p.export(os.path.join(d, "print_sensor_saddle.stl"))
    comp = len(s.decompose())
    print(f"saddle: 부피 {s.volume() / 1000:.2f} cm³ ({s.volume() / 1000 * 1.24:.1f} g 속 찬 기준), 덩어리 {comp}, 크기 {np.round(p.extents, 1).tolist()}")
    print(f"볼 안쪽 간격 {2 * YI:.1f}, 보드 자리: 열화상 렌즈 축 (x {TH_XF:.2f}→{CAM_FRONT:.2f}, y {-TH_VC:.2f}, z {TH_ZL:.2f}), 레이더 위 끝 {np.round(RD_PT, 2).tolist()}")


if __name__ == "__main__":
    main()
