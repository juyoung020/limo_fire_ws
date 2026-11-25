"""지금 실물 발사기(actual_launcher = v4 몸통·레버·걸쇠 + 굵은 플런저) vs V2 — 같은 MuJoCo 조건 몬테카를로.

바탕: limo_fire_ws hardware/modeling/탁구공발사대/sim_full.py(v4 전체 동작 시뮬)를 고쳐 씀.
  레버(DS3218 서보 모델)·걸쇠·플런저+핀(총신 틈 안 옆·위아래·기울기 자유)·공이 모두 강체 + 접촉.
  한 발 = 장전(레버 66°) → 1.0 s 버팀 → 150°/s 로 쉼 복귀(걸쇠에 걸림) → 0.3 s → 발사(-18°) — 펌웨어 config.h 와 같은 시간표.
바뀐 것(두 판 공통): 각도 서보 대신 고정 받침 — 발사대는 피치·요 두 축 비틀림 용수철(받침 강성, 잠정 값)로 차체에 붙음.
V2 선택지(VARIANTS): cone(원뿔 자리 앞면) · fork(양쪽 걸쇠 + 핀 롤러) · equal(고무줄 등장력 흔들 막대) · bumper(고무 완충 멈춤)
                     · plunger 질량(V2 출력 플런저 메시 부피).
탄도: 총구를 지난 공의 위치·속도·회전(세계 좌표)을 받아 항력 + 마그누스(Conti 외 2026 계수)로 과녁 면까지 적분.
사용: python sim_mc.py run <variant> <n> <seed> <out.jsonl> [hopper]   ·   python sim_mc.py one <variant>"""
import os, sys, json, math
import numpy as np, mujoco
from types import SimpleNamespace as NS

D = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(D, "params.json"), encoding="utf-8")); B = NS(**P)
MP = json.load(open(os.path.join(D, "mass_props.json"), encoding="utf-8"))
mm = 0.001
ROOF_Z = 0.1405
R_BALL0 = 0.020
K_LOOP, PRE = 78.0, 0.0103            # v4 설계 고무줄(한 고리 N/m, 쉴 때 늘림 m) — 실측 아님(설계_v4.md 한계)
HOOK_X = 12.0
KGCM = 0.0980665
# DS3218: 5 V 19 kg·cm 0.16 s/60°, 6.8 V 21.5 kg·cm 0.14 s/60°(판매처 표, 공식 데이터시트 없음) → 6.0 V 선형 보간 20.1 kg·cm, 0.15 s/60°.
# v4 시뮬은 18 kg·cm 를 썼다. 여기서는 보수적으로 18 kg·cm 를 그대로 둔다(안전 쪽).
SERVO = dict(tau=18 * KGCM, w0=math.radians(60) / 0.16, J=2e-3)
FLUID = 'fluidshape="ellipsoid" fluidcoef="0.225 0.25 1.5 1.0 0.1"'
CT = dict(ball='contype="1" conaffinity="7"', wall='contype="2" conaffinity="8"', face='contype="4" conaffinity="0"',
          bore='contype="8" conaffinity="0"', pin='contype="16" conaffinity="0"', slot='contype="32" conaffinity="16"',
          arm='contype="64" conaffinity="16"', sear='contype="128" conaffinity="784"', stop='contype="256" conaffinity="0"',
          finger='contype="512" conaffinity="0"')
K_SEAR, SEAR_FREE = 78.0, 0.0317
PIVOT_H = 0.210                      # 바닥 → 회전축(지금 받침 축 = V2 고정 받침의 기준점) 실측 2026-11-20

# 판별 차이. plunger_mass: 출력 메시 부피 x 1.24 g/cm³(v4 mass_props 와 같은 어림: 채움 100 % 근사) + 핀
VARIANTS = {
    "cur": dict(cone=False, fork=False, equal=False, bumper=False, plunger_g=12.2 * 1.24, pin_g=2.32 * 1.24, cock=66.0),
    # 아래는 원인 나누기용(한 가지씩 켬)
    "cur_cone": dict(cone=True, fork=False, equal=False, bumper=False, plunger_g=12.2 * 1.24, pin_g=2.32 * 1.24, cock=66.0),
    "cur_fork": dict(cone=False, fork=True, equal=False, bumper=False, plunger_g=12.2 * 1.24, pin_g=2.32 * 1.24, cock=68.0),
    "cur_equal": dict(cone=False, fork=False, equal=True, bumper=False, plunger_g=12.2 * 1.24, pin_g=2.32 * 1.24, cock=66.0),
    "cur_bumper": dict(cone=False, fork=False, equal=False, bumper=True, plunger_g=12.2 * 1.24, pin_g=2.32 * 1.24, cock=66.0),
    "v2_first": dict(cone=True, fork=True, sear_roll=True, equal=True, bumper=True, plunger_g=None, pin_g=None, cock=68.0),   # 첫 안(원뿔·롤러·흔들막대) — 나빠서 버림
    # V2 확정: 양쪽 걸쇠(핀 직접, 롤러 없음) + 레버 롤러 + 고무 완충 + 평평한 앞면(원본 모양, 벽 보강) + 고정 받침
    "v2_noroller": dict(cone=False, fork=True, sear_roll=False, lever_roll=True, equal=False, bumper=True, plunger_g=None, pin_g=None, cock=62.0),  # 걸쇠 롤러 없는 포크 — 흩어짐이 커져 버림
    # V2 확정: 양쪽 걸쇠 + 핀 롤러(걸쇠 층 Ø9 양쪽, 레버 층 Ø10) + 고무 완충 + 원본 모양 플런저(벽 보강) + 고정 받침.
    #   걸림면은 원본 자리(-70.5) 그대로 → 롤러(r 4.5) 가운데가 -75 에 걸림(당김 +1.5 mm). 걸쇠 팔 윗면을 1.5 mm 내림(롤러 밑 -4.5 와 1 mm 틈)
    "v2": dict(cone=False, fork=True, sear_roll=True, keep_face=True, arm_drop=1.5, lever_roll=True, equal=False, bumper=True, plunger_g=None, pin_g=None, cock=62.0),
    # V2-B: 걸쇠는 원본(한쪽) 그대로 + 레버 롤러 + 고무 완충 + 플런저 보강 + 고정 받침 (양쪽 걸쇠가 위아래 흩어짐을 키워서 비교용)
    "v2b": dict(cone=False, fork=False, sear_roll=False, lever_roll=True, equal=False, bumper=True, plunger_g=None, pin_g=None, cock=62.0),
    # V2.1(2026-11-24 2 차): 양쪽 걸쇠 + 롤러 Ø10.5(벽 2 mm, 걸쇠·레버 층) + 걸쇠 팔 2.5 mm 내림 + 플런저 벽 2 mm(무거움) + 받침 조임 볼트, 고무판 없음
    "v21": dict(cone=False, fork=True, sear_roll=True, keep_face=True, arm_drop=2.5, roll_r=5.25, lever_roll=True, lever_roll_r=5.25,
                equal=False, bumper=False, plunger_g=None, pin_g=None, cock=62.0),     # 고무판 없음(PLA 맞닿음)
    "v2_equal": dict(cone=False, fork=True, sear_roll=True, keep_face=True, arm_drop=1.5, lever_roll=True, equal=True, bumper=True, plunger_g=None, pin_g=None, cock=62.0),
}
for _v in VARIANTS.values():
    _v.setdefault("sear_roll", _v["fork"]); _v.setdefault("lever_roll", _v["fork"])
V2_MASS = os.path.join(D, "v2_mass.json")
V21_MASS = os.path.join(D, "v21_mass.json")     # Blender 빌드가 쓰는 V2 플런저·핀 부피(cm³)

MOUNT_K = 40.0       # 받침 비틀림 강성 N·m/rad (피치·요), 잠정: PLA 받침 + 지붕 나사 어림. 두 판 같은 값
MOUNT_ZETA = 0.05

def f3(v): return " ".join(f"{x:.6f}" for x in v)

def ring(r_in, x0, x1, n=48, skip=None, t=0.004, ax="x", c=(0, 0, 0)):
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        if skip and skip(a): continue
        rc = r_in + t / 2; hw = (r_in + t) * math.pi / n * 1.05; L = (x1 - x0) / 2
        if ax == "x":
            pos = (c[0] + (x0 + x1) / 2, c[1] + rc * math.cos(a), c[2] + rc * math.sin(a)); q = (math.cos(a / 2), math.sin(a / 2), 0, 0); size = (L, t / 2, hw)
        else:
            pos = (c[0] + rc * math.cos(a), c[1] + rc * math.sin(a), c[2] + (x0 + x1) / 2); q = (math.cos(a / 2), 0, 0, math.sin(a / 2)); size = (t / 2, hw, L)
        out.append(f'<geom type="box" pos="{f3(pos)}" quat="{f3(q)}" size="{f3(size)}" class="wall"/>')
    return "\n".join(out)

def launcher_pose(theta):
    ax, az = B.AX; th = math.radians(theta)
    x = B.X_AX + (-ax) * math.cos(th) - (-az) * math.sin(th)
    z = B.H_AX + (-ax) * math.sin(th) + (-az) * math.cos(th)
    return np.array([x * mm, 0.0, ROOF_Z + z * mm])

def inertial_raw(com, mass, I):
    I = np.asarray(I)
    return (f'<inertial pos="{f3(com)}" mass="{mass:.6f}" '
            f'fullinertia="{I[0,0]:.4e} {I[1,1]:.4e} {I[2,2]:.4e} {I[0,1]:.4e} {I[0,2]:.4e} {I[1,2]:.4e}"/>')

def inertial(key, origin=(0, 0, 0)):
    p = MP[key]; c = np.array(p["com"]) - np.array(origin) * mm
    return inertial_raw(c, p["mass"], p["inertia"])

def cone_xml(PR, depth=8.0, half=60.0, n=24):
    """앞면 원뿔 자리(꼭지 -depth, 반각 half°) — 얇은 판 n 장. 공(R 20)은 반지름 ~10 의 고리에 닿아 가운데로 모인다."""
    out = []; a = math.radians(half); r_out = depth * math.tan(a)
    L = r_out / math.sin(a); t = 0.0015
    for i in range(n):
        ph = 2 * math.pi * i / n
        rm = r_out / 2; xm = -depth + rm / math.tan(a)
        # 판 가운데를 면 위에 두고 두께만큼 플런저 쪽(-법선)으로
        nrm = np.array([math.sin(a), -math.cos(a) * math.cos(ph), -math.cos(a) * math.sin(ph)])  # 면 법선(공 쪽 = +x, 축 쪽)
        c = np.array([xm, rm * math.cos(ph), rm * math.sin(ph)]) - nrm * t / 2
        # 판 좌표: 길이 방향 = 면 모선 방향, 폭 = 둘레 방향
        u = np.array([math.cos(a), math.sin(a) * math.cos(ph), math.sin(a) * math.sin(ph)])
        w = np.cross(nrm, u)
        M = np.c_[u, w, nrm]; q = np.zeros(4); mujoco.mju_mat2Quat(q, M.flatten())
        hw = rm * math.pi / n * 1.25
        out.append(f'<geom type="box" pos="{f3(c * mm)}" quat="{f3(q)}" size="{L / 2 * mm:.6f} {hw * mm:.6f} {t / 2:.6f}" {CT["face"]}/>')
    # 테두리(원뿔 바깥 ~ 플런저 바깥): 얇은 고리
    for i in range(n):
        ph = 2 * math.pi * i / n; rm = (r_out + PR / mm) / 2
        c = np.array([-0.75, rm * math.cos(ph), rm * math.sin(ph)]) * mm
        q = (math.cos(ph / 2), math.sin(ph / 2), 0, 0)
        out.append(f'<geom type="box" pos="{f3(c)}" quat="{f3(q)}" size="0.00075 {(PR / mm - r_out) / 2 * mm:.6f} {rm * math.pi / n * 1.2 * mm:.6f}" {CT["face"]}/>')
    return "\n".join(out), -depth

def build_xml(V, theta, n_balls, ball_r, ball_m, mu, mu_roll):
    BR = B.BORE_R * mm
    sx0, sx1 = B.SLOT_X0, B.SLOT_X1
    hx0, hx1 = B.HOP_X
    xs = sorted({B.X_REAR, sx0, hx0, sx1, hx1, B.X_MUZ})
    walls = []
    for a, b in zip(xs[:-1], xs[1:]):
        mid = (a + b) / 2
        in_hop = hx0 <= mid <= hx1; in_slot = sx0 <= mid <= sx1
        def skip(t, in_hop=in_hop, in_slot=in_slot):
            return (in_hop and math.sin(t) > 0.01) or (in_slot and abs(math.sin(t)) < (B.SLOT_W / 2 + 0.4) / B.BORE_R)
        walls.append(ring(BR, a * mm, b * mm, skip=skip))
    walls.append(ring(BR, BR + 0.0005, B.HOP_TOP * mm, ax="z", c=(B.HOP_CX * mm, 0, 0)))
    walls.append(f'<geom type="cylinder" pos="{B.HOP_CX * mm:.5f} 0 {(B.HOP_TOP + 1) * mm:.5f}" size="{(B.BORE_R + 3) * mm:.5f} 0.001" class="wall"/>')
    yi, yo = B.BORE_R, B.BORE_R + 2.4; hw = B.SLOT_W / 2
    slot = []
    ym = (yi + yo) / 2; ht = (yo - yi) / 2 * math.sqrt(2)
    stop_ref = 'solref="-1.7e7 -2500"' if V["bumper"] else 'solref="0.0005 1"'   # 고무 완충(3e5 N/m ≈ 고무 A70 판 2 mm·양쪽 60 mm², 감쇠비 0.3) vs PLA 맞닿음
    for s in (-1, 1):
        yc = s * ym * mm; yh = (yo - yi) / 2 * mm
        for zc in (hw + 1.5, -hw - 1.5):
            slot.append(f'<geom name="slotwall{s}{int(zc>0)}" type="box" pos="{(sx0 + sx1) / 2 * mm:.5f} {yc:.5f} {zc * mm:.5f}" size="{(sx1 - sx0) / 2 * mm:.5f} {yh:.5f} 0.0015" {CT["slot"]}/>')
        n = np.array([1, s, 0]) / math.sqrt(2); fp = np.array([B.LUG_C - ym, s * ym, 0.0]); c = (fp + n * 6.0) * mm
        slot.append(f'<geom name="stopF{s}" type="box" pos="{f3(c)}" euler="0 0 {45 * s}" size="0.006 {ht * mm:.5f} {(hw + 1) * mm:.5f}" {stop_ref} {CT["slot"]}/>')
    lug_xml = ""
    for s_ in (-1, 1):
        n = np.array([1, s_, 0]) / math.sqrt(2); fp = np.array([B.LUG_C - ym, s_ * ym, 0.0]); c = (fp - n * 5.0) * mm
        lug_xml += (f'<geom name="lug{s_}" type="box" pos="{f3(c)}" euler="0 0 {45 * s_}" size="0.005 {ht * mm:.5f} {B.LUG_H * mm:.5f}" {stop_ref} {CT["pin"]}/>')
    p = launcher_pose(theta)
    L = B.PLUNGER_L * mm; PR = B.PLUNGER_R * mm; rl, rh = B.RAMP[0] * mm, B.RAMP[1] * mm
    pr = B.PIN_REST * mm; pin_r = B.PIN_R * mm
    balls = "".join(f'<body name="ball{i}" pos="0 0 {2 + i * 0.1}"><freejoint/><inertial pos="0 0 0" mass="{ball_m}" '
                    f'diaginertia="{2/3*ball_m*ball_r**2:.3e} {2/3*ball_m*ball_r**2:.3e} {2/3*ball_m*ball_r**2:.3e}"/>'
                    f'<geom type="sphere" size="{ball_r}" {CT["ball"]} {FLUID}/></body>' for i in range(n_balls))
    LP = (B.LEVER_PIV[0] * mm, 0, B.LEVER_PIV[1] * mm); ly0, ly1 = B.LEVER_Y[0] * mm, B.LEVER_Y[1] * mm
    ra = math.radians(B.LEVER_REST_DEG); dvec = np.array([math.cos(ra), 0, math.sin(ra)]); nvec = np.array([-math.sin(ra), 0, math.cos(ra)])
    lev_c = (dvec * B.LEVER_LEN / 2 + nvec * B.LEVER_W / 2) * mm + np.array([0, (ly0 + ly1) / 2, 0])
    lev_t = (dvec * B.LEVER_LEN + nvec * B.LEVER_W / 2) * mm
    SP = np.array([B.SEAR_PIV[0], 0.0, B.SEAR_PIV[1]])
    rel = lambda x, z: f3(((x - SP[0]) * mm, 0, (z - SP[2]) * mm))
    ty0, ty1 = B.SEAR_Y; yc_t = (ty0 + ty1) / 2 * mm; yh_t = (ty1 - ty0) / 2 * mm
    fy0, fy1 = B.SEAR_YF; yc_f = (fy0 + fy1) / 2 * mm; yh_f = (fy1 - fy0) / 2 * mm
    top = B.SEAR_TOP; a0, a1 = B.SEAR_ARM_Z
    roll_r = V.get("roll_r", 4.5) if V["sear_roll"] else B.PIN_R             # 걸쇠 층 롤러(Ø9) — 핀이 같은 자리(-73.5)에 걸리게 걸림면을 1.5 앞으로
    fx = B.SEAR_FACE_X if V.get("keep_face") else B.SEAR_FACE_X + (roll_r - B.PIN_R)
    a0, a1 = a0 - V.get("arm_drop", 0.0), a1 - V.get("arm_drop", 0.0)
    def gbox(cx, cz, hx, hz, yc, yh, ang=0.0, name="", extra=""):
        nm = f'name="{name}" ' if name else ""
        return f'<geom {nm}type="box" pos="{(cx - SP[0]) * mm:.6f} {yc:.6f} {(cz - SP[2]) * mm:.6f}" euler="0 {ang:.3f} 0" size="{hx * mm:.6f} {yh:.6f} {hz * mm:.6f}" {extra} {CT["sear"]}/>'
    ux, uz = B.LEVER_PIV[0] - SP[0], B.LEVER_PIV[1] - SP[2]; Lu = math.hypot(ux, uz); ux, uz = ux / Lu, uz / Lu
    tl, tw = B.SEAR_TAIL
    sides = (1, -1) if V["fork"] else (1,)
    sear_geoms = []
    for s in sides:
        sfx = "" if s == 1 else "N"
        sear_geoms += [gbox(fx + 1.0, (a1 + top) / 2, 1.0, (top - a1) / 2, s * yc_t, yh_t, name="tooth" + sfx),
                       gbox(fx + 5.0 - 0.53, -1.0 - 0.53, 3 * math.sqrt(2), 0.75, s * yc_t, yh_t, ang=45.0, name="ramp" + sfx),
                       gbox((SP[0] - 1.0 + fx + 8.0) / 2, (a0 + a1) / 2, (fx + 8.0 - SP[0] + 1.0) / 2, (a1 - a0) / 2, s * yc_t, yh_t, name="searArm" + sfx),
                       gbox((B.SEAR_NOSE[0] + B.SEAR_NOSE[1]) / 2, B.SEAR_NOSE[2] + 1.0, (B.SEAR_NOSE[1] - B.SEAR_NOSE[0]) / 2, 1.0, s * yc_f, yh_f, name="nose" + sfx)]
    sear_geoms.append(gbox(SP[0] + ux * tl / 2, SP[2] + uz * tl / 2, tl / 2, tw / 2, yc_f, yh_f, ang=-math.degrees(math.atan2(uz, ux)), name="tail"))
    stop_xml = ""
    for s in sides:
        sfx = "" if s == 1 else "N"
        stop_xml += (f'<geom name="searStop{sfx}" type="box" pos="{(B.SEAR_STOP_X[0] + B.SEAR_STOP_X[1]) / 2 * mm:.6f} {s * (ty0 + 0.2 + ty1 + 3) / 2 * mm:.6f} {(B.SEAR_NOSE[2] - 1.25) * mm:.6f}" '
                     f'size="{(B.SEAR_STOP_X[1] - B.SEAR_STOP_X[0]) / 2 * mm:.6f} {(ty1 + 3 - ty0 - 0.2) / 2 * mm:.6f} {1.25 * mm:.6f}" {CT["stop"]}/>')
    fa = math.radians(B.FINGER_DEG); fd = np.array([math.cos(fa), 0, math.sin(fa)]); fn = np.array([-math.sin(fa), 0, math.cos(fa)])
    fr0, fr1 = B.FINGER_R; fw = B.FINGER_W
    fc = (fd * (fr0 + fr1) / 2 - fn * fw / 2) * mm + np.array([0, (ly0 + ly1) / 2, 0]); ftp = (fd * fr1 - fn * fw / 2) * mm
    finger_xml = (f'<geom name="finger" type="box" pos="{f3(fc)}" euler="0 {-B.FINGER_DEG:.3f} 0" size="{(fr1 - fr0) / 2 * mm:.6f} {(ly1 - ly0) / 2:.6f} {fw / 2 * mm:.6f}" {CT["finger"]}/>'
                  f'<geom type="cylinder" fromto="{ftp[0]:.6f} {ly0:.6f} {ftp[2]:.6f} {ftp[0]:.6f} {ly1:.6f} {ftp[2]:.6f}" size="{fw / 2 * mm:.6f}" {CT["finger"]}/>')
    # 플런저 + 핀 질량(지금: 출력 메시 부피, 관성은 v4 계산값을 질량 비율로)
    pp = MP["plunger_pin"]; mtot = (V["plunger_g"] + V["pin_g"]) / 1000.0
    pl_inert = inertial_raw(pp["com"], mtot, np.array(pp["inertia"]) * mtot / pp["mass"])
    if V["cone"]:
        face_xml, x_body_front = cone_xml(PR, 8.0, 60.0)
        plunger_top = (f'<geom type="cylinder" fromto="{-L:.5f} 0 0 {x_body_front * mm:.5f} 0 0" size="{PR:.5f}" {CT["face"]}/>' + face_xml)
    else:
        plunger_top = (f'<geom type="cylinder" fromto="{-L:.5f} 0 0 {-rl:.5f} 0 0" size="{PR:.5f}" {CT["face"]}/>'
                       f'<geom type="cylinder" fromto="{-rl:.5f} 0 0 0 0 0" size="{PR - rh:.5f}" {CT["face"]}/>'
                       f'<geom type="box" pos="{-rl / 2:.5f} 0 {PR - rh / 2 - 0.0015:.5f}" euler="0 {math.degrees(math.atan2(rh, rl)):.3f} 0" size="{rl / 2:.5f} 0.012 0.0015" {CT["face"]}/>')
    rollers = ""
    if V["sear_roll"]:      # 핀 롤러: 걸쇠 층 양쪽 Ø9 (구르는 접촉 = 핀 저널 마찰 x 반지름 비)
        for s in (1, -1):
            rollers += f'<geom name="roll{"P" if s > 0 else "N"}" type="cylinder" fromto="{pr:.5f} {s * (ty0 + 0.2) * mm:.5f} 0 {pr:.5f} {s * (ty1 - 0.2) * mm:.5f} 0" size="{roll_r * mm:.5f}" friction="{mu_roll} 0.005 0.0001" priority="1" {CT["pin"]}/>'
    if V["lever_roll"]:     # 레버 층 롤러 Ø10 (v5 와 같은 치수)
        rollers += f'<geom name="rollL" type="cylinder" fromto="{pr:.5f} {(ly0 + 0.0002):.5f} 0 {pr:.5f} {(ly1 - 0.0002):.5f} 0" size="{V.get("lever_roll_r", 5.0) * mm:.5f}" friction="{mu_roll} 0.005 0.0001" priority="1" {CT["pin"]}/>'
    pin_y0 = -B.PIN_Y[1] if V["fork"] else B.PIN_Y[0]
    ax = (B.AX[0] * mm, 0, B.AX[1] * mm)
    st = MP["static"]
    k = MOUNT_K; Ieff = 4e-4; c_m = 2 * MOUNT_ZETA * math.sqrt(k * Ieff)
    xml = f"""
<mujoco model="launcher_mc">
  <option timestep="{DT}" density="1.204" viscosity="1.8e-5" integrator="implicitfast" cone="elliptic">
    <flag filterparent="disable"/></option>
  <default><geom friction="{mu} 0.005 0.0001" solref="0.002 1" solimp="0.95 0.99 0.001" mass="0"/>
    <default class="wall"><geom {CT["wall"]} rgba="0.8 0.8 0.8 0.25"/></default></default>
  <worldbody>
    <geom type="plane" size="5 5 0.1"/>
    <body name="launcher" pos="{f3(p)}" euler="0 {-theta} 0">
      <joint name="tilt" type="hinge" axis="0 1 0" pos="{f3(ax)}" stiffness="{k}" damping="{c_m:.5f}"/>
      <joint name="yawm" type="hinge" axis="0 0 1" pos="{f3(ax)}" stiffness="{k}" damping="{c_m:.5f}"/>
      {inertial("static")}
      {chr(10).join(walls)}
      {chr(10).join(slot)}
      <body name="plunger">
        <joint name="slide" type="slide" axis="1 0 0" range="{-(B.DRAW + B.PIN_OVER + 8) * mm:.5f} 0.004" limited="true" damping="0.002"/>
        <joint name="py" type="slide" axis="0 1 0" range="-0.002 0.002" limited="true"/>
        <joint name="pz" type="slide" axis="0 0 1" range="-0.002 0.002" limited="true"/>
        <joint name="yaw" type="hinge" axis="0 0 1" pos="-0.02 0 0" range="-3 3" limited="true"/>
        <joint name="pitch" type="hinge" axis="0 1 0" pos="-0.02 0 0" range="-3 3" limited="true"/>
        {pl_inert}
        <geom name="bore" type="cylinder" fromto="{-L:.5f} 0 0 -0.001 0 0" size="{PR:.5f}" {CT["bore"]}/>
        {plunger_top}
        <geom name="pinN" type="cylinder" fromto="{pr:.5f} {pin_y0 * mm:.5f} 0 {pr:.5f} -0.018 0" size="{pin_r:.5f}" {CT["pin"]}/>
        <geom name="pinP" type="cylinder" fromto="{pr:.5f} 0.018 0 {pr:.5f} {B.PIN_Y[1] * mm:.5f} 0" size="{pin_r:.5f}" {CT["pin"]}/>
        {rollers}
        {lug_xml}
        <site name="grooveN" pos="{pr:.5f} {-sum(B.BAND_Y) / 2 * mm:.5f} 0"/><site name="grooveP" pos="{pr:.5f} {sum(B.BAND_Y) / 2 * mm:.5f} 0"/>
      </body>
      <body name="lever" pos="{f3(LP)}">
        <joint name="lever" type="hinge" axis="0 1 0" armature="{SERVO['J']}" damping="0.001"/>
        {inertial("lever", (B.LEVER_PIV[0], 0, B.LEVER_PIV[1]))}
        <geom type="box" pos="{f3(lev_c)}" euler="0 {-B.LEVER_REST_DEG:.3f} 0" size="{B.LEVER_LEN / 2 * mm:.5f} {(ly1 - ly0) / 2:.5f} {B.LEVER_W / 2 * mm:.5f}" {CT["arm"]}/>
        <geom type="cylinder" fromto="{lev_t[0]:.5f} {ly0:.5f} {lev_t[2]:.5f} {lev_t[0]:.5f} {ly1:.5f} {lev_t[2]:.5f}" size="{B.LEVER_W / 2 * mm:.5f}" {CT["arm"]}/>
        <geom type="cylinder" fromto="0 {ly0:.5f} 0 0 {ly1:.5f} 0" size="0.0125" {CT["arm"]}/>
        {finger_xml}
      </body>
      <body name="sear" pos="{f3(SP * mm)}">
        <joint name="sear" type="hinge" axis="0 1 0" armature="1e-7" damping="2e-5"/>
        {inertial("sear", (B.SEAR_PIV[0], 0, B.SEAR_PIV[1])) if not V["fork"] else inertial_raw(np.array([-0.07, 0.0, -0.004]) - SP * mm, MP["sear"]["mass"] * 2.2, np.array(MP["sear"]["inertia"]) * 2.2)}
        {chr(10).join(sear_geoms)}
        <site name="searPeg" pos="{rel(*B.SEAR_PEG)}"/>
      </body>
      {stop_xml}
      <site name="searPost" pos="{f3((B.SEAR_POST[0] * mm, 0, B.SEAR_POST[1] * mm))}"/>
      <site name="hookN" pos="{HOOK_X * mm:.5f} {-sum(B.BAND_Y) / 2 * mm:.5f} 0"/><site name="hookP" pos="{HOOK_X * mm:.5f} {sum(B.BAND_Y) / 2 * mm:.5f} 0"/>
      <site name="muzzle" pos="{B.X_MUZ * mm:.5f} 0 0"/><site name="axis" pos="{f3(ax)}"/>
    </body>
    {balls}
  </worldbody>
  <actuator><motor name="lever" joint="lever"/></actuator>
</mujoco>"""
    return xml

class Servo:
    """취미용 서보(v4 sim 과 같음): 출력축 각도 비례 제어, 토크 = 멈춤 토크 x (1 - 속도/무부하 속도)."""
    def __init__(self, spec, scale=1.0, speed_scale=1.0, kp_deg=4.0):
        self.tau = spec["tau"] * scale; self.w0 = spec["w0"] * speed_scale; J = spec["J"] + 2e-6
        self.kp = self.tau / math.radians(kp_deg); self.kd = 1.4 * math.sqrt(self.kp * J)
        self.peak = 0.0; self.peak_cock = 0.0
    def torque(self, q, qd, target):
        t = self.kp * (target - q) - self.kd * qd
        lim = self.tau * max(0.0, 1 - abs(qd) / self.w0) if t * qd > 0 else self.tau
        t = max(-lim, min(lim, t)); self.peak = max(self.peak, abs(t) / self.tau)
        return t

DT = 1e-4

def draw(rng, variant):
    """한 발의 무작위 조건. 범위 근거: 고무줄 ±5~10 %(지시), ITTF 공 2.67~2.77 g·40.00~40.55 mm(ITTF Ball Manual rev5),
    PLA 마찰 0.25~0.45(v4 시뮬 견고성 범위), 장전 각 ±2°(혼 1 눈금 ≈ 핀 1 mm), 서보 힘 0.85~1.05·속도 0.85~1.15(전원 처짐·개체 차),
    고무줄 걸이·핀 홈 자리 ±1 mm, 받침 강성 ±20 %, 공 떨어지는 자리 ±2 mm."""
    return dict(kL=float(np.clip(rng.normal(1, 0.05), 0.9, 1.1)), kR=float(np.clip(rng.normal(1, 0.05), 0.9, 1.1)),
                preL=float(rng.uniform(-1, 1)), preR=float(rng.uniform(-1, 1)),
                ball_m=float(rng.uniform(2.67, 2.77)) / 1000, ball_d=float(rng.uniform(40.00, 40.55)),
                mu=float(rng.uniform(0.25, 0.45)), cock_off=float(rng.uniform(-2, 2)),
                tau_s=float(rng.uniform(0.85, 1.05)), w_s=float(rng.uniform(0.85, 1.15)),
                mount=float(rng.uniform(0.8, 1.2)), drop_x=float(rng.uniform(-2, 2)), drop_y=float(rng.uniform(-0.5, 0.5)),
                hyst=float(rng.uniform(0.0, 0.15)))

def draw_s2s(rng, variant):
    """한 번 맞춘 뒤 발마다 바뀌는 것만: 고무줄 세기·걸이 자리·받침은 고정(사거리 표로 맞춤),
    발마다: 고무 이력·풀림 0~5 %, 마찰 0.32~0.38, 공(ITTF 범위), 장전 각 ±2°, 서보 전원, 공 떨어지는 자리."""
    r = draw(rng, variant)
    r.update(kL=1.0, kR=1.0, preL=0.0, preR=0.0, mount=1.0, mu=float(rng.uniform(0.32, 0.38)), hyst=float(rng.uniform(0.0, 0.05)))
    return r

def run_one(vname, r, n_balls=1, theta=15.0, k_scale=1.0, record=False):
    global MOUNT_K
    V = dict(VARIANTS[vname])
    if V["plunger_g"] is None:
        vm = json.load(open(V21_MASS if vname == "v21" else V2_MASS)); V["plunger_g"] = vm["plunger_cm3"] * 1.24; V["pin_g"] = (vm["pin_cm3"] - (0.0 if V["sear_roll"] else 0.22)) * 1.24
    mk0 = MOUNT_K; MOUNT_K = mk0 * r["mount"]
    mu_roll = round(r["mu"] * 3.1 / 4.5, 3)            # 롤러: 핀(반지름 3.1 구멍) 저널 마찰 x 반지름 비
    xml = build_xml(V, theta, n_balls, r["ball_d"] / 2000, r["ball_m"], r["mu"], mu_roll)
    MOUNT_K = mk0
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    lid = m.body("launcher").id; pid = m.body("plunger").id; sid = m.body("sear").id
    Rl = d.xmat[lid].reshape(3, 3).copy(); Ol = d.xpos[lid].copy()
    W = lambda p_: Ol + Rl @ (np.asarray(p_) * mm)
    bid = [m.body(f"ball{i}").id for i in range(n_balls)]
    badr = [m.jnt_qposadr[m.body_jntadr[b]] for b in bid]; bdof = [m.jnt_dofadr[m.body_jntadr[b]] for b in bid]
    for i in range(n_balls):
        d.qpos[badr[i]:badr[i] + 3] = W((B.HOP_CX + r["drop_x"], r["drop_y"], B.BORE_R + 20.6 + 40.6 * i)); d.qpos[badr[i] + 3:badr[i] + 7] = (1, 0, 0, 0)
    jn = ("tilt", "yawm", "slide", "lever", "sear", "yaw", "pitch", "py", "pz")
    qa = {n: m.jnt_qposadr[m.joint(n).id] for n in jn}; va = {n: m.jnt_dofadr[m.joint(n).id] for n in jn}
    act = m.actuator("lever").id
    site = {n: m.site(n).id for n in ("grooveN", "grooveP", "hookN", "hookP", "searPeg", "searPost", "muzzle", "axis")}
    lev = Servo(SERVO, r["tau_s"], r["w_s"])
    kL, kR = K_LOOP * k_scale * r["kL"], K_LOOP * k_scale * r["kR"]
    dfree = [(HOOK_X - B.PIN_REST) * mm - PRE + r["preL"] * mm, (HOOK_X - B.PIN_REST) * mm - PRE + r["preR"] * mm]
    k_sear = K_SEAR
    q_trip = math.radians(B.LEVER_TRIP_DEG); q_cock = math.radians(V["cock"] + r["cock_off"])
    # 펌웨어 시간표(config.h): 장전 300°/s 로 가서 1.0 s 버팀, 150°/s 로 쉼, 0.3 s, 발사
    t_cock = 0.30; t_ret = t_cock + abs(q_cock) / math.radians(300) + 1.0
    t_fire = t_ret + abs(q_cock) / math.radians(150) + 0.30
    lever_cmd = 0.0; prev = [0.0, 0.0]; band_peak = 0.0
    res = dict(variant=vname, n_balls=n_balls, **r)
    muz = B.X_MUZ * mm; fired = False; t_end = t_fire + 0.25
    hold_ok = None; pin_hold = []; yaw_hold = []; py_hold = []; yaw_cock_max = 0.0; py_cock_max = 0.0; trip_finger = 0.0; trip_t = None; sear_open = 0.0
    cock_peak = 0.0; rel_y_max = 0.0; stop_peak = 0.0
    stopF = {m.geom(f"stopF{s}").id for s in (-1, 1)}; lugs = {m.geom("lug-1").id, m.geom("lug1").id}
    fing = m.geom("finger").id; tail = m.geom("tail").id
    f6 = np.zeros(6)
    rec = [] if record else None
    while d.time < t_end:
        t = d.time
        # 레버 명령(기울기 제한)
        if t < t_cock: tgt = 0.0
        elif t < t_ret: tgt = q_cock
        elif t < t_fire: tgt = 0.0
        else: tgt = q_trip
        rate = math.radians(300 if (t_cock <= t < t_ret or t >= t_fire) else 150)
        step = rate * DT
        lever_cmd += max(-step, min(step, tgt - lever_cmd))
        d.ctrl[act] = lev.torque(d.qpos[qa["lever"]], d.qvel[va["lever"]], lever_cmd)
        if t_cock <= t < t_ret: cock_peak = max(cock_peak, abs(d.ctrl[act]) / lev.tau)
        # 고무줄
        d.qfrc_applied[:] = 0
        Ls, vs, pgs, phs = [], [], [], []
        for n_, (g, h) in enumerate((("grooveN", "hookN"), ("grooveP", "hookP"))):
            pg, ph = d.site_xpos[site[g]].copy(), d.site_xpos[site[h]].copy()
            v_ = ph - pg; L_ = np.linalg.norm(v_); Ls.append(L_); vs.append(v_ / L_); pgs.append(pg); phs.append(ph)
        eN, eP = Ls[0] - dfree[0], Ls[1] - dfree[1]
        if V["equal"]:
            # 흔들 막대(무질량): 두 고무줄이 직렬 용수철 — 양쪽 힘이 같다. 막대 끝 이동 ±3 mm 에서 멈춤
            Ftot = (eN + eP) / (1 / kL + 1 / kR); dl = Ftot / kR - eP
            if abs(dl) <= 0.003: FN = FP = max(0.0, Ftot)
            else:
                dl = math.copysign(0.003, dl); FN = max(0.0, kL * (eN - dl)); FP = max(0.0, kR * (eP + dl))
        else:
            FN, FP = max(0.0, kL * eN), max(0.0, kR * eP)
        for n_, F in enumerate((FN, FP)):
            if r["hyst"] and Ls[n_] < prev[n_]: F *= (1 - r["hyst"])
            prev[n_] = Ls[n_]
            f = F * vs[n_]
            mujoco.mj_applyFT(m, d, f, np.zeros(3), pgs[n_], pid, d.qfrc_applied)
            mujoco.mj_applyFT(m, d, -f, np.zeros(3), phs[n_], lid, d.qfrc_applied)
            band_peak = max(band_peak, F)
        pg, ph = d.site_xpos[site["searPeg"]], d.site_xpos[site["searPost"]]
        v_ = ph - pg; L_ = np.linalg.norm(v_); Fs = k_sear * max(0.0, L_ - SEAR_FREE)
        mujoco.mj_applyFT(m, d, Fs * v_ / L_, np.zeros(3), pg, sid, d.qfrc_applied)
        mujoco.mj_applyFT(m, d, -Fs * v_ / L_, np.zeros(3), ph, lid, d.qfrc_applied)
        mujoco.mj_step(m, d)
        # 기록
        if t_ret + 0.6 < t < t_fire:
            pin_hold.append(B.PIN_REST + d.qpos[qa["slide"]] * 1000)
            yaw_hold.append(math.degrees(d.qpos[qa["yaw"]])); py_hold.append(d.qpos[qa["py"]] * 1000)
        if t_cock <= t < t_fire:      # 장전·버팀 동안 플런저 비틀림(요)·옆 밀림 최대
            yaw_cock_max = max(yaw_cock_max, abs(math.degrees(d.qpos[qa["yaw"]]))); py_cock_max = max(py_cock_max, abs(d.qpos[qa["py"]] * 1000))
        if t >= t_fire:
            if trip_t is None and d.qvel[va["slide"]] > 0.05: trip_t = t - t_fire
            sear_open = max(sear_open, math.degrees(d.qpos[qa["sear"]]))
            for c_i in range(d.ncon):
                c = d.contact[c_i]
                if (c.geom1 == fing and c.geom2 == tail) or (c.geom2 == fing and c.geom1 == tail):
                    mujoco.mj_contactForce(m, d, c_i, f6); trip_finger = max(trip_finger, abs(f6[0]))
                if (c.geom1 in stopF and c.geom2 in lugs) or (c.geom2 in stopF and c.geom1 in lugs):
                    mujoco.mj_contactForce(m, d, c_i, f6); stop_peak = max(stop_peak, abs(f6[0]))
            rel_y_max = max(rel_y_max, abs(d.qpos[qa["yawm"]]))
        if not fired and t > t_fire:
            Rn = d.xmat[lid].reshape(3, 3); On = d.xpos[lid]
            for i in range(n_balls):
                rel = Rn.T @ (d.xpos[bid[i]] - On)
                if rel[0] > muz + 0.025 and abs(rel[2]) < 0.06:
                    vv = d.qvel[bdof[i]:bdof[i] + 3].copy(); wl = d.qvel[bdof[i] + 3:bdof[i] + 6].copy()
                    wworld = d.xmat[bid[i]].reshape(3, 3) @ wl
                    piv = d.site_xpos[site["axis"]].copy()
                    res.update(ok=True, ball=i, pos=(d.xpos[bid[i]] - piv).tolist(), vel=vv.tolist(), omega=wworld.tolist(),
                               t_exit_ms=round((t - t_fire) * 1000, 1), speed=float(np.linalg.norm(vv)))
                    fired = True; t_end = min(t_end, t + 0.03)
                    break
        if record and int(t / DT) % 20 == 0:
            rec.append((t, d.qpos[qa["lever"]], d.qpos[qa["slide"]], d.qpos[qa["sear"]], d.qpos[qa["tilt"]], d.qpos[qa["yawm"]]))
    ph_ = np.array(pin_hold) if pin_hold else np.array([np.nan])
    res.update(plunger_yaw_hold_deg=float(np.mean(yaw_hold)) if yaw_hold else None, plunger_py_hold_mm=float(np.mean(py_hold)) if py_hold else None,
               plunger_yaw_cock_max_deg=round(yaw_cock_max, 3), plunger_py_cock_max_mm=round(py_cock_max, 3))
    res.update(pin_hold_mm=float(np.nanmean(ph_)), pin_hold_drift_mm=float(np.nanmax(ph_) - np.nanmin(ph_)) if len(pin_hold) else None,
               held=bool(len(pin_hold) and np.nanmean(ph_) < B.SEAR_FACE_X - B.PIN_R + 1.5 and np.nanmean(ph_) > -80.0),
               cock_peak_frac=round(cock_peak, 3), band_peak_N=round(band_peak, 2), trip_finger_N=round(trip_finger, 2),
               trip_ms=None if trip_t is None else round(trip_t * 1000, 1), sear_open_deg=round(sear_open, 1),
               stop_peak_N=round(stop_peak, 1), mount_yaw_max_deg=round(math.degrees(rel_y_max), 4))
    res.setdefault("ok", False)
    if record: res["rec"] = rec
    return res

# ---------------- 비행 ----------------
RHO, G0 = 1.204, 9.80665
def fly(r, D_list, cd=0.45):
    """총구 밖 공 상태(회전축 기준 위치)에서 과녁 면 x = D 까지. 마그누스: F = C_M ρ V (ω × v), C_M = s + m1 ω (Conti 외 2026, v_eff 3.5 m/s 값)."""
    R = r["ball_d"] / 2000; m = r["ball_m"]; A = math.pi * R * R; Vb = 4 / 3 * math.pi * R ** 3
    p = np.array(r["pos"]) + np.array([0, 0, PIVOT_H]); v = np.array(r["vel"]); w = np.array(r["omega"])
    out = {}; Ds = sorted(D_list); k = 0; dt = 2e-4
    while k < len(Ds) and p[2] > 0:
        sp = np.linalg.norm(v); wn = np.linalg.norm(w)
        cm = max(0.0, 0.31 - 1.1e-3 * wn)
        a = -0.5 * cd * RHO * A * sp * v / m + cm * RHO * Vb * np.cross(w, v) / m + np.array([0, 0, -G0])
        pn = p + v * dt; vn = v + a * dt
        while k < len(Ds) and pn[0] >= Ds[k] > p[0] - 1e-9:
            f = (Ds[k] - p[0]) / (pn[0] - p[0]); q = p + f * (pn - p)
            out[Ds[k]] = (float(q[1]), float(q[2])); k += 1
        p, v = pn, vn
    return out

if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "one":
        rng = np.random.default_rng(0); r = draw(rng, sys.argv[2])
        r.update(kL=1, kR=1, preL=0, preR=0, ball_m=0.0027, ball_d=40.0, mu=0.35, cock_off=0, tau_s=1, w_s=1, mount=1, drop_x=0, drop_y=0, hyst=0)
        import time; t0 = time.time(); res = run_one(sys.argv[2], r); print(round(time.time() - t0, 1), "s")
        print(json.dumps({k: v for k, v in res.items() if k != "rec"}, ensure_ascii=False))
    elif cmd == "run":
        vname, n, seed, out = sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
        nb = int(sys.argv[6]) if len(sys.argv) > 6 else 1
        mode = sys.argv[7] if len(sys.argv) > 7 else "all"
        mk = float(sys.argv[8]) if len(sys.argv) > 8 else 1.0
        rng = np.random.default_rng(seed)
        with open(out, "a") as fo:
            for i in range(n):
                r = draw(rng, vname) if mode == "all" else draw_s2s(rng, vname)
                r["mount"] *= mk
                res = run_one(vname, r, n_balls=nb); res["seed"] = seed; res["i"] = i; res["mode"] = mode
                fo.write(json.dumps(res) + "\n"); fo.flush()
