"""탁구공 발사대 V3 — MuJoCo 한 발 시뮬 + 몬테카를로.

원본·V2.1 은 sim_mc.py(3d-modeling 7e3882e 의 것 그대로)로 돌리고, V3 은 이 파일로 돌린다.
같게 둔 것(sim_mc 에서 그대로 가져옴): 서보 모델(DS3218 18 kg·cm, 0.16 s/60°)·펌웨어 시간표(장전 300°/s → 1.0 s 버팀 → 150°/s 복귀 → 0.3 s → 발사),
  무작위 조건(draw / draw_s2s: 고무 이력·마찰·ITTF 공·장전 각·서보 전원·공 떨어지는 자리), 고무줄(한 고리 78 N/m, 자유 길이 31.7 mm),
  받침(피치·요 비틀림 용수철), 시간 간격·접촉 설정, 탄도(fly: 항력 + 마그누스).
V3 구조(cad/v3_params.json 치수):
  총신 = 아래 45° 두 면(V 길)에 공이 앉는다. 썰매(망치)는 옆벽 홈(턱)에 얹혀 미끄러지는 납작한 틀 + 가운데 걸쇠 다리 + 양 날개(고무줄·레버·완충).
  걸쇠 = 총신 밑 가운데 갈고리 하나(걸린 힘선이 걸쇠 축을 지남), 레버 = 총신 아래 서보, 갈래가 가로대(+y 쪽, 가운데에서 10.8 mm)를 뒤로 밀고 더 앞으로 돌면 못이 걸쇠 꼬리를 누른다.
  완충 = PLA 굽이 용수철(양쪽, 한쪽 1410 N/m, 눌림 한계 14 mm — cad/params.py BUMP_*) — 썰매가 닿는 순간 공이 떨어져 나간다. 고무줄은 그 2 mm 앞에서 느슨해진다.
사용: python sim_v3.py one [key=value ...]   ·   python sim_v3.py run <n> <seed> <out.jsonl> [n_balls] [all|s2s] [mount_scale] [key=value ...]"""
import os, sys, json, math
import numpy as np, mujoco
import sim_mc as S

D = os.path.dirname(os.path.abspath(__file__))
P0 = json.load(open(os.path.join(D, "..", "cad", "v3_params.json"), encoding="utf-8"))
MASS_F = os.path.join(D, "v3_mass.json")           # CAD 가 쓴 질량·관성(없으면 어림값)
mm = 0.001
DT = S.DT
SQ = math.sqrt(0.5)

CT = dict(ball='contype="1" conaffinity="7"', wall='contype="2" conaffinity="0"', face='contype="4" conaffinity="0"',
          pad='contype="8" conaffinity="0"', guide='contype="0" conaffinity="8"', wing='contype="16" conaffinity="0"',
          hit='contype="0" conaffinity="16"', peg='contype="32" conaffinity="0"', tail='contype="0" conaffinity="32"')

def f3(v): return " ".join(f"{x:.6f}" for x in v)

def sear_geo(P):
    """걸쇠 갈고리 면: 걸린 자리의 다리 앞-위 모서리(반지름 1 둥근 모서리) 가운데와 걸쇠 축을 잇는 선에 수직 → 걸린 힘이 축을 지난다."""
    px, pz = P["SEAR_PIV"]
    cx, cz = -P["DRAW"] + P["BAR_X"][1] - 1.0, P["BRIDGE_Z"][1] - 1.0        # 걸린 자리 모서리 원 가운데
    u = np.array([cx - px, cz - pz]); L = float(np.linalg.norm(u)); u /= L
    t = np.array([-u[1], u[0]])                                                  # 면 접선(위-뒤)
    return dict(P=np.array([px, pz]), C=np.array([cx, cz]), u=u, t=t, R=L + 1.0)

def build_xml(P, theta, n_balls, ball_r, ball_m, mu, mount_k, M):
    xr, xm = P["X_REAR"], P["X_MUZ"]; Lx = (xm - xr) / 2; xc = (xm + xr) / 2
    pcx, pr = P["PORT_CX"], P["PORT_R"]
    walls = []
    # 아래 V 면 두 장(공 전용): 바닥 끝 ~ 홈 아랫모서리
    zf, zs0, zs1 = P["FLOOR"], P["SLOT_Z"][0], P["SLOT_Z"][1]
    vd = P["V_DIST"] * math.sqrt(2)                          # |y| - z = vd
    y0, y1 = vd + zf, vd + zs0
    for s in (1, -1):
        ymid, zmid = (y0 + y1) / 2, (zf + zs0) / 2; hw = (y1 - y0) * math.sqrt(2) / 2
        n = np.array([0, -s * SQ, SQ]); c = np.array([xc, s * ymid, zmid]) - n * 1.0
        walls.append(f'<geom name="vface{s}" type="box" pos="{f3(c * mm)}" euler="{45 * s} 0 0" size="{Lx * mm:.5f} {hw * mm:.5f} 0.001" class="wall"/>')
    # 옆벽(홈 위), 위 45° 면, 천장 — 공 통 구멍 x 범위는 비움(그 위는 공 통 고리)
    ud = P["UP_DIST"] * math.sqrt(2); side = P["SIDE"]; roof = P["ROOF"]
    zc = ud - side                                           # 옆벽 ↔ 위 45° 면 만나는 높이
    for (a, b) in ((xr, pcx - pr), (pcx + pr, xm)):
        L2 = (b - a) / 2; cx = (a + b) / 2
        walls.append(f'<geom type="box" pos="{cx * mm:.5f} 0 {(roof + 1) * mm:.5f}" size="{L2 * mm:.5f} {(ud - roof) * mm:.5f} 0.001" class="wall"/>')
        for s in (1, -1):
            ymid, zmid = (side + (ud - roof)) / 2, (zc + roof) / 2; hw = (roof - zc) * math.sqrt(2) / 2
            n = np.array([0, -s * SQ, -SQ]); c = np.array([cx, s * ymid, zmid]) - n * 1.0
            walls.append(f'<geom type="box" pos="{f3(c * mm)}" euler="{-45 * s} 0 0" size="{L2 * mm:.5f} {hw * mm:.5f} 0.001" class="wall"/>')
    for s in (1, -1):
        walls.append(f'<geom type="box" pos="{xc * mm:.5f} {s * (side + 1) * mm:.5f} {(zs1 + zc) / 2 * mm:.5f}" size="{Lx * mm:.5f} 0.001 {(zc - zs1) / 2 * mm:.5f}" class="wall"/>')
    walls.append(f'<geom type="box" pos="{xc * mm:.5f} 0 {(zf - 1) * mm:.5f}" size="{Lx * mm:.5f} {y0 * mm:.5f} 0.001" class="wall"/>')
    hop_top = roof + 5 * 40.4 + 4.0
    # 공 통 구멍 벽: CAD 는 총신 위쪽을 원통(r PORT_R)으로 뚫는다 → 원통 벽은 총신 안쪽 면(천장·위 45° 면)과 만나는 높이부터 위로 있다(뒤·앞은 천장 27.5, 옆으로 갈수록 낮아지는 안장 모양).
    # 벽을 천장 높이부터만 두면(예전) 장전 때 지느러미 비탈이 들어 올리는 공이 '뚫린 네모 끝 모서리'에 끼는, CAD 에 없는 쐐기가 생긴다.
    nseg = 48; tw = 4.0
    for i in range(nseg):
        a_ = 2 * math.pi * i / nseg; yv = pr * math.sin(a_)
        zb = max(3.0, min(roof, ud - abs(yv))); rc = pr + tw / 2; hw = (pr + tw) * math.pi / nseg * 1.05; Lh = (hop_top - zb) / 2
        walls.append(f'<geom type="box" pos="{(pcx + rc * math.cos(a_)) * mm:.6f} {rc * math.sin(a_) * mm:.6f} {(zb + hop_top) / 2 * mm:.6f}" '
                     f'quat="{math.cos(a_ / 2):.6f} 0 0 {math.sin(a_ / 2):.6f}" size="{tw / 2 * mm:.6f} {hw * mm:.6f} {Lh * mm:.6f}" class="wall"/>')
    walls.append(f'<geom type="cylinder" pos="{pcx * mm:.5f} 0 {(hop_top + 1) * mm:.5f}" size="{(pr + 3) * mm:.5f} 0.001" class="wall"/>')
    # 썰매 길: 턱(아래)·윗턱+옆벽(위) — 썰매 받침만 닿음
    guide = []; wo = P["WALL_OUT"]
    for s in (1, -1):
        yc = s * (side + wo) / 2; yh = (wo - side) / 2
        guide.append(f'<geom name="ledge{s}" type="box" pos="{xc * mm:.5f} {yc * mm:.5f} {(zs0 - 1.5) * mm:.5f}" size="{Lx * mm:.5f} {yh * mm:.5f} 0.0015" {CT["guide"]}/>')
        guide.append(f'<geom name="lip{s}" type="box" pos="{xc * mm:.5f} {yc * mm:.5f} {(zs1 + 4) * mm:.5f}" size="{Lx * mm:.5f} {yh * mm:.5f} 0.004" {CT["guide"]}/>')
        # 홈 앞끝 = 마지막 멈춤(완충이 다 눌린 뒤)
        guide.append(f'<geom name="hard{s}" type="box" pos="{(P["SLOT_X_END"] + 4) * mm:.5f} {s * (side + 1 + wo) / 2 * mm:.5f} {(zs0 + zs1) / 2 * mm:.5f}" '
                     f'size="0.004 {(wo - side - 1) / 2 * mm:.5f} {(zs1 - zs0) / 2 * mm:.5f}" solref="0.0005 1" {CT["hit"]}/>')
    # ---------- 썰매 ----------
    SL = P["SLED_L"]; pz0, pz1 = P["PLATE_Z"]; ry0, ry1 = P["RUN_Y"]; bx0, bx1 = P["BAR_X"]
    sled = []
    fh = P["FACE_HW"]; ft = P["FACE_T"]; ftop = P["FIN_TOP"]
    sled.append(f'<geom name="face" type="box" pos="{-ft / 2 * mm:.5f} 0 {(pz0 + ftop) / 2 * mm:.5f}" size="{ft / 2 * mm:.5f} {fh * mm:.5f} {(ftop - pz0) / 2 * mm:.5f}" {CT["face"]}/>')
    # 지느러미(위 공을 받치는 두 줄): 앞 8 mm 는 높이 20, 그 뒤는 z 0 까지 비탈, 뒤끝까지 z 0
    fy = (P["FIN_Y"][0] + P["FIN_Y"][1]) / 2; fw = (P["FIN_Y"][1] - P["FIN_Y"][0]) / 2
    # 윗면 옆모습(앞 → 뒤): (0, 꼭대기) → (-FIN_FLAT, 꼭대기 - FIN_FLAT_DROP) → (FIN_RAMP_END, FIN_REAR_Z) → (-SL, FIN_REAR_Z). 앞이 가장 높고 뒤로 내려가기만 한다
    prof = [(0.0, ftop), (-P["FIN_FLAT"], ftop - P["FIN_FLAT_DROP"]), (P["FIN_RAMP_END"], P["FIN_REAR_Z"]), (-SL, P["FIN_REAR_Z"])]
    for s in (1, -1):
        for (xa, za), (xb_, zb_) in zip(prof[:-1], prof[1:]):
            Lr = math.hypot(xa - xb_, za - zb_); ang = math.degrees(math.atan2(za - zb_, xa - xb_))
            n2 = np.array([-(za - zb_), (xa - xb_)]) / Lr                       # 면 법선(위)
            cxm, czm = (xa + xb_) / 2 - n2[0] * 1.5, (za + zb_) / 2 - n2[1] * 1.5
            sled.append(f'<geom type="box" pos="{cxm * mm:.5f} {s * fy * mm:.5f} {czm * mm:.5f}" euler="0 {-ang:.3f} 0" size="{Lr / 2 * mm:.5f} {fw * mm:.5f} 0.0015" {CT["face"]}/>')
    # 받침(턱·윗턱·옆벽에 닿는 곳): 앞뒤 x 두 곳 x 양쪽 — 아래·위·옆 작은 공
    ly = P["LAND_Y"]; pl = P["PAD_LEN"]
    for xp in (-pl / 2, -SL + pl / 2):
        for s in (1, -1):
            for dxp in (-pl / 2 + 1, pl / 2 - 1):
                sled.append(f'<geom type="sphere" pos="{(xp + dxp) * mm:.5f} {s * (ry1 - 1.3) * mm:.5f} {(pz0 + 0.8) * mm:.5f}" size="0.0008" {CT["pad"]}/>')
                sled.append(f'<geom type="sphere" pos="{(xp + dxp) * mm:.5f} {s * (ry1 - 1.3) * mm:.5f} {(pz1 - 0.8) * mm:.5f}" size="0.0008" {CT["pad"]}/>')
                sled.append(f'<geom type="sphere" pos="{(xp + dxp) * mm:.5f} {s * (ly - 0.8) * mm:.5f} {(P["LAND_Z"][1] - 1.0) * mm:.5f}" size="0.0008" {CT["pad"]}/>')
    # 날개(둥근 막대로 어림: 5 x 5 → r 2.5): 완충·마지막 멈춤만 닿음. 갈래(레버)가 미는 곳 = 가로대 앞면 |y| PUSH_Y(양쪽 대칭)
    wy = P["WING_Y"]; xb = (bx0 + bx1) / 2; zb = (pz0 + pz1) / 2
    for s in (1, -1):
        sled.append(f'<geom name="wing{s}" type="capsule" fromto="{xb * mm:.5f} {s * ry1 * mm:.5f} {zb * mm:.5f} {xb * mm:.5f} {s * (wy - 2.5) * mm:.5f} {zb * mm:.5f}" size="0.0025" {CT["wing"]}/>')
    sled.append(f'<geom name="push" type="capsule" fromto="{xb * mm:.5f} {P["PUSH_Y"][0] * mm:.5f} {zb * mm:.5f} {xb * mm:.5f} {P["PUSH_Y"][1] * mm:.5f} {zb * mm:.5f}" size="0.0025" contype="64" conaffinity="0"/>')
    if P.get("PRONG_BOTH"):
        sled.append(f'<geom name="pushN" type="capsule" fromto="{xb * mm:.5f} {-P["PUSH_Y"][0] * mm:.5f} {zb * mm:.5f} {xb * mm:.5f} {-P["PUSH_Y"][1] * mm:.5f} {zb * mm:.5f}" size="0.0025" contype="64" conaffinity="0"/>')
    bh = P["BRIDGE_HW"]; bz0, bz1 = P["BRIDGE_Z"]
    sled.append(f'<geom name="brF" type="capsule" fromto="{(bx1 - 1) * mm:.5f} {-bh * mm:.5f} {(bz1 - 1) * mm:.5f} {(bx1 - 1) * mm:.5f} {bh * mm:.5f} {(bz1 - 1) * mm:.5f}" size="0.001" {CT["wing"]}/>')
    sled.append(f'<geom name="brR" type="capsule" fromto="{(bx0 + 1) * mm:.5f} {-bh * mm:.5f} {(bz0 + 1) * mm:.5f} {(bx0 + 1) * mm:.5f} {bh * mm:.5f} {(bz0 + 1) * mm:.5f}" size="0.001" {CT["wing"]}/>')
    sy = (P["SEAT_Y"][0] + P["SEAT_Y"][1]) / 2
    sm = M["sled"]; sc = np.array(sm["com"]) * mm; sI = sm["inertia"]
    sled_in = f'<inertial pos="{f3(sc)}" mass="{sm["mass"]:.6f}" diaginertia="{sI[0]:.4e} {sI[1]:.4e} {sI[2]:.4e}"/>'
    # ---------- 레버(갈래 하나, +y 쪽 가운데 가까이 + 가운데로 뻗은 못) ----------
    lp = np.array([P["LEVER_PIV"][0], 0, P["LEVER_PIV"][1]]); la0, la1 = P["PRONG_Y"]; lyc = (la0 + la1) / 2; lyh = (la1 - la0) / 2
    park = math.radians(P["LEVER_PARK_DEG"]); Rl, Wl = P["LEVER_R"], P["PRONG_W"]
    dv = np.array([math.sin(park), 0, math.cos(park)]); nf = np.array([math.cos(park), 0, -math.sin(park)])
    tipc = dv * (Rl - Wl / 2) + nf * Wl / 2
    pg = np.array([P["PEG_R"][0], 0, P["PEG_R"][1]])
    ac = (dv * (Rl - Wl / 2) / 2 + nf * Wl / 2); ac[1] = lyc
    lever = (f'<geom name="arm" type="box" pos="{f3(ac * mm)}" euler="0 {-(90 - P["LEVER_PARK_DEG"]):.3f} 0" size="{(Rl - Wl / 2) / 2 * mm:.5f} {lyh * mm:.5f} {Wl / 2 * mm:.5f}" contype="0" conaffinity="64"/>'
             f'<geom name="armtip" type="cylinder" fromto="{tipc[0] * mm:.5f} {la0 * mm:.5f} {tipc[2] * mm:.5f} {tipc[0] * mm:.5f} {la1 * mm:.5f} {tipc[2] * mm:.5f}" size="{Wl / 2 * mm:.5f}" contype="0" conaffinity="64"/>'
             f'<geom name="peg" type="cylinder" fromto="{pg[0] * mm:.5f} {P["PEG_Y"][0] * mm:.5f} {pg[2] * mm:.5f} {pg[0] * mm:.5f} {P["PEG_Y"][1] * mm:.5f} {pg[2] * mm:.5f}" size="{P["PEG_RAD"] * mm:.5f}" {CT["peg"]}/>')
    if P.get("PRONG_BOTH"):
        ac2 = ac.copy(); ac2[1] = -lyc
        lever += (f'<geom name="armN" type="box" pos="{f3(ac2 * mm)}" euler="0 {-(90 - P["LEVER_PARK_DEG"]):.3f} 0" size="{(Rl - Wl / 2) / 2 * mm:.5f} {lyh * mm:.5f} {Wl / 2 * mm:.5f}" contype="0" conaffinity="64"/>'
                  f'<geom name="armtipN" type="cylinder" fromto="{tipc[0] * mm:.5f} {-la0 * mm:.5f} {tipc[2] * mm:.5f} {tipc[0] * mm:.5f} {-la1 * mm:.5f} {tipc[2] * mm:.5f}" size="{Wl / 2 * mm:.5f}" contype="0" conaffinity="64"/>')
    lm = M["lever"]
    lever_in = f'<inertial pos="{f3(np.array(lm["com"]) * mm)}" mass="{lm["mass"]:.6f}" diaginertia="{lm["inertia"][0]:.4e} {lm["inertia"][1]:.4e} {lm["inertia"][2]:.4e}"/>'
    # ---------- 걸쇠 ----------
    G = sear_geo(P); u, t, Rh = G["u"], G["t"], G["R"]; shw = P["SEAR_HW"]
    ang_u = -math.degrees(math.atan2(u[1], u[0]))
    tipl = P["TOOTH_TIP"]
    tip = u * Rh + t * tipl                                                    # 갈고리 끝(걸림면 위끝)
    base = u * Rh - t * P["TOOTH_BASE"]                                                    # 걸림면 아래끝
    ra = math.radians(P.get("RAMP_DEG", 25.0))                                 # 앞 비탈(장전 때 다리가 타고 넘는 면): 끝에서 앞-아래로
    sfw = (tip[1] - base[1]) / math.sin(ra)
    fwd = tip + np.array([math.cos(ra), -math.sin(ra)]) * sfw
    tooth_v = " ".join(f"{x * mm:.6f} {y * mm:.6f} {z * mm:.6f}" for (x, z) in (tip, base, fwd) for y in (-shw, shw))
    px, pz = G["P"]
    TA = np.array(P["TAIL_A"]) - np.array([px, pz]); TB = np.array(P["TAIL_B"]) - np.array([px, pz])     # 꼬리 윗면 줄(걸쇠 축 기준)
    tv = TB - TA; Lt = float(np.linalg.norm(tv)); tv /= Lt; tn = np.array([-tv[1], tv[0]])
    tcen = (TA + TB) / 2 - tn * 2.0
    ty0, ty1 = -shw, shw
    sear = (f'<geom name="hook" type="mesh" mesh="tooth" {CT["hit"]}/>'
            f'<geom name="tail" type="box" pos="{tcen[0] * mm:.6f} {(ty0 + ty1) / 2 * mm:.5f} {tcen[1] * mm:.6f}" euler="0 {-math.degrees(math.atan2(tv[1], tv[0])):.4f} 0" '
            f'size="{Lt / 2 * mm:.6f} {(ty1 - ty0) / 2 * mm:.5f} 0.002" {CT["tail"]}/>')
    sm_ = M["sear"]
    sear_in = f'<inertial pos="{f3(np.array(sm_["com"]) * mm)}" mass="{sm_["mass"]:.6f}" diaginertia="{sm_["inertia"][0]:.4e} {sm_["inertia"][1]:.4e} {sm_["inertia"][2]:.4e}"/>'
    # ---------- 완충 ----------
    by0, by1 = P["BUMP_Y"]; bump = ""
    bk = P["BUMP_K"]; bm = P.get("BUMP_MASS_G", 2.0) / 1000; bc = 2 * P.get("BUMP_ZETA", 0.03) * math.sqrt(bk * (bm + sm["mass"] / 2))
    for s in (1, -1):
        bump += (f'<body name="bump{s}" pos="{(bx1 + 6.0) * mm:.5f} {s * (by0 + by1) / 2 * mm:.5f} {zb * mm:.5f}">'
                 f'<joint name="bump{s}" type="slide" axis="1 0 0" range="0 {P["BUMP_TRAVEL"] * mm:.5f}" limited="true" stiffness="{bk}" damping="{bc:.5f}" solreflimit="0.0005 1"/>'
                 f'<inertial pos="0 0 0" mass="{bm}" diaginertia="1e-8 1e-8 1e-8"/>'
                 f'<geom name="strike{s}" type="box" size="0.006 {(by1 - by0) / 2 * mm:.5f} 0.004" solref="0.0005 1" {CT["hit"]}/></body>')
    p = S.launcher_pose(theta)
    ax = (P["AX"][0] * mm, 0, P["AX"][1] * mm)
    k = mount_k; Ieff = 4e-4; c_m = 2 * S.MOUNT_ZETA * math.sqrt(k * Ieff)
    st = M["static"]
    stat_in = S.inertial_raw(np.array(st["com"]) * mm, st["mass"], np.array(st["inertia"]))
    balls = "".join(f'<body name="ball{i}" pos="0 0 {2 + i * 0.1}"><freejoint/><inertial pos="0 0 0" mass="{ball_m}" '
                    f'diaginertia="{2/3*ball_m*ball_r**2:.3e} {2/3*ball_m*ball_r**2:.3e} {2/3*ball_m*ball_r**2:.3e}"/>'
                    f'<geom type="sphere" size="{ball_r}" {CT["ball"]} {S.FLUID}/></body>' for i in range(n_balls))
    xml = f"""
<mujoco model="launcher_v3">
  <option timestep="{DT}" density="1.204" viscosity="1.8e-5" integrator="implicitfast" cone="elliptic">
    <flag filterparent="disable"/></option>
  <compiler angle="degree"/>
  <default><geom friction="{mu} 0.005 0.0001" solref="0.002 1" solimp="0.95 0.99 0.001" mass="0"/>
    <default class="wall"><geom {CT["wall"]} rgba="0.8 0.8 0.8 0.25"/></default></default>
  <asset><mesh name="tooth" vertex="{tooth_v}"/></asset>
  <worldbody>
    <geom type="plane" size="5 5 0.1" contype="1" conaffinity="1"/>
    <body name="launcher" pos="{f3(p)}" euler="0 {-theta} 0">
      <joint name="tilt" type="hinge" axis="0 1 0" pos="{f3(ax)}" stiffness="{k}" damping="{c_m:.5f}"/>
      <joint name="yawm" type="hinge" axis="0 0 1" pos="{f3(ax)}" stiffness="{k}" damping="{c_m:.5f}"/>
      {stat_in}
      {chr(10).join(walls)}
      {chr(10).join(guide)}
      <body name="plunger">
        <joint name="slide" type="slide" axis="1 0 0" range="{-(P["BACK_MAX"] + 6) * mm:.5f} {(P["BUMP_TRAVEL"] + 4) * mm:.5f}" limited="true" damping="0.002"/>
        <joint name="py" type="slide" axis="0 1 0" range="-0.002 0.002" limited="true"/>
        <joint name="pz" type="slide" axis="0 0 1" range="-0.002 0.002" limited="true"/>
        <joint name="yaw" type="hinge" axis="0 0 1" pos="{-SL / 2 * mm:.5f} 0 {zb * mm:.5f}" range="-3 3" limited="true"/>
        <joint name="pitch" type="hinge" axis="0 1 0" pos="{-SL / 2 * mm:.5f} 0 {zb * mm:.5f}" range="-3 3" limited="true"/>
        <joint name="roll" type="hinge" axis="1 0 0" pos="{-SL / 2 * mm:.5f} 0 {zb * mm:.5f}" range="-3 3" limited="true"/>
        {sled_in}
        {chr(10).join(sled)}
        <site name="grooveN" pos="{P["SEAT_X"] * mm:.5f} {-sy * mm:.5f} {P["SEAT_Z"] * mm:.5f}"/><site name="grooveP" pos="{P["SEAT_X"] * mm:.5f} {sy * mm:.5f} {P["SEAT_Z"] * mm:.5f}"/>
      </body>
      <body name="lever" pos="{f3(lp * mm)}">
        <joint name="lever" type="hinge" axis="0 -1 0" armature="{S.SERVO['J']}" damping="0.001"/>
        {lever_in}
        {lever}
      </body>
      <body name="sear" pos="{px * mm:.5f} 0 {pz * mm:.5f}">
        <joint name="sear" type="hinge" axis="0 1 0" armature="1e-7" damping="2e-5" range="0 30" limited="true" solreflimit="0.001 1" stiffness="{P["SEAR_SPRING_K"]}" springref="{-math.degrees(P["SEAR_SPRING_NMM"] * 1e-3 / P["SEAR_SPRING_K"]):.3f}"/>
        {sear_in}
        {sear}
      </body>
      {bump}
      <site name="hookN" pos="{P["HOOK_X"] * mm:.5f} {(-sy + P.get("HOOK_DY", 0.0)) * mm:.5f} {P["HOOK_Z"] * mm:.5f}"/><site name="hookP" pos="{P["HOOK_X"] * mm:.5f} {(sy + P.get("HOOK_DY", 0.0)) * mm:.5f} {P["HOOK_Z"] * mm:.5f}"/>
      <site name="muzzle" pos="{xm * mm:.5f} 0 0"/><site name="axis" pos="{f3(ax)}"/>
    </body>
    {balls}
  </worldbody>
  <actuator><motor name="lever" joint="lever"/></actuator>
</mujoco>"""
    return xml

def default_mass(P):
    """CAD 질량 파일이 없을 때 어림값(썰매 8 g)."""
    return dict(sled=dict(mass=0.008, com=[-24.0, 0.0, -4.0], inertia=[5.5e-6, 3.0e-6, 7.5e-6]),
                lever=dict(mass=0.008, com=[10.0, 31.0, 14.0], inertia=[2e-6, 3e-6, 2e-6]),
                sear=dict(mass=0.006, com=[30.0, 12.0, -6.0], inertia=[1e-6, 6e-6, 6e-6]),
                static=dict(mass=S.MP["static"]["mass"], com=(np.array(S.MP["static"]["com"]) * 1000).tolist(), inertia=S.MP["static"]["inertia"]))

def load_mass(P):
    M = default_mass(P)
    if os.path.exists(MASS_F):
        M.update(json.load(open(MASS_F)))
    return M

def run_one(r, n_balls=1, theta=15.0, record=False, **over):
    P = dict(P0); P.update({k: v for k, v in over.items() if k in P0 or k in ("BUMP_ZETA", "HOOK_DY", "BUMP_MASS_G", "PRONG_BOTH")})
    M = load_mass(P)
    if "sled_g" in over:
        f = over["sled_g"] / 1000 / M["sled"]["mass"]; M["sled"] = dict(mass=over["sled_g"] / 1000, com=M["sled"]["com"], inertia=[i * f for i in M["sled"]["inertia"]])
    xml = build_xml(P, theta, n_balls, r["ball_d"] / 2000, r["ball_m"], r["mu"], S.MOUNT_K * r["mount"], M)
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    lid = m.body("launcher").id; pid = m.body("plunger").id; sid = m.body("sear").id
    Rl = d.xmat[lid].reshape(3, 3).copy(); Ol = d.xpos[lid].copy()
    W = lambda p_: Ol + Rl @ (np.asarray(p_) * mm)
    bid = [m.body(f"ball{i}").id for i in range(n_balls)]
    badr = [m.jnt_qposadr[m.body_jntadr[b]] for b in bid]; bdof = [m.jnt_dofadr[m.body_jntadr[b]] for b in bid]
    for i in range(n_balls):
        d.qpos[badr[i]:badr[i] + 3] = W((P["PORT_CX"] + r["drop_x"] * 0.4, r["drop_y"], P["FIN_TOP"] + 20.6 + 40.6 * i)); d.qpos[badr[i] + 3:badr[i] + 7] = (1, 0, 0, 0)
    jn = ("tilt", "yawm", "slide", "lever", "sear", "yaw", "pitch", "roll", "py", "pz", "bump1", "bump-1")
    qa = {n: m.jnt_qposadr[m.joint(n).id] for n in jn}; va = {n: m.jnt_dofadr[m.joint(n).id] for n in jn}
    act = m.actuator("lever").id
    site = {n: m.site(n).id for n in ("grooveN", "grooveP", "hookN", "hookP", "muzzle", "axis")}
    lev = S.Servo(S.SERVO, r["tau_s"], r["w_s"])
    kscale = over.get("k_scale", 1.0)
    kL, kR = S.K_LOOP * kscale * r["kL"], S.K_LOOP * kscale * r["kR"]
    dfree = [P["BAND_FREE"] * mm + r["preL"] * mm, P["BAND_FREE"] * mm + r["preR"] * mm]
    q_trip = math.radians(P["LEVER_TRIP_DEG"]); q_cock = math.radians(P["LEVER_COCK_DEG"] + r["cock_off"])
    t_cock = 0.30; t_ret = t_cock + abs(q_cock) / math.radians(300) + 1.0
    t_fire = t_ret + abs(q_cock) / math.radians(150) + 0.30
    lever_cmd = 0.0; prev = [0.0, 0.0]; band_peak = 0.0
    res = dict(variant="v3", n_balls=n_balls, **r)
    muz = P["X_MUZ"] * mm; fired = False; t_end = t_fire + 0.25
    ball_at_fire = None
    pin_hold = []; yaw_hold = []; pitch_hold = []; yaw_cock_max = 0.0; trip_finger = 0.0; trip_t = None; sear_open = 0.0
    cock_peak = 0.0; rel_y_max = 0.0; bump_max = 0.0; hard_peak = 0.0; rel_state = None; sled_vmax = 0.0; ball2_min = None
    peg_g = m.geom("peg").id; tail_g = m.geom("tail").id
    hard = {m.geom("hard1").id, m.geom("hard-1").id}; wings = {m.geom("wing1").id, m.geom("wing-1").id}
    f6 = np.zeros(6)
    rec = [] if record else None
    while d.time < t_end:
        t = d.time
        if t < t_cock: tgt = 0.0
        elif t < t_ret: tgt = q_cock
        elif t < t_fire: tgt = 0.0
        else: tgt = q_trip
        rate = math.radians(300 if (t_cock <= t < t_ret or t >= t_fire) else 150)
        step = rate * DT
        lever_cmd += max(-step, min(step, tgt - lever_cmd))
        d.ctrl[act] = lev.torque(d.qpos[qa["lever"]], d.qvel[va["lever"]], lever_cmd)
        if t_cock <= t < t_ret: cock_peak = max(cock_peak, abs(d.ctrl[act]) / lev.tau)
        d.qfrc_applied[:] = 0
        for n_, (g, h) in enumerate((("grooveN", "hookN"), ("grooveP", "hookP"))):
            pg_, ph_ = d.site_xpos[site[g]].copy(), d.site_xpos[site[h]].copy()
            v_ = ph_ - pg_; L_ = np.linalg.norm(v_)
            F = max(0.0, (kL, kR)[n_] * (L_ - dfree[n_]))
            if r["hyst"] and L_ < prev[n_]: F *= (1 - r["hyst"])
            prev[n_] = L_
            f = F * v_ / L_
            mujoco.mj_applyFT(m, d, f, np.zeros(3), pg_, pid, d.qfrc_applied)
            mujoco.mj_applyFT(m, d, -f, np.zeros(3), ph_, lid, d.qfrc_applied)
            band_peak = max(band_peak, F)
        mujoco.mj_step(m, d)
        xs = d.qpos[qa["slide"]] * 1000
        if t_ret + 0.6 < t < t_fire:
            pin_hold.append(xs); yaw_hold.append(math.degrees(d.qpos[qa["yaw"]])); pitch_hold.append(math.degrees(d.qpos[qa["pitch"]]))
        if t_cock <= t < t_fire:
            yaw_cock_max = max(yaw_cock_max, abs(math.degrees(d.qpos[qa["yaw"]])))
        if t >= t_fire and ball_at_fire is None:
            Rn0 = d.xmat[lid].reshape(3, 3); On0 = d.xpos[lid]
            ball_at_fire = (Rn0.T @ (d.xpos[bid[0]] - On0) * 1000).tolist()
            if n_balls > 1:
                ball2_min = float(np.linalg.norm(d.xpos[bid[1]] - d.xpos[bid[0]]) * 1000 - 2 * r["ball_d"] / 2)
        if t >= t_fire:
            vs = d.qvel[va["slide"]]
            if trip_t is None and vs > 0.05: trip_t = t - t_fire
            sled_vmax = max(sled_vmax, vs)
            if rel_state is None and trip_t is not None and xs >= -0.3:
                rel_state = dict(sled_yaw_deg=math.degrees(d.qpos[qa["yaw"]]), sled_pitch_deg=math.degrees(d.qpos[qa["pitch"]]), sled_roll_deg=math.degrees(d.qpos[qa["roll"]]),
                                 sled_py_mm=d.qpos[qa["py"]] * 1000, sled_pz_mm=d.qpos[qa["pz"]] * 1000, sled_v=float(vs), t_ms=(t - t_fire) * 1000,
                                 mount_tilt_deg=math.degrees(d.qpos[qa["tilt"]]), mount_yaw_deg=math.degrees(d.qpos[qa["yawm"]]))
            sear_open = max(sear_open, math.degrees(d.qpos[qa["sear"]]))
            bump_max = max(bump_max, d.qpos[qa["bump1"]] * 1000, d.qpos[qa["bump-1"]] * 1000)
            for c_i in range(d.ncon):
                c = d.contact[c_i]
                if (c.geom1 == peg_g and c.geom2 == tail_g) or (c.geom2 == peg_g and c.geom1 == tail_g):
                    mujoco.mj_contactForce(m, d, c_i, f6); trip_finger = max(trip_finger, abs(f6[0]))
                if (c.geom1 in hard and c.geom2 in wings) or (c.geom2 in hard and c.geom1 in wings):
                    mujoco.mj_contactForce(m, d, c_i, f6); hard_peak = max(hard_peak, abs(f6[0]))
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
                    fired = True; t_end = min(t_end, t + over.get("after", 0.03))
                    break
        if record and int(round(t / DT)) % 10 == 0:
            Rn = d.xmat[lid].reshape(3, 3); On = d.xpos[lid]
            b0 = Rn.T @ (d.xpos[bid[0]] - On) * 1000
            b1 = (Rn.T @ (d.xpos[bid[1]] - On) * 1000) if n_balls > 1 else np.zeros(3)
            rec.append((t, math.degrees(d.qpos[qa["lever"]]), xs, math.degrees(d.qpos[qa["sear"]]), b0[0], b0[2], b1[0], b1[2], d.qpos[qa["bump1"]] * 1000,
                        math.degrees(d.qpos[qa["yaw"]]), math.degrees(d.qpos[qa["pitch"]]), d.qpos[qa["pz"]] * 1000, d.ctrl[act] / lev.tau))
    ph = np.array(pin_hold) if pin_hold else np.array([np.nan])
    res.update(ball_at_fire_mm=ball_at_fire, ball2_gap_mm=ball2_min, release=rel_state, sled_vmax=round(float(sled_vmax), 4),
               plunger_yaw_hold_deg=float(np.mean(yaw_hold)) if yaw_hold else None, plunger_pitch_hold_deg=float(np.mean(pitch_hold)) if pitch_hold else None,
               plunger_yaw_cock_max_deg=round(yaw_cock_max, 3),
               pin_hold_mm=float(np.nanmean(ph)), pin_hold_drift_mm=float(np.nanmax(ph) - np.nanmin(ph)) if len(pin_hold) else None,
               held=bool(len(pin_hold) and abs(np.nanmean(ph) + P["DRAW"]) < 2.0),
               cock_peak_frac=round(cock_peak, 3), band_peak_N=round(band_peak, 2), trip_finger_N=round(trip_finger, 2),
               trip_ms=None if trip_t is None else round(trip_t * 1000, 1), sear_open_deg=round(sear_open, 1),
               bump_max_mm=round(bump_max, 2), hard_peak_N=round(hard_peak, 1), stop_peak_N=round(hard_peak, 1), mount_yaw_max_deg=round(math.degrees(rel_y_max), 4))
    res.setdefault("ok", False)
    if record: res["rec"] = rec
    return res

def parse_kv(args):
    out = {}
    for a in args:
        if "=" in a:
            k, v = a.split("=", 1)
            try: out[k] = json.loads(v)
            except Exception: out[k] = v
    return out

if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "one":
        kv = parse_kv(sys.argv[2:])
        rng = np.random.default_rng(0); r = S.draw(rng, "v3")
        r.update(kL=1, kR=1, preL=0, preR=0, ball_m=0.0027, ball_d=40.0, mu=0.35, cock_off=0, tau_s=1, w_s=1, mount=kv.pop("mount", 1.0), drop_x=0, drop_y=0, hyst=0)
        for k in list(kv):
            if k in r: r[k] = kv.pop(k)
        nb = int(kv.pop("n_balls", 1)); rec = bool(kv.pop("rec", 0))
        import time; t0 = time.time(); res = run_one(r, n_balls=nb, record=rec, **kv); print(round(time.time() - t0, 1), "s")
        if rec:
            np.save(os.path.join(D, "rec_one.npy"), np.array(res.pop("rec")))
        print(json.dumps(res, ensure_ascii=False))
    elif cmd == "run":
        n, seed, out = int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
        nb = int(sys.argv[5]) if len(sys.argv) > 5 else 1
        mode = sys.argv[6] if len(sys.argv) > 6 else "all"
        mk = float(sys.argv[7]) if len(sys.argv) > 7 else 1.0
        kv = parse_kv(sys.argv[8:])
        rng = np.random.default_rng(seed)
        with open(out, "a") as fo:
            for i in range(n):
                r = S.draw(rng, "v3") if mode == "all" else S.draw_s2s(rng, "v3")
                r["mount"] *= mk
                res = run_one(r, n_balls=nb, **kv); res["seed"] = seed; res["i"] = i; res["mode"] = mode
                fo.write(json.dumps(res) + "\n"); fo.flush()
