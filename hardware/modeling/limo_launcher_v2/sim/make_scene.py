"""MuJoCo 장면(scene_v2.xml): V2 조립 메시(LIMO 지붕 위, 15° 고정) + 총구에 공 + 불꽃 과녁(팀 장면 scene_elastic_launcher.xml 의 과녁 값 그대로).
공의 처음 속도는 keyframe 'shot' 의 qvel(몬테카를로 평균 총구 상태) — 뷰어에서 keyframe 'shot' 을 불러 재생하면 쏜다.
사용: python make_scene.py <analysis.json> <out_dir>   → out_dir/scene_v2.xml, 끝에 머리 없이 한 번 돌려 맞음·넘어짐 확인"""
import sys, json, math, os
import numpy as np, mujoco

A = json.load(open(sys.argv[1])); OUT = sys.argv[2]
mm = 0.001
PIV_ROOF = np.array([-25.0, 0.0, 62.0]) * mm          # 발사대 기준점(옛 상하 회전축) — 지붕 좌표
ROOF_IN_WORLD = np.array([-14.9 * mm, 0.0, 0.1405])    # 지붕 원점: base_link(원점) 14.9 mm 뒤, 바닥 위 140.5 mm (원본 sim_full.py)
PIV_W = ROOF_IN_WORLD + PIV_ROOF
PIVOT_H_MEAS = 0.210                                   # 실측 축 높이(2026-11-20) — CAD 는 0.2025. 장면은 실측에 맞춰 7.5 mm 올림
lift = PIVOT_H_MEAS - PIV_W[2]
st = A["exit_mean"]                                    # pos(회전축 기준, 실측 높이 기준 아님), vel, omega
D = A["D_m"]
ball_p = PIV_W + np.array([0, 0, lift]) + np.array(st["pos"])
meshes = ["body", "mount", "sear", "plunger", "pin", "rsP", "rsN", "rl", "p8", "p6", "lever", "servo", "stub", "spinP", "spinN"]
cols = dict(body="0.80 0.82 0.85 1", mount="0.35 0.38 0.42 1", sear="0.20 0.45 0.85 1", plunger="0.95 0.55 0.15 1", pin="0.3 0.3 0.3 1",
            rsP="0.1 0.7 0.3 1", rsN="0.1 0.7 0.3 1", rl="0.1 0.7 0.3 1", p8="0.9 0.2 0.2 1", p6="0.9 0.2 0.2 1",
            lever="0.85 0.2 0.6 1", servo="0.12 0.12 0.14 1", stub="0.9 0.2 0.2 1", spinP="0.9 0.2 0.2 1", spinN="0.9 0.2 0.2 1")
tx = PIV_W[0] + D
xml = f"""<mujoco model="launcher_v2_scene">
  <!-- 탁구공 발사대 V2 (3d-modeling/limo_launcher_v2). 메시는 build_v2.py 가 낸 조립 자세 STL(지붕 좌표, mm).
       공 처음 속도 = 몬테카를로 V2 '발마다 바뀌는 것만' 평균 총구 상태 (keyframe shot). 과녁 = 팀 scene_elastic_launcher.xml 과 같은 값.
       회전축 높이는 실측 0.210 m 에 맞춰 발사대 전체를 {lift*1000:.1f} mm 올렸다(CAD 0.2025 와 실측 차이, 원인 미확인 — URDF 주석과 같음). -->
  <compiler angle="degree"/>
  <option timestep="0.0005" gravity="0 0 -9.81" density="1.204" viscosity="1.8e-5" integrator="implicitfast"/>
  <visual><global azimuth="120" elevation="-15"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" width="512" height="512" rgb1="0.84 0.85 0.86" rgb2="0.67 0.70 0.74"/>
    <material name="floor" texture="grid" texrepeat="6 6"/>
{chr(10).join(f'    <mesh name="{m}" file="meshes/asm_{m}.stl" scale="0.001 0.001 0.001"/>' for m in meshes)}
  </asset>
  <worldbody>
    <light pos="0 -2 3" dir="0 0 -1" diffuse="0.9 0.9 0.9"/>
    <geom name="ground" type="plane" size="5 5 0.1" material="floor" friction="1.2 0.1 0.01"/>
    <!-- LIMO 몸통 대신 상자(지붕 윗면 0.1405 m). 실제 메시는 AgileX limo_description -->
    <geom name="limo_box" type="box" pos="0 0 0.07" size="0.161 0.095 0.0705" rgba="0.18 0.2 0.23 1" contype="0" conaffinity="0"/>
    <body name="launcher_v2" pos="{ROOF_IN_WORLD[0]:.5f} 0 {ROOF_IN_WORLD[2] + lift:.5f}">
{chr(10).join(f'      <geom type="mesh" mesh="{m}" rgba="{cols[m]}" contype="0" conaffinity="0" density="0"/>' for m in meshes)}
    </body>
    <body name="ball" pos="{ball_p[0]:.5f} {ball_p[1]:.5f} {ball_p[2]:.5f}">
      <freejoint name="ball_free"/>
      <geom name="ball_geom" type="sphere" size="0.020" mass="0.0027" rgba="0.96 0.97 0.98 1" friction="0.8 0.01 0.001" condim="1"
            fluidshape="ellipsoid" fluidcoef="0.225 0.25 1.5 1.0 0.1"/>
    </body>
    <!-- 불꽃 과녁: 받침 축 높이 61 mm, 몸통 65~145 mm·폭 73, 위 갈래 145~165 mm·폭 47, 불꽃 20.4 g(잠정) + 복원 추 39.19 g -->
    <body name="fire_target" pos="{tx:.4f} 0 0.061">
      <joint name="target_hinge" type="hinge" axis="0 1 0" limited="true" range="-115 115" damping="0.00015" frictionloss="0.000001"/>
      <geom name="target_hitbox" type="box" pos="0 0 0.044" size="0.003 0.0365 0.040" mass="0" rgba="0.91 0.20 0.12 1" friction="1 0.1 0.01" condim="1"/>
      <geom name="target_hitbox_upper" type="box" pos="0 0 0.094" size="0.003 0.0237 0.010" mass="0" rgba="0.95 0.45 0.12 1" friction="1 0.1 0.01" condim="1"/>
      <geom name="target_flame_mass" type="box" pos="0 0 0.0389" size="0.003 0.035 0.060" mass="0.0204" rgba="0 0 0 0" contype="0" conaffinity="0"/>
      <geom name="target_counterweight" type="box" pos="0 0 -0.0339" size="0.020 0.025 0.014" mass="0.03919" rgba="0.26 0.29 0.33 1" contype="0" conaffinity="0"/>
    </body>
    <camera name="side" pos="{(PIV_W[0] + tx) / 2:.3f} -1.6 0.35" xyaxes="1 0 0 0 0.2 1"/>
  </worldbody>
  <keyframe>
    <key name="shot" qpos="{ball_p[0]:.5f} {ball_p[1]:.5f} {ball_p[2]:.5f} 1 0 0 0 0"
         qvel="{st['vel'][0]:.4f} {st['vel'][1]:.4f} {st['vel'][2]:.4f} {st['omega'][0]:.3f} {st['omega'][1]:.3f} {st['omega'][2]:.3f} 0"/>
  </keyframe>
</mujoco>
"""
os.makedirs(OUT, exist_ok=True)
p = os.path.join(OUT, "scene_v2.xml"); open(p, "w").write(xml)
m = mujoco.MjModel.from_xml_path(p); d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, m.key("shot").id)
# freejoint 각속도는 몸 좌표 — 처음 자세가 단위라 세계와 같다
hid = m.joint("target_hinge").id; tilt = 0.0; contact_t = None; contact_h = None
gid = {m.geom("target_hitbox").id, m.geom("target_hitbox_upper").id}; bg = m.geom("ball_geom").id
while d.time < 2.5:
    mujoco.mj_step(m, d)
    tilt = max(tilt, abs(math.degrees(d.qpos[m.jnt_qposadr[hid]])))
    if contact_t is None:
        for i in range(d.ncon):
            c = d.contact[i]
            if (c.geom1 == bg and c.geom2 in gid) or (c.geom2 == bg and c.geom1 in gid):
                contact_t = d.time; contact_h = float(d.xpos[m.body("ball").id][2])
res = dict(D_m=D, contact_t=contact_t, contact_height_m=contact_h, max_tilt_deg=round(tilt, 1), toppled=tilt >= 45.0)
json.dump(res, open(os.path.join(OUT, "scene_check.json"), "w"), indent=1)
print(res)
