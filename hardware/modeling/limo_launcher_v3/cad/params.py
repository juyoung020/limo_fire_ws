"""탁구공 발사대 V3 치수 — 하나뿐인 원본. 실행하면 cad/v3_params.json 을 쓴다(CAD build_v3.py 와 시뮬 sim/sim_v3.py 가 같이 읽음).

좌표(발사대 자기 좌표, mm): x = 공 가운데 선(발사 방향), y = 왼쪽, z = 위(총신에 수직). 원점 = 쉴 때(완충 첫 닿음) 썰매 앞면.
발사대 → 지붕 좌표: 원본과 같은 자세(회전축 AX 를 지붕 (X_AX, H_AX) 에, 15° 들림) → 총구 선이 원본 실물과 같다.
"""
import json, math, os

P = dict(
    # ---- 공 길(총신 단면) ----
    R_BALL=20.0,
    V_DIST=20.0,          # 아래 45° 두 면 ↔ 가운데 선 거리 = 공 반지름(공이 두 면에 앉으면 가운데가 x 축)
    UP_DIST=21.6, SIDE=21.6, ROOF=27.5,     # 위 45° 면·옆벽: 공 지름 방향 틈 1.6(저장소 규칙 공 ↔ 통로 한쪽 0.8). 천장은 뾰족 지붕(평평한 곳 폭 6)이라 서포트 없음
    FLOOR=-22.5,          # 바닥(공 밑 2.5 띄움)
    WALL_OUT=27.0,        # 옆벽 바깥 |y|
    X_MUZ=22.0,           # 총구(원본과 같음): 공이 떨어져 나가는 자리(공 가운데 x 20) 바로 앞 — 길게 하면 흩어짐이 커졌다(시뮬)
    # ---- 썰매(망치) 길 ----
    SLOT_Z=[-10.8, -5.2],     # 옆벽 홈(썰매 날·날개가 지나감). 썰매 판 z -10.5 ~ -5.5 → 위아래 틈 0.3
    SLOT_X_END=-16.0,         # 뚫린 홈 앞끝 = 마지막 멈춤(완충이 14 mm 눌린 뒤 — 완충 다리끼리 닿기 전)
    GROOVE_Y=24.3,            # 앞쪽 막힌 홈 깊이(|y|)
    CH_HW=12.9,               # 총신 밑 가운데 길(걸쇠·레버) 반폭. 공이 닿는 줄 |y| 14.14 보다 1.24 안쪽
    CH_X=[-104.5, 0.0],       # 바닥이 트인 x 범위
    CH_FRONT=11.0,            # 가운데 길(바닥 아래) 앞끝 = 레버가 발사 각을 넘으면 닿는 멈춤
    # ---- 공 통 ----
    PORT_R=20.8, STUB_R=22.4, STUB_TOP=44.0,
    # ---- 썰매 ----
    SLED_L=48.0, PLATE_Z=[-10.5, -5.5],
    RUN_Y=[19.4, 23.9], LAND_Y=21.35, LAND_Z=[-5.5, -2.5], PAD_LEN=9.0,
    BAR_X=[-35.0, -30.0],                 # 가로대(날개까지 한 몸)
    BRIDGE_HW=4.5, BRIDGE_Z=[-7.7, -5.5], # 걸쇠가 거는 가운데 다리(가로대 가운데 얇은 곳)
    STRINGER_Y=[5.7, 8.4], FIN_Y=[7.4, 8.4], FACE_HW=8.4, FACE_T=2.0,
    FIN_TOP=20.0, FIN_FLAT=8.0, FIN_FLAT_DROP=0.8, FIN_RAMP_END=-30.0, FIN_REAR_Z=0.0,
    PUSH_Y=[8.9, 13.0],                   # 레버 갈래가 미는 가로대 앞면
    BUMP_Y=[28.5, 38.5],                  # 완충이 받는 날개 앞면
    SEAT_Y=[43.5, 47.5], WING_Y=48.5,     # 고무줄 자리(날개 끝에서 앞으로 뻗은 기둥)·끝
    SEAT_Z=-5.5,                          # 고무줄 힘이 걸리는 높이(기둥 가운데)
    HOOK_X=10.5,                          # 몸통 고무줄 걸이(완충 주머니 덩어리 바깥 면)
    BAND_FREE_PIN=31.7,                   # 고무줄(유니아트 4 cm) 자유 길이 — 원본 v4 설계값: Ø6 핀 두 개의 가운데 사이 거리(K 78 N/m). 고리 길이 = 2 x 31.7 + π x 6 = 82.25
    BAND_WRAP=24.05,                      # V3 의 썰매 기둥(4 x 10)·몸통 걸이(용골 달린 Ø6)를 감싸는 몫 = 고리 둘레 - 2 x 가운데 거리 (cad/build_v3.band_loop_len 로 잼; check_v3 가 대조)
    BAND_SLACK=2.0,                       # 쉴 때 고무줄이 이만큼 느슨(완충에 닿기 2 mm 앞에서 힘 0 → 공이 떨어지는 속도가 완충 자리에 둔감)
    HOOK_Z=-6.5,
    # ---- 당김·넘김 ----
    DRAW=39.0,            # 걸린 자리(썰매 앞면 x)
    OVER=22.0,            # 넘김: 공이 떨어지려면 앞면이 구멍 뒤끝보다 뒤 → 걸릴 때는 22 앞으로 나와 위 공(탄창)을 썰매 윗면이 받는다
    OVER_MARGIN=5.0,      # 장전 각 ±2°(≈ 2.2 mm) + 서보가 고무줄을 버티며 처지는 각(≈ 2°) 를 덮는 여유
    # ---- 레버(DS3218, 총신 아래) ----
    LEVER_H=50.0,         # 축 ↔ 미는 점 높이(원본 48)
    PIV_BIAS=3.0,         # 축을 뒤로 옮기는 양(장전 끝에서 갈래가 더 곧게 → 서보 토크↓, 대신 처음 미는 각↑)
    PRONG_Y=[9.2, 12.4], PRONG_W=9.0,
    LEVER_PARK_DEG=57.0,  # 쉴(발사 준비) 때 갈래 기울기(앞으로) — 갈래 끝이 공·썰매 길 아래
    LEVER_TRIP_DEG=-24.0, # 발사: 더 앞으로
    PEG_ANG=80.0, PEG_RADIUS=34.0, PEG_RAD=3.0, PEG_Y=[-3.0, 9.2],
    # ---- 걸쇠 ----
    SEAR_PIV=[-103.0, -17.0], SEAR_HW=3.0, TOOTH_TIP=2.0, TOOTH_BASE=4.5, RAMP_DEG=40.0,
    SEAR_SPRING_NMM=5.0, SEAR_SPRING_K=0.09,     # 판 용수철(두께 1.35·길이 약 45·예압 1.5 mm)이 걸쇠 축 둘레에 주는 값
    # ---- 완충(PLA 굽이 용수철, 양쪽) ----
    BUMP_K=1410.0, BUMP_TRAVEL=14.0, BUMP_MASS_G=3.1,   # 한쪽 강성(N/m)·움직이는 몫 질량 = sim/bumper_fem2d.py 결과, 눌림 한계 = 마지막 멈춤(다리끼리는 14.6 에서 닿음)
    # ---- 받침 자세(원본 build_cradle.py 와 같음) ----
    AX=[-40.0, -45.0], X_AX=-25.0, H_AX=62.0, PITCH=15.0,
)

def derive(P):
    P = dict(P)
    back = P["DRAW"] + P["OVER"]                                 # 공이 떨어지는 썰매 자리(앞면 x = -back)
    P["PORT_CX"] = round(-back + 0.5 + P["PORT_R"], 3)           # 구멍 뒤끝이 앞면보다 0.5 앞
    P["BACK_MAX"] = back + P["OVER_MARGIN"]                      # 장전 명령 자리
    P["X_REAR"] = -math.ceil(P["SLED_L"] + P["BACK_MAX"] + 2.5 + 2.0)
    P["BAND_FREE"] = round((2 * P["BAND_FREE_PIN"] + math.pi * 6.0 - P["BAND_WRAP"]) / 2, 3)   # V3 걸이 모양에서 힘이 0 이 되는 가운데 사이 거리(29.10) — 시뮬도 이 값
    P["SEAT_X"] = round(P["HOOK_X"] - P["BAND_FREE"] + P["BAND_SLACK"], 3)     # 썰매 쪽 기둥 가운데(쉴 때)
    P["HOOK_X_STRONG"] = P["HOOK_X"] + 9.0     # 세게 쏘는 자리(고무줄을 9 mm 더 당겨 검). 두 걸이 사이 3 mm — 앞 걸이에 건 고무줄이 지나갈 틈
    # 레버 축: 미는 점(가로대 앞-아래 모서리, 둥근 막대 r 2.5 로 어림)이 쉴 때 -30, 장전 때 -30 - BACK_MAX 를 좌우 같은 각으로
    zc = (P["PLATE_Z"][0] + P["PLATE_Z"][1]) / 2; xb = (P["BAR_X"][0] + P["BAR_X"][1]) / 2
    x0, x1 = P["BAR_X"][1], P["BAR_X"][1] - P["BACK_MAX"] - 2.2
    px = round((x0 + x1) / 2 - P["PIV_BIAS"], 2); pz = zc - P["LEVER_H"]
    P["LEVER_PIV"] = [px, pz]
    phi_max = max(math.atan2(x0 - px, P["LEVER_H"]), math.atan2(px - x1, P["LEVER_H"]))
    P["LEVER_R"] = math.ceil(P["LEVER_H"] / math.cos(phi_max + math.radians(2.5)) + P["PRONG_W"] / 2 + 3.0)    # 갈래 끝 둥근 곳에 닿지 않게
    dx = (xb - P["BACK_MAX"]) - px
    phi = -(math.atan2(-dx, P["LEVER_H"]) - math.asin(2.5 / math.hypot(dx, P["LEVER_H"])))
    P["LEVER_COCK_DEG"] = round(P["LEVER_PARK_DEG"] - math.degrees(phi), 1)
    a = math.radians(P["PEG_ANG"])
    P["PEG_R"] = [round(P["PEG_RADIUS"] * math.sin(a), 3), round(P["PEG_RADIUS"] * math.cos(a), 3)]
    # 걸쇠 꼬리 윗면 줄: 걸쇠 축 위 2 mm 점 A → 레버 못 밑 0.6 mm 를 스치는 줄(못 가운데에서 줄까지 PEG_RAD + 0.6). 끝은 못보다 12 mm 더 앞
    sx, sz = P["SEAR_PIV"]; cx, cz = px + P["PEG_R"][0], pz + P["PEG_R"][1]; rr = P["PEG_RAD"] + 0.6
    tv = (cx - sx, cz - sz)
    for _ in range(8):
        L = math.hypot(*tv); tv = (tv[0] / L, tv[1] / L); tn = (-tv[1], tv[0])
        A = (sx + tn[0] * 2.0, sz + tn[1] * 2.0); Q = (cx - tn[0] * rr, cz - tn[1] * rr); tv = (Q[0] - A[0], Q[1] - A[1])
    L = math.hypot(*tv); tv = (tv[0] / L, tv[1] / L)
    P["TAIL_A"] = [round(A[0], 3), round(A[1], 3)]; P["TAIL_Q"] = [round(Q[0], 3), round(Q[1], 3)]
    P["TAIL_B"] = [round(Q[0] + tv[0] * 12.0, 3), round(Q[1] + tv[1] * 12.0, 3)]
    return P

if __name__ == "__main__":
    D = os.path.dirname(os.path.abspath(__file__))
    out = derive(P)
    json.dump(out, open(os.path.join(D, "v3_params.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print({k: out[k] for k in ("PORT_CX", "BACK_MAX", "X_REAR", "HOOK_X", "LEVER_PIV", "LEVER_R", "LEVER_COCK_DEG", "PEG_R")})
