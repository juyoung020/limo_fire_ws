"""조준용 값(aim/launcher_v3.yaml) — sim/results.json(몬테카를로 "V3" = 발마다 300 발, 받침 3 배)에서 뽑는다.
형식은 V2.1 의 aim/launcher_v2.yaml(limo_fire_ws launcher-sim-backup 브랜치 config/launcher/ 형식)과 같다. 사용: python tools/make_aim.py"""
import os, json, math
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R = json.load(open(os.path.join(ROOT, "sim", "results.json"), encoding="utf-8"))
P = json.load(open(os.path.join(ROOT, "cad", "v3_params.json"), encoding="utf-8"))
v3, cur, v21 = R["V3"], R["원본"], R["V2.1"]; v5 = R.get("V3 공 5", v3); va = R.get("V3 모든 요인", v3)
mz = (P["X_MUZ"] - P["AX"][0]) / 1000, (0 - P["AX"][1]) / 1000
txt = f"""# 탁구공 발사대 V3 — 조준용 값 (limo_fire_ws launcher-sim-backup 브랜치 config/launcher/ 형식: launcher.yaml + balls/<공>.yaml 을 한 파일에)
# 출처: 3d-modeling/limo_launcher_v3 MuJoCo 몬테카를로 "V3" = 썰매 망치·V 길·가운데 걸쇠·PLA 완충·고정 15° 일체 받침(받침 강성 3 배 가정),
#       한 번 맞춘 뒤 발마다 바뀌는 것만, 300 발 (sim/results.json·results.md). 같은 조건의 원본·V2.1 값을 주석에 같이 적었다.
# 모든 값은 시뮬 잠정 — 실물 초속(폰 240 fps)·탄착 판 10 발 x 3 거리로 다시 정한다(README "실물 시험").
launcher:
  # 발사대 각: 몸통과 한 덩어리인 15° 고정 받침. 각도 서보 없음
  pitch_deg: {P["PITCH"]:.1f}
  # 실제로 공이 나가는 각(쏠 때 반동 포함) 평균·1σ — 탄도 계산은 pitch_deg 대신 이 값을 쓴다 (원본 {cur["elev_mean"]:.2f} ± {cur["elev_sd"]:.2f}, V2.1 {v21["elev_mean"]:.2f} ± {v21["elev_sd"]:.2f})
  exit_pitch_deg: {v3["elev_mean"]:.2f}
  exit_pitch_sigma_deg: {v3["elev_sd"]:.2f}
  # 바닥–기준점(옛 상하 회전축, 지붕 좌표 x {P["X_AX"]:.0f}·z {P["H_AX"]:.0f} mm) 높이: 실물 실측 2026-11-20 값 그대로(받침이 같은 자리·같은 높이)
  pivot_height_m: 0.210
  # 총구 = 기준점에서 발사대 자기 좌표 (앞 {mz[0] * 1000:.1f}, 0, 위 {mz[1] * 1000:.1f}) mm — 원본 실물(v4 몸통, 총구 x 22)과 같은 자리·같은 선
  muzzle_offset_m: [{mz[0]:.4f}, 0.0, {mz[1]:.4f}]
  # 좌우: 고무줄·걸쇠·완충이 좌우 대칭이라 평균 치우침이 거의 없다(원본 {cur["yaw_mean"]:+.2f}°, V2.1 {v21["yaw_mean"]:+.2f}°) — 조준 노드 aim_yaw_bias_deg 는 0 에서 시작
  exit_yaw_bias_deg: {v3["yaw_mean"]:.2f}
  yaw_sigma_deg: {v3["yaw_sd"]:.2f}          # 공 통에 5 개면 {v5["yaw_sd"]:.2f}
  pitch_sigma_deg: {v3["elev_sd"]:.2f}        # 공 통에 5 개면 {v5["elev_sd"]:.2f}
ball_yellow:
  diameter_m: 0.040
  mass_kg: 0.0027
  drag_coefficient: 0.45
  speed_mps: {v3["speed_mean"]:.2f}          # 시뮬 평균(같은 조건 원본 {cur["speed_mean"]:.2f}, V2.1 {v21["speed_mean"]:.2f}). 공 통에 5 개면 {v5["speed_mean"]:.2f}
  speed_sigma_mps: {v3["speed_sd"]:.3f}   # 발마다(고무 이력 0~5 %·마찰 0.32~0.38·공 공차·서보 전원) — 원본 {cur["speed_sd"]:.3f}, V2.1 {v21["speed_sd"]:.3f}. 고무줄·받침까지 바뀌면 {va["speed_sd"]:.3f}
  backspin_rps: {v3["backspin_mean_rps"]:.2f}
aim:
  # 넘어뜨림 띠(0.152~0.161 m) 가운데가 맞는 회전축–과녁 수평 거리(시뮬 평균 발, 공 가운데 높이 기준). 원본 {cur["D_m"]:.2f}, V2.1 {v21["D_m"]:.2f}
  stop_distance_m: {v3["D_m"]:.2f}
  # 그 거리에서 발마다 흩어짐(1σ): 높이 {100 * v3["h_sd"]:.2f} cm · 좌우 {100 * v3["y_sd"]:.2f} cm, 좌우 평균 {100 * v3["y_mean"]:+.2f} cm  (원본 높이 {100 * cur["h_sd"]:.2f} · 좌우 {100 * cur["y_sd"]:.2f} · 평균 {100 * cur["y_mean"]:+.2f})
  height_sigma_m: {v3["h_sd"]:.4f}
  lateral_sigma_m: {v3["y_sd"]:.4f}
  lateral_bias_m: {v3["y_mean"]:.4f}
servo:                    # 레버(DS3218) 각 — 쉼(발사 준비) 자리 기준, + = 장전 쪽. 펌웨어의 절대 각은 혼을 끼운 눈금에 맞춰 더한다
  park_deg: 0.0           # 쉼: 갈래가 앞으로 {P["LEVER_PARK_DEG"]:.0f}° 기운 자리(갈래 끝이 공·썰매 길 아래)
  cock_deg: {P["LEVER_COCK_DEG"]:.1f}         # 장전 끝(원본 66.0 보다 {P["LEVER_COCK_DEG"] - 66.0:.1f}° 더 돈다 — 펌웨어 값 바꿔야 함). 썰매 앞면이 공 떨어지는 구멍 뒤끝보다 {P["OVER_MARGIN"]:.0f} mm 뒤
  fire_deg: {P["LEVER_TRIP_DEG"]:.1f}        # 발사: 못이 걸쇠 꼬리를 눌러 8° 내림(풀리는 각 5.75°). 원본은 -25.0(몸통에 닿음) — V3 은 -29.5° 에 멈춤 턱
  cock_hold_s: 1.0        # 장전 끝에서 버티는 시간(공이 떨어져 앉는 시간) — 시뮬 시간표와 같음
  return_rate_dps: 150    # 장전 뒤 쉼 자리로 돌아오는 빠르기(썰매가 걸쇠에 걸릴 때 충격을 줄임)
band:
  hook: normal            # 몸통 걸이 두 자리: normal(x {P["HOOK_X"]:.1f}, 쉴 때 {P["BAND_SLACK"]:.0f} mm 느슨) / strong(x {P["HOOK_X_STRONG"]:.1f}, {P["HOOK_X_STRONG"] - P["HOOK_X"] - P["BAND_SLACK"]:.0f} mm 당겨짐) — 위 값은 normal 기준
  loop_free_mm: {2 * P["BAND_FREE_PIN"] + math.pi * 6:.2f}     # 가정한 고무줄 고리 길이(유니아트 4 cm, 원본 v4 설계값과 같은 고리)
  k_loop_N_per_m: 78.0
"""
os.makedirs(os.path.join(ROOT, "aim"), exist_ok=True)
open(os.path.join(ROOT, "aim", "launcher_v3.yaml"), "w", encoding="utf-8").write(txt)
print(txt)
