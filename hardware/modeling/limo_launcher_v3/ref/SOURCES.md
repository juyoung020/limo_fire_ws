# 짝 부품 치수 — 어디서 재서 썼나

| 짝 부품 | 값 | 출처 |
|---|---|---|
| 서보 DS3218 | 몸통 40.1 x 20.1, 플랜지 길이 54.7·두께 3.2, 구멍 49.4 x 10(Ø2.6), 플랜지 위 9.5, 축 끝 14.5, 플랜지 아래 27.7, 축 치우침 10.4, 혼 반지름 10 | `limo_fire_ws` `hardware/modeling/탁구공발사대/` 의 build_launcher.py 가 서보 STEP 에서 잰 값(V2.1 `../limo_launcher_v2/blender/build_v2.py` 와 같은 값). `cad/build_v3.py` 의 `SERVO_L` |
| LIMO 몸체 | 메시 → 지붕 좌표: z 축으로 90° 돌리고 앞으로 14.9 mm, 지붕 윗면 = 메시 z 140.5. 뒤 턱은 지붕 좌표 x −72~−100·높이 최고 49.2 | `limo_fire_ws/sim/mujoco_ball_mvp/assets/limo/limo_base_visual.stl`(AgileX 메시) — `cad/check_v3.py` 가 표면 점 30 만 개로 대조 |
| 지붕 나사 구멍 | (±32.5, ±26)·(±5, ±36) Ø3.4 8 곳 | 원본 받침대 메시 `actual_launcher/roof_cradle.stl` 의 z 1.5 mm 단면에서 잼 — `cad/check_v3.json` `roof_holes` |
| 공 통 · 마개 | 소켓 안 Ø45.2(깊이 10), 통 안 Ø41.6, 길이 164.8 | 원본 `actual_launcher/print_hopper_tube.stl` · `print_hopper_cap.stl` 단면에서 잼(그대로 씀) |
| 받침 자세 | 회전축 지붕 (x −25, z 62), 15°, 총구 발사대 x 22 | 원본 build_cradle.py 의 pose 와 원본 몸통 메시(x −112~22) |
| 고무줄 | 유니아트 4 cm, 고리 하나 78 N/m, Ø6 핀 두 개 가운데 사이 31.7 mm 에서 힘 0 | 원본 v4 설계값(`sim_full.py`) — 실측 아님 |
| 탁구공 | 2.67~2.77 g, 40.00~40.55 mm | ITTF 공 규정(V2.1 `sim_mc.py` 와 같음) |

원본 메시는 저장소에 넣지 않았다(읽기만). 경로는 환경 변수 `LIMO_FIRE_WS`(기본 `~/limo_fire_ws`).
