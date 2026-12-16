# limo_fire_hardware — 탁구공 발사대 접근·좌우 조준·발사 터미널

표적 탐지 → 정지 거리 후보 검사 → Nav2 접근 → 차체 좌우 정렬 → (거리가 밖이면) 짧은 직진으로 거리 맞춤 → 정지·재탐지 → (선택) 장전+발사 한 번.
**발사대 각은 기구로 15° 고정**이다(2026-11-20 각도 서보를 뗌). 그래서 상하 조준은 없고, 맞추는 것은 **정지 거리와 좌우**뿐이다.

- 실물 데모 실행 순서: [REAL_FIRE_TEST.md](REAL_FIRE_TEST.md)
- 장착값 확인·무장전 조준 시험: [REAL_AIM_TEST.md](REAL_AIM_TEST.md)
- 발사대 시리얼은 **ESP32 다리 하나만** 연다 — 센서와 같은 펌웨어([firmware/limo_fire_esp32](../../../firmware/limo_fire_esp32/README.md)), 같은 포트, 921600 baud.
  발사대 ROS 인터페이스(액션 `/launcher/launch`, 서비스 `/launcher/enable`, 상태 `/launcher/state`)는 [limo_fire_esp32_bridge](../limo_fire_esp32_bridge/README.md).

예전 Python 패키지(`approach_aim.py`·`pitch_serial_bridge.py`·`launcher_control_terminal.py`·`mapper_observation_bridge.py`·`aim_learning.py`)는 2026-11-20 C++ 로 옮기며 지웠다.
상하각 명령·탄도 계산·각도 피드백·조준 학습 준비(`aim_learning`)는 각도 서보가 없어져 뺐다.

## 실행 파일

| 실행 파일 (노드) | 하는 일 |
|---|---|
| `fire_observation_bridge` (`/fire_observation_bridge`) | 물체 지도 `/perception/objects` 에서 **최근 0.5 s 안에 다시 본** `fire` 하나만 `/fire/observations`(`limo_fire_msgs/FireObservation`)로. 저장된 물체를 다시 낸 것은 새 관측으로 치지 않는다(칸 `covariance[35]` = 마지막으로 본 뒤 지난 초). 불이 여럿이면 `target_id` 로 하나를 고르게 하고 넘기지 않는다. 지도에 올라간 불은 본 지 얼마나 됐든 모두 `/fire/mapped` 로도 낸다(조준 시작용) |
| `approach_aim` (`/launcher/approach_aim`) | 요청 한 번에 한 바퀴: 접근·좌우 정렬·(auto_fire) 발사 액션 한 번 |
| `launcher_terminal` | 사람이 따로 연 창에서 `a` `r` `c` `f` `s` `x` `?` `q` |

### `/launcher/approach_aim` 입출력

| 종류 | 이름 | 형 | 뜻 |
|---|---|---|---|
| 서비스 | `~/start` | `std_srvs/Trigger` | 한 바퀴 시작. 조건이 안 되면 `success=false` + 까닭 |
| 서비스 | `~/cancel` | `std_srvs/Trigger` | 취소 — 보낸 Nav2 목표·발사 동작(다리가 `x`)을 취소하고 정지를 확인 |
| 토픽(냄) | `~/state` | `std_msgs/String`, TRANSIENT_LOCAL | `idle` `planning` `approaching` `wait_stop` `reacquiring` `aligning` `yaw_aligning` `distance_trim` `wait_shot` / 끝: `preview_ready` `aim_ready` `shot_done` `shot_rejected` `shot_unconfirmed` `failed` `cancelled` `stop_unconfirmed` |
| 토픽(냄) | `~/status` | `std_msgs/String`, TRANSIENT_LOCAL | 같은 때 한글 한 줄(`<state>: <까닭>`) |
| 토픽(냄) | `~/metrics` | `limo_fire_msgs/AimMetrics`, 5 Hz | 쏘기 전 점검(표적·리모컨 오토·주행 모드·위치·정지·costmap·발사대 TF·발사대 상태)과 지금 자리의 회전축–표적 거리·좌우 오차(보정 반영) — 운용 화면 발사 칸 |
| 토픽(냄) | `~/candidates` | `visualization_msgs/MarkerArray`, TRANSIENT_LOCAL | 정지 거리 고리 ± 허용, 이동 한도 원(5 m 이하일 때), 후보 7 개(고름 초록·막힘 빨강·안 봄 회색)와 번호·막힌 까닭 |
| 토픽(냄) | `/cmd_vel` | `geometry_msgs/Twist` | 제자리 회전 `angular.z`(`yaw_rate` 모드), 거리 맞춤 직진 `linear.x`(둘을 같이 내지 않음) |
| 액션(씀) | `/compute_path_to_pose` · `/navigate_to_pose` | Nav2 | 후보 경로 계획·접근·(nav2 모드) 좌우 정렬 |
| 액션(씀) | `/launcher/launch` | `limo_fire_msgs/action/Launch` | `auto_fire_enabled` 일 때 `SHOT` 한 번 |
| 토픽(받음) | `/fire/observations` `/fire/mapped` `/odometry/filtered` `/global_costmap/costmap` `/limo_status` `/launcher/state` · TF `map→base_link` `base_link→launcher_pivot` | | 표적(카메라로 방금 본 불, 없으면 지도의 가장 가까운 불로 시작 — 도착해 정렬할 때는 카메라로 다시 봐야 함)·정지·costmap·주행 모드·발사대 상태·위치·장착 |

`shot_done` 은 펌웨어가 장전·발사를 마쳤다는 응답이다. 공의 비행·명중은 재지 않는다.

## 빌드

```bash
source env.sh
colcon build --packages-select limo_fire_msgs limo_fire_esp32_bridge limo_fire_hardware limo_fire_description limo_fire_bringup
source install/setup.bash
```

`limo_msgs`(LIMO 상태 메시지)는 로봇의 WeGo 드라이버 작업공간에서 온다. 없는 PC 에서는 `src/external/wego_limo_pro/limo_ros2/limo_msgs` 도 같이 빌드한다.

## 준비할 값

- 장착: URDF `limo_fire_description/urdf/limo_fire.urdf.xacro` 의 `launcher_xyz`·`yaw` 한 곳. 조준은 TF `base_link → launcher_pivot` 으로 읽고, 없으면 시작을 거절한다. 2026-11-20 결정: 회전축 높이는 실측(바닥 21.0 cm), x·y·yaw 는 CAD 값.
  실물 설정 파일에서 `mount_calibrated: true` (저장소 기본 `false`).
- `desired_distance_m`: 회전축에서 표적까지 **수평 정지 거리**. 각이 15° 고정이라 이 거리가 탄착을 정한다. 기본 1.2 m 는 **잠정 예시값** — 실물 사거리 표로 정한다
  (공기저항 없는 계산으로는 3.9 m/s·15°·같은 높이에서 약 0.78 m. 실제 공은 공기저항·높이 차·옆 휨으로 다르다).
- 허용 오차: 거리 `distance_tolerance_m` ±0.05 m, 좌우 `yaw_tolerance_deg` 1.5°. 실물 불꽃 과녁의 맞힐 곳은 바닥 6.5~16.5 cm·폭 62~82 mm 라
  1.2 m 에서 좌우 ±2° 남짓, 정지 거리 1.15~1.30 m 에서만 닿는다(계산·MuJoCo, 잠정).
  Nav2 도착 허용(xy 0.25 m·각 0.25 rad ≈ 14°)이 이보다 넓어서 거리는 **거리 맞춤**, 좌우는 **제자리 회전(`yaw_rate`, 기본)** 으로 마저 맞춘다.
- 정렬 방식 `yaw_alignment_mode`: 기본 `yaw_rate`. 실물은 파랑(메카넘) 모드로 운용하므로 `/limo_status.motion_mode` 가 `2` 인 것을 본 뒤 `yaw_rate_drive_mode_verified:=true` 를 준다(안 주면 움직임 요청을 거절). `nav2` 는 Nav2 각 허용 안에서 멈춰 1.5° 를 못 맞추므로 Ackermann 일 때만.
- 이동 한도 `max_travel_m`(기본 10 m = 사실상 끔, 2026-11-24 결정. 조심할 시험은 실측 설정에서 0.6 — CLAUDE.md "한 번에 0.6 m"): 후보까지 곧은 거리 또는 Nav2 계획 경로 길이가 넘으면 그 후보를 쓰지 않는다. 모두 넘으면 "이동 한도 밖" 으로 실패 — 로봇을 표적 쪽으로 옮기거나 한도를 올린다.
- 리모컨 오토 `require_remote_auto`(기본 켬)·`remote_auto_control_mode`(1): 움직임 요청은 `/limo_status.control_mode` 가 1(SWB 위)일 때만 받는다. 수동이면 "리모컨 SWB 를 위로" 로 거절(2026-11-23 실물: 수동이면 회전 명령이 무시돼 8 s 시간 초과).
- 거리 맞춤 `distance_trim_*`: 정렬 뒤 거리가 ±0.05 m 밖이면 `/cmd_vel` `linear.x` 0.03~0.10 m/s 로 직진·후진(0.015 m 안이면 멈춤) → 다시 정렬·확인, 2 번까지. 0.35 m 넘게 어긋났거나, 발사대가 차체 앞에서 20° 넘게 틀어졌거나, 가는 길(중간·끝)의 costmap 이 막혔으면 움직이지 않고 실패. 최소 속도 0.03 m/s 는 잠정 — 실물 LIMO 가 움직이기 시작하는 속도로 다시 정한다.
- `robot_radius_m + footprint_margin_m` 은 차체 외곽을 포함해야 한다.
- 정지 거리 `desired_distance_m` 도 같은 방식: 운용 화면에서 실행 중에 바꾸고(0.5~3.0 m, 다음 조준부터) `desired_distance_store`(기본 `~/.ros/limo_fire_aim_desired_distance_m`)에 남아 다시 켜도 씀 — 괄호 사격용.
- 보정 각 `aim_yaw_bias_deg` 는 운용 화면 발사 기록 칸에서 실행 중에 바꿀 수 있고(다음 조준부터), 적용한 값은 `aim_yaw_bias_store`(기본 `~/.ros/limo_fire_aim_yaw_bias_deg`)에 남아 다시 켜도 설정 파일 값 대신 쓴다 — 설정 파일 값으로 돌아가려면 그 파일을 지운다.
- 발사 직후 공 속도: **2026-11-25 발사 기구를 바꾼 뒤 6.3 m/s** (슬로모션 영상 공 추적, 240 fps·공 지름 40 mm 가정, 한 발 — [기록](https://github.com/choejunhyeok2005/robot-programming/blob/main/docs/launch_speed_20261125/README.md)). 옛 기구는 파란 공 약 3.9 m/s, 노란 공 약 4.2 m/s(2026-11-18). 계산에는 쓰지 않고 거리 고를 때 참고만. 6.3 m/s 면 1.2 m 에선 공이 과녁 위로 넘어가고, MuJoCo(실물 크기 과녁·Cd 0.45)로 2.05~2.3 m 에서 맞으며 2.10 m 가 가장 크게 기욺(48°, 넘어지지는 않음) — 실물 시험은 실측 설정에서 `desired_distance_m: 2.10` 으로 하고, 기본값 1.2 m 는 실물 사거리를 잰 뒤 바꾼다.

기하 계산은 평면 주행을 가정한다. TF 의 차체 roll/pitch 가 `max_base_tilt_deg` 를 넘으면 멈춘다.

## 흐름과 안전 규칙

1. **시작 조건**: 지도 좌표·신뢰도 0.5 이상·1 s 안의 표적, 최근 costmap, 위치 TF, 발사대 TF, 정지한 최근 오도메트리, 경로 계획 서버. 움직임이면 + 리모컨 오토.
   움직임(`motion_enabled`)이면 + `mount_calibrated`, Nav2 이동 서버, (yaw_rate 모드) 확인된 차동·메카넘 모드, (auto_fire) 발사대 액션 서버와 발사대 상태 `ready`·`off`.
2. **후보**: 표적 둘레 정지 거리 고리 위의 자리(0°, ±15°, ±30°, ±60°)를 차례로, 차체 외곽 정사각이 costmap 빈 칸(`blocked_cost` 99 미만 — 장애물에서 로봇 반지름 안으로 들지 않음. 2026-11-24 65 에서 바꿈)인지, 회전축→표적 시선에 장애물 칸(`sight_blocked_cost` 100)이 없는지 본다(표적 앞 `sight_target_margin_m` 는 뺌). 시선을 차체용 팽창 비용으로 보면 라이다에 잡힌 표적 둘레 팽창이 시선 끝을 막아 후보가 하나도 남지 않는다. 이동 한도(`max_travel_m`) 밖 후보도 거른다. Nav2 가 그 자리까지 한도 안 길이의 경로를 만드는 첫 후보를 쓴다. 후보마다 막힌 까닭(차체 모르는 칸·장애물 가까움·시선·이동 한도·경로 없음)을 `~/candidates` 와 실패 글에 남긴다.
   경로 계획 요청은 차체를 움직이지 않으므로 취소·정지 확인에서 기다리지 않는다(2026-11-23 실물: 부하로 계획 5 s 초과 뒤 `stop_unconfirmed` 에 갇힘).
3. `motion_enabled=false` → `preview_ready` (후보 자리·yaw·회전축 값을 글로). 움직이지 않는다.
4. 접근 → 정지 확인(`stop_dwell_s`) → **다시 본 표적**으로 거리·좌우 오차 → 정렬: `yaw_rate`(기본, `/cmd_vel` 최대 0.25 rad/s, 1.5° 안이면 0, 45° 넘거나 8 s 안에 못 맞추면 0 속도 후 실패) 또는 `nav2`(두 번째 자세 목표) → 정지 → 거리가 ±0.05 m 밖이면 거리 맞춤(`distance_trim`) → 정지 → 다시 정렬 → 오차 확인.
5. `auto_fire_enabled=false` → `aim_ready`. 켜져 있으면 발사대 상태를 다시 보고 `SHOT` 한 번 → `shot_done` / `shot_rejected`(다리가 거절) / `shot_unconfirmed`(고장·시간 초과).
- 진행 중 다른 표적 ID 는 받지 않고, 고른 표적이 처음 자리에서 `target_shift_limit_m` 넘게 움직이면 취소한다.
- 취소·실패는 `cancelling` → 보낸 목표가 모두 끝나고 정지를 확인하면 `cancelled`/`failed`. 확인 못 하면 `stop_unconfirmed` 이고 그동안 새 시작을 받지 않는다.
- 끌 때(Ctrl+C) 보낸 Nav2·발사 목표를 취소하고 0 속도를 보낸 뒤 끝난다(최대 5 s 확인).
- 설정은 실행 중 바꿀 수 없다(read-only 파라미터) — 바꾸려면 다시 켠다.

`yaw_rate` 는 `ros2 topic echo /limo_status --once` 의 `motion_mode` 가 차동 `0`·메카넘 `2` 일 때만 쓴다. Ackermann `1` 은 `angular.z` 가 조향각으로 들어가 제자리 회전이 안 된다(`limo_fire_base` `/cmd_vel` 처리).

## 터미널 `launcher_terminal`

```bash
ros2 run limo_fire_hardware launcher_terminal --log /home/wego/launcher-commands.jsonl
bash tools/hardware_check/open_ros_launcher_terminal.sh   # GUI 새 창
```

| 키 | 하는 일 |
|---|---|
| `a` | 표적 찾기 → 접근·조준·장전+발사 임무 한 번. 조준 노드 `auto_fire_enabled` 가 꺼져 있으면 거절(파라미터를 읽어 확인) |
| `r` | 공 다시 넣음 확인. 자동 임무가 발사를 요청했을 수 있으면(`wait_shot` 이후, 결과 못 받음, Ctrl+C) **`r` 전에는 다음 `a` 를 거절** — 미리 쳐 둔 `a` 도 |
| `c` · `f` · `s` | 장전 · 발사 · 장전+발사 (액션 `/launcher/launch`, 진행 단계가 보임). 자동 임무 중이면 거절 |
| `x` | 레버 끔(`/launcher/enable false`). 발사대 고장 상태도 이것으로 푼다 |
| `?` · `q` | 상태 · 끝 |

- `a` 를 눌렀을 때 1 s 안에 같은 표적(같은 ID, 0.25 m 안)을 서로 다른 영상 시각으로 세 번 봤으면 바로 시작한다. 아니면 `/explore/enable` 로 탐사(`/explore/explorer`)를 켜고(상태가 `idle`·`done`·`paused` 일 때만, 이미 `running` 이면 거절), 표적을 찾으면 끄고 `idle` + 차체 정지 0.5 s 를 확인한 뒤 시작한다. `--search-timeout-s`(기본 180 s) 안에 못 찾거나 탐사가 끝나거나 멈추면(리모컨·닿음 `paused`) 발사하지 않는다. `--no-search` 는 탐사 없이 지금 보이는 표적만.
- Ctrl+C: 탐사 중이면 탐사를 끄고, 임무 중이면 `/launcher/approach_aim/cancel` 을, 수동 동작 중이면 동작 취소(다리가 `x`)를 보낸 뒤 끝난다. 응답을 못 받을 수 있으니 로봇 정지는 현장에서 확인한다.

## 소프트웨어 시험

```bash
firmware/limo_fire_esp32/test/run.sh       # 펌웨어 호스트 시험 + /tmp/launcher_host_sim 빌드 (발사대 실제 경로 시험에 필요)
colcon test --packages-select limo_fire_esp32_bridge limo_fire_hardware && colcon test-result --verbose
```

- `test_aim_geometry`: 정지 거리 후보·좌우 오차·제자리 회전 속도·거리 맞춤 속도·직진 거리 변화·costmap 외곽·시선 검사(시선 따로 기준)·물체 지도에서 불 고르기 (예전 Python 시험에서 상하·탄도 빼고 옮김).
- `test_approach_aim_ros`: 실행 파일 `approach_aim`·`launcher_terminal` 을 띄우고 시험 안의 가짜 로봇(Nav2 액션 서버·TF·costmap·오도메트리·표적·LIMO 상태)과 맞물림 —
  미리보기는 움직이지 않음, Nav2 접근+정렬 → `aim_ready`, 12° 틀어진 뒤 제자리 회전, 0.18 m 덜 가서 서면 거리 맞춤 뒤 `aim_ready`(nav2·기본 yaw_rate 각각), 거리 맞춤을 끄거나 0.5 m 덜 가면 직진 없이 실패, 확인 안 된 주행 모드 거절, 이동 중 취소 → Nav2 취소·`cancelled`,
  터미널 `a`·미리 친 `a` 거절·`r` 뒤 `a` = 발사 정확히 두 번, 자동 발사 꺼짐이면 거절,
  **터미널 `a` → 조준 → 실제 `esp32_bridge` → 펌웨어 원본(가상 시리얼)**: 레버 PWM 이 장전(≈833 µs)·발사(≈1889 µs) 자리로, 각도 서보 핀은 켜지지 않음.
- 실물 로봇·서보·공은 없다. 차체는 Nav2 목표 자리로 순간 이동한다.

## 확인한 것

- 2026-11-20 (이 PC, Humble, 실물 없음): `colcon build` 경고 0, `colcon test` gtest limo_fire_esp32_bridge 37 개 · limo_fire_hardware 30 개(계산 22 · ROS 실행 파일 8) 모두 통과, 세 번 되풀이해도 같음. 펌웨어 `test/run.sh` 통과.
- 2026-11-22 (WeGo, Humble): `colcon test` limo_fire_hardware 39 개(계산 25 · ROS 실행 파일 12) 통과. 터미널 시험 1 개가 처음 한 번 조준 노드 파라미터를 3 s 안에 못 읽어 실패했고, 다시 돌린 5 번은 통과.
- 2026-11-22 Webots(`limo_fire_world`, `fire_small`): 거리 맞춤·제자리 회전 전에는 10 번 모두 Nav2 가 0.06~0.22 m 멀리 서서 거리 검사 실패, 거리 맞춤만 넣고 nav2 정렬이면 8 번 중 1 번만 `aim_ready`(나머지 좌우 4~11°). 지금 기본값으로 8 번 모두 `aim_ready`, 회전축–표적 1.209~1.214 m, 좌우 0.6~1.3°.
  YOLO 가 시뮬 불을 잡지 못해 표적은 월드 정답 위치를 `/perception/objects` 로 넣었고, 시뮬에 없는 `/limo_status` 도 시험용으로 냈다(저장소 코드·launch 는 실물처럼 YOLO → `fire_observation_bridge` 그대로). 공 비행·명중은 재지 않았다.
- 2026-11-23 실물(WeGo, 메카넘 대신 `motion_mode` 0, 불꽃 과녁 1.2 m): YOLO `fire` 0.87~0.96 로 표적 잡음 → 접근·제자리 회전·거리 맞춤(1.142→1.185 m)·장전+발사까지 끝까지 돎.
  고친 것: `/limo_status` 시각을 1970 년으로 찍던 `limo_fire_base` 버그, 2 Hz `/limo_status` 를 0.5 s 신선도로 보던 것(`limo_status_freshness_s` 1.5), 회전이 허용 가장자리(1.2~1.5°)에 서던 것(`yaw_rate_stop_deg` 0.3).
  추가: `aim_yaw_bias_deg`(공이 휘는 양 보정, 기본 0). 실측 설정에서만 `blocked_cost` 99(65 는 장애물 둘레 팽창 66~72 에도 걸림)·`aim_yaw_bias_deg` 1.4 를 썼다(잠정).
  발사 7 발: 조준은 의도한 곳에서 1 cm 안으로 섰으나 공이 날아가며 왼쪽으로 휘고 발마다 1~수십 cm 흩어져 명중은 불안정 — 발사 기구(공 회전) 확인이 먼저. 리모컨 SWB 가 수동이면(`control_mode` 0) 회전 명령을 받지 않는다.
  ROS 실행 파일 시험은 다음 날 로봇을 끄고 돌려 14 개 중 13 개 통과·1 개 건너뜀(펌웨어 호스트 시뮬 파일이 재부팅으로 지워짐).
- 예전 Python 판의 실물 준비 기록(2026-11-19~20: Wego 센서 수신, YOLO 약 30 장/s, 표적 없음·`map` TF 없음으로 탐지 0, `wego` 사용자 `dialout` 아님, CP2102 `ttyUSB0` 은 라이다)은 [REAL_FIRE_TEST.md](REAL_FIRE_TEST.md) "예전 기록" 에 남겼다.
