# limo_fire_navigation

Nav2·Cartographer 파라미터(`config/`), 저장 지도(`maps/`), 연기 모드 노드(`smoke_mode`), 깊이 장애물 층 점 노드(`depth_obstacles`), 지도 초기화 노드(`map_reset`).
실행은 `limo_fire_bringup` 의 `navigation.launch.xml`·`sim.launch.xml` 이 한다.

## 연기 모드

연기 속에서 저장 지도 위를 **바퀴 오도메트리 + IMU 만으로** 움직인다. 라이다·카메라는 쓰지 않는다.

![연기 모드 창고: hold 대 wall](../../../docs/assets/smoke_warehouse_hold_vs_wall.gif)

시뮬(Webots 창고, 라이다·카메라 끔, 초음파 2 개, 12 배속). 왼쪽 기본 `hold`(바퀴 + IMU 만)는 로봇이 생각한 위치(빨강)가 실제 위치(초록)에서 조금씩 벌어지고(최대 0.29 m),
오른쪽 `wall`(초음파를 지도 벽에 맞춰 보정, 하늘색 점 = 고친 곳)은 끝까지 붙어 간다(최대 0.20 m) — [benchmarks 결과 7](../../../docs/benchmarks/README.md).

```bash
ros2 service call /smoke_mode/set std_srvs/srv/SetBool "{data: true}"    # 켬
ros2 service call /smoke_mode/set std_srvs/srv/SetBool "{data: false}"   # 평상시로
ros2 topic echo /smoke_mode/active                                        # 지금 상태 (마지막 값 유지)
```

운용 화면 통합 뷰어의 **💨 연기** 단추(켜기·끄기·갱신 지도 저장)가 같은 서비스를 부른다 — [limo_fire_viewer](../limo_fire_viewer/README.md).

저장 지도 위치 추정(`navigation.launch.xml`, 기본 `localization:=true`)과 지도 만들기(SLAM, `sim`·`real.launch.xml slam:=true`) 둘 다 같은 서비스로 켠다.
지도 만들기 중이면 그때까지 만든 지도를 얼려 그 위에서 돌고, 끄면 지도 만들기를 이어 간다 — 아래 [지도 만들기 중 연기 모드](#지도-만들기-중-연기-모드).
저장 지도에서 아직 AMCL 자세·지도·`odom → base_link` TF 가 없으면 켜기를 거절하고 까닭을 돌려준다.

### 어떤 센서를 쓰나

지금 로봇에 달린 센서([hardware.md](../../../docs/hardware.md)) 가운데 연기 속에서 동작하는 것만 쓴다.

| 센서 | 연기 속 | 연기 모드에서 |
|---|---|---|
| 바퀴 오도메트리 | 빛을 안 써서 영향 없음 | **씀** — 이동량 |
| IMU | 빛을 안 써서 영향 없음 | **씀** — 방향(EKF) |
| 2D 라이다 YDLIDAR T-mini Plus | 연기 입자에 반사돼 거리가 틀어짐 | 안 씀 |
| 깊이·컬러 카메라 Orbbec Dabai DC1 | 보이는 빛·적외선 패턴이 연기에 가림 | 안 씀 |
| 초음파 HC-SR04 × 2 (앞 범퍼 아래 좌우 ±10°) | 빛이 아니라 소리라 덜 막힐 것으로 본다(잠정 — Starr & Lattimer 2014 시험 대상에 초음파 센서 2 종이 있으나 결과 수치는 원문 확인 필요, 열기·기류 영향도 확인 필요) | **씀** — 위치 보정(`wall`, 기본)·지도에 없는 장애물(갱신 지도)·감속. 시뮬·실물 같은 토픽([limo_fire_esp32_bridge](../limo_fire_esp32_bridge/README.md)) |
| 레이더·열화상 | — | 아직 안 달아서 다루지 않음 (부품 대기, [spec.md](../../../docs/spec.md#연기-모드)) |

근거: Starr & Lattimer, "Evaluation of Navigation Sensors in Fire Smoke Environments", *Fire Technology* 50, 2014
([doi:10.1007/s10694-013-0356-3](https://link.springer.com/article/10.1007/s10694-013-0356-3)) — 항법 센서 11 종을 연기 속에서
비교해 레이더·적외선(열) 카메라가 가장 좋았고, LIDAR 는 시정 4 m 아래에서 거리 오차가 생겼다. 깊이 카메라(Kinect)와
가시광 카메라도 시험 대상이었다. 연기의 농도에 따라 라이다가 부분적으로 쓸 만할 수는 있지만, 어디까지 믿을지 잴 수 있는
센서가 지금은 없어서 연기 모드에서는 통째로 뺐다. Dabai DC1 은 근적외선 패턴을 쏘는 깊이 카메라라 시험된 Kinect 와 같은 방식이다(열화상 카메라와 다르다).

### 동작

`smoke_mode` 노드는 평상시에도 늘 떠 있고, 모드에 따라 아래를 바꾼다.

| 할 일 | 평상시 | 연기 모드 |
|---|---|---|
| `map → odom` TF | AMCL 자세(`/amcl_pose`)로 계산해 냄 | `wall`(기본): 들어갈 때 값을 붙잡고 위치는 EKF(바퀴 + IMU)를 따라가며, 초음파 메아리를 저장 지도의 벽에 맞춰 조금씩 고침 — 초음파가 끊기거나 지도와 안 맞으면 고치기를 쉼(아래) · `hold`: 고치지 않음 |
| AMCL 이 받는 스캔 `scan_localization` (지도 만들기 — AMCL 없음 — 면 안 냄, `publish_scan_localization`) | `/scan` 그대로 | 끊음 |
| 장애물 지도가 받는 라이다 `scan_obstacles` | `/scan` 그대로 | 갱신 지도에서 광선을 쏜 **가상 스캔** — 지도의 벽 + 초음파로 찾은 장애물만 남고 연기가 찍은 가짜 장애물은 지워짐 |
| 최고 속도 (`speed_limit`) | 한도 없음 | 0.70 m/s, 앞 초음파가 **지도에 없는 것**을 0.6 m 안에 보면 0.08 m/s (`slow.*`, 잠정 — 지도에 있는 벽에는 안 늦춤, 0.3 m 안이면 늘) |
| 지도에 없는 장애물 | 장애물 지도엔 안 넣음(라이다가 봄), 갱신 지도는 남아 있음 | 초음파가 지도보다 가까이 잰 곳을 **갱신 지도**(`smoke_mode/map`)에 더해 가상 스캔에 넣고(`sonar_obstacles.*`), 원뿔 안 빈 곳은 지움. 나와도 남음(아래) |
| 추정 자세 `smoke_mode/pose` | — | 자세 + 이동·회전에 비례해 커지는 불확실성 |
| 상태 `smoke_mode/status` (`limo_fire_msgs/SmokeStatus`) | 꺼짐·더한 칸 수 | 켜짐·위치 방식·벽 맞추기 쉼과 까닭·더한 칸 수·진입 전 자세 검사 결과(`entry_uncertain`·`entry_note`)·제자리 한 바퀴로 위치 찾는 중(`localizing`) (바뀔 때 + 1 Hz, transient local) |
| 진입 전 자세 검사 `smoke_mode/entry_check` (`debug:=true` 일 때만 냄) | 1 Hz: 라이다가 저장 지도와 맞는지 (아래) | 들어가는 순간 한 번 |

- 연기 속 위치 방식 `smoke_localization`(`config/smoke_mode.yaml`, 기본 `wall` — 2026-11-23 `hold` 에서 바꿈) — `wall` · `hold`. 연기 모드가 꺼져 있을 때만 바꿀 수 있다: `ros2 param set /smoke_mode smoke_localization hold`.
- `wall`(초음파 벽 맞추기, `include/limo_fire_navigation/sonar_wall.hpp`, 값은 `config/smoke_mode.yaml` `wall.*`):
  최근 2.5 초 메아리를 각각 그 시각 odom 자세와 함께 모아, 2 Hz 로 **지금 추정 근처에서만** 저장 지도 벽 면에 맞춘다(점-면 가우스-뉴턴).
  - 메아리마다 지금 추정에서 "보여야 할 거리"를 지도로 구하고, 잰 거리와 0.25 m 넘게 다르면 버린다 — 지도에 없는 물체·다른 벽.
  - 고침은 보인 벽에 **수직인 방향만** 정보가 있다. 긴 복도를 따라가는 방향은 그대로 둔다 → 지도 전체에서 다시 찾는 AMCL 처럼 비슷한 복도의 엉뚱한 자리로 뛰지 않는다.
  - 추정 불확실성을 같이 든다: 움직인 만큼 커지고(`q_xy`·`q_yaw`) 맞출 때마다 줄어든다. 이것이 사전이라 지도와 조금 다른 물체가
    같은 쪽으로 계속 당겨도 추정이 끝없이 밀려가지 않는다. 한 번에 0.1 m · 0.05 rad 넘게 고치지 않는다.
  - 찾은 고침의 30 %(`blend`)씩 옮긴다 — 한 번에 다 옮기면 경로가 옆으로 튀어 좁은 곳에서 멈칫했다(benchmarks 결과 11).
  - 맞추기마다 `smoke_mode/wall_fix`(`std_msgs/Float64MultiArray`: 쓴 메아리 · 모은 메아리 · 고치기 전·후 잔차 · dx · dy · dyaw · 고쳤나 · 정보 · 사전 σ · 쉬는 중)를 낸다 — `debug:=true` 일 때만(받는 노드 없는 기록용, 기본 꺼짐. `real`·`sim.launch.xml smoke_debug:=true`).
- **벽 맞추기 쉼** (`include/limo_fire_navigation/wall_health.hpp`, 값은 `wall.health.*`, 모두 잠정): 이상하면 고치기를 쉬고 바퀴 + IMU 만으로(= `hold`) 가다가 괜찮아지면 다시 고친다.
  위치를 완전히 잃었을 때 지도 전체에서 다시 찾지는 않는다(그건 연기 모드를 나와 AMCL 이 한다).
  - 끊김: 초음파 토픽이 1 s 넘게 하나도 안 오면 바로 쉰다. 메아리 없음(+inf)은 온 것이다 — 빈 곳은 이상이 아니다.
  - 안 맞음: 맞는 메아리가 8 개(`wall.min_hits`) 이상인데 고친 뒤 잔차가 0.10 m 넘는 틱이 4 번(2 s) 이어지면 쉰다.
    쓴 메아리 비율 문턱(`min_inlier_ratio`)은 있으나 기본 0(끔) — 실물 녹화 재생에서 맞게 가는 중에도 비율이 0.3 밑으로 자주 떨어져 시간의 65 % 를 쉬었다(2026-11-25).
  - 너무 큼: 5 s 동안 고친 양의 합이 0.20 m · 0.10 rad 를 넘을 고침은 적용하기 전에 막고 쉰다(지도와 다른 물체에 한쪽으로 끌려가지 않게).
  - 정보가 모자란 틱 — 벽이 가까이 없어 메아리가 모자람 · 맞는 메아리가 8 개 밑 · 고친 뒤 잔차가 더 큼 — 은 고치지 않지만 "안 맞음"으로 세지도 않는다
    (트인 곳·비스듬한 벽 앞에서 괜히 쉬지 않게). 쉬는 동안에도 맞추기는 계산만 하고, 좋은 틱이 6 번(3 s) 이어지면 다시 고친다(정보가 모자란 틱은 셈을 끊지 않음).
  - 한 주기(메아리 모으기·불확실성·맞추기·검사·고침)는 `include/limo_fire_navigation/wall_tracker.hpp` 하나 — 노드와 아래 `smoke_replay` 가 같은 코드.
  - 쉬면 WARN 로그·`smoke_mode/status`(패널 주황 글), 나올 때 쉰 횟수·시간을 로그에. `nav_benchmark` 보고서에도 적힌다.
- **갱신 지도** (`include/limo_fire_navigation/sonar_memory.hpp`): 저장 지도 + 초음파로 찾은 장애물을 `smoke_mode/map`(OccupancyGrid, transient local, 바뀌면 1 s 마다)으로 낸다. 운용 화면 "연기 갱신 지도".
  - 연기 모드에서 나와도, 다시 들어가도 이어 쓴다. 다른 저장 지도(`/map`)를 받으면 새로 시작한다. 지우기: `ros2 service call /smoke_mode/clear_map std_srvs/srv/Trigger`.
  - 연기 모드 밖에서는 장애물 지도에 넣지 않는다 — 라이다가 더 정확하고, 연기 속 위치가 틀어진 채 찍힌 칸이 문을 막을 수 있어서.
  - 저장: 패널 "갱신 지도 저장" 또는 `ros2 service call /smoke_mode/save_map std_srvs/srv/Trigger` → `<smoke_map_dir>/<원본 이름>_smoke_<날짜_시각>.yaml`·`.pgm`
    (`navigation.launch.xml smoke_map_dir`, 기본 `~/limo_fire_maps`; Nav2 `map_saver` 가 씀). 원본은 덮어쓰지 않고, 같은 이름이 있으면 `_2`·`_3` 을 붙인다.
    다음 주행에 쓰려면 `map:=<저장한 yaml>`.
- **진입 전 자세 검사** (`include/limo_fire_navigation/entry_check.hpp`, 값은 `entry_check.*`, 모두 잠정, 2026-11-25): 연기 속에선 들어갈 때 자세를 바퀴 + IMU 가 끝까지 이어 가므로 시작 자세가 맞는지 본다.
  - **2026-11-28 부터 기본 꺼짐** (`entry_check.enabled`·`align_enabled: false`): 자기 자리 찾기는 라이다가 아니라 초음파로 한다(사용자 결정) — 들어갈 때마다 아래 제자리 한 바퀴(`spin_localize.when: always`)로 찾는다. 아래는 켰을 때의 동작.
  - 평상시 1 Hz: 마지막 라이다 스캔(0.5 s 안) 끝점을 지금 자세로 저장 지도에 놓고 벽 면까지 거리를 잰다. 지도 안 끝점 60 개 이상 · 벽 0.10 m 안 비율 60 % 이상 · 그 rms 0.05 m 이하 · AMCL σ 0.15 m · 5° 이하면 통과, 통과한 `map → odom` 을 기억한다. 통과 ↔ 실패가 바뀌면 로그.
  - 들어갈 때: 지금 검사가 통과면 그대로(시작 σ = max(`wall.init`, AMCL σ)). 떨어지면 10 s(`good_max_age`) 안에 통과한 자세로 되돌려 시작(연기가 먼저 껴 라이다가 흐려진 경우 — 그 뒤 움직임은 바퀴 + IMU 가 이어 줌).
    그것도 없으면 **거부하지 않고** 그대로 들어가되 시작 σ 를 0.3 m · 0.15 rad 로 키우고 `smoke_mode/status` `entry_uncertain`·WARN 로그로 알린다(2026-11-25 사용자 결정). 사람이 `2D Pose Estimate` 로 고치면 풀린다.
  - 같이 지도가 둘레 3 m 안에서 거의 비어 있으면(채워진 칸 < 0.35, `map_radius`·`min_known_fraction`) "지도가 거의 비어 있음" 을 붙여 알린다 — 지도 만들기를 켜자마자 들어가면 그렇게 된다(2026-11-25 실물).
  - 들어갈 때 "라이다가 지도와 안 맞음" 이면 그 마지막 스캔을 지도에 맞춰 시작 자세를 고쳐 본다(±0.5 m · ±30° 훑기 → 점-면 맞추기, `entry_check.align_*`).
    고친 자세가 통과 기준을 넘고 맞는 비율이 0.15 넘게 좋아질 때만 그 자세로 들어가고 "라이다로 시작 자세 고침 (… m · …° 옮김, 맞음 a → b %)" 을 알린다.
    못 고치면 예전처럼 10 s 안 통과 자세 → 시작 자세 불확실. 계산은 `entry_check.hpp` `align_scan`(smoke_replay 정답·`--entry-align` 시험과 같은 함수).
  - **제자리 한 바퀴 초음파로 시작 자세 찾기** (`include/limo_fire_navigation/spin_localize.hpp`, 값은 `spin_localize.*`, 잠정, 2026-11-27): 위가 다 실패해 시작 자세가
    불확실하면(연기가 이미 짙어 라이다가 흐림) 그 자리에서 한 바퀴(378°, 0.6 rad/s, `/cmd_vel`) 돌며 초음파 메아리를 모아 둘레 벽 모양을 저장 지도에 맞춘다.
    서 있으면 초음파 둘로는 한 번에 점 두 개라 못 가리고, 달리며 돌면 그동안 odom 이 밀려 안 맞았다 — 제자리 한 바퀴만 됐다(2026-11-24 녹화 spin_scan 실험 15 판 0.08 m · 0.3° 안).
    - 메아리 = 원뿔(15°) 안 가장 가까운 벽 → 잰 거리의 호(7 점) 중 벽에 가장 가까운 점의 벽 거리(0.25 m 에서 자름)² 평균이 비용. 자세는 EKF 의 0.09 s 뒤 값(EKF 가 늦음).
    - 지금 추정 둘레 ±1.5 m · ±45° 를 0.1 m · 2° 로 훑고(로봇 자리가 벽 칸이면 뺌) 1 등 둘레를 0.02 m · 0.4° 로 곱게. 1 등에서 0.3 m · 10° 넘게 떨어진 따로 떨어진 골(2 등)도 곱게 훑어
      2 등 / 1 등 ≥ 1.3(뚜렷함) · 찾은 자세에서 맞는 메아리(0.1 m 안) ≥ 40 % · 330° 넘게 돎 · 메아리 40 개 이상이면 받아들인다. 긴 복도처럼 답이 여럿이면 안 받아들인다.
    - 받아들이면 `map → odom` 을 고치고 시작 σ 0.10 m · 0.05 rad, 불확실 풂, "초음파 한 바퀴로 시작 자세 고침 (… m · …° 옮김, 맞음 … %, 뚜렷함 …)" 알림. 못 찾으면 까닭을 알리고 그대로 불확실.
    - 도는 동안 벽 맞추기·장애물 기억은 쉰다(틀린 자세로 엉뚱한 칸을 안 만들게). 연기 모드를 나오거나 사람이 `2D Pose Estimate` 를 주면 그만둔다.
      돌기 시작 자리에서 0.15 m 넘게 밀리면(다른 것이 몰고 있음) · 앞 초음파 0.12 m 안 · 25 s 넘으면 멈추고 모은 것으로 푼다. 리모컨 오토(SWB 위)여야 돈다. 차동·메카넘만(아커만은 제자리 회전 못 함).
    - **찾는 동안 `smoke_mode/status` `localizing` 이 true** (돌기 + 계산). `smoke_mode/set` 은 돌기를 시작하자마자 답하므로, 켜고 나서 Nav2 목표를 보내는 쪽은 이것이 false 가 될 때까지 기다린다 —
      안 기다리면 둘이 같이 `/cmd_vel` 을 내 0.15 m 밀림으로 한 바퀴가 끊긴다. `smoke_search`(아래 "연기 속 수색")와 `smoke_slam_handover`(상한 `localize_timeout_s` 60 s, 잠정)가 기다린다. 켜기 **전부터** 달리던 Nav2 목표는 막지 않는다.
    - `when: always` 면 자세가 맞아도 들어갈 때마다 돈다. `enabled: false` 로 끈다. 계산은 smoke_replay `--spin` 시험과 같은 함수.
    - 돈 양 고치기 (`imu_scale`, `spin_scaled_base`, 2026-11-28): odom 방향은 IMU 를 적분해 한 바퀴에 조금 더 센다 — 메아리를 놓을 때 돌기 시작 방향에서 돈 양을 이 배로 줄이고,
      받아들이면 지금 odom 과의 차도 고친다. IMU 더 셈이 속도마다 0.07 ~ 0.84 % 로 달라 노드 돌기 속도 0.6 rad/s 에서 잰 **0.9968**(12-01 실물, docs/benchmarks/spin-imu-scale-20261201) — 속도를 바꾸면 다시 잰다.
    - **지도 전체에서 찾기** (`search: global`, 기본, `spin_localize_global`, 2026-11-27): 지금 추정 둘레가 아니라 지도의 모든 빈 칸 · 모든 방향(약 0.7° 칸)에서 찾는다 —
      AMCL 자세를 한 번도 안 받았어도(라이다 2D Pose Estimate 없이) 연기 모드를 켜면 제자리 한 바퀴로 자리를 찾는다. 찾기 전엔 벽 맞추기 · 장애물 기억을 멈춘다.
      다 훑으면 너무 많아 가지치기(Hess 외 ICRA 2016, Cartographer 의 빠른 상관 스캔 맞추기)를 벽 거리 비용에 맞춰 썼다: 2^h 칸 묶음마다 "벽 거리 최솟값 표" 로 하한을 내 나쁜 묶음은 통째로 버림 — 다 훑은 것과 같은 답.
      비용에 **빈 곳 증거**(빔 모델 — 메아리 가운데 줄 앞 0.10 m ~ 잰 거리 − 0.15 m 에 벽 칸이 있으면 안 맞음)를 더했다. 벽 가까움만 보면 벽이 많은 곳이 좋게 나와
      1124 녹화에서 8.2 m 떨어진 곳을 골랐다. 1 등 비용 2 배 안의 따로 떨어진 골과 견준 뚜렷함 ≥ 1.3 이어야 받아들이고, 아니면 사전이 있을 때만 지금 추정 둘레(local)로 다시 본다.
      대칭인 방 · 긴 복도는 안 받아들인다. 결과는 docs/smoke_mode_rationale.md 3.1, 시험은 smoke_replay `--spin-global`.
  - 결과 한 줄은 `/smoke_mode/set` 답에도 붙는다. `smoke_mode/entry_check`(`std_msgs/Float64MultiArray`: 지도 안 끝점 · 맞는 점 · 비율 · rms · σxy · σyaw · 통과 · 까닭 번호 · 진입 순간)는 녹화해 기준값을 정하는 데 쓴다 — `debug:=true` 일 때만 냄(검사 자체는 늘 돈다).
  - 지도 만들기 중(handover)엔 얼린 지도가 들어갈 때 오므로 들어가는 순간 검사만 하고, Cartographer 자세는 σ 0 이라 라이다 맞춤만 본다.
- 초음파는 Nav2 초음파 층(`range_layer`)을 쓰지 않는다 — 원뿔을 호로 찍어 상자 옆 통로를 막았다(2026-11-20). 장애물은 위 갱신 지도로만 들어간다.
- `map → odom` 은 이 노드 하나만 낸다. 그래서 AMCL 은 `tf_broadcast: false` 다(`nav2_params.yaml`).
- 들어갈 때·나올 때 장애물 지도를 비운다(연기 전·후의 라이다 흔적을 지움).
- 나올 때 지금 추정 자세를 쌓인 불확실성과 함께 `/initialpose` 로 AMCL 에 넘긴다. AMCL 은 다시 들어오는 라이다로 그 근처에서 맞춘다.
- 연기 속에서 사람이 RViz `2D Pose Estimate` 로 자세를 고쳐 주면 그 자리로 옮기고 불확실성을 처음 값으로 되돌린다.

### 한계

- 라이다·카메라가 없으니 새 장애물(쓰러진 물건, 사람)은 초음파로만 본다. 초음파가 없으면 장애물 지도에는 저장 지도의 벽만 있어 부딪힌 뒤에야 IMU 로 안다. 시뮬 상자 시험은 닿음 0 이지만 멀리(1.6 m)서 만난 상자 앞에서 약 15 % 포기했다(benchmarks 결과 11).
- 위치는 이동할수록 흐려진다. 추정 오차 범위(`drift.*`, 운용 화면 "추정 오차 범위"·`/smoke_mode/pose` 공분산·나올 때 AMCL 에 넘김)는
  이동·회전에 비례해 커지고, 벽 맞추기가 고치는 동안 간 거리는 더 느리게(`wall_xy_per_m`) 센다. 계수는 2026-11-27 실물 녹화로 맞춤 —
  11-24 녹화(맞추기)에서 실제 오차의 약 90 %, 11-26 시연 녹화(확인)에서 90 ~ 100 % 를 덮는다. 벽 맞추기 칼만 공분산은 실제 오차보다 훨씬 작아(2 σ 로 자리 20 ~ 41 %) 화면에 안 쓴다.
- 연기를 스스로 알아채지 않는다. 켜고 끄기는 서비스로 한다(시연 버튼, 나중에 BT).
- 잠정 값(`config/smoke_mode.yaml`): 속도 한도, 불확실성 계수.

### 확인한 것

- 2026-11-04 (데스크톱, Jazzy): 빌드 경고 0, 가상 스캔 광선 단위 테스트 통과. 노드만 띄워(map_server + 고정 TF + 가짜 `/amcl_pose`)
  `map → odom` 계산, 켜기 거절(지도 없음), 연기 속 `scan_localization` 끊김, 속도 한도 0.13 → 나올 때 0, 가상 스캔, 나올 때 `/initialpose` 확인.
- 2026-11-05 (로봇 Jetson, Humble + Webots R2025a, `nav_benchmark`): Webots 맵 4 개 순찰점 46 개를 (a) 라이다 켬 · (b) 연기 모드(바퀴 + IMU 만)
  두 조건으로 다 도착. 결과와 한계는 [docs/benchmarks "주행 벤치마크"](../../../docs/benchmarks/README.md#주행-벤치마크-연기-모드).
- 부딪힘 감지(IMU 가속 문턱)는 미로 맵 (b) 에서 15 번 모두 오탐이었고 받아 쓰는 곳도 없어 2026-11-24 에 지웠다.
- 2026-11-06 ~ 11-13 (로봇 Jetson, 거리 −3 % · 초음파 켬): `hold` 는 초음파 3 개·2 개 모두 네 맵 다 끝까지 갔다(추정 오차 최대 0.34 m). 지도에 없는 상자:
  초음파 끔 3/3 닿음 → 켬(장애물 지도) 1/3(3 개), 2 개는 0/3 이나 간격 2 cm 안팎. 물체가 있어도 메아리가 없는 때가 2 개 배치에서 45~50 % → [benchmarks 결과 2·3·5](../../../docs/benchmarks/README.md).
- 2026-11-15 (데스크톱, Jazzy + Webots R2025a, 거리 −3 %): 새 `wall` 이 네 맵 8 판 모두 끝까지 갔고 추정 오차 평균이 8 판 중 7 판에서 `hold` 보다 작았다 → [benchmarks 결과 7](../../../docs/benchmarks/README.md).
  첫 판(불확실성 없이 매번 같은 사전)은 warehouse 에서 위치를 잃어(8/13, 2.26 m) 불확실성을 넣고 다시 쟀다. 시뮬 초음파 모델이 잠정이라 실물 확인 전까지 기본은 `hold` 로 뒀다(2026-11-23 `wall` 기본으로 바꿈 — 끊김·안 맞음에 쉬는 검사를 넣고).
- 2026-11-23 (이 PC Docker Humble, 노드만): 벽 맞추기 쉼·갱신 지도 단위 시험(`test_wall_health` 13·`test_sonar_memory` 9) 통과, 빌드 경고 0.
  map_server + map_saver + 고정 TF + 가짜 초음파로 켜기 → 상태 `wall`·쉼 없음·더한 칸 6 → 초음파를 끊자 "초음파 끊김" 으로 쉼 → 나와도 6 칸 유지 →
  `save_map` 이 `map_smoke_<날짜_시각>.yaml/.pgm` 을 따로 씀(원본 그대로) → `clear_map` 으로 0. **Webots 주행 비교(쉼 있는 `wall` vs 없는 `wall` vs `hold`)는 아직**.
- **아직 안 함**: 실물 주행, 실물 수준 오도메트리 오차에서의 측정.

### 실물 녹화로 다시 돌리기 `smoke_replay`

로봇 없이 실물 초음파로 `wall` 을 고치고 확인한다. 연기 없이 찍은 탐사·주행 녹화(`/tf`·`/tf_static`·`/scan`·`/map`·초음파 둘)를 읽어
정답 자세(라이다 끝점을 녹화 끝 지도에 맞춘 것 — 채점에만 씀)로 연기 모드에 들어간 셈 치고, 바퀴 + IMU(`hold`)와 `wall`(노드와 같은 `wall_tracker.hpp`)을
2 Hz 로 돌려 추정 오차를 잰다. 빨리 돌 때(0.3 rad/s 넘게)의 라이다 장은 휘어서 정답으로 안 쓴다.

```bash
ros2 run limo_fire_navigation smoke_replay ~/limo_bags/1124_explore_spin3 \
  --params src/limo_fire/limo_fire_navigation/config/smoke_mode.yaml --entries 20 --duration 60 [--set wall.blend=0.6] [--sweep]
```

- 출력: 정답을 잡은 장 수, 정답 자세에서 메아리가 지도와 맞는 비율(맞음 · 짧음 = 지도에 없는 것 · 긺 · 안 보임), `hold`·`wall` 자리·방향 오차와 쉰 비율.
- `--sweep`: 메아리 시각 밀기 · 장착 방향 · 원뿔 폭을 바꿔 맞음 비율을 본다(장착·시각 확인). `--trace`·`--echo-csv`·`--truth-csv`: 판·메아리·정답 CSV.
- 녹화 중 지도 초기화가 있었으면 `--map-before <초>` 로 그 직전 지도. `--map-file <yaml>` 은 저장 지도를 대신 쓴다(좌표가 달라도 지도 전체를 훑어 맞춤 — 실험실처럼 비슷한 곳이 많으면 틀리게 맞출 수 있음).
- 녹화의 map → odom(연기 모드 녹화면 그때 연기 모드 추정)이 정답과 얼마나 달랐는지도 10 s 마다 낸다. 라이다 빔이 적은 곳(유효 빔 100 개 남짓)도 정답에 쓴다. Humble 녹화를 Jazzy 에서도 읽는다(초음파 메시지를 직접 풂).
- 맞추기와 확인은 다른 녹화로(작업 규칙). 초음파가 전부 메아리 없음인 녹화(2026-11-25 녹화 다섯 개)는 쓸 수 없다.
- `--sonar-map <앞이름> [--sonar-fov 30,15,10,6,3] [--sonar-pose truth|ekf] [--sonar-window a,b]`: 초음파만으로 점유 격자 지도를 그려(`sonar_map.hpp`, Moravec & Elfes 1985 꼴)
  라이다 지도 위에 겹친 그림 `<앞이름>_fovNN.png`(빨강(반투명) = 초음파 "있음", 옅은 파랑(반투명) = 원뿔 안 "비었음", 초록 = 로봇 길, 회색 = 라이다 지도)과 수치(있음 칸 중 라이다 벽 0.10 m 안 비율 ·
  초음파가 닿은 라이다 벽 중 찾은 비율)를 원뿔 폭마다 낸다. 녹화의 잰 거리는 그대로 두고 "몇 도 원뿔로 볼지" 만 바꾸는 것 — 실제 원뿔 폭은 따로 재야 한다.
  `truth` 는 라이다 정답 자세, `ekf` 는 구간 첫 정답 + 바퀴 · IMU 만(로봇 혼자 그린 지도).
  같이 쓰는 옵션: `--sonar-max m`(먼 메아리 자름) · `--sonar-sensor front_left` · `--sonar-crop m`(로봇 둘레를 잘라 원뿔 폭들을 한 장에) · `--sonar-frames 폴더`(0.25 s 마다 지도 → 카메라와 나란히 영상) ·
  `--sonar-rcd m`(RCD 가운데 점) · `--sonar-lines`(Hough 벽 선) · `--sonar-calib`(센서별 장착 방향 · 거리 치우침) · `--sonar-lidar`(같은 구간 라이다 끝점을 청록으로 겹침) · `--sonar-profile 파일.png`(돈 방향 × 거리 그래프 — 초음파 vs 같은 원뿔 안 라이다) · `--spin-tries N`(첫 위치 시험을 앞 N 번만 — 찾은 자세만 빨리 볼 때) · `--spin-lidar`(라이다 · IMU · 스캔끼리 회전량, 정확히 360° 시각) · `--spin-rcd m`.
- 제자리에서 정확히 한 바퀴: `ros2 run limo_fire_navigation spin_exact` — 돌기 전 · 돈 뒤 3 s 멈춰 섬(`pre_wait` · `post_wait`, 녹화에서 멈춘 채 라이다 정답을 늘 얻게). IMU 로 세다가 한 바퀴 가까이에서 라이다 첫 스캔과 바로 맞춰 멈춤(`scan_rotation.hpp`), 라이다를 못 믿으면 IMU × 0.9932. 리모컨 오토여야 돎.

## 연기 모드에서 카메라·라이다 끄기

실물(`real.launch.xml`)에서는 `smoke_sensor_switch` 가 `/smoke_mode/active` 를 보고 카메라(색·깊이)와 라이다를 장치째 끄고, 연기 모드를 끄면 다시 켠다
(2026-12-16 사용자 결정). 드라이버 서비스 `/camera/toggle_color` · `/camera/toggle_depth` · `/stop_scan` · `/start_scan` 을 부르고, 답이 없거나 실패하면 3 s 마다 다시 부른다.
12-16 실물에서 서비스를 손으로 불러 확인: 셋 다 0 Hz 로 멈추고, 켜면 약 3 s 만에 30 · 30 · 10 Hz 로 돌아옴.
물체 지도(`object_map`)도 연기 모드 동안은 카메라로 본 물체를 안 올린다.

## 연기 속 수색

연기 모드에서 사람을 찾으러 다니는 노드 `smoke_search`. 경유지를 손으로 정하지 않고 지금 지도(저장 지도나 얼린 SLAM 지도 + 초음파로 찾은 장애물)에서 뽑으므로 지도가 바뀌어도 그대로 쓴다. 지도에 없는 곳은 안 간다.
`navigation.launch.xml` 이 늘 띄우고, **연기 모드를 켜면 예약 없이도 한 바퀴 → 시작 자세 → 수색까지 간다**(`auto_start: true`, 2026-12-16 — 시연 때 화면 연기 모드 단추만으로). 예약해야만 움직이게 하려면 `auto_start: false`.

```bash
ros2 service call /smoke_search/set std_srvs/srv/SetBool "{data: true}"   # 예약 (연기 모드가 이미 켜져 있으면 바로 수색)
ros2 service call /smoke_mode/set std_srvs/srv/SetBool "{data: true}"     # 연기 모드 켜기 → 제자리 한 바퀴 → 수색
ros2 service call /smoke_search/set std_srvs/srv/SetBool "{data: false}"  # 멈춤 (연기 모드는 켜진 채)
```

- 첫 위치: 제자리 한 바퀴 초음파로 지도 전체에서 후보를 찾고(허프), 후보마다 잰 거리로 다시 맞춰(빔) 가장 잘 맞는 자리를 쓴다. 켜기 직전 라이다 위치는 안 본다(`hough.use_prior: false`).
  비슷하게 맞는 다른 자리가 있으면(2 등 / 1 등 비용 < `hough.min_ratio` 1.3) 1 · 2 등 중 켜기 직전 자세에 가까운 쪽으로, 지도와 덜 맞으면(`hough.max_cost`) 알리기만 하고 출발한다
  (2026-12-16 사용자 결정 — 실물에서 1.00 ~ 1.09 로 두 번 다 서 있었음). 메아리가 모자라면 smoke_mode 기본 한 바퀴가 고친 자세를 통째로 쓰고,
  `hough.start_pose: hough` 이거나 기본 한 바퀴도 못 고쳤으면 출발하지 않고 `failed` 로 끝난다 — 자리를 조금 옮겨 다시 켠다.
- 경유지: 로봇이 설 수 있는 칸이 모두 어느 경유지에서 길 거리 `spacing`(1 m) 안에 들게 뽑고, 총 거리가 짧게 순서를 정해 한 번씩 간다(길은 Nav2 A*). 다 돌면 끝. 길이 막히거나 못 간 곳은 건너뛴다.
- 경유지마다 아직 안 본 바닥이 많은 쪽으로 서서 `dwell`(3 s) 멈춘다 — 벽만 보고 서지 않게.
- **불을 찾으면**(열화상 `fire_c` 40 °C 이상이 같은 자리에 `confirm_frames` 장) 가던 길을 그대로 가며 대피 안내 방송을 켜고(`announce.service` = esp32_bridge `/speaker/evacuation`) `announce.hold_s`(16 s — 안내 두 번 15.7 s, 17.2 s 부터는 세 번째) 뒤 끈다. `announce.stop: true` 면 그 자리에 바로 멈춰(달리던 중이면 Nav2 목표를 취소) 방송하고, 끝나면 가던 경유지로 다시 출발한다. 방송한 자리에서 `announce.near`(1.5 m, 잠정) 안에서는 또 찾아도 다시 안 튼다 — 둘레 사람은 이미 들었고, 열화상은 거리를 몰라 같은 사람을 또 셀 수 있다. 스피커가 없거나 켜기에 실패하면 경고만 하고 멈추지 않는다. 중간에 멈추면(set false·리모컨 수동 등) 바로 끈다.
- 사람: **레이더로 찾고, 레이더가 안 들어오면 열화상으로 찾는다.** 레이더(`/radar/targets`)는 **멈춰 있을 때만** 센다(달리면 벽도 움직이는 것으로 잡힘). 한 경유지에서 같은 자리로 10 장 잡히고 지도 안쪽 바닥이면 사람. 지도 벽 밖 표적은 버린다.
  **가만히 있는 사람은 레이더에 약하고, 걸어 다니는 사람은 자리마다 따로 셀 수 있다.**
- 레이더가 `radar.timeout_s`(1 s) 넘게 끊기면 그때부터 열화상으로 센다(달리는 동안에도, 가까운 사람만 — `body_px`). 다시 `radar.back_s`(3 s) 동안 이어서 들어오면 레이더로 돌아간다. 멈춰 보던 중에 바뀌면 그 자리에서 새 센서로 한 번 더 본다.
  먼저 찾은 사람은 센서가 바뀌어도 남는다. 볼 방향과 본 바닥도 지금 쓰는 센서의 시야(레이더 120° · 3 m, 열화상 55° · `thermal_seen` 1.2 m)로 정한다. `radar.enabled: false` 면 늘 열화상만.
  지금 쓰는 센서는 `/smoke_search/people_sensor`(latched String, 1 s 마다): `radar` · `thermal`(레이더 대신) · `thermal_only`(설정으로 끔) · `none`(둘 다 안 들어옴). 뷰어가 이것으로 "레이더 대신 열화상으로 사람을 찾음" 을 보인다.
- 레이더가 들어올 때 열화상은 불(40 °C 이상)과 보조: 레이더로 찾은 사람과 같은 방향이면 온도를 붙이고, 열화상에만 보이면 사람 수에 넣지 않고 따로 알린다.
- 사람을 찾은 것으로는 방송하지 않는다(2026-12-16 사용자 결정, 전엔 가까운 사람을 찾았을 때). 카메라로 불을 처음 본 것은 임무 BT 가 방송한다(limo_fire_bt README "스피커").
- PC 계산(0.3 m/s, 실제 주행 아님): 12-14 · 12-11 미로 지도 모두 1 m 간격이면 경유지 20 곳 · 약 21 m · 2 분 30 초, 0.5 m 면 약 80 곳 · 48 m · 8 분.
- 상태 `/smoke_search/state`(latched String): `idle` · `armed`(예약) · `spin`(한 바퀴) · `search` · `done`(다 돎) · `failed`(끝까지 못 함). 까닭·들른 경유지·사람 수는 `/smoke_search/status` 글, 찾은 사람 자리는 `/smoke_search/people`, 경유지·길·찾은 것은 `/smoke_search/markers`(뷰어 "연기 속 수색").
- 스스로 멈춤: 연기 모드 꺼짐 · 리모컨 수동(SWB, 시뮬은 안 봄) · 위치 불확실성 큼 · 시간 초과 · 목표를 이어서 못 감.
- 레이더·열화상이 끊겨도 주행은 하고, 글에 안 들어온다고 붙인다(안 본 것을 "사람 없음" 으로 읽지 않게).
- 임무 BT 는 `SearchSmokeZone` 이 예약 → 연기 모드 켜기 → 끝 기다리기 → 둘 다 끄기를 한다. 수색 중에는 `smoke_slam_handover` 가 탐사 목표를 안 보낸다.
- **실물 주행 시험 전.** 값은 `config/smoke_search.yaml`(모두 잠정).

## 지도 만들기 중 연기 모드

지도 만들기(`sim`·`real.launch.xml slam:=true`) 중에도 같은 버튼(`/smoke_mode/set`, 뷰어 💨 연기)으로 바로 연기 모드에 들어간다.
그때까지 만든 지도를 얼려 연기 모드의 저장 지도로 쓰고, 끄면 그 자리에서 지도 만들기를 이어 간다. 연기 모드 노드(`smoke_mode`)는 고치지 않고,
바깥의 `smoke_slam_handover` 노드와 launch 가 엮는다(2026-11-23).

**지도 저장 뒤 옮겨서 연기 (2026-12-16 사용자 결정)**: 뷰어 탐사·발사 칸 **💾 지도 저장**(`/smoke_slam_handover/freeze` true)은 아래 켜기 ①~③ 만 한다 —
탐사를 멈추고 지도를 얼려 파일로 남기고 연기 모드는 안 켠 채 멈춘다(`~/frozen` true). 그다음 로봇을 들어 시작 자리로 옮겨도 지도가 안 바뀐다
(지도 만들기 중에 들면 기운 라이다로 지도가 틀어짐). 💨 연기를 켜면 ①~③ 을 건너뛰고 그 지도로 ④ 부터 — 물체 지도 비움, 지도 전체 한 바퀴로 위치,
연기 속 수색(경유지)·열화상 방송은 그대로. 그 연기를 끄면 저장한 지도로 멈춘 채 돌아가 다시 켜도 같은 지도를 쓴다.
로봇을 들어 옮겼으면 연기를 켜기 전에 운용 화면 **📌 2D Pose Estimate** 로 그 자리를 찍는다 — 초음파 한 바퀴는 그 자리에서 조금(`hough.max_shift` · `max_turn_deg`)만 고친다
(2026-12-16 사용자 결정 `hough.use_prior: true`: 실물에서 지도 전체 초음파 답이 비슷한 자리끼리 1.0 ~ 1.1 배로 애매해 틀린 곳에서 출발했음).
**↺ 지도 만들기 다시**(`freeze` false)를 눌러야 지금 자리에서 지도 만들기를 이어 간다.

```text
        평상시(지도 만들기)                    연기 켜기 (1 ~ 2 s)                           연기 모드                     연기 끄기 (≈ 0.3 s)
Cartographer ─/tracked_pose→ handover    ① 탐사 돌면 멈춤·목표 기억              smoke_mode: map→odom 붙잡음      ① 그 Nav2 목표 취소
  (TF 안 냄)        │ base 자세 20 Hz     ② finish_trajectory (스캔 끊김 = 지도 얼음)   + 바퀴·IMU·초음파              ② smoke_mode/set_direct false
                    ▼                     ③ 끝낸 뒤 /map 한 장 → handover/map          Nav2: 얼린 /map + 가상 스캔     ③ start_trajectory(첫 자세 =
smoke_mode ── map→odom (늘 하나) ──→      + 파일 slam_<시각>.pbstream·.yaml/.pgm       탐사 목표로 Nav2 주행              지금 map→imu_link, 첫 궤적 기준)
                                          ④ smoke_mode 가 받음 확인(smoke_mode/map)                                   ④ 새 궤적 자세 → 다시 넘김
                                          ⑤ smoke_mode/set_direct true ⑥ 한 바퀴 뒤 목표→Nav2                         ⑤ 탐사 다시 켬(순찰 중이면 안 켬)
```

| 누가 | 무엇을 | 평상시(지도 만들기) | 연기 모드 | 끈 뒤 |
|---|---|---|---|---|
| Cartographer | `/scan` 받기 · `/map` | 궤적 n 이 받고 지도 키움 | 궤적 끝남 — 안 받음, `/map` 은 얼린 그대로 다시 냄 | 새 궤적 n+1 이 같은 `map` 틀에서 이어 그림 |
| `map → odom` TF | 발행자 | `smoke_mode` (Cartographer 자세로 계산) | `smoke_mode` (붙잡고 초음파로 고침) | `smoke_mode` (새 궤적 자세로) — 발행자가 바뀌지 않음 |
| `smoke_mode` | 저장 지도(`map` 자리) | — (아직 없음) | `smoke_slam_handover/map` = 켤 때 얼린 `/map` | 그대로(다음에 켤 때 새로 얼림) |
| Nav2 | 지도 · 장애물 | `/map` · `/scan_obstacles`(=라이다) | `/map`(얼린 것과 같음) · 가상 스캔 · 속도 한도 | `/map` · 라이다 |
| 탐사 `explorer` | 주행 | 켜져 있으면 라이다 + 자기 지도로 `/cmd_vel` | 멈춤(`/explore/enable false`), 가던 목표는 Nav2 가 이어 감 | 다시 켬 — 자기 지도·피하는 칸 그대로 |
| 순찰(임무 BT · click_patrol) | 주행 | Nav2 `/navigate_to_pose` | 같은 Nav2 목표가 끊기지 않고 이어 감 (map 틀이 같아서) | 같음 |
| RViz | `map` 틀 | 같음 | 같음 | 같음 |

- **왜 끌 때 SLAM 을 이어 가나 (얼린 지도 위 AMCL 대신)**: 탐사는 지도가 커져야 끝난다. 얼린 지도 위 AMCL 이면 연기가 걷힌 뒤에도 새 곳을 못 그리고,
  지도 밖(아직 안 그린 곳)으로 가면 AMCL 이 맞출 벽이 없다. AMCL 을 쓰려면 map_server·AMCL 을 지도 만들기 중에도 띄워 두고 지도를 바꿔 넣어야 해 노드가 늘고
  TF 발행자가 둘(Cartographer · AMCL)이 된다. Cartographer 는 끝낸 궤적을 지도에 남긴 채 같은 프로세스에서 **새 궤적을 첫 자세와 함께 시작**할 수 있고
  ([ROS API "start_trajectory"](https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html)), 새 궤적은 이전 서브맵과 겹치면 루프 닫힘으로 묶인다.
  `.pbstream` 을 저장해 Cartographer 를 다시 띄우는 길(`-load_state_filename`)은 프로세스를 내렸다 올려야 해서 그동안 지도·TF 가 끊긴다 — 저장만 해 둔다(나중에 이어 그리기·`assets_writer` 용).
- **첫 자세**: Cartographer 는 새 궤적의 첫 자세를 "다른 궤적의 시각 t 자세 × relative_pose" 로 받고, cartographer_ros 는 t = 0 을 넣는다 →
  첫 궤적의 **첫 노드** 자세 기준이다(cartographer `pose_graph_2d.cc` `GetInterpolatedGlobalTrajectoryPose`). 그래서 `trajectory_query` 로 첫 노드를 받아 `relative = 첫노드⁻¹ · 지금 map→imu_link` 로 넘긴다.
- **TF 발행자 하나**: `mapping.launch.xml map_odom_tf:=false` 면 Cartographer 가 TF 대신 `/tracked_pose` 만 낸다(`cartographer_2d_pose_only.lua` — `publish_to_tf` · `publish_tracked_pose`).
  `navigation.launch.xml localization:=false` 와 짝이다(`sim`·`real.launch.xml` 이 맞춰 줌). `mapping.launch.xml` 만 따로 띄우면 기본 `true` 로 예전처럼 Cartographer 가 TF 를 낸다.
- **팀원 코드는 그대로**: `smoke_mode` 의 `amcl_pose` · `map` 을 launch remap 으로 handover 토픽에 잇고, `smoke_mode/set` 을 `smoke_mode/set_direct` 로 옮겨 handover 가 입구가 된다.
  저장 지도(`localization:=true`)는 remap 이 제자리라 바뀐 것이 없다. `map_saver` 는 이제 두 모드 다 뜬다.
- 설정: `config/smoke_slam_handover.yaml` (넘기는 주기·시각 차 상한·단계 시간 끝·탐사 멈춤/이어 감). 상태: `/smoke_slam_handover/state`(`slam` `entering` `smoke` `leaving`) · `~/status` — `debug:=true`(`real`·`sim.launch.xml smoke_debug:=true`) 일 때만 냄, 같은 글은 로그에 늘 남음.
- 얼린 지도 파일: `<smoke_map_dir>/slam_<날짜_시각>.pbstream`·`.yaml`·`.pgm` (기본 `~/limo_fire_maps`). 저장 지도로 다시 띄우려면 `map:=<그 yaml>`.

### 한계 (지도 만들기 중 연기 모드)

- 연기 속에서 위치가 틀어진 만큼 새 궤적이 어긋난 채 시작한다. 이전 서브맵과의 루프 닫힘이 잡히기 전까지 `/map` 에 벽이 겹쳐 보일 수 있다(시험 결과는 아래).
- 켤 때마다 지도가 새로 얼려져(지도가 그 사이 자람) `smoke_mode` 가 "다른 저장 지도" 로 보고 앞 연기 때 초음파로 더한 칸을 버린다(경고 한 줄). 남기려면 끄기 전에 `/smoke_mode/save_map`.
- 연기 중 탐사는 새 곳을 못 그리므로 멈추고, 가던 목표 하나만 Nav2 로 간다. 탐사 스택으로 도는 순찰(`nav_action:=/explore/navigate_to_pose`)은 연기 모드를 거치지 않는다(이전과 같음).

### 확인한 것 (지도 만들기 중 연기 모드)

2026-11-23 데스크톱 Webots(Humble, `sim.launch.xml slam:=true`). 녹화(/tf · `/sim/ground_truth`)로 쟀다. 자세한 표는 limo_upper_keep/reports/smoke_handover.md.

| 시험 | 결과 |
|---|---|
| 탐사 중 켜기 → 끄기 (office · obstacles · maze, 6 번) | 켜기 0.9 ~ 1.4 s(노드 안, 궤적 끝내기 → 얼린 지도 → 켬), 끄기 0.2 ~ 0.3 s. 탐사가 가던 목표로 Nav2 가 가서 도착 3/3, 끄면 탐사가 다시 켜져 이어 감(20 ~ 43 s 뒤 다 돎) |
| TF 발행자 하나 | 모든 녹화에서 `map → odom` 시각이 거꾸로 간 적 0 (발행자 둘이면 섞임). 켜는 순간 ±3 s `map → odom` 변화 ≤ 7 mm(궤적 끝내기 전 SLAM 고침 제외) |
| 끄고 이어 그리기 | 새 궤적 첫 자세 = 넘긴 자세(차 0 ~ 0.03 m · 3.6°). 연기 속 오차가 1.4 m 까지 커진 판(지도에 없는 뜬 판에 막혀 바퀴가 헛돎)도 끈 뒤 약 7 s 에 이전 지도와 루프 닫힘으로 0.02 m |
| 순찰 대신 Nav2 목표 (obstacles) | 켜기·끄기를 걸친 목표가 전환에 끊기지 않음, 성공 3/4 — 남은 구석 목표 1 개는 연기 속 0.4 m 앞에서 멈춤(연기 모드 자체 한계 — 라이다가 못 보는 뜬 판) |
| 평상시 SLAM TF 품질 | 20 Hz 걸음마다 `map → odom` 변화 99 % 52 mm — 예전 Cartographer 가 직접 낼 때 391 mm(자세는 지금 시각, odom 은 스캔 시각으로 섞어 계산) 보다 작음. 위치 오차 중앙 0.042 m (예전 0.047 m) |
| 저장 지도 (`slam:=false`) | handover 안 뜸, 켜기·끄기 답·Nav2 목표 2/2·갱신 지도 저장(`/smoke_mode/save_map`) 예전 그대로 |
| 얼린 지도 파일 | 켤 때마다 `slam_<시각>.pbstream · .yaml · .pgm` 생김 |

- 못 한 것: 임무 BT(이 PC 에 behaviortree_cpp 가 없어 빌드 안 됨) — 순찰은 같은 Nav2 액션으로 대신 시험. 실물 로봇. 미로(maze) 한 판은 연기 속에서 벽에 부딪혀 로봇이 뒤집힘(초음파 없는 월드라 `hold`) — 넘겨받기가 아니라 연기 모드 주행 자체의 일.

## 지도 초기화

지도 만들기(`mapping.launch.xml` — `real.launch.xml` 기본·`sim.launch.xml slam:=true`) 중에 지금 SLAM 지도를 버리고 **로봇이 선 자리에서 빈 지도로 새로** 그린다.
운용 화면 지도 칸 **🗑 지도 초기화**(두 번 누름) = `ros2 service call /map_reset/reset std_srvs/srv/Trigger`. 답은 다 끝난 뒤 온다(시뮬 3 ~ 7 s).

**방법 — Cartographer 를 다시 띄움.** Cartographer 에는 지도를 비우는 서비스가 없다([cartographer_ros ROS API](https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html)).
`finish_trajectory` + `start_trajectory` 로 새 궤적을 열면 옛 서브맵이 그대로 남아 새 궤적과 같이 최적화되고 `/map` 에도 섞여 그려진다
([ROS Answers "build a new map and clean the old one"](https://answers.ros.org/question/414553/how-can-i-start-to-build-a-new-map-and-clean-the-old-one-in-cartographer),
[google-cartographer 메일링 "pause and resume … finish_trajectory"](https://groups.google.com/g/google-cartographer/c/4_7BtZCvAyg)). 서브맵을 지우는 길(트리머·궤적 삭제)은
cartographer_ros 가 서비스로 내지 않아 `src/external` 을 고쳐야 한다. 그래서 `map_reset` 이 같은 launch 의 `cartographer_node`·`cartographer_occupancy_grid_node`
를 끄고 launch `respawn`(1 s 뒤)이 다시 띄우게 했다 — 새 Cartographer 는 그때 로봇 자리를 원점으로 빈 지도에서 시작한다.
끌 프로세스는 **부모 PID 가 `map_reset` 과 같고 실행 파일 이름이 정확히 같은 것만**(`include/limo_fire_navigation/proc_scan.hpp`) 고른다 — 다른 launch·다른 사람의 Cartographer 는 안 건드린다.
SIGTERM 뒤 `kill_timeout_s`(3 s) 안에 안 끝나면 SIGKILL(끝낼 때 마지막 최적화를 기다리지 않음).

**순서와 같이 비우는 것** (`config/map_reset.yaml`):

| 차례 | 무엇 | 까닭 |
|---|---|---|
| 0 | 연기 모드가 켜져 있으면 거절 | 지도 만들기 중 연기 모드는 얼린 지도·끝낸 궤적 위에서 돈다(`smoke_slam_handover`). 끈 뒤 초기화 |
| 1 | `/explore/reset` — 탐사를 멈추고 판·로봇 지도·본 칸·깊이 층·실패 자리·다시 켬 이어 쓰기를 버림 | 다음에 켜면 새 지도 틀의 지금 자리에서 새 판 (안 비우면 옛 좌표의 본 칸으로 "다 돈 곳" 판정) |
| 1 | `/perception/clear_objects` — 물체 지도 표식을 모두 지움 | 물체 자리는 옛 `map` 좌표라 새 지도에서 엉뚱한 곳을 가리킨다. 다시 보면 다시 쌓임 |
| 1 | `/click_patrol/clear` — 찍은 순찰점을 지움(순찰도 멈춤, `~/limo_fire_patrol.yaml` 도 빈 목록으로) | 순찰점도 옛 좌표 |
| 2·3 | Cartographer 둘을 끄고 respawn 으로 다시 뜬 새 PID 확인 → 새 `/map` 첫 장 기다림 | |
| 4 | Nav2 `global_costmap`·`local_costmap` 비우기 | 옛 지도 틀에 찍힌 장애물 표시 |
| 5 | `/map_reset/epoch`(UInt32, latched) 하나 올림 | 운용 화면이 자기 지도·경로·핀 그림과 `map → odom` 이력을 비움 |

- 탐사·순찰·Nav2 목표·조준을 멈추는 것은 운용 화면이 부르기 전에 한다(한 모드만 바퀴를 모는 규칙과 같은 곳). 서비스를 직접 부르면 탐사·순찰만 1 에서 멈춘다.
- `map → odom`: 지도 만들기에서는 `smoke_mode` 가 Cartographer 자세(`/tracked_pose` → `smoke_slam_handover`)로 낸다. Cartographer 가 꺼진 1 ~ 2 s 동안은 마지막 값을 그대로 내고,
  새 자세가 오면 새 지도 틀로 뛴다(로봇 = 새 원점). 연기 모드 중에는 초기화를 받지 않으므로 얼린 지도 위 연기 주행과 섞이지 않는다.
- Cartographer 가 요청 없이 죽어 respawn 으로 다시 뜨면(지도가 처음부터) `map_reset` 이 1 s 안에 알아채 1·4·5 를 한다 — 옛 좌표 상태가 남지 않게.
- 시뮬 확인(2026-11-24, Webots `limo_fire_world`, Xvfb): 탐사 중 초기화 → 지도·계획 지도·경로가 비고 새로 그려짐, 다시 켠 탐사는 새 판(`시작 자세 …`)으로 정상,
  잇달아 4 번 + 진행 중 한 번 더 부름(거절 "이미 초기화하는 중") + `cartographer_node` 를 SIGKILL(알아채 비움) + 연기 모드 중 거절 → 끈 뒤 초기화·탐사 정상, 찍어서 순찰 중 초기화 → 순찰 멈춤·점 0 개.
  어느 노드도 죽지 않음. 실물은 아직.

## 깊이 장애물 층

Nav2 장애물 지도(전역·지역 costmap)가 라이다(바닥 위 0.111 m 한 면)만 보면 그보다 낮은 것(바닥 전선 1.5 ~ 5 cm, 낮은 상자)과
라이다 위에 걸리는 것(책상 상판·선반, 라이다 위 ~ 로봇 키)을 못 본다. 깊이 카메라로 바닥 위 **0.02 ~ 0.30 m** 에 걸린 것을 막힘으로 더한다.
**기본은 꺼져 있다** — 켜기: `navigation.launch.xml`·`real.launch.xml`·`sim.launch.xml` 에 `nav_depth:=true` (아래 "시뮬 시험" 기준을 다 넘지 못함).

```
깊이 영상 /camera/depth/image_raw (30 Hz, 이미 explorer·object_map 이 받음)
  → depth_obstacles 노드: 가로 8 × 세로 2 픽셀마다 가장 가까운 점 하나 (약 16,000 점, 둘레에 비슷한 깊이가 없는 뜬 픽셀은 거름), 10 Hz
      → /depth_obstacles/mark_points  라이다 점(/scan) 0.15 m 안을 뺀 점 → 표시
      → /depth_obstacles/points       16 × 16 픽셀에 하나 (약 1,200 점) → 지우기 광선 (바닥 점까지)
  → costmap depth_layer (Nav2 내장 VoxelLayer, 전역·지역 둘 다): 바닥 위 0.02 ~ 0.30 m, 센서 1.5 m 안 표시 점은 막힘
```

- 켜고 끄기: `nav_depth:=true` 면 `config/nav2_depth_on.yaml` 이 층 목록에 `depth_layer` 를 넣고 노드를 띄운다. false(기본)면 라이다만 — 전과 같다.
- 값: 높이·거리·지우기는 `config/nav2_params.yaml` `depth_layer` (전역·지역 같은 값, 시뮬 카메라 자리 차이만 `nav2_sim.yaml`),
  노드는 `config/depth_obstacles.yaml` (시뮬 `depth_obstacles_sim.yaml`). 근거는 각 줄 주석, "잠정" 은 실물로 다시 정할 값.
- **카메라 숙임**: 높이는 TF(URDF `camera_pitch`, `robot.launch.xml`·`real.launch.xml` 인자, 기본 0.1250 = 11-20 실측)로 계산한다.
  손으로 고정하는 마운트라 날마다 바뀌어서, 노드가 10 s 마다 바닥 점으로 숙임을 재고 0.5° 넘게 다르면
  `/depth_obstacles/status`·로그에 "권하는 camera_pitch:=…" 를 낸다 — 그 값으로 다시 켠다. TF 가 실제보다 2° 덜 숙이면 0.9 m 밖 바닥이 장애물 고리로 찍힌다(실물 녹화 재생).
- 연기 모드(`/smoke_mode/active` true) 동안은 점을 안 낸다(적외선 패턴이 연기에 가림). 이미 찍힌 표시는 남는다.
- 범퍼 앞 사각: 카메라는 바닥을 앞 0.36 m(실물)부터 본다. 그 안으로 들어간 낮은 물체는 안 보이므로 센서 앞 0.42 m(시뮬 0.48 m)는 지우지 않아 표시가 남는다
  (`depth_clear.raytrace_min_range`). 다만 Nav2 기본 회복 동작(지도 비우기)이 지우면 기억도 사라진다.
- **라이다가 보는 것은 깊이로 표시하지 않는다** (`lidar_mask_m` 0.15 m): 벽·가구 다리·사람 다리는 라이다 층이 표시하고 스스로 지우므로 깊이 층은 라이다 밑(낮은 상자·전선)과
  위(상판·선반)만 맡는다. 안 하면 VoxelLayer 가 면 바로 앞 2 칸을 못 지우는 데(지우기 광선 끝을 0.1 m 앞에서 멈춤) AMCL 자세 흔들림이 쌓여 벽·상자 둘레가 두꺼워지고
  열린 바닥을 지나간 사람 길이 띠로 남았다(Webots 전역 지도 그림). 라이다 장이 1 s 넘게 끊기면 거르지 않고 다 표시한다.
- 아주 빨리 돌 때(|ω| > 2.0 rad/s) 장은 안 내고, 실물 깊이 영상이 늦게 오는 몫(0.075 s, 잠정)만큼 시각을 앞당긴다 — 돌 때 표시가 원호로 번지지 않게.
  제자리 회전(1.5 rad/s)은 낸다 — 꺾는 동안 옆을 봐야 곧 범퍼 앞 사각에 들 낮은 물체를 미리 찍는다.
- RViz: 운용 화면의 Global Costmap·Local Costmap 표시(기본 꺼짐)를 켜면 깊이 층이 같이 보인다. 점은 `/depth_obstacles/mark_points` (PointCloud2).
- **실물에서 바닥이 장애물로 찍힐 때 조정 순서** (한 번에 하나, RViz Global/Local Costmap 으로 확인):
  1. `/depth_obstacles/status` 의 권하는 `camera_pitch:=` 로 다시 켬 (가장 흔한 원인 — 먼 쪽 고리 모양).
  2. 표시 거리 `depth_mark.obstacle_max_range` 1.5 → 1.2 m (먼 바닥 잡음).
  3. 표시 하한 `depth_mark.min_obstacle_height` −0.125 → −0.115 → −0.105 (바닥 위 2 → 3 → 4 cm, 그만큼 낮은 전선은 못 봄).
  4. 그래도 안 되면 `nav_depth:=false` (라이다만 — 전과 같음).
- 방법: Nav2 내장 VoxelLayer (추가 설치 없음). 시간으로 지우는 STVL(spatio_temporal_voxel_layer)은 로봇에 따로 설치해야 하고(`ros-humble-spatio-temporal-voxel-layer`)
  범퍼 앞 사각 기억과 맞지 않아(시간이 지나면 지움) 쓰지 않음 — VoxelLayer 의 약점(자취·번짐)은 라이다로 본 점 빼기로 줄임.
  depthimage_to_laserscan 은 영상 가운데 몇 줄만 한 면으로 접어 높이로 거를 수 없어(숙인 카메라에서는 바닥이 찍힘) 쓰지 않음.
- 시뮬 시험 (Webots `limo_fire_obstacles_nav2depth` — 다리 사이로 라이다가 지나가는 뜬 책상 · 3 cm · 1 cm 전선, `nav_benchmark`, 2026-11-22, 시뮬 여럿이 같이 돌아 부하가 큼.
  그 월드는 2026-11-23 거의 같은 `limo_fire_obstacles_ext`(책상·전선 자리만 조금 다름)로 합쳤다 — 다시 잴 때는 `world:=limo_fire_obstacles_ext`):
  넣기 전 → 후 10 판씩: 뜬 책상 닿음 7 → **0**, 낮은 상자 2 → **0**, 3 cm 전선 5 → 5, 도착 43 → 48 / 90 (두 조건 모두 문에서 자주 막힘).
  동쪽 방만 도는 5 판씩: 낮은 상자 11 → **0**, 3 cm 전선 16 → 10, 도착 35 → 29 / 35.
  남은 문제: 전선을 꺾으면서 가까이서야 보면(범퍼 앞 사각 0.39 m) 못 피함, 전선을 본 뒤 그 곁에서 "출발점이 막힘" 으로 서는 일, Nav2 회복 동작이 지도를 비워 본 것을 잊음.

## 주행 벤치마크 `nav_benchmark` (시뮬 전용)

월드 데이터 파일(`sim/webots/worlds/<월드>.yaml`)의 순찰점을 Nav2 로 차례로 가며 Webots 정답 자세와 비교해 `docs/benchmarks/` 에 표(md)·CSV 를 쓴다.
정답은 `limo_fire_sim` `GroundTruthPose`(월드에서 LIMO `supervisor TRUE`) 의 `/sim/ground_truth` — 평가에만 쓰고 주행·위치 추정에는 안 쓴다.

```bash
ros2 launch limo_fire_bringup sim.launch.xml world:=limo_fire_maze slam:=false viewer:=false   # 먼저 시뮬 — 저장 지도 (Nav2 가 다 켜질 때까지)
ros2 run limo_fire_navigation nav_benchmark --ros-args -p use_sim_time:=true \
  -p world_file:=sim/webots/worlds/limo_fire_maze.yaml -p label:=wheel_imu -p smoke:=true -p report_dir:=docs/benchmarks
```

- `smoke:=true` 면 처음 위치를 라이다(AMCL)로 잡은 상태에서 연기 모드를 켜고 출발한다.
- 목표마다: 결과(성공·중단·시간 초과), 걸린 시간(시뮬), 도착 오차 |정답 − 목표|, 추정 오차 |Nav2 자세 − 정답|, 정답으로 잰 이동 거리.
- 장애물 회피 시험 (월드 데이터 파일에 `contact_boxes` · `movers` · `corner_goals` 가 있으면, 2026-11-20): 목표마다 몸통 사각형과 형상·걷는 사람 사이 가장 좁은 간격, 닿음 횟수(1 cm 미만),
  가장 오래 갇힌 시간(`stuck_m` 0.15 m 안, `stuck_s` 10 s 넘으면 갇힘), 구석 목표 갇힘. 자취는 `<표>_trace.csv`. `-p action_name:=/explore/navigate_to_pose` 면 탐사 스택 주행 목표 서버로 같은 시험.

### 실물 모드 (`real:=true`)

실물에는 `/sim/ground_truth` 가 없다. 사람이 줄자로 잰 로봇 자리(지도 좌표)를 `/real/measured_pose` 로 알려 주면 같은 표(md·CSV)가 나온다.

```bash
# 월드 데이터 파일: patrol 은 지도 좌표 그대로, robot_start 는 없어도 된다 (있어도 안 씀)
ros2 run limo_fire_navigation nav_benchmark --ros-args -p real:=true \
  -p world_file:=<patrol 만 있는 yaml> -p label:=wheel_imu -p smoke:=true -p smoke_localization:=hold \
  -p report_dir:=docs/benchmarks
# 시작 자리 한 번, 그리고 "목표 N 끝 — 로봇 자리를 재서 …" 가 뜰 때마다 (잰 값이 올 때까지 기다림, real_wait 600 s):
ros2 topic pub --once /real/measured_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.20, y: 0.80}}}"
```

- 안전: 시작 자리에서 목표들까지 **직선 구간이 `max_leg`(기본 0.6 m)를 넘으면 시작 전에 막는다.** 주변을 비우고 사람이 곁에 있는 걸 확인한 뒤에만 `-p max_leg:=<m>` 로 올린다(0 = 안 막음).
- 잰 값이 늦으면 이전 값을 그대로 쓰고 오류를 남긴다(그 목표의 오차는 틀림). 이동 거리는 잰 점들 사이 직선이라 시뮬보다 거칠다.
- 시뮬에서 안 쓰고, 실물에서도 아직 안 돌려 봤다(2026-11-17: 빌드만 확인).

## "○○ 로 가" 저장 지도 (`object_goto`)

물체 지도(limo_fire_perception `object_map` `/perception/objects`)에서 물체를 찾아 그 옆 설 자리로 Nav2 로 간다. 저장 지도 주행(`navigation.launch.xml`, 기본 `object_goto:=true`)에서만 쓴다.
탐사 중 "○○ 로 가" 는 explorer 가 같은 토픽을 직접 받는다(limo_fire_explore README "탐사 중 ○○ 로 가") — 둘을 같이 띄우지 않는다.

```bash
ros2 topic pub -1 /explore/goal std_msgs/msg/String "{data: '소화기'}"   # 빈 글 = 지움
ros2 topic echo /explore/goal_status
```

- 설정은 explorer 와 같은 것(`limo_fire_explore/config/explorer.yaml` 의 `/explore/**` 칸 — 클래스 낱말 `goal_class_words` · 설 자리 `stand_*` · `robot_radius` · 탐지기 클래스 목록 `class_files`, `navigation.launch.xml` 이 같이 읽음), `config/object_goto.yaml` 은 Nav2 액션 이름만. 물체 고르기 · 설 자리 코드도 같은 것(`limo_fire_explore/object_pick.h`).
- `sim.launch.xml` · `real.launch.xml` 은 탐사 노드를 띄우면(`explore:=true`, 기본) 이 노드를 안 띄운다(`object_goto:=false`) — 둘이 같은 지시를 받으면 둘 다 몬다.
- 물체 지도는 `perception.launch.xml objects_file:=<지도이름>_objects.txt` 로 읽는다 (`save_map.launch.xml` 이 지도 옆에 저장).
- 지시 글 → 규칙(물체 이름 · 클래스 낱말 `goal_class_words` · 탐지기 클래스 이름), 못 알아보면 상태에 "못 알아봄" 을 냄 → 같은 클래스 중 로봇에서 가장 가까운 것. 설 자리: 물체 둘레 `stand_dist`~`stand_dist + stand_band` 고리에서 `robot_radius` 안이 빈 칸이고 로봇에서 빈 칸으로 이어지는(BFS) 칸 중 길이 가장 짧은 칸, 물체를 바라봄.
  지도에 없으면 상태에 "지도에 없음" 을 내고 물체 지도가 바뀔 때마다 다시 찾는다.
- 2026-11-18: 탐사 모드(`mode: explore` — 지시를 `/explore/instruction` · `/explore/target_class` 로 넘기던 것)를 explorer 안으로 옮기고 이 노드는 저장 지도만 남김. `~/goal` · `~/status` · `~/target` · `~/overlay` → `/explore/goal` · `/explore/goal_status`.
- 확인 (2026-11-17, PC): 저장 지도 lab_1116b + 가짜 물체 지도(의자 (1.5, 0.5)) → "의자" 에 설 자리 (0.43, 0.02)(물체에서 1.17 m). 탐사 중 설 자리를 `/explore/goto` 로 바로 주던 `direct` 모드는 2026-11-17 지움.
