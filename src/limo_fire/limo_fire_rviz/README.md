# limo_fire_rviz — 운용 화면 패널·화면 글

운용 화면(`limo_fire_description/rviz/limo_fire.rviz`)에 기본으로 붙는 RViz2 패널 플러그인(탐사·연기 모드·순찰)과
화면 글 노드(초음파 거리).

## 초음파 거리 글 (`sonar_overlay` 노드, 화면 오른쪽 위)

| 부분 | 하는 일 |
|---|---|
| 입력 | `/ultrasonic/front_left`·`front_right` (sensor_msgs/Range) — 실물 `esp32_bridge`, 시뮬 `sonar_sim_node` 같은 토픽 |
| 출력 | `/viewer/sonar_overlay` (rviz_2d_overlay_msgs/OverlayText, transient local) → 화면 TextOverlay "초음파 거리" |
| 글 | `초음파 좌 0.38 m · 우 메아리 없음`. 이름 색은 원뿔 색(좌 주황·우 보라)과 같음 |
| 상태 | 거리(`near_m` 보다 가까우면 주황) · 메아리 없음(+inf) · 끊김(`stale_s` 넘게 안 옴) · `—`(아직 안 옴) |

- `viewer.launch.xml` 이 RViz 와 같이 띄운다 — 센서 점검(`robot.launch.xml viz:=true`)·실물·시뮬·주행 어디서나 같은 화면.
- 원뿔(Range 표시)은 화면 배율에 따라 작고 메아리 없음이면 아예 안 그려져서, 센서가 살아 있는지를 숫자로 따로 본다.
- 값은 `config/sonar_overlay.yaml` (토픽·이름·색·갱신 0.2 s·끊김 1.0 s·가까움 0.6 m·크기).

확인 (2026-11-23, 이 PC Docker Humble): 빌드 경고 없음, `test_sonar_text` 통과, 가짜 Range 로 `—` → `0.38 m`/메아리 없음 → 끊김 순서로 바뀜.
화면에 그려지는 모양은 아직 못 봄(로봇 화면에서 볼 차례).

## 탐사 패널 (`limo_fire_rviz/ExplorePanel`, 화면 왼쪽 아래 "Explore")

| 부분 | 하는 일 |
|---|---|
| 대상 | 합친 탐사 `/explore/explorer` (위층 규칙 + 아래층 A* 경로 추종) — [limo_fire_explore](../limo_fire_explore/README.md) |
| 버튼 **Auto explore OFF (누르면 시작)** / **ON (누르면 멈춤, 초록)** | `/explore/enable` (std_srvs/SetBool) 에 true / false. 끄면 로봇이 선다 |
| 상태 | `running`(탐사 중) · `done`(끝 — 다시 누르면 처음부터) · `idle`(멈춤) · `paused`(리모컨·닿음) · `노드 없음`(서비스가 안 보임 — 버튼 꺼짐) |
| 아래 회색 줄 | `…/status` 한 줄 (목표·프론티어 수·지도 넓이, 끝나면 걸린 시간) |

- 상태는 `/explore/state`(transient local)에서 온다. 옛 고르기(Nav2 프론티어 탐사 · 탐사 RL)는 지웠다 — 탐사는 하나다.
- 상태 `navigating` (2026-11-20): 탐사 노드가 순찰 주행 목표(`/explore/navigate_to_pose`)로 가는 중 — "주행 목표로 가는 중" 으로 보이고, 버튼을 누르면 목표를 끝내고 탐사를 켠다.
- 노드는 패널이 띄우지 않는다. `app.launch.xml`(limo_fire_explore)이 띄운다 — 실물 `real.launch.xml`, 시뮬 `sim.launch.xml slam:=true`.
- 패널이 안 보이면: 메뉴 Panels → Add New Panel → `limo_fire_rviz/ExplorePanel`. 목록에도 없으면 이 패키지를 빌드하고 `source install/setup.bash` 한 터미널에서 RViz 를 띄웠는지 본다.

## 연기 모드 패널 (`limo_fire_rviz/SmokePanel`, "Smoke")

| 부분 | 하는 일 |
|---|---|
| 버튼 **연기 모드 OFF (누르면 켬)** / **ON (누르면 평상시로, 회색)** | `/smoke_mode/set` (std_srvs/SetBool) 에 true / false — [limo_fire_navigation 연기 모드](../limo_fire_navigation/README.md#연기-모드) |
| 상태 | 평상시(라이다로 AMCL) · 연기 모드 — 바퀴 + IMU + 초음파 벽 맞추기(`wall`) · 바퀴 + IMU 만(벽 맞추기 쉼: 까닭, **주황**) · 바퀴 + IMU 만(`hold`) · `노드 없음` |
| 센서 줄 (켰을 때) | 라이다는 위치 추정에 안 쓰고 장애물 지도엔 저장 지도 벽 + 초음파로 찾은 장애물(가상 스캔)만, 카메라는 주행에 안 씀 |
| 갱신 지도 줄 · 버튼 **갱신 지도 저장** | 초음파로 더한 칸 수(나와도 남음). 버튼 → `/smoke_mode/save_map` (std_srvs/Trigger) — 원본 지도는 두고 `~/limo_fire_maps/<원본>_smoke_<날짜_시각>.yaml` 로, 저장한 경로가 회색 줄에 |
| 아래 회색 줄 | 연기 속 추정 불확실성 1σ(위치 m · 방향 °, `/smoke_mode/pose`), 노드가 거절하면 그 까닭 |

- 상태는 `/smoke_mode/status`(limo_fire_msgs/SmokeStatus, transient local)에서 온다. 화면에 "Smoke Pose" 로 연기 속 추정 자세와 불확실성 타원,
  "연기 갱신 지도" 로 저장 지도 + 초음파로 찾은 장애물이 보인다(꺼 둔 "연기 가상 스캔" 을 켜면 장애물 지도로 가는 스캔).
- 저장 지도(`real.launch.xml` · `sim.launch.xml` 기본)와 지도 만들기(`slam:=true`) 둘 다 같은 버튼이다. 지도 만들기 중이면 그때까지 만든 지도를 얼려 그 위에서 연기 모드로 가고,
  끄면 지도 만들기·탐사를 이어 간다 ([지도 만들기 중 연기 모드](../limo_fire_navigation/README.md#지도-만들기-중-연기-모드), 켜기 1 ~ 2 s). 저장 지도에서 아직 2D Pose Estimate 로 위치를 안 잡았으면 노드가 거절하고 까닭이 회색 줄에 뜬다.
- 라이다·카메라 드라이버를 끄는 것이 아니라 주행(위치 추정·장애물 지도)이 그 값을 안 받게 끊는다 — 나올 때 AMCL 이 라이다로 다시 맞추고, `LaserScan` 표시(빨강)로 실제 벽과 추정이 얼마나 벌어졌는지 볼 수 있다.

실물에서 써 보기 (저장 지도):

1. `ros2 launch limo_fire_bringup real.launch.xml` (지도 기본 `lab_1116b`, 다른 지도는 `map:=…`)
2. RViz **2D Pose Estimate** 로 처음 위치 → 초록 입자가 모이고 라이다(빨강)가 지도 벽에 겹칠 때까지
3. **Smoke** 패널 버튼 → `연기 모드 ON` (속도 한도 `smoke_mode.yaml speed_limit`)
4. 리모컨 SWB 위(오토) → **Nav2 Goal** 로 목표 — 한 번에 움직이는 거리는 정한 범위 안
5. 도착하면 빨강 스캔이 지도 벽에서 벌어진 만큼이 바퀴 + IMU 오차. 버튼을 다시 눌러 평상시로 → AMCL 이 다시 맞춤

```bash
colcon build --packages-select limo_fire_rviz   # Qt5 · rviz_common (ROS 2 Humble 데스크톱 설치에 들어 있음)
```

확인 (2026-11-11, 이 PC): 빌드 경고 없음, 화면 없는 X(Xvfb)에서 `rviz2 -d limo_fire.rviz` 가 패널을 불러옴(플러그인 오류 없음),
덕트호스 미로 시뮬에서 상태가 idle → running → idle → running → done 으로 바뀜. 젯슨에서는 아직 빌드 안 해 봄.

연기 모드 패널 확인 (2026-11-18, 젯슨 Humble): 빌드 경고 없음, 플러그인 등록·기호 확인. 화면에 띄운 확인은 아직 — 로봇 화면에서 할 차례.

연기 모드 패널 상태·저장 버튼 (2026-11-23, 이 PC Docker Humble): 빌드 경고 없음. `/smoke_mode/status`·저장 서비스는 노드 쪽에서 확인했고, 패널을 화면에 띄운 확인은 아직.
