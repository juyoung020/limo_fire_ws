# limo_fire_viewer — 운용 화면 통합 뷰어 (Rust)

운용 화면 하나 — **창 하나·프로그램 하나·명령 하나**. 옛 RViz 화면(설정 파일·패널 패키지·초음파 글 노드)을 대신하고, 2026-11-24 실물에서 확인한 뒤 RViz 쪽은 지웠다.
시연 때 로봇을 모는 사람이 한눈에 "로봇이 어디서 무엇을 하고, 불·소화기·사람이 어디 있고, 지금 괜찮은가"를 보고 네 모드(순찰·탐사·발사·연기)를 단추로 바꾼다.

- 까닭: 실물 Jetson 에서 RViz 가 CPU 67 % 를 먹어 탐사 입력이 끊겼다(2026-11-23). 이 뷰어는 PC 에서 테일스케일로 로봇을 볼 수 있어 로봇에 화면 부담이 없다.
- 구조: ROS 스레드(r2r — rcl 위 Rust 바인딩)가 토픽을 받아 그릴 꼴로 바꿔 두고, 화면 스레드(egui/eframe, OpenGL)는 **새 메시지가 왔을 때만** 초당 10 장 안에서 다시 그린다.
  꺼진 표시는 구독하지 않는다. 지도는 `*_updates` 증분만 텍스처에 덮어쓴다. 영상은 JPEG 판을 받아 칸 폭으로만 풀고 초당 10 장 넘게 오면 남는 장은 풀지 않는다.

## 실행

```bash
ros2 launch limo_fire_viewer viewer.launch.xml [use_sim_time:=true] [fixed_frame:=base_link]   # 같은 컴퓨터·같은 망
ros2 launch limo_fire_bringup sim.launch.xml                                                    # 시뮬 (기본으로 뷰어가 뜸, 화면 없이면 viewer:=false)
ros2 launch limo_fire_bringup real.launch.xml                                                   # 로봇 화면에서 (기본 — 로봇 쪽도 다 같이 뜸)
```

### PC 에서 로봇 보기 (테일스케일)

테일스케일은 멀티캐스트를 넘기지 않아 DDS 가 서로를 못 찾는다. 뷰어에 로봇 주소를 주면 그 주소로 직접(유니캐스트) 찾는다.

1. **로봇**: 노드를 띄우는 터미널마다 `source ~/limo_fire_ws/env.sh` 뒤
   `export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/limo_fire_ws/src/limo_fire/limo_fire_bringup/config/fastdds.xml`
   (env.sh 기본 `fastdds_localhost.xml` 은 UDP 를 127.0.0.1 로 묶어 밖에서 안 보임 — [limo_fire_bringup README "PC 에서 로봇 보기"](../limo_fire_bringup/README.md)),
   그리고 `ros2 launch limo_fire_bringup real.launch.xml viewer:=false` (로봇에서는 화면을 띄우지 않음).
2. **PC**: `ROS_DOMAIN_ID` 를 로봇과 같게 하고 `ros2 launch limo_fire_viewer viewer.launch.xml robot:=<로봇 테일스케일 IP 또는 MagicDNS 이름>`.
   뷰어가 이 프로세스만 쓰는 Fast DDS 설정(초기 상대 = 로봇, 참가자 32 개까지)을 만들어 쓴다(`src/main.rs remote_dds_profile`).
   Humble 의 Fast DDS 2.6 은 XML 안 `${환경변수}` 를 펴지 않아(이 PC 에서 확인) 파일을 실행 때 만든다.
3. 대역폭: YOLO 결과 영상은 JPEG 판(`/perception/detection_image/compressed`, 받는 쪽이 있을 때만 로봇이 만듦). 지도는 처음 한 장 뒤 증분만.

PC 빌드(한 번): `sudo apt install cargo libclang1 ros-humble-rviz-2d-overlay-msgs ros-humble-nav2-msgs` 뒤
`colcon build --packages-select limo_fire_msgs limo_description limo_fire_description limo_fire_perception limo_fire_viewer`.

## 화면

흰 바탕, 옅은 회색 칸, 둥근 큰 단추. 색은 뜻이 있는 것만: 불 빨강 `#D7263D` · 소화기 빨간 네모 `#C8102E` · 비상구·정상 초록 `#1F9D55` · 로봇 노랑 `#F2B705` ·
우리 경로 파랑 `#2F7DD1` · 경고 주황 `#E07A1F` · 장애물 층 청회 `#7C8DA6`. 지도는 피난 안내도 꼴 평면도(빈 칸 `#F3F5F7` · 벽 `#2F3A46` · 모름 `#C9D1D9`).
색만으로 뜻을 말하지 않게 상태에는 늘 글이 같이 있다. 글꼴은 한 가족 두 굵기(Pretendard 를 `~/.local/share/fonts` 에 두면 그것, 없으면 Noto Sans CJK), 크기 12·14·18.

```
┌ 모드 단추: [📍 순찰 ●꺼짐] [🗺 탐사 ●탐사 중] [🎯 발사 ●대기] [💨 연기 ●꺼짐]   ● 라이다 0.1s ● 위치 0.1s ● 바퀴 0.0s  화면 CPU  [🔎 토픽 보기] ┐
├ 영상 칸 (28 %)        ┬ 지도 ─────────────────────────────────────────┬ 조작 칸 (24 %) ───┤
│ 카메라 + YOLO 겹침    │ [🔥 불 1곳 가장 가까운 불 3.5 m  보기]   [+][−]  │ 고른 모드의 큰 단추  │
│ 열화상 │ 레이더 화면  │  평면도 + 표지(불꽃·소화기·비상구·사람)         │ 1~3 개 + 상태 2 줄   │
│ (나란히)               │  로봇(노랑 화살)·경로(파랑)·탐사 후보·초음파 부채꼴│ ─────────          │
│ 가까운 장애물(초음파   │                         [⌖ 로봇 따라가는 중]    │ 찾은 물체 (보기·가기)│
│  좌·우, 레이더) 숫자   │ [🚩 2D Goal Pose] [📌 2D Pose Estimate]            │                    │
└──────────────────────┴───────────────────────────────────────────────┴────────────────────┘
```

| 하는 일 | 어떻게 |
|---|---|
| 탐사 시작·멈춤 | 🗺 탐사 → **▶ 탐사 시작** / **■ 탐사 멈춤** (`/explore/enable`) |
| 지도 저장 | 🗺 탐사·🎯 발사 → **💾 지도 저장** / **↺ 지도 만들기 다시** (`/smoke_slam_handover/freeze`, 지도 만들기 때만) — 저장 뒤 로봇을 옮기고 💨 연기 모드를 켜면 그 지도로 |
| 순찰점 찍고 순찰 | 📍 순찰 → **📍 순찰점 찍기** → 지도를 누름(여러 번, 노란 안내 띠가 뜸) → **✔ 점 찍기 끝** → **▶ 순찰 시작** (`/clicked_point`, 임무 BT 가 떠 있으면 `/mission/set_patrol`, 없으면(`real.launch.xml` 기본) 찍어서 순찰 `/click_patrol/start`·`stop` — 이때 "순찰 중" 은 이 화면이 출발시킨 뒤 멈추거나 점이 0 개가 될 때까지). 지우기는 **↩ 마지막 점 지우기**·**🗑 모두 지우기**. 지도에 번호 핀(1, 2, 3…)과 핀 사이 실제로 갈 길(점이 바뀔 때마다 구간마다 Nav2 계획기 `/compute_path_to_pose` 에 하나씩 물어 캐시, 지도가 바뀌면 `replan_s` 마다 다시 — 못 구한 구간은 빨간 점선 + "경로 없음"), 순찰 중 지금 가는 구간은 실제 주행 경로(`/plan`·`/explore/plan_path`)를 굵게, 누른 자리에는 받기 전 임시 핀, 순찰 중 지금 가는 점은 초록 (`/patrol/route`·`/click_patrol/markers`, 임무 BT 순찰이면 Nav2 `/plan` 끝) |
| 지도 초기화 | 지도 왼쪽 아래 **🗑 지도 초기화** → 3 s 안에 한 번 더(주황 "한 번 더 누르면 비움") — 실수 방지로 두 번 누름. 지도 만들기(`slam:=true`, `/map_reset/reset` 이 떠 있을 때)만 보이고 연기 모드 중에는 못 누름. 누르면 바퀴를 모는 것(탐사·순찰·Nav2 목표·조준·물체로 가기)을 먼저 다 멈추고 `/map_reset/reset` — Cartographer 를 다시 띄워 로봇이 선 자리에서 빈 지도로 새로 그림, 탐사 판·물체 지도·찍은 순찰점도 비움([limo_fire_navigation README "지도 초기화"](../limo_fire_navigation/README.md#지도-초기화)). 진행 한 줄(`/map_reset/status`)이 단추 위에. `/map_reset/epoch` 가 바뀌면(다른 화면이 눌러도) 이 화면의 SLAM 지도·탐사 계획 지도·경로·마커·물체·순찰점 그림과 `map → odom` 이력을 비움 |
| 연기 모드 | 💨 연기 → **💨 연기 모드 켜기** / **■ 끄기** (`/smoke_mode/set`, 바꾸는 동안 연기 모드 노드가 내는 까닭 글을 보임). **💾 연기 중 찾은 장애물 지도로 저장** (`/smoke_mode/save_map`)은 초음파로 더한 칸이 있고 지도 저장(`/map_saver/save_map`)이 떠 있을 때만 보임 |
| 조준 | 🎯 발사 → **🎯 조준 시작** (누르면 바로 `/launcher/approach_aim/start`, 조준 노드가 거절하면 그 까닭 한 줄), 불을 찾으면 지도 위 불 띠의 **🎯 이 불로 조준** 도 같은 요청. **■ 조준 취소** |
| 쏘기 전 점검 | 🎯 발사 칸 위: 조준 노드 `~/metrics` 의 점검 불빛(표적·리모컨 오토·주행 모드·지도 위치·정지·costmap·발사대 TF·발사대 상태) — 빨강이면 할 일 한 줄. 아래 거리·좌우 막대(초록 띠 = 허용, 바늘 = 지금, 보정 반영) |
| 발사 기록 | 조준 노드가 쏘기 직전(`wait_shot`)이 되면 그때 거리·좌우·보정 각과 화면 영상(PNG)을 남김. **명중 / 넘어짐 / cm + ◀ 왼쪽 · 오른쪽 ▶** 로 결과를 넣으면 `~/launcher_shots/shots.jsonl` 에 한 줄. 결과가 두 발 넘으면 남은 휨 평균·흩어짐과 `aim_yaw_bias_deg` 추천값(흩어짐이 과녁 반폭보다 크면 기구부터) |
| 조준 후보 | 지도에 조준 노드 `~/candidates`: 정지 거리 고리 ± 허용(초록), 이동 한도 원(주황, 한도 5 m 이하일 때), 후보 7 개(초록 고름·빨강 막힘·회색 안 봄)와 번호·막힌 까닭 |
| 여기로 가기 (Nav2) | 지도 왼쪽 아래 **🚩 2D Goal Pose** → 갈 곳을 누른 채 바라볼 쪽으로 끌었다 놓기 (`/goal_pose`) |
| 위치 다시 잡기 (AMCL) | **📌 2D Pose Estimate** → 로봇 자리를 누른 채 앞쪽으로 끌기 (`/initialpose`, 공분산 0.25·0.25·0.0685) |
| 물체로 가기 | 찾은 물체 행 누르면 지도가 그리로, **가기** = 탐사 지시 글 "fire-1 로 가" (`/explore/goal`) — 탐사가 꺼져 있어도 그 물체 앞까지 가서 멈춤. 닿는 순간 보냄(아래 "터치"), 줄 순서는 손가락·마우스가 목록 위에 있는 동안 고정, 목록은 칸 높이를 다 씀. 목록 아래 한 줄: "보냄 → 답 기다리는 중" → 탐사 노드 답(`/explore/goal_status`: 가는 중·도착·못 감 까닭), `reply_timeout_s` 안에 답이 없으면 "탐사 노드 응답 없음", 받는 노드가 없으면 "구독 0". `/rc_state` 가 오는데 오토(SWB 위)가 아니면 목록 위에 "가기 안 됨: 리모컨이 오토가 아님" |
| 지도 옮기기·확대 | 한 손가락(마우스) 끌기·두 손가락 벌리기/모으기·바퀴, 또는 **+ / −**, **⌖ 로봇으로** |
| 녹화 | 위 띠 모드 단추 옆 **⏺ 녹화** 하나로 시작·멈춤(확인 창 없음) — 녹화 노드 `/recorder/record`([limo_fire_recorder](../limo_fire_recorder/README.md)), 이름 `~/limo_bags/MMDD_HHMM_<지금 모드>`. 녹화 중이면 단추가 빨간 **■ 녹화 멈춤**, 옆에 빨간 점·경과·크기 MB·남은 디스크·구독 수, 구독 0·크기 안 늘어남·디스크 부족 자동 멈춤은 주황 한 줄. 녹화 노드가 없으면 단추가 꺼지고 까닭 |
| 토픽 보기 | **🔎 토픽 보기** → 토픽 목록(형·Hz·끊긴 것 빨강) → 누르면 그 토픽만 받아 내용(필드 펼침)·받은 간격 그래프·값 그래프(Range·Temperature·숫자 data)·영상. 닫으면 구독도 끊음 |

ESP32 센서(열화상·초음파·레이더)가 안 오면 칸 아래 까닭 한 줄: 다리가 내는 발사대 상태(`/launcher/state`, latched)로 가린다 —
없음 = 다리 노드가 안 떠 있음, `disconnected` = 다리는 떴지만 포트(`/dev/esp32`)·펌웨어와 연결 안 됨, 그 밖 = 연결됐는데 그 센서 줄만 안 옴(배선).
레이더가 안 들어와 연기 속 수색이 열화상으로 사람을 찾는 중이면(`/smoke_search/people_sensor` = `thermal`) 같은 칸과 연기 모드 칸에 주황 글 "레이더가 안 들어옴 — 레이더 대신 열화상으로 사람을 찾습니다". 둘 다 안 들어오면 "사람을 못 찾습니다".

입력 상태 점(위 오른쪽): 라이다(`/scan`)·위치(`map→odom`)·바퀴(`odom→base_link`)를 마지막으로 받은 뒤 0.3 s 넘으면 주황 "늦음", 1 s 넘으면 빨강 "끊김" — 2026-11-23 실물 머뭇거림이 0.3 s 끊김이었다.
1366×768 화면에서는 영상 칸이 세로로 굴고, 위에 **◀ 영상 접기** 단추가 생긴다.

**발사 안전**: 화면에서 장전·발사(c·f·s)·자동 임무(a)·재장전 확인(r)·레버 끔(x)은 하지 않는다 — 발사대 터미널(`launcher_terminal`)에서만. 조준 시작은 확인 단계 없이 바로 보낸다:
움직임은 리모컨 오토(SWB 위)일 때만 섀시가 받고, 조준 노드가 자체 조건(물체 지도의 불·발사대 상태 등)으로 거절한다. 공은 조준 노드를 `auto_fire_enabled:=true` 로 띄우고
ESP32 다리 `launcher.firing_enabled` 도 켰을 때만 나간다(둘 다 기본 꺼짐 — `limo_fire_hardware` README).

**임무 흐름 띠**(모드 단추 아래 "지금 단계"): 임무 BT 현황판(`/mission/overlay`)이 오면 그 단계 그대로, 없으면 순찰·탐사·연기 → 불 발견 → 접근·조준 → 조준 완료를 모드 상태·물체 지도·조준 상태로 이어 보인다.

**불 대응 단추**(불 감지 단추 왼쪽): 임무 BT(불을 보면 탐사·순찰을 멈추고 다가가 조준·발사)를 켜고 끈다. 초록 "● 불 대응 켜짐" · 흰색 "○ 불 대응 꺼짐" · 회색 "불 대응 없음"(임무 노드가 안 뜸).
켤 때는 확인 창을 거치고(리모컨 오토면 불을 보는 순간 움직이고 쏨, 조준 노드가 없으면 알림), 끌 때는 바로 — 가던 길·조준을 취소한다. 꺼져 있으면 순찰 단추는 찍어서 순찰(`click_patrol`)로 돈다.
만든 까닭: 2026-12-16 실물에서 다른 시험용으로 `bt:=false` 로 띄운 스택인 줄 모르고 탐사해, 불을 찾아 지도에 올리고도 발사로 안 넘어갔다. 켜져 있는지 화면에 보이고, 다시 띄우지 않고 켜게 했다.

**불 감지 단추**("지금 단계" 왼쪽, 좁은 화면에서는 그 아래 줄): 불이 왜 감지되지 않는지. 카메라 → 불 탐지 → 점수 → 거리 순서로 보고 처음 막힌 곳을 주황 "⚠ 불 감지 안 됨: 거리 못 잼" 처럼 보인다
(카메라 안 들어옴 · 불 탐지 꺼짐 · 불인지 확실하지 않음 · 불이 끊겨 보임 · 거리 못 잼). 화면에 불이 없거나 감지됐으면 회색. 누르면 무슨 일인지·할 일과, 보이다가 놓쳤으면 몇 초 전 까닭이 나온다.
임무 BT 없이도 동작하고, 기준(`panels.fire` min_score·min_hits)은 BT `IsFireDetected` 와 같게 둔다. 판정은 `src/fire_watch.rs`.

## 터치 (실물 로봇 화면은 터치스크린)

2026-11-24 실물: "가기가 잘 안 눌린다, 스크롤이 자꾸 되고, 끌어서 눌러야 눌리는 것 같다". 원인(egui-0.27.2·egui-winit-0.27.2·winit-0.29.15 소스):

- X11 에서 winit 은 XI2 터치(`XI_TouchBegin`…)를 받고 egui-winit 가 이를 "Touch + 왼쪽 단추 누름/뗌 + PointerGone" 으로 바꾼다 — 그래서 마우스 클릭 규칙이 손가락에 그대로 걸린다.
- egui 클릭은 누른 자리에서 **6 px**(`MAX_CLICK_DIST`) 넘게 움직이거나 **0.8 s**(`MAX_CLICK_DURATION`) 넘게 누르면 버려진다(0.27 은 설정 못 함, 0.29 에서야 `InputOptions`).
- ScrollArea 의 끌어 굴리기(기본 켬)는 안쪽을 `Sense::drag` 로 덮어, 단추를 누르는 순간 칸이 "끌림" 이 되고 손가락이 조금만 움직여도 굴러 단추가 손가락 밑에서 빠진다.
- 앞 고침(7313c862)은 "누르는 장에 `is_pointer_button_down_on`" 만 봤는데, 바쁜 장(영상·지도)에 짧은 탭의 누름·뗌이 한 장에 같이 오면 그 장에 이미 거짓이라 놓친다.

고친 것 (`src/touch.rs`, 설정 `touch:`):

- 모든 단추는 **닿는 순간 한 번** 보냄 — 따로 온 누름이면 그 장, 한 장에 같이 온 누름·뗌이면 클릭으로. 미끄러짐·길게 누름과 무관. 누른 단추는 0.35 s 파랗게 빛남.
- 모든 스크롤 칸(왼쪽 영상 칸·오른쪽 조작 칸 바깥·찾은 물체 목록·토픽 보기)은 끌어 굴리기를 끄고 굵은 막대(22 px) + 넘칠 때 아래 **▲ 위로 · ▼ 아래로** 단추로만 굴림.
- 주요 단추 높이 48 px(모드·큰 단추·가기·지도 위 단추), 작은 단추 44 px, 누름 반경 8 px.
- 지도: 지도 위 단추·띠 위에서 시작한 누름은 지도 끌기·지도 누름이 아님. 순찰점은 누른 자리에서 20 px(`tap_slop_px`) 안에서 떼면 찍힘, 목표·위치는 누른 자리 → 뗀 쪽 방향.
  두 손가락이면 확대·옮기기(누름 아님).
- 좁은 화면(< `narrow_px`)에서는 위 오른쪽 상태 글을 둘째 줄로 내려 모드 단추를 덮지 않게.
- 터치가 뷰어까지 오는지 보려면 `LIMO_VIEWER_INPUT_LOG=1` 로 띄움 → 장마다 `touch Start (x,y) · 누름 …` 한 줄.

## 설정 (`config/viewer.yaml`)

표시 하나 = `displays` 항목 하나(`type`: grid · map · path · polygon · marker_array · particle_cloud · pose_cov · laser_scan · robot_model · axes ·
text_overlay · image · range · pose_array · point_cloud2 · tf · temperature · objects). 화면에는 표시를 켜고 끄는 목록이 없다 — `enabled` 로 정한다.
지도 색표 `scheme`: plan(평면도) · quiet(장애물 층) · occupied(막힌 칸만) · map · costmap · raw(RViz 와 같은 값). 패널이 부르는 이름은 `panels:` 에.

## RViz 대응표 — 어디로 갔나

옛 RViz 화면(2026-11-24 지움)의 표시 35 개(묶음 5 개 안 포함)·도구 6 개·보기, 패널 3 개(탐사·연기·순찰), 초음파 거리 글 노드.
"뷰어" 칸: **화면** = 기본 화면에 보임, **설정** = `viewer.yaml enabled` 로 켜야 보임(화면 목록 없음), **뺌** = 뷰어에 두지 않음(까닭). 확인: B 녹화 · W Webots · M 손으로 낸 메시지 · — 구현만.

| RViz | 뷰어 | 확인 |
|---|---|---|
| Grid (꺼짐) | 설정 | — |
| Map `/map`·`/map_updates` | 화면 — 평면도 색 | B·W |
| 연기 갱신 지도 `/smoke_mode/map` | 화면 — 막힌 칸만 청회 | W |
| Nav2 Global: Global Costmap(꺼짐) · Path `/plan` · Polygon(꺼짐) | 설정 · 화면(파랑) · 설정 | Path W |
| Nav2 Local: Local Costmap(꺼짐) · Local Plan · Polygon | 설정 · 화면(옅은 파랑) · 화면(노랑) | Polygon W |
| 우리 회피·탐사: 계획 지도 · A* 경로 · 지역 계획기 궤적 · 발자국 · 사람 | 화면 — 청회 층 · 파랑 · 옅은 파랑 · 노랑 · 마커 | W |
| AMCL Particles | 화면 — 청회 화살 | W |
| Smoke Pose (공분산) | 화면 | W |
| LaserScan · 연기 가상 스캔(꺼짐) | 화면(짙은 점) · 설정 | B·W |
| RobotModel · Robot(Axes) | 화면 — 로봇 모양 + **노랑 로봇 화살**(축 대신) | B·W |
| Objects `/perception/markers` (아이콘·이름표) | 설정(꺼짐) — 대신 **물체 표지**(`/perception/objects`: 불꽃·소화기 빨간 네모·초록 비상구·사람·문·계단, 겹치지 않는 이름표 "불 1 3.5 m", 불 위험 원 1 m) + **찾은 물체** 칸 + **불 감지 띠** | W |
| Click Patrol `/click_patrol/markers` | 화면 | — (BT 없음) |
| Goal · Candidates | 화면 — 후보 점·프론티어·선만 | W |
| Candidates 글(cand_text)·쉬는 덩어리·자취 | **뺌** — 탐사 디버그(개발 확인은 토픽 보기·RViz) | |
| Candidates text · Summary · Mission (화면 글) | **뺌**(설정으로는 켤 수 있음) — 후보 글은 디버그, 물체 현황은 찾은 물체 칸·불 감지 띠, 임무 글은 순찰 칸이 같은 정보 | |
| 초음파 거리 글 (sonar_overlay) | 화면 — **가까운 장애물** 칸 한 곳 (지도에는 부채꼴만, 0.6 m 보다 가까우면 주황) | W·M |
| YOLO 영상 | 화면 — 가장 큰 영상. 결과 영상(JPEG 판)이 없으면 카메라 원본 + 탐지 상자·클래스·신뢰도·분할 반투명을 뷰어가 겹침 | B(카메라)·W(정답 탐지 겹침) |
| 센서(ESP32): 초음파 왼·오 · 레이더 · 열화상 | 화면 — 초음파 부채꼴 / 레이더는 **레이더 화면**(열화상 옆 칸: 위 = 로봇 앞, 1 m 눈금, 표적 점·거리, 3 m 밖은 테두리에 빈 점, 끊기면 "신호 없음"과 까닭) + 지도에 보라 시야 부채꼴(좌우 60°, 3 m)과 표적마다 점·선·"레이더 2.3 m"(3 m 밖은 옅게, 끊기면 지움) / 열화상 칸(열 색 + 최고 온도 자리 + 색 막대) / 숫자는 가까운 장애물 칸 | W·M |
| (새로) 열화상 최고 온도 `/thermal/max` | 화면 — 열화상 칸 제목 옆 | W |
| 센서 점검: 뎁스 점구름 · TF (꺼짐) | 설정 | W |
| 도구 Move Camera | 지도 끌기·바퀴·+/− | W |
| 도구 2D Pose Estimate · 2D Goal Pose · Publish Point | 단추 **📌 2D Pose Estimate** · **🚩 2D Goal Pose** · **📍 순찰점 찍기** | W |
| 도구 Select · Measure | **뺌** — 개발용 | |
| 보기 TopDownOrtho Scale 70 · Target base_link · Fixed map | 화면 (`fixed_frame:=`) · **⌖ 로봇으로** | B·W |
| 패널 Displays (35 개 켜고 끄기) | **뺌** — `viewer.yaml enabled` | |
| 패널 Explore · Smoke · Patrol | 화면 — 모드 단추를 누르면 그 모드 칸 (같은 서비스) | W / 가짜 서버 |
| (없음) 발사 | 화면 — 상태 2 줄 + 조준 시작(바로)·조준 취소, 불 띠 "이 불로 조준" | W |
| (없음) 레버 끔 | **뺌** — 발사대 터미널 x | |
| (없음) 탐사 상태 긴 줄 · 마우스 좌표 줄 · 그리기 시간 | **뺌** — 탐사 상태 한 줄은 마우스를 올리면 풍선으로 | |

## 빌드

```bash
colcon build --packages-select limo_fire_msgs limo_fire_viewer   # cargo 를 ament_cmake 가 부름 (colcon 플러그인 필요 없음)
```

- Rust 는 Ubuntu 22.04 apt 판(rustc 1.75 — 로봇 Jetson 도 같음). 의존성은 `Cargo.lock` 에 1.75 로 되는 판으로 고정(`--locked`).
  eframe 0.27.2(마지막 1.72 MSRV 판), r2r 0.9.7. wayland 는 뺐다(그 의존성이 1.79 이상) — X11 로 띄운다.
- r2r 의 bindgen 이 `stdbool.h` 를 못 찾는 PC(libclang 헤더 패키지 없음)를 위해 CMake 가 `gcc -print-file-name=include` 를 넘긴다.
- 처음 빌드는 r2r 메시지 생성 때문에 약 2 분(이 PC). 메시지 패키지는 `.cargo/config.toml` `IDL_PACKAGE_FILTER` 로 고른다 — 새 메시지 형을 쓰면 거기와 package.xml 에 더한다.
- 메시지가 바뀌면(예: `limo_fire_msgs` 에 새 메시지·서비스, 칸 추가) colcon 빌드가 r2r 바인딩을 스스로 다시 만든다 — `cmake/r2r_msg_cache.cmake` 가
  `IDL_PACKAGE_FILTER` 패키지들의 인터페이스 파일 내용을 해시해 지난 빌드(`build/limo_fire_viewer/cargo/r2r_msgs.sha256`)와 다를 때에만
  `cargo clean -p r2r_msg_gen -p r2r` 을 한다 (그 빌드는 이 PC 약 75 s, 안 바뀌면 그대로 1 s). `IDL_PACKAGE_FILTER` 를 바꾼 것도 같이 잡는다.
  전에는 r2r 의 build.rs 가 환경 변수가 바뀔 때만 다시 돌아 "cannot find type … in r2r::limo_fire_msgs::msg" 로 깨져 손으로 지워야 했다.
  colcon 없이 `cargo build` 만 쓸 때는 여전히 손으로: `cargo clean -p r2r -p r2r_msg_gen`.
- 토픽 보기의 내용 펼침은 그 형이 `IDL_PACKAGE_FILTER` 에 있어야 한다(없으면 "이 형은 볼 수 없음").

## 확인 (2026-11-23, 이 PC: x86 12 코어·RTX 3060, Humble, rustc 1.75)

- `cargo test`: 10 개 통과 (TF 사슬·보간·녹화 되감기, 지도 색표, URDF 모양, HTML 글, 화면 좌표).
- 녹화 `1103_M_drive1`·`1103_M_drive3`·`1116_fuel_rl_1`(+ robot_state_publisher): 지도·라이다·로봇·카메라 영상.
- Webots `limo_fire_world`(초음파 켬): SLAM 탐사 — 탐사 시작 → running → done, 후보·A*·궤적. 저장 지도 — 위치 다시 잡기·여기로 가기 → AMCL·Nav2 경로, 연기 모드 켜기·끄기·갱신 지도 저장.
  물체 지도: 실제 `object_map` 노드에 시뮬 정답 탐지(`/gt/detections`·`/gt/mask`)를 넣어 불·소화기·문·사람·계단이 지도 표지로 쌓이고, 카메라 칸에 같은 정답 탐지의 상자·분할 겹침.
  열화상·레이더: 저장소 `fake_esp32` → 실제 `esp32_bridge` 노드(실물과 같은 메시지).
- 순찰: 이 PC 에 BehaviorTree.CPP v4 가 없어 `limo_fire_bt` 전체는 못 빌드 → 실제 `click_patrol` 만 따로 빌드해 띄우고, 임무 BT `/mission/set_patrol` 은 그것의 ~/start·~/stop 으로 넘기는 가짜 서버로:
  점 3 개 찍기 → 번호 핀 3 개·순서 선 → 마지막 점 지우기 → 2 개 → 순찰 시작 → 지금 가는 점 초록·Nav2 로 돎.
- 발사: 실제 `approach_aim` 노드로 조준 시작·취소 (자동 발사 꺼짐 기본값). **실제 발사 명령은 보내지 않았다.**
- CPU (같은 PC·같은 녹화·같은 Xvfb 1920×1080, GPU 없이 Mesa 소프트웨어 렌더): 옛 RViz 화면 + 초음파 글 노드 158~164 %(렌더 108 %), 뷰어(앞 판) 62~68 %(렌더 60~65 %, 나머지 3 %),
  뷰어(밝은 판, 카메라 겹침 켬) 94 %(렌더 88 %, 나머지 6 %). 메모리 RViz 710 MB, 뷰어 209~274 MB. 렌더 몫은 GPU 가 있는 PC·젯슨에서는 GPU 가 맡는다.
- 젯슨(arm64)에서는 아직 빌드·실행 안 해 봄.
- 2026-11-24 터치: `cargo test` 의 `touch::tests` 가 egui-winit 와 같은 Touch·누름·뗌 이벤트로 50 ms 탭·한 장에 온 탭·1.5 s 누름·15/20 px 미끄러짐(두 겹 스크롤 칸 안 "가기")·지도 위 단추를 시험 —
  고치기 전 방식은 한 장 탭(앞 고침)·1.5 s·15 px(egui 클릭)를 놓치고, 기본 ScrollArea 는 누르자마자 끌림을 가져감을 같은 시험이 보임.
  실제 X11 터치: Xorg(xorgxrdp 화면) + `inputtest` 터치 장치(XI2 TouchBegin/Update/End, sudo 없이 사용자 이름공간)로 뷰어에 손가락을 넣어 — 50 ms 탭·1.5 s 누름·15 px 미끄러짐 "가기" 셋 다 `/explore/goal` 보냄,
  목록 안 80 px 끌기는 안 굴림, ▼ 아래로는 굴림, 발사 모드 단추·영상 접기 탭, 2D Goal Pose → 지도 60 px 끌기 → `/goal_pose`(방향 동쪽), 지도 100 px 끌기 = 100 px 옮김, + 단추 위 15 px 미끄러짐 = 확대만(지도 안 옮김).
- 2026-11-24 (Webots `limo_fire_world` `slam:=true`, Xvfb, xdotool 로 단추 누름): 🗑 지도 초기화 두 번 누름 → 탐사 멈춤·지도·계획 지도·경로 비고 새 지도, 다시 켠 탐사 새 판으로 정상,
  잇달아 3 번·진행 중 서비스 한 번 더(거절), 찍어서 순찰(`click_patrol`)로 점 2 개 순찰 시작 → "순찰 중" → 초기화로 멈춤·핀 사라짐.
  `real.launch.xml robot:=false` 에 ESP32 다리만 따로(포트 없음): 열화상·초음파·레이더 칸에 "ESP32 와 연결 안 됨" 까닭.
- 2026-11-24 Webots `slam:=true` + 실제 X11 터치: ▶ 프론티어 탐사 시작 → running, ⏺ 녹화 → 녹화 중 줄·■ 녹화 멈춤 → 메시지 1493 개 녹화, 🗑 지도 초기화 두 번 누름(3 s 안) → 새 지도 6.3 s.
