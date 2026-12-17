<div align="center">

<h1>🔥 LIMO Pro 화재 대응 로봇</h1>

<b>평소엔 순찰하며 지도를 만들고, 불이 나면 작은 불은 직접 맞히고, 연기 속에서도 움직인다.</b>

<br><br>

<img src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros" alt="ROS 2 Humble">
<img src="https://img.shields.io/badge/Robot-AgileX_LIMO_Pro-555" alt="AgileX LIMO Pro">
<img src="https://img.shields.io/badge/Compute-Jetson_Orin-76B900?logo=nvidia&logoColor=white" alt="Jetson Orin">
<img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">

<br><br>

<a href="docs/final_presentation_1217.pptx"><b>기말 발표자료 (pptx)</b></a> &nbsp;·&nbsp;
<a href="#켜기">켜기</a> &nbsp;·&nbsp;
<a href="#상황별로-쓰기">상황별로 쓰기</a> &nbsp;·&nbsp;
<a href="#안-될-때">안 될 때</a> &nbsp;·&nbsp;
<a href="docs/how_it_works.md">어떻게 동작하나</a> &nbsp;·&nbsp;
<a href="https://plausible-hallway-e4f.notion.site/3eb454b08de28190b2e8e321a33a9371">팀 노션</a> &nbsp;·&nbsp;
<a href="CHANGELOG.md">변경 기록</a>

<br><br>

<b>① 평소 순찰</b> — 찍은 점을 돌며 찾은 소화기 · 사람 · 문을 지도에 남긴다 (실물 · 4 배속)<br>
<img src="docs/assets/cover_patrol.gif" width="860" alt="LIMO Pro 가 순찰하는 실물 화면과, 찾은 사람 · 소화기 · 문이 지도와 목록에 쌓이는 통합 뷰어">

<br><br>

<b>② 프론티어 탐사</b> — 처음 가는 곳도 혼자 지도로 만든다. 방 하나 약 1 분, 갈 곳 판단 14 ms (실물 · 5 배속)<br>
<img src="docs/assets/cover_explore.gif" width="860" alt="LIMO Pro 가 미로를 스스로 돌며 프론티어를 골라 지도를 만드는 실물 화면과 통합 뷰어">

<br><br>

<b>③ 발사 모드</b> — 불 앞 1.2 m 에 서서 차체를 돌려 조준하고 탁구공으로 맞힌다<br>
<img src="docs/assets/cover_launch.gif" width="640" alt="LIMO Pro 가 불꽃 과녁 앞에 서서 탁구공을 쏴 과녁을 넘어뜨리는 실물 화면">

<br><br>

<b>④ 연기 모드</b> — 라이다 · 카메라를 가리고, 저장 지도 위에서 바퀴 · IMU · 초음파로 20.4 m (평균 오차 0.10 m, 실물 · 약 7 배속)<br>
<img src="docs/assets/cover_smoke.gif" width="860" alt="천으로 센서를 가린 LIMO Pro 가 초음파와 바퀴 · IMU 로 위치를 추정하며 달리는 실물 화면과 통합 뷰어">

</div>

<br>

불이 난 건물에 사람보다 먼저 들어가는 로봇이다. 처음 가는 곳은 혼자 돌며 지도를 만들고, 소화기 · 문 · 사람 · 불을 지도에 찍는다.
작은 불은 다가가 탁구공으로 맞히고, 연기가 차서 라이다와 카메라가 안 보이면 초음파 · 바퀴 · IMU 로 움직인다.
모든 조작은 로봇 화면(**운용 화면**) 하나의 단추로 한다 — 터미널이나 RViz 는 필요 없다.

> 한국항공대학교 로봇프로그래밍 조별 프로젝트 · 2026-12-17 기말 발표 — [발표자료 (pptx)](docs/final_presentation_1217.pptx)

## 이 로봇으로 할 수 있는 것

| 모드 | 이럴 때 | 로봇이 하는 일 | 실물 결과 |
|---|---|---|---|
| 📍 **순찰** | 평소 | 찍어 둔 곳을 돌며 소화기 · 문 · 사람 · 불을 지도에 남긴다 | 찾은 물체를 눌러 그 앞으로 감 |
| 🗺 **프론티어 탐사** | 처음 가는 곳, 지도가 없을 때 | 아직 안 본 곳 중 빨리 많이 보이는 쪽으로 스스로 달리며 지도를 만든다 | 방 하나 약 1 분, 평균 0.72 m/s |
| 🎯 **발사** | 대피로를 막은 작은 불 | 불 앞 1.2 m 에 서서 차체를 돌려 조준하고 탁구공을 쏜다 | 조준 20 / 33 |
| 💨 **연기** | 연기로 라이다 · 카메라가 막혔을 때 | 저장한 지도 위에서 경유지를 돌며 레이더 · 열화상으로 사람과 불을 찾는다 | 9 / 9 완주, 위치 오차 평균 7 ~ 8 cm |

불 대응이 켜져 있으면(기본) 순찰 중 불을 찾았을 때 **스피커로 대피를 알리고, 소방당국 신고 알림을 띄우고, 다가가 쏜다.**

## 켜기

1. 로봇 전원을 켜고 로그인한다. 로봇 소프트웨어가 스스로 뜨고 **limo_fire 운용 화면** 이 열린다(약 30 초).
   다시 켤 때는 바탕화면 아이콘 **LIMO Fire 실물**. 이미 떠 있으면 두 벌 띄우지 않는다.
2. **움직이기 전에** — 충전기를 뺐는지, 주변이 비었는지 본다. 리모컨을 켜 **SWB 를 위(오토)** 로 둔다.
   오토가 아니면 로봇은 화면 명령을 받지 않는다. 리모컨을 든 사람이 곁에 있다가, 이상하면 SWB 를 내려 바로 세운다.
3. 끌 때는 터미널 창 **limo_fire_real** 에서 Ctrl+C.

## 운용 화면

<div align="center">
<img src="docs/assets/readme/patrol_ui.jpg" width="900" alt="운용 화면: 위 모드 띠, 왼쪽 카메라·열화상, 가운데 지도, 오른쪽 모드 칸과 찾은 물체 목록">
</div>

| 자리 | 있는 것 |
|---|---|
| 위 띠 | 모드 고르기(📍 순찰 · 🗺 프론티어 탐사 · 🎯 발사 · 💨 연기), 불 대응 켜기/끄기, ⏺ 녹화, 🔎 토픽 보기, 센서 상태 점 |
| 왼쪽 | 카메라(찾은 물체에 테두리와 거리), 열화상, 레이더, 초음파 |
| 가운데 | 지도 — 로봇, 갈 곳, 찾은 물체, 연기 속 경유지. 끌어서 옮기고, 두 손가락이나 마우스 휠로 확대 · 축소 |
| 오른쪽 | 고른 모드의 단추와 상태, 찾은 물체 목록(**가기** 로 그 앞으로) |

## 상황별로 쓰기

**처음 가는 곳 지도 만들기** — 🗺 프론티어 탐사 → **▶ 프론티어 탐사 시작**. 더 갈 곳이 없으면 끝난다. 중간에 멈추려면 **■ 프론티어 탐사 멈춤**.

**정해 둔 곳 돌기** — 📍 순찰 → **📍 순찰점 찍기** → 지도를 눌러 점을 찍고 → **✔ 점 찍기 끝** → **▶ 순찰 시작**.
찾은 물체는 오른쪽 목록에 거리와 함께 쌓인다. **가기** 를 누르면 그 앞으로 간다.

**작은 불 맞히기** — 카메라로 불을 한 번 비추면 지도에 올라가고, 지도 왼쪽 위에 빨간 띠 **🔥 불 N곳** 이 뜬다.
🎯 발사 → **🎯 조준 시작**(또는 띠의 **🎯 이 불로 조준**). 로봇이 불 앞 1.2 m 로 가서 방향을 맞추고 한 발 쏜다. 쏜 뒤에는 공을 다시 넣는다.

**연기 속에서 움직이기**
1. 먼저 🗺 프론티어 탐사로 지도를 만든다(연기가 차기 전에).
2. **💾 지도 저장**(탐사 · 발사 칸). 지도가 멈추고 파일로 남는다.
3. 로봇을 시작할 자리에 옮겨 놓고, 지도 위 **📌 2D Pose Estimate** 로 그 자리와 앞쪽을 찍는다. 옮기지 않았으면 건너뛴다.
4. 💨 연기 → **💨 연기 모드 켜기**. 라이다와 카메라가 꺼지고, 로봇이 경유지를 만들어 차례로 돌며 사람과 불을 찾는다.
5. 끝나면 **■ 연기 모드 끄기**. 저장한 지도로 돌아가므로 다시 켜도 같은 지도를 쓴다. 지도를 새로 만들려면 **↺ 지도 만들기 다시**.

## 화면이 알려 주는 것

| 화면 | 뜻 |
|---|---|
| 지도 왼쪽 위 빨간 띠 **🔥 불 N곳** | 지도에 불이 올라가 있음. **보기** 로 그 자리를 보고, **🎯 이 불로 조준** 으로 바로 조준 |
| 가운데 빨간 카드 **🚒 소방당국(119)에 연락함** | 불을 찾아 신고 알림을 냄(위치 · 온도). **확인** 으로 닫고, 새 불을 찾으면 다시 뜸. 지금은 기록만 하고 실제 전화는 걸지 않는다 |
| 카메라 칸 **📷 카메라 없음** | 영상이 안 옴. 연기 모드에서는 일부러 끈 것 |
| 센서 칸 "안 옴" + 까닭 | 그 센서만 빠졌고 나머지는 돈다 |
| 상태 줄 "리모컨이 오토가 아님" · "멈춤" | 리모컨 SWB 를 위로 |

## 안 될 때

| 증상 | 먼저 볼 것 |
|---|---|
| 단추를 눌러도 바퀴가 안 돈다 | 리모컨 SWB 가 위(오토)인가 · 충전기를 뺐나 |
| 탐사 · 순찰을 시작해도 바로 멈춘다 | 연기 모드가 켜져 라이다가 꺼져 있지 않은가(💨 칸) |
| 연기 모드에서 경유지가 안 생긴다 | 💾 지도 저장을 먼저 했나(지도가 비면 경유지를 못 만듦) · 💨 칸 상태 줄의 까닭 |
| 연기 속 위치가 처음부터 어긋난다 | 옮긴 뒤 📌 2D Pose Estimate 로 놓은 자리를 찍었나 |
| 🎯 조준이 "지도에 불 없음" | 카메라로 불을 한 번 비춰 지도에 올라가게 한다 |
| 화면 값이 멈춰 있다 | **🔎 토픽 보기** 로 토픽이 오는지 본다. 그래도 안 되면 터미널 창에서 Ctrl+C 후 바탕화면 아이콘으로 다시 켠다 |

## 잘 되는 것과 아직 약한 것

| | 잘 되는 것 | 아직 약한 것 |
|---|---|---|
| 프론티어 탐사 | 새 방 하나를 약 1 분에 지도로, 갈 곳은 0.014 초에 정함 | 낭떠러지 같은 곳을 피하는지는 확인하지 못했다 |
| 발사 | 불 앞에 1 cm · 0.6° 안으로 정확히 선다 | 발사대가 공을 흩뜨려 명중은 4 / 20 — 발사대를 다시 설계할 예정 |
| 연기 | 라이다 · 카메라 없이 실물 9 / 9 완주, 평균 위치 오차 7 ~ 8 cm | 주위에 벽이 있고 지도가 미리 있어야 한다 |
| 인식 | 불 · 연기 · 소화기 · 비상구 · 사람 · 문 · 계단, 로봇에서 초당 30 장 | 사람 · 계단은 놓칠 때가 있다(정확도 0.52 · 0.60) |

어떻게 동작하는지(구조, 탐사 · 조준 · 위치 추정 방법, 실험 표)는 [어떻게 동작하나](docs/how_it_works.md) 와 [발표자료](docs/final_presentation_1217.pptx).

## 로봇에 붙인 것

AgileX LIMO Pro(2D 라이다 · 깊이 카메라 · IMU · Jetson Orin)에 다음을 더했다. 추가 부품비 95,127 원.

| 부품 | 쓰임 |
|---|---|
| 초음파 × 2 (앞 좌우) | 연기 속 위치 고치기 · 장애물 |
| 24 GHz 레이더 | 연기 속 사람 찾기 |
| 열화상 (32 × 24) | 불 · 사람 열 확인 |
| 탁구공 발사대 (서보 + 3D 출력) | 작은 불 맞히기 |
| 스피커 | 대피 안내 방송 |

부품과 전원 · 배선은 [부품 목록](docs/parts.md).

## 개발자용 — 설치 · 빌드

```bash
git clone https://github.com/juyoung020/limo_fire_ws.git ~/limo_fire_ws
cd ~/limo_fire_ws
source env.sh                      # conda 빼고 ROS 2 Humble
```

**실물 LIMO 에서**

```bash
colcon build --packages-select limo_fire_msgs limo_fire_description limo_fire_perception limo_fire_explore limo_fire_navigation \
  limo_fire_esp32_bridge limo_fire_hardware limo_fire_bt limo_fire_viewer limo_fire_bringup
source env.sh
ros2 launch limo_fire_bringup real.launch.xml                                  # 전부 뜬다 (아래)
ros2 launch limo_fire_bringup real.launch.xml slam:=false [map:=<지도 yaml>]   # 저장 지도로 순찰만
```

센서 · 섀시 · ESP32 · 지도 만들기 · Nav2 · YOLO · 탐사 · 순찰 · 조준 · 연기 모드 · 임무 BT · 통합 뷰어가 모두 뜬다. 켜고 끄는 인자는 전부 기본 true 라(2026-12-11) 누가 켜도 같다.
**임무 BT 가 켜져 있어 불을 보면 스스로 다가가 조준하고 한 발 쏜다**(리모컨 오토, SWB 위일 때만 바퀴가 움직임 — 주변을 비우고 리모컨 든 사람 한 명).
ESP32 가 안 꽂혀 있어도 launch 는 돌고 그 칸만 "안 옴"과 까닭이 뜬다. 스스로 다가가 쏘는 것만 빼려면 `bt:=false aim_auto_fire:=false`:

```bash
ros2 launch limo_fire_bringup real.launch.xml                                    # 기본: 전부 켬
ros2 launch limo_fire_bringup real.launch.xml bt:=false aim_auto_fire:=false     # 스스로 다가가 쏘는 것만 뺌
ros2 topic pub --once /launcher/reloaded std_msgs/msg/Empty   # 쏜 뒤 공을 다시 넣었을 때
```

단계별로 따로 띄우는 법과 인자 표는 [limo_fire_bringup](src/limo_fire/limo_fire_bringup/README.md).

**시뮬레이션에서**

```bash
ros2 launch limo_fire_bringup sim.launch.xml world:=limo_fire_maze     # Webots + 지도 만들기 + Nav2 (저장 지도는 slam:=false · perception:=true)
```

| 목적 | 시뮬레이터 | 위치 |
|---|---|---|
| 탐사 평가 (실물 노드와 같은 코드, 수천 판 병렬) | 직접 만든 2.5D GPU 환경 | `train/explore` |
| Nav2 · SLAM · BT 통합 | Webots (교수님 LIMO 모델) + 우리 맵 4 개 | [sim/webots](sim/webots/README.md) |
| 센서 · 물리 교차 확인 | Isaac Sim 4.5 + WeGo LIMO USD | `sim/wego_LimoIsaacSIM` |
| 발사 · 과녁 넘어짐 | MuJoCo 3.17 | `sim/mujoco_ball_mvp` |

Isaac Sim USD(`WegoLimoUSD.zip`, 약 65 MB)는 [WeGo 가이드](https://goofy-pleasure-a84.notion.site/Limo-Isaac-Sim-1ff09b2ac4bf8086bdf5e94521f74946)에서 받아 `sim/wego_LimoIsaacSIM/USD/` 에 푼다. 시뮬 구조는 [simulation.md](docs/simulation.md), 성능 표는 [benchmarks](docs/benchmarks/README.md).

## 폴더

```
limo_fire_ws/            ROS 2 워크스페이스 (여기서 colcon build)
├── src/
│   ├── external/        남의 코드 (WeGo LIMO Pro, 교수님 Webots 시뮬) — 고치지 않음
│   └── limo_fire/       우리 패키지
├── sim/                 Isaac Sim · Webots · MuJoCo, maps/ 실내 맵   [COLCON_IGNORE]
├── train/               탐사 GPU 시뮬, YOLO 학습, 조준 분석         [COLCON_IGNORE]
├── firmware/            ESP32 코드 (센서 + 발사대 하나)
├── hardware/            발사대 3D 모델링
├── docs/                스펙 · 실험 기록 · 회의록
└── env.sh               워크스페이스 환경 (conda 빼고 ROS 2 + install)
```

패키지별 역할과 URDF · TF 규약은 [규약](docs/conventions.md).

| 포함한 외부 코드 | 출처 | 커밋 |
|---|---|---|
| `src/external/wego_limo_pro` | 실물 LIMO Pro 의 `~/wego_ws/src` (WeGo 출고본) — [목록](src/external/wego_limo_pro/README.md) | 2026-10-26 복사 |
| `src/external/webots_ros2_limo` | [inmo-jang/webots_ros2_limo](https://github.com/inmo-jang/webots_ros2_limo) (교수님) | `68d4fc0` |
| `sim/wego_LimoIsaacSIM` | [WeGo-Robotics/LimoIsaacSIM](https://github.com/WeGo-Robotics/LimoIsaacSIM) (`sim` 브랜치) | `158da2b` |
