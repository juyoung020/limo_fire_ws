<div align="center">

<h1>🔥 LIMO Pro 화재 대응 로봇</h1>

<b>화재를 먼저 찾아내고, 먼저 대응한다.</b><br>
밤마다 순찰하며 소방 시설 지도를 만들어 두고, 불이 나면 신고·진압·인원 파악·대피 안내까지 하는 로봇

<br><br>

<a href="https://plausible-hallway-e4f.notion.site/3eb454b08de28190b2e8e321a33a9371">팀 노션</a> &nbsp;·&nbsp;
<a href="CHANGELOG.md">변경 기록</a>

<br><br>

<img src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros" alt="ROS 2 Humble">
<img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">
<img src="https://img.shields.io/badge/Robot-AgileX_LIMO_Pro-555" alt="AgileX LIMO Pro">
<img src="https://img.shields.io/badge/Sim-Isaac_Sim_4.5-76B900?logo=nvidia&logoColor=white" alt="Isaac Sim 4.5">

<br><br>

<b>프론티어 탐사</b> — 처음 보는 공간을 스스로 돌며 지도로 만든다 (판단 14 ms, 실물 · 5 배속)<br>
<img src="docs/assets/cover_explore.gif" width="860" alt="LIMO Pro 가 미로를 스스로 돌며 프론티어를 골라 지도를 만드는 실물 화면과 통합 뷰어">

<br><br>

<b>물체 지도</b> — 돌며 찾은 불 · 사람 · 소화기 · 문을 지도에 위치로 남기고, 누르면 그 자리로 간다 (실물 · 4 배속)<br>
<img src="docs/assets/cover_patrol.gif" width="860" alt="LIMO Pro 가 순찰하는 실물 화면과, 찾은 사람 · 소화기 · 문이 지도와 목록에 쌓이는 통합 뷰어">

<br><br>

<b>발사 모드</b> — 불 앞 1.2 m 에 서서 차체를 돌려 조준하고 탁구공으로 맞힌다 (축 오차 1 cm 안, 실물 · 1.5 배속)<br>
<img src="docs/assets/cover_launch.gif" width="700" alt="LIMO Pro 가 과녁 앞에 정렬해 탁구공을 쏴 과녁을 넘어뜨리는 실물 화면">

<br><br>

<b>연기 모드</b> — 라이다 · 카메라를 가리고, 저장 지도 위에서 바퀴 · IMU · 초음파로 위치를 잡으며 20.4 m (평균 오차 0.10 m, 실물 · 약 7 배속)<br>
<img src="docs/assets/cover_smoke.gif" width="860" alt="천으로 센서를 가린 LIMO Pro 가 초음파와 바퀴 · IMU 로 위치를 추정하며 달리는 실물 화면과 통합 뷰어">

<br><br>

<img src="docs/assets/scenario.png" width="760" alt="서비스 흐름">

<sub>서비스 흐름 — 평상시에 만든 지도가 화재 시 주행·신고·안내의 바탕이 된다</sub>

</div>

<br>

한국항공대학교 로봇프로그래밍(0533) 조별 프로젝트. 기말 시연은 2026-12-17, 덕트호스로 만든 미로에서 Live Demo로 한다.

## 무엇을 하나

| 상황 | 로봇이 하는 일 |
|---|---|
| 처음 설치 | 자동 탐사(규칙으로 갈 곳을 고르고 A* 로 주행)로 건물을 빠르게 훑어 지도를 만들고, 소화기·문·비상구 위치를 등록 |
| 매일 밤 | 지도 위를 순찰·점검하며 소방 시설 지도를 갱신 |
| 순찰 중 불 발견, 또는 화재 감지기 신호 | 그 위치로 출동해 YOLO + 거리로 불의 실제 크기를 추정 |
| 작은불 | 소방당국에 신고하고, 쏠 자리로 다가가 탁구공 발사대로 불(과녁)을 맞혀 넘어뜨림 — 불이 안 보이면 순찰로 돌아감 |
| 큰불 | 접근하지 않고 위치와 크기를 소방당국에 신고 |
| 연기가 짙을 때 | 저장된 지도 + 초음파로 주행하고, 레이더로 구역별 인원을 집계 |
| 건물 안 사람 발견 | 가장 가까운 비상구·소화기를 음성으로 안내 |

소방당국은 웹 앱에서 지도, 불 위치, 구역별 인원(추정치), 막힌 통로를 본다.

## 시스템 구조

<div align="center">
<img src="docs/assets/behavior_tree.png" width="680" alt="임무 행동 트리">

<sub>임무 행동 트리 — 판단은 BT가, 탐사 전략만 따로 된 노드(규칙 위층 + A*)가 맡고, 실패하면 고전 방식으로 넘어간다. 그림은 처음 설계(RL 탐사·물 분사)라 지금 트리와 다르다 — 지금 트리는 <a href="src/limo_fire/limo_fire_bt/behavior_trees/limo_fire_bt.xml">limo_fire_bt.xml</a></sub>
</div>

<br>

| 모듈 | 방법 |
|---|---|
| 임무·판단 | BehaviorTree.CPP v4 임무 노드 `mission` (Nav2 bt_navigator 와 따로 돌고, 주행은 Nav2 액션을 부름) |
| 첫 지도 탐사 | 두 층: 위층 규칙이 프론티어 후보 가운데 점수 1 등으로 갈 곳을 고르고, 아래층이 로봇 지도 위 A* 경로를 따라감 (2026-11-16 실물 시험으로 정함, 위층은 2026-11-23 규칙으로 확정). 실패하면 프론티어 탐사로 Fallback |
| 불 탐지·크기 | YOLO + 거리(depth → 라이다 → 바닥 평면 가정) |
| 조준·발사 | 조준 노드 `approach_aim`: 불 관측으로 쏠 자리 후보를 골라 Nav2 로 다가가고, 제자리 회전으로 좌우를(0.3° 에서 멈춤)·짧은 직진으로 거리를 맞춘 뒤 장전+발사 한 번. 공이 휘는 만큼은 보정 각 `aim_yaw_bias_deg` |
| 연기 모드 | 라이다·카메라 없이 저장 지도 위를 오도메트리·IMU 로 주행, 초음파로 지도 벽에 맞춰 위치 보정·지도에 없는 장애물을 지도에 더함 |
| 인원 집계 | 레이더 표적을 지도 좌표에서 칼만필터로 추적, 정지한 사람 유지 |
| 보고·안내 | rosbridge 웹 앱, 오프라인 음성 안내 |

자세한 설계와 실험 계획은 [스펙·구현 방향](docs/spec.md)에 있다.
노드·스레드마다 무엇을 받고 내는지(토픽·QoS·주기·상태 값)는 [실행 구조](docs/runtime_io.md), 센서 토픽은 [센서 토픽](docs/sensor_topics.md).

강화학습(위층 후보 고르기 + 아래층 속도 직접, PPO)으로 탐사하려던 계획은 실물에서 시뮬과의 격차가 크고 A* 아래층이 훨씬 빠르고 잘 돼서
2026-11-16 에 그만뒀다. 그때의 코드·결과·영상은 [archive/rl](https://github.com/juyoung020/limo_fire_ws/tree/bd741233/archive/rl/README.md).

### 프론티어 탐사 — 규칙 위층 + A*

<img src="train/explore/scripts/img/cand_stage7.png" width="760" alt="실물 녹화 지도 위에 고른 후보 6 곳과 각 후보에서 새로 보일 범위를 색 선으로 그린 그림">

<sub>실물 녹화(2026-11-16 실험실) 한 순간의 후보 — 번호는 점수 순서, 색 선은 그 자리에서 새로 보일 범위</sub>

프론티어(아는 곳과 모르는 곳의 경계)로 가며 지도를 넓힌다. 목표는 **빈 곳 없이 다 칠하기가 아니라, 듬성듬성해도 공간을 빨리 대충 아는 것**이다.
그래서 0.5 m 칸 기준 덮음이 시간에 따라 얼마나 빨리 오르는지(덮음 AUC)로 잰다.

- **후보 뽑기:** 지도에서 프론티어 칸을 찾아 덩어리로 묶고, 덩어리마다 서 볼 자리를 뽑아 갈 수 없는 곳·벽 가까운 곳을 거른 뒤, "새로 알게 될 넓이 ÷ 가는 시간" 으로 점수를 매겨 최대 8 곳을 고른다. 일곱 단계를 그림과 함께 [scripts/README](train/explore/scripts/README.md) 의 "후보 뽑기" 절에 적었다.
- **위층 — 어디로 갈까:** 점수 1 등 후보로 간다(규칙). 1 초마다 다시 보되, 지금 목표가 1 등 점수에 넉넉히 가까우면 이어 가고, 실패하면 바로 바꾼다. 시뮬(`low_explore_check --upper cand`)과 실물 노드가 같은 규칙을 쓴다.
- **물체로 가기:** "○○ 로 가" 도 규칙이다 — 물체 이름·클래스 낱말로 가장 가까운 그 물체 앞 설 자리를 고른다(`limo_fire_explore/object_pick.h`).
- **아래층 — 어떻게 갈까:** 로봇 지도 위 A* 경로를 따라간다. 깊이 카메라 장애물을 0.1 초마다 지도에 더해 라이다보다 낮은 가구도 피한다. 로봇 노드 한 걸음은 Orin 에서 약 5.9 ms(한 스레드).

시뮬 8 장면 × 4 판, 180 초까지 덮음 AUC 로 견준 위층(규칙보다 느린 다른 판들은 2026-11-23 코드에서 지움, 커밋 `bd741233`):

| 위층 | 덮음 AUC (0~180 s) | 90 % 덮는 시간 |
|---|---|---|
| 규칙 (점수 1 등 후보) — 지금 쓰는 것 | 0.677 | 134 s |
| FUEL (프론티어 탐사 논문 방식) | 0.559 | 228 s |

실행 방법은 [limo_fire_explore](src/limo_fire/limo_fire_explore/README.md), 시뮬·확인 도구는 [train/explore](train/explore/README.md).

실물에서 불을 보고 스스로 쏘는 길은 둘이다. 임무 BT(`bt:=true`)는 순찰 중 작은 불을 보면 발사대 모드로 조준 노드를 불러 한 발 쏘고, 쏜 뒤엔 사람이 공을 다시 넣을 때까지 기다리며, 불이 사라졌는지 본 뒤 순찰로 돌아간다 ([limo_fire_bt](src/limo_fire/limo_fire_bt/README.md)). 발사대 터미널의 단발 임무 `a` 명령은 BT 없이 시험하는 길로, 최근 표적이 없으면 프론티어 탐사를 켜고 표적을 발견하면 탐사를 멈춘 뒤 접근·조준·장전·발사로 이어진다 ([실행 순서와 검증 범위](src/limo_fire/limo_fire_hardware/REAL_FIRE_TEST.md)). 둘 다 순찰·탐사부터 발사·재개까지 실물에서 끝까지 이어 돈 판은 아직 없다.

<br>

## 하드웨어

AgileX LIMO Pro(라이다, depth 카메라, IMU) 위에 ESP32로 제어하는 모듈을 올린다. 추가 부품비 95,127원.

| 부품 | 역할 |
|---|---|
| 열화상 MLX90640 (32×24) | 작은불 열원 확인 |
| 24GHz 레이더 HLK-LD2450 | 연기 속 사람 감지 |
| 초음파 HC-SR04 ×2 (앞 좌우 ±10°) | 연기 속 장애물, 위치 보정 |
| 서보 DS3218 | 탁구공 발사대 레버 (장전·발사) — 아래 |

전체 목록과 전원 확인 사항은 [부품 목록](docs/parts.md)에 있다. 처음 계획한 물 노즐(서보 팬·틸트)과 12V 펌프는 탁구공 발사대로 바꿔 쓰지 않는다.

### 탁구공 발사대

LIMO 지붕 나사 구멍에 고정하는 3D 출력(PLA) 발사대. 서보 두 개로 장전·발사와 각도를 자동으로 바꾼다.

<div align="center">
<img src="docs/assets/launcher_sim.gif" width="760" alt="MuJoCo 시뮬: 장전, 걸쇠 잡음, 발사, 각도 조절">

<sub>MuJoCo 시뮬 — 30° 한 발, 15° 에서 장전한 뒤 5° 로 내려 두 발. 초록 = 플런저, 주황 = 레버, 빨강 = 걸쇠, 노랑 선 = 고무줄, 파랑 = 각도 서보 (발사 순간은 느린 화면)</sub>
</div>

| 동작 | 하는 일 |
|---|---|
| 장전 | DS3218 레버가 66° 돌아 플런저를 뒤로 밀고, 걸쇠가 핀을 잡는다. 공 통(5 발)의 맨 아래 공이 플런저 앞으로 내려온다 |
| 각도 | MG996R 이 발사대 축을 돌려 5~30° 로 맞춘다. 장전은 15° 이상에서 하고 천천히 내린다 |
| 발사 | 레버를 반대로 18° 돌리면 걸쇠가 열리고, 고무줄이 플런저를 당겨 공을 친다 |

시뮬 값 중 고무줄 세기는 잠정(실물 측정 전)이다. 출력 파일·설계 문서·시뮬은 [`hardware/modeling/탁구공발사대/`](hardware/modeling/탁구공발사대/) 에 있다.

#### v5 — 물리 최적화판 (시뮬 검증, 출력 전)

<div align="center">
<img src="docs/assets/launcher_v5_sim.gif" width="760" alt="v5 MuJoCo 시뮬: 레버가 핀을 밀어 장전, 걸쇠가 잡고, 레버가 걸쇠를 눌러 발사">

<sub>v5 MuJoCo 시뮬 — 레버 쪽 확대 30° 두 발, 전체 15° 한 발. 주황 = 레버, 빨강 = 걸쇠, 노랑 선 = 고무줄</sub>
</div>

| | 지금(출력본) | v5 |
|---|---|---|
| 공 속도(탁구공, 30°, 같은 고무줄) | 4.7 m/s | 6.7 m/s |
| 서보 힘 60 % 로 장전 | 불확실 | 성공 |
| 바뀐 것 | | 레버 서보 축을 장전 끝 쪽으로, 움직이는 무게 18 → 9 g, 핀 롤러, 고무줄 고리 3곳 |

펌웨어 값: 장전 +67.3°, 장전 뒤 1.0 s 대기, 발사 -24°. 설계·검증 문서는 [`hardware/modeling/탁구공발사대/v5/설계_v5.md`](hardware/modeling/탁구공발사대/v5/설계_v5.md).

발사대는 ESP32-S3 GPIO4 레버 서보 하나만 움직인다(각도 서보는 떼고 발사대 각을 기구로 15° 고정, 2026-11-20). 센서와 같은 펌웨어·같은 USB 포트이고, ROS 쪽은 [ESP32 다리](src/limo_fire/limo_fire_esp32_bridge/README.md)가 장전·발사 액션 `/launcher/launch`·레버 켜기 `/launcher/enable`·상태 `/launcher/state` 를 낸다. 탐지·접근·좌우 조준과 터미널은 [limo_fire_hardware](src/limo_fire/limo_fire_hardware/README.md), 실행 순서는 [REAL_FIRE_TEST.md](src/limo_fire/limo_fire_hardware/REAL_FIRE_TEST.md). 자동 발사는 기본으로 꺼져 있다(`aim_auto_fire:=true` 로 켬). 2026-11-23 실물에서 조준 임무가 끝까지 돌아 7 발을 쐈다 — 회전축은 표적에서 1 cm 안으로 섰지만 공이 왼쪽으로 휘고 흩어져 명중은 아직 불안정하다(기구 원인 찾는 중). 임무 BT 의 작은 불 대응이 이 발사대를 쓴다.

## 폴더

```
limo_fire_ws/            ROS 2 워크스페이스 (여기서 colcon build)
├── src/
│   ├── external/        남의 코드 (WeGo LIMO Pro, 교수님 Webots 시뮬) — 고치지 않음
│   └── limo_fire/       우리 패키지
├── sim/                 Isaac Sim 4.5 확장·USD, maps/ 실내 맵      [COLCON_IGNORE]
├── train/               GPU 시뮬·학습 (맵 변환기, 탐사 시뮬, YOLO)  [COLCON_IGNORE]
├── firmware/            ESP32 코드
├── docs/                아이디어·스펙·부품 문서
├── refs/                참고 자료 (papers/ code/ datasheets/)       [COLCON_IGNORE]
└── env.sh               워크스페이스 환경 (conda 빼고 ROS 2 + install)
```

패키지별 역할까지 담은 전체 구조와 URDF·TF 규약은 [규약](docs/conventions.md), 실행 중 프로세스·스레드·토픽 입출력은 [실행 구조](docs/runtime_io.md)에 있다.

## 시뮬레이션

시뮬레이터를 목적별로 나눠 쓴다.

| 목적 | 시뮬레이터 | 위치 |
|---|---|---|
| 탐사 평가 (위층·아래층, 실물 노드와 같은 코드) | 직접 만드는 2.5D GPU 환경 — 수천 개 병렬 | `train/explore` |
| 실제와 비슷한 검증 (센서·물리) | Isaac Sim 4.5 + WeGo LIMO USD | `sim/wego_LimoIsaacSIM` |
| (공통) 맵 | AWS 병원·창고·서점·집, ProcTHOR-10K, HouseExpo | `sim/maps` ([목록](sim/maps/README.md)) |
| Nav2·SLAM·BT 통합 검증 | Webots (교수님 LIMO 모델, 실제 LIMO 와 같은 토픽·프레임) + 우리 맵 4 개 | `sim/webots` ([맵·실행](sim/webots/README.md)) |
| 공 발사·표적 전도 물리 데모 | MuJoCo 3.17 (독립 실행) | `sim/mujoco_ball_mvp` — ROS 2/Nav2 주행과는 아직 연결되지 않음 |

```bash
source ~/limo_fire_ws/env.sh
ros2 launch limo_fire_bringup sim.launch.xml world:=limo_fire_maze     # Webots + 저장 지도 + Nav2 (slam:=true · perception:=true)
```

시뮬 구조·Nav2 설정·운용 화면은 [simulation.md](docs/simulation.md), 인식 성능은 [benchmarks](docs/benchmarks/README.md).

## 시작하기

```bash
git clone https://github.com/juyoung020/limo_fire_ws.git ~/limo_fire_ws
cd ~/limo_fire_ws
source env.sh                      # conda 빼고 ROS 2 Humble
colcon build --packages-select webots_ros2_limo   # 지금 쓰는 것만. 전체 빌드는 astra_camera 등 의존성 필요
source env.sh
```

### 실물 LIMO 에서

```bash
source ~/limo_fire_ws/env.sh
colcon build --packages-select limo_fire_msgs limo_fire_description limo_fire_perception limo_fire_explore limo_fire_navigation \
  limo_fire_esp32_bridge limo_fire_hardware limo_fire_bt limo_fire_viewer limo_fire_bringup
source env.sh
ros2 launch limo_fire_bringup real.launch.xml           # 이 한 줄이면 다 뜬다 (아래)
ros2 launch limo_fire_bringup real.launch.xml slam:=false [map:=<지도 yaml>]   # 저장 지도로 순찰만
```

인자 없이 한 줄이면 센서·섀시·ESP32 센서(열화상·초음파·레이더)·지도 만들기·Nav2·YOLO·프론티어 탐사·순찰·발사대 조준·연기 모드와
통합 뷰어(로봇 화면, RViz 대신)가 모두 **멈춘 채** 뜬다. 바퀴는 뷰어에서 모드를 켜야 움직인다(리모컨 오토, SWB 위).
처음부터 지도를 다시 그리려면 뷰어 지도 칸의 **🗑 지도 초기화**(두 번 누름). ESP32 가 안 꽂혀 있어도 launch 는 그대로 돌고 그 칸만 "안 옴"과 까닭이 뜬다.
불을 보면 스스로 다가가 쏘게 하려면(임무 BT 발사대 모드 — 로봇이 움직이고 공이 나가니 주변을 비우고 리모컨 오토):

```bash
ros2 launch limo_fire_bringup real.launch.xml bt:=true aim_motion:=true aim_drive_verified:=true aim_auto_fire:=true
ros2 topic pub --once /launcher/reloaded std_msgs/msg/Empty   # 쏜 뒤 공을 다시 넣었을 때
```

단계별로 따로 띄우는 법(`robot.launch.xml`·`mapping.launch.xml`·`navigation.launch.xml`, WeGo 대시보드 버튼과 같은 구성)과 인자 표는 [limo_fire_bringup](src/limo_fire/limo_fire_bringup/README.md).

Isaac Sim USD(`WegoLimoUSD.zip`, 약 65MB)는 용량 때문에 저장소에 없다. [WeGo 가이드](https://goofy-pleasure-a84.notion.site/Limo-Isaac-Sim-1ff09b2ac4bf8086bdf5e94521f74946)에서 받아 푼다.

```bash
unzip WegoLimoUSD.zip -d sim/wego_LimoIsaacSIM/USD/
```

### 포함한 외부 코드

| 폴더 | 출처 | 커밋 |
|---|---|---|
| `src/external/wego_limo_pro` | 실물 LIMO Pro 의 `~/wego_ws/src` (WeGo 출고본, [WeGo-Robotics/limo_pro](https://github.com/WeGo-Robotics/limo_pro) 와 다름) — [목록](src/external/wego_limo_pro/README.md) | 2026-10-26 복사 |
| `src/external/webots_ros2_limo` | [inmo-jang/webots_ros2_limo](https://github.com/inmo-jang/webots_ros2_limo) (교수님) | `68d4fc0` |
| `sim/wego_LimoIsaacSIM` | [WeGo-Robotics/LimoIsaacSIM](https://github.com/WeGo-Robotics/LimoIsaacSIM) (`sim` 브랜치) | `158da2b` |

## 일정

<div align="center">
<img src="docs/assets/timeline.png" width="680" alt="프로젝트 일정">
</div>

| 날짜 | 내용 |
|---|---|
| 11/2 ~ | 주간 멘토링 |
| 11/30 (월) | 중간평가 — PPT + 동영상 시연 |
| 12/17 (목) 13시 | 기말 발표 + Live Demo |
