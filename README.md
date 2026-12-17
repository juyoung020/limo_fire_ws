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
<a href="#사용하기--운용-화면-하나로">사용하기</a> &nbsp;·&nbsp;
<a href="#시작하기">설치 · 실행</a> &nbsp;·&nbsp;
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

한국항공대학교 로봇프로그래밍 조별 프로젝트(5 인). 2026-12-17 기말 발표 · 덕트호스 미로 Live Demo.
이 README 는 [기말 발표자료](docs/final_presentation_1217.pptx)의 순서를 따른다 — 배경 → 세 모드 → 프론티어 탐사 → 발사 모드 → 연기 모드 → 한계와 다음.

| 파트 | 하는 일 | 맡은 사람 |
|---|---|---|
| ① 프론티어 탐사 | 지도 만들기 | 김주영 |
| ② 발사 모드 | 작은 불 진압 | 최준혁 |
| ③ 연기 모드 | 초음파 위치 추정 | 이영환, 이예찬 |

## 왜 로봇인가

| 현장 | 그래서 로봇이 |
|---|---|
| **위험한 현장** — 폭발 · 유독가스 속으로 소방관이 먼저 들어간다 | **프론티어 탐사**: 처음 가는 곳도 혼자 지도를 만들고, 불과 사람의 위치를 빠르게 찾는다 |
| **불길에 막힌 대피로** — 사람이 대피하려면 출구를 막은 불부터 꺼야 한다 | **발사 모드**: 불을 찾아가 1.2 m 앞에서 스스로 맞히고, 스피커로 대피를 안내한다 |
| **연기 속 센서** — 연기 속에서 라이다와 깊이 카메라는 거리를 틀리게 잰다 | **연기 모드**: 라이다 · 카메라를 끄고 초음파 · 바퀴 · IMU 로 움직이며 사람과 불을 찾는다 |

## 시연 시나리오

<div align="center">
<img src="docs/assets/readme/scenario.jpg" width="560" alt="세 시나리오: 지도 없는 곳 탐사, 탁구공으로 불꽃 과녁 맞히기, 센서를 가린 채 사람 찾기">
</div>

| # | 상황 | 로봇이 하는 일 |
|---|---|---|
| 1 | 지도가 없는 곳 | 프론티어 탐사로 혼자 지도를 만들고 소화기 · 불 · 사람 · 비상구를 표시한다 |
| 2 | 작은 불 | YOLO + 깊이로 불을 찾고 열화상으로 확인한 뒤, 탁구공으로 맞힌다 |
| 3 | 연기 속 사람 | 센서를 가리면 초음파로 위치를 잡고 장애물을 피하며, 레이더 · 열화상으로 사람을 찾는다 |

평소에는 임무 행동 트리(Mission BT)가 순찰하다가 상황을 보고 셋 중 하나를 고른다.

## 사용하기 — 운용 화면 하나로

로봇 전원을 켜고 로그인하면 통합본이 스스로 뜨고 **운용 화면**(limo_fire 운용 화면)이 열린다. 바탕화면 아이콘 **LIMO Fire 실물** 로 다시 켤 수도 있다.
순찰 · 탐사 · 발사 · 연기를 모두 이 화면의 단추로 한다 — 터미널이나 RViz 는 필요 없다.

**움직이기 전에** — 충전기를 뺐는지, 주변이 비었는지 보고, 리모컨을 켜 **SWB 를 위(오토)** 로 둔다. 오토가 아니면 로봇은 명령을 받지 않는다(화면에 "리모컨 오토 아님").
리모컨을 든 사람이 곁에 있다가, 이상하면 SWB 를 내려 바로 세운다.

| 하고 싶은 것 | 위 띠 | 누르는 순서 |
|---|---|---|
| 처음 가는 곳 지도 만들기 | 🗺 프론티어 탐사 | **▶ 프론티어 탐사 시작** → 더 갈 곳이 없으면 끝 (중간에 멈추려면 **■ 프론티어 탐사 멈춤**) |
| 찍은 곳 돌기 | 📍 순찰 | **📍 순찰점 찍기** → 지도를 눌러 점 찍기 → **✔ 점 찍기 끝** → **▶ 순찰 시작** |
| 찾은 물체로 가기 | 아무 데서나 | 오른쪽 물체 목록(소화기 · 문 · 사람 · 불)에서 **가기** |
| 작은 불 맞히기 | 🎯 발사 | 카메라로 불을 한 번 보면 지도에 올라감 → **🎯 조준 시작** (지도 위 불 띠의 **🎯 이 불로 조준** 도 같음) → 다가가 맞춰 서서 한 발 |
| 불을 보면 스스로 대응 | 📍 순찰 | **● 불 대응 켜짐** 이 기본 — 불을 찾으면 스피커로 알리고, 소방당국 신고 카드를 띄우고, 다가가 쏜다 |
| 연기 속에서 움직이기 | 💨 연기 | 탐사로 지도를 만든 뒤 **💾 지도 저장** → 로봇을 시작 자리에 놓고 **📌 2D Pose Estimate** 로 그 자리를 찍기 → **💨 연기 모드 켜기** → 경유지를 만들어 차례로 돎 |
| 연기 모드 끝내기 | 💨 연기 | **■ 연기 모드 끄기** → 저장한 지도로 돌아감. 지도를 새로 만들려면 **↺ 지도 만들기 다시** |

**화면이 알려 주는 것**

| 화면 | 뜻 |
|---|---|
| 지도 왼쪽 위 빨간 띠 **🔥 불 N곳** | 물체 지도에 불이 올라가 있음 — **보기** 로 그 자리로, **🎯 이 불로 조준** 으로 바로 조준 |
| 가운데 빨간 카드 **🚒 소방당국(119)에 연락함** | 불을 찾아 신고 알림을 냄(위치 · 온도). **확인** 으로 닫음. 지금은 기록만 하고 실제 전화는 걸지 않는다 |
| 카메라 칸 **📷 카메라 없음** | 영상이 안 옴. 연기 모드에서는 일부러 카메라를 끈 것이고, 아니면 카메라 선을 본다 |
| 센서 칸 "안 옴" + 까닭 | 그 센서(초음파 · 열화상 · 레이더 등)만 빠진 것 — 나머지는 그대로 돈다 |
| **⏺ 녹화** | 지금 화면의 토픽을 rosbag 으로 남김(실험 기록) |

**안 될 때**

| 증상 | 먼저 볼 것 |
|---|---|
| 단추를 눌러도 바퀴가 안 돈다 | 리모컨 SWB 가 위(오토)인가 · 충전기를 뺐나 |
| 연기 모드를 켰는데 경유지가 안 생긴다 | 먼저 💾 지도 저장을 했나(지도가 비면 경유지를 못 만듦) · 상태 줄의 까닭 |
| 연기 속 위치가 처음부터 어긋난다 | 옮긴 뒤 📌 로 놓은 자리를 찍었나 |
| 🎯 조준이 "지도에 불 없음" | 카메라로 불을 한 번 비춰 지도에 올라가게 한다 |
| 화면이 이상하다 | 위 띠 **🔎 토픽 보기** 로 토픽이 오는지 본다. 그래도 안 되면 터미널 창(limo_fire_real)에서 Ctrl+C 후 바탕화면 아이콘 **LIMO Fire 실물** 로 다시 켠다 |

## 전체 구조

<div align="center">
<img src="docs/assets/readme/system.png" width="900" alt="ROS 2 노드 구조: 센서 → 위치·지도·인식 → 탐사·조준·연기 모드 → Nav2 → 바퀴, Mission BT 가 모드를 켬">
</div>

- **Topic** 은 계속 흐르는 값(센서 · 지도 · 속도), **Service** 는 모드 켜고 끄기, **Action** 은 진행을 보며 취소할 수 있는 주행 · 발사.
- 프론티어 탐사만 Nav2 를 거치지 않고 `/cmd_vel` 을 바로 낸다 — 실물에서 Nav2 명령이 느렸다.
- 노드 · 스레드마다 받고 내는 것은 [실행 구조](docs/runtime_io.md), 센서 토픽은 [센서 토픽](docs/sensor_topics.md), 설계 전체는 [스펙](docs/spec.md).

## 인식 — 화재 현장 7 클래스

<div align="center">
<img src="docs/assets/readme/perception.jpg" width="900" alt="실물 카메라 분할 결과, 불꽃 과녁, 3D 모델 과녁, 학습 사진 예시">
</div>

**YOLO26s-seg**(10.4 M)를 불 · 연기 · 소화기 · 비상구 · 사람 · 문 · 계단 7 클래스로 학습했다.
상자가 아니라 마스크를 내는 것은, 깊이 카메라로 거리를 잴 때 마스크 안 픽셀만 쓰기 위해서다.

- **사진 68,214 장** — D-Fire · Open Images · 검색 이미지 · COCO · LVIS · Wikimedia
- **정답 만들기** — SAM 3 에 물체 이름을 주어 상자 + 마스크를 자동으로 만들고, SigLIP 으로 틀린 라벨을 걸렀다
- **학습** — 직접 짠 C++/CUDA 학습기, RTX 5070 Ti 100 epoch 5.1 시간
- **결과** — test mAP50-95 **0.651**, 로봇(Orin)에서 **29.9 FPS**. 시연용 불꽃 과녁은 처음 6 장 중 2 장만 찾다가 3D 모델 렌더 + 실물 녹화를 더해 6 장 모두(점수 36 % → 99.5 %)

| 비상구 표지 | 소화기 | 문 | 연기 | 불 | 계단 | 사람 |
|---|---|---|---|---|---|---|
| 0.800 | 0.770 | 0.659 | 0.606 | 0.605 | 0.597 | 0.523 |

학습 · 데이터 도구는 [train/detect](train/detect/README.md), 로봇 노드는 [limo_fire_perception](src/limo_fire/limo_fire_perception/README.md).

## ① 평소 순찰 — 버튼 하나

<div align="center">
<img src="docs/assets/readme/patrol_ui.jpg" width="900" alt="통합 뷰어: 카메라, 열화상, 지도 위 순찰점과 찾은 물체, 순찰 단추와 물체 목록">
</div>

1. 지도 위를 눌러 돌 점을 찍고, **순찰** 을 누르면 차례로 돈다.
2. 찾은 소화기 · 문 · 사람이 거리와 함께 목록에 쌓이고, **가기** 를 누르면 그 자리로 간다.
3. 순찰 · 탐사 · 발사 · 연기 · 녹화를 이 화면 하나에서 켜고 끈다. RViz 와 터미널을 따로 쓰던 때는 CPU 가 106 % 까지 올라 경로 계획이 시간 초과됐다.

<div align="center">
<img src="docs/assets/readme/mission_bt.png" width="900" alt="Mission BT: 순찰 → 불·연기 발견 → 사건 기록 → 모드 고르기, 실패해도 다시 순찰">
</div>

**Mission BT** 는 불이 보일 때까지 순찰하고, 모드 하나를 실행한 뒤 다시 순찰한다.
1 초에 5 장 이상 불을 보면 사건으로 기록하고(3 m · 5 분 안은 같은 불, 신고는 한 번), 연기가 보이면 연기 모드, 작은 불이면 발사 모드를 고른다.
순찰점에 못 가면 2 m 밖에서 감시하고 다음 점으로 간다. 트리는 끝나거나 실패해도 멈추지 않는다 — [limo_fire_bt](src/limo_fire/limo_fire_bt/README.md).

## ② 프론티어 탐사 — 1 초에 가장 많이 새로 보는 곳으로

화재 현장에서는 **지도가 빨리 생길수록 다른 모든 것이 빨라진다.** 사람을 빨리 찾고, 불을 작을 때 찾고, 연기가 차기 전에 지도를 끝낸다(연기 모드는 이때 만든 지도로 달린다).
그래서 빈틈없이 칠하기보다 **얼마나 빨리 덮나**(180 초 동안 평균 덮음 AUC, 90 % 덮는 시간 T90)와 **얼마나 빨리 정하나**(판단 시간)를 잰다.

탐사 노드 하나가 두 층으로 돈다.

**위층 — 어디로 갈까 (1 초마다)**

<div align="center">
<img src="docs/assets/readme/explore_upper.png" width="900" alt="프론티어 영역 → 묶기 → 볼 자리 고르기 → 점수 1 등으로 goal, 후보별 점수 표">
</div>

미지 영역 경계(프론티어)를 묶고, 묶음마다 잘 보이는 자리를 뽑아 **점수 = 새로 보일 넓이 ÷ 가는 시간** 이 가장 큰 곳으로 간다.
위 실물 예에서는 가장 가까운 B(19 m², 5 s) 대신 A(36 m², 7 s)로 간다. 고른 목표는 도착하거나 막힐 때까지 붙든다(그래야 앞뒤로 오가지 않는다).

**아래층 — 어떻게 갈까 (0.1 초마다)**

<div align="center">
<img src="docs/assets/readme/explore_lower.png" width="900" alt="라이다 + 깊이 카메라로 낮은 가구까지 장애물 등록, Local Planner 가 1.5 초 앞 궤적을 골라 출발">
</div>

라이다는 11 cm 높이만 보므로 깊이 카메라로 의자 좌판 · 책상 상판까지 장애물에 넣고, A* 경로를 Local Planner 가 실제로 달릴 수 있는 궤적으로 바꾼다.
곧게 달리고 크게 꺾을 때만 제자리에서 돌게 하자 90 % 덮는 시간이 약 1 분 줄었다. 한 걸음 약 6 ms, 위층 결정 약 10 ms (Orin).

**무엇을 남겼나** — 같은 시뮬 8 장면 × 4 판, 실물은 11-16 ~ 11-26 녹화

| 위층 (어디로) | 아래층 (어떻게) | 덮음 AUC | T90 | 판단 시간 | 실물 |
|---|---|---|---|---|---|
| 강화학습 (8 후보 중 고르기) | 강화학습 (주행 명령) | — | — | — | 0.13 m/s, 77 % 멈춤 |
| FUEL (드론 탐사 방법) | A* + Local Planner | 0.559 | 228 s | — | — |
| 판단 모델 (d1-3B) | A* + Local Planner | 0.599 | 189 s | 1.6 ~ 5.0 s | 0.42 m/s, 35 % 멈춤 |
| **규칙: 넓이 ÷ 시간** | **A* + Local Planner** | **0.677** | **134 s** | **14 ms** | **방 하나 약 1 분** |

강화학습은 시뮬에서는 됐지만 실물에서 멈칫하고 오락가락했다(시뮬의 매끈한 벽 · 가구와 실물의 의자 다리 · 낮은 상자가 달랐다). 규칙 + A* 로 충분했기에 2026-11-16 에 그만뒀다 —
그때의 코드 · 결과는 [archive/rl](https://github.com/juyoung020/limo_fire_ws/tree/bd741233/archive/rl/README.md).
실행은 [limo_fire_explore](src/limo_fire/limo_fire_explore/README.md), 시뮬 · 확인 도구는 [train/explore](train/explore/README.md).

## ③ 발사 모드 — 조준할 것을 셋에서 둘로

<div align="center">
<img src="docs/assets/readme/launcher_simplify.jpg" width="900" alt="탁구공이 불꽃 과녁을 맞히는 장면, 차체 회전으로 좌우 조준, 15° 고정 발사 기구">
</div>

| | 처음 | 지금 | 왜 |
|---|---|---|---|
| 끄는 수단 | 물 펌프 + 노즐 | 탁구공 발사대 + 불꽃 과녁 | 물은 흩어져 맞았는지 가리기 어렵고 보드에 튈 수 있다 |
| 좌우 조준 | 노즐 좌우 서보 | 차체(LIMO) 제자리 회전 | 이미 도는 차체를 쓰면 서보가 필요 없다 |
| 상하 조준 | 각도 서보 | 15° 기구 고정 | 맞출 값이 3 개 → 2 개 (서는 거리, 차체 방향) |

**순서** — YOLO 불 마스크 → 마스크 안 깊이 가운데로 거리 → 지도에 불 위치(0.5 s 안에 다시 본 불만) → 1.2 m 고리 위 설 자리 7 곳 검사 → 다가가 좌우 ±1.5° · 거리 ±5 cm 로 정렬 → 장전 + 한 발.
불은 빛나고 형체가 없어 깊이 값이 거의 안 잡히므로, 마스크 안에 남은 깊이의 가운데를 쓰고 값이 모자란 장은 버린다.

**결과 (v1 → v6)**

| 버전 | 날짜 | 바꾼 것 | 결과 |
|---|---|---|---|
| v1 시뮬 물리 | 11-09 ~ 14 | MuJoCo 로 거리 · 속도 · 각도 72 회 | 넘어짐 42 / 72 |
| v2 ~ 3 단순화 | 11-15 ~ 20 | 좌우 = 차체 회전, 상하 15° 고정 | 맞출 값 3 → 2 |
| v4 첫 실물 | 11-23 | 축 −1.35° 틀어짐 → 보정각 | 명중 0 / 7 |
| v5 기구 교체 | 11-24 ~ 25 | 공 속도 3.9 → 6.3 m/s | 서보 힘 부족, 장전 불가 |
| v6 실물 반복 | 11-26 | 옛 기구 + 보정 +1.2° | **조준 20 / 33, 명중 4 / 20** |

조준은 발사 축이 과녁에서 1 cm · 0.6° 안으로 서지만, 공을 미는 고무줄이 한쪽에만 걸려 탄착이 흩어진다. 다음은 발사기를 다시 모델링해 같은 조건 10 발로 분산부터 재고,
빗나가면 탄착을 카메라로 읽어 다음 발을 고치는 방식(ARCHER, Kormushev 2013)을 붙인다.
탐지 · 접근 · 조준은 [limo_fire_hardware](src/limo_fire/limo_fire_hardware/README.md), 실물 시험 순서는 [REAL_FIRE_TEST.md](src/limo_fire/limo_fire_hardware/REAL_FIRE_TEST.md), 발사대 설계는 [hardware/modeling/탁구공발사대](hardware/modeling/탁구공발사대/).

## ④ 연기 모드 — 라이다 · 카메라 없이

<div align="center">
<img src="docs/assets/readme/smoke_sensors.png" width="900" alt="연기에 약한 라이다·카메라는 끄고, 초음파·열화상·레이더·바퀴+IMU 를 쓴다">
</div>

연기가 짙으면 라이다는 가짜 벽을 만들고 카메라는 아무것도 못 본다(Starr & Lattimer 2014). 그래서 **바퀴 + IMU(EKF)로 달리고, 미리 만든 지도의 벽에 초음파를 맞춰 위치를 고치며**,
지도에 없는 장애물은 초음파로 지도에 넣어 경로를 다시 짠다. 사람은 레이더(점), 불은 열화상(32 × 24)으로 확인한다.

<div align="center">
<img src="docs/assets/readme/smoke_pose.png" width="900" alt="시뮬 창고에서 바퀴+IMU 만(왼쪽)과 초음파 보정(오른쪽) 비교, 보정 네 단계">
</div>

달리는 동안 최근 2.5 s 의 초음파 메아리를 모아 0.5 s 마다 지금 위치 근처에서만 지도 벽과 맞추고, 고칠 양의 30 % 만 벽 법선 방향으로 반영한다(튀는 값은 버림).

초음파로 벽을 볼 때마다 한 번에 최대 3 cm · 0.9° 만 고친다.

**시작 위치 — 제자리 한 바퀴.** 초음파는 지도처럼 생기지 않았다. 지도의 벽은 얇은 선인데, 초음파는 15° 원뿔이라 벽을 둥근 호로 그린다(1.3 m 에서 폭 0.35 m).

<div align="center">
<img src="docs/assets/readme/sonar_hough.png" width="900" alt="초음파 호 그대로, 같은 거리 메아리 묶기(RCD), Hough 로 찾은 벽 선, 호들의 공통 접선 원리">
</div>

여러 호에 함께 닿는 직선(공통 접선)을 Hough 변환으로 찾아 호를 벽 선으로 펴고, 편 벽과 잰 거리로 지도에 맞춰 위치와 방향을 고른다.
실물 맵 2 개에서 시작 위치 오차는 미로 7.0 cm · +2.3°, 신규 맵 2.7 cm · −2.6°.

| 지표 | 조건 | 결과 |
|---|---|---|
| 주행 위치 오차 | 실물, 시연 구성, 맵 2 개 (라이다 궤적이 정답) | 평균 7 ~ 8 cm (최대 16 cm) |
| 경유점 완주 | 실물 9 판 | 9 / 9 |
| 초음파 보정 효과 | 같은 9 판, 보정만 끄고 다시 계산 | 10.2 → 8.3 cm |
| 시작 위치 찾기 | 실물, 맵 3 개 | 12 / 12 |
| 지도에 없는 상자 | 시뮬 16 판, 0.70 m/s | 부딪힘 0, 도착 15 / 16 |

근거는 [왜 초음파인가](docs/smoke_mode_rationale.md), 실물 실험은 [초음파 위치 추정 보고서](docs/smoke_sonar_report.md), 실행은 [limo_fire_navigation](src/limo_fire/limo_fire_navigation/README.md).

## 실물에서 바꾼 것

시뮬에서 좋았던 방법도 실물에서 숫자가 안 나오면 바꿨다.

| | 실물에서 본 것 | 바꾼 것 |
|---|---|---|
| 탐사 방식 | 강화학습이 시뮬과 실물이 달라 오락가락하고 규칙보다 느렸다 | "새로 보일 넓이 ÷ 가는 시간" 규칙 + A* |
| 주행 속도 | 곡선 경로를 따라가니 바퀴가 미끄러져 곧게 갈 때도 0.29 m/s | 곧게 달리고 크게 꺾을 때만 제자리 회전 → 0.75 m/s |
| 오락가락 | 1 등 후보가 매초 바뀌어 앞뒤로 오갔다 | 고른 목표는 도착하거나 막힐 때만 바꿈 |
| 조준 | 각도 서보가 고장 나 위아래 조정이 안 됨 | 15° 고정, 1.2 m 에 정확히 서서 쏨 |
| 연기 속 위치 | 카메라 · 라이다를 끄니 시작 위치가 안 잡힘 | 제자리 한 바퀴 초음파로 찾기 (Hough + 거리 보정), 그 뒤는 바퀴 · IMU · 초음파 |

## 한계와 다음

| | 한계 | 다음 |
|---|---|---|
| 프론티어 탐사 | 낭떠러지 같은 곳을 피하는지는 아직 확인하지 못했다 | 깊이 카메라로 바닥이 끊긴 곳을 보고 피한다 |
| 발사 모드 | 표적 깊이보다 공이 흩어지는 발사대 하드웨어 문제가 더 컸다 | 발사대를 다시 설계하고, 빗나간 공은 카메라로 보고 보정한다 |
| 연기 모드 | 주위에 벽이 있어야 지도와 맞출 수 있고, 지도가 미리 있어야 한다 | 벽이 적은 곳 · 지도가 없는 곳에서도 위치를 잡는다 |

**12-17 기말 풀 데모** (덕트호스 미로) — ① 프론티어 탐사로 처음 보는 미로의 지도를 만들고 → ② 지도에 찍힌 소화기를 눌러 그 앞으로 가고 → ③ 불을 조준해 탁구공을 쏘고 → ④ 불을 찾으면 스피커로 대피를 알린다.

## 하드웨어

AgileX LIMO Pro(2D 라이다 · 깊이 카메라 · IMU · Jetson Orin) 위에 ESP32-S3 하나로 센서와 발사대를 붙였다. 추가 부품비 95,127 원.

| 부품 | 역할 |
|---|---|
| 초음파 HC-SR04 × 2 (앞 좌우 ±10°) | 연기 속 위치 보정 · 장애물 |
| 24 GHz 레이더 HLK-LD2450 | 연기 속 사람 위치 |
| 열화상 MLX90640 (32 × 24) | 작은 불 열원 확인 |
| 서보 DS3218 + 3D 출력 발사대 | 탁구공 장전 · 발사 (각도는 15° 고정) |

ROS 쪽은 [ESP32 다리](src/limo_fire/limo_fire_esp32_bridge/README.md) 한 노드가 시리얼을 열어 센서 토픽과 발사 액션 `/launcher/launch` 를 낸다. 전체 부품과 전원은 [부품 목록](docs/parts.md).

## 시작하기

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
