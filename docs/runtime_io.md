# 실행 구조 — 프로세스·스레드·토픽 입출력

로봇에서 합친 탐사(규칙 위층 + A*)와 물체 지도를 돌릴 때 **어느 프로세스·스레드가 무엇을 받아 무엇을 내는지** 한 곳에 모은다.
계획이 아니라 **지금 코드**(2026-11-18 한 프로세스 정리 뒤) 기준이다. 센서 자체의 사양·실측 주기 근거는 [sensor_topics.md](sensor_topics.md), 이름·메시지 규약은 [conventions.md](conventions.md).

**몇 줄로**: 로봇 드라이버(`robot.launch.xml`)는 따로 프로세스들이고, 탐사는 프로세스 `/app`(실행기 스레드 하나, `app.launch.xml`)다. 인식은 컨테이너 `/perception_container`(`perception.launch.xml`)에 따로 뜬다(11-20). 로봇은 `real.launch.xml`(시뮬은 `sim.launch.xml`) 하나로 띄우고, 둘이 `app.launch.xml`·`perception.launch.xml` 을 include 한다(2026-12-13 부터 — `app.launch.xml` 의 `stack`·`perception` 인자는 없앰). 아래 "한 스레드" 설명(인식까지 `/app` 안)은 11-18 ~ 11-20 의 옛 구성이다.
그 한 스레드가 차례로: 영상을 받아 GPU 에 걸고(기다리지 않음) → 끝난 탐지를 꺼내 물체 지도에 넣고 → 라이다 한 장마다 탐사 걸음 하나
(지도·관측 → 규칙 위층(점수 1 등 후보) → A* 추종) → `/cmd_vel`. 위층은 규칙이라 밖에 묻는 서버가 없다.

**읽는 법**
- QoS(서비스 품질)는 `신뢰성 / 지속성 / 깊이` 로 적는다: R = RELIABLE(신뢰), BE = BEST_EFFORT(최선), V = VOLATILE(휘발), TL = TRANSIENT_LOCAL(늦게 온 구독자도 마지막 값을 받음).
  `SensorData` = rclcpp `SensorDataQoS()` = BE / V / 5. 숫자만 적은 것(`10`)은 rclcpp 기본 = R / V / 그 깊이.
- 주기는 코드로 정해진 값이다. 센서 실측 값은 [sensor_topics.md](sensor_topics.md#한눈에).
- 모듈의 주 노드 토픽은 이름공간 바로 아래(`/explore/status`, `/perception/detections`). 이름 규칙·옛 이름 표는 [conventions.md "이름"](conventions.md#이름-노드토픽서비스launch--2026-11-18).
- 근거 파일은 `src/limo_fire/<패키지>/src/…`, 탐사 공용 헤더는 `train/explore/scripts/…`.

## 한 장 요약 — 모듈마다 입력 · 출력 · launch · 확인 명령

| 모듈 | 노드 | 받는 것 | 내는 것 | launch | 확인 |
|---|---|---|---|---|---|
| 로봇 (섀시·센서) | `/limo/limo_fire_base` · `/ydlidar_ros2_driver_node` · `/camera/camera` · `/ekf_filter_node_odom` | `/cmd_vel` | `/odom` `/imu` `/rc_state` `/scan` `/camera/color/image_raw` `/camera/depth/image_raw` `/odometry/filtered` TF | `limo_fire_bringup robot.launch.xml` | `ros2 topic hz /scan` · `ros2 topic echo /rc_state --once` |
| 지도 (SLAM) | `cartographer_node` · `cartographer_occupancy_grid_node` | `/scan` `/imu` `/odometry/filtered` | `/map`, TF `map→odom`(단독 `mapping.launch.xml` 기본) 또는 `/tracked_pose`(`real`·`sim` 은 `map_odom_tf:=false` → `smoke_mode` 가 `map→odom`) | `real.launch.xml`(`slam:=true` 기본 → `limo_fire_bringup mapping.launch.xml map_odom_tf:=false`) | `ros2 run tf2_ros tf2_echo map base_link` |
| 탐사 | `/explore/explorer` (컨테이너 `/app`) | `/scan` `/odom` `/imu` `/camera/depth/*` `/rc_state` TF, `/explore/goal` `/perception/objects` | `/cmd_vel`(dry_run:=false) `/explore/status` `/explore/state` `/explore/done` `/explore/goal_status`, debug 면 `/explore/cmd_debug` `/explore/candidates` `/explore/candidates_text` `/explore/goal_marker` | `real.launch.xml`(`explore:=true` 기본 → `limo_fire_explore app.launch.xml`) | `ros2 service call /explore/enable std_srvs/srv/SetBool "{data: true}"` · `ros2 topic echo /explore/status` |
| 물체로 가기 | (탐사 안) `/explore/explorer` | `/explore/goal` (글, 빈 글 = 지움) | `/explore/goal_status` | `real.launch.xml` (탐사 + 인식, 둘 다 기본) | `ros2 topic pub -1 /explore/goal std_msgs/msg/String "{data: '의자'}"` · `ros2 topic echo /explore/goal_status` |
| 인식 | `/perception/object_detector` · `/perception/object_map` (컨테이너 `/perception_container`) | `/camera/color/image_raw` `/camera/depth/*` TF | `/perception/detections` `/perception/mask` `/perception/detection_image` `/perception/objects` `/perception/markers` `/perception/summary`, 서비스 `/perception/{clear,save,load}_objects` | `real.launch.xml`(`perception:=true` 기본 → `limo_fire_perception perception.launch.xml`) | `ros2 topic echo /perception/objects --once` · `ros2 service call /perception/clear_objects std_srvs/srv/Trigger` |
| 주행 (Nav2, 저장 지도) | Nav2 노드들 · `/explore/object_goto` | `/map` `/scan` TF, `/goal_pose`, `/explore/goal` | `/cmd_vel`, `/plan`, `/explore/goal_status` | `limo_fire_bringup navigation.launch.xml` | `ros2 action list` |
| 화면 | `/limo_fire_viewer` (통합 뷰어) | 위 표시 토픽 | `/explore/enable` 등 모드 단추 서비스 부름 | `limo_fire_viewer viewer.launch.xml` (따로) | |

로봇에서 띄우는 것은 하나뿐이다(화면은 통합 뷰어 — 기본 이 컴퓨터 화면, PC 에서 원격으로 볼 때는 로봇 `viewer:=false`):

```bash
ros2 launch limo_fire_bringup real.launch.xml   # 로봇 드라이버 + Cartographer + Nav2 + 탐사 /app + 인식 /perception_container + 뷰어 … (다 멈춘 채 뜸)
```

`app.launch.xml` 은 손으로 띄우지 않는다 — `real`·`sim.launch.xml` 이 include 한다. 인자: `dry_run`(기본 true — `/cmd_vel` 안 냄. `real`·`sim` 은 false 를 넘기고 탐사는 꺼진 채 뜸) · `debug`(화면 표시 토픽 — 탐사 후보, 기본 false, `real`·`sim` 은 true) · `require_rc` · `record` · `perception_config`(클래스 이름 파일 — "○○ 로 가" 이름 맞추기) · `camera_in_app`(카메라 드라이버도 `/app` 안에 — `robot.launch.xml camera:=false` 와 짝, 로봇 확인 전, 아래 "카메라를 /app 에") · `params_override`.

## 한눈에 — 데이터 흐름

```mermaid
flowchart LR
  subgraph P1["robot.launch.xml (따로 프로세스들)"]
    LB["/limo/limo_fire_base<br>섀시"]
    YD["/ydlidar_ros2_driver_node"]
    OB["/camera/camera<br>Orbbec Dabai DC1"]
    EKF["/ekf_filter_node_odom"]
  end
  CG["cartographer<br>(real·sim: pose_only, TF 안 냄)"]
  SM["/smoke_mode<br>(navigation.launch.xml)"]
  subgraph PC["/perception_container — 실행기 스레드 하나 (perception.launch.xml)"]
    YO["/perception/object_detector<br>GPU 비동기"]
    OM["/perception/object_map"]
  end
  subgraph APP["/app — 프로세스 하나 · 실행기 스레드 하나 (app.launch.xml)"]
    EX["/explore/explorer"]
  end
  RV["RViz"]
  USER(("사람"))

  OB -- "컬러 30 Hz" --> YO
  YO -- "탐지 · 마스크 (프로세스 안, 복사 없음)" --> OM
  OB -- "깊이 30 Hz" --> OM
  OB -- "깊이 30 Hz" --> EX
  YD -- "/scan 10 Hz" --> EX
  YD --> CG
  LB -- "/odom · /imu · /rc_state" --> EX
  EKF --> CG
  CG -- "/tracked_pose (smoke_slam_handover 거쳐)" --> SM
  SM -- "TF map→odom" --> EX
  SM -- "TF map→odom" --> OM
  OM -- "/perception/objects 10 Hz" --> EX
  USER -- "/explore/goal" --> EX
  EX -- "/cmd_vel 10 Hz" --> LB
  EX -. "/explore/* 표시" .-> RV
  OM -. "/perception/markers" .-> RV
```

- 합친 탐사에서는 Nav2·AMCL 을 띄우지 않는다. `explorer` 는 Cartographer 의 `/map` 을 **읽지 않고** 라이다·깊이로 자기 지도를 만든다. 위치는 TF `map → base_link` 로만 받는다(`map → odom` 은 단독 실행이면 Cartographer, `real`·`sim` 이면 `smoke_mode`).
- `explorer` 는 EKF 결과(`/odometry/filtered`)가 아니라 섀시의 원래 `/odom` 을 읽는다(시뮬 관측과 같게).
- TF 사슬: `map → odom`(단독 `mapping.launch.xml` 은 Cartographer `published_frame = odom` 50 Hz, `real`·`sim` 은 `smoke_mode` 20 Hz) → `base_link`(EKF, 30 Hz) → 센서(`robot_state_publisher` 정적 TF + Orbbec 드라이버의 `camera_*_frame`).

## 프로세스와 launch

| launch | 프로세스 (노드) | 켜는 조건 |
|---|---|---|
| `limo_fire_bringup/robot.launch.xml` | `robot_state_publisher` · `joint_state_publisher` · `/limo/limo_fire_base` · `/camera/camera_container`(컴포넌트 `/camera/camera`) · `/ydlidar_ros2_driver_node` · `/ekf_filter_node_odom` · `esp32_bridge` · `rviz2` · `jetson_clocks`(한 번 돌고 끝) | 섀시·EKF 는 `base:=true`(기본), 카메라는 `camera:=true`(기본 — `false` 면 `/app` 이 올림), ESP32 는 `esp32:=true`, RViz 는 `viz:=true` |
| `limo_fire_bringup/real.launch.xml` | 아래 것들을 include: `robot.launch.xml` · `mapping.launch.xml`(`map_odom_tf:=false` — `cartographer_node` · `cartographer_occupancy_grid_node`) · `navigation.launch.xml`(Nav2 · `smoke_mode` · `smoke_slam_handover`) · `app.launch.xml` · `perception.launch.xml` · 순찰 · 조준 · 녹화 · 임무 BT · 뷰어 | 실물은 이것 하나로 띄운다. 켜고 끄는 인자(`robot` `slam` `explore` `perception` `bt` `viewer` `esp32` `aim` `recorder` …) 기본 true |
| `limo_fire_explore/app.launch.xml` | **`/app`** (`component_container` — 한 스레드 실행기, 컴포넌트 `/explore/explorer`, `use_intra_process_comms`) | `real`·`sim` 의 `explore:=true` |
| `limo_fire_perception/perception.launch.xml` | **`/perception_container`** (한 스레드 실행기, `/perception/object_detector` · `/perception/object_map`, 프로세스 안 전달) | `real` 의 `perception:=true`(기본) · `sim` 의 `perception:=true` |

- 시뮬(`sim.launch.xml`)도 같은 짜임이다: 탐사는 `explore`(기본 `slam` 과 같음)면 `/app`, 인식은 `perception:=true` 면 `/perception_container`.
- 저장 지도 주행(`navigation.launch.xml`)의 "○○ 로 가" 는 `limo_fire_navigation object_goto`(따로 프로세스, Nav2 액션). `/app` 과 같이 띄우지 않는다(둘 다 `/explore/goal` 을 받음).
- `env.sh` 는 RMW 를 정하지 않으므로 Humble 기본(Fast DDS 2.6)이다. 프로세스 사이는 DDS(직렬화 → 공유 메모리·UDP → 역직렬화), `/app` 안은 프로세스 안 전달(포인터).
  `env.sh` 가 `FASTRTPS_DEFAULT_PROFILES_FILE` 로 공유 메모리 칸을 4 MB 로 키운 설정을 고른다(아래 "DDS 설정") — 카메라와 `/app` 을 모두 `env.sh` 셸에서 띄운다.

## 스레드 — 무엇을 받아 무엇을 내나

| 프로세스 | 스레드 | 받는 것 | 하는 일 | 내는 것 |
|---|---|---|---|---|
| `limo_fire_base` | 시리얼 읽기 (`std::thread readData`) | UART 프레임 460800 bps | 프레임 해석, 시각 = 받은 때 `now()` | `/odom` `/imu` `/limo_status` `/rc_state` `/motor_states` `/wheel_odometry` (이 스레드에서 바로 발행) |
| | 실행기 (`rclcpp::spin`, 한 스레드) | `/cmd_vel` | 속도 명령 프레임 만들기 | UART 쓰기 |
| `ydlidar_ros2_driver_node` | main 고리 (`WallRate 20`) + SDK 안 읽기 스레드 | USB 시리얼 | 한 바퀴 모으기 | `/scan` (main 에서 발행) |
| `camera_container` | 실행기 1 개 + Orbbec SDK 프레임 콜백 스레드 + `colorFrameThread_` | USB 영상 | 깊이→컬러 정렬(HW), 메시지 만들기 | `/camera/color/*` `/camera/depth/*` + TF |
| `ekf_filter_node_odom` | 실행기 1 개 (30 Hz 타이머) | `/odom` `/imu` | 융합 | `/odometry/filtered`, TF `odom→base_link` |
| `cartographer_node` | 실행기 + Cartographer 뒤 작업 스레드 | `/scan` `/imu` `/odometry/filtered` + TF | SLAM | TF `map→odom`, `/submap_list` 등 → `occupancy_grid_node` 가 `/map` (1 s) |
| **`/app`** | **실행기 (component_container, 한 스레드)** — 우리 코드는 모두 여기서 차례로 | 아래 셋의 모든 구독·타이머·서비스, `/tf` `/tf_static` (TF 스레드 없음) | ① `object_detector`: 영상 콜백이 GPU 에 걸고(비동기) · 2 ms 타이머가 `cudaEventQuery` 로 끝났나만 묻고 끝나면 꺼내 발행 ② 깊이 한 장을 한 번 받아(구독 하나) `object_map`·`explorer` 콜백을 차례로 부름 ③ `object_map`: 탐지·깊이 짝 → 20 ms 타이머가 그 시각 TF 있는 장부터 지도에 ④ `explorer`: `/scan` 한 장 = 걸음 하나(감각 → 판 끝 → 깊이 → 규칙 위층 → A* 추종 → 명령), TF 는 5 ms 타이머로 막지 않고 기다림 | `/perception/*` `/explore/*` `/cmd_vel` |
| | DDS 안 스레드 (Fast DDS 받기·이벤트·타이머 — 우리 코드 아님) · CUDA·TensorRT 드라이버 안 스레드 | 네트워크·공유 메모리 | 역직렬화해 실행기 줄에 넣음 | |
| 통합 뷰어 `limo_fire_viewer` | 화면 스레드(egui) + ROS 스레드(r2r) | 화면 토픽 (켠 표시만) | 콜백은 값만 바꾸고 화면 스레드가 새 메시지 때만 그림 | 모드 단추 서비스 부름 (`/explore/enable` 등) |

`/app` 이 막히지 않는 까닭: 오래 걸리는 일은 다 기다리지 않는다 — GPU 는 걸고 묻기만(`TrtYolo::ready`), TF 는 줄에 두고 다시 봄.
재는 곳: `object_detector` 5 초 로그의 "콜백 최대 ms", `/explore/status` 의 "평균 ms: 걸음 · 관측 · 위층 (최대)".

### 복사 — 프로세스 안·밖

| # | 길 | 복사 | 크기·횟수 |
|---|---|---|---|
| 1 | 카메라 → `object_detector` 컬러 | DDS 직렬화(카메라) → 역직렬화 → `memcpy` 고정 메모리 → `cudaMemcpyAsync` H2D | 640×480 rgb8 = 921 KB, 30 장/초 × 3 번 (`bgr8` 이면 색 바꿈 1 번 더) |
| 2 | GPU → `/perception/mask` → `object_map` | D2H → `msg.data.assign` 1 번 → 프로세스 안 `unique_ptr` (복사 없음) | 307 KB, 물체가 있을 때만 |
| 3 | `/perception/detections` → `object_map` | 프로세스 안 `unique_ptr` (복사 없음) | 작음 |
| 4 | 카메라 → 깊이 (`object_map`·`explorer`) | 구독 **하나**에 역직렬화 1 번 → 같은 `ConstSharedPtr` 을 두 노드 콜백에 함수 부름으로 (`limo_fire_perception/shared_image.hpp`) | 640×480 16UC1 = 614 KB × 30 장/초 × **1** (앞: × 2) |
| 5 | `/perception/objects` → `explorer` | TL(임무 BT 가 TL 로 받음)이라 프로세스 안 전달을 끔 → 같은 프로세스 안에서도 직렬화 1 + 역직렬화 1 | 물체 수 × 수백 B, 10 Hz |
| 6 | `/scan` → `explorer` | 역직렬화 + `Scan` 구조체로 `ranges`·`intensities` 복사 | 약 250 점, 10 Hz |
| 7 | TF | `/tf` 를 받는 노드마다 TF 버퍼 따로 (`explorer`·`object_map`·Cartographer·EKF·RViz) | `map→odom`(Cartographer 50 Hz 또는 `smoke_mode` 20 Hz)이 가장 많음 |

4 번 깊이는 2026-11-18 까지 구독마다(두 번) 역직렬화했다. 중계 노드(한 번 받아 ROS 토픽으로 다시 냄)로는 줄지 않는다 — Humble rclcpp 는 밖에서 온 메시지를
프로세스 안으로 넘길 때 한 번 복사한다(`any_subscription_callback.hpp` `create_ros_unique_ptr_from_ros_shared_ptr_message`). 그래서 토픽을 새로 내지 않고
**프로세스에 하나인 표**(`liblimo_fire_shared_image.so`)가 토픽마다 구독 하나를 쥐고 받은 `ConstSharedPtr` 을 붙은 노드 콜백에 차례로 넘긴다:
- 처음 부른 노드(보통 `explorer`)에 구독이 생기고, 그 노드가 빠지면 남은 노드에 다시 만든다. QoS 는 둘이 쓰던 SensorData 그대로, 받기 메시지 32 개를 돌려 써 장마다 할당 안 함.
- `object_map` 은 그 포인터를 ApproximateTime(탐지 ↔ 깊이 0.05 s) 입력에 넣고, `explorer` 는 가장 최근 깊이로 쥔다 — 둘의 뜻은 그대로.
- 확인: `ros2 topic info -v /camera/depth/image_raw` 의 Subscription count 가 `/app` 에서 1(앞: 2), `/app` 로그 "영상 /camera/depth/image_raw: … 나눠 씀 — 받는 노드 2 개". 시험 `test_shared_image`(구독 하나 · 같은 포인터 · 만든 노드가 빠지면 넘겨 받음).
- 앞·뒤 (이 PC, 4 MB 칸): 다른 프로세스 합성 깊이 30 Hz 만 받는 `/app`(explorer + object_map) CPU 30 s × 4 번씩 번갈아 — 앞 3.07~3.30 % (평균 3.17) → 뒤 2.20~2.50 % (평균 2.29), 한 코어의 약 0.9 % 줄음.
  녹화 `1116_fuel_rl_1` 재생(+ 미리 만든 탐지) 물체 지도 파일은 앞 3 번 · 뒤 3 번 모두 바이트까지 같음(md5 1b76ce81…), 그때 `/app` CPU 앞 5.72~5.94 % · 뒤 5.14~5.25 %(한 번 7.82 % 튐).

### DDS 설정 — 공유 메모리 칸 4 MB (`limo_fire_bringup/config/fastdds.xml`)

같은 컴퓨터 안 프로세스 사이(카메라 → `/app`)는 Fast DDS 공유 메모리로 간다. 보내는 참가자가 **자기 칸(segment)** 에 쓰고 받는 쪽이 읽는데,
칸 기본값 512 KB 가 영상 한 장(컬러 921 KB · 깊이 614 KB)보다 작아 받는 쪽이 다 읽기 전에 덮이면 그 장은 빠진다.
Fast DDS 문서: "Setting a segment_size close to or smaller than the data size poses a high risk of data loss"
([Shared Memory Transport, 2.6](https://fast-dds.docs.eprosima.com/en/v2.6.10/fastdds/transport/shared_memory/shared_memory.html)),
같은 일을 겪은 사례 [ROS Discourse #39874](https://discourse.openrobotics.org/t/shared-memory-transport-in-fastdds-for-image-publisher-has-lower-frame-rate-than-udp-transport/39874) (4.1 MB 영상 5.5 → 25 fps).

| 파일 | 전송 | 쓰는 곳 |
|---|---|---|
| `fastdds.xml` | 공유 메모리 칸 4 MB + UDPv4 (Humble 기본과 같은 둘, 칸만 큼) | PC (`env.sh` 기본) |
| `fastdds_localhost.xml` | 위와 같고 UDP 를 `127.0.0.1` 로만 | 로봇 (`~/wego_ws` 가 있으면 `env.sh` 가 고름) = 옛 `ROS_LOCALHOST_ONLY=1` 과 같은 범위 |

- `ROS_LOCALHOST_ONLY=1` 은 같이 쓰지 않는다(`env.sh` 가 끔): rmw_fastrtps 가 XML 위에 자기 전송(UDP 127.0.0.1 + 512 KB 칸)을 더 붙여 칸이 둘이 된다
  (rmw_fastrtps_shared_cpp `participant.cpp`, 이 PC 에서 발행 프로세스에 4 MB·512 KB 칸이 같이 붙는 것을 봄).
- 64 KB 조각으로 나눠 보내는 것은 그대로다(참가자의 최대 메시지 = 전송들 가운데 가장 작은 것 = UDP 65500 B). 칸을 키우면 조각 여러 장이 덮이지 않고 칸에 남는다.
- 칸은 참가자(프로세스)마다 하나씩 `/dev/shm/fastrtps_*` 4 MB (쓴 만큼만 메모리를 씀).
- 대시보드로 띄운 WeGo 드라이버처럼 `env.sh` 없이 뜬 발행자는 기본 칸 그대로다 — 카메라는 `robot.launch.xml` 로 띄운다.

**확인 (이 PC, 합성 카메라)**: 다른 프로세스가 640×480 깊이 16UC1 + 컬러 rgb8 을 30 Hz(R / V / 10, 카메라와 같은 QoS)로 내고, 받는 프로세스가 깊이 구독 2 개 + 컬러 1 개
(SensorData, `/app` 과 같음)로 받은 때 − stamp 를 잼. 도구는 저장소 밖 보조(`depth_bench`, rclcpp 컴포넌트 둘).

| 조건 | 기본 (512 KB) 받은 장 · 빠진 비율 | 4 MB 받은 장 · 빠진 비율 |
|---|---|---|
| 코어 제한 없음 (30 s × 5 번) | 깊이 29.2~29.6 Hz (1.3~2.8 % 빠짐) · 컬러 29.6~29.8 Hz (0.6~1.2 %) | **30.0 · 30.0 Hz (0 %)** 5 번 모두 |
| 두 프로세스를 코어 2 개에 (`taskset -c 2,3`, 20 s × 2 번) | 깊이 28.7 · 29.4 Hz · **컬러 14.5 · 18.5 Hz (38~52 % 빠짐)** | 30.0 · 30.0 Hz (0 %) |
| 코어 1 개에 (`taskset -c 2`, 30 s × 3 번) | **거의 0 장** (깊이 0 · 0 · 6 장, 컬러 0 · 0 · 1 장) | 30.0 · 30.0 Hz (0 %) |

- 받은 장의 지연(중앙 0.5~0.9 ms)·CPU(한 코어 기준 발행 2.2~3.7 %, 받기 2.3~3.0 %)는 둘이 잡음 안에서 같다 — 얻는 것은 **빠지는 장이 없어짐**이다. 받는 쪽 CPU 가 몰릴수록(로봇: YOLO·RViz) 기본 칸의 손실이 커진다.
- 전송 확인: 발행 프로세스를 `strace -f -e sendmsg,sendto` 로 7 s 보면 UDP 는 43~64 번 · 14~22 KB(발견만, 60 KB 넘는 것 0) — 영상 1.5 MB × 30 장/초는 모두 공유 메모리로 감.
  칸 크기는 `/proc/<발행 PID>/maps` 의 `/dev/shm/fastrtps_*` 파일 크기: 기본 549 408 B, 이 설정 4 219 424 B. 공유 메모리 덤프(`rtps_dump_file`)의 데이터 조각은 65 528 B.
- 범위 확인: `fastdds_localhost.xml` ↔ `ROS_LOCALHOST_ONLY=1` 참가자는 양쪽으로 받음(150 장/5 s), 기본 참가자와는 0 장 — `ROS_LOCALHOST_ONLY=1` ↔ 기본도 0 장이라 옛 동작과 같음. 이 판의 UDP 목적지는 127.0.0.1 · 239.255.0.1 뿐.

### 카메라를 /app 에 (`camera_in_app:=true` — 기본 꺼짐, 로봇에서 확인 전)

`robot.launch.xml camera:=false`(카메라만 빼고 드라이버들) + `app.launch.xml camera_in_app:=true`(Orbbec 컴포넌트도 `/app` 에) 짝이다.
**`real.launch.xml` 에는 이 둘을 넘길 인자가 아직 없다** — 로봇에서 시험하려면 먼저 `real.launch.xml` 에 인자를 더해 `robot.launch.xml` 에 `camera:=false`, `app.launch.xml` 에 `camera_in_app:=true` 가 가게 해야 한다.
2026-12-13 지금은 인식이 `/perception_container` 라, 카메라를 `/app` 에 올려도 프로세스 안으로 받는 것은 `explorer`(깊이)뿐이고 `object_detector` 는 그대로 프로세스 사이로 받는다 (아래 이득 표는 인식도 `/app` 에 있던 때 잰 것).

- Orbbec 컴포넌트(`orbbec_camera::OBCameraNodeDriver`, 같은 `config/orbbec_dabai_dc1.yaml`, 이름 `/camera/camera` 그대로)를 `/app` 에 올리고 **이 노드만** 프로세스 안 전달을 끈다
  (드라이버의 transient_local 발행자 `depth_to_color` 등 때문에 켜면 rclcpp 가 거부). 같은 프로세스 = 같은 DDS 참가자라 Fast DDS 가 영상을 공유 메모리·UDP 없이 받는 쪽에 바로 넘긴다
  (직렬화 1 · 역직렬화 1 은 남음 — 깊이는 구독 하나라 1 번).
- 대가: 카메라 SDK 가 죽거나 멈추면 `/app`(탐사·`/cmd_vel`)도 같이 죽는다. 드라이버 스레드(SDK 프레임 콜백 · 컬러 스레드)가 `/app` 에 들어오고, 드라이버의 실행기 콜백(TF 10 Hz 등)이 우리 한 스레드 실행기에서 돈다.
  그래서 기본은 꺼 두고, 로봇에서 아래로 이득이 확인되면 기본을 바꾼다.
- 기대 이득 (이 PC 합성 카메라 — 깊이 + 컬러 30 Hz, 받기 깊이 2 + 컬러 1, 4 MB 칸, 30 s × 3 번 번갈아. 이때 PC 에 다른 사람 작업이 돌아 부하 평균 24):

| | 따로 프로세스 (지금) | 한 프로세스 (`camera_in_app`) |
|---|---|---|
| 받은 장 | 30.0 · 30.0 Hz | 30.0 · 30.0 Hz |
| 깊이 지연 중앙 · p99 | 1.05~1.45 · 3.8~4.6 ms | **0.46~0.71 · 0.59~0.88 ms** |
| CPU (발행 + 받기, 한 코어) | 4.0 · 5.6 · 4.6 % | **2.5 · 2.1 · 2.9 %** |

  (합성 발행자는 장마다 1.5 MB 를 채우는 몫도 들어 있다 — 실물 드라이버의 MJPG 풀기·정렬 몫은 그대로라 로봇 이득은 CPU 2 % 안팎·지연 1 ms 안팎으로 본다.)

**로봇에서 확인할 차례** (주행 없음 — 탐사를 켜지 않는다. `real.launch.xml` 은 탐사에 `dry_run:=false` 를 넘기지만 탐사는 꺼진 채 뜬다. 위 인자를 더한 뒤):
1. 두 터미널 모두 `source env.sh`(DDS 4 MB 설정), `colcon build --packages-select limo_fire_bringup limo_fire_perception limo_fire_explore`.
2. 앞: `real.launch.xml` 을 그대로 띄우고 60 s 동안 `pidstat -u -p $(pgrep -f __node:=camera_container),$(pgrep -f __node:=app),$(pgrep -f __node:=perception_container) 5`,
   `ros2 topic hz /camera/depth/image_raw` · `/camera/color/image_raw`, `object_detector` 5 초 로그의 "콜백 최대 ms", `/explore/status` 의 걸음 ms.
3. 뒤: 끄고 `camera:=false` · `camera_in_app:=true` 가 가게 다시 띄움. `/app` 로그에 `Loaded node '/camera/camera' in container '/app'`,
   `ros2 component list` 의 `/app` 아래 `/camera/camera` · `/explore/explorer` (인식 둘은 `/perception_container` 아래).
4. 같은 것을 잼: `pidstat -u -p $(pgrep -f __node:=app),$(pgrep -f __node:=perception_container) 5`(앞의 세 프로세스 합과 견줌) · 주기 · 콜백 최대 · 걸음 ms. `ros2 topic info -v /camera/color/image_raw` 에 발행 `/camera/camera` 와 받기 `/perception/object_detector`.
5. 영상 한 장이 `/app` 안에서 끝나는지: `sudo strace -f -c -e trace=sendmsg,sendto -p $(pgrep -f __node:=app)` 10 s — UDP 는 발견·`/perception/*` 의 RViz 몫만이어야 함.
6. 판정: 주기가 같거나 오르고 CPU 합이 줄면 이득. 카메라 USB 를 뺐다 꽂는 시험은 하지 않는다(`/app` 이 같이 죽을 수 있음 — 죽으면 이 선택지를 버림).

### 앞(11-18 이름 정리) · 뒤(이 구조) — PC 녹화 재생 (`1116_fuel_rl_1`, `--clock`, 켬 dry run, 40 s 평균)

| | 앞 | 뒤 |
|---|---|---|
| 우리 프로세스 | 3 (`explorer` · `object_goto` · `perception_container`) | **1** (`/app`) |
| 스레드 (`ps -T`, DDS 안 스레드 포함) | 12 + 12 + 13 = 37 (+ 로봇 YOLO 작업 스레드 1) | **14** (실행기 1 + DDS 13) |
| 우리 노드 (`ros2 node list`) | 4 + 컨테이너 1 | 2 + 컨테이너 1 (로봇은 + `object_detector`) |
| 우리 `/explore/*` 토픽 | 15 | 6 (`debug:=true` 면 11) |
| CPU (한 코어 %) | 5.9 + 0.5 + 3.2 = 9.6 | **8.5** |
| RSS | 61.9 + 27.4 + 38.6 = 127.9 MB | **75.9 MB** |

(이 PC 는 TensorRT 가 없어 `object_detector` 없이 잼 — 로봇 값은 로봇에서. 결정은 앞·뒤가 같음: 같은 걸음에 같은 목표 칸 133400 · 179432 · 154847, 같은 명령)

### CPU 줄이기 (2026-11-23) — 실물 입력 끊김(라이다·TF·오도메트리 0.3 s) 대응

실물 Orin(6 코어) top: Cartographer 144 % · 카메라 72 % · RViz 67 % · 녹화 67 % · `/app` 61 % · EKF 33 %, load 9 — 바쁠 때 탐사가 "입력 끊김"으로 명령 0.
PC 에서 실물 bag(`1103_M_drive1` · `1103_M_drive3` · `1116_fuel_rl_1` · `1104_M_cmd_mix`) 1x 재생으로 모듈마다 잼 (perf 가 막힌 PC 라 표본 프로파일러 — `LD_PRELOAD` SIGPROF 1 ms).

| 모듈 | 바꾼 것 | PC 재생 결과 | 품질 확인 |
|---|---|---|---|
| 탐사 `/explore/explorer` | `RobotEnv::update_track_persist` 가 걸음마다 지도 512² 칸 전체를 여러 번(3×3 둘레 포함) 돌던 것을, 값이 0 이 아닐 수 있는 칸 사각형(로봇 지도 건드린 범위 · 라이다 맞은 칸 · 빔 지나간 칸 · 저장 지도 거름 바탕)만 | `/app` CPU 표본의 53 % 가 이 함수 → 10 %. 관측 시간(`obs`) 6.8 ~ 8.9 → 1.6 ~ 3.0 ms, 장→명령 지연 p50 7.5 ~ 11.2 → 3.0 ~ 4.7 ms, 노드 CPU s −27 ~ −41 % (같은 날 HEAD 빌드와 nav9 9 판) | 새 · 옛 판을 걸음마다 둘 다 돌려 결과 배열 비트 비교: 재생 7 개(탐사 · 주행 목표, map · odom 틀) 5 100 번 넘게 불러 다름 0 · nav9 판정 9 판 |
| 탐사 | 장 시각 TF 기다림 5 ms 타이머를 기다리는 장이 있을 때만 | 실행기 헛깸 초당 200 → 0 (기다릴 때만) | 같음 |
| Cartographer (`cartographer_2d.lua`) | `trajectory_publish_period` 30 ms → 0.5 s · 백그라운드 스레드 4 → 2 · 최적화 Ceres 스레드 7 → 2 | 평균 −8 ~ −21 %, 0.1 s 창 최대 1.3 ~ 3.5 → 1.1 ~ 2.1 코어 (최적화 때 코어를 다 잡지 않음) | 최종 궤적 · 지도: 같은 설정 반복끼리 차이 안 (drive1 · fuel 은 비트까지 같음) |
| 카메라 (`orbbec_dabai_dc1.yaml`) | `tf_publish_rate` 10 → 0: 카메라 안 고정 프레임 4 개를 `/tf_static` 한 번으로 | `/tf` 98 → 88 장/s (bag 1116 기준) — 받는 노드 모두 덜 깸. PC 에서 EKF 차이는 잴 수 없을 만큼 작음 | 같은 값 (고정) |
| 녹화 (`record.launch.xml`) | `storage:=mcap` 선택 더함 (기본 sqlite3 그대로 — 분석 스크립트가 .db3 를 읽음) | 녹화 CPU 7.3 → 5.1 % (3 번씩) | 같은 토픽 · 크기 233 → 227 MB |
| EKF | 안 바꿈 — `print_diagnostics` 끄기는 CPU 차이 없음 | | |

2026-11-25 — 운용 화면(통합 뷰어)이 늘 떠 있게 되면서 생긴 영상 낭비 둘 (동작은 같음, 로봇에서 `top` 으로 확인할 것):

| 모듈 | 바꾼 것 | PC 에서 잰 것 |
|---|---|---|
| 뷰어 → 카메라 | 뷰어가 "대신 볼 카메라"(`/camera/color/image_raw/compressed`) · 겹칠 탐지 · 분할(`/perception/mask`)을 늘 구독하던 것을 YOLO 결과 영상이 `fallback_after_s`(2 s) 넘게 안 올 때만 (돌아오면 `fallback_hold_s` 5 s 뒤 끊음). 구독자가 있으면 풀지 않아도 카메라 드라이버(image_transport)가 장마다 JPEG(품질 95)을 만들고 분할 영상(307 KB)이 프로세스 밖으로 한 번 더 나감 | 발행자 쪽 구독자 수: 옛 뷰어 늘 1 → 새 뷰어 YOLO 영상이 오면 0, 끊기면 2.5 s 안에 1. JPEG 품질 95 한 장 1.22 ms(Ryzen 5600X 한 코어) × 30 장/s = 한 코어의 3.7 % · 71 KB × 30 = 2.1 MB/s 가 녹화할 때만 남음. 프로세스 CPU 차이는 이 PC 에서는 재는 흔들림(±2 %) 안 |
| YOLO `object_detector` | 결과 영상(덧칠 받기 · 상자 그리기 · JPEG 품질 80)을 장마다(30 장/s) 만들던 것을 초당 `image_max_hz` 10 장까지 — 뷰어는 어차피 10 장만 풀어 그림(`max_hz`). 탐지 · 마스크는 그대로 장마다 | 한 장 1.30 ms(복사 · 그리기 · 색 바꿈 · JPEG) × 줄어든 20 장/s = 한 코어의 2.6 % · 39 KB × 20 = 0.8 MB/s. TensorRT 가 없는 PC 라 노드는 못 돌림(문법 검사 · 주기 함수 gtest 만) |
| 지도 초기화 `map_reset` | 1 s 마다 `/proc` 전체를 두 번 훑어(프로세스마다 stat 읽기) Cartographer 가 다시 떴나 보던 것을, 아는 PID 두 개만 확인하고 사라졌을 때만 전체를 | 대기 CPU 1.8 ~ 2.3 → 0.5 % (프로파일: 68 % 가 `/proc` 훑기). Cartographer 를 끄면 다시 뜬 것을 그대로 알아채고 `/map_reset/reset` 도 됨 |
| `smoke_slam_handover` | Cartographer 자세의 odom TF 를 기다리는 5 ms 타이머를 기다리는 자세가 있을 때만 | 대기 CPU 2.5 ~ 2.9 → 1.8 %, 넘긴 자세 수 같음(분당 621 · 665 → 667) |

위 둘은 real.launch 에서 로봇 드라이버 · 뷰어 · YOLO 를 뺀 나머지를 실물 1124 센서 입력 재생으로 띄워 60 s 잰 것(PC 한 코어 기준 %): Cartographer 13 · **Nav2 컨테이너 11 ~ 12** · `/app`(탐사 대기) 3.6 ~ 4.9 · handover 2.5 · smoke_mode 1.8 · map_reset 1.8 · 지도 그리기 1.3 · approach_aim 1.1 ~ 1.6, 합계 38.5 → 36.2.
Nav2 는 탐사 중 아무 일도 안 하는데 Cartographer 와 비슷하게 쓴다 — 프로파일의 4 분의 3 이 실행기 · DDS 수신(TF 리스너 여러 개 · 오도메트리 · 스캔 · 노드마다 bond 10 Hz)이고 costmap 계산은 3 % 뿐이라 주기 값으로는 못 줄인다 (탐사 중 Nav2 를 내려 두는 것은 구조 결정 — 보고 `limo_upper_keep/reports/optimize_fable_1125.md`).

YOLO(`object_detector`)는 이 PC 에 TensorRT 엔진이 없어 못 잼 — 로봇에서. 측정 스크립트 · 결과는 저장소 밖 `limo_upper_keep/cpu_runs`, 보고 `limo_upper_keep/reports/cpu_opt.md`.

## 모듈별 입출력

### `limo_fire_base` — `/limo/limo_fire_base` (`src/limo_driver.cpp`, 설정 `limo_fire_bringup/config/limo_base.yaml`)

토픽은 모두 **절대 이름**이라 네임스페이스 `limo` 가 붙지 않는다. 시각은 시리얼 프레임을 받은 때의 `now()`.

| 방향 | 토픽 | 타입 | QoS | 주기 | frame_id | 뜻 |
|---|---|---|---|---|---|---|
| 냄 | `/odom` | `nav_msgs/Odometry` | R / V / 50 | 50 Hz | `odom` → child `base_link` | 바퀴 오도메트리. TF 는 안 냄(`pub_odom_tf: false`) |
| 냄 | `/imu` | `sensor_msgs/Imu` | R / V / 10 | 100 Hz | `imu_link` | 자세 쿼터니언은 REP-103 대로 ([sensor_topics.md](sensor_topics.md#imu--바퀴-오도메트리--imu-odom-limo_status)) |
| 냄 | `/limo_status` | `limo_msgs/LimoStatus` | R / V / 50 | 2 Hz | — | stamp 가 1970 년(원본 버그) |
| 냄 | `/rc_state` | `sensor_msgs/Joy` | R / V / 10 | 40 Hz | `""` | 아래 표 |
| 냄 | `/motor_states` | `sensor_msgs/JointState` | R / V / 20 | 20 Hz | — | `motor1~4`: velocity rad/s, effort A, position = 엔코더 펄스 원값 |
| 냄 | `/wheel_odometry` | `sensor_msgs/JointState` | R / V / 20 | 50 Hz | — | `left_wheel`·`right_wheel` 누적 m |
| 받음 | `/cmd_vel` | `geometry_msgs/Twist` | R / V / 10 | 명령마다 | — | 리모컨 SWB 위(오토)일 때만 섀시가 따름 |

`/rc_state` (`publishRcState`, AgileX 규약 RcStateFrame 0x241):

| 칸 | 뜻 |
|---|---|
| `axes[0..3]` | 오른 가로 · 오른 세로 · 왼 세로 · 왼 가로, −1 ~ 1 |
| `axes[4]` | 다이얼, −1 ~ 1 |
| `buttons[0..3]` | 스위치 SWA · SWB · SWC · SWD, 2 비트씩: **2 = 위, 1 = 가운데, 3 = 아래** |
| `buttons[1]` | **SWB. 2(위) = 오토 — `/cmd_vel` 을 섀시가 받음.** `explorer` 는 `rc_button: 1`, `rc_auto_value: 2` 로 이것만 봄 |

### `ydlidar_ros2_driver_node` (외부 코드, `config/ydlidar.yaml`)

| 방향 | 토픽 | 타입 | QoS | 주기 | frame_id |
|---|---|---|---|---|---|
| 냄 | `/scan` | `sensor_msgs/LaserScan` | SensorData | 10 Hz | `laser_link` |
| 서비스 | `/stop_scan` `/start_scan` | `std_srvs/Empty` | | | |

### Orbbec `/camera/camera` (외부 코드, `config/orbbec_dabai_dc1.yaml`)

| 방향 | 토픽 | 타입 | QoS | 주기 | frame_id |
|---|---|---|---|---|---|
| 냄 | `/camera/color/image_raw` | `sensor_msgs/Image` rgb8 640×480 | R / V (`color_qos: default`) | 30 Hz | `camera_color_optical_frame` |
| 냄 | `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | R / V | 30 Hz | 같음 |
| 냄 | `/camera/depth/image_raw` | `sensor_msgs/Image` 16UC1 mm, 컬러에 정렬 640×480 (`depth_registration: true`) | R / V | 약 29 Hz | `camera_color_optical_frame` |
| 냄 | `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` (fx 489.39 = 컬러) | R / V | 30 Hz | 같음 |
| 냄 | TF `camera_link → camera_{color,depth}_frame → _optical_frame` | `publish_tf: true` | `/tf_static` (TL, 켤 때 한 번 — `tf_publish_rate: 0`, 2026-11-23 전에는 `/tf` 10 Hz) | | |

### EKF · Cartographer (외부 코드)

| 노드 | 받음 | 냄 |
|---|---|---|
| `/ekf_filter_node_odom` (`config/ekf.yaml`, 30 Hz) | `odom`(=`/odom`), `imu`(=`/imu`) | `/odometry/filtered` (`odom`→`base_link`), TF `odom→base_link` |
| `cartographer_node` (`limo_fire_navigation/config/cartographer_2d.lua`) | `/scan`, `/imu`, `odom` → remap `/odometry/filtered` | TF `map→odom` (`pose_publish_period_sec 0.02` = 50 Hz), `/submap_list`, `/trajectory_node_list` 등 |
| ↳ `sim`·`real.launch.xml slam:=true` (`cartographer_2d_pose_only.lua`, `mapping.launch.xml map_odom_tf:=false`) | 같음 | TF 안 냄 → `/tracked_pose` (`geometry_msgs/PoseStamped`, `map` 에서 본 `imu_link`, 50 Hz). `map→odom` 은 `smoke_mode` 가 낸다 ([지도 만들기 중 연기 모드](../src/limo_fire/limo_fire_navigation/README.md#지도-만들기-중-연기-모드)) |
| `/smoke_slam_handover` (`limo_fire_navigation`, `navigation.launch.xml localization:=false` 일 때만) | `/tracked_pose`, `/map`, `/smoke_mode/map`, `/explore/state` `/explore/goal_marker`, `/mission/patrol_active`, TF | `~/slam_pose` (20 Hz → `smoke_mode` 의 `amcl_pose` 자리), `~/map` (TL, 연기 켤 때 얼린 지도 → `smoke_mode` 의 `map` 자리), `~/state` (TL: `slam` `entering` `smoke` `leaving`) · `~/status` (TL, 한글 한 줄). 서비스 `/smoke_mode/set` (이때 `smoke_mode` 의 것은 `/smoke_mode/set_direct`), 부름: Cartographer `finish_trajectory` · `start_trajectory` · `trajectory_query` · `write_state` · `get_trajectory_states`, `/map_saver/save_map`, `/explore/enable`, 액션 `/navigate_to_pose` |
| `cartographer_occupancy_grid_node` (`-resolution 0.05 -publish_period_sec 1.0`) | `/submap_list` | `/map` (`nav_msgs/OccupancyGrid`, 1 Hz) — 합친 탐사에서는 RViz 만 읽음 |

### 인식 — `/perception/object_detector` (`limo_fire_perception/src/object_detector_node.cpp`, 설정 `config/yolo_fire.yaml`)

<!-- io:/perception/object_detector -->
| 방향 | 이름 | 타입 |
|---|---|---|
| 받음 | `/camera/color/image_raw` | `sensor_msgs/msg/Image` |
| 냄 | `/perception/detection_image` | `sensor_msgs/msg/Image` |
| 냄 | `/perception/detection_image/compressed` | `sensor_msgs/msg/CompressedImage` |
| 냄 | `/perception/detections` | `vision_msgs/msg/Detection2DArray` |
| 냄 | `/perception/mask` | `sensor_msgs/msg/Image` |
<!-- /io -->

(위 칸은 코드에서 손으로 옮긴 것 — 이 PC 엔 TensorRT 가 없어 노드를 못 띄움. 로봇에서 `io_table write` 로 덮어 확인, 아래 "I/O 표 맞추기")

타이머: `poll_period` 0.002 s (벽시계) — GPU 에 건 장이 있을 때만 돌고 `cudaEventQuery` 로 끝났나만 묻는다(기다리지 않음). 끝났으면 결과를 꺼내 쥔 다음 장을 먼저 GPU 에 건 뒤 발행.

| 방향 | 토픽 | 타입 | QoS | 주기 | frame_id·stamp |
|---|---|---|---|---|---|
| 받음 | `image_topic` = `/camera/color/image_raw` | `sensor_msgs/Image` (rgb8·bgr8·rgba8·bgra8) | SensorData, 프로세스 안 전달 끔(카메라는 다른 프로세스). 실행기 콜백이 빈 GPU 면 바로 걸고, 일하는 중이면 가장 최근 장만 쥠 | 카메라대로 | |
| 냄 | `/perception/detections` | `vision_msgs/Detection2DArray` | 10 | 처리한 장마다 (빈 배열도 냄) | 컬러 영상 header 그대로 |
| 냄 | `/perception/mask` | `sensor_msgs/Image` mono8, 컬러 영상과 같은 크기 | 10 | 물체가 있는 장만, `/perception/detections` 보다 **먼저** | 같음 |
| 냄 | `/perception/detection_image` | `sensor_msgs/Image` rgb8 (상자·이름·덧칠) | R / V / 1 | 구독자 있을 때만 · 초당 `image_max_hz`(10) 장까지 (탐지·마스크는 장마다), 없으면 5 s 뒤 GPU 버퍼 풂 | 같음 |
| 냄 | `/perception/detection_image/compressed` | `sensor_msgs/CompressedImage` JPEG (같은 영상, `image_jpeg_quality` 80) | R / V / 1 | 구독자 있을 때만 · 초당 `image_max_hz`(10) 장까지 — 운용 화면(limo_fire_viewer)용, 날 영상의 약 1/10 | 같음 |

`Detection2D` 한 개의 칸:

| 칸 | 값 |
|---|---|
| `bbox.center.position.x/y` | 상자 가운데, 컬러 영상 픽셀 |
| `bbox.size_x/size_y` | 상자 너비·높이, 픽셀 |
| `results[0].hypothesis.class_id` | **클래스 이름 글** (`class_names` 의 것, 예 `fire_extinguisher`) — 번호가 아님 |
| `results[0].hypothesis.score` | 신뢰도 0~1 (`conf_threshold` 0.40 넘는 것만) |
| `/perception/mask` 픽셀 값 | `detections` 안 차례 + 1, 0 = 배경 |

### 인식 — `/perception/object_map` (`limo_fire_perception/src/object_map_node.cpp`, 같은 설정 파일의 `/perception/object_map:` 칸)

<!-- io:/perception/object_map -->
| 방향 | 이름 | 타입 |
|---|---|---|
| 받음 | `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` |
| 받음 | `/camera/depth/image_raw` | `sensor_msgs/msg/Image` |
| 받음 | `/perception/detections` | `vision_msgs/msg/Detection2DArray` |
| 받음 | `/perception/mask` | `sensor_msgs/msg/Image` |
| 받음 | `/perception/save_objects_to` | `std_msgs/msg/String` |
| 받음 | `/tf` | `tf2_msgs/msg/TFMessage` |
| 받음 | `/tf_static` | `tf2_msgs/msg/TFMessage` |
| 냄 | `/perception/markers` | `visualization_msgs/msg/MarkerArray` |
| 냄 | `/perception/objects` | `vision_msgs/msg/Detection3DArray` |
| 냄 | `/perception/summary` | `rviz_2d_overlay_msgs/msg/OverlayText` |
| 서비스 | `/perception/clear_objects` | `std_srvs/srv/Trigger` |
| 서비스 | `/perception/load_objects` | `std_srvs/srv/Trigger` |
| 서비스 | `/perception/save_objects` | `std_srvs/srv/Trigger` |
<!-- /io -->

(위 칸도 코드에서 손으로 옮긴 것 — 로봇에서 `io_table write` 로 확인)

| 방향 | 토픽·서비스 | 타입 | QoS | 주기 | frame_id |
|---|---|---|---|---|---|
| 받음 | `detections_topic` = `/perception/detections` | `Detection2DArray` | 10 (message_filters), 프로세스 안 | | |
| 받음 | `depth_topic` = `/camera/depth/image_raw` | `Image` 16UC1·32FC1 | SensorData, `explorer` 와 구독 하나를 나눠 씀(`shared_image.hpp` — 역직렬화 한 번, 받기 메시지 32 개 돌려 씀) | | |
| | ↳ 탐지·깊이 짝 | ApproximateTime 줄 10, 시각 차 ≤ `max_sync_dt` 0.05 s | | | |
| 받음 | `mask_topic` = `/perception/mask` | `Image` mono8 | 10, 최근 10 장에서 같은 stamp 를 찾음 | | |
| 받음 | `camera_info_topic` = `/camera/depth/camera_info` | `CameraInfo` | SensorData | | |
| 받음 | `/tf` `/tf_static` | | 리스너 스레드 없음, 프로세스 안 전달 끔 | | |
| 받음 | `/perception/save_objects_to` | `std_msgs/String` (경로) | 10 | | |
| 냄 | `/perception/objects` | `vision_msgs/Detection3DArray` | R / TL / 1 | **10 Hz** (벽시계 타이머, 바뀌지 않아도) | `map` |
| 냄 | `/perception/markers` | `visualization_msgs/MarkerArray` | R / TL / 1 | 10 Hz (비면 안 냄) | `map` |
| 냄 | `/perception/summary` | `rviz_2d_overlay_msgs/OverlayText` | R / TL / 1 | 2 Hz | |
| 서비스 | `/perception/clear_objects` `/perception/save_objects` `/perception/load_objects` | `std_srvs/Trigger` | | | |
| 파일 | `objects_file` | 글 파일 (`# limo_fire object map v1 …`) | | `/perception/save_objects`·`/perception/save_objects_to` 로 쓰고 켤 때 읽음 | |

타이머: 작업 줄 처리 `process_period` 0.02 s(노드 시계, `tf_wait` 0.2 s 넘으면 그 장 버림, `max_pending` 10 넘으면 가장 오래된 장 버림), 표시 0.1 s(벽시계).

**`/perception/objects` — 지도에 올라간 물체 하나 = `Detection3D`** (`publish_objects`, `min_hits`(실물 5, 불은 `class_min_hits` 3) 번 보고 아직 안 빠진 것만)

| 칸 | 뜻 |
|---|---|
| `id` | `"<클래스>-<번호>"` (예 `fire_extinguisher-3`). 번호는 클래스마다 1 부터, 같은 물체는 같은 번호 유지 |
| `results[0].hypothesis.class_id` / `.score` | 클래스 이름 / 지금까지 가장 높은 점수 |
| `bbox.center.position` | 물체 위치 (map, m). 정지 물체는 평균, 움직이는 클래스(`dynamic_classes`)는 가장 최근 측정 |
| `bbox.size.x` | 물체 너비 m (모르면 0) |
| `bbox.size.y` | 앞면 넓이의 제곱근 m (모르면 0) |
| `bbox.size.z` | 안 씀 (0) |
| `results[0].pose.pose.position` | 밑점 — 마스크 3D 점 가운데 가장 낮은 10 % 의 평균 (map). 마스크로 못 잰 물체는 `bbox.center` 와 같음 |
| `results[0].pose.covariance[35]` | **마지막으로 본 뒤 지난 초** (공분산 칸을 빌려 씀, 발행 순간 기준). `explorer` 가 오래 안 본 물체(`obj_stale_s`)를 물체 고르기에서 뺄 때 씀 |
| `results[0].pose.covariance[34]` | 1 = 거리를 대략으로만 잼(멀리 있는 작은 불 — 방향은 맞고 앞뒤로 틀릴 수 있음). 조준은 안 쓰고 임무 BT 는 다가가 다시 잼. 0 = 제대로 잼 |
| `header.stamp` | 발행 시각 (`now()`) — 물체를 본 시각이 아님 |

### 탐사 — `/explore/explorer` 합친 탐사 노드 (`limo_fire_explore/src/explorer_node.cpp`, 설정 `config/explorer.yaml` + 시뮬 설정 `env_yaml` = `train/explore/sim/config/env.yaml`)

<!-- io:/explore/explorer -->
| 방향 | 이름 | 타입 |
|---|---|---|
| 받음 | `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` |
| 받음 | `/camera/depth/image_raw` | `sensor_msgs/msg/Image` |
| 받음 | `/explore/goal` | `std_msgs/msg/String` |
| 받음 | `/imu` | `sensor_msgs/msg/Imu` |
| 받음 | `/odom` | `nav_msgs/msg/Odometry` |
| 받음 | `/perception/objects` | `vision_msgs/msg/Detection3DArray` |
| 받음 | `/rc_state` | `sensor_msgs/msg/Joy` |
| 받음 | `/scan` | `sensor_msgs/msg/LaserScan` |
| 받음 | `/tf` | `tf2_msgs/msg/TFMessage` |
| 받음 | `/tf_static` | `tf2_msgs/msg/TFMessage` |
| 냄 | `/explore/candidates` | `visualization_msgs/msg/MarkerArray` |
| 냄 | `/explore/candidates_text` | `rviz_2d_overlay_msgs/msg/OverlayText` |
| 냄 | `/explore/cmd_debug` | `geometry_msgs/msg/TwistStamped` |
| 냄 | `/explore/done` | `std_msgs/msg/Bool` |
| 냄 | `/explore/goal_marker` | `visualization_msgs/msg/MarkerArray` |
| 냄 | `/explore/goal_status` | `std_msgs/msg/String` |
| 냄 | `/explore/state` | `std_msgs/msg/String` |
| 냄 | `/explore/status` | `std_msgs/msg/String` |
| 서비스 | `/explore/enable` | `std_srvs/srv/SetBool` |
<!-- /io -->

(위 생성 칸은 `debug:=true` 로 띄운 것. 기본 `debug: false` 면 `candidates` · `candidates_text` · `goal_marker` 가 없고 `cmd_debug` 는 dry run 에만 — `real.launch.xml` · `sim.launch.xml` 은 debug 를 켬)

아래 표는 QoS·주기·뜻까지 적은 손 표 (위 생성 칸이 이름·타입의 기준).

컨테이너 `/app` 의 한 스레드 실행기(탐사만 — 인식은 `/perception_container`). `/scan` 한 장이 걸음 하나(0.1 s)다: 장과 그때의 오도메트리·IMU·깊이를 줄에 두고, **장 시각의** TF `map→base_link` 가 오면(5 ms 마다 다시 봄, `tf_timeout` 0.2 s 넘으면 건너뜀) 처리한다.

| 방향 | 토픽·서비스 | 타입 | QoS | 주기 | frame_id·뜻 |
|---|---|---|---|---|---|
| 받음 | `scan_topic` = `/scan` | `LaserScan` | SensorData | 10 Hz | 걸음 시계 |
| 받음 | `odom_topic` = `/odom` | `Odometry` | 20 | 50 Hz | 바퀴 속도 (EKF 결과 아님) |
| 받음 | `imu_topic` = `/imu` | `Imu` | 50 | 100 Hz | 자이로·가속도·roll/pitch |
| 받음 | `depth_topic` · `depth_info_topic` | `Image` 16UC1 · `CameraInfo` | SensorData (깊이 영상은 `object_map` 과 구독 하나를 나눠 씀 — `shared_image.hpp`) | 30 Hz | `depth_timeout` 0.5 s 넘은 깊이는 안 씀 (구멍 0) |
| 받음 | `rc_topic` = `/rc_state` | `Joy` | SensorData 깊이 5 (R 발행자와도 맞음) | 40 Hz | `buttons[1] == 2` 가 아니거나 0.5 s 안 오면 멈추고 꺼짐. 발행자가 있는데 2 s 못 받으면 구독을 새로 만듦 |
| 받음 | `/perception/objects` | `Detection3DArray` | R / TL / 1 | 10 Hz | 지시가 있을 때 물체 고르기 |
| 받음 | `/explore/goal` | `std_msgs/String` | 10 | | 사용자 지시 글 (빈 글 = 지시 지움 → 보통 탐사). 규칙(`object_pick.h`)으로 글의 물체 이름(`fire-1` 꼴) 또는 클래스 낱말(`goal_class_words` + `class_files` 의 `class_names`)을 풀어 가장 가까운 그 물체 앞 설 자리로. 지도에 아직 없으면 탐사를 이어 가며 찾음 |
| 받음 | `/tf` `/tf_static` | | 리스너 스레드 없음 | | `map_frame`(map) → `base_frame`(base_link) |
| 서비스 | `/explore/enable` | `std_srvs/SetBool` | | | true: 리모컨 오토일 때만 켬 (아니면 `success: false` + 까닭). false: 멈춤 |
| 냄 | `cmd_vel_topic` = `/cmd_vel` | `Twist` | 10 | 10 Hz (장마다) | **`dry_run: false` 일 때만 발행자를 만듦**. 켜짐·입력 정상일 때만 냄, 멈출 때 0 한 번 |
| 냄 | `/explore/cmd_debug` | `TwistStamped` | 10 | 10 Hz | `base_link`, stamp = 장 시각. dry run 이거나 `debug` 일 때만 |
| 냄 | `/explore/status` | `String` | 10 | 1 Hz (10 장마다) | 아래 |
| 냄 | `/explore/state` | `String` | R / TL / 1 | 바뀔 때 | `idle` · `running` · `paused` · `done` |
| 냄 | `/explore/done` | `std_msgs/Bool` | R / TL / 1 | 시작·끝 | true = 판 끝남 |
| 냄 | `/explore/goal_status` | `String` | R / TL / 1 | 일이 생길 때 | 아래 |
| 냄 | `/explore/goal_marker` | `MarkerArray` | 10 | 목표가 바뀔 때 | `map` (`debug` 만) |
| 냄 | `/explore/candidates` | `MarkerArray` | 10 | 1 s (결정 차례) | `map`, 후보 구·글·덩어리 (`debug` 만) |
| 냄 | `/explore/candidates_text` | `OverlayText` | R / TL / 1 | 결정 차례 | 후보 표 글 + 지시와 마지막 진행 (`debug` 만) |
| 파일 | `record` | `low_node_rec.h` 꼴 | | 비우면 안 씀 | 입력·명령 녹화 (`low_explore_replay` 로 다시 돌림) |

타이머: 입력 감시 50 ms(벽시계), TF 기다림 장 처리 5 ms(벽시계).

**`/explore/state` 값과 바뀌는 때**

| 값 | 때 |
|---|---|
| `idle` | 처음 뜸(늘 꺼진 채), `/explore/enable false` |
| `running` | `/explore/enable true` 성공 |
| `paused` | 리모컨이 오토 아님·`/rc_state` 끊김, 물체에 도착(`goto_resume: false`), 지시를 못 끝냄 — 모두 꺼짐으로 바뀌어 `/explore/enable true` 를 다시 불러야 함. 닿음(충돌 신호)으로는 2026-11-25 부터 안 멈춤 (`con_mask: 0` — 바퀴가 막히면 그 목표를 버리고 다른 데로) |
| `done` | 판 끝: 대충 다 앎 · 지도 닫힘 + 진척 없음 10 s · 진척 없음 · 시간 한도. 다시 켜면 새 판 |

입력 끊김(라이다·TF·오도메트리 0.3 s)은 `/explore/state` 를 바꾸지 않고 명령만 0 으로 하며, 돌아오면 이어 간다.

**`/explore/status` 한 줄 (1 Hz)** — `·` 로 나뉜 칸:

`<state> (<까닭>) · 리모컨 오토|오토 아님 · 걸음 N · 목표 칸 K[ (목표 없음)] · 명령 v ω · 결정 a 통과 b 막힘 c · 평균 ms: 걸음 · 관측 · 위층 (최대) · 리모컨 …(마지막 받은 뒤 ms, 받음 수, 발행자 수, 다시 구독 수, buttons[1]=값)`

- `목표 칸` 은 로봇 지도 칸 번호(−1 = 없음).
- 끝에 `닿음 신호 n (안 멈춤)` 이 붙으면 지난 1 s 에 닿음 신호가 있었다 (비트 합: 라이다 1 · 깊이 2 · 멈춤 4 · 지도 8 · 바퀴·자이로 32 · 가속 64 — 알리기만 함).

**`/explore/goal_status` 글 (한글 한 줄, 앞말로 갈래를 안다)**

| 앞말 | 때 |
|---|---|
| `가는 중: <id> (<이름 · 클래스 c>) 앞 (x, y)` | `/explore/goal` 받음 — 규칙(`object_pick.h`)으로 고른 물체의 설 자리로 주행 목표를 냄 |
| `도착: <id> 앞` | 설 자리 닿고 물체 쪽으로 돎 |
| `멈춤: <id> 로 가기 취소` | 주행 목표가 취소됨 |
| `못 감: <까닭> — <글 또는 id>` | 물체 이름·종류를 못 알아봄 · 물체 지도에 아직 없음 · 지도·로봇 자리 없음 · 설 자리 없음 · dry run · 리모컨이 오토(SWB 위)가 아님 · 주행 목표 거절(까닭) · 가다가 끝남(닿음·리모컨·막힘 …) |
| `지시 지움` | 빈 글 — 하던 가기 취소 |

새 지시가 들어오면 앞 지시의 끝(새 주행 목표로 밀려남·취소)은 로그에만 남기고 이 토픽에는 안 낸다 — 마지막 글이 늘 가장 최근 지시의 것.
받자마자 한 줄을 내므로, 운용 화면(limo_fire_viewer)은 "가기" 뒤 `reply_timeout_s` 안에 이 글이 안 오면 "탐사 노드 응답 없음"을 보인다.

### 저장 지도 "○○ 로 가" — `/explore/object_goto` (`limo_fire_navigation/src/object_goto_node.cpp`, 설정 `config/object_goto.yaml` + `limo_fire_explore/config/explorer.yaml` 의 `/explore/**` (`class_files` · `goal_class_words`), `navigation.launch.xml` 이 띄움)

저장 지도 위 Nav2 주행 때만. 탐사 중(`app.launch.xml`)에는 explorer 가 `/explore/goal` 을 직접 받는다 — 둘을 같이 띄우지 않는다.

<!-- io:/explore/object_goto -->
| 방향 | 이름 | 타입 |
|---|---|---|
| 받음 | `/explore/goal` | `std_msgs/msg/String` |
| 받음 | `/map` | `nav_msgs/msg/OccupancyGrid` |
| 받음 | `/perception/objects` | `vision_msgs/msg/Detection3DArray` |
| 냄 | `/explore/goal_status` | `std_msgs/msg/String` |
| 액션 부름 | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` |
<!-- /io -->

| 방향 | 토픽 | 타입 | QoS | 뜻 |
|---|---|---|---|---|
| 받음 | `/explore/goal` | `String` | 10 | 지시 글 — explorer 와 같은 `object_pick.h` 규칙으로 물체 이름·클래스 낱말을 풂. 빈 글 = 지움 |
| 받음 | `/perception/objects` | `Detection3DArray` | R / TL / 1 | 지도에 없으면 물체 수가 바뀔 때 다시 찾음 |
| 받음 | `/map` | `OccupancyGrid` | R / TL / 1 | 설 자리 BFS |
| 냄 | `/explore/goal_status` | `String` | R / TL / 1 | `대기 — …` · `'<글>' → <id> … Nav2 주행` · `'<글>' → 클래스 <c> — 지도에 없음 …` · `'<글>' — 클래스 없음 …` · `도착: <id>` · `지시 지움` |
| 액션 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | | 설 자리 (물체를 바라봄) |

### 통합 뷰어 탐사 칸 (`limo_fire_viewer`)

탐사 `/explore/explorer` 하나만 본다 (고르기 없음): `/explore/state`(R / TL / 1), `/explore/done`(R / TL / 1), `/explore/status`(10) 구독, `/explore/enable` 부름. `/explore/state == "running"` 이면 켜짐으로 그린다.
지도에 그리는 탐사 토픽: `/map` `/scan` `/explore/candidates` `/explore/goal_marker` `/explore/plan_map` `/explore/plan_path` `/perception/objects` `/perception/detection_image` `/robot_description` (`/explore/candidates` · `goal_marker` 는 `debug` 일 때만 — `real` · `sim.launch.xml` 은 켬). 표시 목록은 `limo_fire_viewer/config/viewer.yaml`.

## I/O 표 맞추기 (`tools/io_table`)

모듈 절의 생성 칸(HTML 주석 `io:<노드>` 와 `/io` 사이)은 **코드에서 만든다** — 손으로 고치지 않는다. 노드를 띄운 채 `ros2 node info` 를 읽어 견준다
(ROS 2 가 모든 노드에 붙이는 `/parameter_events` · `/rosout` · 파라미터 서비스는 뺌). 토픽을 바꾸면 노드를 띄우고 `write` 로 칸을 새로 쓴다.

```bash
cargo build --release --manifest-path tools/io_table/Cargo.toml        # 한 번
source env.sh
ros2 launch limo_fire_explore app.launch.xml debug:=true &   # 탐사 /app — 센서 없이도 입출력은 다 만들어짐 (dry run 기본)
ros2 launch limo_fire_perception perception.launch.xml &       # 인식 /perception_container. object_detector 는 로봇(TensorRT)에서만
ros2 run limo_fire_navigation object_goto --ros-args -r __ns:=/explore --params-file install/limo_fire_explore/share/limo_fire_explore/config/explorer.yaml &
tools/io_table/target/release/io_table check     # 다르면 끝 코드 1 과 + / − 줄. 안 떠 있는 노드는 건너뜀 (--all 이면 실패)
tools/io_table/target/release/io_table write     # 떠 있는 노드 칸을 지금 입출력으로 새로 씀
```

그 밖에:

```bash
ros2 topic info -v /perception/objects         # 발행·구독 노드와 QoS
ros2 node info /explore/explorer
ps -T -p $(pgrep -f "__node:=app")            # /app 의 스레드 (실행기 1 + DDS 안 스레드)
```
