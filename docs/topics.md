# 토픽 · 서비스 · 액션 한눈에 (실물 `real.launch.xml` 기본값)

2026-11-26 로봇에서 `real.launch.xml`(기본 인자)을 띄우고 `rclpy` 로 토픽마다 발행·구독 노드를 뽑아 정리했다.
정리 전 **158 개** → 안 쓰는 토픽 10 개를 끄고 **148 개**(아래 "끈 것"). 그중 우리 알고리즘이 쓰는 핵심은 아래 표의 것들이고,
나머지는 ROS 2 · Nav2 · Cartographer · 카메라 드라이버가 스스로 만드는 내부 토픽이다(맨 아래 "내부 토픽").

이름 규칙: 루트(`/`)에는 ROS 표준 이름만(`/scan` `/odom` `/imu` `/cmd_vel` `/tf` `/map` `/initialpose` …),
우리 노드의 것은 `/기능/항목`(소문자 snake_case) — 예: `/explore/state`, `/smoke_mode/pose`, `/launcher/status`.

다시 뽑기 (로봇에서 launch 를 띄운 뒤):

```bash
ros2 topic list | wc -l
ros2 topic info -v /explore/state     # 발행자 · 구독자
```

## 데이터 흐름 (한 장)

```
라이다 /scan_raw → scan_self_filter → /scan ─┬→ Cartographer → /map, /tracked_pose → smoke_slam_handover → smoke_mode → TF map→odom
                                              ├→ 탐사 explorer, 연기 모드
섀시 limo_fire_base → /odom /imu /rc_state /limo_status ─→ EKF → /odometry/filtered, TF odom→base_link
카메라 → /camera/color/image_raw → YOLO(object_detector) → /perception/detections + /perception/mask
       → /camera/depth/image_raw ─────────────→ object_map → /perception/objects (지도 위 물체) · /perception/detection_depth (불 거리)
ESP32 다리 → /ultrasonic/front_left·right · /thermal/image · /radar/targets · 발사대 /launcher/*

통합 뷰어 ─(단추)→ /explore/enable · /click_patrol/start · /smoke_mode/set · /launcher/approach_aim/start · /recorder/record
명령 /cmd_vel ← 탐사 explorer | Nav2(velocity_smoother) | 조준 approach_aim | Nav2 behavior_server → limo_fire_base (섀시)
```

## 1. 공통 — 센서 · 위치 · 지도

| 토픽 | 형 | 내는 노드 | 받는 노드 | 뜻 |
|---|---|---|---|---|
| `/scan_raw` | sensor_msgs/LaserScan | ydlidar_ros2_driver_node | scan_self_filter | 라이다 원본 |
| `/scan` | sensor_msgs/LaserScan | scan_self_filter | Cartographer · explorer · smoke_mode · 뷰어 | 차체 가림을 뺀 라이다 |
| `/odom` | nav_msgs/Odometry | limo_fire_base | EKF · explorer | 바퀴 주행 거리계 |
| `/imu` | sensor_msgs/Imu | limo_fire_base | EKF · Cartographer · explorer | 섀시 IMU |
| `/odometry/filtered` | nav_msgs/Odometry | ekf_filter_node_odom | Nav2 · Cartographer · approach_aim | 바퀴 + IMU 융합 |
| `/tf` · `/tf_static` | tf2_msgs/TFMessage | smoke_mode(map→odom; 단독 mapping.launch 면 Cartographer) · EKF(odom→base_link) · robot_state_publisher · 카메라 | 거의 전부 | 좌표 변환 |
| `/map` | nav_msgs/OccupancyGrid | Cartographer(occupancy_grid_node) | Nav2 global costmap · explorer · map_reset · 뷰어 | 점유 격자 지도 (slam:=false 면 map_server) |
| `/cmd_vel` | geometry_msgs/Twist | explorer · velocity_smoother · approach_aim · behavior_server | limo_fire_base | 속도 명령 (한 번에 한 쪽만 냄) |
| `/rc_state` | sensor_msgs/Joy | limo_fire_base | explorer · 뷰어 | 리모컨 스위치 (SWB 오토 확인) |
| `/limo_status` | limo_msgs/LimoStatus | limo_fire_base | approach_aim | 배터리 · 주행 모드 · 제어 모드 |
| `/ultrasonic/front_left` · `front_right` | sensor_msgs/Range | esp32_bridge | explorer · smoke_mode · 뷰어 | 앞 초음파 두 개 |
| `/robot_description` · `/joint_states` | std_msgs/String · JointState | robot_state_publisher · joint_state_publisher | 뷰어 · robot_state_publisher | 로봇 모델 |

## 2. 인식 — YOLO 분할 + 깊이

| 토픽 | 형 | 내는 노드 | 받는 노드 | 뜻 |
|---|---|---|---|---|
| `/camera/color/image_raw` | sensor_msgs/Image | camera | object_detector | 컬러 640×480 |
| `/camera/depth/image_raw` · `camera_info` | Image · CameraInfo | camera | object_map · explorer | 컬러에 정렬된 깊이 |
| `/perception/detections` | vision_msgs/Detection2DArray | object_detector (YOLO26s-seg TensorRT) | object_map · 뷰어 | 상자 · 클래스 · 점수 (7 종) |
| `/perception/mask` | sensor_msgs/Image (mono8) | object_detector | object_map · 뷰어 | 물체 번호 분할 영상 |
| `/perception/detection_image/compressed` | CompressedImage | object_detector | 뷰어 | 결과 영상 (받는 쪽 있을 때만) |
| `/perception/objects` | vision_msgs/Detection3DArray | object_map | explorer · fire_observation_bridge · 뷰어 | 지도 위 물체 목록 (map 좌표) |
| `/perception/detection_depth` | vision_msgs/Detection2DArray | object_map | 뷰어 · 녹화 | 불까지 거리 — 분할 마스크 안 깊이 가운데 값 |

서비스: `/perception/save_objects` · `load_objects` · `clear_objects` (std_srvs/Trigger).

## 3. 프론티어 탐사 (limo_fire_explore explorer)

| 토픽 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/explore/goal` | std_msgs/String | 뷰어 → explorer | 물체로 가기 목표 (예: `fire-1`) |
| `/explore/state` · `/explore/status` | std_msgs/String | explorer → 뷰어 · smoke_slam_handover | 단계 이름 · 사람이 읽는 상태 글 |
| `/explore/done` | std_msgs/Bool | explorer → 뷰어 | 탐사 끝 |
| `/explore/candidates` | MarkerArray | explorer → 뷰어 | 프론티어 후보 자리 |
| `/explore/plan_map` | OccupancyGrid | explorer → 뷰어 | 계획에 쓰는 지도 (라이다 + 깊이 장애물) |
| `/explore/plan_path` · `/explore/lp_traj` | nav_msgs/Path | explorer → 뷰어 | A* 경로 · 지역 계획 궤적 |
| `/explore/footprint` · `goal_marker` · `goal_status` · `people` | Polygon · MarkerArray · String · MarkerArray | explorer → 뷰어 | 차체 외곽 · 목표 · 목표 상태 · 사람 |
| `/explore/cmd_debug` · `/explore/candidates_text` · `/motor_states` | TwistStamped · OverlayText · JointState | → 녹화 | **녹화 분석용** (시뮬을 실물 녹화에 맞출 때 씀 — 실시간 구독자 없음) |

서비스: `/explore/enable` (SetBool, 뷰어 프론티어 탐사 단추) · `/explore/reset` (Trigger).

## 4. 순찰 (click_patrol + Nav2)

| 이름 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/clicked_point` | geometry_msgs/PointStamped | 뷰어 → click_patrol | 지도에서 찍은 순찰점 |
| `/patrol/route` · `/click_patrol/markers` | nav_msgs/Path · MarkerArray | click_patrol → 뷰어 | 순찰 경로 · 점 |
| `/navigate_to_pose` | nav2_msgs/action/NavigateToPose (액션) | click_patrol · approach_aim → bt_navigator | 한 점까지 가기 |
| `/plan` | nav_msgs/Path | planner_server → 뷰어 | Nav2 전역 경로 |
| `/goal_pose` | PoseStamped | 뷰어 → bt_navigator | 지도 클릭 목표 |

서비스: `/click_patrol/start` · `stop` · `clear` · `undo` (Trigger), `/click_patrol/waypoint_mode` (SetBool).
임무 BT: `/mission/enabled` (Bool, 켜져 있는지), `/mission/patrol_active` (Bool), `/mission/overlay`(켜져 있을 때만), 서비스 `/mission/set_enabled`(켜기·끄기) · `/mission/set_patrol`.
`real.launch.xml bt:=false` 는 꺼진 채로 띄운다 — 운용 화면 불 대응 단추로 켠다.

## 5. 연기 모드 (limo_fire_navigation smoke_mode — 팀원 담당)

| 토픽 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/smoke_mode/status` | limo_fire_msgs/SmokeStatus | smoke_mode → 뷰어 · map_reset · smoke_slam_handover · smoke_search | 켜짐 · 정확도 · 단계 · 제자리 한 바퀴로 위치 찾는 중(`localizing`) |
| `/smoke_mode/pose` | PoseWithCovarianceStamped | smoke_mode → 뷰어 | 연기 속 추정 자세 |
| `/smoke_mode/map` | OccupancyGrid | smoke_mode → 뷰어 · smoke_slam_handover · smoke_search | 저장 지도 + 초음파로 찾은 장애물 |
| `/scan_obstacles` | LaserScan | smoke_mode → Nav2 costmap 두 개 | 연기 속 장애물로 쓸 거리 (초음파 보강) |
| `/speed_limit` | nav2_msgs/SpeedLimit | smoke_mode → controller_server | 연기 속 감속 |
| `/initialpose` | PoseWithCovarianceStamped | 뷰어 · smoke_mode · smoke_search → smoke_mode | 시작 자세 |
| `/smoke_search/state` · `status` | std_msgs/String | smoke_search → 임무 BT · smoke_slam_handover(state) | 사람 수색 단계(idle·armed·spin·search·done·failed) · 사람이 읽는 글 |
| `/smoke_search/markers` | MarkerArray | smoke_search → 뷰어 | 본 바닥 · 경유지와 길 · 지금 목표 · 찾은 사람·불 |
| `/smoke_search/people` | PoseArray | smoke_search → 임무 BT | 이번 수색에서 찾은 사람 자리 (map) |
| `/smoke_search/people_sensor` | std_msgs/String | smoke_search → 뷰어 | 사람을 찾는 센서: radar · thermal(레이더가 안 들어와 대신) · thermal_only(설정으로 레이더 끔) · none(둘 다 안 들어옴) |
| `/smoke_slam_handover/map` · `slam_pose` | OccupancyGrid · PoseWithCovarianceStamped | smoke_slam_handover → smoke_mode | SLAM 지도·자세를 연기 모드로 넘김 |
| `/tracked_pose` | PoseStamped | Cartographer → smoke_slam_handover | SLAM 자세 |

서비스: `/smoke_mode/set` · `set_direct` (SetBool), `/smoke_search/set` (SetBool: 수색 예약·멈춤), `/smoke_mode/save_map` · `clear_map` (Trigger).
받는 쪽 없는 것(팀원에게 정리 요청): `/smoke_mode/entry_check` · `wall_fix`, `/scan_localization`, `/smoke_slam_handover/state` · `status`.

## 6. 발사 모드 (limo_fire_hardware approach_aim · esp32_bridge)

```
/perception/objects → fire_observation_bridge → /fire/observations → approach_aim
approach_aim: /global_costmap/costmap 로 설 자리 검사 → /compute_path_to_pose · /navigate_to_pose → /cmd_vel(거리 맞춤 · 제자리 회전) → /launcher/launch 액션 → esp32_bridge → ESP32 레버 서보
```

| 이름 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/fire/observations` | limo_fire_msgs/FireObservation | fire_observation_bridge → approach_aim | 0.5 s 안에 다시 본 불 (map 좌표) |
| `/launcher/approach_aim/state` · `status` | std_msgs/String | approach_aim → 뷰어 | 조준 단계 · 상태 글 |
| `/launcher/approach_aim/metrics` | limo_fire_msgs/AimMetrics | approach_aim → 뷰어 · 녹화 | 거리 · 좌우 오차 등 |
| `/launcher/approach_aim/candidates` | MarkerArray | approach_aim → 뷰어 | 설 자리 후보 7 곳 · 막힌 까닭 |
| `/global_costmap/costmap` | OccupancyGrid | Nav2 → approach_aim | 설 자리 · 공 길 검사 |
| `/launcher/launch` | limo_fire_msgs/action/Launch (액션) | approach_aim → esp32_bridge | 장전 + 발사 한 번 |
| `/launcher/state` · `status` | std_msgs/String | esp32_bridge → approach_aim · 뷰어 | 레버 상태 |

서비스: `/launcher/approach_aim/start` · `cancel` (Trigger), `/launcher/enable` (SetBool).

## 7. 그 밖 — 열화상 · 레이더 · 지도 초기화 · 녹화

| 이름 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/thermal/image` · `/thermal/max` | Image(32FC1, °C) · Temperature | esp32_bridge → 뷰어 | 열화상 · 최고 온도 |
| `/radar/targets` | PoseArray | esp32_bridge → 뷰어 · smoke_search | 레이더 표적 자리 |
| `/map_reset/epoch` · `status` | UInt32 · String | map_reset → 뷰어 | 지도 초기화 횟수 · 상태 (서비스 `/map_reset/reset`) |
| `/recorder/status` | limo_fire_msgs/RecorderStatus | recorder → 뷰어 | 녹화 중 · 폴더 · 남은 디스크 (서비스 `/recorder/record`) |

## 끈 것 (2026-11-26, 158 → 148)

| 토픽 | 까닭 | 다시 켜기 |
|---|---|---|
| `/camera/color/image_raw/compressedDepth` · `theora`, `/camera/depth/image_raw/compressed` · `compressedDepth` · `theora` | 아무도 안 받는 영상 압축 판 (드라이버 기본이 4 가지 다 냄) | `orbbec_dabai_dc1.yaml` `*.enable_pub_plugins` |
| `/map_updates` · `/smoke_mode/map_updates` · `/explore/plan_map_updates` · `/local_plan` | 뷰어가 구독만 하고 내는 노드가 없음 (지도는 통째로 옴, RPP 는 local_plan 을 안 냄) | `viewer.yaml` |

## 내부 토픽 (지울 수 없거나 Nav2 · 드라이버 몫, 약 90 개)

| 묶음 | 개수(대략) | 예 | 뜻 |
|---|---|---|---|
| ROS 2 기반 | 17 | `/rosout` `/parameter_events` `/bond` `*/transition_event` `/diagnostics` | 로그 · 파라미터 · 생명주기 노드 상태 |
| 액션 내부 | 26 | `/navigate_to_pose/_action/feedback` · `status` | 액션 하나마다 둘 (목표 · 결과는 서비스) |
| Nav2 | 27 | `/global_costmap/*` `/local_costmap/*` `/cmd_vel_nav` `/plan_smoothed` `/received_global_plan` | 비용 지도 · 경로 · 속도 다듬기 |
| Cartographer | 6 | `/submap_list` `/constraint_list` `/trajectory_node_list` | SLAM 내부 · 시각화 |
| 카메라 드라이버 | 7 | `/camera/color/camera_info` `/camera/depth_to_color` | 보정값 · 외부 변환 |

더 줄일 거리(발표 뒤): 안 쓰는 Nav2 서버(waypoint_follower · smoother_server · navigate_through_poses)를 끄면 약 10 개 더 준다 — 주행 설정 담당과 같이.
