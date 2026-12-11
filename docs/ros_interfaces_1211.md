# (토픽정리)ROS 인터페이스 전수 조사: 실물 LIMO (2026-12-11 17:42)

로봇(젯슨)에서 **지금 돌고 있는** 노드·토픽·서비스·액션을 모두 뽑았다. 그리고 저장소 코드 전체(`src/limo_fire` 13 패키지 + `src/external`)와 맞대어 **코드에는 있는데 지금 안 도는 것**까지 정리했다.
11-26 에 `real.launch.xml` 기본값으로 정리한 판은 [topics.md](topics.md), 프로세스·스레드 구조는 [runtime_io.md](runtime_io.md)에 있다.

## 0. 몇 줄로

- **도는 것**: launch 하나(`ros2 launch limo_fire_bringup real.launch.xml smoke_debug:=true`, 15:28 시작, 도메인 57)가 **지도 만들기(SLAM) 모드**로 떠 있다. 노드는 53 개다(실제 노드 34 + 같은 이름 겹침 2 + tf 리스너 내부 11 + 컨테이너 4 + launch·ros2 데몬 2, 3·4 장). 토픽 144 개(액션 안쪽 26 포함), 액션 서버 13 개, 사람이 부르는 서비스 47 개.
- **15:28 판 기본값으로 떠 있다**: `bt`·`aim_motion`·`aim_auto_fire`·`aim_drive_verified`·`nav_depth` 를 기본 true 로 바꾼 커밋(1fd7e699, 15:31)보다 먼저 켜졌다. 그래서 **임무 BT(`/mission`)와 깊이 층(`depth_obstacles`)이 없고**, 조준은 미리보기만 한다(`motion_enabled: false`·`auto_fire_enabled: false`). 새 기본값으로 쓰려면 다시 켜야 한다.
- **지금 아무것도 움직이지 않는다**: 실행 중인 액션 목표 0, `/cmd_vel` 은 12 초 동안 0 장이다. 연기 모드 꺼짐, 탐사 `idle`(마지막: "도착: fire_extinguisher-1 앞"), 조준 `idle`, 발사대 레버 `off`, 녹화 안 함, 리모컨 SWB 아래(수동).
- **통합 뷰어가 꺼져 있다**: 17:11 에 정상 종료됐다(창을 닫은 것으로 보임). 뷰어만 부르는 서비스·토픽은 지금 아무도 안 쓴다.
- **눈여겨볼 것** (8 장 자세히)
  1. **레이더 `/radar/targets` 가 0 장이다.** 토픽은 있지만 데이터가 없다. 다시 달기 전으로 보인다.
  2. **녹화를 누르면 바로 멈춘다**: 젯슨 남은 디스크 1.81 GB 로, 녹화 노드의 최소값 3 GB 보다 적다.
  3. **Cartographer `/constraint_list` 가 한 장 약 99 MB 다.** 지도 만들기를 2 시간 넘게 이어서 커졌다. 받는 쪽이 없을 때는 만들지 않지만, 뷰어나 RViz 가 이 토픽을 구독하면 젯슨이 2 초마다 100 MB 를 직렬화한다.
  4. `/cmd_vel` 을 내는 노드가 5 개다(Nav2 · 복구 동작 · 탐사 · 조준 · 연기 모드 제자리 돌기). 한 번에 하나만 내는 것은 뷰어와 BT 가 지킨다. 지금 둘 다 안 떠 있으니 사람이 서비스로 직접 켤 때 조심해야 한다.
  5. `/scan_self_filter` 이름의 노드가 3 개 보이고 `get_state` 에 답하지 않는다(laser_filters 프로세스 하나).
  6. 코드에는 있는데 **받거나 내는 쪽이 없는 이름**: `/pump/set`, `/speaker/evacuation`(BT, 잠정), `/mission/call119`·`/mission/events`(받는 노드 없음), `/launcher/reloaded`(사람이 손으로 냄). 9.6 에 정리했다.
- QoS 불일치는 없다(모든 발행·구독 쌍 확인).

## 1. 조사 방법

| 항목 | 내용 |
|---|---|
| 시각 | 2026-12-11 17:42 (그래프·12 초 주기 측정), 17:45 (액션 상태·물체 지도) |
| 대상 | 젯슨(Tailscale ssh), `ROS_DOMAIN_ID=57`, Fast DDS (`~/limo_fire_ws/env.sh`). 도메인 0 에는 ros2 데몬뿐 |
| 그래프 | `rclpy` 로 노드마다 `get_publisher/subscriber/service/client_names_and_types_by_node`, 액션은 `get_action_server/client_names_and_types_by_node`, 토픽마다 `get_publishers/subscriptions_info_by_topic`(QoS 포함) |
| 주기 | 발행자가 있는 토픽 전부를 raw 로 12 초 구독하고 받은 수와 크기를 셌다. 발행자가 모두 RELIABLE 이면 RELIABLE, 아니면 BEST_EFFORT 로, 모두 TRANSIENT_LOCAL 이면 그것으로 받음 |
| 상태 | latched 상태 토픽의 마지막 값, 액션 `_action/status`, lifecycle `get_state` |
| 코드 | 저장소 `origin/main` 71eac20d 의 `create_publisher/subscription/service/client`, `rclcpp_action::create_server/client`, r2r(뷰어) 선언 404 곳 + launch·yaml·BT XML 의 이름. 젯슨이 돌리는 판은 `~/limo_fire_ws` 1fd7e699 + `limo_fire_navigation` 만 `~/test_1211_ws`(12-11 14:42 빌드)다. 71eac20d 의 차이는 임무 BT 하나(지금 안 뜸) |
| 측정이 바꾼 것 | 구독자가 있을 때만 만드는 토픽(`/constraint_list`·`/trajectory_node_list`·`/perception/detection_image`·`…/compressed`)은 측정하는 12 초 동안만 나왔다. 그동안 젯슨 부하가 늘었다 |

## 2. 지금 상태 (latched 마지막 값)

| 무엇 | 값 | 출처 토픽 |
|---|---|---|
| launch | PID 97014, 15:28:03 시작. Cartographer 둘은 15:34:41 에 다시 떴다(지도 초기화) | `ps` |
| 지도 초기화 | 5 번째 지도 ("새 지도 시작 (5.5 s)") | `/map_reset/epoch` = 5, `/map_reset/status` |
| 로봇 자세 | map (−2.67, 2.25), 방향 약 91° | `/tracked_pose` · `/smoke_slam_handover/slam_pose` (0.54 Hz) |
| 섀시 | 배터리 12.1 V, `control_mode 0`, `motion_mode 0`, 오류 0 | `/limo_status` |
| 리모컨 | SWB = 3 (아래, 수동). 탐사·조준은 2(위)일 때만 움직임 | `/rc_state` buttons[1], 조준 metrics `remote_auto_ok: false` |
| 연기 모드 | 꺼짐, 위치 방식 `wall`, 넘겨받기 단계 `slam` | `/smoke_mode/active`·`status`, `/smoke_slam_handover/state` |
| 속도 한도 | 0 (한도 없음, 1 Hz 로 냄) | `/speed_limit` |
| 탐사 | `idle`, done = true, 후보 0, 마지막 지시 결과 "도착: fire_extinguisher-1 앞" | `/explore/state`·`done`·`goal_status`·`candidates_text` |
| 물체 지도 (8) | door-1 (−3.70, 2.74) · door-2 (−5.00, 3.56) · fire-1 (2.61, 1.30) · fire_extinguisher-1~4 (−1.15, 3.38)(−0.87, 3.30)(−3.89, 2.10)(−2.74, 2.95) · exit_sign-1 (−2.83, 2.84) | `/perception/objects` |
| 조준 | `idle`. 목표 fire-1 (신뢰 0.96, 7578 s 전에 본 것), 자세·오도·costmap·장착 OK, 주행 모드 확인 ✗, 리모컨 오토 ✗, motion·auto_fire 꺼짐 | `/launcher/approach_aim/state`·`metrics` |
| 발사대 | 레버 `off` ("펌웨어 확인 — 레버 꺼짐") | `/launcher/state`·`status` |
| 녹화 | 안 함. 남은 1.81 GB < 최소 3 GB, 요청 토픽 52 | `/recorder/status` |
| 센서 | 라이다 10.4 Hz, IMU 86 Hz, 바퀴 50 Hz, 초음파 왼 0.46 m · 오 0.11 m (14 Hz), 열화상 최고 25.2 °C (3.8 Hz), 컬러·깊이 34 Hz, YOLO 31 Hz, **레이더 0** | 5 장 |
| Nav2 | lifecycle 9 노드 모두 `active`. 마지막 목표 15:32:37 (성공) | 6·7 장 |
| CPU (ps 누적 평균) | cartographer_node 165 % (1.17 GB) · nav2_container 39 % · 카메라 33 % · YOLO 컨테이너 17 % (476 MB) · /app(탐사) 13 %. 젯슨 load 약 11 | `ps` |

## 3. 프로세스 → 노드

| PID | 프로세스 (실행 파일 출처) | 노드 |
|---|---|---|
| 97014 | `ros2 launch limo_fire_bringup real.launch.xml smoke_debug:=true` | `/launch_ros_97014` |
| 97103 | robot_state_publisher (/opt/ros) | `/robot_state_publisher` |
| 97105 | joint_state_publisher (/opt/ros) | `/joint_state_publisher` |
| 97107 | limo_fire_base (`~/limo_fire_ws`) | `/limo/limo_fire_base` |
| 97109 | component_container `/camera/camera_container` | `/camera/camera` (orbbec_camera, `~/wego_ws`) |
| 97111 | ydlidar_ros2_driver_node (`~/wego_ws`), `scan:=scan_raw` | `/ydlidar_ros2_driver_node` |
| 97114 | laser_filters scan_to_scan_filter_chain, `scan_raw → scan` | `/scan_self_filter` (×3 로 보임) |
| 97116 | esp32_bridge (`~/limo_fire_ws`) | `/esp32_bridge` |
| 97136 | robot_localization ekf_node (`~/wego_ws`) | `/ekf_filter_node_odom` |
| 97176 | map_reset (`~/test_1211_ws`) | `/map_reset` |
| 97188 | component_container_isolated `/nav2_container` (Nav2 라이브러리는 `~/wego_ws` 소스 빌드) | controller · smoother · planner · behavior · bt_navigator(+보조 2) · waypoint_follower · velocity_smoother · global/local costmap · map_saver · lifecycle_manager ×2 |
| 97195 | smoke_mode (`~/test_1211_ws`), `amcl_pose:=/smoke_slam_handover/slam_pose` · `map:=/smoke_slam_handover/map` · `smoke_mode/set:=smoke_mode/set_direct` | `/smoke_mode` |
| 97200 | smoke_slam_handover (`~/test_1211_ws`) | `/smoke_slam_handover` |
| 97214 | component_container `/app` | `/explore/explorer` |
| 97231 | click_patrol (`~/limo_fire_ws`) | `/click_patrol` |
| 97240 | component_container `/perception_container` | `/perception/object_detector` · `/perception/object_map` |
| 97256 | fire_observation_bridge | `/fire_observation_bridge` |
| 97266 | approach_aim | `/launcher/approach_aim` |
| 97291 | recorder | `/recorder` |
| 111051 | cartographer_occupancy_grid_node (respawn, 15:34) | `/cartographer_occupancy_grid_node` |
| 111071 | cartographer_node `cartographer_2d_pose_only.lua`, `odom:=odometry/filtered` (respawn, 15:34) | `/cartographer_node` |
| (종료) | limo_fire_viewer, 17:11 에 정상 종료 | (없음) |


## 4. 노드별 입출력 (실행 중 전부)

`/rosout` · `/parameter_events` 발행·구독, 파라미터 서비스 6 개, lifecycle 서비스 5 개, `/bond`, `~/transition_event` 는 모든(해당) 노드에 공통이라 뺐다. 액션 안쪽 토픽·서비스(`*/_action/*`)는 액션 이름으로만 적었다.

### `/app`

컨테이너 (탐사) · 패키지: rclcpp_components

| | |
|---|---|
| 서비스 서버 (3) | `/app/_container/list_nodes` · `/app/_container/load_node` · `/app/_container/unload_node` |

### `/behavior_server`

복구 동작 spin·backup·drive_on_heading·wait · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/cmd_vel` |
| 구독 (2) | `/local_costmap/costmap_raw` · `/local_costmap/published_footprint` |
| 액션 서버 (4) | `/backup` · `/drive_on_heading` · `/spin` · `/wait` |

### `/bt_navigator`

Nav2 BT 내비게이터 (navigate_to_pose · navigate_through_poses) · 패키지: nav2

| | |
|---|---|
| 구독 (4) | `/goal_pose` · `/odometry/filtered` · `/tf` · `/tf_static` |
| 액션 서버 (2) | `/navigate_through_poses` · `/navigate_to_pose` |
| 액션 클라이언트 (1) | `/navigate_to_pose` |

### `/bt_navigator_navigate_through_poses_rclcpp_node`

bt_navigator 안 BT 실행용 보조 노드 · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/behavior_tree_log` |
| 서비스 클라이언트 (2) | `/global_costmap/clear_entirely_global_costmap` · `/local_costmap/clear_entirely_local_costmap` |
| 액션 클라이언트 (5) | `/backup` · `/compute_path_through_poses` · `/follow_path` · `/spin` · `/wait` |

### `/bt_navigator_navigate_to_pose_rclcpp_node`

bt_navigator 안 BT 실행용 보조 노드 · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/behavior_tree_log` |
| 서비스 클라이언트 (2) | `/global_costmap/clear_entirely_global_costmap` · `/local_costmap/clear_entirely_local_costmap` |
| 액션 클라이언트 (5) | `/backup` · `/compute_path_to_pose` · `/follow_path` · `/spin` · `/wait` |

### `/cartographer_node`

SLAM. cartographer_2d_pose_only.lua — map→odom TF 를 안 내고 /tracked_pose 만 · 패키지: cartographer_ros

| | |
|---|---|
| 발행 (7) | `/constraint_list` · `/landmark_poses_list` · `/scan_matched_points2` · `/submap_list` · `/tf` · `/tracked_pose` · `/trajectory_node_list` |
| 구독 (3) | `/imu` · `/odometry/filtered` · `/scan` |
| 서비스 서버 (8) | `/finish_trajectory` · `/get_trajectory_states` · `/read_metrics` · `/start_trajectory` · `/submap_query` · `/tf2_frames` · `/trajectory_query` · `/write_state` |

### `/cartographer_occupancy_grid_node`

서브맵 → /map (1 s) · 패키지: cartographer_ros

| | |
|---|---|
| 발행 (1) | `/map` |
| 구독 (1) | `/submap_list` |
| 서비스 클라이언트 (1) | `/submap_query` |

### `/click_patrol`

찍어서 순찰 (순찰점 관리 → Nav2 navigate_to_pose) · 패키지: limo_fire_bt

| | |
|---|---|
| 발행 (2) | `/click_patrol/markers` · `/patrol/route` |
| 구독 (1) | `/clicked_point` |
| 서비스 서버 (5) | `/click_patrol/clear` · `/click_patrol/start` · `/click_patrol/stop` · `/click_patrol/undo` · `/click_patrol/waypoint_mode` |
| 액션 클라이언트 (1) | `/navigate_to_pose` |

### `/controller_server`

경로 추종 (follow_path) · 패키지: nav2 (nav2_container)

| | |
|---|---|
| 발행 (4) | `/cmd_vel_nav` · `/lookahead_collision_arc` · `/lookahead_point` · `/received_global_plan` |
| 구독 (2) | `/odometry/filtered` · `/speed_limit` |
| 액션 서버 (1) | `/follow_path` |

### `/ekf_filter_node_odom`

EKF: 바퀴+IMU → /odometry/filtered, odom→base TF · 패키지: robot_localization (젯슨 ~/wego_ws)

| | |
|---|---|
| 발행 (3) | `/diagnostics` · `/odometry/filtered` · `/tf` |
| 구독 (3) | `/imu` · `/odom` · `/set_pose` |
| 서비스 서버 (4) | `/enable` · `/reset` · `/set_pose` · `/toggle` |

### `/esp32_bridge`

ESP32 다리: 초음파 2 · 열화상 · 레이더 · 발사대 레버 (시리얼 한 개) · 패키지: limo_fire_esp32_bridge

| | |
|---|---|
| 발행 (8) | `/diagnostics` · `/launcher/state` · `/launcher/status` · `/radar/targets` · `/thermal/image` · `/thermal/max` · `/ultrasonic/front_left` · `/ultrasonic/front_right` |
| 서비스 서버 (1) | `/launcher/enable` |
| 액션 서버 (1) | `/launcher/launch` |

### `/fire_observation_bridge`

물체 지도의 불 → /fire/observations · 패키지: limo_fire_hardware

| | |
|---|---|
| 발행 (1) | `/fire/observations` |
| 구독 (1) | `/perception/objects` |

### `/joint_state_publisher`

바퀴 관절 각 · 패키지: joint_state_publisher

| | |
|---|---|
| 발행 (1) | `/joint_states` |
| 구독 (1) | `/robot_description` |

### `/lifecycle_manager_map_saver`

map_saver lifecycle 관리 · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/diagnostics` |
| 서비스 서버 (2) | `/lifecycle_manager_map_saver/is_active` · `/lifecycle_manager_map_saver/manage_nodes` |
| lifecycle 관리 대상 (1) | `/map_saver` |

### `/lifecycle_manager_navigation`

Nav2 7 노드 lifecycle 관리 · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/diagnostics` |
| 서비스 서버 (2) | `/lifecycle_manager_navigation/is_active` · `/lifecycle_manager_navigation/manage_nodes` |
| lifecycle 관리 대상 (7) | `/behavior_server` · `/bt_navigator` · `/controller_server` · `/planner_server` · `/smoother_server` · `/velocity_smoother` · `/waypoint_follower` |

### `/map_reset`

지도 초기화: Cartographer 둘을 끄고 respawn, 지도 위 상태 비우기 · 패키지: limo_fire_navigation (~/test_1211_ws)

| | |
|---|---|
| 발행 (2) | `/map_reset/epoch` · `/map_reset/status` |
| 구독 (2) | `/map` · `/smoke_mode/status` |
| 서비스 서버 (1) | `/map_reset/reset` |
| 서비스 클라이언트 (5) | `/click_patrol/clear` · `/explore/reset` · `/global_costmap/clear_entirely_global_costmap` · `/local_costmap/clear_entirely_local_costmap` · `/perception/clear_objects` |

### `/map_saver`

지도 저장 서비스 · 패키지: nav2_map_server

| | |
|---|---|
| 서비스 서버 (1) | `/map_saver/save_map` |

### `/nav2_container`

컨테이너 (Nav2 + map_saver) · 패키지: rclcpp_components (isolated)

| | |
|---|---|
| 서비스 서버 (3) | `/nav2_container/_container/list_nodes` · `/nav2_container/_container/load_node` · `/nav2_container/_container/unload_node` |

### `/perception_container`

컨테이너 (YOLO · 물체 지도) · 패키지: rclcpp_components

| | |
|---|---|
| 서비스 서버 (3) | `/perception_container/_container/list_nodes` · `/perception_container/_container/load_node` · `/perception_container/_container/unload_node` |

### `/planner_server`

경로 계획 · 패키지: nav2

| | |
|---|---|
| 발행 (2) | `/plan` · `/unsmoothed_plan` |
| 서비스 서버 (1) | `/is_path_valid` |
| 액션 서버 (2) | `/compute_path_through_poses` · `/compute_path_to_pose` |

### `/recorder`

녹화 노드 (뷰어 ⏺ 단추로만 녹화) · 패키지: limo_fire_recorder

| | |
|---|---|
| 발행 (1) | `/recorder/status` |
| 서비스 서버 (1) | `/recorder/record` |

### `/robot_state_publisher`

URDF → TF · 패키지: robot_state_publisher

| | |
|---|---|
| 발행 (3) | `/robot_description` · `/tf` · `/tf_static` |
| 구독 (1) | `/joint_states` |

### `/scan_self_filter` — **같은 이름 노드 3 개**

라이다에서 몸체 점 빼기 (/scan_raw → /scan) · 패키지: laser_filters

| | |
|---|---|
| 발행 (2) | `/diagnostics` · `/scan` |
| 구독 (1) | `/scan_raw` |

### `/smoke_mode`

연기 모드 (초음파 위치 · 감속 · 가상 스캔 · 제자리 한 바퀴). 지금도 map→odom TF 를 냄 · 패키지: limo_fire_navigation (~/test_1211_ws)

| | |
|---|---|
| 발행 (11) | `/cmd_vel` · `/initialpose` · `/scan_obstacles` · `/smoke_mode/active` · `/smoke_mode/entry_check` · `/smoke_mode/map` · `/smoke_mode/pose` · `/smoke_mode/status` · `/smoke_mode/wall_fix` · `/speed_limit` · `/tf` |
| 구독 (6) | `/initialpose` · `/scan` · `/smoke_slam_handover/map` · `/smoke_slam_handover/slam_pose` · `/ultrasonic/front_left` · `/ultrasonic/front_right` |
| 서비스 서버 (3) | `/smoke_mode/clear_map` · `/smoke_mode/save_map` · `/smoke_mode/set_direct` |
| 서비스 클라이언트 (3) | `/global_costmap/clear_entirely_global_costmap` · `/local_costmap/clear_entirely_local_costmap` · `/map_saver/save_map` |

### `/smoke_slam_handover`

지도 만들기 중 연기 모드 넘겨받기 (Cartographer ↔ smoke_mode) · 패키지: limo_fire_navigation (~/test_1211_ws)

| | |
|---|---|
| 발행 (4) | `/smoke_slam_handover/map` · `/smoke_slam_handover/slam_pose` · `/smoke_slam_handover/state` · `/smoke_slam_handover/status` |
| 구독 (6) | `/explore/goal_marker` · `/explore/state` · `/map` · `/mission/patrol_active` · `/smoke_mode/map` · `/tracked_pose` |
| 서비스 서버 (1) | `/smoke_mode/set` |
| 서비스 클라이언트 (8) | `/explore/enable` · `/finish_trajectory` · `/get_trajectory_states` · `/map_saver/save_map` · `/smoke_mode/set_direct` · `/start_trajectory` · `/trajectory_query` · `/write_state` |
| 액션 클라이언트 (1) | `/navigate_to_pose` |

### `/smoother_server`

경로 다듬기 · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/plan_smoothed` |
| 구독 (2) | `/global_costmap/costmap_raw` · `/global_costmap/published_footprint` |
| 액션 서버 (1) | `/smooth_path` |

### `/velocity_smoother`

/cmd_vel_nav → /cmd_vel 속도 다듬기 · 패키지: nav2

| | |
|---|---|
| 발행 (1) | `/cmd_vel` |
| 구독 (1) | `/cmd_vel_nav` |

### `/waypoint_follower`

경유점 따라가기 (부르는 쪽 없음) · 패키지: nav2

| | |
|---|---|
| 액션 서버 (1) | `/follow_waypoints` |
| 액션 클라이언트 (1) | `/navigate_to_pose` |

### `/ydlidar_ros2_driver_node`

라이다 드라이버 · 패키지: ydlidar_ros2_driver (젯슨 ~/wego_ws)

| | |
|---|---|
| 발행 (1) | `/scan_raw` |
| 서비스 서버 (2) | `/start_scan` · `/stop_scan` |

### `/camera/camera`

깊이 카메라 드라이버 (컴포넌트, /camera/camera_container 안) · 패키지: orbbec_camera (젯슨 ~/wego_ws)

| | |
|---|---|
| 발행 (10) | `/camera/color/camera_info` · `/camera/color/image_raw` · `/camera/color/image_raw/compressed` · `/camera/depth/camera_info` · `/camera/depth/image_raw` · `/camera/depth_filter_status` · `/camera/depth_to_color` · `/diagnostics` · `/tf` · `/tf_static` |
| 서비스 서버 (29) | `/camera/get_auto_white_balance` · `/camera/get_color_exposure` · `/camera/get_color_gain` · `/camera/get_depth_exposure` · `/camera/get_depth_gain` · `/camera/get_device_info` · `/camera/get_ldp_status` · `/camera/get_sdk_version` · `/camera/get_white_balance` · `/camera/save_images` · `/camera/save_point_cloud` · `/camera/set_auto_white_balance` · `/camera/set_color_auto_exposure` · `/camera/set_color_exposure` · `/camera/set_color_gain` · `/camera/set_color_mirror` · `/camera/set_depth_auto_exposure` · `/camera/set_depth_exposure` · `/camera/set_depth_gain` · `/camera/set_depth_mirror` · `/camera/set_fan_work_mode` · `/camera/set_floor_enable` · `/camera/set_ir_long_exposure` · `/camera/set_laser_enable` · `/camera/set_ldp_enable` · `/camera/set_white_balance` · `/camera/switch_ir` · `/camera/toggle_color` · `/camera/toggle_depth` |

### `/camera/camera_container`

컨테이너 (카메라) · 패키지: rclcpp_components

| | |
|---|---|
| 서비스 서버 (3) | `/camera/camera_container/_container/list_nodes` · `/camera/camera_container/_container/load_node` · `/camera/camera_container/_container/unload_node` |

### `/explore/explorer`

합친 탐사: 프론티어 · A* · 지역 계획기 · 깊이 층 · "○○ 로 가" · 자체 주행 액션 서버 · 패키지: limo_fire_explore (컴포넌트, /app 안)

| | |
|---|---|
| 발행 (14) | `/cmd_vel` · `/explore/candidates` · `/explore/candidates_text` · `/explore/cmd_debug` · `/explore/done` · `/explore/footprint` · `/explore/goal_marker` · `/explore/goal_status` · `/explore/lp_traj` · `/explore/people` · `/explore/plan_map` · `/explore/plan_path` · `/explore/state` · `/explore/status` |
| 구독 (13) | `/camera/depth/camera_info` · `/camera/depth/image_raw` · `/explore/goal` · `/imu` · `/map` · `/odom` · `/perception/objects` · `/rc_state` · `/scan` · `/tf` · `/tf_static` · `/ultrasonic/front_left` · `/ultrasonic/front_right` |
| 서비스 서버 (2) | `/explore/enable` · `/explore/reset` |
| 액션 서버 (1) | `/explore/navigate_to_pose` |
| 액션 클라이언트 (1) | `/explore/navigate_to_pose` |

### `/global_costmap/global_costmap`

전역 비용 지도 · 패키지: nav2

| | |
|---|---|
| 발행 (4) | `/global_costmap/costmap` · `/global_costmap/costmap_raw` · `/global_costmap/costmap_updates` · `/global_costmap/published_footprint` |
| 구독 (3) | `/global_costmap/footprint` · `/map` · `/scan_obstacles` |
| 서비스 서버 (4) | `/global_costmap/clear_around_global_costmap` · `/global_costmap/clear_entirely_global_costmap` · `/global_costmap/clear_except_global_costmap` · `/global_costmap/get_costmap` |

### `/launcher/approach_aim`

발사대 조준 (다가가기 · 제자리 회전 · 발사 액션 호출) · 패키지: limo_fire_hardware

| | |
|---|---|
| 발행 (5) | `/cmd_vel` · `/launcher/approach_aim/candidates` · `/launcher/approach_aim/metrics` · `/launcher/approach_aim/state` · `/launcher/approach_aim/status` |
| 구독 (5) | `/fire/observations` · `/global_costmap/costmap` · `/launcher/state` · `/limo_status` · `/odometry/filtered` |
| 서비스 서버 (2) | `/launcher/approach_aim/cancel` · `/launcher/approach_aim/start` |
| 액션 클라이언트 (3) | `/compute_path_to_pose` · `/launcher/launch` · `/navigate_to_pose` |

### `/limo/limo_fire_base`

섀시 드라이버 (바퀴·IMU·배터리·리모컨). 우리 코드 (wego limo_base 대체) · 패키지: limo_fire_base

| | |
|---|---|
| 발행 (7) | `/imu` · `/limo_status` · `/motor_states` · `/odom` · `/rc_state` · `/tf` · `/wheel_odometry` |
| 구독 (1) | `/cmd_vel` |

### `/local_costmap/local_costmap`

지역 비용 지도 · 패키지: nav2

| | |
|---|---|
| 발행 (4) | `/local_costmap/costmap` · `/local_costmap/costmap_raw` · `/local_costmap/costmap_updates` · `/local_costmap/published_footprint` |
| 구독 (2) | `/local_costmap/footprint` · `/scan_obstacles` |
| 서비스 서버 (4) | `/local_costmap/clear_around_local_costmap` · `/local_costmap/clear_entirely_local_costmap` · `/local_costmap/clear_except_local_costmap` · `/local_costmap/get_costmap` |

### `/perception/object_detector`

YOLO (TensorRT) 화재 모델 탐지·분할 · 패키지: limo_fire_perception (컴포넌트, /perception_container 안)

| | |
|---|---|
| 발행 (4) | `/perception/detection_image` · `/perception/detection_image/compressed` · `/perception/detections` · `/perception/mask` |
| 구독 (1) | `/camera/color/image_raw` |

### `/perception/object_map`

탐지 + 깊이 → 지도 위 물체 · 패키지: limo_fire_perception (컴포넌트, /perception_container 안)

| | |
|---|---|
| 발행 (4) | `/perception/detection_depth` · `/perception/markers` · `/perception/objects` · `/perception/summary` |
| 구독 (7) | `/camera/depth/camera_info` · `/camera/depth/image_raw` · `/perception/detections` · `/perception/mask` · `/perception/save_objects_to` · `/tf` · `/tf_static` |
| 서비스 서버 (3) | `/perception/clear_objects` · `/perception/load_objects` · `/perception/save_objects` |

**그 밖의 노드**: `/launch_ros_97014`(launch 자신 — 컨테이너에 컴포넌트를 올린 클라이언트), `/_ros2cli_daemon_57_…`(ros2 CLI 데몬), tf2 `TransformListener` 안쪽 노드 11 개(`/transform_listener_impl_…` — `/tf`·`/tf_static` 구독만, 그중 `/launcher/…` 하나는 조준 노드 것).

## 5. 토픽 전체 (118 개 · 액션 안쪽 토픽 26 개는 6 장)

측정: 17:42 에 12 초 동안 발행자가 있는 토픽을 모두 구독해 센 값. **latched** = TRANSIENT_LOCAL 로 마지막 값을 늦게 온 구독자에게도 주는 토픽(바뀔 때만 냄). QoS 는 발행자 기준 R = RELIABLE, BE = BEST_EFFORT, V = VOLATILE, TL = TRANSIENT_LOCAL. 크기는 한 장 평균.

### 5.1 센서·섀시 (32)

| 토픽 | 타입 | 발행 | 구독 | 12 s 측정 | 크기 | QoS | 하는 일 |
|---|---|---|---|---|---|---|---|
| `/camera/color/camera_info` | CameraInfo | `/camera/camera` | — | 34.1 Hz | 416 B | R·V | 컬러 카메라 내부값 |
| `/camera/color/image_raw` | Image | `/camera/camera` | `/perception/object_detector` | 34.08 Hz | 0.92 MB | R·V | 컬러 영상 640×480 원본 → YOLO |
| `/camera/color/image_raw/compressed` | CompressedImage | `/camera/camera` | — | 34.09 Hz | 76.1 KB | R·V | 컬러 영상 JPEG (뷰어가 YOLO 영상이 끊길 때만 대신 봄) |
| `/camera/depth/camera_info` | CameraInfo | `/camera/camera` | `/explore/explorer` `/perception/object_map` | 34.13 Hz | 416 B | R·V | 깊이 카메라 내부값 |
| `/camera/depth/image_raw` | Image | `/camera/camera` | `/explore/explorer` `/perception/object_map` | 34.14 Hz | 0.61 MB | R·V | 깊이 영상 → 탐사 깊이 층 · 물체 지도 거리 |
| `/camera/depth_filter_status` | String | `/camera/camera` | — | 1 (latched 마지막 값) | 16 B | R·TL | 카메라 깊이 필터 상태 (latched) |
| `/camera/depth_to_color` | Extrinsics | `/camera/camera` | — | 1 (latched 마지막 값) | 140 B | R·TL | 깊이→컬러 외부값 (latched) |
| `/cmd_vel` | Twist | `/behavior_server` `/explore/explorer` `/launcher/approach_aim` `/smoke_mode` `/velocity_smoother` | `/limo/limo_fire_base` | 0 |  | R·V | 바퀴 속도 명령 → 섀시. 내는 쪽 5 (Nav2 velocity_smoother · behavior_server · 탐사 · 조준 회전 · 연기 모드 제자리 돌기) — 한 번에 하나만 내야 함 |
| `/cmd_vel_nav` | Twist | `/controller_server` | `/velocity_smoother` | 0 |  | R·V | Nav2 controller 원 명령 → velocity_smoother 가 다듬어 /cmd_vel |
| `/diagnostics` | DiagnosticArray | `/camera/camera` `/ekf_filter_node_odom` `/esp32_bridge` `/lifecycle_manager_map_saver` `/lifecycle_manager_navigation` `/scan_self_filter` | — | 7.77 Hz | 381 B | R·V | 진단 (카메라·EKF·ESP32 다리·lifecycle 관리자·라이다 필터) |
| `/imu` | Imu | `/limo/limo_fire_base` | `/cartographer_node` `/ekf_filter_node_odom` `/explore/explorer` | 85.6 Hz | 324 B | R·V | 섀시 IMU |
| `/joint_states` | JointState | `/joint_state_publisher` | `/robot_state_publisher` | 10.67 Hz | 196 B | R·V | 바퀴 관절 각 (joint_state_publisher → robot_state_publisher) |
| `/launcher/state` | String | `/esp32_bridge` | `/launcher/approach_aim` | 2 (latched 마지막 값) | 18 B | R·TL | 발사대 레버 상태 (off·armed·loaded…, latched) |
| `/launcher/status` | String | `/esp32_bridge` | — | 2 (latched 마지막 값) | 52 B | R·TL | 발사대 상태 한 줄 글 (latched) |
| `/limo_status` | LimoStatus | `/limo/limo_fire_base` | `/launcher/approach_aim` | 2.04 Hz | 32 B | R·V | 섀시 상태 (배터리 V · 제어 모드 · 주행 모드 · 오류) |
| `/motor_states` | JointState | `/limo/limo_fire_base` | — | 20.96 Hz | 188 B | R·V | 바퀴 모터 상태 (받는 노드 없음, 기록용) |
| `/odom` | Odometry | `/limo/limo_fire_base` | `/ekf_filter_node_odom` `/explore/explorer` | 52.43 Hz | 724 B | R·V | 바퀴 오도메트리 (섀시) |
| `/odometry/filtered` | Odometry | `/ekf_filter_node_odom` | `/bt_navigator` `/cartographer_node` `/controller_server` `/launcher/approach_aim` | 31.49 Hz | 724 B | R·V | EKF 가 바퀴+IMU 를 합친 오도메트리 (odom → base TF 도 EKF) |
| `/radar/targets` | PoseArray | `/esp32_bridge` | — | 0 |  | BE·V | 레이더 표적 자리 (ESP32) — 사람 찾기용 |
| `/rc_state` | Joy | `/limo/limo_fire_base` | `/explore/explorer` | 41.47 Hz | 64 B | R·V | 리모컨 상태 (buttons[1]=SWB: 2 위=오토). 탐사가 오토일 때만 주행 |
| `/robot_description` | String | `/robot_state_publisher` | `/joint_state_publisher` | 1 (latched 마지막 값) | 9.8 KB | R·TL | URDF (latched) |
| `/scan` | LaserScan | `/scan_self_filter` | `/cartographer_node` `/explore/explorer` `/smoke_mode` | 10.39 Hz | 2.1 KB | R·V | 몸체 점을 뺀 라이다 — SLAM·탐사·연기 모드 입력 |
| `/scan_raw` | LaserScan | `/ydlidar_ros2_driver_node` | `/scan_self_filter` | 10.3 Hz | 2.1 KB | BE·V | 라이다 원본 (YDLidar). 몸체 점이 섞여 있음 |
| `/scan_self_filter/transition_event` | TransitionEvent | `/scan_self_filter` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/set_pose` | PoseWithCovarianceStamped | — | `/ekf_filter_node_odom` | 0 |  |  | EKF 자세 다시 잡기 입력 (내는 쪽 없음) |
| `/tf` | TFMessage | `/camera/camera` `/cartographer_node` `/ekf_filter_node_odom` `/limo/limo_fire_base` `/robot_state_publisher` `/smoke_mode` | `/bt_navigator` `/explore/explorer` `/perception/object_map` + TF 리스너 11 | 60.64 Hz | 173 B | R·V | 좌표 변환 (map→odom 은 smoke_mode, odom→base 는 EKF, 나머지 로봇 몸·카메라) |
| `/tf_static` | TFMessage | `/camera/camera` `/robot_state_publisher` | `/bt_navigator` `/explore/explorer` `/perception/object_map` + TF 리스너 11 | 2 (latched 마지막 값) | 748 B | R·TL | 고정 좌표 변환 (URDF·카메라 내부) |
| `/thermal/image` | Image | `/esp32_bridge` | — | 3.84 Hz | 3.1 KB | BE·V | 열화상 32×24 (ESP32, 4 Hz) |
| `/thermal/max` | Temperature | `/esp32_bridge` | — | 3.84 Hz | 52 B | BE·V | 열화상 최고 온도 |
| `/ultrasonic/front_left` | Range | `/esp32_bridge` | `/explore/explorer` `/smoke_mode` | 14.12 Hz | 60 B | BE·V | 앞 왼쪽 초음파 (ESP32) — 연기 모드 위치·감속, 탐사 막힘 |
| `/ultrasonic/front_right` | Range | `/esp32_bridge` | `/explore/explorer` `/smoke_mode` | 14.2 Hz | 64 B | BE·V | 앞 오른쪽 초음파 (ESP32) |
| `/wheel_odometry` | JointState | `/limo/limo_fire_base` | — | 50 Hz | 84 B | R·V | 바퀴 엔코더 원값 (받는 노드 없음, 기록용) |

### 5.2 지도·SLAM·연기 모드 (23)

| 토픽 | 타입 | 발행 | 구독 | 12 s 측정 | 크기 | QoS | 하는 일 |
|---|---|---|---|---|---|---|---|
| `/constraint_list` | MarkerArray | `/cartographer_node` | — | 0.55 Hz | 99.02 MB | R·V | Cartographer 제약 표시 (구독자 있을 때만 만듦) |
| `/initialpose` | PoseWithCovarianceStamped | `/smoke_mode` | `/smoke_mode` | 0 |  | R·V | 위치 다시 잡기 (뷰어 2D Pose Estimate · 연기 모드가 끌 때 냄) — 지금은 smoke_mode 만 내고 받음 (AMCL 없음) |
| `/landmark_poses_list` | MarkerArray | `/cartographer_node` | — | 0.53 Hz | 8 B | R·V | Cartographer 랜드마크 표시 (없음) |
| `/map` | OccupancyGrid | `/cartographer_occupancy_grid_node` | `/explore/explorer` `/global_costmap/global_costmap` `/map_reset` `/smoke_slam_handover` | 1.53 Hz | 70.0 KB | R·TL | SLAM 지도 (Cartographer occupancy grid, 1 s) |
| `/map_reset/epoch` | UInt32 | `/map_reset` | — | 1 (latched 마지막 값) | 8 B | R·TL | 지도 초기화 횟수 (latched) — 바뀌면 뷰어가 그림을 비움 |
| `/map_reset/status` | String | `/map_reset` | — | 1 (latched 마지막 값) | 36 B | R·TL | 지도 초기화 결과 한 줄 (latched) |
| `/map_saver/transition_event` | TransitionEvent | `/map_saver` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/scan_matched_points2` | PointCloud2 | `/cartographer_node` | — | 0.55 Hz | 2.1 KB | R·V | Cartographer 맞춘 스캔 점 (표시용) |
| `/scan_obstacles` | LaserScan | `/smoke_mode` | `/global_costmap/global_costmap` `/local_costmap/local_costmap` | 10.39 Hz | 2.1 KB | BE·V | 연기 모드 노드가 내는 장애물용 스캔 (평상시엔 /scan 그대로, 연기 땐 라이다 대신 가상 스캔) → Nav2 costmap |
| `/smoke_mode/active` | Bool | `/smoke_mode` | — | 1 (latched 마지막 값) | 8 B | R·TL | 연기 모드 켜짐 여부 (latched) |
| `/smoke_mode/entry_check` | Float64MultiArray | `/smoke_mode` | — | 0 |  | R·V | [debug] 진입 검사 기록 (받는 노드 없음, 녹화용) |
| `/smoke_mode/map` | OccupancyGrid | `/smoke_mode` | `/smoke_slam_handover` | 0 |  | R·TL | 연기 갱신 지도 (저장 지도 + 초음파로 찾은 장애물, 켜졌을 때만) |
| `/smoke_mode/pose` | PoseWithCovarianceStamped | `/smoke_mode` | — | 0 |  | R·V | 연기 모드 자세 추정 (켜졌을 때만) |
| `/smoke_mode/status` | SmokeStatus | `/smoke_mode` | `/map_reset` | 1.11 Hz | 56 B | R·TL | 연기 모드 상태 (켜짐 · 위치 방식 · 감속 · 한 바퀴 결과 entry_note) |
| `/smoke_mode/wall_fix` | Float64MultiArray | `/smoke_mode` | — | 0 |  | R·V | [debug] 벽 맞추기 기록 (받는 노드 없음, 녹화용) |
| `/smoke_slam_handover/map` | OccupancyGrid | `/smoke_slam_handover` | `/smoke_mode` | 0 |  | R·TL | 연기 켤 때 얼린 지도 → smoke_mode 저장 지도 자리 |
| `/smoke_slam_handover/slam_pose` | PoseWithCovarianceStamped | `/smoke_slam_handover` | `/smoke_mode` | 0.54 Hz | 364 B | R·V | Cartographer 자세를 base_link 자세로 바꾼 것 → smoke_mode 의 AMCL 자리 |
| `/smoke_slam_handover/state` | String | `/smoke_slam_handover` | — | 1 (latched 마지막 값) | 16 B | R·TL | [debug] 넘겨받기 단계 (slam·…) |
| `/smoke_slam_handover/status` | String | `/smoke_slam_handover` | — | 1 (latched 마지막 값) | 128 B | R·TL | [debug] 넘겨받기 상태 한 줄 |
| `/speed_limit` | SpeedLimit | `/smoke_mode` | `/controller_server` | 1.02 Hz | 36 B | R·V | 연기 모드 속도 한도 → Nav2 controller (0 = 한도 없음) |
| `/submap_list` | SubmapList | `/cartographer_node` | `/cartographer_occupancy_grid_node` | 0.54 Hz | 15.4 KB | R·V | Cartographer 서브맵 목록 → occupancy grid 노드 |
| `/tracked_pose` | PoseStamped | `/cartographer_node` | `/smoke_slam_handover` | 0.54 Hz | 76 B | R·V | Cartographer 로봇 자세 → smoke_slam_handover |
| `/trajectory_node_list` | MarkerArray | `/cartographer_node` | — | 0.53 Hz | 0.46 MB | R·V | Cartographer 궤적 표시 (구독자 있을 때만 만듦) |

### 5.3 Nav2 (28)

| 토픽 | 타입 | 발행 | 구독 | 12 s 측정 | 크기 | QoS | 하는 일 |
|---|---|---|---|---|---|---|---|
| `/behavior_server/transition_event` | TransitionEvent | `/behavior_server` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/behavior_tree_log` | BehaviorTreeLog | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` | — | 0 |  | R·V | Nav2 BT 로그 |
| `/bond` | Status | Nav2 노드 10 | 같은 10 | 85.46 Hz | 93 B | R·V | lifecycle 관리자 ↔ Nav2 노드 생존 신호 |
| `/bt_navigator/transition_event` | TransitionEvent | `/bt_navigator` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/controller_server/transition_event` | TransitionEvent | `/controller_server` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/global_costmap/costmap` | OccupancyGrid | `/global_costmap/global_costmap` | `/launcher/approach_aim` | 0.51 Hz | 70.0 KB | R·TL | Nav2 전역 비용 지도 |
| `/global_costmap/costmap_raw` | Costmap | `/global_costmap/global_costmap` | `/smoother_server` | 0.51 Hz | 70.0 KB | R·TL | 전역 비용 지도 원값 → smoother |
| `/global_costmap/costmap_updates` | OccupancyGridUpdate | `/global_costmap/global_costmap` | — | 0 |  | R·TL | 전역 비용 지도 증분 |
| `/global_costmap/footprint` | Polygon | — | `/global_costmap/global_costmap` | 0 |  |  | 발자국 입력 (내는 쪽 없음, 파라미터로 줌) |
| `/global_costmap/global_costmap/transition_event` | TransitionEvent | `/global_costmap/global_costmap` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/global_costmap/published_footprint` | PolygonStamped | `/global_costmap/global_costmap` | `/smoother_server` | 2.2 Hz | 216 B | R·TL | 전역 비용 지도 발자국 |
| `/goal_pose` | PoseStamped | — | `/bt_navigator` | 0 |  |  | Nav2 2D Goal 입력 (뷰어가 낼 때만) |
| `/local_costmap/costmap` | OccupancyGrid | `/local_costmap/local_costmap` | — | 1.74 Hz | 3.7 KB | R·TL | Nav2 지역 비용 지도 |
| `/local_costmap/costmap_raw` | Costmap | `/local_costmap/local_costmap` | `/behavior_server` | 1.83 Hz | 3.7 KB | R·TL | 지역 비용 지도 원값 → behavior_server |
| `/local_costmap/costmap_updates` | OccupancyGridUpdate | `/local_costmap/local_costmap` | — | 0 |  | R·TL | 지역 비용 지도 증분 |
| `/local_costmap/footprint` | Polygon | — | `/local_costmap/local_costmap` | 0 |  |  | 발자국 입력 (내는 쪽 없음) |
| `/local_costmap/local_costmap/transition_event` | TransitionEvent | `/local_costmap/local_costmap` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/local_costmap/published_footprint` | PolygonStamped | `/local_costmap/local_costmap` | `/behavior_server` | 5.3 Hz | 76 B | R·TL | 지역 비용 지도 발자국 (뷰어 노랑 테두리) |
| `/lookahead_collision_arc` | Path | `/controller_server` | — | 0 |  | R·V | RPP 충돌 검사 호 |
| `/lookahead_point` | PointStamped | `/controller_server` | — | 0 |  | R·V | RPP 앞보기 점 |
| `/plan` | Path | `/planner_server` | — | 0 |  | R·V | Nav2 전역 경로 |
| `/plan_smoothed` | Path | `/smoother_server` | — | 0 |  | R·V | 다듬은 경로 |
| `/planner_server/transition_event` | TransitionEvent | `/planner_server` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/received_global_plan` | Path | `/controller_server` | — | 0 |  | R·V | controller 가 받은 경로 |
| `/smoother_server/transition_event` | TransitionEvent | `/smoother_server` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/unsmoothed_plan` | Path | `/planner_server` | — | 0 |  | R·V | 다듬기 전 경로 |
| `/velocity_smoother/transition_event` | TransitionEvent | `/velocity_smoother` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |
| `/waypoint_follower/transition_event` | TransitionEvent | `/waypoint_follower` | — | 0 |  | R·V | lifecycle 상태 바뀜 알림 |

### 5.4 탐사·순찰·인식·조준·녹화 (33)

| 토픽 | 타입 | 발행 | 구독 | 12 s 측정 | 크기 | QoS | 하는 일 |
|---|---|---|---|---|---|---|---|
| `/click_patrol/markers` | MarkerArray | `/click_patrol` | — | 1 (latched 마지막 값) | 232 B | R·TL | 순찰점 번호 표시 (latched) |
| `/clicked_point` | PointStamped | — | `/click_patrol` | 0 |  |  | 순찰점 찍기 입력 (뷰어 📍) |
| `/explore/candidates` | MarkerArray | `/explore/explorer` | — | 0 |  | R·V | [debug] 프론티어 후보 표시 |
| `/explore/candidates_text` | OverlayText | `/explore/explorer` | — | 1 (latched 마지막 값) | 148 B | R·TL | [debug] 후보 수·계산 시간 글 |
| `/explore/cmd_debug` | TwistStamped | `/explore/explorer` | — | 0 |  | R·V | 탐사 명령 사본 (dry_run 이면 여기에만) |
| `/explore/done` | Bool | `/explore/explorer` | — | 1 (latched 마지막 값) | 8 B | R·TL | 탐사 끝남 (latched) |
| `/explore/footprint` | PolygonStamped | `/explore/explorer` | — | 0 |  | R·V | 탐사 발자국 |
| `/explore/goal` | String | — | `/explore/explorer` | 0 |  |  | "○○ 로 가" 지시 글 입력 (뷰어 물체 칸) |
| `/explore/goal_marker` | MarkerArray | `/explore/explorer` | `/smoke_slam_handover` | 0 |  | R·V | 탐사 목표 표시 → smoke_slam_handover 가 목표 기억 |
| `/explore/goal_status` | String | `/explore/explorer` | — | 1 (latched 마지막 값) | 40 B | R·TL | 지시 결과 한 줄 (latched) |
| `/explore/lp_traj` | Path | `/explore/explorer` | — | 0 |  | R·V | 지역 계획기 궤적 |
| `/explore/people` | MarkerArray | `/explore/explorer` | — | 0 |  | R·V | 사람 추적·예측 표시 |
| `/explore/plan_map` | OccupancyGrid | `/explore/explorer` | — | 0 |  | R·V | 탐사 계획 지도 (라이다·깊이 층·사람 예측) |
| `/explore/plan_path` | Path | `/explore/explorer` | — | 0 |  | R·V | 탐사 A* 경로 |
| `/explore/state` | String | `/explore/explorer` | `/smoke_slam_handover` | 1 (latched 마지막 값) | 16 B | R·TL | 탐사 상태 idle·running·paused·done·navigating (latched) |
| `/explore/status` | String | `/explore/explorer` | — | 0 |  | R·V | 탐사 상태 한 줄 (돌 때만) |
| `/fire/observations` | FireObservation | `/fire_observation_bridge` | `/launcher/approach_aim` | 0 |  | R·V | 불 관측 (물체 지도의 불 → 조준 노드) |
| `/launcher/approach_aim/candidates` | MarkerArray | `/launcher/approach_aim` | — | 0 |  | R·TL | 조준 자리 후보 표시 |
| `/launcher/approach_aim/metrics` | AimMetrics | `/launcher/approach_aim` | — | 5.32 Hz | 152 B | R·V | 조준 점검 값 (목표·자세·리모컨·주행 모드… 5 Hz) |
| `/launcher/approach_aim/state` | String | `/launcher/approach_aim` | — | 1 (latched 마지막 값) | 16 B | R·TL | 조준 상태 (latched) |
| `/launcher/approach_aim/status` | String | `/launcher/approach_aim` | — | 1 (latched 마지막 값) | 108 B | R·TL | 조준 상태 한 줄 (latched) |
| `/mission/patrol_active` | Bool | — | `/smoke_slam_handover` | 0 |  |  | 임무 BT 순찰 켜짐 — 내는 임무 BT 가 지금 안 떠 있음 |
| `/patrol/route` | Path | `/click_patrol` | — | 1 (latched 마지막 값) | 24 B | R·TL | 찍은 순찰점 (latched) — 뷰어·임무 BT |
| `/perception/detection_depth` | Detection2DArray | `/perception/object_map` | — | 30.39 Hz | 48 B | BE·V | 탐지마다 깊이 거리 (뷰어 글) |
| `/perception/detection_image` | Image | `/perception/object_detector` | — | 10.06 Hz | 0.92 MB | R·V | YOLO 결과를 그린 영상 원본 (구독자 있을 때만 만듦) |
| `/perception/detection_image/compressed` | CompressedImage | `/perception/object_detector` | — | 10.06 Hz | 45.4 KB | R·V | YOLO 결과 영상 JPEG (뷰어 YOLO 칸, 구독자 있을 때만) |
| `/perception/detections` | Detection2DArray | `/perception/object_detector` | `/perception/object_map` | 30.91 Hz | 974 B | R·V | YOLO 2D 탐지 (30 Hz) |
| `/perception/markers` | MarkerArray | `/perception/object_map` | — | 10.45 Hz | 25.9 KB | R·TL | 물체 지도 표시 |
| `/perception/mask` | Image | `/perception/object_detector` | `/perception/object_map` | 30.91 Hz | 0.31 MB | R·V | YOLO 분할 마스크 → 물체 지도 |
| `/perception/objects` | Detection3DArray | `/perception/object_map` | `/explore/explorer` `/fire_observation_bridge` | 10.45 Hz | 4.0 KB | R·TL | 물체 지도 (불·소화기·문·비상구… 지도 좌표, latched) → 탐사 · 불 관측 다리 |
| `/perception/save_objects_to` | String | — | `/perception/object_map` | 0 |  |  | 물체 지도 저장 경로 입력 (내는 쪽 없음) |
| `/perception/summary` | OverlayText | `/perception/object_map` | — | 2.12 Hz | 1.6 KB | R·TL | 물체 지도 요약 글 ("화재 1곳 감지") |
| `/recorder/status` | RecorderStatus | `/recorder` | — | 1.1 Hz | 96 B | R·TL | 녹화 노드 상태 (녹화 중·남은 디스크·토픽 수, 1 Hz) |

### 5.5 ROS 공통 (2)

| 토픽 | 타입 | 발행 | 구독 | 12 s 측정 | 크기 | QoS | 하는 일 |
|---|---|---|---|---|---|---|---|
| `/parameter_events` | ParameterEvent | 노드 거의 전부 (36) | 48 | 0 |  | R·V | ROS 공통 |
| `/rosout` | Log | 노드 거의 전부 (51) | 0 | 0.85 Hz | 335 B | R·TL | ROS 공통 |

## 6. 액션 전체 (13 개)

**지금 실행 중인 목표는 하나도 없다** (모든 `_action/status` 에 1 받음 · 2 실행 중 · 3 취소 중 상태가 없음). 아래 "남은 목표"는 서버가 아직 들고 있는 끝난 목표 기록.

| 액션 | 타입 | 서버 | 클라이언트 | 남은 목표 (결과) | 마지막 목표 | 하는 일 |
|---|---|---|---|---|---|---|
| `/backup` | BackUp | `/behavior_server` | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` | 0 |  | 뒤로 (복구) |
| `/compute_path_through_poses` | ComputePathThroughPoses | `/planner_server` | `/bt_navigator_navigate_through_poses_rclcpp_node` | 0 |  | 여러 점 경로 계산 |
| `/compute_path_to_pose` | ComputePathToPose | `/planner_server` | `/bt_navigator_navigate_to_pose_rclcpp_node` `/launcher/approach_aim` | 13 (성공 13) | 15:32:53 | 경로 계산 (bt_navigator · 조준 자리 고르기) |
| `/drive_on_heading` | DriveOnHeading | `/behavior_server` | — (없음) | 0 |  | 정해진 방향 직진 |
| `/explore/navigate_to_pose` | NavigateToPose | `/explore/explorer` | `/explore/explorer` | 4 (성공 3 · 중단(abort) 1) | 15:36:07 | 탐사 스택으로 한 점 주행 (Nav2 대신 A*+지역 계획기, nav_action 으로 고를 때) |
| `/follow_path` | FollowPath | `/controller_server` | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` | 14 (성공 2 · 중단(abort) 12) | 15:32:53 | 경로 따라가기 (bt_navigator 안에서) |
| `/follow_waypoints` | FollowWaypoints | `/waypoint_follower` | — (없음) | 0 |  | 경유점 차례로 |
| `/launcher/launch` | Launch | `/esp32_bridge` | `/launcher/approach_aim` | 0 |  | 발사대 장전·발사 (limo_fire_msgs/Launch, ESP32) |
| `/navigate_through_poses` | NavigateThroughPoses | `/bt_navigator` | — (없음) | 0 |  | Nav2 여러 점 주행 |
| `/navigate_to_pose` | NavigateToPose | `/bt_navigator` | `/bt_navigator` `/click_patrol` `/launcher/approach_aim` `/smoke_slam_handover` `/waypoint_follower` | 1 (성공 1) | 15:32:37 | Nav2 한 점 주행 (순찰 · 조준 다가가기 · 연기 중 탐사 목표 이어 가기) |
| `/smooth_path` | SmoothPath | `/smoother_server` | — (없음) | 0 |  | 경로 다듬기 |
| `/spin` | Spin | `/behavior_server` | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` | 0 |  | 제자리 돌기 (복구) |
| `/wait` | Wait | `/behavior_server` | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` | 0 |  | 기다리기 (복구) |

액션마다 안쪽 서비스 3 개(`_action/send_goal` · `cancel_goal` · `get_result`)와 토픽 2 개(`_action/feedback` · `_action/status`)가 있다 → 서비스 39 · 토픽 26.

## 7. 서비스 전체

사람이 부르는 서비스 47 개 + 카메라 설정 29 개 + 컨테이너 12 개. 이 밖에 노드마다 붙는 파라미터 서비스 222 개, lifecycle 서비스 65 개, 액션 안쪽 서비스 39 개.
서비스는 부르는 순간만 오가서 "지금 무엇을 하고 있나"는 그래프로 보이지 않는다 — 아래 "하는 일"은 코드 기준, "클라이언트"는 지금 그 서비스를 부를 수 있게 만들어 둔 노드.

| 서비스 | 타입 | 서버 | 클라이언트 | 하는 일 |
|---|---|---|---|---|
| `/click_patrol/clear` | Trigger | `/click_patrol` | `/map_reset` | 순찰점 모두 지우기 (map_reset 이 부름) |
| `/click_patrol/start` | Trigger | `/click_patrol` | — | 순찰 출발 |
| `/click_patrol/stop` | Trigger | `/click_patrol` | — | 순찰 멈춤 |
| `/click_patrol/undo` | Trigger | `/click_patrol` | — | 마지막 순찰점 지우기 |
| `/click_patrol/waypoint_mode` | SetBool | `/click_patrol` | — | 경유지 모드 (도착한 점을 지움) 켜기/끄기 |
| `/enable` | Empty | `/ekf_filter_node_odom` | — | EKF 켜기 |
| `/explore/enable` | SetBool | `/explore/explorer` | `/smoke_slam_handover` | 탐사 켜기/끄기 (뷰어 프론티어 탐사 · handover 가 연기 켤 때 멈춤) |
| `/explore/reset` | Trigger | `/explore/explorer` | `/map_reset` | 탐사 상태 비움 (map_reset 이 부름) |
| `/finish_trajectory` | FinishTrajectory | `/cartographer_node` | `/smoke_slam_handover` | Cartographer 궤적 끝내기 (연기 켤 때 handover) |
| `/get_trajectory_states` | GetTrajectoryStates | `/cartographer_node` | `/smoke_slam_handover` | Cartographer 궤적 상태 |
| `/global_costmap/clear_around_global_costmap` | ClearCostmapAroundRobot | `/global_costmap/global_costmap` | — | 로봇 둘레만 비우기 |
| `/global_costmap/clear_entirely_global_costmap` | ClearEntireCostmap | `/global_costmap/global_costmap` | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` `/map_reset` `/smoke_mode` | 전역 비용 지도 통째 비우기 |
| `/global_costmap/clear_except_global_costmap` | ClearCostmapExceptRegion | `/global_costmap/global_costmap` | — | 영역 밖 비우기 |
| `/global_costmap/get_costmap` | GetCostmap | `/global_costmap/global_costmap` | — | 비용 지도 받기 |
| `/is_path_valid` | IsPathValid | `/planner_server` | — | 경로가 아직 막히지 않았나 |
| `/launcher/approach_aim/cancel` | Trigger | `/launcher/approach_aim` | — | 조준 취소 |
| `/launcher/approach_aim/start` | Trigger | `/launcher/approach_aim` | — | 조준 한 바퀴 시작 (뷰어 "조준 시작") |
| `/launcher/enable` | SetBool | `/esp32_bridge` | — | 발사대 레버 켜기/끄기 (ESP32) |
| `/lifecycle_manager_map_saver/is_active` | Trigger | `/lifecycle_manager_map_saver` | — | map_saver 켜졌나 |
| `/lifecycle_manager_map_saver/manage_nodes` | ManageLifecycleNodes | `/lifecycle_manager_map_saver` | — | map_saver 시작·멈춤 |
| `/lifecycle_manager_navigation/is_active` | Trigger | `/lifecycle_manager_navigation` | — | Nav2 켜졌나 |
| `/lifecycle_manager_navigation/manage_nodes` | ManageLifecycleNodes | `/lifecycle_manager_navigation` | — | Nav2 시작·멈춤·재시작 |
| `/local_costmap/clear_around_local_costmap` | ClearCostmapAroundRobot | `/local_costmap/local_costmap` | — | 로봇 둘레만 비우기 |
| `/local_costmap/clear_entirely_local_costmap` | ClearEntireCostmap | `/local_costmap/local_costmap` | `/bt_navigator_navigate_through_poses_rclcpp_node` `/bt_navigator_navigate_to_pose_rclcpp_node` `/map_reset` `/smoke_mode` | 지역 비용 지도 통째 비우기 |
| `/local_costmap/clear_except_local_costmap` | ClearCostmapExceptRegion | `/local_costmap/local_costmap` | — | 영역 밖 비우기 |
| `/local_costmap/get_costmap` | GetCostmap | `/local_costmap/local_costmap` | — | 비용 지도 받기 |
| `/map_reset/reset` | Trigger | `/map_reset` | — | 지도 초기화: 연기 모드면 거절 → 탐사·물체 지도·순찰점 비움 → Cartographer 둘 종료(respawn) → 새 /map 대기 → costmap 비움 → epoch +1. 부르는 곳: 뷰어 "지도 초기화" |
| `/map_saver/save_map` | SaveMap | `/map_saver` | `/smoke_mode` `/smoke_slam_handover` | Nav2 지도 저장 (smoke_mode · handover 가 부름) |
| `/perception/clear_objects` | Trigger | `/perception/object_map` | `/map_reset` | 물체 지도 비우기 (map_reset 이 부름) |
| `/perception/load_objects` | Trigger | `/perception/object_map` | — | 물체 지도를 파일에서 읽기 |
| `/perception/save_objects` | Trigger | `/perception/object_map` | — | 물체 지도를 파일로 저장 |
| `/read_metrics` | ReadMetrics | `/cartographer_node` | — | Cartographer 지표 |
| `/recorder/record` | Record | `/recorder` | — | 녹화 시작/멈춤 (limo_fire_msgs/Record, 뷰어 ⏺) |
| `/reset` | Empty | `/ekf_filter_node_odom` | — | EKF 초기화 |
| `/set_pose` | SetPose | `/ekf_filter_node_odom` | — | EKF 자세 설정 |
| `/smoke_mode/clear_map` | Trigger | `/smoke_mode` | — | 연기 갱신 지도에서 초음파로 더한 칸 지우기 |
| `/smoke_mode/save_map` | Trigger | `/smoke_mode` | — | 연기 갱신 지도 저장 (map_saver 호출) |
| `/smoke_mode/set` | SetBool | `/smoke_slam_handover` | — | 연기 모드 켜기/끄기 (SLAM 중이라 smoke_slam_handover 가 받음: 탐사 멈춤 → 궤적 끝내기 → 지도 얼려 저장 → set_direct). 부르는 곳: 뷰어 연기 단추 · 시험 키트 smoke_ctl.py |
| `/smoke_mode/set_direct` | SetBool | `/smoke_mode` | `/smoke_slam_handover` | smoke_mode 노드 원래 켜기 서비스 (launch 가 이름을 옮김) — handover 만 부름 |
| `/start_scan` | Empty | `/ydlidar_ros2_driver_node` | — | 라이다 회전 시작 |
| `/start_trajectory` | StartTrajectory | `/cartographer_node` | `/smoke_slam_handover` | Cartographer 새 궤적 (연기 끌 때 handover) |
| `/stop_scan` | Empty | `/ydlidar_ros2_driver_node` | — | 라이다 멈춤 |
| `/submap_query` | SubmapQuery | `/cartographer_node` | `/cartographer_occupancy_grid_node` | 서브맵 받기 (occupancy grid 노드) |
| `/tf2_frames` | FrameGraph | `/cartographer_node` | — | Cartographer TF 그래프 |
| `/toggle` | ToggleFilterProcessing | `/ekf_filter_node_odom` | — | EKF 처리 멈춤/재개 |
| `/trajectory_query` | TrajectoryQuery | `/cartographer_node` | `/smoke_slam_handover` | Cartographer 궤적 자세 목록 |
| `/write_state` | WriteState | `/cartographer_node` | `/smoke_slam_handover` | Cartographer pbstream 저장 (handover 가 얼린 지도 저장) |

**카메라 설정 서비스 29 개** (서버 `/camera/camera`, 부르는 노드 없음 — 사람이 `ros2 service call` 로만): `/camera/get_auto_white_balance` `/camera/get_color_exposure` `/camera/get_color_gain` `/camera/get_depth_exposure` `/camera/get_depth_gain` `/camera/get_device_info` `/camera/get_ldp_status` `/camera/get_sdk_version` `/camera/get_white_balance` `/camera/save_images` `/camera/save_point_cloud` `/camera/set_auto_white_balance` `/camera/set_color_auto_exposure` `/camera/set_color_exposure` `/camera/set_color_gain` `/camera/set_color_mirror` `/camera/set_depth_auto_exposure` `/camera/set_depth_exposure` `/camera/set_depth_gain` `/camera/set_depth_mirror` `/camera/set_fan_work_mode` `/camera/set_floor_enable` `/camera/set_ir_long_exposure` `/camera/set_laser_enable` `/camera/set_ldp_enable` `/camera/set_white_balance` `/camera/switch_ir` `/camera/toggle_color` `/camera/toggle_depth`

**컨테이너 서비스**: `/app` · `/nav2_container` · `/perception_container` · `/camera/camera_container` 마다 `_container/load_node`(launch 가 부름) · `unload_node` · `list_nodes`.

**lifecycle 노드** (get_state 로 확인, 17:42): `/behavior_server` active · `/bt_navigator` active · `/controller_server` active · `/global_costmap/global_costmap` active · `/local_costmap/local_costmap` active · `/map_saver` active · `/planner_server` active · `/scan_self_filter` timeout · `/smoother_server` active · `/velocity_smoother` active · `/waypoint_follower` active


## 8. 연결 점검

### 8.1 QoS
모든 토픽의 발행·구독 쌍에서 신뢰성(구독 RELIABLE ↔ 발행 BEST_EFFORT)과 지속성(구독 TRANSIENT_LOCAL ↔ 발행 VOLATILE)을 확인했다. **불일치는 0 개다.**

### 8.2 발행자 없는 구독 (8)
| 토픽 | 받는 노드 | 판단 |
|---|---|---|
| `/clicked_point` · `/goal_pose` · `/explore/goal` | click_patrol · bt_navigator · 탐사 | 정상: 뷰어가 단추를 누를 때만 낸다(뷰어 지금 꺼짐) |
| `/set_pose` | EKF | 정상: 쓰지 않는 입력 |
| `/perception/save_objects_to` | 물체 지도 | 정상: 사람이 경로를 줄 때만 |
| `/global_costmap/footprint` · `/local_costmap/footprint` | costmap | 정상: 발자국은 파라미터로 줌 |
| `/mission/patrol_active` | smoke_slam_handover | **임무 BT 가 안 떠서 내는 쪽이 없다.** handover 는 "순찰 꺼짐"으로 본다(bt:=true 로 다시 켜면 생김) |

### 8.3 구독자 없는 발행 (56)
대부분은 뷰어나 녹화를 위한 것이라 뷰어가 꺼진 지금은 아무도 안 받는다. 뷰어가 받는 것(뷰어가 켜지면 구독자가 생기는 것): `/explore/*` 표시 9 · `/plan` · `/local_costmap/costmap` · `/patrol/route` · `/click_patrol/markers` · `/perception/detection_image/compressed` · `/perception/detection_depth` · `/perception/summary` · `/launcher/status` · `/launcher/approach_aim/*` · `/map_reset/*` · `/recorder/status` · `/thermal/*` · `/radar/targets` · `/smoke_mode/pose`·`active` · `/camera/color/image_raw/compressed`(YOLO 가 끊길 때만).
**받는 노드가 원래 없는 것**(기록·분석용): `/motor_states` · `/wheel_odometry` · `/diagnostics` · `/smoke_mode/wall_fix`·`entry_check`·`/smoke_slam_handover/state`·`status`(smoke_debug) · `/behavior_tree_log` · `/lookahead_*` · `/received_global_plan` · `/plan_smoothed` · `/unsmoothed_plan` · `/global_costmap/costmap_updates` · `/local_costmap/costmap_updates` · `/camera/color/camera_info` · `/camera/depth_filter_status` · `/camera/depth_to_color` · Cartographer 표시 4 (`/constraint_list` · `/trajectory_node_list` · `/landmark_poses_list` · `/scan_matched_points2`).

### 8.4 12 초 동안 0 장 (발행자는 있음, 29)
로봇이 서 있고 모드가 꺼져 있어서 안 나오는 것: `/cmd_vel` · `/cmd_vel_nav` · `/plan` 류 · `/lookahead_*` · `/explore/*`(탐사 idle) · `/smoke_mode/pose`·`map`·`wall_fix`·`entry_check`·`/smoke_slam_handover/map`(연기 꺼짐) · `/fire/observations`(새 관측 없음) · `/launcher/approach_aim/candidates` · `/initialpose` · costmap `_updates` · `/behavior_tree_log`.
**고장으로 보이는 것: `/radar/targets`** 하나뿐이다. ESP32 다리는 초음파·열화상을 정상으로 내고 있으니 레이더 선이나 장착 쪽 문제로 보인다(12-11 시험 계획 8 단계 "레이더 다시 달기" 전).

### 8.5 그 밖
- **`/cmd_vel` 발행자 5**: `velocity_smoother`(Nav2) · `behavior_server`(복구 동작) · `/explore/explorer` · `/launcher/approach_aim`(제자리 회전) · `/smoke_mode`(`spin_localize.enabled` 일 때만 만듦 — 지금 켜짐). 섀시는 마지막 명령을 그대로 따른다.
- **`/tf` 발행자 6**: 카메라 · cartographer_node(pose_only 라 map→odom 은 안 냄) · EKF(odom→base) · limo_fire_base · robot_state_publisher · smoke_mode(map→odom, 지도 만들기 중에도 이 노드가 냄).
- **`/initialpose`**: 지금은 smoke_mode 혼자 내고 혼자 받는다. AMCL 은 SLAM 모드라 없다. 뷰어 2D Pose Estimate 도 이 토픽에 낸다.
- **`/scan_self_filter` ×3**: 같은 이름 노드가 3 개 보이고 lifecycle `get_state` 가 시간 초과된다. 프로세스는 하나(97114)이고 `/scan` 은 10.4 Hz 로 정상이다. 이름이 겹치면 파라미터 서비스가 어느 것에 닿을지 모른다.
- **`/constraint_list` 99 MB/장**: Cartographer 가 15:34 부터 지도 하나를 이어 그려 제약이 쌓였다. 구독자가 없으면 만들지 않으니 평소엔 괜찮다. RViz Cartographer 표시나 녹화에 이 토픽을 넣으면 안 된다(recorder.yaml 에는 없음).
- **녹화 디스크**: `/recorder/status` 남은 1.81 GB, 최소 3 GB 라서 ⏺ 녹화가 바로 멈춘다. 젯슨 디스크를 비워야 녹화할 수 있다.
- **recorder.yaml 54 토픽 중 지금 없는 것**: `/amcl_pose`(SLAM 모드라 AMCL 없음). `/explore/goal` 은 발행자가 없다.

## 9. 코드에는 있는데 지금 안 도는 것

### 9.1 launch 인자 때문에 지금 안 뜬 노드 (real.launch.xml 경로)
| 노드 (패키지) | 뜨는 조건 | 코드에 있는 입출력 |
|---|---|---|
| `/mission` 임무 BT (limo_fire_bt `mission`) | `bt:=true`. 1fd7e699 부터 기본 true, 지금 launch 는 그 전 판이라 false | 발행 `/mission/events` · `/mission/patrol_active`(latched) · `/mission/overlay` · `/mission/call119`(`call119.enabled: false` 면 로그만) · `/cmd_vel`(StopRobot 등). 서비스 서버 `/mission/set_patrol` · `/mission/request_survivor_search`. 서비스 클라이언트 `/explore/enable` · `/launcher/approach_aim/start`·`cancel` · `/smoke_mode/set` · `/lifecycle_manager_navigation/is_active` · `/pump/set` · `/speaker/evacuation`. 액션 클라이언트 `/navigate_to_pose`(순찰 `patrol_nav_action`, 불 대응). 구독(트리 XML·yaml) `/perception/objects`·`detections`·`detection_image` · `/scan` · `/odom` · `/odometry/filtered` · `/imu` · `/map` · `/amcl_pose` · `/rc_state` · `/radar/targets` · `/ultrasonic/front_left` · `/camera/color/image_raw` · `/camera/depth/image_raw` · `/camera/color/camera_info` · `/launcher/state`·`status`·`reloaded` · `/explore/state` · `/patrol/route` |
| `/depth_obstacles` (limo_fire_navigation) | `nav_depth:=true`. 1fd7e699 부터 기본 true | 구독 `/scan` · 깊이 영상 · camera_info · `/smoke_mode/active`. 발행 `/depth_obstacles/points`·`mark_points`(→ Nav2 costmap 깊이 층) · `/depth_obstacles/status` |
| `/map_server` · `/amcl` · `/lifecycle_manager_localization` (nav2) | `slam:=false`(저장 지도 순찰) | `/map` · `/amcl_pose` · `/particle_cloud` · `/initialpose` 구독 등. 이때 smoke_mode 는 `amcl_pose`·`map` 을 직접 받고 `smoke_slam_handover` 는 안 뜸 |
| `/explore/object_goto` (limo_fire_navigation) | `explore:=false` 일 때만 (탐사와 같은 `/explore/goal` 을 받아 둘이 같이 몰지 않게) | 구독 `/explore/goal` · `/perception/objects` · `/map`. 발행 `/explore/goal_status`. 액션 클라이언트 `/navigate_to_pose` |
| `limo_fire_viewer` 통합 뷰어 (Rust r2r) | `viewer:=true`(기본). **17:11 종료** | 구독 viewer.yaml 의 토픽 46 개(지도·costmap·경로·스캔·물체·YOLO 영상·초음파·레이더·열화상·순찰점·탐사·조준·`/mission/overlay`·`/particle_cloud`·`/camera/depth_registered/points`(꺼 둔 칸)). 발행 `/clicked_point` · `/initialpose` · `/goal_pose` · `/explore/goal`. 서비스 클라이언트 `/explore/enable` · `/smoke_mode/set`·`save_map` · `/mission/set_patrol` · `/click_patrol/undo`·`clear`·`start`·`stop` · `/launcher/approach_aim/start`·`cancel`·`set_parameters` · `/map_reset/reset` · `/recorder/record` · `/navigate_to_pose/_action/cancel_goal` · `/map_saver/save_map`. 액션 클라이언트 `/compute_path_to_pose` |
| `limo_fire_viewer` (robot.launch.xml 쪽) | `robot.launch.xml viz:=true` | 위와 같음 (fixed_frame base_link) |

### 9.2 떠 있는 노드 안에서 설정으로 꺼진 것
| 노드 | 꺼진 것 | 설정 |
|---|---|---|
| esp32_bridge | `/radar/velocities` (표적별 속도) | `radar.publish_velocities: false` (받는 노드 없음) |
| smoke_mode | `/scan_localization` (AMCL 용 스캔) | `publish_scan_localization` — 지도 만들기에선 끔 |
| smoke_mode | `/smoke_mode/wall_fix` · `entry_check` | `debug` — 지금 **켜짐**(smoke_debug:=true) |
| object_detector | `/perception/detection_image`(원본·JPEG) | 구독자가 있을 때만 그림 |
| approach_aim | 실제로 다가가기·발사 | `motion_enabled` · `auto_fire_enabled` · `yaw_rate_drive_mode_verified` — 지금 false (15:28 판 기본값) |
| 임무 BT | 119 신고 실제 발행 | `call119.enabled: false` |
| explorer | `/cmd_vel` 대신 `/explore/cmd_debug` 에만 | `dry_run` — 지금 false(실제 주행) |

### 9.3 어느 launch 에도 없는 실행 파일 (사람이 `ros2 run` 으로)
| 실행 파일 | 하는 일 | ROS 입출력 |
|---|---|---|
| limo_fire_esp32_bridge `fake_esp32` | ESP32 흉내 (시리얼 상대, 시험용) | ROS 통신 없음(가짜 시리얼) |
| limo_fire_hardware `launcher_terminal` | 발사대 조작 터미널 (사람이 글자로: a 표적 찾기 → 조준·장전·발사, r 공 다시 넣음 확인) | 구독 `/launcher/approach_aim/state`·`status` · `/launcher/state`·`status` · `/explore/state` · `/fire/observations` · `/odometry/filtered`. 액션 클라이언트 `/launcher/launch`. 서비스 클라이언트 `/launcher/enable` · `/launcher/approach_aim/start`·`cancel` · `/explore/enable` |
| limo_fire_navigation `nav_benchmark` | Nav2·연기 모드 주행 벤치마크 | 액션 `navigate_to_pose`, 서비스 `smoke_mode/set`, 구독 `smoke_mode/status` · 정답 자세(`/sim/ground_truth` 또는 `/real/measured_pose`) |
| limo_fire_navigation `smoke_replay` | 녹화를 다시 돌려 연기 모드 위치 찾기 채점 (12-11 시험 키트 `eval_trial.sh` 가 씀) | 오프라인(bag 읽기) |
| limo_fire_navigation `spin_exact` | 정확히 한 바퀴 돌기 시험 | 발행 `/cmd_vel`, 구독 `/odometry/filtered` · `/scan` · 초음파 |
| limo_fire_explore `rec_to_bag` · `rec_diff` | 탐사 녹화 파일 → bag 변환, 두 녹화 비교 | ROS 통신 없음 |
| limo_fire_sim `scan_stats_bag` · `bag_export` · `motion_export` · `depth_stats_bag` · `intensity_stats_bag` · `sonar_stats_bag` | bag 분석·내보내기 | ROS 통신 없음 |

### 9.4 시뮬레이션 전용 (실물에서 안 씀)
- `sim.launch.xml` · `sim_robot.launch.xml`(Webots): `limo_fire_sim sonar_sim_node`(시뮬 초음파 잡음: `/sonar_sim/*` → `/ultrasonic/*`), `gt_camera`(정답 탐지·마스크 플러그인), `ground_truth_pose`(정답 자세), `/clock`.
- `src/external/webots_ros2_limo`: Webots 센서 노드가 `/scan` · `/imu` · `/odom` · `/camera/*`(컬러·깊이·IR·점구름 `/camera/depth_registered/points` 포함)를 낸다.
- 설정: `nav2_sim.yaml` · `explorer_sim.yaml` · `limo_fire_bt_sim.yaml`.

### 9.5 외부 패키지 `src/external/wego_limo_pro` (제조사 코드)
젯슨에서는 이 폴더를 `~/limo_fire_ws` 로 빌드하지 않는다. 젯슨 `~/limo_fire_ws/install` 에는 `limo_fire_*` 만 있고, 제조사 것은 `~/wego_ws` 에 따로 빌드돼 있다(Nav2 도 거기서 소스 빌드한 것이 지금 돈다).
| 패키지 | 지금 쓰나 | 내용 |
|---|---|---|
| OrbbecSDK_ROS2 (`orbbec_camera`) | **씀** (`~/wego_ws`) | 카메라 드라이버 |
| ydlidar_ros2_driver | **씀** (`~/wego_ws`) | 라이다 드라이버 |
| robot_localization | **씀** (`~/wego_ws`) | EKF |
| limo_ros2 (`limo_description` · `limo_msgs`) | `limo_msgs` 만 씀 (`/limo_status` 타입) | 섀시 드라이버는 우리 `limo_fire_base` 로 바꿈 |
| dl_ros2_application | 안 씀 | 제조사 딥러닝 예제: `yolo_object_detect`(`/yolo_bounding_boxes` · `/yolo_image`) · `trt_track_detect`·`tf_track_detect`(`/control`) · `dl_control`(`/cmd_vel`) · `emergency_stop`(`/emergency_stop`) · `take_a_picture`(`photoshoot` 서비스). bringup `dl_tracking.launch.xml` 이 이것을 띄움 |
| limo_ros2_application | 안 씀 | 제조사 예제: 차선 `detect_line`·`dl_detect_line`(`distance_y`) · `limo_control`(`cmd_vel`) · `limo_e_stop`(`e_stop`) · `detect_hump`(`slow_down`) · `move_limo` · `move_to_pose` · `rotate_absolue` · `patrol_limo`·`drive_through_pose`(Nav2 액션) · `lets_take_a_picture`(`say_kimchi` 서비스). bringup `lane_tracking.launch.xml` 이 이것을 띄움 |
| lift_ctr | 안 씀 | 리프트 (`lift_cmd` · `lift_status`) |
| wego · wego_2d_nav · wego_msgs | 안 씀 | 제조사 launch·Nav2 설정(AMCL·map_server) |

### 9.6 코드에 이름만 있고 짝이 없는 것 (어떤 launch 로 띄워도 없음)
| 이름 | 쓰는 곳 | 상태 |
|---|---|---|
| `/pump/set` (SetBool) | 임무 BT 펌프 노드 | **서버 코드가 없다** (잠정 이름) |
| `/speaker/evacuation` (SetBool) | 임무 BT 대피 방송 | **서버 코드가 없다** (잠정) |
| `/mission/call119` | 임무 BT 119 신고 | 받는 노드 없음. `call119.enabled: false` 라 기본은 로그만 |
| `/mission/events` | 임무 BT 관리자 알림 (JSON 한 줄) | 받는 노드 없음 (녹화용) |
| `/launcher/reloaded` (Empty) | 임무 BT 장전 기다림 (`WaitForReload`, 90 s) | 내는 노드 없음. 사람이 `ros2 topic pub --once /launcher/reloaded std_msgs/msg/Empty` |
| `/thermal/image_raw` | BT `IsTemperatureDropped` 기본값 | 실제 토픽은 `/thermal/image`. 다만 이 조건은 트리에서 쓰지 않는다(모델 정의만) |
| `/amcl_pose` | BT `IsLocalizationStable` · recorder.yaml · smoke_mode | SLAM 모드엔 없다. BT 는 발행자가 없으면 map→로봇 TF 갱신으로 대신 판단하게 되어 있어 문제없다 |

### 9.7 bringup 의 다른 launch
| launch | 하는 일 | 지금 |
|---|---|---|
| `robot.launch.xml` | 센서·섀시·EKF·ESP32 (real 이 include) | 씀 |
| `mapping.launch.xml` | Cartographer + map_reset (slam:=true 때) | 씀 |
| `navigation.launch.xml` | Nav2 + smoke_mode + handover (+ AMCL·depth_obstacles·object_goto 조건부) | 씀 |
| `save_map.launch.xml` | 지도 저장 (map_saver_cli) | 사람이 따로 |
| `record.launch.xml` | `ros2 bag record` 로 정해진 토픽 묶음 녹화 (시뮬 맞추기·연기 시험용) | 사람이 따로 (평소 녹화는 recorder 노드) |
| `sim.launch.xml` · `sim_robot.launch.xml` | Webots 시뮬 | 실물 아님 |
| `dl_tracking.launch.xml` · `lane_tracking.launch.xml` | 제조사 예제(9.5) | 안 씀 |
| limo_fire_hardware `real_camera_aim.launch.xml` | 카메라 + 불 관측 + 조준만 따로 | 안 씀 |
| limo_fire_explore `app.launch.xml` | 탐사(+선택: 인식·카메라·Cartographer) | 씀 (`stack:=false` · `perception:=false` · `debug:=true` · `dry_run:=false`) |

## 10. 다시 뽑기

```bash
# 젯슨에서 (launch 를 띄운 셸과 같은 환경)
export ROS_DOMAIN_ID=57; source ~/limo_fire_ws/env.sh
ros2 node list | wc -l; ros2 topic list -t; ros2 service list -t; ros2 action list -t
ros2 node info /smoke_mode              # 노드 하나의 발행·구독·서비스·액션
ros2 topic info -v /cmd_vel             # 토픽의 발행·구독 노드와 QoS
ros2 action info /navigate_to_pose      # 액션 서버·클라이언트
ros2 lifecycle get /controller_server
```
이 문서의 표는 `rclpy` 스크립트 하나로 그래프·QoS·12 초 주기·latched 마지막 값을 JSON 으로 뽑고, 코드 선언 검색 결과와 맞대어 만들었다.
