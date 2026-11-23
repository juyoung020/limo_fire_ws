-- WeGo wego/config/limo_lds_2d.lua 그대로 (2026-10-26 실물에서 지도 만들기 확인)
-- 바꾼 것 (2026-10-28, 같은 주행 녹화를 다시 돌려 비교):
--   motion_filter.max_angle 0.1° → 0.5°: 노드가 덜 생겨 루프 클로저 탐색(CPU 의 77 %)이 줄어 CPU -20 %,
--     궤적 차이 정렬 뒤 RMS 1.5~1.8 cm (같은 설정끼리 0.6 cm, 지도 한 칸 5 cm). 1° 는 -28 % · 1.4~1.5 cm
--   pose_publish_period 5 ms → 20 ms: map→odom TF 가 /tf 의 가장 많은 몫(초당 45)이라 모든 TF 구독자가 덜 깬다
-- 바꾼 것 (2026-11-23, 실물 Orin 144 % · "num_threads: 7 exceeds maximum ... 6" — 실물 bag 4 개 × 반복 재생 비교, limo_upper_keep/cpu_runs/carto):
--   trajectory_publish_period 30 ms → 0.5 s: /trajectory_node_list(궤적 전체 MarkerArray, 길수록 커짐)를 녹화·RViz 가 받으면 초당 33 번 다시 만들어 냄.
--     궤적은 노드가 생길 때만 바뀌고 녹화 분석은 마지막 장만 씀
--   백그라운드(루프 닫힘 찾기) 스레드 4 → 2, 전역 최적화 Ceres 스레드 7 → 2: 최적화 때 코어 6 개를 다 잡아(Orin 6 코어 — Ceres 가 6 으로 깎음)
--     탐사·EKF·라이다가 0.3 s 넘게 밀림. PC 재생: CPU 평균 -8 ~ -21 %, 0.1 s 창 최대 1.3 ~ 3.5 → 1.1 ~ 2.1 코어,
--     최종 궤적·지도는 같은 설정 반복끼리의 차이 안 (drive1·fuel 은 비트까지 같음)
--   안 바꾼 것: 실시간 상관 매칭 끄기(지도 1 칸 일치 0.81 ~ 0.97 로 나빠짐) · sampling_ratio 0.15(궤적 차이가 반복 차이의 4 배) · pose_publish 50 ms(CPU 차이 없음)
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 2e-2,
  trajectory_publish_period_sec = 0.5,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 8
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 0.1
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true 
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.5)

POSE_GRAPH.constraint_builder.min_score = 0.7
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

MAP_BUILDER.num_background_threads = 2
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2

-- POSE_GRAPH.optimize_every_n_nodes = 30

return options