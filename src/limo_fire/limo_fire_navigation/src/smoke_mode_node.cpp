// 연기 모드 — 연기 속에서도 동작하는 센서(바퀴 오도메트리·IMU)만으로 저장 지도 위를 움직이게 한다.
// 설계와 근거: limo_fire_navigation/README.md "연기 모드".
//
// 이 노드가 맡는 것 (평상시·연기 모드 공통으로 늘 떠 있다)
//   map → odom TF 발행 주체. AMCL 은 tf_broadcast: false 로 두고 /amcl_pose 만 낸다.
//     평상시: AMCL 자세로 map → odom 을 계산해 낸다.
//     연기:   들어갈 때의 map → odom 을 붙잡아 계속 낸다 → 위치는 odom → base_link(EKF: 바퀴 + IMU)만 따라 움직인다.
//   라이다를 쓰는 곳으로 가는 길목.
//     scan_localization (AMCL): 평상시 /scan 그대로, 연기에선 끊는다(연기 반사로 위치가 튀지 않게).
//       AMCL 이 없는 지도 만들기(publish_scan_localization false)에서는 만들지 않는다.
//     scan_obstacles (costmap): 평상시 /scan 그대로, 연기에선 저장 지도에서 광선을 쏜 가상 스캔
//       → 장애물 지도에는 저장 지도의 벽만 남고, 연기가 찍은 가짜 장애물은 지워진다.
//   연기 모드 속도 한도 (Nav2 speed_limit), 연기 속 추정 자세 + 쌓인 불확실성.
//   연기 속 위치 (smoke_localization, 기본 wall): 바퀴 + IMU(EKF) 위에 초음파 메아리를 저장 지도 벽에 맞춰 map → odom 을 조금씩 고친다.
//     초음파가 끊기거나 지도와 안 맞으면 고치기를 쉬고(바퀴 + IMU 만) 괜찮아지면 다시 고친다 (wall_health.hpp).
//   진입 전 자세 검사 (entry_check.hpp): 평상시 라이다가 저장 지도와 맞는지 주기마다 보고 통과한 자세를 기억한다.
//     들어갈 때 지금 검사가 떨어지면 good_max_age 안에 통과한 자세로 시작하고, 그것도 없으면 그대로 들어가되
//     시작 불확실성을 크게 잡고 상태(smoke_mode/status entry_uncertain)에 알린다 — 사람이 /initialpose 로 고칠 수 있다.
//   제자리 한 바퀴 시작 자세 찾기 (spin_localize.hpp): 시작 자세가 불확실하면 그 자리에서 한 바퀴 돌며(/cmd_vel) 초음파 메아리를
//     모아 저장 지도에 맞춘다. 찾으면 시작 자세를 고치고 불확실을 푼다. 도는 동안 벽 맞추기·장애물 기억은 쉰다.
//     search: global 이면 지도 전체 · 모든 방향에서 찾아(spin_localize_global) AMCL 자세 없이도 켤 수 있다 — 찾기 전엔 벽 맞추기·장애물 기억을 멈춘다.
//   갱신 지도: 초음파로 찾은 지도에 없는 장애물을 저장 지도에 더해(sonar_memory.hpp) smoke_mode/map 으로 낸다.
//     연기 모드에서 나와도 유지, smoke_mode/clear_map 으로 지움, smoke_mode/save_map 으로 원본과 다른 파일에 저장(Nav2 map_saver).
//     연기 모드 밖에서는 장애물 지도에 넣지 않는다(라이다가 본다).
//
// 켜고 끄기: 서비스 smoke_mode/set (std_srvs/SetBool). 상태는 smoke_mode/active (std_msgs/Bool, 마지막 값 유지)·
// smoke_mode/status (limo_fire_msgs/SmokeStatus: 위치 방식·벽 맞추기 쉼·더한 칸 수).
// 나올 때 지금 추정 자세를 쌓인 불확실성과 함께 /initialpose 로 AMCL 에 넘겨 다시 맞추게 한다.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <ctime>
#include <deque>
#include <filesystem>
#include <functional>
#include <future>
#include <vector>
#include <limits>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "limo_fire_msgs/msg/smoke_status.hpp"
#include "limo_fire_navigation/entry_check.hpp"
#include "limo_fire_navigation/map_raycast.hpp"
#include "limo_fire_navigation/sonar_memory.hpp"
#include "limo_fire_navigation/sonar_wall.hpp"
#include "limo_fire_navigation/spin_localize.hpp"
#include "limo_fire_navigation/wall_health.hpp"
#include "limo_fire_navigation/wall_tracker.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace limo_fire_navigation {

using std::placeholders::_1;
using std::placeholders::_2;

class SmokeModeNode : public rclcpp::Node {
 public:
  SmokeModeNode() : Node("smoke_mode") {
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_map_odom_ = declare_parameter<bool>("publish_map_odom", true);
    // 디버그 토픽(smoke_mode/wall_fix · entry_check — 받는 노드 없이 녹화·분석용)은 debug:=true 일 때만 만든다. 판단·계산은 같음
    debug_ = declare_parameter<bool>("debug", false);
    // AMCL 이 받는 scan_localization 을 낼지 — 지도 만들기(AMCL 없음)면 launch 가 false 로 (받는 노드가 없다)
    publish_scan_loc_ = declare_parameter<bool>("publish_scan_localization", true);
    tf_rate_ = declare_parameter<double>("tf_rate", 20.0);
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 1.0);

    scan_frame_ = declare_parameter<std::string>("virtual_scan.frame_id", "laser_link");
    scan_rate_ = declare_parameter<double>("virtual_scan.rate", 10.0);
    scan_angle_min_ = declare_parameter<double>("virtual_scan.angle_min", -1.91986);
    scan_angle_max_ = declare_parameter<double>("virtual_scan.angle_max", 1.91986);
    scan_angle_inc_ = declare_parameter<double>("virtual_scan.angle_increment", 0.01544);
    scan_range_min_ = declare_parameter<double>("virtual_scan.range_min", 0.05);
    scan_range_max_ = declare_parameter<double>("virtual_scan.range_max", 4.0);
    occupied_threshold_ = declare_parameter<int>("virtual_scan.occupied_threshold", 65);

    speed_limit_ = declare_parameter<double>("speed_limit", 0.13);
    xy_sigma0_ = declare_parameter<double>("drift.xy_sigma0", 0.1);
    xy_per_m_ = declare_parameter<double>("drift.xy_per_m", 0.05);
    yaw_sigma0_ = declare_parameter<double>("drift.yaw_sigma0", 0.05);
    yaw_per_rad_ = declare_parameter<double>("drift.yaw_per_rad", 0.004);
    wall_xy_per_m_ = declare_parameter<double>("drift.wall_xy_per_m", 0.03);
    if (xy_sigma0_ < 0.0 || xy_per_m_ < 0.0 || yaw_sigma0_ < 0.0 || yaw_per_rad_ < 0.0 || wall_xy_per_m_ < 0.0)
      throw std::invalid_argument("smoke_mode: drift.* 는 0 이상");

    // 연기 속 위치: hold = 들어갈 때 map → odom 을 붙잡고 바퀴 + IMU 만 따라감 · wall = 거기에 초음파 메아리를 저장 지도 벽에 맞춰 조금씩 고침.
    // 연기 모드가 꺼져 있을 때만 바꿀 수 있다.
    // 앞 초음파가 slow.distance 보다 가까우면 연기 모드 속도 한도를 slow.speed 로 (장애물을 늦게 봐 상자를 못 피함 — 2026-11-06)
    slow_topics_ = declare_parameter<std::vector<std::string>>(
        "slow.topics", {"/ultrasonic/front_left", "/ultrasonic/front_right"});
    slow_dist_ = declare_parameter<double>("slow.distance", 0.6);
    slow_speed_ = declare_parameter<double>("slow.speed", 0.05);
    // only_unmapped: 저장 지도로 보여야 할 거리와 비슷한 메아리(지도에 있는 벽)에는 감속하지 않는다 — 2026-11-20 실물 좁은 방에서 늘 감속에 걸림.
    // 지도보다 map_gap 넘게 가깝거나 always_within 보다 가까우면 감속. 메아리 자세(TF)·지도를 못 구하면 감속(안전 쪽)
    slow_only_unmapped_ = declare_parameter<bool>("slow.only_unmapped", true);
    slow_map_gap_ = declare_parameter<double>("slow.map_gap", 0.25);
    slow_always_within_ = declare_parameter<double>("slow.always_within", 0.3);
    if (slow_dist_ <= 0.0 || slow_speed_ <= 0.0 || slow_topics_.empty() || slow_map_gap_ <= 0.0 || slow_always_within_ < 0.0)
      throw std::invalid_argument("smoke_mode: slow.* 파라미터 확인");
    // wall = 최근 window 초 초음파 메아리를 저장 지도 벽에 맞춰 map → odom 을 조금씩 고친다 (sonar_wall.hpp, AMCL 안 씀)
    wall_topics_ = declare_parameter<std::vector<std::string>>(
        "wall.range_topics", {"/ultrasonic/front_left", "/ultrasonic/front_right"});
    wall_window_ = declare_parameter<double>("wall.window", 2.5);
    wall_rate_ = declare_parameter<double>("wall.rate", 2.0);
    wall_min_hits_ = declare_parameter<int>("wall.min_hits", 8);
    wall_max_hits_ = declare_parameter<int>("wall.max_hits", 80);
    wall_blend_ = declare_parameter<double>("wall.blend", 0.3);
    wall_echo_ratio_ = declare_parameter<double>("wall.echo_max_ratio", 0.95);
    wall_dist_cap_ = declare_parameter<double>("wall.dist_cap", 1.0);
    wp_.rays = declare_parameter<int>("wall.rays", wp_.rays);
    wp_.max_range = declare_parameter<double>("wall.max_range", wp_.max_range);
    wp_.gate = declare_parameter<double>("wall.gate", wp_.gate);
    wp_.sigma = declare_parameter<double>("wall.sigma", wp_.sigma);
    wp_.huber = declare_parameter<double>("wall.huber", wp_.huber);
    wp_.min_normal = declare_parameter<double>("wall.min_normal", wp_.min_normal);
    // 추정 불확실성(칼만 꼴): 들어갈 때 init, 움직이면 q_* 만큼 커지고(분산, m²/m · rad²/rad), 맞출 때마다 줄어든다
    wall_init_xy_ = declare_parameter<double>("wall.init_xy", 0.05);
    wall_init_yaw_ = declare_parameter<double>("wall.init_yaw", 0.03);
    wall_q_xy_ = declare_parameter<double>("wall.q_xy", 0.0025);
    wall_q_yaw_ = declare_parameter<double>("wall.q_yaw", 0.0004);
    wp_.max_step_xy = declare_parameter<double>("wall.max_step_xy", wp_.max_step_xy);
    wp_.max_step_yaw = declare_parameter<double>("wall.max_step_yaw", wp_.max_step_yaw);
    wp_.iterations = declare_parameter<int>("wall.iterations", wp_.iterations);
    if (wall_topics_.empty() || wall_window_ <= 0.0 || wall_rate_ <= 0.0 || wall_min_hits_ < 1 ||
        wall_max_hits_ < wall_min_hits_ || wall_blend_ <= 0.0 || wall_blend_ > 1.0 || wall_echo_ratio_ <= 0.0 ||
        wall_echo_ratio_ > 1.0 || wall_dist_cap_ <= 0.0 || wp_.rays < 1 || wp_.max_range <= 0.0 || wp_.gate <= 0.0 ||
        wp_.sigma <= 0.0 || wp_.huber <= 0.0 || wall_init_xy_ <= 0.0 || wall_init_yaw_ <= 0.0 || wall_q_xy_ < 0.0 ||
        wall_q_yaw_ < 0.0 || wp_.max_step_xy <= 0.0 ||
        wp_.max_step_yaw <= 0.0 || wp_.iterations < 1)
      throw std::invalid_argument("smoke_mode: wall.* 파라미터 확인 (blend·echo_max_ratio 는 (0, 1])");
    // 벽 맞추기 건강 검사: 초음파 끊김·지도와 안 맞음·너무 큰 고침이면 고치기를 쉰다 (wall_health.hpp)
    HealthParams hp;
    hp.enabled = declare_parameter<bool>("wall.health.enabled", hp.enabled);
    hp.stale_s = declare_parameter<double>("wall.health.stale_s", hp.stale_s);
    hp.min_inlier_ratio = declare_parameter<double>("wall.health.min_inlier_ratio", hp.min_inlier_ratio);
    hp.max_rms = declare_parameter<double>("wall.health.max_rms", hp.max_rms);
    hp.bad_ticks = declare_parameter<int>("wall.health.bad_ticks", hp.bad_ticks);
    hp.good_ticks = declare_parameter<int>("wall.health.good_ticks", hp.good_ticks);
    hp.jump_window = declare_parameter<double>("wall.health.jump_window", hp.jump_window);
    hp.max_shift_xy = declare_parameter<double>("wall.health.max_shift_xy", hp.max_shift_xy);
    hp.max_shift_yaw = declare_parameter<double>("wall.health.max_shift_yaw", hp.max_shift_yaw);
    if (hp.stale_s <= 0.0 || hp.min_inlier_ratio < 0.0 || hp.min_inlier_ratio > 1.0 || hp.max_rms <= 0.0 || hp.bad_ticks < 1 ||
        hp.good_ticks < 1 || hp.jump_window <= 0.0 || hp.max_shift_xy <= 0.0 || hp.max_shift_yaw <= 0.0)
      throw std::invalid_argument("smoke_mode: wall.health.* 파라미터 확인 (min_inlier_ratio 는 [0, 1])");
    TrackerParams tp;
    tp.window = wall_window_;
    tp.rate = wall_rate_;
    tp.min_hits = wall_min_hits_;
    tp.max_hits = wall_max_hits_;
    tp.blend = wall_blend_;
    tp.q_xy = wall_q_xy_;
    tp.q_yaw = wall_q_yaw_;
    tp.wp = wp_;
    tp.hp = hp;
    tracker_ = WallTracker(tp);
    // 진입 전 자세 검사 (entry_check.hpp): 라이다 끝점이 저장 지도 벽에 맞는지 + AMCL σ
    ep_.enabled = declare_parameter<bool>("entry_check.enabled", ep_.enabled);
    ep_.rate = declare_parameter<double>("entry_check.rate", ep_.rate);
    ep_.scan_max_age = declare_parameter<double>("entry_check.scan_max_age", ep_.scan_max_age);
    ep_.range_max = declare_parameter<double>("entry_check.range_max", ep_.range_max);
    ep_.max_points = declare_parameter<int>("entry_check.max_points", ep_.max_points);
    ep_.min_points = declare_parameter<int>("entry_check.min_points", ep_.min_points);
    ep_.inlier_dist = declare_parameter<double>("entry_check.inlier_dist", ep_.inlier_dist);
    ep_.min_inlier_ratio = declare_parameter<double>("entry_check.min_inlier_ratio", ep_.min_inlier_ratio);
    ep_.max_rms = declare_parameter<double>("entry_check.max_rms", ep_.max_rms);
    ep_.max_sigma_xy = declare_parameter<double>("entry_check.max_sigma_xy", ep_.max_sigma_xy);
    ep_.max_sigma_yaw = declare_parameter<double>("entry_check.max_sigma_yaw", ep_.max_sigma_yaw);
    ep_.good_max_age = declare_parameter<double>("entry_check.good_max_age", ep_.good_max_age);
    ep_.uncertain_init_xy = declare_parameter<double>("entry_check.uncertain_init_xy", ep_.uncertain_init_xy);
    ep_.uncertain_init_yaw = declare_parameter<double>("entry_check.uncertain_init_yaw", ep_.uncertain_init_yaw);
    ep_.align_enabled = declare_parameter<bool>("entry_check.align_enabled", ep_.align_enabled);
    ep_.align_xy = declare_parameter<double>("entry_check.align_xy", ep_.align_xy);
    ep_.align_yaw = declare_parameter<double>("entry_check.align_yaw", ep_.align_yaw);
    ep_.align_step_xy = declare_parameter<double>("entry_check.align_step_xy", ep_.align_step_xy);
    ep_.align_step_yaw = declare_parameter<double>("entry_check.align_step_yaw", ep_.align_step_yaw);
    ep_.align_min_gain = declare_parameter<double>("entry_check.align_min_gain", ep_.align_min_gain);
    if (ep_.align_xy < 0.0 || ep_.align_yaw < 0.0 || ep_.align_step_xy <= 0.0 || ep_.align_step_yaw <= 0.0 ||
        ep_.align_min_gain < 0.0)
      throw std::invalid_argument("smoke_mode: entry_check.align_* 는 0 이상 (step 은 0 보다 큼)");
    ep_.map_radius = declare_parameter<double>("entry_check.map_radius", ep_.map_radius);
    ep_.min_known_fraction = declare_parameter<double>("entry_check.min_known_fraction", ep_.min_known_fraction);
    if (ep_.rate <= 0.0 || ep_.scan_max_age <= 0.0 || ep_.range_max <= 0.0 || ep_.min_points < 1 ||
        ep_.max_points < ep_.min_points || ep_.inlier_dist <= 0.0 || ep_.min_inlier_ratio < 0.0 || ep_.min_inlier_ratio > 1.0 ||
        ep_.max_rms <= 0.0 || ep_.max_sigma_xy <= 0.0 || ep_.max_sigma_yaw <= 0.0 || ep_.good_max_age < 0.0 ||
        ep_.uncertain_init_xy <= 0.0 || ep_.uncertain_init_yaw <= 0.0 || ep_.map_radius <= 0.0 ||
        ep_.min_known_fraction < 0.0 || ep_.min_known_fraction > 1.0)
      throw std::invalid_argument("smoke_mode: entry_check.* 파라미터 확인 (min_inlier_ratio 는 [0, 1], max_points ≥ min_points)");
    entry_sxy_ = wall_init_xy_;
    entry_syaw_ = wall_init_yaw_;
    // 제자리 한 바퀴 시작 자세 찾기 (spin_localize.hpp)
    spin_enabled_ = declare_parameter<bool>("spin_localize.enabled", false);
    spin_when_ = declare_parameter<std::string>("spin_localize.when", "uncertain");
    spin_cmd_topic_ = declare_parameter<std::string>("spin_localize.cmd_vel_topic", "/cmd_vel");
    spin_speed_ = declare_parameter<double>("spin_localize.angular_speed", 0.6);
    spin_angle_ = declare_parameter<double>("spin_localize.angle", 6.6);
    spin_timeout_ = declare_parameter<double>("spin_localize.timeout", 25.0);
    spin_rate_ = declare_parameter<double>("spin_localize.rate", 20.0);
    spin_max_drift_ = declare_parameter<double>("spin_localize.max_drift", 0.15);
    spin_stop_range_ = declare_parameter<double>("spin_localize.stop_range", 0.12);
    spin_stamp_offset_ = declare_parameter<double>("spin_localize.stamp_offset", 0.09);
    spin_imu_scale_ = declare_parameter<double>("spin_localize.imu_scale", 1.0);
    sp_.search_xy = declare_parameter<double>("spin_localize.search_xy", sp_.search_xy);
    sp_.search_yaw = declare_parameter<double>("spin_localize.search_yaw", sp_.search_yaw);
    sp_.coarse_xy = declare_parameter<double>("spin_localize.coarse_xy", sp_.coarse_xy);
    sp_.coarse_yaw = declare_parameter<double>("spin_localize.coarse_yaw", sp_.coarse_yaw);
    sp_.fine_xy = declare_parameter<double>("spin_localize.fine_xy", sp_.fine_xy);
    sp_.fine_yaw = declare_parameter<double>("spin_localize.fine_yaw", sp_.fine_yaw);
    sp_.arc_points = declare_parameter<int>("spin_localize.arc_points", sp_.arc_points);
    sp_.gate = declare_parameter<double>("spin_localize.gate", sp_.gate);
    sp_.inlier_dist = declare_parameter<double>("spin_localize.inlier_dist", sp_.inlier_dist);
    sp_.max_echoes = declare_parameter<int>("spin_localize.max_echoes", sp_.max_echoes);
    sp_.min_echoes = declare_parameter<int>("spin_localize.min_echoes", sp_.min_echoes);
    sp_.min_turn = declare_parameter<double>("spin_localize.min_turn", sp_.min_turn);
    sp_.min_ratio = declare_parameter<double>("spin_localize.min_ratio", sp_.min_ratio);
    sp_.min_inlier = declare_parameter<double>("spin_localize.min_inlier", sp_.min_inlier);
    sp_.alt_xy = declare_parameter<double>("spin_localize.alt_xy", sp_.alt_xy);
    sp_.alt_yaw = declare_parameter<double>("spin_localize.alt_yaw", sp_.alt_yaw);
    spin_result_xy_ = declare_parameter<double>("spin_localize.result_xy", 0.10);
    spin_result_yaw_ = declare_parameter<double>("spin_localize.result_yaw", 0.05);
    spin_search_ = declare_parameter<std::string>("spin_localize.search", "local");
    sp_.global_yaw = declare_parameter<double>("spin_localize.global_yaw", sp_.global_yaw);
    sp_.global_echoes = declare_parameter<int>("spin_localize.global_echoes", sp_.global_echoes);
    sp_.global_depth = declare_parameter<int>("spin_localize.global_depth", sp_.global_depth);
    sp_.global_enum = declare_parameter<double>("spin_localize.global_enum", sp_.global_enum);
    sp_.global_keep = declare_parameter<int>("spin_localize.global_keep", sp_.global_keep);
    sp_.min_clear = declare_parameter<double>("spin_localize.min_clear", sp_.min_clear);
    sp_.global_max_visits = declare_parameter<int>("spin_localize.global_max_visits", static_cast<int>(sp_.global_max_visits));
    sp_.free_margin = declare_parameter<double>("spin_localize.free_margin", sp_.free_margin);
    sp_.free_start = declare_parameter<double>("spin_localize.free_start", sp_.free_start);
    if ((spin_when_ != "uncertain" && spin_when_ != "always") || spin_speed_ <= 0.0 || spin_angle_ <= 0.0 ||
        spin_timeout_ <= 0.0 || spin_rate_ <= 0.0 || spin_max_drift_ <= 0.0 || spin_stop_range_ < 0.0 ||
        sp_.search_xy < 0.0 || sp_.search_yaw < 0.0 || sp_.coarse_xy <= 0.0 || sp_.coarse_yaw <= 0.0 || sp_.fine_xy <= 0.0 ||
        sp_.fine_yaw <= 0.0 || sp_.arc_points < 1 || sp_.gate <= 0.0 || sp_.inlier_dist <= 0.0 || sp_.max_echoes < sp_.min_echoes ||
        sp_.min_echoes < 1 || sp_.min_ratio < 1.0 || sp_.min_inlier < 0.0 || sp_.min_inlier > 1.0 || sp_.alt_xy <= 0.0 ||
        sp_.alt_yaw <= 0.0 || spin_result_xy_ <= 0.0 || spin_result_yaw_ <= 0.0 || (spin_search_ != "local" && spin_search_ != "global") ||
        sp_.global_yaw < 0.0 || sp_.global_echoes < 1 || sp_.global_depth < 0 || sp_.global_enum < 1.0 || sp_.global_keep < 1 ||
        sp_.min_clear < 0.0 || sp_.free_margin < 0.0 || sp_.free_start < 0.0 || spin_imu_scale_ < 0.9 || spin_imu_scale_ > 1.1)
      throw std::invalid_argument("smoke_mode: spin_localize.* 파라미터 확인 (when 은 uncertain 또는 always, search 는 local 또는 global, min_ratio ≥ 1, imu_scale 0.9 ~ 1.1)");
    // 지도에 없는 장애물 기억 → 갱신 지도 (sonar_memory.hpp). 초음파는 앞면만 봐서 두께 depth 만큼 덧그린다
    obs_enabled_ = declare_parameter<bool>("sonar_obstacles.enabled", true);
    MemoryParams mp;
    mp.min_gap = declare_parameter<double>("sonar_obstacles.min_gap", mp.min_gap);
    mp.max_range = declare_parameter<double>("sonar_obstacles.max_range", mp.max_range);
    mp.depth = declare_parameter<double>("sonar_obstacles.depth", mp.depth);
    mp.min_hits = declare_parameter<int>("sonar_obstacles.min_hits", mp.min_hits);
    mp.carve_margin = declare_parameter<double>("sonar_obstacles.carve_margin", mp.carve_margin);
    mp.always_within = declare_parameter<double>("sonar_obstacles.always_within", mp.always_within);
    mp.rays = wp_.rays;
    // 메아리 시각의 TF 가 아직 없을 때 가장 최근 TF 를 쓸 수 있는 시각 차 (실물: 다리가 받은 시각이 EKF TF 보다 앞섬)
    echo_tf_tolerance_ = declare_parameter<double>("echo_tf_tolerance", 0.3);
    if (mp.carve_margin < 0.0 || echo_tf_tolerance_ < 0.0 || mp.always_within < 0.0)
      throw std::invalid_argument("smoke_mode: sonar_obstacles.carve_margin·always_within·echo_tf_tolerance 는 0 이상");
    if (mp.min_gap <= 0.0 || mp.max_range <= 0.0 || mp.depth < 0.0 || mp.min_hits < 1 || mp.min_hits > 255)
      throw std::invalid_argument("smoke_mode: sonar_obstacles.* 파라미터 확인");
    memory_ = ObstacleMemory(mp);
    // 갱신 지도 발행·저장: map_yaml = 지금 쓰는 저장 지도(launch 가 넣음, 저장 이름의 앞부분·원본 덮어쓰기 막기), save_dir = 저장 폴더
    map_yaml_ = declare_parameter<std::string>("updated_map.map_yaml", "");
    save_dir_ = declare_parameter<std::string>("updated_map.save_dir", "");
    map_period_ = declare_parameter<double>("updated_map.publish_period", 1.0);
    save_free_ = declare_parameter<double>("updated_map.free_thresh", 0.25);
    save_occ_ = declare_parameter<double>("updated_map.occupied_thresh", 0.65);
    save_timeout_ = declare_parameter<double>("updated_map.save_timeout", 10.0);
    if (map_period_ <= 0.0 || save_free_ <= 0.0 || save_occ_ <= save_free_ || save_occ_ >= 1.0 || save_timeout_ <= 0.0)
      throw std::invalid_argument("smoke_mode: updated_map.* 파라미터 확인 (0 < free_thresh < occupied_thresh < 1)");
    localization_ = declare_parameter<std::string>("smoke_localization", "wall");
    if (!valid_localization(localization_))
      throw std::invalid_argument("smoke_mode: smoke_localization 은 hold 또는 wall");
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto& p : ps) {
        if (p.get_name() == "speed_limit") {   // 도는 중에도 바꿈 (보고 앱 속도 단추). 앞이 가까울 때의 slow 감속은 그대로 걸린다. 다음 1 Hz 에 Nav2 로
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE && p.as_double() > 0.0) speed_limit_ = p.as_double();
          else r.successful = false, r.reason = "speed_limit 는 0 보다 큰 실수 (m/s)";
          continue;
        }
        if (p.get_name() != "smoke_localization") continue;
        const std::string v = p.get_type() == rclcpp::ParameterType::PARAMETER_STRING ? p.as_string() : "";
        if (smoke_) { r.successful = false; r.reason = "연기 모드 중에는 바꿀 수 없음"; }
        else if (!valid_localization(v)) { r.successful = false; r.reason = "hold 또는 wall"; }
        else localization_ = v;   // smoke_mode/status 에는 다음 1 Hz 에 반영
      }
      return r;
    });

    if (tf_rate_ <= 0.0 || scan_rate_ <= 0.0 || scan_angle_inc_ <= 0.0 || scan_angle_max_ <= scan_angle_min_ ||
        scan_range_max_ <= scan_range_min_ || speed_limit_ <= 0.0) {
      throw std::invalid_argument("smoke_mode: 주기·스캔 각도·거리·속도 한도 파라미터가 잘못됨");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    active_pub_ = create_publisher<std_msgs::msg::Bool>("smoke_mode/active", latched);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("smoke_mode/pose", 10);
    speed_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>("speed_limit", 10);
    initialpose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10);
    if (spin_enabled_) cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(spin_cmd_topic_, 10);
    if (publish_scan_loc_)
      scan_loc_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan_localization", rclcpp::SensorDataQoS());
    scan_obs_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan_obstacles", rclcpp::SensorDataQoS());

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(), std::bind(&SmokeModeNode::on_scan, this, _1));
    // 앞쪽 초음파 중 하나라도 slow_distance 보다 가까우면 감속 (센서마다 가까움을 따로 들고 있다가 OR)
    close_.assign(slow_topics_.size(), false);
    for (size_t k = 0; k < slow_topics_.size(); ++k) {
      slow_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
          slow_topics_[k], rclcpp::SensorDataQoS(), [this, k](sensor_msgs::msg::Range::SharedPtr m) {
            close_[k] = std::isfinite(m->range) && m->range > m->min_range && m->range < slow_dist_ && unexpected_echo(*m);
            if (spin_ == Spin::kTurning && std::isfinite(m->range) && m->range > m->min_range && m->range < spin_stop_range_)
              spin_too_close_ = true;
            const bool any = std::any_of(close_.begin(), close_.end(), [](bool c) { return c; });
            if (any != front_close_) {
              front_close_ = any;
              if (smoke_) publish_speed_limit();
            }
          }));
    }
    // 토픽마다 마지막으로 받은 시각(노드 시계) — 메아리 없음(+inf)도 받은 것. 벽 맞추기 건강 검사의 끊김 판단
    last_rx_.assign(wall_topics_.size(), std::nullopt);
    for (size_t k = 0; k < wall_topics_.size(); ++k) {
      range_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
          wall_topics_[k], rclcpp::SensorDataQoS(), [this, k](sensor_msgs::msg::Range::SharedPtr m) {
            last_rx_[k] = now();
            on_range(m);
          }));
    }
    if (debug_) {
      wall_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("smoke_mode/wall_fix", 10);
      entry_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("smoke_mode/entry_check", 10);
    }
    status_pub_ = create_publisher<limo_fire_msgs::msg::SmokeStatus>("smoke_mode/status", latched);
    smoke_map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("smoke_mode/map", latched);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).transient_local().reliable(), std::bind(&SmokeModeNode::on_map, this, _1));
    if (publish_map_odom_) {
      amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "amcl_pose", rclcpp::QoS(10), std::bind(&SmokeModeNode::on_amcl_pose, this, _1));
      // 연기 속에서 사람이 RViz 2D Pose Estimate 로 고쳐 주면 그 자리로 옮긴다 (평상시엔 AMCL 이 받는다)
      initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "initialpose", rclcpp::QoS(10), std::bind(&SmokeModeNode::on_initialpose, this, _1));
    }

    clear_local_ = create_client<nav2_msgs::srv::ClearEntireCostmap>("local_costmap/clear_entirely_local_costmap");
    clear_global_ = create_client<nav2_msgs::srv::ClearEntireCostmap>("global_costmap/clear_entirely_global_costmap");

    set_srv_ = create_service<std_srvs::srv::SetBool>(
        "smoke_mode/set", std::bind(&SmokeModeNode::on_set, this, _1, _2));
    clear_map_srv_ = create_service<std_srvs::srv::Trigger>(
        "smoke_mode/clear_map", std::bind(&SmokeModeNode::on_clear_map, this, _1, _2));
    // 저장은 map_saver 의 답을 기다려야 해서 답을 미뤄 보낸다 (콜백 안에서 기다리면 노드가 멈춘다)
    save_map_srv_ = create_service<std_srvs::srv::Trigger>(
        "smoke_mode/save_map", [this](std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> srv,
                                      std::shared_ptr<rmw_request_id_t> id,
                                      std::shared_ptr<std_srvs::srv::Trigger::Request>) { on_save_map(srv, id); });
    map_saver_ = create_client<nav2_msgs::srv::SaveMap>("map_saver/save_map");

    // 노드 시계(use_sim_time 이면 시뮬 시간)로 돈다 — 시뮬을 실시간보다 빠르게(Webots fast) 돌려도 주기가 시뮬 기준으로 같다
    const auto every = [this](double s, std::function<void()> f) { return timer_every(s, std::move(f)); };
    tf_timer_ = every(1.0 / tf_rate_, [this] { on_tf_tick(); });
    scan_timer_ = every(1.0 / scan_rate_, [this] { on_scan_tick(); });
    speed_timer_ = every(1.0, [this] {
      publish_speed_limit();
      publish_status();
    });
    wall_timer_ = every(1.0 / wall_rate_, [this] { on_wall_tick(); });
    // 갱신 지도는 바뀌었을 때만, 이 주기로 묶어 낸다 (메아리마다 내면 지도 전체를 초당 수십 번 보냄)
    map_timer_ = every(map_period_, [this] {
      if (map_dirty_) publish_smoke_map();
    });
    if (ep_.enabled) entry_timer_ = every(1.0 / ep_.rate, [this] { on_entry_tick(); });

    publish_active();
    publish_status();
    RCLCPP_INFO(get_logger(), "연기 모드 준비 (map → odom 발행: %s)", publish_map_odom_ ? "예" : "아니오, SLAM 이 냄");
  }

 private:
  // ---- 켜고 끄기 ---------------------------------------------------------------------------------
  void on_set(const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
              std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
    if (req->data == smoke_) {
      res->success = true;
      res->message = smoke_ ? "이미 연기 모드" : "이미 평상시";
      return;
    }
    if (req->data) {
      std::string why;
      if (!enter(why)) {
        res->success = false;
        res->message = why;
        RCLCPP_ERROR(get_logger(), "연기 모드 못 들어감: %s", why.c_str());
        return;
      }
    } else {
      leave();
    }
    res->success = true;
    res->message = smoke_ ? (entry_note_.empty() ? std::string("연기 모드 켬") : "연기 모드 켬 — " + entry_note_)
                          : "평상시로 돌아옴";
  }

  bool enter(std::string& why) {
    if (!publish_map_odom_) {
      why = "SLAM(지도 만들기) 중에는 연기 모드를 쓸 수 없음 — 저장 지도 위에서만";
      return false;
    }
    // 지도 전체 찾기(spin_localize.search: global)면 AMCL 자세 없이도 들어가 제자리 한 바퀴로 자세를 찾는다
    const bool global_spin = spin_enabled_ && spin_search_ == "global";
    if (!map_odom_ && !global_spin) {
      why = "아직 위치를 모름 (AMCL 자세를 한 번도 못 받음)";
      return false;
    }
    if (!grid_) {
      why = "저장 지도를 아직 못 받음";
      return false;
    }
    const auto ob = odom_base();
    if (!ob) {
      why = odom_frame_ + " → " + base_frame_ + " TF 없음";
      return false;
    }
    spin_prior_known_ = map_odom_.has_value();
    if (spin_prior_known_) {
      entry_start();   // 진입 전 자세 검사 — 떨어져도 들어간다(시작 불확실성을 키우고 알림)
    } else {
      // 사전 없음: 아무 자세(map = odom)로 두고 불확실 — 한 바퀴 돌아 지도 전체에서 찾을 때까지 벽 맞추기는 쉰다(돌기 중)
      map_odom_ = tf2::Transform::getIdentity();
      entry_uncertain_ = true;
      entry_note_ = "AMCL 자세 없이 켬 — 제자리 한 바퀴 초음파로 지도 전체에서 찾음";
      entry_sxy_ = 1.0;
      entry_syaw_ = M_PI;
      RCLCPP_WARN(get_logger(), "%s", entry_note_.c_str());
    }
    smoke_ = true;
    last_odom_base_ = *ob;
    dist_m_ = 0.0;
    dist_wall_m_ = 0.0;
    turn_rad_ = 0.0;
    // 갱신 지도(초음파로 더한 칸)는 지우지 않는다 — 앞서 연기 모드에서 찾은 장애물을 이어 쓴다. 지우기는 smoke_mode/clear_map
    wall_tried_ = wall_applied_ = 0;
    fallback_count_ = 0;
    fallback_time_ = 0.0;
    fallback_since_.reset();
    tracker_.reset(entry_sxy_, entry_syaw_, flat(*ob));   // 시작 σ: 진입 검사 결과 (entry_start)
    clear_costmaps();
    publish_active();
    publish_speed_limit();
    RCLCPP_WARN(get_logger(), "연기 모드 켬: 라이다·카메라를 쓰지 않고 %s, 속도 한도 %.2f m/s",
                localization_ == "wall" ? "바퀴 + IMU + 초음파(벽 맞추기)로 위치를 잡음" : "바퀴 + IMU 로만 움직임",
                speed_limit_);
    if (spin_enabled_ && (entry_uncertain_ || spin_when_ == "always")) spin_start(*ob);
    publish_status();
    return true;
  }

  // ---- 제자리 한 바퀴 시작 자세 찾기 (spin_localize.hpp) ------------------------------------------------
  // 돌기(kTurning): /cmd_vel 로 제자리 회전, 메아리를 모으고 odom 으로 돈 양을 센다 → 다 돌았거나 시간 초과면 멈추고
  // 풀기(kSolving): 따로 도는 스레드에서 spin_localize → 받아들이면 map → odom 을 고친다. 연기 모드를 나오거나 사람이 자세를 주면 그만둔다.
  enum class Spin { kIdle, kTurning, kSolving };
  struct SpinEcho {
    std::string frame;
    rclcpp::Time t;
    double r, fov;
  };

  void spin_start(const tf2::Transform& ob) {
    if (!dist_ || !grid_) return;
    spin_ = Spin::kTurning;
    spin_discard_ = false;
    spin_too_close_ = false;
    spin_t0_ = now();
    spin_ob0_ = ob;
    spin_last_yaw_ = tf2::getYaw(ob.getRotation());
    spin_turned_ = 0.0;
    spin_conv_yaw_ = spin_last_yaw_;
    spin_conv_turn_ = 0.0;
    spin_raw_.clear();
    spin_hits_odom_.clear();
    spin_note_prev_ = entry_note_;
    entry_note_ = (entry_note_.empty() ? std::string() : entry_note_ + " · ") + "제자리 한 바퀴 돌며 초음파로 위치 찾는 중";
    spin_timer_ = timer_every(1.0 / spin_rate_, [this] { on_spin_tick(); });
    RCLCPP_WARN(get_logger(), "시작 자세를 초음파로 찾으려고 제자리에서 한 바퀴 돎 (%.0f°, %.2f rad/s, %s)", spin_angle_ * 180 / M_PI,
                spin_speed_, spin_cmd_topic_.c_str());
  }

  void spin_send(double w) {
    geometry_msgs::msg::Twist t;
    t.angular.z = w;
    cmd_pub_->publish(t);
  }

  // 돌기를 그만둠 (연기 모드를 나옴·사람이 자세를 줌). 풀기 중이면 끝날 때 결과를 버린다
  void spin_cancel(const char* why) {
    if (spin_ == Spin::kIdle) return;
    if (spin_ == Spin::kTurning) spin_send(0.0);
    RCLCPP_WARN(get_logger(), "제자리 한 바퀴 위치 찾기 그만둠: %s", why);
    if (spin_ == Spin::kSolving) {
      spin_discard_ = true;   // 타이머는 계산이 끝날 때까지 남겨 결과를 버린다
      return;
    }
    spin_ = Spin::kIdle;
    spin_timer_->cancel();
  }

  // 모은 메아리 중 TF 가 이미 온 것(시각 + stamp_offset)을 odom 좌표 센서 자세로 바꿔 둔다 — TF 버퍼(10 s)에서 밀려나기 전에
  void spin_convert(bool all) {
    const rclcpp::Time t_now = now();
    size_t keep = 0;
    for (size_t i = 0; i < spin_raw_.size(); ++i) {
      const SpinEcho& e = spin_raw_[i];
      const rclcpp::Time te = e.t + rclcpp::Duration::from_seconds(spin_stamp_offset_);
      try {
        const auto ts = tf_buffer_->lookupTransform(odom_frame_, e.frame, te);
        const auto tb = tf_buffer_->lookupTransform(odom_frame_, base_frame_, te);
        tf2::Transform os, ob;
        tf2::fromMsg(ts.transform, os);
        tf2::fromMsg(tb.transform, ob);
        // 돈 양 고치기 (spin_scaled_base): 시작 방향에서 펼쳐 센 돈 양을 imu_scale 배로. 메아리 사이는 짧아 ±180° 안이라 순서가 바뀌어도 맞음
        const Pose2 b = flat(ob);
        spin_conv_turn_ += std::remainder(b.yaw - spin_conv_yaw_, 2 * M_PI);
        spin_conv_yaw_ = b.yaw;
        const Pose2 bs = spin_scaled_base(b, tf2::getYaw(spin_ob0_.getRotation()), spin_conv_turn_, spin_imu_scale_);
        spin_hits_odom_.push_back({compose(bs, compose(inverse(b), flat(os))), e.r, e.fov});
      } catch (const tf2::TransformException&) {
        if (!all && (t_now - te).seconds() < 1.0) spin_raw_[keep++] = e;   // 아직 TF 가 안 왔을 수 있음 — 다음에
      }
    }
    spin_raw_.resize(keep);
  }

  void on_spin_tick() {
    if (spin_ == Spin::kSolving) {
      if (spin_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
      const SpinResult r = spin_future_.get();
      spin_ = Spin::kIdle;
      spin_timer_->cancel();
      if (!spin_discard_ && smoke_) spin_finish(r);
      return;
    }
    if (spin_ != Spin::kTurning) return;
    const double el = (now() - spin_t0_).seconds();
    const auto ob = odom_base();
    const char* stop = nullptr;
    if (ob) {
      const double yaw = tf2::getYaw(ob->getRotation());
      spin_turned_ += std::fabs(std::remainder(yaw - spin_last_yaw_, 2 * M_PI));
      spin_last_yaw_ = yaw;
      if ((ob->getOrigin() - spin_ob0_.getOrigin()).length() > spin_max_drift_) stop = "제자리에서 밀림 (다른 것이 몰고 있나?)";
    }
    if (spin_too_close_) stop = "앞 초음파가 너무 가까움";
    if (!stop && spin_turned_ >= spin_angle_) stop = "";
    if (!stop && el > spin_timeout_) stop = "시간 초과 (리모컨이 오토(SWB 위)인지 확인)";
    spin_convert(false);
    if (!stop) {
      spin_send(spin_speed_);
      return;
    }
    spin_send(0.0);
    spin_convert(true);
    if (*stop) RCLCPP_WARN(get_logger(), "제자리 돌기 멈춤: %s (%.0f° 돎, %.1f s)", stop, spin_turned_ * 180 / M_PI, el);
    else RCLCPP_INFO(get_logger(), "제자리 돌기 끝: %.0f° · %.1f s · 메아리 %zu 개", spin_turned_ * 180 / M_PI, el, spin_hits_odom_.size());
    // 지금 추정(사전) map → odom 으로 메아리를 지도에 놓는다. 고침은 이 사전에 적용한다 (돌기 중엔 벽 맞추기가 쉬어 안 바뀜)
    spin_prior_ = *map_odom_;
    // 고친 돈 양으로 놓은 메아리는 시작 때 odom 틀에 맞는다. 지금 odom 은 그만큼 더 돈 것으로 알고 있으니 받아들일 때 그 차(몸 자리 둘레 회전)를 뒤에 곱한다
    spin_scale_fix_.setIdentity();
    if (ob) {
      const Pose2 b = flat(*ob);
      const double turn = spin_conv_turn_ + std::remainder(b.yaw - spin_conv_yaw_, 2 * M_PI);
      const Pose2 bs = spin_scaled_base(b, tf2::getYaw(spin_ob0_.getRotation()), turn, spin_imu_scale_);
      const Pose2 fix = compose(bs, inverse(b));
      tf2::Quaternion q;
      q.setRPY(0, 0, fix.yaw);
      spin_scale_fix_ = tf2::Transform(q, tf2::Vector3(fix.x, fix.y, 0));
    }
    const Pose2 mo = flat(spin_prior_);
    std::vector<SonarHit> hits;
    hits.reserve(spin_hits_odom_.size());
    for (const auto& h : spin_hits_odom_) {
      const Pose2 m = compose(mo, h.s);
      hits.push_back({m.x, m.y, m.yaw, h.r, h.fov});
    }
    const tf2::Vector3 c = spin_prior_ * spin_ob0_.getOrigin();
    spin_cx_ = c.x();
    spin_cy_ = c.y();
    spin_ = Spin::kSolving;
    // global: 지도 전체에서 찾고, 답이 뚜렷하지 않으면(대칭인 방) 사전이 있을 때만 지금 추정 둘레(local)로 다시 본다
    spin_future_ = std::async(std::launch::async, [f = *dist_, g = *grid_, hits = std::move(hits), cx = spin_cx_, cy = spin_cy_,
                                                   turned = spin_turned_, p = sp_, global = spin_search_ == "global",
                                                   prior = spin_prior_known_]() mutable {
      if (!global) return spin_localize(f, g, std::move(hits), cx, cy, turned, p);
      SpinResult r = spin_localize_global(f, g, hits, cx, cy, turned, p);
      if (r.accepted) {
        r.why = "지도 전체";
        return r;
      }
      if (!prior) return r;
      SpinResult l = spin_localize(f, g, std::move(hits), cx, cy, turned, p);
      l.why = l.accepted ? "지도 전체로는 " + r.why + " → 지금 추정 둘레" : "지도 전체: " + r.why + " · 둘레: " + l.why;
      return l;
    });
  }

  void spin_finish(const SpinResult& r) {
    char buf[400];
    if (!r.accepted) {
      std::snprintf(buf, sizeof(buf), "초음파 한 바퀴로 시작 자세를 못 찾음: %s (메아리 %d 개)", r.why.c_str(), r.echoes);
      if (!spin_prior_known_)
        std::snprintf(buf + std::strlen(buf), sizeof(buf) - std::strlen(buf), " — 자세를 모름: 벽 맞추기·장애물 기억 멈춤, 2D Pose Estimate 필요");
      entry_note_ = spin_note_prev_.empty() ? std::string(buf) : spin_note_prev_ + " · " + buf;
      RCLCPP_WARN(get_logger(), "%s", buf);
      publish_status();
      return;
    }
    // 지도에서 (cx, cy) 둘레로 dyaw 돌리고 (dx, dy) 옮김 → 사전 map → odom 앞에 곱한다 (진입 자세 라이다 고치기와 같은 꼴)
    tf2::Quaternion q;
    q.setRPY(0, 0, r.dyaw);
    const tf2::Transform rot(q, tf2::Vector3(0, 0, 0));
    const tf2::Transform to_c(tf2::Quaternion::getIdentity(), tf2::Vector3(spin_cx_, spin_cy_, 0));
    const tf2::Transform shift(tf2::Quaternion::getIdentity(), tf2::Vector3(r.dx, r.dy, 0));
    map_odom_ = shift * to_c * rot * to_c.inverse() * spin_prior_ * spin_scale_fix_;
    entry_sxy_ = spin_result_xy_;
    entry_syaw_ = spin_result_yaw_;
    entry_uncertain_ = false;
    spin_prior_known_ = true;
    dist_m_ = dist_wall_m_ = turn_rad_ = 0.0;   // 불확실성을 찾은 자세에서 새로 센다
    if (const auto ob = odom_base()) tracker_.reset(entry_sxy_, entry_syaw_, flat(*ob));
    std::snprintf(buf, sizeof(buf), "초음파 한 바퀴로 시작 자세 고침%s%s%s (%.2f m · %.1f° 옮김, 맞음 %.0f %%, 뚜렷함 %.2f, 메아리 %d 개)",
                  r.why.empty() ? "" : " [", r.why.c_str(), r.why.empty() ? "" : "]", std::hypot(r.dx, r.dy), r.dyaw * 180 / M_PI,
                  100 * r.inlier, r.ratio, r.echoes);
    entry_note_ = buf;
    RCLCPP_WARN(get_logger(), "%s", buf);
    publish_status();
  }

  // ---- 진입 전 자세 검사 (entry_check.hpp) ----------------------------------------------------------
  struct EntryResult {
    EntryReason reason = EntryReason::kNoScan;
    ScanFit fit;
    double sxy = 0.0, syaw = 0.0;
    std::vector<std::pair<double, double>> pts;   // 검사에 쓴 끝점 (지도 좌표) — 진입 자세 고치기가 다시 씀
    double cx = 0.0, cy = 0.0;                    // 그때 라이다 자리 (지도) — 고치기의 회전 중심
  };

  // 마지막 라이다 스캔 끝점을 map_odom 으로 지도에 놓고 벽에 맞는지 본다 (+ 마지막 평상시 자세 σ)
  EntryResult entry_check(const tf2::Transform& map_odom) {
    EntryResult r;
    r.sxy = last_sxy_;
    r.syaw = last_syaw_;
    bool scan_ok = false;
    if (last_scan_ && dist_ && (now() - last_scan_rx_).seconds() <= ep_.scan_max_age) {
      const auto& s = *last_scan_;
      const rclcpp::Time t(s.header.stamp, get_clock()->get_clock_type());
      if (const auto ol = odom_frame_at(s.header.frame_id, t, "라이다", "진입 검사 못 함")) {
        scan_ok = true;
        const tf2::Transform ml = map_odom * *ol;
        const double rmax = std::min(static_cast<double>(s.range_max), ep_.range_max);
        std::vector<std::pair<double, double>> all;
        all.reserve(s.ranges.size());
        for (size_t i = 0; i < s.ranges.size(); ++i) {
          const double d = s.ranges[i];
          if (!std::isfinite(d) || d < s.range_min || d > rmax) continue;
          const double a = s.angle_min + static_cast<double>(i) * s.angle_increment;
          const tf2::Vector3 p = ml * tf2::Vector3(d * std::cos(a), d * std::sin(a), 0.0);
          all.emplace_back(p.x(), p.y());
        }
        // max_points 보다 많으면 고르게 솎는다
        const size_t n = all.size(), keep = std::min(n, static_cast<size_t>(ep_.max_points));
        std::vector<std::pair<double, double>> pts;
        pts.reserve(keep);
        for (size_t i = 0; i < keep; ++i) pts.push_back(all[i * n / keep]);
        r.fit = scan_fit(*dist_, pts, ep_.inlier_dist);
        r.pts = std::move(pts);
        r.cx = ml.getOrigin().x();
        r.cy = ml.getOrigin().y();
      }
    }
    r.reason = judge_entry(scan_ok, r.fit, r.sxy, r.syaw, ep_);
    return r;
  }

  // 기록용: [지도 안 끝점, 맞는 점, 맞는 비율, 맞는 점 rms, σxy, σyaw, 통과(1/0), 까닭 번호(EntryReason), 연기 진입 순간(1/0)]
  void publish_entry(const EntryResult& r, bool at_enter) {
    if (!entry_pub_) return;   // debug:=false
    std_msgs::msg::Float64MultiArray m;
    m.data = {static_cast<double>(r.fit.points), static_cast<double>(r.fit.inliers), r.fit.ratio, r.fit.rms, r.sxy, r.syaw,
              r.reason == EntryReason::kOk ? 1.0 : 0.0, static_cast<double>(static_cast<int>(r.reason)), at_enter ? 1.0 : 0.0};
    entry_pub_->publish(m);
  }

  std::string entry_detail(const EntryResult& r) const {
    char buf[160];
    switch (r.reason) {
      case EntryReason::kMismatch:
      case EntryReason::kFewPoints:
        std::snprintf(buf, sizeof(buf), "%s — 점 %d 개 중 맞음 %.0f %%, rms %.3f m", entry_text(r.reason), r.fit.points,
                      100.0 * r.fit.ratio, r.fit.rms);
        return buf;
      case EntryReason::kUncertain:
        std::snprintf(buf, sizeof(buf), "%s — σ %.2f m · %.1f°", entry_text(r.reason), r.sxy, r.syaw * 180.0 / M_PI);
        return buf;
      case EntryReason::kOk:
        std::snprintf(buf, sizeof(buf), "%s — 라이다 점 %.0f %% 맞음", entry_text(r.reason), 100.0 * r.fit.ratio);
        return buf;
      default:
        return entry_text(r.reason);
    }
  }

  // 평상시 주기 검사: 통과한 자세(map → odom)를 기억해 두고, 통과 ↔ 실패가 바뀌면 알린다.
  // 빨리 돌 때는 매 틱 오갈 수 있어(2026-11-24 실물 녹화 재생) 로그는 10 s 에 한 번 넘지 않게 하고 그때의 상태를 적는다 — 매 틱 값은 entry_check 토픽에
  void on_entry_tick() {
    if (smoke_ || !map_odom_ || !dist_) return;
    const EntryResult r = entry_check(*map_odom_);
    publish_entry(r, false);
    const bool ok = r.reason == EntryReason::kOk;
    const rclcpp::Time t = now();
    if (ok) last_good_ = GoodPose{t, *map_odom_, r.sxy, r.syaw};
    if (last_entry_ok_ && *last_entry_ok_ == ok) return;
    if (last_entry_log_ && (t - *last_entry_log_).seconds() < 10.0) return;
    if (ok) RCLCPP_INFO(get_logger(), "진입 전 자세 검사 통과: %s", entry_detail(r).c_str());
    else RCLCPP_WARN(get_logger(), "진입 전 자세 검사 실패: %s (지금 켜면 최근 통과 자세로, 없으면 '시작 자세 불확실'로 들어감)",
                     entry_detail(r).c_str());
    last_entry_ok_ = ok;
    last_entry_log_ = t;
  }

  // 들어가는 순간: 지금 검사 → 실패면 good_max_age 안의 통과 자세 → 그것도 없으면 그대로 두고 시작 불확실성을 키운다.
  // 시작 σ 는 벽 맞추기 사전(tracker_.reset)과 추정 자세 공분산(estimate) 둘 다에 쓴다
  void entry_start() {
    entry_pose_start();
    map_wall_check();
  }

  // 지금 추정 자리 둘레 map_radius 안 지도가 거의 비어 있으면 알린다 (초음파가 맞출 벽이 없어 바퀴 + IMU 로만 감). 거부는 안 함
  void map_wall_check() {
    if (!grid_ || !map_odom_) return;
    const auto ob = odom_base();
    if (!ob) return;
    const tf2::Transform mb = *map_odom_ * *ob;
    const double f = known_fraction(*grid_, mb.getOrigin().x(), mb.getOrigin().y(), ep_.map_radius);
    if (f >= ep_.min_known_fraction) return;
    char buf[200];
    std::snprintf(buf, sizeof(buf), "지도가 거의 비어 있음 (%.0f m 안 %.0f %% 만 채워짐) — 초음파로 위치를 못 고침, 지도를 먼저 만들어 저장하세요",
                  ep_.map_radius, 100.0 * f);
    entry_note_ = entry_note_.empty() ? std::string(buf) : entry_note_ + " · " + buf;
    RCLCPP_WARN(get_logger(), "%s", buf);
  }

  void entry_pose_start() {
    entry_uncertain_ = false;
    entry_note_.clear();
    entry_sxy_ = wall_init_xy_;
    entry_syaw_ = wall_init_yaw_;
    if (!ep_.enabled) return;
    const EntryResult r = entry_check(*map_odom_);
    publish_entry(r, true);
    if (r.reason == EntryReason::kOk) {
      entry_sxy_ = std::max(wall_init_xy_, r.sxy);
      entry_syaw_ = std::max(wall_init_yaw_, r.syaw);
      entry_note_ = "시작 자세 확인 (" + entry_detail(r) + ")";
      RCLCPP_INFO(get_logger(), "%s", entry_note_.c_str());
      return;
    }
    // 안 맞으면 연기 직전 마지막 라이다 스캔을 지도에 맞춰 시작 자세를 고쳐 본다 (±align_xy · ±align_yaw).
    // 2026-11-27 실물: AMCL 이 아직 못 잡은 채(맞음 30 %) 켜서 0.3 m · 21° 틀린 채 시작 — 사람이 7 번 손으로 고침
    if (r.reason == EntryReason::kMismatch && ep_.align_enabled && !r.pts.empty()) {
      const Align a = align_scan(*dist_, r.pts, r.cx, r.cy, ep_.align_xy, ep_.align_yaw, ep_.align_step_xy,
                                 ep_.align_step_yaw, ep_.inlier_dist);
      if (a.fit.points >= ep_.min_points && a.fit.ratio >= ep_.min_inlier_ratio && a.fit.rms <= ep_.max_rms &&
          a.fit.ratio - r.fit.ratio >= ep_.align_min_gain) {
        // 지도에서 (cx, cy) 둘레로 dyaw 돌리고 (dx, dy) 옮김 → map → odom 앞에 곱한다
        tf2::Quaternion q;
        q.setRPY(0, 0, a.dyaw);
        const tf2::Transform rot(q, tf2::Vector3(0, 0, 0));
        const tf2::Transform to_c(tf2::Quaternion::getIdentity(), tf2::Vector3(r.cx, r.cy, 0));
        const tf2::Transform shift(tf2::Quaternion::getIdentity(), tf2::Vector3(a.dx, a.dy, 0));
        map_odom_ = shift * to_c * rot * to_c.inverse() * *map_odom_;
        char buf[200];
        std::snprintf(buf, sizeof(buf), "라이다로 시작 자세 고침 (%.2f m · %.1f° 옮김, 맞음 %.0f → %.0f %%)",
                      std::hypot(a.dx, a.dy), a.dyaw * 180.0 / M_PI, 100.0 * r.fit.ratio, 100.0 * a.fit.ratio);
        entry_note_ = buf;
        RCLCPP_WARN(get_logger(), "%s", buf);
        publish_entry(entry_check(*map_odom_), true);
        return;
      }
      RCLCPP_WARN(get_logger(), "라이다로 시작 자세를 고치지 못함 (맞음 %.0f → 가장 좋은 자리 %.0f %%)", 100.0 * r.fit.ratio,
                  100.0 * a.fit.ratio);
    }
    const double age = last_good_ ? (now() - last_good_->t).seconds() : -1.0;
    if (last_good_ && age <= ep_.good_max_age) {
      map_odom_ = last_good_->map_odom;   // 그 뒤 움직임은 odom → base(바퀴 + IMU)가 이어 준다
      entry_sxy_ = std::max(wall_init_xy_, last_good_->sxy);
      entry_syaw_ = std::max(wall_init_yaw_, last_good_->syaw);
      char buf[64];
      std::snprintf(buf, sizeof(buf), "%.1f s 전 확인한 자세로 시작", age);
      entry_note_ = std::string(buf) + " (지금은 " + entry_detail(r) + ")";
      RCLCPP_WARN(get_logger(), "%s", entry_note_.c_str());
      return;
    }
    entry_uncertain_ = true;
    entry_sxy_ = ep_.uncertain_init_xy;
    entry_syaw_ = ep_.uncertain_init_yaw;
    entry_note_ = "시작 자세 불확실: " + entry_detail(r) + " — RViz 2D Pose Estimate 로 고쳐 주세요";
    RCLCPP_WARN(get_logger(), "%s", entry_note_.c_str());
  }

  void leave() {
    // 지금 추정 자세를 쌓인 불확실성과 함께 AMCL 에 넘긴다. AMCL 은 다시 들어오는 스캔으로 이 근처에서 맞춘다.
    // 상태를 먼저 내린다: 이 노드도 /initialpose 를 받으므로(연기 속 사람 보정용) 자기 메시지를 사람 보정으로 받지 않게
    spin_cancel("연기 모드를 나옴");
    const auto est = estimate(now());
    smoke_ = false;
    if (est) initialpose_pub_->publish(*est);
    if (localization_ == "wall") {
      if (fallback_since_) fallback_time_ += (now() - *fallback_since_).seconds();
      fallback_since_.reset();
      RCLCPP_INFO(get_logger(), "연기 속 초음파 벽 맞추기: %d 번 중 %d 번 고침, 쉼 %d 번 · %.1f s", wall_tried_, wall_applied_,
                  fallback_count_, fallback_time_);
    }
    if (obs_enabled_)
      RCLCPP_INFO(get_logger(), "초음파로 저장 지도에 더한 칸 %d 개 (smoke_mode/map 에 남김, 지우기는 smoke_mode/clear_map)",
                  memory_.cells());
    last_entry_ok_.reset();   // 평상시 검사 결과를 다시 알리게
    last_entry_log_.reset();
    last_good_.reset();       // 연기 전 통과 자세는 이제 안 씀
    clear_costmaps();
    publish_active();
    publish_speed_limit();
    publish_status();
    RCLCPP_WARN(get_logger(), "평상시로 돌아옴: 연기 속 이동 %.1f m · 회전 %.1f rad, 추정 자세를 AMCL 에 넘김", dist_m_,
                turn_rad_);
  }

  // ---- 위치 ----------------------------------------------------------------------------------------
  void on_amcl_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    // 연기 속에서는 스캔을 끊어 AMCL 이 새 자세를 내지 않지만, 혹시 와도 쓰지 않는다
    if (smoke_) return;
    if (set_map_pose(*msg, rclcpp::Time(msg->header.stamp))) {
      const auto& c = msg->pose.covariance;
      last_sxy_ = std::sqrt(std::max(0.0, 0.5 * (c[0] + c[7])));
      last_syaw_ = std::sqrt(std::max(0.0, c[35]));
    }
  }

  void on_initialpose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    if (!smoke_) return;
    if (set_map_pose(*msg, rclcpp::Time(0, 0, get_clock()->get_clock_type()))) {
      spin_cancel("사람이 자세를 줌");
      dist_m_ = 0.0;
      dist_wall_m_ = 0.0;
      turn_rad_ = 0.0;
      // 사람이 준 자세는 정확하다고 본다(σ = wall.init). 공분산만큼 덜 믿게 해 보았으나(σ 0.5 m · 15°) 시연장 덕트호스 시뮬에서
      // 12° 틀린 자세를 준 3 판 중 2 판이 나란한 다른 호스에 맞춰 2 m 넘게 끌려가 되돌림(2026-11-26, benchmarks 결과 13) — 자세는 정확히 줄 것
      entry_sxy_ = wall_init_xy_;
      entry_syaw_ = wall_init_yaw_;
      if (entry_uncertain_) entry_note_ = "사람이 시작 자세를 고침";
      spin_prior_known_ = true;
      entry_uncertain_ = false;
      tracker_.reset_cov(entry_sxy_, entry_syaw_);
      publish_status();
      RCLCPP_INFO(get_logger(), "연기 모드: 사람이 준 자세로 옮김, 쌓인 불확실성 초기화");
    }
  }

  // map 에서 본 base_link 자세 → map → odom = map_T_base · (odom_T_base)⁻¹ (같은 시각의 odom_T_base)
  bool set_map_pose(const geometry_msgs::msg::PoseWithCovarianceStamped& msg, const rclcpp::Time& stamp) {
    if (msg.header.frame_id != global_frame_) {
      RCLCPP_WARN(get_logger(), "자세 frame '%s' 가 '%s' 가 아니라 버림", msg.header.frame_id.c_str(),
                  global_frame_.c_str());
      return false;
    }
    tf2::Transform map_base;
    tf2::fromMsg(msg.pose.pose, map_base);
    geometry_msgs::msg::TransformStamped ob;
    try {
      ob = tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp, rclcpp::Duration::from_seconds(0.2));
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "자세 시각의 odom → base TF 없음: %s", e.what());
      return false;
    }
    tf2::Transform odom_base;
    tf2::fromMsg(ob.transform, odom_base);
    map_odom_ = map_base * odom_base.inverse();
    return true;
  }

  // ---- 초음파 벽 맞추기 (wall) ----------------------------------------------------------------------
  static bool valid_localization(const std::string& v) { return v == "hold" || v == "wall"; }

  // 메아리 하나를 그 시각 odom 에서 본 센서 자세와 함께 모은다. 메아리 없음(최대 거리 근처)은 버린다 — 비스듬한 벽은 메아리를 잃어 정보가 아니다
  void on_range(const sensor_msgs::msg::Range::SharedPtr m) {
    const bool want_wall = localization_ == "wall", want_obs = obs_enabled_ && memory_.ready() && map_odom_ && spin_prior_known_;
    if (!smoke_ || (!want_wall && !want_obs && spin_ != Spin::kTurning)) return;
    const double r = m->range;
    if (!std::isfinite(r) || r <= m->min_range || r >= wall_echo_ratio_ * m->max_range) return;
    const rclcpp::Time t(m->header.stamp, get_clock()->get_clock_type());
    // 한 바퀴 도는 동안은 모으기만 한다 — 틀린 시작 자세로 벽 맞추기·장애물 기억을 하면 엉뚱한 칸이 생긴다
    if (spin_ == Spin::kTurning) {
      spin_raw_.push_back({m->header.frame_id, t, r, m->field_of_view});
      return;
    }
    if (spin_ == Spin::kSolving) return;
    const auto sensor = odom_sensor(*m, "버림");
    if (!sensor) return;
    const tf2::Transform& os = *sensor;
    if (want_obs) {
      const tf2::Transform ms = *map_odom_ * os;
      if (memory_.add_echo(ms.getOrigin().x(), ms.getOrigin().y(), tf2::getYaw(ms.getRotation()), r, m->field_of_view))
        map_dirty_ = true;
    }
    if (want_wall) tracker_.add_echo(t.seconds(), flat(os), r, m->field_of_view);
  }

  // 벽 맞추기 토픽 중 하나라도 stale_s 안에 왔나
  bool sonar_fresh(const rclcpp::Time& t) const {
    return std::any_of(last_rx_.begin(), last_rx_.end(), [&](const std::optional<rclcpp::Time>& r) {
      return r && (t - *r).seconds() <= tracker_.health().params().stale_s;
    });
  }

  // 메아리 시각의 odom → 센서 자세. 실물: ESP32 다리가 받은 시각으로 찍어 TF(EKF)보다 조금 앞설 수 있다 → 그 시각 TF 가 아직 없으면
  // 가장 최근 TF 를, 둘의 차가 echo_tf_tolerance 안일 때만 쓴다 (2026-11-20 실물에서 메아리를 전부 버려 벽을 못 봤다)
  // on_fail: 못 구했을 때 부르는 쪽이 하는 일 (로그용 — 장애물 기억은 "버림", 감속은 "감속(안전 쪽)")
  std::optional<tf2::Transform> odom_sensor(const sensor_msgs::msg::Range& m, const char* on_fail) {
    return odom_frame_at(m.header.frame_id, rclcpp::Time(m.header.stamp, get_clock()->get_clock_type()), "초음파", on_fail);
  }

  // 시각 t 의 odom → frame. 그 시각 TF 가 아직 없으면 가장 최근 TF 를 echo_tf_tolerance 안일 때만 (what: 로그의 센서 이름)
  std::optional<tf2::Transform> odom_frame_at(const std::string& frame, const rclcpp::Time& t, const char* what,
                                              const char* on_fail) {
    geometry_msgs::msg::TransformStamped ts;
    try {
      ts = tf_buffer_->lookupTransform(odom_frame_, frame, t, rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException&) {
      try {
        ts = tf_buffer_->lookupTransform(odom_frame_, frame, tf2::TimePointZero);
        const double lag = std::fabs((t - rclcpp::Time(ts.header.stamp, get_clock()->get_clock_type())).seconds());
        if (lag > echo_tf_tolerance_) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s: odom → %s TF 가 측정 시각과 %.2f s 차, %s", what,
                               frame.c_str(), lag, on_fail);
          return std::nullopt;
        }
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s: odom → %s TF 없음, %s: %s", what, frame.c_str(),
                             on_fail, e.what());
        return std::nullopt;
      }
    }
    tf2::Transform os;
    tf2::fromMsg(ts.transform, os);
    return os;
  }

  // 감속할 메아리인가 (slow.only_unmapped): 지도에 있는 벽이면 아니다. 연기 모드 밖·지도/자세를 모르면 그렇다고 본다(안전 쪽)
  bool unexpected_echo(const sensor_msgs::msg::Range& m) {
    if (!slow_only_unmapped_ || !smoke_ || !grid_ || !map_odom_) return true;
    const double r = m.range;
    if (r < slow_always_within_) return true;
    const auto os = odom_sensor(m, "감속(안전 쪽)");
    if (!os) return true;
    const tf2::Transform ms = *map_odom_ * *os;
    const double r_exp = expected_range(*grid_, ms.getOrigin().x(), ms.getOrigin().y(), tf2::getYaw(ms.getRotation()),
                                        m.field_of_view, wp_.rays, r + slow_map_gap_ + 0.1);
    return r_exp - r > slow_map_gap_;
  }

  void on_wall_tick() {
    if (!smoke_ || localization_ != "wall" || !dist_ || !grid_ || !map_odom_ || spin_ != Spin::kIdle || !spin_prior_known_) return;
    const rclcpp::Time t = now();
    tracker_.set_map(&*grid_, &*dist_);
    const auto ob = odom_base();
    Pose2 mo = flat(*map_odom_);
    const auto t0 = std::chrono::steady_clock::now();
    const TrackerTick k = tracker_.tick(t.seconds(), sonar_fresh(t), ob ? std::optional<Pose2>(flat(*ob)) : std::nullopt, mo);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    judge(k.verdict);
    if (!k.ran) return;
    if (ms > 500.0 / wall_rate_)   // 주기의 절반을 넘으면 TF·가상 스캔이 밀린다
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "초음파 벽 맞추기가 느림: 메아리 %d 개 %.0f ms", k.tick.collected, ms);
    ++wall_tried_;
    const WallResult& m = k.m;
    // 기록용(debug:=true 일 때만): [쓴 메아리, 모은 메아리, 고치기 전 rms, 후 rms, dx, dy, dyaw, 고쳤나(1/0), 정보 작은 고윳값,
    //          사전 σxy, 사전 σyaw, 쉬는 중(1/0)]. dx·dy·dyaw 는 blend 곱하기 전
    if (wall_pub_) {
      std_msgs::msg::Float64MultiArray rec;
      rec.data = {static_cast<double>(m.used), static_cast<double>(k.tick.collected), m.rms0, m.rms, m.dx, m.dy, m.dyaw,
                  k.verdict.apply ? 1.0 : 0.0, m.info_min, k.prior_xy, k.prior_yaw, tracker_.health().fallback() ? 1.0 : 0.0};
      wall_pub_->publish(rec);
    }
    if (!k.verdict.apply) return;
    tf2::Quaternion q;
    q.setRPY(0, 0, mo.yaw);
    map_odom_ = tf2::Transform(q, tf2::Vector3(mo.x, mo.y, 0));
    ++wall_applied_;
  }

  // 쉼 ↔ 고침이 바뀌면 알리고 쉰 횟수·시간을 센다
  void judge(const HealthVerdict& v) {
    if (!v.changed) return;
    const rclcpp::Time t = now();
    if (tracker_.health().fallback()) {
      ++fallback_count_;
      fallback_since_ = t;
      RCLCPP_WARN(get_logger(), "초음파 벽 맞추기 쉼 (%s): 바퀴 + IMU 만으로 움직임", health_text(tracker_.health().reason()));
    } else {
      if (fallback_since_) fallback_time_ += (t - *fallback_since_).seconds();
      fallback_since_.reset();
      RCLCPP_INFO(get_logger(), "초음파 벽 맞추기 다시 함");
    }
    publish_status();
  }

  static Pose2 flat(const tf2::Transform& t) { return {t.getOrigin().x(), t.getOrigin().y(), tf2::getYaw(t.getRotation())}; }

  std::optional<tf2::Transform> odom_base() {
    try {
      const auto t = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
      tf2::Transform out;
      tf2::fromMsg(t.transform, out);
      return out;
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  void on_tf_tick() {
    if (!publish_map_odom_ || !map_odom_) return;
    geometry_msgs::msg::TransformStamped t;
    // AMCL 과 같이 앞날짜로 낸다: 받는 쪽이 조금 늦은 시각을 물어도 찾게
    t.header.stamp = now() + rclcpp::Duration::from_seconds(transform_tolerance_);
    t.header.frame_id = global_frame_;
    t.child_frame_id = odom_frame_;
    t.transform = tf2::toMsg(*map_odom_);
    tf_broadcaster_->sendTransform(t);

    if (!smoke_) return;
    // 연기 속 이동량을 쌓아 불확실성을 키운다
    if (const auto ob = odom_base()) {
      const tf2::Transform d = last_odom_base_.inverse() * *ob;
      const double step = std::hypot(d.getOrigin().x(), d.getOrigin().y());
      dist_m_ += step;
      if (localization_ == "wall" && !tracker_.health().fallback()) dist_wall_m_ += step;   // 벽 맞추기가 고치는 동안 간 거리
      turn_rad_ += std::fabs(tf2::getYaw(d.getRotation()));
      last_odom_base_ = *ob;
    }
    if (const auto est = estimate(now())) pose_pub_->publish(*est);
  }

  // 연기 속 추정 자세: 붙잡은 map → odom · 지금 odom → base. 공분산은 이동·회전에 비례해 커진다 (계수는 실물 녹화로 맞춤, config drift)
  // 벽 맞추기가 고치는 동안 간 거리는 wall_xy_per_m, 쉬거나 hold 로 간 거리는 xy_per_m 로 센다
  std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> estimate(const rclcpp::Time& stamp) {
    if (!map_odom_) return std::nullopt;
    const auto ob = odom_base();
    if (!ob) return std::nullopt;
    const tf2::Transform map_base = *map_odom_ * *ob;
    geometry_msgs::msg::PoseWithCovarianceStamped p;
    p.header.stamp = stamp;
    p.header.frame_id = global_frame_;
    tf2::toMsg(map_base, p.pose.pose);
    const double sxy =
        std::max(xy_sigma0_, entry_sxy_) + wall_xy_per_m_ * dist_wall_m_ + xy_per_m_ * (dist_m_ - dist_wall_m_);
    const double syaw = std::max(yaw_sigma0_, entry_syaw_) + yaw_per_rad_ * turn_rad_;
    p.pose.covariance[0] = sxy * sxy;     // x
    p.pose.covariance[7] = sxy * sxy;     // y
    p.pose.covariance[35] = syaw * syaw;  // yaw
    return p;
  }

  // ---- 라이다 길목 ---------------------------------------------------------------------------------
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    if (smoke_) return;  // 연기 속 라이다는 쓰지 않는다. 장애물 지도에는 on_scan_tick 의 가상 스캔이 간다
    last_scan_ = msg;   // 진입 전 자세 검사용 (평상시 것만)
    last_scan_rx_ = now();
    if (scan_loc_pub_) scan_loc_pub_->publish(*msg);
    scan_obs_pub_->publish(*msg);
  }

  void on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    Grid g;
    g.width = static_cast<int>(msg->info.width);
    g.height = static_cast<int>(msg->info.height);
    g.resolution = msg->info.resolution;
    g.origin_x = msg->info.origin.position.x;
    g.origin_y = msg->info.origin.position.y;
    g.origin_yaw = tf2::getYaw(msg->info.origin.orientation);
    g.data = msg->data;
    g.occupied_threshold = occupied_threshold_;
    // 같은 저장 지도를 다시 받으면(map_server 다시 냄) 갱신 지도를 이어 쓰고, 다른 지도면 새로 시작한다
    const bool same = memory_.ready() && same_map(memory_.base(), g);
    if (!same) {
      // 저장 지도 모드에서 돌아가는 중에 크기가 다른 지도가 오면 지도를 내는 곳이 둘일 수 있다(2026-11-27 실물: launch 를 두 벌 띄워
      // 둘째 map_server 의 lab_1126 을 받아, 평상시 AMCL 지도와 달라진 채 진입 검사가 맞음 32 ~ 35 % 로 계속 떨어짐). 지도 만들기 중엔 지도가 늘 바뀌므로 안 봄
      if (memory_.ready() && publish_map_odom_ &&
          (memory_.base().width != g.width || memory_.base().height != g.height))
        RCLCPP_WARN(get_logger(),
                    "돌아가는 중에 다른 저장 지도가 옴 (%d × %d → %d × %d) — /map 을 내는 노드가 둘(launch 두 벌?)이면 AMCL 지도와 달라져 "
                    "연기 모드 위치가 틀어짐. ros2 topic info /map 으로 발행자 수 확인",
                    memory_.base().width, memory_.base().height, g.width, g.height);
      if (memory_.cells() > 0)
        RCLCPP_WARN(get_logger(), "다른 저장 지도를 받아 초음파로 더한 칸 %d 개를 버림 (저장하려면 바꾸기 전에 smoke_mode/save_map)",
                    memory_.cells());
      memory_.reset(g);
      map_info_ = msg->info;
      map_dirty_ = true;
    }
    grid_ = std::move(g);
    dist_ = make_dist_field(*grid_, wall_dist_cap_);
    RCLCPP_INFO(get_logger(), "저장 지도 받음 %d × %d, %.2f m/칸%s", grid_->width, grid_->height, grid_->resolution,
                same ? " (같은 지도, 갱신 지도 이어 씀)" : "");
    publish_smoke_map();
  }

  // ---- 갱신 지도 (저장 지도 + 초음파로 찾은 장애물) -------------------------------------------------------
  void publish_smoke_map() {
    if (!memory_.ready()) return;
    nav_msgs::msg::OccupancyGrid m;
    m.header.stamp = now();
    m.header.frame_id = global_frame_;
    m.info = map_info_;
    m.data = memory_.grid().data;
    smoke_map_pub_->publish(m);
    map_dirty_ = false;
    publish_status();
  }

  void on_clear_map(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    if (!memory_.ready()) {
      res->success = false;
      res->message = "저장 지도를 아직 못 받음";
      return;
    }
    const int n = memory_.cells();
    memory_.clear();
    publish_smoke_map();
    if (smoke_) clear_costmaps();   // 연기 중이면 장애물 지도에 남은 칸도 비운다 (가상 스캔이 다시 채움)
    res->success = true;
    res->message = "초음파로 더한 칸 " + std::to_string(n) + " 개를 지움";
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  // 갱신 지도를 <save_dir>/<원본 이름>_smoke_<날짜_시각>.yaml·.pgm 으로 (Nav2 map_saver 가 smoke_mode/map 을 받아 씀). 원본은 덮어쓰지 않는다
  void on_save_map(std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> srv, std::shared_ptr<rmw_request_id_t> id) {
    namespace fs = std::filesystem;
    const auto reply = [srv, id](bool ok, const std::string& msg) {
      std_srvs::srv::Trigger::Response r;
      r.success = ok;
      r.message = msg;
      srv->send_response(*id, r);
    };
    if (!memory_.ready()) return reply(false, "저장 지도를 아직 못 받음");
    if (save_dir_.empty()) return reply(false, "updated_map.save_dir 가 비어 있음");
    if (saving_) return reply(false, "앞의 저장이 아직 안 끝남");
    if (!map_saver_->service_is_ready()) return reply(false, "map_saver/save_map 서비스가 없음 (navigation.launch.xml 의 map_saver)");
    std::error_code ec;
    fs::create_directories(save_dir_, ec);
    if (ec) return reply(false, "저장 폴더를 못 만듦: " + save_dir_ + " (" + ec.message() + ")");
    const std::string stem = map_yaml_.empty() ? std::string("map") : fs::path(map_yaml_).stem().string();
    char stamp[32];
    const std::time_t wall = std::time(nullptr);
    std::tm tm{};
    localtime_r(&wall, &tm);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
    std::string base = (fs::path(save_dir_) / (stem + "_smoke_" + stamp)).string();
    for (int n = 2; fs::exists(base + ".yaml") || fs::exists(base + ".pgm"); ++n)
      base = (fs::path(save_dir_) / (stem + "_smoke_" + stamp + "_" + std::to_string(n))).string();
    if (!map_yaml_.empty() && fs::weakly_canonical(base + ".yaml", ec) == fs::weakly_canonical(map_yaml_, ec))
      return reply(false, "원본 지도와 같은 경로라 저장 안 함: " + base + ".yaml");
    publish_smoke_map();   // map_saver 가 가장 새 갱신 지도를 받게
    auto req = std::make_shared<nav2_msgs::srv::SaveMap::Request>();
    req->map_topic = smoke_map_pub_->get_topic_name();
    req->map_url = base;
    req->image_format = "pgm";
    req->map_mode = "trinary";
    req->free_thresh = static_cast<float>(save_free_);
    req->occupied_thresh = static_cast<float>(save_occ_);
    saving_ = true;
    const int cells = memory_.cells();
    // 답이 안 오면 save_timeout 뒤 실패로 답한다 (map_saver 가 죽었을 때 부른 쪽이 끝없이 기다리지 않게)
    auto done = std::make_shared<bool>(false);
    save_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(save_timeout_), [this, reply, done] {
      save_timer_->cancel();
      if (*done) return;
      *done = true;
      saving_ = false;
      reply(false, "map_saver 가 답하지 않음");
    });
    map_saver_->async_send_request(
        req, [this, reply, done, base, cells](rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedFuture f) {
          if (*done) return;
          *done = true;
          save_timer_->cancel();
          saving_ = false;
          if (!f.get()->result) return reply(false, "map_saver 가 저장 실패 (로그 확인): " + base);
          RCLCPP_INFO(get_logger(), "갱신 지도 저장 (더한 칸 %d 개): %s.yaml", cells, base.c_str());
          reply(true, base + ".yaml");
        });
  }

  void publish_status() {
    limo_fire_msgs::msg::SmokeStatus s;
    s.header.stamp = now();
    s.active = smoke_;
    s.localization = localization_;
    s.fallback = smoke_ && localization_ == "wall" && tracker_.health().fallback();
    s.reason = s.fallback ? health_text(tracker_.health().reason()) : "";
    s.added_cells = static_cast<uint32_t>(std::max(0, memory_.cells()));
    s.entry_uncertain = smoke_ && entry_uncertain_;
    s.entry_note = smoke_ ? entry_note_ : "";
    s.localizing = smoke_ && spin_ != Spin::kIdle && !spin_discard_;   // 버릴 계산(spin_discard_)은 기다릴 것 없음
    status_pub_->publish(s);
  }

  // 연기 모드: 저장 지도에서 광선을 쏜 가상 스캔을 장애물 지도로. 실제 라이다가 와도 안 와도 같은 주기로 낸다
  void on_scan_tick() {
    if (!smoke_ || !grid_ || !map_odom_) return;
    tf2::Transform odom_laser;
    try {
      const auto t = tf_buffer_->lookupTransform(odom_frame_, scan_frame_, tf2::TimePointZero);
      tf2::fromMsg(t.transform, odom_laser);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "가상 스캔: odom → %s TF 없음: %s", scan_frame_.c_str(),
                           e.what());
      return;
    }
    const tf2::Transform map_laser = *map_odom_ * odom_laser;
    const double lx = map_laser.getOrigin().x(), ly = map_laser.getOrigin().y();
    const double lyaw = tf2::getYaw(map_laser.getRotation());

    sensor_msgs::msg::LaserScan s;
    s.header.stamp = now();
    s.header.frame_id = scan_frame_;
    s.angle_min = scan_angle_min_;
    s.angle_increment = scan_angle_inc_;
    const int n = static_cast<int>(std::floor((scan_angle_max_ - scan_angle_min_) / scan_angle_inc_)) + 1;
    s.angle_max = scan_angle_min_ + (n - 1) * scan_angle_inc_;
    s.scan_time = 1.0 / scan_rate_;
    s.range_min = scan_range_min_;
    s.range_max = scan_range_max_;
    // 안 닿은 빔은 range_max 바로 안쪽: costmap 이 그 거리까지 비우고(raytrace), 장애물로는 안 찍는다(obstacle_max_range 밖)
    const double no_hit = scan_range_max_ - 1e-3;
    s.ranges.resize(n);
    const Grid& g = memory_.ready() ? memory_.grid() : *grid_;   // 갱신 지도 (초음파로 찾은 장애물을 더함)
    for (int i = 0; i < n; ++i) {
      s.ranges[i] = static_cast<float>(
          cast(g, lx, ly, lyaw + s.angle_min + i * s.angle_increment, scan_range_min_, no_hit, no_hit));
    }
    scan_obs_pub_->publish(s);
  }

  void clear_costmaps() {
    for (auto* c : {&clear_local_, &clear_global_}) {
      if (!(*c)->service_is_ready()) {
        RCLCPP_WARN(get_logger(), "%s 서비스가 없어 장애물 지도를 못 비움", (*c)->get_service_name());
        continue;
      }
      (*c)->async_send_request(std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>());
    }
  }

  // ---- 속도 한도·상태 -----------------------------------------------------------------------------
  // Nav2 controller_server 가 받는다. 늦게 뜬 컨트롤러도 받게 1 초마다 다시 낸다. 0 = 한도 없음(Nav2 규약)
  void publish_speed_limit() {
    nav2_msgs::msg::SpeedLimit m;
    m.header.stamp = now();
    m.header.frame_id = global_frame_;
    m.percentage = false;
    m.speed_limit = !smoke_ ? 0.0 : (front_close_ ? std::min(speed_limit_, slow_speed_) : speed_limit_);
    speed_pub_->publish(m);
  }

  void publish_active() {
    std_msgs::msg::Bool m;
    m.data = smoke_;
    active_pub_->publish(m);
  }

  // 파라미터
  std::string global_frame_, odom_frame_, base_frame_, scan_frame_;
  bool publish_map_odom_ = true;
  bool debug_ = false;
  bool publish_scan_loc_ = true;
  double tf_rate_, transform_tolerance_;
  double scan_rate_, scan_angle_min_, scan_angle_max_, scan_angle_inc_, scan_range_min_, scan_range_max_;
  int occupied_threshold_;
  double speed_limit_, xy_sigma0_, xy_per_m_, yaw_sigma0_, yaw_per_rad_, wall_xy_per_m_;

  // 상태
  bool smoke_ = false;
  std::optional<tf2::Transform> map_odom_;
  std::optional<Grid> grid_;
  // 갱신 지도: 저장 지도 + 초음파로 찾은 장애물. /map 이 바뀔 때만 새로 시작하고 연기 모드를 나와도 남는다
  ObstacleMemory memory_;
  nav_msgs::msg::MapMetaData map_info_;
  bool obs_enabled_ = true;
  bool map_dirty_ = false;   // 지난 발행 뒤 바뀜
  bool saving_ = false;
  std::string map_yaml_, save_dir_;
  double map_period_ = 1.0, save_free_ = 0.25, save_occ_ = 0.65, save_timeout_ = 10.0;
  double echo_tf_tolerance_ = 0.3;
  tf2::Transform last_odom_base_;
  double dist_m_ = 0.0, dist_wall_m_ = 0.0, turn_rad_ = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_, initialpose_pub_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_loc_pub_, scan_obs_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::string localization_;
  double slow_dist_, slow_speed_, slow_map_gap_ = 0.25, slow_always_within_ = 0.3;
  bool slow_only_unmapped_ = true;
  bool front_close_ = false;
  std::vector<std::string> slow_topics_;
  std::vector<bool> close_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> slow_subs_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_, initialpose_sub_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_local_, clear_global_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_map_srv_, save_map_srv_;
  rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedPtr map_saver_;
  rclcpp::Publisher<limo_fire_msgs::msg::SmokeStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr smoke_map_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_, scan_timer_, speed_timer_, wall_timer_, map_timer_, save_timer_;
  // wall
  std::vector<std::string> wall_topics_;
  double wall_window_, wall_rate_, wall_blend_, wall_echo_ratio_, wall_dist_cap_;
  double wall_init_xy_, wall_init_yaw_, wall_q_xy_, wall_q_yaw_;
  int wall_min_hits_, wall_max_hits_, wall_tried_ = 0, wall_applied_ = 0;
  WallParams wp_;
  WallTracker tracker_;   // 메아리 모으기 · 불확실성 · 맞추기 · 건강 검사 (wall_tracker.hpp — smoke_replay 와 같은 코드)
  std::vector<std::optional<rclcpp::Time>> last_rx_;   // wall_topics_ 마다 마지막으로 받은 시각
  int fallback_count_ = 0;                             // 이번 연기 모드에서 쉰 횟수·시간
  double fallback_time_ = 0.0;
  std::optional<rclcpp::Time> fallback_since_;
  std::optional<DistField> dist_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> range_subs_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wall_pub_;
  // 진입 전 자세 검사
  struct GoodPose {
    rclcpp::Time t;
    tf2::Transform map_odom;
    double sxy, syaw;
  };
  EntryCheckParams ep_;
  sensor_msgs::msg::LaserScan::SharedPtr last_scan_;   // 평상시 마지막 스캔
  rclcpp::Time last_scan_rx_;
  double last_sxy_ = 0.0, last_syaw_ = 0.0;           // 마지막 평상시 자세의 σ (Cartographer 자세는 0)
  std::optional<GoodPose> last_good_;                  // 마지막으로 검사를 통과한 map → odom
  std::optional<bool> last_entry_ok_;                  // 마지막으로 로그에 적은 검사 상태
  std::optional<rclcpp::Time> last_entry_log_;
  double entry_sxy_ = 0.05, entry_syaw_ = 0.03;        // 이번 연기 모드의 시작 σ
  bool entry_uncertain_ = false;
  std::string entry_note_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr entry_pub_;
  rclcpp::TimerBase::SharedPtr entry_timer_;
  // 제자리 한 바퀴 시작 자세 찾기
  struct SpinHitOdom {
    Pose2 s;   // odom 좌표 센서 자세
    double r, fov;
  };
  bool spin_enabled_ = false;
  std::string spin_when_, spin_cmd_topic_, spin_search_;
  bool spin_prior_known_ = true;   // false: AMCL 자세 없이 들어와 사전이 아무 값 (지도 전체 찾기만 뜻이 있음)
  double spin_speed_ = 0.6, spin_angle_ = 6.6, spin_timeout_ = 25.0, spin_rate_ = 20.0, spin_max_drift_ = 0.15;
  double spin_stop_range_ = 0.12, spin_stamp_offset_ = 0.09, spin_result_xy_ = 0.10, spin_result_yaw_ = 0.05;
  SpinParams sp_;
  Spin spin_ = Spin::kIdle;
  bool spin_discard_ = false, spin_too_close_ = false;
  rclcpp::Time spin_t0_;
  tf2::Transform spin_ob0_, spin_prior_, spin_scale_fix_;
  double spin_last_yaw_ = 0.0, spin_turned_ = 0.0, spin_cx_ = 0.0, spin_cy_ = 0.0;
  double spin_imu_scale_ = 1.0, spin_conv_yaw_ = 0.0, spin_conv_turn_ = 0.0;   // 돈 양 고치기 (spin_scaled_base)
  std::vector<SpinEcho> spin_raw_;           // 아직 자세로 안 바꾼 메아리
  std::vector<SpinHitOdom> spin_hits_odom_;
  std::string spin_note_prev_;
  std::future<SpinResult> spin_future_;
  rclcpp::TimerBase::SharedPtr spin_timer_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

  // 노드 시계(use_sim_time 이면 시뮬 시간)로 도는 타이머
  rclcpp::TimerBase::SharedPtr timer_every(double s, std::function<void()> f) {
    return rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(s), std::move(f));
  }
};

}  // namespace limo_fire_navigation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_fire_navigation::SmokeModeNode>());
  rclcpp::shutdown();
  return 0;
}
