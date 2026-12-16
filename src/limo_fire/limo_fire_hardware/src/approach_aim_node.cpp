// 탁구공 발사대 접근·좌우 조준·(선택) 한 발 — 요청 한 번에 한 바퀴.
//   표적(/fire/observations) → 표적 둘레 정지 거리 고리의 후보 검사(차체 외곽·시선, costmap) → Nav2 경로 계획 → (motion_enabled) 접근
//   → 정지 확인 → 다시 본 표적으로 차체 좌우 정렬(Nav2 두 번째 자세 또는 제자리 /cmd_vel) → 정지 → 오차 확인
//   → 거리가 허용 밖이면 /cmd_vel 직진·후진으로 거리 맞춤(Nav2 도착 허용이 거리 허용보다 넓음) → 정지 → 다시 정렬·확인
//   → (auto_fire_enabled) ESP32 다리 액션 /launcher/launch SHOT 한 번.
// 발사대 각은 기구로 15° 고정이라 상하 조준은 없다 — 맞추는 것은 거리(desired_distance_m)와 좌우뿐.
// 장착 위치·방향은 TF base_link → launcher_pivot (URDF limo_fire_description launcher_v5.xacro) 에서 읽는다.
// 상태: ~/state (짧은 영문, TRANSIENT_LOCAL) · ~/status (한글 한 줄). 서비스: ~/start · ~/cancel (std_srvs/Trigger).
// 예전 Python approach_aim.py 를 옮겼다. 안전 규칙(신선도·정지 확인·표적 이동 한계·취소 시 정지 확인)은 그대로, 상하각·탄도·각도 피드백은 뺐다.
#include <algorithm>
#include <signal.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "limo_fire_hardware/aim_geometry.hpp"
#include "limo_fire_msgs/action/launch.hpp"
#include "limo_fire_msgs/msg/aim_metrics.hpp"
#include "limo_fire_msgs/msg/fire_observation.hpp"
#include "limo_msgs/msg/limo_status.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace limo_fire_hardware {

using Fire = limo_fire_msgs::msg::FireObservation;
using Launch = limo_fire_msgs::action::Launch;
using Nav = nav2_msgs::action::NavigateToPose;
using Plan = nav2_msgs::action::ComputePathToPose;
using Trigger = std_srvs::srv::Trigger;

struct AimError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

class ApproachAim : public rclcpp::Node {
 public:
  ApproachAim() : Node("approach_aim") {
    motion_ = p<bool>("motion_enabled", false);
    mount_calibrated_ = p<bool>("mount_calibrated", false);
    map_frame_ = p<std::string>("map_frame", "map");
    base_frame_ = p<std::string>("base_frame", "base_link");
    launcher_frame_ = p<std::string>("launcher_frame", "launcher_pivot");
    max_launcher_tilt_ = rad(p<double>("max_launcher_tilt_deg", 1.0));
    launcher_pitch_deg_ = p<double>("launcher_pitch_deg", 15.0);
    distance_ = p<double>("desired_distance_m", 1.2);
    distance_tol_ = p<double>("distance_tolerance_m", 0.05);
    for (double d : p<std::vector<double>>("candidate_offsets_deg", {0.0, 15.0, -15.0, 30.0, -30.0, 60.0, -60.0}))
      offsets_.push_back(rad(d));
    // 표적 정면부터 (FireObservation facing_valid — object_map facing_classes 가 겉보기 폭으로 맞춘 판 정면). 끄면 지금처럼 로봇 쪽부터
    prefer_front_ = p<bool>("prefer_target_front", false);
    front_max_turn_ = rad(p<double>("front_max_turn_deg", 90.0));
    radius_ = p<double>("robot_radius_m", 0.22) + p<double>("footprint_margin_m", 0.03);
    blocked_cost_ = static_cast<int>(p<int64_t>("blocked_cost", 99));
    sight_margin_ = p<double>("sight_target_margin_m", 0.15);
    sight_blocked_cost_ = static_cast<int>(p<int64_t>("sight_blocked_cost", 100));
    target_fresh_ = p<double>("target_freshness_s", 1.0);
    mapped_fresh_ = p<double>("mapped_fire_freshness_s", 1.0);
    shift_limit_ = p<double>("target_shift_limit_m", 0.25);
    min_conf_ = p<double>("min_confidence", 0.5);
    sensor_fresh_ = p<double>("sensor_freshness_s", 0.5);
    status_fresh_ = p<double>("limo_status_freshness_s", 1.5);
    costmap_fresh_ = p<double>("costmap_freshness_s", 3.0);
    tf_fresh_ = p<double>("tf_freshness_s", 0.5);
    max_base_tilt_ = rad(p<double>("max_base_tilt_deg", 5.0));
    plan_timeout_ = p<double>("plan_timeout_s", 5.0);
    nav_timeout_ = p<double>("navigation_timeout_s", 60.0);
    reacquire_timeout_ = p<double>("reacquire_timeout_s", 8.0);
    stop_dwell_ = p<double>("stop_dwell_s", 0.5);
    stop_lin_ = p<double>("stop_linear_mps", 0.01);
    stop_ang_ = p<double>("stop_angular_rps", 0.02);
    yaw_tol_ = rad(p<double>("yaw_tolerance_deg", 1.5));
    yaw_stop_ = rad(p<double>("yaw_rate_stop_deg", 0.3));
    aim_bias_ = rad(p<double>("aim_yaw_bias_deg", 0.0));
    // 운용 화면에서 적용한 보정 각을 파일에 남겨 다시 켜도 쓴다 (빈 글 = 안 남김). 파일이 있으면 설정 파일 값 대신
    {
      const char* home = std::getenv("HOME");
      bias_store_ = p<std::string>("aim_yaw_bias_store",
                                   std::string(home ? home : "/tmp") + "/.ros/limo_fire_aim_yaw_bias_deg");
    }
    if (!bias_store_.empty()) {
      std::ifstream f(bias_store_);
      double v = NAN;
      if (f >> v && std::isfinite(v) && std::fabs(v) <= 10.0) {
        RCLCPP_INFO(get_logger(), "저장된 보정 각 %+.2f° 를 씀 (설정 파일 %+.2f° 대신) — %s, 지우면 설정 파일 값", v,
                    deg(aim_bias_), bias_store_.c_str());
        aim_bias_ = rad(v);
        set_parameter(rclcpp::Parameter("aim_yaw_bias_deg", v));
      } else if (f.is_open()) {
        RCLCPP_WARN(get_logger(), "보정 각 파일 %s 를 못 읽음 — 설정 파일 값", bias_store_.c_str());
      }
    }
    // 정지 거리도 같은 방식 (괄호 사격에서 거리를 바꿀 때마다 다시 켜지 않게)
    {
      const char* home = std::getenv("HOME");
      distance_store_ = p<std::string>("desired_distance_store",
                                       std::string(home ? home : "/tmp") + "/.ros/limo_fire_aim_desired_distance_m");
    }
    if (!distance_store_.empty()) {
      std::ifstream f(distance_store_);
      double v = NAN;
      if (f >> v && distance_ok(v)) {
        RCLCPP_INFO(get_logger(), "저장된 정지 거리 %.3f m 를 씀 (설정 파일 %.3f m 대신) — %s, 지우면 설정 파일 값", v, distance_,
                    distance_store_.c_str());
        distance_ = v;
        set_parameter(rclcpp::Parameter("desired_distance_m", v));
      } else if (f.is_open()) {
        RCLCPP_WARN(get_logger(), "정지 거리 파일 %s 를 못 읽음 — 설정 파일 값", distance_store_.c_str());
      }
    }
    max_travel_ = p<double>("max_travel_m", 10.0);
    require_auto_ = p<bool>("require_remote_auto", true);
    auto_mode_ = static_cast<int>(p<int64_t>("remote_auto_control_mode", 1));
    yaw_mode_ = p<std::string>("yaw_alignment_mode", "yaw_rate");
    yaw_drive_verified_ = p<bool>("yaw_rate_drive_mode_verified", false);
    yaw_gain_ = p<double>("yaw_rate_gain", 1.2);
    yaw_min_ = p<double>("yaw_rate_min_rps", 0.05);
    yaw_max_ = p<double>("yaw_rate_max_rps", 0.25);
    yaw_timeout_ = p<double>("yaw_rate_timeout_s", 8.0);
    yaw_max_err_ = rad(p<double>("yaw_rate_max_error_deg", 45.0));
    trim_enabled_ = p<bool>("distance_trim_enabled", true);
    trim_max_ = p<double>("distance_trim_max_m", 0.35);
    trim_deadband_ = p<double>("distance_trim_deadband_m", 0.015);
    trim_gain_ = p<double>("distance_trim_gain", 1.0);
    trim_min_v_ = p<double>("distance_trim_min_mps", 0.03);
    trim_max_v_ = p<double>("distance_trim_max_mps", 0.10);
    trim_timeout_ = p<double>("distance_trim_timeout_s", 8.0);
    trim_attempts_ = static_cast<int>(p<int64_t>("distance_trim_attempts", 2));
    trim_min_cos_ = std::cos(rad(p<double>("distance_trim_max_heading_deg", 20.0)));
    direct_align_ = p<bool>("direct_align_enabled", true);
    near_unknown_ = p<bool>("near_allow_unknown", true);
    clearance_ = p<bool>("clearance_check_enabled", true);   // false: costmap 여유 검사를 모두 건너뜀 (Nav2 자체 충돌 검사만 남음)
    auto_fire_ = p<bool>("auto_fire_enabled", false);
    shot_timeout_ = p<double>("shot_timeout_s", 12.0);
    planner_id_ = p<std::string>("planner_id", "GridBased");
    const auto yaw_topic = p<std::string>("yaw_velocity_topic", "/cmd_vel");
    const auto status_topic = p<std::string>("limo_status_topic", "/limo_status");
    validate();

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    nav_ = rclcpp_action::create_client<Nav>(this, p<std::string>("navigate_action", "/navigate_to_pose"));
    planner_ = rclcpp_action::create_client<Plan>(this, p<std::string>("planner_action", "/compute_path_to_pose"));
    launch_ = rclcpp_action::create_client<Launch>(this, p<std::string>("launch_action", "/launcher/launch"));
    // 깊이 10: 빨리 이어지는 상태(planning → approaching)도 받는 쪽이 놓치지 않게. 늦게 붙은 쪽은 마지막 것이 지금 상태
    const auto latched = rclcpp::QoS(10).transient_local().reliable();
    state_pub_ = create_publisher<std_msgs::msg::String>("~/state", latched);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", latched);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(yaw_topic, 10);
    metrics_pub_ = create_publisher<limo_fire_msgs::msg::AimMetrics>("~/metrics", 10);
    cand_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/candidates", rclcpp::QoS(1).transient_local().reliable());
    fire_sub_ = create_subscription<Fire>(p<std::string>("fire_topic", "/fire/observations"), 10,
                                          [this](Fire::SharedPtr m) { on_fire(m); });
    // 물체 지도에 올라간 불 (본 지 얼마나 됐든): 카메라에 지금 안 보여도 이것으로 시작해 그 자리로 간다 (2026-12-16 사용자 결정)
    mapped_sub_ = create_subscription<Fire>(p<std::string>("mapped_fire_topic", "/fire/mapped"), 10, [this](Fire::SharedPtr m) {
      if (m->position_valid && m->header.frame_id == map_frame_ && std::isfinite(m->confidence) && m->confidence >= min_conf_ &&
          std::isfinite(m->position.x) && std::isfinite(m->position.y) && std::isfinite(m->position.z))
        mapped_[m->id] = {m, mono()};
    });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        p<std::string>("odom_topic", "/odometry/filtered"), rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr m) { odom_ = m; odom_at_ = mono(); });
    base_sub_ = create_subscription<limo_msgs::msg::LimoStatus>(
        status_topic, rclcpp::SensorDataQoS(),
        [this](limo_msgs::msg::LimoStatus::SharedPtr m) { base_ = m; base_at_ = mono(); });
    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        p<std::string>("costmap_topic", "/global_costmap/costmap"), rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) { on_grid(m); });
    launcher_sub_ = create_subscription<std_msgs::msg::String>(
        p<std::string>("launcher_state_topic", "/launcher/state"), latched,
        [this](std_msgs::msg::String::SharedPtr m) { launcher_state_ = m->data; });
    start_srv_ = create_service<Trigger>("~/start", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
      start(*r);
    });
    cancel_srv_ = create_service<Trigger>("~/cancel", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
      if (active_) begin_cancel("cancelled", "취소 요청");
      r->success = true;
      r->message = active_ ? "취소 요청 — 정지 확인 중" : "진행 중인 임무 없음";
    });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
    // 보정 각은 실행 중에 바꿀 수 있다(운용 화면 발사 기록의 "적용") — 다음 조준 시작부터(read_mount). 조준 중·범위 밖은 거절
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
      rcl_interfaces::msg::SetParametersResult res;
      res.successful = true;
      std::optional<double> bias, dist;
      for (const auto& q : ps) {
        const bool is_bias = q.get_name() == "aim_yaw_bias_deg", is_dist = q.get_name() == "desired_distance_m";
        if (!is_bias && !is_dist) continue;
        const double v = q.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ? q.as_double() : NAN;
        if (active_) {
          res.successful = false;
          res.reason = "조준 중에는 못 바꿈 — 끝난 뒤에";
        } else if (is_bias && (!std::isfinite(v) || std::fabs(v) > 10.0)) {
          res.successful = false;
          res.reason = "aim_yaw_bias_deg 는 -10 ~ 10° 실수";
        } else if (is_dist && !distance_ok(v)) {
          res.successful = false;
          res.reason = "desired_distance_m 는 0.5 ~ 3.0 m 실수 (시선 여유 sight_target_margin_m 보다 커야 함)";
        } else {
          (is_bias ? bias : dist) = v;
        }
      }
      if (res.successful && bias) {
        aim_bias_ = rad(*bias);
        RCLCPP_INFO(get_logger(), "보정 각 aim_yaw_bias_deg → %+.2f° (다음 조준부터)", *bias);
        save_value(bias_store_, *bias, "보정 각");
      }
      if (res.successful && dist) {
        distance_ = *dist;
        RCLCPP_INFO(get_logger(), "정지 거리 desired_distance_m → %.3f m (다음 조준부터)", *dist);
        save_value(distance_store_, *dist, "정지 거리");
      }
      return res;
    });
    set_state("idle", std::string(get_fully_qualified_name()) + "/start 를 한 번 부르면 한 바퀴 (발사대 각 " +
                          num(launcher_pitch_deg_, 1) + "° 고정)");
  }

  // 끌 때: 진행 중 Nav2·발사 목표를 취소하고 0 속도
  void close() {
    ++epoch_;
    if (cmd_owned_) publish_cmd(0.0, 0.0);
    for (auto& [id, cancel] : active_goals_) cancel();
  }
  bool goals_outstanding() const { return !active_goals_.empty() || pending_ > 0; }

 private:
  static double rad(double d) { return d * M_PI / 180.0; }
  static double deg(double r) { return r * 180.0 / M_PI; }
  static double mono() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static std::string num(double v, int prec = 2) {
    std::ostringstream s;
    s.setf(std::ios::fixed);
    s.precision(prec);
    s << v;
    return s.str();
  }
  template <class T>
  T p(const std::string& name, const T& def) {
    rcl_interfaces::msg::ParameterDescriptor d;
    // 장치 설정은 한 번 실행 동안 고정 — 바꾸려면 다시 켠다. 보정 각·정지 거리만 실행 중에 바꿈(param_cb_, 다음 조준부터)
    d.read_only = name != "aim_yaw_bias_deg" && name != "desired_distance_m";
    return declare_parameter<T>(name, def, d);
  }

  void validate() {
    auto need = [](bool ok, const char* what) {
      if (!ok) throw std::invalid_argument(std::string("approach_aim: ") + what);
    };
    need(!launcher_frame_.empty() && launcher_frame_ != base_frame_, "launcher_frame 은 base_frame 과 다른 이름");
    need(!map_frame_.empty() && !base_frame_.empty() && map_frame_ != base_frame_, "map_frame·base_frame 확인");
    for (double v : {distance_, distance_tol_, radius_, target_fresh_, mapped_fresh_, sensor_fresh_, status_fresh_, costmap_fresh_, tf_fresh_,
                     plan_timeout_, nav_timeout_, reacquire_timeout_, stop_dwell_, shift_limit_, yaw_tol_,
                     max_base_tilt_, max_launcher_tilt_, shot_timeout_, yaw_gain_, yaw_min_, yaw_max_, yaw_timeout_,
                     yaw_max_err_})
      need(std::isfinite(v) && v > 0, "시간·거리·각 한계는 양수");
    need(distance_tol_ < distance_, "distance_tolerance_m < desired_distance_m");
    need(blocked_cost_ > 0 && blocked_cost_ <= 100 && min_conf_ >= 0 && min_conf_ <= 1, "blocked_cost·min_confidence");
    need(sight_blocked_cost_ >= blocked_cost_ && sight_blocked_cost_ <= 100, "blocked_cost ≤ sight_blocked_cost ≤ 100");
    need(sight_margin_ >= 0 && sight_margin_ < distance_ && stop_lin_ >= 0 && stop_ang_ >= 0, "시선 여유·정지 기준");
    need(!offsets_.empty(), "candidate_offsets_deg");
    need(yaw_mode_ == "nav2" || yaw_mode_ == "yaw_rate", "yaw_alignment_mode 는 nav2 또는 yaw_rate");
    need(!auto_fire_ || motion_, "auto_fire_enabled 는 motion_enabled 가 필요");
    need(yaw_min_ <= yaw_max_ && yaw_max_err_ > yaw_tol_, "yaw rate 범위");
    need(std::isfinite(yaw_stop_) && yaw_stop_ > 0 && yaw_stop_ <= yaw_tol_, "0 < yaw_rate_stop_deg ≤ yaw_tolerance_deg");
    need(std::isfinite(aim_bias_) && std::fabs(aim_bias_) <= rad(10.0), "|aim_yaw_bias_deg| ≤ 10");
    need(std::isfinite(max_travel_) && max_travel_ > 0, "max_travel_m 은 양수");
    need(std::isfinite(launcher_pitch_deg_), "launcher_pitch_deg");
    if (trim_enabled_) {
      for (double v : {trim_max_, trim_deadband_, trim_gain_, trim_min_v_, trim_max_v_, trim_timeout_})
        need(std::isfinite(v) && v > 0, "distance_trim_* 는 양수");
      need(trim_deadband_ < distance_tol_, "distance_trim_deadband_m < distance_tolerance_m");
      need(trim_max_ > distance_tol_ && trim_max_ < distance_, "distance_tolerance_m < distance_trim_max_m < desired_distance_m");
      need(trim_min_v_ <= trim_max_v_, "distance_trim_min_mps ≤ distance_trim_max_mps");
      need(trim_attempts_ >= 1, "distance_trim_attempts ≥ 1");
      need(std::isfinite(trim_min_cos_) && trim_min_cos_ > 0, "distance_trim_max_heading_deg 는 0~90°");
    }
  }

  // ---------------- 입력
  bool stamp_fresh(const builtin_interfaces::msg::Time& st, double max_s) {
    const double age = (now() - rclcpp::Time(st, get_clock()->get_clock_type())).seconds();
    return age >= -0.1 && age <= max_s;
  }
  static Vec3 xyz(const Fire& f) { return {f.position.x, f.position.y, f.position.z}; }

  void on_fire(const Fire::SharedPtr& m) {
    if (phase_ == "cancelling" || phase_ == "stop_unconfirmed") return;
    const bool ok = m->position_valid && m->header.frame_id == map_frame_ && std::isfinite(m->confidence) &&
                    m->confidence >= min_conf_ && std::isfinite(m->position.x) && std::isfinite(m->position.y) &&
                    std::isfinite(m->position.z) && stamp_fresh(m->header.stamp, target_fresh_);
    if (!ok) return;
    if (active_ && target_) {
      if (m->id != target_->id) return;   // 진행 중엔 다른 표적을 받지 않는다
      const Vec3 a = xyz(*m);
      if (std::hypot(a.x - initial_.x, a.y - initial_.y, a.z - initial_.z) > shift_limit_) {
        fail("표적이 허용 거리보다 많이 움직임");
        return;
      }
      target_ = m;
    }
    latest_fire_ = m;
  }
  void on_grid(const nav_msgs::msg::OccupancyGrid::SharedPtr& m) {
    const auto& o = m->info.origin;
    if (m->header.frame_id == map_frame_ && stamp_fresh(m->header.stamp, costmap_fresh_) && m->info.width > 0 &&
        m->info.height > 0 && m->data.size() == static_cast<size_t>(m->info.width) * m->info.height &&
        std::isfinite(m->info.resolution) && m->info.resolution > 0 && std::isfinite(o.position.x) &&
        std::isfinite(o.position.y) && std::isfinite(o.orientation.z) && std::isfinite(o.orientation.w)) {
      grid_ = m;
      grid_at_ = mono();
    }
  }
  bool grid_fresh() {
    return grid_ && mono() - grid_at_ <= costmap_fresh_ && stamp_fresh(grid_->header.stamp, costmap_fresh_);
  }
  GridView grid_view() const {
    const auto& o = grid_->info.origin.orientation;
    GridView g;
    g.origin_x = grid_->info.origin.position.x;
    g.origin_y = grid_->info.origin.position.y;
    g.origin_yaw = std::atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z));
    g.resolution = grid_->info.resolution;
    g.width = grid_->info.width;
    g.height = grid_->info.height;
    g.data = grid_->data.data();
    g.size = grid_->data.size();
    return g;
  }
  bool yaw_drive_ready() {
    // 제자리 회전은 차동(0)·메카넘(2) 에서만 (limo_fire_base: Ackermann 1 은 회전 명령이 조향각으로 감)
    // /limo_status 는 실물 LIMO 가 2 Hz(0.5 s 간격)로 낸다 — 센서 신선도(0.5 s)로 보면 늘 경계라 따로 둔다(2026-11-23 실물)
    return base_ && mono() - base_at_ <= status_fresh_ && stamp_fresh(base_->header.stamp, status_fresh_) &&
           (base_->motion_mode == 0 || base_->motion_mode == 2);
  }
  bool stopped() {
    if (!odom_ || mono() - odom_at_ > sensor_fresh_ || !stamp_fresh(odom_->header.stamp, sensor_fresh_)) return false;
    const auto& t = odom_->twist.twist;
    return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.angular.z) &&
           std::hypot(t.linear.x, t.linear.y) <= stop_lin_ && std::fabs(t.angular.z) <= stop_ang_;
  }
  static void rpy(const geometry_msgs::msg::Quaternion& q, double& roll, double& pitch, double& yaw) {
    roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
    pitch = std::asin(std::max(-1.0, std::min(1.0, 2 * (q.w * q.y - q.z * q.x))));
    yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }
  static bool unit(const geometry_msgs::msg::Quaternion& q) {
    const double n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return std::isfinite(n) && std::fabs(n - 1.0) <= 0.01;
  }
  Pose pose() {
    const auto t = tf_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    if (!stamp_fresh(t.header.stamp, tf_fresh_)) throw AimError("로봇 위치 TF 가 오래됨");
    const auto& q = t.transform.rotation;
    if (!unit(q)) throw AimError("위치 사원수가 틀림");
    double r, pt, y;
    rpy(q, r, pt, y);
    if (std::max(std::fabs(r), std::fabs(pt)) > max_base_tilt_) throw AimError("차체 기울기가 평면 조준 한계를 넘음");
    Pose out{t.transform.translation.x, t.transform.translation.y, t.transform.translation.z, y};
    require_finite({out.x, out.y, out.z, out.yaw}, "로봇 위치");
    return out;
  }
  void read_mount() {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(base_frame_, launcher_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException& e) {
      throw AimError("발사대 TF " + base_frame_ + " → " + launcher_frame_ +
                     " 가 없음 — 발사대 URDF 로 robot_state_publisher 를 켤 것 (" + e.what() + ")");
    }
    const auto& q = t.transform.rotation;
    if (!unit(q)) throw AimError("발사대 장착 사원수가 틀림");
    double r, pt, y;
    rpy(q, r, pt, y);
    if (std::max(std::fabs(r), std::fabs(pt)) > max_launcher_tilt_)
      throw AimError(launcher_frame_ + " 가 " + base_frame_ + " 에서 수평이어야 함(평면 조준)");
    mount_ = {t.transform.translation.x, t.transform.translation.y, t.transform.translation.z};
    mount_yaw_ = y;
    require_finite({mount_.x, mount_.y, mount_.z, mount_yaw_}, "발사대 장착");
    // 조준에 쓰는 방향 = 장착 방향 + 공이 휘는 양. 휘는 만큼 축을 반대로 돌려 겨눈다 (장착값 TF 는 실측 그대로 둔다)
    aim_yaw_ = mount_yaw_ + aim_bias_;
  }
  // 적용한 보정 각을 파일로 (다시 켜도 씀). 못 쓰면 알리기만 — 이번 실행에는 이미 적용됨
  void save_value(const std::string& path, double v, const char* what) {
    if (path.empty()) return;
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
    std::ofstream f(path, std::ios::trunc);
    if (!(f << v << "\n")) RCLCPP_WARN(get_logger(), "%s 을 %s 에 못 남김 — 다시 켜면 설정 파일 값", what, path.c_str());
  }
  bool distance_ok(double v) const { return std::isfinite(v) && v >= 0.5 && v <= 3.0 && v > sight_margin_; }
  bool launcher_usable() const { return launcher_state_ == "ready" || launcher_state_ == "off"; }

  // ---------------- 상태 알림
  void set_state(const std::string& phase, const std::string& reason = "") {
    phase_ = phase;
    phase_at_ = mono();
    std_msgs::msg::String s;
    s.data = phase;
    state_pub_->publish(s);
    std_msgs::msg::String t;
    t.data = reason.empty() ? phase : phase + ": " + reason;
    status_pub_->publish(t);
    RCLCPP_INFO(get_logger(), "%s", t.data.c_str());
  }

  // ---------------- 시작·취소
  void start(Trigger::Response& r) {
    if (active_) {
      r.success = false;
      r.message = "이미 진행 중이거나 취소(정지 확인) 중";
      return;
    }
    try {
      if (!live_fire() && mapped_.empty()) throw AimError("물체 지도에 올라간 불이 없음");
      if (clearance_ && !grid_fresh()) throw AimError("최근 global costmap 이 필요");
      const Pose now_pose = pose();
      // 카메라로 방금 본 불이 있으면 그것, 없으면 지도의 가장 가까운 불 (도착해서 정렬할 때는 카메라로 다시 봐야 함)
      Fire::SharedPtr pick = live_fire() ? latest_fire_ : nearest_mapped(&now_pose);
      if (!pick) throw AimError("물체 지도에 올라간 불이 없음");
      read_mount();
      if (!stopped()) throw AimError("시작 전 정지한 최근 오도메트리가 필요");
      if (!planner_->action_server_is_ready()) throw AimError("Nav2 ComputePathToPose 가 없음");
      if (motion_) {
        if (!mount_calibrated_) throw AimError("발사대 장착값을 확인하고 mount_calibrated 를 켠 뒤 움직임 허용");
        if (yaw_mode_ == "yaw_rate" && !yaw_drive_verified_) throw AimError("제자리 회전 전에 차동·메카넘 모드를 확인할 것");
        if (yaw_mode_ == "yaw_rate" && !yaw_drive_ready()) throw AimError("최근 /limo_status 가 차동·메카넘 모드여야 함");
        if (!nav_->action_server_is_ready()) throw AimError("Nav2 NavigateToPose 가 없음");
        if (require_auto_ && !remote_auto())
          throw AimError("리모컨 SWB 를 위(오토)로 — 지금은 섀시가 /cmd_vel 을 받지 않음 (control_mode " +
                         (base_ ? std::to_string(base_->control_mode) : std::string("못 받음")) + ")");
        if (auto_fire_) {
          if (!launch_->action_server_is_ready()) throw AimError("발사대 액션(/launcher/launch) 이 없음 — ESP32 다리 확인");
          if (!launcher_usable())
            throw AimError("발사대 상태가 '" + launcher_state_ + "' — ready 또는 off 여야 함(장전·고장이면 먼저 확인)");
        }
      }
      from_map_ = pick != latest_fire_;
      target_ = pick;
      initial_ = xyz(*target_);
      std::vector<double> offs = offsets_;
      front_note_.clear();
      if (prefer_front_ && target_->facing_valid) {
        double o0 = 0;
        bool ok = false;
        offs = front_first_offsets(initial_, now_pose, mount_, target_->facing_yaw, offsets_, front_max_turn_, o0, ok);
        front_note_ = ok ? " · 정면부터 (" + num(deg(o0), 0) + "°)" : " · 정면이 " + num(deg(o0), 0) + "° 라 한도 밖 — 로봇 쪽부터";
      } else if (prefer_front_) {
        front_note_ = " · 정면 모름 — 로봇 쪽부터";
      }
      candidates_ = approach_candidates(initial_, now_pose, distance_, mount_, aim_yaw_, offs);
      start_pose_ = now_pose;
      cand_reason_.assign(candidates_.size(), "");
      cand_ok_.assign(candidates_.size(), false);
      cand_idx_ = 0;
      next_ = 0;
      trims_ = 0;
      realigns_ = 0;
      after_alignment_ = false;
      active_ = true;
      ++epoch_;
      if (direct_align_ready(now_pose)) {
        stop_since_.reset();
        publish_candidates();
        set_state("wait_stop", "이미 표적 앞 " + num(pivot_distance(initial_, now_pose, mount_)) + " m — Nav2 없이 제자리 정렬·직진/후진으로 맞춤");
      } else {
        next_candidate();
      }
      r.success = true;
      r.message = "받음 — ~/state·~/status 를 볼 것";
    } catch (const std::exception& e) {
      r.success = false;
      r.message = e.what();
    }
  }

  void fail(const std::string& why) { begin_cancel("failed", why); }
  void begin_cancel(const std::string& terminal, const std::string& why) {
    if (phase_ == "cancelling" || phase_ == "stop_unconfirmed") return;
    ++epoch_;
    if (cmd_owned_) publish_cmd(0.0, 0.0);
    for (auto& [id, cancel] : active_goals_) cancel();   // Nav2 목표·발사 동작(다리가 x) 취소
    terminal_ = terminal;
    terminal_reason_ = why;
    stop_since_.reset();
    set_state("cancelling", why);
  }
  void finish(const std::string& phase, const std::string& why) {
    active_ = false;
    cmd_owned_ = false;
    set_state(phase, why);
  }

  // ---------------- 액션 보내기 (epoch 가 바뀌면 늦게 온 응답은 버리고 취소)
  template <class A>
  void send(typename rclcpp_action::Client<A>::SharedPtr client, const typename A::Goal& goal,
            std::function<void(const typename rclcpp_action::ClientGoalHandle<A>::WrappedResult*)> done, bool track = true) {
    // track=false: 차체를 움직이지 않는 요청(경로 계획) — 취소·정지 확인에서 기다리지 않는다. 응답이 늦거나 안 와도
    // (2026-11-23 실물: 부하로 계획 5 s 초과 뒤 stop_unconfirmed 에 갇힘) epoch 로 늦은 결과만 버린다
    using GH = rclcpp_action::ClientGoalHandle<A>;
    const int token = epoch_;
    if (track) ++pending_;
    typename rclcpp_action::Client<A>::SendGoalOptions opt;
    opt.goal_response_callback = [this, token, done, client, track](typename GH::SharedPtr h) {
      if (track) --pending_;
      if (!h) {
        if (token == epoch_) done(nullptr);
        return;
      }
      const std::string id = rclcpp_action::to_string(h->get_goal_id());
      if (track) active_goals_[id] = [client, h] { client->async_cancel_goal(h); };
      if (token != epoch_) client->async_cancel_goal(h);
    };
    opt.result_callback = [this, token, done](const typename GH::WrappedResult& w) {
      active_goals_.erase(rclcpp_action::to_string(w.goal_id));
      if (token != epoch_) return;
      try {
        done(&w);
      } catch (const std::exception& e) {
        fail(std::string("액션 결과 처리 실패: ") + e.what());
      }
    };
    client->async_send_goal(goal, opt);
  }

  geometry_msgs::msg::PoseStamped goal_pose(double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = map_frame_;
    ps.header.stamp = now();
    ps.pose.position.x = x;
    ps.pose.position.y = y;
    ps.pose.orientation.z = std::sin(yaw / 2);
    ps.pose.orientation.w = std::cos(yaw / 2);
    return ps;
  }
  bool clear(const Candidate& c) { return !clearance_ || (grid_fresh() && candidate_clear(grid_view(), c, xyz(*target_), radius_, blocked_cost_, sight_margin_, sight_blocked_cost_)); }

  // 지금 서 있는 자리·짧은 직진(후진) 길: 라이다가 뒤를 못 봐 막 켠 지도에서는 로봇 뒤가 모르는 칸이다(2026-12-14 실물). 모르는 칸은 봐주고
  // (표적은 카메라가 지금 보고 있어 시선도) 장애물 칸은 그대로 막는다. Nav2 로 갈 후보 자리는 위 clear 로 엄하게
  bool clear_near(const Candidate& c) {
    if (!clearance_) return true;
    return grid_fresh() && candidate_clear(grid_view(), c, xyz(*target_), radius_, blocked_cost_, sight_margin_, sight_blocked_cost_, near_unknown_);
  }

  ClearCheck check(const Candidate& c) {
    if (!clearance_) return {};
    if (!grid_fresh()) return {Block::kBadGrid, -1, c.base_x, c.base_y};
    return candidate_check(grid_view(), c, xyz(*target_), radius_, blocked_cost_, sight_margin_, sight_blocked_cost_);
  }

  void next_candidate() {
    if (clearance_ && !grid_fresh()) return fail("global costmap 이 오래됨");
    while (next_ < candidates_.size()) {
      const size_t idx = next_;
      const Candidate c = candidates_[next_++];
      // 한 번에 움직이는 거리 한도: 곧은 거리로 먼저 거르고, 계획된 경로 길이로 다시 본다(planned)
      const double straight = std::hypot(c.base_x - start_pose_.x, c.base_y - start_pose_.y);
      if (straight > max_travel_) {
        cand_reason_[idx] = "이동 " + num(straight) + " m > 한도 " + num(max_travel_) + " m";
        continue;
      }
      const auto chk = check(c);
      if (!chk.ok()) {
        cand_reason_[idx] = std::string(block_name(chk.block)) + (chk.cost > 0 ? " (비용 " + std::to_string(chk.cost) + ")" : "");
        continue;
      }
      cand_ = c;
      cand_idx_ = idx;
      cand_reason_[idx] = "경로 계획 중";
      publish_candidates();
      Plan::Goal g;
      g.goal = goal_pose(c.base_x, c.base_y, c.base_yaw);
      g.planner_id = planner_id_;
      g.use_start = false;
      set_state("planning", "후보 " + std::to_string(idx + 1) + " x=" + num(c.base_x) + " y=" + num(c.base_y) + front_note_);
      send<Plan>(planner_, g, [this](const rclcpp_action::ClientGoalHandle<Plan>::WrappedResult* w) { planned(w); }, false);
      return;
    }
    publish_candidates();
    fail("통과한 후보 자리가 없음 — " + reason_summary());
  }

  // 후보별 막힌 까닭 요약 (같은 까닭은 개수로)
  std::string reason_summary() const {
    std::map<std::string, int> n;
    for (const auto& r : cand_reason_) {
      if (r.empty()) continue;
      std::string k = r.substr(0, r.find(" (비용"));
      if (k.rfind("이동 ", 0) == 0) k = "이동 한도 " + num(max_travel_) + " m 밖";
      else if (k.rfind("경로 ", 0) == 0 && k.find("한도") != std::string::npos) k = "경로가 이동 한도 밖";
      ++n[k];
    }
    std::string s;
    for (const auto& [k, c] : n) s += (s.empty() ? "" : " · ") + k + " " + std::to_string(c);
    return s.empty() ? "후보 없음" : s;
  }

  void planned(const rclcpp_action::ClientGoalHandle<Plan>::WrappedResult* w) {
    if (!w || w->code != rclcpp_action::ResultCode::SUCCEEDED || w->result->path.poses.empty()) {
      cand_reason_[cand_idx_] = "경로 없음";
      return next_candidate();
    }
    const auto& path = w->result->path;
    const auto& end = path.poses.back().pose.position;
    if (path.header.frame_id != map_frame_ || !std::isfinite(end.x + end.y) ||
        std::hypot(end.x - cand_.base_x, end.y - cand_.base_y) > distance_tol_) {
      cand_reason_[cand_idx_] = "경로 끝이 자리와 다름";
      return next_candidate();
    }
    std::vector<Vec3> pts;
    pts.push_back({start_pose_.x, start_pose_.y, 0.0});
    for (const auto& ps : path.poses) pts.push_back({ps.pose.position.x, ps.pose.position.y, 0.0});
    const double len = path_length(pts);
    if (len > max_travel_) {
      cand_reason_[cand_idx_] = "경로 " + num(len) + " m > 한도 " + num(max_travel_) + " m";
      return next_candidate();
    }
    cand_reason_[cand_idx_] = "고름 (경로 " + num(len) + " m)";
    cand_ok_[cand_idx_] = true;
    publish_candidates();
    if (!motion_) {
      return finish("preview_ready", "후보 x=" + num(cand_.base_x) + " y=" + num(cand_.base_y) +
                                         " yaw=" + num(deg(cand_.base_yaw), 1) + "° · 회전축 " + num(mount_.x, 4) + " " +
                                         num(mount_.y, 4) + " " + num(mount_.z, 4) + " m · 발사대 각 " +
                                         num(launcher_pitch_deg_, 1) + "° 고정" +
                                         (mount_calibrated_ ? "" : " · mount_calibrated=false(임시 장착값)"));
    }
    if (!from_map_ && !stamp_fresh(target_->header.stamp, target_fresh_)) return fail("경로 계획 중 표적 관측이 오래됨");
    if (!clear(cand_)) return fail("경로 계획 중 후보 자리 costmap 이 바뀜");
    navigate(goal_pose(cand_.base_x, cand_.base_y, cand_.base_yaw), "approaching");
  }

  void navigate(const geometry_msgs::msg::PoseStamped& ps, const std::string& phase) {
    Nav::Goal g;
    g.pose = ps;
    set_state(phase);
    send<Nav>(nav_, g, [this](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult* w) {
      if (!w || w->code != rclcpp_action::ResultCode::SUCCEEDED) return fail("Nav2 이동 실패·거절");
      after_alignment_ = phase_ == "aligning";
      stop_since_.reset();
      set_state("wait_stop");
    });
  }

  void publish_cmd(double linear, double angular) {
    geometry_msgs::msg::Twist t;
    t.linear.x = linear;
    t.angular.z = angular;
    cmd_pub_->publish(t);
  }
  bool live_fire() { return latest_fire_ && stamp_fresh(latest_fire_->header.stamp, target_fresh_); }
  // 지도 불 중 최근(mapped_fire_freshness_s)에 받은 것만 — 지도에서 지워진 불은 다리가 더 내지 않아 빠진다. 자리를 알면 가장 가까운 것
  Fire::SharedPtr nearest_mapped(const Pose* at) {
    Fire::SharedPtr best;
    double best_d = 1e18;
    for (auto it = mapped_.begin(); it != mapped_.end();) {
      if (mono() - it->second.at > mapped_fresh_) {
        it = mapped_.erase(it);
        continue;
      }
      const auto& f = it->second.fire;
      const double d = at ? std::hypot(f->position.x - at->x, f->position.y - at->y) : 0.0;
      if (!best || d < best_d) best = f, best_d = d;
      ++it;
    }
    return best;
  }
  bool target_ready() {
    return target_ && stamp_fresh(target_->header.stamp, target_fresh_) &&
           rclcpp::Time(target_->header.stamp, get_clock()->get_clock_type()) >= reacquire_from_;
  }
  bool odom_fresh() { return odom_ && mono() - odom_at_ <= sensor_fresh_ && stamp_fresh(odom_->header.stamp, sensor_fresh_); }
  // 거리 맞춤 전에 받아 주는 거리 오차 (맞춤을 끄면 최종 허용 그대로)
  double coarse_limit() const { return trim_enabled_ ? trim_max_ : distance_tol_; }
  // 지금 자리: 회전축–표적 거리 d 가 limit 안인지 보고 좌우 오차를 낸다
  double measure(Pose& out, double& d, double limit) {
    out = pose();
    const Vec3 t = xyz(*target_);
    d = pivot_distance(t, out, mount_);
    if (std::fabs(d - distance_) > limit)
      throw AimError("회전축–표적 거리 " + num(d, 3) + " m 가 허용 밖" +
                     (limit > distance_tol_ ? " (거리 맞춤 한계 ±" + num(limit, 2) + " m)" : ""));
    return heading_error(t, out, mount_, aim_yaw_);
  }

  // 시작할 때 이미 정지 거리 ± 거리 맞춤 한계 안이고 거의 앞을 보면 Nav2 로 가지 않는다: Nav2(RPP 제자리 회전)는 후진을 못 해, 가까울 때
  // 뒤쪽 자리로 가려면 돌아서 표적을 놓친다. 맞춤 길에 장애물이 있거나 정면부터 보기를 켰으면 예전대로 후보 자리
  bool direct_align_ready(const Pose& b) {
    if (!motion_ || !direct_align_ || !trim_enabled_ || yaw_mode_ != "yaw_rate" || prefer_front_) return false;
    const Vec3 t = xyz(*target_);
    const double s = pivot_distance(t, b, mount_) - distance_;
    if (std::fabs(s) > trim_max_ || std::fabs(heading_error(t, b, mount_, aim_yaw_)) > yaw_max_err_) return false;
    Pose a = b;
    a.yaw = body_yaw_for_target(t, b, mount_, aim_yaw_);
    for (double f : {0.0, 0.5, 1.0})
      if (!clear_near(candidate_at(moved_straight(a, s * f), mount_, distance_))) return false;
    return true;
  }

  // 거리 맞춤: Nav2 도착 허용(xy_goal_tolerance)이 거리 허용보다 넓어 멈춘 자리가 멀거나 가깝다.
  // 좌우 정렬 뒤 발사대가 차체 앞을 향하므로 /cmd_vel linear.x 직진·후진만으로 회전축–표적 거리를 맞춘다(회전 없음)
  void start_trim(const Pose& ps, double d) {
    if (!stopped() || goals_outstanding()) throw AimError("거리 맞춤 전에 Nav2 가 끝나고 정지해 있어야 함");
    const Vec3 t = xyz(*target_);
    const double fwd = forward_alignment(t, ps, mount_);
    if (fwd < trim_min_cos_) throw AimError("발사대가 차체 앞쪽을 향하지 않아 직진으로 거리를 맞출 수 없음");
    const double s = (d - distance_) / fwd;   // + 앞으로
    for (double f : {0.5, 1.0})
      if (!clear_near(candidate_at(moved_straight(ps, s * f), mount_, distance_)))
        throw AimError("거리 맞춤 길(" + num(s, 2) + " m) 의 costmap 여유가 없음");
    ++trims_;
    cmd_owned_ = true;
    set_state("distance_trim", "회전축–표적 거리 " + num(d, 3) + " m → " + num(distance_, 2) + " m (" +
                                   std::to_string(trims_) + "/" + std::to_string(trim_attempts_) + ")");
  }

  // 리모컨 오토(SWB 위): 섀시가 /cmd_vel 을 받는 상태. 2026-11-23 실물에서 수동(control_mode 0)이면 회전 명령이 무시돼 8 s 시간 초과
  bool remote_auto() {
    return base_ && mono() - base_at_ <= status_fresh_ && stamp_fresh(base_->header.stamp, status_fresh_) &&
           static_cast<int>(base_->control_mode) == auto_mode_;
  }

  // 운용 화면용 점검·수치 (5 Hz). 점검은 start() 가 보는 조건과 같은 기준
  void publish_metrics() {
    limo_fire_msgs::msg::AimMetrics m;
    m.header.frame_id = map_frame_;
    m.header.stamp = now();
    m.state = phase_;
    Pose ps;
    bool have_pose = false;
    try {
      ps = pose();
      have_pose = true;
    } catch (const std::exception&) {
    }
    const auto f = live_fire() ? latest_fire_ : nearest_mapped(have_pose ? &ps : nullptr);
    m.target_ok = f != nullptr;
    if (f) {
      m.target_id = f->id;
      m.target_confidence = f->confidence;
      m.target_age_s = (now() - rclcpp::Time(f->header.stamp, get_clock()->get_clock_type())).seconds();
    }
    bool mount_ok = false;
    try {
      read_mount();
      mount_ok = true;
    } catch (const std::exception&) {
    }
    m.pose_ok = have_pose;
    m.odom_ok = odom_fresh();
    m.stopped = stopped();
    m.costmap_ok = grid_fresh();
    m.mount_ok = mount_ok;
    m.drive_mode_ok = yaw_mode_ == "nav2" || (yaw_drive_verified_ && yaw_drive_ready());
    m.control_mode = base_ ? static_cast<int8_t>(base_->control_mode) : static_cast<int8_t>(-1);
    m.remote_auto_ok = !require_auto_ || remote_auto();
    m.launcher_state = launcher_state_;
    m.launcher_ok = !auto_fire_ || launcher_usable();
    m.motion_enabled = motion_;
    m.auto_fire_enabled = auto_fire_;
    m.mount_calibrated = mount_calibrated_;
    m.desired_distance_m = distance_;
    m.distance_tolerance_m = distance_tol_;
    m.yaw_tolerance_deg = deg(yaw_tol_);
    m.aim_yaw_bias_deg = deg(aim_bias_);
    m.max_travel_m = max_travel_;
    m.prefer_target_front = prefer_front_;
    const auto ft = (active_ && target_) ? target_ : f;
    if (ft && ft->facing_valid && have_pose && mount_ok) {
      try {
        double o0 = 0;
        bool ok = false;
        front_first_offsets(xyz(*ft), ps, mount_, ft->facing_yaw, offsets_, front_max_turn_, o0, ok);
        m.facing_valid = true;
        m.front_offset_deg = deg(o0);
      } catch (const std::exception&) {
      }
    }
    const auto t = (active_ && target_) ? target_ : f;
    if (have_pose && mount_ok && t && t->position_valid) {
      try {
        const Vec3 tv = xyz(*t);
        m.pivot_distance_m = pivot_distance(tv, ps, mount_);
        m.lateral_deg = deg(heading_error(tv, ps, mount_, aim_yaw_));
        m.geometry_valid = true;
      } catch (const std::exception&) {
      }
    }
    metrics_pub_->publish(m);
  }

  // 지도 위 후보 표시(운용 화면·RViz): 정지 거리 고리(± 허용), 이동 한도 원, 후보 자리 7 개와 번호·막힌 까닭
  void publish_candidates() {
    using visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray a;
    Marker clr;
    clr.header.frame_id = map_frame_;
    clr.action = Marker::DELETEALL;
    a.markers.push_back(clr);
    auto mk = [&](const std::string& ns, int id, int type, float r, float g, float b) {
      Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = now();
      m.frame_locked = true;
      m.ns = ns;
      m.id = id;
      m.type = type;
      m.action = Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 0.9f;
      return m;
    };
    auto ring = [&](const std::string& ns, int id, double cx, double cy, double rr, double w, float r, float g, float b) {
      auto m = mk(ns, id, Marker::LINE_STRIP, r, g, b);
      m.scale.x = w;
      for (int k = 0; k <= 72; ++k) {
        geometry_msgs::msg::Point q;
        q.x = cx + rr * std::cos(2 * M_PI * k / 72);
        q.y = cy + rr * std::sin(2 * M_PI * k / 72);
        m.points.push_back(q);
      }
      a.markers.push_back(m);
    };
    ring("aim_ring", 0, initial_.x, initial_.y, distance_, 0.02, 0.12f, 0.62f, 0.33f);
    ring("aim_ring", 1, initial_.x, initial_.y, distance_ - distance_tol_, 0.006, 0.12f, 0.62f, 0.33f);
    ring("aim_ring", 2, initial_.x, initial_.y, distance_ + distance_tol_, 0.006, 0.12f, 0.62f, 0.33f);
    if (max_travel_ <= 5.0) ring("aim_travel", 0, start_pose_.x, start_pose_.y, max_travel_, 0.01, 0.88f, 0.48f, 0.12f);   // 크면(사실상 끔) 안 그림
    for (size_t i = 0; i < candidates_.size(); ++i) {
      const auto& c = candidates_[i];
      const auto& why = i < cand_reason_.size() ? cand_reason_[i] : std::string();
      float r = 0.6f, g = 0.6f, b = 0.6f;                            // 아직 안 봄
      if (i < cand_ok_.size() && cand_ok_[i]) r = 0.12f, g = 0.62f, b = 0.33f;   // 고름
      else if (why == "경로 계획 중") r = 0.18f, g = 0.49f, b = 0.82f;
      else if (!why.empty()) r = 0.84f, g = 0.15f, b = 0.24f;        // 막힘
      auto d = mk("aim_cand", static_cast<int>(i), Marker::CYLINDER, r, g, b);
      d.pose.position.x = c.base_x;
      d.pose.position.y = c.base_y;
      d.scale.x = d.scale.y = 0.12;
      d.scale.z = 0.02;
      a.markers.push_back(d);
      auto t = mk("aim_cand_text", static_cast<int>(i), Marker::TEXT_VIEW_FACING, 0.15f, 0.18f, 0.22f);
      t.pose.position.x = c.base_x;
      t.pose.position.y = c.base_y - 0.12;
      t.scale.z = 0.07;
      t.text = std::to_string(i + 1) + (why.empty() ? "" : " " + why);
      a.markers.push_back(t);
    }
    cand_pub_->publish(a);
  }

  void tick() {
    if (++tick_n_ % 2 == 0) publish_metrics();
    if (!active_) return;
    if (cmd_owned_ && phase_ != "yaw_aligning" && phase_ != "distance_trim") publish_cmd(0.0, 0.0);
    const double elapsed = mono() - phase_at_;
    try {
      if (phase_ == "planning" && elapsed > plan_timeout_) {
        fail("경로 계획 시간 초과");
      } else if (phase_ == "approaching" || phase_ == "aligning") {
        if (elapsed > nav_timeout_) fail("Nav2 이동 시간 초과");
      } else if (phase_ == "wait_stop" || phase_ == "cancelling" || phase_ == "stop_unconfirmed") {
        bool settled = stopped();
        if (phase_ != "wait_stop") settled = settled && !goals_outstanding();
        if (settled) {
          if (!stop_since_) stop_since_ = mono();
        } else {
          stop_since_.reset();
        }
        if (stop_since_ && mono() - *stop_since_ >= stop_dwell_) {
          if (phase_ != "wait_stop") return finish(terminal_, terminal_reason_);
          cmd_owned_ = false;
          reacquire_from_ = now();
          set_state("reacquiring");
        } else if (elapsed > reacquire_timeout_) {
          if (phase_ == "wait_stop") fail("정지를 확인하지 못함");
          else if (phase_ == "cancelling") set_state("stop_unconfirmed", "로봇 정지와 남은 Nav2·발사 목표를 직접 확인");
        }
      } else if (phase_ == "reacquiring") {
        if (target_ready()) {
          Pose ps;
          double d = 0;
          const double err = measure(ps, d, coarse_limit());
          const bool distance_ok = std::fabs(d - distance_) <= distance_tol_;
          if (!after_alignment_) {
            if (yaw_mode_ == "nav2") {
              navigate(goal_pose(ps.x, ps.y, body_yaw_for_target(xyz(*target_), ps, mount_, aim_yaw_)), "aligning");
            } else {
              if (!stopped() || goals_outstanding()) throw AimError("제자리 회전 전에 Nav2 가 끝나고 정지해 있어야 함");
              if (!yaw_drive_ready()) throw AimError("제자리 회전 전에 LIMO 주행 모드가 바뀜");
              if (std::fabs(err) > yaw_max_err_) throw AimError("처음 좌우 오차가 제자리 회전 한계를 넘음");
              if (!clear_near(candidate_at(ps, mount_, distance_))) throw AimError("제자리 회전 전에 costmap 여유가 바뀜");
              cmd_owned_ = true;
              yaw_start_err_ = err;
              set_state("yaw_aligning", "좌우 오차 " + num(deg(err), 1) + "°");
            }
          } else if (!distance_ok) {
            // 정렬은 됐는데 거리가 허용 밖: 직진으로 맞추고 다시 정렬 (attempts 번까지)
            if (!trim_enabled_) {
              fail("회전축–표적 거리 " + num(d, 3) + " m 가 허용 밖");
            } else if (trims_ >= trim_attempts_) {
              fail("거리 맞춤 " + std::to_string(trims_) + " 번 뒤에도 회전축–표적 거리 " + num(d, 3) + " m 가 허용 밖");
            } else {
              start_trim(ps, d);
            }
          } else if (std::fabs(err) > yaw_tol_ && yaw_mode_ == "yaw_rate" && realigns_ < 3) {
            ++realigns_;   // 멈춘 뒤 다시 재니 허용 밖: 실패로 끝내지 않고 다시 정렬 (세 번까지)
            after_alignment_ = false;
          } else if (std::fabs(err) > yaw_tol_) {
            fail("정렬 뒤 좌우 오차 " + num(deg(err), 1) + "° 가 허용 밖" +
                 (yaw_mode_ == "nav2" ? " (nav2 정렬은 Nav2 yaw_goal_tolerance 안에서 멈춤 — 차동·메카넘이면 yaw_rate)" : ""));
          } else {
            aimed(ps, err);
          }
        } else if (elapsed > reacquire_timeout_) {
          fail("이동 뒤 표적을 다시 보지 못함");
        }
      } else if (phase_ == "yaw_aligning") {
        if (elapsed > yaw_timeout_) throw AimError("제자리 정렬 시간 초과");
        if (!target_ready() || !odom_fresh()) throw AimError("제자리 정렬 중 표적·오도메트리가 끊김");
        if (!yaw_drive_ready()) throw AimError("제자리 정렬 중 LIMO 주행 모드가 바뀜");
        Pose ps;
        double d = 0;
        const double err = measure(ps, d, coarse_limit());
        if (!clear_near(candidate_at(ps, mount_, distance_))) throw AimError("제자리 정렬 중 costmap 여유가 바뀜");
        if (std::fabs(err) > yaw_max_err_) throw AimError("좌우 오차가 정렬 한계를 넘음");
        // 가운데(yaw_rate_stop_deg)까지 돈다 — 허용(yaw_tolerance_deg) 안에 들자마자 서면 늘 돌아온 쪽 가장자리에 섰다
        // (2026-11-23 실물 −1.35° 에서 쏴 왼쪽으로 빗나감). 허용 안에서 반대쪽으로 넘어가면 되돌지 않고 거기서 선다(왔다 갔다 방지)
        const bool overshot = err * yaw_start_err_ < 0.0 && std::fabs(err) <= yaw_tol_;
        const double rate = overshot ? 0.0 : yaw_rate_command(err, yaw_stop_, yaw_gain_, yaw_min_, yaw_max_);
        publish_cmd(0.0, rate);
        if (rate == 0.0) {
          after_alignment_ = true;
          stop_since_.reset();
          set_state("wait_stop", "좌우 오차 " + num(deg(err), 1) + "°");
        }
      } else if (phase_ == "distance_trim") {
        if (elapsed > trim_timeout_) throw AimError("거리 맞춤 시간 초과");
        if (!target_ready() || !odom_fresh()) throw AimError("거리 맞춤 중 표적·오도메트리가 끊김");
        Pose ps;
        double d = 0;
        measure(ps, d, trim_max_);
        if (forward_alignment(xyz(*target_), ps, mount_) < trim_min_cos_)
          throw AimError("거리 맞춤 중 발사대가 차체 앞쪽에서 벗어남");
        if (!clear_near(candidate_at(moved_straight(ps, std::clamp(d - distance_, -0.10, 0.10)), mount_, distance_)))
          throw AimError("거리 맞춤 중 가는 쪽에 장애물");
        const double v = distance_trim_speed(d - distance_, trim_deadband_, trim_gain_, trim_min_v_, trim_max_v_);
        publish_cmd(v, 0.0);
        if (v == 0.0) {
          after_alignment_ = false;   // 직진 뒤 좌우를 다시 확인·정렬
          stop_since_.reset();
          set_state("wait_stop", "회전축–표적 거리 " + num(d, 3) + " m");
        }
      } else if (phase_ == "wait_shot") {
        if (elapsed > shot_timeout_) {
          for (auto& [id, cancel] : active_goals_) cancel();
          ++epoch_;
          finish("shot_unconfirmed", "발사대 응답 시간 초과 — 다시 하기 전에 기구 확인");
        }
      }
    } catch (const std::exception& e) {
      fail(e.what());
    }
  }

  void aimed(const Pose& ps, double err) {
    if (!stopped()) throw AimError("조준 확인 전에 로봇이 움직임");
    if (!clear_near(candidate_at(ps, mount_, distance_))) throw AimError("조준 자리 costmap 여유를 확인하지 못함");
    if (!auto_fire_)
      return finish("aim_ready", "좌우 오차 " + num(deg(err), 1) + "° · 발사대 각 " + num(launcher_pitch_deg_, 1) +
                                     "° 고정 · 발사는 하지 않음");
    if (goals_outstanding()) throw AimError("발사 전에 Nav2 목표가 남아 있음");
    if (!launch_->action_server_is_ready()) throw AimError("발사대 액션이 없음");
    if (!launcher_usable()) throw AimError("발사대 상태가 '" + launcher_state_ + "' — 발사하지 않음");
    Launch::Goal g;
    g.mode = Launch::Goal::SHOT;
    set_state("wait_shot", "장전+발사 한 번 요청 (좌우 오차 " + num(deg(err), 1) + "°)");
    send<Launch>(launch_, g, [this](const rclcpp_action::ClientGoalHandle<Launch>::WrappedResult* w) {
      if (!w) return finish("shot_rejected", "발사대 액션이 목표를 받지 않음");
      const std::string msg = w->result ? w->result->message : "";
      if (w->code == rclcpp_action::ResultCode::SUCCEEDED && w->result->success)
        return finish("shot_done", "펌웨어가 장전·발사를 마쳤다고 응답 — 공의 비행·명중은 재지 않음");
      if (msg.rfind("거절", 0) == 0) return finish("shot_rejected", msg);
      finish("shot_unconfirmed", msg.empty() ? "발사대 동작이 끝나지 않음 — 기구 확인" : msg);
    });
  }

  // 설정
  int realigns_ = 0;
  bool direct_align_ = true, near_unknown_ = true, clearance_ = true;
  bool motion_, mount_calibrated_, yaw_drive_verified_, auto_fire_;
  std::string map_frame_, base_frame_, launcher_frame_, yaw_mode_, planner_id_;
  double max_launcher_tilt_, launcher_pitch_deg_, distance_, distance_tol_, radius_, sight_margin_, target_fresh_,
      mapped_fresh_, shift_limit_, min_conf_, sensor_fresh_, status_fresh_, costmap_fresh_, tf_fresh_, max_base_tilt_, plan_timeout_, nav_timeout_,
      reacquire_timeout_, stop_dwell_, stop_lin_, stop_ang_, yaw_tol_, yaw_stop_, aim_bias_, yaw_gain_, yaw_min_, yaw_max_, yaw_timeout_,
      yaw_max_err_, shot_timeout_;
  bool trim_enabled_;
  double trim_max_, trim_deadband_, trim_gain_, trim_min_v_, trim_max_v_, trim_timeout_, trim_min_cos_;
  int trim_attempts_;
  double max_travel_;
  bool require_auto_;
  int auto_mode_;
  int blocked_cost_, sight_blocked_cost_;
  std::vector<double> offsets_;
  bool prefer_front_ = false;
  double front_max_turn_ = 0.0;
  std::string front_note_;   // 이번 조준의 후보 고리 기준 (상태 글에 붙임)
  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::Client<Plan>::SharedPtr planner_;
  rclcpp_action::Client<Launch>::SharedPtr launch_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_, status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<limo_fire_msgs::msg::AimMetrics>::SharedPtr metrics_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cand_pub_;
  rclcpp::Subscription<Fire>::SharedPtr fire_sub_, mapped_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<limo_msgs::msg::LimoStatus>::SharedPtr base_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr launcher_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, cancel_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::string bias_store_, distance_store_;
  // 상태
  std::string phase_ = "idle", terminal_ = "cancelled", terminal_reason_, launcher_state_ = "unknown";
  bool active_ = false, after_alignment_ = false, cmd_owned_ = false;
  int epoch_ = 0, pending_ = 0, trims_ = 0, tick_n_ = 0;
  Pose start_pose_{};
  std::vector<std::string> cand_reason_;
  std::vector<bool> cand_ok_;
  size_t cand_idx_ = 0;
  std::map<std::string, std::function<void()>> active_goals_;
  double phase_at_ = 0, odom_at_ = -1e9, base_at_ = -1e9, grid_at_ = -1e9;
  std::optional<double> stop_since_;
  Fire::SharedPtr latest_fire_, target_;
  struct Mapped {
    Fire::SharedPtr fire;
    double at;   // 받은 때 (mono)
  };
  std::map<std::string, Mapped> mapped_;
  bool from_map_ = false;   // 표적을 카메라가 아니라 지도에서 골랐음
  Vec3 initial_, mount_;
  double mount_yaw_ = 0, aim_yaw_ = 0, yaw_start_err_ = 0;
  std::vector<Candidate> candidates_;
  size_t next_ = 0;
  Candidate cand_{};
  nav_msgs::msg::Odometry::SharedPtr odom_;
  limo_msgs::msg::LimoStatus::SharedPtr base_;
  nav_msgs::msg::OccupancyGrid::SharedPtr grid_;
  rclcpp::Time reacquire_from_{0, 0, RCL_ROS_TIME};
};

}  // namespace limo_fire_hardware

namespace {
std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }
}  // namespace

int main(int argc, char** argv) {
  // 우리 신호 처리: rclcpp 기본 처리기는 Ctrl+C 에 바로 컨텍스트를 닫아, 끄기 전 Nav2·발사 취소를 보낼 수 없다
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  struct sigaction sa {};
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  int code = 0;
  try {
    auto node = std::make_shared<limo_fire_hardware::ApproachAim>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    while (rclcpp::ok() && !g_stop) exec.spin_once(std::chrono::milliseconds(100));
    node->close();
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (rclcpp::ok() && node->goals_outstanding() && std::chrono::steady_clock::now() < end)
      exec.spin_once(std::chrono::milliseconds(50));
    if (node->goals_outstanding())
      RCLCPP_ERROR(node->get_logger(), "끌 때 Nav2·발사 취소를 확인하지 못함 — 로봇 정지를 직접 확인");
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("approach_aim"), "%s", e.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}
