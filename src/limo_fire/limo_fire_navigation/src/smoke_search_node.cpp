// 연기 모드를 켜면 이어서 하는 일: 한 바퀴 초음파 → 허프로 시작 자세 확인 → 지도에서 뽑은 경유지를 한 번씩 돌며 사람 수색 (README "연기 속 수색").
// smoke_mode 는 고치지 않고 바깥에서 얹는다: 돌기는 smoke_mode 가 하고(spin_localize), 이 노드는 같은 메아리를 모아
//   벽 선(sonar_lines.hpp)으로 펴서 지도 전체에서 후보를 찾고, 후보마다 빔 모델로 다시 맞춰(spin_beam_locate) 가장 잘 맞는 자세를
//   /initialpose 로 준다. 켜기 직전 라이다 위치는 안 본다(hough.use_prior: false) — 다른 자리도 비슷하게 맞으면 출발하지 않는다
//   (한 바퀴 뒤 smoke_mode 가 스스로 찾은 자세는 이걸로 덮는다). 그다음 Nav2 로 경유지마다 가서, 안 본 쪽으로 서서 멈춘 동안 사람을 센다.
// 사람 = 레이더가 찾고 열화상이 확인한 것. 레이더 후보 = 멈춰 있을 때 같은 자리로 여러 번 잡힌, 지도 안쪽 바닥의 표적 (달리는 동안은 벽도 움직이는 것으로 잡혀 안 셈).
//   레이더는 멈춘 사람과 상자를 구별 못 하므로(2026-12-16 실물: 빈 미로에서 5 명) 후보 앞 radar.check_dist 로 가서 그쪽을 보고, 열화상에 몸이 보이면 사람, 안 보이면 사람 아님.
//   radar.verify false 거나 열화상이 안 들어오면 확인 없이 레이더 후보를 바로 사람으로 센다.
//   레이더가 radar.timeout_s 넘게 안 들어오면 그동안은 열화상으로 센다(달리는 동안에도). radar.back_s 동안 다시 이어서 들어오면 레이더로 돌아간다.
//   어느 쪽으로 찾은 사람이든 수색이 끝날 때까지 남는다. 지금 무엇을 쓰는지는 smoke_search/people_sensor (뷰어가 보임).
// 시작: smoke_search/set true 로 예약하고 연기 모드를 켬 (임무 BT SearchSmokeZone 이 이렇게 함). 예약 없이 켠 연기 모드에서는 안 움직인다 (auto_start: true 면 늘 시작).
//   이미 연기 모드면 set true 로 바로 수색 (smoke_mode 의 한 바퀴가 끝난 뒤부터).
// 멈춤: set false · 연기 모드 꺼짐 · 리모컨 수동(SWB) · 위치 불확실성 큼 · 시간 초과. 멈춘 뒤 다시 하려면 set true.
// 사람을 찾으면 대피 안내 방송을 켜고(announce.service, std_srvs/SetBool — esp32_bridge 스피커) announce.hold_s 뒤 끈다. 방송한 자리에서 announce.near 안에서는 다시 안 튼다.
//   announce.stop false(기본): 가던 길을 그대로 가며 방송. true: 그 자리에 바로 멈춰(Nav2 목표 취소) 방송하고 끝나면 가던 경유지로 다시 출발.
//   방송은 가까운 사람만: 레이더는 잰 거리(announce.radar_within), 열화상은 몸 크기(body_px).
//   radar.enabled false 면 레이더를 안 보고 열화상만으로 사람을 센다.
//   스피커가 없거나 켜기에 실패하면 기다리지 않고 수색만 한다(경고). 수색을 중간에 멈추면 방송도 끈다.
// 사람을 찾는 센서 smoke_search/people_sensor (latched, 1 s 마다): radar · thermal(레이더가 안 들어와 대신) · thermal_only(radar.enabled false) · none(둘 다 안 들어옴).
// 상태 smoke_search/state (latched): idle · armed(예약) · spin · search · done(다 돎) · failed(끝까지 못 함). 사람이 읽는 글은 smoke_search/status.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "limo_fire_msgs/msg/smoke_status.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "limo_fire_navigation/smoke_search.hpp"
#include "limo_fire_navigation/sonar_lines.hpp"
#include "limo_fire_navigation/spin_localize.hpp"

namespace limo_fire_navigation {

using Nav = nav2_msgs::action::NavigateToPose;
using Marker = visualization_msgs::msg::Marker;

class SmokeSearch : public rclcpp::Node {
 public:
  SmokeSearch() : Node("smoke_search"), tf_(get_clock()), tfl_(tf_) {
    auto_start_ = declare_parameter<bool>("auto_start", false);
    explore_ = declare_parameter<bool>("explore", true);
    SearchParams sp;
    sp.clearance = declare_parameter<double>("clearance", sp.clearance);
    sp.spacing = declare_parameter<double>("spacing", sp.spacing);
    radar_fov_ = declare_parameter<double>("radar.fov_deg", 120.0) * M_PI / 180;
    radar_view_ = declare_parameter<double>("radar.view", 3.0);
    radar_frames_ = declare_parameter<int>("radar.confirm_frames", 10);
    radar_settle_ = declare_parameter<double>("radar.settle", 0.5);
    radar_merge_ = declare_parameter<double>("radar.merge", 0.6);
    radar_margin_ = declare_parameter<double>("radar.wall_margin", 0.1);
    radar_slack_ = declare_parameter<double>("radar.wall_slack", 0.35);
    verify_ = declare_parameter<bool>("radar.verify", true);
    check_dist_ = declare_parameter<double>("radar.check_dist", 0.9);
    check_side_ = declare_parameter<double>("radar.check_side", 0.6);
    check_max_ = declare_parameter<int>("radar.check_max", 6);
    fov_ = declare_parameter<double>("thermal_fov_deg", 55.0) * M_PI / 180;
    view_ = declare_parameter<double>("thermal_view", 3.0);
    thermal_seen_ = declare_parameter<double>("thermal_seen", 1.2);
    board_ = SearchBoard(sp);
    mirror_ = declare_parameter<bool>("thermal_mirror", false);
    fire_c_ = declare_parameter<double>("fire_c", 40.0);
    person_c_ = declare_parameter<double>("person_c", 27.0);
    person_over_ = declare_parameter<double>("person_over", 3.0);
    blob_px_ = declare_parameter<int>("blob_px", 4);
    body_px_ = declare_parameter<int>("body_px", 0);
    confirm_ = declare_parameter<int>("confirm_frames", 4);
    dwell_s_ = declare_parameter<double>("dwell", 3.0);
    total_s_ = declare_parameter<double>("timeout", 600.0);
    goal_s_ = declare_parameter<double>("goal_timeout", 60.0);
    max_sigma_ = declare_parameter<double>("max_sigma", 0.6);
    max_shift_ = declare_parameter<double>("hough.max_shift", 0.15);
    max_turn_ = declare_parameter<double>("hough.max_turn_deg", 8.0) * M_PI / 180;
    echo_max_ = declare_parameter<double>("hough.echo_max", 1.8);
    free_margin_ = declare_parameter<double>("hough.free_margin", 0.15);
    stamp_off_ = declare_parameter<double>("hough.stamp_offset", 0.09);
    imu_scale_ = declare_parameter<double>("hough.imu_scale", 0.9968);
    use_prior_ = declare_parameter<bool>("hough.use_prior", false);
    min_ratio_ = declare_parameter<double>("hough.min_ratio", 1.3);
    max_cost_ = declare_parameter<double>("hough.max_cost", 0.010);
    refine_ = declare_parameter<bool>("hough.refine.enabled", true);
    refine_p_.xy = declare_parameter<double>("hough.refine.xy", refine_p_.xy);
    refine_p_.xy_step = declare_parameter<double>("hough.refine.xy_step", refine_p_.xy_step);
    refine_p_.yaw = declare_parameter<double>("hough.refine.yaw_deg", 20.0) * M_PI / 180;
    refine_p_.yaw_step = declare_parameter<double>("hough.refine.yaw_step_deg", 1.0) * M_PI / 180;
    refine_p_.gate = declare_parameter<double>("hough.refine.gate", refine_p_.gate);
    refine_p_.near = declare_parameter<double>("hough.refine.near", refine_p_.near);
    refine_p_.far = declare_parameter<double>("hough.refine.far", refine_p_.far);
    refine_p_.echo_max = echo_max_;
    announce_on_ = declare_parameter<bool>("announce.enabled", true);
    const auto announce_service = declare_parameter<std::string>("announce.service", "/speaker/evacuation");
    const double hold = declare_parameter<double>("announce.hold_s", 17.5);
    announce_ = AnnounceTimer(hold, declare_parameter<double>("announce.near", 1.5));
    announce_stop_ = declare_parameter<bool>("announce.stop", false);
    announce_radar_ = declare_parameter<double>("announce.radar_within", 1.0);
    radar_on_ = declare_parameter<bool>("radar.enabled", true);
    const double radar_timeout = declare_parameter<double>("radar.timeout_s", 1.0);
    radar_ = RadarWatch(radar_on_, radar_timeout, declare_parameter<double>("radar.back_s", 3.0));
    use_view();
    rc_required_ = declare_parameter<bool>("rc.required", true);
    rc_auto_ = !rc_required_;
    auto_button_ = declare_parameter<int>("rc.button", 1);
    auto_value_ = declare_parameter<int>("rc.auto_value", 2);

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    const auto sensor = rclcpp::SensorDataQoS();
    status_pub_ = create_publisher<std_msgs::msg::String>("smoke_search/status", latched);
    state_pub_ = create_publisher<std_msgs::msg::String>("smoke_search/state", latched);
    sensor_pub_ = create_publisher<std_msgs::msg::String>("smoke_search/people_sensor", latched);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("smoke_search/markers", latched);
    people_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("smoke_search/people", latched);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 1);
    active_sub_ = create_subscription<std_msgs::msg::Bool>("smoke_mode/active", latched, [this](std_msgs::msg::Bool::SharedPtr m) { on_active(m->data); });
    // smoke_mode 가 한 바퀴를 도는 동안(/cmd_vel 을 직접 냄)은 Nav2 목표를 안 보낸다
    smoke_status_sub_ = create_subscription<limo_fire_msgs::msg::SmokeStatus>("smoke_mode/status", latched, [this](limo_fire_msgs::msg::SmokeStatus::SharedPtr m) { localizing_ = m->localizing; });
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("smoke_mode/map", latched, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) { on_map(*m); });
    sigma_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("smoke_mode/pose", 10, [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
      sigma_ = std::sqrt(std::max(m->pose.covariance[0], m->pose.covariance[7]));
    });
    rc_sub_ = create_subscription<sensor_msgs::msg::Joy>("rc_state", sensor, [this](sensor_msgs::msg::Joy::SharedPtr m) {
      if (!rc_required_) return;
      rc_auto_ = static_cast<int>(m->buttons.size()) > auto_button_ && m->buttons[auto_button_] == auto_value_;
      if (!rc_auto_ && phase_ != Phase::kIdle) finish("리모컨이 수동으로 바뀜");
    });
    image_sub_ = create_subscription<sensor_msgs::msg::Image>("thermal/image", sensor, [this](sensor_msgs::msg::Image::SharedPtr m) { on_thermal(*m); });
    if (radar_on_) radar_sub_ = create_subscription<geometry_msgs::msg::PoseArray>("radar/targets", sensor, [this](geometry_msgs::msg::PoseArray::SharedPtr m) { on_radar(*m); });
    for (const char* s : {"ultrasonic/front_left", "ultrasonic/front_right"})
      range_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(s, sensor, [this](sensor_msgs::msg::Range::SharedPtr m) {
        if (phase_ == Phase::kSpin && turning_ && m->range > m->min_range) raw_.push_back(*m);   // 안 들림(+inf)도 — 빔 다시 맞추기에 씀
      }));
    set_srv_ = create_service<std_srvs::srv::SetBool>("smoke_search/set", [this](std_srvs::srv::SetBool::Request::SharedPtr q, std_srvs::srv::SetBool::Response::SharedPtr r) {
      if (!q->data) {
        finish("멈추라는 요청");
        if (armed_) {
          armed_ = false;
          say("예약 취소");
          set_state("idle");
        }
        r->success = true;
      } else if (phase_ != Phase::kIdle) {
        r->message = "이미 하는 중";
        r->success = true;
      } else if (!rc_auto_) {
        r->message = "리모컨이 수동임 (SWB 위로)";
      } else if (!heard_active_) {
        r->message = "연기 모드 노드가 없음 (smoke_mode/active 를 못 받음)";
      } else if (!smoke_) {
        armed_ = true;
        say("예약됨 — 연기 모드를 켜면 한 바퀴 돌고 수색");
        set_state("armed");
        r->success = true;
      } else {
        begin_search();
        r->success = true;
      }
      if (r->message.empty()) r->message = status_;
    });
    nav_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    if (announce_on_) speaker_ = create_client<std_srvs::srv::SetBool>(announce_service);
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
    marker_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_sensor(); publish_markers(); });
    say(auto_start_ ? "준비됨 — 연기 모드를 켜면 시작" : "준비됨 — smoke_search/set true 로 예약하면 연기 모드를 켤 때 시작");
    set_state("idle");
  }

 private:
  enum class Phase { kIdle, kSpin, kSettle, kPick, kDrive, kDwell };
  struct Hot {   // 열화상
    bool fire;
    double x, y, temp;
    int hits;
    Pose2 ray;       // 마지막으로 본 카메라 자리와 방향
    int alone = 0;   // 그중 레이더가 안 들어올 때 본 장 수 — 이것이 confirm_frames 를 채워야 사람으로 셈
  };
  enum class Check { kWait, kNow, kNo };   // 확인 기다림 · 확인하러 가는 중이거나 보는 중 · 가 봤는데 체온이 없음
  struct Person {   // 레이더
    double x, y;
    int hits;      // 이번 경유지에서 잡힌 장 수
    bool sure;     // 레이더에 confirm_frames 만큼 잡힌 후보
    double temp;   // 같은 방향 열화상 최고 온도, 없으면 0
    bool near = false;   // announce.radar_within 안에서 잡힌 적 있음 — 방송할 사람
    int warm = 0;        // 가까이서 같은 방향에 몸 크기 체온이 보인 열화상 장 수
    bool person = false; // 사람으로 셈 (열화상이 확인함, 또는 확인 없이 셈)
    Check check = Check::kWait;
  };

  static double yaw_of(const geometry_msgs::msg::TransformStamped& t) { return tf2::getYaw(t.transform.rotation); }
  std::optional<Pose2> look(const std::string& to, const std::string& from, std::optional<rclcpp::Time> t = {}) {
    try {
      const auto s = t ? tf_.lookupTransform(to, from, *t) : tf_.lookupTransform(to, from, tf2::TimePointZero);
      return Pose2{s.transform.translation.x, s.transform.translation.y, yaw_of(s)};
    } catch (const tf2::TransformException&) {
      return {};
    }
  }
  double since(const rclcpp::Time& t) const { return (now() - t).seconds(); }

  void say(const std::string& s) {
    if (s == status_) return;
    status_ = s;
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
  }

  // 다른 노드(임무 BT)가 보는 상태. 글(say)을 먼저 내고 부른다
  void set_state(const char* s) {
    std_msgs::msg::String m;
    m.data = s;
    state_pub_->publish(m);
  }
  void refuse(const std::string& why) {
    say(why);
    set_state("failed");
  }

  void on_active(bool on) {
    const bool first = !heard_active_;   // 이 노드가 뜰 때 이미 켜져 있던 연기 모드에는 스스로 안 움직임
    heard_active_ = true;
    if (on == smoke_) return;
    smoke_ = on;
    if (!on) return finish("연기 모드가 꺼짐");
    const bool go = auto_start_ || armed_;
    armed_ = false;
    if (!go || first) return;
    if (!rc_auto_) return refuse("리모컨이 수동이라 시작하지 않음 (SWB 위로)");
    const auto mo = look("map", "odom"), ob = look("odom", "base_link");
    if (!ob) return refuse("바퀴 · IMU 자세(odom)가 없어 시작하지 않음");
    if (!mo && use_prior_) return refuse("지도 위 위치를 몰라 시작하지 않음");
    prior_ = mo.value_or(Pose2{0.0, 0.0, 0.0});   // use_prior 가 false 면 메아리를 지도에 놓는 임시 틀일 뿐 — 답은 이것과 상관없다
    ob0_ = *ob;
    last_yaw_ = ob->yaw;
    turned_ = 0.0;
    raw_.clear();
    echoes_.clear();
    beams_.clear();
    conv_yaw_ = ob->yaw;
    conv_turn_ = 0.0;
    still_since_.reset();
    turning_ = false;
    phase_ = Phase::kSpin;
    phase_t_ = now();
    say("한 바퀴 돌며 초음파 모으는 중");
    set_state("spin");
  }

  void on_map(const nav_msgs::msg::OccupancyGrid& m) {
    Grid g;
    g.width = m.info.width, g.height = m.info.height, g.resolution = m.info.resolution;
    g.origin_x = m.info.origin.position.x, g.origin_y = m.info.origin.position.y, g.origin_yaw = tf2::getYaw(m.info.origin.orientation);
    g.data = m.data;
    board_.set_map(g);
  }

  // 모은 메아리 중 TF 가 온 것을 odom 좌표 센서 자세로 (돈 양은 imu_scale 만큼 고침)
  void convert_echoes() {
    std::vector<sensor_msgs::msg::Range> keep;
    for (const auto& m : raw_) {
      const rclcpp::Time te = rclcpp::Time(m.header.stamp) + rclcpp::Duration::from_seconds(stamp_off_);
      const auto b = look("odom", "base_link", te), s = look("odom", m.header.frame_id, te);
      if (!b || !s) {
        if (since(te) < 1.0) keep.push_back(m);
        continue;
      }
      conv_turn_ += std::remainder(b->yaw - conv_yaw_, 2 * M_PI);
      conv_yaw_ = b->yaw;
      const Pose2 p = compose(spin_scaled_base(*b, ob0_.yaw, conv_turn_, imu_scale_), compose(inverse(*b), *s));
      beams_.push_back({p.x, p.y, p.yaw, m.range, m.field_of_view});
      if (m.range < echo_max_) echoes_.push_back({p.x, p.y, p.yaw, m.range, m.field_of_view});
    }
    raw_.swap(keep);
  }

 public:
  ~SmokeSearch() override {
    if (announce_.stop()) speaker(false);   // 끌 때 방송도 끔 (요청은 바로 나감)
  }

 private:
  void tick() {
    if (radar_.update(now().seconds())) switch_sensor();
    if (announce_.due_off(now().seconds())) speaker(false);   // 수색이 끝난 뒤에도 방송은 hold 까지
    const auto ob = look("odom", "base_link");
    if (!ob || phase_ == Phase::kIdle) return;
    if (phase_ == Phase::kSpin) return spin_tick(*ob);
    if (sigma_ > max_sigma_) return finish("위치를 믿기 어려움 (불확실성 큼)");
    if (since(start_) > total_s_) return finish("시간 초과");
    const auto rp = look("map", "base_link"), eye = look("map", "radar_link");
    if (!rp || !eye || !board_.ready()) return;
    if (phase_ == Phase::kSettle) {
      if (localizing_ || since(phase_t_) < 2.0) return;
      if (!plan(*rp)) return;
      phase_ = Phase::kPick;
    }
    if (phase_ == Phase::kDrive && since(phase_t_) > goal_s_) {
      cancel_goal();
      fail_goal("너무 오래 걸림");
    } else if (phase_ == Phase::kDwell) {
      if (looking() && (radar_.ok() || thermal_ok())) board_.mark(*eye);   // 아무 센서도 안 들어오면 본 것이 아님
      const Person* c = checking();
      if (((c && c->person) || since(phase_t_) > dwell_s_) && !holding()) {   // 방송하는 동안은 사람 곁에 머묾
        end_check("체온이 안 보임");
        phase_ = Phase::kPick;
      }
    } else if (phase_ == Phase::kPick && !holding()) {   // 방송이 끝나야 출발
      pick(*rp);
    }
  }

  void spin_tick(const Pose2& ob) {
    convert_echoes();
    const double d = std::remainder(ob.yaw - last_yaw_, 2 * M_PI);
    turned_ += d;
    last_yaw_ = ob.yaw;
    turning_ = std::fabs(d) > 0.025;   // 멈춰 선 동안의 메아리는 같은 자리 표만 늘려 벽 선을 치우치게 한다
    if (std::fabs(d) > 0.01) still_since_.reset();
    else if (!still_since_) still_since_ = now();
    const bool still = still_since_ && since(*still_since_) > 1.0;
    if (std::fabs(turned_) >= 5.76 && still) return localize(ob);
    if (since(phase_t_) > 40.0 || (still && std::fabs(turned_) > 0.5 && since(*still_since_) > 4.0))
      finish("한 바퀴를 다 못 돎 (" + std::to_string(static_cast<int>(std::fabs(turned_) * 180 / M_PI)) + "°) — 수색 안 함");
  }

  void localize(const Pose2& ob) {
    convert_echoes();
    const Pose2 base0 = spin_scaled_base(ob, ob0_.yaw, turned_, imu_scale_);   // 돈 양을 고친 지금 몸 자세 (odom)
    Pose2 found = compose(prior_, base0);
    std::string note = "지도가 없어 켜기 직전 위치를 씀";
    if (!use_prior_ && !board_.ready()) return finish("지도가 없어 첫 위치를 못 잡음 — 출발 안 함");
    if (board_.ready()) {
      const Pose2 c = compose(prior_, ob0_);
      std::vector<SonarHit> hits;
      for (const auto& l : sonar_hough_lines(echoes_, ob0_.x, ob0_.y, SonarLineParams{})) {
        const double len = std::hypot(l.x1 - l.x0, l.y1 - l.y0);
        const int n = std::max(1, static_cast<int>(std::lround(len / 0.03)));
        for (int k = 0; k <= n; ++k) {
          const double dx = l.x0 + (l.x1 - l.x0) * k / n - ob0_.x, dy = l.y0 + (l.y1 - l.y0) * k / n - ob0_.y;
          const Pose2 m = compose(prior_, Pose2{ob0_.x, ob0_.y, std::atan2(dy, dx)});
          hits.push_back({m.x, m.y, m.yaw, std::hypot(dx, dy), 0.0});
        }
      }
      SpinParams p;
      p.arc_points = 1;
      p.free_margin = free_margin_;   // 로봇에서 벽 선까지는 비어 있어야 함 — 없으면 좁은 길을 따라 밀린 자리도 똑같이 맞는다
      const size_t points = hits.size();
      const SpinResult r = spin_localize_global(make_dist_field(board_.grid(), 1.0), board_.grid(), hits, c.x, c.y, std::fabs(turned_), p);
      double dx = r.dx, dy = r.dy, dyaw = r.dyaw;
      bool ok = r.accepted;
      std::string fix;
      std::string bad = r.why;   // 못 쓰는 까닭
      std::vector<SonarBeam> beams;
      for (const auto& b : beams_) {
        const Pose2 m = compose(prior_, Pose2{b.x, b.y, b.yaw});
        beams.push_back({m.x, m.y, m.yaw, b.r, b.fov});
      }
      if (!use_prior_ && refine_ && r.inlier >= p.min_inlier) {
        // 직전 위치 없이: 허프 후보를 모두 빔으로 다시 맞춰 고른다. 비슷하게 맞는 다른 자리가 있거나 지도와 잘 안 맞으면 안 쓴다 (거를 사전이 없으므로)
        const BeamLocateResult l = spin_beam_locate(board_.grid(), beams, c.x, c.y, r.cands, refine_p_, p.alt_xy, p.alt_yaw);
        ok = false;
        if (l.best.ok) {
          char b[160];
          std::snprintf(b, sizeof(b), " · 후보 %d 개 중 고름 (비용 %.4f, 2 등/1 등 %.2f)", l.tried, l.best.cost, l.ratio);
          fix = b;
          dx = l.best.dx, dy = l.best.dy, dyaw = l.best.dyaw;
          if (l.ratio < min_ratio_) bad = "애매함 — 비슷하게 맞는 다른 자리가 있음";
          else if (l.best.cost > max_cost_) bad = "지도와 잘 안 맞음";
          else ok = true;
        } else {
          bad = "설 수 있는 자리를 못 찾음";
        }
      } else if (refine_ && r.inlier >= p.min_inlier) {
        // 허프 1 등 · 2 등이 거의 동점(애매함)이어도 다시 맞춘다 — 켜기 직전 자세에서 먼 답은 아래 max_shift · max_turn 이 거른다
        const BeamRefineResult q = spin_beam_refine(board_.grid(), beams, c.x, c.y, r.dx, r.dy, r.dyaw, refine_p_);
        if (q.ok) {
          char b[120];
          std::snprintf(b, sizeof(b), " · 다시 맞춤 %.2f m %+.1f°", std::hypot(q.dx - r.dx, q.dy - r.dy), std::remainder(q.dyaw - r.dyaw, 2 * M_PI) * 180 / M_PI);
          fix = b;
          dx = q.dx, dy = q.dy, dyaw = q.dyaw;
          ok = true;
        }
      }
      const double shift = std::hypot(dx, dy);
      char buf[400];
      if (!use_prior_ && !ok) {
        char b[400];
        std::snprintf(b, sizeof(b), "첫 위치를 못 잡음: %s%s · 메아리 %zu — 출발 안 함", bad.c_str(), fix.c_str(), echoes_.size());
        return finish(b);
      }
      const bool use = ok && (!use_prior_ || (shift <= max_shift_ && std::fabs(dyaw) <= max_turn_));
      std::snprintf(buf, sizeof(buf), "허프: 메아리 %zu 점 %zu · 유사도 %.0f %%%s · 켜기 직전에서 %.2f m %+.1f° → %s%s", echoes_.size(), points, 100 * r.inlier,
                    fix.c_str(), shift, dyaw * 180 / M_PI, use ? "씀" : "안 쓰고 켜기 직전 위치 유지", ok ? "" : (" (" + bad + ")").c_str());
      note = buf;
      if (!use_prior_) {   // 직전 위치와 견주지 않으므로 그 차는 안 적는다
        std::snprintf(buf, sizeof(buf), "첫 위치 잡음(초음파만): 메아리 %zu · 유사도 %.0f %%%s", echoes_.size(), 100 * r.inlier, fix.c_str());
        note = buf;
      }
      if (use) {
        const double cs = std::cos(dyaw), sn = std::sin(dyaw), x = found.x - c.x, y = found.y - c.y;
        found = {c.x + cs * x - sn * y + dx, c.y + sn * x + cs * y + dy, std::remainder(found.yaw + dyaw, 2 * M_PI)};
      }
    }
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    m.pose.pose = pose_msg(found);
    m.pose.covariance[0] = m.pose.covariance[7] = 0.01;
    m.pose.covariance[35] = 0.003;
    pose_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s · 자세 (%.3f, %.3f, %.1f°)", note.c_str(), found.x, found.y, found.yaw * 180 / M_PI);
    say(note);
    if (!explore_) {
      phase_ = Phase::kIdle;
      set_state("idle");
      return;
    }
    begin_search();
  }

  void begin_search() {
    start_ = phase_t_ = now();
    phase_ = Phase::kSettle;
    sigma_ = 0.0;
    hots_.clear();
    people_.clear();
    checks_ = 0;
    route_ = {};
    next_ = 0;
    fails_ = visits_ = 0;
    announce_.reset();
    publish_people();
    board_.reset_seen();
    set_state("search");
  }

  bool plan(const Pose2& rp) {
    route_ = board_.plan(rp.x, rp.y);
    if (route_.stops.empty()) {
      finish("지도에 갈 수 있는 곳이 없음");
      return false;
    }
    RCLCPP_INFO(get_logger(), "경유지 %zu 곳 · 길 %.1f m", route_.stops.size(), route_.length);
    return true;
  }

  void pick(const Pose2& rp) {
    if (!nav_->action_server_is_ready()) return finish("Nav2 가 없음");
    board_.update_reach(rp.x, rp.y);
    if (pick_check(rp)) return;
    if (next_ >= route_.stops.size()) return finish("경유지를 다 돎", visits_ > 0);
    goal_ = route_.stops[next_++];
    if (!board_.reachable(goal_.x, goal_.y)) {
      RCLCPP_WARN(get_logger(), "경유지 %zu (%.2f, %.2f) 건너뜀: 지금 지도에서 길이 막힘", next_, goal_.x, goal_.y);
      return;
    }
    goal_.yaw = board_.look(goal_.x, goal_.y);
    char b[120];
    std::snprintf(b, sizeof(b), "%zu/%zu 번째 경유지로 (%.2f, %.2f) %.0f°", next_, route_.stops.size(), goal_.x, goal_.y, goal_.yaw * 180 / M_PI);
    drive(b);
  }

  Person* checking() {
    for (auto& p : people_)
      if (p.check == Check::kNow) return &p;
    return nullptr;
  }
  // 확인을 끝냄: 그동안 사람으로 세지 않았으면 사람 아님 (나중에 지나가다 체온이 보이면 그때 셈)
  void end_check(const char* why) {
    Person* p = checking();
    if (!p) return;
    p->check = p->person ? Check::kWait : Check::kNo;
    if (!p->person) RCLCPP_INFO(get_logger(), "사람 아님 (%s): 레이더 후보 (%.2f, %.2f)", why, p->x, p->y);
  }
  // 사람으로 셈
  void accept(Person& p, const char* how) {
    p.person = true;
    RCLCPP_WARN(get_logger(), "사람 찾음 (%s): (%.2f, %.2f)", how, p.x, p.y);
    publish_people();
  }
  // 아직 확인 안 한 레이더 후보가 있으면 가까운 것부터 그 앞으로 감
  bool pick_check(const Pose2& rp) {
    if (!verify_ || !thermal_ok()) return false;
    for (;;) {
      Person* best = nullptr;
      for (auto& p : people_)
        if (p.sure && !p.person && p.check == Check::kWait && (!best || std::hypot(p.x - rp.x, p.y - rp.y) < std::hypot(best->x - rp.x, best->y - rp.y))) best = &p;
      if (!best || checks_ >= check_max_) return false;
      const auto at = board_.stand_near(best->x, best->y, 0.6, thermal_seen_, check_dist_, radar_slack_);
      best->check = Check::kNow;
      if (!at) {
        end_check("확인하러 설 자리가 없음");
        continue;
      }
      ++checks_;
      goal_ = *at;
      char b[120];
      std::snprintf(b, sizeof(b), "레이더 후보 (%.2f, %.2f) 를 열화상으로 확인하러 감", best->x, best->y);
      drive(b);
      return true;
    }
  }

  void drive(const char* what) {
    Nav::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose = pose_msg(goal_);
    rclcpp_action::Client<Nav>::SendGoalOptions o;
    const int id = ++goal_id_;
    o.goal_response_callback = [this, id](rclcpp_action::ClientGoalHandle<Nav>::SharedPtr h) {
      if (id != goal_id_ || phase_ != Phase::kDrive) {   // 답이 오기 전에 멈췄음
        if (h) nav_->async_cancel_goal(h);
        return;
      }
      if (!h) return fail_goal("Nav2 가 거절");
      handle_ = h;
    };
    o.result_callback = [this, id](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult& r) {
      if (id != goal_id_ || phase_ != Phase::kDrive) return;
      handle_.reset();
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED) return fail_goal("못 감");
      fails_ = 0;
      const bool check = checking() != nullptr;
      if (!check) ++visits_;
      phase_ = Phase::kDwell;
      phase_t_ = now();
      dwell_again_ = false;
      people_.erase(std::remove_if(people_.begin(), people_.end(), [](const Person& p) { return !p.sure; }), people_.end());
      for (auto& p : people_) p.hits = 0;
      say(progress(check ? "레이더 후보를 열화상으로 확인하는 중" : "멈춰서 살펴보는 중"));
    };
    phase_ = Phase::kDrive;
    phase_t_ = now();
    nav_->async_send_goal(goal, o);
    say(progress(what));
  }

  void fail_goal(const char* why) {
    if (checking()) {   // 후보 앞까지 못 감 — 경유지 실패로는 안 침
      end_check(why);
      phase_ = Phase::kPick;
      return;
    }
    RCLCPP_WARN(get_logger(), "경유지 (%.2f, %.2f) 건너뜀: %s", goal_.x, goal_.y, why);
    if (++fails_ >= 4) return finish("목표를 이어서 4 번 못 감");
    phase_ = Phase::kPick;
  }
  void cancel_goal() {
    ++goal_id_;
    if (handle_) nav_->async_cancel_goal(handle_);
    handle_.reset();
  }
  void finish(const std::string& why, bool done = false) {
    if (phase_ == Phase::kIdle) return;
    const bool searched = phase_ != Phase::kSpin;
    cancel_goal();
    phase_ = Phase::kIdle;
    if (!done && announce_.stop()) speaker(false);   // 다 돌고 끝났으면 방송은 hold 까지 마저
    say(searched ? progress("수색 끝: " + why) : why);
    set_state(done ? "done" : "failed");
  }
  bool thermal_ok() const { return thermal_at_ && since(*thermal_at_) <= 2.0; }

  // 쓰는 센서의 시야로 볼 방향과 본 곳을 정함
  void use_view() {
    if (radar_.ok()) board_.set_view(radar_fov_, radar_view_);
    else board_.set_view(fov_, thermal_seen_);
  }
  // 레이더 ↔ 열화상. 멈춰 보던 중이면 새 센서로 처음부터 다시 봄 (한 경유지에서 한 번만 — 선이 붙었다 떨어졌다 해도 끝없이 서 있지 않게)
  void switch_sensor() {
    use_view();
    if (radar_.ok()) RCLCPP_INFO(get_logger(), "레이더가 들어옴 — 사람을 레이더로 찾음");
    else RCLCPP_WARN(get_logger(), "레이더가 안 들어옴 — 레이더 대신 열화상으로 사람을 찾음");
    publish_sensor();
    if (phase_ != Phase::kDwell) return;
    if (!dwell_again_) phase_t_ = now();
    dwell_again_ = true;
    for (auto& p : people_) p.hits = 0;
    say(progress("멈춰서 살펴보는 중"));
  }
  void publish_sensor() {
    std_msgs::msg::String m;
    m.data = radar_.ok() ? "radar" : !thermal_ok() ? "none" : radar_on_ ? "thermal" : "thermal_only";
    sensor_pub_->publish(m);
  }
  std::vector<Pose2> people() const {
    std::vector<Pose2> out;
    for (const auto& p : people_)
      if (p.person) out.push_back({p.x, p.y, 0.0});
    for (const auto& h : hots_)
      if (counted(h)) out.push_back({h.x, h.y, 0.0});
    return out;
  }
  // 레이더 대신 열화상으로 찾은 사람인가
  bool counted(const Hot& h) const { return !h.fire && h.alone >= confirm_; }
  // 방송할 만큼 가까이서 찾은 사람 수
  size_t near_people() const {
    return std::count_if(people_.begin(), people_.end(), [](const Person& p) { return p.person && p.near; }) +
           std::count_if(hots_.begin(), hots_.end(), [this](const Hot& h) { return counted(h); });
  }
  std::string progress(const std::string& s) const {
    int f = 0, p = 0;
    for (const auto& h : hots_)
      if (h.hits >= confirm_ && !counted(h)) (h.fire ? f : p) += 1;
    char b[300];
    std::snprintf(b, sizeof(b), "%s · 들른 경유지 %d/%zu · 본 바닥 %.0f %% · 사람 %zu · 불 %s", s.c_str(), visits_, route_.stops.size(), 100 * board_.ratio(), people().size(), f ? "있음" : "없음");   // 열화상은 거리를 몰라 같은 불을 여러 자리로 봄 — 개수는 안 적음
    std::string o = b;
    if (p) o += " · 열화상에만 " + std::to_string(p);
    const auto wait = std::count_if(people_.begin(), people_.end(), [](const Person& q) { return q.sure && !q.person && q.check != Check::kNo; });
    if (wait) o += " · 확인할 레이더 후보 " + std::to_string(wait);
    if (!radar_.ok() && !thermal_ok()) o += " (레이더·열화상이 둘 다 안 들어옴 — 사람을 못 찾음)";
    else if (radar_on_ && !radar_.ok()) o += " (레이더가 안 들어옴 — 열화상으로 사람을 찾음)";
    else if (!thermal_ok()) o += " (열화상 영상이 안 들어옴)";
    return o;
  }
  void publish_people() {
    geometry_msgs::msg::PoseArray m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    for (const auto& p : people()) m.poses.push_back(pose_msg(p));
    people_pub_->publish(m);
    const auto rp = look("map", "base_link");
    if (!announce_on_ || !rp || !announce_.people(near_people(), now().seconds(), rp->x, rp->y)) return;
    speaker(true);
    if (!announce_.active(now().seconds())) return;   // 스피커 없음 — 멈추지 않음
    if (!announce_stop_) return say(progress("사람 찾음 — 가면서 대피 안내 방송"));
    if (phase_ == Phase::kDrive) {   // 달리던 중: 바로 서고, 방송 뒤 같은 경유지로 다시
      cancel_goal();
      if (checking()) end_check("");
      else --next_;
      phase_ = Phase::kPick;
    }
    say(progress("사람 찾음 — 멈춰서 대피 안내 방송"));
  }
  // 방송하느라 서 있는 중인가
  bool holding() { return announce_stop_ && announce_.active(now().seconds()); }
  // 대피 안내 방송 켜기·끄기. 답을 기다리지 않는다(실패는 경고하고, 켜기 실패면 멈춰 기다리지 않음)
  void speaker(bool on) {
    if (!speaker_) return;
    if (!speaker_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "스피커 서비스 %s 가 없음 — 방송 없이 수색을 이어 감", speaker_->get_service_name());
      if (on) announce_.failed();
      return;
    }
    auto q = std::make_shared<std_srvs::srv::SetBool::Request>();
    q->data = on;
    speaker_->async_send_request(q, [this, on](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture f) {
      const auto r = f.get();
      if (r->success) {
        RCLCPP_INFO(get_logger(), "대피 안내 방송 %s", on ? "켬" : "끔");
        return;
      }
      RCLCPP_WARN(get_logger(), "대피 안내 방송 %s 실패: %s", on ? "켜기" : "끄기", r->message.c_str());
      if (on) announce_.failed();
    });
  }

  // 멈춰 서서 몸이 가라앉은 뒤인가
  bool looking() const { return phase_ == Phase::kDwell && since(phase_t_) > radar_settle_; }

  void on_radar(const geometry_msgs::msg::PoseArray& m) {
    radar_.heard(now().seconds());
    if (!looking() || !radar_.ok()) return;
    const auto eye = look("map", m.header.frame_id);
    if (!eye) return;
    std::vector<char> hit(people_.size(), 0);   // 한 장에서 같은 사람에 두 번 세지 않게
    for (const auto& q : m.poses) {
      const double dist = std::hypot(q.position.x, q.position.y);
      if (dist > radar_view_) continue;
      const Pose2 t = compose(*eye, Pose2{q.position.x, q.position.y, 0.0});
      if (!board_.on_floor(t.x, t.y, radar_margin_) || board_.behind_wall(*eye, t.x, t.y, radar_slack_)) continue;   // 벽 밖 · 벽 너머
      size_t best = people_.size();
      double gap = radar_merge_;
      for (size_t i = 0; i < people_.size(); ++i) {
        const double d = std::hypot(people_[i].x - t.x, people_[i].y - t.y);
        if (d < gap) gap = d, best = i;
      }
      if (best == people_.size()) {
        people_.push_back({t.x, t.y, 1, false, 0.0, dist <= announce_radar_});
        hit.push_back(1);
        continue;
      }
      if (hit[best]) continue;
      hit[best] = 1;
      Person& p = people_[best];
      const double w = 1.0 / std::min(++p.hits, 20);
      if (!p.sure) p.x += w * (t.x - p.x), p.y += w * (t.y - p.y);
      const bool came = dist <= announce_radar_ && !p.near;   // 멀리서 찾은 사람에게 가까이 옴
      p.near |= came;
      if (!p.sure && p.hits >= radar_frames_) {
        p.sure = true;
        for (size_t i = hots_.size(); i-- > 0;)   // 레이더보다 먼저 열화상에 잡힌 같은 사람
          if (!hots_[i].fire && std::hypot(p.x - hots_[i].ray.x, p.y - hots_[i].ray.y) < (verify_ ? warm_range() : view_) && along(hots_[i].ray, p.x, p.y)) {
            p.temp = std::max(p.temp, hots_[i].temp);
            p.warm += hots_[i].hits;
            hots_.erase(hots_.begin() + static_cast<long>(i));
          }
        if (verify_ && p.warm >= confirm_) p.near = true;
        if (!verify_) accept(p, "레이더");
        else if (p.warm >= confirm_) accept(p, "레이더 + 열화상");
        else if (!thermal_ok()) accept(p, "레이더, 열화상이 안 들어와 확인 못 함");
        else RCLCPP_INFO(get_logger(), "레이더 후보: (%.2f, %.2f) — 열화상으로 확인할 것", p.x, p.y);
      } else if (came && p.person) {
        publish_people();
      }
    }
  }

  void on_thermal(const sensor_msgs::msg::Image& m) {
    thermal_at_ = now();
    if (phase_ != Phase::kPick && phase_ != Phase::kDrive && phase_ != Phase::kDwell) return;
    const size_t n = static_cast<size_t>(m.width) * m.height;
    if (m.encoding != "32FC1" || m.data.size() < n * 4 || n == 0) return;
    const auto cam = look("map", m.header.frame_id);
    if (!cam) return;
    std::vector<float> t(n);
    std::memcpy(t.data(), m.data.data(), n * 4);
    for (const auto& b : hot_blobs(t, static_cast<int>(m.width), static_cast<int>(m.height), person_c_, person_over_, fire_c_)) {
      const bool fire = b.fire;
      if (b.px < (fire ? 1 : blob_px_) || (!fire && b.body < body_px_)) continue;   // 몸이 작게 보이면 먼 사람 — 안 셈
      const double top = b.top;
      double f = 0.5 - b.col / m.width;   // 왼쪽 +
      if (mirror_) f = -f;
      const double a = cam->yaw + 2.0 * f * std::tan(0.5 * fov_) / std::sqrt(1 + std::pow(2.0 * f * std::tan(0.5 * fov_), 2));
      const double r = std::max(0.3, cast(board_.grid(), cam->x, cam->y, a, 0.1, view_, view_) - 0.1);
      if (!fire && same_as_radar(*cam, a, r, top)) continue;
      add_hot(fire, cam->x + r * std::cos(a), cam->y + r * std::sin(a), top, {cam->x, cam->y, a});
    }
  }
  // 열화상에 body_px 를 넘게 보이는 사람이 있을 거리 (자세·레이더 오차 0.5 m 를 더함)
  double warm_range() const { return thermal_seen_ + 0.5; }
  // 레이더 후보와 같은 방향에 가까운 사람 크기의 체온: 그 후보를 사람으로 확인. 앞뒤로 겹친 후보 중에는 확인하러 온 것 → 가까운 것 하나만
  bool confirm(const Pose2& cam, double bearing, double temp) {
    Person* best = nullptr;
    double low = 1e9;
    for (auto& p : people_) {
      if (!p.sure || p.person) continue;
      const double d = std::hypot(p.x - cam.x, p.y - cam.y);
      if (d > warm_range() || !along({cam.x, cam.y, bearing}, p.x, p.y)) continue;
      const double rank = d - (p.check == Check::kNow ? 10.0 : 0.0);
      if (rank < low) low = rank, best = &p;
    }
    if (!best) return false;
    best->temp = std::max(best->temp, temp);
    if (++best->warm < confirm_) return true;
    best->near = true;
    accept(*best, "레이더 + 열화상");
    return true;
  }
  // 레이더로 찾은 사람과 같은 방향이면 그 사람의 온도로 (열화상은 거리를 몰라 벽 앞 자리로 잡힌다 — 두 번 세지 않게)
  bool same_as_radar(const Pose2& cam, double bearing, double range, double temp) {
    bool same = false, came = false;
    for (auto& p : people_) {
      if (!p.person || std::hypot(p.x - cam.x, p.y - cam.y) > range + 0.5 || !along({cam.x, cam.y, bearing}, p.x, p.y)) continue;
      p.temp = std::max(p.temp, temp);
      came |= !radar_.ok() && !p.near;   // body_px 를 넘게 크게 보임 = 가까움
      if (!radar_.ok()) p.near = true;
      same = true;
    }
    if (came) publish_people();
    return same || confirm(cam, bearing, temp);
  }
  bool along(const Pose2& ray, double x, double y) const { return same_person(ray, x, y, warm_range(), check_side_); }
  void add_hot(bool fire, double x, double y, double temp, const Pose2& ray) {
    for (auto& h : hots_)
      if (h.fire == fire && std::hypot(h.x - x, h.y - y) < 0.8) {
        const double w = 1.0 / std::min(++h.hits, 20);
        h.x += w * (x - h.x), h.y += w * (y - h.y), h.temp = std::max(h.temp, temp), h.ray = ray;
        if (!radar_.ok()) ++h.alone;
        if (h.hits == confirm_) RCLCPP_WARN(get_logger(), "%s 찾음: (%.2f, %.2f) 최고 %.1f °C", fire ? "불" : "사람 후보 (열화상)", h.x, h.y, h.temp);
        if (!radar_.ok() && !fire && h.alone == confirm_) publish_people();
        return;
      }
    hots_.push_back({fire, x, y, temp, 1, ray, radar_.ok() ? 0 : 1});
  }

  static geometry_msgs::msg::Pose pose_msg(const Pose2& p) {
    geometry_msgs::msg::Pose m;
    m.position.x = p.x, m.position.y = p.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, p.yaw);
    m.orientation = tf2::toMsg(q);
    return m;
  }
  Marker marker(const char* ns, int id, int type, double scale, float r, float g, float b, float a) {
    Marker k;
    k.header.frame_id = "map";
    k.header.stamp = now();
    k.ns = ns, k.id = id, k.type = type;
    k.pose.orientation.w = 1.0;
    k.scale.x = k.scale.y = k.scale.z = scale;
    k.color.r = r, k.color.g = g, k.color.b = b, k.color.a = a;
    return k;
  }
  void publish_markers() {
    if (!board_.ready() || (phase_ == Phase::kIdle && !board_.floor_area())) return;
    visualization_msgs::msg::MarkerArray out;
    Marker clear;
    clear.action = Marker::DELETEALL;
    out.markers.push_back(clear);
    Marker seen = marker("seen", 0, Marker::CUBE_LIST, 0.1, 0.2f, 0.8f, 0.3f, 0.3f);
    const Grid& g = board_.grid();
    for (int y = 0; y < g.height; y += 2)
      for (int x = 0; x < g.width; x += 2) {
        const long i = static_cast<long>(y) * g.width + x;
        if (!board_.seen_floor(i)) continue;
        const auto [px, py] = board_.center(i);
        geometry_msgs::msg::Point p;
        p.x = px, p.y = py;
        seen.points.push_back(p);
      }
    if (!seen.points.empty()) out.markers.push_back(seen);
    if (route_.line.size() > 1) {
      Marker k = marker("route", 0, Marker::LINE_STRIP, 0.03, 0.18f, 0.49f, 0.82f, 0.6f);
      for (const auto& [x, y] : route_.line) {
        geometry_msgs::msg::Point p;
        p.x = x, p.y = y;
        k.points.push_back(p);
      }
      out.markers.push_back(k);
    }
    for (size_t i = 0; i < route_.stops.size(); ++i) {
      const bool past = i + 1 < next_ || (i + 1 == next_ && phase_ != Phase::kDrive);
      Marker k = marker("stop", static_cast<int>(i), Marker::SPHERE, 0.12, past ? 0.2f : 0.6f, past ? 0.7f : 0.6f, past ? 0.3f : 0.6f, 0.9f);
      k.pose.position.x = route_.stops[i].x, k.pose.position.y = route_.stops[i].y;
      out.markers.push_back(k);
    }
    if (phase_ == Phase::kDrive || phase_ == Phase::kDwell) {
      Marker k = marker("goal", 0, Marker::ARROW, 0.06, 0.1f, 0.4f, 1.0f, 1.0f);
      k.scale.x = 0.35;
      k.pose = pose_msg(goal_);
      out.markers.push_back(k);
    }
    int id = 0;
    const auto found = [&](bool fire, double x, double y, const std::string& text) {
      Marker k = marker(fire ? "fire" : "person", id, Marker::SPHERE, 0.25, 1.0f, fire ? 0.1f : 0.7f, 0.0f, 0.9f);
      k.pose.position.x = x, k.pose.position.y = y;
      out.markers.push_back(k);
      Marker t = marker("label", id++, Marker::TEXT_VIEW_FACING, 0.2, 0.1f, 0.1f, 0.1f, 1.0f);
      t.pose.position.x = x, t.pose.position.y = y + 0.25;
      t.text = text;
      out.markers.push_back(t);
    };
    char b[60];
    for (const auto& p : people_) {
      if (!p.sure) continue;
      if (!p.person) {   // 회색 글만: 확인 전 "레이더 후보", 가 봤는데 체온이 없으면 "사람 아님"
        Marker t = marker("label", id++, Marker::TEXT_VIEW_FACING, 0.15, 0.45f, 0.45f, 0.45f, 1.0f);
        t.pose.position.x = p.x, t.pose.position.y = p.y;
        t.text = p.check == Check::kNo ? "사람 아님" : "레이더 후보";
        out.markers.push_back(t);
        continue;
      }
      if (p.temp > 0) std::snprintf(b, sizeof(b), "사람 %.0f°C", p.temp);
      else std::snprintf(b, sizeof(b), "사람");
      found(false, p.x, p.y, b);
    }
    for (const auto& h : hots_) {
      if (h.hits < confirm_) continue;
      std::snprintf(b, sizeof(b), "%s %.0f°C", h.fire ? "불" : counted(h) ? "사람 (열화상)" : "사람? (열화상)", h.temp);
      found(h.fire, h.x, h.y, b);
    }
    marker_pub_->publish(out);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tfl_;
  bool refine_ = true;
  BeamRefineParams refine_p_;
  bool announce_on_ = true, announce_stop_ = false, radar_on_ = true, dwell_again_ = false;
  RadarWatch radar_;
  AnnounceTimer announce_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr speaker_;
  bool use_prior_;
  bool auto_start_, explore_, mirror_, turning_ = false, smoke_ = false, heard_active_ = false, rc_auto_ = false, rc_required_ = true, armed_ = false, localizing_ = false;
  double fov_, view_, fire_c_, person_c_, person_over_, dwell_s_, total_s_, goal_s_, max_sigma_, max_shift_, max_turn_, min_ratio_, max_cost_, echo_max_, stamp_off_, imu_scale_, free_margin_;
  double radar_fov_, radar_view_, radar_settle_, radar_merge_, radar_margin_, radar_slack_, check_dist_, check_side_, thermal_seen_, announce_radar_;
  bool verify_ = true;
  int radar_frames_, check_max_, checks_ = 0;
  int blob_px_, body_px_, confirm_, auto_button_, auto_value_, fails_ = 0, visits_ = 0, goal_id_ = 0;
  double sigma_ = 0.0, last_yaw_ = 0.0, turned_ = 0.0, conv_yaw_ = 0.0, conv_turn_ = 0.0;
  Phase phase_ = Phase::kIdle;
  std::string status_;
  Pose2 prior_, ob0_, goal_;
  std::optional<rclcpp::Time> still_since_, thermal_at_;
  rclcpp::Time phase_t_, start_;
  std::vector<sensor_msgs::msg::Range> raw_;
  std::vector<SonarEcho2> echoes_;
  std::vector<SonarBeam> beams_;   // 안 들림까지 모두 (odom)
  SearchBoard board_;
  SearchRoute route_;
  size_t next_ = 0;   // 다음에 갈 경유지
  std::vector<Person> people_;
  std::vector<Hot> hots_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, state_pub_, sensor_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr people_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr active_sub_;
  rclcpp::Subscription<limo_fire_msgs::msg::SmokeStatus>::SharedPtr smoke_status_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sigma_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr rc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr radar_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> range_subs_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_srv_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::ClientGoalHandle<Nav>::SharedPtr handle_;
  rclcpp::TimerBase::SharedPtr timer_, marker_timer_;
};

}  // namespace limo_fire_navigation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_fire_navigation::SmokeSearch>());
  rclcpp::shutdown();
  return 0;
}
