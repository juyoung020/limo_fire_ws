// 지도 만들기(SLAM) 중 연기 모드 넘겨받기 — 설계와 근거: limo_fire_navigation/README.md "지도 만들기 중 연기 모드".
//
// 연기 모드 노드(smoke_mode, 팀원 코드)는 저장 지도 + AMCL 자세 위에서만 돈다. 이 노드는 그 노드를 고치지 않고 바깥에서
// SLAM(Cartographer) 을 그 자리에 끼운다. navigation.launch.xml localization:=false(지도 만들기) 일 때만 뜬다.
//
//   평상시(SLAM):  Cartographer 는 map → odom TF 를 내지 않고(cartographer_2d_pose_only.lua) /tracked_pose 만 낸다.
//                  이 노드가 그것을 base_link 자세로 바꿔 smoke_mode 의 AMCL 자세 자리(smoke_slam_handover/slam_pose)에 넣는다
//                  → map → odom 은 지도 만들기 중에도 smoke_mode 하나가 낸다. 연기로 넘어갈 때 TF 발행자가 바뀌지 않아 끊김이 없다.
//   연기 켜기 (/smoke_mode/set true — 이 노드가 받는다. smoke_mode 의 서비스는 launch 가 smoke_mode/set_direct 로 옮김):
//     ① 탐사(explorer)가 돌고 있으면 멈추고 그 목표를 기억  ② Cartographer 궤적 끝내기(finish_trajectory — 스캔 구독을 끊어 지도가 얼음)
//     ③ 끝낸 뒤 나온 /map 한 장을 얼린 지도로(smoke_slam_handover/map, smoke_mode 가 저장 지도로 받음) + 파일로 저장(pbstream · yaml/pgm)
//     ④ smoke_mode 가 그 지도를 받은 것을 확인(smoke_mode/map) ⑤ smoke_mode/set_direct true
//     ⑥ 제자리 한 바퀴 위치 찾기가 끝나면(smoke_mode/status localizing) 탐사 목표를 Nav2 로 이어 감
//   연기 끄기: ① 그 Nav2 목표 취소 ② smoke_mode/set_direct false ③ 지금 map → imu_link(연기 속 추정)를 첫 자세로 Cartographer 새 궤적 시작
//     (start_trajectory, 첫 궤적 첫 노드 기준 — 같은 map 틀에서 지도를 이어 그림) ④ 새 궤적 첫 자세가 오면 다시 넘김 ⑤ 멈췄던 탐사를 다시 켬
//   단계가 실패하면 되돌린다(새 궤적 시작 · 탐사 다시 켬)고 까닭을 답한다.
//   지도 저장 (~/freeze true — 뷰어 💾 지도 저장, 2026-12-16 사용자 결정): 켜기 ①~③ 만 하고(탐사 멈춤 · 궤적 끝내기 · 얼린 지도 넘김 · 파일 저장)
//     연기 모드는 안 켠 채 멈춘다(frozen). 그다음 로봇을 들어 옮겨도 지도가 안 바뀐다. 이때 연기 켜기는 ①~③ 을 건너뛰고 그 지도로 ④ 부터
//     (위치는 smoke_mode 의 지도 전체 한 바퀴 찾기가 새로 잡음). 그 연기를 끄면 지도 만들기를 잇지 않고 저장한 지도로 멈춘 채 돌아감(다시 켜도 같은 지도).
//     ~/freeze false 는 연기 모드 끄기 ③ 처럼 지도 만들기를 이어 감. 상태 ~/frozen (Bool, latched)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "cartographer_ros_msgs/msg/status_code.hpp"
#include "cartographer_ros_msgs/msg/trajectory_states.hpp"
#include "cartographer_ros_msgs/srv/finish_trajectory.hpp"
#include "cartographer_ros_msgs/srv/get_trajectory_states.hpp"
#include "cartographer_ros_msgs/srv/start_trajectory.hpp"
#include "cartographer_ros_msgs/srv/trajectory_query.hpp"
#include "cartographer_ros_msgs/srv/write_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "limo_fire_msgs/msg/smoke_status.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace limo_fire_navigation {

namespace carto = cartographer_ros_msgs;
using SetBool = std_srvs::srv::SetBool;
using Nav = nav2_msgs::action::NavigateToPose;

// 2D 로 눌러 편 변환 (x, y, yaw 만) — Cartographer 2D 궤적의 첫 자세는 평면이어야 한다
static tf2::Transform flat(const tf2::Transform& t) {
  tf2::Quaternion q;
  q.setRPY(0, 0, tf2::getYaw(t.getRotation()));
  return tf2::Transform(q, tf2::Vector3(t.getOrigin().x(), t.getOrigin().y(), 0.0));
}

class SmokeSlamHandover : public rclcpp::Node {
 public:
  SmokeSlamHandover() : Node("smoke_slam_handover") {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    tracking_frame_ = declare_parameter<std::string>("tracking_frame", "imu_link");
    pose_rate_ = declare_parameter<double>("pose_rate", 20.0);
    odom_tf_tolerance_ = declare_parameter<double>("odom_tf_tolerance", 0.15);
    pose_stale_s_ = declare_parameter<double>("pose_stale_s", 1.0);
    carto_dir_ = declare_parameter<std::string>("cartographer.configuration_directory", "");
    carto_basename_ = declare_parameter<std::string>("cartographer.configuration_basename", "cartographer_2d_pose_only.lua");
    save_dir_ = declare_parameter<std::string>("save.dir", "");
    save_stem_ = declare_parameter<std::string>("save.stem", "slam");
    save_free_ = declare_parameter<double>("save.free_thresh", 0.25);
    save_occ_ = declare_parameter<double>("save.occupied_thresh", 0.65);
    map_settle_s_ = declare_parameter<double>("map_settle_s", 0.4);
    step_timeout_s_ = declare_parameter<double>("step_timeout_s", 5.0);
    resume_timeout_s_ = declare_parameter<double>("resume_timeout_s", 5.0);
    localize_timeout_s_ = declare_parameter<double>("localize_timeout_s", 60.0);
    explorer_ = declare_parameter<std::string>("explorer.ns", "/explore");
    pause_explorer_ = declare_parameter<bool>("explorer.pause", true);
    goal_to_nav2_ = declare_parameter<bool>("explorer.goal_to_nav2", true);
    resume_explorer_ = declare_parameter<bool>("explorer.resume", true);
    nav_action_ = declare_parameter<std::string>("nav_action", "/navigate_to_pose");
    patrol_topic_ = declare_parameter<std::string>("mission_patrol_topic", "/mission/patrol_active");
    // ~/state · ~/status(받는 노드 없이 녹화용 — 같은 글이 로그에도 남음)는 debug:=true 일 때만 만든다
    debug_ = declare_parameter<bool>("debug", false);
    if (pose_rate_ <= 0.0 || odom_tf_tolerance_ < 0.0 || pose_stale_s_ <= 0.0 || map_settle_s_ < 0.0 || step_timeout_s_ <= 0.0 ||
        resume_timeout_s_ <= 0.0 || localize_timeout_s_ <= 0.0 || carto_dir_.empty() || carto_basename_.empty() ||
        save_free_ <= 0.0 || save_occ_ <= save_free_ || save_occ_ >= 1.0)
      throw std::invalid_argument("smoke_slam_handover: 파라미터 확인 (cartographer.configuration_directory 는 launch 가 채움)");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("~/slam_pose", 10);
    frozen_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/map", latched);
    frozen_state_pub_ = create_publisher<std_msgs::msg::Bool>("~/frozen", latched);
    if (debug_) {
      status_pub_ = create_publisher<std_msgs::msg::String>("~/status", latched);
      state_pub_ = create_publisher<std_msgs::msg::String>("~/state", latched);
    }

    tracked_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "tracked_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) { on_tracked(*m); });
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", latched, [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) { on_map(m); });
    smoke_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "smoke_mode/map", latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { on_smoke_map(*m); });
    smoke_status_sub_ = create_subscription<limo_fire_msgs::msg::SmokeStatus>(
        "smoke_mode/status", latched, [this](limo_fire_msgs::msg::SmokeStatus::ConstSharedPtr m) { on_smoke_status(*m); });
    explore_state_sub_ = create_subscription<std_msgs::msg::String>(
        explorer_ + "/state", latched, [this](std_msgs::msg::String::ConstSharedPtr m) { explore_state_ = m->data; });
    goal_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
        explorer_ + "/goal_marker", 10, [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr m) { on_goal_marker(*m); });
    patrol_sub_ = create_subscription<std_msgs::msg::Bool>(
        patrol_topic_, latched, [this](std_msgs::msg::Bool::ConstSharedPtr m) { patrol_active_ = m->data; });
    // 지도 저장(frozen) 중 운용 화면 '시작 자세'(/initialpose)를 연기 모드 노드의 자세 자리로 넘긴다 — 들어 옮긴 뒤 찍으면 연기를 켤 때 그 자리를
    //   직전 위치로 씀 (2026-12-16 실물: 초음파 한 바퀴만으로는 지도 전체에서 자리가 애매해 틀린 곳에서 출발). 연기 중에는 smoke_mode 가 직접 받음
    initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", 10, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
          if (phase_ != Phase::Frozen || m->header.frame_id != map_frame_) return;
          pose_pub_->publish(*m);
          say("저장한 지도 위 시작 자세를 받음 (" + xy(tf2::Vector3(m->pose.pose.position.x, m->pose.pose.position.y, 0.0)) + ") — 연기를 켜면 여기서 시작");
        });
    search_sub_ = create_subscription<std_msgs::msg::String>("smoke_search/state", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
      searching_ = m->data == "armed" || m->data == "spin" || m->data == "search";
    });

    smoke_set_ = create_client<SetBool>("smoke_mode/set_direct");
    explore_enable_ = create_client<SetBool>(explorer_ + "/enable");
    states_cli_ = create_client<carto::srv::GetTrajectoryStates>("get_trajectory_states");
    finish_cli_ = create_client<carto::srv::FinishTrajectory>("finish_trajectory");
    start_cli_ = create_client<carto::srv::StartTrajectory>("start_trajectory");
    query_cli_ = create_client<carto::srv::TrajectoryQuery>("trajectory_query");
    write_cli_ = create_client<carto::srv::WriteState>("write_state");
    saver_cli_ = create_client<nav2_msgs::srv::SaveMap>("map_saver/save_map");
    nav_ = rclcpp_action::create_client<Nav>(this, nav_action_);

    // 연기 모드 켜고 끄기의 입구. 단계가 여러 서비스 답을 기다리므로 답을 미뤄 보낸다
    set_srv_ = create_service<SetBool>(
        "smoke_mode/set", [this](std::shared_ptr<rclcpp::Service<SetBool>> srv, std::shared_ptr<rmw_request_id_t> id,
                                 std::shared_ptr<SetBool::Request> req) { on_set(srv, id, req->data); });
    // 지도 저장(얼리기) · 지도 만들기 이어 가기
    freeze_srv_ = create_service<SetBool>(
        "~/freeze", [this](std::shared_ptr<rclcpp::Service<SetBool>> srv, std::shared_ptr<rmw_request_id_t> id,
                           std::shared_ptr<SetBool::Request> req) { on_freeze(srv, id, req->data); });

    // 단계 진행·시간 끝 검사·준비 검사 (노드 시계 — 시뮬이면 시뮬 시간)
    tick_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05), [this] { on_tick(); });
    // 기다리는 Cartographer 자세: 그 시각 odom TF 가 왔나 자주 본다 (odom TF 50 Hz · EKF 30 Hz 보다 촘촘히)
    // (벽시계: 시뮬 시계는 /clock 걸음마다만 가서 5 ms 로 못 돈다. 기다림 상한은 노드 시계로 잼)
    // 기다리는 자세가 있을 때만 돈다 (없으면 멈춤 — 늘 돌리면 실행기가 초당 200 번 헛되이 깬다): on_tracked 가 기다리게 되면 다시 켬
    feed_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] {
      try_feed();
      if (!waiting_pose_) feed_timer_->cancel();
    });
    feed_timer_->cancel();
    // 1 분마다 넘긴 수와 그중 최근 TF 로 대신한 수 (같은 시각 TF 가 늦게 오는지 보는 진단)
    stats_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(60.0), [this] {
      if (fed_ > 0) RCLCPP_INFO(get_logger(), "1 분 동안 Cartographer 자세 %d 번 넘김 (같은 시각 odom TF 없어 최근 TF 로: %d)", fed_, fed_latest_);
      fed_ = fed_latest_ = 0;
    });
    set_phase(Phase::Slam, "지도 만들기 — Cartographer 자세를 기다림");
  }

 private:
  enum class Phase { Slam, Entering, Smoke, Leaving, Frozen };
  // 켜기·끄기 중 지금 기다리는 것
  enum class Wait { None, States, ExplorerOff, Finish, Map, SmokeMap, SmokeOn, SmokeOff, Query, Start, FirstPose };

  static const char* phase_name(Phase p) {
    switch (p) {
      case Phase::Slam: return "slam";
      case Phase::Entering: return "entering";
      case Phase::Smoke: return "smoke";
      case Phase::Leaving: return "leaving";
      case Phase::Frozen: return "frozen";
    }
    return "?";
  }

  void set_phase(Phase p, const std::string& why) {
    phase_ = p;
    std_msgs::msg::Bool fz;
    fz.data = p == Phase::Frozen;
    frozen_state_pub_->publish(fz);
    if (state_pub_) {
      std_msgs::msg::String s;
      s.data = phase_name(p);
      state_pub_->publish(s);
    }
    say(why);
  }
  void say(const std::string& why) {
    if (status_pub_) {
      std_msgs::msg::String s;
      s.data = why;
      status_pub_->publish(s);
    }
    RCLCPP_INFO(get_logger(), "%s", why.c_str());
  }

  // ---- 평상시: Cartographer 자세 → smoke_mode 의 AMCL 자세 자리 -----------------------------------------
  // tracked_pose = map 에서 본 tracking_frame(imu_link). map → odom = map_T_track · (odom_T_track)⁻¹ 를 구한 뒤,
  // 같은 시각의 odom → imu_link 로 계산한다: Cartographer 자세 시각은 "지금"(앞질러 extrapolate)이라 odom TF 가 그 시각까지 오기를
  // 잠깐(odom_tf_tolerance) 기다린다 — 가장 최근 TF 로 바로 계산하면 그 사이 움직인 만큼 map → odom 이 떨린다
  // (2026-11-23 시뮬: 20 Hz 걸음마다 30 ~ 130 mm · 1 ~ 2.5°). 끝내 안 오면 가장 최근 TF 로(시각 차가 odom_tf_tolerance 안일 때만).
  // smoke_mode 는 넘긴 자세의 시각으로 odom → base 를 찾으므로 base 자세도 그 시각으로 만들어 넘긴다.
  bool feeding() const { return phase_ == Phase::Slam || (phase_ == Phase::Leaving && wait_ == Wait::FirstPose); }

  void on_tracked(const geometry_msgs::msg::PoseStamped& m) {
    if (!feeding()) return;   // 끝낸 궤적·연기 중에는 안 넘김
    if (m.header.frame_id != map_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "tracked_pose 틀 '%s' 가 %s 가 아님", m.header.frame_id.c_str(),
                           map_frame_.c_str());
      return;
    }
    // 넘길 때가 아니면 버린다 (pose_rate). 새 궤적 첫 자세는 바로
    if (!(phase_ == Phase::Leaving) && last_fed_ && (now() - *last_fed_).seconds() < 1.0 / pose_rate_) return;
    // 이미 기다리는 자세가 있으면 그대로 둔다 — 새 것으로 바꾸면 늘 odom TF 보다 앞선 자세만 기다리다 끝내 못 넘긴다
    if (waiting_pose_) return;
    waiting_pose_ = m;
    pending_rx_ = now();
    try_feed();
    if (waiting_pose_ && feed_timer_->is_canceled()) feed_timer_->reset();   // 그 시각 odom TF 가 아직 없음 — 5 ms 마다 다시 봄
  }

  void try_feed() {
    if (!waiting_pose_) return;
    if (!feeding()) {
      waiting_pose_.reset();
      return;
    }
    const geometry_msgs::msg::PoseStamped m = *waiting_pose_;
    const tf2::TimePoint stamp = tf2_ros::fromMsg(m.header.stamp);
    geometry_msgs::msg::TransformStamped ot, ob;
    try {
      if (tf_buffer_->canTransform(odom_frame_, tracking_frame_, stamp)) {
        ot = tf_buffer_->lookupTransform(odom_frame_, tracking_frame_, stamp);
        ob = tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp);
      } else {
        if ((now() - pending_rx_).seconds() < odom_tf_tolerance_) return;   // 아직 기다림 (feed_timer_ 가 다시 봄)
        ot = tf_buffer_->lookupTransform(odom_frame_, tracking_frame_, tf2::TimePointZero);
        ob = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
        const double lag = std::fabs((rclcpp::Time(m.header.stamp, get_clock()->get_clock_type()) -
                                      rclcpp::Time(ot.header.stamp, get_clock()->get_clock_type())).seconds());
        if (lag > odom_tf_tolerance_) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "tracked_pose 시각의 odom TF 가 없고 가장 최근과 %.2f s 차 > %.2f s, 버림",
                               lag, odom_tf_tolerance_);
          waiting_pose_.reset();
          return;
        }
        ++fed_latest_;
      }
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s → %s/%s TF 없음: %s", odom_frame_.c_str(), tracking_frame_.c_str(),
                           base_frame_.c_str(), e.what());
      waiting_pose_.reset();
      return;
    }
    waiting_pose_.reset();
    tf2::Transform map_track, odom_track, odom_base;
    tf2::fromMsg(m.pose, map_track);
    tf2::fromMsg(ot.transform, odom_track);
    tf2::fromMsg(ob.transform, odom_base);
    const tf2::Transform map_odom = map_track * odom_track.inverse();
    geometry_msgs::msg::PoseWithCovarianceStamped p;
    p.header.stamp = ob.header.stamp;
    p.header.frame_id = map_frame_;
    tf2::toMsg(map_odom * odom_base, p.pose.pose);
    pose_pub_->publish(p);
    const bool first = !last_fed_;
    last_fed_ = now();
    ++fed_;
    if (first) say("지도 만들기 — Cartographer 자세를 연기 모드 노드에 넘기는 중 (map → odom 은 smoke_mode 가 냄)");
    if (phase_ == Phase::Leaving && wait_ == Wait::FirstPose) first_pose_after_start(map_track);
  }

  // ---- 켜고 끄기 -------------------------------------------------------------------------------------
  void on_set(std::shared_ptr<rclcpp::Service<SetBool>> srv, std::shared_ptr<rmw_request_id_t> id, bool on) {
    const auto reply = [srv, id](bool ok, const std::string& msg) {
      SetBool::Response r;
      r.success = ok;
      r.message = msg;
      srv->send_response(*id, r);
    };
    if (phase_ == Phase::Entering || phase_ == Phase::Leaving) return reply(false, "연기 모드로 넘어가는 중 — 끝난 뒤 다시");
    if (on && phase_ == Phase::Smoke) return reply(true, "이미 연기 모드");
    if (!on && (phase_ == Phase::Slam || phase_ == Phase::Frozen)) return reply(true, "이미 평상시");
    pending_ = reply;
    if (on && phase_ == Phase::Frozen) enter_from_frozen();
    else if (on) start_enter();
    else start_leave();
  }

  void on_freeze(std::shared_ptr<rclcpp::Service<SetBool>> srv, std::shared_ptr<rmw_request_id_t> id, bool on) {
    const auto reply = [srv, id](bool ok, const std::string& msg) {
      SetBool::Response r;
      r.success = ok;
      r.message = msg;
      srv->send_response(*id, r);
    };
    if (phase_ == Phase::Entering || phase_ == Phase::Leaving) return reply(false, "넘어가는 중 — 끝난 뒤 다시");
    if (phase_ == Phase::Smoke) return reply(false, "연기 모드 중 — 끄면 지도 만들기로 돌아감");
    if (on && phase_ == Phase::Frozen) return reply(true, "이미 저장한 지도로 멈춰 있음 (" + last_saved_ + ".yaml)");
    if (!on && phase_ == Phase::Slam) return reply(true, "이미 지도 만드는 중");
    pending_ = reply;
    if (on) {
      freeze_only_ = true;
      start_enter();
    } else {
      begin_restart();
    }
  }

  // 저장한 지도로 연기 켜기: 궤적은 이미 끝났으니 얼린 지도를 다시 넘기고(④ smoke_mode 가 새로 받은 것을 확인) ⑤ 로
  void enter_from_frozen() {
    if (!smoke_set_->service_is_ready() || !frozen_) return finish_request(false, "연기 모드 못 켬: 연기 모드 노드 서비스(smoke_mode/set_direct)가 없음");
    from_frozen_ = true;
    set_phase(Phase::Entering, "연기 모드로 넘어감: 저장한 지도로");
    pending_fail_.clear();
    paused_explorer_ = false;
    sent_goal_.reset();
    frozen_->header.stamp = now();
    frozen_pub_->publish(*frozen_);
    frozen_sent_at_ = now();
    expect(Wait::SmokeMap);
  }

  void finish_request(bool ok, const std::string& msg) {
    if (ok) RCLCPP_WARN(get_logger(), "%s", msg.c_str());
    else RCLCPP_ERROR(get_logger(), "%s", msg.c_str());
    say(msg);
    wait_ = Wait::None;
    if (pending_) pending_(ok, msg);
    pending_ = nullptr;
  }

  void expect(Wait w) {
    wait_ = w;
    wait_since_ = now();
  }

  // 켜기 ①: 준비 확인 → 궤적 상태
  void start_enter() {
    std::string why;
    if (!last_fed_ || (now() - *last_fed_).seconds() > pose_stale_s_)
      why = "Cartographer 자세(/tracked_pose)가 " + std::to_string(pose_stale_s_).substr(0, 3) +
            " s 넘게 안 옴 — mapping.launch.xml map_odom_tf:=false 로 띄웠나";
    else if (!smoke_set_->service_is_ready()) why = "연기 모드 노드 서비스(smoke_mode/set_direct)가 없음";
    else if (!states_cli_->service_is_ready() || !finish_cli_->service_is_ready() || !start_cli_->service_is_ready() ||
             !query_cli_->service_is_ready())
      why = "Cartographer 서비스(get_trajectory_states · finish_trajectory · start_trajectory · trajectory_query)가 없음";
    if (!why.empty()) {
      freeze_only_ = false;
      return finish_request(false, fail_prefix() + why);
    }
    set_phase(Phase::Entering, freeze_only_ ? "지도 저장: 지도 만들기를 멈추는 중" : "연기 모드로 넘어감: 지도 만들기를 멈추는 중");
    pending_fail_.clear();
    last_saved_.clear();
    paused_explorer_ = false;
    sent_goal_.reset();
    expect(Wait::States);
    states_cli_->async_send_request(std::make_shared<carto::srv::GetTrajectoryStates::Request>(),
                                    [this](rclcpp::Client<carto::srv::GetTrajectoryStates>::SharedFuture f) {
                                      if (wait_ != Wait::States) return;
                                      on_states(*f.get());
                                    });
  }

  void on_states(const carto::srv::GetTrajectoryStates::Response& r) {
    std::vector<int> active;
    first_traj_.reset();
    for (size_t i = 0; i < r.trajectory_states.trajectory_id.size(); ++i) {
      const int id = r.trajectory_states.trajectory_id[i];
      const auto st = r.trajectory_states.trajectory_state[i];
      if (st == carto::msg::TrajectoryStates::ACTIVE) active.push_back(id);
      if (st != carto::msg::TrajectoryStates::DELETED && (!first_traj_ || id < *first_traj_)) first_traj_ = id;
    }
    if (active.size() != 1) {
      set_phase(Phase::Slam, "지도 만들기");
      const std::string pre = fail_prefix();
      freeze_only_ = false;
      return finish_request(false, pre + "돌고 있는 Cartographer 궤적이 " + std::to_string(active.size()) + " 개 (1 개여야 함)");
    }
    active_traj_ = active.front();
    // ② 탐사가 돌고 있으면 멈춘다 (탐사는 라이다로 피하고 /cmd_vel 을 바로 내 연기 모드의 속도 한도·가상 스캔을 안 거친다)
    if (pause_explorer_ && explore_state_ == "running" && explore_enable_->service_is_ready()) {
      explorer_goal_ = fresh_goal();
      expect(Wait::ExplorerOff);
      auto q = std::make_shared<SetBool::Request>();
      q->data = false;
      explore_enable_->async_send_request(q, [this](rclcpp::Client<SetBool>::SharedFuture f) {
        if (wait_ != Wait::ExplorerOff) return;
        paused_explorer_ = f.get()->success;
        say(paused_explorer_ ? "탐사를 잠깐 멈춤 (연기 모드 동안)" : "탐사 멈춤 실패: " + f.get()->message);
        finish_trajectory();
      });
      return;
    }
    explorer_goal_.reset();
    finish_trajectory();
  }

  // ③ 궤적 끝내기: Cartographer 가 스캔 구독을 끊고 이 궤적의 자세·TF 를 더 내지 않는다 — 지도가 여기서 얼음
  void finish_trajectory() {
    expect(Wait::Finish);
    auto q = std::make_shared<carto::srv::FinishTrajectory::Request>();
    q->trajectory_id = active_traj_;
    finish_cli_->async_send_request(q, [this](rclcpp::Client<carto::srv::FinishTrajectory>::SharedFuture f) {
      if (wait_ != Wait::Finish) return;
      const auto& s = f.get()->status;
      if (s.code != carto::msg::StatusCode::OK) return abort_enter("Cartographer 궤적 끝내기 실패: " + s.message, false);
      finished_at_ = now();
      expect(Wait::Map);
      say("지도 만들기 멈춤 (궤적 " + std::to_string(active_traj_) + " 끝냄) — 마지막 지도를 기다림");
    });
  }

  void on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr& m) {
    if (phase_ != Phase::Entering || wait_ != Wait::Map) return;
    // 끝낸 뒤 바로 온 장은 끝내기 전 서브맵으로 그렸을 수 있어 map_settle_s 뒤의 장을 쓴다
    if ((now() - finished_at_).seconds() < map_settle_s_) return;
    frozen_ = m;
    frozen_->header.stamp = now();
    frozen_pub_->publish(*frozen_);
    frozen_sent_at_ = now();
    save_frozen();
    if (freeze_only_) {
      // 지도 저장만: 탐사는 멈춘 채 두고(옮기는 동안 안 움직이게, 연기를 켜도 탐사 목표로 안 감) 여기서 멈춘다
      freeze_only_ = false;
      paused_explorer_ = false;
      explorer_goal_.reset();
      set_phase(Phase::Frozen, "지도 저장 — 지도 만들기 멈춤");
      return finish_request(true, "지도 저장" + (last_saved_.empty() ? std::string("") : " (" + last_saved_ + ".yaml)") +
                                      " — 로봇을 시작 자리로 옮긴 뒤 연기 모드를 켜면 이 지도로");
    }
    expect(Wait::SmokeMap);
    say("얼린 지도 " + std::to_string(m->info.width) + " × " + std::to_string(m->info.height) + " 를 연기 모드 노드에 넘김");
  }

  // 얼린 지도를 파일로: Cartographer 상태(.pbstream — 다시 SLAM 을 이어 가거나 assets_writer 로 볼 때) + 점유 지도(.yaml/.pgm — 저장 지도로 다시 띄울 때)
  // 저장 결과는 기다리지 않는다(연기 모드 켜기를 늦추지 않게) — 로그·상태 글로 알림
  void save_frozen() {
    namespace fs = std::filesystem;
    if (save_dir_.empty()) return say("save.dir 가 비어 얼린 지도를 파일로 안 남김");
    std::error_code ec;
    fs::create_directories(save_dir_, ec);
    if (ec) return say("저장 폴더를 못 만듦: " + save_dir_ + " (" + ec.message() + ")");
    char stamp[32];
    const std::time_t wall = std::time(nullptr);
    std::tm tm{};
    localtime_r(&wall, &tm);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
    std::string base = (fs::path(save_dir_) / (save_stem_ + "_" + stamp)).string();
    for (int n = 2; fs::exists(base + ".yaml") || fs::exists(base + ".pbstream"); ++n)
      base = (fs::path(save_dir_) / (save_stem_ + "_" + stamp + "_" + std::to_string(n))).string();
    last_saved_ = base;
    if (write_cli_->service_is_ready()) {
      auto q = std::make_shared<carto::srv::WriteState::Request>();
      q->filename = base + ".pbstream";
      q->include_unfinished_submaps = true;
      write_cli_->async_send_request(q, [this, base](rclcpp::Client<carto::srv::WriteState>::SharedFuture f) {
        const auto& s = f.get()->status;
        if (s.code == carto::msg::StatusCode::OK) RCLCPP_INFO(get_logger(), "Cartographer 상태 저장: %s.pbstream", base.c_str());
        else RCLCPP_ERROR(get_logger(), "Cartographer 상태 저장 실패: %s", s.message.c_str());
      });
    } else {
      RCLCPP_WARN(get_logger(), "write_state 서비스가 없어 .pbstream 을 안 남김");
    }
    if (saver_cli_->service_is_ready()) {
      auto q = std::make_shared<nav2_msgs::srv::SaveMap::Request>();
      q->map_topic = frozen_pub_->get_topic_name();
      q->map_url = base;
      q->image_format = "pgm";
      q->map_mode = "trinary";
      q->free_thresh = static_cast<float>(save_free_);
      q->occupied_thresh = static_cast<float>(save_occ_);
      saver_cli_->async_send_request(q, [this, base](rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedFuture f) {
        if (f.get()->result) RCLCPP_INFO(get_logger(), "얼린 지도 저장: %s.yaml", base.c_str());
        else RCLCPP_ERROR(get_logger(), "얼린 지도 저장 실패 (map_saver 로그): %s", base.c_str());
      });
    } else {
      RCLCPP_WARN(get_logger(), "map_saver/save_map 서비스가 없어 .yaml/.pgm 을 안 남김");
    }
  }

  // ④ smoke_mode 가 얼린 지도를 받았나: 받으면 그 지도로 갱신 지도(smoke_mode/map)를 다시 낸다 — 크기·원점이 같고 보낸 뒤에 온 장
  void on_smoke_map(const nav_msgs::msg::OccupancyGrid& m) {
    if (phase_ != Phase::Entering || wait_ != Wait::SmokeMap || !frozen_) return;
    const auto& a = m.info;
    const auto& b = frozen_->info;
    if (a.width != b.width || a.height != b.height || std::fabs(a.resolution - b.resolution) > 1e-6 ||
        std::fabs(a.origin.position.x - b.origin.position.x) > 1e-6 || std::fabs(a.origin.position.y - b.origin.position.y) > 1e-6)
      return;
    if (rclcpp::Time(m.header.stamp, get_clock()->get_clock_type()) < frozen_sent_at_) return;
    expect(Wait::SmokeOn);
    smoke_asked_at_ = now();
    auto q = std::make_shared<SetBool::Request>();
    q->data = true;
    smoke_set_->async_send_request(q, [this](rclcpp::Client<SetBool>::SharedFuture f) {
      if (wait_ != Wait::SmokeOn) return;
      const auto r = f.get();
      if (!r->success) return abort_enter("연기 모드 노드가 거절: " + r->message, true);
      entered();
    });
  }

  void entered() {
    keep_frozen_ = from_frozen_;   // 저장한 지도로 켰으면 끌 때도 그 지도로 멈춤
    from_frozen_ = false;
    set_phase(Phase::Smoke, "연기 모드");
    std::string extra;
    // ⑥ 탐사가 가던 목표를 Nav2 로 (연기 모드의 속도 한도·가상 스캔을 거쳐) 이어 간다 — 제자리 한 바퀴가 끝난 뒤(on_smoke_status)
    if (paused_explorer_ && goal_to_nav2_ && explorer_goal_) {
      held_goal_ = explorer_goal_;
      held_since_ = now();
      extra = " · 위치 찾기가 끝나면 탐사 목표 (" + xy(*explorer_goal_) + ") 로 Nav2 주행";
    } else if (paused_explorer_) {
      extra = " · 탐사 목표를 몰라 멈춰 기다림";
    }
    finish_request(true, "연기 모드 켬 — 지도 만들기를 멈추고 지금까지 지도 위에서" +
                             (last_saved_.empty() ? std::string("") : " (저장 " + last_saved_ + ".yaml)") + extra);
  }

  // 제자리 한 바퀴는 smoke_mode 가 /cmd_vel 을 직접 낸다 — 그동안 Nav2 목표를 보내면 둘이 같이 몰아 한 바퀴가 깨진다
  void on_smoke_status(const limo_fire_msgs::msg::SmokeStatus& s) {
    if (!held_goal_ || !s.active || s.localizing) return;
    if (rclcpp::Time(s.header.stamp, get_clock()->get_clock_type()) < smoke_asked_at_) return;   // 켜기 전에 낸 상태
    release_goal();
  }

  void release_goal() {
    const tf2::Vector3 g = *held_goal_;
    held_goal_.reset();
    // 사람 수색이나 임무 BT 가 몰고 있으면 그 목표를 밀어내지 않는다
    if (searching_) return say("사람 수색 중 — 탐사 목표로는 안 감");
    if (patrol_active_) return say("임무 BT 가 주행 중 — 탐사 목표로는 안 감");
    say(send_nav_goal(g) ? "탐사 목표 (" + xy(g) + ") 로 Nav2 주행" : "Nav2 서버 없음, 탐사 목표로 못 감");
  }

  // 켜기 실패: 궤적을 끝냈으면 지금 자리에서 새 궤적을 시작해 지도 만들기로 되돌린다
  void abort_enter(const std::string& why, bool restart_slam) {
    const std::string msg = fail_prefix() + why;
    freeze_only_ = false;
    if (from_frozen_) {   // 저장한 지도로 켜다 실패: 저장한 지도로 멈춘 채 둔다
      from_frozen_ = false;
      set_phase(Phase::Frozen, "저장한 지도로 멈춤");
      return finish_request(false, msg);
    }
    if (restart_slam) {
      say(msg + " — 지도 만들기로 되돌림");
      pending_fail_ = msg;
      begin_restart();
      return;
    }
    set_phase(Phase::Slam, "지도 만들기");
    resume_explorer();
    finish_request(false, msg);
  }

  // 끄기: Nav2 목표 취소 → smoke_mode 끄기 → 새 궤적
  void start_leave() {
    set_phase(Phase::Leaving, "평상시로 돌아감: 연기 모드를 끄는 중");
    held_goal_.reset();
    pending_fail_.clear();
    if (sent_goal_ && nav_->action_server_is_ready()) nav_->async_cancel_goal(sent_goal_);
    sent_goal_.reset();
    expect(Wait::SmokeOff);
    auto q = std::make_shared<SetBool::Request>();
    q->data = false;
    smoke_set_->async_send_request(q, [this](rclcpp::Client<SetBool>::SharedFuture f) {
      if (wait_ != Wait::SmokeOff) return;
      const auto r = f.get();
      if (!r->success) {
        set_phase(Phase::Smoke, "연기 모드");
        return finish_request(false, "연기 모드 못 끔: " + r->message);
      }
      if (keep_frozen_) {
        // 저장한 지도로 켰던 연기: 지도 만들기를 다시 시작하지 않고 그 지도로 멈춘 채 — 다시 켜도 같은 지도 (2026-12-16 실물: 끄면서 고치지 못한
        // 자세로 지도 만들기를 이어 가 다음 연기 때 섞인 지도를 얼림). 지도 만들기는 ↺(~/freeze false)로
        keep_frozen_ = false;
        set_phase(Phase::Frozen, "저장한 지도로 멈춤");
        return finish_request(true, "연기 모드 끔 — 저장한 지도로 멈춘 채 (다시 켜면 같은 지도, 지도 만들기는 ↺ 지도 만들기 다시)");
      }
      begin_restart();
    });
  }

  // 새 궤적: 지금 map → tracking(연기 속 추정 또는 붙잡은 자세)을 첫 궤적의 첫 노드 기준으로 넘긴다.
  // Cartographer: 새 궤적의 local → map = (첫 궤적에서 시각 0 의 전역 자세 = 첫 노드) · relative_pose (pose_graph_2d.cc ComputeLocalToGlobalTransform)
  std::string fail_prefix() const { return freeze_only_ ? "지도 저장 못 함: " : "연기 모드 못 켬: "; }

  void begin_restart() {
    if (phase_ != Phase::Leaving) set_phase(Phase::Leaving, "지도 만들기로 되돌리는 중");
    geometry_msgs::msg::TransformStamped mt;
    try {
      mt = tf_buffer_->lookupTransform(map_frame_, tracking_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException& e) {
      return restart_failed(std::string("map → ") + tracking_frame_ + " TF 없음: " + e.what());
    }
    tf2::fromMsg(mt.transform, restart_from_);
    restart_from_ = flat(restart_from_);
    if (!first_traj_) return restart_failed("첫 궤적 번호를 모름");
    expect(Wait::Query);
    auto q = std::make_shared<carto::srv::TrajectoryQuery::Request>();
    q->trajectory_id = *first_traj_;
    query_cli_->async_send_request(q, [this](rclcpp::Client<carto::srv::TrajectoryQuery>::SharedFuture f) {
      if (wait_ != Wait::Query) return;
      const auto r = f.get();
      if (r->status.code != carto::msg::StatusCode::OK || r->trajectory.empty())
        return restart_failed("첫 궤적 자세를 못 받음: " + r->status.message);
      tf2::Transform first;
      tf2::fromMsg(r->trajectory.front().pose, first);
      const tf2::Transform rel = flat(first).inverse() * restart_from_;
      auto s = std::make_shared<carto::srv::StartTrajectory::Request>();
      s->configuration_directory = carto_dir_;
      s->configuration_basename = carto_basename_;
      s->use_initial_pose = true;
      tf2::toMsg(rel, s->initial_pose);
      s->relative_to_trajectory_id = *first_traj_;
      expect(Wait::Start);
      start_cli_->async_send_request(s, [this](rclcpp::Client<carto::srv::StartTrajectory>::SharedFuture g) {
        if (wait_ != Wait::Start) return;
        const auto rr = g.get();
        if (rr->status.code != carto::msg::StatusCode::OK) return restart_failed("새 궤적 시작 실패: " + rr->status.message);
        active_traj_ = rr->trajectory_id;
        expect(Wait::FirstPose);
        say("지도 만들기 다시 시작 (궤적 " + std::to_string(active_traj_) + ", 첫 자세 " + xy(restart_from_) + ") — 첫 자세를 기다림");
      });
    });
  }

  // 새 궤적의 첫 자세: 넘긴 자세와의 차(지도 이어짐 확인용)를 알리고 끝낸다
  void first_pose_after_start(const tf2::Transform& map_track) {
    const tf2::Transform d = restart_from_.inverse() * flat(map_track);
    char buf[160];
    std::snprintf(buf, sizeof(buf), "첫 자세가 넘긴 자세와 %.3f m · %.1f° 차", std::hypot(d.getOrigin().x(), d.getOrigin().y()),
                  tf2::getYaw(d.getRotation()) * 180.0 / M_PI);
    resumed(buf);
  }

  void resumed(const std::string& note) {
    set_phase(Phase::Slam, "지도 만들기");
    const std::string ex = resume_explorer();
    if (!pending_fail_.empty()) return finish_request(false, pending_fail_ + " (지도 만들기로 되돌림" + ex + ")");
    finish_request(true, "평상시로 돌아옴 — 지도 만들기 이어 감 (" + note + ")" + ex);
  }

  void restart_failed(const std::string& why) {
    // smoke_mode 는 이미 꺼졌고 map → odom 을 마지막 값으로 계속 낸다. 지도 만들기는 멈춘 채 — 사람이 봐야 함
    set_phase(Phase::Slam, "지도 만들기 멈춤 — 다시 시작 못 함: " + why);
    const std::string ex = resume_explorer();
    finish_request(false, (pending_fail_.empty() ? std::string("평상시로 돌아왔으나 ") : pending_fail_ + " · ") +
                              "지도 만들기를 다시 시작 못 함: " + why + ex);
  }

  // 멈췄던 탐사를 다시 켠다. 임무 BT 가 순찰 중이면 켜지 않는다(밖에서 탐사를 켜면 BT 가 순찰을 끈다 — 순찰이 이어지게)
  std::string resume_explorer() {
    if (!paused_explorer_) return "";
    paused_explorer_ = false;
    if (!resume_explorer_) return " · 탐사는 멈춘 채 (explorer.resume false)";
    if (patrol_active_) return " · 임무 BT 순찰 중이라 탐사는 다시 안 켬";
    if (!explore_enable_->service_is_ready()) return " · 탐사 서비스 없음, 다시 못 켬";
    auto q = std::make_shared<SetBool::Request>();
    q->data = true;
    explore_enable_->async_send_request(q, [this](rclcpp::Client<SetBool>::SharedFuture f) {
      const auto r = f.get();
      say(r->success ? "탐사 다시 켬" : "탐사 다시 켜기 실패: " + r->message);
    });
    return " · 탐사 다시 켬";
  }

  // ---- 탐사 목표 → Nav2 ---------------------------------------------------------------------------
  void on_goal_marker(const visualization_msgs::msg::MarkerArray& ma) {
    for (const auto& mk : ma.markers) {
      if (mk.ns != "goal") continue;
      if (mk.action == visualization_msgs::msg::Marker::ADD && mk.header.frame_id == map_frame_) {
        goal_xy_ = tf2::Vector3(mk.pose.position.x, mk.pose.position.y, 0.0);
      } else {
        goal_xy_.reset();
      }
    }
  }
  std::optional<tf2::Vector3> fresh_goal() {
    // 탐사 노드는 목표가 바뀔 때만 표시를 내므로(publish_goal) 나이는 안 본다 — 지움(DELETE)이 올 때까지 마지막 목표
    return goal_xy_;
  }
  bool send_nav_goal(const tf2::Vector3& g) {
    if (!nav_->action_server_is_ready()) return false;
    Nav::Goal goal;
    goal.pose.header.frame_id = map_frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = g.x();
    goal.pose.pose.position.y = g.y();
    // 방향: 지금 자리에서 목표를 보는 쪽 (탐사 목표는 칸 자리만 있음)
    double yaw = 0.0;
    try {
      const auto mb = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      yaw = std::atan2(g.y() - mb.transform.translation.y, g.x() - mb.transform.translation.x);
    } catch (const tf2::TransformException&) {
    }
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    goal.pose.pose.orientation = tf2::toMsg(q);
    rclcpp_action::Client<Nav>::SendGoalOptions o;
    o.goal_response_callback = [this](const rclcpp_action::ClientGoalHandle<Nav>::SharedPtr& h) {
      if (!h) return say("Nav2 가 탐사 목표를 거절");
      sent_goal_ = h;
    };
    o.result_callback = [this](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult& r) {
      if (sent_goal_ && r.goal_id == sent_goal_->get_goal_id()) sent_goal_.reset();
      say(r.code == rclcpp_action::ResultCode::SUCCEEDED ? "연기 속 탐사 목표 도착 — 연기 모드를 끄면 탐사를 이어 감"
          : r.code == rclcpp_action::ResultCode::CANCELED ? "연기 속 탐사 목표 취소됨"
                                                          : "연기 속 탐사 목표 못 감 (Nav2)");
    };
    nav_->async_send_goal(goal, o);
    return true;
  }

  static std::string xy(const tf2::Vector3& v) {
    char b[48];
    std::snprintf(b, sizeof(b), "%.2f, %.2f", v.x(), v.y());
    return b;
  }
  static std::string xy(const tf2::Transform& t) {
    char b[64];
    std::snprintf(b, sizeof(b), "%.2f, %.2f, %.0f°", t.getOrigin().x(), t.getOrigin().y(), tf2::getYaw(t.getRotation()) * 180.0 / M_PI);
    return b;
  }

  // ---- 시간 끝 · 준비 검사 -----------------------------------------------------------------------------
  void on_tick() {
    if (held_goal_ && (now() - held_since_).seconds() > localize_timeout_s_) {
      RCLCPP_WARN(get_logger(), "연기 모드 시작 자세 찾기가 %.0f s 안에 안 끝남 — 지금 자세로 감", localize_timeout_s_);
      release_goal();
    }
    if (wait_ == Wait::None) {
      if (phase_ == Phase::Slam && last_fed_ && (now() - *last_fed_).seconds() > pose_stale_s_ * 5.0)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Cartographer 자세가 %.0f s 째 안 옴", (now() - *last_fed_).seconds());
      return;
    }
    const double limit = wait_ == Wait::FirstPose ? resume_timeout_s_ : step_timeout_s_;
    if ((now() - wait_since_).seconds() < limit) return;
    const Wait w = wait_;
    wait_ = Wait::None;
    switch (w) {
      case Wait::States: return abort_enter("get_trajectory_states 답 없음", false);
      case Wait::ExplorerOff: say("탐사 멈춤 답 없음 — 그대로 진행"); return finish_trajectory();
      case Wait::Finish: return abort_enter("finish_trajectory 답 없음", true);
      case Wait::Map: return abort_enter("궤적을 끝낸 뒤 /map 이 안 옴", true);
      case Wait::SmokeMap: return abort_enter("연기 모드 노드가 얼린 지도를 받았다는 표시(smoke_mode/map)가 없음", true);
      case Wait::SmokeOn: return abort_enter("smoke_mode/set_direct 답 없음", true);
      case Wait::SmokeOff:
        set_phase(Phase::Smoke, "연기 모드");
        return finish_request(false, "연기 모드 못 끔: smoke_mode/set_direct 답 없음");
      case Wait::Query: return restart_failed("trajectory_query 답 없음");
      case Wait::Start: return restart_failed("start_trajectory 답 없음");
      case Wait::FirstPose: return resumed("첫 자세가 " + std::to_string(static_cast<int>(resume_timeout_s_)) + " s 안에 안 옴 — 라이다 확인");
      case Wait::None: return;
    }
  }

  // 파라미터
  std::string map_frame_, odom_frame_, base_frame_, tracking_frame_, carto_dir_, carto_basename_, save_dir_, save_stem_;
  std::string explorer_, nav_action_, patrol_topic_;
  double pose_rate_, odom_tf_tolerance_, pose_stale_s_, save_free_, save_occ_, map_settle_s_, step_timeout_s_, resume_timeout_s_, localize_timeout_s_;

  bool pause_explorer_, goal_to_nav2_, resume_explorer_;

  // 상태
  Phase phase_ = Phase::Slam;
  bool freeze_only_ = false;   // 켜기 ①~③ 만 하고 멈춤 (지도 저장)
  bool from_frozen_ = false;   // 저장한 지도로 연기 켜는 중
  bool keep_frozen_ = false;   // 지금 연기는 저장한 지도로 켰음 — 끄면 저장한 지도로 돌아감
  Wait wait_ = Wait::None;
  rclcpp::Time wait_since_, finished_at_, frozen_sent_at_, smoke_asked_at_, held_since_;
  std::function<void(bool, const std::string&)> pending_;
  std::string pending_fail_, last_saved_, explore_state_;
  std::optional<rclcpp::Time> last_fed_;
  std::optional<int> first_traj_;
  int active_traj_ = 0;
  nav_msgs::msg::OccupancyGrid::SharedPtr frozen_;
  tf2::Transform restart_from_;
  bool paused_explorer_ = false, patrol_active_ = false, searching_ = false;
  std::optional<tf2::Vector3> goal_xy_, explorer_goal_, held_goal_;   // held: 제자리 한 바퀴가 끝나면 보낼 목표
  rclcpp_action::ClientGoalHandle<Nav>::SharedPtr sent_goal_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr frozen_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr frozen_state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, state_pub_;   // debug:=true 일 때만
  bool debug_ = false;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tracked_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_, smoke_map_sub_;
  rclcpp::Subscription<limo_fire_msgs::msg::SmokeStatus>::SharedPtr smoke_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr explore_state_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr patrol_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr search_sub_;
  rclcpp::Client<SetBool>::SharedPtr smoke_set_, explore_enable_;
  rclcpp::Client<carto::srv::GetTrajectoryStates>::SharedPtr states_cli_;
  rclcpp::Client<carto::srv::FinishTrajectory>::SharedPtr finish_cli_;
  rclcpp::Client<carto::srv::StartTrajectory>::SharedPtr start_cli_;
  rclcpp::Client<carto::srv::TrajectoryQuery>::SharedPtr query_cli_;
  rclcpp::Client<carto::srv::WriteState>::SharedPtr write_cli_;
  rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedPtr saver_cli_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp::Service<SetBool>::SharedPtr set_srv_, freeze_srv_;
  rclcpp::TimerBase::SharedPtr tick_, feed_timer_, stats_timer_;
  std::optional<geometry_msgs::msg::PoseStamped> waiting_pose_;   // 그 시각 odom TF 를 기다리는 Cartographer 자세 (가장 새 것 하나)
  rclcpp::Time pending_rx_;
  int fed_ = 0, fed_latest_ = 0;
};

}  // namespace limo_fire_navigation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_fire_navigation::SmokeSlamHandover>());
  rclcpp::shutdown();
  return 0;
}
