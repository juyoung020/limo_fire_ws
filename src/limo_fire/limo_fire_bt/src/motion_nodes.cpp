// 주행 노드: 순찰점 읽기·고르기, Nav2 목표, 멈춤, 안전거리 감시, 연기 속 수색, 프론티어 탐사
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <algorithm>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

#include "limo_fire_bt/nodes.hpp"
#include "limo_fire_bt/ros_helpers.hpp"

namespace limo_fire_bt
{

namespace
{
using BT::InputPort;
using BT::NodeStatus;
using BT::OutputPort;
using BT::PortsList;

class RosAction : public BT::StatefulActionNode
{
public:
  RosAction(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

protected:
  std::shared_ptr<RosContext> ctx_;
};

// Nav2 lifecycle_manager 가 노드를 모두 켤 때까지 기다린다 (<관리자>/is_active, std_srvs/Trigger 를 poll_s 마다).
// 같이 띄우면 Nav2 가 켜지기 전에 순찰 목표를 보내 거절당하므로 Boot 에서 먼저 기다린다. 끝없이 기다리며 10 s 마다 알린다
class WaitForLifecycleActive : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("service", "/lifecycle_manager_navigation/is_active", "std_srvs/Trigger"),
      InputPort<double>("poll_s", 1.0, "")};
  }
  NodeStatus onStart() override
  {
    const auto name = ctx_->resolve(need<std::string>(*this, "service"));
    if (!client_) {client_ = ctx_->node()->create_client<std_srvs::srv::Trigger>(name);}
    start_ = ctx_->now();
    next_ = start_;
    active_ = std::make_shared<bool>(false);
    return onRunning();
  }
  NodeStatus onRunning() override
  {
    if (*active_) {
      RCLCPP_INFO(ctx_->logger(), "%s: 켜짐", client_->get_service_name());
      return NodeStatus::SUCCESS;
    }
    const auto t = ctx_->now();
    if (t >= next_ && client_->service_is_ready()) {
      next_ = t + rclcpp::Duration::from_seconds(need<double>(*this, "poll_s"));
      auto flag = active_;
      client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
        [flag](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {*flag = f.get()->success;});
    }
    RCLCPP_INFO_THROTTLE(ctx_->logger(), *ctx_->node()->get_clock(), 10000, "%s 기다리는 중 (%.0f s)",
      client_->get_service_name(), (t - start_).seconds());
    return NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
  std::shared_ptr<bool> active_ = std::make_shared<bool>(false);
  rclcpp::Time start_, next_;
};

// 순찰점 파일 읽기. 형식 (sim/webots/README.md "월드 데이터 파일" 과 같음):
//   patrol: [[x, y], ...]        지도 좌표 (m)
//   robot_start: {x, y, yaw}     있으면 patrol 은 세계 좌표 → 지도 원점 = robot_start 로 옮긴다 (시뮬 월드 yaml)
// 방향은 다음 순찰점 쪽
class LoadPatrolRoute : public BT::SyncActionNode
{
public:
  LoadPatrolRoute(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("file", "순찰점 yaml"), OutputPort<Route>("route")};
  }
  NodeStatus tick() override
  {
    const auto file = need<std::string>(*this, "file");
    if (file.empty()) {
      // 실물: 순찰점은 RViz 에서 찍은 것(click_patrol → route_topic)만 쓴다. 기본 순찰점을 두지 않는다
      RCLCPP_INFO(ctx_->logger(), "순찰점 파일 없음 — RViz Publish Point 로 찍은 순찰점을 기다림");
      setOutput("route", Route{});
      return NodeStatus::SUCCESS;
    }
    Route route;
    try {
      const YAML::Node y = YAML::LoadFile(file);
      Pose2 start;
      if (const auto s = y["robot_start"]) {
        start = {s["x"].as<double>(), s["y"].as<double>(), s["yaw"].as<double>()};
      }
      const double c = std::cos(-start.yaw), s = std::sin(-start.yaw);
      for (const auto & p : y["patrol"]) {
        const double dx = p[0].as<double>() - start.x, dy = p[1].as<double>() - start.y;
        route.push_back({c * dx - s * dy, s * dx + c * dy, 0.0});
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(ctx_->logger(), "순찰점 파일 %s 를 못 읽음: %s", file.c_str(), e.what());
      return NodeStatus::FAILURE;
    }
    if (route.empty()) {
      RCLCPP_ERROR(ctx_->logger(), "순찰점 파일 %s: patrol 이 비었음", file.c_str());
      return NodeStatus::FAILURE;
    }
    for (size_t i = 0; i < route.size(); ++i) {
      const auto & n = route[(i + 1) % route.size()];
      route[i].yaw = route.size() > 1 ? std::atan2(n.y - route[i].y, n.x - route[i].x) : 0.0;
    }
    RCLCPP_INFO(ctx_->logger(), "순찰점 %zu 개 (%s)", route.size(), file.c_str());
    setOutput("route", route);
    return NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RosContext> ctx_;
};

// 순찰점을 차례로 (끝나면 처음부터). 다음 순찰을 이어서 하도록 위치는 노드가 기억한다.
// route_topic(nav_msgs/Path — RViz 에서 찍는 click_patrol 이 냄)에 순찰이 오면 그 뒤로는 파일 순찰 대신 그것만 쓴다:
// 바뀌면 첫 점부터, 비면(다 지움) 기다림. 순찰점이 하나도 없으면 RUNNING 으로 기다린다 (그동안에도 불 감지는 돈다)
class GetNextWaypoint : public BT::StatefulActionNode
{
public:
  GetNextWaypoint(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}
  static PortsList providedPorts()
  {
    return {InputPort<Route>("route"),
      InputPort<std::string>("route_topic", "/patrol/route", "nav_msgs/Path (click_patrol). 비면 파일 순찰만"),
      OutputPort<Pose2>("goal")};
  }
  NodeStatus onStart() override {return pick();}
  NodeStatus onRunning() override {return pick();}
  void onHalted() override {}

private:
  NodeStatus pick()
  {
    if (const auto topic = need<std::string>(*this, "route_topic"); !topic.empty()) {
      const auto msg = ctx_->latest<nav_msgs::msg::Path>(topic, rclcpp::QoS(1).reliable().transient_local());
      if (msg && msg != used_) {
        used_ = msg;
        Route r;
        for (const auto & p : msg->poses) {r.push_back({p.pose.position.x, p.pose.position.y, 0.0});}
        for (size_t i = 0; i < r.size(); ++i) {
          const auto & n = r[(i + 1) % r.size()];
          r[i].yaw = r.size() > 1 ? std::atan2(n.y - r[i].y, n.x - r[i].x) : 0.0;
        }
        topic_route_ = r;
        next_ = 0;
        RCLCPP_INFO(ctx_->logger(), "순찰점 바뀜: %zu 개 (%s) — 첫 점부터", r.size(), topic.c_str());
      }
    }
    const Route route = topic_route_ ? *topic_route_ : need<Route>(*this, "route");
    if (route.empty()) {
      ctx_->set_status("patrol", "순찰점 기다림 — RViz Publish Point 로 찍기");
      return NodeStatus::RUNNING;
    }
    const size_t i = next_++ % route.size();
    setOutput("goal", route[i]);
    ctx_->set_status("patrol", std::to_string(i + 1) + "/" + std::to_string(route.size()) + " (" + to_text(route[i]) + ")");
    return NodeStatus::SUCCESS;
  }

  std::shared_ptr<RosContext> ctx_;
  size_t next_ = 0;
  nav_msgs::msg::Path::ConstSharedPtr used_;
  std::optional<Route> topic_route_;
};

// Nav2 navigate_to_pose 로 goal 까지
class NavigateToWaypoint : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<Pose2>("goal"),
      InputPort<std::string>("action_name", "/navigate_to_pose", "nav2_msgs/action/NavigateToPose")};
  }
  NodeStatus onStart() override
  {
    if (!nav_) {nav_ = std::make_unique<NavGoal>(*ctx_, need<std::string>(*this, "action_name"));}
    goal_ = need<Pose2>(*this, "goal");
    nav_->send(goal_);
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    switch (nav_->poll()) {
      case CallState::Succeeded: return NodeStatus::SUCCESS;
      case CallState::Failed:
        RCLCPP_WARN(ctx_->logger(), "순찰점 (%s) 못 감: %s", to_text(goal_).c_str(), nav_->error().c_str());
        return NodeStatus::FAILURE;
      default: return NodeStatus::RUNNING;
    }
  }
  void onHalted() override {if (nav_) {nav_->cancel();}}

private:
  std::unique_ptr<NavGoal> nav_;
  Pose2 goal_;
};

// 순찰점에 못 간 것을 알리고 다음 순찰점으로
class LogPatrolIssue : public BT::SyncActionNode
{
public:
  LogPatrolIssue(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}
  static PortsList providedPorts() {return {InputPort<Pose2>("goal")};}
  NodeStatus tick() override
  {
    const auto g = getInput<Pose2>("goal");
    ctx_->event(std::string(R"({"event":"PATROL_POINT_SKIPPED","goal":")") +
      (g ? to_text(g.value()) : std::string()) + "\"}");
    return NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RosContext> ctx_;
};

// 바퀴 속도 명령. 타입은 그래프에서 고른다: 실물 섀시·Humble 시뮬은 Twist, Jazzy 시뮬 바퀴 제어기는 TwistStamped.
// 아직 받는 쪽이 없으면 그 명령은 건너뛴다
class WheelCommand
{
public:
  explicit WheelCommand(std::shared_ptr<RosContext> ctx) : ctx_(std::move(ctx)) {}
  void send(const std::string & topic_in_tree, double yaw_rate = 0.0)
  {
    if (!pub_ && !stamped_pub_) {
      const std::string topic = ctx_->resolve(topic_in_tree);
      const auto all = ctx_->node()->get_topic_names_and_types();
      const auto it = all.find(topic);
      if (it != all.end()) {
        const auto & types = it->second;
        if (std::find(types.begin(), types.end(), "geometry_msgs/msg/TwistStamped") != types.end()) {
          stamped_pub_ = ctx_->node()->create_publisher<geometry_msgs::msg::TwistStamped>(topic, 10);
        } else {
          pub_ = ctx_->node()->create_publisher<geometry_msgs::msg::Twist>(topic, 10);
        }
      }
    }
    geometry_msgs::msg::TwistStamped m;
    m.twist.angular.z = yaw_rate;
    if (pub_) {pub_->publish(m.twist);}
    if (stamped_pub_) {
      m.header.stamp = ctx_->now();
      m.header.frame_id = ctx_->param<std::string>("robot_frame");
      stamped_pub_->publish(m);
    }
  }

private:
  std::shared_ptr<RosContext> ctx_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_pub_;
};

// 멈춤: Nav2 목표를 모두 취소하고 /cmd_vel 0 을 낸다 (받는 쪽이 아직 없으면 목표 취소만으로도 멈춘다)
class StopRobot : public BT::SyncActionNode
{
public:
  StopRobot(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)), wheels_(ctx_) {}
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("cmd_vel_topic", "/cmd_vel", "0 속도 발행 (Twist·TwistStamped 는 그래프에서 고름)"),
      InputPort<std::string>("action_name", "/navigate_to_pose", "목표를 취소할 Nav2 액션"),
      InputPort<bool>("stop_outside_explore", false, "true: 운용 화면 단추로 켠(BT 밖) 탐사도 끔 — 불 대응 시작 때")};
  }
  NodeStatus tick() override
  {
    if (!nav_) {nav_ = std::make_unique<NavGoal>(*ctx_, need<std::string>(*this, "action_name"));}
    nav_->cancel_all();
    if (need<bool>(*this, "stop_outside_explore")) {ctx_->stop_outside_explore("HAZARD_DETECTED");}
    wheels_.send(need<std::string>(*this, "cmd_vel_topic"));
    return NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RosContext> ctx_;
  std::unique_ptr<NavGoal> nav_;
  WheelCommand wheels_;
};

// 로봇 좌표로 옮긴 라이다 점 (차체·붙은 선은 뺌). 라이다가 없거나 0.5 s 넘게 오래됐으면 nullopt 와 까닭
std::optional<std::vector<std::pair<double, double>>> scan_points(RosContext & ctx, const std::string & topic, std::string & why)
{
  rclcpp::Time at;
  const auto s = ctx.latest<sensor_msgs::msg::LaserScan>(topic, rclcpp::SensorDataQoS(), &at);
  if (!s || (ctx.now() - at).seconds() > 0.5) {why = "라이다가 없어 둘레를 확인 못 함"; return std::nullopt;}
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = ctx.tf().lookupTransform(ctx.param<std::string>("robot_frame"), s->header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    why = std::string("라이다 TF 없음: ") + e.what();
    return std::nullopt;
  }
  std::vector<std::pair<double, double>> out;
  for (std::size_t i = 0; i < s->ranges.size(); ++i) {
    const double r = s->ranges[i];
    if (!std::isfinite(r) || r < s->range_min || r > s->range_max) {continue;}
    const double a = s->angle_min + i * s->angle_increment;
    geometry_msgs::msg::PointStamped p, q;
    p.point.x = r * std::cos(a);
    p.point.y = r * std::sin(a);
    tf2::doTransform(p, q, tf);
    if (std::abs(q.point.x) < 0.18 && std::abs(q.point.y) < 0.13) {continue;}   // 차체(0.32 × 0.22 m)
    out.emplace_back(q.point.x, q.point.y);
  }
  return out;
}

// 멈춰 서서 불·연기를 다시 본다. 탐사·순찰로 도는 중에 스쳐 본 불은 멈추고 나면 화면 밖이라 조준이 거절됐다(2026-12-15 실물).
// 보기(look_s) → 안 보이면 location 쪽으로 제자리 회전 → 보기 → 그래도 없으면 한 바퀴 돌며 찾기 → 보기.
// 선 채로 settle_s 동안 min_hits 장 넘게 보이면 SUCCESS. 끝내 안 보이거나, 둘레 clear_radius_m 안에 라이다 점이 있어 못 돌거나,
// 시간이 넘으면 FAILURE. 돌기는 바퀴에 바로 내므로 리모컨 오토여야 돈다(수동이면 시간 초과)
class LookAtHazard : public RosAction
{
public:
  LookAtHazard(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : RosAction(name, cfg, ctx), wheels_(ctx) {}
  static PortsList providedPorts()
  {
    return {InputPort<MapPoint>("location", "불·연기 지도 위치 (대략이어도 됨)"),
      InputPort<std::string>("detections_topic", "/perception/detections", ""), InputPort<double>("min_score", 0.5, ""),
      InputPort<int>("min_hits", 5, "settle_s 동안 이 장 수 넘게"),
      InputPort<std::string>("cmd_vel_topic", "/cmd_vel", "제자리 회전"),
      InputPort<std::string>("scan_topic", "/scan", "돌기 전·도는 동안 둘레 확인"),
      InputPort<double>("settle_s", 1.0, "멈춘 뒤 본 것만 치게 기다리는 시간"),
      InputPort<double>("look_s", 2.0, "한 자리에서 보는 최대 시간"),
      InputPort<double>("yaw_rate", 0.5, "rad/s"),
      InputPort<double>("clear_radius_m", 0.24, "로봇 가운데에서 이 안에 라이다 점이 있으면 안 돎 (차체 모서리 0.19 m)"),
      InputPort<double>("timeout_s", 30.0, "전체")};
  }
  NodeStatus onStart() override
  {
    ctx_->latest<sensor_msgs::msg::LaserScan>(need<std::string>(*this, "scan_topic"), rclcpp::SensorDataQoS());   // 첫 호출이 구독을 만든다
    start_ = ctx_->now();
    turned_to_fire_ = swept_ = false;
    look();
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    const auto t = ctx_->now();
    if ((t - start_).seconds() > need<double>(*this, "timeout_s")) {return give_up("시간 초과 (리모컨 수동이면 돌지 않음)");}
    if (phase_ == Phase::Look) {
      const double in = (t - since_).seconds(), settle = need<double>(*this, "settle_s");
      if (in < settle) {wheels_.send(need<std::string>(*this, "cmd_vel_topic")); return NodeStatus::RUNNING;}
      if (hits(settle) >= need<int>(*this, "min_hits")) {
        RCLCPP_INFO(ctx_->logger(), "불·연기를 선 채로 다시 봄 (%.1f s)", (t - start_).seconds());
        return NodeStatus::SUCCESS;
      }
      if (in < need<double>(*this, "look_s")) {return NodeStatus::RUNNING;}
      const auto robot = ctx_->robot_pose();
      if (!robot) {return give_up("로봇 위치 없음");}
      last_yaw_ = robot->yaw;
      turned_ = 0;
      if (!turned_to_fire_) {
        turned_to_fire_ = true;
        phase_ = Phase::Face;
        RCLCPP_INFO(ctx_->logger(), "멈추니 불·연기가 안 보임 — 본 쪽으로 돎 (%.0f°)", bearing(*robot) * 180 / M_PI);
      } else if (!swept_) {
        swept_ = true;
        phase_ = Phase::Sweep;
        RCLCPP_INFO(ctx_->logger(), "본 쪽에도 없음 — 한 바퀴 돌며 찾음");
      } else {
        return give_up("한 바퀴 돌아도 안 보임");
      }
      return NodeStatus::RUNNING;
    }
    const auto robot = ctx_->robot_pose();
    if (!robot) {return give_up("로봇 위치 없음");}
    if (const auto why = blocked()) {return give_up(*why);}
    const double rate = need<double>(*this, "yaw_rate");
    if (phase_ == Phase::Face) {
      const double err = bearing(*robot);
      if (std::abs(err) < 0.12) {look(); return NodeStatus::RUNNING;}   // 약 7° — 카메라 반각 33° 안에 넉넉히
      wheels_.send(need<std::string>(*this, "cmd_vel_topic"),
        std::copysign(std::clamp(1.5 * std::abs(err), std::min(0.25, rate), rate), err));
      return NodeStatus::RUNNING;
    }
    turned_ += std::abs(std::remainder(robot->yaw - last_yaw_, 2 * M_PI));
    last_yaw_ = robot->yaw;
    if (hits(0.3) >= 3 || turned_ >= 2 * M_PI) {look(); return NodeStatus::RUNNING;}
    wheels_.send(need<std::string>(*this, "cmd_vel_topic"), rate);
    return NodeStatus::RUNNING;
  }
  void onHalted() override {wheels_.send(need<std::string>(*this, "cmd_vel_topic"));}

private:
  enum class Phase {Look, Face, Sweep};

  void look()
  {
    phase_ = Phase::Look;
    since_ = ctx_->now();
    wheels_.send(need<std::string>(*this, "cmd_vel_topic"));
  }
  NodeStatus give_up(const std::string & why)
  {
    wheels_.send(need<std::string>(*this, "cmd_vel_topic"));
    RCLCPP_WARN(ctx_->logger(), "불·연기 다시 보기 실패: %s", why.c_str());
    return NodeStatus::FAILURE;
  }
  int hits(double window_s)
  {
    const auto topic = need<std::string>(*this, "detections_topic");
    const double score = need<double>(*this, "min_score");
    return std::max(ctx_->detection_hits(topic, ctx_->param<std::string>("classes.fire"), score, window_s),
             ctx_->detection_hits(topic, ctx_->param<std::string>("classes.smoke"), score, window_s));
  }
  double bearing(const Pose2 & robot)
  {
    const auto f = need<MapPoint>(*this, "location");
    return std::remainder(std::atan2(f.y - robot.y, f.x - robot.x) - robot.yaw, 2 * M_PI);
  }
  // 돌면 안 되는 까닭. 라이다를 못 믿어도 안 돈다
  std::optional<std::string> blocked()
  {
    std::string why;
    const auto points = scan_points(*ctx_, need<std::string>(*this, "scan_topic"), why);
    if (!points) {return why;}
    const double r = need<double>(*this, "clear_radius_m");
    for (const auto & [x, y] : *points) {if (std::hypot(x, y) < r) {return "둘레가 좁아 돌지 않음";}}
    return std::nullopt;
  }

  WheelCommand wheels_;
  Phase phase_ = Phase::Look;
  rclcpp::Time start_, since_;
  bool turned_to_fire_ = false, swept_ = false;
  double last_yaw_ = 0, turned_ = 0;
};

// 거리를 못 잰 불 쪽으로 Nav2 로 step_m 만 다가간다 (멀고 작은 불에는 깊이 값이 없어 제자리에서는 몇 번을 재도 같다, 2026-12-15 실물).
// location 은 거리를 모르는 대략 위치라 방향만 쓴다. 그 방향 폭 corridor_m 안의 라이다 점(불일 수도 있음)까지 keep_m 은 남긴다.
// 갈 수 있는 거리가 min_step_m 보다 짧거나, 라이다가 없거나, Nav2 가 실패하거나, 시간이 넘으면 FAILURE
class StepTowardHazard : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<MapPoint>("location", "불 지도 위치 (방향만 씀)"),
      InputPort<std::string>("action_name", "/navigate_to_pose", ""), InputPort<std::string>("scan_topic", "/scan", ""),
      InputPort<double>("step_m", 0.6, "한 번에 다가가는 거리"),
      InputPort<double>("min_step_m", 0.35, "이보다 짧으면 안 감 (Nav2 도착 허용 0.25 m 보다 길게)"),
      InputPort<double>("keep_m", 0.8, "앞에 있는 것까지 로봇 가운데에서 남길 거리"),
      InputPort<double>("corridor_m", 0.4, "앞을 보는 폭"),
      InputPort<double>("timeout_s", 20.0, "")};
  }
  NodeStatus onStart() override
  {
    if (!nav_) {nav_ = std::make_unique<NavGoal>(*ctx_, need<std::string>(*this, "action_name"));}
    start_ = ctx_->now();
    const auto robot = ctx_->robot_pose();
    if (!robot) {return give_up("로봇 위치 없음");}
    const auto fire = need<MapPoint>(*this, "location");
    const double yaw = std::atan2(fire.y - robot->y, fire.x - robot->x);
    std::string why;
    const auto points = scan_points(*ctx_, need<std::string>(*this, "scan_topic"), why);
    if (!points) {return give_up(why);}
    const double c = std::cos(yaw - robot->yaw), s = std::sin(yaw - robot->yaw), half = need<double>(*this, "corridor_m") / 2;
    double ahead = 1e9;
    for (const auto & [x, y] : *points) {
      const double along = c * x + s * y, side = -s * x + c * y;
      if (along > 0 && std::abs(side) < half) {ahead = std::min(ahead, along);}
    }
    const double step = std::min(need<double>(*this, "step_m"), ahead - need<double>(*this, "keep_m"));
    if (step < need<double>(*this, "min_step_m")) {return give_up("앞이 가까워 더 못 다가감");}
    RCLCPP_INFO(ctx_->logger(), "불까지 거리를 못 재 %.2f m 다가감", step);
    nav_->send({robot->x + step * std::cos(yaw), robot->y + step * std::sin(yaw), yaw});
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    const auto s = nav_->poll();
    if (s == CallState::Succeeded) {return NodeStatus::SUCCESS;}
    if (s == CallState::Failed) {return give_up(nav_->error());}
    if ((ctx_->now() - start_).seconds() > need<double>(*this, "timeout_s")) {
      nav_->cancel();
      return give_up("시간 초과");
    }
    return NodeStatus::RUNNING;
  }
  void onHalted() override {if (nav_) {nav_->cancel();}}

private:
  NodeStatus give_up(const std::string & why)
  {
    RCLCPP_WARN(ctx_->logger(), "불 쪽으로 못 다가감: %s", why.c_str());
    return NodeStatus::FAILURE;
  }
  std::unique_ptr<NavGoal> nav_;
  rclcpp::Time start_;
};

// 불에서 safe_distance_m 떨어진 곳(지금 로봇 쪽)으로 가서 불을 보며 머문다. 멈추게 하는 건 위의 Timeout
class MonitorFromSafeDistance : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<MapPoint>("location"), InputPort<double>("safe_distance_m", 2.0, ""),
      InputPort<std::string>("action_name", "/navigate_to_pose", ""),
      InputPort<std::string>("detections_topic", "/perception/detections", ""), InputPort<double>("min_score", 0.5, "")};
  }
  NodeStatus onStart() override
  {
    if (!nav_) {nav_ = std::make_unique<NavGoal>(*ctx_, need<std::string>(*this, "action_name"));}
    const auto fire = need<MapPoint>(*this, "location");
    const auto robot = ctx_->robot_pose();
    if (!robot) {return NodeStatus::FAILURE;}
    const double d = need<double>(*this, "safe_distance_m");
    double dx = robot->x - fire.x, dy = robot->y - fire.y;
    const double n = std::hypot(dx, dy);
    if (n < 1e-3) {dx = -std::cos(robot->yaw); dy = -std::sin(robot->yaw);} else {dx /= n; dy /= n;}
    nav_->send({fire.x + dx * d, fire.y + dy * d, std::atan2(-dy, -dx)});
    arrived_ = false;
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    if (!arrived_) {
      const auto s = nav_->poll();
      if (s == CallState::Failed) {
        RCLCPP_WARN(ctx_->logger(), "안전거리 자리로 못 감: %s", nav_->error().c_str());
        return NodeStatus::FAILURE;
      }
      if (s == CallState::Succeeded) {
        arrived_ = true;
        RCLCPP_INFO(ctx_->logger(), "안전거리에서 감시 중");
      }
    }
    const int hits = ctx_->detection_hits(need<std::string>(*this, "detections_topic"),
        ctx_->param<std::string>("classes.fire"), need<double>(*this, "min_score"), ctx_->param<double>("hit_window_s"));
    RCLCPP_INFO_THROTTLE(ctx_->logger(), *ctx_->node()->get_clock(), 10000, "감시: 최근 %.1f s 불 탐지 %d 장",
      ctx_->param<double>("hit_window_s"), hits);
    return NodeStatus::RUNNING;
  }
  void onHalted() override {if (nav_) {nav_->cancel();}}

private:
  std::unique_ptr<NavGoal> nav_;
  bool arrived_ = false;
};

// 연기 속 수색: limo_fire_navigation smoke_search 에 맡긴다 — 예약(smoke_search/set true) → 예약됨(state armed)을 확인 → 연기 모드 켬(smoke_mode/set).
// 그 노드가 제자리 한 바퀴로 자세를 확인하고 지도에서 뽑은 경유지를 Nav2 로 돌며 사람을 센다. state 가 done 이면 SUCCESS, failed·idle·노드 사라짐·시간 초과는 FAILURE.
// 끝나거나 멈추면 수색과 연기 모드를 끈다. 끝난 글(들른 경유지·사람 수)은 알림 SMOKE_SEARCH_END 로 남긴다
class SearchSmokeZone : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("search_service", "/smoke_search/set", "std_srvs/SetBool"),
      InputPort<std::string>("state_topic", "/smoke_search/state", "std_msgs/String: idle·armed·spin·search·done·failed"),
      InputPort<std::string>("status_topic", "/smoke_search/status", "std_msgs/String: 사람이 읽는 글"),
      InputPort<std::string>("people_topic", "/smoke_search/people", "geometry_msgs/PoseArray: 찾은 사람 (map)"),
      InputPort<std::string>("smoke_service", "/smoke_mode/set", "std_srvs/SetBool"),
      InputPort<double>("timeout_s", 720.0, "전체 상한 (smoke_search 의 한 바퀴 40 s + timeout 600 s 보다 길게)"),
      OutputPort<int>("people", "이번 수색에서 찾은 사람 수")};
  }
  NodeStatus onStart() override
  {
    if (!search_) {
      search_ = std::make_unique<SetBoolCall>(*ctx_, need<std::string>(*this, "search_service"));
      smoke_ = std::make_unique<SetBoolCall>(*ctx_, need<std::string>(*this, "smoke_service"));
    }
    text("state_topic");   // 첫 호출이 구독을 만든다
    text("status_topic");
    people();
    setOutput("people", 0);
    step_ = Step::Arm;
    ended_ = false;
    start_ = ctx_->now();
    search_->send(true);
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    if ((ctx_->now() - start_).seconds() > need<double>(*this, "timeout_s")) {return end(false, "시간 초과");}
    const auto state = text("state_topic");
    const bool busy = state == "armed" || state == "spin" || state == "search";
    switch (step_) {
      case Step::Arm: {
          const auto s = search_->poll();
          if (s == CallState::Failed) {return end(false, search_->error());}
          // 지난 수색의 done·failed 가 latched 로 남아 있으므로 예약된 것을 본 뒤에 켠다
          if (s != CallState::Succeeded || !busy) {return NodeStatus::RUNNING;}
          smoke_->send(true);
          step_ = Step::Smoke;
          return NodeStatus::RUNNING;
        }
      case Step::Smoke: {
          const auto s = smoke_->poll();
          if (s == CallState::Failed) {return end(false, "연기 모드 못 켬: " + smoke_->error());}
          if (s == CallState::Succeeded) {step_ = Step::Search;}
          return NodeStatus::RUNNING;
        }
      case Step::Search: break;
    }
    setOutput("people", people());
    if (busy) {
      if (ctx_->node()->count_publishers(ctx_->resolve(need<std::string>(*this, "state_topic"))) == 0) {
        return end(false, "수색 노드가 사라짐");
      }
      return NodeStatus::RUNNING;
    }
    if (!ended_) {   // 끝난 글(status)이 상태보다 늦게 올 수 있어 한 틱 뒤에 읽는다
      ended_ = true;
      return NodeStatus::RUNNING;
    }
    return end(state == "done", text("status_topic"));
  }
  void onHalted() override {off();}

private:
  enum class Step {Arm, Smoke, Search};

  std::string text(const char * port)
  {
    const auto m = ctx_->latest<std_msgs::msg::String>(need<std::string>(*this, port),
        rclcpp::QoS(1).transient_local().reliable());
    return m ? m->data : std::string();
  }
  int people()
  {
    const auto m = ctx_->latest<geometry_msgs::msg::PoseArray>(need<std::string>(*this, "people_topic"),
        rclcpp::QoS(1).transient_local().reliable());
    return m ? static_cast<int>(m->poses.size()) : 0;
  }
  NodeStatus end(bool ok, const std::string & why)
  {
    off();
    if (ok) {RCLCPP_INFO(ctx_->logger(), "연기 속 수색 끝: %s", why.c_str());}
    else {RCLCPP_WARN(ctx_->logger(), "연기 속 수색 못 끝냄: %s", why.c_str());}
    ctx_->event(std::string(R"({"event":"SMOKE_SEARCH_END","done":)") + (ok ? "true" : "false") +
      R"(,"reason":")" + json_escape(why) + "\"}");
    return ok ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }
  void off()
  {
    if (search_) {search_->fire_and_forget(false);}
    if (smoke_ && !smoke_->fire_and_forget(false)) {
      RCLCPP_WARN(ctx_->logger(), "연기 모드 끄기 못 보냄 (서비스 없음)");
    }
  }

  std::unique_ptr<SetBoolCall> search_, smoke_;
  Step step_ = Step::Arm;
  bool ended_ = false;
  rclcpp::Time start_;
};

// 탐사 노드(limo_fire_explore 합친 탐사 /explore — ~/enable · ~/state)를 켜고 state 가 done 이 될 때까지. 멈추면 끈다.
// survivors = 탐사하며 지도에 올라간 사람 수
class ExploreFrontiers : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("explorer", "/explore", "탐사 노드 이름 (~/enable, ~/state)"),
      InputPort<std::string>("objects_topic", "/perception/objects", ""),
      OutputPort<int>("survivors")};
  }
  NodeStatus onStart() override
  {
    const auto ns = need<std::string>(*this, "explorer");
    if (!enable_) {enable_ = std::make_unique<SetBoolCall>(*ctx_, ns + "/enable");}
    state_topic_ = ns + "/state";
    enabled_ = false;
    ctx_->set_bt_exploring(true);   // BT 가 켠 탐사 — 순찰을 끄지 않게
    enable_->send(true);
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    setOutput("survivors", static_cast<int>(ctx_->objects(need<std::string>(*this, "objects_topic"),
      ctx_->param<std::string>("classes.person"), 0.0).size()));
    if (!enabled_) {
      const auto s = enable_->poll();
      if (s == CallState::Failed) {
        RCLCPP_WARN(ctx_->logger(), "탐사 못 켬: %s", enable_->error().c_str());
        ctx_->set_bt_exploring(false);
        return NodeStatus::FAILURE;
      }
      if (s != CallState::Succeeded) {return NodeStatus::RUNNING;}
      enabled_ = true;
      started_ = ctx_->now();
    }
    const auto st = ctx_->latest<std_msgs::msg::String>(state_topic_, rclcpp::QoS(1).reliable().transient_local());
    // 켠 직후 남아 있던 done 을 끝으로 읽지 않게 잠깐 기다린다
    if (!st || (ctx_->now() - started_).seconds() < 1.0) {return NodeStatus::RUNNING;}
    if (st->data == "done") {
      enable_->fire_and_forget(false);
      ctx_->set_bt_exploring(false);
      return NodeStatus::SUCCESS;
    }
    if (st->data == "idle" || st->data == "paused") {
      // paused = 탐사 노드가 스스로 멈춤 (리모컨 오토 아님·부딪힘·지시 실패) — 기다리지 않고 실패로 알려 베이직으로
      RCLCPP_WARN(ctx_->logger(), "탐사 노드가 멈춤(%s)", st->data.c_str());
      ctx_->set_bt_exploring(false);
      return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
  }
  void onHalted() override
  {
    if (enable_ && !enable_->fire_and_forget(false)) {RCLCPP_WARN(ctx_->logger(), "탐사 끄기 못 보냄");}
    ctx_->set_bt_exploring(false);
  }

private:
  std::unique_ptr<SetBoolCall> enable_;
  std::string state_topic_;
  bool enabled_ = false;
  rclcpp::Time started_;
};

}  // namespace

void register_motion_nodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<RosContext> & ctx)
{
  f.registerNodeType<LoadPatrolRoute>("LoadPatrolRoute", ctx);
  f.registerNodeType<WaitForLifecycleActive>("WaitForLifecycleActive", ctx);
  f.registerNodeType<GetNextWaypoint>("GetNextWaypoint", ctx);
  f.registerNodeType<NavigateToWaypoint>("NavigateToWaypoint", ctx);
  f.registerNodeType<LogPatrolIssue>("LogPatrolIssue", ctx);
  f.registerNodeType<StopRobot>("StopRobot", ctx);
  f.registerNodeType<LookAtHazard>("LookAtHazard", ctx);
  f.registerNodeType<StepTowardHazard>("StepTowardHazard", ctx);
  f.registerNodeType<MonitorFromSafeDistance>("MonitorFromSafeDistance", ctx);
  f.registerNodeType<SearchSmokeZone>("SearchSmokeZone", ctx);
  f.registerNodeType<ExploreFrontiers>("ExploreFrontiers", ctx);
}

}  // namespace limo_fire_bt
