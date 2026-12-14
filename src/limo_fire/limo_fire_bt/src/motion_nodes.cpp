// 주행 노드: 순찰점 읽기·고르기, Nav2 목표, 멈춤, 안전거리 감시, 연기 속 수색, 프론티어 탐사
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <algorithm>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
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

// 멈춤: Nav2 목표를 모두 취소하고 /cmd_vel 0 을 낸다
class StopRobot : public BT::SyncActionNode
{
public:
  StopRobot(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}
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
    // 속도 토픽 타입은 그래프에서 고른다: 실물 섀시·Humble 시뮬은 Twist, Jazzy 시뮬 바퀴 제어기는 TwistStamped.
    // 아직 받는 쪽이 없으면 이번에는 0 속도를 건너뛴다 (Nav2 목표 취소만으로도 멈춘다)
    const std::string topic = ctx_->resolve(need<std::string>(*this, "cmd_vel_topic"));
    if (!pub_ && !stamped_pub_) {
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
    if (pub_) {pub_->publish(geometry_msgs::msg::Twist());}
    if (stamped_pub_) {
      geometry_msgs::msg::TwistStamped m;
      m.header.stamp = ctx_->now();
      m.header.frame_id = ctx_->param<std::string>("robot_frame");
      stamped_pub_->publish(m);
    }
    return NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RosContext> ctx_;
  std::unique_ptr<NavGoal> nav_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_pub_;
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
  f.registerNodeType<MonitorFromSafeDistance>("MonitorFromSafeDistance", ctx);
  f.registerNodeType<SearchSmokeZone>("SearchSmokeZone", ctx);
  f.registerNodeType<ExploreFrontiers>("ExploreFrontiers", ctx);
}

}  // namespace limo_fire_bt
