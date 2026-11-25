// 발사대 노드: 조준 노드(limo_fire_hardware approach_aim) 한 바퀴 맡기기, 공 다시 넣기 기다리기.
// 조준 노드가 다가가기·자리·거리·좌우·(auto_fire_enabled 면) 장전+발사를 다 하고, 여기서는 시작·취소와 끝 상태만 본다
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "limo_fire_bt/nodes.hpp"

namespace limo_fire_bt
{

namespace
{
using BT::BidirectionalPort;
using BT::InputPort;
using BT::NodeStatus;
using BT::OutputPort;
using BT::PortsList;
using Trigger = std_srvs::srv::Trigger;

// 조준 노드가 한 바퀴를 끝낸 상태 (approach_aim_node.cpp finish · begin_cancel). shot_done 만 성공
bool aim_terminal(const std::string & s)
{
  static const std::set<std::string> kEnd = {"shot_done", "aim_ready", "preview_ready", "shot_rejected",
    "shot_unconfirmed", "failed", "cancelled", "stop_unconfirmed"};
  return kEnd.count(s) > 0;
}

// 레버가 움직였을 수 있는 끝 — 공이 나갔다고 보고 다음 발 전에 다시 넣기를 기다린다
bool aim_fired(const std::string & s) {return s == "shot_done" || s == "shot_unconfirmed";}

struct AimInbox
{
  std::size_t received = 0;            // 받은 상태 수 (latched 마지막 바퀴 끝 포함)
  std::string status;                  // 마지막 ~/status 한 줄
  bool collecting = false;
  std::vector<std::string> since_start;  // start 를 보낸 뒤 받은 상태
};

// 조준 노드 한 바퀴: ~/state 의 지난 끝 상태(latched)를 먼저 받아 둔 뒤 ~/start 를 부르고,
// 그 뒤에 온 상태가 끝 상태가 될 때까지 RUNNING. shot_done 이면 SUCCESS, 다른 끝·거절·시간 초과는 FAILURE.
// 멈추면(halt) ~/cancel — 조준 노드가 Nav2·회전·발사 동작을 취소하고 정지를 확인한다
class ApproachAimAndShoot : public BT::StatefulActionNode
{
public:
  ApproachAimAndShoot(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)), inbox_(std::make_shared<AimInbox>()) {}

  static PortsList providedPorts()
  {
    return {InputPort<std::string>("aim_node", "/launcher/approach_aim", "조준 노드 (~/start · ~/cancel · ~/state · ~/status)"),
      InputPort<double>("timeout_s", 180.0, "한 바퀴 최대 시간 (넘으면 ~/cancel)"),
      BidirectionalPort<bool>("ball_loaded", "공이 들어 있나 — 쏘면(shot_done · shot_unconfirmed) false 로 씀"),
      OutputPort<std::string>("result", "끝 상태 (shot_done · aim_ready · failed · timeout · refused …)"),
      OutputPort<std::string>("reason", "조준 노드가 남긴 한 줄")};
  }

  NodeStatus onStart() override
  {
    connect();
    setOutput("result", std::string());
    setOutput("reason", std::string());
    phase_ = Phase::Connecting;
    since_ = ctx_->now();
    return onRunning();
  }

  NodeStatus onRunning() override
  {
    const double t = (ctx_->now() - since_).seconds();
    const double wait = ctx_->param<double>("server_timeout_s");
    if (phase_ == Phase::Connecting) {
      // 조준 노드는 뜨자마자 idle 을 latched 로 낸다 — 그것(또는 지난 바퀴 끝)을 받기 전에 보내면 옛 끝을 이번 것으로 볼 수 있다
      if (!start_->service_is_ready() || inbox_->received == 0) {
        if (t > wait) {return end("unavailable", "조준 노드 " + ns_ + " 가 없음 (real.launch aim:=true)");}
        return NodeStatus::RUNNING;
      }
      inbox_->since_start.clear();
      inbox_->collecting = true;
      reply_ = std::make_shared<std::optional<Trigger::Response>>();
      auto slot = reply_;
      start_->async_send_request(std::make_shared<Trigger::Request>(),
        [slot](rclcpp::Client<Trigger>::SharedFuture f) {*slot = *f.get();});
      phase_ = Phase::Starting;
      since_ = ctx_->now();
      return NodeStatus::RUNNING;
    }
    if (phase_ == Phase::Starting) {
      if (!*reply_) {
        if (t > wait) {return end("no_reply", "조준 노드가 ~/start 에 답하지 않음");}
        return NodeStatus::RUNNING;
      }
      if (!(*reply_)->success) {return end("refused", (*reply_)->message);}
      RCLCPP_INFO(ctx_->logger(), "발사대 조준 시작: %s", (*reply_)->message.c_str());
      phase_ = Phase::Running;
      since_ = ctx_->now();
    }
    for (const auto & s : inbox_->since_start) {
      if (!aim_terminal(s)) {continue;}
      if (aim_fired(s)) {setOutput("ball_loaded", false);}
      return end(s, inbox_->status);
    }
    if (t > need<double>(*this, "timeout_s")) {
      cancel();
      return end("timeout", "조준 한 바퀴가 " + std::to_string(static_cast<int>(t)) + " s 를 넘음 — 취소 요청");
    }
    return NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    if (phase_ != Phase::Idle) {cancel();}
    phase_ = Phase::Idle;
    inbox_->collecting = false;
  }

private:
  enum class Phase { Idle, Connecting, Starting, Running };

  void connect()
  {
    if (start_) {return;}
    ns_ = need<std::string>(*this, "aim_node");
    auto n = ctx_->node();
    start_ = n->create_client<Trigger>(ns_ + "/start");
    cancel_ = n->create_client<Trigger>(ns_ + "/cancel");
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    std::weak_ptr<AimInbox> weak = inbox_;
    state_sub_ = n->create_subscription<std_msgs::msg::String>(ns_ + "/state", latched,
        [weak](std_msgs::msg::String::ConstSharedPtr m) {
          if (auto in = weak.lock()) {
            ++in->received;
            if (in->collecting) {in->since_start.push_back(m->data);}
          }
        });
    status_sub_ = n->create_subscription<std_msgs::msg::String>(ns_ + "/status", latched,
        [weak](std_msgs::msg::String::ConstSharedPtr m) {
          if (auto in = weak.lock()) {in->status = m->data;}
        });
  }

  void cancel()
  {
    if (cancel_ && cancel_->service_is_ready()) {
      cancel_->async_send_request(std::make_shared<Trigger::Request>());
    } else {
      RCLCPP_WARN(ctx_->logger(), "조준 노드 ~/cancel 이 없음 — 취소 못 보냄");
    }
  }

  NodeStatus end(const std::string & result, const std::string & reason)
  {
    phase_ = Phase::Idle;
    inbox_->collecting = false;
    setOutput("result", result);
    setOutput("reason", reason);
    if (result == "shot_done") {
      RCLCPP_INFO(ctx_->logger(), "발사대 한 발: %s", reason.c_str());
      return NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(ctx_->logger(), "발사대 조준 %s: %s", result.c_str(), reason.c_str());
    return NodeStatus::FAILURE;
  }

  std::shared_ptr<RosContext> ctx_;
  std::shared_ptr<AimInbox> inbox_;
  std::string ns_;
  rclcpp::Client<Trigger>::SharedPtr start_, cancel_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_, status_sub_;
  std::shared_ptr<std::optional<Trigger::Response>> reply_;
  Phase phase_ = Phase::Idle;
  rclcpp::Time since_;
};

// 사람이 공을 다시 넣었다는 신호(std_msgs/Empty) 를 기다린다. 시작한 뒤에 온 것만 친다. timeout_s 넘으면 FAILURE
//   ros2 topic pub --once /launcher/reloaded std_msgs/msg/Empty
class WaitForReload : public BT::StatefulActionNode
{
public:
  WaitForReload(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)), count_(std::make_shared<std::size_t>(0)) {}

  static PortsList providedPorts()
  {
    return {InputPort<std::string>("topic", "/launcher/reloaded", "std_msgs/Empty — 공을 넣었다"),
      InputPort<double>("timeout_s", 90.0, "")};
  }

  NodeStatus onStart() override
  {
    const auto topic = need<std::string>(*this, "topic");
    if (!sub_) {
      std::weak_ptr<std::size_t> weak = count_;
      sub_ = ctx_->node()->create_subscription<std_msgs::msg::Empty>(topic, rclcpp::QoS(10).reliable(),
          [weak](std_msgs::msg::Empty::ConstSharedPtr) {if (auto c = weak.lock()) {++*c;}});
    }
    at_start_ = *count_;
    since_ = ctx_->now();
    RCLCPP_WARN(ctx_->logger(), "발사대에 공을 넣고 알려 주세요: ros2 topic pub --once %s std_msgs/msg/Empty",
      ctx_->resolve(topic).c_str());
    return NodeStatus::RUNNING;
  }

  NodeStatus onRunning() override
  {
    if (*count_ > at_start_) {return NodeStatus::SUCCESS;}
    if ((ctx_->now() - since_).seconds() > need<double>(*this, "timeout_s")) {
      RCLCPP_WARN(ctx_->logger(), "공 다시 넣기를 기다리다 시간 초과");
      return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<RosContext> ctx_;
  std::shared_ptr<std::size_t> count_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_;
  std::size_t at_start_ = 0;
  rclcpp::Time since_;
};

}  // namespace

void register_launcher_nodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<RosContext> & ctx)
{
  f.registerNodeType<ApproachAimAndShoot>("ApproachAimAndShoot", ctx);
  f.registerNodeType<WaitForReload>("WaitForReload", ctx);
}

}  // namespace limo_fire_bt
