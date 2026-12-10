// 부품 노드: 펌프, 대피 안내 방송, 사람 추적.
// 펌프·스피커·레이더는 부품 대기라 토픽·서비스 이름과 타입이 "잠정"이다 (트리 XML 머리말, docs/bt_sim_plan.md).
// 없으면 고급 모드 진입 조건에서 걸러지고, 실행 중 사라지면 FAILURE → 베이직 복귀
#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <geometry_msgs/msg/pose_array.hpp>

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

// 펌프를 duration_ms 동안 켰다 끈다. 켜기가 거절되면 FAILURE, 멈추면 끈다
class SprayWater : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("pump_service", "/pump/set", "std_srvs/SetBool (잠정)"),
      InputPort<int>("duration_ms")};
  }
  NodeStatus onStart() override
  {
    if (!pump_) {pump_ = std::make_unique<SetBoolCall>(*ctx_, need<std::string>(*this, "pump_service"));}
    pump_->send(true);
    on_ = false;
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    if (!on_) {
      const auto s = pump_->poll();
      if (s == CallState::Failed) {
        RCLCPP_WARN(ctx_->logger(), "펌프 못 켬: %s", pump_->error().c_str());
        return NodeStatus::FAILURE;
      }
      if (s != CallState::Succeeded) {return NodeStatus::RUNNING;}
      on_ = true;
      since_ = ctx_->now();
    }
    if ((ctx_->now() - since_).seconds() * 1000.0 < need<int>(*this, "duration_ms")) {return NodeStatus::RUNNING;}
    pump_->fire_and_forget(false);
    return NodeStatus::SUCCESS;
  }
  void onHalted() override {if (pump_) {pump_->fire_and_forget(false);}}

private:
  std::unique_ptr<SetBoolCall> pump_;
  bool on_ = false;
  rclcpp::Time since_;
};

// 펌프 끄기 (응답을 기다리지 않음). 서비스가 없어도 SUCCESS — 이미 꺼진 것과 같다
class StopPump : public BT::SyncActionNode
{
public:
  StopPump(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}
  static PortsList providedPorts() {return {InputPort<std::string>("pump_service", "/pump/set", "")};}
  NodeStatus tick() override
  {
    if (!pump_) {pump_ = std::make_unique<SetBoolCall>(*ctx_, need<std::string>(*this, "pump_service"));}
    if (!pump_->fire_and_forget(false)) {RCLCPP_WARN(ctx_->logger(), "펌프 서비스 없음: 끄기 못 보냄");}
    return NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RosContext> ctx_;
  std::unique_ptr<SetBoolCall> pump_;
};

// 대피 안내 방송: speaker.service(SetBool, 잠정)로 켜고, 멈출 때까지 RUNNING. 서비스가 없거나 사라지면 FAILURE
class PlayEvacuationGuidance : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts() {return {};}
  NodeStatus onStart() override
  {
    if (!speaker_) {speaker_ = std::make_unique<SetBoolCall>(*ctx_, ctx_->param<std::string>("speaker.service"));}
    speaker_->send(true);
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override
  {
    const auto s = speaker_->poll();
    if (s == CallState::Failed) {
      RCLCPP_WARN(ctx_->logger(), "대피 안내 방송 실패: %s", speaker_->error().c_str());
      return NodeStatus::FAILURE;
    }
    if (s == CallState::Succeeded &&
      !ctx_->node()->get_service_names_and_types().count(ctx_->resolve(ctx_->param<std::string>("speaker.service"))))
    {
      return NodeStatus::FAILURE;   // 방송 중 스피커 노드가 죽음
    }
    return NodeStatus::RUNNING;
  }
  void onHalted() override {if (speaker_) {speaker_->fire_and_forget(false);}}

private:
  std::unique_ptr<SetBoolCall> speaker_;
};

// 레이더 사람 추적 (esp32_bridge /radar/targets: geometry_msgs/PoseArray, 표적 하나 = 자세 하나, 빈 칸은 빠짐). 멈출 때까지 RUNNING, 끊기면 FAILURE
class TrackPeopleRadar : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("radar_topic", "/radar/targets", "geometry_msgs/PoseArray (esp32_bridge)"), OutputPort<int>("people")};
  }
  NodeStatus onStart() override {return onRunning();}
  NodeStatus onRunning() override
  {
    rclcpp::Time stamp;
    const auto m = ctx_->latest<geometry_msgs::msg::PoseArray>(need<std::string>(*this, "radar_topic"),
        rclcpp::SensorDataQoS(), &stamp);
    if (!m || (ctx_->now() - stamp).seconds() > ctx_->param<double>("people.timeout_s")) {
      return NodeStatus::FAILURE;
    }
    setOutput("people", static_cast<int>(m->poses.size()));
    return NodeStatus::RUNNING;
  }
  void onHalted() override {}
};

// 카메라 사람 추적: 물체 지도에 올라간 사람 수. 멈출 때까지 RUNNING
class TrackPeopleCamera : public RosAction
{
public:
  using RosAction::RosAction;
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("detections_topic", "/perception/detections", "class person"),
      InputPort<std::string>("objects_topic", "/perception/objects", ""),
      InputPort<double>("min_score", 0.5, ""), OutputPort<int>("people")};
  }
  NodeStatus onStart() override {return onRunning();}
  NodeStatus onRunning() override
  {
    setOutput("people", static_cast<int>(ctx_->objects(need<std::string>(*this, "objects_topic"),
      ctx_->param<std::string>("classes.person"), need<double>(*this, "min_score")).size()));
    return NodeStatus::RUNNING;
  }
  void onHalted() override {}
};

}  // namespace

void register_hardware_nodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<RosContext> & ctx)
{
  f.registerNodeType<SprayWater>("SprayWater", ctx);
  f.registerNodeType<StopPump>("StopPump", ctx);
  f.registerNodeType<PlayEvacuationGuidance>("PlayEvacuationGuidance", ctx);
  f.registerNodeType<TrackPeopleRadar>("TrackPeopleRadar", ctx);
  f.registerNodeType<TrackPeopleCamera>("TrackPeopleCamera", ctx);
}

}  // namespace limo_fire_bt
