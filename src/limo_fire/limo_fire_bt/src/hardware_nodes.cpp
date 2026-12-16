// 부품 노드: 펌프, 대피 안내 방송.
// 펌프·스피커는 부품 대기라 토픽·서비스 이름과 타입이 "잠정"이다 (트리 XML 머리말, docs/bt_sim_plan.md).
// 없으면 고급 모드 진입 조건에서 걸러지고, 실행 중 사라지면 FAILURE → 베이직 복귀
#include <chrono>
#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>

#include "limo_fire_bt/nodes.hpp"
#include "limo_fire_bt/ros_helpers.hpp"

namespace limo_fire_bt
{

namespace
{
using BT::InputPort;
using BT::NodeStatus;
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

// 대피 안내 방송을 켜고 hold_s 뒤 끈다 (std_srvs/SetBool — esp32_bridge 스피커). 기다리지 않고 바로 SUCCESS 라 불 대응은 그대로 이어진다.
// 스피커가 없어도 경고만 한다. 방송 중 또 부르면 끄는 때만 미룬다
class AnnounceEvacuation : public BT::SyncActionNode
{
public:
  AnnounceEvacuation(const std::string & name, const BT::NodeConfig & cfg, std::shared_ptr<RosContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx))
  {
    // 서비스 찾기에 시간이 걸려 트리를 만들 때 미리 클라이언트를 둔다
    speaker_ = std::make_unique<SetBoolCall>(*ctx_, need<std::string>(*this, "service"));
  }
  ~AnnounceEvacuation() override {if (off_ && !off_->is_canceled() && rclcpp::ok()) {speaker_->fire_and_forget(false);}}
  static PortsList providedPorts()
  {
    return {InputPort<std::string>("service", "/speaker/evacuation", "std_srvs/SetBool"),
      InputPort<double>("hold_s", 17.5, "방송하는 시간 = 안내 두 번")};
  }
  NodeStatus tick() override
  {
    if (!speaker_->fire_and_forget(true)) {
      RCLCPP_WARN(ctx_->logger(), "스피커 서비스가 없음 — 방송 없이 불 대응을 이어 감");
      return NodeStatus::SUCCESS;
    }
    RCLCPP_INFO(ctx_->logger(), "불 발견 — 대피 안내 방송");
    off_ = ctx_->node()->create_wall_timer(std::chrono::duration<double>(need<double>(*this, "hold_s")), [this] {
        off_->cancel();
        speaker_->fire_and_forget(false);
      });
    return NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RosContext> ctx_;
  std::unique_ptr<SetBoolCall> speaker_;
  rclcpp::TimerBase::SharedPtr off_;
};

}  // namespace

void register_hardware_nodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<RosContext> & ctx)
{
  f.registerNodeType<SprayWater>("SprayWater", ctx);
  f.registerNodeType<StopPump>("StopPump", ctx);
  f.registerNodeType<AnnounceEvacuation>("AnnounceEvacuation", ctx);
}

}  // namespace limo_fire_bt
