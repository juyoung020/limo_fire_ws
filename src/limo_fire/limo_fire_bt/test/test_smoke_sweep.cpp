// 연기 구역 훑기 BT 노드 (SweepSmokeZone) 를 가짜 연기 모드·Nav2 로 돌린다 — 실물·시뮬 없이.
// 제자리 한 바퀴 위치 찾기(smoke_mode/status localizing)가 끝나기 전엔 Nav2 목표를 보내지 않아야 한다
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>
#include <limo_fire_msgs/msg/smoke_status.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "limo_fire_bt/nodes.hpp"

using Nav = nav2_msgs::action::NavigateToPose;
using SetBool = std_srvs::srv::SetBool;
using SmokeStatus = limo_fire_msgs::msg::SmokeStatus;
using namespace std::chrono_literals;

namespace
{

class SmokeSweep : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("mission");
    node_->declare_parameter<double>("server_timeout_s", 2.0);
    ctx_ = std::make_shared<limo_fire_bt::RosContext>(node_);
    limo_fire_bt::register_all_nodes(factory_, ctx_);

    fake_ = std::make_shared<rclcpp::Node>("fake_smoke");
    status_ = fake_->create_publisher<SmokeStatus>("/t_smoke/status", rclcpp::QoS(1).transient_local().reliable());
    // 진짜 노드처럼 켜자마자(돌기를 시작하며) 성공을 답한다
    set_ = fake_->create_service<SetBool>("/t_smoke/set", [this](SetBool::Request::SharedPtr q, SetBool::Response::SharedPtr r) {
      r->success = true;
      if (q->data) {++ons; publish(true, spins);} else {++offs;}
    });
    nav_ = rclcpp_action::create_server<Nav>(fake_, "/t_nav",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Nav::Goal>) {
        ++goals;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [](std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>> h) {h->succeed(std::make_shared<Nav::Result>());});
    exec_.add_node(node_);
    exec_.add_node(fake_);
  }
  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(fake_);
  }

  void publish(bool active, bool localizing)
  {
    SmokeStatus s;
    s.header.stamp = fake_->now();
    s.active = active;
    s.localizing = localizing;
    status_->publish(s);
  }

  BT::Tree tree(double limit_s)
  {
    auto bb = BT::Blackboard::create();
    bb->set("zone", zone_);
    bb->set("limit", limit_s);
    return factory_.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="T">
      <SweepSmokeZone zone="{zone}" ultrasonic_topic="/t_smoke/sonar" points="2" radius_m="1.0" min_range_m="0.25"
        smoke_service="/t_smoke/set" smoke_status_topic="/t_smoke/status" localize_timeout_s="{limit}" action_name="/t_nav"/>
      </BehaviorTree></root>)", bb);
  }

  BT::NodeStatus run(BT::Tree & t, double limit_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(limit_s);
    auto s = BT::NodeStatus::RUNNING;
    while (s == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < end) {
      exec_.spin_some();
      s = t.tickOnce();
      std::this_thread::sleep_for(20ms);
    }
    return s;
  }

  limo_fire_bt::MapPoint zone_;
  rclcpp::Node::SharedPtr node_, fake_;
  std::shared_ptr<limo_fire_bt::RosContext> ctx_;
  BT::BehaviorTreeFactory factory_;
  rclcpp::Publisher<SmokeStatus>::SharedPtr status_;
  rclcpp::Service<SetBool>::SharedPtr set_;
  rclcpp_action::Server<Nav>::SharedPtr nav_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  bool spins = true;
  int ons = 0, offs = 0, goals = 0;
};

TEST_F(SmokeSweep, WaitsForSpinThenDrives)
{
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 1.5), BT::NodeStatus::RUNNING);
  EXPECT_EQ(ons, 1);
  EXPECT_EQ(goals, 0);   // 도는 동안 Nav2 목표 없음
  publish(true, false);
  EXPECT_EQ(run(t, 5.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(goals, 2);
}

// 지난번 연기 모드의 "다 찾음" 이 latched 로 남아 있어도 이번 한 바퀴를 기다린다
TEST_F(SmokeSweep, IgnoresStatusFromBeforeRequest)
{
  publish(true, false);
  const auto end = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < end) {exec_.spin_some(); std::this_thread::sleep_for(10ms);}
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 1.5), BT::NodeStatus::RUNNING);
  EXPECT_EQ(goals, 0);
}

TEST_F(SmokeSweep, DrivesAtOnceWithoutSpin)
{
  spins = false;
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 5.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(goals, 2);
}

TEST_F(SmokeSweep, TimeoutDrivesAnyway)
{
  auto t = tree(1.0);
  EXPECT_EQ(run(t, 0.6), BT::NodeStatus::RUNNING);
  EXPECT_EQ(goals, 0);
  EXPECT_EQ(run(t, 5.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(goals, 2);
}

TEST_F(SmokeSweep, HaltWhileSpinningTurnsSmokeOff)
{
  auto t = tree(30.0);
  run(t, 0.8);
  t.haltTree();
  const auto end = std::chrono::steady_clock::now() + 300ms;
  while (std::chrono::steady_clock::now() < end) {exec_.spin_some(); std::this_thread::sleep_for(10ms);}
  EXPECT_EQ(offs, 1);
  EXPECT_EQ(goals, 0);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
