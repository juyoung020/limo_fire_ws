// 연기 속 수색 BT 노드 (SearchSmokeZone) 를 가짜 수색·연기 모드 노드로 돌린다 — 실물·시뮬 없이.
// 예약된 것을 본 뒤에 연기 모드를 켜고, 이번 수색의 끝 상태로 성공·실패를 정하고, 끝나거나 멈추면 둘 다 꺼야 한다
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/pose_array.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "limo_fire_bt/nodes.hpp"

using SetBool = std_srvs::srv::SetBool;
using Text = std_msgs::msg::String;
using namespace std::chrono_literals;

namespace
{

class SmokeSearch : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("mission");
    node_->declare_parameter<double>("server_timeout_s", 1.0);
    ctx_ = std::make_shared<limo_fire_bt::RosContext>(node_);
    limo_fire_bt::register_all_nodes(factory_, ctx_);

    fake_ = std::make_shared<rclcpp::Node>("fake_search");
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    state_ = fake_->create_publisher<Text>("/t_search/state", latched);
    status_ = fake_->create_publisher<Text>("/t_search/status", latched);
    people_ = fake_->create_publisher<geometry_msgs::msg::PoseArray>("/t_search/people", latched);
    search_ = fake_->create_service<SetBool>("/t_search/set", [this](SetBool::Request::SharedPtr q, SetBool::Response::SharedPtr r) {
      calls.push_back(q->data ? "search on" : "search off");
      r->success = !q->data || accept;
      r->message = accept ? "" : "리모컨이 수동임";
      if (q->data && accept) {say("armed");}
    });
    smoke_ = fake_->create_service<SetBool>("/t_smoke/set", [this](SetBool::Request::SharedPtr q, SetBool::Response::SharedPtr r) {
      calls.push_back(q->data ? "smoke on" : "smoke off");
      r->success = true;
      if (q->data) {say("spin");}
    });
    exec_.add_node(node_);
    exec_.add_node(fake_);
  }
  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(fake_);
  }

  void say(const std::string & state, const std::string & status = "")
  {
    Text m;
    m.data = status;
    status_->publish(m);
    m.data = state;
    state_->publish(m);
  }
  void spin(std::chrono::milliseconds d)
  {
    const auto end = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < end) {exec_.spin_some(); std::this_thread::sleep_for(10ms);}
  }

  BT::Tree tree(double limit_s)
  {
    bb_ = BT::Blackboard::create();
    bb_->set("limit", limit_s);
    return factory_.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="T">
      <SearchSmokeZone search_service="/t_search/set" state_topic="/t_search/state" status_topic="/t_search/status" people_topic="/t_search/people" people="{people}"
        smoke_service="/t_smoke/set" timeout_s="{limit}"/>
      </BehaviorTree></root>)", bb_);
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
    spin(200ms);
    return s;
  }

  rclcpp::Node::SharedPtr node_, fake_;
  std::shared_ptr<limo_fire_bt::RosContext> ctx_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr bb_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr people_;
  rclcpp::Publisher<Text>::SharedPtr state_, status_;
  rclcpp::Service<SetBool>::SharedPtr search_, smoke_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  bool accept = true;
  std::vector<std::string> calls;
};

using Calls = std::vector<std::string>;
const Calls kOnOff{"search on", "smoke on", "search off", "smoke off"};

TEST_F(SmokeSearch, ArmsThenSmokeThenWaitsForDone)
{
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 1.0), BT::NodeStatus::RUNNING);
  EXPECT_EQ(calls, (Calls{"search on", "smoke on"}));
  say("search");
  EXPECT_EQ(run(t, 0.5), BT::NodeStatus::RUNNING);
  geometry_msgs::msg::PoseArray found;
  found.poses.resize(2);
  people_->publish(found);
  say("done", "수색 끝");
  EXPECT_EQ(run(t, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb_->get<int>("people"), 2);
  EXPECT_EQ(calls, kOnOff);
}

// 지난 수색의 "done" 이 latched 로 남아 있어도 이번 수색을 기다린다
TEST_F(SmokeSearch, IgnoresDoneFromBefore)
{
  say("done", "지난 수색");
  spin(300ms);
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 1.0), BT::NodeStatus::RUNNING);
  say("failed", "Nav2 가 없음");
  EXPECT_EQ(run(t, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(calls, kOnOff);
}

TEST_F(SmokeSearch, RefusedNeverTurnsSmokeOn)
{
  accept = false;
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(calls, (Calls{"search on", "search off", "smoke off"}));
}

TEST_F(SmokeSearch, TimeoutFails)
{
  auto t = tree(1.0);
  EXPECT_EQ(run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(calls, kOnOff);
}

TEST_F(SmokeSearch, SearchNodeGoneFails)
{
  auto t = tree(30.0);
  EXPECT_EQ(run(t, 1.0), BT::NodeStatus::RUNNING);
  state_.reset();
  EXPECT_EQ(run(t, 5.0), BT::NodeStatus::FAILURE);
}

TEST_F(SmokeSearch, HaltTurnsBothOff)
{
  auto t = tree(30.0);
  run(t, 1.0);
  t.haltTree();
  spin(300ms);
  EXPECT_EQ(calls, kOnOff);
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
