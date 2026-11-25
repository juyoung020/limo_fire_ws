// 발사대 BT 노드 (launcher_nodes.cpp) 를 가짜 조준 노드로 돌린다 — 실물·시뮬 없이.
// 가짜 조준 노드: ~/start 를 받으면 정해 둔 상태를 0.05 s 마다 하나씩 ~/state(latched)로 낸다
#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "limo_fire_bt/nodes.hpp"

using Trigger = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

namespace
{

class FakeAim
{
public:
  explicit FakeAim(const std::string & ns)
  : node_(std::make_shared<rclcpp::Node>("approach_aim", ns))
  {
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    state_ = node_->create_publisher<std_msgs::msg::String>("~/state", latched);
    status_ = node_->create_publisher<std_msgs::msg::String>("~/status", latched);
    start_ = node_->create_service<Trigger>("~/start", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
      ++starts;
      r->success = accept;
      r->message = accept ? "시작" : "리모컨 SWB 를 위(오토)로";
      if (accept) {
        pending_.assign(script.begin(), script.end());
        publish("planning");
      }
    });
    cancel_ = node_->create_service<Trigger>("~/cancel", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
      ++cancels;
      pending_.assign({"cancelling", "cancelled"});
      r->success = true;
    });
    timer_ = node_->create_wall_timer(50ms, [this] {
      if (pending_.empty()) {return;}
      publish(pending_.front());
      pending_.pop_front();
    });
  }
  void publish(const std::string & s)
  {
    std_msgs::msg::String m;
    m.data = s;
    state_->publish(m);
    m.data = s + ": 까닭";
    status_->publish(m);
  }

  rclcpp::Node::SharedPtr node_;
  std::vector<std::string> script = {"approaching", "wait_stop", "yaw_aligning", "wait_shot", "shot_done"};
  bool accept = true;
  int starts = 0, cancels = 0;

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_, status_;
  rclcpp::Service<Trigger>::SharedPtr start_, cancel_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::deque<std::string> pending_;
};

class LauncherNodes : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("mission");
    node_->declare_parameter<double>("server_timeout_s", 2.0);
    ctx_ = std::make_shared<limo_fire_bt::RosContext>(node_);
    limo_fire_bt::register_all_nodes(factory_, ctx_);
    aim_ = std::make_unique<FakeAim>("/t_launcher");
    exec_.add_node(node_);
    exec_.add_node(aim_->node_);
    aim_->publish("idle");
  }
  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(aim_->node_);
  }

  BT::Tree tree(const std::string & body)
  {
    const std::string xml = R"(<root BTCPP_format="4"><BehaviorTree ID="T">)" + body + "</BehaviorTree></root>";
    auto bb = BT::Blackboard::create();
    bb->set("loaded", true);
    return factory_.createTreeFromText(xml, bb);
  }

  BT::NodeStatus run(BT::Tree & t, double limit_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(limit_s);
    auto s = BT::NodeStatus::RUNNING;
    while (std::chrono::steady_clock::now() < end) {
      exec_.spin_some();
      s = t.tickOnce();
      if (s != BT::NodeStatus::RUNNING) {return s;}
      std::this_thread::sleep_for(20ms);
    }
    return s;
  }

  void spin_for(double sec)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    while (std::chrono::steady_clock::now() < end) {exec_.spin_some(); std::this_thread::sleep_for(10ms);}
  }

  static constexpr const char * kAim =
    R"(<ApproachAimAndShoot aim_node="/t_launcher/approach_aim" timeout_s="{limit}" ball_loaded="{loaded}" result="{result}" reason="{reason}"/>)";

  BT::Tree aim_tree(double limit_s = 10.0)
  {
    auto t = tree(kAim);
    t.rootBlackboard()->set("limit", limit_s);
    return t;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<limo_fire_bt::RosContext> ctx_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<FakeAim> aim_;
  rclcpp::executors::SingleThreadedExecutor exec_;
};

TEST_F(LauncherNodes, ShotDoneSucceedsAndMarksBallUsed)
{
  auto t = aim_tree();
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("result"), "shot_done");
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("reason"), "shot_done: 까닭");
  EXPECT_FALSE(t.rootBlackboard()->get<bool>("loaded"));
  EXPECT_EQ(aim_->starts, 1);
}

TEST_F(LauncherNodes, AimReadyWithoutAutoFireFailsAndKeepsBall)
{
  aim_->script = {"approaching", "yaw_aligning", "aim_ready"};
  auto t = aim_tree();
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("result"), "aim_ready");
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("loaded"));
}

TEST_F(LauncherNodes, UnconfirmedShotCountsAsFired)
{
  aim_->script = {"wait_shot", "shot_unconfirmed"};
  auto t = aim_tree();
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(t.rootBlackboard()->get<bool>("loaded"));
}

TEST_F(LauncherNodes, RefusedStartFails)
{
  aim_->accept = false;
  auto t = aim_tree();
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("result"), "refused");
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("reason"), "리모컨 SWB 를 위(오토)로");
}

// 지난 바퀴가 shot_done 으로 끝나 latched 로 남아 있어도, 이번 바퀴가 실패하면 실패
TEST_F(LauncherNodes, StaleLatchedShotDoneIsIgnored)
{
  aim_->publish("shot_done");
  spin_for(0.3);
  aim_->script = {"cancelling", "failed"};
  auto t = aim_tree();
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("result"), "failed");
}

TEST_F(LauncherNodes, TimeoutCancelsAim)
{
  aim_->script = {"approaching"};
  auto t = aim_tree(1.0);
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("result"), "timeout");
  spin_for(0.3);
  EXPECT_EQ(aim_->cancels, 1);
}

TEST_F(LauncherNodes, HaltCancelsAim)
{
  aim_->script = {"approaching"};
  auto t = aim_tree();
  run(t, 0.5);
  t.haltTree();
  spin_for(0.3);
  EXPECT_EQ(aim_->cancels, 1);
}

TEST_F(LauncherNodes, MissingAimNodeFails)
{
  auto t = tree(R"(<ApproachAimAndShoot aim_node="/nobody/approach_aim" timeout_s="5" ball_loaded="{loaded}"/>)");
  EXPECT_EQ(run(t, 8.0), BT::NodeStatus::FAILURE);
}

TEST_F(LauncherNodes, WaitForReloadNeedsNewSignal)
{
  auto pub = aim_->node_->create_publisher<std_msgs::msg::Empty>("/t_launcher/reloaded", 10);
  pub->publish(std_msgs::msg::Empty());   // 시작 전 신호는 치지 않음
  spin_for(0.2);
  auto t = tree(R"(<WaitForReload topic="/t_launcher/reloaded" timeout_s="5"/>)");
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  spin_for(0.5);
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  pub->publish(std_msgs::msg::Empty());
  EXPECT_EQ(run(t, 3.0), BT::NodeStatus::SUCCESS);
}

TEST_F(LauncherNodes, WaitForReloadTimesOut)
{
  auto t = tree(R"(<WaitForReload topic="/t_launcher/reloaded" timeout_s="0.5"/>)");
  EXPECT_EQ(run(t, 3.0), BT::NodeStatus::FAILURE);
}

// 발사대 모드 진입의 불 폭: 마스크 넓이가 없으면 상자 너비 (전에는 0 → 작은 불 아님 → 발사대 모드를 못 고름)
TEST_F(LauncherNodes, ObjectSizeFallsBackToBoxWidth)
{
  auto pub = aim_->node_->create_publisher<vision_msgs::msg::Detection3DArray>(
    "/t_objects", rclcpp::QoS(1).reliable().transient_local());
  vision_msgs::msg::Detection3DArray m;
  auto add = [&](const std::string & id, double area_root, double width) {
      auto & d = m.detections.emplace_back();
      d.id = id;
      auto & h = d.results.emplace_back();
      h.hypothesis.class_id = "fire";
      h.hypothesis.score = 0.9;
      d.bbox.size.y = area_root;
      d.bbox.size.x = width;
    };
  add("fire-1", 0.0, 0.15);   // 마스크 없음
  add("fire-2", 0.2, 0.5);    // 마스크 넓이가 있으면 그것
  add("fire-3", 0.0, 0.0);    // 둘 다 모름
  pub->publish(m);
  ctx_->objects("/t_objects", "fire", 0.0);   // 첫 호출이 구독을 만든다
  std::vector<limo_fire_bt::MapObject> got;
  for (int i = 0; i < 100 && got.size() < 3; ++i) {
    spin_for(0.02);
    got = ctx_->objects("/t_objects", "fire", 0.0);
  }
  ASSERT_EQ(got.size(), 3u);
  EXPECT_DOUBLE_EQ(got[0].size, 0.15);
  EXPECT_DOUBLE_EQ(got[1].size, 0.2);
  EXPECT_DOUBLE_EQ(got[2].size, 0.0);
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
