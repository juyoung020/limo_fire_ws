// 불을 처음 봤을 때의 대피 안내 방송을 가짜 스피커로 돌린다 — 실제 트리(BasicEmergencyReport)와 노드 하나씩.
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "limo_fire_bt/nodes.hpp"

using SetBool = std_srvs::srv::SetBool;
using limo_fire_bt::MapPoint;

class Announce : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("mission");
    node_->declare_parameter<double>("server_timeout_s", 1.0);
    node_->declare_parameter<std::string>("record_dir", "/tmp/limo_fire_test_incidents");
    ctx_ = std::make_shared<limo_fire_bt::RosContext>(node_);
    limo_fire_bt::register_all_nodes(factory_, ctx_);
    fake_ = std::make_shared<rclcpp::Node>("fake_speaker");
    exec_.add_node(node_);
    exec_.add_node(fake_);
    bb_ = BT::Blackboard::create();
    bb_->set("fire_location", MapPoint{1, 0, 0});
    bb_->set("incident_id", ctx_->create_incident(MapPoint{1, 0, 0}));
    bb_->set("reported_119", false);
    bb_->set("fire_announced", false);
    bb_->set("fire_mapped", true);
    factory_.registerBehaviorTreeFromFile(TREE_XML);
  }
  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(fake_);
  }
  void speaker_on_line()
  {
    srv_ = fake_->create_service<SetBool>("/speaker/evacuation", [this](SetBool::Request::SharedPtr q, SetBool::Response::SharedPtr r) {
      calls_.push_back(q->data);
      r->success = true;
    });
  }
  void spin_for(double s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
    while (std::chrono::steady_clock::now() < end) {
      exec_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
  BT::NodeStatus run(BT::Tree & t, double limit = 8.0)
  {
    spin_for(0.5);   // 서비스를 찾을 시간
    auto s = BT::NodeStatus::RUNNING;
    for (double u = 0; u < limit && (s = t.tickOnce()) == BT::NodeStatus::RUNNING; u += 0.05) {spin_for(0.05);}
    spin_for(0.2);
    return s;
  }
  std::shared_ptr<rclcpp::Node> node_, fake_;
  std::shared_ptr<limo_fire_bt::RosContext> ctx_;
  rclcpp::Service<SetBool>::SharedPtr srv_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr bb_;
  std::vector<bool> calls_;
};

// 불을 본 사건은 한 번만 방송하고 신고로 이어진다
TEST_F(Announce, OncePerFireIncident)
{
  speaker_on_line();
  bb_->set("fire_seen", true);
  auto t = factory_.createTree("BasicEmergencyReport", bb_);
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(calls_, (std::vector<bool>{true}));
  EXPECT_TRUE(bb_->get<bool>("reported_119"));
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);   // 같은 불을 또 봄
  EXPECT_EQ(calls_.size(), 1u);
}

// 연기만 본 사건은 조용하고, 나중에 불이 보이면 그때 방송한다
TEST_F(Announce, SmokeOnlyIsSilentUntilFire)
{
  speaker_on_line();
  bb_->set("fire_seen", false);
  auto t = factory_.createTree("BasicEmergencyReport", bb_);
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(calls_.empty());
  bb_->set("fire_seen", true);
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(calls_, (std::vector<bool>{true}));
}

// 물체 지도에 아직 없는 불(한두 장 오탐일 수 있음)은 조용하고, 지도에 올라오면 그때 방송한다
TEST_F(Announce, UnmappedFireIsSilentUntilMapped)
{
  speaker_on_line();
  bb_->set("fire_seen", true);
  bb_->set("fire_mapped", false);
  auto t = factory_.createTree("BasicEmergencyReport", bb_);
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(calls_.empty());
  EXPECT_TRUE(bb_->get<bool>("reported_119"));   // 신고·기록은 그대로
  bb_->set("fire_mapped", true);
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(calls_, (std::vector<bool>{true}));
}

// 스피커가 없어도 신고는 그대로 된다
TEST_F(Announce, NoSpeakerStillReports)
{
  bb_->set("fire_seen", true);
  auto t = factory_.createTree("BasicEmergencyReport", bb_);
  EXPECT_EQ(run(t), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb_->get<bool>("reported_119"));
}

// 바로 끝나고(불 대응을 막지 않음), hold_s 뒤 스스로 끈다
TEST_F(Announce, TurnsOffAfterHold)
{
  speaker_on_line();
  auto t = factory_.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="T"><AnnounceEvacuation hold_s="0.8"/></BehaviorTree></root>)");
  spin_for(0.5);
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::SUCCESS);
  spin_for(0.4);
  EXPECT_EQ(calls_, (std::vector<bool>{true}));
  spin_for(1.0);
  EXPECT_EQ(calls_, (std::vector<bool>{true, false}));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
