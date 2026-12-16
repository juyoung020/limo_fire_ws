// LookAtHazard·StepTowardHazard 와 발사대 모드 고르기를 가짜 로봇(바퀴 명령·Nav2 목표 → TF, 시야 안일 때만 불 탐지)으로 돌린다 — 실물·시뮬 없이.
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <std_srvs/srv/trigger.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "limo_fire_bt/nodes.hpp"

using namespace std::chrono_literals;
using limo_fire_bt::MapPoint;

namespace
{

// 로봇은 지도 원점에 서 있고 불은 fire_bearing 방향. 33 Hz 로 TF·라이다·탐지를 낸다
class FakeRobot
{
public:
  FakeRobot()
  : node_(std::make_shared<rclcpp::Node>("fake_robot")), tf_(node_)
  {
    scan_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("/t_scan", rclcpp::SensorDataQoS());
    real_det_ = node_->create_publisher<vision_msgs::msg::Detection2DArray>("/perception/detections", rclcpp::SensorDataQoS());
    info_ = node_->create_publisher<sensor_msgs::msg::CameraInfo>("/camera/color/camera_info", rclcpp::SensorDataQoS());
    objects_ = node_->create_publisher<vision_msgs::msg::Detection3DArray>("/perception/objects", rclcpp::QoS(1).transient_local());
    real_scan_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    det_ = node_->create_publisher<vision_msgs::msg::Detection2DArray>("/t_det", rclcpp::SensorDataQoS());
    cmd_ = node_->create_subscription<geometry_msgs::msg::Twist>("/t_cmd", 10,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {rate = m->angular.z; peak = std::max(peak, std::abs(rate));});
    timer_ = node_->create_wall_timer(30ms, [this] {step();});
  }
  void step()
  {
    yaw += rate * 0.03;
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = node_->now();
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation.z = std::sin(yaw / 2);
    t.transform.rotation.w = std::cos(yaw / 2);
    tf_.sendTransform(t);
    t.header.frame_id = "base_link";   // 카메라 (광학 축: z 앞, x 오른쪽)
    t.child_frame_id = "cam";
    t.transform.translation.x = t.transform.translation.y = 0;
    t.transform.rotation.x = -0.5;
    t.transform.rotation.y = 0.5;
    t.transform.rotation.z = -0.5;
    t.transform.rotation.w = 0.5;
    tf_.sendTransform(t);
    sensor_msgs::msg::LaserScan s;
    s.header.stamp = t.header.stamp;
    s.header.frame_id = "base_link";
    s.angle_min = -M_PI;
    s.angle_increment = M_PI / 180;
    s.range_min = 0.05;
    s.range_max = 8.0;
    s.ranges.assign(360, 1.0f);
    for (int i = 150; i <= 210; ++i) {s.ranges[i] = static_cast<float>(front_range);}   // 앞 ±30°
    s.ranges[90] = 0.115f;   // 오른쪽 옆 몸에 붙은 선
    if (lidar) {scan_->publish(s); real_scan_->publish(s);}
    vision_msgs::msg::Detection2DArray d;
    if (has_fire && std::abs(std::remainder(fire_bearing - yaw, 2 * M_PI)) < 0.5) {
      auto & h = d.detections.emplace_back().results.emplace_back();
      h.hypothesis.class_id = "fire";
      h.hypothesis.score = 0.9;
    }
    det_->publish(d);
    // 실제 트리가 쓰는 이름으로도: 불은 앞 3 m, 1.9 m 안으로 가야 물체 지도에 오른다(= 거리를 잼)
    for (auto & one : d.detections) {one.bbox.center.position.x = 320; one.bbox.center.position.y = 240; one.bbox.size_x = 20; one.bbox.size_y = 20;}
    real_det_->publish(d);
    sensor_msgs::msg::CameraInfo info;
    info.header.frame_id = "cam";
    info.k = {500, 0, 320, 0, 500, 240, 0, 0, 1};
    info_->publish(info);
    vision_msgs::msg::Detection3DArray objects;
    objects.header.frame_id = "map";
    if (has_fire && measurable && 3.0 - x < 1.9) {
      auto & o = objects.detections.emplace_back();
      o.id = "fire-1";
      o.bbox.center.position.x = 3.0;
      o.bbox.size.x = 0.1;
      auto & h = o.results.emplace_back();
      h.hypothesis.class_id = "fire";
      h.hypothesis.score = 0.9;
      h.pose.pose.position.x = 3.0;
    }
    objects_->publish(objects);
  }
  using Nav = nav2_msgs::action::NavigateToPose;
  void start_nav()
  {
    nav_ = rclcpp_action::create_server<Nav>(node_, "/navigate_to_pose",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Nav::Goal>) {
          ++goals;
          return nav_ok ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
        },
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>>) {++cancels; return rclcpp_action::CancelResponse::ACCEPT;},
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>> h) {
          if (nav_hangs) {held_ = h; return;}
          x = h->get_goal()->pose.pose.position.x;
          y = h->get_goal()->pose.pose.position.y;
          h->succeed(std::make_shared<Nav::Result>());
        });
  }

  rclcpp::Node::SharedPtr node_;
  double x = 0, y = 0, yaw = 0, rate = 0, peak = 0, fire_bearing = 0, front_range = 1.0;
  bool has_fire = true, lidar = true, measurable = true, nav_ok = true, nav_hangs = false;
  int goals = 0, cancels = 0;

private:
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_, real_scan_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr real_det_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr objects_;
  rclcpp_action::Server<Nav>::SharedPtr nav_;
  std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>> held_;
};

class Look : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("mission");
    node_->declare_parameter<double>("server_timeout_s", 0.3);
    node_->declare_parameter<std::string>("classes.fire", "fire");
    node_->declare_parameter<std::string>("classes.smoke", "smoke");
    node_->declare_parameter<std::string>("record_dir", "/tmp/limo_fire_bt_test_incidents");
    node_->declare_parameter<double>("hit_window_s", 1.0);
    node_->declare_parameter<double>("approx_distance_m", 2.0);
    ctx_ = std::make_shared<limo_fire_bt::RosContext>(node_);
    limo_fire_bt::register_all_nodes(factory_, ctx_);
    exec_.add_node(node_);
    exec_.add_node(robot_.node_);
    ctx_->latest<sensor_msgs::msg::LaserScan>("/t_scan", rclcpp::SensorDataQoS());
    ctx_->latest<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    ctx_->latest<sensor_msgs::msg::CameraInfo>("/camera/color/camera_info", rclcpp::SensorDataQoS());
    ctx_->objects("/perception/objects", "fire", 0.0);
    ctx_->detection_hits("/perception/detections", "fire", 0.5, 1.0);
    ctx_->detection_hits("/t_det", "fire", 0.5, 1.0);   // 첫 호출이 구독을 만든다
    spin_for(0.8);
  }
  void TearDown() override
  {
    exec_.remove_node(node_);
    exec_.remove_node(robot_.node_);
  }
  void spin_for(double sec)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    while (std::chrono::steady_clock::now() < end) {exec_.spin_some(); std::this_thread::sleep_for(5ms);}
  }
  // expected: BT 가 아는 불 방향
  BT::Tree tree(double expected, double timeout_s = 30.0)
  {
    auto bb = BT::Blackboard::create();
    bb->set("fire", MapPoint{2 * std::cos(expected), 2 * std::sin(expected), 0});
    bb->set("limit", timeout_s);
    return factory_.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="T">
      <LookAtHazard location="{fire}" detections_topic="/t_det" cmd_vel_topic="/t_cmd" scan_topic="/t_scan" timeout_s="{limit}"/>
      </BehaviorTree></root>)", bb);
  }
  BT::NodeStatus run(BT::Tree & t, double limit_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(limit_s);
    auto s = BT::NodeStatus::RUNNING;
    while (s == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < end) {
      s = t.tickOnce();
      spin_for(0.1);   // 임무 노드와 같은 10 Hz
    }
    return s;
  }

  FakeRobot robot_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<limo_fire_bt::RosContext> ctx_;
  BT::BehaviorTreeFactory factory_;
  rclcpp::executors::SingleThreadedExecutor exec_;
};

TEST_F(Look, VisibleFireNeedsNoTurn)
{
  auto t = tree(0.0);
  EXPECT_EQ(run(t, 5), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(robot_.peak, 0.0);
}

TEST_F(Look, TurnsShortWayToFireAndStops)
{
  robot_.fire_bearing = -2.0;
  auto t = tree(-2.0);
  EXPECT_EQ(run(t, 15), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(robot_.yaw, -2.0, 0.2);
  EXPECT_DOUBLE_EQ(robot_.rate, 0.0);
  EXPECT_LE(robot_.peak, 0.5);
}

TEST_F(Look, SweepsWhenKnownDirectionIsWrong)
{
  robot_.fire_bearing = 2.8;
  auto t = tree(-0.8);
  EXPECT_EQ(run(t, 28), BT::NodeStatus::SUCCESS);
  EXPECT_LT(std::abs(std::remainder(robot_.yaw - 2.8, 2 * M_PI)), 0.5);
  EXPECT_DOUBLE_EQ(robot_.rate, 0.0);
}

TEST_F(Look, GivesUpWhenNoFireAnywhere)
{
  robot_.has_fire = false;
  auto t = tree(0.5);
  EXPECT_EQ(run(t, 32), BT::NodeStatus::FAILURE);
  EXPECT_DOUBLE_EQ(robot_.rate, 0.0);
}

TEST_F(Look, DoesNotTurnWithObstacleAtCorner)
{
  robot_.fire_bearing = 2.0;
  robot_.front_range = 0.21;
  auto t = tree(2.0);
  EXPECT_EQ(run(t, 6), BT::NodeStatus::FAILURE);
  EXPECT_DOUBLE_EQ(robot_.peak, 0.0);
}

TEST_F(Look, DoesNotTurnWithoutLidar)
{
  robot_.fire_bearing = 2.0;
  robot_.lidar = false;
  spin_for(0.6);
  auto t = tree(2.0);
  EXPECT_EQ(run(t, 6), BT::NodeStatus::FAILURE);
  EXPECT_DOUBLE_EQ(robot_.peak, 0.0);
}

TEST_F(Look, HaltAndTimeoutStopWheels)
{
  robot_.fire_bearing = 3.0;
  auto t = tree(3.0);
  EXPECT_EQ(run(t, 3.5), BT::NodeStatus::RUNNING);
  EXPECT_GT(std::abs(robot_.rate), 0.0);
  t.haltTree();
  spin_for(0.2);
  EXPECT_DOUBLE_EQ(robot_.rate, 0.0);
  robot_.yaw = 0;
  auto t2 = tree(3.0, 3.0);
  EXPECT_EQ(run(t2, 6), BT::NodeStatus::FAILURE);
  EXPECT_DOUBLE_EQ(robot_.rate, 0.0);
}

constexpr const char * kStep = R"(<root BTCPP_format="4"><BehaviorTree ID="S">
  <StepTowardHazard location="{fire}" scan_topic="/t_scan" timeout_s="2.0"/></BehaviorTree></root>)";

TEST_F(Look, StepMovesTowardFireButKeepsDistance)
{
  robot_.start_nav();
  robot_.front_range = 3.0;
  spin_for(0.2);
  auto bb = BT::Blackboard::create();
  bb->set("fire", MapPoint{2, 0, 0});
  auto t = factory_.createTreeFromText(kStep, bb);
  EXPECT_EQ(run(t, 4), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(robot_.x, 0.6, 1e-6);
  robot_.front_range = 1.3;   // 0.8 m 는 남긴다
  spin_for(0.2);
  auto t2 = factory_.createTreeFromText(kStep, bb);
  EXPECT_EQ(run(t2, 4), BT::NodeStatus::SUCCESS);
  EXPECT_NEAR(robot_.x, 1.1, 0.03);
  robot_.front_range = 1.0;
  spin_for(0.2);
  auto t3 = factory_.createTreeFromText(kStep, bb);
  EXPECT_EQ(run(t3, 4), BT::NodeStatus::FAILURE);
  EXPECT_EQ(robot_.goals, 2);
}

TEST_F(Look, StepFailsWhenRefusedHungOrBlind)
{
  robot_.start_nav();
  robot_.front_range = 3.0;
  robot_.nav_ok = false;
  spin_for(0.2);
  auto bb = BT::Blackboard::create();
  bb->set("fire", MapPoint{2, 0, 0});
  auto t = factory_.createTreeFromText(kStep, bb);
  EXPECT_EQ(run(t, 4), BT::NodeStatus::FAILURE);
  robot_.nav_ok = true;
  robot_.nav_hangs = true;
  auto t2 = factory_.createTreeFromText(kStep, bb);
  EXPECT_EQ(run(t2, 4), BT::NodeStatus::FAILURE);
  spin_for(0.2);
  EXPECT_EQ(robot_.cancels, 1);   // 시간이 넘으면 목표를 거둔다
  robot_.lidar = false;
  spin_for(0.7);
  auto t3 = factory_.createTreeFromText(kStep, bb);
  EXPECT_EQ(run(t3, 4), BT::NodeStatus::FAILURE);
  EXPECT_EQ(robot_.goals, 2);
}

// 실제 트리의 모드 고르기를 조준 노드가 있는 것처럼 돌린다
class Select : public Look
{
protected:
  void SetUp() override
  {
    Look::SetUp();
    auto aim = std::make_shared<rclcpp::Node>("aim_stub");
    aim_ = aim;
    start_ = aim->create_service<std_srvs::srv::Trigger>("/launcher/approach_aim/start",
        [](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr) {});
    robot_.start_nav();
    robot_.front_range = 6.0;
    factory_.registerBehaviorTreeFromFile(TREE_XML);
    bb_ = BT::Blackboard::create();
    bb_->set("depth_aligned", true);
    bb_->set("fire_location", MapPoint{2, 0, 0});
    for (const char * k : {"launcher_failed", "smoke_failed", "frontier_failed", "location_measured"}) {bb_->set(k, false);}
    for (const char * k : {"launcher_skip", "active_mode", "fail_reason"}) {bb_->set(k, std::string("x"));}
    bb_->set("closer_steps", 0.0);
    bb_->set("fire_size", 0.0);
    spin_for(0.5);
  }
  rclcpp::Node::SharedPtr aim_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_;
  BT::Blackboard::Ptr bb_;
};

TEST_F(Select, StepsCloserUntilMeasuredThenPicksLauncher)
{
  auto t = factory_.createTree("SelectAdvancedMode", bb_);
  EXPECT_EQ(run(t, 40), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb_->get<std::string>("active_mode"), "LAUNCHER");
  EXPECT_EQ(robot_.goals, 2);   // 0.6 m 두 번 → 1.8 m
  EXPECT_NEAR(bb_->get<MapPoint>("fire_location").x, 3.0, 1e-6);
}

TEST_F(Select, GivesUpAfterFourSteps)
{
  robot_.measurable = false;
  auto t = factory_.createTree("SelectAdvancedMode", bb_);
  EXPECT_EQ(run(t, 70), BT::NodeStatus::FAILURE);
  EXPECT_EQ(robot_.goals, 4);
  EXPECT_EQ(bb_->get<std::string>("launcher_skip"), "LAUNCHER_LOCATION_NOT_MEASURED");
}

TEST_F(Select, StopsAtOnceWhenCannotMoveOrFireGone)
{
  robot_.front_range = 0.9;
  spin_for(0.2);
  auto t = factory_.createTree("SelectAdvancedMode", bb_);
  EXPECT_EQ(run(t, 8), BT::NodeStatus::FAILURE);
  robot_.front_range = 6.0;
  robot_.has_fire = false;
  spin_for(1.2);
  auto t2 = factory_.createTree("SelectAdvancedMode", bb_);
  EXPECT_EQ(run(t2, 8), BT::NodeStatus::FAILURE);
  EXPECT_EQ(bb_->get<std::string>("launcher_skip"), "LAUNCHER_FIRE_NOT_SEEN");
  EXPECT_EQ(robot_.goals, 0);
}

// 실제 트리의 베이직 복귀: 못 재서 발사대를 못 골랐으면 20 s 뒤 다시, 이어서 세 번까지. 다른 까닭이면 300 s
TEST_F(Look, QuickRecheckIsCapped)
{
  factory_.registerBehaviorTreeFromFile(TREE_XML);
  auto bb = BT::Blackboard::create();
  bb->set("fire_location", MapPoint{1, 0, 0});
  bb->set("incident_id", 1);
  for (const char * k : {"failed_mode", "fail_reason", "fail_history"}) {bb->set(k, std::string("x"));}
  bb->set("quick_rechecks", 0.0);
  const auto first = factory_.createTree("BasicFallback", bb);   // 포트가 monitor_ms 의 형(unsigned)을 정한다 — 실제 트리도 만들 때 정해지고 스크립트가 값을 넣는다
  auto once = [&](const std::string & skip) {
      bb->set("hazard_recheck_s", 300.0);
      bb->set("launcher_skip", skip);
      auto t = factory_.createTree("BasicFallback", bb);
      for (int i = 0; i < 12; ++i) {
        if (t.tickOnce() != BT::NodeStatus::RUNNING) {break;}
        spin_for(0.05);
      }
      t.haltTree();
      return std::pair{bb->get<double>("hazard_recheck_s"), bb->get<unsigned>("monitor_ms")};
    };
  const std::string miss = "LAUNCHER_LOCATION_NOT_MEASURED";
  for (int i = 0; i < 3; ++i) {EXPECT_EQ(once(miss), std::pair(20.0, 20000u));}
  EXPECT_EQ(once(miss), std::pair(300.0, 60000u));
  EXPECT_EQ(once("LAUNCHER_FIRE_NOT_SEEN"), std::pair(20.0, 20000u));
  EXPECT_EQ(once("LAUNCHER_AIM_NODE_MISSING"), std::pair(300.0, 60000u));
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
