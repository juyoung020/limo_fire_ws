// "○○ 로 가" (저장 지도 주행 — navigation.launch.xml: map_server + AMCL + Nav2): 물체 지도(/perception/objects)에서 물체를 찾아 그 옆 설 자리로 Nav2 NavigateToPose.
//
//   ros2 topic pub --once /explore/goal std_msgs/msg/String "{data: '소화기'}"     # 탐사 중(app.launch.xml)과 같은 토픽 — 둘을 같이 띄우지 않는다
//
// 찾기: 먼저 규칙(limo_fire_explore/object_pick.h — 탐사 노드와 같은 코드: 물체 이름 · 클래스 낱말 goal_class_words → 가장 가까운 그 물체),
//   못 알아보면 판단 모델에 탐지기 클래스를 한 번 물음(class_ask.h). 설정은 탐사 노드와 같은 것(explorer.yaml 의 /explore/**).
//   지도에 없으면 물체 지도가 바뀔 때마다 다시 찾아 나타나는 즉시 그리로 간다.
// 설 자리: object_pick.h stand_spot (탐사 노드와 같은 코드) — 방향은 물체를 봄.
// 탐사 노드(app.launch.xml)를 같이 띄우면 그쪽이 /explore/goal 을 받으므로 이 노드는 안 띄운다 (navigation.launch.xml object_goto:=false)
// 빈 글을 주면 지시를 지움. 상태: /explore/goal_status (std_msgs/String, 한글 한 줄)
// (탐사 중 "○○ 로 가" 는 explorer 가 직접 받는다 — 2026-11-18 에 이 노드의 탐사 모드를 explorer 로 옮김)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "limo_fire_explore/class_ask.h"
#include "limo_fire_explore/decider_client.h"
#include "limo_fire_explore/object_pick.h"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace {

using Nav = nav2_msgs::action::NavigateToPose;

class ObjectGoto : public rclcpp::Node {
 public:
  ObjectGoto() : Node("object_goto") {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_link");
    stand_.stand_dist = declare_parameter<double>("stand_dist", stand_.stand_dist);
    stand_.stand_band = declare_parameter<double>("stand_band", stand_.stand_band);
    stand_.robot_radius = declare_parameter<double>("robot_radius", stand_.robot_radius);
    stand_.occupied = static_cast<int>(declare_parameter<int>("occupied_threshold", stand_.occupied));
    words_ = limo_fire_explore::parse_class_words(declare_parameter<std::vector<std::string>>("goal_class_words", std::vector<std::string>{}));
    {   // 지시 → 클래스 (판단 모델에 묻기 — explorer 와 같은 class_ask.h · 같은 설정 /explore/**)
      const std::string url = declare_parameter<std::string>("decider_url", "http://127.0.0.1:8171");
      const double timeout = declare_parameter<double>("decider_timeout", 8.0);
      const auto files = declare_parameter<std::vector<std::string>>("class_files", std::vector<std::string>{"yolo_coco.yaml"});
      try {
        ask_ = limo_fire_explore::ClassAsk(limo_fire_explore::load_class_files(files,
          ament_index_cpp::get_package_share_directory("limo_fire_perception") + "/config"));
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "class_files 를 못 읽음 (%s) — 지시 클래스를 못 풂", e.what());
      }
      cli_ = std::make_unique<limo_fire_explore::DeciderClient>(url, static_cast<int>(std::lround(timeout * 1000.0)));
      ask_timeout_ = static_cast<int>(std::lround(timeout / kAskPeriod)) + 1;
      ask_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {poll_class();});
    }
    status_pub_ = create_publisher<std_msgs::msg::String>("/explore/goal_status", rclcpp::QoS(1).transient_local());
    objects_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      "/perception/objects", rclcpp::QoS(1).transient_local(),
      [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr m) {
        const size_t before = objects_ ? objects_->detections.size() : 0;
        objects_ = m;
        if (searching_ && m->detections.size() != before) {try_name();}   // 새 물체가 올라오면 바로 다시 찾음
      });
    goal_sub_ = create_subscription<std_msgs::msg::String>("/explore/goal", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_goal(m->data);});
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {map_ = m;});
    nav_ = rclcpp_action::create_client<Nav>(this, declare_parameter<std::string>("nav_action", "/navigate_to_pose"));
    say("대기 — /explore/goal 에 지시를 주세요 (예: 소화기)");
  }

 private:
  void say(const std::string & s) {
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
  }

  std::optional<std::pair<double, double>> robot_xy() {
    try {
      const auto tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
      return std::make_pair(tf.transform.translation.x, tf.transform.translation.y);
    } catch (const tf2::TransformException &) {return std::nullopt;}
  }

  void on_goal(const std::string & text) {
    goal_text_ = text;
    cls_.clear();
    searching_ = false;
    // 규칙으로 먼저 (물체 이름 · 클래스 낱말) — 판단 모델 없이 바로 감. 못 알아보면 판단 모델에 클래스를 물음
    if (text.empty() || try_rule()) {
      ask_.ask(*cli_, "", ticks_);   // 하던 물음은 버림
      if (text.empty()) {say("지시 지움");}
      return;
    }
    ask_.ask(*cli_, text, ticks_);
    say("'" + goal_text_ + "' — 판단 모델에 클래스를 묻는 중");
  }

  std::vector<limo_fire_explore::PickObj> pick_objs() const {
    std::vector<limo_fire_explore::PickObj> v;
    if (!objects_) {return v;}
    for (const auto & d : objects_->detections) {
      limo_fire_explore::PickObj o;
      o.id = d.id;
      if (!d.results.empty()) {o.cls = d.results[0].hypothesis.class_id;}
      o.x = d.bbox.center.position.x;
      o.y = d.bbox.center.position.y;
      v.push_back(o);
    }
    return v;
  }

  // 규칙으로 물체를 찾아 가면 true. 클래스는 알았는데 지도에 없으면 그 클래스로 기다림
  bool try_rule() {
    const auto objs = pick_objs();
    const auto pk = limo_fire_explore::pick_object(goal_text_, objs, ask_.classes(), words_, robot_xy());
    if (pk.index >= 0) {
      for (const auto & d : objects_->detections) {
        if (d.id == objs[static_cast<size_t>(pk.index)].id) {go_to(d, pk.how); return true;}
      }
    }
    if (pk.how.rfind("클래스 ", 0) == 0) {   // 클래스는 알아봄 — 지도에 나타나면 바로 감
      cls_ = pk.how.substr(std::string("클래스 ").size());
      searching_ = true;
      say("'" + goal_text_ + "' → 클래스 " + cls_ + " — 지도에 없음. 물체 지도에 나타나면 바로 감");
      return true;
    }
    return false;
  }

  // 클래스 답 (kAskPeriod 마다): 오면 그 클래스로 찾음
  void poll_class() {
    ++ticks_;
    if (!ask_.poll(*cli_, ticks_, ask_timeout_) || goal_text_.empty() || ask_.instruction() != goal_text_) {return;}
    cls_ = ask_.cls();
    if (cls_.empty()) {
      say("'" + goal_text_ + "' — 클래스 없음 (" + (ask_.err().empty() ? std::string("none") : ask_.err()) + ") — 물체 지도에서 찾지 않음");
      return;
    }
    if (!try_name()) {
      searching_ = true;
      say("'" + goal_text_ + "' → 클래스 " + cls_ + " — 지도에 없음. 물체 지도에 나타나면 바로 감");
    }
  }

  // 판단 모델이 고른 클래스의 물체로 찾아 가면 true
  bool try_name() {
    const std::string & cls = cls_;
    if (!cls.empty() && objects_) {
      const auto r = robot_xy();
      const vision_msgs::msg::Detection3D * best = nullptr;
      double bd = std::numeric_limits<double>::max();
      for (const auto & d : objects_->detections) {
        if (d.results.empty() || d.results[0].hypothesis.class_id != cls) {continue;}
        const double dd = r ? std::hypot(d.bbox.center.position.x - r->first, d.bbox.center.position.y - r->second) : 0.0;
        if (dd < bd) {bd = dd; best = &d;}
      }
      if (best) {searching_ = false; go_to(*best, "클래스 " + cls); return true;}
    }
    return false;
  }

  // 물체 둘레 고리에서 설 자리 (object_pick.h — 탐사 노드와 같은 코드). 못 찾으면 nullopt
  std::optional<std::pair<double, double>> stand_spot(double ox, double oy) {
    const auto r = robot_xy();
    if (!map_ || !r) {return std::nullopt;}
    const auto & info = map_->info;
    return limo_fire_explore::stand_spot(map_->data.data(), static_cast<int>(info.width), static_cast<int>(info.height), info.resolution,
      info.origin.position.x, info.origin.position.y, r->first, r->second, ox, oy, stand_);
  }

  void go_to(const vision_msgs::msg::Detection3D & d, const std::string & how) {
    searching_ = false;   // 찾았으면 다시 찾기를 멈춤 (도착·새 지시까지 "지도에 없음" 으로 안 돌아감)
    const double ox = d.bbox.center.position.x, oy = d.bbox.center.position.y;
    const auto spot = stand_spot(ox, oy);
    if (!spot) {
      say("'" + goal_text_ + "' → " + d.id + " (" + how + ") 를 찾았지만 지도·위치가 없거나 설 자리가 없음");
      return;
    }
    char b[256];
    std::snprintf(b, sizeof b, "'%s' → %s (%s) 물체 (%.2f, %.2f) · 설 자리 (%.2f, %.2f) 로 Nav2 주행", goal_text_.c_str(), d.id.c_str(),
      how.c_str(), ox, oy, spot->first, spot->second);
    say(b);
    if (!nav_->wait_for_action_server(std::chrono::seconds(2))) {say("Nav2 navigate_to_pose 가 없음 (navigation.launch.xml 을 켜 두세요)"); return;}
    Nav::Goal g;
    g.pose.header.frame_id = map_frame_;
    g.pose.header.stamp = now();
    g.pose.pose.position.x = spot->first;
    g.pose.pose.position.y = spot->second;
    const double yaw = std::atan2(oy - spot->second, ox - spot->first);   // 물체를 봄
    g.pose.pose.orientation.z = std::sin(yaw / 2);
    g.pose.pose.orientation.w = std::cos(yaw / 2);
    rclcpp_action::Client<Nav>::SendGoalOptions o;
    const std::string id = d.id;
    o.result_callback = [this, id](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult & r) {
      say(std::string(r.code == rclcpp_action::ResultCode::SUCCEEDED ? "도착: " : "주행 못 끝냄: ") + id);
    };
    nav_->async_send_goal(g, o);
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string map_frame_, robot_frame_, goal_text_;
  limo_fire_explore::StandCfg stand_;
  std::vector<std::pair<std::string, std::string>> words_;   // 클래스 낱말 (goal_class_words)
  static constexpr double kAskPeriod = 0.05;   // s — 클래스 답 확인 주기 (ask_timer_)
  limo_fire_explore::ClassAsk ask_;
  std::unique_ptr<limo_fire_explore::DeciderClient> cli_;
  rclcpp::TimerBase::SharedPtr ask_timer_;
  int ticks_ = 0, ask_timeout_ = 0;
  std::string cls_;   // 지금 지시의 클래스 (판단 모델 답, 빈 글 = 아직 · 없음)
  bool searching_ = false;
  vision_msgs::msg::Detection3DArray::ConstSharedPtr objects_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr objects_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_sub_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
};

}  // namespace

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObjectGoto>());
  rclcpp::shutdown();
  return 0;
}
