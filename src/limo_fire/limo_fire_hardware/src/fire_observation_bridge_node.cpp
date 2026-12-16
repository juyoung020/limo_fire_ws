// 물체 지도(/perception/objects, vision_msgs/Detection3DArray, map 틀) → 조준 입력 /fire/observations (limo_fire_msgs/FireObservation).
// 최근 max_seen_age_s 안에 카메라로 다시 본 'fire' 하나만 넘긴다. 저장된 물체를 다시 낸 것은 새 관측이 아니다(aim_geometry.hpp select_live_fire).
// 관측 시각 = 물체 지도 메시지 시각 − 마지막으로 본 뒤 지난 초. 불이 여럿이면 target_id 로 고르게 하고 넘기지 않는다.
// 지도에 올라간 불은 본 지 얼마나 됐든 모두 mapped_topic(/fire/mapped)으로도 낸다 — 조준 시작은 카메라에 지금 안 보여도 이것으로 (2026-12-16 사용자 결정).
#include <cmath>
#include <string>

#include "limo_fire_hardware/aim_geometry.hpp"
#include "limo_fire_msgs/msg/fire_observation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace limo_fire_hardware {

class FireObservationBridge : public rclcpp::Node {
 public:
  FireObservationBridge() : Node("fire_observation_bridge") {
    target_id_ = declare_parameter<std::string>("target_id", "");
    min_conf_ = declare_parameter<double>("min_confidence", 0.5);
    max_age_ = declare_parameter<double>("max_seen_age_s", 0.5);
    max_delay_ = declare_parameter<double>("max_message_delay_s", 0.2);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    fire_class_ = declare_parameter<std::string>("fire_class", "fire");
    if (!(min_conf_ >= 0 && min_conf_ <= 1 && max_age_ > 0 && max_delay_ > 0))
      throw std::invalid_argument("fire_observation_bridge: min_confidence·max_seen_age_s·max_message_delay_s 확인");
    pub_ = create_publisher<limo_fire_msgs::msg::FireObservation>(
        declare_parameter<std::string>("fire_topic", "/fire/observations"), 10);
    mapped_pub_ = create_publisher<limo_fire_msgs::msg::FireObservation>(
        declare_parameter<std::string>("mapped_topic", "/fire/mapped"), 10);
    sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
        declare_parameter<std::string>("objects_topic", "/perception/objects"), 10,
        [this](vision_msgs::msg::Detection3DArray::SharedPtr m) { on_objects(*m); });
  }

 private:
  void on_objects(const vision_msgs::msg::Detection3DArray& msg) {
    if (msg.header.frame_id != map_frame_) return warn_once("물체 지도 틀이 " + map_frame_ + " 가 아님");
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    const double delay = (now() - stamp).seconds();
    if (!std::isfinite(delay) || delay < -0.1 || delay > max_delay_) return warn_once("물체 지도 메시지가 늦었거나 미래 시각");
    std::vector<MapObject> objs;
    for (const auto& d : msg.detections) {
      MapObject o;
      o.id = d.id;
      if (!d.results.empty()) {
        o.class_id = d.results[0].hypothesis.class_id;
        o.score = d.results[0].hypothesis.score;
        o.seen_age_s = d.results[0].pose.covariance[35];
        o.rough = d.results[0].pose.covariance[34] > 0.5;
      }
      o.position = {d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z};
      objs.push_back(o);
    }
    for (size_t i = 0; i < objs.size(); ++i)
      if (map_fire_ok(objs[i], target_id_, min_conf_, fire_class_) && std::isfinite(objs[i].seen_age_s) && objs[i].seen_age_s >= 0)
        mapped_pub_->publish(to_fire(msg.detections[i], stamp - rclcpp::Duration::from_seconds(objs[i].seen_age_s)));
    const auto pick = select_live_fire(objs, target_id_, min_conf_, max_age_, fire_class_);
    if (pick.index < 0) return warn_once(pick.reason);
    pub_->publish(to_fire(msg.detections[pick.index], stamp - rclcpp::Duration::from_seconds(pick.age_s)));
    last_issue_.clear();
  }
  limo_fire_msgs::msg::FireObservation to_fire(const vision_msgs::msg::Detection3D& d, const rclcpp::Time& seen) const {
    limo_fire_msgs::msg::FireObservation o;
    o.header.frame_id = map_frame_;
    o.header.stamp = seen;
    o.id = d.id;
    o.position = d.bbox.center.position;
    o.position_valid = true;
    o.width_m = d.bbox.size.x;
    o.size_valid = std::isfinite(o.width_m) && o.width_m > 0;
    o.confidence = d.results[0].hypothesis.score;
    // 정면 방향 (object_map facing_classes 일 때만 칸 30 = 1): covariance[31] 지도 yaw
    const auto& cov = d.results[0].pose.covariance;
    o.facing_valid = cov[30] > 0.5 && std::isfinite(cov[31]);
    o.facing_yaw = o.facing_valid ? cov[31] : 0.0;
    return o;
  }
  void warn_once(const std::string& m) {
    if (m != last_issue_) RCLCPP_WARN(get_logger(), "%s", m.c_str());
    last_issue_ = m;
  }

  std::string target_id_, map_frame_, fire_class_, last_issue_;
  double min_conf_, max_age_, max_delay_;
  rclcpp::Publisher<limo_fire_msgs::msg::FireObservation>::SharedPtr pub_, mapped_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
};

}  // namespace limo_fire_hardware

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_fire_hardware::FireObservationBridge>());
  rclcpp::shutdown();
  return 0;
}
