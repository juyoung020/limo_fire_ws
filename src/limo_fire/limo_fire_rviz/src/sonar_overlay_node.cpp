// 초음파 거리 글: /ultrasonic/* (sensor_msgs/Range) → 운용 화면 오른쪽 위 OverlayText.
// 실물(esp32_bridge)·시뮬(sonar_sim_node) 모두 같은 토픽이라 viewer.launch.xml 이 RViz 와 같이 띄운다.
// 원뿔(Range 표시)은 화면 배율에 따라 작고 메아리 없음(+inf)이면 안 그려져, 숫자로 따로 보인다.
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "limo_fire_rviz/sonar_text.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_2d_overlay_msgs/msg/overlay_text.hpp"
#include "sensor_msgs/msg/range.hpp"

namespace limo_fire_rviz
{

class SonarOverlayNode : public rclcpp::Node
{
public:
  SonarOverlayNode()
  : Node("sonar_overlay")
  {
    const auto topics = declare_parameter<std::vector<std::string>>("topics");
    const auto labels = declare_parameter<std::vector<std::string>>("labels");
    const auto colors = declare_parameter<std::vector<std::string>>("label_colors");
    if (topics.empty() || labels.size() != topics.size() || colors.size() != topics.size()) {
      throw std::invalid_argument("topics · labels · label_colors 개수가 같아야 한다");
    }
    stale_s_ = declare_parameter<double>("stale_s");
    style_.near_m = declare_parameter<double>("near_m");
    width_ = declare_parameter<int>("width");
    height_ = declare_parameter<int>("height");
    margin_ = declare_parameter<int>("margin");
    const double period = declare_parameter<double>("period_s");

    // 늦게 켠 RViz 도 마지막 글을 바로 보게
    pub_ = create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
      declare_parameter<std::string>("overlay_topic"), rclcpp::QoS(1).transient_local());

    sensors_.resize(topics.size());
    for (size_t i = 0; i < topics.size(); ++i) {
      sensors_[i].label = labels[i];
      sensors_[i].color = colors[i];
      subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
          topics[i], rclcpp::SensorDataQoS(),
          [this, i](sensor_msgs::msg::Range::ConstSharedPtr m) {
            sensors_[i].range = m->range;
            sensors_[i].last = std::chrono::steady_clock::now();
          }));
    }
    timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] {publish();});
  }

private:
  struct Sensor
  {
    std::string label, color;
    double range{0.0};
    std::optional<std::chrono::steady_clock::time_point> last;   // 받은 시각 (멈춘 시뮬 시계와 무관하게)
  };

  void publish()
  {
    const auto now = std::chrono::steady_clock::now();
    std::vector<SonarReading> rs;
    for (const auto & s : sensors_) {
      const double age = s.last ? std::chrono::duration<double>(now - *s.last).count() : 0.0;
      rs.push_back({s.label, s.color, classify(s.last.has_value(), age, s.range, stale_s_), s.range});
    }

    rviz_2d_overlay_msgs::msg::OverlayText o;
    o.action = rviz_2d_overlay_msgs::msg::OverlayText::ADD;
    // 왼쪽 위(물체 현황판·탐사 후보)·왼쪽 아래(임무)가 차 있어 오른쪽 위
    o.horizontal_alignment = rviz_2d_overlay_msgs::msg::OverlayText::RIGHT;
    o.vertical_alignment = rviz_2d_overlay_msgs::msg::OverlayText::TOP;
    o.horizontal_distance = margin_;
    o.vertical_distance = margin_;
    o.width = width_;
    o.height = height_;
    o.text_size = 11.0;
    o.font = "Noto Sans CJK KR";
    o.bg_color.r = 0.09f; o.bg_color.g = 0.10f; o.bg_color.b = 0.12f; o.bg_color.a = 0.85f;
    o.fg_color.r = 1.0f; o.fg_color.g = 1.0f; o.fg_color.b = 1.0f; o.fg_color.a = 1.0f;
    o.text = sonar_html(rs, style_);
    pub_->publish(o);
  }

  std::vector<Sensor> sensors_;
  SonarStyle style_;
  double stale_s_{1.0};
  int width_{0}, height_{0}, margin_{0};
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr pub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace limo_fire_rviz

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_fire_rviz::SonarOverlayNode>());
  rclcpp::shutdown();
  return 0;
}
