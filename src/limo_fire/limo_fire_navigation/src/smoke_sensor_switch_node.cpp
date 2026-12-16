// 연기 모드 동안 카메라(색·깊이)와 라이다를 장치째 끄고, 나오면 다시 켠다 (실물만 — real.launch.xml).
//
// smoke_mode/active (std_msgs/Bool, 마지막 값 유지) 를 보고 드라이버 서비스를 부른다:
//   카메라: orbbec /camera/toggle_color · /camera/toggle_depth (std_srvs/SetBool)
//   라이다: ydlidar /stop_scan · /start_scan (std_srvs/Empty)
// 장치마다 "부른 값" 이 "바라는 값" 과 다르면 부르고, 답이 없거나 실패하면 retry_s 마다 다시 부른다.
// 처음 받은 값이 "연기 아님" 이면 state 를 켜짐으로 두고 안 부른다 (평상시 드라이버를 안 건드림).
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace {

class SmokeSensorSwitch : public rclcpp::Node {
 public:
  SmokeSensorSwitch() : Node("smoke_sensor_switch") {
    retry_s_ = declare_parameter<double>("retry_s", 3.0);
    if (retry_s_ <= 0.0) throw std::invalid_argument("smoke_sensor_switch: retry_s 는 0 보다 커야 함");
    const auto toggles = declare_parameter<std::vector<std::string>>("toggle_services", {"/camera/toggle_color", "/camera/toggle_depth"});
    const auto stop = declare_parameter<std::string>("scan_stop_service", "/stop_scan");
    const auto start = declare_parameter<std::string>("scan_start_service", "/start_scan");
    for (const auto& name : toggles) {
      if (name.empty()) continue;
      auto cli = create_client<std_srvs::srv::SetBool>(name);
      add(name, [cli](bool) { return cli->service_is_ready(); }, [cli](bool on, std::function<void(bool)> done) {
        auto q = std::make_shared<std_srvs::srv::SetBool::Request>();
        q->data = on;
        cli->async_send_request(q, [done](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture f) { done(f.get()->success); });
      });
    }
    if (!stop.empty() && !start.empty()) {
      auto off = create_client<std_srvs::srv::Empty>(stop), on = create_client<std_srvs::srv::Empty>(start);
      add("라이다", [off, on](bool want) { return (want ? on : off)->service_is_ready(); }, [off, on](bool want, std::function<void(bool)> done) {
        (want ? on : off)->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>(),
                                              [done](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture) { done(true); });
      });
    }
    sub_ = create_subscription<std_msgs::msg::Bool>("smoke_mode/active", rclcpp::QoS(1).transient_local().reliable(),
                                                    [this](std_msgs::msg::Bool::ConstSharedPtr m) {
                                                      if (want_ && *want_ == !m->data) return;
                                                      if (!want_ && !m->data) {   // 뜰 때부터 평상시 — 드라이버가 켠 그대로
                                                        for (const auto& d : devices_) d->state = true;
                                                        want_ = true;
                                                        return;
                                                      }
                                                      want_ = !m->data;
                                                      RCLCPP_WARN(get_logger(), "%s", m->data ? "연기 모드 — 카메라·라이다를 끔" : "연기 모드 아님 — 카메라·라이다를 켬");
                                                      step();
                                                    });
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { step(); });
  }

 private:
  struct Device {
    std::string name;
    std::function<bool(bool)> ready;
    std::function<void(bool, std::function<void(bool)>)> call;
    std::optional<bool> state;   // 마지막으로 성공한 값
    bool busy = false, failed = false;
    unsigned ticket = 0;         // 늦게 온 옛 답을 거름
    std::chrono::steady_clock::time_point at{};
  };

  void add(std::string name, std::function<bool(bool)> ready, std::function<void(bool, std::function<void(bool)>)> call) {
    auto d = std::make_shared<Device>();
    d->name = std::move(name), d->ready = std::move(ready), d->call = std::move(call);
    devices_.push_back(d);
  }

  void step() {
    if (!want_) return;
    const auto now = std::chrono::steady_clock::now();
    for (const auto& d : devices_) {
      const bool waited = std::chrono::duration<double>(now - d->at).count() > retry_s_;
      if (d->busy && waited) {
        d->busy = false, ++d->ticket;
        RCLCPP_WARN(get_logger(), "%s 답 없음 — 다시 부름", d->name.c_str());
      }
      if (d->busy || d->state == want_) continue;
      if (!d->ready(*want_)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s 서비스가 아직 없음 — 기다림", d->name.c_str());
        continue;
      }
      if (d->failed && !waited) continue;
      const bool on = *want_;
      const unsigned mine = ++d->ticket;
      d->busy = true, d->at = now;
      d->call(on, [this, d, on, mine](bool ok) {
        if (mine != d->ticket) return;
        d->busy = false;
        if (ok) d->state = on;
        d->failed = !ok;
        if (ok) RCLCPP_INFO(get_logger(), "%s %s", d->name.c_str(), on ? "켬" : "끔");
        else RCLCPP_WARN(get_logger(), "%s %s 실패 — 다시 부름", d->name.c_str(), on ? "켜기" : "끄기");
      });
    }
  }

  double retry_s_;
  std::optional<bool> want_;   // true = 켜져 있어야 함
  std::vector<std::shared_ptr<Device>> devices_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SmokeSensorSwitch>());
  rclcpp::shutdown();
}
