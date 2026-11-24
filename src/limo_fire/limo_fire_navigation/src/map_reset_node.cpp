// 지도 초기화 (map_reset): 지금 SLAM 지도를 비우고 로봇이 선 자리에서 새 지도를 시작한다 (README "지도 초기화").
//
// Cartographer 에는 지도를 비우는 서비스가 없다 — finish_trajectory + start_trajectory 는 옛 서브맵이 남아 새 궤적과 같이 최적화되고
// /map 에도 그려진다 (cartographer_ros ROS API, answers.ros.org 414553). 그래서 Cartographer 프로세스 둘
// (cartographer_node · cartographer_occupancy_grid_node)을 끄고 launch 의 respawn 이 다시 띄우게 한다. 새 Cartographer 는 로봇 자리를
// 원점으로 빈 지도에서 시작한다. 끌 것은 이 노드와 같은 launch 가 띄운 형제(부모 PID 같음 + 실행 파일 이름 같음)만 — proc_scan.hpp.
//
// 순서 (~/reset, std_srvs/Trigger — 답은 다 끝난 뒤):
//   0) 연기 모드가 켜져 있으면 거절 (지도 만들기 중 연기 모드는 얼린 지도·멈춘 궤적 위에서 돈다 — 끄고 나서)
//   1) 지도 위 상태를 가진 노드를 비움 (before_services, Trigger): 탐사(멈추고 판·본 칸·실패 자리 지움) · 물체 지도 · 찍은 순찰점
//   2) Cartographer 끄기: SIGTERM, kill_timeout_s 안에 안 끝나면 SIGKILL (끝낼 때 마지막 최적화를 기다리지 않음)
//   3) respawn 으로 다시 뜬 새 PID 확인 → 새 /map 한 장 기다림
//   4) Nav2 costmap 비우기 (after_costmap_services, ClearEntireCostmap) — 옛 지도 틀에 찍힌 장애물 표시
//   5) ~/epoch(UInt32, latched) 하나 올림 — 운용 화면이 자기 지도·경로 그림을 비우는 신호
// Cartographer 가 이 요청 없이 다시 떴을 때(죽었다 respawn)도 1·4·5 를 해 옛 지도 좌표를 쓰는 상태가 남지 않게 한다.
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "limo_fire_msgs/msg/smoke_status.hpp"
#include "limo_fire_navigation/proc_scan.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;
using ClearCostmap = nav2_msgs::srv::ClearEntireCostmap;

class MapReset : public rclcpp::Node
{
public:
  MapReset()
  : Node("map_reset")
  {
    procs_ = declare_parameter<std::vector<std::string>>("processes", {"cartographer_node", "cartographer_occupancy_grid_node"});
    kill_timeout_s_ = declare_parameter<double>("kill_timeout_s", 3.0);
    respawn_timeout_s_ = declare_parameter<double>("respawn_timeout_s", 10.0);
    map_timeout_s_ = declare_parameter<double>("map_timeout_s", 15.0);
    service_timeout_s_ = declare_parameter<double>("service_timeout_s", 3.0);
    const auto before = declare_parameter<std::vector<std::string>>("before_services", {""});
    const auto costmaps = declare_parameter<std::vector<std::string>>("after_costmap_services", {""});
    const auto map_topic = declare_parameter<std::string>("map_topic", "/map");
    const auto smoke_topic = declare_parameter<std::string>("smoke_status_topic", "/smoke_mode/status");
    const double watch_s = declare_parameter<double>("watch_period_s", 1.0);
    if (procs_.empty() || kill_timeout_s_ <= 0.0 || respawn_timeout_s_ <= 0.0 || map_timeout_s_ <= 0.0 || service_timeout_s_ <= 0.0 || watch_s <= 0.0) {
      throw std::invalid_argument("map_reset: processes 와 *_timeout_s · watch_period_s 확인");
    }

    // 서비스 응답·구독은 이 그룹(실행기 스레드)에서, 초기화 순서는 따로 도는 일꾼 스레드에서 — 일꾼이 기다리는 동안 답을 받을 수 있게
    cb_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    for (const auto & s : before) {
      if (!s.empty()) {before_.push_back(create_client<Trigger>(s, rmw_qos_profile_services_default, cb_));}
    }
    for (const auto & s : costmaps) {
      if (!s.empty()) {costmaps_.push_back(create_client<ClearCostmap>(s, rmw_qos_profile_services_default, cb_));}
    }
    rclcpp::SubscriptionOptions so;
    so.callback_group = cb_;
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic, latched,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr) {++map_count_;}, so);
    smoke_sub_ = create_subscription<limo_fire_msgs::msg::SmokeStatus>(smoke_topic, latched,
      [this](limo_fire_msgs::msg::SmokeStatus::ConstSharedPtr m) {smoke_on_ = m->active;}, so);
    epoch_pub_ = create_publisher<std_msgs::msg::UInt32>("~/epoch", latched);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", latched);
    publish_epoch();
    srv_ = create_service<Trigger>("~/reset",
      [this](std::shared_ptr<rclcpp::Service<Trigger>> srv, std::shared_ptr<rmw_request_id_t> hdr, std::shared_ptr<Trigger::Request>) {
        on_reset(srv, hdr);
      }, rmw_qos_profile_services_default, cb_);
    watch_ = create_wall_timer(std::chrono::duration<double>(watch_s), [this]() {watch();}, cb_);
    say("대기 — 부모 PID " + std::to_string(getppid()) + " 아래 " + join(procs_) + " 를 다시 띄워 지도를 비움");
  }

  ~MapReset() override
  {
    if (worker_.joinable()) {worker_.join();}
  }

private:
  // ---------------- 요청
  void on_reset(std::shared_ptr<rclcpp::Service<Trigger>> srv, std::shared_ptr<rmw_request_id_t> hdr)
  {
    Trigger::Response r;
    std::string why;
    if (busy_.exchange(true)) {
      why = "이미 지도를 초기화하는 중";
    } else if (smoke_on_) {
      why = "연기 모드가 켜져 있음 — 연기 모드를 끈 뒤 초기화";
    } else if (pids().empty()) {
      why = "같은 launch 에서 " + join(procs_) + " 를 못 찾음 (지도 만들기 slam:=true 로 띄웠나?)";
    }
    if (!why.empty()) {
      if (why != "이미 지도를 초기화하는 중") {busy_ = false;}
      r.success = false;
      r.message = why;
      RCLCPP_WARN(get_logger(), "지도 초기화 거절: %s", why.c_str());
      srv->send_response(*hdr, r);
      return;
    }
    if (worker_.joinable()) {worker_.join();}
    worker_ = std::thread([this, srv, hdr]() {
        Trigger::Response res;
        res.success = run(res.message);
        RCLCPP_INFO(get_logger(), "지도 초기화 %s: %s", res.success ? "끝" : "실패", res.message.c_str());
        srv->send_response(*hdr, res);
        busy_ = false;
      });
  }

  // 일꾼 스레드: 1) ~ 5)
  bool run(std::string & msg)
  {
    const auto t0 = std::chrono::steady_clock::now();
    say("지도 초기화: 탐사·물체 지도·순찰점 비우는 중");
    std::string notes = call_before();
    const std::set<int> old = pids();
    say("지도 초기화: Cartographer 끄는 중 (PID " + join(old) + ")");
    for (int p : old) {::kill(p, SIGTERM);}
    const auto dead = [&]() {
        for (int p : old) {
          if (::kill(p, 0) == 0 && pids().count(p)) {return false;}
        }
        return true;
      };
    if (!wait_until(dead, kill_timeout_s_)) {
      for (int p : old) {
        if (pids().count(p)) {::kill(p, SIGKILL);}
      }
      notes += " · 제때 안 꺼져 강제 종료";
      wait_until(dead, 2.0);
    }
    const uint64_t maps_before = map_count_;
    say("지도 초기화: Cartographer 다시 뜨기를 기다림");
    const bool back = wait_until([&]() {return fresh(old);}, respawn_timeout_s_);
    if (!back) {
      known_ = pids();
      msg = "Cartographer 가 " + std::to_string((int)respawn_timeout_s_) + " s 안에 다시 안 뜸 — launch 의 respawn 확인 (mapping.launch.xml)" + notes;
      say(msg);
      return false;
    }
    known_ = pids();
    say("지도 초기화: 새 지도 첫 장 기다림");
    const bool map_ok = wait_until([&]() {return map_count_ > maps_before;}, map_timeout_s_);
    notes += clear_costmaps();
    publish_epoch(true);
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    char b[96];
    std::snprintf(b, sizeof b, "새 지도 시작 (%.1f s)", dt);
    msg = std::string(b) + (map_ok ? "" : " — 새 /map 이 아직 안 옴(라이다 확인)") + notes;
    say(msg);
    return true;
  }

  // ---------------- 요청 없이 다시 뜬 Cartographer (죽었다 respawn)
  void watch()
  {
    if (busy_) {return;}
    if (known_alive()) {return;}                // 아는 PID 가 다 그대로 — /proc 전체를 훑지 않는다
    const std::set<int> now = pids();
    if (now.size() < procs_.size()) {return;}   // 아직 안 떴거나 죽은 채 — 다시 뜨면 본다
    if (known_.empty()) {known_ = now; return;}
    if (now == known_) {return;}
    if (busy_.exchange(true)) {return;}
    known_ = now;
    if (worker_.joinable()) {worker_.join();}
    worker_ = std::thread([this]() {
        RCLCPP_WARN(get_logger(), "Cartographer 가 요청 없이 다시 떴음(PID %s) — 지도가 처음부터라 탐사·물체 지도·순찰점·costmap 도 비움", join(known_).c_str());
        std::string notes = call_before();
        notes += clear_costmaps();
        publish_epoch(true);
        say("Cartographer 가 다시 떠 지도가 처음부터 시작됨" + notes);
        busy_ = false;
      });
  }

  // ---------------- 도움
  std::set<int> pids() const
  {
    std::set<int> s;
    for (const auto & n : procs_) {
      for (int p : limo_fire_navigation::find_children("/proc", getppid(), n)) {s.insert(p);}
    }
    return s;
  }

  // 지난번에 본 PID 들(known_)이 빠짐없이 아직 같은 launch 의 그 프로세스인가 — 하나라도 사라졌거나 아직 다 못 봤으면 false (전체를 다시 훑음)
  bool known_alive() const
  {
    if (known_.size() < procs_.size()) {return false;}
    const int parent = getppid();
    for (int p : known_) {
      bool same = false;
      for (const auto & n : procs_) {same = same || limo_fire_navigation::is_child("/proc", p, parent, n);}
      if (!same) {return false;}
    }
    return true;
  }

  // 이름마다 새 PID(옛 것 아님)가 하나씩 떴는가
  bool fresh(const std::set<int> & old) const
  {
    for (const auto & n : procs_) {
      bool any = false;
      for (int p : limo_fire_navigation::find_children("/proc", getppid(), n)) {any = any || !old.count(p);}
      if (!any) {return false;}
    }
    return true;
  }

  template<class F>
  bool wait_until(F ok, double timeout_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (rclcpp::ok()) {
      if (ok()) {return true;}
      if (std::chrono::steady_clock::now() >= end) {return false;}
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  std::string call_before()
  {
    std::string notes;
    for (auto & c : before_) {
      if (!c->service_is_ready()) {continue;}   // 안 띄운 노드(예: 인식 끔)는 건너뜀
      auto f = c->async_send_request(std::make_shared<Trigger::Request>());
      if (f.wait_for(std::chrono::duration<double>(service_timeout_s_)) != std::future_status::ready) {
        notes += " · " + std::string(c->get_service_name()) + " 답 없음";
        continue;
      }
      const auto r = f.get();
      if (!r->success) {notes += " · " + std::string(c->get_service_name()) + ": " + r->message;}
    }
    return notes;
  }

  std::string clear_costmaps()
  {
    std::string notes;
    for (auto & c : costmaps_) {
      if (!c->service_is_ready()) {continue;}
      auto f = c->async_send_request(std::make_shared<ClearCostmap::Request>());
      if (f.wait_for(std::chrono::duration<double>(service_timeout_s_)) != std::future_status::ready) {
        notes += " · " + std::string(c->get_service_name()) + " 답 없음";
      }
    }
    return notes;
  }

  void publish_epoch(bool bump = false)
  {
    std::lock_guard<std::mutex> l(pub_mtx_);
    if (bump) {++epoch_;}
    std_msgs::msg::UInt32 m;
    m.data = epoch_;
    epoch_pub_->publish(m);
  }

  void say(const std::string & s)
  {
    std::lock_guard<std::mutex> l(pub_mtx_);
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
  }

  template<class C>
  static std::string join(const C & v)
  {
    std::ostringstream o;
    bool first = true;
    for (const auto & x : v) {
      o << (first ? "" : ", ") << x;
      first = false;
    }
    return o.str();
  }

  std::vector<std::string> procs_;
  double kill_timeout_s_, respawn_timeout_s_, map_timeout_s_, service_timeout_s_;
  rclcpp::CallbackGroup::SharedPtr cb_;
  std::vector<rclcpp::Client<Trigger>::SharedPtr> before_;
  std::vector<rclcpp::Client<ClearCostmap>::SharedPtr> costmaps_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<limo_fire_msgs::msg::SmokeStatus>::SharedPtr smoke_sub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr epoch_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<Trigger>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr watch_;
  std::atomic<uint64_t> map_count_{0};
  std::atomic<bool> smoke_on_{false}, busy_{false};
  std::set<int> known_;   // 일꾼이 없을 때만 watch 가 씀 (busy_ 로 나눔)
  uint32_t epoch_ = 0;
  std::mutex pub_mtx_;
  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MapReset>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
