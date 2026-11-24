// limo_fire_recorder /recorder — 뷰어 단추 하나로 녹화 시작·멈춤.
//
// 녹화는 `ros2 bag record` 와 같은 코드(rosbag2_transport::Recorder — ros2bag 의 record 동사가 rosbag2_py 를 거쳐 부르는 것)를
// 이 프로세스 안에서 돌린다. 자식 프로세스(ros2 bag record)를 PID 로 다루면 SIGINT·출력 글 해석에 기대야 하고 구독 수를 알 길이 없다.
// 토픽은 설정의 이름 그대로(정규식 안 씀 — 2026-11 실물에서 `-e <정규식> <토픽들>` 로 줬더니 Humble 에서 아무것도 구독 안 하고 24 KB 빈 녹화).
// 실제로 구독했는지는 ROS 그래프(토픽마다 구독자 목록에 이 녹화기 노드가 있나)로 세어 상태에 내고, 0 이면·크기가 안 늘면 경고한다.
//
//   서비스 ~/record (limo_fire_msgs/srv/Record): start=true 면 <dir>/MMDD_HHMM_<label> 에 시작, false 면 멈춤(metadata.yaml 생김 확인)
//   토픽   ~/status (limo_fire_msgs/msg/RecorderStatus, transient_local): 녹화 중·경과·크기·남은 디스크·구독 수·경고
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "keyboard_handler/keyboard_handler.hpp"
#include "limo_fire_msgs/msg/recorder_status.hpp"
#include "limo_fire_msgs/srv/record.hpp"
#include "limo_fire_recorder/recorder_logic.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_transport/record_options.hpp"
#include "rosbag2_transport/recorder.hpp"

namespace limo_fire_recorder
{

using limo_fire_msgs::msg::RecorderStatus;
using limo_fire_msgs::srv::Record;
namespace fs = std::filesystem;

class RecorderNode : public rclcpp::Node
{
public:
  RecorderNode()
  : Node("recorder")
  {
    dir_ = expand_home(declare_parameter<std::string>("dir", "~/limo_bags"));
    storage_id_ = declare_parameter<std::string>("storage", "sqlite3");
    topics_ = declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{});
    depth_ = declare_parameter<bool>("depth", false);
    depth_topics_ = declare_parameter<std::vector<std::string>>("depth_topics", std::vector<std::string>{});
    min_free_bytes_ = static_cast<std::uint64_t>(declare_parameter<double>("min_free_gb", 3.0) * 1e9);
    max_size_bytes_ = static_cast<std::uint64_t>(declare_parameter<double>("max_size_gb", 20.0) * 1e9);
    max_cache_bytes_ = static_cast<std::uint64_t>(declare_parameter<double>("max_cache_mb", 0.0) * 1024 * 1024);
    grace_s_ = declare_parameter<double>("grace_s", 3.0);
    stall_s_ = declare_parameter<double>("stall_s", 10.0);
    const double period = declare_parameter<double>("status_period_s", 1.0);

    status_pub_ = create_publisher<RecorderStatus>("~/status", rclcpp::QoS(1).reliable().transient_local());
    srv_ = create_service<Record>(
      "~/record", [this](const std::shared_ptr<Record::Request> rq, std::shared_ptr<Record::Response> rs) {
        on_record(*rq, *rs);
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period), [this]() {
        tick();
      });
    std::error_code ec;
    fs::create_directories(dir_, ec);
    RCLCPP_INFO(
      get_logger(), "녹화 대기: %s 에 토픽 %zu 개%s (저장 %s, 남은 디스크 %.1f GB 아래면 멈춤, 한 녹화 %.1f GB 까지)",
      dir_.c_str(), wanted_topics().size(), depth_ ? " (깊이 원본 포함)" : "", storage_id_.c_str(),
      static_cast<double>(min_free_bytes_) / 1e9, static_cast<double>(max_size_bytes_) / 1e9);
    tick();
  }

  ~RecorderNode() override
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (recorder_) {
      std::string msg;
      stop_locked(msg);
    }
  }

  // 프로세스 끝(Ctrl-C·launch 끝)에도 녹화를 닫아 metadata.yaml 을 남김
  void shutdown()
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (recorder_) {
      std::string msg;
      stop_locked(msg);
      RCLCPP_INFO(get_logger(), "끝나며 녹화 멈춤: %s", msg.c_str());
    }
  }

private:
  std::vector<std::string> wanted_topics() const
  {
    std::vector<std::string> t = topics_;
    if (depth_) {
      t.insert(t.end(), depth_topics_.begin(), depth_topics_.end());
    }
    return t;
  }

  void on_record(const Record::Request & rq, Record::Response & rs)
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (rq.start) {
      rs.success = start_locked(rq.label, rs.message);
      rs.path = path_;
    } else {
      if (!recorder_) {
        rs.success = true;
        rs.message = "녹화 중이 아님";
        rs.path = path_;
        return;
      }
      rs.success = stop_locked(rs.message);
      rs.path = path_;
    }
    RCLCPP_INFO(get_logger(), "%s: %s", rq.start ? "시작" : "멈춤", rs.message.c_str());
    publish_locked();
  }

  bool start_locked(const std::string & label, std::string & msg)
  {
    if (recorder_) {
      msg = "이미 녹화 중: " + path_;
      return true;
    }
    std::error_code ec;
    fs::create_directories(dir_, ec);
    if (ec) {
      msg = "녹화 폴더를 못 만듦 " + dir_ + ": " + ec.message();
      warning_ = msg;
      return false;
    }
    const auto free = free_bytes(dir_);
    if (min_free_bytes_ > 0 && free < min_free_bytes_) {
      msg = "디스크 남은 공간 " + mb(free) + " — " + mb(min_free_bytes_) + " 아래라 시작 안 함";
      warning_ = msg;
      return false;
    }
    const auto topics = wanted_topics();
    if (topics.empty()) {
      msg = "담을 토픽이 설정에 없음 (topics)";
      warning_ = msg;
      return false;
    }
    label_ = sanitize_label(label);
    path_ = unique_path(
      dir_, bag_name(std::time(nullptr), label_), [](const std::string & p) {
        std::error_code e;
        return fs::exists(p, e);
      });

    rosbag2_storage::StorageOptions so;
    so.uri = path_;
    so.storage_id = storage_id_;
    so.max_cache_size = max_cache_bytes_;  // 0(기본) = 받는 대로 씀: 파일 크기가 바로 늘어 "크기 증가" 로 메시지가 오는지 본다
    rosbag2_transport::RecordOptions ro;
    ro.topics = topics;
    ro.rmw_serialization_format = "cdr";
    ro.topic_polling_interval = std::chrono::milliseconds(100);
    bool sim = false;
    get_parameter("use_sim_time", sim);
    ro.use_sim_time = sim;

    try {
      writer_ = std::make_shared<rosbag2_cpp::Writer>();
      // 키보드(스페이스 = 멈춤/이어 가기)는 끔: 이 노드는 stdin 을 /dev/null 로 돌려 둠 (main)
      auto keys = std::make_shared<KeyboardHandler>(false);
      rclcpp::NodeOptions no;
      no.parameter_overrides({rclcpp::Parameter("use_sim_time", sim)});
      // launch 의 __node:=recorder 이름 바꿈이 이 안쪽 노드에도 걸리면 이름이 겹쳐 구독 수를 못 셈 → 전역 인자 안 씀
      no.use_global_arguments(false);
      no.start_parameter_services(false);
      no.start_parameter_event_publisher(false);
      recorder_ = std::make_shared<rosbag2_transport::Recorder>(writer_, keys, so, ro, bag_node_name(), no);
      recorder_->record();
    } catch (const std::exception & e) {
      msg = std::string("녹화 시작 실패: ") + e.what();
      warning_ = msg;
      recorder_.reset();
      writer_.reset();
      return false;
    }
    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(recorder_);
    spin_ = std::thread([e = exec_]() {e->spin();});
    started_ = std::chrono::steady_clock::now();
    last_growth_ = started_;
    last_size_ = 0;
    warning_.clear();
    message_ = "녹화 시작: " + path_ + " (토픽 " + std::to_string(topics.size()) + " 개)";
    msg = message_;
    return true;
  }

  bool stop_locked(std::string & msg)
  {
    if (exec_) {
      exec_->cancel();
    }
    if (spin_.joinable()) {
      spin_.join();
    }
    if (exec_ && recorder_) {
      exec_->remove_node(recorder_);
    }
    exec_.reset();
    // Recorder::stop(): 찾기·구독을 멈추고 writer 를 닫아 metadata.yaml(토픽별 메시지 수)을 씀.
    // writer->close() 를 따로 또 부르면 비운 토픽 목록으로 metadata 를 다시 써 메시지 수가 0 이 됨 (rosbag2 0.15 SequentialWriter::close) — 부르지 않음
    if (recorder_) {
      try {
        recorder_->stop();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "녹화 닫기 오류: %s", e.what());
      }
    }
    recorder_.reset();
    writer_.reset();
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
    const auto size = dir_size(path_);
    std::error_code ec;
    const bool meta = fs::exists(path_ + "/metadata.yaml", ec);
    char buf[256];
    std::snprintf(
      buf, sizeof buf, "멈춤: %.0f s · %.1f MB%s", secs, static_cast<double>(size) / 1e6,
      meta ? " · metadata.yaml 있음" : " · metadata.yaml 없음 — 녹화가 덜 닫힘");
    message_ = buf;
    if (!meta) {
      warning_ = message_;
    }
    msg = message_ + " — " + path_;
    return meta;
  }

  std::string bag_node_name() const
  {
    return std::string(get_name()) + "_bag";
  }

  // 그래프로 셈: 토픽마다 구독자 가운데 이 녹화기 노드가 있나
  std::vector<std::string> missing_topics(std::uint32_t & subscribed)
  {
    std::vector<std::string> missing;
    subscribed = 0;
    const std::string me = bag_node_name();
    const std::string ns = get_namespace();
    for (const auto & t : wanted_topics()) {
      bool ok = false;
      for (const auto & info : get_subscriptions_info_by_topic(t)) {
        if (info.node_name() == me && info.node_namespace() == ns) {
          ok = true;
          break;
        }
      }
      if (ok) {
        ++subscribed;
      } else {
        missing.push_back(t);
      }
    }
    return missing;
  }

  void tick()
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (recorder_) {
      const auto now = std::chrono::steady_clock::now();
      const auto size = dir_size(path_);
      if (size > last_size_) {
        last_size_ = size;
        last_growth_ = now;
      }
      Check c;
      c.elapsed_s = std::chrono::duration<double>(now - started_).count();
      missing_ = missing_topics(c.subscribed);
      c.requested = static_cast<std::uint32_t>(wanted_topics().size());
      c.since_growth_s = std::chrono::duration<double>(now - last_growth_).count();
      c.size_bytes = size;
      c.free_bytes = free_bytes(dir_);
      c.min_free_bytes = min_free_bytes_;
      c.max_size_bytes = max_size_bytes_;
      c.grace_s = grace_s_;
      c.stall_s = stall_s_;
      subscribed_ = c.subscribed;
      const auto v = judge(c);
      if (v.warning != warning_ && !v.warning.empty()) {
        RCLCPP_WARN(get_logger(), "%s", v.warning.c_str());
      }
      warning_ = v.warning;
      if (v.stop) {
        std::string msg;
        stop_locked(msg);
        warning_ = v.warning;  // 자동 멈춤 까닭을 남김
        RCLCPP_WARN(get_logger(), "자동 멈춤 — %s", msg.c_str());
      }
    }
    publish_locked();
  }

  void publish_locked()
  {
    RecorderStatus s;
    s.recording = static_cast<bool>(recorder_);
    s.path = path_;
    s.label = label_;
    s.elapsed_s = recorder_ ? std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count() : 0.0;
    s.size_bytes = path_.empty() ? 0 : (recorder_ ? last_size_ : dir_size(path_));
    s.free_bytes = free_bytes(dir_);
    s.min_free_bytes = min_free_bytes_;
    s.max_size_bytes = max_size_bytes_;
    s.topics_requested = static_cast<std::uint32_t>(wanted_topics().size());
    s.topics_subscribed = recorder_ ? subscribed_ : 0;
    s.missing_topics = recorder_ ? missing_ : std::vector<std::string>{};
    s.warning = warning_;
    s.message = message_;
    status_pub_->publish(s);
  }

  std::string dir_, storage_id_;
  std::vector<std::string> topics_, depth_topics_;
  bool depth_ = false;
  std::uint64_t min_free_bytes_ = 0, max_size_bytes_ = 0, max_cache_bytes_ = 0;
  double grace_s_ = 3.0, stall_s_ = 10.0;

  std::mutex mu_;
  std::shared_ptr<rosbag2_cpp::Writer> writer_;
  std::shared_ptr<rosbag2_transport::Recorder> recorder_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::thread spin_;
  std::chrono::steady_clock::time_point started_, last_growth_;
  std::uint64_t last_size_ = 0;
  std::uint32_t subscribed_ = 0;
  std::vector<std::string> missing_;
  std::string path_, label_, warning_, message_;

  rclcpp::Publisher<RecorderStatus>::SharedPtr status_pub_;
  rclcpp::Service<Record>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace limo_fire_recorder

int main(int argc, char ** argv)
{
  // 녹화기의 키보드 조작(rosbag2 KeyboardHandler)이 launch 터미널을 잡지 않게 stdin 을 비움
  if (std::freopen("/dev/null", "r", stdin) == nullptr) {
    std::perror("stdin");
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<limo_fire_recorder::RecorderNode>();
  rclcpp::spin(node);
  node->shutdown();
  rclcpp::shutdown();
  return 0;
}
