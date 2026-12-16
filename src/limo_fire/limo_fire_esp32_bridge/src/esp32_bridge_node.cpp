// ESP32 ↔ ROS 다리 — 펌웨어 firmware/limo_fire_esp32 하나(센서 + 발사대 레버)의 USB 시리얼을 이 노드 하나만 연다.
//   센서: 초음파 HC-SR04 × 2 → sensor_msgs/Range, 열화상 → sensor_msgs/Image(32FC1 °C) + sensor_msgs/Temperature(최고 온도),
//         레이더 → geometry_msgs/PoseArray. 토픽·프레임은 시뮬(Webots LimoFire)과 같다.
//   발사대: 액션 /launcher/launch (limo_fire_msgs/action/Launch: 장전·발사·장전+발사, 취소 = x), 서비스 /launcher/enable (std_srvs/SetBool),
//         상태 /launcher/state(짧은 영문, TRANSIENT_LOCAL) · /launcher/status(한글 한 줄, TRANSIENT_LOCAL). 레버 명령 각은 /diagnostics 에만.
//   스피커: 서비스 speaker.service (기본 /speaker/evacuation, std_srvs/SetBool — 불을 찾으면 대피 안내: 임무 BT · 연기 속 수색) · 상태 /speaker/state (TRANSIENT_LOCAL).
//         켜면 펌웨어가 안내 소리를 끌 때까지 되풀이한다. 규칙은 speaker_logic.hpp.
//   초음파 보정(sonar_calib.hpp): 온도 음속 · 센서마다 scale·offset_m · 가운데값 필터 — 돌리는 중에 ros2 param set 으로 바꿀 수 있다.
//   건강: /diagnostics (diagnostic_updater) — 포트·살아 있음·줄 종류별 빈도·깨진 줄·펌웨어 재시작·발사대 고장.
// 시각(header.stamp)은 다리가 줄을 받은 시각이다(ESP32 ms 시계는 호스트와 달라 쓰지 않는다 — USB 지연 수 ms).
// 포트가 없거나 끊기면 알리고 1 초마다 다시 연다. 줄 형식은 protocol.hpp, 발사대 규칙은 launcher_logic.hpp.
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "limo_fire_esp32_bridge/launcher_logic.hpp"
#include "limo_fire_esp32_bridge/protocol.hpp"
#include "limo_fire_esp32_bridge/sonar_calib.hpp"
#include "limo_fire_esp32_bridge/speaker_logic.hpp"
#include "limo_fire_msgs/action/launch.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "sensor_msgs/msg/temperature.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace limo_fire_esp32_bridge {

using Launch = limo_fire_msgs::action::Launch;
using GoalHandle = rclcpp_action::ServerGoalHandle<Launch>;
using SetBool = std_srvs::srv::SetBool;

class Esp32Bridge : public rclcpp::Node {
 public:
  Esp32Bridge() : Node("esp32_bridge"), diag_(this) {
    port_ = declare_parameter<std::string>("port", "/dev/esp32");
    baud_ = declare_parameter<int>("baud", 921600);
    hb_timeout_ = declare_parameter<double>("heartbeat_timeout", 3.0);
    names_ = declare_parameter<std::vector<std::string>>("ultrasonic.names", {"front_left", "front_right"});
    fov_ = declare_parameter<double>("ultrasonic.field_of_view", 0.2618);
    min_ = declare_parameter<double>("ultrasonic.min_range", 0.02);
    max_ = declare_parameter<double>("ultrasonic.max_range", 4.0);
    no_echo_warn_ = declare_parameter<double>("ultrasonic.no_echo_warn_s", 10.0);
    fw_speed_ = declare_parameter<double>("ultrasonic.firmware_sound_speed", 343.0);
    if (fw_speed_ <= 0.0) throw std::invalid_argument("esp32_bridge: ultrasonic.firmware_sound_speed 는 0 보다 커야 함");
    const std::vector<double> ones(names_.size(), 1.0), zeros(names_.size(), 0.0);
    std::string why = set_sonar_calib(declare_parameter<std::vector<double>>("ultrasonic.scale", ones),
                                      declare_parameter<std::vector<double>>("ultrasonic.offset_m", zeros));
    if (why.empty()) why = set_median(declare_parameter<int>("ultrasonic.median_window", 1));
    if (why.empty()) why = set_temp_source(declare_parameter<std::string>("ultrasonic.temperature_source", "fixed"));
    temp_c_ = declare_parameter<double>("ultrasonic.temperature_c", 20.0);
    module_offset_c_ = declare_parameter<double>("ultrasonic.thermal_module_offset_c", 0.0);
    thermal_stale_s_ = declare_parameter<double>("ultrasonic.thermal_stale_s", 5.0);
    if (why.empty()) why = check_temp(temp_c_, module_offset_c_, thermal_stale_s_);
    if (!why.empty()) throw std::invalid_argument("esp32_bridge: " + why);
    thermal_frame_ = declare_parameter<std::string>("thermal.frame_id", "thermal_link");
    thermal_rotate_ = declare_parameter<bool>("thermal.rotate_180", false);
    radar_frame_ = declare_parameter<std::string>("radar.frame_id", "radar_link");
    launcher_on_ = declare_parameter<bool>("launcher.enabled", true);
    LauncherConfig lc;
    lc.firing_enabled = declare_parameter<bool>("launcher.firing_enabled", false);
    lc.ack_timeout_s = declare_parameter<double>("launcher.ack_timeout_s", 3.0);
    lc.action_timeout_s = declare_parameter<double>("launcher.action_timeout_s", 8.0);
    lc.query_period_s = declare_parameter<double>("launcher.query_period_s", 1.0);
    if (names_.empty() || fov_ <= 0.0 || min_ < 0.0 || max_ <= min_ || hb_timeout_ <= 0.0 || no_echo_warn_ <= 0.0)
      throw std::invalid_argument("esp32_bridge: ultrasonic.names·field_of_view·min/max_range·no_echo_warn_s·heartbeat_timeout 확인");
    speaker_on_ = declare_parameter<bool>("speaker.enabled", true);
    const auto speaker_service = declare_parameter<std::string>("speaker.service", "/speaker/evacuation");
    const double speaker_ack = declare_parameter<double>("speaker.ack_timeout_s", 2.0);
    if (speaker_ack <= 0.0 || speaker_service.empty()) throw std::invalid_argument("esp32_bridge: speaker.ack_timeout_s·service 확인");
    if (lc.ack_timeout_s <= 0.0 || lc.action_timeout_s <= 0.0 || lc.query_period_s <= 0.0)
      throw std::invalid_argument("esp32_bridge: launcher.ack_timeout_s·action_timeout_s·query_period_s 확인");
    if (speed_of(baud_) == B0) throw std::invalid_argument("esp32_bridge: 지원하지 않는 baud " + std::to_string(baud_));

    for (const auto& n : names_) {
      pubs_.push_back(create_publisher<sensor_msgs::msg::Range>("/ultrasonic/" + n, rclcpp::SensorDataQoS()));
      frames_.push_back("ultrasonic_" + n + "_link");
    }
    sonar_seen_.assign(names_.size(), 0.0);
    sonar_echo_.assign(names_.size(), 0.0);
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) { return on_params(ps); });
    thermal_pub_ = create_publisher<sensor_msgs::msg::Image>("/thermal/image", rclcpp::SensorDataQoS());
    thermal_max_pub_ = create_publisher<sensor_msgs::msg::Temperature>("/thermal/max", rclcpp::SensorDataQoS());
    radar_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/radar/targets", rclcpp::SensorDataQoS());

    LauncherLogic::Callbacks cb;
    cb.send = [this](const std::string& l) { return write_line(l); };
    cb.enable_done = [this](bool ok, const std::string& m) { finish_enable(ok, m); };
    cb.feedback = [this](const std::string& p) { goal_feedback(p); };
    cb.goal_done = [this](GoalEnd e, const std::string& m) { goal_done(e, m); };
    cb.changed = [this] { publish_state(); };
    cb.lever = [this](double deg) { lever_deg_ = deg; };   // 서보 명령 각(펌웨어 기록, 잰 각 아님) — /diagnostics 에만 싣는다
    logic_ = std::make_unique<LauncherLogic>(lc, std::move(cb));
    if (launcher_on_) {
      const auto latched = rclcpp::QoS(10).transient_local().reliable();   // 늦게 붙은 쪽은 마지막 것이 지금 상태
      state_pub_ = create_publisher<std_msgs::msg::String>("/launcher/state", latched);
      status_pub_ = create_publisher<std_msgs::msg::String>("/launcher/status", latched);
      enable_srv_ = create_service<SetBool>(
          "/launcher/enable",
          [this](std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<SetBool::Request> req) { on_enable(h, req); });
      action_ = rclcpp_action::create_server<Launch>(
          this, "/launcher/launch",
          [](const rclcpp_action::GoalUUID&, std::shared_ptr<const Launch::Goal> g) {
            // 모드 틀림만 여기서 거절. 상태 때문에 못 하는 것은 받은 뒤 까닭을 담아 abort(클라이언트가 까닭을 볼 수 있게)
            const bool ok = g->mode == Launch::Goal::COCK || g->mode == Launch::Goal::FIRE || g->mode == Launch::Goal::SHOT;
            return ok ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
          },
          [this](std::shared_ptr<GoalHandle> gh) {
            if (gh != goal_) return rclcpp_action::CancelResponse::REJECT;
            logic_->cancel_goal(mono());
            return rclcpp_action::CancelResponse::ACCEPT;
          },
          [this](std::shared_ptr<GoalHandle> gh) { on_goal(gh); });
      publish_state();
    }

    SpeakerLogic::Callbacks sc;
    sc.send = [this](const std::string& l) { return write_line(l); };
    sc.done = [this](bool ok, const std::string& m) { finish_speaker(ok, m); };
    sc.changed = [this] { publish_speaker(); };
    speaker_ = std::make_unique<SpeakerLogic>(speaker_ack, std::move(sc));
    if (speaker_on_) {
      speaker_state_pub_ = create_publisher<std_msgs::msg::String>("/speaker/state", rclcpp::QoS(10).transient_local().reliable());
      speaker_srv_ = create_service<SetBool>(
          speaker_service,
          [this](std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<SetBool::Request> req) { on_speaker(h, req); });
      publish_speaker();
    }

    diag_.setHardwareID("esp32 " + port_);
    diag_.add("link", this, &Esp32Bridge::diag_link);
    diag_.add("ultrasonic", this, &Esp32Bridge::diag_ultrasonic);
    if (launcher_on_) diag_.add("launcher", this, &Esp32Bridge::diag_launcher);
    if (speaker_on_) diag_.add("speaker", this, &Esp32Bridge::diag_speaker);

    last_hb_ = now();
    last_rate_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { poll(); });
    RCLCPP_INFO(get_logger(), "ESP32 %s @ %d, 초음파 %zu 개 · 열화상 · 레이더%s%s", port_.c_str(), baud_, names_.size(),
                launcher_on_ ? (lc.firing_enabled ? " · 발사대(켜기·발사 허용)" : " · 발사대(firing_enabled=false: 상태만)") : "",
                speaker_on_ ? (" · 스피커(" + speaker_service + ")").c_str() : "");
    log_sonar_calib();
  }
  ~Esp32Bridge() override {
    if (fd_ >= 0 && launcher_on_ && logic_->lever_on()) write_line("x");   // 끌 때 레버 PWM 끔
    if (fd_ >= 0 && speaker_on_ && (speaker_->want_on() || speaker_->state() == SpeakerState::kOn)) write_line("p0");   // 방송도 끔
    close_port();
  }

 private:
  static double mono() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

  // ---------------- 초음파 보정 설정 (시작 때와 ros2 param set 때 같은 검사)
  std::string set_sonar_calib(const std::vector<double>& scale, const std::vector<double>& offset) {
    if (scale.size() != names_.size() || offset.size() != names_.size())
      return "ultrasonic.scale·offset_m 은 ultrasonic.names 와 개수가 같아야 함 (" + std::to_string(names_.size()) + " 개)";
    for (size_t i = 0; i < scale.size(); ++i)
      if (!(scale[i] >= 0.5 && scale[i] <= 1.5) || !(std::fabs(offset[i]) <= 0.5))
        return "ultrasonic.scale 은 0.5~1.5, offset_m 은 ±0.5 m 안 (그 밖이면 측정·장착부터 확인)";
    calib_.assign(names_.size(), {});
    for (size_t i = 0; i < scale.size(); ++i) calib_[i] = {scale[i], offset[i]};
    return "";
  }
  std::string set_median(int64_t n) {
    if (n < 1 || n > 9 || n % 2 == 0) return "ultrasonic.median_window 는 1·3·5·7·9 (1 = 끔)";
    median_.assign(names_.size(), MedianWindow(static_cast<size_t>(n)));
    return "";
  }
  std::string set_temp_source(const std::string& s) {
    if (s != "fixed" && s != "thermal_module") return "ultrasonic.temperature_source 는 fixed 또는 thermal_module";
    temp_from_thermal_ = s == "thermal_module";
    return "";
  }
  static std::string check_temp(double t, double off, double stale) {
    if (!(t >= -20.0 && t <= 50.0)) return "ultrasonic.temperature_c 는 −20~50 °C";
    if (!(std::fabs(off) <= 30.0)) return "ultrasonic.thermal_module_offset_c 는 ±30 °C 안";
    if (!(stale > 0.0)) return "ultrasonic.thermal_stale_s 는 0 보다 커야 함";
    return "";
  }
  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter>& ps) {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    // 한 번에 여러 개가 오면 다 검사한 뒤 함께 바꾼다(일부만 바뀌지 않게)
    std::vector<double> scale, offset;
    for (size_t i = 0; i < calib_.size(); ++i) { scale.push_back(calib_[i].scale); offset.push_back(calib_[i].offset_m); }
    int64_t median = static_cast<int64_t>(median_.empty() ? 1 : median_[0].size());
    std::string source = temp_from_thermal_ ? "thermal_module" : "fixed";
    double t = temp_c_, off = module_offset_c_, stale = thermal_stale_s_;
    bool touched = false;
    try {
      for (const auto& p : ps) {
        const auto& n = p.get_name();
        if (n == "ultrasonic.scale") scale = p.as_double_array();
        else if (n == "ultrasonic.offset_m") offset = p.as_double_array();
        else if (n == "ultrasonic.median_window") median = p.as_int();
        else if (n == "ultrasonic.temperature_source") source = p.as_string();
        else if (n == "ultrasonic.temperature_c") t = p.as_double();
        else if (n == "ultrasonic.thermal_module_offset_c") off = p.as_double();
        else if (n == "ultrasonic.thermal_stale_s") stale = p.as_double();
        else continue;
        touched = true;
      }
    } catch (const std::exception& e) {
      r.successful = false;
      r.reason = std::string("형이 틀림: ") + e.what();
      return r;
    }
    if (!touched) return r;
    // 먼저 사본으로 검사 — 틀리면 지금 값을 그대로 둔다
    const auto old_calib = calib_;
    const auto old_median = median_;
    const bool old_src = temp_from_thermal_;
    std::string why = set_sonar_calib(scale, offset);
    if (why.empty() && (median_.empty() || static_cast<int64_t>(median_[0].size()) != median)) why = set_median(median);
    if (why.empty()) why = set_temp_source(source);
    if (why.empty()) why = check_temp(t, off, stale);
    if (!why.empty()) {
      calib_ = old_calib;
      median_ = old_median;
      temp_from_thermal_ = old_src;
      r.successful = false;
      r.reason = why;
      return r;
    }
    temp_c_ = t;
    module_offset_c_ = off;
    thermal_stale_s_ = stale;
    log_sonar_calib();
    return r;
  }
  void log_sonar_calib() {
    std::string s;
    for (size_t i = 0; i < names_.size(); ++i) {
      char b[96];
      std::snprintf(b, sizeof b, "%s ×%.4f %+.3f m", names_[i].c_str(), calib_[i].scale, calib_[i].offset_m);
      s += (s.empty() ? "" : ", ") + std::string(b);
    }
    RCLCPP_INFO(get_logger(), "초음파 보정: %s · 가운데값 %zu 개 · 기온 %s (고정 %.1f °C, 펌웨어 음속 %.1f m/s)", s.c_str(),
                median_.empty() ? 1 : median_[0].size(),
                temp_from_thermal_ ? "열화상 모듈 온도 + 오프셋" : "고정", temp_c_, fw_speed_);
  }
  TempChoice sonar_temperature() const {
    const double age = thermal_ta_at_ > 0.0 ? mono() - thermal_ta_at_ : -1.0;
    return choose_temperature(temp_from_thermal_, temp_c_, thermal_ta_c_, age, module_offset_c_, thermal_stale_s_);
  }

  static speed_t speed_of(int b) {
    switch (b) {
      case 9600: return B9600;
      case 57600: return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      case 460800: return B460800;
      case 921600: return B921600;
      default: return B0;
    }
  }

  // ---------------- 시리얼
  bool open_port() {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);   // 읽기·쓰기 — 발사대 명령도 같은 포트로
    if (fd_ < 0) return false;
    termios t{};
    if (tcgetattr(fd_, &t) != 0) { close_port(); return false; }
    cfmakeraw(&t);
    cfsetispeed(&t, speed_of(baud_));
    cfsetospeed(&t, speed_of(baud_));
    t.c_cflag |= CLOCAL | CREAD;
    if (tcsetattr(fd_, TCSANOW, &t) != 0) { close_port(); return false; }
    tcflush(fd_, TCIOFLUSH);
    buf_.clear();
    RCLCPP_INFO(get_logger(), "ESP32 포트 열림: %s (칩이 다시 켜질 수 있음 — DTR/RTS 자동 리셋)", port_.c_str());
    if (launcher_on_) logic_->link_up(mono());
    if (speaker_on_) speaker_->link_up(mono());
    return true;
  }
  void close_port() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }
  void drop_port(const char* why) {
    RCLCPP_ERROR(get_logger(), "ESP32 포트 끊김 (%s) — 다시 엶", why);
    close_port();
    if (launcher_on_) logic_->link_down(mono());
    if (speaker_on_) speaker_->link_down(mono());
  }
  bool write_line(const std::string& l) {
    if (fd_ < 0) return false;
    const std::string out = l + "\n";
    const ssize_t w = ::write(fd_, out.data(), out.size());
    if (w == static_cast<ssize_t>(out.size())) {
      RCLCPP_DEBUG(get_logger(), "→ ESP32 %s", l.c_str());
      return true;
    }
    RCLCPP_ERROR(get_logger(), "ESP32 에 '%s' 쓰기 실패 (%s)", l.c_str(), w < 0 ? std::strerror(errno) : "일부만");
    return false;
  }

  void poll() {
    if (fd_ < 0) {
      const auto t = now();
      if ((t - last_try_).seconds() < 1.0) return;
      last_try_ = t;
      if (!open_port()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "ESP32 포트 %s 를 못 엶: %s (1 초마다 다시)", port_.c_str(),
                             std::strerror(errno));
        return;
      }
    }
    char tmp[4096];
    for (;;) {
      const ssize_t n = ::read(fd_, tmp, sizeof tmp);
      if (n > 0) { buf_.append(tmp, n); continue; }
      if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) drop_port(n == 0 ? "EOF" : std::strerror(errno));
      break;
    }
    size_t nl;
    while ((nl = buf_.find('\n')) != std::string::npos) {
      handle(buf_.substr(0, nl));
      buf_.erase(0, nl + 1);
    }
    if (buf_.size() > 16384) { ++bad_; buf_.clear(); }   // 줄 끝이 안 오는 쓰레기 (열화상 한 줄 ≈ 3 KB 의 5 배)
    if (fd_ >= 0 && (now() - last_hb_).seconds() > hb_timeout_)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "ESP32 살아 있음 줄이 %.0f s 넘게 없음", hb_timeout_);
    if (launcher_on_) logic_->tick(mono());
    if (speaker_on_) speaker_->tick(mono());
  }

  void handle(const std::string& raw) {
    const auto l = parse_line(raw);
    if (!l) { ++bad_; RCLCPP_DEBUG(get_logger(), "깨진 줄 버림 (%zu 번째)", bad_); return; }
    ++counts_[l->type];
    if (l->type == "HB") { last_hb_ = now(); return; }
    if (l->type == "TH") { handle_thermal(*l); return; }
    if (l->type == "RD") { handle_radar(*l); return; }
    if (l->type == "LA") {
      const auto r = as_launcher(*l);
      if (!r) { ++bad_; RCLCPP_WARN(get_logger(), "발사대 줄 형식 틀림: %s", raw.c_str()); return; }
      if (launcher_on_) logic_->reply(*r, mono());
      return;
    }
    if (l->type == "SP") {
      const auto r = as_speaker(*l);
      if (!r) { ++bad_; RCLCPP_WARN(get_logger(), "스피커 줄 형식 틀림: %s", raw.c_str()); return; }
      if (speaker_on_) speaker_->reply(*r, mono());
      return;
    }
    const auto s = as_sonar(*l);
    if (!s) return;
    if (s->index >= static_cast<int>(pubs_.size())) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "초음파 번호 %d 가 설정(%zu 개) 밖", s->index, pubs_.size());
      return;
    }
    const double tm = mono();
    if (sonar_seen_[s->index] == 0.0) sonar_echo_[s->index] = tm;   // 첫 줄부터 메아리 없음 시간을 센다
    sonar_seen_[s->index] = tm;
    if (s->mm != 0) sonar_echo_[s->index] = tm;
    sensor_msgs::msg::Range m;
    m.header.stamp = now();
    m.header.frame_id = frames_[s->index];
    m.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    m.field_of_view = static_cast<float>(fov_);
    m.min_range = static_cast<float>(min_);
    m.max_range = static_cast<float>(max_);
    // 메아리 없음 = +inf (Range 규약). 메아리면 온도 음속·직선 보정 뒤 min~max 안으로(보정이 범위를 살짝 넘겨도 메아리는 메아리)
    double r = std::numeric_limits<double>::infinity();
    if (s->mm != 0) {
      const auto tc = sonar_temperature();
      r = std::clamp(correct_range(s->mm * 1e-3, fw_speed_, tc.c, calib_[s->index]), min_, max_);
    }
    r = median_[s->index].push(r);
    m.range = static_cast<float>(r);
    pubs_[s->index]->publish(m);
  }

  void handle_thermal(const Line& l) {
    const auto t = as_thermal(l);
    if (!t) { ++bad_; RCLCPP_DEBUG(get_logger(), "열화상 줄 형식 틀림"); return; }
    const auto stamp = now();
    sensor_msgs::msg::Image m;
    m.header.stamp = stamp;
    m.header.frame_id = thermal_frame_;
    m.height = kThermalRows;
    m.width = kThermalCols;
    m.encoding = "32FC1";   // 값 = °C
    m.is_bigendian = 0;
    m.step = kThermalCols * sizeof(float);
    m.data.resize(kThermalPoints * sizeof(float));
    std::memcpy(m.data.data(), t->c.data(), m.data.size());
    if (thermal_rotate_) {
      auto* v = reinterpret_cast<float*>(m.data.data());
      std::reverse(v, v + kThermalPoints);
    }
    thermal_pub_->publish(m);
    thermal_ta_c_ = t->ambient_c;   // 모듈 자체 온도 — 초음파 기온(temperature_source thermal_module) 용
    thermal_ta_at_ = mono();
    sensor_msgs::msg::Temperature mx;   // 그 프레임 화소 최고 온도. variance 0 = 모름 (Temperature.msg)
    mx.header.stamp = stamp;
    mx.header.frame_id = thermal_frame_;
    mx.temperature = *std::max_element(t->c.begin(), t->c.end());
    mx.variance = 0.0;
    thermal_max_pub_->publish(mx);
  }

  // LD2450 (x 오른쪽 + · y 앞, mm) → REP-103 (x 앞 · y 왼쪽, m): x_ros = y, y_ros = −x
  void handle_radar(const Line& l) {
    const auto r = as_radar(l);
    if (!r) { ++bad_; RCLCPP_DEBUG(get_logger(), "레이더 줄 형식 틀림"); return; }
    const auto stamp = now();
    geometry_msgs::msg::PoseArray pa;
    pa.header.stamp = stamp;
    pa.header.frame_id = radar_frame_;
    for (const auto& t : r->targets) {
      geometry_msgs::msg::Pose p;
      p.position.x = t.y_mm * 1e-3;
      p.position.y = -t.x_mm * 1e-3;
      p.orientation.w = 1.0;
      pa.poses.push_back(p);
    }
    radar_pub_->publish(pa);
  }

  // ---------------- 발사대 ROS 쪽
  void on_enable(std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<SetBool::Request> req) {
    if (enable_req_) {
      SetBool::Response r;
      r.success = false;
      r.message = "앞선 켜기·끄기 요청이 아직 끝나지 않음";
      enable_srv_->send_response(*h, r);
      return;
    }
    enable_req_ = h;   // 펌웨어 응답(LA,on / LA,off) 때 답한다
    const auto why = logic_->set_enabled(req->data, mono());
    if (!why.empty() && enable_req_) finish_enable(false, why);
  }
  void finish_enable(bool ok, const std::string& msg) {
    if (!enable_req_) return;
    SetBool::Response r;
    r.success = ok;
    r.message = msg;
    auto h = enable_req_;
    enable_req_.reset();
    enable_srv_->send_response(*h, r);
  }

  // ---------------- 스피커 ROS 쪽
  void on_speaker(std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<SetBool::Request> req) {
    if (speaker_req_) {
      SetBool::Response r;
      r.success = false;
      r.message = "앞선 켜기·끄기 요청이 아직 끝나지 않음";
      speaker_srv_->send_response(*h, r);
      return;
    }
    speaker_req_ = h;   // 펌웨어 응답(SP,on / SP,off) 때 답한다
    const auto why = speaker_->request(req->data, mono());
    if (!why.empty() && speaker_req_) finish_speaker(false, why);
  }
  void finish_speaker(bool ok, const std::string& msg) {
    if (!speaker_req_) return;
    SetBool::Response r;
    r.success = ok;
    r.message = msg;
    auto h = speaker_req_;
    speaker_req_.reset();
    speaker_srv_->send_response(*h, r);
  }
  void publish_speaker() {
    if (!speaker_state_pub_) return;
    const std::string s = speaker_state_name(speaker_->state());
    if (s != last_speaker_state_) {
      std_msgs::msg::String m;
      m.data = s;
      speaker_state_pub_->publish(m);
      last_speaker_state_ = s;
    }
    const auto& msg = speaker_->last_result();
    if (!msg.empty() && msg != last_speaker_msg_) {
      last_speaker_msg_ = msg;
      if (speaker_->state() == SpeakerState::kFault || speaker_->state() == SpeakerState::kUnknown)
        RCLCPP_WARN(get_logger(), "스피커: %s [%s]", msg.c_str(), s.c_str());
      else
        RCLCPP_INFO(get_logger(), "스피커: %s [%s]", msg.c_str(), s.c_str());
    }
  }

  void on_goal(std::shared_ptr<GoalHandle> gh) {
    const auto mode = static_cast<LaunchMode>(gh->get_goal()->mode);
    if (goal_) {
      auto res = std::make_shared<Launch::Result>();
      res->success = false;
      res->message = "다른 발사대 동작이 진행 중";
      res->cocked = logic_->cocked();
      gh->abort(res);
      return;
    }
    goal_ = gh;
    const auto why = logic_->start_goal(mode, mono());
    if (!why.empty() && goal_ == gh) {
      goal_.reset();
      auto res = std::make_shared<Launch::Result>();
      res->success = false;
      res->message = "거절: " + why;
      res->cocked = logic_->cocked();
      gh->abort(res);
      RCLCPP_WARN(get_logger(), "발사대 동작 거절: %s", why.c_str());
      set_status("거절: " + why);
    }
  }
  void goal_feedback(const std::string& phase) {
    if (!goal_) return;
    auto fb = std::make_shared<Launch::Feedback>();
    fb->phase = phase;
    goal_->publish_feedback(fb);
  }
  void goal_done(GoalEnd e, const std::string& msg) {
    if (!goal_) return;
    auto gh = goal_;
    goal_.reset();
    auto res = std::make_shared<Launch::Result>();
    res->success = e == GoalEnd::kSucceeded;
    res->message = msg;
    res->cocked = logic_->cocked();
    if (e == GoalEnd::kSucceeded) gh->succeed(res);
    else if (e == GoalEnd::kCanceled && gh->is_canceling()) gh->canceled(res);
    else gh->abort(res);
    if (e == GoalEnd::kSucceeded) RCLCPP_INFO(get_logger(), "%s", msg.c_str());
    else RCLCPP_WARN(get_logger(), "%s", msg.c_str());
  }

  void publish_state() {
    if (!state_pub_) return;
    const std::string s = state_name(logic_->state());
    if (s != last_state_) {
      std_msgs::msg::String m;
      m.data = s;
      state_pub_->publish(m);
      last_state_ = s;
    }
    set_status(logic_->last_result());
  }
  void set_status(const std::string& text) {
    if (!status_pub_ || text.empty() || text == last_status_) return;
    std_msgs::msg::String m;
    m.data = text;
    status_pub_->publish(m);
    last_status_ = text;
    RCLCPP_INFO(get_logger(), "발사대: %s [%s]", text.c_str(), last_state_.c_str());
  }

  // ---------------- 진단 (/diagnostics, 1 Hz)
  void diag_link(diagnostic_updater::DiagnosticStatusWrapper& st) {
    const auto t = std::chrono::steady_clock::now();
    const double dt = std::max(1e-3, std::chrono::duration<double>(t - last_rate_).count());
    last_rate_ = t;
    const double hb_age = (now() - last_hb_).seconds();
    if (fd_ < 0) st.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "포트가 열려 있지 않음");
    else if (hb_age > hb_timeout_) st.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "살아 있음 줄이 끊김");
    else st.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "연결됨");
    st.add("port", port_);
    st.add("baud", baud_);
    st.add("heartbeat_age_s", hb_age);
    for (const char* k : {"US", "TH", "RD", "HB", "LA", "SP"}) {
      const size_t c = counts_[k];
      st.add(std::string("rate_") + k + "_hz", (c - prev_counts_[k]) / dt);
      prev_counts_[k] = c;
    }
    st.add("bad_lines_total", bad_);
    st.add("firmware_boots", launcher_on_ ? logic_->reboots() : 0);
  }
  // 초음파마다 줄은 오는데 메아리가 no_echo_warn_s 넘게 없으면 WARN — 2026-11-20 실물 오른쪽이 늘 0(메아리 없음)이었는데 토픽만 봐서는 안 드러남.
  // 실내에서 4 m 안에 아무것도 없는 일은 드물어 배선(Trig·Echo 핀, Echo 5 V 전압 분배)·센서 고장을 먼저 의심. 넓은 곳에서는 거짓 경고일 수 있다
  void diag_ultrasonic(diagnostic_updater::DiagnosticStatusWrapper& st) {
    const double tm = mono();
    std::string silent, stale, none;
    for (size_t i = 0; i < names_.size(); ++i) {
      const bool seen = sonar_seen_[i] > 0.0;
      const double line_age = seen ? tm - sonar_seen_[i] : -1.0, echo_age = seen ? tm - sonar_echo_[i] : -1.0;
      st.add(names_[i] + "_line_age_s", line_age);
      st.add(names_[i] + "_no_echo_s", echo_age);
      if (!seen) none += (none.empty() ? "" : ", ") + names_[i];
      else if (line_age > hb_timeout_) stale += (stale.empty() ? "" : ", ") + names_[i];
      else if (echo_age > no_echo_warn_) silent += (silent.empty() ? "" : ", ") + names_[i];
    }
    const auto tc = sonar_temperature();
    st.add("temperature_c", tc.c);
    st.add("temperature_from", tc.from_thermal ? "thermal_module" : "fixed");
    st.add("sound_speed_mps", sound_speed(tc.c));
    st.add("median_window", median_.empty() ? 1 : median_[0].size());
    for (size_t i = 0; i < names_.size(); ++i) {
      st.add(names_[i] + "_scale", calib_[i].scale);
      st.add(names_[i] + "_offset_m", calib_[i].offset_m);
    }
    if (!stale.empty()) st.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "줄이 끊김: " + stale);
    else if (!none.empty()) st.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "아직 줄이 안 옴(켠 직후면 정상): " + none);
    else if (!silent.empty()) st.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "메아리가 계속 없음(배선·센서 확인): " + silent);
    else if (temp_from_thermal_ && !tc.from_thermal)
      st.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "열화상 모듈 온도가 안 옴 — 고정 기온으로 보정 중");
    else st.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "메아리 받음");
  }
  void diag_launcher(diagnostic_updater::DiagnosticStatusWrapper& st) {
    const auto s = logic_->state();
    if (s == LauncherState::kFault) st.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "고장: " + logic_->fault());
    else if (s == LauncherState::kDisconnected) st.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "펌웨어 발사대 응답 없음");
    else st.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, state_name(s));
    st.add("state", state_name(s));
    st.add("cocked", logic_->cocked());
    st.add("lever_on", logic_->lever_on());
    st.add("lever_command_deg", lever_deg_);
    st.add("firing_enabled", logic_->firing_enabled());
    st.add("last_result", logic_->last_result());
  }

  void diag_speaker(diagnostic_updater::DiagnosticStatusWrapper& st) {
    const auto s = speaker_->state();
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    if (s == SpeakerState::kFault) st.summary(DS::ERROR, "고장: " + speaker_->last_result());
    else if (fd_ >= 0 && !speaker_->firmware_seen()) st.summary(DS::WARN, "펌웨어 스피커 응답 없음 (스피커 코드가 없는 펌웨어?)");
    else if (speaker_->want_on() && s != SpeakerState::kOn) st.summary(DS::WARN, "켜 두어야 하는데 꺼져 있음");
    else st.summary(DS::OK, speaker_state_name(s));
    st.add("state", speaker_state_name(s));
    st.add("want_on", speaker_->want_on());
    st.add("firmware_boots", speaker_->reboots());
    st.add("last_result", speaker_->last_result());
  }

  std::string port_;
  int baud_;
  double hb_timeout_, fov_, min_, max_, no_echo_warn_ = 10.0;
  // 초음파 보정 (sonar_calib.hpp). 기온은 고정값 또는 열화상 모듈 온도(thermal_ta_*)
  double fw_speed_ = 343.0, temp_c_ = 20.0, module_offset_c_ = 0.0, thermal_stale_s_ = 5.0;
  bool temp_from_thermal_ = false;
  double thermal_ta_c_ = std::nan(""), thermal_ta_at_ = 0.0;
  std::vector<SonarCorrection> calib_;
  std::vector<MedianWindow> median_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::vector<double> sonar_seen_, sonar_echo_;   // 초음파마다 마지막 줄·마지막 메아리 시각 (mono, 0 = 아직 없음)
  std::vector<std::string> names_, frames_;
  std::string thermal_frame_, radar_frame_;
  bool thermal_rotate_ = false;
  bool launcher_on_ = true;
  diagnostic_updater::Updater diag_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr thermal_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr thermal_max_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr radar_pub_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr> pubs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_, status_pub_;
  rclcpp::Service<SetBool>::SharedPtr enable_srv_;
  rclcpp_action::Server<Launch>::SharedPtr action_;
  std::shared_ptr<GoalHandle> goal_;
  std::shared_ptr<rmw_request_id_t> enable_req_;
  std::unique_ptr<LauncherLogic> logic_;
  bool speaker_on_ = true;
  std::unique_ptr<SpeakerLogic> speaker_;
  rclcpp::Service<SetBool>::SharedPtr speaker_srv_;
  std::shared_ptr<rmw_request_id_t> speaker_req_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr speaker_state_pub_;
  std::string last_speaker_state_, last_speaker_msg_;
  std::string last_state_, last_status_;
  double lever_deg_ = std::nan("");
  rclcpp::TimerBase::SharedPtr timer_;
  int fd_ = -1;
  std::string buf_;
  size_t bad_ = 0;
  std::map<std::string, size_t> counts_, prev_counts_;
  std::chrono::steady_clock::time_point last_rate_;
  rclcpp::Time last_hb_, last_try_{0, 0, RCL_ROS_TIME};
};

}  // namespace limo_fire_esp32_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_fire_esp32_bridge::Esp32Bridge>());
  rclcpp::shutdown();
  return 0;
}
