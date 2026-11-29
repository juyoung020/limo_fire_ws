// 제자리에서 정확히 한 바퀴(360°) 돌고 멈춘다 — 초음파 첫 위치 녹화 · 시험용.
//   ros2 run limo_fire_navigation spin_exact --ros-args -p angular_speed:=0.25
// 회전량: IMU(EKF /odometry/filtered 방향 — 바퀴 방향은 안 씀, ekf.yaml)로 이어 세다가, 한 바퀴 가까이(angle − close_window) 오면
//   지금 라이다 스캔을 돌기 시작할 때 첫 스캔과 바로 맞춰(scan_rotation.hpp) "360° 까지 남은 각" 을 잰다 → 0 을 지나면 멈춤.
//   중간 오차가 안 쌓인다. 실물 녹화 둘(1127_2049 · 1127_1958)에서 라이다 지도 정답과 1 ~ 2° 안(정답 자체 흔들림 약 2°).
//   라이다를 못 믿으면(연기 · 빈 스캔) IMU 회전량에 imu_scale(같은 두 녹화: IMU 가 라이다보다 0.67 · 0.68 % 많이 셈)을 곱해 멈춘다.
// 돌기 전 pre_wait · 돈 뒤 post_wait 초 멈춰 선다(기본 3 s) — 녹화에서 돌기 전 · 돈 뒤 라이다 정답(멈춘 채라 스캔이 안 휨)을 늘 얻게. 한 바퀴 닫기 기준 스캔도 멈춘 채 마지막 장.
// 다 돌면 마지막 몇 도는 slow_speed 로. 시간 초과 · 앞 초음파 가까움이면 멈춘다. 끝나면 노드도 끝난다.
// 리모컨 오토(SWB 위)여야 섀시가 받는다. 주행 전 충전기 · 둘레 · 사람 확인은 사람 몫(작업 규칙).
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "limo_fire_navigation/scan_rotation.hpp"

using limo_fire_navigation::scan_bins;
using limo_fire_navigation::scan_rotation;
using limo_fire_navigation::ScanRotParams;

class SpinExact : public rclcpp::Node {
 public:
  SpinExact() : Node("spin_exact"), tf_buf_(get_clock()), tf_(tf_buf_) {
    angle_ = declare_parameter<double>("angle", 2 * M_PI);
    speed_ = declare_parameter<double>("angular_speed", 0.25);
    slow_speed_ = declare_parameter<double>("slow_speed", 0.10);
    slow_window_ = declare_parameter<double>("slow_window", 15.0 * M_PI / 180);
    close_window_ = declare_parameter<double>("close_window", 10.0 * M_PI / 180);
    imu_scale_ = declare_parameter<double>("imu_scale", 1.0 / 1.0068);
    timeout_ = declare_parameter<double>("timeout", 60.0);
    pre_wait_ = declare_parameter<double>("pre_wait", 3.0);
    post_wait_ = declare_parameter<double>("post_wait", 3.0);
    stop_range_ = declare_parameter<double>("stop_range", 0.12);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    cmd_ = create_publisher<geometry_msgs::msg::Twist>(declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel"), 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(declare_parameter<std::string>("odom_topic", "/odometry/filtered"), 20,
                                                             [this](nav_msgs::msg::Odometry::SharedPtr m) { on_odom(*m); });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(declare_parameter<std::string>("scan_topic", "/scan"),
                                                                 rclcpp::SensorDataQoS(),
                                                                 [this](sensor_msgs::msg::LaserScan::SharedPtr m) { on_scan(*m); });
    for (const auto& t : declare_parameter<std::vector<std::string>>("sonar_topics", {"/ultrasonic/front_left", "/ultrasonic/front_right"}))
      sonar_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(t, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Range::SharedPtr m) {
        if (std::isfinite(m->range) && m->range > m->min_range && m->range < stop_range_) too_close_ = true;
      }));
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); });
    t0_ = now();
    RCLCPP_INFO(get_logger(), "정확히 %.1f° 돌기: %.2f rad/s (마지막 %.0f° 는 %.2f), 라이다 한 바퀴 닫기, 못 믿으면 IMU × %.4f", angle_ * 180 / M_PI,
                speed_, slow_window_ * 180 / M_PI, slow_speed_, imu_scale_);
  }

 private:
  static double yaw_of(const geometry_msgs::msg::Quaternion& q) {
    double r, p, y;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(r, p, y);
    return y;
  }

  void on_odom(const nav_msgs::msg::Odometry& m) {
    const double y = yaw_of(m.pose.pose.orientation);
    if (last_yaw_) imu_turned_ += std::remainder(y - *last_yaw_, 2 * M_PI);
    last_yaw_ = y;
  }

  void on_scan(const sensor_msgs::msg::LaserScan& s) {
    if (done_) return;
    if (!laser_) {
      try {
        const auto t = tf_buf_.lookupTransform(base_frame_, s.header.frame_id, tf2::TimePointZero);
        laser_ = std::array<double, 3>{t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)};
      } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s → %s TF 없음: %s", base_frame_.c_str(), s.header.frame_id.c_str(), e.what());
        return;
      }
    }
    auto bins = scan_bins(s.ranges, s.angle_min, s.angle_increment, rp_, (*laser_)[0], (*laser_)[1], (*laser_)[2]);
    if (!spinning_) {   // 돌기 전 기다리는 동안: 멈춘 채 찍은 마지막 스캔을 한 바퀴 닫기 기준으로 (도는 중 첫 스캔은 휨)
      first_ = std::move(bins);
      imu_at_first_ = imu_turned_;
      return;
    }
    if (first_.empty()) return;
    const double since = imu_turned_ - imu_at_first_;
    if (std::fabs(since) < angle_ - close_window_) return;
    const auto r = scan_rotation(first_, bins, since - angle_, rp_);   // 첫 스캔에서 지금까지 회전 − angle
    if (!r.ok) {
      ++lidar_bad_;
      return;
    }
    ++lidar_ok_;
    lidar_residual_ = r.dtheta;
    if (r.dtheta >= 0.0) finish("라이다 한 바퀴 닫기");
  }

  void send(double w) {
    geometry_msgs::msg::Twist t;
    t.angular.z = w;
    cmd_->publish(t);
  }

  void finish(const char* why) {
    if (done_) return;
    done_ = true;
    t_stop_ = now();
    for (int i = 0; i < 10; ++i) send(0.0);
    RCLCPP_INFO(get_logger(), "멈춤 (%s): IMU %.1f° · IMU × 비율 %.1f° · 라이다 남은 각 %+.1f° (맞춘 장 %d · 못 믿은 장 %d) · %.1f s", why,
                (imu_turned_ - imu_at_first_) * 180 / M_PI, (imu_turned_ - imu_at_first_) * imu_scale_ * 180 / M_PI,
                lidar_residual_ * 180 / M_PI, lidar_ok_, lidar_bad_, (now() - t_spin_).seconds());
    if (post_wait_ > 0.0) RCLCPP_INFO(get_logger(), "멈춘 채 %.1f s 더 기다림 (돈 뒤 라이다 정답용)", post_wait_);
  }

  void tick() {
    if (done_) {   // 멈춘 뒤 post_wait 동안 0 을 보내며 기다렸다가 끝냄
      send(0.0);
      if ((now() - t_stop_).seconds() >= post_wait_) rclcpp::shutdown();
      return;
    }
    if (too_close_) return finish("앞 초음파가 너무 가까움");
    if (!spinning_) {   // 돌기 전: IMU · 라이다(첫 스캔)를 받은 뒤 pre_wait 동안 멈춰 서서 라이다 정답이 나올 시간을 둔다
      send(0.0);
      if (!last_yaw_ || first_.empty()) {
        if ((now() - t0_).seconds() > timeout_) finish("IMU · 라이다를 못 받음");
        return;
      }
      if (!t_ready_) {
        t_ready_ = now();
        RCLCPP_INFO(get_logger(), "돌기 전 %.1f s 멈춰 기다림 (돌기 전 라이다 정답용)", pre_wait_);
      }
      if ((now() - *t_ready_).seconds() < pre_wait_) return;
      spinning_ = true;
      t_spin_ = now();
      RCLCPP_INFO(get_logger(), "돌기 시작");
    }
    if ((now() - t_spin_).seconds() > timeout_) return finish("시간 초과 (리모컨 오토인지 확인)");
    const double since = std::fabs(imu_turned_ - imu_at_first_);
    if (since * imu_scale_ >= angle_ + close_window_) return finish("IMU (라이다로 못 닫음)");
    if (lidar_ok_ == 0 && since * imu_scale_ >= angle_ && lidar_bad_ > 5) return finish("IMU (라이다를 못 믿음)");
    send(since * imu_scale_ >= angle_ - slow_window_ ? slow_speed_ : speed_);
  }

  double angle_, speed_, slow_speed_, slow_window_, close_window_, imu_scale_, timeout_, stop_range_, pre_wait_, post_wait_;
  bool spinning_ = false;
  std::optional<rclcpp::Time> t_ready_;
  rclcpp::Time t_spin_, t_stop_;
  std::string base_frame_;
  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> sonar_subs_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time t0_;
  ScanRotParams rp_;
  std::optional<double> last_yaw_;
  std::optional<std::array<double, 3>> laser_;
  std::vector<float> first_;
  double imu_turned_ = 0.0, imu_at_first_ = 0.0, lidar_residual_ = NAN;
  int lidar_ok_ = 0, lidar_bad_ = 0;
  bool done_ = false, too_close_ = false;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto n = std::make_shared<SpinExact>();
  rclcpp::spin(n);
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
