// 깊이 카메라 → Nav2 장애물 지도(costmap) 깊이 층(VoxelLayer)이 받는 점구름 (README "깊이 장애물 층").
//   라이다 면(바닥 위 0.111 m) 밖 — 바닥 전선·낮은 상자·책상 상판·선반 — 을 Nav2 가 보게 한다.
//   카메라 드라이버의 점구름(640 × 480 = 30 만 점, 30 Hz)은 켜지 않는다: 드라이버 CPU 가 늘고 costmap 이 다 못 받는다.
//   대신 이미 나오는 깊이 영상(/camera/depth/image_raw — explorer·object_map 이 받는 것)을 칸(가로 block_w × 세로 block_h 픽셀)마다
//   가장 가까운 픽셀 하나로 줄여(얇은 판 모서리가 남게 — 평균이 아니라 최소) 점 만여 개를 rate_hz 로 낸다.
//   칸은 납작하게(세로 2 픽셀): 세로로 큰 칸이면 바닥에 누운 전선 바로 앞 바닥이 같은 칸에서 더 가까워 전선 픽셀이 안 뽑혔다(Webots 3 cm 전선, 8 × 8 칸).
//   단 그 픽셀 둘레(±2 픽셀)에 깊이가 비슷한 픽셀이 min_support 개 넘게 있어야 함 — 모서리에서 앞·뒤 깊이 사이에 뜬 픽셀(flying pixel)은
//   최소로 뽑히기 쉽고, 하나만 찍혀도 막힘인데 면 앞 칸이라 지우기 광선으로 안 지워진다(Webots 문틀 끝 0.15 ~ 0.3 m 앞 점, 실물 구조광도 같음).
//
// 이 노드가 하는 것만:
//   - 점은 영상 그대로의 프레임(실물·Webots 모두 camera_color_optical_frame)으로 낸다 → costmap 이 센서 원점(지우기 광선 시작)을 그 프레임에서 얻음.
//   - 시각: 영상 시각 − stamp_offset. 실물 깊이 영상은 실제 찍힌 때보다 0.05~0.10 s 늦게 찍혀 와서 빨리 돌면 표시가 원호로 번졌다
//     (train/explore/sim/analysis/real_limo.md "깊이 영상 늦음").
//   - 빨리 돌 때(|ω| > max_yaw_rate) 는 안 냄 (같은 까닭, 남은 시각 오차의 몫).
//   - 연기 모드(/smoke_mode/active true) 동안 안 냄: 적외선 패턴이 연기에 가려 가짜 장애물이 된다 (limo_fire_navigation README "연기 모드").
//   - 바닥 맞춤 점검: floor_check_s 마다 바닥 점으로 카메라 숙임·높이를 재서 TF(URDF camera_pitch)와 floor_check_warn_deg 넘게 다르면 알림
//     (손으로 고정하는 마운트라 날마다 바뀜 — 1104 5.2° · 1116 5.0~6.3° · 1120 7.2°. 2° 틀리면 1.5 m 밖 바닥이 5 cm 떠 장애물로 찍힘).
//   - 두 갈래로 냄: depth_obstacles/points (지우기 광선 — clear_stride 칸 줄·열에 하나, 광선 하나가 높이 칸 수십 개를 지나 costmap 갱신 시간을 차지) · depth_obstacles/mark_points (표시용 — 라이다가 이미 보는 것은 뺌).
//     라이다 점(odom, 최근 장)에서 수평 lidar_mask_m 안의 깊이 점은 표시하지 않는다: 그 물체(벽·가구 다리·사람 다리)는 라이다 층이 표시하고 스스로 지운다.
//     까닭 (2026-11-21 Webots 깊이 층 시험 월드 — 지금 limo_fire_obstacles_ext): VoxelLayer 는 지우기 광선 끝을 2 칸(0.1 m) 앞에서 멈춰 면 바로 앞 칸을 못 지우고,
//     전역 지도(map)는 AMCL 자세가 흔들릴 때마다 같은 면을 한 칸씩 다른 곳에 찍어 번짐이 쌓였다 — 문 앞 상자와 문틀 사이 0.60 m 틈이 닫혀 문에서 섬.
//     또 열린 바닥을 지나간 사람의 다리 높이 칸은 그 높이를 지나는 광선이 없어 안 지워져 사람 길이 띠로 남았다. 탐사 깊이 층의 같은 고침
//     (라이다 지도 막힘 칸 둘레 깊이 표시 지움)을 점 단계에서 한 것. 라이다 밑(낮은 상자·전선)·위(상판·선반)만 깊이가 표시.
//   - 영상·내부 파라미터가 안 오면 알림 (그래도 Nav2 는 라이다만으로 돈다 — 깊이 층 expected_update_rate 0).
// 높이로 거르기·표시·지우기는 Nav2 깊이 층(nav2_params.yaml depth_layer)이 한다 — 값은 거기 한 곳.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <unordered_map>
#include <deque>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {

struct P3 {
  float x, y, z;
};

// 바닥 점 (센서 수평 거리 d, 바닥 기준 높이 z) 직선 맞춤 z = a + b d — 잔차 trim 밖은 버리고 두 번 더
bool fit_line(const std::vector<std::pair<double, double>>& pts, double trim, double* a, double* b, double* rms, long* n) {
  std::vector<char> use(pts.size(), 1);
  for (int it = 0; it < 3; ++it) {
    double s = 0, sd = 0, sz = 0, sdd = 0, sdz = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
      if (!use[i]) continue;
      const double d = pts[i].first, z = pts[i].second;
      s += 1; sd += d; sz += z; sdd += d * d; sdz += d * z;
    }
    const double den = s * sdd - sd * sd;
    if (s < 50 || std::fabs(den) < 1e-9) return false;
    *b = (s * sdz - sd * sz) / den;
    *a = (sz - *b * sd) / s;
    double e2 = 0;
    long k = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
      const double r = pts[i].second - (*a + *b * pts[i].first);
      if (it < 2) use[i] = std::fabs(r) < trim;
      if (use[i]) { e2 += r * r; ++k; }
    }
    *rms = k ? std::sqrt(e2 / k) : 0;
    *n = k;
  }
  return *n >= 50;
}

}  // namespace

class DepthObstaclesNode : public rclcpp::Node {
 public:
  DepthObstaclesNode() : Node("depth_obstacles") {
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    info_topic_ = declare_parameter<std::string>("info_topic", "/camera/depth/camera_info");
    rate_hz_ = declare_parameter<double>("rate_hz", 10.0);
    block_w_ = std::max<int>(1, declare_parameter<int>("block_w", 8));
    block_h_ = std::max<int>(1, declare_parameter<int>("block_h", 2));
    min_support_ = declare_parameter<int>("min_support", 6);
    {
      auto cs = declare_parameter<std::vector<int64_t>>("clear_stride", {8, 2});   // 지우기용: 칸 줄 · 칸 열마다 하나
      if (cs.size() != 2) cs = {8, 2};
      clear_stride_[0] = std::max<int>(1, (int)cs[0]);
      clear_stride_[1] = std::max<int>(1, (int)cs[1]);
    }
    support_tol_ = declare_parameter<double>("support_tol", 0.03);
    min_depth_ = declare_parameter<double>("min_depth", 0.3);
    max_depth_ = declare_parameter<double>("max_depth", 3.0);
    stamp_offset_ = declare_parameter<double>("stamp_offset", 0.0);
    max_yaw_rate_ = declare_parameter<double>("max_yaw_rate", 0.0);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    camera_link_ = declare_parameter<std::string>("camera_link_frame", "camera_link");   // URDF camera_pitch 가 걸린 프레임 (바닥 점검이 권하는 값)
    floor_z_ = declare_parameter<double>("floor_z", -0.145);
    floor_check_s_ = declare_parameter<double>("floor_check_s", 10.0);
    floor_warn_deg_ = declare_parameter<double>("floor_check_warn_deg", 0.5);
    floor_band_ = declare_parameter<double>("floor_check_band", 0.06);
    floor_range_ = declare_parameter<std::vector<double>>("floor_check_range", {0.5, 2.0});
    no_data_warn_s_ = declare_parameter<double>("no_data_warn_s", 3.0);
    const std::string smoke_topic = declare_parameter<std::string>("smoke_topic", "/smoke_mode/active");
    if (floor_range_.size() != 2) floor_range_ = {0.5, 2.0};
    const std::string scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    mask_m_ = declare_parameter<double>("lidar_mask_m", 0.10);
    mask_age_ = declare_parameter<double>("lidar_mask_age", 0.3);
    tf_wait_ = declare_parameter<double>("tf_wait", 0.3);   // 깊이 장 시각의 TF 를 기다리는 시간 (s)

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("depth_obstacles/points", rclcpp::QoS(2));
    mark_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("depth_obstacles/mark_points", rclcpp::QoS(2));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { on_scan(m); });
    status_pub_ = create_publisher<std_msgs::msg::String>("depth_obstacles/status", rclcpp::QoS(1).transient_local());
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        info_topic_, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { on_info(m); });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic_, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_depth(m); });
    smoke_sub_ = create_subscription<std_msgs::msg::Bool>(
        smoke_topic, rclcpp::QoS(1).transient_local().reliable(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          if (m->data != smoke_) RCLCPP_INFO(get_logger(), "연기 모드 %s — 깊이 점 %s", m->data ? "켬" : "끔", m->data ? "멈춤" : "다시 냄");
          smoke_ = m->data;
        });
    watch_ = create_wall_timer(std::chrono::seconds(1), [this] { watch(); });
    start_ = now();
    RCLCPP_INFO(get_logger(), "깊이 %s → depth_obstacles/points · mark_points (%.0f Hz, %d × %d 픽셀마다 가장 가까운 점, %.2f ~ %.2f m, 시각 −%.3f s, "
                "|ω| > %.2f rad/s 면 안 냄, 표시용은 %s 점 %.2f m 안 뺌)", depth_topic_.c_str(), rate_hz_, block_w_, block_h_, min_depth_, max_depth_,
                stamp_offset_, max_yaw_rate_, scan_topic.c_str(), mask_m_);
  }

 private:
  void on_info(sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
    std::lock_guard<std::mutex> l(mu_);
    if (m->k[0] <= 0 || m->k[4] <= 0) return;
    fx_ = m->k[0]; fy_ = m->k[4]; cx_ = m->k[2]; cy_ = m->k[5];
    have_info_ = true;
  }

  // 라이다 장을 odom 점으로 (그 장 시각의 TF, 없으면 마지막). 최근 lidar_mask_age 안 장만 둠
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(odom_frame_, m->header.frame_id, rclcpp::Time(m->header.stamp), rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException&) {
      try {
        tf = tf_buffer_->lookupTransform(odom_frame_, m->header.frame_id, tf2::TimePointZero);
      } catch (const tf2::TransformException&) {
        return;
      }
    }
    tf2::Transform T;
    tf2::fromMsg(tf.transform, T);
    Scan s{rclcpp::Time(m->header.stamp), {}};
    s.xy.reserve(m->ranges.size());
    for (size_t i = 0; i < m->ranges.size(); ++i) {
      const float r = m->ranges[i];
      if (!std::isfinite(r) || r < std::max(m->range_min, 0.02f) || r > m->range_max) continue;   // 실물·Webots 0 = 값 없음
      const double a = m->angle_min + i * m->angle_increment;
      const tf2::Vector3 q = T * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0);
      s.xy.emplace_back((float)q.x(), (float)q.y());
    }
    scans_.push_back(std::move(s));
    while (scans_.size() > 1 && (scans_.back().t - scans_.front().t).seconds() > mask_age_) scans_.pop_front();
  }

  // 표시용 점 고르기: 깊이 점(odom)이 라이다 점에서 수평 mask_m_ 안이면 뺌. false 면 이 장은 표시용을 안 냄.
  // 라이다 장이 1 s 넘게 없으면(라이다 고장) 거르지 않고 다 냄 — 깊이가 대신 막힘을 잡게.
  // 라이다는 오는데 그 시각 TF 가 늦으면 이 장 표시는 건너뜀 (거르지 않고 내면 벽 둘레 번짐이 쌓임 — Webots 부하 때 장의 절반까지)
  bool mark_select(const std::string& frame, const rclcpp::Time& t, std::vector<char>* keep) {
    keep->assign(pts_.size(), 1);
    if (mask_m_ <= 0) return true;
    if (scans_.empty() || std::fabs((t - scans_.back().t).seconds()) > 1.0) {
      ++n_nomask_;
      return true;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(odom_frame_, frame, t, rclcpp::Duration::from_seconds(tf_wait_));
    } catch (const tf2::TransformException&) {
      ++n_mask_skip_;
      return false;
    }
    tf2::Transform T;
    tf2::fromMsg(tf.transform, T);
    const double c = mask_m_, c2 = c * c;
    auto key = [](int64_t a, int64_t b) { return (a << 32) ^ (b & 0xffffffff); };
    std::unordered_map<int64_t, std::vector<std::pair<float, float>>> grid;
    for (const auto& sc : scans_)
      for (const auto& p : sc.xy) grid[key((int64_t)std::floor(p.first / c), (int64_t)std::floor(p.second / c))].push_back(p);
    for (size_t i = 0; i < pts_.size(); ++i) {
      const tf2::Vector3 q = T * tf2::Vector3(pts_[i].x, pts_[i].y, pts_[i].z);
      const int64_t gx = (int64_t)std::floor(q.x() / c), gy = (int64_t)std::floor(q.y() / c);
      bool near = false;
      for (int64_t dx = -1; dx <= 1 && !near; ++dx) {
        for (int64_t dy = -1; dy <= 1 && !near; ++dy) {
          const auto it = grid.find(key(gx + dx, gy + dy));
          if (it == grid.end()) continue;
          for (const auto& p : it->second) {
            const double ex = p.first - q.x(), ey = p.second - q.y();
            if (ex * ex + ey * ey < c2) { near = true; break; }
          }
        }
      }
      if (near) { (*keep)[i] = 0; ++n_mask_drop_; }
    }
    return true;
  }

  static sensor_msgs::msg::PointCloud2 to_cloud(const std::vector<P3>& pts, const std::vector<char>* keep, const std::string& frame,
                                               const rclcpp::Time& t) {
    size_t n = 0;
    for (size_t i = 0; i < pts.size(); ++i) n += (!keep || (*keep)[i]) ? 1 : 0;
    sensor_msgs::msg::PointCloud2 c;
    c.header.frame_id = frame;
    c.header.stamp = t;
    sensor_msgs::PointCloud2Modifier mod(c);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(n);
    sensor_msgs::PointCloud2Iterator<float> ix(c, "x"), iy(c, "y"), iz(c, "z");
    for (size_t i = 0; i < pts.size(); ++i) {
      if (keep && !(*keep)[i]) continue;
      *ix = pts[i].x; *iy = pts[i].y; *iz = pts[i].z;
      ++ix; ++iy; ++iz;
    }
    c.height = 1;
    c.width = (uint32_t)n;
    c.is_dense = true;
    return c;
  }

  // 지금 몸통 회전 속도 (odom → base_link 의 마지막 0.1 s). 모르면 0
  double yaw_rate() {
    try {
      const auto t1 = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
      const rclcpp::Time s1(t1.header.stamp);
      const auto t0 = tf_buffer_->lookupTransform(odom_frame_, base_frame_, s1 - rclcpp::Duration::from_seconds(0.1));
      const double dt = (s1 - rclcpp::Time(t0.header.stamp)).seconds();
      if (dt <= 1e-3) return 0;
      double dyaw = tf2::getYaw(t1.transform.rotation) - tf2::getYaw(t0.transform.rotation);
      dyaw = std::atan2(std::sin(dyaw), std::cos(dyaw));
      return dyaw / dt;
    } catch (const tf2::TransformException&) {
      return 0;
    }
  }

  void on_depth(sensor_msgs::msg::Image::ConstSharedPtr m) {
    last_img_ = now();
    ++n_img_;
    double fx, fy, cx, cy;
    {
      std::lock_guard<std::mutex> l(mu_);
      if (!have_info_) return;
      fx = fx_; fy = fy_; cx = cx_; cy = cy_;
    }
    const rclcpp::Time stamp(m->header.stamp);
    if (have_pub_ && rate_hz_ > 0 && (stamp - last_pub_stamp_).seconds() < 0.95 / rate_hz_ && stamp >= last_pub_stamp_) return;
    if (smoke_) { ++n_skip_smoke_; return; }
    if (max_yaw_rate_ > 0 && std::fabs(yaw_rate()) > max_yaw_rate_) { ++n_skip_turn_; return; }

    const bool u16 = m->encoding == "16UC1" || m->encoding == "mono16";
    const bool f32 = m->encoding == "32FC1";
    if (!u16 && !f32) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "깊이 영상 형식 %s 은 못 읽음 (16UC1 mm · 32FC1 m)", m->encoding.c_str());
      return;
    }
    const int W = (int)m->width, H = (int)m->height;
    const float zmin = (float)min_depth_, zmax = (float)max_depth_;
    auto depth_at = [&](int u, int v) -> float {
      const uint8_t* row = m->data.data() + (size_t)v * m->step;
      float z;
      if (u16) {
        uint16_t raw;
        std::memcpy(&raw, row + 2 * u, 2);
        z = raw * 0.001f;
      } else {
        std::memcpy(&z, row + 4 * u, 4);
      }
      return (z >= zmin && z <= zmax) ? z : NAN;   // 0 · NaN · inf = 값 없음
    };
    // 둘레 ±2 픽셀에서 깊이가 z 와 support_tol(비율, 최소 2 cm) 안인 픽셀 수
    auto support = [&](int u, int v, float z) {
      const float tol = std::max(0.02f, (float)support_tol_ * z);
      int n = 0;
      for (int y = std::max(0, v - 2); y <= std::min(H - 1, v + 2); ++y)
        for (int x = std::max(0, u - 2); x <= std::min(W - 1, u + 2); ++x) {
          if (x == u && y == v) continue;
          const float q = depth_at(x, y);
          if (std::isfinite(q) && std::fabs(q - z) < tol) ++n;
        }
      return n;
    };
    pts_.clear();
    clear_keep_.clear();
    std::vector<std::array<float, 3>> cand;
    for (int by = 0; by < H; by += block_h_) {
      for (int bx = 0; bx < W; bx += block_w_) {
        cand.clear();
        for (int v = by; v < std::min(H, by + block_h_); ++v)
          for (int u = bx; u < std::min(W, bx + block_w_); ++u) {
            const float z = depth_at(u, v);
            if (std::isfinite(z)) cand.push_back({z, (float)u, (float)v});
          }
        std::sort(cand.begin(), cand.end(), [](const auto& p, const auto& q) { return p[0] < q[0]; });
        for (size_t k = 0; k < cand.size() && k < 8; ++k) {   // 가까운 차례로, 지지 있는 첫 픽셀
          const float z = cand[k][0];
          const int u = (int)cand[k][1], v = (int)cand[k][2];
          if (min_support_ > 0 && support(u, v, z) < min_support_) { ++n_fly_; continue; }
          pts_.push_back({(float)((u - cx) * z / fx), (float)((v - cy) * z / fy), z});
          clear_keep_.push_back(((by / block_h_) % clear_stride_[0] == 0 && (bx / block_w_) % clear_stride_[1] == 0) ? 1 : 0);
          break;
        }
      }
    }

    const rclcpp::Time t_pub = stamp - rclcpp::Duration::from_seconds(stamp_offset_);
    std::vector<char> keep;
    const bool mark_ok = mark_select(m->header.frame_id, t_pub, &keep);
    cloud_pub_->publish(to_cloud(pts_, &clear_keep_, m->header.frame_id, t_pub));
    if (mark_ok) mark_pub_->publish(to_cloud(pts_, &keep, m->header.frame_id, t_pub));
    n_mask_pts_ += (long)pts_.size();
    last_pub_stamp_ = stamp;
    have_pub_ = true;
    ++n_pub_;
    n_pts_ += (long)pts_.size();
    if (floor_check_s_ > 0) {
      floor_collect(m->header.frame_id);
      if ((now() - last_floor_).seconds() >= floor_check_s_) {
        last_floor_ = now();
        floor_check();
      }
    }
  }

  // 바닥 점 모으기 (낸 장마다): base_link 바닥 ±floor_band 안 · 센서 수평 floor_check_range 안. 카메라 → base_link 는 고정이라 마지막 TF 로.
  // 한 장으로 맞추면 달리며 몸통이 앞뒤로 기우는 몫(1104_M_cmd_mix 재생: 장마다 0.07 ~ 0.63°)이 섞여서 floor_check_s 동안 모은 점으로 한 번에 맞춘다
  void floor_collect(const std::string& frame) {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(base_frame_, frame, tf2::TimePointZero);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "바닥 점검: %s → %s TF 없음 (%s)", frame.c_str(), base_frame_.c_str(), e.what());
      return;
    }
    tf2::Transform T;
    tf2::fromMsg(tf.transform, T);
    const tf2::Vector3 o = T.getOrigin();
    const tf2::Vector3 ax = T.getBasis() * tf2::Vector3(0, 0, 1);   // 광축 (base_link)
    tf_pitch_ = std::atan2(-ax.z(), std::hypot(ax.x(), ax.y()));    // 아래로 숙이면 +
    for (const auto& p : pts_) {
      if (fl_.size() >= 50000) break;
      const tf2::Vector3 q = T * tf2::Vector3(p.x, p.y, p.z);
      const double d = std::hypot(q.x() - o.x(), q.y() - o.y());
      const double z = q.z() - floor_z_;
      if (d >= floor_range_[0] && d <= floor_range_[1] && std::fabs(z) < floor_band_) fl_.push_back({d, z});
    }
  }

  // 모은 바닥 점으로 카메라 숙임·높이를 재서 TF(URDF)와 견줌
  void floor_check() {
    const auto fl = std::move(fl_);
    fl_.clear();
    const double tf_pitch = tf_pitch_;
    double a = 0, b = 0, rms = 0;
    long n = 0;
    char buf[1024];
    if (!fit_line(fl, 0.015, &a, &b, &rms, &n)) {
      std::snprintf(buf, sizeof buf, "바닥 점검: 바닥 점 부족 (%zu 개) — 앞이 막혔거나 바닥이 안 보임", fl.size());
      publish_status(buf, false);
      return;
    }
    // 실제보다 덜 숙였다고 알고 있으면 먼 바닥이 거리에 비례해 높게 계산됨: z ≈ a + d tan(실제 − TF)
    const double err = std::atan(b);
    const double meas = tf_pitch + err;
    const bool bad = std::fabs(err) * 180.0 / M_PI > floor_warn_deg_;
    std::snprintf(buf, sizeof buf,
                  "바닥 점검: 카메라 숙임 TF %.2f° · 바닥으로 잰 %.2f° (차 %+.2f°) · 카메라 높이 차 %+.1f cm · 1.5 m 바닥 %+.1f cm · 점 %ld (잔차 %.1f cm)%s",
                  tf_pitch * 180 / M_PI, meas * 180 / M_PI, err * 180 / M_PI, -a * 100, (a + 1.5 * b) * 100, n, rms * 100,
                  bad ? " — 바닥이 장애물로 찍힐 수 있음" : "");
    // 권하는 URDF camera_pitch (camera_link 숙임 + 차). camera_link 를 모르면 차만
    double link_pitch = NAN;
    try {
      const auto tl = tf_buffer_->lookupTransform(base_frame_, camera_link_, tf2::TimePointZero);
      tf2::Quaternion q;
      tf2::fromMsg(tl.transform.rotation, q);
      double r, pch, y;
      tf2::Matrix3x3(q).getRPY(r, pch, y);
      link_pitch = pch;
    } catch (const tf2::TransformException&) {
    }
    const size_t L = std::strlen(buf);
    if (std::isfinite(link_pitch)) std::snprintf(buf + L, sizeof buf - L, " · 권하는 camera_pitch:=%.4f (지금 %.4f)", link_pitch + err, link_pitch);
    else std::snprintf(buf + L, sizeof buf - L, " · camera_pitch 에 %+.4f rad", err);
    publish_status(buf, bad);
  }

  void publish_status(const std::string& s, bool warn) {
    if (warn) RCLCPP_WARN(get_logger(), "%s", s.c_str());
    else RCLCPP_INFO(get_logger(), "%s", s.c_str());
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
  }

  // 1 s 마다: 영상이 안 오면 알림, 10 s 마다 낸 장·점 수
  void watch() {
    const double since = (n_img_ ? (now() - last_img_) : (now() - start_)).seconds();
    if (since > no_data_warn_s_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "깊이 영상 %s 이 %.0f s 넘게 안 옴%s — Nav2 는 라이다만으로 돈다",
                           depth_topic_.c_str(), since, have_info_ ? "" : " (내부 파라미터도 없음)");
    }
    if (++ticks_ % 10 == 0) {
      RCLCPP_INFO(get_logger(), "10 s: 영상 %ld 장 · 낸 장 %ld (장당 점 %.0f, 표시용 %.0f %% — 나머지는 라이다가 봄, 뜬 픽셀 거름 장당 %.1f) · 안 낸 장 연기 %ld · 빨리 돎 %ld",
                  n_img_ - img0_, n_pub_ - pub0_, n_pub_ > pub0_ ? (double)(n_pts_ - pts0_) / (n_pub_ - pub0_) : 0.0,
                  n_mask_pts_ > mpts0_ ? 100.0 * (1.0 - (double)(n_mask_drop_ - drop0_) / (double)(n_mask_pts_ - mpts0_)) : 100.0,
                  n_pub_ > pub0_ ? (double)(n_fly_ - fly0_) / (n_pub_ - pub0_) : 0.0, n_skip_smoke_ - smoke0_, n_skip_turn_ - turn0_);
      fly0_ = n_fly_;
      if (n_nomask_ > nomask0_)
        RCLCPP_WARN(get_logger(), "라이다 장이 1 s 넘게 없어 표시용 점을 안 거른 장 %ld — 라이다가 안 보는 동안은 깊이가 다 표시", n_nomask_ - nomask0_);
      if (n_mask_skip_ > skip0_)
        RCLCPP_WARN(get_logger(), "깊이 장 시각의 TF 가 %.2f s 안에 안 와 표시를 건너뛴 장 %ld", tf_wait_, n_mask_skip_ - skip0_);
      img0_ = n_img_; pub0_ = n_pub_; pts0_ = n_pts_; smoke0_ = n_skip_smoke_; turn0_ = n_skip_turn_;
      drop0_ = n_mask_drop_; mpts0_ = n_mask_pts_; nomask0_ = n_nomask_; skip0_ = n_mask_skip_;
    }
  }

  std::string depth_topic_, info_topic_, odom_frame_, base_frame_, camera_link_;
  double rate_hz_, min_depth_, max_depth_, stamp_offset_, max_yaw_rate_, floor_z_, floor_check_s_, floor_warn_deg_, floor_band_, no_data_warn_s_;
  std::vector<double> floor_range_;
  int block_w_ = 8, block_h_ = 2;
  std::mutex mu_;
  bool have_info_ = false;
  double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0;
  bool smoke_ = false, have_pub_ = false;
  rclcpp::Time last_pub_stamp_{0, 0, RCL_ROS_TIME}, last_img_{0, 0, RCL_ROS_TIME}, last_floor_{0, 0, RCL_ROS_TIME}, start_{0, 0, RCL_ROS_TIME};
  long n_img_ = 0, n_pub_ = 0, n_pts_ = 0, n_skip_smoke_ = 0, n_skip_turn_ = 0, ticks_ = 0;
  long img0_ = 0, pub0_ = 0, pts0_ = 0, smoke0_ = 0, turn0_ = 0;
  struct Scan {
    rclcpp::Time t;
    std::vector<std::pair<float, float>> xy;   // odom
  };
  std::deque<Scan> scans_;
  double mask_m_ = 0.10, mask_age_ = 0.3, tf_wait_ = 0.3;
  long n_mask_drop_ = 0, n_mask_pts_ = 0, n_nomask_ = 0, n_mask_skip_ = 0, drop0_ = 0, mpts0_ = 0, nomask0_ = 0, skip0_ = 0;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mark_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::vector<P3> pts_;
  int min_support_ = 6, clear_stride_[2] = {8, 2};
  std::vector<char> clear_keep_;   // 지우기용(points)에 넣을 점 — clear_stride 칸마다
  double support_tol_ = 0.03;
  long n_fly_ = 0, fly0_ = 0;
  std::vector<std::pair<double, double>> fl_;   // 바닥 점검용 (수평 거리, 바닥 기준 높이)
  double tf_pitch_ = 0;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr smoke_sub_;
  rclcpp::TimerBase::SharedPtr watch_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthObstaclesNode>());
  rclcpp::shutdown();
  return 0;
}
