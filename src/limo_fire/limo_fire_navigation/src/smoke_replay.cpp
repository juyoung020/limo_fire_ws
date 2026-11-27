// 실물 녹화로 연기 모드 위치 추정(hold · wall)을 다시 돌려 라이다 정답과 비교한다 — 로봇 없이 실물 초음파로 고치고 확인하기.
//   smoke_replay <녹화 폴더> [--params smoke_mode.yaml] [--set key=value …] [--entries 10] [--duration 60] [--echo-csv 파일]
//                [--odom-source ekf|wheel_imu] [--sweep] [--map-before 초] [--trace 파일] [--truth-csv 파일]
//   --map-before: 녹화 중 지도 초기화(/map_reset)가 있으면 그 직전 지도를 정답 지도로
//   --map-file: 녹화의 /map 대신 저장 지도(yaml) — 연기 모드가 거의 빈 지도로 돈 녹화를 제대로 된 지도로 다시 돌려 볼 때(좌표는 스스로 맞춤)
// 녹화에 있어야 할 것: /tf(map → odom Cartographer · odom → base_link EKF) · /tf_static · /scan · /map · 초음파 Range 둘
//   (record.launch.xml · 운용 화면 녹화의 탐사·연기 모드 묶음 — 둘 다 있음).
//
// 정답: 장마다 라이다 끝점을 녹화 끝 지도(마지막 /map)에 맞춘(점-면, 가우스-뉴턴) map → base_link.
//   Cartographer 의 그때그때 자세는 끝 지도 틀과 몇 도 어긋날 수 있어(2026-11-25 진입 검사 재생, smoke_mode_plan.md) 그대로 쓰지 않는다.
//   맞는 점 비율이 truth_min_ratio 밑인 장은 정답 없음.
// 연기 모드 흉내: 정답이 있는 시각 t0 에 정답 자세로 들어가 duration 초 동안 hold(바퀴 + IMU 만)와 wall(WallTracker — 노드와 같은 코드)을
//   2 Hz 로 돌리고, 장마다 추정 map → base 와 정답의 차를 잰다. t0 는 녹화에서 움직이는 구간에 고르게 entries 개.
// 메아리 분석: 정답 자세로 메아리마다 "지도로 보여야 할 거리"와의 차 — 맞음(|차| ≤ gate) · 짧음(지도에 없는 물체) · 긺 · 지도로는 안 보임.
//   --sweep: 메아리 시각 밀기 · 장착 방향 · 원뿔 폭을 바꿔 맞음 비율이 어디서 가장 큰지 (실물 장착·시각 확인).
// 제자리 한 바퀴 시작 자세 찾기 시험 (--spin, --spin-window 시작,끝 [s, 녹화 처음부터]): 녹화에서 제자리 회전 구간(바퀴 + IMU)을 찾아
//   그 구간 메아리로 노드와 같은 spin_localize 를 돌린다. 시작 자세는 정답(라이다)을 정해 둔 만큼 틀어 놓고, 찾은 자세를 정답과 견준다.
//   --spin-global: 같은 시험을 지도 전체 찾기(spin_localize_global — 사전 없이)로. 방 반대편 · 뒤돌아선 사전 넷을 더 본다.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <yaml-cpp/yaml.h>

#include "limo_fire_navigation/entry_check.hpp"
#include "limo_fire_navigation/sonar_memory.hpp"
#include "limo_fire_navigation/spin_localize.hpp"
#include "limo_fire_navigation/wall_tracker.hpp"

using namespace limo_fire_navigation;

namespace {

// 녹화에서 받은 시각 (ns). rosbag2 필드 이름이 Humble time_stamp → Jazzy recv_timestamp (sonar_stats_bag 와 같은 방식)
template <class M> auto recv_ns(const M& m) -> decltype(m.time_stamp) { return m.time_stamp; }
template <class M> auto recv_ns(const M& m) -> decltype(m.recv_timestamp) { return m.recv_timestamp; }

double sec(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }

tf2::Transform to_tf(const geometry_msgs::msg::Transform& m) {
  return tf2::Transform(tf2::Quaternion(m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w),
                        tf2::Vector3(m.translation.x, m.translation.y, m.translation.z));
}
// 3D → 평면: 자리 x·y, 방향 = 몸 x 축을 바닥에 내린 방향 (초음파 5° 숙임·라이다 뒤집힘도 맞게)
Pose2 flat(const tf2::Transform& t) {
  const tf2::Vector3 ax = t.getBasis() * tf2::Vector3(1, 0, 0);
  return {t.getOrigin().x(), t.getOrigin().y(), std::atan2(ax.y(), ax.x())};
}

struct Series {
  std::vector<double> t;
  std::vector<Pose2> p;
  void add(double tt, const Pose2& pp) {
    if (!t.empty() && tt <= t.back()) return;
    t.push_back(tt);
    p.push_back(pp);
  }
  // 선형 보간. 범위 밖은 tol 초까지 끝 값, 그 밖은 없음
  double max_gap = 1.0;   // 이보다 긴 빈 곳은 끊긴 것으로
  std::optional<Pose2> at(double tt, double tol = 0.3) const {
    if (t.empty()) return std::nullopt;
    if (tt <= t.front()) return t.front() - tt <= tol ? std::optional<Pose2>(p.front()) : std::nullopt;
    if (tt >= t.back()) return tt - t.back() <= tol ? std::optional<Pose2>(p.back()) : std::nullopt;
    const size_t i = std::upper_bound(t.begin(), t.end(), tt) - t.begin();
    const double a = (tt - t[i - 1]) / (t[i] - t[i - 1]);
    if (t[i] - t[i - 1] > max_gap) return std::nullopt;   // 끊긴 구간
    const Pose2 &p0 = p[i - 1], &p1 = p[i];
    return Pose2{p0.x + a * (p1.x - p0.x), p0.y + a * (p1.y - p0.y),
                 p0.yaw + a * std::remainder(p1.yaw - p0.yaw, 2.0 * M_PI)};
  }
};

struct RangeMsg {
  double t;
  std::string frame;
  double r, fov, rmin, rmax;
};
struct ScanMsg {
  double t;
  std::string frame;
  float amin, inc, rmin, rmax;
  std::vector<float> r;
};

// Range 를 CDR 에서 직접 푼다: Jazzy 의 Range 에 variance 가 더해져 Humble(로봇) 녹화를 Jazzy 형식으로 못 읽음.
// 순서: stamp(int32, uint32) · frame_id(string) · radiation_type(uint8) · fov · min · max · range (float32)
bool parse_range(const rcutils_uint8_array_t& b, RangeMsg& out) {
  const uint8_t* d = b.buffer;
  const size_t n = b.buffer_length;
  if (n < 4) return false;
  const bool le = d[1] == 1;
  size_t o = 4;
  auto align = [&](size_t a) { o = (o - 4 + a - 1) / a * a + 4; };
  auto u32 = [&](uint32_t& v) {
    align(4);
    if (o + 4 > n) return false;
    v = le ? (d[o] | d[o + 1] << 8 | d[o + 2] << 16 | static_cast<uint32_t>(d[o + 3]) << 24)
           : (static_cast<uint32_t>(d[o]) << 24 | d[o + 1] << 16 | d[o + 2] << 8 | d[o + 3]);
    o += 4;
    return true;
  };
  auto f32 = [&](double& v) {
    uint32_t u;
    if (!u32(u)) return false;
    float f;
    std::memcpy(&f, &u, 4);
    v = f;
    return true;
  };
  uint32_t sec_, nsec, len;
  if (!u32(sec_) || !u32(nsec) || !u32(len) || o + len > n) return false;
  out.t = static_cast<int32_t>(sec_) + nsec * 1e-9;
  out.frame.assign(reinterpret_cast<const char*>(d + o), len ? len - 1 : 0);
  o += len;
  if (o + 1 > n) return false;
  ++o;   // radiation_type
  return f32(out.fov) && f32(out.rmin) && f32(out.rmax) && f32(out.r);
}

// map_server 형식 저장 지도(yaml + pgm P5): occupied_thresh 넘으면 100, free_thresh 밑이면 0, 그 사이 −1 (negate 0)
bool load_map_file(const std::string& yaml_path, Grid& g) {
  YAML::Node y;
  try {
    y = YAML::LoadFile(yaml_path);
  } catch (...) {
    return false;
  }
  std::string img = y["image"].as<std::string>();
  if (img.empty()) return false;
  if (img[0] != '/') img = yaml_path.substr(0, yaml_path.find_last_of('/') + 1) + img;
  const double occ = y["occupied_thresh"] ? y["occupied_thresh"].as<double>() : 0.65;
  const double fre = y["free_thresh"] ? y["free_thresh"].as<double>() : 0.25;
  const bool neg = y["negate"] && y["negate"].as<int>() != 0;
  std::ifstream f(img, std::ios::binary);
  std::string magic;
  f >> magic;
  if (magic != "P5") return false;
  auto next_int = [&]() {
    int v;
    while (f >> std::ws && f.peek() == '#') f.ignore(1 << 20, '\n');
    f >> v;
    return v;
  };
  const int w = next_int(), h = next_int(), maxv = next_int();
  f.get();
  std::vector<unsigned char> px(static_cast<size_t>(w) * h);
  f.read(reinterpret_cast<char*>(px.data()), px.size());
  if (!f || maxv <= 0 || maxv > 255) return false;
  g.width = w;
  g.height = h;
  g.resolution = y["resolution"].as<double>();
  g.origin_x = y["origin"][0].as<double>();
  g.origin_y = y["origin"][1].as<double>();
  g.origin_yaw = y["origin"][2].as<double>();
  g.data.assign(px.size(), -1);
  for (int r = 0; r < h; ++r)
    for (int c = 0; c < w; ++c) {
      const double v = px[static_cast<size_t>(r) * w + c] / static_cast<double>(maxv);
      const double p = neg ? v : 1.0 - v;
      g.data[static_cast<size_t>(h - 1 - r) * w + c] = p > occ ? 100 : (p < fre ? 0 : -1);   // pgm 은 위 행부터
    }
  return true;
}

// ---- 정답: 라이다 점-면 맞추기 --------------------------------------------------------------------
struct TruthFit {
  Pose2 pose;
  double ratio = 0.0, rms = 0.0;
};
TruthFit fit_scan(const DistField& f, const std::vector<std::pair<double, double>>& pts_base, Pose2 init, int iters) {
  Pose2 x = init;
  for (int it = 0; it < iters; ++it) {
    const double gate = it < 3 ? 0.3 : 0.12;
    double A[3][3] = {}, b[3] = {};
    const double c = std::cos(x.yaw), s = std::sin(x.yaw);
    int n = 0;
    for (const auto& [bx, by] : pts_base) {
      const double px = x.x + c * bx - s * by, py = x.y + s * bx + c * by;
      double gx, gy;
      const double e = f.at(px, py, &gx, &gy);
      if (std::fabs(e) > gate || std::hypot(gx, gy) < 0.5) continue;
      const double J[3] = {gx, gy, gx * (-(py - x.y)) + gy * (px - x.x)};
      const double w = std::fabs(e) < 0.05 ? 1.0 : 0.05 / std::fabs(e);
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) A[i][j] += w * J[i] * J[j];
        b[i] -= w * J[i] * e;
      }
      ++n;
    }
    if (n < 30) break;
    for (int i = 0; i < 3; ++i) A[i][i] += 1e-6;
    double d[3];
    if (!detail::solve3(A, b, d)) break;
    // 회전은 로봇 자리 둘레 → 자리 그대로, 방향만 (점 기준 야코비안이 자리 둘레라서)
    x.x += d[0];
    x.y += d[1];
    x.yaw += d[2];
  }
  std::vector<std::pair<double, double>> pm;
  pm.reserve(pts_base.size());
  const double c = std::cos(x.yaw), s = std::sin(x.yaw);
  for (const auto& [bx, by] : pts_base) pm.emplace_back(x.x + c * bx - s * by, x.y + s * bx + c * by);
  const ScanFit sf = scan_fit(f, pm, 0.10);
  return {x, sf.ratio, sf.rms};
}

// ---- 설정 ------------------------------------------------------------------------------------------
struct Cfg {
  TrackerParams tp;
  double echo_max_ratio = 0.95;
  double dist_cap = 1.0;
  double init_xy = 0.05, init_yaw = 0.03;
  double truth_min_ratio = 0.7;
  double truth_max_w = 0.3;   // rad/s
  SpinParams sp;
  double spin_stamp_offset = 0.09;   // s, 메아리 자세를 odom 의 이만큼 뒤 값으로 (smoke_mode.yaml spin_localize.stamp_offset)
};

void apply_kv(Cfg& c, const std::string& k, double v) {
  auto& w = c.tp.wp;
  auto& h = c.tp.hp;
  if (k == "wall.window") c.tp.window = v;
  else if (k == "wall.rate") c.tp.rate = v;
  else if (k == "wall.min_hits") c.tp.min_hits = static_cast<int>(v);
  else if (k == "wall.max_hits") c.tp.max_hits = static_cast<int>(v);
  else if (k == "wall.blend") c.tp.blend = v;
  else if (k == "wall.echo_max_ratio") c.echo_max_ratio = v;
  else if (k == "wall.dist_cap") c.dist_cap = v;
  else if (k == "wall.rays") w.rays = static_cast<int>(v);
  else if (k == "wall.max_range") w.max_range = v;
  else if (k == "wall.gate") w.gate = v;
  else if (k == "wall.sigma") w.sigma = v;
  else if (k == "wall.huber") w.huber = v;
  else if (k == "wall.min_normal") w.min_normal = v;
  else if (k == "wall.init_xy") c.init_xy = v;
  else if (k == "wall.init_yaw") c.init_yaw = v;
  else if (k == "wall.q_xy") c.tp.q_xy = v;
  else if (k == "wall.q_yaw") c.tp.q_yaw = v;
  else if (k == "wall.max_step_xy") w.max_step_xy = v;
  else if (k == "wall.max_step_yaw") w.max_step_yaw = v;
  else if (k == "wall.iterations") w.iterations = static_cast<int>(v);
  else if (k == "wall.health.enabled") h.enabled = v != 0.0;
  else if (k == "wall.health.stale_s") h.stale_s = v;
  else if (k == "wall.health.min_inlier_ratio") h.min_inlier_ratio = v;
  else if (k == "wall.health.max_rms") h.max_rms = v;
  else if (k == "wall.health.bad_ticks") h.bad_ticks = static_cast<int>(v);
  else if (k == "wall.health.good_ticks") h.good_ticks = static_cast<int>(v);
  else if (k == "wall.health.jump_window") h.jump_window = v;
  else if (k == "wall.health.max_shift_xy") h.max_shift_xy = v;
  else if (k == "wall.health.max_shift_yaw") h.max_shift_yaw = v;
  else if (k == "spin_localize.stamp_offset") c.spin_stamp_offset = v;
  else if (k == "spin_localize.search_xy") c.sp.search_xy = v;
  else if (k == "spin_localize.search_yaw") c.sp.search_yaw = v;
  else if (k == "spin_localize.coarse_xy") c.sp.coarse_xy = v;
  else if (k == "spin_localize.coarse_yaw") c.sp.coarse_yaw = v;
  else if (k == "spin_localize.fine_xy") c.sp.fine_xy = v;
  else if (k == "spin_localize.fine_yaw") c.sp.fine_yaw = v;
  else if (k == "spin_localize.arc_points") c.sp.arc_points = static_cast<int>(v);
  else if (k == "spin_localize.gate") c.sp.gate = v;
  else if (k == "spin_localize.inlier_dist") c.sp.inlier_dist = v;
  else if (k == "spin_localize.max_echoes") c.sp.max_echoes = static_cast<int>(v);
  else if (k == "spin_localize.min_echoes") c.sp.min_echoes = static_cast<int>(v);
  else if (k == "spin_localize.min_turn") c.sp.min_turn = v;
  else if (k == "spin_localize.min_ratio") c.sp.min_ratio = v;
  else if (k == "spin_localize.min_inlier") c.sp.min_inlier = v;
  else if (k == "spin_localize.alt_xy") c.sp.alt_xy = v;
  else if (k == "spin_localize.alt_yaw") c.sp.alt_yaw = v;
  else if (k == "spin_localize.global_yaw") c.sp.global_yaw = v;
  else if (k == "spin_localize.global_echoes") c.sp.global_echoes = static_cast<int>(v);
  else if (k == "spin_localize.global_depth") c.sp.global_depth = static_cast<int>(v);
  else if (k == "spin_localize.global_enum") c.sp.global_enum = v;
  else if (k == "spin_localize.global_keep") c.sp.global_keep = static_cast<int>(v);
  else if (k == "spin_localize.min_clear") c.sp.min_clear = v;
  else if (k == "spin_localize.free_margin") c.sp.free_margin = v;
  else if (k == "spin_localize.free_start") c.sp.free_start = v;
  else if (k.rfind("spin_localize.", 0) == 0) {   // 노드만 쓰는 값 (회전 속도·시간 등)
  } else if (k == "truth_min_ratio") c.truth_min_ratio = v;
  else if (k == "truth_max_w") c.truth_max_w = v;
  else std::fprintf(stderr, "모르는 키 (무시): %s\n", k.c_str());
}

void load_yaml(Cfg& c, const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node p = root["smoke_mode"]["ros__parameters"];
  if (!p) return;
  std::function<void(const YAML::Node&, const std::string&)> walk = [&](const YAML::Node& n, const std::string& pre) {
    for (const auto& kv : n) {
      const std::string k = pre.empty() ? kv.first.as<std::string>() : pre + "." + kv.first.as<std::string>();
      if (kv.second.IsMap()) walk(kv.second, k);
      else if (kv.second.IsScalar() && (k.rfind("wall.", 0) == 0 || k.rfind("spin_localize.", 0) == 0) &&
               k != "wall.range_topics") {
        const std::string s = kv.second.as<std::string>();
        if (s == "true" || s == "false") apply_kv(c, k, s == "true" ? 1.0 : 0.0);
        else {
          try {
            apply_kv(c, k, std::stod(s));
          } catch (...) {
          }
        }
      }
    }
  };
  walk(p, "");
}

double pct(std::vector<double> v, double q) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1) + 0.5))];
}

}  // namespace

int main(int argc, char** argv) {
  std::string bag, params, echo_csv, odom_source = "ekf", trace, truth_csv;
  std::vector<std::pair<std::string, double>> sets;
  int entries = 10;
  double duration = 60.0;
  bool sweep = false;
  bool entry_align = false;
  bool spin = false;                                // 제자리 회전 구간을 찾아 시작 자세 찾기 시험
  bool spin_global = false;                         // --spin-global: 지도 전체 찾기(spin_localize_global) — 사전 없이
  std::vector<std::pair<double, double>> spin_windows;   // --spin-window 로 준 구간 (s, 녹화 처음부터)   // 녹화의 map → odom 으로 진입 자세 고치기(노드와 같은 align_scan)를 10 s 마다 돌려 봄
  std::string map_file;       // 저장 지도(yaml, map_server 형식)를 녹화의 /map 대신 — 좌표가 달라도 첫 장에서 지도 전체를 훑어 맞춘다
  double map_before = -1.0;   // s (녹화 처음부터), 이 앞의 마지막 /map — 녹화 중 지도 초기화가 있으면 그 직전 지도
  std::vector<std::string> range_topics = {"/ultrasonic/front_left", "/ultrasonic/front_right"};
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--params" && i + 1 < argc) params = argv[++i];
    else if (k == "--set" && i + 1 < argc) {
      const std::string s = argv[++i];
      const auto e = s.find('=');
      if (e == std::string::npos) return 2;
      sets.emplace_back(s.substr(0, e), std::stod(s.substr(e + 1)));
    } else if (k == "--entries" && i + 1 < argc) entries = std::stoi(argv[++i]);
    else if (k == "--duration" && i + 1 < argc) duration = std::stod(argv[++i]);
    else if (k == "--echo-csv" && i + 1 < argc) echo_csv = argv[++i];
    else if (k == "--trace" && i + 1 < argc) trace = argv[++i];
    else if (k == "--truth-csv" && i + 1 < argc) truth_csv = argv[++i];
    else if (k == "--odom-source" && i + 1 < argc) odom_source = argv[++i];
    else if (k == "--sweep") sweep = true;
    else if (k == "--entry-align") entry_align = true;
    else if (k == "--spin") spin = true;
    else if (k == "--spin-global") spin = spin_global = true;
    else if (k == "--spin-window" && i + 1 < argc) {
      const std::string s = argv[++i];
      const auto c = s.find(',');
      if (c == std::string::npos) return 2;
      spin_windows.emplace_back(std::stod(s.substr(0, c)), std::stod(s.substr(c + 1)));
      spin = true;
    }
    else if (k == "--map-before" && i + 1 < argc) map_before = std::stod(argv[++i]);
    else if (k == "--map-file" && i + 1 < argc) map_file = argv[++i];
    else if (bag.empty()) bag = k;
    else return 2;
  }
  if (bag.empty() || (odom_source != "ekf" && odom_source != "wheel_imu")) {
    std::fprintf(stderr, "smoke_replay <녹화> [--params smoke_mode.yaml] [--set k=v] [--entries 10] [--duration 60] "
                         "[--echo-csv f] [--trace f] [--truth-csv f] [--odom-source ekf|wheel_imu] [--sweep] [--map-before s] "
                         "[--entry-align] [--map-file yaml] [--spin] [--spin-global] [--spin-window a,b]\n");
    return 2;
  }
  Cfg cfg;
  if (!params.empty()) load_yaml(cfg, params);
  for (const auto& [k, v] : sets) apply_kv(cfg, k, v);

  // ---- 녹화 읽기 ----
  rosbag2_cpp::Reader reader;
  reader.open(bag);
  rclcpp::Serialization<tf2_msgs::msg::TFMessage> s_tf;
  rclcpp::Serialization<sensor_msgs::msg::LaserScan> s_scan;
  rclcpp::Serialization<nav_msgs::msg::OccupancyGrid> s_map;
  rclcpp::Serialization<nav_msgs::msg::Odometry> s_odom;
  rclcpp::Serialization<sensor_msgs::msg::Imu> s_imu;
  Series carto, ekf;   // map → odom · odom → base_link
  std::map<std::string, std::pair<std::string, tf2::Transform>> statics;   // 자식 → (부모, 변환)
  std::vector<RangeMsg> ranges;
  std::vector<ScanMsg> scans;
  std::optional<nav_msgs::msg::OccupancyGrid> map;
  std::vector<std::pair<double, std::array<double, 2>>> wheel;   // t, (v, ω 바퀴)
  std::vector<std::pair<double, double>> gyro;                    // t, ωz
  double bag_t0 = -1.0;
  while (reader.has_next()) {
    auto bm = reader.read_next();
    const double rx = recv_ns(*bm) * 1e-9;
    if (bag_t0 < 0) bag_t0 = rx;
    rclcpp::SerializedMessage sm(*bm->serialized_data);
    const std::string& topic = bm->topic_name;
    if (topic == "/tf" || topic == "/tf_static") {
      tf2_msgs::msg::TFMessage m;
      s_tf.deserialize_message(&sm, &m);
      for (const auto& ts : m.transforms) {
        const double t = sec(ts.header.stamp);
        if (topic == "/tf_static") statics[ts.child_frame_id] = {ts.header.frame_id, to_tf(ts.transform)};
        else if (ts.header.frame_id == "map" && ts.child_frame_id == "odom") carto.add(t, flat(to_tf(ts.transform)));
        else if (ts.header.frame_id == "odom" && ts.child_frame_id == "base_link") ekf.add(t, flat(to_tf(ts.transform)));
      }
    } else if (std::find(range_topics.begin(), range_topics.end(), topic) != range_topics.end()) {
      RangeMsg m;
      if (parse_range(*bm->serialized_data, m)) ranges.push_back(m);
    } else if (topic == "/scan") {
      sensor_msgs::msg::LaserScan m;
      s_scan.deserialize_message(&sm, &m);
      scans.push_back({sec(m.header.stamp), m.header.frame_id, m.angle_min, m.angle_increment, m.range_min, m.range_max,
                       m.ranges});
    } else if (topic == "/map") {
      if (map_before >= 0.0 && rx - bag_t0 >= map_before) continue;
      nav_msgs::msg::OccupancyGrid m;
      s_map.deserialize_message(&sm, &m);
      map = m;
    } else if (topic == "/odom") {
      nav_msgs::msg::Odometry m;
      s_odom.deserialize_message(&sm, &m);
      wheel.push_back({sec(m.header.stamp), {m.twist.twist.linear.x, m.twist.twist.angular.z}});
    } else if (topic == "/imu") {
      sensor_msgs::msg::Imu m;
      s_imu.deserialize_message(&sm, &m);
      gyro.push_back({sec(m.header.stamp), m.angular_velocity.z});
    }
  }
  Grid g;
  if (!map_file.empty()) {
    if (!load_map_file(map_file, g)) {
      std::fprintf(stderr, "지도 파일을 못 읽음: %s\n", map_file.c_str());
      return 1;
    }
  } else if (map) {
    g.width = map->info.width;
    g.height = map->info.height;
    g.resolution = map->info.resolution;
    g.origin_x = map->info.origin.position.x;
    g.origin_y = map->info.origin.position.y;
    const auto& q = map->info.origin.orientation;
    g.origin_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    g.data.assign(map->data.begin(), map->data.end());
  }
  if (g.data.empty() || ekf.t.empty() || scans.empty()) {
    std::fprintf(stderr, "녹화에 /map · odom → base_link TF · /scan 이 있어야 함 (map %d, ekf %zu, scan %zu)\n", map ? 1 : 0,
                 ekf.t.size(), scans.size());
    return 1;
  }
  auto base_to = [&](const std::string& frame) -> std::optional<tf2::Transform> {
    tf2::Transform t = tf2::Transform::getIdentity();
    std::string f = frame;
    for (int d = 0; d < 10 && f != "base_link"; ++d) {
      const auto it = statics.find(f);
      if (it == statics.end()) return std::nullopt;
      t = it->second.second * t;
      f = it->second.first;
    }
    return f == "base_link" ? std::optional<tf2::Transform>(t) : std::nullopt;
  };

  // 바퀴 + IMU 다시 적분 (--odom-source wheel_imu): 자리 = 바퀴 v, 방향 = 자이로만 (ekf.yaml 2026-11-23 판과 같은 뜻)
  if (odom_source == "wheel_imu") {
    if (wheel.empty() || gyro.empty()) {
      std::fprintf(stderr, "wheel_imu: /odom · /imu 가 녹화에 없음\n");
      return 1;
    }
    Series s;
    Pose2 p = ekf.p.front();
    double t = std::max(wheel.front().first, gyro.front().first);
    size_t iw = 0, ig = 0;
    s.add(t, p);
    const double tend = std::min(wheel.back().first, gyro.back().first);
    while (t < tend) {
      const double tn = t + 0.01;
      while (iw + 1 < wheel.size() && wheel[iw + 1].first <= tn) ++iw;
      while (ig + 1 < gyro.size() && gyro[ig + 1].first <= tn) ++ig;
      const double v = wheel[iw].second[0], w = gyro[ig].second;
      p.yaw += w * 0.01;
      p.x += v * std::cos(p.yaw) * 0.01;
      p.y += v * std::sin(p.yaw) * 0.01;
      t = tn;
      s.add(t, p);
    }
    ekf = s;
  }

  const DistField dist = make_dist_field(g, cfg.dist_cap);
  const DistField dist_truth = make_dist_field(g, 1.0);

  // ---- 정답 ----
  const auto laser_tf = base_to(scans.front().frame);
  if (!laser_tf) {
    std::fprintf(stderr, "base_link → %s 고정 TF 없음\n", scans.front().frame.c_str());
    return 1;
  }
  // 정답 map → odom 은 천천히 바뀌므로(바퀴 + IMU 오차만큼) 장 사이를 max_gap 까지 이어 붙인다.
  // 빨리 돌 때(|ω| > truth_max_w)의 장은 안 씀 — 라이다 한 장(0.1 s) 동안 몸이 돌아 스캔이 휜다(1.5 rad/s 면 8.6°)
  Series truth_mo;
  truth_mo.max_gap = 5.0;
  int n_ok = 0, n_bad = 0;
  std::optional<Pose2> prev_corr;
  std::vector<double> carto_dyaw;
  for (const auto& s : scans) {
    const auto ob = ekf.at(s.t, 0.1);
    const auto ob2 = ekf.at(s.t + 0.1, 0.1);
    if (!ob || !ob2) continue;
    if (std::fabs(std::remainder(ob2->yaw - ob->yaw, 2 * M_PI)) / 0.1 > cfg.truth_max_w) continue;
    std::vector<std::pair<double, double>> pts;
    for (size_t i = 0; i < s.r.size(); ++i) {
      const double d = s.r[i];
      if (!std::isfinite(d) || d < s.rmin || d > std::min<double>(s.rmax, 8.0)) continue;
      const double a = s.amin + i * s.inc;
      const tf2::Vector3 p = *laser_tf * tf2::Vector3(d * std::cos(a), d * std::sin(a), 0.0);
      pts.emplace_back(p.x(), p.y());
    }
    if (pts.size() < 50) continue;   // 라이다가 반사를 못 받는 빔(0)이 많은 곳(11-25 저녁 녹화: 유효 빔 중앙 115 개)도 쓰게
    // 시작: 앞 장 정답 고침(천천히 바뀜) — 없으면 Cartographer. 둘 다 해 보고 나은 것
    std::vector<Pose2> inits;
    if (prev_corr) inits.push_back(compose(*prev_corr, *ob));
    if (const auto mo = carto.at(s.t, 0.5)) inits.push_back(compose(*mo, *ob));
    TruthFit best;
    for (const auto& i0 : inits) {
      const TruthFit f = fit_scan(dist_truth, pts, i0, 8);
      if (f.ratio > best.ratio) best = f;
    }
    // 아직 못 잡았으면(녹화의 map → odom 이 크게 틀림 — 연기 모드 녹화) 둘레를 훑어 시작점을 찾는다: ±1 m · ±30°
    if (!prev_corr && best.ratio < cfg.truth_min_ratio && !inits.empty()) {
      const Pose2 c0 = inits.back();
      int best_n = -1;
      Pose2 best_p = c0;
      for (int ia = -10; ia <= 10; ++ia)
        for (int ix = -10; ix <= 10; ++ix)
          for (int iy = -10; iy <= 10; ++iy) {
            const Pose2 q{c0.x + 0.1 * ix, c0.y + 0.1 * iy, c0.yaw + ia * 3.0 * M_PI / 180};
            const double c = std::cos(q.yaw), sn = std::sin(q.yaw);
            int n = 0;
            for (size_t k = 0; k < pts.size(); k += 3) {
              const double d = dist_truth.at(q.x + c * pts[k].first - sn * pts[k].second, q.y + sn * pts[k].first + c * pts[k].second);
              n += std::fabs(d) < 0.1;
            }
            if (n > best_n) {
              best_n = n;
              best_p = q;
            }
          }
      const TruthFit f = fit_scan(dist_truth, pts, best_p, 10);
      if (f.ratio > best.ratio) best = f;
    }
    // 다른 좌표의 저장 지도(--map-file)면 아직 못 잡은 동안 20 장마다 지도 전체를 훑는다: 0.15 m · 4°
    if (!map_file.empty() && !prev_corr && best.ratio < cfg.truth_min_ratio && (n_bad % 20) == 0) {
      int best_n = -1;
      Pose2 best_p;
      for (int ia = 0; ia < 90; ++ia) {
        const double yaw = ia * 4.0 * M_PI / 180, c = std::cos(yaw), sn = std::sin(yaw);
        for (double gx = 0; gx < g.width * g.resolution; gx += 0.15)
          for (double gy = 0; gy < g.height * g.resolution; gy += 0.15) {
            const double qx = g.origin_x + gx, qy = g.origin_y + gy;
            if (cell_index(g, qx, qy) < 0 || g.data[cell_index(g, qx, qy)] != 0) continue;   // 빈 칸에만 선다
            int n = 0;
            for (size_t k = 0; k < pts.size(); k += 3)
              n += std::fabs(dist_truth.at(qx + c * pts[k].first - sn * pts[k].second, qy + sn * pts[k].first + c * pts[k].second)) < 0.1;
            if (n > best_n) {
              best_n = n;
              best_p = {qx, qy, yaw};
            }
          }
      }
      const TruthFit f = fit_scan(dist_truth, pts, best_p, 12);
      if (f.ratio > best.ratio) best = f;
    }
    if (best.ratio >= cfg.truth_min_ratio && best.rms <= 0.05) {
      const Pose2 corr = compose(best.pose, inverse(*ob));
      truth_mo.add(s.t, corr);
      prev_corr = corr;
      ++n_ok;
      if (const auto mo = carto.at(s.t, 0.5)) carto_dyaw.push_back(std::fabs(std::remainder(mo->yaw - corr.yaw, 2 * M_PI)));
    } else {
      ++n_bad;
    }
  }
  const double t_begin = scans.front().t, t_end = scans.back().t;
  std::printf("녹화 %.1f s · 지도 %d × %d (%.2f m) · 초음파 %zu · 스캔 %zu · 오도메트리 %s\n", t_end - t_begin, g.width,
              g.height, g.resolution, ranges.size(), scans.size(), odom_source.c_str());
  std::printf("정답(라이다 ↔ 끝 지도): %d 장 맞음 · %d 장 못 맞춤. Cartographer 와 방향 차 중앙 %.1f° · 95 %% %.1f°\n", n_ok,
              n_bad, pct(carto_dyaw, 0.5) * 180 / M_PI, pct(carto_dyaw, 0.95) * 180 / M_PI);
  if (n_ok < 10) return 1;
  // 녹화에 든 map → odom (평상시 = Cartographer·AMCL, 연기 모드 녹화면 = 그때 연기 모드 추정)이 정답과 얼마나 달랐나 — 10 s 마다
  // (--map-file 이면 좌표가 달라 못 견줌)
  if (map_file.empty()) {
    std::vector<double> exy, eyaw;
    std::printf("녹화의 map → odom 대 정답 (10 s 마다, 자리 m · 방향 °):");
    double next = truth_mo.t.front();
    for (size_t i = 0; i < truth_mo.t.size(); ++i) {
      const double t = truth_mo.t[i];
      const auto mo = carto.at(t, 0.5);
      const auto ob = ekf.at(t, 0.1);
      if (!mo || !ob) continue;
      const Pose2 a = compose(*mo, *ob), b = compose(truth_mo.p[i], *ob);
      exy.push_back(std::hypot(a.x - b.x, a.y - b.y));
      eyaw.push_back(std::fabs(std::remainder(a.yaw - b.yaw, 2 * M_PI)) * 180 / M_PI);
      if (t >= next) {
        std::printf(" %.0fs:%.2f/%.1f", t - t_begin, exy.back(), eyaw.back());
        next = t + 10.0;
      }
    }
    std::printf("\n  평균 %.3f m · %.1f° | 95 %% %.3f m · %.1f° | 최대 %.3f m · %.1f°\n", pct(exy, 0.5), pct(eyaw, 0.5),
                pct(exy, 0.95), pct(eyaw, 0.95), exy.empty() ? NAN : *std::max_element(exy.begin(), exy.end()),
                eyaw.empty() ? NAN : *std::max_element(eyaw.begin(), eyaw.end()));
  }
  if (!truth_csv.empty()) {   // 정답 map → odom 과 그때 odom → base (방향 배율·치우침 맞추기용)
    FILE* f = std::fopen(truth_csv.c_str(), "w");
    std::fprintf(f, "t,mo_x,mo_y,mo_yaw,ob_x,ob_y,ob_yaw\n");
    for (size_t i = 0; i < truth_mo.t.size(); ++i) {
      const auto ob = ekf.at(truth_mo.t[i], 0.1);
      if (ob)
        std::fprintf(f, "%.3f,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f\n", truth_mo.t[i] - t_begin, truth_mo.p[i].x, truth_mo.p[i].y,
                     truth_mo.p[i].yaw, ob->x, ob->y, ob->yaw);
    }
    std::fclose(f);
  }
  auto truth_base = [&](double t) -> std::optional<Pose2> {
    const auto mo = truth_mo.at(t, 0.15);
    const auto ob = ekf.at(t, 0.1);
    if (!mo || !ob) return std::nullopt;
    return compose(*mo, *ob);
  };

  // ---- 진입 자세 고치기 시험 (--entry-align) ----
  // 녹화의 map → odom(평상시 AMCL · 연기 모드 추정)으로 스캔을 지도에 놓고, 노드와 같은 값(entry_check.align_* 기본)으로 맞춘다.
  // 고친 자세를 정답(라이다 맞춤, 있으면)과 견준다. 이미 맞는 자세(비율 ≥ 0.6)는 노드에선 고치지 않지만 여기선 얼마나 옮기는지도 봄
  if (entry_align) {
    EntryCheckParams ep;
    std::printf("진입 자세 고치기 시험 (±%.1f m · ±%.0f°):\n", ep.align_xy, ep.align_yaw * 180 / M_PI);
    double next = t_begin;
    for (const auto& s : scans) {
      if (s.t < next) continue;
      const auto mo = carto.at(s.t, 0.5);
      const auto ob = ekf.at(s.t, 0.1);
      if (!mo || !ob) continue;
      next = s.t + 10.0;
      const Pose2 mb = compose(*mo, *ob);
      std::vector<std::pair<double, double>> all;
      for (size_t i = 0; i < s.r.size(); ++i) {
        const double d = s.r[i];
        if (!std::isfinite(d) || d < s.rmin || d > std::min<double>(s.rmax, ep.range_max)) continue;
        const double a = s.amin + i * s.inc;
        const tf2::Vector3 p = *laser_tf * tf2::Vector3(d * std::cos(a), d * std::sin(a), 0.0);
        all.emplace_back(mb.x + std::cos(mb.yaw) * p.x() - std::sin(mb.yaw) * p.y(),
                         mb.y + std::sin(mb.yaw) * p.x() + std::cos(mb.yaw) * p.y());
      }
      const size_t n = all.size(), keep = std::min(n, static_cast<size_t>(ep.max_points));
      std::vector<std::pair<double, double>> pts;
      for (size_t i = 0; i < keep; ++i) pts.push_back(all[i * n / keep]);
      const ScanFit before = scan_fit(dist_truth, pts, ep.inlier_dist);
      const Align a = align_scan(dist_truth, pts, mb.x, mb.y, ep.align_xy, ep.align_yaw, ep.align_step_xy, ep.align_step_yaw,
                                 ep.inlier_dist);
      const bool take = before.ratio < ep.min_inlier_ratio && a.fit.ratio >= ep.min_inlier_ratio && a.fit.rms <= ep.max_rms &&
                        a.fit.ratio - before.ratio >= ep.align_min_gain;
      std::printf("  %5.1f s: 맞음 %.0f → %.0f %% · %.2f m · %+.1f° 옮김 %s", s.t - t_begin, 100 * before.ratio, 100 * a.fit.ratio,
                  std::hypot(a.dx, a.dy), a.dyaw * 180 / M_PI, take ? "→ 고침" : (before.ratio >= ep.min_inlier_ratio ? "(이미 맞음)" : "(못 고침)"));
      if (const auto tb = truth_base(s.t)) {
        double qx, qy;
        align_apply(mb.x, mb.y, a.dx, a.dy, a.dyaw, mb.x, mb.y, qx, qy);
        std::printf(" | 정답과: 전 %.2f m · %.1f° → 후 %.2f m · %.1f°", std::hypot(mb.x - tb->x, mb.y - tb->y),
                    std::fabs(std::remainder(mb.yaw - tb->yaw, 2 * M_PI)) * 180 / M_PI, std::hypot(qx - tb->x, qy - tb->y),
                    std::fabs(std::remainder(mb.yaw + a.dyaw - tb->yaw, 2 * M_PI)) * 180 / M_PI);
      }
      std::printf("\n");
    }
  }

  // ---- 메아리 분석 ----
  std::map<std::string, Pose2> sensor_base;
  for (const auto& r : ranges)
    if (!sensor_base.count(r.frame)) {
      const auto t = base_to(r.frame);
      if (t) sensor_base[r.frame] = flat(*t);
    }
  for (const auto& [f, p] : sensor_base)
    std::printf("장착 %s: (%.3f, %.3f) %.1f°\n", f.c_str(), p.x, p.y, p.yaw * 180 / M_PI);

  // ---- 제자리 한 바퀴 시작 자세 찾기 시험 (--spin) ----
  // 구간: --spin-window 로 준 것, 없으면 바퀴 + IMU 에서 제자리 회전(|ω| > 0.25 rad/s · 이동 < 0.05 m/s, 0.6 s 안 끊김은 이어 붙임,
  // 180° 넘게)을 찾는다. 구간 시작의 정답 자세를 정해 둔 만큼 틀어 놓고(노드가 받는 "틀린 사전") spin_localize 로 다시 찾는다.
  if (spin) {
    std::vector<std::pair<double, double>> wins;
    for (const auto& [a, b] : spin_windows) wins.emplace_back(t_begin + a, t_begin + b);
    if (wins.empty()) {
      double s0 = -1, last = -1;
      for (size_t i = 1; i < ekf.t.size(); ++i) {
        const double dt = ekf.t[i] - ekf.t[i - 1];
        if (dt <= 0 || dt > 0.5) continue;
        const double w = std::fabs(std::remainder(ekf.p[i].yaw - ekf.p[i - 1].yaw, 2 * M_PI)) / dt;
        const double v = std::hypot(ekf.p[i].x - ekf.p[i - 1].x, ekf.p[i].y - ekf.p[i - 1].y) / dt;
        if (w > 0.25 && v < 0.05) {
          if (s0 < 0 || ekf.t[i] - last > 1.5) {
            if (s0 >= 0) wins.emplace_back(s0, last);
            s0 = ekf.t[i - 1];
          }
          last = ekf.t[i];
        }
      }
      if (s0 >= 0) wins.emplace_back(s0, last);
    }
    // 틀기 (자리 m 동쪽 · 북쪽, 방향 °) — 0 과 노드가 실제로 만난 크기(11-27: 0.3 ~ 1.3 m · 20 ~ 38°)까지
    std::vector<std::array<double, 3>> perturb = {{0, 0, 0},       {0.3, 0, 10},     {0, -0.3, -10},  {0.6, 0.3, 20},
                                                        {-0.5, -0.5, -20}, {1.0, 0, 30},   {0, 1.0, -30},   {-0.8, 0.6, 40},
                                                        {0.7, -0.9, -40}, {1.2, 0.5, 0},   {0, 0, 40},      {-1.0, -0.8, 15}};
    // 지도 전체 찾기는 사전과 상관없어야 한다 — 방 반대편 · 뒤돌아선 사전도 본다
    if (spin_global) perturb.insert(perturb.end(), {{3.0, -2.0, 120}, {-2.0, 4.0, 180}, {5.0, 0.0, -90}, {-4.0, -3.0, -150}});
    char range_txt[64];
    std::snprintf(range_txt, sizeof(range_txt), "±%.1f m · ±%.0f°", cfg.sp.search_xy, cfg.sp.search_yaw * 180 / M_PI);
    std::printf("제자리 한 바퀴 시험 (시각 밀기 %.2f s, 찾는 범위 %s, 받아들임 2 등/1 등 ≥ %.2f · 맞음 ≥ %.0f %%):\n",
                cfg.spin_stamp_offset, spin_global ? "지도 전체 · 모든 방향" : range_txt, cfg.sp.min_ratio,
                100 * cfg.sp.min_inlier);
    int n_try = 0, n_acc = 0, n_acc_ok = 0, n_acc_bad = 0, n_ok_rej = 0;
    for (const auto& [t0, t1] : wins) {
      double turned = 0.0, moved = 0.0;
      std::optional<Pose2> prev;
      for (size_t i = 0; i < ekf.t.size(); ++i) {
        if (ekf.t[i] < t0 || ekf.t[i] > t1) continue;
        if (prev) {
          turned += std::fabs(std::remainder(ekf.p[i].yaw - prev->yaw, 2 * M_PI));
          moved += std::hypot(ekf.p[i].x - prev->x, ekf.p[i].y - prev->y);
        }
        prev = ekf.p[i];
      }
      // 시작 정답: 돌 땐 라이다 맞춤이 자주 빠지므로(truth_max_w) 구간 앞뒤 3 s 안 가장 가까운 정답 map → odom 을 쓴다 — 제자리 회전 동안 odom 은 거의 안 밀림
      std::optional<Pose2> tb;
      const auto ob0 = ekf.at(t0, 0.1);
      {
        double best_dt = 3.0;
        for (size_t i = 0; i < truth_mo.t.size(); ++i) {
          const double tt = truth_mo.t[i];
          const double dt = tt < t0 ? t0 - tt : (tt > t1 ? tt - t1 : 0.0);
          if (dt <= best_dt && ob0) {
            best_dt = dt;
            tb = compose(truth_mo.p[i], *ob0);
          }
        }
      }
      if (turned < 1.5) continue;   // 90° 도 안 돈 구간은 안 봄
      std::printf("  구간 %.1f ~ %.1f s: 회전 %.0f° · %.0f°/s · odom 이동 %.2f m", t0 - t_begin, t1 - t_begin, turned * 180 / M_PI,
                  turned * 180 / M_PI / std::max(0.1, t1 - t0), moved);
      if (!tb || !ob0) {
        std::printf(" — 시작 정답 없음, 건너뜀\n");
        continue;
      }
      // odom 좌표 센서 자세 (메아리 시각 + 밀기)
      struct OdomEcho {
        Pose2 s;
        double r, fov;
      };
      std::vector<OdomEcho> oe;
      for (const auto& r : ranges) {
        if (r.t < t0 || r.t > t1 || !std::isfinite(r.r) || r.r <= r.rmin || r.r >= cfg.echo_max_ratio * r.rmax) continue;
        const auto it = sensor_base.find(r.frame);
        const auto ob = ekf.at(r.t + cfg.spin_stamp_offset, 0.1);
        if (it == sensor_base.end() || !ob) continue;
        oe.push_back({compose(*ob, it->second), r.r, r.fov});
      }
      std::printf(" · 메아리 %zu 개\n", oe.size());
      for (const auto& d : perturb) {
        // 틀린 사전: 정답 로봇 자세를 자리 그대로 둘레로 돌리고 옮김 → map → odom
        const Pose2 wrong{tb->x + d[0], tb->y + d[1], tb->yaw + d[2] * M_PI / 180};
        const Pose2 mo = compose(wrong, inverse(*ob0));
        std::vector<SonarHit> hits;
        hits.reserve(oe.size());
        for (const auto& e : oe) {
          const Pose2 m = compose(mo, e.s);
          hits.push_back({m.x, m.y, m.yaw, e.r, e.fov});
        }
        const auto c0 = std::chrono::steady_clock::now();
        const SpinResult r = spin_global ? spin_localize_global(dist, g, hits, wrong.x, wrong.y, turned, cfg.sp)
                                         : spin_localize(dist, g, hits, wrong.x, wrong.y, turned, cfg.sp);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
        // 정답 자세의 같은 비용 (찾은 답이 정답보다 지도에 더 잘 맞으면 메아리만으로는 못 가림)
        double truth_cost = 0.0, truth_in = 0.0;
        {
          const detail::SpinArc arc = detail::spin_arcs(hits, wrong.x, wrong.y, std::max(1, cfg.sp.arc_points));   // 받아들임 판정과 같은 비용 (빈 곳 증거 없음)
          std::vector<double> md;
          detail::spin_min_dist(dist, arc, std::max(1, cfg.sp.arc_points), wrong.x, wrong.y, tb->x - wrong.x, tb->y - wrong.y,
                                tb->yaw - wrong.yaw, md);
          truth_cost = detail::spin_cost(md, cfg.sp.gate);
          for (double v : md) truth_in += v <= cfg.sp.inlier_dist ? 1.0 / md.size() : 0.0;
        }
        const double ex = wrong.x + r.dx - tb->x, ey = wrong.y + r.dy - tb->y;
        const double eyaw = std::remainder(wrong.yaw + r.dyaw - tb->yaw, 2 * M_PI) * 180 / M_PI;
        const bool good = std::hypot(ex, ey) <= 0.10 && std::fabs(eyaw) <= 3.0;
        ++n_try;
        if (r.accepted) {
          ++n_acc;
          (good ? n_acc_ok : n_acc_bad) += 1;
        } else if (good) {
          ++n_ok_rej;
        }
        std::printf("    틀어서 %.2f m · %+3.0f° → 찾음 %.2f m · %+5.1f° %s | 2 등/1 등 %.2f · 맞음 %.0f %% · 골 %d · 비용 %.4f (정답 %.4f · 맞음 %.0f %%) · %.0f ms · %s\n",
                    std::hypot(d[0], d[1]), d[2], std::hypot(ex, ey), eyaw, good ? "✅" : "❌", r.ratio, 100 * r.inlier, r.basins, r.cost, truth_cost, 100 * truth_in, ms,
                    r.accepted ? "받아들임" : ("안 받아들임: " + r.why).c_str());
      }
    }
    std::printf("  모두 %d 번: 받아들임 %d (그중 정답 0.10 m · 3° 안 %d · 밖 %d) · 맞았는데 안 받아들임 %d\n", n_try, n_acc, n_acc_ok,
                n_acc_bad, n_ok_rej);
  }

  struct EchoStat {
    int n = 0, ok = 0, short_ = 0, long_ = 0, unseen = 0;
  };
  auto echo_stats = [&](double dt, double dyaw_mount, double fov_scale, std::vector<double>* diffs, FILE* csv) {
    std::map<std::string, EchoStat> st;
    for (const auto& r : ranges) {
      if (!std::isfinite(r.r) || r.r <= r.rmin || r.r >= cfg.echo_max_ratio * r.rmax) continue;
      const auto it = sensor_base.find(r.frame);
      if (it == sensor_base.end()) continue;
      const auto mb = truth_base(r.t + dt);
      if (!mb) continue;
      Pose2 sb = it->second;
      sb.yaw += (sb.y > 0 ? 1 : -1) * dyaw_mount;   // 바깥쪽 +
      const Pose2 ms = compose(*mb, sb);
      const double fov = r.fov * fov_scale;
      const double r_exp = expected_range(g, ms.x, ms.y, ms.yaw, fov, cfg.tp.wp.rays, 4.0);
      auto& e = st[r.frame];
      ++e.n;
      const double d = r.r - r_exp;
      if (!std::isfinite(r_exp)) ++e.unseen;
      else if (std::fabs(d) <= cfg.tp.wp.gate) ++e.ok;
      else if (d < 0) ++e.short_;
      else ++e.long_;
      if (diffs && std::isfinite(r_exp)) diffs->push_back(d);
      if (csv) {
        // 정답 자세에서 메아리를 보는 방향과 가장 가까운 벽 면 사이 각 (입사각)
        double gx = 0, gy = 0;
        const double px = ms.x + r.r * std::cos(ms.yaw), py = ms.y + r.r * std::sin(ms.yaw);
        dist_truth.at(px, py, &gx, &gy);
        const double inc = std::hypot(gx, gy) > 0.5 ? std::acos(std::min(1.0, std::fabs(gx * std::cos(ms.yaw) + gy * std::sin(ms.yaw)) /
                                                                             std::hypot(gx, gy)))
                                                    : NAN;
        std::fprintf(csv, "%.3f,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f\n", r.t - t_begin, r.frame.c_str(), r.r, r_exp, ms.x, ms.y,
                     ms.yaw, inc * 180 / M_PI);
      }
    }
    return st;
  };
  {
    FILE* csv = echo_csv.empty() ? nullptr : std::fopen(echo_csv.c_str(), "w");
    if (csv) std::fprintf(csv, "t,frame,r,r_exp,sx,sy,syaw,incidence_deg\n");
    std::vector<double> diffs;
    const auto st = echo_stats(0.0, 0.0, 1.0, &diffs, csv);
    if (csv) std::fclose(csv);
    std::printf("메아리 (정답 자세, gate %.2f m): \n", cfg.tp.wp.gate);
    for (const auto& [f, e] : st)
      std::printf("  %s: %d 개 — 맞음 %.0f %% · 짧음(지도에 없는 것) %.0f %% · 긺 %.0f %% · 지도로는 안 보임 %.0f %%\n",
                  f.c_str(), e.n, 100.0 * e.ok / std::max(1, e.n), 100.0 * e.short_ / std::max(1, e.n),
                  100.0 * e.long_ / std::max(1, e.n), 100.0 * e.unseen / std::max(1, e.n));
    std::printf("  잰 − 보여야 할 거리: 5 %% %.2f · 25 %% %.2f · 중앙 %.3f · 75 %% %.2f · 95 %% %.2f m\n", pct(diffs, 0.05),
                pct(diffs, 0.25), pct(diffs, 0.5), pct(diffs, 0.75), pct(diffs, 0.95));
  }
  if (sweep) {
    auto ok_ratio = [](const std::map<std::string, EchoStat>& st) {
      int n = 0, ok = 0;
      for (const auto& [f, e] : st) {
        n += e.n;
        ok += e.ok;
      }
      return n ? static_cast<double>(ok) / n : 0.0;
    };
    std::printf("훑기 — 메아리 시각 밀기 (s):");
    for (double dt : {-0.4, -0.3, -0.2, -0.1, -0.05, 0.0, 0.05, 0.1, 0.2})
      std::printf(" %+.2f→%.2f", dt, ok_ratio(echo_stats(dt, 0, 1, nullptr, nullptr)));
    std::printf("\n훑기 — 장착 방향 바깥쪽 (°):");
    for (double dy : {-10.0, -5.0, -2.5, 0.0, 2.5, 5.0, 10.0, 15.0})
      std::printf(" %+.1f→%.2f", dy, ok_ratio(echo_stats(0, dy * M_PI / 180, 1, nullptr, nullptr)));
    std::printf("\n훑기 — 원뿔 폭 배:");
    for (double fs : {0.5, 0.75, 1.0, 1.5, 2.0, 3.0})
      std::printf(" %.2f→%.2f", fs, ok_ratio(echo_stats(0, 0, fs, nullptr, nullptr)));
    std::printf("\n");
  }

  // ---- 연기 모드 흉내 ----
  // 들어갈 시각: 정답이 있고 다음 duration 동안 움직이는(바퀴 이동 > 2 m) 시각을 고르게
  std::vector<double> starts;
  for (double t0 = t_begin + 5.0; t0 + duration <= t_end; t0 += 1.0) {
    if (!truth_base(t0)) continue;
    const auto a = ekf.at(t0), b = ekf.at(t0 + duration);
    if (!a || !b) continue;
    double moved = 0;
    for (double t = t0; t + 0.5 <= t0 + duration; t += 0.5) {
      const auto p = ekf.at(t), q = ekf.at(t + 0.5);
      if (p && q) moved += std::hypot(q->x - p->x, q->y - p->y);
    }
    if (moved > 2.0) starts.push_back(t0);
  }
  if (starts.empty()) {
    std::printf("연기 모드 흉내: 움직이는 %.0f s 구간이 없음\n", duration);
    return 0;
  }
  std::vector<double> chosen;
  for (int i = 0; i < entries; ++i) chosen.push_back(starts[i * starts.size() / entries]);
  chosen.erase(std::unique(chosen.begin(), chosen.end()), chosen.end());

  FILE* tr = trace.empty() ? nullptr : std::fopen(trace.c_str(), "w");
  if (tr) std::fprintf(tr, "entry,t,mode,ex,ey,eyaw,fallback,applied,collected,used,rms0,rms,dx,dy,dyaw,reason,sig_xy,sig_yaw,dist,turn\n");
  struct Agg {
    std::vector<double> mean_xy, end_xy, max_xy, mean_yaw, end_yaw;
    int tried = 0, applied = 0, falls = 0;
    double fall_time = 0, total = 0;
  } agg[2];
  const char* names[2] = {"hold", "wall"};
  // 메아리 ← 녹화 순서 (시각순 정렬)
  std::vector<size_t> ord(ranges.size());
  for (size_t i = 0; i < ord.size(); ++i) ord[i] = i;
  std::sort(ord.begin(), ord.end(), [&](size_t a, size_t b) { return ranges[a].t < ranges[b].t; });
  for (size_t ei = 0; ei < chosen.size(); ++ei) {
    const double t0 = chosen[ei];
    for (int mode = 0; mode < 2; ++mode) {
      Pose2 mo = *truth_mo.at(t0, 0.15);
      WallTracker wt(cfg.tp);
      wt.set_map(&g, &dist);
      wt.reset(cfg.init_xy, cfg.init_yaw, *ekf.at(t0));
      size_t ri = std::lower_bound(ord.begin(), ord.end(), t0, [&](size_t i, double t) { return ranges[i].t < t; }) -
                  ord.begin();
      double last_rx = -1e9;
      std::vector<double> exy, eyaw;
      double emax = 0;
      bool was_fb = false;
      double fb_since = 0;
      Agg& A = agg[mode];
      TrackerTick last{};
      double dist_m = 0.0, turn_rad = 0.0;   // 들어간 뒤 바퀴 + IMU 로 잰 이동·회전 (노드 화면 불확실성 식과 같은 양)
      std::optional<Pose2> prev_ob = ekf.at(t0, 0.1);
      for (double t = t0 + 0.5; t <= t0 + duration + 1e-9; t += 1.0 / cfg.tp.rate) {
        while (ri < ord.size() && ranges[ord[ri]].t <= t) {
          const auto& r = ranges[ord[ri++]];
          last_rx = r.t;
          if (mode == 0 || !std::isfinite(r.r) || r.r <= r.rmin || r.r >= cfg.echo_max_ratio * r.rmax) continue;
          const auto it = sensor_base.find(r.frame);
          const auto ob = ekf.at(r.t, 0.3);
          if (it == sensor_base.end() || !ob) continue;
          wt.add_echo(r.t, compose(*ob, it->second), r.r, r.fov);
        }
        bool applied = false;
        if (mode == 1) {
          const auto k = wt.tick(t, t - last_rx <= cfg.tp.hp.stale_s, ekf.at(t, 0.1), mo);
          last = k;
          if (k.ran) ++A.tried;
          applied = k.verdict.apply;
          if (applied) ++A.applied;
          const bool fb = wt.health().fallback();
          if (fb && !was_fb) {
            ++A.falls;
            fb_since = t;
          }
          if (!fb && was_fb) A.fall_time += t - fb_since;
          was_fb = fb;
        }
        const auto tb = truth_base(t);
        const auto ob = ekf.at(t, 0.1);
        if (!tb || !ob) continue;
        const Pose2 est = compose(mo, *ob);
        const double ex = est.x - tb->x, ey = est.y - tb->y, ea = std::remainder(est.yaw - tb->yaw, 2 * M_PI);
        exy.push_back(std::hypot(ex, ey));
        eyaw.push_back(std::fabs(ea));
        emax = std::max(emax, exy.back());
        if (prev_ob) {
          const Pose2 d = compose(inverse(*prev_ob), *ob);
          dist_m += std::hypot(d.x, d.y);
          turn_rad += std::fabs(d.yaw);
        }
        prev_ob = *ob;
        // 지금 불확실성(노드가 화면·추정 자세에 쓰는 값과 같은 predicted_cov) — 실제 오차를 몇 배로 덮나 재려고
        const auto Pc = wt.predicted_cov(*ob, mo.yaw);
        const double sig_xy = std::sqrt(std::max(Pc[0], Pc[4])), sig_yaw = std::sqrt(Pc[8]);
        if (tr)
          std::fprintf(tr, "%zu,%.2f,%s,%.3f,%.3f,%.4f,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%d,%.4f,%.5f,%.3f,%.3f\n", ei, t - t0, names[mode], ex, ey,
                       ea, mode == 1 && wt.health().fallback() ? 1 : 0, applied ? 1 : 0, last.tick.collected, last.tick.used,
                       last.tick.rms0, last.tick.rms, last.m.dx, last.m.dy, last.m.dyaw,
                       static_cast<int>(wt.health().reason()), sig_xy, sig_yaw, dist_m, turn_rad);
      }
      if (was_fb) A.fall_time += t0 + duration - fb_since;
      A.total += duration;
      if (exy.empty()) continue;
      double sxy = 0, syaw = 0;
      for (double v : exy) sxy += v;
      for (double v : eyaw) syaw += v;
      A.mean_xy.push_back(sxy / exy.size());
      A.mean_yaw.push_back(syaw / eyaw.size());
      A.end_xy.push_back(exy.back());
      A.end_yaw.push_back(eyaw.back());
      A.max_xy.push_back(emax);
    }
  }
  if (tr) std::fclose(tr);
  auto mean = [](const std::vector<double>& v) {
    double s = 0;
    for (double x : v) s += x;
    return v.empty() ? NAN : s / v.size();
  };
  std::printf("연기 모드 흉내: 들어가기 %zu 번 × %.0f s\n", chosen.size(), duration);
  for (int m = 0; m < 2; ++m) {
    const Agg& A = agg[m];
    std::printf("  %s: 자리 오차 평균 %.3f · 끝 %.3f (가장 나쁜 판 %.3f) · 최대 평균 %.3f m | 방향 오차 평균 %.1f° · 끝 %.1f°",
                names[m], mean(A.mean_xy), mean(A.end_xy), A.end_xy.empty() ? NAN : *std::max_element(A.end_xy.begin(), A.end_xy.end()),
                mean(A.max_xy), mean(A.mean_yaw) * 180 / M_PI, mean(A.end_yaw) * 180 / M_PI);
    if (m == 1)
      std::printf(" | 고침 %d / %d · 쉼 %d 번 %.0f %%", A.applied, A.tried, A.falls, 100.0 * A.fall_time / std::max(1.0, A.total));
    std::printf("\n");
  }
  std::printf("  판마다 끝 자리 오차 (hold → wall):");
  for (size_t i = 0; i < agg[0].end_xy.size() && i < agg[1].end_xy.size(); ++i)
    std::printf(" %.2f→%.2f", agg[0].end_xy[i], agg[1].end_xy[i]);
  std::printf("\n");
  return 0;
}
