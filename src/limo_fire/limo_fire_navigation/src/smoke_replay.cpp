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
// 초음파만으로 지도 그리기 (--sonar-map 앞이름 [--sonar-fov 15,10,6,3] [--sonar-pose truth|ekf|x,y,yaw°] [--sonar-window a,b]): 원뿔 폭마다 점유 격자를
//   라이다 지도에 겹친 그림(앞이름_fovNN.png)과 "있음 칸이 라이다 벽에 맞는 비율 · 초음파가 닿은 라이다 벽을 찾은 비율" (sonar_map.hpp).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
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
#include "limo_fire_navigation/sonar_map.hpp"
#include "limo_fire_navigation/sonar_lines.hpp"
#include "limo_fire_navigation/sonar_flatten.hpp"
#include "limo_fire_navigation/scan_rotation.hpp"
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


// RGB 그림을 PNG 로 (압축 없는 deflate 블록 — 외부 라이브러리 없이 어디서나 열림). 실패하면 false
inline bool write_png(const std::string& path, int w, int h, const std::vector<uint8_t>& rgb) {
  std::vector<uint32_t> crc_table(256);
  for (uint32_t n = 0; n < 256; ++n) {
    uint32_t c = n;
    for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
    crc_table[n] = c;
  }
  const auto be32 = [](std::vector<uint8_t>& v, uint32_t x) {
    for (int s = 24; s >= 0; s -= 8) v.push_back(static_cast<uint8_t>(x >> s));
  };
  std::vector<uint8_t> out = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
  const auto chunk = [&](const char* type, const std::vector<uint8_t>& data) {
    be32(out, static_cast<uint32_t>(data.size()));
    const size_t start = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), data.begin(), data.end());
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = start; i < out.size(); ++i) c = crc_table[(c ^ out[i]) & 0xFF] ^ (c >> 8);
    be32(out, c ^ 0xFFFFFFFFu);
  };
  std::vector<uint8_t> ihdr;
  be32(ihdr, static_cast<uint32_t>(w));
  be32(ihdr, static_cast<uint32_t>(h));
  ihdr.insert(ihdr.end(), {8, 2, 0, 0, 0});   // 8 비트 RGB
  chunk("IHDR", ihdr);
  std::vector<uint8_t> raw;   // 줄마다 거르개 0 + RGB
  raw.reserve(static_cast<size_t>(h) * (w * 3 + 1));
  for (int y = 0; y < h; ++y) {
    raw.push_back(0);
    raw.insert(raw.end(), rgb.begin() + static_cast<size_t>(y) * w * 3, rgb.begin() + static_cast<size_t>(y + 1) * w * 3);
  }
  std::vector<uint8_t> z = {0x78, 0x01};
  uint32_t a = 1, b = 0;
  for (uint8_t v : raw) {
    a = (a + v) % 65521;
    b = (b + a) % 65521;
  }
  for (size_t i = 0; i < raw.size() || raw.empty(); i += 65535) {
    const size_t n = std::min<size_t>(65535, raw.size() - i);
    z.push_back(i + n >= raw.size() ? 1 : 0);
    z.push_back(static_cast<uint8_t>(n & 0xFF));
    z.push_back(static_cast<uint8_t>(n >> 8));
    z.push_back(static_cast<uint8_t>(~n & 0xFF));
    z.push_back(static_cast<uint8_t>((~n >> 8) & 0xFF));
    z.insert(z.end(), raw.begin() + i, raw.begin() + i + n);
    if (raw.empty()) break;
  }
  be32(z, (b << 16) | a);
  chunk("IDAT", z);
  chunk("IEND", {});
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  const bool ok = std::fwrite(out.data(), 1, out.size(), f) == out.size();
  std::fclose(f);
  return ok;
}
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
  double spin_imu_scale = 1.0;       // 돈 양 고치기 (smoke_mode.yaml spin_localize.imu_scale, spin_scaled_base)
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
  else if (k == "spin_localize.imu_scale") c.spin_imu_scale = v;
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
  else if (k == "spin_localize.global_max_visits") c.sp.global_max_visits = static_cast<long>(v);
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
  std::string sonar_map_out;                        // --sonar-map 앞이름: 초음파만으로 그린 지도 그림(원뿔 폭마다 하나)
  std::vector<double> sonar_fovs;                   // --sonar-fov 15,10,6,3 (°) — 비면 녹화에 적힌 원뿔 폭 하나
  std::string sonar_pose = "truth";                 // --sonar-pose truth(라이다 정답 자세) | ekf(구간 첫 정답 + 바퀴 · IMU 만)
                                                    //   | x,y,yaw° (구간 시작 로봇 자세를 이 값으로 두고 바퀴 · IMU 만 — 한 바퀴 찾기가 찾은 자세로 그려 보기)
  std::optional<Pose2> sonar_start;                 // --sonar-pose x,y,yaw° 를 읽은 값 (yaw 는 rad)
  std::optional<std::pair<double, double>> sonar_window;   // --sonar-window a,b (s, 녹화 처음부터)
  std::string sonar_sensor;                         // --sonar-sensor 글: 센서 프레임 이름에 이 글이 든 초음파만 (예 front_left)
  double sonar_max = 0.0;                           // --sonar-max m: 이보다 먼 메아리는 안 씀 (0 = wall.echo_max_ratio 만)
  bool sonar_fuse = false;                          // --sonar-fuse: 두 초음파가 둘 다 0.10 m 안에 "있음" 으로 본 칸만 남긴 그림도 (서로 확인)
  bool sonar_calib = false;                         // --sonar-calib: 센서마다 장착 방향 · 자리를 훑어 라이다 정답 자세에서 메아리가 지도와 가장 잘 맞는 값 (TF 확인)
  double sonar_crop = 0.0;                          // --sonar-crop m: 로봇 길 가운데 둘레 ± 이만큼만 잘라 원뿔 폭들을 한 장(앞이름_grid.png)에 나란히 (왼→오른, 위→아래 = --sonar-fov 순서)
  double sonar_truth_gap = 15.0;                    // --sonar-truth-gap s: 이보다 먼 라이다 정답은 안 이어 씀 (작게 하면 정답이 있는 순간 메아리만 — 채점이 엄격)
  double sonar_dt = 0.0;                            // --sonar-dt s: 메아리 자세를 EKF 의 이만큼 뒤 값으로 (spin_localize.stamp_offset 과 같은 뜻 — EKF 가 센서보다 늦음)
  bool spin_lidar = false;                          // --spin-lidar: --sonar-window 동안 라이다(정답)로 잰 회전량과 바퀴 + IMU(EKF) 회전량을 견주고, 라이다로 정확히 360° 가 되는 시각을 냄
  double sonar_rcd = 0.0;                           // --sonar-rcd m: 같은 센서의 이어진 메아리가 이만큼 안으로 같은 거리면 한 무리(RCD, Leonard 1991)로 보고 가운데 방향 한 점만 그림
  std::string sonar_frames;                         // --sonar-frames 폴더: 0.25 s 마다 쌓이는 초음파 지도를 frame_NNNN.png 로 (--sonar-crop 크기, 첫 원뿔 폭만) + times.txt (녹화 시각 ns) — 카메라와 나란히 영상 만들기용
  double sonar_norm = 0.0;                          // --sonar-norm N: 메아리 하나의 "있음" 을 호 칸 수로 나눔 (sonar_map.hpp arc_norm, 0 = 안 나눔)
  double sonar_free_deg = 0.0;                      // --sonar-free-deg 도: "비었음" 을 원뿔 가운데 ± 이만큼만 칠함 (0 = 원뿔 전체)
  bool sonar_lines = false;                         // --sonar-lines: 호들의 공통 접선(벽 선)을 Hough 로 찾아 그림에 파랑 선으로 (sonar_lines.hpp)
  bool sonar_lidar = false;                         // --sonar-lidar: 같은 구간 라이다 스캔 끝점(정답 자세로 지도에 놓음)을 청록 점으로 겹쳐 그림 — 라이다가 본 곳 · 초음파가 본 곳 견주기
  std::string sonar_profile;                        // --sonar-profile 파일.png: 돈 방향(가로 0 ~ 360°) × 거리(세로 0 ~ 2 m) 그래프 — 빨강 = 초음파가 잰 거리, 청록 = 같은 때 같은 원뿔(15°) 안 라이다의 가장 가까운 거리. 같은 자세 방식(map_base)
  double spin_rcd = 0.0;                            // --spin-rcd m: 첫 위치 찾기 시험에 RCD 가운데(정면으로 본 순간) 메아리만 — 같은 센서의 이어진 메아리가 이 안으로 같은 거리면 한 무리
  bool spin_flat = false;                           // --spin-flat: 첫 위치 시험에 호를 편 벽 선분(sonar_flatten.hpp) 점만 — 원뿔 폭 0, 빈 곳 줄은 본 자리 → 점
  // --spin-hough: 호 펴기를 Hough 공통 접선(sonar_lines.hpp)으로 · --spin-rcd-hough: 정면으로 본 무리(RCD) 메아리만 Hough 표를 줌. --hough-votes N: 선의 최소 표
  bool spin_hough = false, spin_rcd_hough = false;
  SonarLineParams line_params;
  FlatParams flat_params;                           // --flat-max m · --flat-tol m · --flat-span ° · --flat-min-len m: 호 펴기 설정 (sonar_flatten.hpp 기본)
  double spin_ref = 0.0;                            // --spin-sonar-ref L: 회전 구간 밖(±--spin-ref-excl s) 메아리를 라이다 정답 자세로 쌓은 초음파 점유 격자에서
                                                    //   로그 승산 L 넘는 칸을 지도에 더해 찾기 (라이다 높이엔 없는 의자 받침 · 상자 아래 — 지도 딸 때 초음파도 쌓는 흉내)
  double spin_ref_excl = 10.0;
  std::string spin_ref_png;                         // --spin-ref-png 앞이름: 더한 칸 그림 (회색 라이다 · 빨강 초음파만)
  double spin_beam = 0.0;                           // --spin-beam W: 지도 전체 찾기 골 고르기에 빔 모순(메아리 없음 포함) 무게 (spin_localize.hpp beam_weight)
  bool spin_refine = false;                         // --spin-refine: 찾은 자세 둘레를 빔 모델로 다시 맞춘 자세도 냄 (spin_localize.hpp spin_beam_refine — smoke_search 와 같은 계산)
  bool sonar_flat = false;                          // --sonar-flat: 그림에 호를 편 벽 선분을 파랑 굵은 선으로, 라이다 벽까지 거리 수치
  int spin_tries = 0;                               // --spin-tries N: 첫 위치 시험에서 틀어 놓기를 앞 N 가지만 (0 = 전부) — 지도 전체 찾기는 사전과 상관없어 1 번으로도 찾은 자세를 앎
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
    else if (k == "--sonar-map" && i + 1 < argc) sonar_map_out = argv[++i];
    else if (k == "--sonar-pose" && i + 1 < argc) {
      sonar_pose = argv[++i];
      double x, y, yd;
      char tail;
      if (std::sscanf(sonar_pose.c_str(), "%lf,%lf,%lf%c", &x, &y, &yd, &tail) == 3) sonar_start = Pose2{x, y, yd * M_PI / 180};
    }
    else if (k == "--sonar-sensor" && i + 1 < argc) sonar_sensor = argv[++i];
    else if (k == "--sonar-max" && i + 1 < argc) sonar_max = std::stod(argv[++i]);
    else if (k == "--sonar-fuse") sonar_fuse = true;
    else if (k == "--sonar-calib") sonar_calib = true;
    else if (k == "--sonar-crop" && i + 1 < argc) sonar_crop = std::stod(argv[++i]);
    else if (k == "--sonar-truth-gap" && i + 1 < argc) sonar_truth_gap = std::stod(argv[++i]);
    else if (k == "--sonar-dt" && i + 1 < argc) sonar_dt = std::stod(argv[++i]);
    else if (k == "--spin-lidar") spin_lidar = true;
    else if (k == "--sonar-rcd" && i + 1 < argc) sonar_rcd = std::stod(argv[++i]);
    else if (k == "--sonar-frames" && i + 1 < argc) sonar_frames = argv[++i];
    else if (k == "--sonar-norm" && i + 1 < argc) sonar_norm = std::stod(argv[++i]);
    else if (k == "--sonar-free-deg" && i + 1 < argc) sonar_free_deg = std::stod(argv[++i]);
    else if (k == "--sonar-lines") sonar_lines = true;
    else if (k == "--sonar-lidar") sonar_lidar = true;
    else if (k == "--sonar-profile" && i + 1 < argc) sonar_profile = argv[++i];
    else if (k == "--spin-rcd" && i + 1 < argc) spin_rcd = std::stod(argv[++i]);
    else if (k == "--spin-flat") spin_flat = true;
    else if (k == "--spin-hough") spin_flat = spin_hough = true;
    else if (k == "--spin-rcd-hough") spin_flat = spin_hough = spin_rcd_hough = true;
    else if (k == "--hough-votes" && i + 1 < argc) line_params.min_votes = std::stoi(argv[++i]);
    else if (k == "--sonar-flat") sonar_flat = true;
    else if (k == "--spin-refine") spin_refine = true;
    else if (k == "--spin-beam" && i + 1 < argc) spin_beam = std::stod(argv[++i]);
    else if (k == "--flat-max" && i + 1 < argc) flat_params.max_range = std::stod(argv[++i]);
    else if (k == "--flat-tol" && i + 1 < argc) flat_params.rcd_tol = std::stod(argv[++i]);
    else if (k == "--flat-span" && i + 1 < argc) flat_params.min_span = std::stod(argv[++i]) * M_PI / 180;
    else if (k == "--spin-sonar-ref" && i + 1 < argc) spin_ref = std::stod(argv[++i]);
    else if (k == "--spin-ref-excl" && i + 1 < argc) spin_ref_excl = std::stod(argv[++i]);
    else if (k == "--spin-ref-png" && i + 1 < argc) spin_ref_png = argv[++i];
    else if (k == "--flat-min-len" && i + 1 < argc) flat_params.min_len = std::stod(argv[++i]);
    else if (k == "--spin-tries" && i + 1 < argc) spin_tries = std::stoi(argv[++i]);
    else if (k == "--sonar-fov" && i + 1 < argc) {
      std::stringstream ss(argv[++i]);
      for (std::string x; std::getline(ss, x, ',');) sonar_fovs.push_back(std::stod(x));
    } else if (k == "--sonar-window" && i + 1 < argc) {
      const std::string s = argv[++i];
      const auto c = s.find(',');
      if (c == std::string::npos) return 2;
      sonar_window = std::make_pair(std::stod(s.substr(0, c)), std::stod(s.substr(c + 1)));
    }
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
  if (bag.empty() || (odom_source != "ekf" && odom_source != "wheel_imu") || (sonar_pose != "truth" && sonar_pose != "ekf" && !sonar_start)) {
    std::fprintf(stderr, "smoke_replay <녹화> [--params smoke_mode.yaml] [--set k=v] [--entries 10] [--duration 60] "
                         "[--echo-csv f] [--trace f] [--truth-csv f] [--odom-source ekf|wheel_imu] [--sweep] [--map-before s] "
                         "[--entry-align] [--map-file yaml] [--spin] [--spin-global] [--spin-window a,b] [--sonar-map 앞이름 [--sonar-fov 15,10,6,3] [--sonar-pose truth|ekf|x,y,yaw°] [--sonar-window a,b] [--sonar-sensor front_left] [--sonar-max 1.8] [--sonar-fuse]] [--sonar-calib]\n");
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

  // ---- 초음파만으로 지도 그리기 (--sonar-map) ----
  // 원뿔 폭(--sonar-fov, 녹화의 잰 거리는 그대로 두고 "몇 도 원뿔로 볼지" 만 바꿈)마다 sonar_map.hpp 로 점유 격자를 그려
  // 라이다 지도 위에 겹친 그림(PNG)과 수치를 낸다. 자세: truth = 가장 가까운 라이다 정답 map → odom ∘ 그 시각 EKF
  // (돌 땐 라이다 맞춤이 자주 빠져 가까운 정답을 이어 씀), ekf = 구간 첫 정답 map → odom 을 끝까지 그대로(바퀴 + IMU 만 — 로봇 혼자 그린 지도)
  if (!sonar_map_out.empty() || sonar_calib || spin_lidar || !sonar_profile.empty()) {
    const double w0 = sonar_window ? t_begin + sonar_window->first : t_begin;
    const double w1 = sonar_window ? t_begin + sonar_window->second : t_end;
    const auto nearest_mo = [&](double t) -> std::optional<Pose2> {
      if (truth_mo.t.empty()) return std::nullopt;
      const size_t i = std::lower_bound(truth_mo.t.begin(), truth_mo.t.end(), t) - truth_mo.t.begin();
      size_t best = i < truth_mo.t.size() ? i : truth_mo.t.size() - 1;
      if (i > 0 && (i >= truth_mo.t.size() || t - truth_mo.t[i - 1] < truth_mo.t[i] - t)) best = i - 1;
      if (std::fabs(truth_mo.t[best] - t) > sonar_truth_gap) return std::nullopt;   // 기본 15 s: 제자리로 돌 땐 라이다 맞춤이 10 s 넘게 빠짐 (1127_1904) — 그동안 odom 은 거의 안 밀림
      return truth_mo.p[best];
    };
    // 고정 map → odom: ekf = 구간 첫 정답, x,y,yaw = 구간 시작 로봇 자세가 그 값이 되게 (시작 시각 odom 자세로 되돌림)
    std::optional<Pose2> mo_fixed = nearest_mo(w0);
    if (sonar_start) {
      const auto ob0 = ekf.at(w0 + sonar_dt, 0.1);
      mo_fixed = ob0 ? std::optional<Pose2>(compose(*sonar_start, inverse(*ob0))) : std::nullopt;
      if (!ob0) std::fprintf(stderr, "--sonar-pose: 구간 시작 %.2f s 에 오도메트리가 없음\n", w0 - t_begin);
    }
    const auto map_base = [&](double t) -> std::optional<Pose2> {
      const auto ob = ekf.at(t + sonar_dt, 0.1);
      const auto mo = sonar_pose == "truth" ? nearest_mo(t) : mo_fixed;
      if (!ob || !mo) return std::nullopt;
      return compose(*mo, *ob);
    };
    std::vector<double> fovs;
    for (double d : sonar_fovs) fovs.push_back(d * M_PI / 180);
    if (fovs.empty()) fovs.push_back(-1.0);   // 녹화에 적힌 값
    // 라이다 벽 칸까지 거리 (맞음 판정)
    const int W = g.width, H = g.height;
    std::vector<char> lidar_wall(static_cast<size_t>(W) * H);
    for (size_t i = 0; i < lidar_wall.size(); ++i) lidar_wall[i] = g.data[i] >= g.occupied_threshold;
    std::printf("초음파 지도 (%s 자세, %.1f ~ %.1f s, 잘 맞음 = 라이다 벽 0.10 m 안):\n", sonar_pose.c_str(), w0 - t_begin, w1 - t_begin);
    {
      // 잰 거리 분포 (0.5 m 칸, 메아리 없음 = 최대 거리 근처 포함) — 먼 쪽이 최대 거리 근처에 몰려 있으면 헛메아리를 의심
      int bins[10] = {0}, none = 0, total = 0;
      for (const auto& r : ranges) {
        if (r.t < w0 || r.t > w1 || !std::isfinite(r.r) || r.r <= r.rmin) {
          if (r.t >= w0 && r.t <= w1) ++none, ++total;
          continue;
        }
        ++total;
        if (r.r >= cfg.echo_max_ratio * r.rmax) ++none;
        else ++bins[std::min(9, static_cast<int>(r.r / 0.5))];
      }
      std::printf("  잰 거리 (모두 %d 번):", total);
      for (int b = 0; b < 8; ++b) std::printf(" %.1f~%.1f m %d ·", 0.5 * b, 0.5 * b + 0.5, bins[b]);
      std::printf(" 메아리 없음(최대 거리 근처 · inf) %d\n", none);
    }
    std::vector<std::vector<uint8_t>> tiles;   // --sonar-crop: 원뿔 폭마다 자른 그림
    int tile_px = 0;
    for (double fov_set : (sonar_map_out.empty() ? std::vector<double>{} : fovs)) {
      SonarMap sm = sonar_map_like(g);
      const SonarMapParams sp = [&] {
        SonarMapParams q;
        q.arc_norm = sonar_norm;
        q.free_half = sonar_free_deg * M_PI / 180;
        return q;
      }();
      std::map<std::string, SonarMap> per;   // --sonar-fuse: 센서마다 따로
      struct RcdEcho {
        std::string frame;
        double t;
        Pose2 ms;
        double r;
      };
      std::vector<RcdEcho> rcd_in;   // --sonar-rcd: 무리 짓기 전 메아리 (시각 순)
      std::vector<SonarEcho2> line_in;   // --sonar-lines: 벽 선 찾기에 쓸 메아리
      std::vector<FlatEcho> flat_in;     // --sonar-flat: 호 펴기에 쓸 메아리 (지도 틀)
      std::map<std::string, int> flat_sid;
      int rcd_groups = 0, rcd_single = 0;
      double fov_used = 0.0;
      double next_ft = w0;   // --sonar-frames 다음 장 시각
      int frame_no = 0;
      std::vector<RcdEcho> recent;   // --sonar-frames: 방금 메아리 (노랑)
      std::vector<std::pair<double, double>> path;
      for (const auto& r : ranges) {
        // --sonar-frames: 0.25 s 마다 지금까지 쌓인 지도를 로봇 둘레로 잘라 저장 (첫 원뿔 폭만). 로봇 = 초록, 바라보는 방향 = 초록 선, 방금 0.5 s 메아리 = 노랑
        while (!sonar_frames.empty() && fov_set == fovs.front() && r.t >= next_ft && next_ft <= w1) {
          const auto mb0 = map_base(w0);
          const auto mbt = map_base(next_ft);
          if (mb0) {
            const double res = g.resolution, half = sonar_crop > 0 ? sonar_crop : 2.0;
            const int S2 = 4, n = static_cast<int>(2 * half / res);
            std::vector<uint8_t> im(static_cast<size_t>(n * S2) * n * S2 * 3, 205);
            const auto put = [&](int cx, int cy, uint8_t r8, uint8_t g8, uint8_t b8) {
              if (cx < 0 || cy < 0 || cx >= n || cy >= n) return;
              for (int dy = 0; dy < S2; ++dy)
                for (int dx = 0; dx < S2; ++dx) {
                  const size_t k = ((static_cast<size_t>(n - 1 - cy) * S2 + dy) * n * S2 + static_cast<size_t>(cx) * S2 + dx) * 3;
                  im[k] = r8;
                  im[k + 1] = g8;
                  im[k + 2] = b8;
                }
            };
            for (int cy = 0; cy < n; ++cy)
              for (int cx = 0; cx < n; ++cx) {
                const double x = mb0->x - half + (cx + 0.5) * res, y = mb0->y - half + (cy + 0.5) * res;
                const long i = sonar_map_cell(sm, x, y);
                if (i < 0) continue;
                const int v = g.data[static_cast<size_t>(i)];
                int br = 255, bg = 255, bb = 255;
                if (lidar_wall[static_cast<size_t>(i)]) br = bg = bb = 70;
                else if (v < 0) br = bg = bb = 205;
                const float lo = sm.lo[static_cast<size_t>(i)];
                double a = 0;
                int r8 = br, g8 = bg, b8 = bb;
                if (lo >= 1.0f) a = 0.40, r8 = 230, g8 = 20, b8 = 20;
                else if (lo <= -1.0f) a = 0.18, r8 = 120, g8 = 170, b8 = 255;
                if (lidar_wall[static_cast<size_t>(i)]) {   // 라이다 벽은 늘 위에
                  const bool o = lo >= 1.0f;
                  put(cx, cy, o ? 150 : 60, o ? 30 : 60, o ? 30 : 60);
                  continue;
                }
                put(cx, cy, static_cast<uint8_t>(br + a * (r8 - br)), static_cast<uint8_t>(bg + a * (g8 - bg)), static_cast<uint8_t>(bb + a * (b8 - bb)));
              }
            const auto to_c = [&](double x, double y, int& cx, int& cy) {
              cx = static_cast<int>(std::floor((x - (mb0->x - half)) / res));
              cy = static_cast<int>(std::floor((y - (mb0->y - half)) / res));
            };
            // RCD 모드: 지금까지 모인 메아리로 무리를 지어 무리마다 빨강 점(반사점) + 파랑 짧은 선(그 방향에 수직인 벽, 0.2 m)
            if (sonar_rcd > 0.0) {
              std::map<std::string, std::vector<const RcdEcho*>> by;
              for (const auto& e : rcd_in)
                if (e.t <= next_ft) by[e.frame].push_back(&e);
              for (auto& [fr, v] : by) {
                size_t i = 0;
                while (i < v.size()) {
                  size_t j = i + 1;
                  double sum = v[i]->r;
                  while (j < v.size() && v[j]->t - v[j - 1]->t < 0.3 && std::fabs(v[j]->r - sum / (j - i)) <= sonar_rcd) sum += v[j++]->r;
                  if (j - i >= 2) {
                    const RcdEcho& m = *v[(i + j - 1) / 2];
                    const double rr = sum / (j - i), px0 = m.ms.x + rr * std::cos(m.ms.yaw), py0 = m.ms.y + rr * std::sin(m.ms.yaw);
                    const double tx = -std::sin(m.ms.yaw), ty = std::cos(m.ms.yaw);
                    for (double s = -0.10; s <= 0.10; s += res * 0.5) {
                      int cx, cy;
                      to_c(px0 + s * tx, py0 + s * ty, cx, cy);
                      put(cx, cy, 20, 70, 230);
                    }
                    int cx, cy;
                    to_c(px0, py0, cx, cy);
                    for (int dy = -1; dy <= 1; ++dy)
                      for (int dx = -1; dx <= 1; ++dx) put(cx + dx, cy + dy, 230, 20, 20);
                  }
                  i = j;
                }
              }
            }
            for (const auto& e : recent)
              if (next_ft - e.t <= 0.5)
                for (double s = 0; s <= e.r; s += res * 0.5) {
                  int cx, cy;
                  to_c(e.ms.x + s * std::cos(e.ms.yaw), e.ms.y + s * std::sin(e.ms.yaw), cx, cy);
                  put(cx, cy, 240, 200, 0);
                }
            if (mbt) {
              for (double s = 0; s <= 0.4; s += res * 0.5) {
                int cx, cy;
                to_c(mbt->x + s * std::cos(mbt->yaw), mbt->y + s * std::sin(mbt->yaw), cx, cy);
                put(cx, cy, 0, 150, 0);
              }
              int cx, cy;
              to_c(mbt->x, mbt->y, cx, cy);
              for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) put(cx + dx, cy + dy, 0, 150, 0);
            }
            char fn[512];
            std::snprintf(fn, sizeof(fn), "%s/frame_%04d.png", sonar_frames.c_str(), frame_no++);
            write_png(fn, n * S2, n * S2, im);
            if (FILE* tf = std::fopen((sonar_frames + "/times.txt").c_str(), frame_no == 1 ? "w" : "a")) {
              std::fprintf(tf, "%lld\n", static_cast<long long>(next_ft * 1e9));
              std::fclose(tf);
            }
          }
          next_ft += 0.25;
        }
        if (!sonar_sensor.empty() && r.frame.find(sonar_sensor) == std::string::npos) continue;
        if (sonar_max > 0.0 && r.r > sonar_max) continue;
        if (r.t < w0 || r.t > w1 || !std::isfinite(r.r) || r.r <= r.rmin || r.r >= cfg.echo_max_ratio * r.rmax) continue;
        const auto it = sensor_base.find(r.frame);
        const auto mb = map_base(r.t);
        if (it == sensor_base.end() || !mb) continue;
        const Pose2 ms = compose(*mb, it->second);
        fov_used = fov_set >= 0 ? fov_set : r.fov;
        if (sonar_lines) line_in.push_back({ms.x, ms.y, ms.yaw, r.r, fov_used});
        if (sonar_flat)
          flat_in.push_back({flat_sid.emplace(r.frame, static_cast<int>(flat_sid.size())).first->second, r.t, ms.x, ms.y, ms.yaw, r.r, fov_used});
        if (!sonar_frames.empty()) {
          recent.push_back({r.frame, r.t, ms, r.r});
          if (recent.size() > 40) recent.erase(recent.begin());
        }
        if (sonar_rcd > 0.0) {
          // RCD 모드: 빈 곳만 칠하고(호는 0) 있음은 아래에서 무리 가운데 점으로
          SonarMapParams fp = sp;
          fp.l_occ = 0.0;
          sonar_map_add(sm, ms.x, ms.y, ms.yaw, r.r, fov_used, fp);
          rcd_in.push_back({r.frame, r.t, ms, r.r});
        } else {
          sonar_map_add(sm, ms.x, ms.y, ms.yaw, r.r, fov_used, sp);
        }
        if (sonar_fuse) {
          auto pit = per.find(r.frame);
          if (pit == per.end()) pit = per.emplace(r.frame, sonar_map_like(g)).first;
          sonar_map_add(pit->second, ms.x, ms.y, ms.yaw, r.r, fov_used, sp);
        }
        if (path.empty() || std::hypot(mb->x - path.back().first, mb->y - path.back().second) > 0.02) path.emplace_back(mb->x, mb->y);
      }
      // RCD (Leonard 1991): 같은 센서에서 이어진(0.3 s 안) 메아리가 sonar_rcd 안으로 같은 거리면 한 무리 — 넓은 원뿔이 같은 반사점을 여러 방향에서 본 것.
      // 반사점은 무리의 가운데 방향에 있다(평면은 수직 발, 모서리 · 끝은 그 점). 무리마다 가운데 메아리 방향 · 거리 중앙값에 한 점, 혼자인 메아리는 버림
      if (sonar_rcd > 0.0) {
        SonarMapParams op = sp;
        op.l_occ = 1.2;
        op.l_free = 0.0;
        std::map<std::string, std::vector<const RcdEcho*>> by;
        for (const auto& e : rcd_in) by[e.frame].push_back(&e);
        for (auto& [fr, v] : by) {
          size_t i = 0;
          while (i < v.size()) {
            size_t j = i + 1;
            double sum = v[i]->r;
            while (j < v.size() && v[j]->t - v[j - 1]->t < 0.3 && std::fabs(v[j]->r - sum / (j - i)) <= sonar_rcd) sum += v[j++]->r;
            if (j - i >= 2) {
              std::vector<double> rs;
              for (size_t k = i; k < j; ++k) rs.push_back(v[k]->r);
              std::nth_element(rs.begin(), rs.begin() + rs.size() / 2, rs.end());
              const RcdEcho& m = *v[(i + j - 1) / 2];
              sonar_map_add(sm, m.ms.x, m.ms.y, m.ms.yaw, rs[rs.size() / 2], 0.0, op);
              ++rcd_groups;
            } else {
              ++rcd_single;
            }
            i = j;
          }
        }
        std::printf("  RCD: 메아리 %zu 개 → 무리 %d 개(점 하나씩) · 혼자라 버림 %d\n", rcd_in.size(), rcd_groups, rcd_single);
      }
      // 수치: 있음 칸(로그 승산 ≥ 1, p ≥ 0.73) 중 라이다 벽 0.10 m 안 비율 · 초음파가 닿은 둘레(0.15 m)의 라이다 벽 중 있음 칸이 0.10 m 안에 있는 비율
      std::vector<char> occ(static_cast<size_t>(W) * H), seen(static_cast<size_t>(W) * H);
      int n_occ = 0;
      for (size_t i = 0; i < occ.size(); ++i) {
        occ[i] = sm.lo[i] >= 1.0f;
        seen[i] = sm.stamp[i] >= 0;
        n_occ += occ[i];
      }
      // 서로 확인: 센서마다 "있음" 칸에서 0.10 m 안이어야 남김 (한 센서만 본 것 — 바닥 · 헛메아리 · 원뿔 끝 — 을 뺌)
      if (sonar_fuse && per.size() >= 2) {
        for (const auto& [frame, m] : per) {
          std::vector<char> o(occ.size());
          for (size_t i = 0; i < o.size(); ++i) o[i] = m.lo[i] >= 1.0f;
          const auto d = detail::chamfer(o, W, H, g.resolution);
          for (size_t i = 0; i < occ.size(); ++i)
            if (d[i] > 0.10) occ[i] = 0;
        }
        n_occ = 0;
        for (char c : occ) n_occ += c;
      }
      const auto d_wall = detail::chamfer(lidar_wall, W, H, g.resolution);
      const auto d_occ = detail::chamfer(occ, W, H, g.resolution);
      const auto d_seen = detail::chamfer(seen, W, H, g.resolution);
      int n_prec = 0, n_wall_seen = 0, n_recall = 0;
      for (size_t i = 0; i < occ.size(); ++i) {
        if (occ[i] && d_wall[i] <= 0.10) ++n_prec;
        if (lidar_wall[i] && d_seen[i] <= 0.15) {
          ++n_wall_seen;
          if (d_occ[i] <= 0.10) ++n_recall;
        }
      }
      // 그림: 라이다 지도(빈 칸 흰색 · 모름 회색 · 벽 짙은 회색) 위에 초음파 있음 = 빨강, 초음파 비었음 = 옅은 파랑, 로봇 길 = 초록. 3 배 키움, 위가 +y
      const int S = 3;
      std::vector<uint8_t> img(static_cast<size_t>(W) * H * S * S * 3);
      const auto px = [&](int x, int y, uint8_t r8, uint8_t g8, uint8_t b8) {
        for (int dy = 0; dy < S; ++dy)
          for (int dx = 0; dx < S; ++dx) {
            const size_t k = ((static_cast<size_t>(H - 1 - y) * S + dy) * W * S + static_cast<size_t>(x) * S + dx) * 3;
            img[k] = r8;
            img[k + 1] = g8;
            img[k + 2] = b8;
          }
      };
      for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
          const size_t i = static_cast<size_t>(y) * W + x;
          const int v = g.data[i];
          // 바탕(라이다 지도) 위에 초음파를 반투명으로 겹친다 — 밑의 라이다 벽이 비쳐 보이게 (있음 빨강 55 %, 비었음 파랑 30 %)
          int br = 255, bg = 255, bb = 255;
          if (lidar_wall[i]) br = bg = bb = 70;
          else if (v < 0) br = bg = bb = 205;
          const auto mix = [&](int r8, int g8, int b8, double a) {
            px(x, y, static_cast<uint8_t>(br + a * (r8 - br)), static_cast<uint8_t>(bg + a * (g8 - bg)), static_cast<uint8_t>(bb + a * (b8 - bb)));
          };
          // 라이다 벽은 늘 위에(짙은 회색), 초음파와 겹치면 짙은 빨강 — 벽이 가려지지 않게
          if (lidar_wall[i]) px(x, y, occ[i] ? 150 : 60, occ[i] ? 30 : 60, occ[i] ? 30 : 60);
          else if (occ[i]) mix(230, 20, 20, sonar_flat ? 0.18 : 0.40);   // --sonar-flat: 호는 옅게, 편 선분이 보이게
          else if (sm.lo[i] <= -1.0f) mix(120, 170, 255, 0.18);
          else px(x, y, br, bg, bb);
        }
      // --sonar-lines: 호들의 공통 접선(벽 선)을 찾아 파랑 굵은 선으로. 선마다 라이다 지도 벽까지 평균 거리(선 위 2 cm 마다)도 냄
      if (sonar_lines && !line_in.empty()) {
        const auto o = map_base(w0);
        const double ox = o ? o->x : line_in.front().sx, oy = o ? o->y : line_in.front().sy;
        const auto lines = sonar_hough_lines(line_in, ox, oy, SonarLineParams{});
        std::printf("  벽 선 %zu 개 (메아리 %zu 개):\n", lines.size(), line_in.size());
        for (const auto& l : lines) {
          const double len = std::hypot(l.x1 - l.x0, l.y1 - l.y0);
          double sum = 0;
          int n = 0, near = 0;
          for (double s = 0; s <= len; s += 0.02, ++n) {
            const double x = l.x0 + (l.x1 - l.x0) * s / std::max(len, 1e-9), y = l.y0 + (l.y1 - l.y0) * s / std::max(len, 1e-9);
            const double d = std::fabs(dist_truth.at(x, y));
            sum += d;
            near += d <= 0.10;
          }
          std::printf("    법선 %+6.1f° · 거리 %.2f m · 길이 %.2f m · 표 %d · 접점 %d | 라이다 벽까지 평균 %.3f m · 0.10 m 안 %.0f %%\n",
                      l.phi * 180 / M_PI, l.rho, len, l.votes, l.support, n ? sum / n : 0.0, n ? 100.0 * near / n : 0.0);
          const double steps = std::max(1.0, len / (g.resolution * 0.3));
          for (int k = 0; k <= steps; ++k) {
            const double x = l.x0 + (l.x1 - l.x0) * k / steps, y = l.y0 + (l.y1 - l.y0) * k / steps;
            const long i = sonar_map_cell(sm, x, y);
            if (i < 0) continue;
            const int cx = static_cast<int>(i % W), cy = static_cast<int>(i / W);
            for (int dy = -1; dy <= 1; ++dy)
              for (int dx = -1; dx <= 1; ++dx)
                if (std::abs(dx) + std::abs(dy) <= 1 && cx + dx >= 0 && cy + dy >= 0 && cx + dx < W && cy + dy < H) px(cx + dx, cy + dy, 20, 70, 230);
          }
        }
      }
      // --sonar-flat: 호를 편 벽 선분(sonar_flatten.hpp)을 파랑 굵은 선으로.
      //   수치: 선분 위 2 cm 점 중 라이다 지도 벽 0.10 m 안 비율 — 호(있음 칸) 겹침과 같은 잣대
      if (sonar_flat && !flat_in.empty()) {
        const auto o = map_base(w0);
        const double ox = o ? o->x : flat_in.front().sx, oy = o ? o->y : flat_in.front().sy;
        const auto walls = sonar_flatten(flat_in, flat_params);
        int n_all = 0, near_all = 0;
        double sum_all = 0;
        std::printf("  호 펴기: 메아리 %zu 개 (%.2f m 안) → 벽 선분 %zu 개\n", flat_in.size(), flat_params.max_range, walls.size());
        for (const auto& w : walls) {
          const double len = std::hypot(w.x1 - w.x0, w.y1 - w.y0);
          int n = 0, near = 0;
          double sum = 0;
          for (double s = 0; s <= len + 1e-9; s += 0.02, ++n) {
            const double x = w.x0 + (w.x1 - w.x0) * s / std::max(len, 1e-9), y = w.y0 + (w.y1 - w.y0) * s / std::max(len, 1e-9);
            const double d = std::fabs(dist_truth.at(x, y));
            sum += d;
            near += d <= 0.10;
          }
          n_all += n, near_all += near, sum_all += sum;
          std::printf("    방향 %+6.1f° · 무리 %d 개 · 메아리 %d · 늘림 점 %d → 길이 %.2f m | 라이다 벽까지 평균 %.3f m · 0.10 m 안 %.0f %% · 양 끝 %.2f / %.2f m\n",
                      std::atan2(w.y1 - w.y0, w.x1 - w.x0) * 180 / M_PI, w.groups, w.echoes, w.extended, len, n ? sum / n : 0.0, n ? 100.0 * near / n : 0.0,
                      std::fabs(dist_truth.at(w.x0, w.y0)), std::fabs(dist_truth.at(w.x1, w.y1)));
          const double steps = std::max(1.0, len / (g.resolution * 0.3));
          for (int k = 0; k <= steps; ++k) {
            const double x = w.x0 + (w.x1 - w.x0) * k / steps, y = w.y0 + (w.y1 - w.y0) * k / steps;
            const long i = sonar_map_cell(sm, x, y);
            if (i < 0) continue;
            const int cx = static_cast<int>(i % W), cy = static_cast<int>(i / W);
            px(cx, cy, 20, 70, 230);   // 한 칸 두께 — 밑의 라이다 벽과 나란한지 보이게
          }
        }
        std::printf("  편 선분 전체: 점 %d 개 · 라이다 벽까지 평균 %.3f m · 0.10 m 안 %.0f %%\n", n_all, n_all ? sum_all / n_all : 0.0,
                    n_all ? 100.0 * near_all / n_all : 0.0);
      }
      // --sonar-lidar: 같은 구간 라이다 끝점 (같은 자세 방식 map_base · 라이다 장착 laser_tf). 4 m 안만
      if (sonar_lidar) {
        std::vector<char> lid(static_cast<size_t>(W) * H, 0);
        for (const auto& s : scans) {
          if (s.t < w0 || s.t > w1) continue;
          const auto mb = map_base(s.t);
          if (!mb) continue;
          for (size_t k = 0; k < s.r.size(); ++k) {
            const double d = s.r[k];
            if (!std::isfinite(d) || d < s.rmin || d > 4.0) continue;
            const double a = s.amin + k * s.inc;
            const tf2::Vector3 q = *laser_tf * tf2::Vector3(d * std::cos(a), d * std::sin(a), 0.0);
            const double mx = mb->x + std::cos(mb->yaw) * q.x() - std::sin(mb->yaw) * q.y(), my = mb->y + std::sin(mb->yaw) * q.x() + std::cos(mb->yaw) * q.y();
            const long i = sonar_map_cell(sm, mx, my);
            if (i >= 0) lid[static_cast<size_t>(i)] = 1;
          }
        }
        for (int y = 0; y < H; ++y)
          for (int x = 0; x < W; ++x)
            if (lid[static_cast<size_t>(y) * W + x]) px(x, y, 0, 170, 170);
      }
      for (const auto& [x, y] : path) {
        const long i = sonar_map_cell(sm, x, y);
        if (i >= 0) px(static_cast<int>(i % W), static_cast<int>(i / W), 0, 160, 0);
      }
      char name[512];
      std::snprintf(name, sizeof(name), "%s%s%s%s_fov%02.0f.png", sonar_map_out.c_str(), sonar_sensor.empty() ? "" : "_", sonar_sensor.c_str(),
                    sonar_fuse && per.size() >= 2 ? "_fuse" : (sonar_rcd > 0.0 ? "_rcd" : ""), fov_used * 180 / M_PI);
      if (!write_png(name, W * S, H * S, img)) std::fprintf(stderr, "그림을 못 씀: %s\n", name);
      if (sonar_crop > 0.0 && !path.empty()) {
        double cxm = 0, cym = 0;
        for (const auto& [x, y] : path) cxm += x / path.size(), cym += y / path.size();
        const long ci = sonar_map_cell(sm, cxm, cym);
        if (ci >= 0) {
          const int half = static_cast<int>(sonar_crop / g.resolution) * S;
          tile_px = 2 * half;
          const int px0 = static_cast<int>(ci % W) * S + S / 2 - half, py0 = (H - 1 - static_cast<int>(ci / W)) * S + S / 2 - half;
          std::vector<uint8_t> t(static_cast<size_t>(tile_px) * tile_px * 3, 205);
          for (int y = 0; y < tile_px; ++y)
            for (int x = 0; x < tile_px; ++x) {
              const int sx = px0 + x, sy = py0 + y;
              if (sx < 0 || sy < 0 || sx >= W * S || sy >= H * S) continue;
              for (int c = 0; c < 3; ++c) t[(static_cast<size_t>(y) * tile_px + x) * 3 + c] = img[(static_cast<size_t>(sy) * W * S + sx) * 3 + c];
            }
          tiles.push_back(std::move(t));
        }
      }
      std::printf("  원뿔 %4.1f°: 메아리 %d 개 · 있음 칸 %d · 그중 라이다 벽 0.10 m 안 %.0f %% · 초음파가 닿은 라이다 벽 %d 칸 중 찾음 %.0f %% → %s\n",
                  fov_used * 180 / M_PI, sm.echoes, n_occ, n_occ ? 100.0 * n_prec / n_occ : 0.0, n_wall_seen,
                  n_wall_seen ? 100.0 * n_recall / n_wall_seen : 0.0, name);
    }
    if (!tiles.empty()) {
      const int n = static_cast<int>(tiles.size()), cols = std::min(3, n), rows = (n + cols - 1) / cols, gap = 8;
      const int GW = cols * tile_px + (cols + 1) * gap, GH = rows * tile_px + (rows + 1) * gap;
      std::vector<uint8_t> grid(static_cast<size_t>(GW) * GH * 3, 40);
      for (int k = 0; k < n; ++k) {
        const int ox = gap + (k % cols) * (tile_px + gap), oy = gap + (k / cols) * (tile_px + gap);
        for (int y = 0; y < tile_px; ++y)
          std::copy_n(tiles[k].begin() + static_cast<size_t>(y) * tile_px * 3, tile_px * 3,
                      grid.begin() + (static_cast<size_t>(oy + y) * GW + ox) * 3);
      }
      const std::string gname = sonar_map_out + (sonar_sensor.empty() ? "" : "_" + sonar_sensor) + "_grid.png";
      if (write_png(gname, GW, GH, grid)) std::printf("  한 장에 나란히 (왼→오른, 위→아래 = 원뿔 폭 순서): %s\n", gname.c_str());
    }
    // ---- 라이다로 회전량 확인 (--spin-lidar): 정답(라이다 맞춤)이 있는 장마다 지도 방향을 이어 붙여(펼침) 처음부터 얼마나 돌았나, 같은 시각 EKF 와 견줌
    if (spin_lidar) {
      double lid0 = NAN, lid_prev = 0, lid_acc = 0, ekf_acc = 0, ekf_prev = NAN, t360 = NAN;
      int n = 0;
      double t_prev = NAN;
      std::printf("라이다로 회전량 확인 (%.1f ~ %.1f s):\n  시각 s | 라이다 ° | EKF ° | 차 ° | 지도 방향 ° (라이다, +x = 0, 반시계 +)\n", w0 - t_begin, w1 - t_begin);
      double next_print = w0;
      for (size_t i = 0; i < truth_mo.t.size(); ++i) {
        const double t = truth_mo.t[i];
        if (t < w0 || t > w1) continue;
        const auto ob = ekf.at(t, 0.1);
        if (!ob) continue;
        const double ly = compose(truth_mo.p[i], *ob).yaw, ey = ob->yaw;
        if (std::isnan(lid0)) {
          lid0 = ly;
          lid_prev = ly;
          ekf_prev = ey;
          t_prev = t;
          continue;
        }
        if (t - t_prev > 2.0) std::printf("  (라이다 정답 %.1f s 빔 — 그사이 회전은 이어 붙인 값이 틀릴 수 있음)\n", t - t_prev);
        lid_acc += std::remainder(ly - lid_prev, 2 * M_PI);
        ekf_acc += std::remainder(ey - ekf_prev, 2 * M_PI);
        lid_prev = ly;
        ekf_prev = ey;
        t_prev = t;
        ++n;
        if (std::isnan(t360) && std::fabs(lid_acc) >= 2 * M_PI) t360 = t;
        if (t >= next_print) {
          std::printf("  %6.1f | %7.1f | %6.1f | %+5.1f | %+6.1f\n", t - t_begin, lid_acc * 180 / M_PI, ekf_acc * 180 / M_PI, (ekf_acc - lid_acc) * 180 / M_PI,
                      std::remainder(ly, 2 * M_PI) * 180 / M_PI);
          next_print = t + 1.0;
        }
      }
      std::printf("  끝: 라이다 %.1f° · EKF %.1f° (차 %+.1f° = %.2f %%) · 정답 장 %d\n", lid_acc * 180 / M_PI, ekf_acc * 180 / M_PI,
                  (ekf_acc - lid_acc) * 180 / M_PI, lid_acc != 0 ? 100 * (ekf_acc - lid_acc) / lid_acc : 0.0, n);
      if (!std::isnan(t360)) std::printf("  라이다로 정확히 360° 된 시각: %.1f s → --sonar-window %.1f,%.1f\n", t360 - t_begin, w0 - t_begin, t360 - t_begin);
      // 스캔끼리 회전 (scan_rotation.hpp — spin_exact 노드와 같은 함수): 지도 없이 이웃 두 장을 맞춰 이어 더함. IMU 증가분을 예상값으로, 못 믿는 장은 IMU 로
      {
        const ScanRotParams sp2;
        std::vector<float> prev;
        double t_prev2 = NAN, acc_scan = 0, acc_imu = 0, t360s = NAN;
        int n_ok = 0, n_bad = 0;
        for (const auto& s : scans) {
          if (s.t < w0 || s.t > w1) continue;
          auto cur = scan_bins(s.r, s.amin, s.inc, sp2, laser_tf->getOrigin().x(), laser_tf->getOrigin().y(), flat(*laser_tf).yaw);
          if (!prev.empty()) {
            const auto a = ekf.at(t_prev2, 0.1), b = ekf.at(s.t, 0.1);
            const double g = a && b ? std::remainder(b->yaw - a->yaw, 2 * M_PI) : 0.0;
            const ScanRotResult rr = scan_rotation(prev, cur, g, sp2);
            acc_imu += g;
            if (rr.ok) acc_scan += rr.dtheta, ++n_ok;
            else acc_scan += g, ++n_bad;
            if (std::isnan(t360s) && std::fabs(acc_scan) >= 2 * M_PI) t360s = s.t;
          }
          prev.swap(cur);
          t_prev2 = s.t;
        }
        std::printf("  스캔끼리: %.1f° (IMU %.1f°, 차 %+.1f°) · 맞춘 장 %d · 못 믿어 IMU 로 %d", acc_scan * 180 / M_PI, acc_imu * 180 / M_PI,
                    (acc_imu - acc_scan) * 180 / M_PI, n_ok, n_bad);
        if (!std::isnan(t360s)) std::printf(" · 스캔끼리 360° 된 시각 %.1f s", t360s - t_begin);
        std::printf("\n");
      }
      // 한 바퀴 닫기: IMU 가 350° 를 넘으면 지금 스캔을 돌기 시작한 첫 스캔과 바로 맞춰 "360° 까지 남은 각" 을 잰다 — 중간 오차가 안 쌓임.
      // 남은 각이 0 을 지나는 시각 = 정확히 360°
      {
        const ScanRotParams sp3;
        std::vector<float> first;
        double t_first = NAN, t_close = NAN, last_res = NAN, last_t = NAN;
        for (const auto& s : scans) {
          if (s.t < w0 || s.t > w1) continue;
          auto cur = scan_bins(s.r, s.amin, s.inc, sp3, laser_tf->getOrigin().x(), laser_tf->getOrigin().y(), flat(*laser_tf).yaw);
          if (first.empty()) {
            first = cur;
            t_first = s.t;
            continue;
          }
          const auto a = ekf.at(t_first, 0.1), b = ekf.at(s.t, 0.1);
          if (!a || !b) continue;
          double imu = 0;   // 처음부터 IMU 로 돈 양 (펼침)
          {
            double prev = a->yaw;
            for (double tt = t_first; tt <= s.t; tt += 0.02) {
              const auto q = ekf.at(std::min(tt, s.t), 0.1);
              if (!q) continue;
              imu += std::remainder(q->yaw - prev, 2 * M_PI);
              prev = q->yaw;
            }
          }
          if (imu < 2 * M_PI - 10 * M_PI / 180) continue;
          const ScanRotResult rr = scan_rotation(first, cur, imu - 2 * M_PI, sp3);   // 첫 스캔에서 지금까지 회전 − 360°
          if (!rr.ok) continue;
          if (std::isnan(t_close) && !std::isnan(last_res) && last_res < 0 && rr.dtheta >= 0)
            t_close = last_t + (s.t - last_t) * (-last_res) / (rr.dtheta - last_res);
          if (std::isnan(t_close) && std::isnan(last_res) && rr.dtheta >= 0) t_close = s.t;
          last_res = rr.dtheta;
          last_t = s.t;
        }
        if (!std::isnan(t_close)) std::printf("  한 바퀴 닫기(첫 스캔과 바로 맞춤): 360° 된 시각 %.2f s\n", t_close - t_begin);
        else std::printf("  한 바퀴 닫기: 못 찾음\n");
      }
    }
    // ---- 거리 그래프 (--sonar-profile): 돈 방향 × 거리. 메아리마다 같은 때(가장 가까운 라이다 장) 같은 원뿔 안 라이다 끝점 중 센서에서 가장 가까운 거리를 견준다
    if (!sonar_profile.empty()) {
      struct Pt {
        double t, r_sonar, r_lidar;
        double yaw;
      };
      std::vector<Pt> pts;
      const double rmax_use = sonar_max > 0.0 ? sonar_max : 2.0;
      const auto mb0 = map_base(w0);
      for (const auto& r : ranges) {
        if (r.t < w0 || r.t > w1 || !std::isfinite(r.r) || r.r <= r.rmin || r.r > rmax_use) continue;
        if (!sonar_sensor.empty() && r.frame.find(sonar_sensor) == std::string::npos) continue;
        const auto it = sensor_base.find(r.frame);
        const auto mb = map_base(r.t);
        if (it == sensor_base.end() || !mb) continue;
        const Pose2 ms = compose(*mb, it->second);
        // 가장 가까운 라이다 장
        const auto sit = std::lower_bound(scans.begin(), scans.end(), r.t, [](const ScanMsg& s, double t) { return s.t < t; });
        const ScanMsg* sc = nullptr;
        if (sit != scans.end()) sc = &*sit;
        if (sit != scans.begin() && (!sc || r.t - std::prev(sit)->t < sc->t - r.t)) sc = &*std::prev(sit);
        double rl = NAN;
        if (sc && std::fabs(sc->t - r.t) < 0.15) {
          if (const auto mbl = map_base(sc->t)) {
            for (size_t k = 0; k < sc->r.size(); ++k) {
              const double d = sc->r[k];
              if (!std::isfinite(d) || d < sc->rmin || d > 6.0) continue;
              const double a = sc->amin + k * sc->inc;
              const tf2::Vector3 q = *laser_tf * tf2::Vector3(d * std::cos(a), d * std::sin(a), 0.0);
              const double px = mbl->x + std::cos(mbl->yaw) * q.x() - std::sin(mbl->yaw) * q.y() - ms.x;
              const double py = mbl->y + std::sin(mbl->yaw) * q.x() + std::cos(mbl->yaw) * q.y() - ms.y;
              if (std::fabs(std::remainder(std::atan2(py, px) - ms.yaw, 2 * M_PI)) > 0.5 * r.fov) continue;
              const double dd = std::hypot(px, py);
              if (std::isnan(rl) || dd < rl) rl = dd;
            }
          }
        }
        pts.push_back({r.t, r.r, rl, mb->yaw});
      }
      std::sort(pts.begin(), pts.end(), [](const Pt& a, const Pt& b) { return a.t < b.t; });
      // 가로: 돌기 시작부터 돈 방향(펼침)
      double acc = 0, prev = mb0 ? mb0->yaw : (pts.empty() ? 0 : pts.front().yaw);
      std::vector<double> hd;
      for (const auto& p : pts) {
        acc += std::remainder(p.yaw - prev, 2 * M_PI);
        prev = p.yaw;
        hd.push_back(acc * 180 / M_PI);
      }
      const int Wd = 1000, Ht = 420, L = 60, Bm = 40, Tp = 20, Rm = 20;
      std::vector<uint8_t> im(static_cast<size_t>(Wd) * Ht * 3, 255);
      const auto put = [&](int x, int y, uint8_t r8, uint8_t g8, uint8_t b8) {
        if (x < 0 || y < 0 || x >= Wd || y >= Ht) return;
        const size_t k = (static_cast<size_t>(y) * Wd + x) * 3;
        im[k] = r8, im[k + 1] = g8, im[k + 2] = b8;
      };
      const double xmax = 370.0, ymax = rmax_use;
      const auto X = [&](double deg) { return L + static_cast<int>((Wd - L - Rm) * std::clamp(deg, 0.0, xmax) / xmax); };
      const auto Y = [&](double m) { return Ht - Bm - static_cast<int>((Ht - Bm - Tp) * std::clamp(m, 0.0, ymax) / ymax); };
      for (double g = 0; g <= xmax; g += 45)
        for (int y = Tp; y <= Ht - Bm; ++y) put(X(g), y, 215, 215, 215);
      for (double g = 0; g <= ymax + 1e-9; g += 0.5)
        for (int x = L; x <= Wd - Rm; ++x) put(x, Y(g), 215, 215, 215);
      for (int y = Tp; y <= Ht - Bm; ++y) put(L, y, 60, 60, 60);
      for (int x = L; x <= Wd - Rm; ++x) put(x, Ht - Bm, 60, 60, 60);
      int n_both = 0, n_close = 0;
      for (size_t i = 0; i < pts.size(); ++i) {
        const int x = X(hd[i]);
        if (std::isfinite(pts[i].r_lidar) && pts[i].r_lidar <= ymax) {
          for (int dy = -2; dy <= 2; ++dy)
            for (int dx = -2; dx <= 2; ++dx) put(x + dx, Y(pts[i].r_lidar) + dy, 0, 160, 160);
          ++n_both;
          if (std::fabs(pts[i].r_lidar - pts[i].r_sonar) <= 0.10) ++n_close;
        }
      }
      for (size_t i = 0; i < pts.size(); ++i) {
        const int x = X(hd[i]), y = Y(pts[i].r_sonar);
        for (int dy = -1; dy <= 1; ++dy)
          for (int dx = -1; dx <= 1; ++dx) put(x + dx, y + dy, 220, 30, 30);
      }
      write_png(sonar_profile, Wd, Ht, im);
      std::printf("거리 그래프 %s: 메아리 %zu 개 (%.1f m 안), 같은 원뿔 안 라이다가 있는 것 %d 개 중 둘 차이 0.10 m 안 %.0f %%\n", sonar_profile.c_str(),
                  pts.size(), rmax_use, n_both, n_both ? 100.0 * n_close / n_both : 0.0);
    }
    // ---- 장착 확인 (--sonar-calib): 센서마다 방향(yaw) · 앞뒤 · 좌우를 바꿔 가며, 라이다 정답 자세에서 메아리가 "지도로 보여야 할 거리" 와
    // 얼마나 맞는지 잰다. 가까운 메아리(--sonar-max, 없으면 1.8 m — 원뿔 아래 끝이 바닥에 닿기 전)만. 높이 · 숙임(pitch)은 평면 지도로는 못 잰다.
    // 맞음 = |잰 − 보여야 할 거리| ≤ 0.10 m 비율, 오차 = 0.25 m 안 메아리의 |차| 중앙값. 지금 TF(URDF CAD 값)와 가장 좋은 값을 나란히.
    if (sonar_calib) {
      const double rmax_use = sonar_max > 0.0 ? sonar_max : 1.8;
      std::printf("초음파 장착 확인 (메아리 %.1f m 안, 원뿔 %d 광선):\n", rmax_use, cfg.tp.wp.rays);
      for (const auto& [frame, mount] : sensor_base) {
        if (!sonar_sensor.empty() && frame.find(sonar_sensor) == std::string::npos) continue;
        struct E {
          Pose2 mb;
          double r, fov;
        };
        std::vector<E> es;
        for (const auto& r : ranges) {
          if (r.frame != frame || r.t < w0 || r.t > w1 || !std::isfinite(r.r) || r.r <= r.rmin || r.r > rmax_use) continue;
          if (const auto mb = map_base(r.t)) es.push_back({*mb, r.r, r.fov});
        }
        const auto score = [&](double dyaw, double dx, double dy, double& ok, double& med) {
          std::vector<double> err;
          int n = 0, good = 0;
          Pose2 sb = mount;
          sb.x += dx;
          sb.y += dy;
          sb.yaw += dyaw;
          for (const auto& e : es) {
            const Pose2 ms = compose(e.mb, sb);
            const double rexp = expected_range(g, ms.x, ms.y, ms.yaw, e.fov, cfg.tp.wp.rays, 4.0);
            ++n;
            if (!std::isfinite(rexp)) continue;
            const double d = std::fabs(e.r - rexp);
            if (d <= 0.10) ++good;
            if (d <= 0.25) err.push_back(d);
          }
          ok = n ? static_cast<double>(good) / n : 0.0;
          med = 0.0;
          if (!err.empty()) {
            std::nth_element(err.begin(), err.begin() + err.size() / 2, err.end());
            med = err[err.size() / 2];
          }
        };
        double ok0, med0;
        score(0, 0, 0, ok0, med0);
        // 거리 치우침: 지금 TF 에서 |잰 − 보여야 할| ≤ 0.25 m 인 메아리로 잰 = a · 보여야 할 + b (최소 제곱) 와 부호 차 중앙값
        {
          std::vector<double> sd;
          double sx = 0, sy = 0, sxx = 0, sxy = 0;
          for (const auto& e : es) {
            const Pose2 ms = compose(e.mb, mount);
            const double rexp = expected_range(g, ms.x, ms.y, ms.yaw, e.fov, cfg.tp.wp.rays, 4.0);
            if (!std::isfinite(rexp) || std::fabs(e.r - rexp) > 0.25) continue;
            sd.push_back(e.r - rexp);
            sx += rexp, sy += e.r, sxx += rexp * rexp, sxy += rexp * e.r;
          }
          const double n = sd.size();
          if (n >= 10) {
            const double a = (n * sxy - sx * sy) / (n * sxx - sx * sx), b = (sy - a * sx) / n;
            std::nth_element(sd.begin(), sd.begin() + sd.size() / 2, sd.end());
            std::printf("  %s: 거리 치우침 (지금 TF, 맞는 메아리 %zu 개) 잰 − 보여야 할 중앙 %+.3f m · 잰 = %.3f × 보여야 할 %+.3f m\n", frame.c_str(),
                        sd.size(), sd[sd.size() / 2], a, b);
          }
        }
        double best_ok = -1, best_med = 0, by = 0, bx = 0, bly = 0;
        for (int a = -15; a <= 15; ++a)
          for (int ix = -4; ix <= 4; ix += 2)
            for (int iy = -4; iy <= 4; iy += 2) {
              double ok, med;
              score(a * M_PI / 180, ix * 0.01, iy * 0.01, ok, med);
              if (ok > best_ok + 1e-9 || (std::fabs(ok - best_ok) < 1e-9 && med < best_med)) {
                best_ok = ok;
                best_med = med;
                by = a;
                bx = ix * 0.01;
                bly = iy * 0.01;
              }
            }
        std::printf("  %s: 메아리 %zu 개 | 지금 TF (%.3f, %.3f) %+.1f°: 맞음 %.0f %% · 오차 중앙 %.3f m | 가장 좋음 %+d° · 앞 %+.2f · 왼 %+.2f m: 맞음 %.0f %% · 오차 %.3f m\n",
                    frame.c_str(), es.size(), mount.x, mount.y, mount.yaw * 180 / M_PI, 100 * ok0, med0, static_cast<int>(by), bx, bly,
                    100 * best_ok, best_med);
        std::printf("    방향만 바꿈 (°→맞음 %%):");
        for (int a = -15; a <= 15; a += 3) {
          double ok, med;
          score(a * M_PI / 180, 0, 0, ok, med);
          std::printf(" %+d→%.0f", a, 100 * ok);
        }
        std::printf("\n");
      }
    }
  }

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
    if (spin_tries > 0 && spin_tries < static_cast<int>(perturb.size())) perturb.resize(spin_tries);
    char range_txt[64];
    std::snprintf(range_txt, sizeof(range_txt), "±%.1f m · ±%.0f°", cfg.sp.search_xy, cfg.sp.search_yaw * 180 / M_PI);
    std::printf("제자리 한 바퀴 시험 (시각 밀기 %.2f s, 찾는 범위 %s, 받아들임 2 등/1 등 ≥ %.2f · 맞음 ≥ %.0f %%):\n",
                cfg.spin_stamp_offset, spin_global ? "지도 전체 · 모든 방향" : range_txt, cfg.sp.min_ratio,
                100 * cfg.sp.min_inlier);
    int n_try = 0, n_acc = 0, n_acc_ok = 0, n_acc_bad = 0, n_ok_rej = 0;
    SpinParams spin_p = cfg.sp;
    if (spin_flat) spin_p.arc_points = 1;   // 펴진 점은 원뿔 폭 0 — 호 점이 다 같은 자리
    if (spin_beam > 0.0) spin_p.beam_weight = spin_beam;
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
      // 시작 정답: 돌기 시작 전 3 s 안 마지막 정답 map → odom. 도는 동안 odom 방향이 IMU 만큼 더 세어(0.7 %) 정답 map → odom 이
      //   한 바퀴에 2 ~ 3° 바뀐다 — 돌다 끝날 무렵 정답을 쓰면 시작 자세와 그만큼 다르다(11-28 확인: 최대 1.9° · 0.12 m).
      //   찾는 답은 시작 때 odom 틀(돈 양을 고친 메아리)의 자세다. 돌기 앞 정답이 없으면 시험하지 않는다
      std::optional<Pose2> tb, mo_pre, mo_post;
      const auto ob0 = ekf.at(t0, 0.1);
      for (size_t i = 0; i < truth_mo.t.size(); ++i) {
        const double tt = truth_mo.t[i];
        if (tt <= t0 && t0 - tt <= 3.0) mo_pre = truth_mo.p[i];
        if (tt >= t1 && tt - t1 <= 3.0 && !mo_post) mo_post = truth_mo.p[i];
      }
      if (mo_pre && ob0) tb = compose(*mo_pre, *ob0);
      // 초음파 높이 지도 (--spin-sonar-ref): 이 구간 ± spin_ref_excl s 밖 메아리만 — 찾을 회전의 메아리는 안 씀
      std::optional<Grid> g_ref;
      std::optional<DistField> d_ref;
      if (spin_ref > 0.0) {
        SonarMap sm = sonar_map_like(g);
        SonarMapParams smp;
        int used = 0;
        for (const auto& r : ranges) {
          if (r.t > t0 - spin_ref_excl && r.t < t1 + spin_ref_excl) continue;
          if (!std::isfinite(r.r) || r.r <= r.rmin || r.r >= cfg.echo_max_ratio * r.rmax || r.r > spin_p.beam_max) continue;
          const auto it = sensor_base.find(r.frame);
          if (it == sensor_base.end() || truth_mo.t.empty()) continue;
          const size_t k = std::lower_bound(truth_mo.t.begin(), truth_mo.t.end(), r.t) - truth_mo.t.begin();
          size_t b = k < truth_mo.t.size() ? k : truth_mo.t.size() - 1;
          if (k > 0 && (k >= truth_mo.t.size() || r.t - truth_mo.t[k - 1] < truth_mo.t[k] - r.t)) b = k - 1;
          if (std::fabs(truth_mo.t[b] - r.t) > 1.0) continue;   // 정답이 가까운 메아리만
          const auto ob = ekf.at(r.t + cfg.spin_stamp_offset, 0.1);
          if (!ob) continue;
          const Pose2 ms = compose(compose(truth_mo.p[b], *ob), it->second);
          sonar_map_add(sm, ms.x, ms.y, ms.yaw, r.r, r.fov, smp);
          ++used;
        }
        g_ref = g;
        int added = 0;
        for (size_t i = 0; i < g_ref->data.size(); ++i)
          if (sm.lo[i] > spin_ref && g_ref->data[i] < g_ref->occupied_threshold) g_ref->data[i] = 100, ++added;
        d_ref = make_dist_field(*g_ref, cfg.dist_cap);
        std::printf("  초음파 높이 지도: 구간 ±%.0f s 밖 메아리 %d 개 → 라이다 지도에 없는 칸 %d 개 더함 (로그 승산 > %.2f)\n", spin_ref_excl, used, added, spin_ref);
        if (!spin_ref_png.empty()) {
          std::vector<uint8_t> im(static_cast<size_t>(g.width) * g.height * 3, 255);
          for (int y = 0; y < g.height; ++y)
            for (int x = 0; x < g.width; ++x) {
              const size_t i = static_cast<size_t>(y) * g.width + x, o = (static_cast<size_t>(g.height - 1 - y) * g.width + x) * 3;
              uint8_t c[3] = {255, 255, 255};
              if (g.data[i] < 0) c[0] = c[1] = c[2] = 205;
              if (g.data[i] >= g.occupied_threshold) c[0] = c[1] = c[2] = 40;
              else if (g_ref->data[i] >= g.occupied_threshold) c[0] = 220, c[1] = 30, c[2] = 30;
              if (tb && std::hypot((x + 0.5) * g.resolution + g.origin_x - tb->x, (y + 0.5) * g.resolution + g.origin_y - tb->y) < 0.08) c[0] = 0, c[1] = 160, c[2] = 0;
              std::copy(c, c + 3, im.begin() + o);
            }
          char fn[512];
          std::snprintf(fn, sizeof(fn), "%s_%.0f.png", spin_ref_png.c_str(), t0 - t_begin);
          write_png(fn, g.width, g.height, im);
        }
      }
      const Grid& gs = g_ref ? *g_ref : g;
      const DistField& ds = d_ref ? *d_ref : dist;
      // 시작부터 돈 양(부호 있음 · 펼침) — EKF 샘플을 이어 셈. 메아리 자세의 돈 양 고치기에 쓴다
      std::vector<std::pair<double, double>> turn_at;
      {
        double cum = 0.0;
        std::optional<double> last;
        for (size_t i = 0; i < ekf.t.size(); ++i) {
          if (ekf.t[i] < t0 - 0.5 || ekf.t[i] > t1 + 0.5) continue;
          if (last) cum += std::remainder(ekf.p[i].yaw - *last, 2 * M_PI);
          last = ekf.p[i].yaw;
          turn_at.emplace_back(ekf.t[i], cum);
        }
      }
      auto turned_since_t0 = [&](double t) {
        if (turn_at.empty()) return 0.0;
        auto interp = [&](double q) {
          const auto it = std::lower_bound(turn_at.begin(), turn_at.end(), std::make_pair(q, -1e300));
          if (it == turn_at.begin()) return it->second;
          if (it == turn_at.end()) return turn_at.back().second;
          const auto& a = *(it - 1);
          const auto& b = *it;
          return a.second + (b.second - a.second) * (q - a.first) / std::max(1e-9, b.first - a.first);
        };
        return interp(t) - interp(t0);
      };
      if (turned < 1.5) continue;   // 90° 도 안 돈 구간은 안 봄
      std::printf("  구간 %.1f ~ %.1f s: 회전 %.0f° · %.0f°/s · odom 이동 %.2f m", t0 - t_begin, t1 - t_begin, turned * 180 / M_PI,
                  turned * 180 / M_PI / std::max(0.1, t1 - t0), moved);
      if (!tb || !ob0) {
        std::printf(" — 시작 정답 없음(돌기 전 3 s 안 라이다 정답 없음), 건너뜀\n");
        continue;
      }
      // odom 좌표 센서 자세 (메아리 시각 + 밀기)
      struct OdomEcho {
        Pose2 s;
        double r, fov;
        std::string frame;
        double t;
      };
      std::vector<OdomEcho> oe;
      for (const auto& r : ranges) {
        if (r.t < t0 || r.t > t1 || !std::isfinite(r.r) || r.r <= r.rmin || r.r >= cfg.echo_max_ratio * r.rmax) continue;
        const auto it = sensor_base.find(r.frame);
        const double te = r.t + cfg.spin_stamp_offset;
        const auto ob = ekf.at(te, 0.1);
        if (it == sensor_base.end() || !ob) continue;
        const Pose2 bs = spin_scaled_base(*ob, ob0->yaw, turned_since_t0(te), cfg.spin_imu_scale);
        oe.push_back({compose(bs, it->second), r.r, r.fov, r.frame, r.t});
      }
      // 빔 모순용: 돌기 구간 메아리 전부 (메아리 없음 = +inf 포함) — odom 틀 센서 자세
      std::vector<SonarBeam> obeams;
      if (spin_beam > 0.0 || spin_refine)
        for (const auto& r : ranges) {
          if (r.t < t0 || r.t > t1 || r.r <= r.rmin) continue;
          const auto it = sensor_base.find(r.frame);
          const double te = r.t + cfg.spin_stamp_offset;
          const auto ob = ekf.at(te, 0.1);
          if (it == sensor_base.end() || !ob) continue;
          const Pose2 m = compose(spin_scaled_base(*ob, ob0->yaw, turned_since_t0(te), cfg.spin_imu_scale), it->second);
          const bool none = !std::isfinite(r.r) || r.r >= cfg.echo_max_ratio * r.rmax;
          obeams.push_back({m.x, m.y, m.yaw, none ? std::numeric_limits<double>::infinity() : r.r, r.fov});
        }
      // --spin-rcd: 센서마다 시각 순으로 같은 거리 무리(RCD)를 묶어 가운데 메아리 하나만 (원뿔 폭 0 — 정면으로 본 방향에 반사점). 혼자인 메아리는 버림
      if (spin_rcd > 0.0) {
        std::map<std::string, std::vector<const OdomEcho*>> by;
        for (const auto& e : oe) by[e.frame].push_back(&e);
        std::vector<OdomEcho> keep;
        for (auto& [fr, v] : by) {
          std::sort(v.begin(), v.end(), [](const OdomEcho* a, const OdomEcho* b) { return a->t < b->t; });
          size_t i = 0;
          while (i < v.size()) {
            size_t j = i + 1;
            double sum = v[i]->r;
            while (j < v.size() && v[j]->t - v[j - 1]->t < 0.3 && std::fabs(v[j]->r - sum / (j - i)) <= spin_rcd) sum += v[j++]->r;
            if (j - i >= 2) {
              std::vector<double> rs;
              for (size_t k = i; k < j; ++k) rs.push_back(v[k]->r);
              std::nth_element(rs.begin(), rs.begin() + rs.size() / 2, rs.end());
              OdomEcho m = *v[(i + j - 1) / 2];
              m.r = rs[rs.size() / 2];
              m.fov = 0.0;
              keep.push_back(m);
            }
            i = j;
          }
        }
        std::printf(" · RCD %.2f m: %zu 개 → 가운데 %zu 개", spin_rcd, oe.size(), keep.size());
        oe.swap(keep);
      }
      // --spin-flat: 호를 편 벽 선분(odom 틀) → 선분 위 3 cm 점마다 원뿔 폭 0 메아리 (본 자리 → 점). 펴진 벽과 지도 벽의 거리로 매김
      if (spin_flat) {
        std::map<std::string, int> sid;
        std::vector<FlatEcho> fe;
        for (const auto& e : oe) {
          const int id = sid.emplace(e.frame, static_cast<int>(sid.size())).first->second;
          fe.push_back({id, e.t, e.s.x, e.s.y, e.s.yaw, e.r, e.fov});
        }
        std::vector<FlatWall> walls;
        if (spin_hough) {   // 벽 선 = 호들의 공통 접선. RCD 면 도는 방향 폭이 min_span 넘는 무리(벽을 정면으로 지난 순간)의 메아리만
          std::vector<FlatEcho> src;
          for (const auto& e : fe)
            if (e.r <= flat_params.max_range) src.push_back(e);
          std::vector<SonarEcho2> votes;
          if (spin_rcd_hough) {
            for (const auto& gr : sonar_rcd_groups(src, flat_params.rcd_tol, flat_params.rcd_gap, flat_params.rcd_min)) {
              double span = 0.0;
              for (size_t q = 1; q < gr.size(); ++q) span += std::fabs(std::remainder(src[gr[q]].syaw - src[gr[q - 1]].syaw, 2 * M_PI));
              if (span < flat_params.min_span) continue;
              for (size_t q : gr) votes.push_back({src[q].sx, src[q].sy, src[q].syaw, src[q].r, src[q].fov});
            }
          } else {
            for (const auto& e : src) votes.push_back({e.sx, e.sy, e.syaw, e.r, e.fov});
          }
          for (const auto& l : sonar_hough_lines(votes, ob0->x, ob0->y, line_params)) {
            FlatWall w;
            w.x0 = l.x0, w.y0 = l.y0, w.x1 = l.x1, w.y1 = l.y1, w.vx = ob0->x, w.vy = ob0->y, w.echoes = l.support, w.groups = 1;
            walls.push_back(w);
          }
        } else {
          walls = sonar_flatten(fe, flat_params);
        }
        std::vector<OdomEcho> keep;
        for (const auto& q : sonar_flat_points(walls, 0.03)) {
          const double dx = q.px - q.vx, dy = q.py - q.vy;
          keep.push_back({Pose2{q.vx, q.vy, std::atan2(dy, dx)}, std::hypot(dx, dy), 0.0, "flat", 0.0});
        }
        int nh = 0;
        for (const auto& w : walls) nh += w.groups >= 2;
        std::printf(" · 펴기: 메아리 %zu 개 → 벽 선분 %zu 개(무리 여럿을 이음 %d) · 점 %zu 개", oe.size(), walls.size(), nh, keep.size());
        oe.swap(keep);
      }
      std::printf(" · 메아리 %zu 개\n", oe.size());
      std::printf("    시작 %.2f s 정답 로봇 자세 (%.3f, %.3f, %+.1f°) — 그림: --sonar-window %.2f,%.2f --sonar-pose x,y,yaw\n", t0 - t_begin, tb->x,
                  tb->y, tb->yaw * 180 / M_PI, t0 - t_begin, t1 - t_begin);
      // 정답 map → odom 이 돌기 앞 → 뒤 얼마나 돌았나 vs imu_scale 로 예상한 값 (odom 이 더 센 만큼 반대로)
      if (mo_post) {
        const double t_turn = turned_since_t0(t1);
        std::printf("    정답 map → odom 방향 돌기 앞 → 뒤 %+.2f° · imu_scale %.4f 로 예상 %+.2f°\n",
                    std::remainder(mo_post->yaw - mo_pre->yaw, 2 * M_PI) * 180 / M_PI, cfg.spin_imu_scale,
                    -(1.0 - cfg.spin_imu_scale) * t_turn * 180 / M_PI);
      }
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
        std::vector<SonarBeam> beams;
        for (const auto& b : obeams) {
          const Pose2 m = compose(mo, Pose2{b.x, b.y, b.yaw});
          beams.push_back({m.x, m.y, m.yaw, b.r, b.fov});
        }
        const SpinResult r = spin_global ? spin_localize_global(ds, gs, hits, wrong.x, wrong.y, turned, spin_p, beams)
                                         : spin_localize(ds, gs, hits, wrong.x, wrong.y, turned, spin_p);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
        // 정답 자세의 같은 비용 (찾은 답이 정답보다 지도에 더 잘 맞으면 메아리만으로는 못 가림)
        double truth_cost = 0.0, truth_in = 0.0;
        {
          const detail::SpinArc arc = detail::spin_arcs(hits, wrong.x, wrong.y, std::max(1, spin_p.arc_points));   // 받아들임 판정과 같은 비용 (빈 곳 증거 없음)
          std::vector<double> md;
          detail::spin_min_dist(ds, arc, std::max(1, spin_p.arc_points), wrong.x, wrong.y, tb->x - wrong.x, tb->y - wrong.y,
                                tb->yaw - wrong.yaw, md);
          truth_cost = detail::spin_cost(md, cfg.sp.gate);
          for (double v : md) truth_in += v <= cfg.sp.inlier_dist ? 1.0 / md.size() : 0.0;
        }
        if (r.has_alt && (&d == &perturb.front()))
          std::printf("    (첫 판 2 등 골: (%.3f, %.3f, %+.1f°) — 정답과 %.2f m · %+.1f° · 비용 %.4f)\n", wrong.x + r.alt_dx, wrong.y + r.alt_dy,
                      std::remainder(wrong.yaw + r.alt_dyaw, 2 * M_PI) * 180 / M_PI, std::hypot(wrong.x + r.alt_dx - tb->x, wrong.y + r.alt_dy - tb->y),
                      std::remainder(wrong.yaw + r.alt_dyaw - tb->yaw, 2 * M_PI) * 180 / M_PI, r.alt_cost);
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
        std::printf("    틀어서 %.2f m · %+3.0f° → 찾음 %.2f m · %+5.1f° %s (%.3f, %.3f, %+.1f°) | 2 등/1 등 %.2f · 맞음 %.0f %% · 골 %d · 비용 %.4f (정답 %.4f · 맞음 %.0f %%) · %.0f ms · %s\n",
                    std::hypot(d[0], d[1]), d[2], std::hypot(ex, ey), eyaw, good ? "✅" : "❌", wrong.x + r.dx, wrong.y + r.dy,
                    std::remainder(wrong.yaw + r.dyaw, 2 * M_PI) * 180 / M_PI, r.ratio, 100 * r.inlier, r.basins, r.cost, truth_cost, 100 * truth_in, ms,
                    r.accepted ? "받아들임" : ("안 받아들임: " + r.why).c_str());
        if (spin_refine && r.inlier > 0.0) {
          const auto c1 = std::chrono::steady_clock::now();
          const BeamRefineResult q = spin_beam_refine(gs, beams, wrong.x, wrong.y, r.dx, r.dy, r.dyaw, BeamRefineParams{});
          const double qms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c1).count();
          const double qx = wrong.x + q.dx, qy = wrong.y + q.dy, qyaw = std::remainder(wrong.yaw + q.dyaw, 2 * M_PI);
          const double qe = std::hypot(qx - tb->x, qy - tb->y), qa = std::remainder(qyaw - tb->yaw, 2 * M_PI) * 180 / M_PI;
          std::printf("      빔으로 다시 맞춤 → %.2f m · %+5.1f° %s (%.3f, %.3f, %+.1f°) | 비용 %.5f → %.5f · 빔 %zu 개 · %.0f ms%s\n", qe, qa,
                      qe <= 0.10 && std::fabs(qa) <= 3.0 ? "✅" : "❌", qx, qy, qyaw * 180 / M_PI, q.cost0, q.cost, beams.size(), qms,
                      q.ok ? "" : " · 못 맞춤");
          if (spin_global) {   // 후보 모두 다시 맞춰 고르기 (smoke_search 가 사전 없이 첫 위치를 잡는 방식)
            const auto c2 = std::chrono::steady_clock::now();
            const BeamLocateResult l = spin_beam_locate(gs, beams, wrong.x, wrong.y, r.cands, BeamRefineParams{}, spin_p.alt_xy, spin_p.alt_yaw);
            const double lms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c2).count();
            const double lx = wrong.x + l.best.dx, ly = wrong.y + l.best.dy, lyaw = std::remainder(wrong.yaw + l.best.dyaw, 2 * M_PI);
            const double le = std::hypot(lx - tb->x, ly - tb->y), la = std::remainder(lyaw - tb->yaw, 2 * M_PI) * 180 / M_PI;
            std::printf("      후보 %d 개 중 고름 → %.2f m · %+5.1f° %s (%.3f, %.3f, %+.1f°) | 비용 %.5f · 2 등/1 등 %.2f", l.tried, le, la,
                        le <= 0.10 && std::fabs(la) <= 3.0 ? "✅" : "❌", lx, ly, lyaw * 180 / M_PI, l.best.cost, l.ratio);
            if (std::isfinite(l.ratio))
              std::printf(" (2 등은 정답과 %.2f m · %+.0f°)", std::hypot(wrong.x + l.alt_dx - tb->x, wrong.y + l.alt_dy - tb->y),
                          std::remainder(wrong.yaw + l.alt_dyaw - tb->yaw, 2 * M_PI) * 180 / M_PI);
            std::printf(" · %.0f ms\n", lms);
          }
        }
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
