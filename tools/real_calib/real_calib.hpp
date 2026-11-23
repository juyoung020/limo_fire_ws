// 실물 측정 → 시뮬 파라미터 후보. ROS 의존 없음. CSV 줄은 쉼표로 가르고 첫 줄은 머리글(무시).
//   echo : angle_deg,true_m,range_m[,material]   range 가 비었거나 inf·nan·0 이면 메아리 없음
//   slip : true_m,odom_m                          줄자로 잰 실제 이동량 대 /odom 이동량
//   drift: t_s,yaw_deg                            정지(또는 일정 주행) 때 IMU yaw 기록
//   range: true_m,range_m                         정면 상자까지 줄자 거리 대 초음파 /ultrasonic/<이름> 값 (센서 하나에 파일 하나)
//   motion: limo_fire_sim motion_export 표 (머리글 이름으로 열을 찾음: t, odom_v, odom_w, odom_x, odom_y, odom_yaw, imu_yaw, lo_x, lo_y, lo_yaw)
//          → 움직인 구간마다 바퀴·IMU·라이다 이동량 비교(직진 거리 배율·회전 배율), 오래 선 구간의 IMU yaw 드리프트
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace real_calib {

inline std::vector<std::string> split(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == ',') { out.push_back(cur); cur.clear(); }
    else if (c != '\r' && c != '\n') cur += c;
  }
  out.push_back(cur);
  return out;
}

inline std::optional<double> num(const std::string& s) {
  if (s.empty()) return std::nullopt;
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (end == s.c_str() || *end != '\0') return std::nullopt;
  return v;
}

struct Stat {
  size_t n = 0;
  double mean = 0, sd = 0;
};
inline Stat stat(const std::vector<double>& v) {
  Stat s;
  s.n = v.size();
  if (v.empty()) return s;
  for (double x : v) s.mean += x;
  s.mean /= static_cast<double>(v.size());
  if (v.size() > 1) {
    double q = 0;
    for (double x : v) q += (x - s.mean) * (x - s.mean);
    s.sd = std::sqrt(q / static_cast<double>(v.size() - 1));
  }
  return s;
}

// ---- echo ----
struct EchoRow {
  double angle, true_m;
  std::optional<double> range;   // 없으면 메아리 없음
};

inline std::vector<EchoRow> read_echo(std::istream& in, size_t* skipped = nullptr) {
  std::vector<EchoRow> rows;
  std::string line;
  bool first = true;
  size_t bad = 0;
  while (std::getline(in, line)) {
    if (first) { first = false; if (!num(split(line)[0])) continue; }   // 머리글
    if (line.empty() || line == "\r") continue;
    const auto f = split(line);
    const auto a = f.size() > 0 ? num(f[0]) : std::nullopt, t = f.size() > 1 ? num(f[1]) : std::nullopt;
    if (!a || !t || f.size() < 3) { ++bad; continue; }
    EchoRow r{*a, *t, std::nullopt};
    const auto rg = num(f[2]);
    if (rg && std::isfinite(*rg) && *rg > 0.0) r.range = *rg;
    rows.push_back(r);
  }
  if (skipped) *skipped = bad;
  return rows;
}

struct AngleBin {
  double angle;
  size_t n = 0, echoes = 0;
  double rate() const { return n ? static_cast<double>(echoes) / static_cast<double>(n) : 0.0; }
  double bias = 0, sd = 0, sd_rel = 0;   // 메아리 온 것만: 잰 − 참, 표준편차(m), 참거리에 대한 비율
};

inline std::vector<AngleBin> by_angle(const std::vector<EchoRow>& rows) {
  std::map<long, std::vector<const EchoRow*>> g;
  for (const auto& r : rows) g[std::lround(r.angle * 10.0)].push_back(&r);   // 0.1° 로 묶음
  std::vector<AngleBin> out;
  for (const auto& [k, v] : g) {
    AngleBin b;
    b.angle = static_cast<double>(k) / 10.0;
    b.n = v.size();
    std::vector<double> err, rel;
    for (const auto* r : v)
      if (r->range) { ++b.echoes; err.push_back(*r->range - r->true_m); rel.push_back((*r->range - r->true_m) / r->true_m); }
    const Stat e = stat(err);
    b.bias = e.mean;
    b.sd = e.sd;
    b.sd_rel = stat(rel).sd;
    out.push_back(b);
  }
  return out;
}

// 메아리 비율이 문턱 이상으로 이어지는 마지막 각도(hard 문턱 후보)와 처음 ≤ zero_rate 가 되는 각도(soft 끝 후보). 없으면 NaN
struct EchoShape {
  double full_deg = std::numeric_limits<double>::quiet_NaN();   // 이 각도까지는 늘 메아리 (비율 ≥ full_rate)
  double none_deg = std::numeric_limits<double>::quiet_NaN();   // 이 각도부터는 거의 없음 (비율 ≤ zero_rate)
};
inline EchoShape echo_shape(const std::vector<AngleBin>& bins, double full_rate = 0.95, double zero_rate = 0.05) {
  EchoShape s;
  // 각도 순으로 본다. full: 처음부터 이어서 full_rate 이상인 마지막 각도. none: full 뒤에 처음 zero_rate 이하
  size_t i = 0;
  while (i < bins.size() && bins[i].rate() >= full_rate) { s.full_deg = bins[i].angle; ++i; }
  for (; i < bins.size(); ++i)
    if (bins[i].rate() <= zero_rate) { s.none_deg = bins[i].angle; break; }
  return s;
}

// 노이즈: 작은 각도(정면)에서 참거리마다 잰 − 참 의 평균(편향)·표준편차
struct DistBin {
  double true_m;
  size_t n = 0;
  double bias = 0, sd = 0;
};
inline std::vector<DistBin> by_distance(const std::vector<EchoRow>& rows, double max_angle) {
  std::map<long, std::vector<double>> g;
  for (const auto& r : rows)
    if (std::fabs(r.angle) <= max_angle && r.range) g[std::lround(r.true_m * 100.0)].push_back(*r.range - r.true_m);
  std::vector<DistBin> out;
  for (const auto& [k, v] : g) {
    const Stat s = stat(v);
    out.push_back({static_cast<double>(k) / 100.0, s.n, s.mean, s.sd});
  }
  return out;
}

// ---- slip ----
struct Slip {
  Stat ratio;   // 참 / odom
};
inline std::optional<Slip> read_slip(std::istream& in, size_t* used = nullptr) {
  std::vector<double> r;
  std::string line;
  while (std::getline(in, line)) {
    const auto f = split(line);
    if (f.size() < 2) continue;
    const auto t = num(f[0]), o = num(f[1]);
    if (!t || !o || *o == 0.0) continue;   // 머리글·빈 줄·0 나누기
    r.push_back(*t / *o);
  }
  if (used) *used = r.size();
  if (r.empty()) return std::nullopt;
  return Slip{stat(r)};
}

// ---- drift ----
struct Drift {
  double deg_per_min = 0, resid_sd_deg = 0;
  size_t n = 0;
};
inline std::optional<Drift> read_drift(std::istream& in) {
  std::vector<double> t, y;
  std::string line;
  while (std::getline(in, line)) {
    const auto f = split(line);
    if (f.size() < 2) continue;
    const auto a = num(f[0]), b = num(f[1]);
    if (!a || !b) continue;
    double v = *b;
    if (!y.empty()) {   // 360° 넘김 펴기
      while (v - y.back() > 180.0) v -= 360.0;
      while (v - y.back() < -180.0) v += 360.0;
    }
    t.push_back(*a);
    y.push_back(v);
  }
  if (t.size() < 3) return std::nullopt;
  const double n = static_cast<double>(t.size());
  double mt = 0, my = 0;
  for (size_t i = 0; i < t.size(); ++i) { mt += t[i]; my += y[i]; }
  mt /= n;
  my /= n;
  double sxy = 0, sxx = 0;
  for (size_t i = 0; i < t.size(); ++i) { sxy += (t[i] - mt) * (y[i] - my); sxx += (t[i] - mt) * (t[i] - mt); }
  if (sxx <= 0) return std::nullopt;
  const double slope = sxy / sxx;   // deg / s
  double q = 0;
  for (size_t i = 0; i < t.size(); ++i) { const double e = y[i] - (my + slope * (t[i] - mt)); q += e * e; }
  return Drift{slope * 60.0, std::sqrt(q / (n - 1.0)), t.size()};
}

// ---- range ----
// 참 = a × 잰 값 + b 최소제곱 (잰 값에 곱해 쓰는 방향 — 다리 ultrasonic.scale·offset_m 과 같은 꼴). 메아리 없음 줄은 센다
struct RangeRow {
  double true_m, range_m;
};
inline std::vector<RangeRow> read_range(std::istream& in, size_t* no_echo = nullptr) {
  std::vector<RangeRow> rows;
  std::string line;
  size_t miss = 0;
  while (std::getline(in, line)) {
    const auto f = split(line);
    if (f.size() < 2) continue;
    const auto t = num(f[0]);
    if (!t || *t <= 0.0) continue;   // 머리글·빈 줄
    const auto r = num(f[1]);
    if (!r || !std::isfinite(*r) || *r <= 0.0) { ++miss; continue; }
    rows.push_back({*t, *r});
  }
  if (no_echo) *no_echo = miss;
  return rows;
}

struct LineFit {
  double a = 1.0, b = 0.0;
  size_t n = 0, distances = 0;   // 줄 수, 서로 다른 참거리(cm 단위) 수
};
inline std::optional<LineFit> fit_range(const std::vector<RangeRow>& rows) {
  if (rows.size() < 2) return std::nullopt;
  const double n = static_cast<double>(rows.size());
  double mx = 0, my = 0;
  std::map<long, int> d;
  for (const auto& r : rows) { mx += r.range_m; my += r.true_m; d[std::lround(r.true_m * 100.0)] = 1; }
  mx /= n;
  my /= n;
  double sxy = 0, sxx = 0;
  for (const auto& r : rows) { sxy += (r.range_m - mx) * (r.true_m - my); sxx += (r.range_m - mx) * (r.range_m - mx); }
  if (d.size() < 2 || sxx <= 0.0) return std::nullopt;   // 거리 하나로는 기울기를 못 정함
  LineFit f;
  f.a = sxy / sxx;
  f.b = my - f.a * mx;
  f.n = rows.size();
  f.distances = d.size();
  return f;
}

// 오차(보정 값 − 참)의 거리별 평균·σ 와 전체 RMS
struct RangeErr {
  std::vector<DistBin> bins;
  double rms = 0;
};
inline RangeErr range_error(const std::vector<RangeRow>& rows, double a, double b) {
  std::map<long, std::vector<double>> g;
  double q = 0;
  for (const auto& r : rows) {
    const double e = a * r.range_m + b - r.true_m;
    g[std::lround(r.true_m * 100.0)].push_back(e);
    q += e * e;
  }
  RangeErr out;
  for (const auto& [k, v] : g) {
    const Stat s = stat(v);
    out.bins.push_back({static_cast<double>(k) / 100.0, s.n, s.mean, s.sd});
  }
  out.rms = rows.empty() ? 0.0 : std::sqrt(q / static_cast<double>(rows.size()));
  return out;
}

// 측정할 때 다리에 이미 scale0·offset0 이 걸려 있었으면 새 값 = 두 직선을 이은 것
inline LineFit compose(const LineFit& fit, double scale0, double offset0) {
  LineFit c = fit;
  c.a = fit.a * scale0;
  c.b = fit.a * offset0 + fit.b;
  return c;
}

// ---- motion (motion_export 표) ----
struct MotionRow {
  double t, v, w, ox, oy, oyaw, iyaw, lx, ly, lyaw;   // 없으면 NaN
};
inline std::optional<std::vector<MotionRow>> read_motion(std::istream& in, std::string* missing = nullptr) {
  std::string line;
  if (!std::getline(in, line)) return std::nullopt;
  const auto head = split(line);
  auto col = [&](const char* n) -> int {
    for (size_t i = 0; i < head.size(); ++i) if (head[i] == n) return static_cast<int>(i);
    return -1;
  };
  const char* need[] = {"t", "odom_v", "odom_w", "odom_x", "odom_y", "odom_yaw", "imu_yaw"};
  for (const char* n : need)
    if (col(n) < 0) { if (missing) *missing = n; return std::nullopt; }
  const int c[10] = {col("t"), col("odom_v"), col("odom_w"), col("odom_x"), col("odom_y"), col("odom_yaw"), col("imu_yaw"),
                     col("lo_x"), col("lo_y"), col("lo_yaw")};
  std::vector<MotionRow> rows;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  while (std::getline(in, line)) {
    const auto f = split(line);
    double v[10];
    for (int k = 0; k < 10; ++k) {
      const auto x = (c[k] >= 0 && c[k] < static_cast<int>(f.size())) ? num(f[c[k]]) : std::nullopt;
      v[k] = x ? *x : nan;   // "nan" 글자도 strtod 가 NaN 으로 읽음
    }
    if (std::isnan(v[0])) continue;
    rows.push_back({v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9]});
  }
  return rows;
}

// 움직인 구간: 바퀴 |v| > v_eps 또는 |ω| > w_eps 인 줄이 이어지고, still_s 넘게 서 있으면 끝. 앞뒤 선 줄의 자세로 이동량을 잰다
struct Run {
  double t0, t1;
  double d_odom, d_lidar;            // m (직선 거리)
  double yaw_odom, yaw_imu, yaw_lidar;   // rad (편 각의 차)
};
inline std::vector<Run> find_runs(const std::vector<MotionRow>& r, double v_eps = 0.01, double w_eps = 0.02, double still_s = 0.5) {
  std::vector<Run> out;
  size_t i = 0;
  auto moving = [&](size_t k) { return std::fabs(r[k].v) > v_eps || std::fabs(r[k].w) > w_eps; };
  while (i < r.size()) {
    while (i < r.size() && !moving(i)) ++i;
    if (i >= r.size()) break;
    const size_t a = i == 0 ? 0 : i - 1;   // 움직이기 직전 선 줄
    size_t last_move = i, k = i;
    while (k < r.size()) {
      if (moving(k)) last_move = k;
      else if (r[k].t - r[last_move].t > still_s) break;
      ++k;
    }
    const size_t b = k < r.size() ? k : r.size() - 1;   // 선 지 still_s 지난 줄 (끝까지 갔으면 마지막 줄)
    Run run;
    run.t0 = r[a].t;
    run.t1 = r[b].t;
    run.d_odom = std::hypot(r[b].ox - r[a].ox, r[b].oy - r[a].oy);
    run.d_lidar = std::hypot(r[b].lx - r[a].lx, r[b].ly - r[a].ly);
    run.yaw_odom = r[b].oyaw - r[a].oyaw;
    run.yaw_imu = r[b].iyaw - r[a].iyaw;
    run.yaw_lidar = r[b].lyaw - r[a].lyaw;
    out.push_back(run);
    i = k;
  }
  return out;
}

// 선 구간(min_s 이상)마다 IMU yaw 직선 기울기 (°/min). 정지 중 자이로 바이어스가 yaw 를 얼마나 끄는지
struct StillDrift {
  double t0, t1, deg_per_min;
};
inline std::vector<StillDrift> still_drift(const std::vector<MotionRow>& r, double min_s = 30.0, double v_eps = 0.01, double w_eps = 0.02) {
  std::vector<StillDrift> out;
  size_t i = 0;
  while (i < r.size()) {
    while (i < r.size() && (std::fabs(r[i].v) > v_eps || std::fabs(r[i].w) > w_eps)) ++i;
    size_t k = i;
    while (k < r.size() && std::fabs(r[k].v) <= v_eps && std::fabs(r[k].w) <= w_eps) ++k;
    if (k > i + 2 && r[k - 1].t - r[i].t >= min_s) {
      std::ostringstream o;
      o.precision(12);
      o << "t,yaw\n";
      for (size_t j = i; j < k; ++j) if (std::isfinite(r[j].iyaw)) o << r[j].t << "," << r[j].iyaw * 180.0 / M_PI << "\n";
      std::istringstream in(o.str());
      if (const auto d = read_drift(in)) out.push_back({r[i].t, r[k - 1].t, d->deg_per_min});
    }
    i = k;
  }
  return out;
}

}  // namespace real_calib
