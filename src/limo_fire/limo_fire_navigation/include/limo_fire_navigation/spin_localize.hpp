// 제자리 한 바퀴 초음파로 연기 모드 시작 자세 찾기 — 라이다 없이(연기가 이미 짙을 때) 시작 자세를 고친다.
// ROS 의존 없음. 노드(smoke_mode_node.cpp)와 실물 녹화 다시 돌리기(smoke_replay.cpp --spin)가 같은 이 코드를 쓴다.
//
// 왜 한 바퀴인가: 초음파는 앞 좌우 2 개라 서 있으면 한 번에 점 2 개뿐 — 시작 자세를 못 가린다
//   (2026-11-25 녹화 실험: 서 있으면 0.4 ~ 0.6 m · 10° 틀린 자리를 고름). 제자리에서 한 바퀴 돌면 둘레 벽 전부를 훑어
//   벽 모양 하나가 된다 → 지도에 맞춘다. 돌 때 바퀴 + IMU 는 거의 안 밀리므로(제자리) 메아리끼리 단단히 묶인다.
//   달리며 돌면 그동안 odom 이 밀려 안 맞았다(같은 실험, 0.2 ~ 0.7 m).
//
// 방법 (spin_scan 실험 match.py 를 옮김)
//   메아리 = 원뿔(fov) 안 가장 가까운 벽 → 잰 거리 r 의 호(arc_points 개 점) 위 어딘가에 벽이 있어야 한다.
//   메아리 하나 비용 = min(호 점들의 벽 거리 중 가장 작은 것, gate)²  — 지도에 없는 물체·헛메아리는 gate 로 막힌다.
//   후보 = 지금 추정(사전)을 로봇 자리 (cx, cy) 둘레로 dyaw 돌리고 (dx, dy) 옮긴 것 (entry_check.hpp align_apply 와 같은 뜻).
//   ±search 를 거칠게(coarse) 훑어 가장 낮은 비용 → 그 둘레를 곱게(fine) 훑는다. 로봇 자리가 벽 칸에 떨어지는 후보는 뺀다.
//   애매함 = (가장 낮은 비용 자리에서 alt_xy 또는 alt_yaw 넘게 떨어진 후보 중 가장 낮은 비용) / (가장 낮은 비용).
//   크면 답이 하나로 뚜렷하다 — 1.3 근처가 성공 구간과 나머지를 갈랐다(같은 실험, 구간 9 개, 잠정).
#pragma once

#include <algorithm>
#include <cmath>
#include <array>
#include <cstdio>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "limo_fire_navigation/entry_check.hpp"
#include "limo_fire_navigation/sonar_memory.hpp"
#include "limo_fire_navigation/sonar_wall.hpp"
#include "limo_fire_navigation/wall_tracker.hpp"

namespace limo_fire_navigation {

struct SpinParams {
  double search_xy = 1.5;      // m, 찾는 범위 ± (자리)
  double search_yaw = 0.785;   // rad, 찾는 범위 ± (방향, 45°)
  double coarse_xy = 0.10;     // m, 거친 훑기 칸
  double coarse_yaw = 0.035;   // rad (2°)
  double fine_xy = 0.02;       // m, 고운 훑기 칸 (거친 칸 ± 안)
  double fine_yaw = 0.007;     // rad (0.4°)
  int arc_points = 7;          // 원뿔 폭 호 위 점 수
  double gate = 0.25;          // m, 메아리 하나 비용의 상한 (벽 거리)
  double inlier_dist = 0.10;   // m, 맞는 메아리 = 호 위 벽 거리가 이 안
  int max_echoes = 300;        // 이보다 많으면 고르게 솎음
  int min_echoes = 40;         // 쓸 수 있는 메아리가 이보다 적으면 못 찾음
  double min_turn = 5.76;      // rad, 이만큼 못 돌았으면 못 찾음 (330°)
  double min_ratio = 1.3;      // 애매함 문턱 — 이보다 작으면 안 받아들임
  double min_inlier = 0.4;     // 찾은 자세에서 맞는 메아리 비율 문턱
  double alt_xy = 0.3;         // m, 애매함을 셀 때 "다른 답" 으로 보는 거리
  double alt_yaw = 0.175;      // rad (10°)
  // 지도 전체 찾기 (spin_localize_global) — 사전 없이 지도의 모든 빈 칸 · 모든 방향
  double global_yaw = 0.0;     // rad, 방향 칸. 0 이면 지도 칸 크기와 가장 먼 메아리로 정함 (먼 끝이 한 칸 넘게 안 뛰게)
  int global_echoes = 120;     // 가지치기 훑기에 쓰는 메아리 수 (고르게 솎음 — 마지막 다듬기는 max_echoes 전부)
  int global_depth = 6;        // 가지치기 칸 묶음 깊이 (2^6 = 64 칸 = 3.2 m 묶음부터 나눔)
  double global_enum = 2.0;    // 1 등 비용의 이 배 안 후보를 모두 모아 따로 떨어진 골(2 등)을 찾음
  int global_keep = 8;         // 곱게 다듬는 따로 떨어진 골 수 (1 등 포함)
  double min_clear = 0.15;     // m, 로봇 자리 = 알려진 빈 칸 · 벽에서 이만큼 떨어진 곳만 (로봇 반지름 정도)
  // 지도 전체 찾기 일 한도: 묶음 · 칸을 이만큼 넘게 열면 멈추고 "애매함" 으로 안 받아들임. 답이 뚜렷하지 않은 곳(11-27 z3)에서 후보가 끝없이 늘어
  // 한 번에 1 시간 40 분 넘게 걸렸다 — 노드가 멈추면 안 되므로 한도를 둔다 (뚜렷한 곳은 수십만 번 안에 끝남, 잠정)
  long global_max_visits = 3000000;
  // 빈 곳 증거 (빔 모델): 메아리 가운데 줄 위 센서 앞 free_start ~ (잰 거리 − free_margin) 에 벽이 있으면 그 메아리는 안 맞음(비용 gate).
  // 0 이면 안 씀. 벽 가까이만 보는 비용은 벽이 많은 어수선한 곳을 좋게 쳐서 지도 전체 찾기에서 엉뚱한 곳을 골랐다
  double free_margin = 0.0;    // m
  double free_start = 0.10;    // m
  // 빔 모순 (지도 전체 찾기의 골 고르기에만): 메아리 하나하나(메아리 없음 포함)를 후보 자세에 놓고 지도로 보여야 할 거리(원뿔 광선)와 견줌.
  //   모순 = 지도 벽보다 beam_far 넘게 멀리 들림(벽을 뚫음) · 메아리 없음/바닥인데 지도 벽이 beam_near 안(들렸어야 함).
  //   더 짧게 들림은 지도에 없는 물체라 모순 아님. 골 비용에 beam_weight × gate² × 모순 비율을 더한다. 0 이면 안 씀.
  //   왜: 펴진 벽 · 호는 "들린 것이 지도 벽 위에 있나" 만 봐서, 직사각형 방에서 90° 돌린 자리를 못 가렸다(2 등 골이 정답과 −85°, 11-24 녹화)
  double beam_weight = 0.0;
  double beam_far = 0.30;      // m
  double beam_near = 1.0;      // m
  double beam_max = 1.85;      // m, 이보다 먼 메아리는 바닥 · 메아리 없음으로 봄 (원뿔 아래 끝이 1.9 m 에서 바닥)
  int beam_rays = 7;           // 보여야 할 거리를 재는 원뿔 광선 수
};

// 빔 모순에 쓰는 메아리 하나 — 센서 자세는 hits 와 같은 사전으로 지도에 놓은 것, r 은 잰 거리(메아리 없음 = +inf)
struct SonarBeam {
  double x, y, yaw, r, fov;
};

// 찾은 자세 둘레를 빔 모델로 다시 맞추기 (spin_beam_refine) 설정
struct BeamRefineParams {
  double xy = 0.15, xy_step = 0.025;                           // m, 훑는 범위 ± · 칸
  double yaw = 20.0 * M_PI / 180, yaw_step = M_PI / 180;       // rad
  double gate = 0.15;        // m, 잰 거리와 나와야 할 거리 차의 상한 — 지도에 없는 물체를 막음
  double echo_max = 1.8;     // m, 이보다 먼 메아리는 "안 들림" (1.9 m 부터 바닥 반사)
  double near = 1.0;         // m, 안 들렸는데 이 안에 벽이 있어야 하면 벌점 (gate² 의 절반)
  double far = 2.2;          // m, 들렸는데 이 안에 벽이 없으면 벌점 (gate²)
};
struct BeamRefineResult {
  bool ok = false;                          // 쓸 메아리가 없거나 설 자리가 없으면 false (자세는 시작값 그대로)
  double dx = 0.0, dy = 0.0, dyaw = 0.0;   // SpinResult 와 같은 뜻 (사전에서 (cx, cy) 둘레로 돌리고 옮김)
  double cost0 = 0.0, cost = 0.0;           // 다시 맞추기 앞 · 뒤 평균 비용 (m²)
};

// 빔으로 다시 맞춘 후보들 중 고르기 (spin_beam_locate)
struct BeamLocateResult {
  BeamRefineResult best;                    // ok = false 면 못 찾음
  int tried = 0;                            // 다시 맞춘 후보 수
  double ratio = 0.0;                       // 다른 자리(alt_xy · alt_yaw 밖) 2 등 비용 / 1 등 비용 — 2 등이 없으면 무한
  double alt_dx = 0.0, alt_dy = 0.0, alt_dyaw = 0.0;   // 2 등 (ratio 가 유한할 때만)
};

// 지도 전체 찾기의 후보 자리 (사전 기준)
struct SpinCandidate {
  double dx, dy, dyaw, cost;
};

struct SpinResult {
  bool accepted = false;
  std::string why;                          // 안 받아들인 까닭 (받아들였으면 빈 글)
  double dx = 0.0, dy = 0.0, dyaw = 0.0;   // 사전에서 (cx, cy) 둘레로 dyaw 돌리고 (dx, dy) 옮김
  int echoes = 0;                           // 쓴 메아리 수
  double inlier = 0.0;                      // 찾은 자세에서 맞는 메아리 비율
  double cost = 0.0;                        // 찾은 자세의 메아리 평균 비용 (m²)
  double ratio = 0.0;                       // 애매함 (2 등 / 1 등, 둘 다 곱게 훑은 비용)
  int basins = 0;                           // 지도 전체 찾기: 1 등 비용 global_enum 배 안의 따로 떨어진 골 수
  bool has_alt = false;                     // 지도 전체 찾기: 2 등 골 (사전 기준 dx, dy, dyaw · 비용) — 애매함이 어디서 오는지 보기
  double alt_dx = 0.0, alt_dy = 0.0, alt_dyaw = 0.0, alt_cost = 0.0;
  std::vector<SpinCandidate> cands;         // 지도 전체 찾기: 따로 떨어진 골들 (비용 낮은 순, 앞이 찾은 자세, global_keep 개까지)
};

// 돈 양 고치기: odom 방향은 IMU 자이로를 적분한 것이라 한 바퀴에 0.7 % 쯤 많이 센다(11-27 녹화, spin_exact imu_scale).
//   메아리를 그대로 odom 으로 놓으면 한 바퀴 동안 2 ~ 3° 번진다 → 돌기 시작 방향 yaw0 에서 돈 양(부호 있음 · 펼친 값)만
//   imu_scale 배로 줄인 몸 자세를 쓴다. 자리는 그대로(제자리 회전이라 거의 안 움직임). imu_scale = 1 이면 그대로.
inline Pose2 spin_scaled_base(const Pose2& odom_base, double yaw0, double turned_signed, double imu_scale) {
  return {odom_base.x, odom_base.y, yaw0 + imu_scale * turned_signed};
}

namespace detail {
// 메아리 하나의 호 점들 — (cx, cy) 를 기준으로 한 상대 좌표
struct SpinArc {
  std::vector<double> x, y;     // 메아리 수 × arc_points
  // 빈 곳 점: 메아리 가운데 줄 위 센서 앞 free_start ~ (r − free_margin) — 여기 벽이 있으면 더 짧게 들렸어야 한다 (빔 모델의 빈 곳 증거)
  std::vector<double> fx, fy;   // 메아리마다 이어 붙임
  std::vector<size_t> fs;       // 메아리 e 의 빈 곳 점 = [fs[e], fs[e + 1])
};

// free_margin > 0 이면 빈 곳 점도 만든다 (step 간격 — 지도 칸 크기)
inline SpinArc spin_arcs(const std::vector<SonarHit>& hits, double cx, double cy, int k, double free_margin = 0.0,
                         double free_start = 0.10, double step = 0.05) {
  SpinArc a;
  a.x.reserve(hits.size() * k);
  a.y.reserve(hits.size() * k);
  a.fs.push_back(0);
  for (const auto& h : hits) {
    for (int i = 0; i < k; ++i) {
      const double th = h.yaw + (k == 1 ? 0.0 : -0.5 * h.fov + h.fov * i / (k - 1));
      a.x.push_back(h.x - cx + h.r * std::cos(th));
      a.y.push_back(h.y - cy + h.r * std::sin(th));
    }
    if (free_margin > 0.0 && step > 0.0)
      for (double t = free_start; t <= h.r - free_margin; t += step) {
        a.fx.push_back(h.x - cx + t * std::cos(h.yaw));
        a.fy.push_back(h.y - cy + t * std::sin(h.yaw));
      }
    a.fs.push_back(a.fx.size());
  }
  return a;
}

// 후보 (dx, dy, dyaw) 의 메아리별 최소 벽 거리 (|부호 거리|, 겹선형) — 고운 훑기·마지막 판정용
inline void spin_min_dist(const DistField& f, const SpinArc& a, int k, double cx, double cy, double dx, double dy,
                          double dyaw, std::vector<double>& out) {
  const size_t n = a.x.size() / k;
  out.assign(n, std::numeric_limits<double>::infinity());
  const double c = std::cos(dyaw), s = std::sin(dyaw);
  for (size_t e = 0; e < n; ++e)
    for (int i = 0; i < k; ++i) {
      const size_t j = e * k + i;
      const double px = cx + dx + c * a.x[j] - s * a.y[j], py = cy + dy + s * a.x[j] + c * a.y[j];
      out[e] = std::min(out[e], std::fabs(f.at(px, py)));
    }
  // 가운데 줄 앞쪽에 벽이 있으면 이 자세와 안 맞는 메아리 (비용 = gate). 가장 가까운 칸의 부호 거리 < 0 = 벽
  if (a.fx.empty()) return;
  const double gc = std::cos(-f.origin_yaw) / f.resolution, gs = std::sin(-f.origin_yaw) / f.resolution;
  const double ox = cx + dx - f.origin_x, oy = cy + dy - f.origin_y;
  for (size_t e = 0; e + 1 < a.fs.size() && e < n; ++e)
    for (size_t j = a.fs[e]; j < a.fs[e + 1]; ++j) {
      const double px = ox + c * a.fx[j] - s * a.fy[j], py = oy + s * a.fx[j] + c * a.fy[j];
      const int u = static_cast<int>(std::lround(gc * px - gs * py - 0.5)), v = static_cast<int>(std::lround(gs * px + gc * py - 0.5));
      if (f.cell(u, v) < 0.0) {
        out[e] = std::numeric_limits<double>::infinity();
        break;
      }
    }
}

// 후보 (dx, dy, dyaw) 에서 빔 모순 비율 — 사전 (cx, cy) 둘레로 돌리고 옮김 (spin_min_dist 와 같은 뜻)
inline double spin_beam_contra(const Grid& g, const std::vector<SonarBeam>& bs, double cx, double cy, double dx, double dy, double dyaw,
                               const SpinParams& p) {
  if (bs.empty()) return 0.0;
  const double c = std::cos(dyaw), s = std::sin(dyaw);
  int bad = 0;
  for (const auto& b : bs) {
    const double x = cx + dx + c * (b.x - cx) - s * (b.y - cy), y = cy + dy + s * (b.x - cx) + c * (b.y - cy);
    const double r_exp = expected_range(g, x, y, b.yaw + dyaw, b.fov, p.beam_rays, p.beam_max + p.beam_far);
    const bool heard = std::isfinite(b.r) && b.r <= p.beam_max;
    if (heard ? b.r > r_exp + p.beam_far : r_exp < p.beam_near) ++bad;
  }
  return static_cast<double>(bad) / static_cast<double>(bs.size());
}

inline double spin_cost(const std::vector<double>& md, double gate) {
  if (md.empty()) return 0.0;
  double s = 0.0;
  for (double d : md) s += std::pow(std::min(d, gate), 2);
  return s / md.size();
}

// (x0, y0, a0) 둘레 ±hxy · ±hyaw 를 fine 칸으로 겹선형 훑기. ok(x, y): 로봇이 설 수 있는 자리(지도 좌표)인가
struct SpinFine {
  double cost = std::numeric_limits<double>::infinity(), x = 0, y = 0, a = 0;
};
template <class Ok>
inline SpinFine spin_refine(const DistField& f, const SpinArc& arc, int k, double cx, double cy, double x0, double y0,
                            double a0, double hxy, double hyaw, const SpinParams& p, Ok ok) {
  SpinFine best;
  std::vector<double> md;
  const int fx = p.fine_xy > 0 ? static_cast<int>(std::round(hxy / p.fine_xy)) : 0;
  const int fa = p.fine_yaw > 0 ? static_cast<int>(std::round(hyaw / p.fine_yaw)) : 0;
  for (int ia = -fa; ia <= fa; ++ia)
    for (int ix = -fx; ix <= fx; ++ix)
      for (int iy = -fx; iy <= fx; ++iy) {
        const double dx = x0 + ix * p.fine_xy, dy = y0 + iy * p.fine_xy, da = a0 + ia * p.fine_yaw;
        if (!ok(cx + dx, cy + dy)) continue;
        spin_min_dist(f, arc, k, cx, cy, dx, dy, da, md);
        const double c = spin_cost(md, p.gate);
        if (c < best.cost) best = {c, dx, dy, da};
      }
  return best;
}

// 고르게 솎고 돈 양·메아리 수를 본다. 못 쓰면 res.why 를 채우고 false
inline bool spin_prepare(std::vector<SonarHit>& hits, double turned, const SpinParams& p, SpinResult& res) {
  if (p.max_echoes > 0 && static_cast<int>(hits.size()) > p.max_echoes) {
    std::vector<SonarHit> keep;
    keep.reserve(p.max_echoes);
    for (int i = 0; i < p.max_echoes; ++i) keep.push_back(hits[static_cast<size_t>(i) * hits.size() / p.max_echoes]);
    hits.swap(keep);
  }
  res.echoes = static_cast<int>(hits.size());
  char buf[96];
  if (turned < p.min_turn) {
    std::snprintf(buf, sizeof(buf), "한 바퀴를 다 못 돎 (%.0f° < %.0f°)", turned * 180 / M_PI, p.min_turn * 180 / M_PI);
    res.why = buf;
    return false;
  }
  if (res.echoes < p.min_echoes) {
    std::snprintf(buf, sizeof(buf), "메아리가 너무 적음 (%d < %d 개)", res.echoes, p.min_echoes);
    res.why = buf;
    return false;
  }
  return true;
}

// 찾은 자세 (bx, by, ba) 의 맞음·비용을 재고 애매함(ratio, 미리 채움)·맞음 문턱으로 받아들일지 정한다
inline void spin_judge(const DistField& f, const SpinArc& arc, int k, double cx, double cy, double bx, double by, double ba,
                       const SpinParams& p, SpinResult& res) {
  std::vector<double> md;
  spin_min_dist(f, arc, k, cx, cy, bx, by, ba, md);
  res.cost = spin_cost(md, p.gate);
  res.inlier = md.empty() ? 0.0
                          : static_cast<double>(std::count_if(md.begin(), md.end(), [&](double d) { return d <= p.inlier_dist; })) /
                                static_cast<double>(md.size());
  res.dx = bx;
  res.dy = by;
  res.dyaw = std::remainder(ba, 2 * M_PI);
  char buf[128];
  if (res.ratio < p.min_ratio) {
    std::snprintf(buf, sizeof(buf), "답이 뚜렷하지 않음 (2 등 / 1 등 %.2f < %.2f)", res.ratio, p.min_ratio);
    res.why = buf;
  } else if (res.inlier < p.min_inlier) {
    std::snprintf(buf, sizeof(buf), "찾은 자세에서도 지도와 맞는 메아리가 적음 (%.0f %% < %.0f %%)", 100 * res.inlier,
                  100 * p.min_inlier);
    res.why = buf;
  } else {
    res.accepted = true;
  }
}
}  // namespace detail

// hits: 한 바퀴 동안 메아리 — 센서 자세는 지금 추정(사전 map → odom)으로 지도에 놓은 것. (cx, cy) = 돌기 시작한 로봇 자리(같은 추정).
// grid 는 로봇 자리가 벽 칸에 떨어지는 후보를 빼는 데만 쓴다. turned = 실제로 돈 양 (rad, 절댓값 합)
inline SpinResult spin_localize(const DistField& f, const Grid& grid, std::vector<SonarHit> hits, double cx, double cy,
                                double turned, const SpinParams& p) {
  SpinResult res;
  if (!detail::spin_prepare(hits, turned, p, res)) return res;
  const int k = std::max(1, p.arc_points);
  const detail::SpinArc arc = detail::spin_arcs(hits, cx, cy, k);   // 지역 찾기는 빈 곳 증거를 안 씀 (11-24 녹화: 쓰면 방향이 0.2° → ±4° 로 흩어짐)
  const size_t n = hits.size();

  // ---- 거친 훑기: 가장 가까운 칸 값으로 빠르게 ----
  // 격자 좌표는 지도 좌표의 아핀 변환 → 회전된 호 점과 옮김을 따로 격자 단위로 바꿔 더한다
  const double gc = std::cos(-f.origin_yaw) / f.resolution, gs = std::sin(-f.origin_yaw) / f.resolution;
  double u0, v0;
  f.to_grid(cx, cy, u0, v0);   // (cx, cy) 의 격자 좌표 (칸 가운데 = 정수)
  const int nxy = p.coarse_xy > 0 ? static_cast<int>(std::round(p.search_xy / p.coarse_xy)) : 0;
  const int nyaw = p.coarse_yaw > 0 ? static_cast<int>(std::round(p.search_yaw / p.coarse_yaw)) : 0;
  const int side = 2 * nxy + 1, nyawc = 2 * nyaw + 1;
  std::vector<float> costs(static_cast<size_t>(side) * side * nyawc, std::numeric_limits<float>::infinity());
  const auto idx = [&](int ia, int ix, int iy) {
    return (static_cast<size_t>(ia + nyaw) * side + (ix + nxy)) * side + (iy + nxy);
  };
  // 로봇 자리가 벽 칸인 후보는 뺀다
  std::vector<char> blocked(static_cast<size_t>(side) * side, 0);
  for (int ix = -nxy; ix <= nxy; ++ix)
    for (int iy = -nxy; iy <= nxy; ++iy)
      blocked[(ix + nxy) * side + (iy + nxy)] = occupied(grid, cx + ix * p.coarse_xy, cy + iy * p.coarse_xy);
  const float gate2 = static_cast<float>(p.gate * p.gate);
  std::vector<float> ru(n * k), rv(n * k), md(n);
  for (int ia = -nyaw; ia <= nyaw; ++ia) {
    const double a = ia * p.coarse_yaw, c = std::cos(a), s = std::sin(a);
    for (size_t j = 0; j < n * static_cast<size_t>(k); ++j) {
      const double qx = c * arc.x[j] - s * arc.y[j], qy = s * arc.x[j] + c * arc.y[j];
      ru[j] = static_cast<float>(u0 + gc * qx - gs * qy);
      rv[j] = static_cast<float>(v0 + gs * qx + gc * qy);
    }
    for (int ix = -nxy; ix <= nxy; ++ix)
      for (int iy = -nxy; iy <= nxy; ++iy) {
        if (blocked[(ix + nxy) * side + (iy + nxy)]) continue;
        const double ox = ix * p.coarse_xy, oy = iy * p.coarse_xy;
        const float du = static_cast<float>(gc * ox - gs * oy), dv = static_cast<float>(gs * ox + gc * oy);
        float sum = 0.0f;
        for (size_t e = 0; e < n; ++e) {
          float m = std::numeric_limits<float>::infinity();
          for (int i = 0; i < k; ++i) {
            const size_t j = e * k + i;
            const int gu = std::clamp(static_cast<int>(std::lround(ru[j] + du)), 0, f.width - 1);
            const int gv = std::clamp(static_cast<int>(std::lround(rv[j] + dv)), 0, f.height - 1);
            m = std::min(m, std::fabs(f.d[static_cast<size_t>(gv) * f.width + gu]));
          }
          sum += std::min(m * m, gate2);
        }
        costs[idx(ia, ix, iy)] = sum / static_cast<float>(n);
      }
  }
  size_t best_i = 0;
  for (size_t i = 1; i < costs.size(); ++i)
    if (costs[i] < costs[best_i]) best_i = i;
  if (!std::isfinite(costs[best_i])) {
    res.why = "로봇이 설 수 있는 후보가 없음 (둘레가 전부 벽 칸)";
    return res;
  }
  const int bia = static_cast<int>(best_i / (static_cast<size_t>(side) * side)) - nyaw;
  const int bix = static_cast<int>((best_i / side) % side) - nxy;
  const int biy = static_cast<int>(best_i % side) - nxy;
  // 애매함을 셀 2 등: 1 등에서 alt 넘게 떨어진 "따로 떨어진 골"(거친 격자의 국소 최소 — 둘레 26 칸보다 낮거나 같음) 중 가장 낮은 비용.
  // 그냥 가장 낮은 먼 후보를 고르면 1 등 골의 비탈(alt 바로 밖)이 뽑혀, 지도에 없는 물체가 섞여 비용 바닥이 높을 때 애매함이 낮게 나왔다
  // (가짜 시험: 메아리 20 % 를 짧게 하면 맞는 답인데도 1.16)
  const auto local_min = [&](int ia, int ix, int iy) {
    const float c = costs[idx(ia, ix, iy)];
    for (int da = -1; da <= 1; ++da)
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy) {
          const int a = ia + da, x = ix + dx, y = iy + dy;
          if ((da == 0 && dx == 0 && dy == 0) || a < -nyaw || a > nyaw || x < -nxy || x > nxy || y < -nxy || y > nxy) continue;
          if (costs[idx(a, x, y)] < c) return false;
        }
    return true;
  };
  size_t second_i = costs.size();
  for (int ia = -nyaw; ia <= nyaw; ++ia)
    for (int ix = -nxy; ix <= nxy; ++ix)
      for (int iy = -nxy; iy <= nxy; ++iy) {
        const bool far = std::hypot((ix - bix) * p.coarse_xy, (iy - biy) * p.coarse_xy) > p.alt_xy ||
                         std::fabs((ia - bia) * p.coarse_yaw) > p.alt_yaw;
        const size_t i = idx(ia, ix, iy);
        if (!far || !std::isfinite(costs[i]) || (second_i < costs.size() && costs[i] >= costs[second_i])) continue;
        if (local_min(ia, ix, iy)) second_i = i;
      }

  // ---- 고운 훑기: 거친 후보 둘레 거친 칸 ± 안을 겹선형으로 (1 등·2 등 둘 다 — 같은 곱기로 견줘야 애매함이 고르다) ----
  const auto free_cell = [&](double x, double y) { return !occupied(grid, x, y); };
  const auto refine = [&](size_t ci) {
    const double cbx = (static_cast<int>((ci / side) % side) - nxy) * p.coarse_xy;
    const double cby = (static_cast<int>(ci % side) - nxy) * p.coarse_xy;
    const double cba = (static_cast<int>(ci / (static_cast<size_t>(side) * side)) - nyaw) * p.coarse_yaw;
    return detail::spin_refine(f, arc, k, cx, cy, cbx, cby, cba, p.coarse_xy, p.coarse_yaw, p, free_cell);
  };
  const detail::SpinFine b1 = refine(best_i);
  if (second_i < costs.size()) {
    const detail::SpinFine b2 = refine(second_i);
    res.ratio = b1.cost > 0.0 ? b2.cost / b1.cost : std::numeric_limits<double>::infinity();
  } else {
    res.ratio = std::numeric_limits<double>::infinity();   // 다른 후보가 없음 (찾는 범위가 alt 보다 좁음)
  }
  detail::spin_judge(f, arc, k, cx, cy, b1.x, b1.y, b1.a, p, res);
  return res;
}

// ---- 지도 전체 찾기: 사전 없이 지도의 모든 빈 칸 · 모든 방향에서 가장 잘 맞는 자세 ----
// 라이다 2D Pose Estimate 없이 연기 모드를 시작하려면 "지금 추정 둘레" 가 아니라 지도 전체를 봐야 한다.
// 그냥 다 훑으면 (지도 수천 칸 × 방향 수백 × 메아리 수백) 너무 많아 가지치기(branch and bound)로 찾는다 —
// Cartographer 의 빠른 상관 스캔 맞추기(Hess · Kohler · Rapp · Andor, "Real-Time Loop Closure in 2D LIDAR SLAM", ICRA 2016,
// cartographer/mapping/internal/2d/scan_matching/fast_correlative_scan_matcher_2d.cc, Apache-2.0)의 방법을 우리 비용에 맞춰 옮김:
//   - 방향은 칸으로 나눠 다 본다(가장 먼 메아리 끝이 한 칸 넘게 안 뛰는 간격, 같은 논문 식).
//   - 자리는 2^h 칸 묶음 단위로 나눠 간다. 묶음 안 어느 자리에서든 비용이 이보다 작을 수 없는 "하한" 을 미리 만든 표로 바로 잰다:
//     표 M_h(x, y) = [x, x+2^h) × [y, y+2^h) 안 벽 거리의 최솟값 → 메아리마다 호 점들의 M_h 최솟값으로 비용을 내면 묶음 안 모든 자리 비용 이하.
//     (Cartographer 는 점수 최댓값 표, 우리는 벽 거리 비용이라 최솟값 표 — 같은 뜻)
//   - 하한이 지금까지 찾은 것보다 나쁜 묶음은 통째로 버리고, 좋은 묶음부터 4 조각으로 나눈다. 버린 것 중에 더 좋은 답은 없으므로 다 훑은 것과 같은 답.
// 애매함: 1 등 비용 × global_enum 안의 칸 후보를 모두 모아 그중 따로 떨어진 골(둘레보다 낮은 칸, 1 등에서 alt 넘게)을 2 등으로 —
//   지역 찾기(spin_localize)와 같은 뜻. 1 등 · 2 등 둘레를 곱게(겹선형) 다듬어 견준다. 대칭인 방은 여기서 안 받아들임.
// 결과는 spin_localize 와 같은 꼴: 사전(hits 를 놓은 추정)의 (cx, cy) 둘레로 dyaw 돌리고 (dx, dy) 옮김. 사전은 아무 값이어도 된다(답에 영향 없음).
// beams: 빔 모순에 쓸 메아리(메아리 없음 포함). 비었거나 beam_weight 0 이면 안 씀
inline SpinResult spin_localize_global(const DistField& f, const Grid& grid, std::vector<SonarHit> hits, double cx, double cy,
                                       double turned, const SpinParams& p, const std::vector<SonarBeam>& beams = {}) {
  SpinResult res;
  if (!detail::spin_prepare(hits, turned, p, res)) return res;
  const int k = std::max(1, p.arc_points);
  const detail::SpinArc arc = detail::spin_arcs(hits, cx, cy, k, p.free_margin, p.free_start, f.resolution);
  const size_t n = hits.size();
  const int W = f.width, H = f.height;
  const double res_m = f.resolution;

  // 가지치기에 쓸 메아리 (고르게 솎음)
  const size_t ne = std::min(n, static_cast<size_t>(std::max(1, p.global_echoes)));
  double rmax = 0.0;
  for (const auto& h : hits) rmax = std::max(rmax, std::hypot(h.x - cx, h.y - cy) + h.r);
  // 방향 칸: 가장 먼 점이 한 칸 넘게 안 뛰게 (Hess 2016: δθ = acos(1 − r² / 2 d²))
  const double dth = p.global_yaw > 0 ? p.global_yaw
                                       : std::acos(std::clamp(1.0 - res_m * res_m / (2.0 * rmax * rmax), -1.0, 1.0));
  const int na = std::max(1, static_cast<int>(std::ceil(2 * M_PI / std::max(dth, 1e-3))));
  const double step = 2 * M_PI / na;

  // 벽 거리 최솟값 표 (지도 둘레를 메아리가 닿는 만큼 넓힘 — 지도 밖은 가장자리 값, DistField::cell 과 같음)
  const int D = std::clamp(p.global_depth, 0, 12);
  const int P = static_cast<int>(std::ceil(rmax / res_m)) + 2;
  const int EW = W + 2 * P, EH = H + 2 * P;
  std::vector<std::vector<float>> M(D + 1, std::vector<float>(static_cast<size_t>(EW) * EH));
  for (int y = 0; y < EH; ++y)
    for (int x = 0; x < EW; ++x) M[0][static_cast<size_t>(y) * EW + x] = static_cast<float>(std::fabs(f.cell(x - P, y - P)));
  for (int h = 1; h <= D; ++h) {
    const int s = 1 << (h - 1);
    const auto& A = M[h - 1];
    auto& B = M[h];
    for (int y = 0; y < EH; ++y)
      for (int x = 0; x < EW; ++x) {
        const int x2 = std::min(x + s, EW - 1), y2 = std::min(y + s, EH - 1);
        B[static_cast<size_t>(y) * EW + x] = std::min(std::min(A[static_cast<size_t>(y) * EW + x], A[static_cast<size_t>(y) * EW + x2]),
                                                      std::min(A[static_cast<size_t>(y2) * EW + x], A[static_cast<size_t>(y2) * EW + x2]));
      }
  }
  // 로봇이 설 수 있는 칸 (알려진 빈 칸 · 벽에서 min_clear 넘게) — 묶음 안에 하나라도 있나 표
  std::vector<std::vector<char>> S(D + 1, std::vector<char>(static_cast<size_t>(W) * H, 0));
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x) {
      const int v = grid.data[static_cast<size_t>(y) * W + x];
      S[0][static_cast<size_t>(y) * W + x] = v >= 0 && v < grid.occupied_threshold && f.cell(x, y) >= p.min_clear;
    }
  for (int h = 1; h <= D; ++h) {
    const int s = 1 << (h - 1);
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) {
        const auto at = [&](int xx, int yy) { return xx < W && yy < H && S[h - 1][static_cast<size_t>(yy) * W + xx]; };
        S[h][static_cast<size_t>(y) * W + x] = at(x, y) || at(x + s, y) || at(x, y + s) || at(x + s, y + s);
      }
  }

  // 방향마다 호 점의 격자 칸 어긋남 (로봇 자리 칸 기준, 지도 → 격자 축)
  const double gc = std::cos(-f.origin_yaw) / res_m, gs = std::sin(-f.origin_yaw) / res_m;
  std::vector<std::vector<int>> offs(na);
  for (int ia = 0; ia < na; ++ia) {
    const double a = ia * step, c = std::cos(a), s = std::sin(a);
    auto& o = offs[ia];
    o.reserve(ne * k * 2);
    for (size_t i = 0; i < ne; ++i) {
      const size_t e = i * n / ne;
      for (int j = 0; j < k; ++j) {
        const size_t q = e * k + j;
        const double qx = c * arc.x[q] - s * arc.y[q], qy = s * arc.x[q] + c * arc.y[q];
        o.push_back(static_cast<int>(std::lround(gc * qx - gs * qy)) + P);
        o.push_back(static_cast<int>(std::lround(gs * qx + gc * qy)) + P);
      }
    }
  }
  // 빈 곳 점의 칸 어긋남 (가지치기 메아리만) — 칸 하나(h = 0)의 비용에만 쓴다. 묶음 하한은 이것을 빼고 재므로(비용을 늘리기만 함) 여전히 하한
  std::vector<std::vector<int>> foffs(na);
  std::vector<size_t> fst(ne + 1, 0);
  std::vector<char> wall_ext(static_cast<size_t>(EW) * EH);
  for (int y = 0; y < EH; ++y)
    for (int x = 0; x < EW; ++x) wall_ext[static_cast<size_t>(y) * EW + x] = f.cell(x - P, y - P) < 0.0;
  for (int ia = 0; ia < na; ++ia) {
    const double a = ia * step, c = std::cos(a), s = std::sin(a);
    auto& o = foffs[ia];
    for (size_t i = 0; i < ne; ++i) {
      const size_t e = i * n / ne;
      for (size_t q = arc.fs[e]; q < arc.fs[e + 1]; ++q) {
        const double qx = c * arc.fx[q] - s * arc.fy[q], qy = s * arc.fx[q] + c * arc.fy[q];
        o.push_back(static_cast<int>(std::lround(gc * qx - gs * qy)) + P);
        o.push_back(static_cast<int>(std::lround(gs * qx + gc * qy)) + P);
      }
      if (ia == 0) fst[i + 1] = o.size() / 2;
    }
  }
  const float gate2 = static_cast<float>(p.gate * p.gate);
  // 묶음 (ia, x, y, h) 의 하한 — h = 0 이면 그 칸의 비용 그대로
  const auto bound = [&](int ia, int x, int y, int h) {
    const auto& o = offs[ia];
    const auto& m = M[h];
    float sum = 0.0f;
    for (size_t i = 0; i < ne; ++i) {
      float best = std::numeric_limits<float>::infinity();
      for (int j = 0; j < k; ++j) {
        const size_t q = (i * k + j) * 2;
        const int u = std::clamp(x + o[q], 0, EW - 1), v = std::clamp(y + o[q + 1], 0, EH - 1);
        best = std::min(best, m[static_cast<size_t>(v) * EW + u]);
      }
      sum += std::min(best * best, gate2);
    }
    return sum / static_cast<float>(ne);
  };
  // 칸 하나의 비용 = 하한(h = 0) + 빈 곳 증거
  const auto leaf_cost = [&](int ia, int x, int y) {
    const auto& o = offs[ia];
    const auto& fo = foffs[ia];
    const auto& m = M[0];
    float sum = 0.0f;
    for (size_t i = 0; i < ne; ++i) {
      bool blocked = false;
      for (size_t q = fst[i]; q < fst[i + 1] && !blocked; ++q) {
        const int u = std::clamp(x + fo[2 * q], 0, EW - 1), v = std::clamp(y + fo[2 * q + 1], 0, EH - 1);
        blocked = wall_ext[static_cast<size_t>(v) * EW + u];
      }
      if (blocked) {
        sum += gate2;
        continue;
      }
      float best = std::numeric_limits<float>::infinity();
      for (int j = 0; j < k; ++j) {
        const size_t q = (i * k + j) * 2;
        const int u = std::clamp(x + o[q], 0, EW - 1), v = std::clamp(y + o[q + 1], 0, EH - 1);
        best = std::min(best, m[static_cast<size_t>(v) * EW + u]);
      }
      sum += std::min(best * best, gate2);
    }
    return sum / static_cast<float>(ne);
  };

  // 두 걸음: ① 벽 가까움 비용만으로 가지치기해 1 등 × global_enum 안 칸을 모두 모으고 ② 그 칸들만 빈 곳 증거를 더한 비용으로 다시 잰다.
  // 빈 곳 증거를 가지치기 안에서 칸마다 재면 하한과 차이가 커져 너무 많은 칸을 열었다(1124 녹화 10 분 넘음).
  // 빈 곳 증거는 비용을 늘리기만 하므로 ② 비용 ≤ 문턱 인 칸은 모두 ① 에서 모였다 — 문턱이 모자라면 문턱을 올려 ① 을 다시 한다.
  struct Leaf {
    float cost;
    int ia, x, y;
  };
  std::vector<Leaf> leaves;
  float best = std::numeric_limits<float>::infinity(), tau_fixed = -1.0f;
  const float ratio_enum = static_cast<float>(std::max(1.0, p.global_enum));
  const auto tau = [&] {
    if (tau_fixed > 0.0f) return tau_fixed;
    return std::isfinite(best) ? best * ratio_enum : std::numeric_limits<float>::infinity();
  };
  struct Node {
    float b;
    int x, y;
  };
  long visits = 0;
  bool aborted = false;
  std::function<void(int, int, int, int, float)> visit = [&](int ia, int x, int y, int h, float b) {
    if (aborted) return;
    if (++visits > p.global_max_visits) {
      aborted = true;
      return;
    }
    if (b > tau()) return;
    if (h == 0) {
      leaves.push_back({b, ia, x, y});
      best = std::min(best, b);
      return;
    }
    const int s = 1 << (h - 1);
    Node ch[4];
    int nc = 0;
    for (const auto& d : {std::array<int, 2>{0, 0}, {s, 0}, {0, s}, {s, s}}) {
      const int xx = x + d[0], yy = y + d[1];
      if (xx >= W || yy >= H || !S[h - 1][static_cast<size_t>(yy) * W + xx]) continue;
      ch[nc++] = {bound(ia, xx, yy, h - 1), xx, yy};
    }
    std::sort(ch, ch + nc, [](const Node& a, const Node& b2) { return a.b < b2.b; });
    for (int i = 0; i < nc; ++i) visit(ia, ch[i].x, ch[i].y, h - 1, ch[i].b);
  };
  struct Top {
    float b;
    int ia, x, y;
  };
  std::vector<Top> tops;
  const int B = 1 << D;
  for (int ia = 0; ia < na; ++ia)
    for (int y = 0; y < H; y += B)
      for (int x = 0; x < W; x += B)
        if (S[D][static_cast<size_t>(y) * W + x]) tops.push_back({bound(ia, x, y, D), ia, x, y});
  std::sort(tops.begin(), tops.end(), [](const Top& a, const Top& b2) { return a.b < b2.b; });
  // ① → ② : kept = ① 문턱 안 칸의 ② 비용, t_end = 그 문턱
  std::vector<Leaf> kept;
  float t_end = 0.0f;
  const auto run = [&] {
    leaves.clear();
    for (const auto& t : tops) visit(t.ia, t.x, t.y, D, t.b);
    t_end = tau();
    kept.clear();
    for (const auto& l : leaves)
      if (l.cost <= t_end) kept.push_back({arc.fx.empty() ? l.cost : leaf_cost(l.ia, l.x, l.y), l.ia, l.x, l.y});
  };
  run();
  if (aborted) {
    res.why = "후보가 너무 많아 찾기를 멈춤 (답이 뚜렷하지 않음)";
    return res;
  }
  if (kept.empty()) {
    res.why = "지도에 로봇이 설 수 있는 빈 칸이 없음";
    return res;
  }
  float best2 = std::numeric_limits<float>::infinity();
  for (const auto& l : kept) best2 = std::min(best2, l.cost);
  // ② 1 등 × global_enum 안의 칸은 다 봐야 2 등을 놓치지 않는다
  if (best2 * ratio_enum > t_end) {
    tau_fixed = best2 * ratio_enum;
    run();
    if (aborted) {
      res.why = "후보가 너무 많아 찾기를 멈춤 (답이 뚜렷하지 않음)";
      return res;
    }
  }
  t_end = std::min(t_end, best2 * ratio_enum);

  // 1 등 비용 × global_enum 안 칸들 중 따로 떨어진 골 (둘레 26 칸 — 방향은 한 바퀴 이어짐 — 보다 낮거나 같음)
  std::unordered_map<long long, float> cost_of;
  const auto key = [&](int ia, int x, int y) { return (static_cast<long long>(ia) * H + y) * W + x; };
  for (const auto& l : kept) cost_of[key(l.ia, l.x, l.y)] = l.cost;
  std::vector<Leaf> minima;
  for (const auto& l : kept) {
    if (l.cost > t_end) continue;
    bool is_min = true;
    for (int da = -1; da <= 1 && is_min; ++da)
      for (int dx = -1; dx <= 1 && is_min; ++dx)
        for (int dy = -1; dy <= 1 && is_min; ++dy) {
          if (!da && !dx && !dy) continue;
          const int a = (l.ia + da + na) % na, x = l.x + dx, y = l.y + dy;
          if (x < 0 || y < 0 || x >= W || y >= H) continue;
          const auto it = cost_of.find(key(a, x, y));
          if (it != cost_of.end() && it->second < l.cost) is_min = false;   // 없는 칸은 비용이 t_end 보다 큼 (가지치기로 버림)
        }
    if (is_min) minima.push_back(l);
  }
  std::sort(minima.begin(), minima.end(), [](const Leaf& a, const Leaf& b2) { return a.cost < b2.cost; });
  // 칸 → 사전 기준 (dx, dy, dyaw)
  const double co = std::cos(f.origin_yaw), si = std::sin(f.origin_yaw);
  const auto cell_xy = [&](int x, int y, double& mx, double& my) {
    const double lx = (x + 0.5) * res_m, ly = (y + 0.5) * res_m;
    mx = f.origin_x + co * lx - si * ly;
    my = f.origin_y + si * lx + co * ly;
  };
  const auto far = [&](double x1, double y1, double a1, double x2, double y2, double a2) {
    return std::hypot(x1 - x2, y1 - y2) > p.alt_xy || std::fabs(std::remainder(a1 - a2, 2 * M_PI)) > p.alt_yaw;
  };
  struct Basin {
    double x, y, a;
  };
  std::vector<Basin> basins;
  for (const auto& l : minima) {
    double mx, my;
    cell_xy(l.x, l.y, mx, my);
    const Basin b{mx - cx, my - cy, l.ia * step};
    bool distinct = true;
    for (const auto& o : basins)
      if (!far(b.x, b.y, b.a, o.x, o.y, o.a)) distinct = false;
    if (!distinct) continue;
    basins.push_back(b);
    if (static_cast<int>(basins.size()) >= std::max(1, p.global_keep)) break;
  }
  res.basins = static_cast<int>(basins.size());
  // 골마다 칸 ± · 방향 칸 ± 를 곱게 (메아리 전부, 겹선형) → 1 등 · 2 등
  const auto standable = [&](double x, double y) {
    const long i = cell_index(grid, x, y);
    if (i < 0) return false;
    const int v = grid.data[static_cast<size_t>(i)];
    return v >= 0 && v < grid.occupied_threshold && f.at(x, y) >= p.min_clear;
  };
  std::vector<detail::SpinFine> fine;
  for (const auto& b : basins) fine.push_back(detail::spin_refine(f, arc, k, cx, cy, b.x, b.y, b.a, res_m, step, p, standable));
  // 빔 모순을 골 비용에 더함 — 1 등 · 2 등을 가리는 데만 (마지막 다듬기 · 받아들임의 맞음 비율은 그대로)
  if (p.beam_weight > 0.0 && !beams.empty())
    for (auto& fi : fine)
      if (std::isfinite(fi.cost)) fi.cost += p.beam_weight * p.gate * p.gate * detail::spin_beam_contra(grid, beams, cx, cy, fi.x, fi.y, fi.a, p);
  size_t i1 = 0;
  for (size_t i = 1; i < fine.size(); ++i)
    if (fine[i].cost < fine[i1].cost) i1 = i;
  if (!std::isfinite(fine[i1].cost)) {
    res.why = "지도에 로봇이 설 수 있는 빈 칸이 없음";
    return res;
  }
  double c2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < fine.size(); ++i)
    if (i != i1 && far(fine[i].x, fine[i].y, fine[i].a, fine[i1].x, fine[i1].y, fine[i1].a) && fine[i].cost < c2) {
      c2 = fine[i].cost;
      res.has_alt = true;
      res.alt_dx = fine[i].x, res.alt_dy = fine[i].y, res.alt_dyaw = std::remainder(fine[i].a, 2 * M_PI), res.alt_cost = fine[i].cost;
    }
  // 다른 골이 1 등 × global_enum 안에 없으면 애매함은 그보다 크다 (무한으로 적음)
  res.ratio = fine[i1].cost > 0.0 ? c2 / fine[i1].cost : std::numeric_limits<double>::infinity();
  // 마지막 다듬기는 빈 곳 증거 없이 (지역 찾기와 같은 비용) — 빈 곳 증거는 "어느 골인가" 를 가리는 데만 쓴다.
  // 11-24 녹화: 빈 곳 증거로 다듬으면 방향이 정답과 1 ~ 5° 어긋났고(가장 가까운 칸으로 보는 거친 검사), 없이 다듬은 지역 찾기는 0.2° 안팎
  detail::SpinArc arc0 = arc;
  arc0.fx.clear();
  arc0.fy.clear();
  arc0.fs.clear();
  const detail::SpinFine pol = detail::spin_refine(f, arc0, k, cx, cy, fine[i1].x, fine[i1].y, fine[i1].a, 2 * res_m,
                                                   std::max(2 * step, p.alt_yaw * 0.5), p, standable);
  const detail::SpinFine& fin = std::isfinite(pol.cost) ? pol : fine[i1];
  detail::spin_judge(f, arc0, k, cx, cy, fin.x, fin.y, fin.a, p, res);
  res.cands.push_back({fin.x, fin.y, std::remainder(fin.a, 2 * M_PI), fin.cost});
  for (size_t i = 0; i < fine.size(); ++i)
    if (i != i1 && std::isfinite(fine[i].cost)) res.cands.push_back({fine[i].x, fine[i].y, std::remainder(fine[i].a, 2 * M_PI), fine[i].cost});
  std::sort(res.cands.begin() + 1, res.cands.end(), [](const SpinCandidate& a, const SpinCandidate& b) { return a.cost < b.cost; });
  return res;
}

// ---- 빔 다시 맞추기: 찾은 자세(dx0, dy0, dyaw0) 둘레에서 "지도로 나와야 할 거리" 와 잰 거리가 가장 잘 맞는 자세 ----
// 벽 선(허프)은 제자리에서 돌면 15 cm 토막이라 방향을 잘 못 정한다. 메아리 하나하나를(안 들림 포함) 원뿔 안 가장 가까운 벽과 견줘 방향을 고친다.
// 시작 자세가 훑는 범위보다 멀리 틀렸으면 못 고친다. 근거 · 실물 8 판 비교: docs/sonar_localization_1211.md "허프 보정".
// beams: 사전으로 지도에 놓은 센서 자세 (spin_localize_global 과 같은 사전 · (cx, cy))
inline BeamRefineResult spin_beam_refine(const Grid& grid, const std::vector<SonarBeam>& beams, double cx, double cy, double dx0, double dy0,
                                         double dyaw0, const BeamRefineParams& p) {
  BeamRefineResult res;
  res.dx = dx0, res.dy = dy0, res.dyaw = dyaw0;
  if (beams.empty() || !(grid.resolution > 0.0) || !(p.xy_step > 0.0) || !(p.yaw_step > 0.0)) return res;
  // 나와야 할 거리 표: 센서가 갈 수 있는 자리를 지도 반 칸 간격으로, 방향 1° 간격 광선. 쓰는 자리만 그때 채운다
  constexpr int kDeg = 360;
  const double cell = 0.5 * grid.resolution;
  double reach = 0.0;
  for (const auto& b : beams) reach = std::max(reach, std::hypot(b.x - cx, b.y - cy));
  const int half = static_cast<int>(std::ceil((reach + p.xy * std::sqrt(2.0)) / cell)) + 1, side = 2 * half + 1;
  const double x0 = cx + dx0, y0 = cy + dy0;
  std::vector<std::vector<float>> rays(static_cast<size_t>(side) * side);
  const auto expected = [&](double x, double y, double yaw, int hw) {
    const int u = static_cast<int>(std::lround((x - x0) / cell)), v = static_cast<int>(std::lround((y - y0) / cell));
    auto& row = rays[static_cast<size_t>(v + half) * side + (u + half)];
    if (row.empty()) {
      row.resize(kDeg);
      for (int k = 0; k < kDeg; ++k) row[k] = static_cast<float>(cast(grid, x0 + u * cell, y0 + v * cell, k * 2 * M_PI / kDeg, 0.0, p.far, p.far));
    }
    const int k0 = static_cast<int>(std::lround(yaw * kDeg / (2 * M_PI)));
    float r = row[((k0 % kDeg) + kDeg) % kDeg];
    for (int k = k0 - hw; k <= k0 + hw; ++k) r = std::min(r, row[((k % kDeg) + kDeg) % kDeg]);
    return static_cast<double>(r);
  };
  const double g2 = p.gate * p.gate;
  const auto cost = [&](double dx, double dy, double dyaw) {
    const double c = std::cos(dyaw), s = std::sin(dyaw);
    double sum = 0.0;
    for (const auto& b : beams) {
      const double rx = b.x - cx, ry = b.y - cy;
      const int hw = static_cast<int>(0.5 * b.fov * kDeg / (2 * M_PI));
      const double e = expected(cx + dx + c * rx - s * ry, cy + dy + s * rx + c * ry, b.yaw + dyaw, hw);
      if (!std::isfinite(b.r) || b.r > p.echo_max) sum += e < p.near ? 0.5 * g2 : 0.0;
      else if (e >= p.far) sum += g2;
      else sum += std::pow(std::min(std::fabs(b.r - e), p.gate), 2);
    }
    return sum / static_cast<double>(beams.size());
  };
  res.cost0 = res.cost = cost(dx0, dy0, dyaw0);
  const int nx = static_cast<int>(std::lround(p.xy / p.xy_step)), na = static_cast<int>(std::lround(p.yaw / p.yaw_step));
  double best = std::numeric_limits<double>::infinity();
  for (int ia = -na; ia <= na; ++ia)
    for (int ix = -nx; ix <= nx; ++ix)
      for (int iy = -nx; iy <= nx; ++iy) {
        const double dx = dx0 + ix * p.xy_step, dy = dy0 + iy * p.xy_step, da = dyaw0 + ia * p.yaw_step;
        if (occupied(grid, cx + dx, cy + dy)) continue;
        const double c = cost(dx, dy, da);
        if (c < best) best = c, res.dx = dx, res.dy = dy, res.dyaw = da;
      }
  if (!std::isfinite(best)) return res;
  res.ok = true;
  res.cost = best;
  res.dyaw = std::remainder(res.dyaw, 2 * M_PI);
  return res;
}

// 사전 없이 첫 위치 잡기: 지도 전체 찾기의 후보를 모두 빔으로 다시 맞춰 가장 잘 맞는 것을 고른다.
// 벽 선 비용은 후보끼리 거의 동점이라(2 등 / 1 등 1.03 ~ 1.06) 어느 자리인지는 메아리 하나하나의 비용으로 가린다. 그래도 2 등이 가까우면 ratio 가 1 에 가깝다.
inline BeamLocateResult spin_beam_locate(const Grid& grid, const std::vector<SonarBeam>& beams, double cx, double cy,
                                         const std::vector<SpinCandidate>& cands, const BeamRefineParams& p, double alt_xy, double alt_yaw) {
  BeamLocateResult res;
  std::vector<BeamRefineResult> all;
  for (const auto& c : cands) {
    const BeamRefineResult q = spin_beam_refine(grid, beams, cx, cy, c.dx, c.dy, c.dyaw, p);
    if (q.ok) all.push_back(q);
  }
  res.tried = static_cast<int>(all.size());
  if (all.empty()) return res;
  std::stable_sort(all.begin(), all.end(), [](const BeamRefineResult& a, const BeamRefineResult& b) { return a.cost < b.cost; });
  res.best = all.front();
  res.ratio = std::numeric_limits<double>::infinity();
  for (const auto& q : all)
    if (std::hypot(q.dx - res.best.dx, q.dy - res.best.dy) > alt_xy || std::fabs(std::remainder(q.dyaw - res.best.dyaw, 2 * M_PI)) > alt_yaw) {
      res.ratio = res.best.cost > 0.0 ? q.cost / res.best.cost : (q.cost > 0.0 ? std::numeric_limits<double>::infinity() : 1.0);
      res.alt_dx = q.dx, res.alt_dy = q.dy, res.alt_dyaw = q.dyaw;
      break;
    }
  return res;
}

}  // namespace limo_fire_navigation
