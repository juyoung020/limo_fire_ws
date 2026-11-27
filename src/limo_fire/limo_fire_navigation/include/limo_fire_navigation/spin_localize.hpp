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
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "limo_fire_navigation/entry_check.hpp"
#include "limo_fire_navigation/sonar_wall.hpp"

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
};

struct SpinResult {
  bool accepted = false;
  std::string why;                          // 안 받아들인 까닭 (받아들였으면 빈 글)
  double dx = 0.0, dy = 0.0, dyaw = 0.0;   // 사전에서 (cx, cy) 둘레로 dyaw 돌리고 (dx, dy) 옮김
  int echoes = 0;                           // 쓴 메아리 수
  double inlier = 0.0;                      // 찾은 자세에서 맞는 메아리 비율
  double cost = 0.0;                        // 찾은 자세의 메아리 평균 비용 (m²)
  double ratio = 0.0;                       // 애매함 (2 등 / 1 등, 둘 다 곱게 훑은 비용)
};

namespace detail {
// 메아리 하나의 호 점들 — (cx, cy) 를 기준으로 한 상대 좌표
struct SpinArc {
  std::vector<double> x, y;   // 메아리 수 × arc_points
};

inline SpinArc spin_arcs(const std::vector<SonarHit>& hits, double cx, double cy, int k) {
  SpinArc a;
  a.x.reserve(hits.size() * k);
  a.y.reserve(hits.size() * k);
  for (const auto& h : hits)
    for (int i = 0; i < k; ++i) {
      const double th = h.yaw + (k == 1 ? 0.0 : -0.5 * h.fov + h.fov * i / (k - 1));
      a.x.push_back(h.x - cx + h.r * std::cos(th));
      a.y.push_back(h.y - cy + h.r * std::sin(th));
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
}

inline double spin_cost(const std::vector<double>& md, double gate) {
  if (md.empty()) return 0.0;
  double s = 0.0;
  for (double d : md) s += std::pow(std::min(d, gate), 2);
  return s / md.size();
}
}  // namespace detail

// hits: 한 바퀴 동안 메아리 — 센서 자세는 지금 추정(사전 map → odom)으로 지도에 놓은 것. (cx, cy) = 돌기 시작한 로봇 자리(같은 추정).
// grid 는 로봇 자리가 벽 칸에 떨어지는 후보를 빼는 데만 쓴다. turned = 실제로 돈 양 (rad, 절댓값 합)
inline SpinResult spin_localize(const DistField& f, const Grid& grid, std::vector<SonarHit> hits, double cx, double cy,
                                double turned, const SpinParams& p) {
  SpinResult res;
  // 고르게 솎기
  if (p.max_echoes > 0 && static_cast<int>(hits.size()) > p.max_echoes) {
    std::vector<SonarHit> keep;
    keep.reserve(p.max_echoes);
    for (int i = 0; i < p.max_echoes; ++i) keep.push_back(hits[static_cast<size_t>(i) * hits.size() / p.max_echoes]);
    hits.swap(keep);
  }
  res.echoes = static_cast<int>(hits.size());
  if (turned < p.min_turn) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "한 바퀴를 다 못 돎 (%.0f° < %.0f°)", turned * 180 / M_PI, p.min_turn * 180 / M_PI);
    res.why = buf;
    return res;
  }
  if (res.echoes < p.min_echoes) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "메아리가 너무 적음 (%d < %d 개)", res.echoes, p.min_echoes);
    res.why = buf;
    return res;
  }
  const int k = std::max(1, p.arc_points);
  const detail::SpinArc arc = detail::spin_arcs(hits, cx, cy, k);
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
  std::vector<double> mdist;
  const int fx = p.fine_xy > 0 ? static_cast<int>(std::round(p.coarse_xy / p.fine_xy)) : 0;
  const int fa = p.fine_yaw > 0 ? static_cast<int>(std::round(p.coarse_yaw / p.fine_yaw)) : 0;
  struct Fine {
    double cost = std::numeric_limits<double>::infinity(), x = 0, y = 0, a = 0;
  };
  const auto refine = [&](size_t ci) {
    Fine best;
    const double cbx = (static_cast<int>((ci / side) % side) - nxy) * p.coarse_xy;
    const double cby = (static_cast<int>(ci % side) - nxy) * p.coarse_xy;
    const double cba = (static_cast<int>(ci / (static_cast<size_t>(side) * side)) - nyaw) * p.coarse_yaw;
    for (int ia = -fa; ia <= fa; ++ia)
      for (int ix = -fx; ix <= fx; ++ix)
        for (int iy = -fx; iy <= fx; ++iy) {
          const double dx = cbx + ix * p.fine_xy, dy = cby + iy * p.fine_xy, da = cba + ia * p.fine_yaw;
          if (occupied(grid, cx + dx, cy + dy)) continue;
          detail::spin_min_dist(f, arc, k, cx, cy, dx, dy, da, mdist);
          const double c = detail::spin_cost(mdist, p.gate);
          if (c < best.cost) best = {c, dx, dy, da};
        }
    return best;
  };
  const Fine b1 = refine(best_i);
  const double bx = b1.x, by = b1.y, ba = b1.a;
  if (second_i < costs.size()) {
    const Fine b2 = refine(second_i);
    res.ratio = b1.cost > 0.0 ? b2.cost / b1.cost : std::numeric_limits<double>::infinity();
  } else {
    res.ratio = std::numeric_limits<double>::infinity();   // 다른 후보가 없음 (찾는 범위가 alt 보다 좁음)
  }
  detail::spin_min_dist(f, arc, k, cx, cy, bx, by, ba, mdist);
  res.cost = detail::spin_cost(mdist, p.gate);
  res.inlier = static_cast<double>(std::count_if(mdist.begin(), mdist.end(), [&](double d) { return d <= p.inlier_dist; })) /
               static_cast<double>(n);
  res.dx = bx;
  res.dy = by;
  res.dyaw = ba;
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
  return res;
}

}  // namespace limo_fire_navigation
