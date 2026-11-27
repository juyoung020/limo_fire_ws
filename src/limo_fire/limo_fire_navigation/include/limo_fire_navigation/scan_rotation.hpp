// 제자리 회전 중 이웃한 라이다 두 장 사이 회전각 — 지도 없이 스캔끼리.
// ROS 의존 없음. spin_exact 노드(정확히 360° 돌기)와 smoke_replay --spin-lidar 시험이 같은 함수를 쓴다.
//
// 제자리에서 돌면 두 장은 (거의) 각도만 밀린 같은 거리 띠다. 1° 보다 촘촘한 칸(bin)으로 거리를 다시 나누고,
// 예상 회전(IMU 가 준 값) 둘레 ± search 를 칸 단위로 밀어 보며 겹치는 칸의 |거리 차| 중앙값이 가장 작은 밀기를 고른다
// (중앙값 — 움직이는 사람·가려짐에 덜 끌림). 그 둘레를 포물선으로 칸보다 곱게.
// 품질: 겹친 칸 수 · 가장 작은 차. 연기로 빔이 비거나 엉뚱하면 품질이 떨어져 호출하는 쪽이 IMU 로 넘어간다.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace limo_fire_navigation {

struct ScanRotParams {
  double bin = 0.25 * M_PI / 180;    // rad, 다시 나눌 칸
  double search = 6.0 * M_PI / 180;  // rad, 예상 회전 둘레 ± 이만큼 찾음
  double range_min = 0.15, range_max = 8.0;
  int min_overlap = 300;             // 겹친 칸이 이보다 적으면 못 믿음
  double max_median = 0.05;          // m, 가장 잘 맞은 밀기의 |거리 차| 중앙값이 이보다 크면 못 믿음
  double fill_gap = 0.10;            // m, 이웃 점 거리 차가 이 안이면 사이 칸을 메움
};

struct ScanRotResult {
  bool ok = false;
  double dtheta = 0.0;   // rad, 앞 장에서 뒤 장으로 로봇이 돈 각 (반시계 +)
  double median = 0.0;   // m
  int overlap = 0;
};

// 스캔 하나를 칸으로 — 빈 칸은 NAN. amin · inc 는 LaserScan 그대로
// lx, ly, lyaw: 라이다 자리(base_link 기준). 점을 로봇 회전 중심(base_link)으로 옮겨 그 둘레 방향 · 거리로 칸에 넣는다 —
// 라이다가 중심에서 떨어져 있으면 제자리 회전 때 라이다가 작은 원을 그리며 옮겨져, 라이다 기준으로 맞추면 가까운 벽이 더 돈 것처럼 보였다
// (실물 녹화 둘: 라이다 0.103 m 앞, 스캔끼리 회전이 정답보다 3 % 많음)
inline std::vector<float> scan_bins(const std::vector<float>& ranges, double amin, double inc, const ScanRotParams& p, double lx = 0.0,
                                    double ly = 0.0, double lyaw = 0.0) {
  const int n = static_cast<int>(std::round(2 * M_PI / p.bin));
  std::vector<float> b(n, NAN);
  const auto ok = [&](float r) { return std::isfinite(r) && r >= p.range_min && r <= p.range_max; };
  const auto put = [&](double a0, float r0) {
    const double px = lx + r0 * std::cos(a0 + lyaw), py = ly + r0 * std::sin(a0 + lyaw);
    const double a = std::atan2(py, px);
    const float r = static_cast<float>(std::hypot(px, py));
    const int k = ((static_cast<int>(std::lround(std::remainder(a, 2 * M_PI) / p.bin)) % n) + n) % n;
    if (std::isnan(b[k]) || r < b[k]) b[k] = r;   // 한 칸에 둘이면 가까운 것
  };
  for (size_t i = 0; i < ranges.size(); ++i) {
    const float r = ranges[i];
    if (!ok(r)) continue;
    put(amin + i * inc, r);
    // 라이다 점 간격(약 0.9°)이 칸보다 넓다 — 이웃 점이 같은 면(거리 차 fill_gap 안)이면 사이 칸을 직선으로 메운다
    if (i + 1 < ranges.size() && ok(ranges[i + 1]) && std::fabs(ranges[i + 1] - r) <= p.fill_gap)
      for (double s = p.bin; s < inc; s += p.bin) put(amin + i * inc + s, static_cast<float>(r + (ranges[i + 1] - r) * s / inc));
  }
  return b;
}

// prev · cur: scan_bins 결과. guess: IMU 가 준 회전(rad). 로봇이 θ 돌면 같은 벽이 스캔에서 −θ 로 보인다 → cur[k − θ] ≈ prev[k]
inline ScanRotResult scan_rotation(const std::vector<float>& prev, const std::vector<float>& cur, double guess, const ScanRotParams& p) {
  ScanRotResult out;
  const int n = static_cast<int>(prev.size());
  if (n == 0 || static_cast<int>(cur.size()) != n) return out;
  const int s0 = static_cast<int>(std::floor((guess - p.search) / p.bin)), s1 = static_cast<int>(std::ceil((guess + p.search) / p.bin));
  std::vector<double> cost, d;
  std::vector<int> ov;
  for (int s = s0; s <= s1; ++s) {
    d.clear();
    for (int k = 0; k < n; ++k) {
      const float a = prev[k], b = cur[((k - s) % n + n) % n];
      if (std::isnan(a) || std::isnan(b)) continue;
      d.push_back(std::fabs(a - b));
    }
    ov.push_back(static_cast<int>(d.size()));
    if (static_cast<int>(d.size()) < p.min_overlap) {
      cost.push_back(std::numeric_limits<double>::infinity());
      continue;
    }
    std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
    cost.push_back(d[d.size() / 2]);
  }
  size_t bi = 0;
  for (size_t i = 1; i < cost.size(); ++i)
    if (cost[i] < cost[bi]) bi = i;
  if (!std::isfinite(cost[bi])) return out;
  double frac = 0.0;   // 포물선으로 칸보다 곱게
  if (bi > 0 && bi + 1 < cost.size() && std::isfinite(cost[bi - 1]) && std::isfinite(cost[bi + 1])) {
    const double den = cost[bi - 1] - 2 * cost[bi] + cost[bi + 1];
    if (den > 1e-9) frac = std::clamp(0.5 * (cost[bi - 1] - cost[bi + 1]) / den, -0.5, 0.5);
  }
  out.dtheta = (s0 + static_cast<double>(bi) + frac) * p.bin;
  out.median = cost[bi];
  out.overlap = ov[bi];
  out.ok = out.median <= p.max_median && bi > 0 && bi + 1 < cost.size();   // 찾는 범위 끝에 걸리면 못 믿음
  return out;
}

}  // namespace limo_fire_navigation
