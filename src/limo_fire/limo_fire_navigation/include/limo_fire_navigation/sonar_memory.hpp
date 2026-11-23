// 지도에 없는 장애물 기억 — 초음파 메아리로 저장 지도에 없던 물체를 칸에 더한 "갱신 지도".
// ROS 의존 없음(테스트용). 연기 모드 노드(smoke_mode_node.cpp)가 메아리마다 add_echo() 를 부르고,
// grid() 를 가상 스캔(장애물 지도)과 /smoke_mode/map 발행·저장에 쓴다.
//
// 찍기: 메아리가 저장 지도로 보여야 할 거리(원뿔에 편 광선 중 가장 가까운 벽)보다 min_gap 넘게 가까우면 지도에 없는 물체.
//   가운데 광선의 잰 거리부터 depth 만큼 뒤까지 칸을 세고, min_hits 번 찍힌 칸을 벽(100)으로 넣는다.
//   초음파는 앞면만 봐서 두께를 덧그린다(그대로면 지나가며 옆·뒤 모서리를 스침 — 2026-11-20 상자 시험).
//   always_within 보다 가까운 메아리는 지도 벽이어도 찍는다(연기 속 위치가 틀어져도 실제 벽을 피하게 — 2026-11-20 실물).
// 지우기: 메아리 거리 r 이면 원뿔 안 r − carve_margin 까지는 비어 있다 → 그 칸의 찍힌 수를 줄이고 min_hits 밑이면 원래 지도 값으로.
//   원뿔 폭 때문에 옆으로 밀려 찍힌 가짜 장애물이 통로를 막지 않게(2026-11-20 "no valid path").
// 저장 지도에 있던 칸은 지우지 않는다(원래 값으로 돌릴 뿐) — 갱신 지도는 늘 저장 지도 + 더한 칸.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "limo_fire_navigation/map_raycast.hpp"

namespace limo_fire_navigation {

struct MemoryParams {
  double min_gap = 0.25;        // m
  double max_range = 1.0;       // m, 이보다 먼 메아리는 찍지 않음(지우기는 함)
  double depth = 0.3;           // m
  int min_hits = 2;             // 1 ~ 255
  double carve_margin = 0.1;    // m
  double always_within = 0.3;   // m
  int rays = 7;                 // 보여야 할 거리를 재는 원뿔 광선 수
};

// 저장 지도로 보여야 할 거리: (sx, sy) 에서 syaw 방향 원뿔(fov)에 편 rays 개 광선 중 가장 가까운 벽. max_r 안에 없으면 +inf
inline double expected_range(const Grid& g, double sx, double sy, double syaw, double fov, int rays, double max_r) {
  double r_exp = std::numeric_limits<double>::infinity();
  for (int k = 0; k < rays; ++k) {
    const double th = syaw + (rays == 1 ? 0.0 : -0.5 * fov + fov * k / (rays - 1));
    r_exp = std::min(r_exp, cast(g, sx, sy, th, 0.0, max_r, std::numeric_limits<double>::infinity()));
  }
  return r_exp;
}

// 두 지도가 같은 저장 지도인가 (크기·칸·원점·값). 같은 지도를 다시 받으면 기억을 지우지 않으려고
inline bool same_map(const Grid& a, const Grid& b) {
  return a.width == b.width && a.height == b.height && a.resolution == b.resolution && a.origin_x == b.origin_x &&
         a.origin_y == b.origin_y && a.origin_yaw == b.origin_yaw && a.data == b.data;
}

class ObstacleMemory {
 public:
  explicit ObstacleMemory(const MemoryParams& p = {}) : p_(p) {}

  // 저장 지도로 새로 시작 (더한 칸 없음)
  void reset(const Grid& base) {
    base_ = base;
    grid_ = base;
    count_.assign(base.data.size(), 0);
    cells_ = 0;
    ready_ = true;
  }

  // 더한 칸을 모두 지움 (저장 지도 그대로). 바뀐 게 있으면 true
  bool clear() {
    if (!ready_) return false;
    const bool had = cells_ > 0;
    grid_.data = base_.data;
    std::fill(count_.begin(), count_.end(), 0);
    cells_ = 0;
    return had;
  }

  // 메아리 하나 (map 에서 본 센서 자리·방향, 잰 거리 r, 원뿔 폭 fov). 갱신 지도 칸이 바뀌었으면 true
  bool add_echo(double sx, double sy, double syaw, double r, double fov) {
    if (!ready_) return false;
    bool changed = carve_free(sx, sy, syaw, r, fov);
    if (r > p_.max_range) return changed;
    const double r_exp = expected_range(base_, sx, sy, syaw, fov, p_.rays, r + p_.min_gap + 0.1);
    if (r_exp - r <= p_.min_gap && r > p_.always_within) return changed;
    const double ux = std::cos(syaw), uy = std::sin(syaw), step = 0.5 * base_.resolution;
    long last = -1;
    for (double d = 0.0; d <= p_.depth + 1e-9; d += step) {
      const long i = cell_index(grid_, sx + (r + d) * ux, sy + (r + d) * uy);
      if (i < 0 || i == last) continue;
      last = i;
      auto& c = count_[static_cast<size_t>(i)];
      if (c < 255) ++c;
      if (c == p_.min_hits && !was_wall(i)) {
        grid_.data[static_cast<size_t>(i)] = 100;
        ++cells_;
        changed = true;
      }
    }
    return changed;
  }

  bool ready() const { return ready_; }
  const Grid& grid() const { return grid_; }   // 저장 지도 + 더한 칸
  const Grid& base() const { return base_; }
  int cells() const { return cells_; }         // 지금 더해 있는 칸 수

 private:
  // 저장 지도에서 이미 벽인 칸은 세기만 하고 더한 칸으로 치지 않는다
  bool was_wall(long i) const { return base_.data[static_cast<size_t>(i)] >= base_.occupied_threshold; }

  // 원뿔 안 광선마다 센서에서 r − carve_margin 까지의 칸: 찍힌 수 −1, min_hits 밑으로 떨어지면 원래 지도 값으로
  bool carve_free(double sx, double sy, double syaw, double r, double fov) {
    const double reach = r - p_.carve_margin;
    if (reach <= 0.0) return false;
    bool changed = false;
    const int n = std::max(3, static_cast<int>(std::ceil(fov / 0.035)) + 1);   // 약 2° 간격
    const double step = 0.5 * base_.resolution;
    std::vector<long> seen;
    for (int k = 0; k < n; ++k) {
      const double th = syaw - 0.5 * fov + fov * k / (n - 1), ux = std::cos(th), uy = std::sin(th);
      for (double d = step; d <= reach; d += step) {
        const long i = cell_index(grid_, sx + d * ux, sy + d * uy);
        if (i < 0 || std::find(seen.begin(), seen.end(), i) != seen.end()) continue;
        seen.push_back(i);
        auto& c = count_[static_cast<size_t>(i)];
        if (c == 0) continue;
        if (c == p_.min_hits && !was_wall(i)) {
          grid_.data[static_cast<size_t>(i)] = base_.data[static_cast<size_t>(i)];
          --cells_;
          changed = true;
        }
        --c;
      }
    }
    return changed;
  }

  MemoryParams p_;
  Grid base_, grid_;
  std::vector<uint8_t> count_;
  int cells_ = 0;
  bool ready_ = false;
};

}  // namespace limo_fire_navigation
