// 초음파만으로 점유 격자 지도 그리기 — 녹화(smoke_replay --sonar-map)에서 원뿔 폭(FOV)을 바꿔 가며 지도가 어떻게 나오는지 보고
// 라이다 지도와 견준다. 분석 도구용. 연기 모드 노드는 이 지도를 쓰지 않는다(위치는 저장 지도에 맞춤 — spin_localize.hpp · sonar_wall.hpp).
// ROS 의존 없음.
//
// 방법: 고전 초음파 점유 격자(Moravec & Elfes, "High Resolution Maps from Wide Angle Sonar", ICRA 1985)의 단순한 꼴.
//   메아리 하나 = 원뿔(fov) 안 어딘가 거리 r 에 물체 → 원뿔 폭에 광선을 펴고
//     - 거리 r 의 호(두께 한 칸) 칸들은 "있음" 쪽으로 l_occ
//     - 센서 앞 free_start ~ r − 한 칸 의 원뿔 안 칸들은 "비었음" 쪽으로 l_free
//   를 로그 승산(log-odds)에 더한다. 한 메아리가 한 칸을 두 번 세지 않는다(있음이 비었음보다 먼저).
//   원뿔이 넓을수록 호가 길어져 벽이 두껍고 흐리게, 좁을수록 날카롭게 찍힌다 — 실제 원뿔보다 좁게 잡으면 엉뚱한 방향에 찍힌다.
//   메아리 없음(최대 거리 근처)은 비스듬한 벽에서 소리를 잃은 경우가 많아 쓰지 않는다(호출하는 쪽에서 거름).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "limo_fire_navigation/map_raycast.hpp"

namespace limo_fire_navigation {

struct SonarMapParams {
  double l_occ = 0.85;       // 호 칸에 더하는 로그 승산 (p ≈ 0.70)
  double l_free = -0.4;      // 원뿔 안 빈 칸 (p ≈ 0.40)
  double l_clamp = 4.0;      // ± 이 값에서 자름
  double free_start = 0.10;  // m, 센서 바로 앞(범퍼)은 안 봄
  // 호 나누기 (Moravec & Elfes 1985): 메아리 하나의 "있음" 을 호 칸 수로 나눔 — 0 이면 안 나눔(호 칸마다 l_occ 그대로).
  // N 이면 호 칸마다 l_occ · min(1, N / 호 칸 수). 비스듬한 벽에서 원뿔 끝만 벽에 닿고 나머지 호가 벽 앞에 뜨는데,
  // 여러 방향 메아리의 호가 겹치는 곳(진짜 벽)만 쌓이고 앞에 뜬 호는 다른 메아리의 "비었음" 에 지워진다
  double arc_norm = 0.0;
  // "비었음" 을 칠할 원뿔 반폭 (rad). 0 이하면 원뿔 전체. 원뿔 전체를 비었다고 하면 가장자리의 작은 물체(의자 기둥)를
  // 가운데로 더 먼 것이 먼저 반사될 때 지운다 — 가운데만 칠하면 덜 지운다
  double free_half = 0.0;
};

struct SonarMap {
  int width = 0, height = 0;
  double resolution = 0.05, origin_x = 0.0, origin_y = 0.0, origin_yaw = 0.0;
  std::vector<float> lo;      // 로그 승산, 행 우선
  std::vector<int> stamp;     // 칸을 마지막으로 건드린 메아리 번호 (한 메아리 두 번 세기 막기)
  std::vector<uint8_t> mark;  // 이번 메아리에서 0 없음 · 1 비었음 · 2 있음
  int echoes = 0;
};

// 라이다 지도와 같은 칸 · 같은 좌표로 빈 지도
inline SonarMap sonar_map_like(const Grid& g) {
  SonarMap m;
  m.width = g.width;
  m.height = g.height;
  m.resolution = g.resolution;
  m.origin_x = g.origin_x;
  m.origin_y = g.origin_y;
  m.origin_yaw = g.origin_yaw;
  const size_t n = static_cast<size_t>(g.width) * g.height;
  m.lo.assign(n, 0.0f);
  m.stamp.assign(n, -1);
  m.mark.assign(n, 0);
  return m;
}

// 지도 좌표 → 칸 번호 (밖이면 −1)
inline long sonar_map_cell(const SonarMap& m, double x, double y) {
  const double c = std::cos(-m.origin_yaw), s = std::sin(-m.origin_yaw);
  const double dx = x - m.origin_x, dy = y - m.origin_y;
  const int ix = static_cast<int>(std::floor((c * dx - s * dy) / m.resolution));
  const int iy = static_cast<int>(std::floor((s * dx + c * dy) / m.resolution));
  if (ix < 0 || iy < 0 || ix >= m.width || iy >= m.height) return -1;
  return static_cast<long>(iy) * m.width + ix;
}

// 메아리 하나: 센서 자세 (sx, sy, syaw) (지도 좌표), 잰 거리 r, 원뿔 폭 fov (rad, 0 이면 가운데 광선 하나)
inline void sonar_map_add(SonarMap& m, double sx, double sy, double syaw, double r, double fov, const SonarMapParams& p) {
  const int id = m.echoes++;
  const double res = m.resolution;
  // 광선 간격: 호 위에서 반 칸 넘게 안 벌어지게
  const double dth = std::min(fov > 0 ? fov : 1.0, 0.5 * res / std::max(r, res));
  const int nr = fov > 0 ? std::max(1, static_cast<int>(std::ceil(fov / dth))) : 0;
  std::vector<long> touched;
  const auto put = [&](double x, double y, uint8_t what) {
    const long i = sonar_map_cell(m, x, y);
    if (i < 0) return;
    const size_t k = static_cast<size_t>(i);
    if (m.stamp[k] != id) {
      m.stamp[k] = id;
      m.mark[k] = 0;
      touched.push_back(i);
    }
    m.mark[k] = std::max(m.mark[k], what);
  };
  for (int j = 0; j <= nr; ++j) {
    const double th = syaw + (nr == 0 ? 0.0 : -0.5 * fov + fov * j / nr);
    const double ux = std::cos(th), uy = std::sin(th);
    const bool free_ray = p.free_half <= 0.0 || nr == 0 || std::fabs(-0.5 * fov + fov * j / nr) <= p.free_half + 1e-9;
    if (free_ray)
      for (double t = p.free_start; t < r - res; t += 0.5 * res) put(sx + t * ux, sy + t * uy, 1);
    for (double t = r - 0.5 * res; t <= r + 0.5 * res; t += 0.5 * res) put(sx + t * ux, sy + t * uy, 2);
  }
  int n_arc = 0;
  for (long i : touched) n_arc += m.mark[static_cast<size_t>(i)] == 2;
  const double occ = p.arc_norm > 0 && n_arc > 0 ? p.l_occ * std::min(1.0, p.arc_norm / n_arc) : p.l_occ;
  for (long i : touched) {
    const size_t k = static_cast<size_t>(i);
    const double d = m.mark[k] == 2 ? occ : p.l_free;
    m.lo[k] = static_cast<float>(std::clamp(m.lo[k] + d, -p.l_clamp, p.l_clamp));
  }
}

}  // namespace limo_fire_navigation
