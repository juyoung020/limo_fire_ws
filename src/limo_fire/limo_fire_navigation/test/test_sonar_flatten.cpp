// 초음파 호 펴기: 제자리 한 바퀴 메아리(원뿔 15°)를 편 선분은 지도 벽 위에 놓이고(호 점보다 벽에 가까움),
// 같은 센서의 이어진 같은 거리만 한 무리, 바닥 거리(1.85 m 넘음) 메아리는 버림. 빔 모순은 정답 자세에서 작고 90° 돌린 자세에서 큼
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <vector>

#include "limo_fire_navigation/sonar_flatten.hpp"
#include "limo_fire_navigation/sonar_memory.hpp"
#include "limo_fire_navigation/spin_localize.hpp"

using namespace limo_fire_navigation;

namespace {
constexpr double kRes = 0.05;
constexpr double kFov = 15.0 * M_PI / 180.0;

void fill(Grid& g, double x0, double y0, double x1, double y1) {
  for (int y = 0; y < g.height; ++y)
    for (int x = 0; x < g.width; ++x) {
      const double cx = (x + 0.5) * kRes, cy = (y + 0.5) * kRes;
      if (cx > x0 && cx < x1 && cy > y0 && cy < y1) g.data[static_cast<size_t>(y) * g.width + x] = 100;
    }
}
// 3 × 2.4 m 방 + 귀퉁이 기둥 — 로봇이 어디서 돌든 벽이 1.85 m 안에 여럿
Grid room() {
  Grid g;
  g.width = 60;
  g.height = 48;
  g.resolution = kRes;
  g.data.assign(60 * 48, 0);
  fill(g, 0, 0, 0.2, 2.4);
  fill(g, 2.8, 0, 3.0, 2.4);
  fill(g, 0, 0, 3.0, 0.2);
  fill(g, 0, 2.2, 3.0, 2.4);
  fill(g, 2.2, 1.6, 2.8, 2.2);
  return g;
}
// (x, y, yaw0) 에서 제자리 한 바퀴, 3° 마다 좌우 센서(앞 0.167 m · 옆 ±0.025 m · ±10°)가 원뿔 안 가장 가까운 벽을 잼
std::vector<FlatEcho> spin(const Grid& g, double x, double y, double yaw0) {
  std::vector<FlatEcho> out;
  double t = 0.0;
  for (double a = 0.0; a <= 2 * M_PI; a += 3.0 * M_PI / 180.0, t += 0.07)
    for (int side : {0, 1}) {
      const double ry = yaw0 + a, my = side ? -0.025 : 0.025, myaw = (side ? -10.0 : 10.0) * M_PI / 180.0;
      const double sx = x + std::cos(ry) * 0.167 - std::sin(ry) * my, sy = y + std::sin(ry) * 0.167 + std::cos(ry) * my;
      const double r = expected_range(g, sx, sy, ry + myaw, kFov, 15, 4.0);
      if (std::isfinite(r)) out.push_back({side, t, sx, sy, ry + myaw, r, kFov});
    }
  return out;
}
}  // namespace

TEST(SonarFlatten, FlatWallsLieOnMapWallsAlongWallDirection) {
  // 시뮬 센서는 원뿔 안 가장 가까운 벽을 정확히 재서 호도 벽에 거의 붙는다(실물에서 호가 뜨는 까닭인 의자 · 비스듬한 벽 반사는 없음).
  // 그래서 여기선 "편 선분이 벽 위에 · 벽과 나란히 · 길게 놓이는가" 만 본다. 실물 비교는 smoke_replay --sonar-flat
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const auto es = spin(g, 1.2, 1.0, 0.3);
  const auto walls = sonar_flatten(es, FlatParams{});
  // 무리 둘 이상(좌우 센서)이 이어진 벽: 방 벽(축 방향)과 2° 안, 선분 점이 지도 벽 6 cm 안, 원뿔 끝 점으로 늘어 0.5 m 넘음.
  // 무리 하나뿐인 조각은 모서리 · 기둥 끝(점 같은 반사)이라 비스듬할 수 있다 — 여기선 안 봄
  int walls_ok = 0;
  for (const auto& w : walls) {
    const double ang = std::atan2(w.y1 - w.y0, w.x1 - w.x0), len = std::hypot(w.x1 - w.x0, w.y1 - w.y0);
    std::printf("벽 %+6.1f° 길이 %.2f m (무리 %d · 늘림 %d)\n", ang * 180 / M_PI, len, w.groups, w.extended);
    if (w.groups < 2 || len < 0.5) continue;
    ++walls_ok;
    EXPECT_LT(std::fabs(std::remainder(ang, M_PI / 2)), 2.0 * M_PI / 180.0);
    for (const auto& q : sonar_flat_points({w}, 0.02)) EXPECT_LT(std::fabs(f.at(q.px, q.py)), 0.06) << "(" << q.px << ", " << q.py << ")";
  }
  EXPECT_GE(walls_ok, 4);   // 둘레 네 벽
}

TEST(SonarFlatten, RcdGroupsSameSensorContiguousSameRange) {
  std::vector<FlatEcho> es = {
      {0, 0.00, 0, 0, 0.00, 1.00, kFov}, {0, 0.07, 0, 0, 0.05, 1.01, kFov}, {0, 0.14, 0, 0, 0.10, 1.02, kFov},   // 무리
      {1, 0.03, 0, 0, 0.00, 1.01, kFov},                                                                       // 다른 센서 혼자
      {0, 0.21, 0, 0, 0.15, 1.30, kFov},                                                                       // 거리 튐
      {0, 0.90, 0, 0, 0.20, 1.30, kFov},                                                                       // 시각 끊김
  };
  const auto gs = sonar_rcd_groups(es, 0.04, 0.3, 2);
  ASSERT_EQ(gs.size(), 1u);
  EXPECT_EQ(gs[0].size(), 3u);
}

TEST(SonarFlatten, DropsFloorRangeEchoes) {
  std::vector<FlatEcho> es;
  for (int i = 0; i < 6; ++i) es.push_back({0, 0.07 * i, 0, 0, 0.05 * i, 2.2, kFov});   // 25° 폭 무리
  FlatParams p;
  EXPECT_TRUE(sonar_flatten(es, p).empty());
  p.max_range = 2.5;
  EXPECT_FALSE(sonar_flatten(es, p).empty());
}

TEST(SpinBeamContra, LowAtTruthHighWhenRotated) {
  const Grid g = room();
  std::vector<SonarBeam> bs;
  for (const auto& e : spin(g, 1.2, 1.0, 0.3)) bs.push_back({e.sx, e.sy, e.syaw, e.r > 1.85 ? INFINITY : e.r, e.fov});
  SpinParams p;
  EXPECT_LT(detail::spin_beam_contra(g, bs, 1.2, 1.0, 0, 0, 0, p), 0.05);
  for (double a : {M_PI / 2, M_PI, -M_PI / 2}) {
    const double c = detail::spin_beam_contra(g, bs, 1.2, 1.0, 0, 0, a, p);
    std::printf("돌림 %+.0f°: 빔 모순 %.0f %%\n", a * 180 / M_PI, 100 * c);
    EXPECT_GT(c, 0.08);
  }
}
