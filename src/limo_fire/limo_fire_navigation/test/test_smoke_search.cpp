// 연기 속 사람 수색: 경유지가 갈 수 있는 바닥을 다 덮는지, 막힌 방은 빼는지, 벽만 보고 서지 않는지, 벽 밖 표적을 거르는지
#include <gtest/gtest.h>
#include "limo_fire_navigation/smoke_search.hpp"
using namespace limo_fire_navigation;
// 4 × 3 m 방, 가운데 세로 벽(아래쪽 1 m 는 문). 오른쪽 위 구석에 막힌 작은 칸
static Grid room() {
  Grid g;
  g.width = 80, g.height = 60;
  g.data.assign(80 * 60, 0);
  const auto wall = [&](int x, int y) { g.data[y * 80 + x] = 100; };
  for (int x = 0; x < 80; ++x) wall(x, 0), wall(x, 59);
  for (int y = 0; y < 60; ++y) wall(0, y), wall(79, y);
  for (int y = 20; y < 60; ++y) wall(40, y);
  for (int k = 60; k < 80; ++k) wall(k, 45);
  for (int k = 45; k < 60; ++k) wall(60, k);
  return g;
}
static SearchBoard board(double spacing = 1.0) {
  SearchParams p;
  p.spacing = spacing;
  SearchBoard b(p);
  b.set_map(room());
  return b;
}
TEST(SmokeSearch, WallHidesFloor) {
  auto b = board();
  b.update_reach(1.0, 2.0);
  b.mark({1.0, 2.0, 0.0});
  EXPECT_TRUE(b.seen_floor(40 * 80 + 30));    // 같은 방, 앞
  EXPECT_FALSE(b.seen_floor(40 * 80 + 50));   // 벽 너머
}
TEST(SmokeSearch, RouteVisitsBothRooms) {
  auto b = board();
  const auto r = b.plan(1.0, 2.0);
  int left = 0, right = 0;
  for (const auto& s : r.stops) {
    EXPECT_TRUE(b.reachable(s.x, s.y));
    EXPECT_FALSE(s.x > 3.0 && s.y > 2.25);   // 막힌 작은 칸
    (s.x < 2.0 ? left : right) += 1;
  }
  EXPECT_GE(left, 2);
  EXPECT_GE(right, 2);
  // 왼쪽 방을 다 본 뒤 건너가므로 방을 바꾸는 것은 한 번
  int cross = 0;
  for (size_t i = 1; i < r.stops.size(); ++i) cross += (r.stops[i].x < 2.0) != (r.stops[i - 1].x < 2.0);
  EXPECT_EQ(cross, 1);
  EXPECT_GT(r.length, 2.0);
  EXPECT_LT(r.length, 12.0);
  EXPECT_GT(board(0.5).plan(1.0, 2.0).stops.size(), r.stops.size());
}
TEST(SmokeSearch, LookingAtEachStopSeesFloor) {
  auto b = board();
  for (const auto& s : b.plan(1.0, 2.0).stops) b.mark({s.x, s.y, b.look(s.x, s.y)});
  EXPECT_GT(b.ratio(), 0.9);
}
TEST(SmokeSearch, LooksAwayFromWall) {
  auto b = board();
  b.update_reach(0.4, 1.5);
  EXPECT_LT(std::fabs(b.look(0.4, 1.5)), M_PI / 2);   // 왼쪽 벽 앞 — 방 안쪽(+x)
  b.mark({0.4, 1.5, 0.0});
  b.mark({0.4, 1.5, M_PI});
  EXPECT_LT(std::fabs(b.look(0.4, 1.5)), M_PI / 2);   // 다 본 뒤에도
}
TEST(SmokeSearch, DropsTargetsOutside) {
  auto b = board();
  b.update_reach(1.0, 2.0);
  EXPECT_TRUE(b.on_floor(1.5, 1.5, 0.1));
  EXPECT_FALSE(b.on_floor(-0.5, 1.5, 0.1));   // 바깥벽 너머
  EXPECT_FALSE(b.on_floor(3.5, 2.6, 0.1));    // 못 가는 작은 칸
}
TEST(SmokeSearch, NowhereToGo) {
  auto b = board();
  EXPECT_TRUE(b.plan(20.0, 20.0).stops.empty());
}
