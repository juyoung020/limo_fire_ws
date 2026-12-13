// 연기 속 열화상 수색: 벽 너머는 안 본 것, 못 가는 방은 안 셈, 다 볼 때까지 끝남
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
TEST(SmokeSearch, WallHidesFloor) {
  SearchBoard b;
  b.set_map(room());
  b.update_reach(1.0, 2.0);
  b.mark({1.0, 2.0, 0.0});
  EXPECT_TRUE(b.seen_floor(40 * 80 + 30));    // 같은 방, 앞
  EXPECT_FALSE(b.seen_floor(40 * 80 + 50));   // 벽 너머
  EXPECT_TRUE(b.unseen_floor(30 * 80 + 50));
  EXPECT_FALSE(b.unseen_floor(52 * 80 + 70));   // 못 가는 작은 칸은 안 셈
}
TEST(SmokeSearch, CoversWholeRoom) {
  SearchBoard b;
  b.set_map(room());
  Pose2 p{1.0, 2.0, 0.0};
  int n = 0;
  for (; n < 60; ++n) {
    b.update_reach(p.x, p.y);
    b.mark(p);
    const auto g = b.next(p, {});
    if (!g) break;
    p = g->pose;
  }
  EXPECT_LT(n, 60);
  EXPECT_GT(b.ratio(), 0.9);
}
TEST(SmokeSearch, SkipsBadPlace) {
  SearchBoard b;
  b.set_map(room());
  b.update_reach(1.0, 2.0);
  const auto g = b.next({1.0, 2.0, 0.0}, {});
  ASSERT_TRUE(g);
  const auto h = b.next({1.0, 2.0, 0.0}, {g->pose});
  ASSERT_TRUE(h);
  EXPECT_GE(std::hypot(h->pose.x - g->pose.x, h->pose.y - g->pose.y), 0.4);
}
