// 지도에 없는 장애물 기억: 찍기(min_hits·min_gap·max_range·always_within), 빈 곳 지우기, 저장 지도는 그대로
#include <gtest/gtest.h>

#include "limo_fire_navigation/sonar_memory.hpp"

using limo_fire_navigation::Grid;
using limo_fire_navigation::MemoryParams;
using limo_fire_navigation::ObstacleMemory;
using limo_fire_navigation::cell_index;
using limo_fire_navigation::expected_range;
using limo_fire_navigation::same_map;

namespace {

constexpr double kFov = 0.26;   // 15°

// 2 m × 2 m, 0.05 m 칸, x = 1.5 m 에 세로 벽
Grid room() {
  Grid g;
  g.width = g.height = 40;
  g.resolution = 0.05;
  g.data.assign(40 * 40, 0);
  for (int y = 0; y < 40; ++y) g.data[static_cast<size_t>(y * 40 + 30)] = 100;
  return g;
}

int8_t at(const Grid& g, double x, double y) { return g.data[static_cast<size_t>(cell_index(g, x, y))]; }

}  // namespace

TEST(SonarMemory, ExpectedRangeSeesWall) {
  EXPECT_NEAR(expected_range(room(), 0.2, 1.0, 0.0, kFov, 7, 3.0), 1.3, 0.03);
  EXPECT_TRUE(std::isinf(expected_range(room(), 0.2, 1.0, 0.0, kFov, 7, 1.0)));
}

TEST(SonarMemory, MarksUnmappedAfterMinHits) {
  ObstacleMemory m;
  m.reset(room());
  EXPECT_FALSE(m.add_echo(0.2, 1.0, 0.0, 0.5, kFov));   // 한 번은 잡음일 수 있음
  EXPECT_EQ(at(m.grid(), 0.72, 1.0), 0);
  EXPECT_TRUE(m.add_echo(0.2, 1.0, 0.0, 0.5, kFov));
  EXPECT_EQ(at(m.grid(), 0.72, 1.0), 100);
  EXPECT_EQ(at(m.grid(), 0.98, 1.0), 100);              // depth 0.3 만큼 뒤까지
  EXPECT_EQ(at(m.grid(), 1.07, 1.0), 0);
  EXPECT_GE(m.cells(), 7);   // 0.3 m / 0.05 m = 6 칸 + 양 끝 (칸 경계에 걸리면 하나 더)
  EXPECT_LE(m.cells(), 8);
  EXPECT_EQ(at(m.base(), 0.72, 1.0), 0);                // 저장 지도는 그대로
}

TEST(SonarMemory, IgnoresMappedWallAndFarEchoes) {
  ObstacleMemory m;
  m.reset(room());
  for (int i = 0; i < 5; ++i) m.add_echo(0.6, 1.0, 0.0, 0.9, kFov);   // 지도 벽(0.9 m)과 같음
  EXPECT_EQ(m.cells(), 0);
  for (int i = 0; i < 5; ++i) m.add_echo(0.0, 1.0, 0.0, 1.1, kFov);   // max_range 1.0 넘음
  EXPECT_EQ(m.cells(), 0);
}

TEST(SonarMemory, AlwaysWithinMarksEvenOnMappedWall) {
  ObstacleMemory m;
  m.reset(room());
  for (int i = 0; i < 3; ++i) m.add_echo(1.25, 1.0, 0.0, 0.25, kFov);   // 지도 벽이지만 0.3 m 안
  EXPECT_GT(m.cells(), 0);                                             // 벽 뒤(지도에 없던 칸)까지 두께
  EXPECT_EQ(at(m.grid(), 1.52, 1.0), 100);
}

TEST(SonarMemory, CarveRemovesStaleMarks) {
  ObstacleMemory m;
  m.reset(room());
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  ASSERT_GT(m.cells(), 0);
  // 물체가 치워져 벽(1.3 m)까지 메아리: 1.2 m 까지는 비었다
  EXPECT_TRUE(m.add_echo(0.2, 1.0, 0.0, 1.3, kFov));
  EXPECT_EQ(m.cells(), 0);
  EXPECT_EQ(at(m.grid(), 0.72, 1.0), 0);
  EXPECT_EQ(at(m.grid(), 1.52, 1.0), 100);   // 저장 지도 벽은 남음
}

TEST(SonarMemory, ClearRestoresBase) {
  ObstacleMemory m;
  m.reset(room());
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  EXPECT_TRUE(m.clear());
  EXPECT_EQ(m.cells(), 0);
  EXPECT_TRUE(m.grid().data == m.base().data);
  EXPECT_FALSE(m.clear());
}

TEST(SonarMemory, NotReadyIgnores) {
  ObstacleMemory m;
  EXPECT_FALSE(m.ready());
  EXPECT_FALSE(m.add_echo(0.2, 1.0, 0.0, 0.5, kFov));
}

TEST(SonarMemory, SameMap) {
  Grid a = room(), b = room();
  EXPECT_TRUE(same_map(a, b));
  b.data[5] = 100;
  EXPECT_FALSE(same_map(a, b));
  b = room();
  b.origin_x = 0.1;
  EXPECT_FALSE(same_map(a, b));
}

TEST(SonarMemory, MinHitsParam) {
  MemoryParams p;
  p.min_hits = 3;
  ObstacleMemory m(p);
  m.reset(room());
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  EXPECT_EQ(m.cells(), 0);
  m.add_echo(0.2, 1.0, 0.0, 0.5, kFov);
  EXPECT_GT(m.cells(), 0);
}
