// 초음파만으로 지도 그리기: 벽 앞 메아리는 벽 자리에 "있음", 그 앞 원뿔은 "비었음". 원뿔이 넓을수록 호가 길다
#include <gtest/gtest.h>

#include <cmath>

#include "limo_fire_navigation/sonar_map.hpp"

using namespace limo_fire_navigation;

namespace {
Grid empty_grid() {
  Grid g;
  g.width = 100;
  g.height = 100;
  g.resolution = 0.05;
  g.data.assign(100 * 100, 0);
  return g;
}
int count_occ(const SonarMap& m) {
  int n = 0;
  for (float v : m.lo) n += v > 0.0f;
  return n;
}
}  // namespace

TEST(SonarMap, MarksArcAndFreeCone) {
  SonarMap m = sonar_map_like(empty_grid());
  const SonarMapParams p;
  sonar_map_add(m, 1.0, 2.5, 0.0, 2.0, 15.0 * M_PI / 180.0, p);
  EXPECT_GT(m.lo[static_cast<size_t>(sonar_map_cell(m, 3.0, 2.5))], 0.0f);   // 잰 거리 자리
  EXPECT_LT(m.lo[static_cast<size_t>(sonar_map_cell(m, 2.0, 2.5))], 0.0f);   // 그 앞
  EXPECT_EQ(m.lo[static_cast<size_t>(sonar_map_cell(m, 3.5, 2.5))], 0.0f);   // 그 뒤는 모름
  EXPECT_EQ(m.lo[static_cast<size_t>(sonar_map_cell(m, 2.0, 3.5))], 0.0f);   // 원뿔 밖
}

TEST(SonarMap, WiderConeLongerArc) {
  const SonarMapParams p;
  SonarMap narrow = sonar_map_like(empty_grid()), wide = sonar_map_like(empty_grid());
  sonar_map_add(narrow, 1.0, 2.5, 0.0, 2.0, 3.0 * M_PI / 180.0, p);
  sonar_map_add(wide, 1.0, 2.5, 0.0, 2.0, 30.0 * M_PI / 180.0, p);
  EXPECT_GT(count_occ(wide), 4 * count_occ(narrow));
}

TEST(SonarMap, RepeatedEchoesAccumulateOncePerEcho) {
  const SonarMapParams p;
  SonarMap m = sonar_map_like(empty_grid());
  for (int i = 0; i < 3; ++i) sonar_map_add(m, 1.0, 2.5, 0.0, 2.0, 15.0 * M_PI / 180.0, p);
  EXPECT_NEAR(m.lo[static_cast<size_t>(sonar_map_cell(m, 3.0, 2.5))], 3 * p.l_occ, 1e-5);
  EXPECT_EQ(m.echoes, 3);
}
