// "○○ 로 가" 규칙 시험 (object_pick.h — 클래스 목록 읽기 · 물체 고르기 · 설 자리): colcon test --packages-select limo_fire_explore
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "limo_fire_explore/object_pick.h"

using limo_fire_explore::PickObj;

TEST(ObjectPick, LoadClassFiles) {
  const std::string a = testing::TempDir() + "/cls_a.yaml", b = testing::TempDir() + "/cls_b.yaml";
  std::ofstream(a) << "/perception/object_detector:\n  ros__parameters:\n    class_names: [person, door]\n/perception/object_map:\n  ros__parameters:\n    min_score: 0.5\n";
  std::ofstream(b) << "/perception/object_map:\n  ros__parameters:\n    class_names: [fire, person]\n";
  const auto c = limo_fire_explore::load_class_files({a, b}, "/nowhere");
  EXPECT_EQ(c, (std::vector<std::string>{"person", "door", "fire"}));
  std::remove(a.c_str());
  std::remove(b.c_str());
}

TEST(ObjectPick, ParseClassWords) {
  const auto w = limo_fire_explore::parse_class_words({"불=fire", "소화기=fire_extinguisher", "틀림", "=x", "y="});
  ASSERT_EQ(w.size(), 2u);
  EXPECT_EQ(w[0].first, "불");
  EXPECT_EQ(w[1].second, "fire_extinguisher");
}

TEST(ObjectPick, NameBeatsClassAndLongerNameFirst) {
  const std::vector<PickObj> objs = {{"fire-1", "fire", 1.0, 0.0}, {"fire_extinguisher-1", "fire_extinguisher", 5.0, 0.0}};
  const auto pk = limo_fire_explore::pick_object("fire_extinguisher-1 로 가", objs, {"fire", "fire_extinguisher"}, {}, std::make_pair(0.0, 0.0));
  EXPECT_EQ(pk.index, 1);
  EXPECT_EQ(pk.how, "이름");
}

TEST(ObjectPick, ClassWordPicksNearest) {
  const std::vector<PickObj> objs = {{"fire_extinguisher-1", "fire_extinguisher", 4.0, 0.0}, {"fire_extinguisher-2", "fire_extinguisher", 1.0, 0.0},
                                     {"door-1", "door", 0.5, 0.0}};
  const auto words = limo_fire_explore::parse_class_words({"소화기=fire_extinguisher"});
  const auto pk = limo_fire_explore::pick_object("소화기로 가", objs, {"fire_extinguisher", "door"}, words, std::make_pair(0.0, 0.0));
  EXPECT_EQ(pk.index, 1);
  EXPECT_EQ(pk.how, "클래스 fire_extinguisher");
  // 밑줄 클래스는 띄어 쓴 낱말로도
  const std::vector<PickObj> sign = {{"exit_sign-1", "exit_sign", 1.0, 1.0}};
  EXPECT_EQ(limo_fire_explore::pick_object("go to the exit sign", sign, {"exit_sign"}, {}, std::nullopt).index, 0);
}

TEST(ObjectPick, NotRecognizedOrNotOnMap) {
  const std::vector<PickObj> objs = {{"fire_extinguisher-1", "fire_extinguisher", 1.0, 0.0}};
  const auto none = limo_fire_explore::pick_object("피아노로 가", objs, {"fire_extinguisher", "door"}, {}, std::nullopt);
  EXPECT_EQ(none.index, -1);
  EXPECT_EQ(none.why, "물체 이름·종류를 못 알아봄");
  const auto missing = limo_fire_explore::pick_object("door", objs, {"fire_extinguisher", "door"}, {}, std::nullopt);
  EXPECT_EQ(missing.index, -1);
  EXPECT_EQ(missing.how, "클래스 door");
  EXPECT_FALSE(missing.why.empty());
}

TEST(ObjectPick, StandSpotInFreeRingFacingRobot) {
  // 10 × 10 m 빈 격자 (0.1 m), 가운데 물체 한 칸 막힘 — 설 자리는 고리 안쪽 띠 · 로봇 쪽
  const int W = 100, H = 100;
  const double res = 0.1;
  std::vector<int8_t> g((size_t)W * H, 0);
  g[(size_t)50 * W + 50] = 100;
  limo_fire_explore::StandCfg c;
  const auto s = limo_fire_explore::stand_spot(g.data(), W, H, res, 0.0, 0.0, 1.0, 5.05, 5.05, 5.05, c);
  ASSERT_TRUE(s.has_value());
  const double d = std::hypot(s->first - 5.05, s->second - 5.05);
  EXPECT_GE(d, c.stand_dist - 1e-9);
  EXPECT_LT(d, c.stand_dist + 0.1 + 1e-9);
  EXPECT_LT(s->first, 5.05);   // 로봇(서쪽) 쪽
  // 로봇이 격자 밖이면 없음
  EXPECT_FALSE(limo_fire_explore::stand_spot(g.data(), W, H, res, 0.0, 0.0, -1.0, 5.0, 5.05, 5.05, c).has_value());
  // 모르는 칸(−1)으로 둘러싸이면 갈 수 없음
  std::vector<int8_t> unk((size_t)W * H, -1);
  for (int y = 0; y < 10; ++y)
    for (int x = 0; x < 10; ++x) unk[(size_t)y * W + x] = 0;
  EXPECT_FALSE(limo_fire_explore::stand_spot(unk.data(), W, H, res, 0.0, 0.0, 0.5, 0.5, 5.05, 5.05, c).has_value());
}
