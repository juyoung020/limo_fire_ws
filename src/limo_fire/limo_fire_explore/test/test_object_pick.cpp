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

namespace {
// 두 방 (0.05 m 칸, 6 × 3 m): x = 3.0 ~ 3.1 m 칸막이, y 1.3 ~ 2.0 m 문틈 0.7 m. right_known = false 면 칸막이 오른쪽은 모름
std::vector<int8_t> two_rooms(int W, int H, bool right_known) {
  std::vector<int8_t> g((size_t)W * H, 0);
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x) {
      const double cx = (x + 0.5) * 0.05, cy = (y + 0.5) * 0.05;
      if (x == 0 || y == 0 || x == W - 1 || y == H - 1) g[(size_t)y * W + x] = 100;
      if (cx >= 3.0 && cx < 3.1 && !(cy > 1.3 && cy < 2.0)) g[(size_t)y * W + x] = 100;
      if (!right_known && cx >= 3.1) g[(size_t)y * W + x] = -1;
    }
  return g;
}
}  // namespace

TEST(ObjectPick, RobotSideForDoor) {
  // 문 자리가 문틈 너머 0.5 m 로 찍힘 (열린 문 — 깊이가 너머 방): 옛 규칙은 물체에 가까운 띠 — 문틀 사이(경로 계획 반경으로는 못 섬)에,
  // 로봇 쪽 우선 + 넓은 둘레면 로봇이 있는 방 칸막이에서 떨어진 칸에 섬
  const int W = 120, H = 60;
  const auto g = two_rooms(W, H, true);
  limo_fire_explore::StandCfg c;
  const auto old_rule = limo_fire_explore::stand_spot(g.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 3.55, 1.65, c);
  ASSERT_TRUE(old_rule.has_value());
  EXPECT_GT(old_rule->first, 3.0 - 0.35);   // 문틀 곁
  c.side_weight = 1.0;
  c.clear_radius = 0.35;
  const auto side = limo_fire_explore::stand_spot(g.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 3.55, 1.65, c);
  ASSERT_TRUE(side.has_value());
  EXPECT_LT(side->first, 3.0 - 0.35 + 1e-9);   // 로봇 방, 칸막이에서 넓은 둘레만큼 떨어짐
}

TEST(ObjectPick, KeepPreviousSpot) {
  const int W = 100, H = 100;
  std::vector<int8_t> g((size_t)W * H, 0);
  limo_fire_explore::StandCfg c;
  // 앞서 고른 자리 (물체 동쪽 0.8 m) 가 아직 설 수 있으면 로봇(서쪽)에 더 가까운 칸이 있어도 그대로
  const auto k = limo_fire_explore::stand_spot(g.data(), W, H, 0.1, 0.0, 0.0, 1.0, 5.05, 5.05, 5.05, c, std::make_pair(5.85, 5.05));
  ASSERT_TRUE(k.has_value());
  EXPECT_NEAR(k->first, 5.85, 1e-9);
  // 그 자리가 막히면 다시 고름
  g[(size_t)50 * W + 58] = 100;
  const auto r = limo_fire_explore::stand_spot(g.data(), W, H, 0.1, 0.0, 0.0, 1.0, 5.05, 5.05, 5.05, c, std::make_pair(5.85, 5.05));
  ASSERT_TRUE(r.has_value());
  EXPECT_LT(r->first, 5.05);
}

TEST(ObjectPick, ApproachThroughDoorWhenRoomUnknown) {
  // 물체가 아직 모르는 방에: 설 자리 없음 → 다가가기 (문 앞, 물체에 더 가까운 이어진 칸) · 다 쓰면 까닭
  const int W = 120, H = 60;
  const auto g = two_rooms(W, H, false);
  limo_fire_explore::StandCfg c;
  c.clear_radius = 0.35;
  limo_fire_explore::ApproachCfg a;
  EXPECT_FALSE(limo_fire_explore::stand_spot(g.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 5.0, 1.5, c).has_value());
  const auto p = limo_fire_explore::plan_goto(g.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 5.0, 1.5, c, a, 0);
  ASSERT_EQ(p.kind, limo_fire_explore::GotoPlan::kApproach);
  EXPECT_LT(p.x, 3.0);
  EXPECT_GT(p.x, 2.2);
  EXPECT_LT(std::hypot(p.x - 5.0, p.y - 1.5), std::hypot(1.0 - 5.0, 1.65 - 1.5) - a.min_gain);
  // 이미 그 자리에 있으면 더 다가갈 곳 없음
  const auto q = limo_fire_explore::plan_goto(g.data(), W, H, 0.05, 0.0, 0.0, p.x, p.y, 5.0, 1.5, c, a, 1);
  EXPECT_EQ(q.kind, limo_fire_explore::GotoPlan::kNone);
  EXPECT_FALSE(q.why.empty());
  // 다가가기 번을 다 썼거나 끄면 못 감
  EXPECT_EQ(limo_fire_explore::plan_goto(g.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 5.0, 1.5, c, a, a.max_hops).kind, limo_fire_explore::GotoPlan::kNone);
  a.max_hops = 0;
  EXPECT_EQ(limo_fire_explore::plan_goto(g.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 5.0, 1.5, c, a, 0).kind, limo_fire_explore::GotoPlan::kNone);
  // 방이 보이면 설 자리
  const auto g2 = two_rooms(W, H, true);
  a.max_hops = 4;
  EXPECT_EQ(limo_fire_explore::plan_goto(g2.data(), W, H, 0.05, 0.0, 0.0, 1.0, 1.65, 5.0, 1.5, c, a, 1).kind, limo_fire_explore::GotoPlan::kStand);
}
