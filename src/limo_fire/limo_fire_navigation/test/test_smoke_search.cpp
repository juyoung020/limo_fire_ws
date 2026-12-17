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
TEST(SmokeSearch, DropsTargetsBehindWall) {
  auto b = board();
  const Pose2 eye{1.0, 2.0, 0.0};   // 벽은 x = 2.0
  EXPECT_FALSE(b.behind_wall(eye, 1.8, 2.0, 0.35));
  EXPECT_FALSE(b.behind_wall(eye, 2.2, 2.0, 0.35));   // 벽에 붙음 — 자세 오차로 봐줌
  EXPECT_TRUE(b.behind_wall(eye, 2.8, 2.0, 0.35));    // 벽 너머 방
  EXPECT_FALSE(b.behind_wall({1.0, 0.5, 0.0}, 2.8, 0.5, 0.35));   // 문으로는 보임
}
TEST(SmokeSearch, StandsInFrontOfCandidate) {
  auto b = board();
  b.update_reach(1.0, 2.0);
  const auto p = b.stand_near(1.85, 2.0, 0.6, 1.2, 0.9, 0.35);   // 벽에 기댄 후보
  ASSERT_TRUE(p.has_value());
  const double d = std::hypot(1.85 - p->x, 2.0 - p->y);
  EXPECT_GE(d, 0.6);
  EXPECT_LE(d, 1.2);
  EXPECT_LT(p->x, 2.0);   // 벽 너머에 서지 않음
  EXPECT_TRUE(b.reachable(p->x, p->y));
  EXPECT_NEAR(std::remainder(p->yaw - std::atan2(2.0 - p->y, 1.85 - p->x), 2 * M_PI), 0.0, 1e-6);
  EXPECT_FALSE(b.stand_near(3.6, 2.7, 0.6, 1.2, 0.9, 0.35).has_value());   // 막힌 작은 칸 안 — 볼 자리 없음
}
TEST(SmokeSearch, RadarAndThermalSamePerson) {
  const Pose2 ray{0.0, 0.0, 0.0};
  EXPECT_TRUE(same_person(ray, 0.8, 0.5, 1.7, 0.6));    // 32° 지만 옆으로 0.5 m — 레이더 자리 오차
  EXPECT_FALSE(same_person(ray, 0.8, 0.8, 1.7, 0.6));
  EXPECT_TRUE(same_person(ray, 2.8, 0.5, 1.7, 0.6));    // 멀면 방향만 봄
  EXPECT_FALSE(same_person(ray, 2.8, 1.0, 1.7, 0.6));
  EXPECT_FALSE(same_person(ray, -0.5, 0.1, 1.7, 0.6));  // 뒤쪽
}
TEST(SmokeSearch, NowhereToGo) {
  auto b = board();
  EXPECT_TRUE(b.plan(20.0, 20.0).stops.empty());
}
// 얼굴 크기가 같아도 몸이 크게 보이는 쪽(가까운 사람)만 크게 센다. 사람이 화면 반을 넘게 채워도 바탕은 벽 온도
TEST(SmokeSearch, BodySizeTellsNearFromFar) {
  const auto shot = [](int bw, int bh) {
    std::vector<float> t(32 * 24, 19.5f);
    for (int y = 24 - bh; y < 24; ++y)
      for (int x = 2; x < 2 + bw; ++x) t[y * 32 + x] = 25.0f;
    for (int y = 24 - bh; y < 24 - bh + 3; ++y)
      for (int x = 3; x < 7; ++x) t[y * 32 + x] = 30.0f;
    return hot_blobs(t, 32, 24, 27.0, 4.0, 50.0);
  };
  const auto far = shot(8, 10), near = shot(24, 22);
  ASSERT_EQ(far.size(), 1u);
  ASSERT_EQ(near.size(), 1u);
  EXPECT_EQ(far[0].px, 12);
  EXPECT_EQ(near[0].px, 12);
  EXPECT_NEAR(far[0].body, 80, 2);
  EXPECT_NEAR(near[0].body, 528, 2);   // 무늬를 고르며 모서리 화소가 빠짐
  EXPECT_NEAR(near[0].col, 5.0, 1e-6);
  EXPECT_FLOAT_EQ(near[0].top, 30.0f);
  EXPECT_TRUE(hot_blobs(std::vector<float>(32 * 24, 19.5f), 32, 24, 27.0, 4.0, 50.0).empty());
  EXPECT_TRUE(hot_blobs({}, 32, 24, 27.0, 4.0, 50.0).empty());
}
// 사람을 찾으면 hold 동안 한 번 방송, 같은 자리 둘레에서는 다시 안 틀고, 떨어진 곳에서 새로 찾으면 다시 튼다
// 불 옆의 사람: 불 덩어리에 먹히지 않고, 불 크기가 몸에 더해지지 않고, 불만 있으면 사람이 없음
TEST(SmokeSearch, PersonBesideFire) {
  const auto shot = [](double person, double fire, double r, double halo) {   // 가운데 열, 없으면 음수
    std::vector<float> t(32 * 24, 21.0f);
    for (int y = 0; y < 24; ++y)
      for (int x = 0; x < 32; ++x) {
        double v = 21.0;
        if (person >= 0 && std::fabs(x + 0.5 - person) < 5.5 && y >= 3) v = y < 9 ? 31.0 : 26.5;
        const double d = std::hypot(x + 0.5 - fire, y - 17.0);
        if (fire >= 0) v = std::max(v, d < r ? 100.0 : 21.0 + 79.0 * std::exp(-(d - r) / halo));
        t[y * 32 + x] = static_cast<float>(v);
      }
    int fires = 0, people = 0;
    for (const auto& b : hot_blobs(t, 32, 24, 27.0, 4.0, 50.0)) (b.fire ? fires : people) += b.fire || b.body >= 150;
    return std::make_pair(fires, people);
  };
  EXPECT_EQ(shot(10, -1, 0, 1), std::make_pair(0, 1));
  EXPECT_EQ(shot(-1, 24, 2, 1), std::make_pair(1, 0));
  EXPECT_EQ(shot(-1, 22, 5, 3), std::make_pair(1, 0));   // 둘레까지 데운 큰 불
  EXPECT_EQ(shot(8, 26, 2, 1), std::make_pair(1, 1));    // 떨어짐
  EXPECT_EQ(shot(12, 20, 2, 1), std::make_pair(1, 1));   // 붙어 보임
}
// 센서의 바둑판무늬(±1 °C)에도 몸이 한 덩어리로 남음
TEST(SmokeSearch, CheckerNoiseKeepsBodyWhole) {
  std::vector<float> t(32 * 24);
  for (int y = 0; y < 24; ++y)
    for (int x = 0; x < 32; ++x) {
      const bool body = x >= 8 && x < 20 && y >= 6;
      t[y * 32 + x] = (body ? (y < 10 ? 30.0f : 24.6f) : 21.0f) + ((x + y) % 2 ? 1.0f : -1.0f);
    }
  const auto b = hot_blobs(t, 32, 24, 27.0, 3.0, 40.0);
  ASSERT_EQ(b.size(), 1u);
  EXPECT_FALSE(b[0].fire);
  EXPECT_GT(b[0].body, 150);
}
TEST(SmokeSearch, AnnounceOncePerPlace) {
  AnnounceTimer a(10.0, 1.5);
  EXPECT_FALSE(a.people(0, 0.0, 0, 0));
  EXPECT_TRUE(a.people(1, 1.0, 0, 0));      // 첫 사람: 켬
  EXPECT_TRUE(a.active(5.0));
  EXPECT_FALSE(a.people(2, 8.0, 0, 0));     // 방송 중 또 찾음: 늘리지 않음 (걷는 사람 때문에 끝없이 서 있지 않게)
  EXPECT_FALSE(a.due_off(10.9));
  EXPECT_TRUE(a.due_off(11.0));
  EXPECT_FALSE(a.due_off(11.1));            // 한 번만
  EXPECT_FALSE(a.people(3, 12.0, 1.0, 0));  // 방송한 자리에서 1 m: 이미 들었음
  EXPECT_FALSE(a.people(3, 13.0, 3.0, 0));  // 멀어졌지만 새로 찾은 사람 없음
  EXPECT_TRUE(a.people(4, 14.0, 3.0, 0));   // 떨어진 곳에서 새 사람: 켬
  EXPECT_TRUE(a.stop());
  EXPECT_FALSE(a.active(14.5));
  EXPECT_FALSE(a.stop());
  a.reset();
  EXPECT_TRUE(a.people(1, 20.0, 0, 0));     // 새 수색
  a.failed();                               // 스피커 없음: 안 기다리고, 같은 자리에서도 다시 해 봄
  EXPECT_FALSE(a.active(20.1));
  EXPECT_FALSE(a.due_off(50.0));
  EXPECT_TRUE(a.people(2, 21.0, 0, 0));
}
// 레이더가 끊기면 열화상으로, 이어서 들어올 때만 레이더로 돌아간다
TEST(SmokeSearch, RadarLostFallsBackToThermal) {
  RadarWatch w(true, 1.0, 3.0);
  double t = 0.0;
  const auto run = [&](double until, bool radar) {   // 0.1 s 마다. 센서가 바뀐 횟수
    int n = 0;
    for (; t < until - 1e-6; t += 0.1) {
      if (radar) w.heard(t);
      n += w.update(t);
    }
    return n;
  };
  EXPECT_EQ(run(2.0, false), 0);
  EXPECT_FALSE(w.ok());            // 한 번도 안 옴: 열화상
  EXPECT_EQ(run(4.5, true), 0);    // 2.5 s 째: 아직
  EXPECT_EQ(run(6.0, true), 1);
  EXPECT_TRUE(w.ok());
  EXPECT_EQ(run(6.8, false), 0);   // 0.8 s 끊김: 그대로
  EXPECT_TRUE(w.ok());
  EXPECT_EQ(run(8.0, true), 0);
  EXPECT_EQ(run(9.5, false), 1);   // 1.5 s 끊김: 열화상
  EXPECT_FALSE(w.ok());
  for (int i = 0; i < 4; ++i) {    // 헐거운 선: 2 s 붙었다 1.5 s 떨어졌다 — 열화상에 머묾
    EXPECT_EQ(run(t + 2.0, true), 0);
    EXPECT_EQ(run(t + 1.5, false), 0);
  }
  EXPECT_FALSE(w.ok());
  EXPECT_EQ(run(t + 4.0, true), 1);
  EXPECT_TRUE(w.ok());
}
// 노드가 계산하느라 5 s 멈췄다 깨어나면 밀린 레이더를 읽기 전에 끊긴 것으로 보지 않는다
TEST(SmokeSearch, BusyNodeIsNotRadarLoss) {
  RadarWatch w(true, 1.0, 3.0);
  double t = 0.0;
  for (; t < 4.0; t += 0.1) w.heard(t), w.update(t);
  ASSERT_TRUE(w.ok());
  t += 5.0;
  EXPECT_FALSE(w.update(t));
  EXPECT_TRUE(w.ok());
  for (int i = 0; i < 12; ++i) w.update(t += 0.1);   // 그 뒤로도 안 오면 끊김
  EXPECT_FALSE(w.ok());
}
TEST(SmokeSearch, RadarDisabledStaysThermal) {
  RadarWatch w(false, 1.0, 3.0);
  for (double t = 0.0; t < 10.0; t += 0.1) {
    w.heard(t);
    EXPECT_FALSE(w.update(t));
  }
  EXPECT_FALSE(w.ok());
}
// 센서가 바뀌면 본 바닥도 그 센서 시야만큼만 는다
TEST(SmokeSearch, SeenFloorFollowsSensorView) {
  Grid g;
  g.width = g.height = 80, g.resolution = 0.05;
  g.data.assign(80 * 80, 0);
  const auto seen = [&](double fov_deg, double view) {
    SearchBoard b;
    b.set_map(g);
    b.update_reach(2.0, 2.0);
    b.set_view(fov_deg * M_PI / 180, view);
    b.mark({2.0, 2.0, 0.0});
    return b.seen_area();
  };
  EXPECT_NEAR(seen(55.0, 1.2), 0.5 * 55 * M_PI / 180 * 1.2 * 1.2, 0.12);
  EXPECT_GT(seen(120.0, 3.0), 4 * seen(55.0, 1.2));
}
