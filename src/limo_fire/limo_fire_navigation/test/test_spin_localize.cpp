// 제자리 한 바퀴 초음파로 시작 자세 찾기: 크게 틀린 사전(0.8 m · 25°)을 정답 가까이로, 긴 복도처럼 답이 하나가 아니면 안 받아들임,
// 덜 돌았거나 메아리가 적으면 안 받아들임, 지도에 없는 물체가 조금 섞여도 찾음
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "limo_fire_navigation/sonar_memory.hpp"
#include "limo_fire_navigation/spin_localize.hpp"

using namespace limo_fire_navigation;

namespace {
constexpr double kRes = 0.05;
constexpr double kFov = 15.0 * M_PI / 180.0;

Grid make(int w, int h) {
  Grid g;
  g.width = w;
  g.height = h;
  g.resolution = kRes;
  g.data.assign(static_cast<size_t>(w) * h, 0);
  return g;
}
void fill(Grid& g, double x0, double y0, double x1, double y1) {
  for (int y = 0; y < g.height; ++y)
    for (int x = 0; x < g.width; ++x) {
      const double cx = (x + 0.5) * kRes, cy = (y + 0.5) * kRes;
      if (cx > x0 && cx < x1 && cy > y0 && cy < y1) g.data[static_cast<size_t>(y) * g.width + x] = 100;
    }
}

// 6 m × 4 m 방 + 귀퉁이 기둥 + 한쪽 벽 턱 — 대칭이 아니게
Grid room() {
  Grid g = make(120, 80);
  fill(g, 0, 0, 0.2, 4);
  fill(g, 5.8, 0, 6, 4);
  fill(g, 0, 0, 6, 0.2);
  fill(g, 0, 3.8, 6, 4);
  fill(g, 4.5, 2.6, 5.0, 3.1);
  fill(g, 0.2, 1.0, 0.6, 1.6);
  return g;
}

// 2 m 폭 · 20 m 긴 복도 — 가운데에선 끝 벽이 초음파 거리(3.8 m) 밖이라 앞뒤 자리를 못 가림
Grid corridor() {
  Grid g = make(400, 40);
  fill(g, 0, 0, 20, 0.2);
  fill(g, 0, 1.8, 20, 2.0);
  fill(g, 0, 0, 0.2, 2);
  fill(g, 19.8, 0, 20, 2);
  return g;
}

struct Truth {
  double x, y, yaw;
};
// 참 자세에서 제자리로 turn 만큼 돌며 step 마다 좌우 초음파(앞 0.167 m, 옆 ±0.025 m, ±10°)가 잰 메아리를,
// 사전(참을 (ex, ey, eyaw) 만큼 틀린 추정)으로 지도에 놓는다 — 노드가 지금 map → odom 으로 놓는 것과 같다.
// 사전 = 참 자세를 로봇 자리 둘레로 eyaw 돌리고 (ex, ey) 옮긴 것. (cx, cy) 는 사전으로 본 로봇 자리
std::vector<SonarHit> spin_hits(const Grid& g, const Truth& t, double turn, double ex, double ey, double eyaw,
                                double& cx, double& cy, double step = 3.0 * M_PI / 180.0) {
  std::vector<SonarHit> out;
  cx = t.x + ex;
  cy = t.y + ey;
  for (double a = 0.0; a <= turn; a += step)
    for (int side : {1, -1}) {
      const double ryaw = t.yaw + a;
      const double mx = 0.167, my = 0.025 * side, myaw = 10.0 * M_PI / 180.0 * side;
      const double sx = t.x + std::cos(ryaw) * mx - std::sin(ryaw) * my, sy = t.y + std::sin(ryaw) * mx + std::cos(ryaw) * my;
      const double syaw = ryaw + myaw;
      const double r = expected_range(g, sx, sy, syaw, kFov, 7, 3.8);
      if (!std::isfinite(r) || r >= 3.8) continue;
      // 참 좌표 → 사전 좌표: 참 로봇 자리 둘레로 eyaw 돌리고 (ex, ey) 옮김
      const double c = std::cos(eyaw), s = std::sin(eyaw), rx = sx - t.x, ry = sy - t.y;
      out.push_back({t.x + ex + c * rx - s * ry, t.y + ey + s * rx + c * ry, syaw + eyaw, r, kFov});
    }
  return out;
}

// 찾은 고침을 사전 로봇 자리에 적용한 자리·방향이 참과 얼마나 다른가
void check_near(const SpinResult& r, const Truth& t, double cx, double cy, double eyaw, double tol_xy, double tol_yaw) {
  const double x = cx + r.dx, y = cy + r.dy, yaw = t.yaw + eyaw + r.dyaw;
  EXPECT_LT(std::hypot(x - t.x, y - t.y), tol_xy);
  EXPECT_LT(std::fabs(std::remainder(yaw - t.yaw, 2 * M_PI)), tol_yaw);
}
}  // namespace

TEST(SpinLocalize, RecoversLargeError) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.3, 1.7, 0.4};
  double cx, cy;
  const double eyaw = 25.0 * M_PI / 180.0;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 0.8, -0.6, eyaw, cx, cy);
  const SpinResult r = spin_localize(f, g, hits, cx, cy, 2 * M_PI + 0.3, SpinParams{});
  EXPECT_TRUE(r.accepted) << r.why;
  EXPECT_GT(r.inlier, 0.8);
  EXPECT_GE(r.ratio, 1.3);
  check_near(r, t, cx, cy, eyaw, 0.05, 1.5 * M_PI / 180.0);
}

TEST(SpinLocalize, AlreadyRightStays) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{3.5, 2.0, -1.2};
  double cx, cy;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 0.0, 0.0, 0.0, cx, cy);
  const SpinResult r = spin_localize(f, g, hits, cx, cy, 2 * M_PI + 0.3, SpinParams{});
  EXPECT_TRUE(r.accepted) << r.why;
  EXPECT_LT(std::hypot(r.dx, r.dy), 0.05);
  EXPECT_LT(std::fabs(r.dyaw), 1.5 * M_PI / 180.0);
}

TEST(SpinLocalize, ToleratesClutter) {
  // 지도에 없는 물체: 메아리 다섯에 하나를 0.5 ~ 1 m 짧게
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.0, 2.4, 2.5};
  double cx, cy;
  const double eyaw = -15.0 * M_PI / 180.0;
  auto hits = spin_hits(g, t, 2 * M_PI + 0.3, -0.5, 0.4, eyaw, cx, cy);
  for (size_t i = 0; i < hits.size(); i += 5) hits[i].r = std::max(0.2, hits[i].r - 0.5 - 0.1 * (i % 6));
  const SpinResult r = spin_localize(f, g, hits, cx, cy, 2 * M_PI + 0.3, SpinParams{});
  EXPECT_TRUE(r.accepted) << r.why;
  check_near(r, t, cx, cy, eyaw, 0.08, 2.0 * M_PI / 180.0);
}

// 자이로가 돈 양을 많이 세면(odom 방향 = 시작 + over × 참 돈 양) 메아리가 한 바퀴 동안 번진다 —
// spin_scaled_base 로 1 / over 배 하면 참 방향으로 돌아오고, 찾은 방향 오차가 그대로 둔 것보다 작다
TEST(SpinLocalize, ScaledTurnUndoesGyroOvercount) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.3, 1.7, 0.4};
  const double over = 1.02, turn = 2 * M_PI + 0.3;
  auto hits_for = [&](double scale) {
    std::vector<SonarHit> out;
    for (double a = 0.0; a <= turn; a += 3.0 * M_PI / 180.0)
      for (int side : {1, -1}) {
        const double ryaw = t.yaw + a;   // 참 몸 방향 — 메아리는 이 방향으로 잰다
        const Pose2 mount{0.167, 0.025 * side, 10.0 * M_PI / 180.0 * side};
        const Pose2 s_true = compose(Pose2{t.x, t.y, ryaw}, mount);
        const double r = expected_range(g, s_true.x, s_true.y, s_true.yaw, kFov, 7, 3.8);
        if (!std::isfinite(r) || r >= 3.8) continue;
        const Pose2 odom{t.x, t.y, t.yaw + over * a};   // odom 이 아는 몸 자세 (map = odom, 사전 = 참 시작 자세)
        const Pose2 s = compose(spin_scaled_base(odom, t.yaw, over * a, scale), mount);
        out.push_back({s.x, s.y, s.yaw, r, kFov});
      }
    return out;
  };
  const Pose2 b = spin_scaled_base(Pose2{1.0, 2.0, 0.4 + over * 3.0}, 0.4, over * 3.0, 1.0 / over);
  EXPECT_NEAR(b.yaw, 3.4, 1e-12);
  EXPECT_DOUBLE_EQ(b.x, 1.0);
  const SpinResult raw = spin_localize(f, g, hits_for(1.0), t.x, t.y, turn, SpinParams{});
  const SpinResult fixed = spin_localize(f, g, hits_for(1.0 / over), t.x, t.y, turn, SpinParams{});
  EXPECT_TRUE(fixed.accepted) << fixed.why;
  EXPECT_LT(std::hypot(fixed.dx, fixed.dy), 0.03);
  EXPECT_LT(std::fabs(fixed.dyaw), 0.6 * M_PI / 180.0);
  EXPECT_LT(std::fabs(fixed.dyaw), std::fabs(raw.dyaw));
}

TEST(SpinLocalize, RejectsAmbiguousCorridor) {
  const Grid g = corridor();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{10.0, 1.0, 0.1};
  double cx, cy;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 0.6, 0.0, 0.0, cx, cy);
  const SpinResult r = spin_localize(f, g, hits, cx, cy, 2 * M_PI + 0.3, SpinParams{});
  EXPECT_FALSE(r.accepted);
  EXPECT_LT(r.ratio, 1.3);
}

TEST(SpinLocalize, RejectsShortTurnAndFewEchoes) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.3, 1.7, 0.4};
  double cx, cy;
  const auto half = spin_hits(g, t, M_PI, 0.3, 0.0, 0.0, cx, cy);
  EXPECT_FALSE(spin_localize(f, g, half, cx, cy, M_PI, SpinParams{}).accepted);
  auto few = spin_hits(g, t, 2 * M_PI + 0.3, 0.3, 0.0, 0.0, cx, cy);
  few.resize(20);
  const SpinResult r = spin_localize(f, g, few, cx, cy, 2 * M_PI + 0.3, SpinParams{});
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.echoes, 20);
}

// ---- 지도 전체 찾기 (spin_localize_global): 사전이 방 반대편 · 뒤돌아 있어도 찾고, 대칭인 방은 안 받아들임 ----
namespace {
SpinParams global_params() {
  SpinParams p;
  p.free_margin = 0.15;
  return p;
}
// 귀퉁이 기둥 · 턱이 없는 6 × 4 m 빈 방 — 180° 돌린 자리가 똑같다
Grid bare_room() {
  Grid g = make(120, 80);
  fill(g, 0, 0, 0.2, 4);
  fill(g, 5.8, 0, 6, 4);
  fill(g, 0, 0, 6, 0.2);
  fill(g, 0, 3.8, 6, 4);
  return g;
}
}  // namespace

TEST(SpinLocalizeGlobal, FindsPoseWithoutPrior) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.3, 1.7, 0.4};
  for (const auto& e : std::vector<std::array<double, 3>>{{0.0, 0.0, 0.0}, {2.5, 1.0, 150.0}, {-1.5, 1.8, -100.0}}) {
    double cx, cy;
    const double eyaw = e[2] * M_PI / 180.0;
    const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, e[0], e[1], eyaw, cx, cy);
    const SpinResult r = spin_localize_global(f, g, hits, cx, cy, 2 * M_PI + 0.3, global_params());
    EXPECT_TRUE(r.accepted) << r.why;
    EXPECT_GE(r.ratio, 1.3);
    check_near(r, t, cx, cy, eyaw, 0.06, 2.0 * M_PI / 180.0);
  }
}

TEST(SpinLocalizeGlobal, ToleratesClutter) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.0, 2.4, 2.5};
  double cx, cy;
  const double eyaw = 120.0 * M_PI / 180.0;
  auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 1.5, -0.8, eyaw, cx, cy);
  for (size_t i = 0; i < hits.size(); i += 5) hits[i].r = std::max(0.2, hits[i].r - 0.5 - 0.1 * (i % 6));
  const SpinResult r = spin_localize_global(f, g, hits, cx, cy, 2 * M_PI + 0.3, global_params());
  EXPECT_TRUE(r.accepted) << r.why;
  check_near(r, t, cx, cy, eyaw, 0.08, 2.0 * M_PI / 180.0);
}

TEST(SpinLocalizeGlobal, RejectsSymmetricRoom) {
  const Grid g = bare_room();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{2.0, 1.5, 0.3};
  double cx, cy;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 0.0, 0.0, 0.0, cx, cy);
  const SpinResult r = spin_localize_global(f, g, hits, cx, cy, 2 * M_PI + 0.3, global_params());
  EXPECT_FALSE(r.accepted);
  EXPECT_LT(r.ratio, 1.3);
  EXPECT_GE(r.basins, 2);
}

TEST(SpinLocalizeGlobal, RejectsAmbiguousCorridor) {
  const Grid g = corridor();
  const DistField f = make_dist_field(g, 1.0);
  const Truth t{10.0, 1.0, 0.1};
  double cx, cy;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 0.0, 0.0, 0.0, cx, cy);
  EXPECT_FALSE(spin_localize_global(f, g, hits, cx, cy, 2 * M_PI + 0.3, global_params()).accepted);
}

// ---- 빔 다시 맞추기 (spin_beam_refine) ----
namespace {
// 메아리(1.8 m 넘으면 안 들림)를 빔으로
std::vector<SonarBeam> to_beams(const std::vector<SonarHit>& hits) {
  std::vector<SonarBeam> out;
  for (const auto& h : hits) out.push_back({h.x, h.y, h.yaw, h.r > 1.8 ? std::numeric_limits<double>::infinity() : h.r, h.fov});
  return out;
}
}  // namespace

TEST(SpinBeamRefine, FixesHeadingAndShift) {
  const Grid g = room();
  const Truth t{1.2, 1.0, 0.4};
  for (const double deg : {-13.0, 13.0}) {
    double cx, cy;
    const double eyaw = deg * M_PI / 180.0;
    auto beams = to_beams(spin_hits(g, t, 2 * M_PI + 0.3, 0.05, -0.05, eyaw, cx, cy));
    for (size_t i = 0; i < beams.size(); i += 7) beams[i].r = 0.3;   // 지도에 없는 물체
    const BeamRefineResult r = spin_beam_refine(g, beams, cx, cy, 0.0, 0.0, 0.0, BeamRefineParams{});
    ASSERT_TRUE(r.ok);
    EXPECT_LT(r.cost, r.cost0);
    EXPECT_LT(std::hypot(cx + r.dx - t.x, cy + r.dy - t.y), 0.05);
    EXPECT_LT(std::fabs(std::remainder(eyaw + r.dyaw, 2 * M_PI)), 2.0 * M_PI / 180.0);
  }
}

TEST(SpinBeamRefine, KeepsStartWithoutBeams) {
  const BeamRefineResult r = spin_beam_refine(room(), {}, 1.0, 1.0, 0.1, -0.2, 0.3, BeamRefineParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_DOUBLE_EQ(r.dx, 0.1);
  EXPECT_DOUBLE_EQ(r.dy, -0.2);
  EXPECT_DOUBLE_EQ(r.dyaw, 0.3);
}

// 사전 없이 (3 m · 170° 틀린 사전): 허프 후보를 모두 빔으로 맞춰 고름
TEST(SpinBeamLocate, FindsWithoutPrior) {
  const Grid g = room();
  const Truth t{1.2, 1.0, 0.4};
  double cx, cy;
  const double eyaw = 170.0 * M_PI / 180.0;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 2.0, -2.2, eyaw, cx, cy);
  const SpinParams p = global_params();
  const SpinResult r = spin_localize_global(make_dist_field(g, 1.0), g, hits, cx, cy, 2 * M_PI + 0.3, p);
  ASSERT_FALSE(r.cands.empty());
  const BeamLocateResult l = spin_beam_locate(g, to_beams(hits), cx, cy, r.cands, BeamRefineParams{}, p.alt_xy, p.alt_yaw);
  ASSERT_TRUE(l.best.ok);
  EXPECT_GT(l.ratio, 1.3);
  EXPECT_LT(std::hypot(cx + l.best.dx - t.x, cy + l.best.dy - t.y), 0.05);
  EXPECT_LT(std::fabs(std::remainder(eyaw + l.best.dyaw, 2 * M_PI)), 2.0 * M_PI / 180.0);
}

// 똑같이 생긴 자리가 둘인 방이면 빔으로도 못 가림 — 2 등 / 1 등이 1 에 가까워 노드가 출발하지 않는다
TEST(SpinBeamLocate, SymmetricRoomIsAmbiguous) {
  const Grid g = bare_room();
  const Truth t{2.0, 1.5, 0.3};
  double cx, cy;
  const auto hits = spin_hits(g, t, 2 * M_PI + 0.3, 0.0, 0.0, 0.0, cx, cy);
  const SpinParams p = global_params();
  const SpinResult r = spin_localize_global(make_dist_field(g, 1.0), g, hits, cx, cy, 2 * M_PI + 0.3, p);
  const BeamLocateResult l = spin_beam_locate(g, to_beams(hits), cx, cy, r.cands, BeamRefineParams{}, p.alt_xy, p.alt_yaw);
  ASSERT_TRUE(l.best.ok);
  EXPECT_LT(l.ratio, 1.3);
}
