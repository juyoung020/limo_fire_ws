// 진입 전 자세 검사: 참 자세 스캔은 통과, 틀린 자세·점 부족·AMCL σ 큼은 떨어짐, 지도에 없는 물체가 조금 섞여도 통과
#include <gtest/gtest.h>

#include <cmath>
#include <utility>
#include <vector>

#include "limo_fire_navigation/entry_check.hpp"

using namespace limo_fire_navigation;

namespace {
constexpr double kRes = 0.05;

// 6 m × 4 m 방 (0.05 m/칸, 벽 두께 0.2 m) + 한쪽 귀퉁이 기둥 — 대칭이 아니라 방향이 틀리면 안 맞게
Grid room() {
  Grid g;
  g.width = 120;
  g.height = 80;
  g.resolution = kRes;
  g.data.assign(static_cast<size_t>(g.width) * g.height, 0);
  for (int y = 0; y < g.height; ++y)
    for (int x = 0; x < g.width; ++x) {
      const double cx = (x + 0.5) * kRes, cy = (y + 0.5) * kRes;
      const bool wall = cx < 0.2 || cx > 5.8 || cy < 0.2 || cy > 3.8;
      const bool pillar = cx > 4.5 && cx < 5.0 && cy > 2.6 && cy < 3.1;
      if (wall || pillar) g.data[static_cast<size_t>(y) * g.width + x] = 100;
    }
  return g;
}

// 참 자세 (x, y, yaw) 에서 360 빔 라이다로 잰 끝점을 추정 자세(참 + 오차)로 지도에 놓는다
std::vector<std::pair<double, double>> scan_points(const Grid& g, double x, double y, double yaw, double ex, double ey,
                                                   double eyaw, int beams = 360) {
  std::vector<std::pair<double, double>> out;
  for (int i = 0; i < beams; ++i) {
    const double a = -M_PI + 2.0 * M_PI * i / beams;
    const double r = cast(g, x, y, yaw + a, 0.05, 8.0, 1e9);
    if (r > 8.0) continue;
    const double bx = x + ex, by = y + ey, byaw = yaw + eyaw;
    out.emplace_back(bx + r * std::cos(byaw + a), by + r * std::sin(byaw + a));
  }
  return out;
}
}  // namespace

TEST(EntryCheck, TruePosePasses) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  const ScanFit fit = scan_fit(f, scan_points(g, 2.0, 1.5, 0.3, 0, 0, 0), p.inlier_dist);
  EXPECT_GT(fit.points, 300);
  EXPECT_GT(fit.ratio, 0.95);
  EXPECT_LT(fit.rms, 0.03);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.02, p), EntryReason::kOk);
}

TEST(EntryCheck, WrongPositionFails) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  const ScanFit fit = scan_fit(f, scan_points(g, 2.0, 1.5, 0.3, 0.3, -0.2, 0), p.inlier_dist);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.02, p), EntryReason::kMismatch);
}

TEST(EntryCheck, WrongHeadingFails) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  const ScanFit fit = scan_fit(f, scan_points(g, 2.0, 1.5, 0.3, 0, 0, 10.0 * M_PI / 180.0), p.inlier_dist);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.02, p), EntryReason::kMismatch);
}

TEST(EntryCheck, SmallErrorStillPasses) {   // 3 cm · 0.5° 는 지도 칸 크기 안 — 통과해야 한다
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  const ScanFit fit = scan_fit(f, scan_points(g, 2.0, 1.5, 0.3, 0.03, 0.0, 0.5 * M_PI / 180.0), p.inlier_dist);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.02, p), EntryReason::kOk);
}

TEST(EntryCheck, UnmappedObjectsTolerated) {   // 빔의 20 % 가 지도에 없는 물체(사람·의자)에 막힘
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  auto pts = scan_points(g, 2.0, 1.5, 0.3, 0, 0, 0);
  for (size_t i = 0; i < pts.size(); i += 5) {   // 로봇 쪽으로 끌어당겨 빈 곳 한가운데로
    pts[i].first = 0.5 * (pts[i].first + 2.0);
    pts[i].second = 0.5 * (pts[i].second + 1.5);
  }
  const ScanFit fit = scan_fit(f, pts, p.inlier_dist);
  EXPECT_NEAR(fit.ratio, 0.8, 0.05);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.02, p), EntryReason::kOk);
}

TEST(EntryCheck, OutsideMapPointsIgnored) {   // 지도 밖 끝점은 셈에서 뺀다
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const ScanFit fit = scan_fit(f, {{-3.0, -3.0}, {20.0, 1.0}, {0.2, 1.0}}, 0.1);
  EXPECT_EQ(fit.points, 1);
  EXPECT_EQ(fit.inliers, 1);
}

TEST(EntryCheck, FewPointsAndNoScan) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  const ScanFit fit = scan_fit(f, scan_points(g, 2.0, 1.5, 0.3, 0, 0, 0, 30), p.inlier_dist);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.02, p), EntryReason::kFewPoints);
  EXPECT_EQ(judge_entry(false, ScanFit{}, 0.05, 0.02, p), EntryReason::kNoScan);
}

TEST(EntryCheck, LargeAmclSigmaFails) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const EntryCheckParams p;
  const ScanFit fit = scan_fit(f, scan_points(g, 2.0, 1.5, 0.3, 0, 0, 0), p.inlier_dist);
  EXPECT_EQ(judge_entry(true, fit, 0.30, 0.02, p), EntryReason::kUncertain);
  EXPECT_EQ(judge_entry(true, fit, 0.05, 0.20, p), EntryReason::kUncertain);
  EXPECT_EQ(judge_entry(true, fit, 0.0, 0.0, p), EntryReason::kOk);   // Cartographer 자세 (σ 0)
}

// 지도 채움 비율: 다 아는 방 안은 1, 모름(-1)만 있으면 0, 지도 가장자리는 지도 밖을 모름으로 세서 줄어든다
TEST(EntryCheck, KnownFraction) {
  const Grid g = room();
  EXPECT_DOUBLE_EQ(known_fraction(g, 3.0, 2.0, 1.5), 1.0);
  Grid empty = g;
  empty.data.assign(empty.data.size(), -1);
  EXPECT_DOUBLE_EQ(known_fraction(empty, 3.0, 2.0, 1.5), 0.0);
  const double edge = known_fraction(g, 0.1, 0.1, 1.0);
  EXPECT_GT(edge, 0.15);
  EXPECT_LT(edge, 0.4);
}

// 진입 자세 고치기: 참 자세 스캔을 0.3 m · 20° 틀린 자세로 놓으면 맞추기가 되돌려 비율이 올라간다
TEST(EntryCheck, AlignRecoversWrongPose) {
  const Grid g = room();
  const DistField f = make_dist_field(g, 1.0);
  const double tx = 2.0, ty = 1.5, tyaw = 0.3;          // 참 자세
  const double ex = tx + 0.25, ey = ty - 0.15, eyaw = tyaw + 0.35;   // 틀린 자세 (0.29 m · 20°)
  const auto pts = scan_points(g, tx, ty, tyaw, ex - tx, ey - ty, eyaw - tyaw);
  const ScanFit before = scan_fit(f, pts, 0.10);
  const Align a = align_scan(f, pts, ex, ey, 0.5, 0.52, 0.05, 0.035, 0.10);
  EXPECT_LT(before.ratio, 0.5);
  EXPECT_GT(a.fit.ratio, 0.9);
  EXPECT_NEAR(ex + a.dx, tx, 0.05);
  EXPECT_NEAR(ey + a.dy, ty, 0.05);
  EXPECT_NEAR(eyaw + a.dyaw, tyaw, 0.03);
}
