// 정면 찾기(target_facing.hpp)와 진짜 불 거리(object_depth.hpp flame_depth) 합성 시험.
// 정면 찾기: 판 폭 W = 7 cm, 정면 yaw φ 를 정해 두고 여러 방향 ψ 에서 W·|cos(ψ−φ)| (+ 잡음) 을 넣어 φ 를 되찾는지 본다.
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "limo_fire_perception/object_depth.hpp"
#include "limo_fire_perception/target_facing.hpp"

using limo_fire_perception::FacingCfg;
using limo_fire_perception::FacingSamples;
using limo_fire_perception::flame_depth;
using limo_fire_perception::FlameSource;

namespace
{
double rad(double d) {return d * M_PI / 180.0;}
double ang_err_deg(double a, double b) {return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b))) * 180.0 / M_PI;}

// 결정적인 작은 잡음 (±amp)
double noise(int i, double amp) {return amp * std::sin(12.9898 * i + 78.233);}

FacingSamples sweep(double front_deg, const std::vector<double> & psi_deg, double W, double amp)
{
  FacingSamples s;
  int i = 0;
  for (double p : psi_deg) {
    for (int k = 0; k < 5; ++k, ++i) {
      s.add(rad(p), W * std::fabs(std::cos(rad(p - front_deg))) + noise(i, amp), 5.0);
    }
  }
  return s;
}
}  // namespace

TEST(TargetFacing, KnownWidthFindsFrontFromOneSide)
{
  // 정면 30°, 로봇이 50°~80° 쪽에서 다가옴 (정면에서 20~50° 비켜 봄)
  FacingCfg c;
  c.width_m = 0.07;
  const auto r = sweep(30.0, {50, 60, 70, 80}, 0.07, 0.001).estimate(c);
  ASSERT_TRUE(r.valid) << r.why;
  EXPECT_LT(ang_err_deg(r.front_yaw, rad(30.0)), 3.0);
}

TEST(TargetFacing, UnknownWidthNeedsThreeBinsAndFitsWidth)
{
  FacingCfg c;   // W 모름
  auto two = sweep(-40.0, {-10, 0}, 0.07, 0.0);
  EXPECT_FALSE(two.estimate(c).valid);
  const auto r = sweep(-40.0, {-20, -5, 10, 25}, 0.07, 0.0005).estimate(c);
  ASSERT_TRUE(r.valid) << r.why;
  EXPECT_LT(ang_err_deg(r.front_yaw, rad(-40.0)), 3.0);
  EXPECT_NEAR(r.width_m, 0.07, 0.004);
}

TEST(TargetFacing, PicksTheSideTheRobotSaw)
{
  // 판 법선 10°/190° — 로봇은 200°~230° 쪽에서 봄 → 정면 190°
  FacingCfg c;
  c.width_m = 0.07;
  const auto r = sweep(190.0, {200, 210, 220, 230}, 0.07, 0.0).estimate(c);
  ASSERT_TRUE(r.valid) << r.why;
  EXPECT_LT(ang_err_deg(r.front_yaw, rad(190.0)), 2.0);
}

TEST(TargetFacing, RefusesNarrowSpanAndSymmetricViews)
{
  FacingCfg c;
  c.width_m = 0.07;
  EXPECT_FALSE(sweep(0.0, {40, 45}, 0.07, 0.0).estimate(c).valid);   // 퍼짐 10° 안팎 < 20°
  // 정면을 가운데 두고 양쪽 대칭으로만 보면 답이 하나 (정면) — 맞아야 함
  const auto r = sweep(0.0, {-30, -15, 15, 30}, 0.07, 0.0).estimate(c);
  ASSERT_TRUE(r.valid) << r.why;
  EXPECT_LT(ang_err_deg(r.front_yaw, 0.0), 2.0);
}

TEST(TargetFacing, RefusesNonPlateObject)
{
  // 둥근 물체(어느 방향이든 폭 같음)는 판 꼴에 안 맞아야 — W 모름이면 정면 0° 에 가까운 넓은 답이 나오지 않게 잔차로 막힘은 못 하지만,
  // W 를 알면 폭이 W 와 같아 |cos| = 1 → 어느 방향이든 정면 → 퍼짐이 크면 잔차가 커서 거절
  FacingCfg c;
  c.width_m = 0.07;
  FacingSamples s;
  for (double p : {0.0, 30.0, 60.0, 90.0}) {s.add(rad(p), 0.07, 5.0);}
  EXPECT_FALSE(s.estimate(c).valid);
}

TEST(FlameDepth, MaskWhenEnoughValidPixels)
{
  std::vector<float> band(50, 1.0f);
  FlameSource src;
  EXPECT_DOUBLE_EQ(flame_depth(1.3, 0.8, 0.5, band, 10, true, 1.31, 0.3, 0.15, src), 1.3);
  EXPECT_EQ(src, FlameSource::kMask);
}

TEST(FlameDepth, BandWhenFlameIsHollowAndElevated)
{
  // 불꽃 깊이가 거의 없음(20 %), 띠(받침) 1.20 m, 바닥 광선 2.4 m (탁자 위 불 — 바닥 광선은 더 멀리 감)
  std::vector<float> band;
  for (int i = 0; i < 40; ++i) {band.push_back(1.20f + 0.01f * static_cast<float>(i % 3 - 1));}
  FlameSource src;
  const double z = flame_depth(2.9, 0.2, 0.5, band, 10, true, 2.4, 0.3, 0.15, src);
  EXPECT_EQ(src, FlameSource::kBaseBand);
  EXPECT_NEAR(z, 1.20, 0.011);
}

TEST(FlameDepth, FloorWhenFireOnFloorOrNoBand)
{
  std::vector<float> band(30, 1.15f);
  FlameSource src;
  EXPECT_DOUBLE_EQ(flame_depth(NAN, 0.0, 0.5, band, 10, true, 1.22, 0.3, 0.15, src), 1.22);   // 띠와 가까움 → 바닥 광선
  EXPECT_EQ(src, FlameSource::kFloor);
  std::vector<float> few(3, 1.0f);
  EXPECT_DOUBLE_EQ(flame_depth(NAN, 0.0, 0.5, few, 10, true, 1.5, 0.3, 0.15, src), 1.5);
  EXPECT_EQ(src, FlameSource::kFloor);
  EXPECT_TRUE(std::isnan(flame_depth(NAN, 0.0, 0.5, few, 10, false, NAN, 0.3, 0.15, src)));
  EXPECT_EQ(src, FlameSource::kNone);
}
