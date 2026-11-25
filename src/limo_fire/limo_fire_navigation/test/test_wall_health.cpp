// wall 건강 검사: 끊김은 바로 물러남, 나쁜 틱이 이어져야 물러남, 벽 없음은 중립, 좋은 틱이 이어지면 돌아옴, 큰 고침은 적용 전에 막음
#include <gtest/gtest.h>

#include "limo_fire_navigation/wall_health.hpp"

using limo_fire_navigation::HealthParams;
using limo_fire_navigation::HealthReason;
using limo_fire_navigation::HealthTick;
using limo_fire_navigation::WallHealth;

namespace {

// 좋은 틱: 메아리 20 개 중 18 개 씀, 잔차 작고 줄었음, 고침 1 cm
HealthTick good(double t) {
  HealthTick k;
  k.t = t;
  k.collected = 20;
  k.used = 18;
  k.rms0 = 0.04;
  k.rms = 0.02;
  k.dx = 0.01;
  return k;
}

HealthTick bad(double t) {   // 쓴 메아리가 20 개 중 3 개 (비율 0.15)
  HealthTick k = good(t);
  k.used = 3;
  return k;
}

}  // namespace

TEST(WallHealth, GoodTicksApply) {
  WallHealth h;
  for (int i = 0; i < 10; ++i) EXPECT_TRUE(h.update(good(0.5 * i)).apply);
  EXPECT_FALSE(h.fallback());
}

TEST(WallHealth, StaleFallsBackImmediately) {
  WallHealth h;
  HealthTick k = good(0.0);
  k.sonar_fresh = false;
  const auto v = h.update(k);
  EXPECT_FALSE(v.apply);
  EXPECT_TRUE(v.changed);
  EXPECT_TRUE(h.fallback());
  EXPECT_EQ(h.reason(), HealthReason::kNoSonar);
}

TEST(WallHealth, MismatchNeedsBadTicksInARow) {
  HealthParams p;
  p.bad_ticks = 4;
  WallHealth h(p);
  for (int i = 0; i < 3; ++i) EXPECT_FALSE(h.update(bad(0.5 * i)).apply);
  EXPECT_FALSE(h.fallback());
  EXPECT_TRUE(h.update(good(1.5)).apply);     // 이어지지 않으면 다시 0 부터
  for (int i = 0; i < 3; ++i) h.update(bad(2.0 + 0.5 * i));
  EXPECT_FALSE(h.fallback());
  EXPECT_TRUE(h.update(bad(3.5)).changed);
  EXPECT_TRUE(h.fallback());
  EXPECT_EQ(h.reason(), HealthReason::kMismatch);
}

TEST(WallHealth, ResidualAndRejectAreBad) {
  HealthParams p;
  p.bad_ticks = 1;
  {
    WallHealth h(p);
    HealthTick k = good(0.0);
    k.rms0 = 0.20;   // 고치기 전 잔차가 커도(위치가 틀어짐) 고친 뒤 맞으면 적용
    k.rms = 0.05;
    EXPECT_TRUE(h.update(k).apply);
    k.rms = 0.15;    // 고친 뒤에도 안 맞음
    k.rms0 = 0.20;
    k.t = 0.5;
    EXPECT_FALSE(h.update(k).apply);
    EXPECT_TRUE(h.fallback());
  }
}

// 정보가 모자란 틱(고친 뒤 잔차가 더 큼 · 쓴 메아리 < min_hits 인데 비율은 넘음)은 적용 안 하지만 물러나지도 않는다 (2026-11-25 실물 재생)
TEST(WallHealth, RejectWithoutMismatchIsNeutral) {
  HealthParams p;
  p.bad_ticks = 1;
  WallHealth h(p);
  HealthTick k = good(0.0);
  k.rms = 0.05;   // 고친 뒤 잔차가 더 큼
  k.rms0 = 0.03;
  EXPECT_FALSE(h.update(k).apply);
  EXPECT_FALSE(h.fallback());
  HealthTick f = good(0.5);
  f.collected = 10;   // 쓴 6 < min_hits 8, 비율 0.6
  f.used = 6;
  EXPECT_FALSE(h.update(f).apply);
  EXPECT_FALSE(h.fallback());
  EXPECT_TRUE(h.update(good(1.0)).apply);
}

// 물러난 동안 중립 틱은 돌아오기 셈을 끊지 않는다
TEST(WallHealth, NeutralDoesNotResetRecovery) {
  HealthParams p;
  p.bad_ticks = 1;
  p.good_ticks = 3;
  WallHealth h(p);
  h.update(bad(0.0));
  ASSERT_TRUE(h.fallback());
  h.update(good(0.5));
  h.update(good(1.0));
  HealthTick n = good(1.5);
  n.rms = 0.05;
  n.rms0 = 0.03;
  h.update(n);
  EXPECT_TRUE(h.fallback());
  EXPECT_TRUE(h.update(good(2.0)).changed);
  EXPECT_FALSE(h.fallback());
}

TEST(WallHealth, FewEchoesAreNeutral) {
  HealthParams p;
  p.bad_ticks = 2;
  WallHealth h(p);
  h.update(bad(0.0));
  HealthTick none = good(0.5);
  none.collected = 3;   // min_hits 8 보다 적음: 벽이 가까이 없음
  none.used = 0;
  for (int i = 0; i < 10; ++i) {
    none.t = 0.5 + 0.5 * i;
    EXPECT_FALSE(h.update(none).apply);
  }
  EXPECT_FALSE(h.fallback());
  h.update(bad(6.0));   // 중립 틱은 연속 수를 지우지도 않는다
  EXPECT_TRUE(h.fallback());
}

TEST(WallHealth, RecoversAfterGoodTicks) {
  HealthParams p;
  p.good_ticks = 6;
  WallHealth h(p);
  HealthTick k = good(0.0);
  k.sonar_fresh = false;
  h.update(k);
  ASSERT_TRUE(h.fallback());
  for (int i = 1; i < 6; ++i) EXPECT_FALSE(h.update(good(0.5 * i)).apply);   // 물러난 동안은 계산만
  EXPECT_TRUE(h.fallback());
  const auto v = h.update(good(3.0));
  EXPECT_TRUE(v.changed);
  EXPECT_FALSE(v.apply);                    // 돌아온 틱은 적용하지 않고
  EXPECT_FALSE(h.fallback());
  EXPECT_EQ(h.reason(), HealthReason::kNone);
  EXPECT_TRUE(h.update(good(3.5)).apply);   // 다음부터 적용
}

TEST(WallHealth, AlternatingDoesNotFlap) {
  HealthParams p;
  p.bad_ticks = 4;
  p.good_ticks = 6;
  WallHealth h(p);
  int changes = 0;
  for (int i = 0; i < 40; ++i) changes += h.update(i % 2 ? bad(0.5 * i) : good(0.5 * i)).changed;
  EXPECT_EQ(changes, 0);
  EXPECT_FALSE(h.fallback());
}

TEST(WallHealth, JumpBlockedBeforeApply) {
  HealthParams p;
  p.max_shift_xy = 0.20;
  p.jump_window = 5.0;
  WallHealth h(p);
  HealthTick k = good(0.0);
  k.dx = 0.03;
  for (int i = 0; i < 6; ++i) {   // 0.18 m 까지 적용
    k.t = 0.5 * i;
    EXPECT_TRUE(h.update(k).apply);
  }
  k.t = 3.0;                      // 0.21 m 가 될 고침은 막는다
  const auto v = h.update(k);
  EXPECT_FALSE(v.apply);
  EXPECT_TRUE(h.fallback());
  EXPECT_EQ(h.reason(), HealthReason::kJump);
}

TEST(WallHealth, JumpWindowForgetsOldSteps) {
  HealthParams p;
  p.max_shift_xy = 0.20;
  p.jump_window = 5.0;
  WallHealth h(p);
  HealthTick k = good(0.0);
  k.dx = 0.03;
  for (int i = 0; i < 40; ++i) {   // 1 s 마다 3 cm: 오래 쌓이면 1.2 m 지만 5 s 창 안에는 늘 0.18 m 이하
    k.t = 1.0 * i;
    EXPECT_TRUE(h.update(k).apply) << i;   // 5 s 창에 최대 6 번 = 0.18 m
  }
  EXPECT_FALSE(h.fallback());
}

TEST(WallHealth, OppositeStepsCancel) {
  WallHealth h;
  HealthTick k = good(0.0);
  for (int i = 0; i < 20; ++i) {   // 오락가락 고침은 합이 작아 막지 않는다
    k.t = 0.5 * i;
    k.dx = i % 2 ? -0.05 : 0.05;
    EXPECT_TRUE(h.update(k).apply);
  }
}

TEST(WallHealth, YawJump) {
  HealthParams p;
  p.max_shift_yaw = 0.10;
  WallHealth h(p);
  HealthTick k = good(0.0);
  k.dx = 0.0;
  k.dyaw = 0.06;
  EXPECT_TRUE(h.update(k).apply);
  k.t = 0.5;
  EXPECT_FALSE(h.update(k).apply);
  EXPECT_EQ(h.reason(), HealthReason::kJump);
}

TEST(WallHealth, DisabledKeepsOldBehaviour) {
  HealthParams p;
  p.enabled = false;
  WallHealth h(p);
  HealthTick k = bad(0.0);
  k.used = 10;   // min_hits 이상·잔차 줄었음 = 예전 적용 조건
  k.sonar_fresh = false;
  k.dx = 1.0;
  EXPECT_TRUE(h.update(k).apply);
  k.rms = 0.05;
  k.rms0 = 0.03;
  EXPECT_FALSE(h.update(k).apply);
  EXPECT_FALSE(h.fallback());
}

TEST(WallHealth, ResetClears) {
  WallHealth h;
  HealthTick k = good(0.0);
  k.sonar_fresh = false;
  h.update(k);
  h.reset();
  EXPECT_FALSE(h.fallback());
  EXPECT_TRUE(h.update(good(0.5)).apply);
}
