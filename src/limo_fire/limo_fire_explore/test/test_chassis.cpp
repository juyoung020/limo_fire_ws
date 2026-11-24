// 섀시 "돌 때" 모형 (train/explore/sim/include/drive.h — 바퀴 한도 wheel_limit · 곡률마다 낼 수 있는 속도 wheel_vmax · 돌 때 미끄러짐 turn_slip) 시험.
// 물리(drive_step)와 지역 계획기(local_planner.h lp_wheel_kappa · lp_body)가 같은 함수를 쓴다 — 값은 env.yaml drive.wheel_limit · turn_slip (실물 1124 녹화 맞춤)
#include <gtest/gtest.h>

#include <cmath>

#include "drive.h"

namespace {

// env.yaml drive.wheel_limit · turn_slip 과 같은 값
sim::WheelLimit limit() { return sim::WheelLimit{0.2f, 1.11f, 0.92f, 0.3f}; }
sim::DriveModel slip_model() {
  sim::DriveModel m{};
  m.n_ts = 2;
  m.ts_v[0] = 0.f; m.ts_v[1] = 0.05f;
  m.ts_g[0] = 1.f; m.ts_g[1] = 0.88f;
  return m;
}

TEST(Chassis, StraightAndInPlaceAreNotCut) {
  const sim::WheelLimit l = limit();
  float v = 1.0f, w = 0.f;
  sim::wheel_limit(l, &v, &w);
  EXPECT_FLOAT_EQ(v, 1.0f);   // 곧게 1 m/s — 실물 1124 바퀴 1.00
  EXPECT_FLOAT_EQ(w, 0.f);
  v = 0.f; w = 3.1f;          // 제자리 회전 3.1 rad/s — 바퀴 0.62 m/s
  sim::wheel_limit(l, &v, &w);
  EXPECT_NEAR(v, 0.f, 1e-6f);
  EXPECT_NEAR(w, 3.1f, 1e-5f);
}

TEST(Chassis, FastTurnCutsOuterWheel) {
  // 실물 1124: 명령 (0.85 m/s, 2.74 rad/s) → 바퀴 오도메트리 (0.61, 1.54) — 바깥 바퀴만 0.92 에서 잘리고 안쪽은 명령대로
  const sim::WheelLimit l = limit();
  float v = 0.85f, w = 2.74f;
  sim::wheel_limit(l, &v, &w);
  EXPECT_NEAR(v, 0.61f, 0.02f);
  EXPECT_NEAR(w, 1.54f, 0.05f);
  EXPECT_NEAR(v - l.k * w, 0.85f - l.k * 2.74f, 1e-5f);   // 안쪽 바퀴 그대로
  float v2 = 0.85f, w2 = -2.74f;                          // 반대쪽도 같은 크기
  sim::wheel_limit(l, &v2, &w2);
  EXPECT_NEAR(v2, v, 1e-6f);
  EXPECT_NEAR(w2, -w, 1e-6f);
}

TEST(Chassis, SpeedForCurvatureIsExactlyUncut) {
  const sim::WheelLimit l = limit();
  float prev = 1e9f;
  for (float kap = 0.f; kap <= 5.0f; kap += 0.25f) {
    const float vm = sim::wheel_vmax(l, kap);
    EXPECT_LE(vm, prev + 1e-6f) << "굽을수록 느려야 함, 곡률 " << kap;   // 곧게 가는 것이 가장 빠름
    prev = vm;
    float v = vm, w = vm * kap;   // 그 속도에서는 안 잘림
    sim::wheel_limit(l, &v, &w);
    EXPECT_NEAR(v, vm, 1e-4f) << "곡률 " << kap;
    EXPECT_NEAR(w, vm * kap, 1e-3f) << "곡률 " << kap;
    if (kap > 0.f) {              // 5 % 빠르면 바깥 바퀴가 잘려 v 도 ω 도 명령보다 작음
      float v5 = 1.05f * vm, w5 = 1.05f * vm * kap;
      sim::wheel_limit(l, &v5, &w5);
      EXPECT_LT(v5, 1.05f * vm - 1e-4f) << "곡률 " << kap;
      EXPECT_LT(w5, 1.05f * vm * kap - 1e-4f) << "곡률 " << kap;
    }
  }
  EXPECT_NEAR(sim::wheel_vmax(l, 0.f), 1.11f, 1e-6f);
  EXPECT_NEAR(sim::wheel_vmax(l, 2.f), 0.92f / 1.4f, 1e-4f);   // 한도 / (1 + k κ)
}

TEST(Chassis, OffWhenNotConfigured) {
  const sim::WheelLimit off{};   // k 0 = 끔 (녹화 판 11 이하)
  float v = 1.0f, w = 3.0f;
  sim::wheel_limit(off, &v, &w);
  EXPECT_FLOAT_EQ(v, 1.0f);
  EXPECT_FLOAT_EQ(w, 3.0f);
  EXPECT_GT(sim::wheel_vmax(off, 4.f), 100.f);
  const sim::DriveModel none{};
  EXPECT_FLOAT_EQ(sim::turn_slip(none, 0.5f), 1.f);
}

TEST(Chassis, TurnSlipOnlyWhileDriving) {
  const sim::DriveModel m = slip_model();
  EXPECT_FLOAT_EQ(sim::turn_slip(m, 0.f), 1.f);         // 제자리 회전: 자이로 = 바퀴 ω
  EXPECT_NEAR(sim::turn_slip(m, 0.025f), 0.94f, 1e-5f);
  EXPECT_FLOAT_EQ(sim::turn_slip(m, 0.5f), 0.88f);      // 달리며: 몸통이 바퀴보다 덜 돎
  EXPECT_FLOAT_EQ(sim::turn_slip(m, -0.5f), 0.88f);
}

TEST(Chassis, DriveStepBodyTurnsLessThanWheels) {
  // 물리 한 걸음: 일정한 (0.5 m/s, 1.0 rad/s) — 바퀴 오도메트리 ω 는 명령대로, 몸통 ω 는 0.88 배
  sim::DriveModel m = slip_model();
  m.delay_v = 4; m.delay_w = 3;
  m.tau_v = 0.04f; m.tau_w = 0.02f;
  m.acc_v = 5.f; m.acc_w = 80.f;
  m.slow_v = 0.3f; m.slow_w = 0.2f;
  m.tau_slow_v = m.tau_slow_w = 0.2f;
  m.tau_slow_down_v = 0.12f; m.tau_slow_down_w = 0.06f;
  m.v_max = 1.11f; m.w_max = 3.14f;
  const sim::Floor f{1.f, 1.f, 4.5f, 50.f, 0.f, 0.f};
  sim::DriveState s;
  sim::drive_reset(s);
  float bv = 0.f, bw = 0.f;
  for (int i = 0; i < 200; ++i) sim::drive_step(m, limit(), s, 0.5f, 1.0f, 0.02f, f, &bv, &bw);
  EXPECT_NEAR(s.wv, 0.5f, 1e-3f);
  EXPECT_NEAR(s.ww, 1.0f, 1e-3f);
  EXPECT_NEAR(bv, 0.5f, 1e-3f);
  EXPECT_NEAR(bw, 0.88f, 1e-3f);
}

}  // namespace
