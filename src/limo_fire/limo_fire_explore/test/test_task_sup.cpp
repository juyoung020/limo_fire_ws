// 주행 목표 끝 판정 (train/explore/scripts/task_sup.h Goto) — 경로 없음 시계 (2026-11-26):
// 아래층이 포기한 뒤 다시 짜는 사이(목표 칸 없이 쉼 — hold)에 시계가 0 으로 돌아가 경로 없는 목표에서 서서 15 s(진척 없음)를 기다리던 것.
#include <gtest/gtest.h>

#include "task_sup.h"

namespace {
tsk::Params params() {
  tsk::Params p;
  p.nopath_s = 5.f;
  p.stall_s = 1e9f;
  return p;
}
}  // namespace

TEST(TaskSup, NoPathFailsAfterNopathS) {
  tsk::Goto g(params());
  g.start(5.f, 0.f, false, 6.f, 0.f, 0.0);
  tsk::Ev ev = tsk::kNone;
  double t = 0.0;
  for (; t < 10.0 && ev == tsk::kNone; t += 0.1) ev = g.step(t, 0.f, 0.f, 0.f, true);
  EXPECT_EQ(ev, tsk::kFailed);
  EXPECT_NEAR(t, 5.2, 0.15);
  EXPECT_STREQ(g.why(), "지도에서 목표까지 경로 없음");
}

TEST(TaskSup, HoldDoesNotResetNoPathClock) {
  // 경로 없음 1 s → 쉼(다시 짬) 0.5 s → 경로 없음 … : 쉬는 걸음은 세지도 되돌리지도 않아 경로 없음 몫이 5 s 쌓이면 못 감
  tsk::Goto g(params());
  g.start(5.f, 0.f, false, 6.f, 0.f, 0.0);
  tsk::Ev ev = tsk::kNone;
  double t = 0.0, nopath = 0.0;
  for (int k = 0; k < 400 && ev == tsk::kNone; ++k, t += 0.1) {
    const bool hold = (k % 15) >= 10;   // 1 s 경로 없음 · 0.5 s 쉼
    ev = g.step(t, 0.f, 0.f, 0.f, !hold, false, hold);
    if (!hold) nopath += 0.1;
  }
  EXPECT_EQ(ev, tsk::kFailed);
  EXPECT_LT(t, 10.0);          // 옛 판정은 쉴 때마다 0 으로 돌아가 못 감이 안 나왔음
  EXPECT_NEAR(nopath, 5.1, 0.25);
}

TEST(TaskSup, PathResetsNoPathClock) {
  tsk::Goto g(params());
  g.start(5.f, 0.f, false, 6.f, 0.f, 0.0);
  double t = 0.0;
  for (; t < 4.0; t += 0.1) EXPECT_EQ(g.step(t, 0.f, 0.f, 0.f, true), tsk::kNone);
  EXPECT_EQ(g.step(t, 0.f, 0.f, 0.f, false), tsk::kNone);   // 경로가 생김 → 시계 0
  t += 0.1;
  for (double t1 = t + 4.0; t < t1; t += 0.1) EXPECT_EQ(g.step(t, 0.f, 0.f, 0.f, true), tsk::kNone);
}
