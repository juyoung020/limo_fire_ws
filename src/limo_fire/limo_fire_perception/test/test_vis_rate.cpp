// 결과 영상 주기 제한 (vis_rate.hpp): 30 장/초 카메라에서 image_max_hz 10 이면 셋 중 하나만 만든다
#include <chrono>

#include <gtest/gtest.h>

#include "limo_fire_perception/vis_rate.hpp"

using limo_fire_perception::vis_due;
using Sec = std::chrono::duration<double>;

// 장 간격 dt 로 n 장을 넣었을 때 결과 영상을 만든 장 수
static int made(double period, double dt, int n)
{
  int count = 0;
  bool have = false;
  double last = 0;
  for (int k = 0; k < n; ++k) {
    const double t = k * dt;
    if (vis_due(Sec(period), Sec(t - last), have)) {
      ++count;
      have = true;
      last = t;
    }
  }
  return count;
}

TEST(VisRate, FirstFrameAlways)
{
  EXPECT_TRUE(vis_due(Sec(0.1), Sec(0.0), false));
}

TEST(VisRate, ThirtyHzCameraGivesTen)
{
  EXPECT_EQ(made(0.1, 1.0 / 30.0, 300), 100);     // 10 s 에 100 장
  EXPECT_EQ(made(0.1, 0.0331, 300), 100);          // 장 간격이 조금 흔들려도 셋 중 하나 (넷 중 하나로 떨어지지 않음)
  EXPECT_EQ(made(0.1, 0.0335, 300), 100);
}

TEST(VisRate, SlowCameraEveryFrame)
{
  EXPECT_EQ(made(0.1, 0.2, 50), 50);               // 카메라가 한도보다 느리면 장마다
}

TEST(VisRate, ZeroMeansEveryFrame)
{
  EXPECT_EQ(made(0.0, 1.0 / 30.0, 90), 90);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
