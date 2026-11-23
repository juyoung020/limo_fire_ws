// 초음파 보정: 음속(기온)·직선 보정·가운데값·기온 고르기
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "limo_fire_esp32_bridge/sonar_calib.hpp"

using namespace limo_fire_esp32_bridge;

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
}

TEST(SonarCalib, SoundSpeedMatchesReference) {
  // sengpielaudio: 20 °C 343.21 m/s, 0 °C 331.3 m/s
  EXPECT_NEAR(sound_speed(20.0), 343.21, 0.01);
  EXPECT_NEAR(sound_speed(0.0), 331.3, 1e-9);
  EXPECT_NEAR(sound_speed(30.0) - sound_speed(20.0), 5.8, 0.1);   // 약 0.6 m/s/°C
}

TEST(SonarCalib, IdentityAtFirmwareTemperature) {
  const SonarCorrection id;
  // 펌웨어 음속을 그 기온의 음속으로 두면 그대로
  EXPECT_NEAR(correct_range(1.234, sound_speed(20.0), 20.0, id), 1.234, 1e-12);
  // 343 m/s 가정 vs 20 °C 실제 343.21 → 0.06 % 길어짐
  EXPECT_NEAR(correct_range(4.0, 343.0, 20.0, id), 4.0 * 343.21 / 343.0, 1e-4);
}

TEST(SonarCalib, ColdRoomShortensRange) {
  // 10 °C 방: 실제 음속이 느리니 같은 시간이면 실제 거리는 더 짧다 (4 m 에서 약 7 cm)
  const double r = correct_range(4.0, 343.0, 10.0, {});
  EXPECT_LT(r, 4.0);
  EXPECT_NEAR(4.0 - r, 0.066, 0.01);
}

TEST(SonarCalib, LinearCorrectionAfterTemperature) {
  const SonarCorrection c{1.02, -0.015};
  const double t = correct_range(1.0, sound_speed(20.0), 20.0, {});
  EXPECT_NEAR(correct_range(1.0, sound_speed(20.0), 20.0, c), 1.02 * t - 0.015, 1e-12);
}

TEST(SonarCalib, MedianOffPassesThrough) {
  MedianWindow w(1);
  EXPECT_EQ(w.push(1.0), 1.0);
  EXPECT_EQ(w.push(kInf), kInf);
  EXPECT_EQ(w.push(0.5), 0.5);
}

TEST(SonarCalib, MedianRemovesSingleSpike) {
  MedianWindow w(3);
  w.push(1.00);
  w.push(1.01);
  EXPECT_NEAR(w.push(2.50), 1.01, 1e-12);   // 한 번 튐
  EXPECT_NEAR(w.push(1.00), 1.01, 1e-12);   // [1.01, 2.50, 1.00]
  EXPECT_NEAR(w.push(1.02), 1.02, 1e-12);   // 튄 값이 창에 있어도 [2.50, 1.00, 1.02] → 1.02
}

TEST(SonarCalib, MedianSingleMiss) {
  MedianWindow w(3);
  w.push(1.00);
  w.push(1.02);
  EXPECT_NEAR(w.push(kInf), 1.02, 1e-12);   // [1.00, 1.02, inf] → 1.02
}

TEST(SonarCalib, MedianMostlyNoEchoIsNoEcho) {
  MedianWindow w(3);
  w.push(1.0);
  w.push(kInf);
  EXPECT_EQ(w.push(kInf), kInf);
}

TEST(SonarCalib, MedianWhileFillingLeansToEcho) {
  MedianWindow w(5);
  EXPECT_EQ(w.push(1.0), 1.0);
  EXPECT_EQ(w.push(kInf), 1.0);   // 둘 중 아래쪽 가운데
}

TEST(SonarCalib, ResizeClears) {
  MedianWindow w(3);
  w.push(9.0);
  w.push(9.0);
  w.resize(3);
  EXPECT_EQ(w.push(1.0), 1.0);
}

TEST(SonarCalib, TemperatureChoice) {
  // 고정
  auto t = choose_temperature(false, 18.0, 30.0, 0.1, -6.0, 5.0);
  EXPECT_FALSE(t.from_thermal);
  EXPECT_EQ(t.c, 18.0);
  // 모듈 + 오프셋
  t = choose_temperature(true, 18.0, 30.0, 0.1, -6.0, 5.0);
  EXPECT_TRUE(t.from_thermal);
  EXPECT_NEAR(t.c, 24.0, 1e-12);
  // 오래됨·아직 없음 → 고정으로 물러남
  EXPECT_FALSE(choose_temperature(true, 18.0, 30.0, 6.0, -6.0, 5.0).from_thermal);
  EXPECT_FALSE(choose_temperature(true, 18.0, std::nan(""), 0.1, -6.0, 5.0).from_thermal);
  EXPECT_FALSE(choose_temperature(true, 18.0, 30.0, -1.0, -6.0, 5.0).from_thermal);
}
