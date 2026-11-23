#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "limo_fire_rviz/sonar_text.hpp"

using limo_fire_rviz::classify;
using limo_fire_rviz::SonarReading;
using limo_fire_rviz::SonarState;
using limo_fire_rviz::SonarStyle;
using limo_fire_rviz::sonar_html;

namespace
{
const double kInf = std::numeric_limits<double>::infinity();
bool has(const std::string & h, const std::string & s) {return h.find(s) != std::string::npos;}
}  // namespace

TEST(SonarText, Classify)
{
  EXPECT_EQ(classify(false, 0.0, 0.4, 1.0), SonarState::kNever);
  EXPECT_EQ(classify(true, 1.5, 0.4, 1.0), SonarState::kStale);
  EXPECT_EQ(classify(true, 0.1, kInf, 1.0), SonarState::kNoEcho);    // REP-117 +inf = 감지 없음
  EXPECT_EQ(classify(true, 0.1, 0.4, 1.0), SonarState::kRange);
  EXPECT_EQ(classify(true, 1.5, kInf, 1.0), SonarState::kStale);     // 끊김이 메아리 없음보다 먼저
}

TEST(SonarText, RangeTwoDecimals)
{
  SonarStyle st;
  const auto h = sonar_html({{"좌", "#ff7800", SonarState::kRange, 0.3832}, {"우", "#aa50ff", SonarState::kRange, 0.413}}, st);
  EXPECT_TRUE(has(h, "0.38 m"));
  EXPECT_TRUE(has(h, "0.41 m"));
  EXPECT_TRUE(has(h, "좌"));
  EXPECT_TRUE(has(h, "#aa50ff"));
}

TEST(SonarText, NearUsesWarningColor)
{
  SonarStyle st;
  st.near_m = 0.6;
  const auto near = sonar_html({{"좌", "#fff", SonarState::kRange, 0.30}}, st);
  const auto far = sonar_html({{"좌", "#fff", SonarState::kRange, 1.20}}, st);
  EXPECT_TRUE(has(near, st.near_color + ";'><b>0.30 m"));
  EXPECT_TRUE(has(far, st.value_color + ";'><b>1.20 m"));
}

TEST(SonarText, NoEchoStaleNever)
{
  SonarStyle st;
  const auto h = sonar_html(
    {{"좌", "#fff", SonarState::kNoEcho, kInf}, {"우", "#fff", SonarState::kStale, 0.4}, {"뒤", "#fff", SonarState::kNever, 0}},
    st);
  EXPECT_TRUE(has(h, "메아리 없음"));
  EXPECT_TRUE(has(h, "끊김"));
  EXPECT_TRUE(has(h, "—"));
  EXPECT_FALSE(has(h, "inf"));
  EXPECT_FALSE(has(h, "0.40 m"));   // 끊긴 센서의 옛 값은 안 보인다
}
