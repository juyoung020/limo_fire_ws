// 녹화 노드의 ROS 없는 판단 시험 (이름·폴더 크기·자동 멈춤·경고)
#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>

#include "limo_fire_recorder/recorder_logic.hpp"

using namespace limo_fire_recorder;

TEST(RecorderLogic, LabelKeepsSafeCharsOnly)
{
  EXPECT_EQ(sanitize_label("explore"), "explore");
  EXPECT_EQ(sanitize_label("../a b/c;rm"), "abcrm");
  EXPECT_EQ(sanitize_label("프론티어"), "rec");
  EXPECT_EQ(sanitize_label(""), "rec");
  EXPECT_EQ(sanitize_label(std::string(80, 'x')).size(), 32u);
}

TEST(RecorderLogic, NameIsMonthDayHourMinuteLabel)
{
  std::tm tm{};
  tm.tm_year = 126;
  tm.tm_mon = 10;
  tm.tm_mday = 24;
  tm.tm_hour = 9;
  tm.tm_min = 5;
  tm.tm_isdst = -1;
  const std::time_t t = std::mktime(&tm);
  EXPECT_EQ(bag_name(t, "patrol"), "1124_0905_patrol");
}

TEST(RecorderLogic, UniquePathAddsSuffix)
{
  std::set<std::string> have{"/b/1124_0905_x", "/b/1124_0905_x_2"};
  auto ex = [&](const std::string & p) {return have.count(p) > 0;};
  EXPECT_EQ(unique_path("/b", "1124_0905_y", ex), "/b/1124_0905_y");
  EXPECT_EQ(unique_path("/b", "1124_0905_x", ex), "/b/1124_0905_x_3");
}

TEST(RecorderLogic, DirSizeSumsFiles)
{
  namespace fs = std::filesystem;
  const auto d = fs::temp_directory_path() / ("rec_logic_" + std::to_string(::getpid()));
  fs::create_directories(d / "sub");
  std::ofstream(d / "a.db3") << std::string(1000, 'a');
  std::ofstream(d / "sub" / "b") << std::string(234, 'b');
  EXPECT_EQ(dir_size(d.string()), 1234u);
  EXPECT_EQ(dir_size((d / "none").string()), 0u);
  fs::remove_all(d);
  EXPECT_GT(free_bytes("/"), 0u);
}

TEST(RecorderLogic, AutoStopOnLowDiskAndMaxSize)
{
  Check c;
  c.elapsed_s = 1.0;
  c.min_free_bytes = 3000000000ULL;
  c.free_bytes = 2900000000ULL;
  auto v = judge(c);
  EXPECT_TRUE(v.stop);
  EXPECT_NE(v.warning.find("자동 멈춤"), std::string::npos);

  c.free_bytes = 50000000000ULL;
  c.max_size_bytes = 10000000000ULL;
  c.size_bytes = 10000000001ULL;
  v = judge(c);
  EXPECT_TRUE(v.stop);
  c.size_bytes = 1;
  EXPECT_FALSE(judge(c).stop);
}

TEST(RecorderLogic, WarnsZeroSubscriptionsAndStallOnlyAfterGrace)
{
  Check c;
  c.requested = 40;
  c.subscribed = 0;
  c.elapsed_s = 1.0;
  EXPECT_TRUE(judge(c).warning.empty());  // 찾는 중
  c.elapsed_s = 4.0;
  EXPECT_NE(judge(c).warning.find("구독 0"), std::string::npos);
  c.subscribed = 12;
  c.since_growth_s = 2.0;
  EXPECT_TRUE(judge(c).warning.empty());  // 일부만 구독은 경고 아님
  c.since_growth_s = 11.0;
  EXPECT_NE(judge(c).warning.find("그대로"), std::string::npos);
  EXPECT_FALSE(judge(c).stop);
}
