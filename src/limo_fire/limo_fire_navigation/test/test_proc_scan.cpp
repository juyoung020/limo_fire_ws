// map_reset 의 형제 프로세스 찾기 (proc_scan.hpp): 부모 PID·실행 파일 이름이 둘 다 맞는 것만
#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "limo_fire_navigation/proc_scan.hpp"

using limo_fire_navigation::argv0_base;
using limo_fire_navigation::find_children;
using limo_fire_navigation::is_child;
using limo_fire_navigation::stat_ppid;

TEST(ProcScan, StatPpidSkipsCommWithSpacesAndParens)
{
  EXPECT_EQ(stat_ppid("1234 (cartographer_no) S 777 1234 1234 0 -1"), 777);
  EXPECT_EQ(stat_ppid("42 (a b) c)) R 9 42 42"), 9);   // comm 안 빈칸·괄호
  EXPECT_EQ(stat_ppid(""), -1);
  EXPECT_EQ(stat_ppid("garbage"), -1);
}

TEST(ProcScan, Argv0Base)
{
  const std::string cmd = std::string("/opt/ros/humble/lib/cartographer_ros/cartographer_node") + '\0' + "-configuration_directory" + '\0';
  EXPECT_EQ(argv0_base(cmd), "cartographer_node");
  EXPECT_EQ(argv0_base(std::string("cartographer_node\0", 18)), "cartographer_node");
  EXPECT_EQ(argv0_base(""), "");
}

namespace
{
void fake(const std::filesystem::path & root, int pid, int ppid, const std::string & exe)
{
  const auto d = root / std::to_string(pid);
  std::filesystem::create_directories(d);
  std::ofstream(d / "stat") << pid << " (" << exe.substr(0, 15) << ") S " << ppid << " 1 1 0";
  const std::string cmd = "/opt/ros/humble/lib/cartographer_ros/" + exe + std::string("\0--ros-args\0", 12);
  std::ofstream(d / "cmdline", std::ios::binary) << cmd;
}
}  // namespace

TEST(ProcScan, FindsOnlySiblingsWithExactName)
{
  const auto root = std::filesystem::temp_directory_path() / ("proc_scan_" + std::to_string(::getpid()));
  std::filesystem::remove_all(root);
  fake(root, 100, 50, "cartographer_node");                 // 형제 — 찾음
  fake(root, 101, 50, "cartographer_occupancy_grid_node");  // 형제, 다른 이름
  fake(root, 200, 60, "cartographer_node");                 // 다른 launch — 안 건드림
  fake(root, 102, 50, "cartographer_node_extra");           // 이름이 앞부분만 같음
  std::filesystem::create_directories(root / "self");       // 숫자 아닌 칸
  EXPECT_EQ(find_children(root.string(), 50, "cartographer_node"), std::vector<int>{100});
  EXPECT_EQ(find_children(root.string(), 50, "cartographer_occupancy_grid_node"), std::vector<int>{101});
  EXPECT_TRUE(find_children(root.string(), 51, "cartographer_node").empty());
  EXPECT_TRUE(find_children((root / "없음").string(), 50, "cartographer_node").empty());
  // 아는 PID 만 확인 (지켜보기): 부모·이름이 그대로일 때만 참 — 죽었거나(폴더 없음) PID 가 다른 프로세스로 다시 쓰였으면 거짓
  EXPECT_TRUE(is_child(root.string(), 100, 50, "cartographer_node"));
  EXPECT_FALSE(is_child(root.string(), 100, 50, "cartographer_occupancy_grid_node"));
  EXPECT_FALSE(is_child(root.string(), 200, 50, "cartographer_node"));      // 다른 launch
  EXPECT_FALSE(is_child(root.string(), 102, 50, "cartographer_node"));      // 이름이 앞부분만 같음
  EXPECT_FALSE(is_child(root.string(), 999, 50, "cartographer_node"));      // 없는 PID
  std::filesystem::remove_all(root / "100");                                // 죽음
  EXPECT_FALSE(is_child(root.string(), 100, 50, "cartographer_node"));
  std::filesystem::remove_all(root);
}
