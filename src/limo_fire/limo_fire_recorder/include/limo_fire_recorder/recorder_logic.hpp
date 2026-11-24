// 녹화 노드의 ROS 없는 판단: 이름 짓기·폴더 크기·경고 글. 시험(test/test_recorder_logic.cpp)이 이것만 부른다.
#pragma once

#include <sys/statvfs.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace limo_fire_recorder
{

// 이름 끝에 붙일 말: 영문·숫자·_- 만 남기고 나머지는 지움 (빈 글이면 "rec"). 길이 32 자까지
inline std::string sanitize_label(const std::string & in)
{
  std::string out;
  for (char c : in) {
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
      out.push_back(c);
    }
    if (out.size() >= 32) {
      break;
    }
  }
  return out.empty() ? "rec" : out;
}

// MMDD_HHMM_<label> (로컬 시각 — 녹화 이름 규칙 analysis/bags.md 와 같은 MMDD_ 앞머리)
inline std::string bag_name(std::time_t t, const std::string & label)
{
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[16];
  std::strftime(buf, sizeof buf, "%m%d_%H%M", &tm);
  return std::string(buf) + "_" + sanitize_label(label);
}

// dir/name 이 이미 있으면 dir/name_2, _3 … (ros2 bag 은 있는 폴더에 쓰지 않음)
inline std::string unique_path(
  const std::string & dir, const std::string & name,
  const std::function<bool(const std::string &)> & exists)
{
  std::string p = dir + "/" + name;
  for (int k = 2; exists(p) && k < 1000; ++k) {
    p = dir + "/" + name + "_" + std::to_string(k);
  }
  return p;
}

// 폴더 안 파일 크기 합 (녹화 중 파일이 바뀌어도 오류 없이 — 못 읽은 것은 뺌)
inline std::uint64_t dir_size(const std::string & path)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  std::uint64_t sum = 0;
  if (!fs::exists(path, ec)) {
    return 0;
  }
  for (fs::recursive_directory_iterator it(path, ec), end; !ec && it != end; it.increment(ec)) {
    std::error_code e2;
    if (it->is_regular_file(e2)) {
      auto s = it->file_size(e2);
      if (!e2) {
        sum += s;
      }
    }
  }
  return sum;
}

// 남은 공간 (statvfs — 사용자에게 쓸 수 있는 몫 f_bavail). 못 읽으면 0
inline std::uint64_t free_bytes(const std::string & path)
{
  struct statvfs st{};
  if (statvfs(path.c_str(), &st) != 0) {
    return 0;
  }
  return static_cast<std::uint64_t>(st.f_bavail) * static_cast<std::uint64_t>(st.f_frsize);
}

// "~/x" → "$HOME/x"
inline std::string expand_home(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}

// 바이트 → "12.3 MB" (소수 한 자리)
inline std::string mb(std::uint64_t b)
{
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.1f MB", static_cast<double>(b) / 1e6);
  return buf;
}

// 녹화 중 판단 한 장의 입력
struct Check
{
  double elapsed_s = 0.0;          // 시작 뒤 초
  std::uint32_t requested = 0;     // 담으라고 한 토픽 수
  std::uint32_t subscribed = 0;    // 실제 구독 수
  double since_growth_s = 0.0;     // 녹화 폴더 크기가 마지막으로 늘어난 뒤 초
  std::uint64_t size_bytes = 0;
  std::uint64_t free_bytes = 0;
  std::uint64_t min_free_bytes = 0;
  std::uint64_t max_size_bytes = 0;  // 0 = 한도 없음
  double grace_s = 3.0;            // 시작 뒤 이 초까지는 구독 0·안 늘어남을 경고하지 않음 (찾고 구독하는 시간)
  double stall_s = 10.0;           // 크기가 이 초 넘게 안 늘면 경고
};

struct Verdict
{
  bool stop = false;     // 자동 멈춤
  std::string warning;   // 비면 정상
};

// 자동 멈춤(디스크·크기 한도)이 먼저, 그다음 경고(구독 0 · 크기 안 늘어남)
inline Verdict judge(const Check & c)
{
  Verdict v;
  if (c.min_free_bytes > 0 && c.free_bytes < c.min_free_bytes) {
    v.stop = true;
    v.warning = "디스크 남은 공간 " + mb(c.free_bytes) + " — 한도 " + mb(c.min_free_bytes) + " 아래라 자동 멈춤";
    return v;
  }
  if (c.max_size_bytes > 0 && c.size_bytes >= c.max_size_bytes) {
    v.stop = true;
    v.warning = "녹화 크기 " + mb(c.size_bytes) + " — 한 녹화 한도 " + mb(c.max_size_bytes) + " 에 닿아 자동 멈춤";
    return v;
  }
  if (c.elapsed_s < c.grace_s) {
    return v;
  }
  if (c.subscribed == 0) {
    v.warning = "구독 0 — 담을 토픽이 하나도 안 나옴 (노드가 떠 있나·토픽 이름 확인). 빈 녹화가 됨";
  } else if (c.since_growth_s > c.stall_s) {
    v.warning = "녹화 크기가 " + std::to_string(static_cast<int>(c.since_growth_s)) + " s 째 그대로 — 메시지가 안 옴";
  }
  // 일부만 구독(안 띄운 노드의 토픽)은 경고가 아님 — 상태의 missing_topics·구독 수로 보임
  return v;
}

}  // namespace limo_fire_recorder
