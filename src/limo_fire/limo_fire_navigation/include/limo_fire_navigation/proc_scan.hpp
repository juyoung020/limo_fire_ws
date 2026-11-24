// 같은 launch 가 띄운 형제 프로세스 찾기 (map_reset 이 Cartographer 를 다시 띄울 때).
// 이름 패턴(pkill -f)이 아니라 "부모 PID 가 나와 같고 실행 파일 이름이 정확히 같은 것" 만 고른다 —
// 다른 사람의 시뮬·다른 launch 의 Cartographer 는 부모가 달라 건드리지 않는다.
#pragma once

#include <dirent.h>

#include <cctype>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace limo_fire_navigation
{

// /proc/<pid>/stat 한 줄에서 부모 PID (4 번째 칸). comm 은 괄호 안이고 빈칸·괄호가 들어 있을 수 있어 마지막 ')' 뒤부터 센다. 못 읽으면 -1
inline int stat_ppid(const std::string & stat)
{
  const auto close = stat.rfind(')');
  if (close == std::string::npos) {return -1;}
  std::istringstream in(stat.substr(close + 1));
  std::string state;
  int ppid = -1;
  if (!(in >> state >> ppid)) {return -1;}
  return ppid;
}

// /proc/<pid>/cmdline (NUL 로 나뉜 argv) 의 argv[0] 마지막 '/' 뒤 이름. ros2 launch 는 실행 파일 전체 경로로 띄운다
inline std::string argv0_base(const std::string & cmdline)
{
  const std::string a0 = cmdline.substr(0, cmdline.find('\0'));
  const auto slash = a0.rfind('/');
  return slash == std::string::npos ? a0 : a0.substr(slash + 1);
}

inline std::string read_all(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  std::ostringstream s;
  s << f.rdbuf();
  return s.str();
}

// proc_root(보통 "/proc") 아래에서 부모가 ppid 이고 argv[0] 이름이 name 인 프로세스 PID 들
inline std::vector<int> find_children(const std::string & proc_root, int ppid, const std::string & name)
{
  std::vector<int> out;
  DIR * d = opendir(proc_root.c_str());
  if (!d) {return out;}
  while (dirent * e = readdir(d)) {
    const std::string pid = e->d_name;
    if (pid.empty() || !std::isdigit(static_cast<unsigned char>(pid[0]))) {continue;}
    const std::string base = proc_root + "/" + pid;
    if (stat_ppid(read_all(base + "/stat")) != ppid) {continue;}
    if (argv0_base(read_all(base + "/cmdline")) != name) {continue;}
    out.push_back(std::stoi(pid));
  }
  closedir(d);
  return out;
}

// 이미 아는 PID 가 아직 그 형제인가 (부모가 ppid 이고 argv[0] 이름이 name). 파일 두 개만 읽는다 —
// 지켜보기(1 s 마다)가 /proc 전체를 훑지 않고 아는 PID 만 확인하게 (프로세스 수백 개 × stat 읽기를 안 함)
inline bool is_child(const std::string & proc_root, int pid, int ppid, const std::string & name)
{
  const std::string base = proc_root + "/" + std::to_string(pid);
  return stat_ppid(read_all(base + "/stat")) == ppid && argv0_base(read_all(base + "/cmdline")) == name;
}

}  // namespace limo_fire_navigation
