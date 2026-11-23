// "○○ 로 가" 를 규칙으로: 지시 글 → 물체 지도의 물체 하나 → 그 앞 설 자리.
// 탐사 노드(/explore/explorer)와 저장 지도 object_goto 가 같은 코드로 쓴다. ROS 없음.
//   0) 클래스 이름 목록은 인식 설정(limo_fire_perception config/yolo_*.yaml)의 class_names (load_class_files)
//   1) 글에 물체 이름(fire-1 · fire_extinguisher-2 — /perception/objects 의 id)이 있으면 그 물체
//   2) 아니면 클래스 낱말(설정 goal_class_words "불=fire" 꼴 + 클래스 이름 그대로, 긴 낱말부터)로 클래스 → 로봇에서 가장 가까운 그 클래스 물체
//   설 자리: 물체 둘레 stand_dist ~ stand_dist + stand_band 고리 칸 가운데 로봇 반경 안이 모두 빈 칸이고 로봇에서 빈 칸으로 이어지는(BFS) 칸,
//   물체에 가까운 0.1 m 띠부터 · 같은 띠면 로봇에서 길이 짧은 칸. 방향은 물체를 봄.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace limo_fire_explore {

// 인식 설정 파일(limo_fire_perception config/yolo_*.yaml)의 class_names — 노드 칸 아무 데나 있는 첫 목록
inline std::vector<std::string> load_class_names(const std::string& file) {
  for (const auto& kv : YAML::LoadFile(file)) {
    const YAML::Node p = kv.second["ros__parameters"];
    if (p && p["class_names"]) return p["class_names"].as<std::vector<std::string>>();
  }
  return {};
}
// 여러 설정의 class_names 를 차례대로 합침 (겹치면 처음 것만)
inline std::vector<std::string> merge_class_names(const std::vector<std::vector<std::string>>& lists) {
  std::vector<std::string> out;
  for (const auto& l : lists)
    for (const auto& c : l)
      if (std::find(out.begin(), out.end(), c) == out.end()) out.push_back(c);
  return out;
}
// 설정 파일 이름들 → 합친 class_names. '/' 가 없는 이름은 base_dir 안 (노드: limo_fire_perception 설치 config/)
inline std::vector<std::string> load_class_files(const std::vector<std::string>& files, const std::string& base_dir) {
  std::vector<std::vector<std::string>> ls;
  for (const auto& f : files) ls.push_back(load_class_names(f.find('/') == std::string::npos ? base_dir + "/" + f : f));
  return merge_class_names(ls);
}

struct PickObj {   // 물체 지도 물체 하나 (지도 틀)
  std::string id, cls;
  double x = 0.0, y = 0.0;
};

struct Pick {
  int index = -1;          // objs 안 번호 (-1 = 못 고름)
  std::string how;         // "이름" · "클래스 <cls>"
  std::string why;         // 못 고른 까닭 (사람이 읽는 글)
};

// "불=fire" 꼴 목록 → (낱말, 클래스). '=' 가 없는 항목은 버림
inline std::vector<std::pair<std::string, std::string>> parse_class_words(const std::vector<std::string>& items) {
  std::vector<std::pair<std::string, std::string>> out;
  for (const auto& s : items) {
    const auto p = s.find('=');
    if (p == std::string::npos || p == 0 || p + 1 >= s.size()) continue;
    out.emplace_back(s.substr(0, p), s.substr(p + 1));
  }
  return out;
}

namespace detail {
inline bool is_id_char(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-'; }
// text 안에 w 가 낱말로(앞뒤가 이름 글자가 아님) 있으면 true. 한글 낱말은 바로 뒤 조사(로 · 에 …)를 허용 — 앞만 봄
inline bool has_word(const std::string& text, const std::string& w) {
  if (w.empty()) return false;
  const bool ascii = std::all_of(w.begin(), w.end(), [](char c) { return static_cast<unsigned char>(c) < 0x80; });
  for (size_t p = text.find(w); p != std::string::npos; p = text.find(w, p + 1)) {
    const bool before_ok = p == 0 || !is_id_char(text[p - 1]);
    const size_t e = p + w.size();
    const bool after_ok = !ascii || e >= text.size() || !is_id_char(text[e]);
    if (before_ok && after_ok) return true;
  }
  return false;
}
}  // namespace detail

// 지시 글 → 물체. robot 이 없으면 같은 클래스 가운데 목록 앞 것
inline Pick pick_object(const std::string& text, const std::vector<PickObj>& objs, const std::vector<std::string>& class_names,
                        const std::vector<std::pair<std::string, std::string>>& words, std::optional<std::pair<double, double>> robot) {
  Pick r;
  // 1) 물체 이름 (긴 이름부터 — fire_extinguisher-1 이 fire-1 보다 먼저)
  std::vector<int> by_len(objs.size());
  for (size_t i = 0; i < objs.size(); ++i) by_len[i] = static_cast<int>(i);
  std::sort(by_len.begin(), by_len.end(), [&](int a, int b) { return objs[a].id.size() > objs[b].id.size(); });
  for (int i : by_len)
    if (!objs[i].id.empty() && detail::has_word(text, objs[i].id)) {
      r.index = i;
      r.how = "이름";
      return r;
    }
  // 2) 클래스 낱말 (설정 낱말 + 클래스 이름 그대로 · 밑줄을 띄어 쓴 것, 긴 낱말부터)
  std::vector<std::pair<std::string, std::string>> all = words;
  for (const auto& c : class_names) {
    all.emplace_back(c, c);
    std::string sp = c;
    std::replace(sp.begin(), sp.end(), '_', ' ');
    if (sp != c) all.emplace_back(sp, c);
  }
  std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first.size() > b.first.size(); });
  std::string cls;
  for (const auto& [w, c] : all)
    if (detail::has_word(text, w)) {
      cls = c;
      break;
    }
  if (cls.empty()) {
    r.why = "물체 이름·종류를 못 알아봄";
    return r;
  }
  double bd = std::numeric_limits<double>::max();
  for (size_t i = 0; i < objs.size(); ++i) {
    if (objs[i].cls != cls) continue;
    const double d = robot ? std::hypot(objs[i].x - robot->first, objs[i].y - robot->second) : 0.0;
    if (d < bd) {
      bd = d;
      r.index = static_cast<int>(i);
    }
  }
  r.how = "클래스 " + cls;
  if (r.index < 0) r.why = "물체 지도에 " + cls + " 가 아직 없음";
  return r;
}

struct StandCfg {
  double stand_dist = 0.6;    // m, 물체 가운데에서 설 자리까지 최소 거리
  double stand_band = 0.6;    // m, 고리 폭
  double robot_radius = 0.25; // m, 설 자리 둘레 빈 칸 반경
  int occupied = 50;          // 지도 값이 이 이상이면 막힘 (모름 −1 도 막힘)
};

// 점유 격자(행 우선, (0,0) = origin) 위에서 물체 (ox, oy) 앞 설 자리. 로봇 자리가 격자 밖이거나 설 자리가 없으면 nullopt
inline std::optional<std::pair<double, double>> stand_spot(const int8_t* data, int W, int H, double res, double x0, double y0, double rxw, double ryw,
                                                           double ox, double oy, const StandCfg& c) {
  if (!data || W <= 0 || H <= 0 || res <= 0.0) return std::nullopt;
  auto free_cell = [&](int i) {
    const int8_t v = data[static_cast<size_t>(i)];
    return v >= 0 && v < c.occupied;
  };
  const int rr = static_cast<int>(std::ceil(c.robot_radius / res));
  auto clear = [&](int cx, int cy) {
    for (int dy = -rr; dy <= rr; ++dy)
      for (int dx = -rr; dx <= rr; ++dx) {
        if (dx * dx + dy * dy > rr * rr) continue;
        const int x = cx + dx, y = cy + dy;
        if (x < 0 || y < 0 || x >= W || y >= H || !free_cell(y * W + x)) return false;
      }
    return true;
  };
  const int rx = static_cast<int>(std::floor((rxw - x0) / res)), ry = static_cast<int>(std::floor((ryw - y0) / res));
  if (rx < 0 || ry < 0 || rx >= W || ry >= H) return std::nullopt;
  // 로봇에서 빈 칸 BFS (로봇 반경을 지킬 수 있는 칸만; 출발 칸은 예외)
  std::vector<int> dist(static_cast<size_t>(W) * H, -1);
  std::deque<int> q;
  dist[static_cast<size_t>(ry * W + rx)] = 0;
  q.push_back(ry * W + rx);
  static const int d4[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
  while (!q.empty()) {
    const int cc = q.front();
    q.pop_front();
    const int cx = cc % W, cy = cc / W;
    for (const auto& d : d4) {
      const int x = cx + d[0], y = cy + d[1];
      if (x < 0 || y < 0 || x >= W || y >= H) continue;
      const int n = y * W + x;
      if (dist[static_cast<size_t>(n)] >= 0 || !clear(x, y)) continue;
      dist[static_cast<size_t>(n)] = dist[static_cast<size_t>(cc)] + 1;
      q.push_back(n);
    }
  }
  int best = -1, bd = std::numeric_limits<int>::max();
  const double r_in = c.stand_dist, r_out = c.stand_dist + c.stand_band;
  const int ext = static_cast<int>(std::ceil(r_out / res));
  const int ocx = static_cast<int>(std::floor((ox - x0) / res)), ocy = static_cast<int>(std::floor((oy - y0) / res));
  for (int dy = -ext; dy <= ext; ++dy)
    for (int dx = -ext; dx <= ext; ++dx) {
      const double rd = std::hypot(dx, dy) * res;
      if (rd < r_in || rd > r_out) continue;
      const int x = ocx + dx, y = ocy + dy;
      if (x < 0 || y < 0 || x >= W || y >= H) continue;
      const int dd = dist[static_cast<size_t>(y * W + x)];
      const int key = static_cast<int>((rd - r_in) / 0.1) * 1000000 + dd;
      if (dd >= 0 && key < bd) {
        bd = key;
        best = y * W + x;
      }
    }
  if (best < 0) return std::nullopt;
  return std::make_pair(x0 + (best % W + 0.5) * res, y0 + (best / W + 0.5) * res);
}

}  // namespace limo_fire_explore
