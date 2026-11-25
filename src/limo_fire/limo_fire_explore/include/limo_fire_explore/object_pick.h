// "○○ 로 가" 를 규칙으로: 지시 글 → 물체 지도의 물체 하나 → 그 앞 설 자리.
// 탐사 노드(/explore/explorer)와 저장 지도 object_goto 가 같은 코드로 쓴다. ROS 없음.
//   0) 클래스 이름 목록은 인식 설정(limo_fire_perception config/yolo_*.yaml)의 class_names (load_class_files)
//   1) 글에 물체 이름(fire-1 · fire_extinguisher-2 — /perception/objects 의 id)이 있으면 그 물체
//   2) 아니면 클래스 낱말(설정 goal_class_words "불=fire" 꼴 + 클래스 이름 그대로, 긴 낱말부터)로 클래스 → 로봇에서 가장 가까운 그 클래스 물체
//   설 자리: 물체 둘레 stand_dist ~ stand_dist + stand_band 고리 칸 가운데 로봇 반경 안이 모두 빈 칸이고 로봇에서 빈 칸으로 이어지는(BFS) 칸,
//   물체에 가까운 0.1 m 띠부터 · 같은 띠면 로봇에서 길이 짧은 칸 (문 · 비상구처럼 벽에 붙은 것은 로봇 쪽 우선 — StandCfg::side_weight). 방향은 물체를 봄.
//   설 자리가 없으면(물체가 모르는 곳 · 문 너머) 물체에 가장 가까운 이어진 빈 칸으로 다가가 지도를 넓히고 다시 고름 (plan_goto)
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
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
  // m, 먼저 이 반경으로 둘레가 빈 고리 칸을 찾고 없을 때만 robot_radius 로 (0 = robot_radius 만 — 옛 동작). 탐사 경로 계획 반경(발자국 외접 + 칸 대각 ≈ 0.34 m)보다
  // 좁은 설 자리(문틀 곁)는 계획기가 그 앞 허용 칸에서 멈춰 '도착' 이 안 남
  double clear_radius = 0.0;
  int occupied = 50;          // 지도 값이 이 이상이면 막힘 (모름 −1 도 막힘)
  // 로봇 쪽 우선 (문 · 비상구처럼 벽에 붙은 물체 — 위치가 문틈 너머 · 벽 속에 찍혀도 로봇이 있는 쪽에 섬): 고리 칸 값 = 로봇에서 길 칸 수 + 이 값 × 고리 안쪽에서
  // 벗어난 칸 수. 0 = 옛 규칙 (물체에 가까운 0.1 m 띠부터, 같은 띠면 길 짧은 칸)
  double side_weight = 0.0;
};

namespace detail {
// 로봇 칸에서 빈 칸(로봇 반경을 지킬 수 있는 칸, 출발 칸은 예외) 4 이웃 BFS 길 칸 수 (못 닿음 −1). 로봇이 격자 밖이면 false
inline bool reach_dist(const int8_t* data, int W, int H, double res, double x0, double y0, double rxw, double ryw, const StandCfg& c, std::vector<int>& dist) {
  if (!data || W <= 0 || H <= 0 || res <= 0.0) return false;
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
  if (rx < 0 || ry < 0 || rx >= W || ry >= H) return false;
  dist.assign(static_cast<size_t>(W) * H, -1);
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
  return true;
}
inline std::pair<double, double> cell_xy(int i, int W, double res, double x0, double y0) { return {x0 + (i % W + 0.5) * res, y0 + (i / W + 0.5) * res}; }
// 칸 (cx, cy) 둘레 반경 r 안이 모두 빈 칸인가 (모름 · 막힘 · 격자 밖이면 false)
inline bool clear_at(const int8_t* data, int W, int H, double res, int occupied, int cx, int cy, double r) {
  const int rr = static_cast<int>(std::ceil(r / res));
  for (int dy = -rr; dy <= rr; ++dy)
    for (int dx = -rr; dx <= rr; ++dx) {
      if (dx * dx + dy * dy > rr * rr) continue;
      const int x = cx + dx, y = cy + dy;
      if (x < 0 || y < 0 || x >= W || y >= H) return false;
      const int8_t v = data[static_cast<size_t>(y) * W + x];
      if (!(v >= 0 && v < occupied)) return false;
    }
  return true;
}
}  // namespace detail

// 점유 격자(행 우선, (0,0) = origin) 위에서 물체 (ox, oy) 앞 설 자리. 로봇 자리가 격자 밖이거나 설 자리가 없으면 nullopt.
// keep: 앞서 고른 설 자리 — 아직 고리 안 · 로봇에서 닿으면 그대로 (다시 누름 · 지도 넓힌 뒤 다시 고를 때 반대편으로 바뀌어 왔다 갔다 하지 않게)
inline std::optional<std::pair<double, double>> stand_spot(const int8_t* data, int W, int H, double res, double x0, double y0, double rxw, double ryw,
                                                           double ox, double oy, const StandCfg& c, std::optional<std::pair<double, double>> keep = std::nullopt) {
  if (c.clear_radius > c.robot_radius) {   // 넓은 둘레 먼저. 앞 설 자리 기억은 좁은 둘레로 봄 (좁은 쪽에서 고른 자리도 그대로 둠)
    StandCfg w = c;
    w.clear_radius = 0.0;
    if (keep) {
      const auto k = stand_spot(data, W, H, res, x0, y0, rxw, ryw, ox, oy, w, keep);
      if (k && std::hypot(k->first - keep->first, k->second - keep->second) < 0.5 * res) return k;
    }
    w.robot_radius = c.clear_radius;
    if (const auto s = stand_spot(data, W, H, res, x0, y0, rxw, ryw, ox, oy, w)) return s;
    w.robot_radius = c.robot_radius;
    return stand_spot(data, W, H, res, x0, y0, rxw, ryw, ox, oy, w);
  }
  std::vector<int> dist;
  if (!detail::reach_dist(data, W, H, res, x0, y0, rxw, ryw, c, dist)) return std::nullopt;
  const double r_in = c.stand_dist, r_out = c.stand_dist + c.stand_band;
  const int ocx = static_cast<int>(std::floor((ox - x0) / res)), ocy = static_cast<int>(std::floor((oy - y0) / res));
  if (keep) {
    const int kx = static_cast<int>(std::floor((keep->first - x0) / res)), ky = static_cast<int>(std::floor((keep->second - y0) / res));
    const double rd = std::hypot(kx - ocx, ky - ocy) * res;
    if (kx >= 0 && ky >= 0 && kx < W && ky < H && rd >= r_in && rd <= r_out && dist[static_cast<size_t>(ky * W + kx)] >= 0)
      return detail::cell_xy(ky * W + kx, W, res, x0, y0);
  }
  int best = -1;
  double bd = std::numeric_limits<double>::max();
  const int ext = static_cast<int>(std::ceil(r_out / res));
  for (int dy = -ext; dy <= ext; ++dy)
    for (int dx = -ext; dx <= ext; ++dx) {
      const double rd = std::hypot(dx, dy) * res;
      if (rd < r_in || rd > r_out) continue;
      const int x = ocx + dx, y = ocy + dy;
      if (x < 0 || y < 0 || x >= W || y >= H) continue;
      const int dd = dist[static_cast<size_t>(y * W + x)];
      if (dd < 0) continue;
      const double key = c.side_weight > 0.0 ? dd + c.side_weight * (rd - r_in) / res : static_cast<int>((rd - r_in) / 0.1) * 1000000.0 + dd;
      if (key < bd) {
        bd = key;
        best = y * W + x;
      }
    }
  if (best < 0) return std::nullopt;
  return detail::cell_xy(best, W, res, x0, y0);
}

// 설 자리가 없을 때 (물체가 아직 모르는 곳 · 문 너머 방): 로봇에서 빈 칸으로 이어진 칸 가운데 물체에 가장 가까운 칸 (같으면 길 짧은 칸) — 가서 보면 지도가 넓어지고
// 그 자리에서 설 자리를 다시 고른다 (탐사와 섞기). 이어짐은 robot_radius 로(좁은 문도 지남), 고를 칸은 둘레 clear_radius 가 빈 칸만 (모르는 곳 가장자리에 바로 붙은 칸은
// 경로 계획 반경으로 설 수 없어 '경로 없음' 이 났음). 물체까지 거리를 로봇 자리보다 min_gain m 넘게 못 줄이면 nullopt (*gap = 그 칸에서 물체까지 m)
inline std::optional<std::pair<double, double>> approach_spot(const int8_t* data, int W, int H, double res, double x0, double y0, double rxw, double ryw,
                                                              double ox, double oy, const StandCfg& c, double min_gain, double* gap = nullptr, double pass_radius = 0.0) {
  std::vector<int> dist;
  StandCfg pc = c;
  if (pass_radius > 0.0 && pass_radius < c.robot_radius) pc.robot_radius = pass_radius;   // 이어짐은 더 좁게 (좁은 문 — 계획기도 좁은 통로는 좁은 반경으로 다시 짬)
  if (!detail::reach_dist(data, W, H, res, x0, y0, rxw, ryw, pc, dist)) return std::nullopt;
  int best = -1;
  double bd = std::numeric_limits<double>::max();
  int bl = 0;
  for (int i = 0; i < W * H; ++i) {
    const int dd = dist[static_cast<size_t>(i)];
    if (dd < 0) continue;
    if (c.clear_radius > c.robot_radius && !detail::clear_at(data, W, H, res, c.occupied, i % W, i / W, c.clear_radius)) continue;
    const auto p = detail::cell_xy(i, W, res, x0, y0);
    const double d = std::hypot(p.first - ox, p.second - oy);
    if (d < bd - 1e-9 || (d < bd + 1e-9 && dd < bl)) {
      bd = d;
      bl = dd;
      best = i;
    }
  }
  if (gap) *gap = bd;
  if (best < 0 || bd > std::hypot(rxw - ox, ryw - oy) - min_gain) return std::nullopt;
  return detail::cell_xy(best, W, res, x0, y0);
}

// "○○ 로 가" 한 걸음 계획: 설 자리(stand_spot)가 있으면 그것, 없으면 다가가기(approach_spot — hops 번째, max_hops 넘으면 없음).
// 노드(explorer_node.cpp rule_goto)와 시뮬 재기(goto_check --object)가 같은 함수
struct GotoPlan {
  enum Kind { kNone = 0, kStand = 1, kApproach = 2 } kind = kNone;
  double x = 0.0, y = 0.0;
  double gap = 0.0;   // 다가가기: 그 칸에서 물체까지 m
  std::string why;    // kNone 까닭
};
struct ApproachCfg {
  int max_hops = 4;        // 다가가기 최대 번 (0 = 끔 — 옛 동작: 설 자리 없으면 못 감)
  double min_gain = 0.3;   // m, 한 번 다가가서 물체까지 거리를 이만큼은 줄여야 함
  double pass_radius = 0.2;   // m, 다가가기 칸까지 이어짐을 볼 반경 (탐사 경로 계획이 좁은 통로에서 쓰는 몸통 반경 0.2 — hier_path.h (e)). 0 = robot_radius
};
inline GotoPlan plan_goto(const int8_t* data, int W, int H, double res, double x0, double y0, double rxw, double ryw, double ox, double oy, const StandCfg& c,
                          const ApproachCfg& a, int hops, std::optional<std::pair<double, double>> keep = std::nullopt) {
  GotoPlan g;
  if (const auto s = stand_spot(data, W, H, res, x0, y0, rxw, ryw, ox, oy, c, keep)) {
    g.kind = GotoPlan::kStand;
    g.x = s->first;
    g.y = s->second;
    return g;
  }
  if (a.max_hops <= 0) { g.why = "둘레에 설 자리가 없음 (지도에서 이어진 빈 칸 없음)"; return g; }
  if (hops >= a.max_hops) { g.why = "둘레에 설 자리가 없음 (" + std::to_string(hops) + " 번 다가가 지도를 넓혔지만 이어진 빈 칸 없음)"; return g; }
  double gap = 0.0;
  if (const auto s = approach_spot(data, W, H, res, x0, y0, rxw, ryw, ox, oy, c, a.min_gain, &gap, a.pass_radius)) {
    g.kind = GotoPlan::kApproach;
    g.x = s->first;
    g.y = s->second;
    g.gap = gap;
    return g;
  }
  char b[160];
  std::snprintf(b, sizeof b, "둘레에 설 자리가 없고 더 다가갈 빈 칸도 없음 (이어진 빈 칸에서 물체까지 %.1f m)", gap);
  g.why = b;
  return g;
}

}  // namespace limo_fire_explore
