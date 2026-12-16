// 연기 속 사람 수색의 판 — 지도에서 경유지를 뽑아 도는 순서를 정하고, 경유지마다 지금 쓰는 센서(레이더, 끊기면 열화상)가 아직 안 본 쪽을 고른다. ROS 의존 없음.
//   경유지 = 설 수 있는 칸이 모두 어느 경유지에서 길 거리 spacing 안에 들게. 순서 = 가까운 곳부터 이은 뒤 총 거리가 줄게 다듬음(2-opt · 옮겨 끼우기).
//   본 곳 = 그 센서 시야각 안 · view 거리 안 · 사이에 벽이 없는 바닥 칸 (얇은 벽 너머가 잡혀도 본 것으로 안 침).
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <queue>
#include <utility>
#include <vector>

#include "limo_fire_navigation/map_raycast.hpp"
#include "limo_fire_navigation/sonar_wall.hpp"
#include "limo_fire_navigation/wall_tracker.hpp"

namespace limo_fire_navigation {

struct SearchParams {
  double clearance = 0.28;              // m, 설 자리 · 길은 벽 · 모르는 칸에서 이만큼 떨어진 곳
  double spacing = 1.0;                 // m, 경유지 간격 (길 거리)
  double fov = 120.0 * M_PI / 180;      // rad, 지금 쓰는 센서의 가로 시야각
  double view = 3.0;                    // m, 이 안만 본 것으로 침
  int headings = 24;                    // 볼 방향 후보 수
};

struct SearchRoute {
  std::vector<Pose2> stops;                       // 도는 순서대로 (yaw 는 안 씀 — 갈 때 look() 으로 정함)
  std::vector<std::pair<double, double>> line;    // 지나갈 길 (화면 표시용 — 실제 길은 Nav2 가 찾음)
  double length = 0.0;                            // m
};

class SearchBoard {
 public:
  explicit SearchBoard(SearchParams p = {}) : p_(p) {}

  // 지도를 바꾼다. 크기가 같으면 본 곳을 이어 쓴다
  void set_map(const Grid& g) {
    const size_t n = static_cast<size_t>(g.width) * g.height;
    if (g.width != g_.width || g.height != g_.height || g.origin_x != g_.origin_x || g.origin_y != g_.origin_y) seen_.assign(n, 0);
    g_ = g;
    std::vector<char> block(n);
    for (size_t i = 0; i < n; ++i) block[i] = g.data[i] < 0 || g.data[i] >= g.occupied_threshold;
    clear_ = detail::chamfer(block, g.width, g.height, g.resolution);
  }
  // 사람을 찾는 센서가 바뀜: 이제부터 볼 방향과 본 곳을 이 시야로 (이미 본 곳은 그대로)
  void set_view(double fov, double view) { p_.fov = fov, p_.view = view; }
  bool ready() const { return !g_.data.empty(); }
  const Grid& grid() const { return g_; }
  void reset_seen() { std::fill(seen_.begin(), seen_.end(), 0); }

  // 로봇 자리에서 갈 수 있는 칸까지 길이 (Dijkstra). 시작 둘레 0.5 m 는 벽에 가까워도 빠져나갈 수 있게 clearance 를 반으로 본다
  void update_reach(double x, double y) {
    const size_t n = g_.data.size();
    reach_.assign(n, std::numeric_limits<float>::infinity());
    floor_.assign(n, 0);
    const long s = nearest_free(x, y);
    if (s < 0) return;
    using Q = std::pair<float, long>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    reach_[s] = 0.f;
    q.push({0.f, s});
    while (!q.empty()) {
      const auto [d, i] = q.top();
      q.pop();
      if (d > reach_[i]) continue;
      each_neighbor(i, [&](long j, double w) {
        const double need = d < 0.5 ? 0.5 * p_.clearance : p_.clearance;
        if (clear_[j] < need) return;
        const float nd = d + static_cast<float>(w * g_.resolution);
        if (nd < reach_[j]) reach_[j] = nd, q.push({nd, j});
      });
    }
    // 봐야 할 바닥 = 로봇과 빈 칸으로 이어진 곳 (벽 바로 앞 칸까지 — 설 수는 없어도 볼 수는 있다) 중 설 수 있는 칸에서 0.5 m 안
    std::vector<char> seed(n);
    for (size_t i = 0; i < n; ++i) seed[i] = std::isfinite(reach_[i]);
    const auto near = detail::chamfer(seed, g_.width, g_.height, g_.resolution);
    std::queue<long> b;
    floor_[s] = 1;
    b.push(s);
    while (!b.empty()) {
      const long i = b.front();
      b.pop();
      each_neighbor(i, [&](long j, double) {
        if (floor_[j] || !is_free(j) || near[j] > 0.5) return;
        floor_[j] = 1;
        b.push(j);
      });
    }
  }

  // 센서 자세 (지도) 에서 보이는 칸을 본 것으로
  void mark(const Pose2& cam) {
    visit(cam, [&](long i) { seen_[i] = 1; });
  }

  double floor_area() const { return area([&](size_t i) { return floor_[i] != 0; }); }
  double seen_area() const { return area([&](size_t i) { return floor_[i] && seen_[i]; }); }
  double ratio() const {
    const double f = floor_area();
    return f > 0.0 ? seen_area() / f : 0.0;
  }
  bool seen_floor(size_t i) const { return i < floor_.size() && floor_[i] && seen_[i]; }
  bool unseen_floor(size_t i) const { return i < floor_.size() && floor_[i] && !seen_[i]; }

  // 지금 로봇 자리(x, y)에서 갈 수 있는 바닥을 다 도는 경유지. 갈 곳이 없으면 빈 목록
  SearchRoute plan(double x, double y) {
    SearchRoute out;
    update_reach(x, y);
    std::vector<long> cells;
    for (size_t i = 0; i < reach_.size(); ++i)
      if (std::isfinite(reach_[i]) && clear_[i] >= p_.clearance) cells.push_back(static_cast<long>(i));
    std::sort(cells.begin(), cells.end(), [&](long a, long b) { return reach_[a] < reach_[b]; });
    // 가까운 칸부터: 아직 안 덮인 칸 둘레 0.35 m 안에서 벽에서 가장 먼 칸(0.8 m 까지만 따짐 = 길 가운데)을 경유지로
    std::vector<char> covered(reach_.size(), 0);
    std::vector<long> at;
    std::vector<std::vector<float>> field;   // 경유지마다 모든 칸까지 길 거리
    for (const long i : cells) {
      if (covered[i]) continue;
      const auto near = distances(i, 0.35);
      long best = i;
      for (const long j : cells)
        if (near[j] <= 0.35f && !covered[j] && std::min(clear_[j], 0.8f) > std::min(clear_[best], 0.8f)) best = j;
      field.push_back(distances(best, std::numeric_limits<double>::infinity()));
      at.push_back(best);
      covered[i] = 1;
      for (const long j : cells)
        if (field.back()[j] < p_.spacing) covered[j] = 1;
    }
    const std::vector<int> order = shorten(at, field);
    long from = -1;
    for (const int k : order) {
      const auto [sx, sy] = center(at[k]);
      out.stops.push_back({sx, sy, 0.0});
      // 이 경유지의 거리표를 따라 내려오면 앞 경유지에서 여기까지의 길
      for (long c = from < 0 ? cells.front() : from; c >= 0 && c != at[k];) {
        out.line.push_back(center(c));
        long next = -1;
        float low = field[k][c];
        each_neighbor(c, [&](long j, double) {
          if (field[k][j] < low) low = field[k][j], next = j;
        });
        if (next >= 0) out.length += std::hypot(center(next).first - center(c).first, center(next).second - center(c).second);
        c = next;
      }
      out.line.push_back({sx, sy});
      from = at[k];
    }
    return out;
  }

  // 지금(마지막 update_reach 때) 거기 갈 수 있나 — 도는 동안 초음파로 찾은 장애물이 막았을 수 있다
  bool reachable(double x, double y) const {
    const long i = cell_index(g_, x, y);
    return i >= 0 && static_cast<size_t>(i) < reach_.size() && std::isfinite(reach_[i]);
  }

  // (x, y) 에 서서 볼 방향: 아직 안 본 바닥이 가장 많이 보이는 쪽. 다 본 자리면 바닥이 가장 많이 보이는 쪽 (벽만 보고 서지 않게)
  double look(double x, double y) const {
    double best = 0.0, best_score = -1.0;
    std::vector<int> stamp(g_.data.size(), 0);
    for (int k = 0; k < p_.headings; ++k) {
      const double yaw = std::remainder(2 * M_PI * k / p_.headings, 2 * M_PI);
      double score = 0.0;
      visit({x, y, yaw}, [&](long i) {
        if (stamp[i] == k + 1 || !floor_[i]) return;
        stamp[i] = k + 1;
        score += seen_[i] ? 0.001 : 1.0;
      });
      if (score > best_score) best_score = score, best = yaw;
    }
    return best;
  }

  // (x, y) 에서 yaw 로 서면 새로 보게 되는 바닥 넓이 (m²) — 한 경유지에서 더 돌아볼 값이 있나
  double gain(double x, double y, double yaw) const {
    std::vector<char> hit(g_.data.size(), 0);
    size_t n = 0;
    visit({x, y, yaw}, [&](long i) {
      if (hit[i] || !floor_[i] || seen_[i]) return;
      hit[i] = 1;
      ++n;
    });
    return n * g_.resolution * g_.resolution;
  }

  // 표적 자리가 수색할 바닥 안인가 (벽에서 margin 만큼은 봐줌 — 자세 오차). 벽 밖 사람 · 벽 너머 방을 거른다
  bool on_floor(double x, double y, double margin) const {
    const int r = static_cast<int>(std::ceil(margin / g_.resolution));
    for (int dy = -r; dy <= r; ++dy)
      for (int dx = -r; dx <= r; ++dx) {
        const double ox = dx * g_.resolution, oy = dy * g_.resolution;
        if (std::hypot(ox, oy) > margin + 1e-9) continue;
        const long i = cell_index(g_, x + ox, y + oy);
        if (i >= 0 && static_cast<size_t>(i) < floor_.size() && floor_[i]) return true;
      }
    return false;
  }

  std::pair<double, double> center(long i) const {
    const double lx = (i % g_.width + 0.5) * g_.resolution, ly = (i / g_.width + 0.5) * g_.resolution;
    const double c = std::cos(g_.origin_yaw), s = std::sin(g_.origin_yaw);
    return {g_.origin_x + c * lx - s * ly, g_.origin_y + s * lx + c * ly};
  }

 private:
  SearchParams p_;
  Grid g_;
  std::vector<float> clear_, reach_;
  std::vector<char> floor_, seen_;

  // 설 수 있는 칸만 지나는 길 거리 (m), limit 넘으면 무한
  std::vector<float> distances(long s, double limit) const {
    std::vector<float> d(g_.data.size(), std::numeric_limits<float>::infinity());
    using Q = std::pair<float, long>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    d[s] = 0.f;
    q.push({0.f, s});
    while (!q.empty()) {
      const auto [c, i] = q.top();
      q.pop();
      if (c > d[i]) continue;
      each_neighbor(i, [&](long j, double w) {
        const float n = c + static_cast<float>(w * g_.resolution);
        if (clear_[j] >= p_.clearance && n <= limit && n < d[j]) d[j] = n, q.push({n, j});
      });
    }
    return d;
  }

  // 방문 순서: 가까운 곳부터 → 구간 뒤집기(2-opt) · 한 곳 옮겨 끼우기로 더 안 줄 때까지. 끝은 어디든 됨
  std::vector<int> shorten(const std::vector<long>& at, const std::vector<std::vector<float>>& field) const {
    const int n = static_cast<int>(at.size());
    const auto leg = [&](int a, int b) { return static_cast<double>(a < 0 ? reach_[at[b]] : field[a][at[b]]); };
    const auto total = [&](const std::vector<int>& r) {
      double sum = 0.0;
      for (int i = 0; i < n; ++i) sum += leg(i ? r[i - 1] : -1, r[i]);
      return sum;
    };
    std::vector<int> r;
    std::vector<char> used(n, 0);
    for (int k = 0; k < n; ++k) {
      int best = -1;
      for (int j = 0; j < n; ++j)
        if (!used[j] && (best < 0 || leg(k ? r.back() : -1, j) < leg(k ? r.back() : -1, best))) best = j;
      used[best] = 1;
      r.push_back(best);
    }
    double now = total(r);
    for (int round = 0; round < 50; ++round) {
      const double before = now;
      for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
          if (i == j) continue;
          for (const bool flip : {true, false}) {
            if (flip && i > j) continue;
            auto t = r;
            if (flip) {
              std::reverse(t.begin() + i, t.begin() + j + 1);
            } else {
              const int v = t[i];
              t.erase(t.begin() + i);
              t.insert(t.begin() + j, v);
            }
            const double len = total(t);
            if (len < now - 1e-6) r.swap(t), now = len;
          }
        }
      if (now > before - 1e-6) break;
    }
    return r;
  }

  bool is_free(long i) const { return g_.data[i] >= 0 && g_.data[i] < g_.occupied_threshold; }
  template <class F>
  double area(F f) const {
    size_t n = 0;
    for (size_t i = 0; i < floor_.size(); ++i) n += f(i) ? 1 : 0;
    return n * g_.resolution * g_.resolution;
  }
  template <class F>
  void each_neighbor(long i, F f) const {
    const int x = static_cast<int>(i % g_.width), y = static_cast<int>(i / g_.width);
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx) {
        if ((!dx && !dy) || x + dx < 0 || y + dy < 0 || x + dx >= g_.width || y + dy >= g_.height) continue;
        f(static_cast<long>(y + dy) * g_.width + x + dx, dx && dy ? M_SQRT2 : 1.0);
      }
  }
  long nearest_free(double x, double y) const {
    for (double r = 0.0; r <= 0.5; r += 0.5 * g_.resolution)
      for (int k = 0; k < 32; ++k) {
        const long i = cell_index(g_, x + r * std::cos(k * M_PI / 16), y + r * std::sin(k * M_PI / 16));
        if (i >= 0 && is_free(i) && clear_[i] >= 0.5 * p_.clearance) return i;
      }
    return -1;
  }
  template <class F>
  void visit(const Pose2& c, F f) const {
    const double st = 0.5 * g_.resolution, da = std::min(1.5 * M_PI / 180, g_.resolution / p_.view);
    for (double a = -0.5 * p_.fov; a <= 0.5 * p_.fov + 1e-9; a += da) {
      const double ux = std::cos(c.yaw + a), uy = std::sin(c.yaw + a);
      for (double r = 0.0; r <= p_.view; r += st) {
        const long i = cell_index(g_, c.x + r * ux, c.y + r * uy);
        if (i < 0 || !is_free(i)) break;   // 벽 · 모르는 칸 너머는 안 보임
        f(i);
      }
    }
  }
};

// 열화상 한 장에서 뜨거운 덩어리(core °C 이상, 4 방향으로 이어짐). body = 그 덩어리를 품은 "바탕보다 over °C 높은" 덩어리의 화소 수 —
// 얼굴만 세면 몸을 돌린 각도에 따라 거리와 상관없이 크기가 바뀌어, 옷 입은 몸까지 센 이 값으로 가까운지를 본다.
// 바탕 = 화면에서 시원한 쪽 20 % 값 (가운데값은 사람이 화면 반을 채우면 사람 온도가 된다)
struct HotBlob {
  double col;   // 가운데 열 (화소, 왼쪽 끝 0)
  double top;   // 최고 °C
  int px, body;
};
inline std::vector<HotBlob> hot_blobs(const std::vector<float>& t, int w, int h, double core, double over) {
  std::vector<HotBlob> out;
  if (w <= 0 || h <= 0 || t.size() != static_cast<size_t>(w) * h) return out;
  std::vector<float> s = t;
  std::nth_element(s.begin(), s.begin() + s.size() / 5, s.end());
  const double cool = s[s.size() / 5] + over;
  const auto flood = [&](std::vector<int>& id, double th, const auto& each) {   // 덩어리마다 each(화소들, 번호)
    id.assign(t.size(), -1);
    int n = 0;
    for (size_t i = 0; i < t.size(); ++i) {
      if (id[i] >= 0 || !(t[i] >= th)) continue;
      std::vector<size_t> st{i}, blob;
      id[i] = n;
      while (!st.empty()) {
        const size_t k = st.back();
        st.pop_back();
        blob.push_back(k);
        const int x = static_cast<int>(k) % w, y = static_cast<int>(k) / w;
        const auto push = [&](size_t j) {
          if (id[j] < 0 && t[j] >= th) id[j] = n, st.push_back(j);
        };
        if (x > 0) push(k - 1);
        if (x + 1 < w) push(k + 1);
        if (y > 0) push(k - w);
        if (y + 1 < h) push(k + w);
      }
      each(blob);
      ++n;
    }
  };
  std::vector<int> body_id, id;
  std::vector<int> body_px;
  flood(body_id, cool, [&](const std::vector<size_t>& b) { body_px.push_back(static_cast<int>(b.size())); });
  flood(id, std::max(core, cool), [&](const std::vector<size_t>& b) {
    HotBlob o{0.0, -1e9, static_cast<int>(b.size()), body_px[body_id[b.front()]]};
    for (const size_t k : b) o.col += (static_cast<int>(k) % w + 0.5) / b.size(), o.top = std::max<double>(o.top, t[k]);
    out.push_back(o);
  });
  return out;
}

// 사람을 레이더로 찾을지 열화상으로 찾을지. 레이더 다리는 표적이 없어도 빈 목록을 약 11 Hz 로 내므로 "안 옴" = 선 빠짐·고장.
// timeout 넘게 끊기면 열화상으로, 다시 back 초 동안 끊기지 않고 오면 레이더로 (선이 헐거워 붙었다 떨어졌다 할 때 왔다 갔다 하지 않게)
class RadarWatch {
 public:
  explicit RadarWatch(bool enabled = true, double timeout_s = 1.0, double back_s = 3.0) : on_(enabled), timeout_(timeout_s), back_(back_s) {}
  void heard(double now) {
    if (!last_ || now - *last_ > timeout_) since_ = now;
    last_ = now;
  }
  // 자주(0.1 s) 부른다. 쓰는 센서가 바뀌었으면 true
  bool update(double now) {
    // 이 노드가 계산하느라 멈춰 있던 동안은 레이더가 끊긴 것으로 안 침 (밀린 메시지를 아직 못 읽었을 뿐)
    if (checked_ && last_ && now - *checked_ > 0.5) *last_ += now - *checked_;
    checked_ = now;
    const bool was = ok_;
    const bool alive = on_ && last_ && now - *last_ <= timeout_;
    ok_ = alive && (ok_ || now - since_ >= back_);
    return ok_ != was;
  }
  bool ok() const { return ok_; }   // true 면 레이더, false 면 열화상

 private:
  bool on_, ok_ = false;
  double timeout_, back_, since_ = 0.0;
  std::optional<double> last_, checked_;
};

// 불을 찾으면 대피 안내 방송을 hold 초 동안. 서비스 부르기와 로봇 세우기는 노드가 한다(announce.stop 이면 active 인 동안 멈춰 있음).
// 이미 방송한 자리에서 near 안이면 다시 틀지 않는다: 그 둘레는 이미 들었고, 열화상은 거리를 몰라 지나가며 본 같은 불을 새 불로 또 세기 때문
class AnnounceTimer {
 public:
  explicit AnnounceTimer(double hold_s = 16.0, double near_m = 1.5) : hold_(hold_s), near_(near_m) {}
  // 새 수색: 불 수와 방송한 자리를 잊는다 (켜진 방송은 그대로)
  void reset() {
    seen_ = 0;
    places_.clear();
  }
  // 지금까지 찾은 불 수와 로봇 자리(map). 켜야 하면 true
  bool found(size_t n, double now, double x, double y) {
    const bool more = n > seen_;
    seen_ = n;
    if (!more || on_) return false;
    for (const auto& q : places_)
      if (std::hypot(q.x - x, q.y - y) < near_) return false;
    places_.push_back({x, y, 0.0});
    until_ = now + hold_;
    return on_ = true;
  }
  bool active(double now) const { return on_ && now < until_; }
  // 끌 때가 됐으면 true (한 번만)
  bool due_off(double now) {
    if (!on_ || now < until_) return false;
    on_ = false;
    return true;
  }
  // 수색을 중간에 멈춤: 켜져 있었으면 true (노드가 끔)
  bool stop() {
    const bool was = on_;
    on_ = false;
    return was;
  }
  // 켜기 실패·스피커 없음: 기다리지 않고 수색을 이어 감. 못 들었으니 그 자리도 잊는다
  void failed() {
    if (on_ && !places_.empty()) places_.pop_back();
    on_ = false;
  }

 private:
  double hold_, near_, until_ = 0.0;
  size_t seen_ = 0;
  bool on_ = false;
  std::vector<Pose2> places_;
};

}  // namespace limo_fire_navigation
