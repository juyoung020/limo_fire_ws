// 연기 속 열화상 수색의 판 — 갈 수 있는 바닥 중 열화상이 아직 안 본 곳과, 다음에 설 자리를 고른다. ROS 의존 없음.
//   본 곳 = 열화상 시야각 안 · view 거리 안 · 사이에 벽이 없는 바닥 칸. 점수 = 새로 볼 넓이 / (가는 길 + 1 m).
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
  double fov = 55.0 * M_PI / 180;       // rad, 열화상 가로 시야각
  double view = 3.0;                    // m, 이 안만 본 것으로 침
  double step = 0.3;                    // m, 설 자리 후보 간격
  int headings = 12;                    // 후보 방향 수
  double min_gain = 0.15;               // m², 새로 볼 넓이가 이보다 작은 자리는 안 감
  double min_dist = 0.3;                // m, 지금 자리에서 이보다 가까운 후보는 제자리 돌기로 침 (거리 0)
};

struct SearchGoal {
  Pose2 pose;
  double gain = 0.0, dist = 0.0;   // m², m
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

  // 열화상 자세 (지도) 에서 보이는 칸을 본 것으로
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

  // 다음 설 자리. bad = 못 간 자리 (둘레 0.4 m 는 안 고름)
  std::optional<SearchGoal> next(const Pose2& robot, const std::vector<Pose2>& bad) {
    std::optional<SearchGoal> best;
    double best_score = 0.0;
    std::vector<int> stamp(g_.data.size(), 0);
    int id = 0;
    const auto try_at = [&](double x, double y, double dist) {
      for (const auto& b : bad)
        if (std::hypot(b.x - x, b.y - y) < 0.4) return;
      for (int k = 0; k < p_.headings; ++k) {
        const Pose2 c{x, y, 2 * M_PI * k / p_.headings};
        ++id;
        int n = 0;
        visit(c, [&](long i) {
          if (stamp[i] == id) return;
          stamp[i] = id;
          if (floor_[i] && !seen_[i]) ++n;
        });
        const double gain = n * g_.resolution * g_.resolution, score = gain / (dist + 1.0);
        if (gain >= p_.min_gain && score > best_score) best_score = score, best = SearchGoal{{x, y, std::remainder(c.yaw, 2 * M_PI)}, gain, dist};
      }
    };
    try_at(robot.x, robot.y, 0.0);
    const int st = std::max(1, static_cast<int>(std::lround(p_.step / g_.resolution)));
    for (int iy = 0; iy < g_.height; iy += st)
      for (int ix = 0; ix < g_.width; ix += st) {
        const size_t i = static_cast<size_t>(iy) * g_.width + ix;
        if (!std::isfinite(reach_[i]) || clear_[i] < p_.clearance || reach_[i] < p_.min_dist) continue;
        const auto [x, y] = center(static_cast<long>(i));
        try_at(x, y, reach_[i]);
      }
    return best;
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

}  // namespace limo_fire_navigation
