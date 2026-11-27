// 연기 모드 wall 의 한 주기 — 메아리 모으기 · 불확실성 예측 · 벽 맞추기(sonar_wall.hpp) · 건강 검사(wall_health.hpp) · map → odom 고침.
// ROS 의존 없음. 노드(smoke_mode_node.cpp)와 실물 녹화 다시 돌리기(smoke_replay.cpp)가 같은 이 코드를 쓴다.
// 자세는 평면 (x, y, yaw). odom 좌표의 메아리를 지금 map → odom 으로 지도에 놓고 맞춘다.
#pragma once

#include <array>
#include <cmath>
#include <deque>
#include <optional>
#include <vector>

#include "limo_fire_navigation/sonar_wall.hpp"
#include "limo_fire_navigation/wall_health.hpp"

namespace limo_fire_navigation {

struct Pose2 {
  double x = 0.0, y = 0.0, yaw = 0.0;
};
// a ∘ b (b 를 a 좌표에서 본 것)
inline Pose2 compose(const Pose2& a, const Pose2& b) {
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, std::remainder(a.yaw + b.yaw, 2.0 * M_PI)};
}
inline Pose2 inverse(const Pose2& a) {
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-c * a.x - s * a.y, s * a.x - c * a.y, -a.yaw};
}

struct TrackerParams {
  double window = 2.5;      // s, 맞추기에 넣는 최근 메아리
  int min_hits = 8;
  int max_hits = 80;
  double rate = 2.0;        // Hz — 한 메아리를 window × rate 번 다시 쓰므로 그만큼 sigma 를 키운다
  double blend = 0.3;
  double q_xy = 0.0025;     // m² / m
  double q_yaw = 0.0004;    // rad² / rad
  WallParams wp;
  HealthParams hp;
};

struct TrackerTick {
  bool ran = false;          // 맞추기를 돌렸나 (메아리·자세가 모자라면 false — 건강 검사만)
  WallResult m;
  HealthTick tick;
  HealthVerdict verdict;
  double prior_xy = 0.0, prior_yaw = 0.0;
};

class WallTracker {
 public:
  explicit WallTracker(const TrackerParams& p = {}) : p_(p), health_(p.hp) {}

  // 연기 모드 들어갈 때: 시작 σ 와 지금 odom → base
  void reset(double sxy, double syaw, const Pose2& odom_base) {
    echoes_.clear();
    health_.reset();
    cov_ = {sxy * sxy, 0, 0, 0, sxy * sxy, 0, 0, 0, syaw * syaw};
    last_ob_ = odom_base;
  }
  void reset_cov(double sxy, double syaw) { cov_ = {sxy * sxy, 0, 0, 0, sxy * sxy, 0, 0, 0, syaw * syaw}; }

  // 메아리 하나: 그 시각 odom 에서 본 센서 자세
  void add_echo(double t, const Pose2& odom_sensor, double r, double fov) { echoes_.push_back({t, odom_sensor, r, fov}); }

  // 한 주기. map_odom 은 적용하면 고친다
  TrackerTick tick(double t, bool sonar_fresh, const std::optional<Pose2>& odom_base, Pose2& map_odom) {
    while (!echoes_.empty() && t - echoes_.front().t > p_.window) echoes_.pop_front();
    TrackerTick out;
    out.tick.t = t;
    out.tick.sonar_fresh = sonar_fresh;
    out.tick.min_hits = p_.min_hits;
    out.tick.collected = static_cast<int>(echoes_.size());
    if (out.tick.collected < p_.min_hits || !odom_base) {   // 벽이 가까이 없음(중립) — 끊김만 본다
      out.verdict = health_.update(out.tick);
      return out;
    }
    const Pose2& ob = *odom_base;
    // 메아리가 max_hits 보다 많으면 창 전체에서 고르게 솎는다 (시간은 메아리 수에 비례)
    const size_t n = echoes_.size(), keep = std::min(n, static_cast<size_t>(p_.max_hits));
    std::vector<SonarHit> hits;
    hits.reserve(keep);
    for (size_t i = 0; i < keep; ++i) {
      const auto& e = echoes_[i * n / keep];
      const Pose2 ms = compose(map_odom, e.odom_sensor);
      hits.push_back({ms.x, ms.y, ms.yaw, e.r, e.fov});
    }
    const Pose2 mb = compose(map_odom, ob);
    const double cx = mb.x, cy = mb.y;
    const std::array<double, 9> P = predict(ob, map_odom.yaw);
    last_ob_ = ob;
    cov_ = P;
    WallParams wp = p_.wp;
    wp.prior_cov = cov_;
    out.prior_xy = std::sqrt(0.5 * (P[0] + P[4]));
    out.prior_yaw = std::sqrt(P[8]);
    // 한 메아리가 창(window) 안에 있는 동안 window × rate 번 다시 쓰이므로 그만큼 덜 믿는다
    wp.sigma = p_.wp.sigma * std::sqrt(std::max(1.0, p_.window * p_.rate));
    out.m = match_walls(*dist_, *grid_, hits, wp, cx, cy);
    out.ran = true;
    const double k = p_.blend;
    out.tick.collected = static_cast<int>(hits.size());
    out.tick.used = out.m.used;
    out.tick.rms0 = out.m.rms0;
    out.tick.rms = out.m.rms;
    out.tick.dx = k * out.m.dx;
    out.tick.dy = k * out.m.dy;
    out.tick.dyaw = k * out.m.dyaw;
    out.verdict = health_.update(out.tick);
    if (!out.verdict.apply) return out;
    cov_ = out.m.cov;
    // map 에서 (cx, cy) 둘레로 k·dyaw 돌리고 k·(dx, dy) 옮김 → map → odom 앞에 곱한다
    const double cr = std::cos(k * out.m.dyaw), sr = std::sin(k * out.m.dyaw);
    const Pose2 g{cx + k * out.m.dx - (cr * cx - sr * cy), cy + k * out.m.dy - (sr * cx + cr * cy), k * out.m.dyaw};
    map_odom = compose(g, map_odom);
    return out;
  }

  // 지금 불확실성 (마지막 맞추기 뒤 움직인 만큼 키운 값, 상태는 안 바꿈) — 화면·추정 자세 공분산용.
  // 메아리가 모자라 맞추기를 안 돈 동안에도 움직이면 커지고, 쉬는 동안(고침 안 함)에도 줄지 않는다
  std::array<double, 9> predicted_cov(const Pose2& odom_base, double map_yaw) const { return predict(odom_base, map_yaw); }

  void set_map(const Grid* g, const DistField* f) {
    grid_ = g;
    dist_ = f;
  }
  bool ready() const { return grid_ && dist_; }
  const WallHealth& health() const { return health_; }
  const TrackerParams& params() const { return p_; }

 private:
  // 지난 맞추기 뒤 움직인 만큼 불확실성을 키운다 (칼만 예측). 오차 상태 = 지금 자리 둘레 (dx, dy, dyaw) in map.
  // 방향 오차 δθ 는 그 뒤 움직인 만큼 자리 오차가 된다: δp += δθ × Δ (Δ = map 에서 본 이동) → P = F P Fᵀ + Q
  std::array<double, 9> predict(const Pose2& ob, double map_yaw) const {
    const Pose2 step = compose(inverse(last_ob_), ob);
    const double c = std::cos(map_yaw), s = std::sin(map_yaw);
    const double ox = ob.x - last_ob_.x, oy = ob.y - last_ob_.y;
    const double dmx = c * ox - s * oy, dmy = s * ox + c * oy;
    const double dist = std::hypot(step.x, step.y);
    const std::array<double, 9> F = {1, 0, -dmy, 0, 1, dmx, 0, 0, 1};
    std::array<double, 9> FP{}, P{};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k) FP[3 * i + j] += F[3 * i + k] * cov_[3 * k + j];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k) P[3 * i + j] += FP[3 * i + k] * F[3 * j + k];
    P[0] += p_.q_xy * dist;
    P[4] += p_.q_xy * dist;
    P[8] += p_.q_yaw * std::fabs(step.yaw);
    return P;
  }

  struct Echo {
    double t;
    Pose2 odom_sensor;
    double r, fov;
  };
  TrackerParams p_;
  WallHealth health_;
  std::deque<Echo> echoes_;
  std::array<double, 9> cov_{};
  Pose2 last_ob_;
  const Grid* grid_ = nullptr;
  const DistField* dist_ = nullptr;
};

}  // namespace limo_fire_navigation
