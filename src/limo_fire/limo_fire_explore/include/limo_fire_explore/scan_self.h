// 라이다 자기 몸 점 거르기 (explorer — 판마다, RobotEnv 에 장을 넣기 전). ROS 없음 · 시뮬 코드(RobotEnv)는 안 바뀜.
//
// 왜: 2026-11-20 실물 녹화 1839 에서 로봇이 47.6 s 동안 한 자리에 섰다. 라이다 장에 오른쪽 앞(라이다 방위 −50° ~ −38°, 8.7 ~ 9.0 cm)
// 회로선 점이 476 장 중 470 장에 같은 자리로 찍혔고, 그 점은 몸통 앞 변에서 1 ~ 14 mm 밖이라 bringup 자기 몸 상자(발자국)에 안 걸리고
// (그때 로봇에는 상자 거름도 없었음), 지도 칸(5 cm)이 발자국에 겹쳐 아래층 충돌 검사가 걸음마다 막힘(kLowImm 475 / 476 걸음) ·
// 제자리 회전 두 쪽도 막힘 — 물러나기는 없고(rec_nobk) 닿음 신호(라이다 1 cm)는 그때 닿음 마스크에 없어 아무 알림 없이 섰다
// (README "라이다 자기 몸 점"). 몸에 붙은 것은 로봇이 어디로 가도 따라오므로 움직여서는 못 빠져나온다 — 그 점을 장애물에서 빼야 한다.
//
// 어떻게: 정지 상태에서는 몸에 붙은 것과 몸에 닿을 듯 붙은 물체를 라이다 한 장으로 못 가린다. 그래서
//   (1) 몸통 사각형 안 점은 늘 뺀다 — 몸 안에는 장애물이 있을 수 없다 (bringup scan_self_filter 첫 상자와 같은 규칙 — 그 거름이 빠져도 노드가 지킴).
//   (2) 판 시작(켬) 뒤 로봇이 아직 안 움직인 동안(cal_s 안 · 자이로 회전 still_rad · 바퀴 거리 still_m 아래) 몸통에서 zone 안 점은 자기 몸으로 보고
//       몸 좌표 자리를 외운다 (사람이 켜기 전 로봇 곁을 비운다 — CLAUDE.md "실물 로봇"). 외운 점들이 max_extent 보다 넓게 퍼지면(벽 · 큰 물체에 붙여 켬)
//       자기 몸이 아니라고 보고 버린다.
//   (3) 그 뒤 판 끝까지 외운 자리 tol 안 · 몸통에서 zone + tol 안 점을 뺀다 (몸 좌표 — 로봇이 돌아도 같은 자리에 찍히는 것만).
//       세상에 붙은 물체를 잘못 외웠으면 로봇이 돌거나 움직일 때 그 점이 외운 자리를 벗어나 다시 장애물로 보인다.
// 값은 config/explorer.yaml (scan_self_*) — 맞추기 녹화 1839, 확인 1837 · 1831 · 1842.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "limo_fire_explore/robot_env.h"

namespace limo_fire_explore {

struct ScanSelfCfg {
  bool on = false;
  float zone = 0.02f;        // m — 몸통 사각형 밖 이 거리 안 (켤 때 외우는 띠)
  float tol = 0.01f;         // m — 외운 자리에서 이 거리 안이면 같은 것
  float max_extent = 0.06f;  // m — 외운 점들의 상자 대각이 이보다 크면 자기 몸이 아님 (버림)
  float cal_s = 1.0f;        // s — 판 시작 뒤 외우는 최대 시간
  float still_rad = 0.035f;  // rad — 자이로로 잰 회전이 이만큼 넘으면 외우기 끝
  float still_m = 0.02f;     // m — 바퀴로 잰 거리가 이만큼 넘으면 외우기 끝
};

class ScanSelf {
 public:
  explicit ScanSelf(const ScanSelfCfg& k = ScanSelfCfg()) : k_(k) {}
  const ScanSelfCfg& cfg() const { return k_; }
  // 새 판: 다시 외움
  void reset() {
    cal_ = k_.on;
    rejected_ = false;
    t_ = rot_ = dist_ = 0.f;
    px_.clear();
    py_.clear();
    lo_ = std::numeric_limits<float>::max();
    hi_ = -1.f;
    amin_ = 1e9f;
    amax_ = -1e9f;
    just_done_ = false;
  }
  // 장 하나 거름 (제자리 — 뺀 빔은 NaN = 빠짐, RobotEnv 규칙). p = 그 장의 고유 감각 (자이로 · 바퀴), dt = 걸음 시간. 뺀 빔 수
  int apply(const sim::EnvCfg& c, const Proprio& p, float dt, Scan& s) {
    n_body_ = n_self_ = 0;
    just_done_ = false;
    if (!k_.on) return 0;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float reach = std::sqrt(c.half_len * c.half_len + c.half_wid * c.half_wid) + k_.zone + k_.tol;   // 라이다에서 이보다 먼 점은 볼 것 없음
    for (size_t j = 0; j < s.ranges.size(); ++j) {
      const float r = s.ranges[j];
      if (!(r > 0.f) || !std::isfinite(r) || r > reach + std::hypot(c.mount_x, c.mount_y)) continue;
      const float a = s.angle_min + (float)j * s.angle_increment;
      const float u = c.mount_x + r * std::cos(a), v = c.mount_y + r * std::sin(a);
      const float g = sim::rect_gap(c, u, v);
      if (g < 0.f) {   // (1) 몸 안
        s.ranges[j] = nan;
        ++n_body_;
        continue;
      }
      if (cal_ && g <= k_.zone) {   // (2) 외우는 중
        remember(u, v, g, a);
        s.ranges[j] = nan;
        ++n_self_;
        continue;
      }
      if (!cal_ && !px_.empty() && g <= k_.zone + k_.tol && matches(u, v)) {   // (3)
        s.ranges[j] = nan;
        ++n_self_;
      }
    }
    if (cal_) {
      if (extent() > k_.max_extent) {   // 넓게 퍼짐 — 자기 몸이 아님. 이 판은 외우지 않음
        rejected_ = true;
        px_.clear();
        py_.clear();
        cal_ = false;
        just_done_ = true;
      } else {
        t_ += dt;
        rot_ += std::fabs(p.gyro_z) * dt;
        dist_ += std::fabs(p.wheel_v) * dt;
        if (t_ >= k_.cal_s || rot_ > k_.still_rad || dist_ > k_.still_m) {
          cal_ = false;
          just_done_ = true;
        }
      }
    }
    return n_body_ + n_self_;
  }
  bool calibrating() const { return cal_; }
  bool just_done() const { return just_done_; }   // 이번 장에서 외우기가 끝남 (알림 한 번)
  bool rejected() const { return rejected_; }
  int n_points() const { return (int)px_.size(); }
  int n_body() const { return n_body_; }          // 이번 장 몸 안으로 뺀 빔
  int n_self() const { return n_self_; }          // 이번 장 외운 자리로 뺀 빔
  float gap_lo() const { return hi_ >= 0.f ? lo_ : 0.f; }   // 외운 점의 몸통 간격 범위 (m)
  float gap_hi() const { return hi_ >= 0.f ? hi_ : 0.f; }
  float deg_lo() const { return amin_ * 57.2958f; }         // 라이다 방위 범위 (°)
  float deg_hi() const { return amax_ * 57.2958f; }
  float extent() const {
    if (px_.empty()) return 0.f;
    const auto xr = std::minmax_element(px_.begin(), px_.end()), yr = std::minmax_element(py_.begin(), py_.end());
    return std::hypot(*xr.second - *xr.first, *yr.second - *yr.first);
  }

 private:
  ScanSelfCfg k_;
  bool cal_ = false, rejected_ = false, just_done_ = false;
  float t_ = 0.f, rot_ = 0.f, dist_ = 0.f;
  std::vector<float> px_, py_;   // 외운 몸 좌표 점 (tol / 4 보다 가까운 점은 하나로)
  float lo_ = 0.f, hi_ = -1.f, amin_ = 1e9f, amax_ = -1e9f;
  int n_body_ = 0, n_self_ = 0;
  bool matches(float u, float v) const {
    for (size_t i = 0; i < px_.size(); ++i)
      if (std::hypot(u - px_[i], v - py_[i]) <= k_.tol) return true;
    return false;
  }
  void remember(float u, float v, float g, float a) {
    lo_ = std::min(lo_, g);
    hi_ = std::max(hi_, g);
    amin_ = std::min(amin_, a);
    amax_ = std::max(amax_, a);
    for (size_t i = 0; i < px_.size(); ++i)
      if (std::hypot(u - px_[i], v - py_[i]) <= 0.25f * k_.tol) return;
    px_.push_back(u);
    py_.push_back(v);
  }
};

}  // namespace limo_fire_explore
