// 초음파 벽 맞추기(wall) 건강 검사 — 이상하면 고치기를 쉬고(바퀴 + IMU 만 = hold 와 같음) 괜찮아지면 다시 고친다.
// ROS 의존 없음(테스트용). 노드(smoke_mode_node.cpp)가 맞추기 주기마다 update() 를 부르고, 결과 apply 가 참일 때만 고침을 적용한다.
//
// 물러나는 경우
//   끊김(kNoSonar): 벽 맞추기 초음파 토픽이 stale_s 넘게 하나도 안 옴 → 바로. 메아리 없음(+inf)도 "옴" 이다 — 빈 곳은 이상이 아니다.
//   안 맞음(kMismatch): 나쁜 틱이 bad_ticks 번 이어짐. 나쁜 틱 = 쓴 메아리 비율 < min_inlier_ratio, 고친 뒤 잔차 > max_rms,
//     또는 기존 거절(쓴 수 < min_hits · 고친 뒤 잔차가 더 큼). 고치기 전 잔차는 보지 않는다 — 위치가 틀어졌을 때 커지는 값이라
//     그걸로 물러나면 고쳐야 할 때 쉬게 된다. 지도와 실제가 어긋났거나(위치 틀어짐·지도 밖 물체) 센서가 이상할 때.
//   튐(kJump): 이번 고침을 더하면 jump_window 초 동안 고친 양(벡터 합)이 max_shift 를 넘음 → 적용하기 전에 막고 바로.
//     한 방향으로 계속 끌려가는 것(지도와 다른 물체를 벽으로 착각)을 막는다. 막은 뒤라 되돌릴 것이 없다.
// 벽이 근처에 없어 모은 메아리가 min_hits 보다 적은 틱은 중립(세지 않음) — 넓은 곳에서 괜히 물러나지 않게.
// 돌아오기: 물러난 동안에도 맞추기는 계산만 하고(적용 안 함), 좋은 틱이 good_ticks 번 이어지면 다시 고친다.
#pragma once

#include <cmath>
#include <deque>

namespace limo_fire_navigation {

struct HealthParams {
  bool enabled = true;           // false 면 검사 없이 예전 wall 그대로 (비교 시험용)
  double stale_s = 1.0;          // s
  double min_inlier_ratio = 0.3;
  double max_rms = 0.10;         // m, 고친 뒤 잔차
  int bad_ticks = 4;
  int good_ticks = 6;
  double jump_window = 5.0;      // s
  double max_shift_xy = 0.20;    // m
  double max_shift_yaw = 0.10;   // rad
};

enum class HealthReason { kNone, kNoSonar, kMismatch, kJump };

inline const char* health_text(HealthReason r) {
  switch (r) {
    case HealthReason::kNone: return "";
    case HealthReason::kNoSonar: return "초음파 끊김";
    case HealthReason::kMismatch: return "지도와 안 맞음";
    case HealthReason::kJump: return "고침이 너무 큼";
  }
  return "";
}

// 맞추기 한 번의 결과 (노드가 채움)
struct HealthTick {
  double t = 0.0;              // s (노드 시계)
  bool sonar_fresh = true;     // 벽 맞추기 토픽 중 하나라도 stale_s 안에 옴
  int min_hits = 8;            // wall.min_hits
  int collected = 0;           // 맞추기에 넣은 메아리 (모자라 안 돌렸으면 그 수)
  int used = 0;                // 맞추기가 쓴 메아리
  double rms0 = 0.0, rms = 0.0;
  double dx = 0.0, dy = 0.0, dyaw = 0.0;   // 적용하면 실제로 옮길 양 (blend 곱한 뒤)
};

struct HealthVerdict {
  bool apply = false;    // 이번 고침을 적용하나
  bool changed = false;  // 물러남 ↔ 고침 상태가 이번에 바뀌었나 (로그용)
};

class WallHealth {
 public:
  explicit WallHealth(const HealthParams& p = {}) : p_(p) {}

  void reset() {
    fallback_ = false;
    reason_ = HealthReason::kNone;
    bad_ = good_ = 0;
    steps_.clear();
  }

  HealthVerdict update(const HealthTick& k) {
    const bool ran = k.collected >= k.min_hits;
    const bool accepted = ran && k.used >= k.min_hits && k.rms <= k.rms0;   // 예전 wall 의 적용 조건
    if (!p_.enabled) return {accepted, false};

    while (!steps_.empty() && k.t - steps_.front().t > p_.jump_window) steps_.pop_front();

    if (!k.sonar_fresh) return fall(HealthReason::kNoSonar);
    if (!ran) return {false, false};   // 벽이 가까이 없음 — 중립

    const bool bad = !accepted || k.used < p_.min_inlier_ratio * k.collected || k.rms > p_.max_rms;

    if (fallback_) {
      good_ = bad ? 0 : good_ + 1;
      if (good_ < p_.good_ticks) return {false, false};
      fallback_ = false;                // 돌아옴. 이번 틱은 적용하지 않고 다음부터 (사전 불확실성이 넓어진 채로 다시 시작)
      reason_ = HealthReason::kNone;
      bad_ = good_ = 0;
      steps_.clear();
      return {false, true};
    }

    if (bad) {
      if (++bad_ >= p_.bad_ticks) return fall(HealthReason::kMismatch);
      return {false, false};
    }
    bad_ = 0;

    double sx = k.dx, sy = k.dy, syaw = k.dyaw;
    for (const auto& s : steps_) {
      sx += s.dx;
      sy += s.dy;
      syaw += s.dyaw;
    }
    if (std::hypot(sx, sy) > p_.max_shift_xy || std::fabs(syaw) > p_.max_shift_yaw) return fall(HealthReason::kJump);
    steps_.push_back({k.t, k.dx, k.dy, k.dyaw});
    return {true, false};
  }

  bool fallback() const { return fallback_; }
  HealthReason reason() const { return reason_; }
  const HealthParams& params() const { return p_; }

 private:
  HealthVerdict fall(HealthReason why) {
    const bool changed = !fallback_;
    fallback_ = true;
    reason_ = why;
    bad_ = good_ = 0;
    steps_.clear();
    return {false, changed};
  }

  struct Step {
    double t, dx, dy, dyaw;
  };
  HealthParams p_;
  bool fallback_ = false;
  HealthReason reason_ = HealthReason::kNone;
  int bad_ = 0, good_ = 0;
  std::deque<Step> steps_;
};

}  // namespace limo_fire_navigation
