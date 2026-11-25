// 목표 자리로 가기의 끝 판정 (실물 노드 /explore/explorer 의 주행 목표 서버 NavigateToPose — "○○ 로 가" 도 이 서버로 감):
// 목표로 가기 → 닿으면 목표 방향으로 돌아 섬 → 끝, 못 가면 실패. 입력은 시각 · 지도 자세 · 아래층 상태(경로 없음), 출력은 sim::LowCmd 와 사건.
//
//  - 감: LowCmd{목표 칸, follow 1}. 목표에서 arrive_m 안이면 닿음 → 바라보기: LowCmd{−1, 1, face = 바라볼 칸} (아래층 hier_path.h path_idle_w 가 돎),
//    남은 각 < face_tol 이거나 face_timeout_s 넘으면 kArrived. 바라보기를 안 하면 바로 kArrived.
//  - 실패 (kFailed): stall_s 동안 목표에 stall_m 더 못 다가감 (막힘 · 돌기만 함) · 경로 없음이 nopath_s 이어짐. 뒤로 물러나지 않음.
//    경로 없음 시계는 경로가 생겨야만 0 으로 — 목표 칸 없이 쉬는 걸음(아래층이 포기한 뒤 다시 짜기 · 목표 쪽 바라보기, hold = true)은 세지도 되돌리지도 않음
//    (2026-11-26: 아래층이 4 s 마다 포기하고 노드가 다시 짜는 사이 시계가 늘 0 으로 돌아가, 경로 없는 목표에서 서서 15 s(진척 없음)를 기다렸음 — goto_check)
#pragma once
#include <algorithm>
#include <cmath>

#include "env.h"        // sim::EnvState
#include "low_task.h"   // sim::LowCmd

namespace tsk {

struct Params {
  float arrive_m = 0.4f;        // 목표 닿음 (m) — 노드 nav_arrive_m
  float arrive_far_m = 1.0f;    // 아래층 경로가 끝났으면(목표가 막혀 계획기가 둘레 허용 칸으로 바꿈) 이 안이면 닿음으로 (m)
  float face_tol = 0.15f;       // 바라보기 끝 남은 각 (rad) — env.yaml action.path.face_tol 과 같게
  float face_timeout_s = 5.f;   // 바라보기 시간 한도 (s)
  float stall_s = 10.f;         // 이 동안
  float stall_m = 0.3f;         // 이만큼 더 못 다가가면 실패 (m)
  float nopath_s = 3.f;         // 경로 없음이 이만큼 이어지면 실패 (s)
  // 받아들이는 띠 (주행 목표 — 구석 붙기, 2026-11-21): band_s > 0 이면 arrive_m 안(또는 경로 끝 arrive_far_m 안)에 들어와도 바로 끝내지 않고 더 다가가다가
  // reach_m 안이거나 · 아래층이 경로 끝에 닿았거나(at_end) · band_s 동안 band_gain_m 더 못 가까워지면 끝 (Nav2 goal checker + RPP approach scaling 꼴 —
  // 허용 반경은 "서는 곳"이 아니라 "받아들이는 곳"). 0 = 옛 동작 (들어오는 순간 끝)
  float band_s = 0.f;
  float band_gain_m = 0.01f;
  float reach_m = 0.05f;
};

enum Ev : int { kNone = 0, kArrived = 1, kFailed = 2 };

class Goto {
 public:
  explicit Goto(const Params& p = Params()) : p_(p) {}
  const Params& params() const { return p_; }
  // 목표 (gx, gy) 로. face 면 닿은 뒤 (fx, fy) 쪽으로 돎
  void start(float gx, float gy, bool face, float fx, float fy, double t) {
    on_ = true; facing_ = false;
    gx_ = gx; gy_ = gy; face_ = face; fx_ = fx; fy_ = fy;
    best_ = 1e9f; t_best_ = t; t_nopath_ = -1; nopath_acc_ = 0.0;
    band_ = false; band_best_ = 1e9f; t_band_ = t;
  }
  void cancel() { on_ = false; facing_ = false; }
  bool active() const { return on_; }
  bool facing() const { return on_ && facing_; }
  float gx() const { return gx_; }
  float gy() const { return gy_; }
  const char* why() const { return why_; }
  // 경로 없음으로 센 시간 (s — 진행 알림)
  double nopath_for(double t) const { return t_nopath_ >= 0 ? t - t_nopath_ : nopath_acc_; }
  // no_path: 아래층이 목표 칸은 받았는데 경로 점이 0 (못 짬) · at_end: 아래층 경로 끝에 닿음 (계획기가 고른 마지막 점 — path_end() )
  Ev step(double t, float rx, float ry, float rth, bool no_path, bool at_end = false, bool hold = false) {
    if (!on_) return kNone;
    if (facing_) {
      const float err = std::remainder(std::atan2(fy_ - ry, fx_ - rx) - rth, 6.2831853f);
      if (std::fabs(err) < p_.face_tol || t - t_face_ > p_.face_timeout_s) { on_ = facing_ = false; why_ = "도착"; return kArrived; }
      return kNone;
    }
    const float d = std::hypot(gx_ - rx, gy_ - ry);
    if (p_.band_s > 0.f && (band_ || d <= p_.arrive_m || (at_end && d <= p_.arrive_far_m))) {   // 받아들이는 띠: 더 다가가다 멈춘 뒤 끝
      if (!band_) { band_ = true; band_best_ = d; t_band_ = t; }
      if (d < band_best_ - p_.band_gain_m) { band_best_ = d; t_band_ = t; }
      if (!(d <= p_.reach_m || at_end || t - t_band_ > p_.band_s)) return kNone;
    }
    if (band_ || d <= p_.arrive_m || (at_end && d <= p_.arrive_far_m)) {
      if (!face_) { on_ = false; why_ = "도착"; return kArrived; }
      facing_ = true;
      t_face_ = t;
      return kNone;
    }
    if (d < best_ - p_.stall_m) { best_ = d; t_best_ = t; }
    if (t - t_best_ > p_.stall_s) { on_ = false; why_ = "목표에 더 못 다가감"; return kFailed; }
    if (no_path) {
      if (t_nopath_ < 0) t_nopath_ = t - nopath_acc_;   // 쉬기 전까지 쌓인 몫을 이어 셈
      if (t - t_nopath_ > p_.nopath_s) { on_ = false; why_ = "지도에서 목표까지 경로 없음"; return kFailed; }
    } else if (hold) {
      if (t_nopath_ >= 0) { nopath_acc_ = t - t_nopath_; t_nopath_ = -1; }   // 쉬는 동안: 쌓인 몫은 남김
    } else {
      t_nopath_ = -1;
      nopath_acc_ = 0.0;
    }
    return kNone;
  }
  // 아래층 명령 (cell(x, y) = 탐사 지도 칸, 창 밖 −1)
  template <class Cell>
  sim::LowCmd cmd(Cell cell) const {
    sim::LowCmd c{-1, 1};
    if (!on_) return c;
    if (facing_) c.face = cell(fx_, fy_);
    else c.target = cell(gx_, gy_);
    return c;
  }

 private:
  Params p_;
  bool on_ = false, facing_ = false, face_ = false;
  float gx_ = 0, gy_ = 0, fx_ = 0, fy_ = 0, best_ = 1e9f, band_best_ = 1e9f;
  double t_best_ = 0, t_nopath_ = -1, t_face_ = 0, t_band_ = 0, nopath_acc_ = 0.0;
  bool band_ = false;
  const char* why_ = "";
};

// 아래층 경로 끝에 닿음: 경로 점이 있고 로봇이 마지막 점에서 tol 안 (지도 창 원점 ox oy, 칸 res — EnvState::wp 는 창 칸)
inline bool path_end(const sim::EnvState& e, float ox, float oy, float res, float tol) {
  if (e.p_n <= 0) return false;
  const float lx = ox + ((float)e.wp[2 * (e.p_n - 1)] + 0.5f) * res, ly = oy + ((float)e.wp[2 * (e.p_n - 1) + 1] + 0.5f) * res;
  return std::hypot(lx - (e.x + e.ex), ly - (e.y + e.ey)) <= tol;
}

}  // namespace tsk
