// 섀시 구동 모델 (실물 LIMO 녹화로 맞춤, tools/motion_check · config/env.yaml drive). 호스트·장치 공용.
//   명령(v, ω) → 지연(delay 걸음) → 바퀴 속도 = (1 − slow) · 빠른 갈래 + slow · 느린 갈래, 각 갈래는 모터 가속 한도 안에서
//   1 차로 따라감(시간상수 tau · tau_slow) — 실물은 명령을 받으면 0.04 s 에 목표의 ~87 % 까지 튀고 나머지를 0.2 s 에 걸쳐 채운다.
//   줄일 때(목표 크기가 지금보다 작거나 부호가 반대)는 느린 갈래가 tau_slow_down 으로 — 실물은 멈출 때 꼬리 없이 바로 선다
//   → 몸통 속도는 바퀴 속도 / slip 를 1 차(Floor.tau)로, 바닥 마찰이 허락하는 가속(Floor.trac)까지만 따라감
// 세게 가속하면 바퀴가 몸통보다 앞서 헛돌고(바퀴 ω / 자이로 > 1), 일정해지면 따라잡는다 (사무실 바닥 실측: 명령으로
// 일정하게 돌면 0.99, 가속 중 1.08, 리모컨으로 세게 돌면 1.1~1.5). 섀시 오도메트리(/odom)는 바퀴 속도를 낸다.
// 리모컨 녹화를 맞출 때는 스틱 값을 목표 속도로 바꾸는 표(rc_*)도 쓴다 — 정책은 /cmd_vel 로 바로 목표 속도를 준다.
//
// 돌 때 (2026-11-25, 실물 1124 탐사 녹화 — analysis/real_limo.md "바퀴 한도 · 돌 때 미끄러짐"). 4 륜 차동(미끄럼 조향)이라 곧게 가는 것이 가장 빠르다:
//   바퀴 한도 (WheelLimit): 펌웨어는 명령을 왼·오른 바퀴 선속도 v ∓ k ω (k 0.2 m) 로 나누고 바퀴는 낼 수 있는 속도까지만 낸다. 돌 때(바퀴 차가 큼)는
//     옆으로 끌리는 바퀴의 저항으로 한도가 정격 속도(0.92 m/s — 데이터시트 정격 200 rpm × 반지름 0.045 m = 0.94)로 내려와, 빠르게 달리며 큰 ω 를 주면
//     바깥 바퀴가 잘려 v 도 ω 도 명령보다 작다 (명령 0.85 m/s · 2.74 rad/s → 0.61 · 1.54). 곡률 κ 로 돌 수 있는 속도 ≤ 한도 / (1 + k |κ|).
//   돌 때 미끄러짐 (turn_slip): 달리며 돌면 몸통 ω (자이로) 가 바퀴 오도메트리 ω 의 0.88 배 (제자리 회전은 1.00).
// 옛 turn_gain 표(명령 ω 에 |v| 마다 몫 — 1 m/s 에서 0.10)는 배터리 9 V 녹화의 바퀴 포화를 몫으로 맞춘 것이라 뺐다: 그 몫으로 명령 ω 를 키운 지역 계획기가
// 실물에서 의도한 곡률의 1.5 ~ 3.8 배(명령 v 0.65 m/s 위)로 꺾어 지그재그로 다녔다.
#pragma once
#include "detmath.h"

namespace sim {

constexpr int kDelayMax = 16;   // 지연 최대 (dt 걸음)
constexpr int kRcPoints = 6;    // 스틱 |값| 0, 0.2, …, 1.0

constexpr int kTurnSlipPts = 8;
struct DriveModel {
  int delay_v, delay_w;        // dt 걸음
  float tau_v, tau_w;          // 빠른 갈래 1 차 시간상수 (s), 0 이면 가속 한도만
  float slow_v, slow_w;        // 느린 갈래 몫 (0 이면 한 갈래)
  float tau_slow_v, tau_slow_w;   // 느린 갈래 시간상수 (s)
  float tau_slow_down_v, tau_slow_down_w;   // 느린 갈래가 줄어들 때 시간상수 (s, 멈춤·감속)
  float acc_v, acc_w;          // 가속 한도 (m/s², rad/s²)
  float v_max, w_max;          // 바퀴 최고 속도
  float rc_v[kRcPoints], rc_w[kRcPoints];   // 리모컨 스틱 |값| → 목표 속도 (부호는 스틱을 따름)
  // 달리며 돌 때 미끄러짐 (config/env.yaml drive.turn_slip): 몸통 ω / 바퀴 ω — 지금 바퀴 |v| 마디 ts_v 에서 몫 ts_g (사이 선형, 끝 밖은 끝 값). n_ts 0 이면 끔(늘 1)
  int32_t n_ts;
  float ts_v[kTurnSlipPts], ts_g[kTurnSlipPts];
};

// 바퀴 한도 (config/env.yaml drive.wheel_limit — 머리말 "돌 때"). k 0 이면 끔
struct WheelLimit {
  float k;          // 바퀴 기하 (m): 왼·오른 바퀴 선속도 = v ∓ k ω (mdp/observations.h kWheelK 와 같은 값)
  float straight;   // 곧게 갈 때 바퀴 한도 (m/s)
  float turn;       // 돌 때 바퀴 한도 (m/s) — 왼·오른 바퀴 차가 diff 넘을 때
  float diff;       // 그 바퀴 차 (m/s). 0 ~ diff 는 straight → turn 선형
};

// 바닥 재질 (config/env.yaml floors): 일정할 때 바퀴 / 몸통 비, 몸통이 낼 수 있는 가속 (마찰)
struct Floor {
  float slip_v, slip_w;
  float trac_v, trac_w;        // m/s², rad/s²
  float tau_v, tau_w;          // s
};

struct DriveState {
  float buf_v[kDelayMax], buf_w[kDelayMax];
  int head;
  float wv, ww;                // 바퀴 속도 (오도메트리가 내는 값)
  float fv, fw, sv, sw;        // 빠른·느린 갈래
  float bv, bw;                // 몸통 속도
  // 옆 방향 (메카넘 vy) — 정상 메카넘 가정: 앞뒤(v) 와 같은 응답, 몸 vy = 바퀴 vy / 바닥 비. 실물 1104 녹화는 vy 명령에 몸이 앞뒤로 새서
  // (바퀴 확인 필요) 맞추지 않음 — analysis/real_limo.md 구동 절
  float buf_vy[kDelayMax];
  float wvy, fvy, svy, bvy;
};

DEV void drive_reset(DriveState& s) {
  for (int i = 0; i < kDelayMax; ++i) { s.buf_v[i] = 0.f; s.buf_w[i] = 0.f; s.buf_vy[i] = 0.f; }
  s.head = 0;
  s.wv = s.ww = s.bv = s.bw = s.fv = s.fw = s.sv = s.sw = 0.f;
  s.wvy = s.fvy = s.svy = s.bvy = 0.f;
}

// 리모컨 스틱 → 목표 속도 (표 사이 선형)
DEV float rc_target(const float* table, float stick) {
  const float a = dm::minf(1.f, dm::absf(stick)) * (float)(kRcPoints - 1);
  int i = (int)a;
  if (i >= kRcPoints - 1) i = kRcPoints - 2;
  const float f = a - (float)i;
  const float v = table[i] + f * (table[i + 1] - table[i]);
  return stick < 0.f ? -v : v;
}

DEV float follow(float cur, float target, float tau, float acc, float dt) {
  float d = tau > 0.f ? (target - cur) * (dt / (tau + dt)) : (target - cur);
  const float lim = acc * dt;
  d = d > lim ? lim : (d < -lim ? -lim : d);
  return cur + d;
}

// 느린 갈래 시간상수: 줄어들 때(지금과 부호가 반대거나 목표 크기가 더 작음)는 down
DEV float slow_tau(float cur, float target, float up, float down) {
  return (cur > 0.f && target < cur) || (cur < 0.f && target > cur) ? down : up;
}

// 한 걸음: 명령을 넣고 바퀴 속도를 갱신, 몸통은 바닥 마찰 한도 안에서 바퀴를 따라감
// 옆 방향 한 걸음 (drive_step 보다 먼저 부른다 — 같은 head 칸을 씀). 앞뒤 v 와 같은 지연·시간상수·가속 한도·바닥 비 (잠정 📏)
DEV float drive_lat(const DriveModel& m, DriveState& s, float cmd_vy, float dt, const Floor& f) {
  s.buf_vy[s.head] = dm::maxf(-m.v_max, dm::minf(m.v_max, cmd_vy));
  const int kv = (s.head - m.delay_v + kDelayMax) % kDelayMax;
  s.fvy = follow(s.fvy, s.buf_vy[kv], m.tau_v, m.acc_v, dt);
  s.svy = follow(s.svy, s.buf_vy[kv], slow_tau(s.svy, s.buf_vy[kv], m.tau_slow_v, m.tau_slow_down_v), m.acc_v, dt);
  s.wvy = (1.f - m.slow_v) * s.fvy + m.slow_v * s.svy;
  s.bvy = follow(s.bvy, s.wvy / f.slip_v, f.tau_v, f.trac_v, dt);
  return s.bvy;
}

// 달리며 돌 때 몸통 ω / 바퀴 ω (바퀴 |v| 에서)
DEV float turn_slip(const DriveModel& m, float wv) {
  if (m.n_ts <= 0) return 1.f;
  const float a = dm::absf(wv);
  if (a <= m.ts_v[0]) return m.ts_g[0];
  for (int i = 1; i < m.n_ts; ++i)
    if (a <= m.ts_v[i]) return m.ts_g[i - 1] + (a - m.ts_v[i - 1]) / (m.ts_v[i] - m.ts_v[i - 1]) * (m.ts_g[i] - m.ts_g[i - 1]);
  return m.ts_g[m.n_ts - 1];
}
// 바퀴 차 d (m/s) 일 때 바퀴 한도
DEV float wheel_cap(const WheelLimit& l, float d) {
  const float t = l.diff > 0.f ? dm::minf(1.f, dm::absf(d) / l.diff) : 1.f;
  return l.straight - (l.straight - l.turn) * t;
}
// 목표 (v, ω) → 바퀴 한도로 자른 (v, ω): 왼·오른 바퀴를 따로 자름 (잘린 쪽만 느려져 v 도 ω 도 명령보다 작음 — 실물 1124)
DEV void wheel_limit(const WheelLimit& l, float* v, float* w) {
  if (!(l.k > 0.f)) return;
  float a = *v - l.k * *w, b = *v + l.k * *w;
  const float cap = wheel_cap(l, b - a);
  a = dm::maxf(-cap, dm::minf(cap, a));
  b = dm::maxf(-cap, dm::minf(cap, b));
  *v = 0.5f * (a + b);
  *w = (b - a) / (2.f * l.k);
}
// 바퀴 곡률 |κ| (1/m) 를 바퀴가 안 잘리고 낼 수 있는 가장 빠른 v: 바깥 바퀴 v (1 + k κ) ≤ 한도(바퀴 차 2 k v κ). 끄면 큰 값
DEV float wheel_vmax(const WheelLimit& l, float kap) {
  if (!(l.k > 0.f)) return 1e9f;
  const float ak = dm::absf(kap), o = 1.f + l.k * ak;
  if (!(l.diff > 0.f)) return l.turn / o;
  const float v1 = l.straight / (o + (l.straight - l.turn) * 2.f * l.k * ak / l.diff);
  return 2.f * l.k * v1 * ak <= l.diff ? v1 : l.turn / o;
}
DEV void drive_step(const DriveModel& m, const WheelLimit& wl, DriveState& s, float cmd_v, float cmd_w, float dt, const Floor& f, float* body_v,
                    float* body_w) {
  s.buf_v[s.head] = dm::maxf(-m.v_max, dm::minf(m.v_max, cmd_v));
  s.buf_w[s.head] = dm::maxf(-m.w_max, dm::minf(m.w_max, cmd_w));
  const int kv = (s.head - m.delay_v + kDelayMax) % kDelayMax, kw = (s.head - m.delay_w + kDelayMax) % kDelayMax;
  s.head = (s.head + 1) % kDelayMax;
  float tv = s.buf_v[kv], tw = s.buf_w[kw];
  wheel_limit(wl, &tv, &tw);   // 바퀴 한도: 빠르게 달리며 크게 돌면 바깥 바퀴가 잘려 v 가 줄고 ω 도 명령보다 작음 (바퀴 오도메트리도 같이 — 실물 1124)
  s.fv = follow(s.fv, tv, m.tau_v, m.acc_v, dt);
  s.fw = follow(s.fw, tw, m.tau_w, m.acc_w, dt);
  s.sv = follow(s.sv, tv, slow_tau(s.sv, tv, m.tau_slow_v, m.tau_slow_down_v), m.acc_v, dt);
  s.sw = follow(s.sw, tw, slow_tau(s.sw, tw, m.tau_slow_w, m.tau_slow_down_w), m.acc_w, dt);
  s.wv = (1.f - m.slow_v) * s.fv + m.slow_v * s.sv;
  s.ww = (1.f - m.slow_w) * s.fw + m.slow_w * s.sw;
  s.bv = follow(s.bv, s.wv / f.slip_v, f.tau_v, f.trac_v, dt);
  s.bw = follow(s.bw, s.ww * turn_slip(m, s.wv) / f.slip_w, f.tau_w, f.trac_w, dt);   // 달리며 돌면 몸통이 바퀴보다 덜 돎 (바퀴가 옆으로 끌림)
  *body_v = s.bv;
  *body_w = s.bw;
}

}  // namespace sim
