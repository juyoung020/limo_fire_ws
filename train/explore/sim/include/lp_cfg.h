// 아래층 지역 계획기 설정 (include/local_planner.h · env.yaml action.path.local_planner). EnvCfg::lp 에 담김 — 호스트·장치 공용 평범한 구조체.
// on = 0 이면 지역 계획기를 안 씀 (옛 RPP 추종기 그대로, 비트 같음).
#pragma once
#include <cstdint>

namespace sim {

constexpr int kLpV = 8;     // 목표 속도 마디 상한
constexpr int kLpK1 = 16;   // 앞 곡률 마디 상한
constexpr int kLpK2 = 8;    // 뒤 곡률 마디 상한
constexpr int kLpN = 40;    // 지평 걸음 상한
constexpr int kLpOff = 7;   // 경로 따라가기 궤적의 앞 점 옆 틈새 상한 (EnvCfg::lp_trk_off)

struct LpCfg {
  int32_t on;            // 1 = path_step_a 가 RPP 추종기 대신 지역 계획기 (도착·목표 없음·경로 없음은 추종기 그대로)
  int32_t n_steps;       // 지평 걸음 수 (행동 주기 0.1 s 단위)
  int32_t k_switch;      // 앞 곡률 → 뒤 곡률 바꾸는 걸음
  int32_t block_steps;   // 가장 좋은 궤적도 이 걸음 안에 부딪히면 막힘 (기존 충돌 검사 막힘 가지 — 물러나기·복구)
  int32_t rot_on;        // 1 = 제자리 회전 궤적 둘도 묶음에 넣음
  int32_t bumper_scaled; // 1 = 앞 범퍼 정지 문턱(safety_dist, 1 m/s 정지 거리 기준)을 지금 명령 v / path_v 배로
  int32_t mon_real_w;    // 1 = collision_monitor 가 굴리는 (v, ω) 를 섀시가 실제로 내는 값 (drive.h 바퀴 한도 · 돌 때 미끄러짐) 으로
  int32_t n_v, n_k1, n_k2;
  float v[kLpV], k1[kLpK1], k2[kLpK2];   // 목표 속도 (m/s) · 곡률 (1/m)
  int32_t ring;          // 1 = 직전 라이다 장들(0.1~0.4 s 전)도 거리 장에 (뒤 사각)
  int32_t ppl;           // 1 = 움직이는 것(사람) 추적·등속 예측: 지금 라이다·깊이 열 점(로봇 지도 막힘 칸 밖)을 군집으로 묶어 중심을 등속 칼만 필터로 추적 (lp_track)
  float ppl_r, ppl_hard_t, ppl_vmin, ppl_vmax, w_ppl;   // 예측 중심까지 로봇 가운데 틈 하한 (m) · 그 안이면 충돌로 보는 시간 (s, 넘으면 비용) · 움직임 문턱·상한 (m/s) · 비용 무게
  int32_t ppl_hold;      // 1 = 추적한 사람이 있으면 "그 자리 섬" 궤적도 묶음에 (사람 길에서 비켜 선 뒤 기다림 — 서 있는 자리가 예측 길 위면 그 궤적이 충돌)
  // 군집·추적 (lp_track): 점 사이 trk_gap 안이면 한 군집, 군집 폭 ≤ trk_wmax, 센서에서 trk_range 안 점만. 연결: 예측 중심 ↔ 군집 중심 trk_gate 안 가까운 짝부터.
  // 칼만: 가속 잡음 trk_q ((m/s²)²) · 측정 잡음 trk_r (m, 군집 중심 흔들림) · 처음 속도 분산 trk_v0 ((m/s)²), trk_hits 번 맞으면 믿음, trk_miss 걸음 못 맞으면 지움
  // 움직임으로 믿는 조건: 처음 잡힌 자리에서 trk_travel 넘게 옮김 (지도에 없는 멈춘 물체는 보는 쪽이 바뀌면 군집 중심이 물체 크기 안에서만 흔들림)
  float trk_gap, trk_wmax, trk_range, trk_gate, trk_q, trk_r, trk_v0, trk_travel;
  int32_t trk_hits, trk_miss;
  // 10 차: 다리 짝 (leg_tracker / Leigh 외 2015 의 다리 둘 → 사람 하나): 폭 ≤ trk_leg_w 인 군집 둘의 중심이 trk_pair 안이면 두 중심의 가운데를 한 측정으로
  // (걷는 사람은 디딘 다리가 멈춰 보이고 흔드는 다리만 움직여 다리마다 추적하면 속도가 0 ↔ 1 m/s 로 갈림). trk_pair 0 = 끔 (시뮬 탐사 기본 — 실물 노드 주행 목표만 켬)
  float trk_pair, trk_leg_w;
  // 10 차: 사람 비켜나기 — 그 자리에 서 있어도 hard_time 안에 예측 사람이 ppl_r 안으로 오면(사람 길 위에 섬), 그 안 예측 거리를 서 있을 때보다 ppl_esc 넘게 늘리는
  // 궤적은 충돌로 안 봄 (정지 물체의 "이미 안이면 멀어지는 걸음은 됨" 과 같은 꼴 — 섬 · 멈춤이 사람 길 위에서 사람을 기다리던 것). 0 = 끔 (시뮬 탐사 기본)
  int32_t ppl_escape;
  float ppl_esc;
  // 10 차: 안에서 기준 붙들기 — 단단한 반지름 안일 때 "처음보다 inside_dip 넘게 줄면 충돌" 의 처음을 든 때로 붙듦 (걸음마다 지금을 처음으로 잡으면 걸음마다 조금씩
  // 더 들어가는 것이 허용돼 벽 끝으로 기어 들어가 닿았음 — Webots 10 차 L10d_r6 막다른 칸 벽 끝). 0 = 끔 (시뮬 탐사 기본 — 실물 노드 주행 목표만 켬)
  int32_t inside_anchor;
  float ring_range;      // 그 장들에서 이 거리(센서에서 m) 안 점만
  float slow_dist, slow_min;   // 막힘 곁 감속: 가운데 틈 < slow_dist 면 목표 속도 ≤ max(slow_min, path_v · 틈 / slow_dist). slow_dist 0 = 끔
  float lag_mix;         // 몸통 속도 = lag_mix · 새 명령 + (1 − lag_mix) · 지난 몸통 (한 걸음 늦게 적용 — 섀시 지연 60–80 ms + 1 차)
  int32_t turn_first;    // 1 = 당근 쪽이 rotate_to_heading_min_angle 넘게 벗어나면 제자리 회전 먼저 (RPP 꼴 — 회전 덧비용을 앞으로 가는 궤적에)
  float body_tol;        // 이미 단단한 반지름 안일 때: 몸통 둘레 틈이 이 안에서 줄어드는 걸음만 충돌 (m)
  float inside_dip;      // 그때 가운데 ↔ 막힘 거리가 지금보다 이만큼 넘게 줄면 충돌 (m — 돌아 빠져나오는 호의 잠깐 줄어듦만 허용)
  float hard_r;          // 단단한 반지름 (호스트가 셈 = 몸통 외접원 + margin, env_cfg.cpp)
  float margin;          // 단단한 충돌: 로봇 가운데 ↔ 막힘 표면 < 몸통 외접원 + margin — 어느 자세든 제자리에서 돌 수 있는 곳에만 섬
  float r_soft;          // 틈 비용 거리 (m, 단단한 반지름 위로 더)
  float fwd_off;         // 거리 장 창 가운데를 로봇 앞으로 미는 거리 (m)
  float w_prog, w_v, w_dev, dev_free, w_head, w_clr, w_hys, w_rot, w_flip;
};

// 추적한 움직이는 것 (local_planner.h lp_track — EnvState::trk). hit 0 = 빈 칸. 칼만 공분산은 x · y 축이 같은 꼴이라 한 벌 (p0 위치 · p1 섞임 · p2 속도)
constexpr int kTrk = 8;
struct LpTracks {
  float x[kTrk], y[kTrk], vx[kTrk], vy[kTrk], p0[kTrk], p1[kTrk], p2[kTrk], x0[kTrk], y0[kTrk];   // x0 · y0: 처음 잡힌 자리
  int32_t hit[kTrk], miss[kTrk];
};

}  // namespace sim
