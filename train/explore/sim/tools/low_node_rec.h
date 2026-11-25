// 실물 합친 탐사 노드 녹화 꼴 (limo_fire_explore explorer record:= · 시뮬 room_run --rec 가 쓰고, low_explore_replay · node_stats 가 읽는다):
// RobotEnv 가 받은 입력을 부른 차례대로 + 그때 낸 명령. 노드 차례를 그대로 다시 돌려 위층 결정·명령이 같은지 본다.
//
// 판 14 (2026-11-26 —): 판 13 과 같고 EnvCfg 끝(cam_slope 뒤)에 곧은 구간 칸 (path_seg_far · path_seg_max · path_seg_w). 판 13 이하는 그 칸에 0 (= 옛 규칙).
// 판 13 (2026-11-25): 판 12 와 같고 EnvCfg 끝(wlim 뒤)에 '탐사 빠르게' 칸들 (lp_trk … cam_slope — env.h EnvCfg 끝 절). 판 12 이하는 그 칸들에 0 (= 옛 동작)을 끼워 읽는다.
// 판 12 (2026-11-25): 판 11 과 같고 EnvHostCfg 의 EnvCfg 끝에 wlim (섀시 바퀴 한도 WheelLimit — drive.h "돌 때"). 판 11 이하는 그 칸에 0 (= 한도 끔)을 끼워 읽는다.
//   DriveModel 의 돌 때 표는 자리 · 크기가 그대로고 뜻만 바뀜 (판 11 이하: 명령 ω 몫 turn_gain → 판 12: 몸통 ω / 바퀴 ω turn_slip — 추종기 · 지역 계획기 식은 같음).
// 판 11 (2026-11-24): 판 10 과 같고 EnvCfg 끝에 con_cam_age (깊이 닿음은 최근 표시만). 판 10 이하는 그 칸에 0 (= 옛 동작).
// 판 10 (2026-11-21 — 11-24): 판 9 와 같고 lp 가 7 차 꼴(LpCfg — 추적 칸), EnvCfg 끝에 cam_low_h · cam_low_range. 판 9 이하는 lp 를 이름대로 옮기고 새 칸 0.
// 판 9 (2026-11-20 —): 판 8 과 같고 EnvHostCfg 에 EnvCfg::rec_nobk · imm_rot · rec_abort(막힘 처리 — 물러나기 없음·막히면 회전·목표 버림) ·
//   spin_free · spin_v(제자리 회전 대신 달리며 돎) · rough_wait('대충 다 앎' 끝 기다림) 칸 (lp 뒤). 판 8 이하는 그 칸들에 0 (= 물러남 · 회전 없음 · 버림 없음 ·
//   제자리 회전 · close_idle_s — 그때 동작)을 끼워 읽는다.
// 판 8 (2026-11-19 — 11-20): 판 7 과 같고 EnvHostCfg 에 EnvCfg::lp(아래층 지역 계획기 설정 LpCfg) 칸. 판 7 이하는 그 칸에 0 (= 끔 — 그때 동작)을 끼워 읽는다.
// 판 7 (2026-11-19): 판 6 과 같고 EnvHostCfg 에 EnvCfg::rec_win(복구 막힘 판정 창, 걸음) 칸. 판 6 이하는 그 칸에 0 (= 결정 주기 — 그때 동작)을 끼워 읽는다.
// 판 6 (2026-11-18 — 11-19): 판 5 와 같고 EnvHostCfg 에서 EnvCfg::finish_declare(위층 끝 선언 — 그만둠) · max_delay(관측 지연) · n_dir · n_dist · dist · goal_margin
//   (목표점 행동) 칸이 빠짐 — 그만둔 RL 관측·옛 실험 길을 지우며. 옛 판(1~5)은 판 5 꼴로 맞춘 뒤 그 자리(kV5Gone)를 빼 읽는다 (그 칸들은 다시 돌리기에 안 쓰임).
// 판 5 (2026-11-17): 판 4 와 같고 EnvHostCfg 에 EnvCfg::face_tol·face_w_min(LowCmd::face 로 돌아 서기) 칸. 판 4 이하는 그 칸에 0 (그때는 face 를 안 씀).
// 판 4 (2026-11-17): 판 3 과 같고 EnvHostCfg 에 EnvCfg::cam_lw·cam_lh(깊이 층 전용 격자) 칸, 사건 'L' (층 전용 깊이 바이트 cam_lw × cam_lh — 'D' 바로 뒤, 격자가 있을 때만).
//   판 3 · 2 · 1 은 그 칸에 0 (= 층은 관측 깊이 그대로, 그때 동작)을 끼워 읽는다.
// 판 3 (2026-11-17): 판 2 와 같고 EnvHostCfg 에 EnvCfg::cam_every(깊이 층 걸음마다 갱신) 칸이 더해짐. 판 2 녹화는 그 칸에 0 (= 그때 동작)을 끼워 읽는다.
// 판 2 (2026-11-17): 머리 = 매직 "LOWN" · 판 번호 2 · 구조체 크기(EnvHostCfg · Proprio · Window) · EnvHostCfg 바이트. 그 뒤 사건(한 바이트 종류 + 몸):
//   'R' 리셋 (x0 y0 th0 · Proprio · fov · Window)   'S' 걸음 (Proprio · 빔 수 · 거리 · 세기 수 · 세기 · angle_min angle_increment time_increment x y th w n_rev scan_time)
//   'D' 깊이 바이트 (DEPTH_SIZE)   'A' 낸 명령 v w · 그때 아래층 목적지 (세계 x y, 없으면 NaN — 다시 돌릴 때 목표를 견주려고 남김)
//   — 읽는 쪽은 여기서 set_slot · low_prepare · low_act 를 부르고 견줌
//   EnvHostCfg 를 바이트 그대로 담으므로 그 구조체를 바꾸면 판 번호를 올리고, 옛 판을 새 구조체로 옮기는 길을 Reader 에 더한다.
// 판 1 (— 2026-11-17, 판 번호 칸 없음 — 머리 둘째 칸이 EnvHostCfg 크기): 그만둔 아래층 정책 관측 'O' · 정책 목표 'G' 사건과 'A' 의 정책 출력 3 칸이 더 있다.
//   Reader 가 읽으며 건너뛰고, EnvHostCfg 는 그때 판(e5a7c74 의 1852 바이트 꼴)에서 지운 칸 자리를 빼 옮긴다 (아래 kV1Gone).
//   그보다 옛 판 1 (깊이 늦음 칸 · 달리며 돌 때 ω 몫 칸이 없던 것)도 그 칸에 0 을 넣어 읽는다. 판 1 을 그때 코드로 읽으려면 커밋 e5a7c74.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "limo_fire_explore/robot_env.h"

namespace lowrec {
constexpr int32_t kMagic = 0x4E574F4C;   // "LOWN"
constexpr int32_t kVersion = 14;
// 판 5 꼴 EnvHostCfg (1616 바이트) — 판 6 에서 지운 칸 [시작, 끝) 바이트: finish_declare · max_delay … goal_margin. 나머지는 차례·크기 그대로라 이 자리만 빼면 지금 구조체
constexpr size_t kV5Size = 1616;
constexpr std::pair<size_t, size_t> kV5Gone[] = {{788, 792}, {868, 900}};
// 판 3 · 4 · 5 에서 더한 칸 (판 5 꼴 안 자리, 바이트 — 그때 offsetof 로 잰 값) — 옛 판은 이 자리에 0 을 끼움
constexpr size_t kV3Off = 1588, kV3Len = sizeof(int32_t);       // EnvCfg::cam_every
constexpr size_t kV4Off = 1592, kV4Len = 2 * sizeof(int32_t);   // EnvCfg::cam_lw · cam_lh
constexpr size_t kV5Off = 44, kV5Len = 2 * sizeof(float);       // EnvCfg::face_tol · face_w_min
constexpr size_t kV4Size = kV5Size - kV5Len;
constexpr size_t kV3Size = kV4Size - kV4Len;
constexpr size_t kV2Size = kV3Size - kV3Len;
constexpr size_t v5_kept() {
  size_t n = kV5Size;
  for (const auto& g : kV5Gone) n -= g.second - g.first;
  return n;
}
// 판 6 꼴 = 판 5 꼴에서 kV5Gone 을 뺀 것. 판 7 에서 더한 칸 (판 7 꼴 안 자리 = 그 칸의 offsetof — 앞 칸들은 판 6 과 같은 자리)
constexpr size_t kV6Size = v5_kept();
constexpr size_t kV7Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, rec_win), kV7Len = sizeof(int32_t);   // EnvCfg::rec_win
constexpr size_t kV7Size = kV6Size + kV7Len;
// 판 8 에서 더한 칸 (판 8 꼴 안 자리 = offsetof — EnvCfg 끝에 붙여 앞 칸들은 판 7 과 같은 자리)
// 판 8 · 9 꼴 LpCfg (2026-11-21 7 차 전 — 판 10 에서 center_min 을 빼고 추적 칸을 더함). 판 9 → 10 은 이름이 같은 칸을 옮기고 새 칸은 0 (추적 끔과 같음)
struct LpCfgV9 {
  int32_t on, n_steps, k_switch, block_steps, rot_on, bumper_scaled, mon_real_w, n_v, n_k1, n_k2;
  float v[sim::kLpV], k1[sim::kLpK1], k2[sim::kLpK2];
  int32_t ring, ppl;
  float ppl_r, ppl_hard_t, ppl_vmin, ppl_vmax, w_ppl, ring_range, slow_dist, slow_min, lag_mix, center_min, margin, r_soft, fwd_off;
  float w_prog, w_v, w_dev, dev_free, w_head, w_clr, w_hys, w_rot, w_flip;
};
static_assert(sizeof(LpCfgV9) == 264, "판 9 LpCfg 꼴");
constexpr size_t kV8Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, lp), kV8Len = sizeof(LpCfgV9);   // EnvCfg::lp (판 8 · 9 꼴)
constexpr size_t kV8Size = kV7Size + kV8Len;
// 판 9 에서 더한 칸 (lp 바로 뒤 — 판 9 꼴 안 자리 kV8Off + kV8Len, 앞 칸들은 판 8 과 같은 자리)
constexpr size_t kV9Off = kV8Off + kV8Len, kV9Len = 6 * sizeof(int32_t);   // EnvCfg::rec_nobk · imm_rot · rec_abort · spin_free · spin_v · rough_wait
constexpr size_t kV9Size = kV8Size + kV9Len;
// 판 10: lp 가 지금 꼴(sizeof(LpCfg)), EnvCfg 끝(rough_wait 뒤)에 cam_low_h · cam_low_range
constexpr size_t kV10Lp = sizeof(sim::LpCfg), kV10Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, cam_low_h), kV10Len = 2 * sizeof(float);
static_assert(offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, rec_nobk) == kV8Off + kV10Lp, "판 9 칸은 lp 바로 뒤");
static_assert(kV10Off == kV8Off + kV10Lp + kV9Len, "판 10 칸은 rough_wait 바로 뒤");
constexpr size_t kV10Size = kV9Size - kV8Len + kV10Lp + kV10Len;
// 판 11: EnvCfg 끝(cam_low_range 뒤)에 con_cam_age (깊이 닿음은 최근 표시만 — 0 = 옛 동작)
constexpr size_t kV11Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, con_cam_age), kV11Len = sizeof(int32_t);
static_assert(kV11Off == kV10Off + kV10Len, "판 11 칸은 cam_low_range 바로 뒤");
constexpr size_t kV11Size = kV10Size + kV11Len;
// 판 12: EnvCfg 끝(con_cam_age 뒤)에 wlim (섀시 바퀴 한도 — 0 = 끔). 판 11 이하의 DriveModel 돌 때 표(n_ts·ts_v·ts_g 자리)는 옛 turn_gain 표(명령 ω 몫)라
//   추종기 · 지역 계획기가 그때처럼 ω 명령 = v κ / 몫 으로 굴림 (같은 식 — drive.h turn_slip)
constexpr size_t kV12Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, wlim), kV12Len = sizeof(sim::WheelLimit);
static_assert(kV12Off == kV11Off + kV11Len, "판 12 칸은 con_cam_age 바로 뒤");
constexpr size_t kV12Size = kV11Size + kV12Len;
// 판 13: EnvCfg 끝(wlim 뒤)에 '탐사 빠르게' 칸들 (lp_trk 부터 EnvCfg 끝까지 — 모두 0 = 옛 동작)
constexpr size_t kV13Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, lp_trk), kV13Len = offsetof(sim::EnvCfg, path_seg_far) - offsetof(sim::EnvCfg, lp_trk);
static_assert(kV13Off == kV12Off + kV12Len, "판 13 칸은 wlim 바로 뒤");
constexpr size_t kV13Size = kV12Size + kV13Len;
// 판 14: EnvCfg 끝(cam_slope 뒤)에 곧은 구간 칸들 (path_seg_far 부터 EnvCfg 끝까지 — 모두 0 = 옛 규칙)
constexpr size_t kV14Off = offsetof(sim::EnvHostCfg, cfg) + offsetof(sim::EnvCfg, path_seg_far), kV14Len = sizeof(sim::EnvCfg) - offsetof(sim::EnvCfg, path_seg_far);
static_assert(kV14Off == kV13Off + kV13Len, "판 14 칸은 cam_slope 바로 뒤");
constexpr size_t kCfgEnd = kV14Off + kV14Len;   // EnvHostCfg 안 EnvCfg 끝 (그 뒤 칸은 판마다 같음)
static_assert(kV13Size + kV14Len == sizeof(sim::EnvHostCfg),
              "EnvHostCfg 가 바뀜 — 녹화 판 번호(kVersion)를 올리고 옛 판을 새 구조체로 옮기는 길을 Reader 에 더할 것");
using Window = limo_fire_explore::RobotEnv::Window;
// 'A' 사건의 아래층 목적지: 0 없음 · 1 세계 좌표 (x, y) · 2 판 1 녹화 — 지도 자세 기준 (x = 거리 m, y = 방향 rad, 그 걸음 지도 자세에서 셈)
struct Goal { int kind = 0; float x = 0.f, y = 0.f; };

class Writer {
 public:
  Writer(const std::string& path, const sim::EnvHostCfg& hc) : f_(std::fopen(path.c_str(), "wb")) {
    if (!f_) throw std::runtime_error("녹화 파일을 못 엶: " + path);
    const int32_t hd[5] = {kMagic, kVersion, (int32_t)sizeof(sim::EnvHostCfg), (int32_t)sizeof(limo_fire_explore::Proprio), (int32_t)sizeof(Window)};
    w(hd, sizeof(hd));
    w(&hc, sizeof(hc));
  }
  ~Writer() { if (f_) std::fclose(f_); }
  void reset(float x0, float y0, float th0, const limo_fire_explore::Proprio& p, float fov, const Window& win) {
    tag('R');
    const float a[3] = {x0, y0, th0};
    w(a, sizeof(a));
    w(&p, sizeof(p));
    w(&fov, 4);
    w(&win, sizeof(win));
  }
  void act(float v, float wv, float gx, float gy) {
    tag('A');
    const float a[4] = {v, wv, gx, gy};
    w(a, sizeof(a));
  }
  void step(const limo_fire_explore::Proprio& p, const limo_fire_explore::Scan& s) {
    tag('S');
    w(&p, sizeof(p));
    vec(s.ranges);
    vec(s.intensities);
    const float f[9] = {s.angle_min, s.angle_increment, s.time_increment, s.x, s.y, s.th, s.w, s.n_rev, s.scan_time};
    w(f, sizeof(f));
  }
  void depth(const uint8_t* d) { tag('D'); w(d, (size_t)mdp::obs::DEPTH_SIZE); }
  void layer(const uint8_t* d, size_t n) { tag('L'); w(d, n); }   // 깊이 층 전용 격자 (cam_lw × cam_lh, 'D' 바로 뒤)

 private:
  FILE* f_;
  void w(const void* p, size_t n) {
    if (n && std::fwrite(p, 1, n, f_) != n) throw std::runtime_error("녹화 쓰기 실패");
  }
  void tag(char c) { w(&c, 1); }
  void vec(const std::vector<float>& v) {
    const int32_t n = (int32_t)v.size();
    w(&n, 4);
    w(v.data(), 4 * v.size());
  }
};

// 판 1 의 EnvHostCfg (e5a7c74 꼴, 1852 바이트) 에서 지운 칸 [시작, 끝) 바이트 — 그만둔 아래층 RL 칸(gone_rl_*) · 커리큘럼 · 그래프 모드 ·
// 단독 과제의 목표 수 · 시간 · 사람 방위 칸. 나머지 칸은 차례·크기 그대로라 이 자리만 빼면 지금 구조체가 된다
constexpr int kV1Size = 1852;
constexpr std::pair<int, int> kV1Gone[] = {{796, 920}, {984, 1020}, {1708, 1780}, {1788, 1792}, {1796, 1800}, {1808, 1812}, {1816, 1824}, {1832, 1836}};
constexpr int v1_kept() {
  int n = kV1Size;
  for (const auto& g : kV1Gone) n -= g.second - g.first;
  return n;
}
// 판 2 꼴 안 자리 → 판 1 꼴(1852 바이트) 안 자리
constexpr size_t v1_off(size_t cur) {
  size_t o = cur;
  for (const auto& g : kV1Gone)
    if (o >= (size_t)g.first) o += (size_t)(g.second - g.first);
  return o;
}
static_assert(v1_kept() == (int)kV2Size, "판 1 → 판 2 꼴 자리 표가 어긋남");

class Reader {
 public:
  explicit Reader(const std::string& path) : f_(std::fopen(path.c_str(), "rb")) {
    if (!f_) throw std::runtime_error("녹화 파일을 못 엶: " + path);
    int32_t hd[2];
    r(hd, sizeof(hd));
    if (hd[0] != kMagic) throw std::runtime_error("녹화 머리가 아님");
    if (hd[1] >= 2 && hd[1] <= kVersion) {
      int32_t sz[3];
      r(sz, sizeof(sz));
      const size_t want = hd[1] == kVersion ? sizeof(sim::EnvHostCfg) : hd[1] == 13 ? kV13Size : hd[1] == 12 ? kV12Size : hd[1] == 11 ? kV11Size : hd[1] == 10 ? kV10Size : hd[1] == 9 ? kV9Size : hd[1] == 8 ? kV8Size : hd[1] == 7 ? kV7Size : hd[1] == 6 ? kV6Size : hd[1] == 5 ? kV5Size : hd[1] == 4 ? kV4Size : hd[1] == 3 ? kV3Size : kV2Size;
      if (sz[0] != (int32_t)want || sz[1] != (int32_t)sizeof(limo_fire_explore::Proprio) || sz[2] != (int32_t)sizeof(Window))
        throw std::runtime_error("구조체 크기가 녹화와 다름 (소스 판이 다름?)");
      version = hd[1];
      std::vector<uint8_t> raw(want);
      r(raw.data(), raw.size());
      from_old(raw.data(), version);
      return;
    }
    if (hd[1] < 100) throw std::runtime_error("모르는 녹화 판 " + std::to_string(hd[1]));
    read_v1(hd[1]);
  }
  ~Reader() { if (f_) std::fclose(f_); }
  sim::EnvHostCfg hc{};
  int version = kVersion;
  bool truncated = false;   // next() 가 건너뛰는 사건(판 1 'O' · 'G')에서 녹화가 끝남
  // 다음 사건 종류 'R' · 'S' · 'D' · 'L'(판 4) · 'A' (끝이면 0). 판 1 의 'O' · 'G' 는 건너뜀
  char next() {
    for (;;) {
      char c;
      if (std::fread(&c, 1, 1, f_) != 1) return 0;
      try {
        if (version == 1 && c == 'O') { read_v1_obs(); continue; }
        if (version == 1 && c == 'G') { skip(4); continue; }
      } catch (const std::runtime_error&) {   // 끝 사건이 잘림 (노드를 끌 때)
        truncated = true;
        return 0;
      }
      return c;
    }
  }
  void reset(float* xyz, limo_fire_explore::Proprio* p, float* fov, Window* win) {
    r(xyz, 12);
    r(p, sizeof(*p));
    r(fov, 4);
    r(win, sizeof(*win));
  }
  void act(float* v, float* wv, Goal* g) {
    if (version == 1) {
      skip(4 * 3);   // 그만둔 정책 출력 (v, ω, 선언 자리)
      r(v, 4);
      r(wv, 4);
      *g = goal1_;
      return;
    }
    float a[4];
    r(a, sizeof(a));
    *v = a[0];
    *wv = a[1];
    *g = a[2] == a[2] ? Goal{1, a[2], a[3]} : Goal{};
  }
  void step(limo_fire_explore::Proprio* p, limo_fire_explore::Scan* s) {
    r(p, sizeof(*p));
    vec(s->ranges);
    vec(s->intensities);
    float f[9];
    r(f, sizeof(f));
    s->angle_min = f[0];
    s->angle_increment = f[1];
    s->time_increment = f[2];
    s->x = f[3];
    s->y = f[4];
    s->th = f[5];
    s->w = f[6];
    s->n_rev = f[7];
    s->scan_time = f[8];
  }
  void depth(uint8_t* d) { r(d, (size_t)mdp::obs::DEPTH_SIZE); }
  size_t layer_n() const { return hc.cfg.cam_lw > 0 ? (size_t)sim::cam_npix(hc.cfg) : 0; }
  void layer(uint8_t* d) { r(d, layer_n()); }   // 'L' 사건 몸 (판 4)

 private:
  FILE* f_;
  int ni1_ = 0, n11_ = 0;   // 판 1: 'O' 사건의 그림 바이트 · 1D 칸 수
  Goal goal1_;              // 판 1: 마지막 'O' 의 목적지 (1D 칸 24 있음 · 11 거리 / 15 m · 12 sin · 13 cos — 그때 아래층 관측 꼴)
  void read_v1_obs() {
    skip((size_t)ni1_);
    std::vector<float> o((size_t)n11_);
    r(o.data(), 4 * o.size());
    goal1_ = n11_ > 24 && o[24] > 0.5f ? Goal{2, o[11] * 15.f, std::atan2(o[12], o[13])} : Goal{};
  }
  // 판 1 머리 (둘째 칸부터): EnvHostCfg 크기 · Proprio · Window 크기 · 그림 · 1D, 그 뒤 EnvHostCfg 바이트 (그때 크기)
  void read_v1(int32_t cfg_size) {
    version = 1;
    int32_t hd[4];
    r(hd, sizeof(hd));
    if (hd[0] != (int32_t)sizeof(limo_fire_explore::Proprio) || hd[1] != (int32_t)sizeof(Window)) throw std::runtime_error("구조체 크기가 녹화와 다름 (소스 판이 다름?)");
    ni1_ = hd[2];
    n11_ = hd[3];
    // 더 옛 판 1: 칸이 더해진 차례대로 (1852 바이트 꼴 안 자리, 바이트). 크기가 "1852 − 뒤에서 j 개 합" 이면 그 j 개 자리에 0 을 끼움 (0 = 그 기능 끔 = 그때 동작)
    //   1) 2a17a5a 깊이 영상 늦음 범위 DepthModel::lat_lo·lat_hi (8) — 1116 실물 녹화들   2) 구동 달리며 돌 때 ω 몫 DriveModel::n_ts·ts_v·ts_g (그때 이름 n_tg·tg_v·tg_g)
    //   자리는 판 2 꼴 안 (v1_off 가 판 2 꼴 → 판 1 꼴): DepthModel::lat_lo 1320 · DriveModel::n_ts 172 (판 5 꼴에서는 face_tol 8 바이트 뒤라 1328 · 180).
    //   7e550c9(판 5) ~ 2026-11-18 에는 여기에 판 5 꼴 자리(지금 구조체 offsetof)를 넣어 8 바이트 어긋났다 — 1116 녹화의 cam_x 가 0 · lat_hi 가 음수 등으로 읽혔음
    const std::pair<size_t, size_t> ins[2] = {{v1_off(1320), 8}, {v1_off(172), sizeof(int32_t) + 2 * sizeof(float) * sim::kTurnSlipPts}};
    int miss = -1;
    for (int j = 0, sum = 0; j <= 2; ++j) {
      if (cfg_size + sum == kV1Size) { miss = j; break; }
      if (j < 2) sum += (int)ins[1 - j].second;
    }
    if (miss < 0) throw std::runtime_error("녹화 판 1 의 EnvHostCfg 크기를 모름 (" + std::to_string(cfg_size) + ")");
    std::vector<uint8_t> raw((size_t)cfg_size), full(kV1Size, 0);
    r(raw.data(), raw.size());
    {   // 빠진 칸(뒤쪽 miss 개)을 0 으로 끼워 1852 바이트 꼴로
      std::vector<std::pair<size_t, size_t>> gaps(ins + 2 - miss, ins + 2);
      std::sort(gaps.begin(), gaps.end());
      size_t src = 0, at = 0;
      for (const auto& g : gaps) {
        std::memcpy(full.data() + at, raw.data() + src, g.first - at);
        src += g.first - at;
        at = g.first + g.second;
      }
      std::memcpy(full.data() + at, raw.data() + src, kV1Size - at);
    }
    std::vector<uint8_t> v2(kV2Size);   // 지운 칸 자리를 빼고 차례대로 → 판 2 꼴 → 판 3 칸 끼움
    uint8_t* dst = v2.data();
    size_t at = 0, out = 0;
    for (const auto& g : kV1Gone) {
      std::memcpy(dst + out, full.data() + at, (size_t)g.first - at);
      out += (size_t)g.first - at;
      at = (size_t)g.second;
    }
    std::memcpy(dst + out, full.data() + at, kV1Size - at);
    from_old(v2.data(), 2);
  }
  // 판 ver 꼴 EnvHostCfg 바이트 → 지금 구조체: 판 5 아래면 그 뒤 판에서 더한 칸 자리에 0 을 끼워 판 5 꼴로, 판 5 꼴이면 판 6 에서 지운 칸을 뺌
  void from_old(const uint8_t* src, int ver) {
    if (ver == kVersion) { std::memcpy(&hc, src, sizeof(hc)); return; }
    if (ver == 13) {   // 판 14 칸(곧은 구간) 자리에 0 = 옛 규칙
      uint8_t* d = reinterpret_cast<uint8_t*>(&hc);
      std::memset(d, 0, sizeof(hc));
      std::memcpy(d, src, kV14Off);
      std::memcpy(d + kCfgEnd, src + kV14Off, kV13Size - kV14Off);
      return;
    }
    if (ver == 12) {   // 판 13 칸(탐사 빠르게) · 판 14 칸 자리에 0 = 옛 동작
      uint8_t* d = reinterpret_cast<uint8_t*>(&hc);
      std::memset(d, 0, sizeof(hc));
      std::memcpy(d, src, kV13Off);
      std::memcpy(d + kCfgEnd, src + kV13Off, kV12Size - kV13Off);
      return;
    }
    if (ver == 11) {   // 판 12 칸(wlim) · 판 13 칸 자리에 0 = 바퀴 한도 끔 · 옛 동작
      uint8_t* d = reinterpret_cast<uint8_t*>(&hc);
      std::memset(d, 0, sizeof(hc));
      std::memcpy(d, src, kV12Off);
      std::memcpy(d + kCfgEnd, src + kV12Off, kV11Size - kV12Off);
      return;
    }
    if (ver == 10) {   // 판 11 칸(con_cam_age) · 판 12 칸(wlim) · 판 13 칸 자리에 0 = 옛 동작
      uint8_t* d = reinterpret_cast<uint8_t*>(&hc);
      std::memset(d, 0, sizeof(hc));
      std::memcpy(d, src, kV11Off);
      std::memcpy(d + kCfgEnd, src + kV11Off, kV10Size - kV11Off);
      return;
    }
    std::vector<uint8_t> v8(kV8Size, 0);
    if (ver == 8) {
      std::memcpy(v8.data(), src, kV8Size);
    } else {
      std::vector<uint8_t> v7(kV7Size, 0);
      if (ver == 7) {
        std::memcpy(v7.data(), src, kV7Size);
      } else {
        std::vector<uint8_t> v6(kV6Size, 0);
        if (ver == 6) std::memcpy(v6.data(), src, kV6Size);
        else from_v5(src, ver, v6.data());
        uint8_t* d = v7.data();   // 판 7 칸(rec_win) 자리에 0
        std::memcpy(d, v6.data(), kV7Off);
        std::memcpy(d + kV7Off + kV7Len, v6.data() + kV7Off, kV6Size - kV7Off);
      }
      uint8_t* d = v8.data();   // 판 8 칸(lp) 자리에 0 (= 지역 계획기 끔)
      std::memcpy(d, v7.data(), kV8Off);
      std::memcpy(d + kV8Off + kV8Len, v7.data() + kV8Off, kV7Size - kV8Off);
    }
    std::vector<uint8_t> v9(kV9Size, 0);
    if (ver == 9) {
      std::memcpy(v9.data(), src, kV9Size);
    } else {
      uint8_t* d = v9.data();   // 판 9 칸(rec_nobk … rough_wait) 자리에 0 — 옛 동작(물러남)
      std::memcpy(d, v8.data(), kV9Off);
      std::memset(d + kV9Off, 0, kV9Len);
      std::memcpy(d + kV9Off + kV9Len, v8.data() + kV9Off, kV8Size - kV9Off);
    }
    from_v9(v9.data());
  }
  // 판 9 꼴 바이트 → 지금 구조체: lp 를 이름대로 옮기고(새 칸 0 — 추적 끔), 판 10 칸(cam_low_h · cam_low_range) 0 = 옛 동작
  void from_v9(const uint8_t* src) {
    uint8_t* d = reinterpret_cast<uint8_t*>(&hc);
    std::memset(d, 0, sizeof(hc));
    std::memcpy(d, src, kV8Off);
    LpCfgV9 o;
    std::memcpy(&o, src + kV8Off, sizeof(o));
    sim::LpCfg& L = hc.cfg.lp;
    L.on = o.on; L.n_steps = o.n_steps; L.k_switch = o.k_switch; L.block_steps = o.block_steps; L.rot_on = o.rot_on; L.bumper_scaled = o.bumper_scaled;
    L.mon_real_w = o.mon_real_w; L.n_v = o.n_v; L.n_k1 = o.n_k1; L.n_k2 = o.n_k2;
    std::memcpy(L.v, o.v, sizeof(o.v)); std::memcpy(L.k1, o.k1, sizeof(o.k1)); std::memcpy(L.k2, o.k2, sizeof(o.k2));
    L.ring = o.ring; L.ppl = o.ppl; L.ppl_r = o.ppl_r; L.ppl_hard_t = o.ppl_hard_t; L.ppl_vmin = o.ppl_vmin; L.ppl_vmax = o.ppl_vmax; L.w_ppl = o.w_ppl;
    L.ring_range = o.ring_range; L.slow_dist = o.slow_dist; L.slow_min = o.slow_min; L.lag_mix = o.lag_mix; L.margin = o.margin; L.r_soft = o.r_soft;
    L.body_tol = 0.f;
    L.inside_dip = 0.f;
    L.turn_first = 0;
    L.hard_r = std::sqrt(hc.cfg.half_len * hc.cfg.half_len + hc.cfg.half_wid * hc.cfg.half_wid) + o.margin;   // 판 10 칸 (env_cfg.cpp 와 같은 식)
    L.fwd_off = o.fwd_off; L.w_prog = o.w_prog; L.w_v = o.w_v; L.w_dev = o.w_dev; L.dev_free = o.dev_free; L.w_head = o.w_head; L.w_clr = o.w_clr;
    L.w_hys = o.w_hys; L.w_rot = o.w_rot; L.w_flip = o.w_flip;
    std::memcpy(d + kV8Off + kV10Lp, src + kV9Off, kV9Len);
    std::memcpy(d + kCfgEnd, src + kV9Off + kV9Len, kV9Size - kV9Off - kV9Len);   // 판 10 ~ 14 칸은 0
  }
  // 판 ver(≤ 5) 꼴 → 판 6 꼴 바이트 (d, kV6Size)
  void from_v5(const uint8_t* src, int ver, uint8_t* d) {
    std::vector<uint8_t> v5(kV5Size, 0);
    {
      std::vector<std::pair<size_t, size_t>> gaps;
      if (ver < 3) gaps.emplace_back(kV3Off, kV3Len);
      if (ver < 4) gaps.emplace_back(kV4Off, kV4Len);
      if (ver < 5) gaps.emplace_back(kV5Off, kV5Len);
      std::sort(gaps.begin(), gaps.end());
      size_t at = 0, from = 0;
      for (const auto& g : gaps) {
        std::memcpy(v5.data() + at, src + from, g.first - at);
        from += g.first - at;
        at = g.first + g.second;   // 그 칸은 0 그대로
      }
      std::memcpy(v5.data() + at, src + from, kV5Size - at);
    }
    size_t at = 0, out = 0;
    for (const auto& g : kV5Gone) {
      std::memcpy(d + out, v5.data() + at, g.first - at);
      out += g.first - at;
      at = g.second;
    }
    std::memcpy(d + out, v5.data() + at, kV5Size - at);
  }
  void skip(size_t n) {
    if (n && std::fseek(f_, (long)n, SEEK_CUR) != 0) throw std::runtime_error("녹화가 짧음");
  }
  void r(void* p, size_t n) {
    if (n && std::fread(p, 1, n, f_) != n) throw std::runtime_error("녹화가 짧음");
  }
  void vec(std::vector<float>& v) {
    int32_t n;
    r(&n, 4);
    if (n < 0 || n > (1 << 20)) throw std::runtime_error("녹화 빔 수");
    v.resize((size_t)n);
    r(v.data(), 4 * (size_t)n);
  }
};
}  // namespace lowrec
