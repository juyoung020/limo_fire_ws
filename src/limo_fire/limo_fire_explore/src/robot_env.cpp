// 실물 쪽 탐사 환경 — robot_env.h 설명
#include "limo_fire_explore/robot_env.h"

#include "cam_floor.h"

#include <cmath>
#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace limo_fire_explore {

RobotEnv::RobotEnv(const sim::EnvHostCfg& hc) {
  keep_.use_cache = true;   // 걸음 사이 프론티어 칸 판정 기억 (set_frontier_cache)
  b_.cfg = hc.cfg;
  sim::EnvCfg& c = b_.cfg;
  base_cp_ = c.cam_cp;
  base_sp_ = c.cam_sp;
  base_z_ = c.cam_z;
  c.action_mode = sim::kActPath;   // 계층형 (후보·경로 계획)
  // 합친 탐사 (scripts/combine_run.cpp 와 같게): 아래층 걸음 길 · 목표는 호스트(위층) · 탐사 판 끝 규칙 · 정체는 막힘 신호만.
  // 닫힘을 라이다 지도만으로 하려면 부르는 쪽이 low_explore 2 로 줌 (env.h EnvCfg::low_explore)
  const int close_lidar = hc.cfg.low_explore == 2 ? 2 : 1;
  c.low_stat = c.low_task = c.low_rl = 1;
  c.low_explore = close_lidar;
  const int n = c.size * c.size;
  const int nf = c.size * sim::fmap_row(c);
  // 맵: 정답 격자 없음 (0 — 덮음·벽·바닥 칸 없음). 지도 창 = size × size 칸 전부
  grid_.assign((size_t)n, 0);
  m_.grid = grid_.data();
  m_.gw = m_.gh = c.size;
  m_.n_wall = m_.n_floor = 1;   // 덮음 분모 (실물엔 정답 벽이 없어 덮음은 0 — 보상·덮음 칸은 안 씀)
  m_.spawn = nullptr;
  m_.clear = nullptr;
  m_.n_spawn = 0;
  b_.maps = &m_;
  b_.n_maps = 1;
  b_.n_env = 1;
  lmap_.assign((size_t)n, sim::kUnknown);
  marks_.assign((size_t)n / 4, 0u);
  trail_.assign((size_t)2 * nf, 0u);
  depth_.assign((size_t)mdp::obs::DEPTH_SIZE, 0);
  ring_.assign((size_t)sim::kLidarRing * mdp::obs::LIDAR_BINS, 0.f);
  done_buf_.assign(1, 0);
  ep_.assign(1, sim::EpInfo{});
  cand_.assign((size_t)mdp::hier::K, -1);
  cand_cur_.assign(1, 0);
  b_.lmap = lmap_.data();
  b_.marks = marks_.data();
  b_.trail = trail_.data();
  b_.depth = depth_.data();
  b_.lidar_ring = ring_.data();
  b_.done = done_buf_.data();
  b_.ep = ep_.data();
  b_.cand = cand_.data();
  b_.cand_cur = cand_cur_.data();
  if (c.cam_on) {   // 깊이 카메라 장애물 층 (후보 찾기가 계획기와 같은 막힘으로 봄 — obs_ref.h reach_obs sb.cam)
    cvox_.assign((size_t)n, 0);
    cpts_.assign((size_t)mdp::obs::DEPTH_W * 2, 3e38f);
    b_.cvox = cvox_.data();
    b_.cpts = cpts_.data();
    if (c.con_cam_age > 0) { cseen_.assign((size_t)n, 0); b_.cseen = cseen_.data(); }   // 깊이 닿음은 최근 표시만 (contact.h)
    if (layer_n() > 0) { cldep_.assign((size_t)layer_n(), 0); b_.cldep = cldep_.data(); }   // 층 전용 깊이 (set_layer_depth)
  }
  // 아래층 걸음 길 (env_host.cpp 가 cfg.low_rl 일 때 잡는 칸)
  lowrl_.assign(1, sim::LowRl{});
  sim::lowrl_clear(lowrl_[0]);
  lowrl_[0].stall = 0;
  lowrl_[0].stall_tgt = -1;
  lowcmd_.assign(1, sim::LowCmd{-1, 0});
  lowep_.assign(1, sim::LowEp{});
  b_.lowrl = lowrl_.data();
  b_.lowcmd = lowcmd_.data();
  b_.low = lowep_.data();
  // GPU 전용 칸은 없음 (CPU 참조판과 같음)
  b_.fmap = nullptr;
  b_.rbits = nullptr;
  b_.scratch = nullptr;
}

void RobotEnv::reset(float x0, float y0, float th0, const Proprio& p0, float fov, const Window* win, bool keep_map) {
  const sim::EnvCfg& c = b_.cfg;
  if (keep_map && !win) throw std::runtime_error("RobotEnv::reset: keep_map 은 지금 창(win)과 같이");
  // 지도 창: 시작점 가운데 (시뮬은 맵 격자가 창 안 어디든 — 창 크기 같음)
  if (win) {
    if (win->gw > c.size || win->gh > c.size) throw std::runtime_error("RobotEnv::reset: 창이 지도 크기보다 큼");
    m_.ox = win->ox;
    m_.oy = win->oy;
    m_.gw = win->gw;
    m_.gh = win->gh;
  } else {
    m_.ox = x0 - 0.5f * (float)c.size * c.res;
    m_.oy = y0 - 0.5f * (float)c.size * c.res;
    m_.gw = m_.gh = c.size;
  }
  const int kb[4] = {e_.kb_x0, e_.kb_y0, e_.kb_x1, e_.kb_y1};   // keep_map: 건드린 범위 (계획 · 프론티어 요약이 이 안만 봄)
  if (!keep_map) {
    for (int tid = 0; tid < sim::kThreads; ++tid) sim::reset_map(b_, 0, tid);
  } else {   // 칸 판정 기억(프론티어)은 판 상태와 함께 처음부터 다시 셈 (값은 같음)
    keep_.valid = false;
    const int every = keep_.cache.check_every;
    keep_.cache = mdp::FrontierCache{};
    keep_.cache.check_every = every;
  }
  // 상태: 시뮬 reset_state 중 관측·판 끝에 쓰는 칸만 (무작위 뽑기 — 맵·바닥·오차·사람 — 는 실물에 없음)
  std::memset(&e_, 0, sizeof(e_));
  e_.map = 0;
  e_.x = e_.x0 = x0;
  e_.y = e_.y0 = y0;
  e_.th = e_.th0 = th0;
  e_.kb_x0 = e_.kb_y0 = 1 << 30;
  e_.kb_x1 = e_.kb_y1 = -1;
  if (keep_map) { e_.kb_x0 = kb[0]; e_.kb_y0 = kb[1]; e_.kb_x1 = kb[2]; e_.kb_y1 = kb[3]; }
  e_.t95_step = -1;
  e_.goal_cell = -1;
  e_.p_slot = -1;
  for (int i = 0; i < sim::kRecBl; ++i) { e_.p_bl_cell[i] = -1; e_.p_bl_until[i] = 0; }
  e_.people.n = 0;
  e_.people.near_d = 1e9f;
  e_.noise.fov = fov;   // 첫 장 전 trail_mark 시야 (장마다 /scan 값으로)
  e_.noise.scan_time = 0.1f;
  e_.drive.wv = p0.wheel_v;
  e_.drive.wvy = p0.wheel_vy;
  e_.drive.ww = p0.wheel_w;
  e_.gyro = p0.gyro_z;
  for (int i = 0; i < 7; ++i) e_.imu.out[i] = p0.imu[i];
  done_ = 0;
  sh_ = sim::Shared{};
  sim::lowrl_clear(lowrl_[0]);   // 시뮬 판 시작: lowrl_clear (막힘 신호는 그대로) · 목표 없음
  lowcmd_[0] = sim::LowCmd{-1, 0};
  obs();
}

void RobotEnv::step(const Proprio& p, const Scan& s) {
  const sim::EnvCfg& c = b_.cfg;
  // 1. 행동 자리: 명령·직전 행동은 low_act 가 정했음 (시뮬 apply_action 계층형 가지)
  e_.collided = 0;
  e_.done = 0;
  e_.people.hit_person = 0;
  // 2. 물리 자리: 실물 감각 (시뮬 physics_step 이 쓰는 칸)
  e_.drive.wv = p.wheel_v;
  e_.drive.wvy = p.wheel_vy;
  e_.drive.ww = p.wheel_w;
  e_.gyro = p.gyro_z;
  for (int i = 0; i < 7; ++i) e_.imu.out[i] = p.imu[i];
  e_.x = s.x;
  e_.y = s.y;
  e_.th = s.th;
  e_.w = s.w;
  e_.v = p.wheel_v;
  e_.tick += c.substeps;
  // 라이다 장 (시뮬 step_env: scan_begin → 빔 → scan_apply → known_box)
  const int nb = (int)s.ranges.size();
  if (!(s.angle_increment > 0.f) || nb < 2) throw std::runtime_error("RobotEnv::step: 라이다 각 간격·빔 수");
  e_.noise.fov = -2.f * s.angle_min;   // 빔 j 각도 = −fov/2 + j·inc (ROS angle_min + j·angle_increment)
  if (s.n_rev > 0) {   // 시뮬 장을 그대로 넣을 때 (low_explore_check · room_run) — 한 바퀴 점 수·한 바퀴 시간 그대로
    sh_.scan.n_rev = s.n_rev;
    e_.noise.scan_time = s.scan_time;
  } else {
    sh_.scan.n_rev = sim::kTwoPi / s.angle_increment;   // 시뮬 inc = kTwoPi / n_rev 의 거꿀
    e_.noise.scan_time = s.time_increment * (float)sh_.scan.n_rev;   // 빔 시각 j · scan_time / n_rev ≈ j · time_increment
  }
  sim::scan_begin_map(c, e_, s.w, sh_);
  sh_.inc = s.angle_increment;
  sh_.n_beams = nb;
  for (int j = 0; j < nb; ++j) {
    float r = s.ranges[j];
    if (!(r > 0.f) || std::isinf(r)) r = 0.f;   // 빠짐 (드라이버 0 · inf · nan) — scan_beam_map 이 버림
    const float it = j < (int)s.intensities.size() ? s.intensities[j] : 0.f;
    sim::scan_beam_map(b_, e_, 0, sh_, j, r, it, nullptr);
  }
  const sim::ApplyCount a = sim::scan_apply(b_, e_, 0, sh_, 0, 1, nullptr);
  sim::known_box(b_, e_, sh_);
  // 3. 판 끝·진행 (시뮬 step_env 끝과 같은 차례)
  sim::map_progress(e_, a.occ, a.fresh);
  sim::sense_step(b_, e_, 0, sh_);   // 간격·닿음 (센서 — 시뮬 contact.h 와 같은 함수)
  sim::finish_step(b_, e_, 0, a.wall, a.floor, a.known, a.fresh);
  done_ = e_.done;
  sim::ring_advance(e_);
  for (int tid = 0; tid < sim::kThreads; ++tid) sim::push_bins(b_, e_, 0, sh_, tid);
  obs();
}

void RobotEnv::obs() {
  sim::Shared sh{};
  sim::write_obs(b_, e_, 0, sh, false, obs_hier_, &keep_);   // 깊이는 set_depth 가 (실물 영상)
}

void RobotEnv::set_depth(const uint8_t* d) {
  std::memcpy(mdp::obsgen::depth_out(b_, 0), d, (size_t)mdp::obs::DEPTH_SIZE);
}

void RobotEnv::depth_from_image(const uint16_t* mm, int w, int h, int step_px, float fx, float fy, float cx, float cy, uint8_t* out) const {
  const sim::DepthModel& DM = b_.cfg.depth;
  const sim::DepthSpec& D = DM.spec;
  for (int i = 0; i < mdp::obs::DEPTH_SIZE; ++i) {
    float u, v;
    mdp::obsgen::depth_uv(DM, i, &u, &v);
    if (!sim::depth_valid(D, u, v)) { out[i] = 0; continue; }   // 시뮬과 같은 유효 영역 (정렬 켬: 위 20 행·왼 6 열 늘 0)
    // 시뮬 픽셀 광선 (1, −(u−cx)/fx, −(v−cy)/fy) → 실물 카메라 픽셀
    const float ru = cx + (u - D.cx) * (fx / D.fx), rv = cy + (v - D.cy) * (fy / D.fy);
    const int pu = (int)std::floor(ru + 0.5f), pv = (int)std::floor(rv + 0.5f);
    if (pu < 0 || pv < 0 || pu >= w || pv >= h) { out[i] = 0; continue; }
    const uint16_t z = mm[(size_t)pv * step_px + pu];
    out[i] = mdp::obsgen::depth_u8(DM, z == 0 ? 0.f : (float)z * 0.001f);
  }
}

void RobotEnv::set_layer_depth(const uint8_t* d) {
  if (!cldep_.empty()) std::memcpy(cldep_.data(), d, cldep_.size());
}

void RobotEnv::layer_from_image(const uint16_t* mm, int w, int h, int step_px, float fx, float fy, float cx, float cy, uint8_t* out) const {
  const sim::DepthModel& DM = b_.cfg.depth;
  const sim::DepthSpec& D = DM.spec;
  for (int i = 0, n = layer_n(); i < n; ++i) {
    float u, v;
    sim::cam_uv(b_.cfg, i, &u, &v);
    if (!sim::depth_valid(D, u, v)) { out[i] = 0; continue; }
    const float ru = cx + (u - D.cx) * (fx / D.fx), rv = cy + (v - D.cy) * (fy / D.fy);
    const int pu = (int)std::floor(ru + 0.5f), pv = (int)std::floor(rv + 0.5f);
    if (pu < 0 || pv < 0 || pu >= w || pv >= h) { out[i] = 0; continue; }
    const uint16_t z = mm[(size_t)pv * step_px + pu];
    out[i] = mdp::obsgen::depth_u8(DM, z == 0 ? 0.f : (float)z * 0.001f);
  }
}

bool RobotEnv::cell_xy(int cell, float* x, float* y) const {
  if (cell < 0) return false;
  *x = m_.ox + ((float)(cell % m_.gw) + 0.5f) * b_.cfg.res;
  *y = m_.oy + ((float)(cell / m_.gw) + 0.5f) * b_.cfg.res;
  return true;
}

void RobotEnv::set_cmd(const sim::LowCmd& cmd) {
  lowcmd_[0] = cmd;   // 시뮬 Env::set_low_cmd 와 같음 (LowRl 은 안 건드림 — 새 목표면 lowrl_due 가 tgt_seen 으로 계획 차례를 앞당김)
}

void RobotEnv::low_act(float* v, float* w) {
  // 시뮬 step_env 첫머리 + apply_action 계층형 가지 (env.h): collided 0 → lowrl_begin → 추종기 (목표 없으면 제자리 회전, 속도 다듬기·충돌 감시까지 같은 함수)
  e_.collided = 0;
  sim::lowrl_begin(b_, e_, 0);
  sim::PathStep ps;
  sim::lp_track(b_, e_, 0);   // = sim::path_step_a 의 앞쪽 — 그 뒤 추적 거름(9 차)을 끼우고 뒤쪽
  vet_tracks();
  sim::path_step_a_follow(b_, e_, 0, nullptr, ps);
  const bool imm = ps.want_imm && sim::path_imminent(b_, e_, 0, ps.vc, ps.wc, ps.cd);
  sim::path_step_b(b_, e_, 0, imm, nullptr, ps);
  sim::path_step_c(b_, e_, 0, sim::path_monitor_scale(b_, e_, 0, ps.v, ps.w), ps);
  *v = e_.cmd_v;
  *w = e_.cmd_w;
}

void RobotEnv::hold() {
  e_.collided = 0;
  sim::lowrl_begin(b_, e_, 0);
  e_.cmd_v = e_.cmd_vy = e_.cmd_w = 0.f;
}

void RobotEnv::set_floor_track(bool on, float max_dev, float max_dz, float max_rms, int min_pts) {
  floor_on_ = on;
  floor_dev_ = max_dev;
  floor_dz_ = max_dz;
  floor_rms_ = max_rms;
  floor_min_ = min_pts;
  if (!on) { b_.cfg.cam_cp = base_cp_; b_.cfg.cam_sp = base_sp_; b_.cfg.cam_z = base_z_; floor_.ok = 0; }
}

void RobotEnv::track_floor() {
  sim::EnvCfg& c = b_.cfg;
  c.cam_cp = base_cp_;   // 바닥 후보 점은 설정 값으로 고름 (높이 ±8 cm — 맞춤이 지난 맞춤을 따라 떠내려가지 않게)
  c.cam_sp = base_sp_;
  c.cam_z = base_z_;
  floor_.ok = 0;
  ++floor_.n_try;
  sim::FloorFit ff(mdp::obs::DEPTH_SIZE);
  ff.add(c, mdp::obsgen::depth_out(b_, 0));
  const double p0 = std::atan2((double)base_sp_, (double)base_cp_);
  const sim::FloorFit::Res r = ff.fit(c, p0 - floor_dev_, p0 + floor_dev_, floor_min_);
  if (!r.ok || r.rms > floor_rms_ || std::fabs(r.pitch - p0) >= floor_dev_ - 1e-4 || std::fabs(r.h - base_z_) > floor_dz_) return;   // 찾는 범위 끝에 붙음 = 못 믿음
  c.cam_cp = (float)std::cos(r.pitch);
  c.cam_sp = (float)std::sin(r.pitch);
  c.cam_z = (float)r.h;
  floor_.ok = 1;
  floor_.pitch = (float)r.pitch;
  floor_.h = (float)r.h;
  floor_.rms = (float)r.rms;
  floor_.n = r.n;
  ++floor_.n_ok;
}

void RobotEnv::low_prepare() {
  if (floor_on_ && (sim::lowrl_cam_due(b_, e_, 0) || sim::lowrl_due(b_, e_, 0))) track_floor();   // 이번 장 바닥으로 숙임 · 높이 (깊이 층 갱신 앞)
  // 시뮬 env_ref.cpp low_prepare_env 와 같은 차례: 계획 차례면 깊이 카메라 층 · 경로 계획(행동 칸 = set_slot — 위층이 고른 후보 번호, fuel 이면 0, −1 목표 없음)
  cam_ran_ = sim::lowrl_cam_due(b_, e_, 0) || sim::lowrl_due(b_, e_, 0);
  if (sim::lowrl_cam_due(b_, e_, 0) || sim::lowrl_due(b_, e_, 0)) keep_.valid = false;   // 깊이 층이 바뀜 → 이 걸음 찾기 결과는 더 안 맞음
  if (sim::lowrl_cam_due(b_, e_, 0) && !sim::lowrl_due(b_, e_, 0)) sim::camlayer_ref(b_, e_, 0);   // cam_every: 계획 차례가 아닌 걸음에도 층만 (시뮬 low_prepare_env 와 같음)
  if (sim::lowrl_due(b_, e_, 0)) {
    sim::camlayer_ref(b_, e_, 0);
    sim::plan_ref(b_, e_, 0, sim::slot_of(b_, slot_));
    sim::lowrl_planned(b_, e_, 0);
  }
}

int RobotEnv::prime_map(const int8_t* occ, int w, int h, float res, float ox, float oy, int occ_thresh, int free_thresh, int16_t l_occ, int16_t l_free) {
  const sim::EnvCfg& c = b_.cfg;
  int n = 0;
  for (int cy = 0; cy < m_.gh; ++cy) {
    const float y = m_.oy + ((float)cy + 0.5f) * c.res;
    const int my = (int)std::floor((y - oy) / res);
    if (my < 0 || my >= h) continue;
    for (int cx = 0; cx < m_.gw; ++cx) {
      int16_t& L = lmap_[(size_t)cy * c.size + cx];
      if (L != sim::kUnknown) continue;
      const float x = m_.ox + ((float)cx + 0.5f) * c.res;
      const int mx = (int)std::floor((x - ox) / res);
      if (mx < 0 || mx >= w) continue;
      const int v = occ[(size_t)my * w + mx];
      if (v < 0) continue;
      if (v >= occ_thresh) L = l_occ;
      else if (v <= free_thresh) L = l_free;
      else continue;
      ++n;
      // 채운 칸도 "건드린 칸 범위"(kb — 계획 · 프론티어 요약이 이 안만 봄)에 넣음: 안 넣으면 라이다가 아직 못 본 방(가구에 가려 문 너머가 안 보이는 자리)의
      // 목표는 저장 지도가 있어도 경로 없음 (Webots 7 차 끼인 자세 재현 S3 — 소파 곁에서 출발, 문 너머 목표 둘이 경로 없음으로 실패)
      e_.kb_x0 = std::min(e_.kb_x0, cx);
      e_.kb_y0 = std::min(e_.kb_y0, cy);
      e_.kb_x1 = std::max(e_.kb_x1, cx);
      e_.kb_y1 = std::max(e_.kb_y1, cy);
    }
  }
  if (n > 0) {   // 칸 판정 기억(프론티어)은 바뀐 칸을 모르므로 처음부터 다시 (값은 같음 — 다시 셀 뿐)
    keep_.valid = false;
    const int every = keep_.cache.check_every;
    keep_.cache = mdp::FrontierCache{};
    keep_.cache.check_every = every;
  }
  return n;
}

void RobotEnv::set_wall_ring(const int8_t* occ, int w, int h, float res, float ox, float oy, int occ_thresh, float r) {
  const sim::EnvCfg& c = b_.cfg;
  if (r <= 0.f) { wall_ring_.clear(); return; }
  wall_ring_.assign((size_t)c.size * c.size, 0);
  const int k = (int)std::ceil(r / c.res);
  for (int cy = 0; cy < m_.gh; ++cy)
    for (int cx = 0; cx < m_.gw; ++cx) {
      const float x = m_.ox + ((float)cx + 0.5f) * c.res, y = m_.oy + ((float)cy + 0.5f) * c.res;
      const int mx = (int)std::floor((x - ox) / res), my = (int)std::floor((y - oy) / res);
      if (mx < 0 || my < 0 || mx >= w || my >= h || occ[(size_t)my * w + mx] < occ_thresh) continue;
      for (int dy = -k; dy <= k; ++dy)
        for (int dx = -k; dx <= k; ++dx) {
          const int u = cx + dx, v = cy + dy;
          if (u < 0 || v < 0 || u >= m_.gw || v >= m_.gh || (float)(dx * dx + dy * dy) * c.res * c.res > r * r) continue;
          wall_ring_[(size_t)v * c.size + u] = 1;
        }
    }
}

uint8_t RobotEnv::lidar_bits() const {
  // 라이다 면 높이(lidar_z)를 품은 높이 칸 비트 — 라이다가 보는 높이에 걸친 표시만 지움 칸들의 대상 (매달린 판 · 바닥 전선처럼 라이다 면 밖에만 있는 것은 안 지움)
  const int k = sim::cam_voxel(b_.cfg, b_.cfg.lidar_z);
  return k < 0 ? (uint8_t)0 : (uint8_t)(1u << k);
}

void RobotEnv::set_track_mask(const int8_t* occ, int w, int h, float res, float ox, float oy, int occ_thresh, int free_thresh, float margin, bool on) {
  if (!on || !occ) { b_.trk_mask = nullptr; return; }
  const sim::EnvCfg& c = b_.cfg;
  trk_mask_.assign((size_t)c.size * c.size, 0);
  const auto val = [&](int cx, int cy) -> int {   // 로봇 지도 칸 (cx, cy) 가운데가 든 /map 칸 값 (밖 −1)
    const float x = m_.ox + ((float)cx + 0.5f) * c.res, y = m_.oy + ((float)cy + 0.5f) * c.res;
    const int mx = (int)std::floor((x - ox) / res), my = (int)std::floor((y - oy) / res);
    return (mx < 0 || my < 0 || mx >= w || my >= h) ? -1 : occ[(size_t)my * w + mx];
  };
  // 빈 칸 표 → 막힘에서 margin 안 칸은 뺌 (자세 추정 오차만큼 가구 · 벽 점이 빈 칸에 떨어져 움직이는 것으로 잡히지 않게)
  std::vector<uint8_t> occ_cell((size_t)m_.gw * m_.gh, 0);
  for (int cy = 0; cy < m_.gh; ++cy)
    for (int cx = 0; cx < m_.gw; ++cx) occ_cell[(size_t)cy * m_.gw + cx] = val(cx, cy) >= occ_thresh ? 1 : 0;
  const int R = std::max(1, (int)std::ceil(margin / c.res));
  for (int cy = R; cy + R < m_.gh; ++cy)
    for (int cx = R; cx + R < m_.gw; ++cx) {
      const int v = val(cx, cy);
      bool ok = v >= 0 && v <= free_thresh;
      for (int dy = -R; dy <= R && ok; ++dy)
        for (int dx = -R; dx <= R && ok; ++dx)
          if ((float)(dx * dx + dy * dy) * c.res * c.res <= margin * margin + 1e-6f) ok = !occ_cell[(size_t)(cy + dy) * m_.gw + cx + dx];
      trk_mask_[(size_t)cy * c.size + cx] = ok ? 1 : 0;
      if (ok) tp_base_rect_.add(cx, cy);
    }
  trk_base_ = trk_mask_;
  trk_pers_.assign((size_t)c.size * c.size, 0.f);
  b_.trk_mask = trk_mask_.data();
  tp_full_ = true;   // 바탕이 통째로 바뀜 — 다음 update_track_persist 는 칸 전부
}

int RobotEnv::shift_local(double dx, double dy, double dth, float radius) {
  // 지도 틀 바뀜 Δ (옛 지도 좌표 → 새 지도 좌표, odom 에 붙은 점 기준): p' = R(dth) p + (dx, dy). 깊이 층 표시를 로봇 둘레 radius 안에서 옮겨 그림 (가까운 칸 값 — 칸 반 넘게
  // 옮길 때만 부르므로 흐려짐은 칸 하나 안), 사람 추적 자리 · 속도 · 기억도 같이. 로봇 지도(라이다)는 장마다 새로 보므로 그대로
  const sim::EnvCfg& c = b_.cfg;
  const double co = std::cos(dth), sn = std::sin(dth);
  const auto fwd = [&](double x, double y, double* ox, double* oy) { *ox = co * x - sn * y + dx; *oy = sn * x + co * y + dy; };
  int moved = 0;
  if (!cvox_.empty()) {
    const float px = e_.x + e_.ex, py = e_.y + e_.ey;
    const int R = (int)std::ceil(radius / c.res);
    int rcx, rcy;
    sim::cell_of(c, m_, px, py, &rcx, &rcy);
    const int x0 = std::max(0, rcx - R), x1 = std::min(m_.gw - 1, rcx + R), y0 = std::max(0, rcy - R), y1 = std::min(m_.gh - 1, rcy + R);
    if (x1 >= x0 && y1 >= y0) {
      const int W = x1 - x0 + 1, H = y1 - y0 + 1;
      shift_buf_.assign((size_t)W * H, 0);
      shift_seen_.assign(cseen_.empty() ? 0 : (size_t)W * H, 0);
      for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {   // 새 칸 가운데 ← 옛 자리 Δ⁻¹
          const double wx = m_.ox + (x + 0.5) * c.res - dx, wy = m_.oy + (y + 0.5) * c.res - dy;
          const double sx = co * wx + sn * wy, sy = -sn * wx + co * wy;
          const int ux = (int)std::floor((sx - m_.ox) / c.res), uy = (int)std::floor((sy - m_.oy) / c.res);
          uint8_t v = 0;
          uint16_t sv = 0;
          if (ux >= 0 && uy >= 0 && ux < m_.gw && uy < m_.gh) { v = cvox_[(size_t)uy * c.size + ux]; if (!cseen_.empty()) sv = cseen_[(size_t)uy * c.size + ux]; }
          shift_buf_[(size_t)(y - y0) * W + (x - x0)] = v;
          if (!shift_seen_.empty()) shift_seen_[(size_t)(y - y0) * W + (x - x0)] = sv;   // 표시 걸음도 같이 옮김
        }
      for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
          uint8_t& d = cvox_[(size_t)y * c.size + x];
          const uint8_t v = shift_buf_[(size_t)(y - y0) * W + (x - x0)];
          moved += d != v;
          d = v;
          if (!shift_seen_.empty()) cseen_[(size_t)y * c.size + x] = shift_seen_[(size_t)(y - y0) * W + (x - x0)];
        }
      keep_.valid = false;
    }
  }
  sim::LpTracks& T = e_.trk;
  for (int i = 0; i < sim::kTrk; ++i) {
    if (T.hit[i] <= 0) continue;
    double a, b;
    fwd(T.x[i], T.y[i], &a, &b); T.x[i] = (float)a; T.y[i] = (float)b;
    fwd(T.x0[i], T.y0[i], &a, &b); T.x0[i] = (float)a; T.y0[i] = (float)b;
    const float vx = T.vx[i], vy = T.vy[i];
    T.vx[i] = (float)(co * vx - sn * vy); T.vy[i] = (float)(sn * vx + co * vy);
  }
  return moved;
}

void RobotEnv::update_track_persist(float tau_s, float thr_s, float range, bool from_lmap) {
  if (!(tau_s > 0.f) || !(thr_s > 0.f)) return;
  const sim::EnvCfg& c = b_.cfg;
  const size_t n = (size_t)c.size * c.size;
  // 도는 칸 범위 (robot_env.h tp_rect_): 모드 · 빈 칸 조건 · 지도 창이 바뀌면 이번 한 번은 칸 전부
  if (from_lmap != tp_lmap_ || free_min_s_ != tp_free_min_ || m_.gw != tp_gw_ || m_.gh != tp_gh_) tp_full_ = true;
  tp_lmap_ = from_lmap; tp_free_min_ = free_min_s_; tp_gw_ = m_.gw; tp_gh_ = m_.gh;
  if (from_lmap) {   // 탐사 모드 (저장 지도 거름 없음): 바탕 = lp_track 의 로봇 지도 규칙 (빈 칸 · 둘레 8 칸 막힘 없음) — 그 위에 오래 맞은 칸 빼기
    if (trk_base_.size() != n) { trk_base_.assign(n, 0); tp_full_ = true; }
    if (trk_mask_.size() != n) { trk_mask_.assign(n, 0); tp_full_ = true; }
    if (trk_pers_.size() != n) { trk_pers_.assign(n, 0.f); tp_full_ = true; }
    // 바탕이 1 일 수 있는 칸 = 가운데가 아는 칸 = 로봇 지도 건드린 범위(kb — 라이다 넣기 · 저장 지도 채우기가 넓힘) 안
    tp_rect_.grow(e_.kb_x0, e_.kb_y0, e_.kb_x1, e_.kb_y1);
    const int y0 = tp_full_ ? 1 : std::max(1, tp_rect_.y0), y1 = tp_full_ ? m_.gh - 2 : std::min(m_.gh - 2, tp_rect_.y1);
    const int x0 = tp_full_ ? 1 : std::max(1, tp_rect_.x0), x1 = tp_full_ ? m_.gw - 2 : std::min(m_.gw - 2, tp_rect_.x1);
    for (int cy = y0; cy <= y1; ++cy)
      for (int cx = x0; cx <= x1; ++cx) {
        const int16_t l = lmap_[(size_t)cy * c.size + cx];
        bool ok = l != mdp::kUnknownL && l <= 0;
        for (int dy = -1; dy <= 1 && ok; ++dy)
          for (int dx = -1; dx <= 1 && ok; ++dx) ok = mdp::cell_class(lmap_[(size_t)(cy + dy) * c.size + cx + dx]) != mdp::kOcc;
        trk_base_[(size_t)cy * c.size + cx] = ok ? 1 : 0;
      }
    b_.trk_mask = trk_mask_.data();
  } else {
    tp_rect_.grow(tp_base_rect_.x0, tp_base_rect_.y0, tp_base_rect_.x1, tp_base_rect_.y1);   // 저장 지도 거름 바탕 (set_track_mask)
  }
  if (!b_.trk_mask) return;
  if (free_min_s_ > 0.f && trk_free_.size() != n) { trk_free_.assign(n, 0.f); tp_full_ = true; }
  const float dt = (float)c.substeps * c.dt, decay = std::exp(-dt / tau_s);
  // 이번 장 라이다 점이 맞은 칸 (지도 자세 — lp_track 과 같은 점)
  if (trk_why_.size() != n) { trk_why_.assign(n, 0); tp_full_ = true; }
  std::vector<uint8_t>& hit = trk_hit_;
  hit.assign(n, 0);
  const float px = e_.x + e_.ex, py = e_.y + e_.ey, th = e_.th + e_.eth, sn = std::sin(th), co = std::cos(th);
  for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
    float x, y, r;
    if (!sim::scan_point(b_, e_, 0, k, &x, &y, &r) || r > range) continue;
    int gx, gy;
    if (sim::cell_of(c, m_, px + co * x - sn * y, py + sn * x + co * y, &gx, &gy) < 0) continue;
    hit[(size_t)gy * c.size + gx] = 1;
    tp_rect_.add(gx, gy);
  }
  // 칸 범위: R = 값이 0 이 아닐 수 있는 칸 (맞은 시간 · 빈 시간 · 바탕 · 비워진 칸 기억), P = R 둘레 한 칸 (오래 맞은 칸 둘레 판정)
  const bool full = tp_full_;
  const int W = m_.gw, Hh = m_.gh;
  int rx0 = full ? 0 : std::max(0, tp_rect_.x0), rx1 = full ? W - 1 : std::min(W - 1, tp_rect_.x1);
  int ry0 = full ? 0 : std::max(0, tp_rect_.y0), ry1 = full ? Hh - 1 : std::min(Hh - 1, tp_rect_.y1);
  const int qx0 = full ? 0 : std::max(0, rx0 - 1), qx1 = full ? W - 1 : std::min(W - 1, rx1 + 1);
  const int qy0 = full ? 0 : std::max(0, ry0 - 1), qy1 = full ? Hh - 1 : std::min(Hh - 1, ry1 + 1);
  for (int cy = ry0; cy <= ry1; ++cy)
    for (int cx = rx0; cx <= rx1; ++cx) {
      const size_t i = (size_t)cy * c.size + cx;
      trk_pers_[i] = trk_pers_[i] * decay + (hit[i] ? dt : 0.f);
    }
  // 오래 맞은 칸(둘레 한 칸까지)은 추적 점에서 뺌 — 지도에 없는 멈춘 물체 (벤치 · 책상 다리)
  for (int cy = qy0; cy <= qy1; ++cy)
    for (int cx = qx0; cx <= qx1; ++cx) {
      const size_t i = (size_t)cy * c.size + cx;
      bool pers = false;
      for (int dy = -1; dy <= 1 && !pers; ++dy)
        for (int dx = -1; dx <= 1 && !pers; ++dx) {
          const int u = cx + dx, v = cy + dy;
          if (u >= 0 && v >= 0 && u < m_.gw && v < m_.gh && trk_pers_[(size_t)v * c.size + u] >= thr_s) pers = true;
        }
      // 9 차: 빈 칸으로 보인 적이 있는 칸만 — 방금 그 칸을 빔이 지나갔다(trk_free_ ≥ free_min_s)가 지금 맞으면 '새로 들어온 것'. 가구 · 벽 모서리는 보일 때마다
      // 맞아 빈 증거가 안 쌓임 (움직이는 것 찾기의 빈 칸 → 막힘 바뀜 — 아래 free 갱신은 이 판정 뒤라 이번 장의 빔은 다음 장부터 셈)
      const bool fresh = !(free_min_s_ > 0.f) || trk_free_[i] >= free_min_s_;
      trk_mask_[i] = (trk_base_[i] && !pers && fresh) ? 1 : 0;
      if (!trk_why_.empty()) trk_why_[i] = (uint8_t)((trk_base_[i] ? 1 : 0) | (pers ? 0 : 2) | (fresh ? 4 : 0));
    }
  tp_full_ = false;
  if (free_min_s_ > 0.f) {   // 이번 장 빔이 지나간 칸 (센서 0.2 m 밖 ~ 맞은 점 free_back_m 앞, 반 칸 걸음) — 맞은 칸은 안 셈
    const float fdecay = std::exp(-dt / free_tau_s_);
    std::vector<uint8_t>& seen = trk_seen_;
    seen.assign(n, 0);
    for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
      float x, y, r;
      if (!sim::scan_point(b_, e_, 0, k, &x, &y, &r) || r > range) continue;
      const float ux = (x - c.mount_x) / r, uy = (y - c.mount_y) / r;
      for (float d = 0.2f; d < r - free_back_m_; d += 0.5f * c.res) {
        const float bx = c.mount_x + ux * d, by = c.mount_y + uy * d;
        int gx, gy;
        if (sim::cell_of(c, m_, px + co * bx - sn * by, py + sn * bx + co * by, &gx, &gy) < 0) break;
        seen[(size_t)gy * c.size + gx] = 1;
        tp_rect_.add(gx, gy);
      }
    }
    if (!full) {   // 빔이 지나간 칸이 범위를 넓혔을 수 있음
      rx0 = std::max(0, tp_rect_.x0); rx1 = std::min(W - 1, tp_rect_.x1);
      ry0 = std::max(0, tp_rect_.y0); ry1 = std::min(Hh - 1, tp_rect_.y1);
    }
    // 빈 시간은 배열 전체(지도 창 밖 칸 포함)를 잊음 — 창이 줄었으면 창 밖에도 값이 남아 있을 수 있어 범위는 창으로 자르지 않음
    const int fx0 = full ? 0 : std::max(0, tp_rect_.x0), fx1 = full ? c.size - 1 : std::min(c.size - 1, tp_rect_.x1);
    const int fy0 = full ? 0 : std::max(0, tp_rect_.y0), fy1 = full ? c.size - 1 : std::min(c.size - 1, tp_rect_.y1);
    for (int cy = fy0; cy <= fy1; ++cy)
      for (int cx = fx0; cx <= fx1; ++cx) {
        const size_t i = (size_t)cy * c.size + cx;
        trk_free_[i] *= fdecay;
        if (seen[i] && !hit[i]) trk_free_[i] += dt;
      }
    // 10 차 비워진 칸: 거름 통과 맞음(trk_mask_ — 빈 칸에 새로 든 것)이 있던 칸은 그 뒤 맞음마다 시각을 새로 (서 있어 오래 맞은 칸 빼기에 걸려도 — 앞서 새로 든 것이면),
    // 둘레 vac_nb_m 안에 이번 장 맞음이 없고 빔이 지나가면 하나 셈 · 맞으면 0. vac_n 장 이어지면 비워짐. 자세 흔들림으로 맞는 칸만 옆으로 옮긴 멈춘 물체는
    // 둘레에 맞음이 남아 안 셈 (가는 다리 · 모서리). 기억(vac_hit_ ≥ 0)은 맞은 칸에만 생겨 범위 R 안
    vac_xy_.clear();
    if (vac_mem_s_ > 0.f) {
      if (vac_hit_.size() != seen.size()) { vac_hit_.assign(seen.size(), -1); vac_cnt_.assign(seen.size(), 0); }
      // 지금 거름 통과 맞음 (지금 있는 움직이는 것 — 그 둘레 vac_keep_m 안의 비워진 칸은 그것이 떠날 때까지 미룸: 디딘 다리가 떠나도 사람 몸은 아직 곁에 있음)
      vac_now_.clear();
      for (int cy = ry0; cy <= ry1; ++cy)
        for (int cx = rx0; cx <= rx1; ++cx)
          if (hit[(size_t)cy * c.size + cx] && trk_mask_[(size_t)cy * c.size + cx]) { vac_now_.push_back(cx); vac_now_.push_back(cy); }
      const float kc = vac_keep_m_ / c.res;
      const int mem = (int)std::lround(vac_mem_s_ / dt), K = std::max(0, (int)std::ceil(vac_nb_m_ / c.res - 1e-4f));
      for (int cy = ry0; cy <= ry1; ++cy)
        for (int cx = rx0; cx <= rx1; ++cx) {
          const size_t i = (size_t)cy * c.size + cx;
          if (hit[i] && (trk_mask_[i] || vac_hit_[i] >= 0)) { vac_hit_[i] = e_.step; vac_cnt_[i] = 0; continue; }
          if (vac_hit_[i] < 0) continue;
          if (e_.step - vac_hit_[i] > mem) { vac_hit_[i] = -1; continue; }
          if (!seen[i]) continue;
          bool nb = false;
          for (int dy = -K; dy <= K && !nb; ++dy)
            for (int dx = -K; dx <= K && !nb; ++dx) {
              const int u = cx + dx, v = cy + dy;
              nb = u >= 0 && v >= 0 && u < m_.gw && v < m_.gh && hit[(size_t)v * c.size + u];
            }
          if (nb) { vac_cnt_[i] = 0; continue; }
          if (vac_cnt_[i] < 255) ++vac_cnt_[i];
          bool keep = false;
          for (size_t q = 0; q + 1 < vac_now_.size() && !keep; q += 2) {
            const float dx = (float)(vac_now_[q] - cx), dy = (float)(vac_now_[q + 1] - cy);
            keep = dx * dx + dy * dy <= kc * kc;
          }
          if (!keep && vac_cnt_[i] >= vac_n_) {
            vac_xy_.push_back(m_.ox + ((float)cx + 0.5f) * c.res);
            vac_xy_.push_back(m_.oy + ((float)cy + 0.5f) * c.res);
            vac_hit_[i] = -1;
          }
        }
    }
  }
}

void RobotEnv::set_plan_skip(const float* xy, int n, float r) {
  const sim::EnvCfg& c = b_.cfg;
  for (int i : plan_skip_cells_) plan_skip_[(size_t)i] = 0;
  plan_skip_cells_.clear();
  if (n <= 0 || !(r > 0.f) || !b_.trk_mask || trk_base_.size() != (size_t)c.size * c.size) { b_.plan_skip = nullptr; return; }
  if (plan_skip_.size() != trk_base_.size()) plan_skip_.assign(trk_base_.size(), 0);
  const int R = (int)std::ceil(r / c.res);
  for (int i = 0; i < n; ++i) {
    const int cx = (int)std::floor((xy[2 * i] - m_.ox) / c.res), cy = (int)std::floor((xy[2 * i + 1] - m_.oy) / c.res);
    for (int dy = -R; dy <= R; ++dy)
      for (int dx = -R; dx <= R; ++dx) {
        const int u = cx + dx, v = cy + dy;
        if (u < 0 || v < 0 || u >= m_.gw || v >= m_.gh || (float)(dx * dx + dy * dy) * c.res * c.res > r * r) continue;
        const size_t ci = (size_t)v * c.size + u;
        if (!trk_base_[ci] || plan_skip_[ci]) continue;
        plan_skip_[ci] = 1;
        plan_skip_cells_.push_back((int)ci);
      }
  }
  b_.plan_skip = plan_skip_cells_.empty() ? nullptr : plan_skip_.data();
}

int RobotEnv::track_point(int k, float* x, float* y) const {
  const sim::EnvCfg& c = b_.cfg;
  float lx, ly, r;
  if (!sim::scan_point(b_, e_, 0, k, &lx, &ly, &r) || r > c.lp.trk_range) return -1;
  const float px = e_.x + e_.ex, py = e_.y + e_.ey, th = e_.th + e_.eth, sn = std::sin(th), co = std::cos(th);
  *x = px + co * lx - sn * ly;
  *y = py + sn * lx + co * ly;
  int gx, gy;
  if (sim::cell_of(c, m_, *x, *y, &gx, &gy) < 0 || gx <= 0 || gy <= 0 || gx + 1 >= m_.gw || gy + 1 >= m_.gh) return 0;
  const size_t i = (size_t)gy * c.size + gx;
  if (!b_.trk_mask) {   // 거름 없음 — lp_track 의 로봇 지도 규칙
    const int16_t l = lmap_[i];
    bool ok = l != mdp::kUnknownL && l <= 0;
    for (int dy = -1; dy <= 1 && ok; ++dy)
      for (int dx = -1; dx <= 1 && ok; ++dx) ok = mdp::cell_class(lmap_[(size_t)(gy + dy) * c.size + gx + dx]) != mdp::kOcc;
    return ok ? 15 : 6;
  }
  return (trk_why_.size() > i ? trk_why_[i] : 0) | (b_.trk_mask[i] ? 8 : 0);
}

void RobotEnv::vet_tracks() {
  // 9 차: 이번 걸음 추적 갱신에서 군집 가운데가 예측과 jump_m 넘게 어긋난 추적(뜀)은 처음부터 다시 — 자리 · 속도 · 처음 자리 · 맞은 수를 지움.
  // 실물 bag 의 가구 곁 가짜 사람은 대개 돌 때(|ω| > 0.8 rad/s) 군집이 갈리거나 합쳐져 가운데가 한 번 뛰고, 그 뜀이 칼만 속도로 들어가 0.5 ~ 1 m/s 로
  // 몇 걸음 살다 줄어드는 꼴이었음 (lp_runs/obsnav/nav9 ppl.py). 걷는 사람은 가운데가 예측 둘레 몇 cm 안에서 이어짐. jump_m ≤ 0 이면 끔 (8 차 꼴)
  sim::LpTracks& T = e_.trk;
  const sim::LpCfg& L = b_.cfg.lp;
  if (jump_m_ > 0.f && L.on && L.ppl) {
    const float dt = (float)b_.cfg.substeps * b_.cfg.dt, q = L.trk_q, R2 = L.trk_r * L.trk_r;
    for (int i = 0; i < sim::kTrk; ++i) {
      if (T.hit[i] <= 1 || vt_hit_[i] != T.hit[i] - 1 || T.miss[i] != 0) continue;   // 이번 걸음에 이어 맞은 추적만 (새 추적 · 못 맞음은 그대로)
      const float xp = vt_x_[i] + vt_vx_[i] * dt, yp = vt_y_[i] + vt_vy_[i] * dt;      // lp_track 의 예측 (등속) — 앞 걸음 끝 상태에서
      const float p0 = vt_p0_[i] + 2.f * dt * vt_p1_[i] + dt * dt * vt_p2_[i] + q * dt * dt * dt * dt * 0.25f;
      const float k0 = p0 / (p0 + R2);
      if (!(k0 > 1e-4f)) continue;
      const float ix = (T.x[i] - xp) / k0, iy = (T.y[i] - yp) / k0;                      // 군집 가운데 − 예측 (칼만 갱신을 되돌려 셈)
      if (ix * ix + iy * iy <= jump_m_ * jump_m_) continue;
      T.x0[i] = T.x[i] = xp + ix;   // 군집 가운데에서 새로 (속도 0 · 처음 자리 여기)
      T.y0[i] = T.y[i] = yp + iy;
      T.vx[i] = T.vy[i] = 0.f;
      T.p0[i] = R2;
      T.p1[i] = 0.f;
      T.p2[i] = L.trk_v0;
      T.hit[i] = 1;
      ++n_jump_;
    }
  }
  for (int i = 0; i < sim::kTrk; ++i) {
    vt_x_[i] = T.x[i]; vt_y_[i] = T.y[i]; vt_vx_[i] = T.vx[i]; vt_vy_[i] = T.vy[i];
    vt_p0_[i] = T.p0[i]; vt_p1_[i] = T.p1[i]; vt_p2_[i] = T.p2[i]; vt_hit_[i] = T.hit[i];
  }
}

int RobotEnv::mask_cam_wall() {
  if (cvox_.empty() || wall_ring_.empty()) return 0;
  const uint8_t lb = lidar_bits();
  int n = 0;
  for (size_t i = 0; i < cvox_.size(); ++i)
    if (wall_ring_[i] && (cvox_[i] & lb)) { cvox_[i] = 0; ++n; }
  if (n > 0) keep_.valid = false;
  return n;
}

int RobotEnv::mask_cam_near_occ(float r, float win) {
  if (cvox_.empty() || r <= 0.f) return 0;
  const sim::EnvCfg& c = b_.cfg;
  const int k = (int)std::ceil(r / c.res), W = (int)std::ceil(win / c.res);
  int rcx = (int)std::floor((e_.x - m_.ox) / c.res), rcy = (int)std::floor((e_.y - m_.oy) / c.res);
  const uint8_t lb = lidar_bits();
  int n = 0;
  for (int cy = std::max(0, rcy - W); cy <= std::min(m_.gh - 1, rcy + W); ++cy)
    for (int cx = std::max(0, rcx - W); cx <= std::min(m_.gw - 1, rcx + W); ++cx) {
      uint8_t& v = cvox_[(size_t)cy * c.size + cx];
      if (!(v & lb)) continue;
      bool near = false;
      for (int dy = -k; dy <= k && !near; ++dy)
        for (int dx = -k; dx <= k && !near; ++dx) {
          const int u = cx + dx, w = cy + dy;
          if (u < 0 || w < 0 || u >= m_.gw || w >= m_.gh || (float)(dx * dx + dy * dy) * c.res * c.res > r * r) continue;
          near = mdp::cell_class(lmap_[(size_t)w * c.size + u]) == mdp::kOcc;
        }
      if (near) { v = 0; ++n; }
    }
  if (n > 0) keep_.valid = false;
  return n;
}

int RobotEnv::clear_cam_cells(const float* xy, int n, const float* keep, int nk, int min_n) {
  if (cvox_.empty()) return 0;
  const sim::EnvCfg& c = b_.cfg;
  uint8_t ground = 0;   // 라이다 면 아래 높이 칸 (바닥에 닿은 것 — 다리 · 상자 · 번짐)
  for (int k = 0; k < c.cam_nz; ++k)
    if (c.cam_min_h + k * (c.cam_max_h - c.cam_min_h) / c.cam_nz < c.lidar_z) ground |= (uint8_t)(1u << k);
  const auto cell = [&](float x, float y) -> int {
    const int cx = (int)std::floor((x - m_.ox) / c.res), cy = (int)std::floor((y - m_.oy) / c.res);
    return (cx < 0 || cy < 0 || cx >= m_.gw || cy >= m_.gh) ? -1 : cy * c.size + cx;
  };
  keep_cells_.clear();
  for (int i = 0; i < nk; ++i) {
    const int ci = cell(keep[2 * i], keep[2 * i + 1]);
    if (ci >= 0) keep_cells_.push_back(ci);
  }
  std::sort(keep_cells_.begin(), keep_cells_.end());
  // 칸마다 바닥 점 수 — min_n 개 넘게 보인 칸만 지움 (8 차: 검은 호스 곁 바닥 점 한두 개가 호스 칸을 지우던 것)
  clear_cells_.clear();
  for (int i = 0; i < n; ++i) {
    const int ci = cell(xy[2 * i], xy[2 * i + 1]);
    if (ci >= 0) clear_cells_.push_back(ci);
  }
  std::sort(clear_cells_.begin(), clear_cells_.end());
  int k = 0;
  for (size_t i = 0; i < clear_cells_.size();) {
    size_t j = i;
    while (j < clear_cells_.size() && clear_cells_[j] == clear_cells_[i]) ++j;
    const int ci = clear_cells_[i], cnt = (int)(j - i);
    i = j;
    if (cnt < min_n) continue;
    uint8_t& v = cvox_[(size_t)ci];
    if (!(v & ground) || std::binary_search(keep_cells_.begin(), keep_cells_.end(), ci)) continue;
    v = 0;
    ++k;
  }
  if (k > 0) keep_.valid = false;
  return k;
}

uint8_t RobotEnv::below_lidar_bits() const {
  const int k = sim::cam_voxel(b_.cfg, b_.cfg.lidar_z);
  return k <= 0 ? (uint8_t)0 : (uint8_t)((1u << k) - 1u);
}

int RobotEnv::clear_cam_discs(const float* xy, int n, float r, const float* keep, int nk, uint8_t bits, bool span) {
  const uint8_t lo = below_lidar_bits(), lb = lidar_bits(), at_or_below = (uint8_t)(lo | lb), at_or_above = (uint8_t)~lo;
  if (cvox_.empty() || n <= 0) return 0;
  const sim::EnvCfg& c = b_.cfg;
  keep_cells_.clear();
  for (int i = 0; i < nk; ++i) {
    const int cx = (int)std::floor((keep[2 * i] - m_.ox) / c.res), cy = (int)std::floor((keep[2 * i + 1] - m_.oy) / c.res);
    if (cx >= 0 && cy >= 0 && cx < m_.gw && cy < m_.gh) keep_cells_.push_back(cy * c.size + cx);
  }
  std::sort(keep_cells_.begin(), keep_cells_.end());
  const int R = (int)std::ceil(r / c.res);
  int k = 0;
  for (int i = 0; i < n; ++i) {
    const int cx = (int)std::floor((xy[2 * i] - m_.ox) / c.res), cy = (int)std::floor((xy[2 * i + 1] - m_.oy) / c.res);
    for (int dy = -R; dy <= R; ++dy)
      for (int dx = -R; dx <= R; ++dx) {
        const int u = cx + dx, v = cy + dy;
        if (u < 0 || v < 0 || u >= m_.gw || v >= m_.gh || (float)(dx * dx + dy * dy) * c.res * c.res > r * r) continue;
        const int ci = v * c.size + u;
        uint8_t& w = cvox_[(size_t)ci];
        if (!(w & bits) || std::binary_search(keep_cells_.begin(), keep_cells_.end(), ci)) continue;
        // span: 라이다 면을 가로지르는 칸(선 다리 · 몸)만 — 라이다 면 위에만 있는 칸(매달린 상판 · 벤치 판)과 아래에만 있는 칸(바닥 물체 · 낮은 상자)은 그대로
        if (span && !((w & at_or_below) && (w & at_or_above))) continue;
        const uint8_t clr = bits;
        w &= (uint8_t)~clr;
        ++k;
      }
  }
  if (k > 0) keep_.valid = false;
  return k;
}

int RobotEnv::clear_cam_by_lidar(float range) {
  if (cvox_.empty()) return 0;
  const sim::EnvCfg& c = b_.cfg;
  const uint8_t lb = lidar_bits();
  if (!lb) return 0;
  const float px = e_.x + e_.ex, py = e_.y + e_.ey;
  const float co = std::cos(e_.th + e_.eth), si = std::sin(e_.th + e_.eth);
  const float sx = px + co * c.mount_x - si * c.mount_y, sy = py + si * c.mount_x + co * c.mount_y;   // 라이다 (지도)
  const float* R = b_.lidar_ring + (size_t)e_.lid_head * mdp::obs::LIDAR_BINS;
  int n = 0;
  for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
    const float r = std::min(R[k], range);   // 맞음이 없으면(최대 거리) range 까지 비었음
    const float a = mdp::obs::kLidarMin + ((float)k + 0.5f) * mdp::obs::kLidarBin + e_.th + e_.eth;
    const float dx = std::cos(a), dy = std::sin(a);
    // 맞은 칸 바로 앞 칸까지만 (맞은 칸 · 그 한 칸 앞은 그 물체 몫) — 반 칸 간격
    for (float t = 0.5f * c.res; t < r - 1.5f * c.res; t += 0.5f * c.res) {
      const int cx = (int)std::floor((sx + t * dx - m_.ox) / c.res), cy = (int)std::floor((sy + t * dy - m_.oy) / c.res);
      if (cx < 0 || cy < 0 || cx >= m_.gw || cy >= m_.gh) break;
      uint8_t& v = cvox_[(size_t)cy * c.size + cx];
      if (v & lb) { v = 0; ++n; }
    }
  }
  if (n > 0) keep_.valid = false;
  return n;
}

bool RobotEnv::path_ahead_blocked(float from, float dist) const {
  const sim::EnvCfg& c = b_.cfg;
  const sim::EnvState& e = e_;
  if (e.p_n <= 0 || e.p_mode == 3) return false;   // 작은 반경으로 짠 길(좁은 곳 — hier_path.h (e))은 늘 반경 안이라 안 봄
  const mdp::Robot rb = sim::path_rb_plan(c, mdp::obsgen::reach_robot(c));
  const float px = e.x + e.ex, py = e.y + e.ey;
  int rcx, rcy;
  sim::cell_of(c, m_, px, py, &rcx, &rcy);
  const auto wx = [&](int i) { return m_.ox + ((float)e.wp[2 * i] + 0.5f) * c.res; };
  const auto wy = [&](int i) { return m_.oy + ((float)e.wp[2 * i + 1] + 0.5f) * c.res; };
  float ax = px, ay = py, run = 0.f;
  int last = -1;
  for (int i = std::max(0, e.p_i + 1); i < e.p_n && run < dist; ++i) {
    const float bx = wx(i), by = wy(i), L = std::hypot(bx - ax, by - ay);
    const int n = std::max(1, (int)std::ceil(L / (0.5f * c.res)));
    for (int q = 1; q <= n && run < dist; ++q) {
      const float t = (float)q / (float)n, x = ax + t * (bx - ax), y = ay + t * (by - ay);
      run = (float)(std::hypot(x - px, y - py));
      if (run < from) continue;
      int gx, gy;
      if (sim::cell_of(c, m_, x, y, &gx, &gy) < 0) continue;
      const int cell = gy * m_.gw + gx;
      if (cell == last) continue;
      last = cell;
      for (int dy = -rb.r; dy <= rb.r; ++dy)
        for (int dx = -rb.r; dx <= rb.r; ++dx) {
          if (dx * dx + dy * dy > rb.r2) continue;
          const int u = gx + dx, v = gy + dy;
          if (u < 0 || v < 0 || u >= m_.gw || v >= m_.gh) continue;
          if (sim::path_lethal(b_, e, 0, u, v, rcx, rcy)) return true;
        }
    }
    ax = bx;
    ay = by;
  }
  return false;
}

void RobotEnv::clear_gaveup() {
  for (int i = 0; i < sim::kRecBl; ++i) {
    e_.p_bl_cell[i] = -1;
    e_.p_bl_until[i] = 0;
  }
  e_.p_blk = 0;
  e_.p_blk_now = 0;
}

int RobotEnv::add_points(const float* xy, int n) {
  if (cpts_.empty()) return 0;
  const int cap = (int)(cpts_.size() / 2);
  int k = 0;
  if (cam_ran_ || extra_at_ < 0) {   // 깊이 층이 새로 셈 → 그 점 끝(첫 빈 칸)부터
    while (k < cap && cpts_[2 * k] != sim::kCamNone) ++k;
  } else {   // 이번 걸음 깊이 층은 그대로 → 지난번 넣은 자리를 고쳐 씀
    k = extra_at_;
  }
  for (int i = k; i < std::min(cap, k + extra_n_) && !cam_ran_; ++i) cpts_[2 * i] = cpts_[2 * i + 1] = sim::kCamNone;
  int m = 0;
  for (; m < n && k + m < cap; ++m) {
    cpts_[2 * (k + m)] = xy[2 * m];
    cpts_[2 * (k + m) + 1] = xy[2 * m + 1];
  }
  extra_at_ = k;
  extra_n_ = m;
  cam_ran_ = false;
  return m;
}

}  // namespace limo_fire_explore
