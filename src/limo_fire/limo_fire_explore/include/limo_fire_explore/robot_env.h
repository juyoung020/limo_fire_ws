// 실물 쪽 탐사 환경 (ROS 없음) — 실물 합친 탐사 노드(explorer_node.cpp)가 쓰는 시뮬 한 환경 몫.
// 실물 센서 값(라이다 장·지도 자세·바퀴·IMU·깊이)을 시뮬과 같은 함수로 쌓아 지도·후보·닫힘을 만들고, 아래층 규칙 추종기(A* 경로 + 추종)로 명령을 낸다.
// 시뮬 한 걸음(0.1 s, env_ref.cpp step_env + low_prepare_env)의 차례를 그대로 따르고, 센서를 흉내 내는 부분(물리·광선)만 실물 값으로 바꾼다:
//   low_act(규칙 추종기 → 명령) → step(감각, 라이다 장: scan_begin_map → 빔마다 scan_beam_map → scan_apply → known_box → map_progress → sense_step
//   → finish_step(닫힘 성공·진행 없음 판정) → ring_advance → push_bins → write_obs(프론티어 요약·후보, 깊이 빼고)) → set_depth(깊이) → [set_cmd(위층 목표)] → low_prepare(계획)
// 지도·관측·후보·닫힘·경로는 모두 sim/include(env.h · obs_ref.h · plan_ref.h)·mdp/ 의 함수 그대로라 같은 입력이면 시뮬과 비트까지 같다
// (train/explore/sim/tools/low_explore_check 가 CPU 시뮬 걸음과 비교). 정답 격자는 없다(MapDev::grid 는 0 — 덮음·벽 칸은 실물에서 0).
// 빌드할 때 -ffp-contract=off (시뮬 CPU 참조판과 같은 부동소수점 — aarch64 g++ 기본은 곱셈·덧셈을 합쳐 값이 달라짐).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "env_cfg.h"   // train/explore/sim/include
#include "obs_ref.h"
#include "plan_ref.h"   // 경로 계획 CPU 판 (합친 탐사 모드 — 시뮬 env_ref.cpp 와 같은 함수)

namespace limo_fire_explore {

// 라이다 한 장 (sensor_msgs/LaserScan 꼴) + 그 장 첫 빔 시각의 지도 자세 (base_link, Cartographer map 틀)
struct Scan {
  std::vector<float> ranges;       // m (0·inf·nan = 빠짐)
  std::vector<float> intensities;  // 없으면 비움 (세기 0)
  float angle_min = 0.f, angle_increment = 0.f, time_increment = 0.f;
  float x = 0.f, y = 0.f, th = 0.f;   // 지도 자세 (base_link)
  float w = 0.f;                      // 몸통 각속도 (rad/s) — 빔 시각만큼 펴기 (시뮬 sh.mw)
  float n_rev = 0.f;                  // 시험용: > 0 이면 시뮬 장의 한 바퀴 점 수·한 바퀴 시간을 그대로 (실물은 0 — angle_increment·time_increment 로)
  float scan_time = 0.f;
};

// 그 걸음의 고유 감각 (시뮬 EnvState 의 같은 칸)
struct Proprio {
  float wheel_v = 0.f, wheel_vy = 0.f, wheel_w = 0.f;   // 바퀴 오도메트리 (/odom twist) — e.drive.wv·wvy·ww
  float gyro_z = 0.f;                                   // /imu 각속도 z — e.gyro
  float imu[7] = {0, 0, 0, 0, 0, 0, 0};                 // ax, ay, az, gx, gy, roll, pitch — e.imu.out (REP-103, az 는 중력 포함)
  float cmd_v = 0.f, cmd_w = 0.f;                       // 이번 걸음 명령 (/cmd_vel — Nav2 velocity_smoother 뒤)
};

class RobotEnv {
 public:
  // 합친 탐사 (combine_run 과 같은 설정: 아래층 걸음 길 · low_explore 1 — 판 끝은 탐사 규칙, 정체는 막힘 신호만). 닫힘을 라이다 지도만으로 하려면 hc.cfg.low_explore = 2
  explicit RobotEnv(const sim::EnvHostCfg& hc);
  RobotEnv(const RobotEnv&) = delete;
  RobotEnv& operator=(const RobotEnv&) = delete;

  // 지도 창 (시뮬 MapDev 의 ox, oy, gw, gh). 실물은 시작점 가운데 size × size 칸
  struct Window {
    float ox, oy;
    int gw, gh;
  };
  // 새 판: 시작 지도 자세·그때 감각(바퀴·IMU — 리셋 관측의 숫자 칸)·라이다 시야(rad, −2·angle_min — 닫힘 규칙의 본 칸).
  // 리셋 관측(장 없음 — 프론티어 요약·후보)까지 만든다. win = nullptr 이면 시작점 가운데 창
  // keep_map: 지도 · 지나간 칸(닫힘 규칙의 본 칸) · 깊이 카메라 층 · 건드린 범위를 그대로 두고 판 상태만 새로 (끝난 판을 같은 창에서 다시 켤 때 — win 은 지금 창).
  //   지도를 비우면 '이미 가까이서 봤는데 모름' 칸(본 칸 표시로 닫혀 있던 곳)이 다시 프론티어가 되어 다 돈 집을 또 돎 (reports explore_spin 4 절)
  void reset(float x0, float y0, float th0, const Proprio& p0, float fov, const Window* win = nullptr, bool keep_map = false);
  const Window window() const { return Window{m_.ox, m_.oy, m_.gw, m_.gh}; }
  // 0.1 s 걸음 하나 (라이다 장 하나). 끝에 프론티어 요약·후보를 다시 낸다 (깊이 칸은 set_depth 가 넣은 값 그대로)
  void step(const Proprio& p, const Scan& s);
  // 관측 깊이 칸 (mdp::obs::DEPTH_SIZE 바이트, observations.h depth_u8 값)
  void set_depth(const uint8_t* d);
  // 깊이 → 관측 칸: 실물 깊이 영상(16UC1 mm, 내부 파라미터 fx fy cx cy, 크기 w·h) → 40 × 64. 시뮬 관측 픽셀 (u, v)(depth_uv) 의 광선 방향을
  // 실물 카메라 내부 파라미터로 다시 투영한 가장 가까운 픽셀의 z (정렬 켬이면 같은 내부 파라미터라 그 픽셀 그대로) → valid_rect 밖 0 → depth_u8
  void depth_from_image(const uint16_t* mm, int w, int h, int step_px, float fx, float fy, float cx, float cy, uint8_t* out) const;
  // 깊이 카메라 층 전용 격자 (cfg.cam_lw × cam_lh, env.yaml camera_obstacles.layer_grid — 0 이면 없음: 층은 관측 깊이를 씀).
  // layer_n() 바이트를 영상에서 (depth_from_image 와 같은 다시 투영, 픽셀 자리만 sim::cam_uv) → set_layer_depth 로 넣고 low_prepare 앞에
  int layer_n() const { return b_.cfg.cam_lw > 0 ? sim::cam_npix(b_.cfg) : 0; }
  void layer_from_image(const uint16_t* mm, int w, int h, int step_px, float fx, float fy, float cx, float cy, uint8_t* out) const;
  void set_layer_depth(const uint8_t* d);
  // 깊이 카메라 숙임 · 높이를 장마다 바닥 면으로 (2026-11-24, explorer.yaml floor_track_*): on 이면 low_prepare 가 깊이 층을 갱신하기 전에 이번 관측 깊이 한 장의
  // 바닥 점으로 (숙임, 높이)를 맞춰(sim/include/cam_floor.h — 숙임 점검과 같은 함수) 이 걸음 층 · 닿음에 씀. 설정 숙임에서 max_dev rad · 높이 max_dz m 넘게 벗어나거나
  // 잔차 > max_rms · 점 < min_pts 면 설정 값 그대로. 까닭: 손 고정 마운트 · 섀시 흔들림으로 실물 숙임이 4.2 ~ 8.6° 로 흔들려(설정 7.2°, 1124 녹화) 1.5 ~ 2.5 m 바닥이
  // 띠 아래 끝을 넘어 헛표시로 찍힘 (1° 가 2.5 m 에서 4.4 cm). 끄면 늘 설정 값 (시뮬과 같음 — 시뮬 숙임은 설정과 같으니 켜도 거의 같음)
  void set_floor_track(bool on, float max_dev, float max_dz, float max_rms, int min_pts);
  struct FloorNow {
    int ok = 0;               // 1 = 이번 걸음 맞춘 값을 씀
    float pitch = 0.f, h = 0.f, rms = 0.f;
    long n = 0, n_ok = 0, n_try = 0;   // 맞춘 점 · 맞춤을 쓴 걸음 · 해 본 걸음
  };
  const FloorNow& floor_now() const { return floor_; }

  // ---- 아래층 (규칙 추종기) — 한 걸음 차례 (시뮬 env_ref.cpp step_env + low_prepare_env 와 같게):
  //   step(감각, 라이다 장) → set_depth(깊이) → [set_cmd(위층 목표, 바뀔 때만)] → set_slot · low_prepare() → low_act(명령) → (명령을 내보냄)
  //   low_prepare = 시뮬 준비 단계 (Env::low_prepare): 계획 차례면 깊이 카메라 층 · 경로 계획(plan_ref)
  //   low_act     = 시뮬 apply_action 의 계층형 가지 (lowrl_begin · path_step_a·b·c — 목표 없으면 제자리 회전, 속도 다듬기·충돌 감시까지 같은 함수)
  void set_cmd(const sim::LowCmd& cmd);   // 합친 탐사 모드: 위층 명령 (combine_run 의 env.set_low_cmd)
  // 합친 탐사 모드: 준비 단계 행동 칸 (combine_run 의 act[0] — 정책 환경이 아닐 때 경로 계획 후보 번호). 기본 −1 (목표 없음). 아래층 규칙이 lxc::Ctl::slot() 을 넘김
  void set_slot(int k) { slot_ = (float)k; }
  const sim::LowEp& low_ep() const { return lowep_[0]; }
  void low_prepare();
  void low_act(float* v, float* w);   // 규칙 추종기 명령 → 내보낼 v (m/s) · ω (rad/s)
  // 실물 멈춤(꺼짐·리모컨·닿음) 걸음: 명령 0 (low_act 대신 — 시뮬에는 없는 걸음)
  void hold();
  const sim::LowRl& low_rl() const { return lowrl_[0]; }
  const sim::LowCmd& low_cmd() const { return lowcmd_[0]; }

  // 읽기
  bool cell_xy(int cell, float* x, float* y) const;
  int cand_cur() const { return b_.cand_cur[0]; }
  int done() const { return done_; }               // 지난 걸음 mdp::cur::Done (0 진행 · 1 닫힘 성공 · 5 진행 없음 · 3 끊김 …)
  int steps() const { return e_.step; }
  const sim::EnvCfg& cfg() const { return b_.cfg; }
  const sim::EnvState& state() const { return e_; }
  const sim::MapDev& map() const { return m_; }
  const int16_t* lmap() const { return b_.lmap; }
  const uint8_t* cam_layer() const { return b_.cvox; }
  const uint32_t* trail() const { return b_.trail; }   // 지나간 칸·본 칸 판 (fuel 위층 입력)
  const int32_t* cand() const { return b_.cand; }     // 후보 칸 K 개

  const sim::EnvBatch& batch() const { return b_; }

  // ---- 주행 목표 모드 (explorer_node 의 NavigateToPose 서버 — 탐사·시뮬 비교에는 안 씀, 부르지 않으면 동작이 바이트 같음)
  // 저장 지도(/map, nav_msgs/OccupancyGrid 값 −1 · 0~100)를 로봇 지도의 아직 모르는 칸에만 채움: 막힘(≥ occ_thresh) → 막힘 로그 오즈 l_occ,
  // 빔(≤ free_thresh) → 빈 칸 l_free. 라이다가 본 칸은 그대로 (본 것이 지도보다 먼저). 칸 가운데가 들어가는 /map 칸 값으로. 채운 칸 수를 돌려줌
  int prime_map(const int8_t* occ, int w, int h, float res, float ox, float oy, int occ_thresh, int free_thresh, int16_t l_occ, int16_t l_free);
  // 저장 지도 벽(값 ≥ occ_thresh) 둘레 r m 안 칸 표 (wall_ring) — mask_cam_wall 이 씀. r ≤ 0 이면 표를 지움
  void set_wall_ring(const int8_t* occ, int w, int h, float res, float ox, float oy, int occ_thresh, float r);
  // 벽 둘레 · 라이다 막힘 둘레 지움은 **라이다 면 높이 칸이 켜진 표시만** 지운다 (lidar_bits — 라이다가 보는 높이에 걸친 물체의 번짐). 라이다 면 밖에만 있는 표시
  // (탁자 상판 · 선반 밑처럼 매달린 것, 바닥 전선 · 낮은 상자)는 라이다가 모르므로 그대로 둔다 (reports/obstacle_nav.md 15 절)
  // 깊이 카메라 층에서 wall_ring 칸의 표시를 지움 (그 벽은 라이다·저장 지도가 이미 앎 — 자세 흔들림으로 문틈으로 번진 깊이 표시를 걷어냄). 지운 칸 수
  int mask_cam_wall();
  // 지도 점(x, y 차례로 n 개 — 바닥이 보인 점)이 든 칸의 깊이 층 표시를 지움 (주행 목표 모드). 바닥에 닿은 표시(라이다 면 아래 높이 칸이 켜짐)만,
  // 같은 장의 띠 안 점(keep, nk 개 — 지금 보이는 물체)이 든 칸은 빼고. 지운 칸 수
  int clear_cam_cells(const float* xy, int n, const float* keep = nullptr, int nk = 0, int min_n = 1);   // min_n: 칸에 바닥 점이 이만큼 있어야 지움
  // 로봇 지도 막힘 칸(라이다가 이미 앎) 둘레 r m 안의 깊이 층 표시를 지움 — 로봇에서 win m 안만. 지운 칸 수
  int mask_cam_near_occ(float r, float win);
  uint8_t lidar_bits() const;
  // 지금 라이다 장의 빔이 지나간 칸(맞은 칸 앞까지, range m 안)에서 라이다 면 높이 칸이 켜진 깊이 표시를 지움 — 그 높이에 물체가 있으면 라이다가 맞았어야 함
  // (지나간 사람 다리 자취 · 번짐). 라이다 면 밖에만 있는 표시(매달린 상판 · 바닥 전선 · 낮은 상자)는 그대로. 주행 목표 모드. 지운 칸 수
  int clear_cam_by_lidar(float range);
  // 원판(가운데 xy n 개, 반지름 r m) 안 깊이 표시를 지움 — 같은 장의 띠 안 점(keep, nk 개)이 든 칸은 빼고. 추적한 사람이 지나간 자리(사람 자취) 걷어내기. 지운 칸 수
  // bits: 지울 높이 칸 비트. span: true 면 라이다 면 높이를 가로지르는 칸(라이다 면 높이 이하 비트와 이상 비트가 둘 다 켜진 칸 — 바닥에서 선 다리 · 몸)만 —
  // 라이다 면 위에만 있는 칸(매달린 상판 · 벤치 판)과 아래에만 있는 칸(바닥 물체 · 낮은 상자)은 안 건드림
  int clear_cam_discs(const float* xy, int n, float r, const float* keep, int nk, uint8_t bits = 0xff, bool span = false);
  // 라이다 면 아래 높이 칸 비트 (라이다 면 높이 칸보다 낮은 칸들)
  uint8_t below_lidar_bits() const;
  // 이번 걸음 아래층 명령(low_act) 앞에 깊이 열 점(cpts — 지역 계획기 거리 장 · 충돌 감시가 같이 씀) 뒤에 덧붙일 점 (지도 좌표 x, y 차례로 n 개).
  // 초음파 메아리 자리를 넣음. low_prepare 뒤 · low_act 앞에 부름. 깊이 층이 꺼져 있으면(cpts 없음) 아무것도 안 함 — 넣은 점 수를 돌려줌
  int add_points(const float* xy, int n);
  // 아래층 복구(hier_path.h path_recovery)가 포기해 피하는 목표 칸 목록을 비움 — 주행 목표가 새로 오면 (옛 목표 둘레를 계속 피하지 않게)
  void clear_gaveup();
  // 다음 low_prepare 에서 같은 목표로 경로를 다시 짜게 함 (복구 판정 path_recovery 도 돎 — 쉼 표시를 지움). 목표는 그대로
  void force_replan() { lowrl_[0].tgt_seen = -2; }
  // 경로 무게 경계(EnvCfg::path_r_mid — 막힘까지 이 거리 안 칸 무게 3, 그 밖 팽창 반경까지 2)를 바꿈. 주행 목표 동안만 (탐사는 env.yaml 값)
  void set_weight_mid(float r) { b_.cfg.path_r_mid = r; }
  // 지역 계획기 "그 자리 섬" 궤적 (EnvCfg::lp.ppl_hold — 추적한 사람이 있을 때 비켜 선 뒤 기다림). 주행 목표 동안만 켬 (탐사는 env.yaml 값)
  void set_people_hold(bool on) { b_.cfg.lp.ppl_hold = on ? 1 : 0; }
  // 10 차: 다리 짝 (EnvCfg::lp.trk_pair · trk_leg_w — 다리 폭 군집 둘을 사람 하나로). 주행 목표 동안만 켬 (탐사는 env.yaml 값 — 끔)
  void set_leg_pair(float pair_m, float leg_w) { b_.cfg.lp.trk_pair = pair_m; b_.cfg.lp.trk_leg_w = leg_w; }
  // 10 차: 사람 비켜나기 (EnvCfg::lp.ppl_escape · ppl_esc — 사람 길 위에 서 있게 되면 예측 거리를 늘리는 궤적은 됨). 주행 목표 동안만 (탐사는 env.yaml 값 — 끔)
  void set_people_escape(bool on, float gain_m) { b_.cfg.lp.ppl_escape = on ? 1 : 0; b_.cfg.lp.ppl_esc = gain_m; }
  // 10 차: 단단한 반지름 안에서 견줄 기준을 든 때로 붙듦 (EnvCfg::lp.inside_anchor). 주행 목표 동안만 (탐사는 env.yaml 값 — 끔)
  void set_inside_anchor(bool on) { b_.cfg.lp.inside_anchor = on ? 1 : 0; e_.lp_in = 0; }
  // 지역 계획기 "먼저 돌기" (EnvCfg::lp.turn_first — 당근이 90° 넘게 벗어나면 제자리 회전 먼저). 주행 목표 동안만 켬 (탐사는 env.yaml 값)
  void set_turn_first(bool on) { b_.cfg.lp.turn_first = on ? 1 : 0; }
  // 곧은 구간 (EnvCfg::path_seg_* — hier_path.h path_simplify: 웨이포인트 구간마다 직선으로 닿는 가장 먼 경로 칸까지, 상한 seg_cells 칸 · 무게 하한 w).
  // 주행 목표 동안만 바꿈 (탐사는 env.yaml action.path.straight)
  void set_straight(bool on, int seg_cells, int w) { b_.cfg.path_seg_far = on ? 1 : 0; b_.cfg.path_seg_max = seg_cells; b_.cfg.path_seg_w = w; }
  // 경로 따라가기 궤적이 제자리에서 도는 방향 차 (rad, EnvCfg::lp_trk_rot — 돌다가 출발하는 lp_trk_go 아래로는 안 내림). 주행 목표 동안만 바꿈
  void set_trk_rotate(float rad) { b_.cfg.lp_trk_rot = rad > b_.cfg.lp_trk_go ? rad : b_.cfg.lp_trk_go; }
  // 사람 추적 점 거름을 저장 지도로 (/map 값 0 ~ 100, −1 모름): 빈 칸(≤ free_thresh)이고 margin m 안에 막힘(≥ occ_thresh)이 없는 칸만 (EnvBatch::trk_mask).
  // on false 면 끔 (로봇 지도로 거름 — 탐사와 같음)
  void set_track_mask(const int8_t* occ, int w, int h, float res, float ox, float oy, int occ_thresh, int free_thresh, float margin, bool on);
  // 추적 점 거름에서 오래 맞은 칸을 뺌 (8 차): 칸마다 "라이다 점이 맞은 시간"을 시간 상수 tau_s 로 잊으며 쌓아 thr_s 넘으면(둘레 한 칸까지) 멈춘 물체로 — 저장 지도에 없는
  // 벤치 · 책상 다리가 보는 쪽에 따라 한 추적으로 모여 움직이는 것처럼 잡히던 것. 디딘 발(2 s 쯤)이나 지나가는 사람은 thr_s 에 못 미침. set_track_mask 뒤 걸음마다
  // from_lmap: 탐사 모드 — 저장 지도 거름 대신 로봇 지도 규칙(lp_track 기본과 같음)을 바탕으로 걸음마다 다시 그림
  void update_track_persist(float tau_s, float thr_s, float range, bool from_lmap = false);
  // 9 차: 추적 점 거름에 '빈 칸으로 보인 적' 조건을 더함 — 라이다 빔이 그 칸을 지나간 시간(맞은 칸 free_back_m 앞까지)을 tau_s 로 잊으며 쌓아 min_s 넘은 칸만.
  // 움직이는 것 찾기의 빈 칸 → 막힘 바뀜 (Wang 외 2007 SLAMMOT · Vu 외 2007): 가구 다리 · 모서리 · 벽 너머 칸은 빈 증거가 없어 사람으로 안 잡힘. min_s ≤ 0 이면 끔 (8 차 꼴)
  void set_track_free(float tau_s, float min_s, float back_m) { free_tau_s_ = tau_s; free_min_s_ = min_s; free_back_m_ = back_m; }
  void clear_track_mask() { b_.trk_mask = nullptr; tp_full_ = true; }
  // 10 차: 비워진 칸 — 추적 거름을 통과한 라이다 맞음(빈 칸으로 보이던 곳에 새로 든 것)이 있던 칸이, 둘레 nb_m 안에 맞음 없이 빈 칸으로 n_free 장 이어 보이면
  // (맞은 지 mem_s 안 · 지금 거름 통과 맞음이 keep_m 안에 없을 때) 그 칸 가운데를 vacated() 에 냄 — 지나간 사람 · 옮긴 물체의 자리 (update_track_persist 안, set_track_free 가 켜져 있을 때). mem_s ≤ 0 이면 끔
  void set_vacate(float mem_s, int n_free, float nb_m, float keep_m) { vac_mem_s_ = mem_s; vac_n_ = n_free; vac_nb_m_ = nb_m; vac_keep_m_ = keep_m; }
  const std::vector<float>& vacated() const { return vac_xy_; }
  // 10 차: 경로 계획에서 뺄 칸 (EnvBatch::plan_skip) — 점 xy n 개 (움직이는 사람 자리) 둘레 r m 안의 저장 지도 빈 칸(set_track_mask 바탕 — 막힘 margin 밖)만.
  // n 0 이면 끔. set_track_mask 가 없으면(저장 지도 없음) 끔
  void set_plan_skip(const float* xy, int n, float r);

  // 9 차: 추적이 이어 맞을 때 군집 가운데가 예측에서 jump_m 넘게 뛰면 그 추적을 처음부터 (low_act 안 lp_track 바로 뒤 — vet_tracks). 0 이면 끔
  void set_track_jump(float jump_m) { jump_m_ = jump_m; }
  long track_jumps() const { return n_jump_; }
  // 진단 (10 차 — 추적 점 거름이 어디서 빼는지): 라이다 각도 칸 k 의 점 (지도 자세, 추적 거리 안) 자리와 거름 비트 — 1 바탕(저장 지도 · 로봇 지도 빈 칸) ·
  // 2 오래 맞은 칸 아님 · 4 빈 칸으로 본 적 있음 · 8 마지막 거름 통과 (lp_track 이 쓴 값). 점 없음 · 거리 밖 −1
  int track_point(int k, float* x, float* y) const;
  // 지도 틀이 Δ 만큼 바뀜 (odom 에 붙은 점: p' = R(dth) p + (dx, dy)) — 로봇 둘레 radius 안 깊이 층 표시 · 사람 추적을 옮김 (8 차, 지역 층을 odom 틀로 두는 것과 같은 뜻).
  // 돌려줌: 값이 바뀐 칸 수
  int shift_local(double dx, double dy, double dth, float radius);
  // 지역 계획기 속도 · 틈 비용 무게 · 막힘 곁 감속 거리 (EnvCfg::lp.w_v · w_clr · slow_dist). 주행 목표 동안만 바꿈 (탐사는 env.yaml 값 — 탐사 표준 묶음으로 맞춘 값)
  void set_lp_speed(float w_v, float w_clr, float slow_dist) { b_.cfg.lp.w_v = w_v; b_.cfg.lp.w_clr = w_clr; b_.cfg.lp.slow_dist = slow_dist; }
  // 목표 칸이 막혔을 때 받아들이는 먼 허용 (EnvCfg::path_goal_far — env.yaml goal_far_tolerance). 주행 목표 동안 노드 도착 판정(nav_arrive_far_m)과 같게
  void set_goal_far(float r) { b_.cfg.path_goal_far = r; }
  // 경로 미리 보기: 로봇에서 경로를 따라 from ~ dist m 사이 경로 칸 둘레 계획 반경 안에 막힘(지도 · 약한 막힘 · 깊이 층 — path_lethal)이 새로 생겼나.
  // 생겼으면 노드가 다음 계획을 기다리지 않고 바로 다시 짬 (깊이로 본 낮은·매달린 물체 앞에서 가까이 가기 전에 돌아감)
  bool path_ahead_blocked(float from, float dist) const;
  // 지역 계획기가 고른 궤적 (보기용): on 이면 low_act 마다 lp_viz() 에 [n, x0, y0, …]
  void set_lp_viz(bool on) { lp_viz_.assign(on ? 1 + 2 * sim::kLpN : 0, 0.f); b_.lp_viz = on ? lp_viz_.data() : nullptr; }
  const float* lp_viz() const { return b_.lp_viz; }
  const sim::LpTracks& tracks() const { return e_.trk; }

  // 걸음마다 계층형 후보 8 칸(cand() · cand_cur())을 셀지 — 시뮬 기준선 위층 fuel · slot0 만 씀 (low_explore_check · low_explore_replay — 노드는 끔). 끄면 빈 칸(−1).
  // 기본 켬 (시뮬과 같은 후보 — low_explore_check 가 비트 비교)
  void set_obs(bool hier) { obs_hier_ = hier; }
  // 이 걸음 관측의 프론티어 찾기 결과 (후보 뽑기 cand::build 가 같은 입력이면 다시 안 찾음). 깊이 층이 바뀌면(low_prepare) 무효 — nullptr
  const sim::ReachKeep* reach_keep() const { return keep_.valid ? &keep_ : nullptr; }
  // 걸음 사이 프론티어 칸 판정 기억 (mdp/frontier_cache.h — 기본 켬, 값은 같음). every > 0: 그 걸음마다 기억 전체를 처음부터 다시 센 값과 견줌 (다르면 n_bad · 전부 다시)
  void set_frontier_cache(bool on, int check_every = 0) { keep_.use_cache = on; keep_.cache.check_every = check_every; }
  const mdp::FrontierCache& frontier_cache() const { return keep_.cache; }

 private:
  void obs();
  void track_floor();
  bool floor_on_ = false;
  float floor_dev_ = 0.05f, floor_dz_ = 0.03f, floor_rms_ = 0.008f;
  int floor_min_ = 300;
  float base_cp_ = 1.f, base_sp_ = 0.f, base_z_ = 0.f;   // 설정 숙임 cos · sin · 높이
  FloorNow floor_;
  sim::EnvBatch b_{};
  sim::MapDev m_{};
  sim::EnvState e_{};
  sim::Shared sh_{};
  int done_ = 0;
  float slot_ = -1.f;
  bool cam_ran_ = false;          // 이번 low_prepare 에서 깊이 층(cpts)을 새로 셈
  int extra_at_ = -1, extra_n_ = 0;   // add_points 가 지난번 넣은 자리 · 수
  bool obs_hier_ = true;
  sim::ReachKeep keep_;
  // 메모리 (EnvBatch 포인터가 가리킴)
  std::vector<uint8_t> grid_;
  std::vector<int16_t> lmap_;
  std::vector<uint32_t> marks_, trail_;
  std::vector<uint8_t> depth_, cvox_, cldep_, wall_ring_;
  std::vector<uint16_t> cseen_, shift_seen_;   // 깊이 층 칸 마지막 표시 걸음 (EnvBatch::cseen) · shift_local 옮김 칸
  std::vector<float> ring_, cpts_, lp_viz_;
  std::vector<int> keep_cells_;
  std::vector<uint8_t> trk_mask_, trk_base_, trk_hit_;
  std::vector<int> clear_cells_;
  std::vector<uint8_t> shift_buf_;
  std::vector<float> trk_pers_, trk_free_;
  std::vector<uint8_t> trk_seen_, trk_why_;
  std::vector<int32_t> vac_hit_;    // 칸마다 거름 통과 맞음이 이어진 마지막 걸음 (−1 없음)
  std::vector<uint8_t> vac_cnt_;    // 그 뒤 둘레 맞음 없이 빈 칸으로 본 장 수
  std::vector<float> vac_xy_;
  float vac_mem_s_ = 0.f, vac_nb_m_ = 0.1f, vac_keep_m_ = 0.6f;
  std::vector<int> vac_now_;
  std::vector<uint8_t> plan_skip_;
  std::vector<int> plan_skip_cells_;
  int vac_n_ = 3;
  float free_tau_s_ = 4.f, free_min_s_ = 0.f, free_back_m_ = 0.1f;
  // update_track_persist 가 도는 칸 범위 (2026-11-23 CPU): 위 칸 배열들이 0 이 아닐 수 있는 칸(로봇 지도 건드린 범위 kb · 저장 지도 거름 바탕 ·
  // 지금까지 라이다가 맞은 칸 · 빔이 지나간 칸)을 모은 사각형 — 줄지 않음. 그 밖 칸은 값이 늘 0 이라(0 × 잊음 + 0 = 0) 지도 전체(512² 칸)를
  // 장마다 여러 번 돌던 것과 결과가 비트까지 같다. 배열을 새로 잡거나 · 모드 · 거름 · 창이 바뀌면 한 번 전체를 돈다 (tp_full_)
  struct CellRect {
    int x0 = 1 << 30, y0 = 1 << 30, x1 = -1, y1 = -1;   // 칸 범위 (끝 포함), 비면 x1 < x0
    void grow(int ax0, int ay0, int ax1, int ay1) {
      if (ax1 < ax0 || ay1 < ay0) return;
      x0 = ax0 < x0 ? ax0 : x0; y0 = ay0 < y0 ? ay0 : y0;
      x1 = ax1 > x1 ? ax1 : x1; y1 = ay1 > y1 ? ay1 : y1;
    }
    void add(int x, int y) { grow(x, y, x, y); }
  };
  CellRect tp_rect_, tp_base_rect_;
  bool tp_full_ = true, tp_lmap_ = false;
  float tp_free_min_ = -1.f;
  int tp_gw_ = -1, tp_gh_ = -1;
  void vet_tracks();
  float jump_m_ = 0.f;
  long n_jump_ = 0;
  float vt_x_[sim::kTrk] = {}, vt_y_[sim::kTrk] = {}, vt_vx_[sim::kTrk] = {}, vt_vy_[sim::kTrk] = {}, vt_p0_[sim::kTrk] = {}, vt_p1_[sim::kTrk] = {}, vt_p2_[sim::kTrk] = {};
  int32_t vt_hit_[sim::kTrk] = {};
  std::vector<int32_t> done_buf_, cand_, cand_cur_;
  std::vector<sim::EpInfo> ep_;
  // 아래층 걸음 길 (env_host.cpp 가 cfg.low_rl 일 때 잡는 칸과 같은 것)
  std::vector<sim::LowRl> lowrl_;
  std::vector<sim::LowCmd> lowcmd_;
  std::vector<sim::LowEp> lowep_;
};

}  // namespace limo_fire_explore
