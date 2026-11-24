// 실물 합친 탐사 노드(위층 + 아래층 규칙 추종기 — limo_fire_explore explorer) == CPU 시뮬 합친 탐사 (combine_run --upper fuel|slot0 와 같은 설정).
// 실물 노드의 위층은 규칙(--upper cand — 후보 0 번 · 지금 목표 붙듦, Ctl::cand_pick) 하나 — fuel · slot0 은 시뮬 기준선 (같은 Ctl 코드라 비교는 그대로 뜻이 있음).
// 시뮬(환경 하나, CPU 참조판)과 RobotEnv(합친 탐사 모드)가 각자 자기 상태로 위층 결정(scripts/low_explore_ctl.h — combine_run 의 환경 하나 몫)을 하고,
// 걸음마다 시뮬 라이다 장·감각·깊이를 RobotEnv 에 넣어 두 쪽의 위층 명령(목표 칸·follow)·준비 뒤 경로(목표 칸·경로 점)·명령(v, ω)·판 끝을 비트 비교한다.
// 아래층은 두 쪽 다 규칙 추종기 (준비 단계 행동 칸 = 위층 Ctl::slot() — combine_run 의 act[0], RobotEnv::low_act 계층형 가지). 관측 설정은 env.yaml 그대로.
//   low_explore_check <장면.scene> … [--steps 1500] [--seed 1] [--people 0] [--upper fuel|slot0|cand] [--fuel-v 0.981 --fuel-w 3.232 --fuel-t0 0.10] [--fuel-time 1 --fuel-global 1 --fuel-vp 1]
//   --upper cand: 실물 노드 위층 (후보 scripts/cand_view.h + 규칙 Ctl::cand_pick). --cand 는 결정마다 후보 생성을 두 쪽에서 따로 돌려 비트 비교 · 시간 · 안정성
//   --upper slot0: combine_run --upper slot0 (피하지 않는 첫 후보 · stick — 기준선, 실물 노드에는 없음)
//   fuel 기본 = 실물 노드가 fuel 을 갖던 때의 config/explorer.yaml (시간 + 전역 + 시점, 붙들기 0.2, 시점 자격 0.75 m · 0.21 m). --fuel-hyst · --fuel-vp-min · --fuel-vp-clear · --fuel-first 로 바꿈
//   --contact-log 파일: 판이 닿음(2)으로 끝나면 몸통 8 cm 안 막힌 칸(정답 격자)이 라이다 높이 형상인지 · 로봇 지도·깊이 층이 알았는지 · 그 형상 물체·높이 · 마지막 2 s 자취,
//     진행 없음(6)으로 끝나면 마지막 65 s 를 1 s 마다 (자세·목표·경로·시계·닫힘·지나온 거리). LOW_CHECK_NNEW=파일: 걸음마다 새로 안 칸·새 막힘·속도·경로·계획 단계·검사 멈춤
//   --log 파일: 시뮬 쪽 결정마다 한 줄 (판·시각·목표·바뀜·뜀·목표 없음 까닭·닫힘) — 실물 녹화 low_explore_replay --log 와 같은 꼴로 견줌
//   --ep-log · --lat-log · --time-log · --vid-log 파일: 판 끝마다 한 줄 (아래 선언 주석) · 그림용 기록. --max-ep N: N 판에서 멈춤
// 지도 자세 오차는 끈다 (실물 노드는 지도 자세를 그대로 받으므로). 판이 끝나면 둘 다 새 판 (위층 기억도 비움).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "env_api.h"
#include "limo_fire_explore/robot_env.h"
#include "coverage.h"
#include "low_explore_ctl.h"
#include "cand_view.h"
#include "cand_quality.h"

namespace {
constexpr int kRoughDone = 11;   // --ep-log 끝 코드: 후보 모드 "대충 다 앎" (Ctl::rough_done)
// 대충 앎 넓이 (사용자 목표 잣대): 정답 바닥 칸이 든 0.5 m 굵은 칸 가운데 그 바닥 칸의 20 % 이상을 로봇 지도가 아는 칸 몫 (scripts/coverage.h 의 "0.5 m @ 20 %" 와 같은 뜻)
double rough_cover(const int16_t* L, int stride, const uint8_t* grid, int gw, int gh, float res) {
  const int B = std::max(1, (int)std::lround(0.5f / res)), bw = (gw + B - 1) / B, bh = (gh + B - 1) / B;
  std::vector<int> fl((size_t)bw * bh, 0), kn((size_t)bw * bh, 0);
  for (int y = 0; y < gh; ++y)
    for (int x = 0; x < gw; ++x)
      if (grid[(size_t)y * gw + x] & sim::kCellFloor) {
        const int q = (y / B) * bw + x / B;
        fl[q] += 1;
        kn[q] += L[(size_t)y * stride + x] != mdp::kUnknownL;
      }
  int nb = 0, nk = 0;
  for (size_t q = 0; q < fl.size(); ++q) if (fl[q] > 0) { ++nb; nk += kn[q] * 5 >= fl[q]; }
  return nb ? (double)nk / nb : 0.0;
}
// 실물 쪽 걸음 시간 (이 기기 한 코어) — RobotEnv::step(라이다 장 → 지도·관측·닫힘) · low_prepare · 위층 결정(Ctl::decide)
double t_step = 0, t_obs = 0, t_dec = 0, t_dec_max = 0, t_act = 0, t_act_max = 0;   // t_act: 아래층 명령 (RobotEnv::low_act — 추종기·지역 계획기)
long n_reuse = 0;   // 실물 쪽 후보 뽑기가 같은 걸음 관측의 프론티어 찾기를 쓴 결정 수 (RobotEnv::reach_keep)
long n_step = 0, n_tdec = 0;
struct Tap : sim::CpuTap {
  limo_fire_explore::RobotEnv* robot = nullptr;
  limo_fire_explore::Scan sc;
  bool have = false;
  void scan(int, const sim::EnvState& e, const sim::Shared& sh, const std::vector<float>& r, const std::vector<float>& inten) override {
    sc.ranges = r;
    sc.intensities = inten;
    sc.angle_min = -0.5f * e.noise.fov;
    sc.angle_increment = sh.inc;
    sc.n_rev = sh.scan.n_rev;
    sc.scan_time = e.noise.scan_time;
    sc.time_increment = e.noise.scan_time / sh.scan.n_rev;
    sc.x = e.x + e.ex;
    sc.y = e.y + e.ey;
    sc.th = e.th + e.eth;
    sc.w = e.w;
    have = true;
  }
  void step_end(int, const sim::EnvState& e) override {
    if (!have) throw std::runtime_error("걸음에 라이다 장이 없음");
    limo_fire_explore::Proprio p;
    p.wheel_v = e.drive.wv;
    p.wheel_vy = e.drive.wvy;
    p.wheel_w = e.drive.ww;
    p.gyro_z = e.gyro;
    for (int i = 0; i < 7; ++i) p.imu[i] = e.imu.out[i];
    { const auto t0 = std::chrono::steady_clock::now(); robot->step(p, sc); t_step += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); ++n_step; }
    have = false;
  }
};
}  // namespace

int main(int argc, char** argv) {
  setenv("SIM_EXACT", "1", 0);
  std::vector<std::string> scenes;
  std::string env_path = SIM_CONFIG_DIR "/env.yaml", model_path = SIM_CONFIG_DIR "/sensor_model.yaml";
  int steps = 1500, people = 0;
  uint64_t seed = 1;
  bool use_fuel = true, use_cand = false, node_obs = false, fc_on = true;
  int fc_check = 0;
  long tl_n = 0, tl_fast = 0, tl_zero = 0, tl_zero_k[sim::kLowKinds] = {}, tl_stuck_run = 0, tl_stuck_max = 0, tl_stuck_long = 0, tl_plan_n = 0, tl_back = 0, tl_spin = 0;   // --time-log 몸통 속도 몫 (걸음 · v ≥ 0.9 · v < 0.05 · 그 분류별) · 충돌 검사로 선 토막 · 뒤로(v < −0.02) · 제자리 회전(|v| < 0.05, |ω| > 0.3)
  double tl_plan_ms = 0.0, tl_plan_max = 0.0;   // --time-log 계획 단계를 돈 준비(low_prepare) 시간
  // --time-log 왕복 계측: 목표 바뀜 중 두 번 전 목표(1 m 안)로 되돌아감 · 몸통이 이미 지난 0.5 m 칸을 10 s 넘게 지나 다시 지난 거리 · 이동 거리
  long tl_flip = 0, tl_sw_score = 0, tl_sw_gone = 0, tl_sw_renum = 0, tl_flip_far = 0, tl_rev = 0;   // + 되돌아감 중 A·B 가 1.5 m 넘게 떨어진 것 · 목표 바뀜 중 로봇에서 본 새 목표 방향이 옛 목표와 90° 넘게 다른 것
  // --time-log 목표 없음 회전 까닭 (걸음): '대충 다 앎' 기다림 중 · 후보 0 인데 대충 다 앎 아님 (그중 쉬는 덩어리가 모두 로봇 곁) · 후보는 있는데 모두 최근 실패·피함.
  //   그리고 '대충 다 앎' 상태가 새 후보로 깨진 수
  long tl_ng_rough = 0, tl_ng_empty = 0, tl_ng_near = 0, tl_ng_fail = 0, tl_rough_brk = 0;
  long tl_straight = 0, tl_wflip = 0, tl_stopgo = 0;   // --time-log 주행 꼴: 곧게 감 걸음 · 도는 쪽 뒤집힘 · 가다가 섬
  // --time-log 정답 충돌 (시뮬 몸통이 정답 형상 · 사람과 겹친 걸음 — 닿음 신호가 놓친 것까지): 걸음 수 · 사건 수(이어진 걸음은 하나) · 그중 사람
  long tl_gt_steps = 0, tl_gt_ev = 0, tl_gt_ppl = 0;
  int tl_gt_prev = 0;
  int tl_wsign = 0, tl_moving = 0;
  double tl_vsum = 0.0;
  int tl_rough_prev = -1;
  double tl_revisit = 0.0, tl_path = 0.0, tl_px = 0.0, tl_py = 0.0;
  int tl_g1 = -1, tl_g2 = -1;   // 직전 목표 · 그 앞 목표 (칸)
  std::vector<int32_t> tl_last;  // 0.5 m 칸마다 마지막으로 지난 걸음 (−1 안 지남)
  std::string vid_log;    // --vid-log 접두: 그림용 기록 (0.5 s 마다 참 자세 · 지도 자세 · 목표 · 경로 · 명령 · 사람 → 접두.frames.tsv, 로봇 지도 0 모름 · 1 빈 · 2 막힘 → 접두.maps.bin)
  std::string trace_log;  // --trace-log 파일: 걸음(0.1 s)마다 한 줄 — 걸음 · 참 자세 x y th · 참 몸통 v ω · 명령 v ω · 걸음 분류(low_task.h kLow*) · 목표 x y · 경로 점 수 · 지금 구간 ·
                          //   다음 경로 점 x y · 위층 목표 번호 (주행 꼴을 걸음 단위로 볼 때 — 왜 느렸나 · 어디서 섰나)
  std::string time_log;   // --time-log (끝 세 칸 = 정답 충돌 걸음 · 사건 · 그중 사람 — 2026-11-25): 판 끝마다 아래층 걸음 분류(low_task.h kLow* 17 칸 걸음 수) · 이동 거리 · 도착 전 버린 구간 걸음·거리 · 남았던 거리 · 목적지 수 (실물 쪽 RobotEnv LowEp — 시간 손실 분해)
                          //   … 끝 칸들: 되돌아감 · 다시 지난 거리 · 이동 · 바뀜 까닭 3 · 목표 없음 회전 까닭 4 (대충 다 앎 기다림 · 후보 0 · 그중 곁 · 모두 실패) · 대충 다 앎 깨짐 ·
                          //   먼 되돌아감(A·B 1.5 m 넘게) · 방향 뒤집힘(옛 · 새 목표 방향 90° 넘게) — 아래 fprintf 차례 그대로
  // --lat-log: 판 끝마다 (판 · 끝 코드 · 끝 시각 · 정답 바닥 칸 수 · 덮음 지표 9 개(가는 칸, 굵은 0.5 m × 문턱 0.1/0.2/0.3/0.5, 굵은 1.0 m × 같은 문턱 — scripts/coverage.h)를
  //   1 s 마다: 지표 사이 ; 값 사이 ,)
  // --ep-log: 판 끝마다 한 줄 (판 · 끝 코드 · 시각 s · 위층 결정 · 목표 바뀜 · 대충 앎 넓이 · 지나온 길 · 경로 목표 바뀜) — --max-ep N 판에서 멈춤
  std::string ep_log, lat_log, contact_log;
  int max_ep = 0;
  float rerun_s = 0.f;     // --rerun S [0|1]: '대충 다 앎' 으로 끝난 판을 노드처럼 다시 켬 (위층만 새로 — 지도 · 본 칸은 그대로 = 노드 rerun_keep_margin_m 가지,
                           //   1 = 실패 자리 이어 받음) · S 초까지 재고 끝. 노드의 /map 채움은 없음
  int rerun_keep = 0;
  bool close_lidar = false;
  bool cand_on = false, open_scene = false;
  std::string cand_dump;
  int cand_every = 20;
  cand::Opt co;
  int cand_commit = -1;   // --cand-commit (음수 = lxc::Params 기본 — 실물 노드와 같음)
  float hold_min = -1.f, hold_frac = -1.f;   // --hold-* (음수 = lxc::Params 기본)
  int idle_steps = -1;    // --idle-steps (음수 = lxc::Params 기본)
  std::string logp;   // --log: 시뮬 쪽 결정마다 한 줄 (판 · 시각 · 목표 · 바뀜 · 뜀 · 목표 없음 까닭 · 닫힘) — 실물 녹화 low_explore_replay --log 와 견줌
  fu::Opt fo;
  fo.time = fo.global = fo.vp = true;   // 고른 조합 (scripts/README "combine_run — 위층 fuel": 시간 + 전역 + 시점)
  fo.v_eff = 0.981f;
  fo.w_eff = 3.232f;
  fo.t0 = 0.10f;
  fo.hyst = 0.2f;      // 실물 노드가 fuel 위층을 갖던 때(~2026-11-17)의 기본 fuel_hyst · fuel_vp_min · fuel_vp_clear
  fo.vp_min = 0.75f;
  fo.vp_clear = 0.21f;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto nx = [&]() -> std::string { if (i + 1 >= argc) throw std::runtime_error(a + " 뒤에 값"); return argv[++i]; };
    if (a == "--steps") steps = std::stoi(nx());
    else if (a == "--seed") seed = std::stoull(nx());
    else if (a == "--people") people = std::stoi(nx());
    else if (a == "--env") env_path = nx();
    else if (a == "--log") logp = nx();
    else if (a == "--open-scene") open_scene = true;   // 닫히지 않은 장면도 (실물 방 재현 room_run 장면 — 판 끝은 로봇 지도만 봄)
    else if (a == "--cand") cand_on = true;
    else if (a == "--cand-dump") { cand_on = true; cand_dump = nx(); }   // 결정 --cand-every 째마다 지도·후보 그림 재료 (cand_quality.h dump)
    else if (a == "--cand-every") cand_every = std::stoi(nx());
    else if (a == "--cand-gain-m") co.gain_m = std::stof(nx());
    else if (a == "--cand-algo") {   // 후보 만드는 법 (cand::Algo — 기본 view)
      const std::string v = nx();
      const char* nm[] = {"view", "center", "nearest", "tour", "decay", "sector"};
      co.algo = -1;
      for (int k = 0; k < 6; ++k) if (v == nm[k]) co.algo = k;
      if (co.algo < 0) throw std::runtime_error("--cand-algo 는 view · center · nearest · tour · decay · sector");
    }
    else if (a == "--cand-k") co.k = std::stoi(nx());
    else if (a == "--cand-vp-min") co.vp_min = std::stof(nx());
    else if (a == "--cand-margin") co.margin = std::stof(nx());
    else if (a == "--cand-coarse") co.coarse_m = std::stof(nx());
    else if (a == "--cand-commit") cand_commit = std::stoi(nx());
    else if (a == "--cand-keep") co.keep = std::stof(nx());
    else if (a == "--cand-w-eff") co.w_eff = std::stof(nx());
    else if (a == "--idle-steps") idle_steps = std::stoi(nx());    // 목표가 없을 때 결정 주기 (걸음)
    else if (a == "--hold-min") hold_min = std::stof(nx());        // 자리 붙들기 (--cand-commit 2): 쓸모없어짐 넓이 (m²)
    else if (a == "--hold-frac") hold_frac = std::stof(nx());      //   고를 때 넓이의 몫
    else if (a == "--cand-known") co.known_frac = std::stof(nx());
    // 위층 결정 때마다 후보 생성(scripts/cand_view.h)을 두 쪽에서 — 비트 비교 · 시간 · 안정성 (주행은 그대로)
    else if (a == "--close-lidar") close_lidar = true;   // 닫힘을 라이다 지도만으로 (EnvCfg::low_explore 2 — 실물 노드 close_lidar)
    else if (a == "--node-obs") node_obs = true;   // 실물 쪽 RobotEnv 를 노드처럼 (set_obs — cand_view 후보 위층이면 계층형 후보 끔) — 그래도 시뮬과 같은지
    else if (a == "--fc-check") fc_check = std::stoi(nx());   // 실물 쪽 걸음 사이 프론티어 칸 판정 기억을 N 걸음마다 처음부터 다시 센 값과 견줌 (frontier_cache.h)
    else if (a == "--no-fc") fc_on = false;                   // 실물 쪽 기억 끔 (걸음마다 처음부터)
    else if (a == "--upper") { const std::string u = nx(); if (u != "fuel" && u != "slot0" && u != "cand") throw std::runtime_error("--upper 는 fuel · slot0 · cand"); use_fuel = u == "fuel"; use_cand = u == "cand"; }
    else if (a == "--ep-log") ep_log = nx();
    else if (a == "--contact-log") contact_log = nx();
    else if (a == "--lat-log") lat_log = nx();
    else if (a == "--time-log") time_log = nx();
    else if (a == "--vid-log") vid_log = nx();
    else if (a == "--trace-log") trace_log = nx();
    else if (a == "--max-ep") max_ep = std::stoi(nx());
    else if (a == "--rerun") { rerun_s = std::stof(nx()); rerun_keep = std::stoi(nx()); }
    else if (a == "--fuel-v") fo.v_eff = std::stof(nx());
    else if (a == "--fuel-w") fo.w_eff = std::stof(nx());
    else if (a == "--fuel-t0") fo.t0 = std::stof(nx());
    else if (a == "--fuel-hyst") fo.hyst = std::stof(nx());
    else if (a == "--fuel-vp-min") fo.vp_min = std::stof(nx());
    else if (a == "--fuel-vp-clear") fo.vp_clear = std::stof(nx());
    else if (a == "--fuel-first") fo.first = std::stoi(nx()) != 0;
    else if (a == "--fuel-time") fo.time = std::stoi(nx()) != 0;
    else if (a == "--fuel-global") fo.global = std::stoi(nx()) != 0;
    else if (a == "--fuel-vp") fo.vp = std::stoi(nx()) != 0;
    else scenes.push_back(a);
  }
  if (scenes.empty()) {
    std::fprintf(stderr, "low_explore_check <장면.scene> … [--upper fuel|slot0|cand] [--steps 1500] [--seed 1] [--people 0] [--fuel-*]\n");
    return 2;
  }
  try {
    sim::EnvHostCfg hc = sim::load_env_cfg(env_path);
    // combine_run.cpp:224-231 와 같은 설정 (max_steps 는 판 길이라 관측과 무관 — 여기서는 env.yaml 그대로)
    hc.cfg.action_mode = sim::kActPath;
    hc.cfg.low_stat = hc.cfg.low_task = hc.cfg.low_rl = 1;
    hc.cfg.low_explore = close_lidar ? 2 : 1;
    hc.cfg.pe_xy = hc.cfg.pe_yaw = 0.f;
    const sim::LidarModel lidar = sim::load_lidar_model(model_path);
    std::vector<sim::World> worlds;
    for (const auto& p : scenes) worlds.push_back(sim::build_world(p, sim::load_scene(p), hc, !open_scene));
    // --contact-log: 판이 닿음(끝 코드 2)으로 끝나면 무엇에 닿았는지 — 몸통 둘레 막힌 칸(정답 격자)마다 라이다 높이 형상이 있는지 · 로봇 지도·깊이 층이 알았는지, 마지막 2 s 자취
    std::vector<std::vector<uint8_t>> lid_geo;   // 세계마다 라이다 높이(lidar_z ± 1 cm) 형상이 지나는 칸
    if (!contact_log.empty())
      for (const auto& W : worlds) {
        std::vector<uint8_t> g((size_t)W.gw * W.gh, 0);
        for (const sim::Tri& t : W.scene.tris) {
          const float lo = std::min(t.a.z, std::min(t.b.z, t.c.z)), hi = std::max(t.a.z, std::max(t.b.z, t.c.z));
          if (lo > hc.cfg.lidar_z + 0.01f || hi < hc.cfg.lidar_z - 0.01f) continue;
          const float x0 = std::min(t.a.x, std::min(t.b.x, t.c.x)), x1 = std::max(t.a.x, std::max(t.b.x, t.c.x));
          const float y0 = std::min(t.a.y, std::min(t.b.y, t.c.y)), y1 = std::max(t.a.y, std::max(t.b.y, t.c.y));
          for (int y = (int)std::floor((y0 - W.oy) / hc.cfg.res); y <= (int)std::floor((y1 - W.oy) / hc.cfg.res); ++y)
            for (int x = (int)std::floor((x0 - W.ox) / hc.cfg.res); x <= (int)std::floor((x1 - W.ox) / hc.cfg.res); ++x)
              if (x >= 0 && y >= 0 && x < W.gw && y < W.gh) g[(size_t)y * W.gw + x] = 1;   // 삼각형 상자 (넉넉히)
        }
        lid_geo.push_back(std::move(g));
      }
    struct Trace { int step; float x, y, th, v, w, cv, cw; int goal, p_n, p_i, since_occ, closed, why; };
    std::vector<Trace> trace;
    sim::set_cpu_threads(1);
    sim::Env cpu(hc, worlds, lidar, 1, seed, false);
    if (people > 0) cpu.set_people_max(std::vector<int>(1, people));
    cpu.reset();
    std::vector<sim::EnvState> st;
    cpu.get_state(st);
    limo_fire_explore::RobotEnv robot(hc);
    const int AW = mdp::act::DIM, K = mdp::hier::K;
    lxc::Params lp = lxc::Params::from_cfg(hc.cfg);
    lp.fuel = fo;
    lp.use_fuel = use_fuel;
    lp.use_cand = use_cand;
    if (node_obs) robot.set_obs(!lp.use_cand);
    robot.set_frontier_cache(fc_on, fc_check);   // 실물 노드(explorer_node.cpp)와 같은 규칙 (obs_all false)
    lp.cand = co;
    if (cand_commit >= 0) lp.cand_commit = cand_commit;
    if (idle_steps >= 0) lp.idle_steps = idle_steps;
    if (hold_min >= 0.f) lp.hold_min_m2 = hold_min;
    if (hold_frac >= 0.f) lp.hold_frac = hold_frac;
    lxc::Ctl cs(lp), cr(lp);
    const double dt = (double)hc.cfg.substeps * hc.cfg.dt;
    std::vector<std::vector<float>> l_cov;   // 덮음 값들, 1 s 마다 (판 끝까지)
    covm::Coverage cov;
    int cov_map = -1;
    fu::Diag dgs;
    cs.set_diag(&dgs);
    FILE* lf = logp.empty() ? nullptr : std::fopen(logp.c_str(), "w");
    if (lf) std::fprintf(lf, "ep\tt_s\tstep\tcmd_why\ttgt\tchanged\tjump_m\trobot_tgt_m\tn_clu\tn_node\tno_goal_why\tclosed\tcur_id\told_id_in_list\tn_cand\tx\ty\tth\n");
    int prev_cell = -2;
    fu::Work ws, wr;
    Tap tap;
    tap.robot = &robot;
    std::vector<int16_t> lm;
    std::vector<uint32_t> tr;
    std::vector<uint8_t> vox, img, ldep;
    std::vector<float> pts;
    std::vector<sim::EnvState> st_prep;
    std::vector<int32_t> cand, ccur;
    std::vector<sim::LowRl> R;
    std::vector<sim::LowEp> L;
    sim::World rw;   // RobotEnv 지도 창 (gw · gh · ox · oy 만)
    // --cand: 후보 생성 두 쪽 (시뮬 Env 값 · RobotEnv 값) · 안정성 (3 결정 뒤에도 같은 후보가 남나)
    cand::Mem cms, cmr;
    cand::Work cws, cwr;
    struct Snap { std::vector<int> id, vp; };
    std::vector<Snap> hist, hhist;   // 새 후보 · 환경 hier 후보 (최근 결정들)
    candq::Acc qacc;
    long g_chosen = 0, g_fail[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0}, g_reach = 0, g_end[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0}, g_refail = 0;
    int c_sig = 0, c_last_dec = 0;
    long c_pocket = 0, c_dec = 0, c_diff = 0, c_n = 0, c_rot = 0, c_none = 0, c_dorm = 0, c_near = 0, c_kept = 0;
    double c_ms = 0, c_ms_max = 0, c_part[6] = {0, 0, 0, 0, 0, 0};
    long s_n = 0, s_same = 0, h_n = 0, h_same = 0;   // 3 결정 뒤에도 남음 (새: 같은 번호 · 같은 칸 / hier: 1.5 m 안 후보 있음)
    double s_move = 0, h_move = 0;
    long s_alive = 0, h_alive = 0, s_m15 = 0;
    long ep_dec0 = 0, ep_sw0 = 0;
    double ep_path = 0, ep_px = 0, ep_py = 0;   // --ep-log: 이 판 지나온 길 (m, 참 자세)
    long ep_gsw = 0;                            // --ep-log: 이 판 경로 목표 칸(EnvState::goal_cell)이 다른 칸으로 바뀐 수 (위층 방식과 무관한 같은 잣대)
    int ep_goal = -1;   // --ep-log: 이 판 시작 때 셈
    int rr_phase = 0, rr_t0 = 0;   // --rerun: 0 첫 판 · 1 다시 켠 뒤 · 2 끝
    long rr_dec = 0, rr_cand = 0;
    double rr_p0 = 0.0;
    bool rr_first = false;
    long n_obs = 0, d_path = 0, d_cmd = 0, d_dec = 0, n_dec = 0, n_ep = 0, why_n[3] = {0, 0, 0}, n_sw = 0;
    int first_bad = -1, prev_tgt = -2;
    int st_ep_map = 0;   // 이 판의 장면 번호 (판 끝 대충 앎 넓이)
    const auto start = [&]() {
      cpu.get_state(st);
      const sim::EnvState& e = st[0];
      st_ep_map = e.map;
      const sim::World& w = worlds[(size_t)e.map];
      limo_fire_explore::Proprio p0;
      p0.wheel_v = e.drive.wv; p0.wheel_vy = e.drive.wvy; p0.wheel_w = e.drive.ww; p0.gyro_z = e.gyro;
      for (int i = 0; i < 7; ++i) p0.imu[i] = e.imu.out[i];
      const limo_fire_explore::RobotEnv::Window win{w.ox, w.oy, w.gw, w.gh};
      robot.reset(e.x0, e.y0, e.th0, p0, e.noise.fov, &win);
      rw.gw = w.gw; rw.gh = w.gh; rw.ox = w.ox; rw.oy = w.oy;
      if (use_cand) {   // 후보 모드 목표 끝 셈 (판마다 Ctl 이 새로 — 그 전에 더함)
        const cand::Mem& m = cr.cand_mem();
        for (const auto& h : m.hist) g_chosen += h.chosen;
        for (const auto& f : m.fails) g_fail[f.why < 9 && f.why >= 0 ? f.why : 0] += 1;
        g_reach += cr.n_reach();
        for (int q = 0; q < 9; ++q) g_end[q] += m.n_end[q];
        g_refail += cr.n_refail();
      }
      cs.restart(); cr.restart();
      cms = cand::Mem(); cmr = cand::Mem(); hist.clear(); hhist.clear();
      prev_cell = -2;
      cs.set_geom(w.gw, hc.cfg.res); cr.set_geom(w.gw, hc.cfg.res);
      ++n_ep;
    };
    start();
    sim::set_cpu_tap(&tap);
    std::vector<float> act((size_t)AW, 0.f);
    std::vector<int32_t> dn;
    for (int t = 0; t < steps; ++t) {
      cpu.get_state(st);
      // 위층 (시뮬 쪽: combine_run 과 같은 입력 — Env 에서 꺼낸 지도·지나간 길·깊이 층·후보)
      if (cs.due(st[0])) {
        cpu.get_map(lm); cpu.get_trail(tr); cpu.get_camlayer(vox, pts); cpu.get_cand(cand); cpu.get_cand_cur(ccur);
        const sim::World& w = worlds[(size_t)st[0].map];
        const lxc::View vs{&hc.cfg, &w, lm.data(), tr.data(), vox.empty() ? nullptr : vox.data(), &st[0], cand.data(), (uint32_t)ccur[0]};
        if (cand_on) {
          const cand::In ci{&hc.cfg, &w, lm.data(), tr.data(), vox.empty() ? nullptr : vox.data(), &st[0], [&](int cell) { return cs.avoided(cell, st[0].step); }};
          const cand::In ri{&robot.cfg(), &rw, robot.lmap(), robot.trail(), robot.cam_layer(), &robot.state(), [&](int cell) { return cr.avoided(cell, robot.state().step); }};
          const cand::Out a = cand::build(ci, co, cms, cws);
          const cand::Out b = cand::build(ri, co, cmr, cwr);
          ++c_dec;
          c_ms += b.ms; c_ms_max = std::max(c_ms_max, b.ms);
          for (int q = 0; q < 6; ++q) c_part[q] += b.ms_part[q];
          bool same = a.c.size() == b.c.size() && a.rotate == b.rotate && a.n_clu == b.n_clu && a.n_dormant == b.n_dormant && a.n_gaveup == b.n_gaveup;
          for (size_t i = 0; same && i < a.c.size(); ++i) same = std::memcmp(&a.c[i], &b.c[i], sizeof(cand::Cand)) == 0;
          if (!same) { ++c_diff; if (first_bad < 0) first_bad = t; }
          c_n += (long)b.c.size(); c_rot += b.rotate; c_none += b.c.empty(); c_dorm += b.n_dormant; c_near += b.n_near; c_pocket += b.n_pocket;
          for (const cand::Cand& x : b.c) c_kept += x.kept;
          c_last_dec = robot.state().step;
          candq::eval(ri, co, cwr, b, robot.cand(), &w, robot.state().map_closed != 0, qacc, &cmr);
          if (!cand_dump.empty() && (c_dec - 1) % cand_every == 0)
            candq::dump(cand_dump + "_ep" + std::to_string(n_ep) + "_s" + std::to_string(robot.state().step), ri, b, robot.cand());
          Snap sn, hs;
          for (const cand::Cand& x : b.c) { sn.id.push_back(x.id); sn.vp.push_back(x.vp); }
          for (int k = 0; k < K; ++k) if (robot.cand()[k] >= 0) { hs.id.push_back(k); hs.vp.push_back(robot.cand()[k]); }
          hist.push_back(sn); hhist.push_back(hs);
          const auto dist_m = [&](int a1, int b1) { return std::hypot(a1 % rw.gw - b1 % rw.gw, a1 / rw.gw - b1 / rw.gw) * hc.cfg.res; };
          if (hist.size() > 3) {
            const Snap& o = hist[hist.size() - 4];
            for (size_t i = 0; i < o.id.size(); ++i) {
              ++s_n;
              for (size_t j = 0; j < sn.id.size(); ++j)
                if (sn.id[j] == o.id[i]) { ++s_alive; s_move += dist_m(sn.vp[j], o.vp[i]); s_same += sn.vp[j] == o.vp[i]; }
              double bd = 1e9;   // hier 와 같은 잣대: 1.5 m 안 후보 있음
              for (size_t j = 0; j < sn.vp.size(); ++j) bd = std::min(bd, dist_m(sn.vp[j], o.vp[i]));
              s_m15 += bd <= 1.5;
            }
            const Snap& ho = hhist[hhist.size() - 4];
            for (size_t i = 0; i < ho.vp.size(); ++i) {
              ++h_n;
              double bd = 1e9;
              for (size_t j = 0; j < hs.vp.size(); ++j) bd = std::min(bd, dist_m(hs.vp[j], ho.vp[i]));
              if (bd <= 1.5) { ++h_alive; h_move += bd; h_same += bd == 0.0; }
            }
          }
        }
        int why = 0;
        dgs = fu::Diag();
        const int tl_id0 = cs.cur_id();
        const bool tl_live0 = cs.cmd().follow != 0 && cs.cmd().target >= 0;
        const int tl_tgt0 = cs.cmd().target;
        const sim::LowCmd c1 = cs.decide(vs, ws, &why);
        why_n[why] += 1;
        if (rr_phase == 1) { ++rr_dec; rr_cand += !cs.cands().c.empty(); if (rr_first) { rr_first = false; std::printf("  다시 켠 첫 결정: 후보 %zu · 덩어리 %d · 쉼 %d (구멍 %d · 버림 %d · 곁 %d)\n", cs.cands().c.size(), cs.cands().n_clu, cs.cands().n_dormant, cs.cands().n_pocket, cs.cands().n_gaveup, cs.cands().n_near); } }
        if (!time_log.empty() && tl_live0 && c1.target >= 0 && cs.cur_id() != tl_id0) {   // 목표 바뀜 까닭: 지난 번호가 새 목록에 있었나 (점수에 밀림) · 없었나 (덩어리 사라짐 · 번호 끊김)
          if (cs.cand_index(tl_id0) >= 0) ++tl_sw_score;
          else {   // 없어짐: 새 목록에 옛 목표 칸 1 m 안 시점이 있으면 번호만 끊긴 것
            bool near = false;
            for (const cand::Cand& q : cs.cands().c) near |= std::hypot(q.vp % rw.gw - tl_tgt0 % rw.gw, q.vp / rw.gw - tl_tgt0 / rw.gw) * hc.cfg.res <= 1.0;
            ++(near ? tl_sw_renum : tl_sw_gone);
          }
        }
        if (lf) {
          const double dt = (double)hc.cfg.substeps * hc.cfg.dt;
          const auto wx = [&](int cell) { return w.ox + (cell % w.gw + 0.5) * hc.cfg.res; };
          const auto wy = [&](int cell) { return w.oy + (cell / w.gw + 0.5) * hc.cfg.res; };
          const bool chg = prev_cell != -2 && c1.target != prev_cell;
          const double jump = chg && c1.target >= 0 && prev_cell >= 0 ? std::hypot(wx(c1.target) - wx(prev_cell), wy(c1.target) - wy(prev_cell)) : 0.0;
          const double rt = c1.target >= 0 ? std::hypot(wx(c1.target) - st[0].x, wy(c1.target) - st[0].y) : -1.0;
          std::fprintf(lf, "%ld\t%.1f\t%d\t%s\t%d\t%d\t%.2f\t%.2f\t%d\t%d\t%d\t%d\t%d\t%d\t%zu\t%.2f\t%.2f\t%.2f\n", n_ep, st[0].step * dt, st[0].step, why == 0 ? "fuel" : why == 1 ? "slot0" : "none", c1.target, chg ? 1 : 0,
                       jump, rt, dgs.n_clu, dgs.n_node, why == 2 ? dgs.why : -1, (int)st[0].map_closed,
                       cs.cur_id(), tl_id0 >= 0 ? (cs.cand_index(tl_id0) >= 0 ? 1 : 0) : -1, cs.cands().c.size(), st[0].x, st[0].y, st[0].th);
          prev_cell = c1.target;
        }
        cpu.set_low_cmd(std::vector<sim::LowCmd>{c1});
        ++n_dec;
        if (c1.target != prev_tgt) {
          ++n_sw;
          if (!time_log.empty() && c1.target >= 0) {   // 왕복: 새 목표가 두 번 전 목표에서 1 m 안 (A → B → A)
            if (tl_g2 >= 0 && tl_g1 != c1.target && std::hypot(c1.target % rw.gw - tl_g2 % rw.gw, c1.target / rw.gw - tl_g2 / rw.gw) * hc.cfg.res <= 1.0) {
              ++tl_flip;
              if (const char* fl = std::getenv("LOW_CHECK_FLIPS")) {   // 진단: 되돌아감 하나씩 (시각 · 로봇 · A · B · 까닭)
                if (FILE* f = std::fopen(fl, "a")) {
                  const auto X = [&](int c) { return rw.ox + (c % rw.gw + 0.5) * hc.cfg.res; };
                  const auto Y = [&](int c) { return rw.oy + (c / rw.gw + 0.5) * hc.cfg.res; };
                  std::fprintf(f, "%.1f\trobot %.2f %.2f %.0f\tA %.2f %.2f\tB %.2f %.2f\tnew %.2f %.2f\tAB %.2f\trobot-B %.2f\told_id %d in %d\tnew_id %d\tncand %zu\n", st[0].step * dt, st[0].x, st[0].y,
                               st[0].th * 57.3, X(tl_g2), Y(tl_g2), X(tl_g1), Y(tl_g1), X(c1.target), Y(c1.target),
                               std::hypot(X(tl_g1) - X(tl_g2), Y(tl_g1) - Y(tl_g2)), std::hypot(X(tl_g1) - st[0].x, Y(tl_g1) - st[0].y), tl_id0,
                               tl_id0 >= 0 ? (cs.cand_index(tl_id0) >= 0) : -1, cs.cur_id(), cs.cands().c.size());
                  std::fclose(f);
                }
              }
              if (std::hypot(tl_g1 % rw.gw - tl_g2 % rw.gw, tl_g1 / rw.gw - tl_g2 / rw.gw) * hc.cfg.res > 1.5) ++tl_flip_far;
            }
            if (tl_g1 >= 0 && tl_g1 != c1.target) {   // 방향 뒤집힘: 로봇에서 옛 목표 · 새 목표 방향 차 > 90°
              const double rx = (st[0].x - rw.ox) / hc.cfg.res - 0.5, ry = (st[0].y - rw.oy) / hc.cfg.res - 0.5;
              const double a1 = std::atan2(tl_g1 / rw.gw - ry, tl_g1 % rw.gw - rx), a2 = std::atan2(c1.target / rw.gw - ry, c1.target % rw.gw - rx);
              tl_rev += std::fabs(std::remainder(a2 - a1, 2.0 * M_PI)) > M_PI / 2;
            }
            if (tl_g1 != c1.target) { tl_g2 = tl_g1; tl_g1 = c1.target; }
          }
          prev_tgt = c1.target;
        }
      }
      // 위층 (실물 쪽: RobotEnv 자기 값)
      if (cr.due(robot.state())) {
        const lxc::View vr{&robot.cfg(), &rw, robot.lmap(), robot.trail(), robot.cam_layer(), &robot.state(), robot.cand(), (uint32_t)robot.cand_cur(), robot.reach_keep()};
        const auto td0 = std::chrono::steady_clock::now();
        const sim::LowCmd c2 = cr.decide(vr, wr);
        n_reuse += cr.cands().reused;
        { const double d = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - td0).count(); t_dec += d; t_dec_max = std::max(t_dec_max, d); ++n_tdec; }
        robot.set_cmd(c2);
      }
      if (cs.cmd().target != cr.cmd().target || cs.cmd().follow != cr.cmd().follow || cs.slot() != cr.slot()) { ++d_dec; if (first_bad < 0) first_bad = t; }
      // 준비 단계 (시뮬 Env::low_prepare · 실물 low_prepare) — 목표 없음이면 행동 칸 −1 (combine_run.cpp:1144-1146)
      std::fill(act.begin(), act.end(), 0.f);
      act[0] = (float)cs.slot();   // combine_run 규칙: 결정 때 정한 행동 칸 (다음 결정까지 그대로)
      robot.set_slot(cr.slot());
      cpu.low_prepare(act.data());
      cpu.get_depth(img);
      robot.set_depth(img.data());
      if (robot.layer_n() > 0) {   // 깊이 층 전용 격자: 시뮬이 준비 단계에서 그린 것을 실물 쪽에 그대로 (실물 노드는 영상에서 layer_from_image)
        cpu.get_layer_depth(ldep);
        robot.set_layer_depth(ldep.data());
      }
      { const auto t0 = std::chrono::steady_clock::now(); robot.low_prepare(); const double dp_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); t_obs += dp_;
        if (!time_log.empty() && robot.low_rl().p_step == robot.state().step) { tl_plan_ms += dp_; tl_plan_max = std::max(tl_plan_max, dp_); ++tl_plan_n; } }   // 계획 단계를 돈 준비 (A* 포함)
      cpu.get_state(st_prep);
      ++n_obs;
      {   // 준비 뒤 경로 (목표 칸 · 경로 점 · 지금 구간 · 고른 후보) — 두 쪽 같아야
        const sim::EnvState& es = st_prep[0];
        const sim::EnvState& er = robot.state();
        const bool dp = es.goal_cell != er.goal_cell || es.p_n != er.p_n || es.p_i != er.p_i || es.p_slot != er.p_slot ||
                        std::memcmp(es.wp, er.wp, sizeof(es.wp[0]) * 2 * (size_t)std::max(0, es.p_n)) != 0;
        if (dp && std::getenv("LOW_CHECK_VERBOSE")) std::printf("  걸음 %d 경로 다름: 목표 %d/%d 점 %d/%d\n", t, es.goal_cell, er.goal_cell, es.p_n, er.p_n);
        d_path += dp;
        if (dp && first_bad < 0) first_bad = t;
      }
      if (std::getenv("LOW_CHECK_VERBOSE")) {
        cpu.get_state(st);
        if (std::memcmp(&st[0].ws, &robot.state().ws, 4) != 0 || std::memcmp(&st[0].vs, &robot.state().vs, 4) != 0)
          std::printf("  걸음 %d 속도 다듬기 상태 시뮬 (%g, %g) 실물 (%g, %g) · 시뮬 몸통 닿음 %d\n", t, st[0].vs, st[0].ws, robot.state().vs, robot.state().ws, st[0].collided);
      }
      float v, w;
      {
        const auto t0 = std::chrono::steady_clock::now();
        robot.low_act(&v, &w);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        t_act += ms;
        t_act_max = std::max(t_act_max, ms);
      }
      if (!trace_log.empty()) {   // --trace-log: 걸음마다 (실물 쪽 RobotEnv 의 목표 · 경로 · 분류, 참 자세 · 몸통 속도는 시뮬)
        static FILE* tf = std::fopen(trace_log.c_str(), "w");
        const sim::EnvState& re = robot.state();
        const sim::EnvState& e = st[0];
        const float res = hc.cfg.res;
        const auto px = [&](int i) { return rw.ox + ((float)re.wp[2 * i] + 0.5f) * res; };
        const auto py = [&](int i) { return rw.oy + ((float)re.wp[2 * i + 1] + 0.5f) * res; };
        const int nx_i = re.p_n > 0 ? std::min(re.p_n - 1, std::max(0, re.p_i) + 1) : -1;
        if (tf) {
          std::fprintf(tf, "%d\t%.3f\t%.3f\t%.4f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%.2f\t%.2f\t%d\t%d\t%.2f\t%.2f\t%d\n", t, e.x, e.y, e.th, e.v, e.w, v, w, robot.low_ep().kind,
                       re.goal_cell >= 0 ? rw.ox + ((float)(re.goal_cell % rw.gw) + 0.5f) * res : -99.f, re.goal_cell >= 0 ? rw.oy + ((float)(re.goal_cell / rw.gw) + 0.5f) * res : -99.f,
                       re.p_n, re.p_i, nx_i >= 0 ? px(nx_i) : -99.f, nx_i >= 0 ? py(nx_i) : -99.f, cr.cur_id());
          std::fflush(tf);
        }
      }
      if (!vid_log.empty() && t % 5 == 0) {   // --vid-log: 그림용 (결정·명령과 무관 — 실물 쪽 RobotEnv 값 · 사람·참 자세는 시뮬)
        static FILE* vf = std::fopen((vid_log + ".frames.tsv").c_str(), "w");
        static FILE* vm = std::fopen((vid_log + ".maps.bin").c_str(), "wb");
        const sim::EnvState& re = robot.state();
        const sim::EnvState& e = st[0];
        const float res = hc.cfg.res;
        const auto cx = [&](int c) { return rw.ox + ((float)(c % rw.gw) + 0.5f) * res; };
        const auto cy = [&](int c) { return rw.oy + ((float)(c / rw.gw) + 0.5f) * res; };
        std::fprintf(vf, "F\t%d\t%.1f\t%d\t%d\t%d\t%.4f\t%.4f\t%.4f\t%.3f\t%.3f\t%.4f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f", t, t * dt, (int)n_ep, rw.gw, rw.gh, rw.ox, rw.oy, res, e.x, e.y, e.th,
                     re.goal_cell >= 0 ? cx(re.goal_cell) : -99.f, re.goal_cell >= 0 ? cy(re.goal_cell) : -99.f, v, w, e.v, e.w);
        std::string wp;
        for (int i = 0; i < re.p_n; ++i) {
          char b[48];
          std::snprintf(b, sizeof(b), "%s%.2f,%.2f", i ? ";" : "", rw.ox + ((float)re.wp[2 * i] + 0.5f) * res, rw.oy + ((float)re.wp[2 * i + 1] + 0.5f) * res);
          wp += b;
        }
        std::fprintf(vf, "\t%s\t%d", wp.empty() ? "-" : wp.c_str(), e.people.n);
        for (int q = 0; q < e.people.n; ++q) std::fprintf(vf, "\t%.2f,%.2f,%.2f", e.people.cyl[q].x, e.people.cyl[q].y, e.people.cyl[q].r);
        std::fprintf(vf, "\n");
        std::fflush(vf);
        std::vector<uint8_t> m8((size_t)rw.gw * rw.gh);
        const int16_t* lmr = robot.lmap();
        for (int y = 0; y < rw.gh; ++y)
          for (int x = 0; x < rw.gw; ++x) {
            const int16_t q = lmr[(size_t)y * hc.cfg.size + x];
            m8[(size_t)y * rw.gw + x] = q == mdp::kUnknownL ? 0 : (mdp::cell_class(q) == mdp::kOcc ? 2 : 1);
          }
        std::fwrite(m8.data(), 1, m8.size(), vm);
        std::fflush(vm);
      }
      std::vector<sim::EnvState> st_pre;
      if (!contact_log.empty()) cpu.get_state(st_pre);
      cpu.step(act.data());
      cpu.get_state(st);
      cpu.get_done(dn);
      if (!time_log.empty() && dn[0] == 0) {   // 정답 충돌 (판이 안 끝난 걸음 — 닿음 신호가 놓친 충돌. 닿음 끝 판의 충돌도 첫 걸음은 여기서 잡힘: 멈춤 신호는 두 걸음 뒤)
        const int hit = st[0].collided != 0;
        tl_gt_steps += hit;
        if (hit && !tl_gt_prev) { ++tl_gt_ev; tl_gt_ppl += st[0].people.hit_person != 0; }
        tl_gt_prev = hit;
      }
      if (const char* nn = std::getenv("LOW_CHECK_NNEW")) {   // 걸음마다 새로 안 칸 수(prog 링) · 새 막힘(occ 링) · 몸통 v ω — 진행 없음 문턱 재기
        static FILE* nf = std::fopen(nn, "w");
        const sim::EnvState& e = st[0];
        if (nf && e.step > 0) {   // 걸음 · 새로 안 칸 · 새 막힘 · 몸통 v ω · x y · 목표 칸 · 경로 점 i/n · 계획 단계(p_mode) · 검사 멈춤 누계(p_stops) · 명령 v ω
          const int k = (e.step - 1) % sim::kProgRing;
          std::fprintf(nf, "%d\t%d\t%d\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%d\t%d\t%d\t%.3f\t%.3f\n", e.step, e.prog[k], e.occ[k], e.v, e.w, e.x, e.y, e.goal_cell, e.p_i, e.p_n, e.p_mode, e.p_stops,
                       e.cmd_v, e.cmd_w);
        }
      }
      if (!contact_log.empty()) {
        const sim::EnvState& e = st_pre[0];
        trace.push_back(Trace{e.step, e.x, e.y, e.th, e.v, e.w, e.cmd_v, e.cmd_w, e.goal_cell, e.p_n, e.p_i, e.since_occ, (int)e.map_closed, cs.cmd().target});
        if (trace.size() > 650) trace.erase(trace.begin());
        if (dn[0] == 6) {   // 진행 없음: 마지막 65 s 를 1 s 마다 (자세 · 몸통 v · 위층 목표 · 경로 · 진척 시계 · 닫힘)
          if (FILE* cf = std::fopen(contact_log.c_str(), "a")) {
            const sim::World& W = worlds[(size_t)e.map];
            std::fprintf(cf, "판 %ld 진행 없음 %.1f s 장면 %s\n", n_ep, e.step * dt, W.name.c_str());
            float px = trace.front().x, py = trace.front().y, path = 0.f;
            for (size_t qi = 0; qi < trace.size(); ++qi) {
              const Trace& q = trace[qi];
              path += std::hypot(q.x - px, q.y - py); px = q.x; py = q.y;
              if (qi % 10) continue;
              const float gx = q.goal >= 0 ? W.ox + (q.goal % W.gw + 0.5f) * hc.cfg.res : NAN, gy = q.goal >= 0 ? W.oy + (q.goal / W.gw + 0.5f) * hc.cfg.res : NAN;
              std::fprintf(cf, "  %5.1f s (%.2f, %.2f) v %5.2f ω %5.2f 목표 %d (%.2f, %.2f) 거리 %.2f 경로 %d/%d 진척시계 %.1f s 닫힘 %d 지나온 %.1f m\n", q.step * dt, q.x, q.y, q.v, q.w, q.goal, gx, gy,
                           q.goal >= 0 ? std::hypot(gx - q.x, gy - q.y) : -1.f, q.p_i, q.p_n, q.since_occ * dt, q.closed, path);
            }
            std::fclose(cf);
          }
        }
        if (dn[0] == 2) {   // 닿음: 리셋 전 마지막 자세(st_pre)에서
          FILE* cf = std::fopen(contact_log.c_str(), "a");
          if (cf) {
            const sim::World& W = worlds[(size_t)e.map];
            const float res = hc.cfg.res, c0 = std::cos(e.th), s0 = std::sin(e.th);
            int nb = 0, n_lid = 0, n_map = 0, n_cam = 0, n_unk = 0;
            float dmin = 9.f;
            const int R = (int)std::ceil(0.45f / res);
            const int cx = (int)std::floor((e.x - W.ox) / res), cy = (int)std::floor((e.y - W.oy) / res);
            for (int dy = -R; dy <= R; ++dy)
              for (int dx = -R; dx <= R; ++dx) {
                const int x = cx + dx, y = cy + dy;
                if (x < 0 || y < 0 || x >= W.gw || y >= W.gh || !(W.grid[(size_t)y * W.gw + x] & sim::kCellBlocked)) continue;
                const float wx = W.ox + (x + 0.5f) * res - e.x, wy = W.oy + (y + 0.5f) * res - e.y;
                const float lx = c0 * wx + s0 * wy, ly = -s0 * wx + c0 * wy;
                const float gx = std::max(0.f, std::fabs(lx) - hc.cfg.half_len), gy = std::max(0.f, std::fabs(ly) - hc.cfg.half_wid);
                const float gap = std::hypot(gx, gy);
                if (gap > 0.08f) continue;   // 몸통에서 8 cm 안 막힌 칸만
                ++nb;
                dmin = std::min(dmin, gap);
                n_lid += lid_geo[(size_t)e.map][(size_t)y * W.gw + x];
                const int16_t l = robot.lmap()[(size_t)y * hc.cfg.size + x];
                n_map += l != mdp::kUnknownL && l >= mdp::kOccL;
                n_unk += l == mdp::kUnknownL;
                n_cam += robot.cam_layer() && robot.cam_layer()[(size_t)y * hc.cfg.size + x];
              }
            {   // 닿은 칸에 걸친 형상: 물체 이름 · 높이 범위 (몸통 띠 안 삼각형만)
              std::vector<std::pair<int, std::pair<float, float>>> objs;
              float zin_lo = 9.f, zin_hi = -9.f;
              for (size_t ti = 0; ti < W.scene.tris.size(); ++ti) {
                const sim::Tri& t = W.scene.tris[ti];
                const float lo = std::min(t.a.z, std::min(t.b.z, t.c.z)), hi = std::max(t.a.z, std::max(t.b.z, t.c.z));
                if (hi < hc.band_lo || lo > hc.band_hi) continue;
                const float mx = (t.a.x + t.b.x + t.c.x) / 3.f - e.x, my = (t.a.y + t.b.y + t.c.y) / 3.f - e.y;
                const float x0 = std::min(t.a.x, std::min(t.b.x, t.c.x)) - e.x, x1 = std::max(t.a.x, std::max(t.b.x, t.c.x)) - e.x;
                const float y0 = std::min(t.a.y, std::min(t.b.y, t.c.y)) - e.y, y1 = std::max(t.a.y, std::max(t.b.y, t.c.y)) - e.y;
                (void)mx; (void)my;
                if (x1 < -0.3f || x0 > 0.3f || y1 < -0.3f || y0 > 0.3f) continue;   // 몸통 둘레 0.3 m 상자
                {   // 몸통(지금 자세) 8 cm 안에 든 삼각형 높이만: 몸통 좌표로 세 꼭짓점 중 하나라도 몸통 + 8 cm 상자 안
                  bool in = false;
                  for (const sim::V3* q : {&t.a, &t.b, &t.c}) {
                    const float qx = q->x - e.x, qy = q->y - e.y, lx = c0 * qx + s0 * qy, ly = -s0 * qx + c0 * qy;
                    in = in || (std::fabs(lx) < hc.cfg.half_len + 0.08f && std::fabs(ly) < hc.cfg.half_wid + 0.08f);
                  }
                  if (in) { zin_lo = std::min(zin_lo, lo); zin_hi = std::max(zin_hi, hi); }
                }
                const int id = W.scene.obj.empty() ? -1 : (int)W.scene.obj[ti];
                bool f = false;
                for (auto& o : objs) if (o.first == id) { o.second.first = std::min(o.second.first, lo); o.second.second = std::max(o.second.second, hi); f = true; }
                if (!f) objs.push_back({id, {lo, hi}});
              }
              std::fprintf(cf, "  둘레 0.3 m 몸통 띠 형상:");
              for (const auto& o : objs)
                std::fprintf(cf, " [%s z %.2f~%.2f]", o.first >= 0 && o.first < (int)W.scene.obj_names.size() ? W.scene.obj_names[(size_t)o.first].c_str() : "?", o.second.first, o.second.second);
              std::fprintf(cf, " | 몸통 8 cm 안 꼭짓점이 있는 몸통 띠 삼각형 높이 %.2f~%.2f\n", zin_lo, zin_hi);
            }
            std::fprintf(cf, "판 %ld 닿음 %.1f s 장면 %s 자세 (%.2f, %.2f, %.0f°) 몸통 v %.2f ω %.2f | 몸통 8 cm 안 막힌 칸 %d (가장 가까움 %.2f m): 라이다 높이 형상 %d · 로봇 지도 막힘 %d · 모름 %d · 깊이 층 %d\n",
                         n_ep, e.step * dt, W.name.c_str(), e.x, e.y, e.th * 57.2958f, e.v, e.w, nb, dmin, n_lid, n_map, n_unk, n_cam);
            for (size_t qi = trace.size() > 20 ? trace.size() - 20 : 0; qi < trace.size(); ++qi) {
              const Trace& q = trace[qi];
              std::fprintf(cf, "  %5.1f s (%.2f, %.2f, %4.0f°) 몸통 v %5.2f ω %5.2f 명령 v %5.2f ω %5.2f 목표 %d 경로 %d/%d\n", q.step * dt, q.x, q.y, q.th * 57.2958f, q.v, q.w, q.cv, q.cw, q.goal, q.p_i, q.p_n);
            }
            std::fclose(cf);
          }
        }
      }
      int end_code = dn[0];
      if (rerun_s > 0.f && !end_code) {   // --rerun: 노드 다시 켬 흉내 (explorer_node on_enable · start_episode · sense 의 rerun_idle_max_s 3 s)
        if (rr_phase == 0 && cs.rough_done(st[0].step)) {
          rr_phase = 1; rr_t0 = st[0].step; rr_p0 = ep_path; rr_dec = 0; rr_cand = 0;
          std::printf("다시 켬 흉내: %.1f s 에 대충 다 앎 → 위층 새로 (실패 자리 %s)\n", st[0].step * dt, rerun_keep ? "이어 받음" : "비움");
          cs.restart(rerun_keep != 0); cr.restart(rerun_keep != 0);
          cs.set_geom(rw.gw, hc.cfg.res); cr.set_geom(rw.gw, hc.cfg.res);
          cs.force_redo(); cr.force_redo();
          rr_first = true;
        } else if (rr_phase == 1) {
          const bool quick = (cs.rough_since() >= 0 || st[0].map_closed) && (st[0].step - rr_t0) * dt <= 3.0;   // 노드: 3 s 안에 '후보 0 · 모두 구멍' 이거나 닫힘이면 바로 끝
          if (quick || cs.rough_done(st[0].step) || (st[0].step - rr_t0) * dt >= rerun_s) {
            std::printf("다시 켬 결과: %.1f s 더 · 이동 %.2f m · 결정 %ld (후보 있던 결정 %ld) · 끝 %s\n", (st[0].step - rr_t0) * dt, ep_path - rr_p0, rr_dec, rr_cand,
                        quick ? "바로 (3 s 안 후보 0)" : cs.rough_done(st[0].step) ? "대충 다 앎" : "시간");
            rr_phase = 2;
            end_code = kRoughDone;
          }
        }
      }
      if (rr_phase == 1) {   // 다시 켬 동안은 '대충 다 앎' 으로 판을 안 끝냄 (판정은 위에서)
      } else if (!end_code && cs.rough_done(st[0].step)) {   // 후보 모드 "대충 다 앎" 끝 (Ctl::rough_done — 실물 노드와 같은 판정) — 두 쪽이 같은 걸음에 끝나야
        end_code = kRoughDone;
        if (!cr.rough_done(robot.state().step)) { ++d_cmd; if (first_bad < 0) first_bad = t; }
      } else if (!end_code && cr.rough_done(robot.state().step)) { ++d_cmd; if (first_bad < 0) first_bad = t; }
      if (end_code != 0) {   // 판 끝 (시뮬은 리셋됨) — 실물 쪽 판 끝 코드가 같은지
        if (robot.state().contact)   // 닿음으로 끝: 어느 신호였나 (contact.h kCon* — 라이다 1 · 깊이 2 · 멈춤 4 …) · 그때 간격
          std::printf("판 %ld 닿음 끝 (걸음 %d): 신호 %d · 라이다 간격 %.3f · 깊이 층 간격 %.3f · 멈춤 %d\n", n_ep + 1, robot.state().step, robot.state().s_kind, robot.state().s_lid,
                      robot.state().s_cam, robot.state().s_stall);
        if (dn[0] != 0 && robot.done() != dn[0]) {
          ++d_cmd;
          if (first_bad < 0) first_bad = t;
          if (std::getenv("LOW_CHECK_VERBOSE")) std::printf("  걸음 %d 판 끝 시뮬 %d 실물 %d\n", t, dn[0], robot.done());
        }
        if (!lat_log.empty()) {
          if (FILE* lf2 = std::fopen(lat_log.c_str(), "a")) {
            std::fprintf(lf2, "%ld\t%d\t%.1f", n_ep, end_code, robot.state().step * dt);
            std::fprintf(lf2, "\t%d\t", worlds[(size_t)st[0].map].n_floor);
            for (int m = 0; m < cov.n_values(); ++m) {   // 지표마다 1 s 값들을 쉼표로, 지표 사이는 ;
              if (m) std::fprintf(lf2, ";");
              for (size_t q = 0; q < l_cov.size(); ++q) std::fprintf(lf2, "%s%.4f", q ? "," : "", l_cov[q][(size_t)m]);
            }
            std::fprintf(lf2, "\n");
            std::fclose(lf2);
          }
          l_cov.clear();
        }
        if (!time_log.empty()) {
          if (FILE* tf = std::fopen(time_log.c_str(), "a")) {
            const sim::LowEp& le = robot.low_ep();
            std::fprintf(tf, "%ld\t%d\t%.1f\t%d", n_ep, end_code, robot.state().step * dt, le.steps);
            for (int k = 0; k < sim::kLowKinds; ++k) std::fprintf(tf, "%s%d", k ? "," : "\t", le.n[k]);
            int abn = 0; float abd = 0.f;
            for (int k = 0; k < sim::kLowAng; ++k) { abn += le.ab_n[k]; abd += le.ab_dist[k]; }
            std::fprintf(tf, "\t%.2f\t%d\t%.2f\t%.2f\t%d\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t", le.dist_all, abn, abd, le.left_sum, le.n_goal, cr.n_dec(), cr.n_reach(), n_sw, tl_n, tl_fast, tl_zero);
            for (int k = 0; k < sim::kLowKinds; ++k) std::fprintf(tf, "%s%ld", k ? "," : "", tl_zero_k[k]);
            if (tl_stuck_run >= 100) tl_stuck_long += tl_stuck_run;
            std::fprintf(tf, "\t%d\t%d\t%ld\t%ld\t%ld\t%ld\t%.3f\t%.3f\t%ld\t%ld\t%ld\t%.2f\t%.2f\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%ld\t%.2f\t%ld\t%ld\t%ld\t%ld\n", le.imm_n, le.wedge, tl_stuck_max, tl_stuck_long, tl_stuck_run, tl_plan_n,
                         tl_plan_n ? tl_plan_ms / tl_plan_n : 0.0, tl_plan_max, tl_back, tl_spin, tl_flip, tl_revisit, tl_path, tl_sw_score, tl_sw_gone, tl_sw_renum,
                         tl_ng_rough, tl_ng_empty, tl_ng_near, tl_ng_fail, tl_rough_brk, tl_flip_far, tl_rev, tl_straight, tl_wflip, tl_vsum, tl_stopgo,
                         tl_gt_steps, tl_gt_ev, tl_gt_ppl);
            tl_straight = tl_wflip = tl_stopgo = 0; tl_wsign = 0; tl_moving = 0; tl_vsum = 0.0;
            tl_gt_steps = tl_gt_ev = tl_gt_ppl = 0; tl_gt_prev = 0;
            tl_ng_rough = tl_ng_empty = tl_ng_near = tl_ng_fail = tl_rough_brk = 0; tl_rough_prev = -1; tl_flip_far = tl_rev = 0;
            tl_flip = tl_sw_score = tl_sw_gone = tl_sw_renum = 0; tl_revisit = tl_path = 0.0; tl_g1 = tl_g2 = -1; tl_last.clear();
            tl_n = tl_fast = tl_zero = tl_stuck_run = tl_stuck_max = tl_stuck_long = tl_plan_n = tl_back = tl_spin = 0;
            tl_plan_ms = tl_plan_max = 0.0;
            for (long& q : tl_zero_k) q = 0;
            std::fclose(tf);
          }
        }
        if (!ep_log.empty()) {
          if (FILE* ef = std::fopen(ep_log.c_str(), "a")) {
            std::fprintf(ef, "%ld\t%d\t%.1f\t%ld\t%ld\t%.4f\t%.2f\t%ld\n", n_ep, end_code, robot.state().step * (double)hc.cfg.substeps * hc.cfg.dt, n_dec - ep_dec0, n_sw - ep_sw0,
                         rough_cover(robot.lmap(), hc.cfg.size, worlds[(size_t)st_ep_map].grid.data(), rw.gw, rw.gh, hc.cfg.res), ep_path, ep_gsw);
            std::fclose(ef);
          }
          ep_dec0 = n_dec;
          ep_sw0 = n_sw;
          ep_path = 0;
          ep_gsw = 0;
          ep_goal = -1;
        }
        if (max_ep > 0 && n_ep >= max_ep) break;
        if (dn[0] == 0) cpu.reset();   // 대충 다 앎으로 끝낸 판: 시뮬도 새 판
        cpu.get_state(st);
        start();
        continue;
      }
      if ((std::memcmp(&st[0].cmd_v, &v, 4) != 0 || std::memcmp(&st[0].cmd_w, &w, 4) != 0)) {
        ++d_cmd;
        if (first_bad < 0) first_bad = t;
        if (std::getenv("LOW_CHECK_VERBOSE"))
          std::printf("  걸음 %d 명령 시뮬 (%g, %g) 실물 (%g, %g) · 위층 목표 %d follow %d · 경로 칸 시뮬 %d 실물 %d · 목표 칸 시뮬 %d 실물 %d\n", t, st[0].cmd_v, st[0].cmd_w, v, w, cs.cmd().target,
                      cs.cmd().follow, (int)st[0].p_n, (int)robot.state().p_n, st[0].goal_cell, robot.state().goal_cell);
        if (std::getenv("LOW_CHECK_VERBOSE")) {   // 두 쪽 지도·깊이 층·지나간 칸이 같은지 (어디서 갈라졌나)
          cpu.get_map(lm); cpu.get_trail(tr); cpu.get_camlayer(vox, pts);
          long dm = 0, dc = 0, dt = 0;
          for (size_t i = 0; i < lm.size(); ++i) dm += lm[i] != robot.lmap()[i];
          for (size_t i = 0; i < vox.size(); ++i) dc += vox[i] != robot.cam_layer()[i];
          for (size_t i = 0; i < tr.size(); ++i) dt += tr[i] != robot.trail()[i];
          std::printf("    지도 다른 칸 %ld · 깊이 층 다른 칸 %ld · 지나간 칸 다른 낱말 %ld · 닫힘 시뮬 %d 실물 %d · 자세 시뮬 (%.4f %.4f %.4f) 실물 (%.4f %.4f %.4f)\n", dm, dc, dt, st[0].map_closed,
                      robot.state().map_closed, st[0].x, st[0].y, st[0].th, robot.state().x, robot.state().y, robot.state().th);
        }
      }
      cpu.get_low_rl(R); cpu.get_low(L);
      if (!time_log.empty()) {   // 몸통 속도 몫 (참 v): ≥ 0.9 m/s · < 0.05 m/s (그때 걸음 분류별)
        const float av = std::fabs(st[0].v);
        tl_fast += av >= 0.9f;
        if (av < 0.05f) { ++tl_zero; if (L[0].kind >= 0 && L[0].kind < sim::kLowKinds) ++tl_zero_k[L[0].kind]; }
        ++tl_n;
        tl_back += st[0].v < -0.02f;
        tl_spin += av < 0.05f && std::fabs(st[0].w) > 0.3f;
        {   // 주행 꼴 (2026-11-24, 참 몸통): 곧게 감(|v| > 0.3 · |ω| / |v| < 0.5 /m) · 도는 쪽 뒤집힘(|ω| > 0.3 걸음끼리) · 속도 합 · 섰다 감(가다가 |v| < 0.05)
          const float aw = std::fabs(st[0].w);
          tl_straight += av > 0.3f && aw < 0.5f * av;
          if (aw > 0.3f) { const int sg = st[0].w > 0.f ? 1 : -1; tl_wflip += tl_wsign != 0 && sg != tl_wsign; tl_wsign = sg; }
          tl_vsum += av;
          tl_stopgo += tl_moving && av < 0.05f;
          tl_moving = av > 0.1f ? 1 : (av < 0.05f ? 0 : tl_moving);
        }
        if (const char* rh = std::getenv("LOW_CHECK_ROTHIST")) {   // 진단: 제자리 회전 걸음의 경로 방향 차 (0.6 m 앞 경로 점) 구간별 · 목표 바뀐 뒤 시간
          static long hb[6] = {0, 0, 0, 0, 0, 0}, hs[3] = {0, 0, 0};
          static int last_goal = -1, goal_step = 0;
          const sim::EnvState& e = st[0];
          if (e.goal_cell != last_goal) { last_goal = e.goal_cell; goal_step = e.step; }
          const int k = L[0].kind;
          if (k == sim::kLowRotSwitch || k == sim::kLowRotPlan || k == sim::kLowRotMid || k == sim::kLowRotArrive) {
            double ang = -1;
            for (int j = std::max(0, e.p_i); j < e.p_n; ++j) {
              const double wx = rw.ox + (e.wp[2 * j] + 0.5) * hc.cfg.res, wy = rw.oy + (e.wp[2 * j + 1] + 0.5) * hc.cfg.res;
              if (std::hypot(wx - e.x, wy - e.y) >= 0.6 || j == e.p_n - 1) { ang = std::fabs(std::remainder(std::atan2(wy - e.y, wx - e.x) - e.th, 2 * M_PI)); break; }
            }
            hb[ang < 0 ? 5 : std::min(4, (int)(ang / (M_PI / 4)))] += 1;
            const double since = (e.step - goal_step) * dt;
            hs[since < 1.0 ? 0 : since < 3.0 ? 1 : 2] += 1;
          }
          if (t % 10 == 0) {
            if (FILE* f = std::fopen(rh, "w")) { std::fprintf(f, "%ld %ld %ld %ld %ld %ld | %ld %ld %ld\n", hb[0], hb[1], hb[2], hb[3], hb[4], hb[5], hs[0], hs[1], hs[2]); std::fclose(f); }
          }
        }
        if (L[0].kind == sim::kLowRotNoGoal) {
          if (cs.rough_since() >= 0) ++tl_ng_rough;
          else if (cs.cands().c.empty()) { ++tl_ng_empty; tl_ng_near += cs.cands().rotate; }
          else ++tl_ng_fail;
        }
        if (tl_rough_prev >= 0 && cs.rough_since() < 0) ++tl_rough_brk;
        tl_rough_prev = cs.rough_since();
        // 갇힘: 충돌 검사로 서 있는(v < 0.05) 걸음이 이어진 길이 — 가장 긴 것 · 10 s 넘는 토막의 걸음 합
        if (av < 0.05f && L[0].kind == sim::kLowImm) { ++tl_stuck_run; tl_stuck_max = std::max(tl_stuck_max, tl_stuck_run); }
        else { if (tl_stuck_run >= 100) tl_stuck_long += tl_stuck_run; tl_stuck_run = 0; }
        {   // 다시 지난 거리: 0.5 m 칸 (지도 창 기준) — 그 칸을 마지막으로 지난 지 10 s(100 걸음) 넘었으면 이 걸음 이동을 '다시 감' 으로
          const int B = 10, bw = (rw.gw + B - 1) / B, bh = (rw.gh + B - 1) / B;
          if ((int)tl_last.size() != bw * bh) tl_last.assign((size_t)bw * bh, -1);
          const double d = st[0].step > 0 ? std::hypot(st[0].x - tl_px, st[0].y - tl_py) : 0.0;
          tl_px = st[0].x; tl_py = st[0].y;
          tl_path += d;
          const int cx = (int)std::floor((st[0].x - rw.ox) / (hc.cfg.res * B)), cy = (int)std::floor((st[0].y - rw.oy) / (hc.cfg.res * B));
          if (cx >= 0 && cy >= 0 && cx < bw && cy < bh) {
            int32_t& ls = tl_last[(size_t)cy * bw + cx];
            if (ls >= 0 && st[0].step - ls > 100) tl_revisit += d;
            ls = st[0].step;
          }
        }
      }
      if (st[0].step > 0) ep_path += std::hypot(st[0].x - ep_px, st[0].y - ep_py);
      ep_px = st[0].x; ep_py = st[0].y;
      if (st[0].goal_cell >= 0 && st[0].goal_cell != ep_goal) { ep_gsw += ep_goal >= 0; ep_goal = st[0].goal_cell; }
      cs.after_step(st[0], R[0], L[0]);
      if (!lat_log.empty()) {
        if (st[0].step % 10 == 0) {   // 덮음 (1 s 마다, scripts/coverage.h — 가는 칸 · 굵은 칸 0.5 / 1.0 m × 문턱 10 · 20 · 30 · 50 %)
          cpu.get_map(lm);
          if (cov_map != st[0].map) { cov.init(worlds[(size_t)st[0].map]); cov_map = st[0].map; }
          l_cov.push_back(cov.eval(lm.data(), hc.cfg.size));
        }
      }
      if (cand_on) {   // 후보 기억: 자취 · 실패 자리 (Ctl::after_step 과 같은 판정 — 막힘 신호 · 경로 끝 밖 · 경로 없음)
        const sim::EnvState& e = robot.state();
        const sim::LowRl& rl = robot.low_rl();
        const sim::LowEp& le = robot.low_ep();
        const sim::LowCmd cm = cr.cmd();
        const auto fail = [&](int cell, int why) {
          if (cell < 0) return;
          const float fx = rw.ox + (cell % rw.gw + 0.5f) * hc.cfg.res, fy = rw.oy + (cell / rw.gw + 0.5f) * hc.cfg.res;
          cms.note_fail_at(fx, fy, why, e.step); cmr.note_fail_at(fx, fy, why, e.step);
        };
        if (rl.stall && !c_sig) fail(rl.stall_tgt, cand::kStall);
        c_sig = rl.stall;
        if (cm.follow != 0 && cm.target >= 0) {
          const bool reached = le.reach_step == e.step && le.reached > 0;
          const bool off = !reached && le.hold != 0;
          const bool nopath = !reached && !off && e.step > c_last_dec && (e.goal_cell != cm.target || e.p_n <= 0);
          if (off) fail(cm.target, cand::kOffPath);
          else if (nopath) fail(cm.target, cand::kNoPath);
        }
        cms.note_pose(e.step, e.x + e.ex, e.y + e.ey, e.th + e.eth); cmr.note_pose(e.step, e.x + e.ex, e.y + e.ey, e.th + e.eth);
      }
      cr.after_step(robot.state(), robot.low_rl(), robot.low_ep());
    }
    sim::set_cpu_tap(nullptr);
    if (lf) std::fclose(lf);
    std::printf("위층 %s · 아래층 %s · ", use_cand ? "cand (후보 0 번 · 붙듦)" : use_fuel ? "fuel" : "slot0", "규칙 추종기");
    std::printf("관측 %ld 번 · 판 %ld · 위층 결정 %ld (fuel %ld · slot0 대신 %ld · 목표 없음 %ld) · 목표 바뀜 %ld · 통과 %ld · 막힘 신호 %ld · 다가가지 못함 %ld\n", n_obs, n_ep, n_dec, why_n[0], why_n[1],
                why_n[2], n_sw, cs.n_reach(), cs.n_stall(), cs.n_far());
    if (cand_on && c_dec) {
      std::printf("후보 생성 (scripts/cand_view.h): 결정 %ld · 두 쪽 다름 %ld · 평균 후보 %.2f 개 · 후보 0 %ld (제자리 회전 %ld) · 쉬는 덩어리 평균 %.2f (로봇 곁 %.2f · 구멍 %.2f) · 지난 칸 그대로 %.2f · 시간 평균 %.2f ms 최대 %.2f ms\n",
                  c_dec, c_diff, (double)c_n / c_dec, c_none, c_rot, (double)c_dorm / c_dec, (double)c_near / c_dec, (double)c_pocket / c_dec, c_n ? (double)c_kept / c_n : 0.0, c_ms / c_dec, c_ms_max);
      std::printf("  나눠 본 시간 (평균 ms): 찾기 %.2f · 거리 지도·방 %.2f · 덩어리 %.2f · 로봇 거리 %.2f · 시점 %.2f · 고르기 %.2f\n", c_part[0] / c_dec, c_part[1] / c_dec, c_part[2] / c_dec,
                  c_part[3] / c_dec, c_part[4] / c_dec, c_part[5] / c_dec);
      candq::print(qacc, "시뮬 RobotEnv 쪽");
      std::printf("3 결정 뒤 1.5 m 안 후보 있음: 새 %.3f\n", s_n ? (double)s_m15 / s_n : 0.0);
      std::printf("3 결정 뒤: 새 후보 — 같은 번호 남음 %.3f · 그중 같은 칸 %.3f · 옮긴 거리 평균 %.2f m | 환경 hier 후보 — 1.5 m 안 후보 있음 %.3f · 같은 칸 %.3f · 거리 평균 %.2f m\n",
                  s_n ? (double)s_alive / s_n : 0.0, s_alive ? (double)s_same / s_alive : 0.0, s_alive ? s_move / s_alive : 0.0, h_n ? (double)h_alive / h_n : 0.0,
                  h_alive ? (double)h_same / h_alive : 0.0, h_alive ? h_move / h_alive : 0.0);
    }
    if (use_cand) {
      const cand::Mem& m = cr.cand_mem();   // 마지막 판 몫
      for (const auto& h : m.hist) g_chosen += h.chosen;
      for (const auto& f : m.fails) g_fail[f.why < 9 && f.why >= 0 ? f.why : 0] += 1;
      g_reach += cr.n_reach();
      for (int q = 0; q < 9; ++q) g_end[q] += m.n_end[q];
      g_refail += cr.n_refail();
      std::printf("후보 모드 목표: 보냄 %ld · 통과 %ld · 실패 — 경로 없음 %ld · 막힘·정체 %ld · 경로 끝 밖 %ld\n", g_chosen, g_reach, g_fail[cand::kNoPath], g_fail[cand::kStall], g_fail[cand::kOffPath]);
      std::printf("후보 모드 목표 끝 까닭: 닿음 %ld · 다른 후보로 바꿈 %ld · 경로 없음 %ld · 막힘 %ld · 경로 끝 밖 %ld\n", g_end[cand::kReached], g_end[cand::kSwitched], g_end[cand::kNoPath],
                  g_end[cand::kStall], g_end[cand::kOffPath]);
      std::printf("최근 실패 후보로 다시 감 %ld 번%s\n", g_refail, use_cand && g_refail > 0 ? " — 규칙(upper cand)은 0 이어야: 틀림" : "");
    }
    std::printf("실물 쪽 시간 (이 기기 한 코어): step 평균 %.2f ms · low_prepare %.2f ms · 위층 결정 평균 %.2f ms (최대 %.2f, %ld 번 · 후보 찾기 재사용 %ld · 칸 기억 전체 %ld 점검 %ld 다름 %ld)\n", n_step ? t_step / n_step : 0.0,
                n_obs ? t_obs / n_obs : 0.0, n_tdec ? t_dec / n_tdec : 0.0, t_dec_max, n_tdec, n_reuse, robot.frontier_cache().n_full, robot.frontier_cache().n_check,
                robot.frontier_cache().n_bad);
    std::printf("실물 쪽 아래층 명령 (low_act, 이 기기 한 코어): 평균 %.3f ms · 최대 %.3f ms\n", n_step ? t_act / n_step : 0.0, t_act_max);
    std::printf("RobotEnv vs CPU 시뮬: 위층 명령 다름 %ld · 경로 다름 %ld · 아래층 명령·판 끝 다름 %ld\n", d_dec, d_path, d_cmd);
    const bool ok = d_dec == 0 && d_path == 0 && d_cmd == 0 && !(use_cand && g_refail > 0);   // 후보 규칙이 최근 실패 후보를 다시 고르면 틀림
    std::printf("%s%s\n", ok ? "통과: 실물 합친 탐사 노드 == 시뮬 (비트)" : "다름", first_bad >= 0 ? (" — 처음 다른 걸음 " + std::to_string(first_bad)).c_str() : "");
    return ok ? 0 : 1;
  } catch (const std::exception& ex) {
    std::fprintf(stderr, "low_explore_check: %s\n", ex.what());
    return 1;
  }
}
