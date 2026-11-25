// 물체로 가기(주행 목표 서버) 시뮬 재기: 실물 노드 /explore/explorer 의 주행 목표 길(RobotEnv — A* + 지역 계획기 + 깊이 층, 노드와 같은 코드)을 명령을 내는 쪽으로,
// CPU 시뮬(환경 하나, 속도 행동 — 섀시 · 바퀴 한도 · 미끄러짐 · 라이다 · 깊이 물리)을 세계로 돌려 목표에 닿는 시간 · 속도 · 닿음 · 갇힘 · 제자리 회전 몫을 잰다.
//   노드와 같게: 저장 지도(/map)로 로봇 지도의 모르는 칸을 채움(정답 격자 — 몸통 높이 막힘 100 · 갈 수 있는 바닥 0 · 나머지 모름), 저장 지도 벽 둘레 깊이 표시 지움,
//   주행 목표 동안의 설정(nav_weight_mid_dist · nav_arrive_far_m · nav_turn_first · nav_inside_anchor — config/explorer.yaml · explorer_node.cpp nav_begin),
//   끝 판정 tsk::Goto (scripts/task_sup.h — 노드 nav_* 값), 막힘 · 경로 없음 nav_stuck_replan_s 이어지면 다시 계획, 아래층 포기 nav_retries 번 다시, 움직인 거리 진척 nav_progress_*.
//   다른 점: 사람 · 목표 쪽 바라보기 복구 · 닿음 기다림은 없음(con_mask 0 — 노드 기본처럼 닿음 신호로 안 섬), 지도 자세 오차 0 (low_explore_check 와 같게).
// 목표: 장면 시작 칸(spawn — 둘레 spawn_clearance 가 빈 갈 수 있는 바닥) 가운데 막힘까지 --goal-clear(0.45 m) 넘게 트인 칸(물체 앞 설 자리 꼴)을 씨앗으로,
// 앞 목표에서 직선 --min-d ~ --max-d m. 목표에 닿거나 못 가면 그 자리에서 다음 목표 (이어 달림).
// 정답 충돌(몸통이 형상과 겹침)이 나면 그 판은 닿음으로 끝내고 다음 목표는 새 시작 칸에서.
//   goto_check <장면.scene> [--env env.yaml] [--model sensor_model.yaml] [--seed 1] [--goals 6] [--min-d 3] [--max-d 12] [--max-s 90]
//              [--dump 못 간 목표 둘레 지도 PGM 폴더] [--nav nav.yaml (explorer.yaml 꼴 /explore/** ros__parameters 의 nav_* — 없으면 노드 기본값)] [--log 목표마다.tsv] [--step-log 걸음마다.tsv]
//              [--start x y θ --goal x y (정한 자리에서 정한 목표 하나 — 좁은 틈 장면)]
//              [--start x y θ --object x y [--known x0 y0 x1 y1]] — "○○ 로 가" 규칙째 (노드 rule_goto 와 같은 object_pick.h plan_goto): 물체 자리에서 설 자리를 지금 지도
//                (로봇 지도 — 노드 /map 자리)로 고르고, 없으면 다가가기로 가서 지도를 넓히고 다시 고름. --known: 저장 지도를 이 상자 안만 줌 (나머지 모름 — 문 너머 방을
//                아직 안 본 꼴). 설 자리 · 다가가기 값은 nav.yaml /explore/** 의 stand_* · goal_approach_* (없으면 노드 기본). 끝 줄 OBJ … (성공 · 걸린 시간 · 다가가기 번 · 까닭)
//   nav.yaml 에서 읽는 곧은 구간 · 돌기: nav_straight_m · nav_straight_weight · nav_rotate_angle (노드 nav_begin 과 같게)
// 표준 출력 끝 줄: 목표마다 한 줄 GOAL … 과 합 SUM …
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "env_api.h"
#include "limo_fire_explore/robot_env.h"
#include "task_sup.h"
#include "limo_fire_explore/object_pick.h"

namespace {
struct Tap : sim::CpuTap {
  limo_fire_explore::RobotEnv* robot = nullptr;
  limo_fire_explore::Scan sc;
  bool have = false, active = true;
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
    if (!active) { have = false; return; }
    if (!have) throw std::runtime_error("걸음에 라이다 장이 없음");
    limo_fire_explore::Proprio p;
    p.wheel_v = e.drive.wv;
    p.wheel_vy = e.drive.wvy;
    p.wheel_w = e.drive.ww;
    p.gyro_z = e.gyro;
    for (int i = 0; i < 7; ++i) p.imu[i] = e.imu.out[i];
    robot->step(p, sc);
    have = false;
  }
};

// 노드 주행 목표 값 (explorer_node.cpp declare_parameter 기본 + config/explorer.yaml)
struct NavP {
  double arrive_m = 0.25, arrive_far_m = 0.5, yaw_tol = 0.25, face_timeout_s = 5.0, nopath_s = 5.0, band_s = 1.0, band_gain_m = 0.01, reach_m = 0.05;
  double prog_m = 0.5, prog_s = 15.0, stuck_replan_s = 1.0, weight_mid = 0.25, wall_ring_m = 0.15;
  double occ_ring_m = 0.15, lidar_clear_m = 3.0, check_s = 0.2, check_from_m = 0.3, check_dist_m = 2.0, floor_tol = 0.018, floor_range = 2.5;
  int floor_min_pts = 1;
  int retries = 3, looks = 3;
  double look_s = 3.0;
  limo_fire_explore::StandCfg stand;         // /explore/** stand_* (노드와 같은 기본)
  limo_fire_explore::ApproachCfg approach;   // goal_approach_*
  std::vector<std::string> side_classes;     // stand_robot_side_classes
  double side_weight = 1.0;
  bool turn_first = true, inside_anchor = true, face = true;
  double straight_m = -1.0;   // 주행 목표 동안 곧은 구간 상한 (m, 0 = 끔 · 음수 = env.yaml 그대로) — explorer.yaml nav_straight_m
  int straight_w = 1;         //   직선이 지나도 되는 무게 하한 — nav_straight_weight
  double rotate_rad = -1.0;   // 주행 목표 동안 제자리에서 도는 방향 차 (rad, 음수 = env.yaml 그대로) — nav_rotate_angle
};
void load_nav(const std::string& f, NavP& n) {
  const YAML::Node root = YAML::LoadFile(f);
  for (const auto& kv : root) {
    const YAML::Node p = kv.second["ros__parameters"];
    if (!p) continue;
    const auto d = [&](const char* k, double& v) { if (p[k]) v = p[k].as<double>(); };
    d("nav_arrive_m", n.arrive_m); d("nav_arrive_far_m", n.arrive_far_m); d("nav_yaw_tol", n.yaw_tol); d("nav_face_timeout_s", n.face_timeout_s);
    d("nav_nopath_s", n.nopath_s); d("nav_band_s", n.band_s); d("nav_band_gain_m", n.band_gain_m); d("nav_reach_m", n.reach_m);
    d("nav_progress_m", n.prog_m); d("nav_progress_s", n.prog_s); d("nav_stuck_replan_s", n.stuck_replan_s); d("nav_weight_mid_dist", n.weight_mid);
    d("nav_wall_ring_m", n.wall_ring_m); d("nav_straight_m", n.straight_m); d("nav_rotate_angle", n.rotate_rad);
    if (p["nav_straight_weight"]) n.straight_w = p["nav_straight_weight"].as<int>();
    d("nav_occ_ring_m", n.occ_ring_m); d("nav_lidar_clear_m", n.lidar_clear_m); d("nav_check_s", n.check_s); d("nav_check_from_m", n.check_from_m);
    d("nav_check_dist_m", n.check_dist_m); d("nav_floor_tol", n.floor_tol); d("nav_floor_range", n.floor_range);
    if (p["nav_floor_min_pts"]) n.floor_min_pts = p["nav_floor_min_pts"].as<int>();
    if (p["nav_retries"]) n.retries = p["nav_retries"].as<int>();
    if (p["nav_looks"]) n.looks = p["nav_looks"].as<int>();
    d("nav_look_s", n.look_s);
    if (p["nav_turn_first"]) n.turn_first = p["nav_turn_first"].as<bool>();
    if (p["nav_inside_anchor"]) n.inside_anchor = p["nav_inside_anchor"].as<bool>();
    if (p["nav_face_goal"]) n.face = p["nav_face_goal"].as<bool>();
    d("stand_dist", n.stand.stand_dist); d("stand_band", n.stand.stand_band); d("robot_radius", n.stand.robot_radius); d("stand_clear_radius", n.stand.clear_radius);
    if (p["occupied_threshold"]) n.stand.occupied = p["occupied_threshold"].as<int>();
    if (p["goal_approach_hops"]) n.approach.max_hops = p["goal_approach_hops"].as<int>();
    d("goal_approach_min_gain_m", n.approach.min_gain); d("goal_approach_pass_radius", n.approach.pass_radius); d("stand_side_weight", n.side_weight);
    if (p["stand_robot_side_classes"]) n.side_classes = p["stand_robot_side_classes"].as<std::vector<std::string>>();
  }
}
}  // namespace

int main(int argc, char** argv) {
  setenv("SIM_EXACT", "1", 0);
  std::string scene, env_path = SIM_CONFIG_DIR "/env.yaml", model_path = SIM_CONFIG_DIR "/sensor_model.yaml", nav_path, log_path, step_path, dump_dir;
  uint64_t seed = 1;
  int n_goals = 6;
  double min_d = 3.0, max_d = 12.0, max_s = 90.0, goal_clear = 0.45;
  bool have_start = false, have_goal = false;
  float start_p[3] = {0.f, 0.f, 0.f}, goal_p[2] = {0.f, 0.f}, obj_p[2] = {0.f, 0.f}, known_p[4] = {0.f, 0.f, 0.f, 0.f};
  bool have_obj = false, have_known = false, obj_pick = false;   // --object-pick: 물체 자리를 목표 고르기 규칙(시작에서 --min-d ~ --max-d)으로 하나
  float known_r = 0.f;   // --known-r: 저장 지도를 시작 자리 둘레 이 반경 안만 (m, 0 = 끔)
  std::string obj_cls = "door";   // --object-class: 로봇 쪽 우선 클래스인지 (stand_robot_side_classes)   // --start x y θ · --goal x y (좁은 틈 장면 — 정한 자리에서 정한 목표 하나)
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto nx = [&]() -> std::string { if (i + 1 >= argc) throw std::runtime_error(a + " 뒤에 값"); return argv[++i]; };
      if (a == "--seed") seed = std::stoull(nx());
      else if (a == "--goals") n_goals = std::stoi(nx());
      else if (a == "--min-d") min_d = std::stod(nx());
      else if (a == "--max-d") max_d = std::stod(nx());
      else if (a == "--max-s") max_s = std::stod(nx());
      else if (a == "--env") env_path = nx();
      else if (a == "--model") model_path = nx();
      else if (a == "--nav") nav_path = nx();
      else if (a == "--log") log_path = nx();
      else if (a == "--step-log") step_path = nx();
      else if (a == "--dump") dump_dir = nx();
      else if (a == "--goal-clear") goal_clear = std::stod(nx());
      else if (a == "--start") { for (float& q : start_p) q = std::stof(nx()); have_start = true; }
      else if (a == "--goal") { goal_p[0] = std::stof(nx()); goal_p[1] = std::stof(nx()); have_goal = true; n_goals = 1; }
      else if (a == "--object") { obj_p[0] = std::stof(nx()); obj_p[1] = std::stof(nx()); have_obj = true; }
      else if (a == "--object-class") obj_cls = nx();
      else if (a == "--known") { for (float& q : known_p) q = std::stof(nx()); have_known = true; }
      else if (a == "--known-r") known_r = std::stof(nx());
      else if (a == "--object-pick") { have_obj = true; obj_pick = true; }
      else if (a[0] == '-') throw std::runtime_error("모르는 인자 " + a);
      else scene = a;
    }
    if (scene.empty()) throw std::runtime_error("goto_check <장면.scene> [--seed 1] [--goals 6] [--min-d 3] [--max-d 12] [--max-s 90] [--nav explorer.yaml] [--log 목표.tsv]");
    NavP np;
    if (!nav_path.empty()) load_nav(nav_path, np);
    sim::EnvHostCfg hc = sim::load_env_cfg(env_path);
    hc.cfg.pe_xy = hc.cfg.pe_yaw = 0.f;
    hc.cfg.con_mask = 0;   // 노드 기본 (닿음 신호로 안 섬)
    // 세계(시뮬): 속도 행동 — 명령은 RobotEnv 가 냄. 판 끝 규칙(닫힘 · 진행 없음 · 시간 · 닿음)은 안 씀 (아래에서 시계를 0 으로)
    sim::EnvHostCfg hw = hc;
    hw.cfg.action_mode = sim::kActVelocity;
    hw.cfg.act_raw = 1;
    hw.cfg.low_stat = hw.cfg.low_task = hw.cfg.low_rl = hw.cfg.low_explore = 0;
    hw.cfg.con_end = 0;
    hw.cfg.max_steps = 1 << 30;
    // 로봇(노드 몫): RobotEnv 가 계층형 · 아래층 걸음 길 · 합친 탐사 모드로 둠. 주행 목표 동안의 설정
    if (np.weight_mid > 0.0) hc.cfg.path_r_mid = (float)np.weight_mid;
    hc.cfg.path_goal_far = (float)np.arrive_far_m;
    hc.cfg.lp.turn_first = np.turn_first ? 1 : 0;
    hc.cfg.lp.inside_anchor = np.inside_anchor ? 1 : 0;
    const sim::LidarModel lidar = sim::load_lidar_model(model_path);
    sim::Scene sc = sim::load_scene(scene);
    std::vector<sim::World> worlds{sim::build_world(scene, sc, hw, true)};
    const sim::World& W = worlds[0];
    sim::set_cpu_threads(1);
    sim::Env cpu(hw, worlds, lidar, 1, seed, false);
    cpu.reset();
    std::vector<sim::EnvState> st;
    cpu.get_state(st);
    limo_fire_explore::RobotEnv robot(hc);
    if (np.straight_m >= 0.0) robot.set_straight(np.straight_m > 0.0, (int)std::lround(np.straight_m / hc.cfg.res), np.straight_w);   // 노드 nav_begin
    if (np.rotate_rad > 0.0) robot.set_trk_rotate((float)np.rotate_rad);
    // 저장 지도 (정답 격자 — 노드가 받는 Cartographer /map 자리): 막힘 100 · 갈 수 있는 바닥 0 · 나머지 −1
    std::vector<int8_t> occ((size_t)W.gw * W.gh, -1);
    for (size_t i = 0; i < occ.size(); ++i) occ[i] = (W.grid[i] & sim::kCellBlocked) ? 100 : ((W.grid[i] & sim::kCellFloor) ? 0 : -1);
    if (have_known || known_r > 0.f) {   // 저장 지도는 상자 안 · 시작 둘레만 (문 너머 방은 아직 모름)
      const double sx = have_start ? start_p[0] : st[0].x, sy = have_start ? start_p[1] : st[0].y;   // 시작 자리 (없으면 리셋 자리 — 아래 restart 와 같음)
      for (size_t i = 0; i < occ.size(); ++i) {
        const double x = W.ox + ((int)(i % W.gw) + 0.5) * hc.cfg.res, y = W.oy + ((int)(i / W.gw) + 0.5) * hc.cfg.res;
        if (have_known && (x < known_p[0] || x > known_p[2] || y < known_p[1] || y > known_p[3])) occ[i] = -1;
        if (known_r > 0.f && std::hypot(x - sx, y - sy) > known_r) occ[i] = -1;
      }
    }
    if (have_obj) {
      n_goals = std::max(1, np.approach.max_hops + 1);   // 다리(설 자리 하나 + 다가가기 max_hops 번)
      if (std::find(np.side_classes.begin(), np.side_classes.end(), obj_cls) != np.side_classes.end()) np.stand.side_weight = np.side_weight;
    }
    int obj_hops = 0;
    double obj_t = 0.0;
    bool obj_done = false, obj_ok = false;
    std::string obj_why = "시간";
    std::vector<int8_t> cur_map;   // 지금 지도 (로봇 지도 칸 종류 — 노드 /map 자리)
    std::optional<std::pair<double, double>> obj_keep;
    std::mt19937_64 rng(seed * 7919ULL + 17ULL), rng2(seed * 104729ULL + 3ULL);   // 목표 차례 · 충돌 뒤 새 시작 (따로 — 조건이 달라도 목표 차례가 같게)
    const double dt = (double)hw.cfg.substeps * hw.cfg.dt;
    Tap tap;
    tap.robot = &robot;
    FILE* lf = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "w");
    if (lf) std::fprintf(lf, "scene\tseed\tgoal\tok\twhy\tt_s\tstraight_m\tdriven_m\tv_avg\tv_eff\trot_frac\tstraight_frac\tgt_hits\tstuck10\tturns\tn_wp\n");
    FILE* sf = step_path.empty() ? nullptr : std::fopen(step_path.c_str(), "w");
    if (sf) std::fprintf(sf, "goal\tt\tx\ty\tth\tv\tw\tcmd_v\tcmd_w\tp_n\tp_i\tlk\tgoal_cell\ttarget\tgaveup\tp_mode\n");
    bool stale_depth = false;   // 자세를 바꾼 뒤 첫 걸음: 시뮬 깊이 관측은 아직 바꾸기 전 자세에서 그린 것 (다음 걸음에 새로 그림) — 층에 안 넣음
    const auto restart = [&](float x, float y, float th) {   // 시뮬 상태를 (x, y, θ) 에 놓고 RobotEnv 판을 새로 (저장 지도 채움)
      stale_depth = true;
      cpu.reset();
      cpu.get_state(st);
      sim::EnvState e = st[0];
      e.x = e.x0 = x;
      e.y = e.y0 = y;
      e.th = e.th0 = th;
      e.ex = e.ey = e.eth = 0.f;
      sim::cam_hist_fill(e);
      cpu.set_state(0, e);
      cpu.get_state(st);
      limo_fire_explore::Proprio p0;
      p0.wheel_v = e.drive.wv; p0.wheel_vy = e.drive.wvy; p0.wheel_w = e.drive.ww; p0.gyro_z = e.gyro;
      for (int i = 0; i < 7; ++i) p0.imu[i] = e.imu.out[i];
      const limo_fire_explore::RobotEnv::Window win{W.ox, W.oy, W.gw, W.gh};
      robot.reset(e.x, e.y, e.th, p0, e.noise.fov, &win);
      const int np0 = robot.prime_map(occ.data(), W.gw, W.gh, hc.cfg.res, W.ox, W.oy, 65, 25, (int16_t)(mdp::kOccL + hc.cfg.l_hit), (int16_t)(2 * hc.cfg.l_miss));
      if (std::getenv("GOTO_DEBUG")) std::fprintf(stderr, "prime %d cells, world %d x %d at (%.2f, %.2f), size %d\n", np0, W.gw, W.gh, W.ox, W.oy, hc.cfg.size);
      if (np.wall_ring_m > 0.0) robot.set_wall_ring(occ.data(), W.gw, W.gh, hc.cfg.res, W.ox, W.oy, 65, (float)np.wall_ring_m);
    };
    {
      const sim::EnvState& e = st[0];
      if (have_start) restart(start_p[0], start_p[1], start_p[2]);
      else restart(e.x, e.y, e.th);
    }
    sim::set_cpu_tap(&tap);
    const auto cell_of = [&](float x, float y) {
      const int cx = (int)std::floor((x - W.ox) / hc.cfg.res), cy = (int)std::floor((y - W.oy) / hc.cfg.res);
      return (cx < 0 || cy < 0 || cx >= W.gw || cy >= W.gh) ? -1 : cy * W.gw + cx;
    };
    // 합 (목표마다)
    int n_ok = 0, n_fail = 0, n_hit = 0, n_stuck = 0;
    double s_t_ok = 0, s_drv_ok = 0, s_str_ok = 0, s_rot = 0, s_strt = 0, s_steps = 0;
    std::vector<float> act((size_t)mdp::act::DIM, 0.f), fl_xy, bd_xy;
    std::vector<int32_t> dn;
    cpu.get_state(st);
    double ref_x = st[0].x, ref_y = st[0].y;   // 목표 고르는 기준 = 앞 목표 (처음은 장면 시작) — 로봇이 선 자리와 무관하게 같은 씨앗이면 같은 목표 차례
    for (int g = 0; g < n_goals; ++g) {
      cpu.get_state(st);
      sim::EnvState e0 = st[0];
      // 목표 고르기: 시작 칸 가운데 앞 목표에서 직선 min_d ~ max_d (400 번 안에 없으면 max_d 안 가장 먼 것)
      int gc = -1;
      double best_far = -1;
      for (int k = 0; k < 400; ++k) {
        const int c = W.spawn[(size_t)(rng() % W.spawn.size())];
        if ((double)W.clear[(size_t)c] * 0.01 < goal_clear) continue;   // 물체 앞 설 자리처럼 트인 곳 (가구 밑 · 좁은 틈 안 목표는 뺌 — --goal-clear)
        const double cx = W.ox + (c % W.gw + 0.5) * hc.cfg.res, cy = W.oy + (c / W.gw + 0.5) * hc.cfg.res;
        const double d = std::hypot(cx - ref_x, cy - ref_y);
        if (d >= min_d && d <= max_d) { gc = c; break; }
        if (d <= max_d && d > best_far) { best_far = d; gc = c; }
      }
      if (gc < 0 && !have_goal && !have_obj) break;
      bool leg_approach = false;
      float ogx = 0.f, ogy = 0.f;
      if (have_obj) {   // 노드 rule_goto: 지금 지도로 설 자리 · 다가가기
        if (obj_done) break;
        if (obj_pick && g == 0) {
          if (gc < 0) break;
          obj_p[0] = (float)(W.ox + (gc % W.gw + 0.5) * hc.cfg.res);
          obj_p[1] = (float)(W.oy + (gc / W.gw + 0.5) * hc.cfg.res);
        }
        cur_map.assign((size_t)W.gw * W.gh, -1);
        for (int y = 0; y < W.gh; ++y)
          for (int x = 0; x < W.gw; ++x) {
            const int16_t l = robot.lmap()[(size_t)y * hc.cfg.size + x];
            const int k = mdp::cell_class(l);
            cur_map[(size_t)y * W.gw + x] = k == mdp::kUnk ? -1 : (k == mdp::kOcc ? 100 : 0);
          }
        const auto pl = limo_fire_explore::plan_goto(cur_map.data(), W.gw, W.gh, hc.cfg.res, W.ox, W.oy, e0.x, e0.y, obj_p[0], obj_p[1], np.stand, np.approach, obj_hops, obj_keep);
        if (pl.kind == limo_fire_explore::GotoPlan::kNone) { obj_done = true; obj_why = pl.why; break; }
        leg_approach = pl.kind == limo_fire_explore::GotoPlan::kApproach;
        if (!leg_approach) obj_keep = std::make_pair(pl.x, pl.y);
        ogx = (float)pl.x;
        ogy = (float)pl.y;
      }
      const float gx = have_obj ? ogx : have_goal ? goal_p[0] : (float)(W.ox + (gc % W.gw + 0.5) * hc.cfg.res),
                  gy = have_obj ? ogy : have_goal ? goal_p[1] : (float)(W.oy + (gc / W.gw + 0.5) * hc.cfg.res);
      const double px0 = ref_x, py0 = ref_y;
      ref_x = gx;
      ref_y = gy;
      const float yaw = have_obj ? std::atan2(obj_p[1] - gy, obj_p[0] - gx) : std::atan2(gy - (float)py0, gx - (float)px0);   // 물체 모드: 물체를 봄 (노드와 같음)
      if (std::getenv("GOTO_DEBUG")) {
        const int c0 = cell_of(gx, gy);
        std::fprintf(stderr, "goal (%.2f, %.2f) cell %d grid %d occ %d lmap %d\n", gx, gy, c0, (int)W.grid[(size_t)c0], (int)occ[(size_t)c0],
                     (int)robot.lmap()[(size_t)(c0 / W.gw) * hc.cfg.size + (c0 % W.gw)]);
      }   // 바라볼 방향 = 앞 목표 → 이 목표 (조건과 무관)
      tsk::Params tp;
      tp.arrive_m = (float)np.arrive_m;
      tp.arrive_far_m = (float)np.arrive_far_m;
      tp.face_tol = (float)np.yaw_tol;
      tp.face_timeout_s = (float)np.face_timeout_s;
      tp.stall_s = 1e9f;
      tp.nopath_s = (float)np.nopath_s;
      tp.band_s = (float)np.band_s;
      tp.band_gain_m = (float)np.band_gain_m;
      tp.reach_m = (float)np.reach_m;
      tsk::Goto nav(tp);
      double t = 0.0;
      nav.start(gx, gy, np.face, gx + std::cos(yaw), gy + std::sin(yaw), t);
      robot.clear_gaveup();
      robot.force_replan();
      const int gave0 = robot.state().p_gaveup;
      int gave_base = gave0, retries = 0, np_from = -1, kick = -1000000, check_at = -1000000, look_until = -1, looks = 0;
      double ax = e0.x, ay = e0.y, at = 0.0;
      const char* why = "시간";
      bool ok = false, hit = false;
      double driven = 0.0, px = e0.x, py = e0.y;
      int rot_steps = 0, straight_steps = 0, steps = 0, turns = 0, max_wp = 0;
      int prev_rot = 0;
      std::vector<float> hx, hy;   // 1 s 마다 자리 (10 s 갇힘)
      bool stuck = false;
      sim::LowCmd cur{-2, 0};
      const int max_steps = (int)std::lround(max_s / dt);
      for (int k = 0; k < max_steps; ++k) {
        t = k * dt;
        sim::LowCmd c = nav.cmd(cell_of);
        if (tp.band_s > 0.f) c.goal_tol = tp.reach_m;
        if (look_until >= 0) { c = sim::LowCmd{-1, 1}; c.face = cell_of(gx, gy); }   // 목표 쪽 바라보기 (노드 apply_nav_cmd)
        if (c.target != cur.target || c.follow != cur.follow || c.face != cur.face || c.goal_tol != cur.goal_tol) { robot.set_cmd(c); cur = c; }
        std::vector<uint8_t> img;
        cpu.get_depth(img);
        if (stale_depth) { std::fill(img.begin(), img.end(), (uint8_t)0); stale_depth = false; }   // 옛 자세 영상 → 모두 구멍 (점 없음)
        robot.set_depth(img.data());
        robot.set_slot(0);
        // 노드 주행 목표의 깊이 층 걷어내기 (explorer_node.cpp on_scan_tf — 저장 지도 벽 둘레 · 라이다 막힘 둘레 · 라이다 빔이 지나간 칸 · 바닥이 보인 칸).
        // 바닥이 보인 칸(clear_floor_cells)은 노드가 원본 깊이 영상(4 픽셀 걸러 19200 점)으로, 여기는 시뮬 깊이 관측 64 × 40 픽셀로 — 노드보다 덜 지움 (보수)
        const auto clean = [&]() {
          robot.mask_cam_wall();
          robot.mask_cam_near_occ((float)np.occ_ring_m, 3.0f);
          if (np.lidar_clear_m > 0.0) robot.clear_cam_by_lidar((float)np.lidar_clear_m);
          if (np.floor_tol > 0.0) {
            const sim::EnvCfg& rc = robot.cfg();
            const sim::EnvState& rs = robot.state();
            const float tol = (float)std::min(np.floor_tol, (double)rc.cam_min_h - 0.002), ct = std::cos(rs.th), st2 = std::sin(rs.th);
            fl_xy.clear();
            bd_xy.clear();
            for (int i = 0; i < mdp::obs::DEPTH_SIZE; ++i) {
              float bx, by, bz;
              if (!sim::cam_point_base(rc, img[(size_t)i], i, &bx, &by, &bz)) continue;
              if (std::hypot(bx - rc.cam_x, by - rc.cam_y) > np.floor_range) continue;
              const bool fl = std::fabs(bz) <= tol, band = bz >= rc.cam_min_h && bz <= rc.cam_max_h;
              if (!fl && !band) continue;
              std::vector<float>& V = fl ? fl_xy : bd_xy;
              V.push_back(rs.x + ct * bx - st2 * by);
              V.push_back(rs.y + st2 * bx + ct * by);
            }
            robot.clear_cam_cells(fl_xy.data(), (int)(fl_xy.size() / 2), bd_xy.data(), (int)(bd_xy.size() / 2), np.floor_min_pts);
          }
        };
        clean();
        robot.low_prepare();
        clean();
        if (nav.active() && k - check_at >= (int)std::lround(np.check_s / dt)) {   // 경로 미리 보기 (노드 nav_check_*)
          check_at = k;
          if (robot.path_ahead_blocked((float)np.check_from_m, (float)np.check_dist_m)) { robot.force_replan(); robot.low_prepare(); }
        }
        float v, w;
        robot.low_act(&v, &w);
        act.assign(act.size(), 0.f);
        act[0] = v;
        act[2] = w;
        {   // 세계 판 끝 시계를 0 으로 (주행 목표 재기는 판 끝 규칙과 무관)
          cpu.get_state(st);
          sim::EnvState s = st[0];
          s.since_prog = 0;
          s.since_occ = 0;
          cpu.set_state(0, s);
        }
        cpu.step(act.data());
        cpu.get_done(dn);
        cpu.get_state(st);
        const sim::EnvState& e = st[0];
        const sim::EnvState& re = robot.state();
        ++steps;
        driven += std::hypot(e.x - px, e.y - py);
        px = e.x;
        py = e.y;
        const bool rot = std::fabs(e.v) < 0.05f && std::fabs(e.w) > 0.3f;
        rot_steps += rot;
        if (rot && !prev_rot) ++turns;
        prev_rot = rot;
        straight_steps += e.v > 0.5f && std::fabs(e.w) < 0.2f;
        max_wp = std::max(max_wp, (int)re.p_n);
        if (sf) std::fprintf(sf, "%d\t%.1f\t%.3f\t%.3f\t%.4f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%d\t%d\t%d\t%d\t%d\n", g, t, e.x, e.y, e.th, e.v, e.w, v, w, re.p_n, re.p_i,
                             robot.low_ep().kind, re.goal_cell, robot.low_cmd().target, re.p_gaveup, re.p_mode);
        if (e.collided) { hit = true; why = "정답 충돌"; break; }
        if (k % (int)std::lround(1.0 / dt) == 0) {
          hx.push_back(e.x);
          hy.push_back(e.y);
          const size_t n = hx.size();
          if (n > 10 && std::hypot(hx[n - 1] - hx[n - 11], hy[n - 1] - hy[n - 11]) < 0.3) stuck = true;
        }
        // 노드 sense() 의 주행 목표 몫 (explorer_node.cpp)
        const double tn = (k + 1) * dt;
        const tsk::Ev ev = nav.step(tn, re.x + re.ex, re.y + re.ey, re.th + re.eth, re.goal_cell >= 0 && re.p_n <= 0,
                                    tsk::path_end(re, W.ox, W.oy, hc.cfg.res, tp.band_s > 0.f ? tp.reach_m + 0.02f : hc.cfg.goal_tol), re.goal_cell < 0 && re.p_n <= 0);
        if (std::hypot(re.x - ax, re.y - ay) > np.prog_m) { ax = re.x; ay = re.y; at = tn; }
        if (ev == tsk::kArrived) { ok = true; why = "도착"; break; }
        if (ev == tsk::kFailed) { why = nav.why(); break; }
        if (re.p_gaveup > gave_base && retries >= np.retries) { why = "아래층 포기"; break; }
        if (re.p_gaveup > gave_base) { robot.clear_gaveup(); gave_base = re.p_gaveup; robot.force_replan(); ++retries; }
        else if (tn - at > np.prog_s) { why = "진척 없음"; break; }
        const int lk = robot.low_ep().kind;
        if (lk == sim::kLowNoPath || lk == sim::kLowImm || lk == sim::kLowRotBlocked) {
          if (np_from < 0) np_from = k;
          if (k - np_from >= (int)std::lround(np.stuck_replan_s / dt)) {
            np_from = -1;
            if (lk == sim::kLowNoPath && looks < np.looks && look_until < 0) { look_until = k + (int)std::lround(np.look_s / dt); ++looks; }   // 노드: 경로 없음 → 목표 쪽 바라보기
            else robot.force_replan();
          }
        } else {
          np_from = -1;
        }
        if (look_until >= 0) {
          at = tn;   // 바라보는 동안 진척 시계 새로 (노드와 같음)
          const float err = std::remainder(std::atan2(gy - (re.y + re.ey), gx - (re.x + re.ex)) - (re.th + re.eth), 6.2831853f);
          if (k >= look_until || std::fabs(err) < hc.cfg.face_tol) { look_until = -1; cur = sim::LowCmd{-2, 0}; robot.force_replan(); }
        }
        if ((robot.low_ep().hold != 0 || robot.low_rl().stall) && k - kick >= hc.cfg.decide_steps) { robot.force_replan(); kick = k; }
      }
      if (!ok && !dump_dir.empty()) {   // 못 간 목표: 둘레 로봇 지도 PGM (노드 nav_dump 와 같은 색 — 254 빈 · 0 막힘 · 60 약한 막힘 · 100 깊이 층 · 205 모름 · 30 로봇 · 160 목표 · 220 경로)
        const sim::EnvBatch& b = robot.batch();
        const sim::EnvState& e = robot.state();
        const sim::MapDev& m = robot.map();
        const int R = (int)std::lround(8.0 / hc.cfg.res);
        int rcx, rcy, qx, qy;
        sim::cell_of(hc.cfg, m, e.x + e.ex, e.y + e.ey, &rcx, &rcy);
        std::vector<uint8_t> img((size_t)(2 * R) * (2 * R), 205);
        for (int j = 0; j < 2 * R; ++j)
          for (int i = 0; i < 2 * R; ++i) {
            const int x = rcx - R + i, y = rcy - R + j;
            if (x < 0 || y < 0 || x >= m.gw || y >= m.gh) continue;
            const int16_t l = b.lmap[(size_t)y * hc.cfg.size + x];
            uint8_t v = mdp::cell_class(l) == mdp::kUnk ? 205 : mdp::cell_class(l) == mdp::kOcc ? 0 : 254;
            if (v == 254 && sim::path_lethal(b, e, 0, x, y, rcx, rcy)) v = 60;
            if (sim::cam_lethal(b, 0, x, y)) v = 100;
            img[(size_t)(2 * R - 1 - j) * (2 * R) + i] = v;
          }
        const auto put = [&](int x, int y, uint8_t v) {
          const int i = x - rcx + R, j = y - rcy + R;
          if (i >= 0 && j >= 0 && i < 2 * R && j < 2 * R) img[(size_t)(2 * R - 1 - j) * (2 * R) + i] = v;
        };
        for (int q = 0; q < e.p_n; ++q) put(e.wp[2 * q], e.wp[2 * q + 1], 220);
        sim::cell_of(hc.cfg, m, gx, gy, &qx, &qy);
        put(qx, qy, 160);
        put(rcx, rcy, 30);
        std::string stem = scene.substr(scene.find_last_of('/') + 1);
        stem = stem.substr(0, stem.find('.'));
        char fn[512];
        std::snprintf(fn, sizeof fn, "%s/%s_s%llu_g%d.pgm", dump_dir.c_str(), stem.c_str(), (unsigned long long)seed, g);
        if (FILE* f = std::fopen(fn, "wb")) {
          std::fprintf(f, "P5\n# %s robot (%.2f, %.2f) goal (%.2f, %.2f) res %.2f\n%d %d\n255\n", why, e.x, e.y, gx, gy, hc.cfg.res, 2 * R, 2 * R);
          std::fwrite(img.data(), 1, img.size(), f);
          std::fclose(f);
        }
      }
      const double T = steps * dt;
      const double str = std::hypot(gx - e0.x, gy - e0.y);
      const double fr = steps > 0 ? (double)rot_steps / steps : 0.0, fs = steps > 0 ? (double)straight_steps / steps : 0.0;
      std::printf("GOAL\t%s\t%llu\t%d\t%d\t%s\t%.1f\t%.2f\t%.2f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%d\t%d\n", W.name.c_str(), (unsigned long long)seed, g, ok, why, T, str, driven,
                  T > 0 ? driven / T : 0.0, T > 0 ? str / T : 0.0, fr, fs, hit, stuck, turns, max_wp);
      if (lf) std::fprintf(lf, "%s\t%llu\t%d\t%d\t%s\t%.1f\t%.2f\t%.2f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%d\t%d\n", W.name.c_str(), (unsigned long long)seed, g, ok, why, T, str, driven,
                           T > 0 ? driven / T : 0.0, T > 0 ? str / T : 0.0, fr, fs, hit, stuck, turns, max_wp);
      if (have_obj) {
        obj_t += T;
        if (!ok) { obj_done = true; obj_why = why; }
        else if (!leg_approach) { obj_done = true; obj_ok = true; obj_why = "도착"; }
        else ++obj_hops;
      }
      if (ok) { ++n_ok; s_t_ok += T; s_drv_ok += driven; s_str_ok += str; }
      else ++n_fail;
      n_hit += hit;
      n_stuck += stuck;
      s_rot += rot_steps;
      s_strt += straight_steps;
      s_steps += steps;
      if (hit) {   // 정답 충돌: 새 시작 칸에서
        const int c = W.spawn[(size_t)(rng2() % W.spawn.size())];
        restart((float)(W.ox + (c % W.gw + 0.5) * hc.cfg.res), (float)(W.oy + (c / W.gw + 0.5) * hc.cfg.res), (float)((rng2() % 628) * 0.01));
      }
    }
    sim::set_cpu_tap(nullptr);
    if (have_obj) {
      if (!obj_done) obj_why = "다가가기 다 씀";
      std::printf("OBJ\t%s\t%llu\t%d\t%.1f\t%d\t%s\t%.2f\t%.2f\n", W.name.c_str(), (unsigned long long)seed, obj_ok, obj_t, obj_hops, obj_why.c_str(), obj_p[0], obj_p[1]);
      if (lf) std::fprintf(lf, "#OBJ\t%s\t%llu\t%d\t%.1f\t%d\t%s\n", W.name.c_str(), (unsigned long long)seed, obj_ok, obj_t, obj_hops, obj_why.c_str());
    }
    std::printf("SUM\t%s\t%llu\tok %d\tfail %d\thit %d\tstuck %d\tt_ok %.1f\tv_ok %.3f\tveff_ok %.3f\trot %.3f\tstraight %.3f\n", W.name.c_str(), (unsigned long long)seed, n_ok, n_fail,
                n_hit, n_stuck, s_t_ok, s_t_ok > 0 ? s_drv_ok / s_t_ok : 0.0, s_t_ok > 0 ? s_str_ok / s_t_ok : 0.0, s_steps > 0 ? s_rot / s_steps : 0.0,
                s_steps > 0 ? s_strt / s_steps : 0.0);
    if (lf) std::fclose(lf);
    if (sf) std::fclose(sf);
    return 0;
  } catch (const std::exception& ex) {
    std::fprintf(stderr, "goto_check: %s\n", ex.what());
    return 1;
  }
}
