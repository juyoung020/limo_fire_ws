// 아래층 지역 계획기 (local planner — EnvCfg::lp, env.yaml action.path.local_planner, 설계·근거 reports/local_planner_design.md · obstacle_nav.md 15 절).
// A* 전역 경로(웨이포인트 — 결정·재계획 때 hier_path.h 가 짬)는 길잡이로 두고, 걸음(0.1 s)마다 궤적 묶음을 섀시 실측 모형으로 굴려 비용이 가장 낮은 것의
// 첫 명령을 낸다 — Nav2 DWB 처럼 결정적 묶음에서 최솟값을 고르고(같으면 번호 작은 것 — CPU·GPU·실물 노드 비트 같음), 비용 항은 Nav2 MPPI critics 꼴.
// 길에 막힘이 보이면 서지 않고 다른 궤적으로 비켜 간다. 가장 좋은 궤적도 block_steps 안에 부딪히면(진짜 끼임) 그 걸음을 충돌 검사 막힘으로 넘긴다
// (env.h path_step_b — 물러나기 없음이면 제자리 회전). 궤적은 모두 앞으로 · 제자리 회전 · 섬뿐이다 (뒤로 가는 궤적 없음 — 라이다 뒤 140° 사각).
//
// 입력은 실물에서도 같은 값만: 로봇 지도(막힘 + 3 m 안 약한 막힘 — path_lethal), 깊이 카메라 층, 지금 라이다 장 끝점, 깊이 열 점(cpts), 지도 자세,
// 지난 명령(cmd_v·cmd_w)·velocity_smoother 상태(vs·ws), 웨이포인트. 정답 격자·참값 속도는 안 씀.
//
// 거리 장 (2026-11-21 7 차, reports/obstacle_nav.md 15 절): 로봇 앞 fwd_off 로 민 kLpW × kLpW 칸 창에서 막힘 칸 가운데까지 **정확한 유클리드 거리**
// (Felzenszwalb · Huttenlocher 2012 "Distance Transforms of Sampled Functions" — 열 · 줄 1 차원 포물선 아래 껍질 두 번, 정수 칸² 라 float 로 정확).
// 질의는 칸 가운데 값의 쌍선형 보간 − 칸 반 (막힘 칸 표면 기준). 옛 3-4 chamfer · 칸 값 그대로 질의(오차 ±0.07 m)는 칸 반 대각 + 근사 오차가 여유보다 커서
// 6 차의 "붙어 있으면 한 눈금 아래 허용" 땜질이 필요했다 — 이 판에서 그 땜질과 가운데 틈 래칫은 뺐다.
// 단단한 충돌 (불변 조건 — 끼이지 않게): 로봇 가운데 ↔ 막힘 표면 < 제자리 회전 반지름(몸통 외접원 0.194 m) + margin.
//   어느 자세든 제자리에서 돌 수 있는 곳에만 서므로, 막다른 곳에서도 돌아서 앞으로 빠져나온다 (제자리 회전 검사 path_imminent 는 패딩 발자국이 이미 걸려 있으면
//   몸통으로 봄 — 같은 뜻. 계획 반경 0.222 m(칸 가운데끼리 — 표면으로 약 0.197)도 같은 값).
//   지금 자세가 이미 그 안이면(사람이 다가옴 · 자세 흔들림 · 새로 본 물체) 그 걸음부터 거리가 줄어드는 걸음만 충돌 — 멀어지거나 나란히는 됨.
// 섀시 모형 굴리기 (걸음 = 행동 주기): 명령은 velocity_smoother 와 같은 식(env.h path_step_b — 가속 a_max · alpha_max). 궤적의 곡률 κ 를 내려고
// 목표 속도를 바퀴 한도가 허락하는 속도(drive.h wheel_vmax — 굽을수록 느림)로 줄이고 ω 명령 = v κ / 돌 때 미끄러짐 몫 (lp_wheel_kappa, w_max 자름),
// 몸통 = lag_mix · 이번 명령 + (1 − lag_mix) · 지난 명령 (섀시 지연 60–80 ms)을 바퀴 한도로 자르고 미끄러짐 몫을 곱함 (lp_body — drive.h drive_step 과 같은 식).
// 사람 (lp_track): 지금 라이다 장 중 로봇 지도가 빈 칸으로 아는 칸(둘레 8 칸 막힘 없음)의 점을 이웃 거리로 군집 → 군집 중심을 등속 칼만 필터로 추적 (가까운 짝부터 연결 —
// leg_tracker / Leigh 외 2015 꼴). 처음 잡힌 자리에서 min_travel 넘게 옮긴 믿을 만한 추적만 움직이는 것 — 그 추적의 예측 중심을 궤적과 견줘 hard_time 안이면 충돌, 뒤는 비용. 추적이 있으면 "섬" 궤적도 넣어
// 사람 길 밖에 비켜 선 뒤 기다리게 한다 (서 있는 자리가 예측 길 위면 그 궤적이 충돌 → 앞으로 · 돌며 비킴).
// 주행 목표 (LowCmd::goal_tol > 0): 경로 끝 허용을 작게 받고 그 안 approach_dist 부터 RPP approach scaling 꼴로 감속하며 끝까지 다가감 (구석 붙기).
// 이 헤더는 namespace sim 안에서 넣는다 (env.h — hier_path.h 뒤).
#pragma once

constexpr int kLpW = 64;          // 거리 장 창 (칸)
constexpr int kLpRef = 12;        // 좁은 틈 가운데 줄: 경로 앞 점 수
constexpr float kLpRefDs = 0.1f;  //   점 간격 (m) — 12 점 = 1.2 m (1 m/s 앞 점 거리 0.6 m + 지평 안 전진 몫)
constexpr float kLpInf = 4.0e6f;  // 막힘 없음 (칸², float 정수가 정확한 2^24 안 — 창 안 최대 2 · 63² 보다 큼)

struct LpWin {
  int gx0, gy0;   // 창 왼쪽 아래 칸 (지도 칸 번호)
};

// 1 차원 제곱 거리 변환 (Felzenszwalb · Huttenlocher 2012, 알고리즘 1): F[off + q · stride] (칸², 막힘 0 · 없음 kLpInf) 를 제자리에서
DEV void lp_edt_line(float* F, int off, int stride) {
  float f[kLpW], z[kLpW + 1];
  int v[kLpW];
  for (int q = 0; q < kLpW; ++q) f[q] = F[off + q * stride];
  int k = 0;
  v[0] = 0;
  z[0] = -kLpInf;
  z[1] = kLpInf;
  for (int q = 1; q < kLpW; ++q) {
    float s;
    for (;;) {
      const int p = v[k];
      s = ((f[q] + (float)(q * q)) - (f[p] + (float)(p * p))) / (float)(2 * (q - p));
      if (s <= z[k] && k > 0) { --k; continue; }
      break;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kLpInf;
  }
  k = 0;
  for (int q = 0; q < kLpW; ++q) {
    while (z[k + 1] < (float)q) ++k;
    const int p = v[k];
    F[off + q * stride] = (float)((q - p) * (q - p)) + f[p];
  }
}

// 거리 장 D[kLpW · kLpW]: 칸 가운데 ↔ 가장 가까운 막힘 칸 가운데 거리 (m, 막힘이 창에 없으면 큰 값)
DEV void lp_field(const EnvBatch& b, const EnvState& e, int env, const LpWin& w, float* D) {
  const EnvCfg& c = b.cfg;
  const MapDev& m = b.maps[e.map];
  const float px = e.x + e.ex, py = e.y + e.ey;
  int rcx, rcy;
  cell_of(c, m, px, py, &rcx, &rcy);
  for (int j = 0; j < kLpW; ++j)
    for (int i = 0; i < kLpW; ++i) {
      const int gx = w.gx0 + i, gy = w.gy0 + j;
      const bool out = gx < 0 || gy < 0 || gx >= m.gw || gy >= m.gh;
      D[j * kLpW + i] = (out || path_lethal(b, e, env, gx, gy, rcx, rcy)) ? 0.f : kLpInf;
    }
  const auto mark = [&](float x, float y) {
    const int i = dm::floor_div(x - m.ox, c.res, c.inv_res) - w.gx0, j = dm::floor_div(y - m.oy, c.res, c.inv_res) - w.gy0;
    if (i >= 0 && j >= 0 && i < kLpW && j < kLpW) D[j * kLpW + i] = 0.f;
  };
  {   // 지금 라이다 장 끝점 (사람·지도에 아직 없는 것)
    float s, co;
    dm::sincosf_d(e.th + e.eth, &s, &co);
    for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
      float x, y, r;
      if (!scan_point(b, e, env, k, &x, &y, &r)) continue;
      mark(px + (co * x - s * y), py + (s * x + co * y));
    }
  }
  if (c.lp.ring) {   // 직전 장들 (링의 지난 kLidarRing − 1 장, 그때 지도 자세 lid_pose) — 돌며 뒤 140° 사각으로 들어간 점 (hier_path.h path_rotate_count 와 같은 기억)
    for (int f = 1; f < kLidarRing; ++f) {
      const int slot = (e.lid_head - f + kLidarRing) % kLidarRing;
      const float* R = b.lidar_ring + ((size_t)env * kLidarRing + slot) * mdp::obs::LIDAR_BINS;
      const float fx = e.lid_pose[3 * slot], fy = e.lid_pose[3 * slot + 1];
      float fs, fc;
      dm::sincosf_d(e.lid_pose[3 * slot + 2], &fs, &fc);
      for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
        const float r = R[k];
        if (!(r < c.map_max_range) || r > c.lp.ring_range) continue;
        const float an = mdp::obs::kLidarMin + ((float)k + 0.5f) * mdp::obs::kLidarBin;
        float s, co;
        dm::sincosf_d(an, &s, &co);
        const float bx = c.mount_x + r * co, by = c.mount_y + r * s;
        mark(fx + (fc * bx - fs * by), fy + (fs * bx + fc * by));
      }
    }
  }
  if (b.cpts) {   // 깊이 열 점 (collision_monitor 출처와 같은 점, 지도 좌표)
    const float* Q = b.cpts + (size_t)env * mdp::obs::DEPTH_W * 2;
    for (int i = 0; i < mdp::obs::DEPTH_W && Q[2 * i] != kCamNone; ++i) mark(Q[2 * i], Q[2 * i + 1]);
  }
  for (int i = 0; i < kLpW; ++i) lp_edt_line(D, i, kLpW);   // 열
  for (int j = 0; j < kLpW; ++j) lp_edt_line(D, j * kLpW, 1);   // 줄
  for (int i = 0; i < kLpW * kLpW; ++i) D[i] = D[i] >= kLpInf ? 1e3f : sqrtf(D[i]) * c.res;
}
// 점 (지도 좌표)의 막힘 표면까지 거리 (m): 칸 가운데 값 넷의 쌍선형 보간 − 칸 반. 창 가장자리 칸 가운데 밖이면 *out = true
DEV float lp_dist(const EnvCfg& c, const MapDev& m, const LpWin& w, const float* D, float x, float y, bool* out) {
  const float u = (x - m.ox) / c.res - (float)w.gx0 - 0.5f, v = (y - m.oy) / c.res - (float)w.gy0 - 0.5f;
  if (!(u >= 0.f && v >= 0.f && u <= (float)(kLpW - 1) && v <= (float)(kLpW - 1))) { *out = true; return 1e9f; }
  int i = (int)u, j = (int)v;
  i = i > kLpW - 2 ? kLpW - 2 : i;
  j = j > kLpW - 2 ? kLpW - 2 : j;
  const float fx = u - (float)i, fy = v - (float)j;
  const float* r0 = D + j * kLpW + i;
  const float* r1 = r0 + kLpW;
  const float d = (1.f - fy) * ((1.f - fx) * r0[0] + fx * r0[1]) + fy * ((1.f - fx) * r1[0] + fx * r1[1]);
  return d - 0.5f * c.res;
}
// 창 (로봇 앞 fwd_off 로 민 가운데)
DEV LpWin lp_window(const EnvCfg& c, const MapDev& m, float px, float py, float pth) {
  float s, co;
  dm::sincosf_d(pth, &s, &co);
  LpWin w;
  w.gx0 = dm::floor_div(px + c.lp.fwd_off * co - m.ox, c.res, c.inv_res) - kLpW / 2;
  w.gy0 = dm::floor_div(py + c.lp.fwd_off * s - m.oy, c.res, c.inv_res) - kLpW / 2;
  return w;
}
// 제자리 회전 반지름 (몸통 사각형 외접원 — 가운데 ↔ 막힘 표면이 이 밖이면 어느 방향이든 몸통이 돌 수 있음). 단단한 반지름 = 이것 + margin (EnvCfg::lp.hard_r)
DEV float lp_rot_r(const EnvCfg& c) { return sqrtf(c.half_len * c.half_len + c.half_wid * c.half_wid); }

// ---------- 움직이는 것 추적 (사람) ----------
// 한 걸음 (path_step_a 앞, 지역 계획기를 쓰든 안 쓰든 걸음마다): 예측 → 군집 → 연결 → 칼만 갱신 → 새 추적 · 지움
DEV void lp_track(const EnvBatch& b, EnvState& e, int env) {
  const EnvCfg& c = b.cfg;
  const LpCfg& L = c.lp;
  if (!L.on || !L.ppl) return;
  const MapDev& m = b.maps[e.map];
  LpTracks& T = e.trk;
  const float dt = (float)c.substeps * c.dt;
  const float q = L.trk_q, R2 = L.trk_r * L.trk_r;
  for (int i = 0; i < kTrk; ++i) {   // 예측 (등속, 축마다 [위치, 속도] — 흰 가속 잡음)
    if (T.hit[i] <= 0) continue;
    T.x[i] += T.vx[i] * dt;
    T.y[i] += T.vy[i] * dt;
    const float p0 = T.p0[i], p1 = T.p1[i], p2 = T.p2[i];
    T.p0[i] = p0 + 2.f * dt * p1 + dt * dt * p2 + q * dt * dt * dt * dt * 0.25f;
    T.p1[i] = p1 + dt * p2 + q * dt * dt * dt * 0.5f;
    T.p2[i] = p2 + q * dt * dt;
  }
  // 군집: 라이다 각도 차례 · 깊이 열 차례로 이웃 점 사이 trk_gap 안이면 이어 붙임 (로봇 지도가 빈 칸으로 아는 칸의 점만 — add)
  constexpr int kCl = 16;
  float cx[kCl], cy[kCl], cw[kCl];
  int n_cl = 0;
  {
    float sx = 0.f, sy = 0.f, x0 = 0.f, y0 = 0.f, lx = 0.f, ly = 0.f, bx0 = 0.f, by0 = 0.f, bx1 = 0.f, by1 = 0.f;
    int n = 0;
    const auto flush = [&]() {
      if (n >= 3 && n_cl < kCl) {
        const float wx = bx1 - bx0, wy = by1 - by0;
        if (wx * wx + wy * wy <= L.trk_wmax * L.trk_wmax) {
          cx[n_cl] = x0 + sx / (float)n;   // 첫 점 기준 평균 (멀리 떨어진 지도 좌표의 반올림 줄임)
          cy[n_cl] = y0 + sy / (float)n;
          cw[n_cl] = wx * wx + wy * wy;
          ++n_cl;
        }
      }
      n = 0;
    };
    const auto add = [&](float x, float y) {
      int gx, gy;
      const int ci = cell_of(c, m, x, y, &gx, &gy);
      // 로봇 지도가 빈 칸으로 아는 칸(로그 오즈 ≤ 0 — 전에 지나간 바닥)에 맞은 점만: 벽·가구(막힘)와 막 보인 모르는 칸의 물체(로봇이 움직이며 보는 쪽이 바뀌어
      // 군집 중심이 움직이는 것처럼 보임)는 뺌. 사람이 오래 서 있으면 그 칸이 막힘 쪽으로 올라 빠지지만, 서 있는 것은 거리 장이 맡음
      const int16_t* Lm = b.lmap + (size_t)env * c.size * c.size;
      bool ok = ci >= 0 && gx > 0 && gy > 0 && gx + 1 < m.gw && gy + 1 < m.gh;
      if (ok && b.trk_mask) {
        ok = b.trk_mask[(size_t)gy * c.size + gx] != 0;
      } else if (ok) {
        const int16_t l = Lm[(size_t)gy * c.size + gx];
        ok = l != mdp::kUnknownL && l <= 0;
        for (int dy = -1; dy <= 1 && ok; ++dy)   // 둘레 8 칸에도 막힘 없음 — 벽 면 칸(스치는 광선으로 빈 칸 쪽에 머문 칸)에 맞은 점은 뺌
          for (int dx = -1; dx <= 1 && ok; ++dx) ok = mdp::cell_class(Lm[(size_t)(gy + dy) * c.size + gx + dx]) != mdp::kOcc;
      }
      if (!ok) { flush(); return; }
      if (n > 0 && (x - lx) * (x - lx) + (y - ly) * (y - ly) > L.trk_gap * L.trk_gap) flush();
      if (n == 0) { sx = sy = 0.f; x0 = x; y0 = y; bx0 = bx1 = x; by0 = by1 = y; }
      sx += x - x0;
      sy += y - y0;
      bx0 = dm::minf(bx0, x); bx1 = dm::maxf(bx1, x); by0 = dm::minf(by0, y); by1 = dm::maxf(by1, y);
      lx = x;
      ly = y;
      ++n;
    };
    const float px = e.x + e.ex, py = e.y + e.ey;
    float s, co;
    dm::sincosf_d(e.th + e.eth, &s, &co);
    for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
      float x, y, r;
      if (!scan_point(b, e, env, k, &x, &y, &r) || r > L.trk_range) { flush(); continue; }
      add(px + (co * x - s * y), py + (s * x + co * y));
    }
    flush();
    // 다리 짝 (trk_pair > 0): 다리 폭 군집끼리 가장 가까운 짝부터 중심 거리 trk_pair 안이면 가운데 하나로 (짝 지은 군집은 다시 안 씀 — 사람 하나에 다리 둘)
    if (L.trk_pair > 0.f && n_cl >= 2) {
      bool gone[kCl] = {};
      const float lw2 = L.trk_leg_w * L.trk_leg_w;
      for (;;) {
        float bd = L.trk_pair * L.trk_pair;
        int bi = -1, bj = -1;
        for (int i = 0; i < n_cl; ++i) {
          if (gone[i] || cw[i] > lw2) continue;
          for (int j = i + 1; j < n_cl; ++j) {
            if (gone[j] || cw[j] > lw2) continue;
            const float dx = cx[j] - cx[i], dy = cy[j] - cy[i], d2 = dx * dx + dy * dy;
            if (d2 < bd) { bd = d2; bi = i; bj = j; }
          }
        }
        if (bi < 0) break;
        cx[bi] = 0.5f * (cx[bi] + cx[bj]);
        cy[bi] = 0.5f * (cy[bi] + cy[bj]);
        cw[bi] = 1e9f;   // 짝 지은 것은 더 안 짝 지음
        gone[bj] = true;
      }
      int k = 0;
      for (int i = 0; i < n_cl; ++i)
        if (!gone[i]) { cx[k] = cx[i]; cy[k] = cy[i]; cw[k] = cw[i]; ++k; }
      n_cl = k;
    }
    // 깊이 열 점(cpts)은 안 씀: 열마다 "가장 가까운 띠 안 점" 이라 로봇이 움직이면 같은 물체에서도 다른 표면 점이 뽑혀 군집 중심이 크게 옮겨 다님
    // (Webots 7 차 첫 판 — 책상 상판 · 전선이 움직이는 것으로 잡혀 섰음). 깊이로만 보이는 사람(라이다 면 위 · 아래만)은 거리 장이 막힘으로 피함
  }
  // 연결: 예측 중심 ↔ 군집 중심, trk_gate 안 가장 가까운 짝부터 (추적 · 군집 번호가 작은 쪽이 같은 거리면 먼저)
  bool used_t[kTrk], used_c[kCl];
  for (int i = 0; i < kTrk; ++i) used_t[i] = T.hit[i] <= 0;
  for (int j = 0; j < n_cl; ++j) used_c[j] = false;
  for (;;) {
    float bd = L.trk_gate * L.trk_gate;
    int bi = -1, bj = -1;
    for (int i = 0; i < kTrk; ++i) {
      if (used_t[i]) continue;
      for (int j = 0; j < n_cl; ++j) {
        if (used_c[j]) continue;
        const float dx = cx[j] - T.x[i], dy = cy[j] - T.y[i], d2 = dx * dx + dy * dy;
        if (d2 < bd) { bd = d2; bi = i; bj = j; }
      }
    }
    if (bi < 0) break;
    used_t[bi] = used_c[bj] = true;
    // 칼만 갱신 (축마다 같은 이득)
    const float S = T.p0[bi] + R2, k0 = T.p0[bi] / S, k1 = T.p1[bi] / S;
    const float rx = cx[bj] - T.x[bi], ry = cy[bj] - T.y[bi];
    T.x[bi] += k0 * rx;
    T.y[bi] += k0 * ry;
    T.vx[bi] += k1 * rx;
    T.vy[bi] += k1 * ry;
    const float p0 = T.p0[bi], p1 = T.p1[bi], p2 = T.p2[bi];
    T.p0[bi] = (1.f - k0) * p0;
    T.p1[bi] = (1.f - k0) * p1;
    T.p2[bi] = p2 - k1 * p1;
    T.hit[bi] += 1;
    T.miss[bi] = 0;
  }
  for (int i = 0; i < kTrk; ++i)
    if (T.hit[i] > 0 && !used_t[i] && ++T.miss[i] > L.trk_miss) T.hit[i] = T.miss[i] = 0;
  for (int j = 0; j < n_cl; ++j) {   // 짝 없는 군집 → 빈 칸에 새 추적 (빈 칸이 없으면 버림)
    if (used_c[j]) continue;
    for (int i = 0; i < kTrk; ++i) {
      if (T.hit[i] > 0) continue;
      T.x[i] = T.x0[i] = cx[j];
      T.y[i] = T.y0[i] = cy[j];
      T.vx[i] = T.vy[i] = 0.f;
      T.p0[i] = R2;
      T.p1[i] = 0.f;
      T.p2[i] = L.trk_v0;
      T.hit[i] = 1;
      T.miss[i] = 0;
      break;
    }
  }
}
// 믿을 만한 움직이는 추적 i (지금 위치 · 속도, 속도는 ppl_vmax 로 자름)
DEV bool lp_mover(const LpCfg& L, const LpTracks& T, int i, float* x, float* y, float* vx, float* vy) {
  if (T.hit[i] < L.trk_hits || T.miss[i] > 0) return false;
  const float mx = T.x[i] - T.x0[i], my = T.y[i] - T.y0[i];
  if (mx * mx + my * my < L.trk_travel * L.trk_travel) return false;
  float ux = T.vx[i], uy = T.vy[i];
  const float sp = sqrtf(ux * ux + uy * uy);
  if (sp < L.ppl_vmin) return false;
  if (sp > L.ppl_vmax) { ux *= L.ppl_vmax / sp; uy *= L.ppl_vmax / sp; }
  *x = T.x[i]; *y = T.y[i]; *vx = ux; *vy = uy;
  return true;
}

// 몸통 사각형 둘레 12 점(꼭짓점 · 변 가운데 · 긴 변 ¼)의 막힘 표면까지 거리 최솟값 (m) — 단단한 반지름 안(외접원이 막힘에 걸림)에 들어와 있을 때 실제 몸통 틈
DEV float lp_body_clear(const EnvCfg& c, const MapDev& m, const LpWin& w, const float* D, float x, float y, float th) {
  float s, co;
  dm::sincosf_d(th, &s, &co);
  const float hl = c.half_len, hw = c.half_wid;
  const float U[12] = {hl, hl, hl, 0.5f * hl, 0.f, -0.5f * hl, -hl, -hl, -hl, -0.5f * hl, 0.f, 0.5f * hl};
  const float V[12] = {hw, 0.f, -hw, -hw, -hw, -hw, -hw, 0.f, hw, hw, hw, hw};
  float best = 1e9f;
  for (int i = 0; i < 12; ++i) {
    bool o = false;
    const float d = lp_dist(c, m, w, D, x + co * U[i] - s * V[i], y + s * U[i] + co * V[i], &o);
    best = d < best ? d : best;
  }
  return best;
}

// 웨이포인트 꺾은선 (지도 좌표)과 누적 호 길이
struct LpPath {
  float x[mdp::hier::kPathMax], y[mdp::hier::kPathMax], cum[mdp::hier::kPathMax];
  int n, i0;
  float total;
};
// 투영: 점 (px, py) 에서 가장 가까운 경로 점 — 구간 i0 부터 호 길이 s_lim 까지만 (U 자 경로의 먼 쪽으로 뛰지 않게).
// *s 호 길이 (경로 끝을 넘으면 끝까지 남은 거리를 뺌 — 목표), *lat 옆 거리, *tan 그 구간 방향, *seg 구간 번호
DEV void lp_proj(const LpPath& P, float px, float py, float s_lim, float* s, float* lat, float* tan, int* seg) {
  if (P.n < 2) {
    const float dx = P.x[0] - px, dy = P.y[0] - py;
    *lat = sqrtf(dx * dx + dy * dy);
    *s = -*lat;
    *tan = dm::atan2f_d(dy, dx);
    if (seg) *seg = 0;
    return;
  }
  float bd = 3e38f, bs = 0.f, bt = 0.f;
  int bi = P.i0;
  for (int i = P.i0; i + 1 < P.n && P.cum[i] <= s_lim; ++i) {
    const float ax = P.x[i], ay = P.y[i], sx = P.x[i + 1] - ax, sy = P.y[i + 1] - ay;
    const float l2 = sx * sx + sy * sy;
    float t = l2 > 0.f ? ((px - ax) * sx + (py - ay) * sy) / l2 : 0.f;
    t = t < 0.f ? 0.f : (t > 1.f ? 1.f : t);
    const float qx = ax + t * sx, qy = ay + t * sy;
    const float d2 = (qx - px) * (qx - px) + (qy - py) * (qy - py);
    if (d2 < bd) { bd = d2; bi = i; bs = P.cum[i] + t * (P.cum[i + 1] - P.cum[i]); bt = dm::atan2f_d(sy, sx); }
  }
  *lat = sqrtf(bd);
  *s = bs >= P.total ? P.total - *lat : bs;
  *tan = bt;
  if (seg) *seg = bi;
}

// 경로 위 호 길이 sc 의 점 (지금 구간 i0 부터 — 끝을 넘으면 경로 끝 점)
DEV void lp_path_at(const LpPath& P, float sc, float* cx, float* cy) {
  *cx = P.x[P.n - 1];
  *cy = P.y[P.n - 1];
  for (int i = P.i0; i + 1 < P.n; ++i)
    if (P.cum[i + 1] >= sc) {
      const float L2 = P.cum[i + 1] - P.cum[i], t = L2 > 0.f ? (sc - P.cum[i]) / L2 : 0.f, tt = t < 0.f ? 0.f : (t > 1.f ? 1.f : t);
      *cx = P.x[i] + tt * (P.x[i + 1] - P.x[i]);
      *cy = P.y[i] + tt * (P.y[i + 1] - P.y[i]);
      return;
    }
}

// ---------- 섀시 모형 (drive.h "돌 때" — 물리 drive_step 과 같은 두 식) ----------
// 몸통 곡률 κ (1/m) 를 내는 바퀴 곡률 (= κ / 돌 때 미끄러짐 몫). *v (목표 속도) 는 그 곡률을 바퀴 한도 안에서 낼 수 있는 속도로 줄임
DEV float lp_wheel_kappa(const EnvCfg& c, float kap, float* v) {
  const float kw = kap / dm::maxf(turn_slip(c.drive, *v), 0.05f);
  *v = dm::minf(*v, wheel_vmax(c.wlim, kw));
  return kw;
}
// 바퀴 명령 (v, ω) → 몸통 (v, ω): 바퀴 한도로 자르고 달리며 돌 때 미끄러짐 몫을 곱함
DEV void lp_body(const EnvCfg& c, float v, float w, float* vb, float* wb) {
  wheel_limit(c.wlim, &v, &w);
  *vb = v;
  *wb = turn_slip(c.drive, v) * w;
}

// 지역 계획기 한 번: 쓰면 true (vc · wc = velocity_smoother 앞 목표 명령, *block = 진짜 끼임). 도착(경로 끝 허용 안)·목표 없음·경로 없음이면 false —
// 아무 상태도 안 바꾸고 부르는 쪽(env.h path_step_a)이 RPP 추종기를 그대로 부른다
// w_want (있으면): 막힘(*block)일 때도 가장 좋은 궤적이 돌려던 쪽 (그 첫 ω, 거의 0 이면 경로 방향 − 지금 방향) — 막히면 회전(EnvCfg::imm_rot)이 쓸 쪽
DEV bool lp_follow(const EnvBatch& b, EnvState& e, int env, float* vc_o, float* wc_o, int* block, PathWhy* why, float* w_want = nullptr) {
  const EnvCfg& c = b.cfg;
  const LpCfg& L = c.lp;
  const MapDev& m = b.maps[e.map];
  if (e.p_n <= 0) return false;
  const float px = e.x + e.ex, py = e.y + e.ey, pth = e.th + e.eth;
  LpPath P;
  P.n = e.p_n;
  P.cum[0] = 0.f;
  for (int i = 0; i < P.n; ++i) {
    P.x[i] = m.ox + ((float)e.wp[2 * i] + 0.5f) * c.res;
    P.y[i] = m.oy + ((float)e.wp[2 * i + 1] + 0.5f) * c.res;
    if (i > 0) {
      const float dx = P.x[i] - P.x[i - 1], dy = P.y[i] - P.y[i - 1];
      P.cum[i] = P.cum[i - 1] + sqrtf(dx * dx + dy * dy);
    }
  }
  P.total = P.cum[P.n - 1];
  const float gtol = path_goal_tol(b, env);
  const bool approach = gtol < c.goal_tol;   // 주행 목표: 끝까지 감속하며 다가감
  const float gex = P.x[P.n - 1], gey = P.y[P.n - 1];
  {
    const float gx = gex - px, gy = gey - py;
    if (sqrtf(gx * gx + gy * gy) <= gtol) return false;   // 도착: 추종기의 도착 회전
  }
  const float pv = b.cfg.path_v;
  const float dt = (float)c.substeps * c.dt;
  const int N = L.n_steps;
  // 지금 자세 투영 (구간은 앞으로만 — path_follow 의 p_i 와 같은 뜻)
  P.i0 = e.p_i < 0 ? 0 : (e.p_i > P.n - 2 ? (P.n >= 2 ? P.n - 2 : 0) : e.p_i);
  float s0, lat0, tan0;
  int seg0;
  lp_proj(P, px, py, 3e38f, &s0, &lat0, &tan0, &seg0);
  e.p_i = seg0;
  P.i0 = seg0;
  const float s_lim = s0 + pv * (float)N * dt + 1.f;
  // 먼저 돌기 (RPP rotate_to_heading 꼴): 경로를 따라 lookahead 앞 점(당근) 쪽이 지금 방향에서 rotate_to_heading_min_angle 넘게 벗어나 있으면 제자리 회전 궤적의
  // 덧비용(w_rot)을 앞으로 가는 궤적에 대신 붙임 — 좁은 곳에서 가장 느린 속도 · 가장 큰 곡률 호로 맴돌며 틈에 줄을 못 맞추던 것 (Webots 7 차 O7 전선 끝 · 문 앞)
  bool turn_first = false;
  if (L.turn_first) {
    float cx, cy;
    lp_path_at(P, s0 + c.lookahead, &cx, &cy);
    turn_first = L.turn_first && dm::absf(dm::wrap_pi(dm::atan2f_d(cy - py, cx - px) - pth)) > c.rot_min_angle;
  }
  // 거리 장
  const LpWin w = lp_window(c, m, px, py, pth);
  float D[kLpW * kLpW];
  lp_field(b, e, env, w, D);
  const float r_rot = L.hard_r;               // 단단한 반지름 (가운데 ↔ 막힘 표면) — 몸통 외접원 + margin: 어느 방향이든 제자리에서 돌 수 있음
  const float r_h = r_rot;                    // 틈 비용이 시작되는 반지름
  float d0;
  {
    bool o = false;
    d0 = lp_dist(c, m, w, D, px, py, &o);
  }
  // 이미 단단한 반지름 안 (사람이 다가옴 · 자세 흔들림 · 새로 본 물체 · 멈추며 미끄러짐): 외접원은 그대로 두고 실제 몸통 틈으로도 봄 — 몸통 둘레가 body_tol 안에서
  // 처음보다 inside_dip 넘게 줄거나 가운데가 그만큼 더 들어가는 걸음만 충돌 (외접원 기준이면 앞으로 가며 돌아 빠져나오는 첫 걸음도 외접원 거리가 조금 줄어 모두 막힘 —
  // Webots 7 차 소파 모서리 끼임)
  const bool inside = d0 < L.hard_r;
  const float bc_now = inside ? lp_body_clear(c, m, w, D, px, py, pth) : 0.f;
  // 안에서 견줄 처음: 지금 (끔) · 든 때 (inside_anchor — 걸음마다 새로 잡으면 조금씩 더 들어가는 것이 걸음마다 허용됨). 붙들 때도 지금보다 멀어지는 걸음은 됨
  float d_ref = d0, bc0 = bc_now;
  const bool anchor = L.inside_anchor != 0;
  if (anchor) {
    if (!inside) e.lp_in = 0;
    else if (!e.lp_in) { e.lp_in = 1; e.lp_in_d = d0; e.lp_in_bc = bc_now; }
    else { d_ref = e.lp_in_d; bc0 = e.lp_in_bc; }
  }
  // 움직이는 것 (lp_track 이 이번 걸음에 갱신한 추적)
  float dqx[kTrk], dqy[kTrk], dvx[kTrk], dvy[kTrk];
  int n_dyn = 0;
  if (L.ppl)
    for (int i = 0; i < kTrk; ++i)
      if (lp_mover(L, e.trk, i, &dqx[n_dyn], &dqy[n_dyn], &dvx[n_dyn], &dvy[n_dyn])) ++n_dyn;
  const int k_hard = (int)(L.ppl_hard_t / dt + 0.5f);
  // 사람 비켜나기 (ppl_escape): 서 있을 때 hard_time 안 예측 사람까지 가장 가까운 거리
  float d_stand = 1e9f;
  if (L.ppl_escape && n_dyn > 0)
    for (int k = 0; k < k_hard; ++k) {
      const float tk = (float)(k + 1) * dt;
      for (int q = 0; q < n_dyn; ++q) {
        const float ex = dqx[q] + dvx[q] * tk - px, ey = dqy[q] + dvy[q] * tk - py;
        d_stand = dm::minf(d_stand, sqrtf(ex * ex + ey * ey));
      }
    }
  const bool esc = d_stand < L.ppl_r;
  const float sv = c.a_max * dt, sw = c.alpha_max * dt;
  const int n_lat = L.n_v * L.n_k1 * L.n_k2;
  const int n_rot = L.rot_on ? 2 : 0;
  const int n_hold = (L.ppl_hold && n_dyn > 0) ? 1 : 0;   // 섬 (추적한 사람이 있을 때만 — 없으면 늘 막힘 · 회전 복구가 맡음)
  const bool trk_on = c.lp_trk != 0;
  const int n_trk = trk_on ? L.n_v * c.lp_trk_noff : 0;   // 경로 따라가기 궤적 (속도 마디 × 앞 점 옆 틈새 — 아래 traj_cmd kind 3)
  const int n_all = n_lat + n_rot + n_hold + n_trk;
  // 제자리 회전 둘: 추종기와 같은 RPP 회전 검사(패딩 발자국을 돌려 지도·깊이 층 막힘 — hier_path.h path_imminent)에 걸리면 뺌
  bool rot_bad[2] = {false, false};
  if (L.rot_on || trk_on) {
    rot_bad[0] = path_imminent(b, e, env, 0.f, c.rot_w, 1e9f);
    rot_bad[1] = path_imminent(b, e, env, 0.f, -c.rot_w, 1e9f);
  }
  // 경로 앞 점(당근) 방향까지 왼 · 오른쪽으로 돌 각 (rad, [0, 2π)) — 제자리 회전 궤적이 거기까지만 돎 (경로 따라가기를 켰을 때)
  float rot_rem[2] = {0.f, 0.f};
  if (trk_on) {
    float cx, cy;
    lp_path_at(P, s0 + c.lp_trk_look, &cx, &cy);
    const float dx = cx - px, dy = cy - py;
    const float err = dx * dx + dy * dy > 1e-6f ? dm::wrap_pi(dm::atan2f_d(dy, dx) - pth) : dm::wrap_pi(tan0 - pth);
    rot_rem[0] = err >= 0.f ? err : err + 6.2831853f;
    rot_rem[1] = err <= 0.f ? -err : 6.2831853f - err;
  }
  // 좁은 틈 가운데 줄 (2026-11-25 — 사용자: "장애물 옆에 들어갈 공간을 빨리 계산하고 빨리 들어가면 되지 않나"): 경로 앞 kLpRef 점(kLpRefDs 간격)마다, 그 자리 틈
  // (가운데 ↔ 막힘 표면)이 단단한 반지름 + lp_trk_tight 보다 좁으면 경로 옆 ± lp_trk_gap 안에서 틈이 가장 넓은 자리로 옮김 — 경로(칸 가운데를 이은 줄)는 좁은 틈의
  // 한쪽으로 몇 cm 치우쳐 단단한 반지름에 걸리는 일이 있고, 그러면 가장 느린 궤적으로 기거나 서서 좌우로 맞추기만 했다. 경로 따라가기 궤적은 이 줄의 앞 점을 봄
  float ref_x[kLpRef], ref_y[kLpRef];
  bool tight = false;   // 앞 kLpRef 점 가운데 좁은 자리가 있음 — 옆 틈새 궤적(lp_trk_off)은 그때만 봄 (트인 곳에서는 옆 줄이 번갈아 이겨 좌우로 흔들림)
  if (trk_on) {
    float nx0 = 0.f, ny0 = 0.f;
    for (int j = 0; j < kLpRef; ++j) {
      const float sj = s0 + (float)(j + 1) * kLpRefDs;
      float x, y, xa, ya, xb, yb;
      lp_path_at(P, sj, &x, &y);
      lp_path_at(P, sj - 0.5f * kLpRefDs, &xa, &ya);
      lp_path_at(P, sj + 0.5f * kLpRefDs, &xb, &yb);
      const float tx = xb - xa, ty = yb - ya, tl = sqrtf(tx * tx + ty * ty);
      if (tl > 1e-4f) { nx0 = -ty / tl; ny0 = tx / tl; }   // 경로 왼쪽 법선 (경로 끝에서는 앞 점의 것 그대로)
      bool o = false;
      float bd = lp_dist(c, m, w, D, x, y, &o), bo = 0.f;
      if (!o && bd < r_rot + c.lp_trk_tight) tight = true;
      if (!o && bd < r_rot + c.lp_trk_tight && (nx0 != 0.f || ny0 != 0.f)) {
        for (float off = c.res; off <= c.lp_trk_gap + 1e-4f; off += c.res)
          for (int sg = 0; sg < 2; ++sg) {
            const float q = sg ? -off : off;
            bool oo = false;
            const float d = lp_dist(c, m, w, D, x + q * nx0, y + q * ny0, &oo);
            if (!oo && d > bd + 0.005f) { bd = d; bo = q; }   // 뚜렷이 더 넓을 때만 (같으면 경로에 가까운 쪽)
          }
      }
      ref_x[j] = x + bo * nx0;
      ref_y[j] = y + bo * ny0;
    }
  }
  // 그 줄 위 호 길이 sc (경로 기준) 의 점 — 옮긴 점 사이는 곧게 잇고, 범위 밖은 경로 그대로
  const auto ref_at = [&](float sc, float* cx, float* cy) {
    const float u = (sc - s0) / kLpRefDs - 1.f;
    if (!(u >= 0.f) || u >= (float)(kLpRef - 1)) { lp_path_at(P, sc, cx, cy); return; }
    const int j = (int)u;
    const float t = u - (float)j;
    *cx = ref_x[j] + t * (ref_x[j + 1] - ref_x[j]);
    *cy = ref_y[j] + t * (ref_y[j + 1] - ref_y[j]);
  };
  // 돌기 시작했으면 끝까지 (경로 따라가기를 켰을 때): 지난 걸음이 제자리 회전이고 앞 점 방향까지 lp_trk_go 넘게 남았으면 앞으로 가는 곡률 궤적을 안 봄 —
  // 제자리 회전과 가장 느린 전진이 걸음마다 번갈아 이겨 60° 를 2 s 넘게 돌던 것 (회전 검사에 두 쪽 다 걸렸으면 그대로 봄)
  const float rot_min = dm::minf(rot_rem[0], rot_rem[1]);
  const bool keep_rot = trk_on && e.lp_n == 3 && rot_min > c.lp_trk_go && !(rot_bad[0] && rot_bad[1]);
  float k_max = 0.f;   // 경로 따라가기 궤적의 곡률 상한 = 앞 곡률 마디의 가장 큰 값
  for (int i = 0; i < L.n_k1; ++i) k_max = dm::maxf(k_max, dm::absf(L.k1[i]));
  struct Roll {
    float x, y, th, vs, ws, vp, wp;
    int rs;   // 경로 따라가기 궤적: 지금 제자리 회전 중
  };
  // 궤적(kind 0 곡률 둘 · 1 제자리 회전 · 2 섬 · 3 경로 따라가기)의 걸음 k 목표 명령 (velocity_smoother 앞). 거짓 = 이 궤적은 못 씀 (첫 걸음의 제자리 회전이 회전 검사에 걸림)
  const auto traj_cmd = [&](int kind, float vt, float k1, float k2, float wr, int k, Roll& r, float* vtk_o, float* wtk_o) -> bool {
    if (kind == 1 && trk_on) {
      // 제자리 회전은 경로 앞 점 방향까지만 (2026-11-25): 왼 · 오른 궤적이 그쪽으로 돌아 앞 점 방향에 맞춰 서고(남은 각에서 설 수 있는 속도 √(2 α · 남은 각)), 다 맞으면 섬.
      // 옛 궤적(지평 내내 rot_w — 1.5 s 에 155°)은 맞춘 뒤에도 지나쳐 돌아, 앞이 막힌 자리에서 왼 · 오른 회전이 번갈아 이겨 ±75° 로 47 s 를 흔든 판이 있었다
      // (hssd_103997403 씨앗 12 — reports explore_fast_1125.md)
      const float lim = wr > 0.f ? rot_rem[0] : rot_rem[1], done = (wr > 0.f ? 1.f : -1.f) * (r.th - pth);   // 이쪽으로 돌 각 · 지금까지 돈 각
      const float rem = lim - done;
      const float wm = rem > c.lp_trk_tol ? dm::minf(c.rot_w, sqrtf(2.f * c.alpha_max * rem)) : 0.f;
      *vtk_o = 0.f;
      *wtk_o = wr > 0.f ? wm : -wm;
      return true;
    }
    if (kind == 1 || kind == 2) {
      *vtk_o = 0.f;
      *wtk_o = wr;
      return true;
    }
    float kap_want = k < L.k_switch ? k1 : k2;   // (kind 3 은 k1 = 앞 점 옆 틈새 m — 아래에서 바꿔 씀)
    if (kind == 3) {
      // 경로 따라가기 (2026-11-25): 경로 위 앞 점(당근 — 가장 가까운 경로 점에서 lookahead 앞)을 보고, 방향 차가 lp_trk_rot 를 넘으면 그 자리에서 돌고(돌다가 lp_trk_go 아래면 출발),
      // 아니면 그 점을 지나는 원호(pure pursuit — Coulter 1992)로 감. 닫힌 고리로 굴리므로 경로가 지나는 좁은 틈을 빠른 속도로도 그대로 지나고(곡률 둘 궤적은 속도가 빠르면
      // 마디 사이에 맞는 호가 없어 가장 느린 속도만 남았다), 크게 꺾을 때는 한 번에 돌고 곧게 간다. 도는 속도는 남은 각에서 설 수 있는 만큼 (√(2 α · 남은 각))
      float sk, lk, tk;
      lp_proj(P, r.x, r.y, s_lim, &sk, &lk, &tk, nullptr);
      const float ld = dm::maxf(c.lp_trk_look, r.vs * c.lp_trk_look_t);
      float cx, cy;
      ref_at(sk + ld, &cx, &cy);
      if (k1 != 0.f) {   // 앞 점을 경로 옆으로 k1 (m) 옮김 — 경로(칸 가운데 줄)가 좁은 틈의 한쪽으로 몇 cm 치우쳐 있어도 가운데로 지나는 줄을 고를 수 있게
        float ts, tc;
        dm::sincosf_d(tk, &ts, &tc);
        cx -= k1 * ts;
        cy += k1 * tc;
      }
      const float dx = cx - r.x, dy = cy - r.y, dc = sqrtf(dx * dx + dy * dy);
      const float err = dc > 1e-3f ? dm::wrap_pi(dm::atan2f_d(dy, dx) - r.th) : 0.f, ae = dm::absf(err);
      if (ae > (r.rs ? c.lp_trk_go : c.lp_trk_rot)) {
        if (k == 0 && rot_bad[err > 0.f ? 0 : 1]) return false;
        {   // 제자리에서 도는 자리는 단단한 반지름보다 lp_trk_clear 더 트인 곳만 — 달리다 서며 밀려 들어간 좁은 자리에서 돌다 끼이지 않게 (그런 자리는 곡률 궤적 · 제자리 회전 궤적 몫)
          bool oo = false;
          if (lp_dist(c, m, w, D, r.x, r.y, &oo) < r_rot + c.lp_trk_clear) return false;
        }
        r.rs = 1;
        const float wm = dm::minf(c.rot_w, sqrtf(2.f * c.alpha_max * ae));
        *vtk_o = 0.f;
        *wtk_o = err > 0.f ? wm : -wm;
        return true;
      }
      r.rs = 0;
      float se, ce;
      dm::sincosf_d(err, &se, &ce);
      kap_want = 2.f * se / dm::maxf(dc, 0.5f * c.lp_trk_look);
      kap_want = dm::maxf(-k_max, dm::minf(k_max, kap_want));
    }
    float vtk = vt;
    bool o = false;
    if (L.slow_dist > 0.f) {   // 막힘 곁 감속 (RPP use_cost_regulated_linear_velocity_scaling 꼴 — 센서가 못 본 낮은·높은 가구 곁을 천천히): 가운데 틈 / slow_dist 배
      const float g = lp_dist(c, m, w, D, r.x, r.y, &o);
      if (g < L.slow_dist) vtk = dm::minf(vtk, dm::maxf(L.slow_min, pv * dm::maxf(0.f, g) / L.slow_dist));
    }
    if (approach && c.approach_dist > 0.f) {   // 경로 끝 감속 (RPP approach scaling — 주행 목표만)
      const float dg = sqrtf((gex - r.x) * (gex - r.x) + (gey - r.y) * (gey - r.y));
      if (dg < c.approach_dist) vtk = dm::minf(vtk, dm::maxf(c.approach_min_v, pv * dg / c.approach_dist));
    }
    // 섀시 (drive.h "돌 때"): 몸통 곡률 κ 를 내려면 바퀴 곡률 κ / 미끄러짐 몫, 그 곡률은 바깥 바퀴가 한도에 안 잘리는 속도까지만 — 굽은 궤적일수록 느림
    const float kap = lp_wheel_kappa(c, kap_want, &vtk);
    const float vn = r.vs + dm::maxf(-sv, dm::minf(sv, dm::maxf(-c.path_v, dm::minf(c.path_v, vtk)) - r.vs));
    *vtk_o = vtk;
    *wtk_o = dm::maxf(-c.w_max, dm::minf(c.w_max, vn * kap));
    return true;
  };
  // 한 걸음 굴리기: velocity_smoother (path_step_b 와 같은 식) → 몸통 (한 걸음 늦게 섞임 · 바퀴 한도 · 미끄러짐) → 다음 자세 (nx, ny, nth)
  const auto roll_step = [&](Roll& r, float vtk, float wtk, float* nx, float* ny, float* nth, float* vb_o) {
    const float vt2 = dm::maxf(0.f, dm::minf(c.path_v, vtk));
    const float dv = vt2 - r.vs, dw = wtk - r.ws;
    r.vs = r.vs + (dv > sv ? sv : (dv < -sv ? -sv : dv));
    r.ws = r.ws + (dw > sw ? sw : (dw < -sw ? -sw : dw));
    float vb, wb;
    lp_body(c, L.lag_mix * r.vs + (1.f - L.lag_mix) * r.vp, L.lag_mix * r.ws + (1.f - L.lag_mix) * r.wp, &vb, &wb);
    r.vp = r.vs;
    r.wp = r.ws;
    float s, co;
    dm::sincosf_d(r.th + 0.5f * wb * dt, &s, &co);
    *nx = r.x + vb * co * dt;
    *ny = r.y + vb * s * dt;
    *nth = r.th + wb * dt;
    *vb_o = vb;
  };
  // 궤적 번호 → 꼴 · 값
  const auto traj_of = [&](int idx, int* kind, float* vt, float* k1, float* k2, float* wr) {
    *vt = *k1 = *k2 = *wr = 0.f;
    if (idx < n_lat) {
      const int iv = idx / (L.n_k1 * L.n_k2), q = idx % (L.n_k1 * L.n_k2);
      *kind = 0;
      *vt = dm::minf(L.v[iv], pv);
      *k1 = L.k1[q / L.n_k2];
      *k2 = L.k2[q % L.n_k2];
    } else if (idx < n_lat + n_rot) {
      *kind = 1;
      *wr = idx == n_lat ? c.rot_w : -c.rot_w;
    } else if (idx < n_lat + n_rot + n_hold) {
      *kind = 2;
    } else {
      const int q = idx - (n_lat + n_rot + n_hold);
      *kind = 3;
      *vt = dm::minf(L.v[q / c.lp_trk_noff], pv);
      *k1 = c.lp_trk_off[q % c.lp_trk_noff];   // 앞 점 옆 틈새 (m)
    }
  };
  float best = 3e38f, b_vc = 0.f, b_wc = 0.f, b_k1 = 0.f, b_clr = 0.f, b_vt = 0.f;
  int b_idx = -1, b_coll = -1;
  // 앞으로 가는(곡률 둘 · 경로 따라가기) 안 부딪히는 궤적 가운데 가장 좋은 것 — 다 돌아 선 제자리 회전 궤적이 1 등일 때 대신 씀 (경로 따라가기를 켰을 때만 봄)
  float bestf = 3e38f, f_vc0 = 0.f, f_wc0 = 0.f, f_k10 = 0.f, f_clr0 = 0.f, f_vt0 = 0.f;
  int f_idx = -1;
  for (int idx = 0; idx < n_all; ++idx) {
    int kind;
    float vt, k1, k2, wr;
    traj_of(idx, &kind, &vt, &k1, &k2, &wr);
    const bool rot = kind == 1;
    if (rot && rot_bad[idx - n_lat]) continue;
    if (kind == 0 && keep_rot) continue;
    if (kind == 3 && k1 != 0.f && !tight) continue;
    Roll r{px, py, pth, e.vs, e.ws, e.cmd_v, e.cmd_w, (kind == 3 && e.lp_n == 3) ? 1 : 0};
    float vsum = 0.f, clr = 0.f, devs = 0.f, pcost = 0.f, f_vc = 0.f, f_wc = 0.f, dprev = d0, bcprev = bc_now;
    int coll = -1, steps = 0, k_esc = -1;
    bool bad = false;
    float d_esc = 1e9f;   // 비켜나기: hard_time 안 예측 사람까지 가장 가까운 거리 · 처음 ppl_r 안에 든 걸음
    for (int k = 0; k < N; ++k) {
      float vtk, wtk;
      if (!traj_cmd(kind, vt, k1, k2, wr, k, r, &vtk, &wtk)) { bad = true; break; }
      if (k == 0) { f_vc = vtk; f_wc = wtk; }
      float nx, ny, nth, vb;
      roll_step(r, vtk, wtk, &nx, &ny, &nth, &vb);
      bool out = false;
      const float d = lp_dist(c, m, w, D, nx, ny, &out);
      if (out) break;   // 창 밖: 그 앞까지로 셈
      if (inside && d < r_rot) {   // 안에서: 몸통 틈(body_tol 안일 때)이나 가운데 거리가 처음보다 inside_dip 넘게 줄면 충돌 — 돌며 빠져나오는 호의 잠깐 줄어듦만 허용
        // (몸통 틈만 보면 몸통 폭은 들어가지만 돌 수 없는 좁은 틈으로 계속 밀고 들어가 끼였음 — Webots 7 차 O7 소파 · 상자 사이 0.35 m. 걸음마다 줄지 않음으로 보면
        //  자세 추정이 0.14 m 어긋나 몸통이 지도 막힘에 겹친 채 시작한 끼인 자세 재현(S0)에서 모서리가 처음 걸음에 조금 더 들어가 모든 궤적이 막혔음)
        const float bc = lp_body_clear(c, m, w, D, nx, ny, nth);
        const bool closer = !anchor || d < dprev || bc < bcprev;   // 붙들 때: 이 걸음에 가까워질 때만 견줌
        if (closer && ((bc < L.body_tol && bc < bc0 - L.inside_dip) || d < d_ref - L.inside_dip)) { coll = k; break; }
        bcprev = bc;
      } else if (d < r_rot && d < dprev) {   // 제자리 회전 반지름 안으로 · 또는 그 안에서 더 가까이 (멀어지거나 같은 거리는 됨)
        coll = k;
        break;
      }
      dprev = d < dprev ? d : dprev;
      if (n_dyn > 0) {   // 움직이는 것 예측 중심 (걸음 k 끝 시각)
        const float tk = (float)(k + 1) * dt;
        float dmin2 = 1e9f;
        for (int q = 0; q < n_dyn; ++q) {
          const float ex = dqx[q] + dvx[q] * tk - nx, ey = dqy[q] + dvy[q] * tk - ny;
          dmin2 = dm::minf(dmin2, ex * ex + ey * ey);
        }
        if (esc && k < k_hard) {
          d_esc = dm::minf(d_esc, sqrtf(dmin2));
          if (dmin2 < L.ppl_r * L.ppl_r && k_esc < 0) k_esc = k;
        }
        if (dmin2 < L.ppl_r * L.ppl_r) {
          if (k < k_hard && !esc) { coll = k; break; }
          const float g = 1.f - sqrtf(dmin2) / L.ppl_r;
          pcost += g * g;
        }
      }
      r.x = nx;
      r.y = ny;
      r.th = nth;
      vsum += vb;
      const float qd = dm::maxf(0.f, r_h + L.r_soft - d) / L.r_soft;
      clr += qd * qd;
      {   // 걸음마다 경로 옆 거리 (경로를 크게 벗어나 도는 호보다 제자리 회전 뒤 경로 위로 — 경로가 아는 막힘에서 가장 넓은 길)
        float sk, lk, tk;
        lp_proj(P, r.x, r.y, s_lim, &sk, &lk, &tk, nullptr);
        const float dk = dm::maxf(0.f, lk - L.dev_free);
        devs += dk * dk;
      }
      ++steps;
    }
    if (bad) continue;
    if (esc && coll < 0 && k_esc >= 0 && d_esc < d_stand + L.ppl_esc) coll = k_esc;   // 서 있는 것보다 충분히 안 멀어짐 — 충돌
    float cost = coll >= 0 ? 1000.f * (float)(N - coll) : 0.f;
    float se, late, tane;
    lp_proj(P, r.x, r.y, s_lim, &se, &late, &tane, nullptr);
    cost -= L.w_prog * (se - s0) / ((float)N * dt);
    cost -= L.w_v * vsum / (float)N;
    const float dev = dm::maxf(0.f, late - L.dev_free);
    cost += L.w_dev * (dev * dev + devs / (float)N);
    if (f_wc * e.ws < 0.f && dm::absf(e.ws) > 0.1f) cost += L.w_flip;   // 도는 쪽 뒤집기 (제자리에서 좌우로 떨기 막기)
    {   // 끝 방향 비용 — 섬 궤적도 (8 차: 빼 두면 먼저 돌기로 앞 궤적에 회전 덧비용이 붙을 때 섬이 늘 이겨 경로 쪽으로 안 돌고 30 s 넘게 섰음 —
      // Webots 순찰 nav8 Q8_r4, 사람이 추적되는 동안 섬 궤적이 늘 묶음에 있으면 드러남)
      float s, co;
      dm::sincosf_d(dm::wrap_pi(r.th - tane), &s, &co);
      cost += L.w_head * (1.f - co);
    }
    cost += L.w_clr * clr / (float)N + L.w_ppl * pcost / (float)N;
    if (rot) cost += turn_first ? 0.f : L.w_rot;   // 제자리 회전 덧비용 — 먼저 돌기면 앞으로 가는 궤적(섬 제외)에 대신
    else if (kind == 0) cost += (turn_first ? L.w_rot : 0.f) + (e.lp_n > 0 ? L.w_hys * dm::absf(k1 - e.lp_k1) : 0.f);
    if (cost < best) {
      best = cost;
      b_idx = idx;
      b_vc = f_vc;
      b_wc = f_wc;
      b_k1 = kind == 0 ? k1 : 0.f;
      b_coll = coll;
      b_clr = steps > 0 ? clr / (float)steps : 0.f;
      b_vt = vt;
    }
    if (trk_on && (kind == 0 || kind == 3) && coll < 0 && cost < bestf) {
      bestf = cost;
      f_idx = idx;
      f_vc0 = f_vc;
      f_wc0 = f_wc;
      f_k10 = kind == 0 ? k1 : 0.f;
      f_clr0 = steps > 0 ? clr / (float)steps : 0.f;
      f_vt0 = vt;
    }
  }
  // 앞으로 가는 안 부딪히는 궤적이 하나도 없고 앞 점 방향에 거의 맞아 있음 (lp_trk_go 안) = 그쪽은 막힘 — 서서 좌우로 맞추기를 되풀이하지 않고 막힘으로 넘김
  const bool fwd_blocked = trk_on && f_idx < 0 && rot_min <= c.lp_trk_go;
  if (trk_on && b_idx >= n_lat && b_idx < n_lat + n_rot && b_wc == 0.f && f_idx >= 0) {   // 다 돌아 선 제자리 회전이 1 등인데 앞으로 갈 수 있음 → 앞으로
    b_idx = f_idx;
    b_vc = f_vc0;
    b_wc = f_wc0;
    b_k1 = f_k10;
    b_coll = -1;
    b_clr = f_clr0;
    b_vt = f_vt0;
  }
  int b_kind = 0;
  {
    float vt, k1, k2, wr;
    if (b_idx >= 0) traj_of(b_idx, &b_kind, &vt, &k1, &k2, &wr);
  }
  const bool rot = b_kind == 1 || (b_kind == 3 && b_vc == 0.f && b_wc != 0.f);   // 제자리 회전 궤적 · 경로 따라가기 궤적의 제자리 회전 걸음
  // 앞 점 방향에 맞춰 섰는데도 가장 좋은 것이 (다 돈) 제자리 회전 궤적 = 앞으로 가는 궤적이 모두 부딪힘 → 막힘 (서서 흔들지 않고 위층이 목표를 버리게 — recovery.goal_abort)
  const bool aligned_stop = fwd_blocked || (trk_on && b_kind == 1 && b_wc == 0.f);
  *block = ((b_coll >= 0 && b_coll < L.block_steps) || aligned_stop) ? 1 : 0;
  *vc_o = *block ? 0.f : b_vc;
  *wc_o = *block ? 0.f : b_wc;
  if (w_want) *w_want = aligned_stop ? 0.f : (dm::absf(b_wc) > 1e-3f ? b_wc : dm::wrap_pi(tan0 - pth));
  e.lp_k1 = b_k1;
  e.lp_n = (trk_on && rot && !*block) ? 3 : (b_kind == 3 ? 2 : 1);   // 3 = 이번 걸음이 제자리 회전 (경로 따라가기를 켰을 때 — 다음 걸음이 이어서 돎) · 2 = 경로 따라가기 궤적
  if (b.lp_viz && b_idx >= 0) {   // 보기용: 고른 궤적을 다시 굴림 (같은 식 — 첫 명령만이 아니라 지평 전체 자취)
    float* V = b.lp_viz;
    V[0] = 0.f;
    int kind;
    float vt, k1, k2, wr;
    traj_of(b_idx, &kind, &vt, &k1, &k2, &wr);
    Roll r{px, py, pth, e.vs, e.ws, e.cmd_v, e.cmd_w, (kind == 3 && rot) ? 1 : 0};
    for (int k = 0; k < N && (b_coll < 0 || k < b_coll); ++k) {
      float vtk, wtk, nx, ny, nth, vb;
      if (!traj_cmd(kind, vt, k1, k2, wr, k, r, &vtk, &wtk)) break;
      roll_step(r, vtk, wtk, &nx, &ny, &nth, &vb);
      r.x = nx;
      r.y = ny;
      r.th = nth;
      const int n = (int)V[0];
      V[1 + 2 * n] = r.x;
      V[2 + 2 * n] = r.y;
      V[0] = (float)(n + 1);
    }
  }
  if (why) {
    const float gx = gex - px, gy = gey - py;
    why->kind = rot ? kWhyRot : kWhyGo;
    why->bind = b_vt >= 0.9f * pv ? kLowFull : (b_clr > 0.f ? kLowCost : kLowCurv);
    why->vc = *vc_o;
    why->err = dm::wrap_pi(tan0 - pth);
    why->d_goal = sqrtf(gx * gx + gy * gy);
  }
  return true;
}
