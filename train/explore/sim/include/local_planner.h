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
    const float sc = s0 + c.lookahead;
    float cx = P.x[P.n - 1], cy = P.y[P.n - 1];
    for (int i = P.i0; i + 1 < P.n; ++i)
      if (P.cum[i + 1] >= sc) {
        const float L2 = P.cum[i + 1] - P.cum[i], t = L2 > 0.f ? (sc - P.cum[i]) / L2 : 0.f, tt = t < 0.f ? 0.f : (t > 1.f ? 1.f : t);
        cx = P.x[i] + tt * (P.x[i + 1] - P.x[i]);
        cy = P.y[i] + tt * (P.y[i + 1] - P.y[i]);
        break;
      }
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
  const int n_all = n_lat + n_rot + n_hold;
  // 제자리 회전 둘: 추종기와 같은 RPP 회전 검사(패딩 발자국을 돌려 지도·깊이 층 막힘 — hier_path.h path_imminent)에 걸리면 뺌
  bool rot_bad[2] = {false, false};
  if (L.rot_on) {
    rot_bad[0] = path_imminent(b, e, env, 0.f, c.rot_w, 1e9f);
    rot_bad[1] = path_imminent(b, e, env, 0.f, -c.rot_w, 1e9f);
  }
  float best = 3e38f, b_vc = 0.f, b_wc = 0.f, b_k1 = 0.f, b_clr = 0.f, b_vt = 0.f;
  int b_idx = -1, b_coll = -1;
  for (int idx = 0; idx < n_all; ++idx) {
    const bool rot = idx >= n_lat && idx < n_lat + n_rot, hold = idx >= n_lat + n_rot;
    float vt = 0.f, k1 = 0.f, k2 = 0.f, wr = 0.f;
    if (rot) {
      if (rot_bad[idx - n_lat]) continue;
      wr = idx == n_lat ? c.rot_w : -c.rot_w;
    } else if (!hold) {
      const int iv = idx / (L.n_k1 * L.n_k2), r = idx % (L.n_k1 * L.n_k2);
      vt = dm::minf(L.v[iv], pv);
      k1 = L.k1[r / L.n_k2];
      k2 = L.k2[r % L.n_k2];
    }
    float x = px, y = py, th = pth;
    float vs = e.vs, ws = e.ws, vp = e.cmd_v, wp = e.cmd_w;
    float vsum = 0.f, clr = 0.f, devs = 0.f, pcost = 0.f, f_vc = 0.f, f_wc = 0.f, dprev = d0, bcprev = bc_now;
    int coll = -1, steps = 0, k_esc = -1;
    float d_esc = 1e9f;   // 비켜나기: hard_time 안 예측 사람까지 가장 가까운 거리 · 처음 ppl_r 안에 든 걸음
    for (int k = 0; k < N; ++k) {
      // 목표 명령 → velocity_smoother (path_step_b 와 같은 식)
      float vtk, wtk;
      if (rot || hold) {
        vtk = 0.f;
        wtk = wr;
      } else {
        vtk = vt;
        bool o = false;
        if (L.slow_dist > 0.f) {   // 막힘 곁 감속 (RPP use_cost_regulated_linear_velocity_scaling 꼴 — 센서가 못 본 낮은·높은 가구 곁을 천천히): 가운데 틈 / slow_dist 배
          const float g = lp_dist(c, m, w, D, x, y, &o);
          if (g < L.slow_dist) vtk = dm::minf(vtk, dm::maxf(L.slow_min, pv * dm::maxf(0.f, g) / L.slow_dist));
        }
        if (approach && c.approach_dist > 0.f) {   // 경로 끝 감속 (RPP approach scaling — 주행 목표만)
          const float dg = sqrtf((gex - x) * (gex - x) + (gey - y) * (gey - y));
          if (dg < c.approach_dist) vtk = dm::minf(vtk, dm::maxf(c.approach_min_v, pv * dg / c.approach_dist));
        }
        // 섀시 (drive.h "돌 때"): 몸통 곡률 κ 를 내려면 바퀴 곡률 κ / 미끄러짐 몫, 그 곡률은 바깥 바퀴가 한도에 안 잘리는 속도까지만 — 굽은 궤적일수록 느림
        const float kap = lp_wheel_kappa(c, k < L.k_switch ? k1 : k2, &vtk);
        const float vn = vs + dm::maxf(-sv, dm::minf(sv, dm::maxf(-c.path_v, dm::minf(c.path_v, vtk)) - vs));
        wtk = dm::maxf(-c.w_max, dm::minf(c.w_max, vn * kap));
      }
      if (k == 0) { f_vc = vtk; f_wc = wtk; }
      const float vt2 = dm::maxf(0.f, dm::minf(c.path_v, vtk));
      const float dv = vt2 - vs, dw = wtk - ws;
      vs = vs + (dv > sv ? sv : (dv < -sv ? -sv : dv));
      ws = ws + (dw > sw ? sw : (dw < -sw ? -sw : dw));
      // 몸통 (한 걸음 늦게 섞임) · 달리며 ω 몫
      float vb, wb;
      lp_body(c, L.lag_mix * vs + (1.f - L.lag_mix) * vp, L.lag_mix * ws + (1.f - L.lag_mix) * wp, &vb, &wb);
      vp = vs;
      wp = ws;
      float s, co;
      dm::sincosf_d(th + 0.5f * wb * dt, &s, &co);
      const float nx = x + vb * co * dt, ny = y + vb * s * dt, nth = th + wb * dt;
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
      } else if (d < r_rot && d < dprev) { coll = k; break; }   // 제자리 회전 반지름 안으로 · 또는 그 안에서 더 가까이 (멀어지거나 같은 거리는 됨)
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
      x = nx;
      y = ny;
      th = nth;
      vsum += vb;
      const float qd = dm::maxf(0.f, r_h + L.r_soft - d) / L.r_soft;
      clr += qd * qd;
      {   // 걸음마다 경로 옆 거리 (경로를 크게 벗어나 도는 호보다 제자리 회전 뒤 경로 위로 — 경로가 아는 막힘에서 가장 넓은 길)
        float sk, lk, tk;
        lp_proj(P, x, y, s_lim, &sk, &lk, &tk, nullptr);
        const float dk = dm::maxf(0.f, lk - L.dev_free);
        devs += dk * dk;
      }
      ++steps;
    }
    if (esc && coll < 0 && k_esc >= 0 && d_esc < d_stand + L.ppl_esc) coll = k_esc;   // 서 있는 것보다 충분히 안 멀어짐 — 충돌
    float cost = coll >= 0 ? 1000.f * (float)(N - coll) : 0.f;
    float se, late, tane;
    lp_proj(P, x, y, s_lim, &se, &late, &tane, nullptr);
    cost -= L.w_prog * (se - s0) / ((float)N * dt);
    cost -= L.w_v * vsum / (float)N;
    const float dev = dm::maxf(0.f, late - L.dev_free);
    cost += L.w_dev * (dev * dev + devs / (float)N);
    if (f_wc * e.ws < 0.f && dm::absf(e.ws) > 0.1f) cost += L.w_flip;   // 도는 쪽 뒤집기 (제자리에서 좌우로 떨기 막기)
    {   // 끝 방향 비용 — 섬 궤적도 (8 차: 빼 두면 먼저 돌기로 앞 궤적에 회전 덧비용이 붙을 때 섬이 늘 이겨 경로 쪽으로 안 돌고 30 s 넘게 섰음 —
      // Webots 순찰 nav8 Q8_r4, 사람이 추적되는 동안 섬 궤적이 늘 묶음에 있으면 드러남)
      float s, co;
      dm::sincosf_d(dm::wrap_pi(th - tane), &s, &co);
      cost += L.w_head * (1.f - co);
    }
    cost += L.w_clr * clr / (float)N + L.w_ppl * pcost / (float)N;
    if (rot) cost += turn_first ? 0.f : L.w_rot;   // 제자리 회전 덧비용 — 먼저 돌기면 앞으로 가는 궤적(섬 제외)에 대신
    else if (!hold) cost += (turn_first ? L.w_rot : 0.f) + (e.lp_n > 0 ? L.w_hys * dm::absf(k1 - e.lp_k1) : 0.f);
    if (cost < best) {
      best = cost;
      b_idx = idx;
      b_vc = f_vc;
      b_wc = f_wc;
      b_k1 = (rot || hold) ? 0.f : k1;
      b_coll = coll;
      b_clr = steps > 0 ? clr / (float)steps : 0.f;
      b_vt = vt;
    }
  }
  const bool rot = b_idx >= n_lat && b_idx < n_lat + n_rot;
  *block = (b_coll >= 0 && b_coll < L.block_steps) ? 1 : 0;
  *vc_o = *block ? 0.f : b_vc;
  *wc_o = *block ? 0.f : b_wc;
  if (w_want) *w_want = dm::absf(b_wc) > 1e-3f ? b_wc : dm::wrap_pi(tan0 - pth);
  e.lp_k1 = b_k1;
  e.lp_n = 1;
  if (b.lp_viz && b_idx >= 0) {   // 보기용: 고른 궤적을 다시 굴림 (같은 식 — 첫 명령만이 아니라 지평 전체 자취)
    float* V = b.lp_viz;
    V[0] = 0.f;
    const bool hold = b_idx >= n_lat + n_rot;
    float vt = 0.f, k1 = 0.f, k2 = 0.f, wr = 0.f;
    if (rot) wr = b_idx == n_lat ? c.rot_w : -c.rot_w;
    else if (!hold) {
      const int iv = b_idx / (L.n_k1 * L.n_k2), r = b_idx % (L.n_k1 * L.n_k2);
      vt = dm::minf(L.v[iv], pv);
      k1 = L.k1[r / L.n_k2];
      k2 = L.k2[r % L.n_k2];
    }
    float x = px, y = py, th = pth, vs = e.vs, ws = e.ws, vp = e.cmd_v, wp = e.cmd_w;
    for (int k = 0; k < N && (b_coll < 0 || k < b_coll); ++k) {
      float vtk = (rot || hold) ? 0.f : vt;
      const float kap = lp_wheel_kappa(c, k < L.k_switch ? k1 : k2, &vtk);
      const float vn = vs + dm::maxf(-sv, dm::minf(sv, vtk - vs));
      float wtk = (rot || hold) ? wr : vn * kap;
      wtk = dm::maxf(-c.w_max, dm::minf(c.w_max, wtk));
      const float dv = vtk - vs, dw = wtk - ws;
      vs = vs + (dv > sv ? sv : (dv < -sv ? -sv : dv));
      ws = ws + (dw > sw ? sw : (dw < -sw ? -sw : dw));
      float vb, wb;
      lp_body(c, L.lag_mix * vs + (1.f - L.lag_mix) * vp, L.lag_mix * ws + (1.f - L.lag_mix) * wp, &vb, &wb);
      vp = vs; wp = ws;
      float s, co;
      dm::sincosf_d(th + 0.5f * wb * dt, &s, &co);
      x += vb * co * dt; y += vb * s * dt; th += wb * dt;
      const int n = (int)V[0];
      V[1 + 2 * n] = x; V[2 + 2 * n] = y;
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
