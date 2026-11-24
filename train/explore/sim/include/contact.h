// 로봇이 재는 간격·닿음 (2026-11-14) — 보상·판 끝이 시뮬 정답(정답 격자·참 자세·참 사람) 대신 쓰는 값. env.h 가운데서 include (low_rl.h 뒤). 모두 스레드 0.
//
// 실물 LIMO 에는 범퍼가 없다. 그래서 "부딪힘"을 로봇 센서 셋으로 정한다 (mdp/README "닿음 — 센서"):
//   라이다  : 이번 장 점(±110°, 높이 0.111 m)이 몸통 사각형에서 con_lid 안 (안쪽이면 음수 간격)
//   깊이    : 깊이 카메라 장애물 층(hier_path.h — 라이다 면 아래 낮은 물체, 높이 0.03~0.25 m)의 칸이 지도 자세 몸통에서 con_cam 안
//   멈춤    : 명령은 움직이라는데 바퀴 오도메트리·자이로가 안 움직인 걸음이 con_stall 번 이어짐 — 센서가 못 보는 옆·뒤 닿음 (실물: 모터가 막힘)
//   (지도   : 로봇 지도 막힘 칸이 지도 자세 몸통에서 con_map 안 — 기억으로 옆·뒤까지 보지만 자세 오차를 탄다. 기본은 닿음에 안 넣고 간격(근접 항)에만)
// 닿음 = con_mask 에 든 것 가운데 하나라도. 시뮬 정답 충돌(e.collided — 몸통이 정답 격자·사람과 겹침)은 물리(멈춤)와 기록에만 쓴다.
// 시뮬은 충돌 충격(가속 튐)을 모델에 안 넣었다(env.h physics_step "충돌 충격은 모델에 없음") — 그래서 IMU 몫은 "명령 대비 안 움직임" 으로만 잰다.
#pragma once

// 몸통 좌표 점 (u 앞, v 왼쪽) → 몸통 사각형(반 길이·반 폭)까지 간격 (m). 안쪽이면 음수 (가장 가까운 변까지)
DEV float rect_gap(const EnvCfg& c, float u, float v) {
  const float dx = dm::absf(u) - c.half_len, dy = dm::absf(v) - c.half_wid;
  if (dx > 0.f || dy > 0.f) {
    const float ax = dm::maxf(dx, 0.f), ay = dm::maxf(dy, 0.f);
    return sqrtf(ax * ax + ay * ay);
  }
  return dm::maxf(dx, dy);
}

// 점 (u, v) 쪽으로 몸통이 다가가나 (2026-11-14, 진행 방향 근접 항): 그 점에 가장 가까운 몸통 둘레 점 q 의 속도(몸통 v·ω —
// 바퀴 오도메트리·자이로)가 q → 점 쪽 성분을 가지면 다가감. 몸통 안 점은 늘 다가감. 서 있으면(v = ω = 0) 다가가는 점 없음
// rect_close: 그 다가가는 속도 (m/s — q 속도의 q → 점 단위 방향 성분, 몸통 안 점은 몸통 가장 빠른 점 속도). ≤ 0 이면 안 다가감
DEV float rect_close(const EnvCfg& c, float u, float v, float vb, float wb) {
  const float qx = dm::clampf(u, -c.half_len, c.half_len), qy = dm::clampf(v, -c.half_wid, c.half_wid);
  const float dx = u - qx, dy = v - qy, d = sqrtf(dx * dx + dy * dy);
  if (!(d > 0.f)) return dm::absf(vb) + sqrtf(c.half_len * c.half_len + c.half_wid * c.half_wid) * dm::absf(wb) + 1e-6f;
  return ((vb - wb * qy) * dx + (wb * qx) * dy) / d;
}
DEV bool rect_toward(const EnvCfg& c, float u, float v, float vb, float wb) { return rect_close(c, u, v, vb, wb) > 0.f; }

// 이번 행동의 라이다 장(Shared::bins — 관측 라이다 칸과 같은 248 칸, 칸마다 가장 가까운 점)의 점 → 몸통 간격 최솟값.
// 장은 행동 끝 자세에서 쏜 것이라(lidar_every = substeps) 몸통 좌표 = 장착 위치 + 빔. 장이 없었으면 kSenseFar
// *dir: 그 가운데 몸통이 다가가는 점(rect_toward)만의 최솟값 (vb·wb = 몸통 속도)
DEV float sense_lidar_gap(const EnvCfg& c, const Shared& sh, float vb, float wb, float* dir, float* close) {
  *dir = kSenseFar;
  *close = 0.f;
  if (!sh.scanned) return kSenseFar;
  float best = kSenseFar;
  for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
    if (sh.bins[k] == kBinNone) continue;
    const float r = (float)(sh.bins[k] >> 16) * 0.001f;
    if (r >= c.map_max_range) continue;
    const float a = mdp::obs::kLidarMin + ((float)k + 0.5f) * mdp::obs::kLidarBin;
    float s, co;
    dm::sincosf_d(a, &s, &co);
    const float u = c.mount_x + r * co, v = c.mount_y + r * s, g = rect_gap(c, u, v);
    best = dm::minf(best, g);
    if (g < *dir) {
      const float cl = rect_close(c, u, v, vb, wb);
      if (cl > 0.f) { *dir = g; *close = cl; }
    }
  }
  return best;
}

// 지도 자세 몸통 둘레 kSenseWin 안 칸: 로봇 지도 막힘 → *g_map, 깊이 카메라 층 → *g_cam (칸 가운데 간격 − 칸 반 폭, 없으면 kSenseWin)
// *g_dir: 막힘·깊이 층 칸 가운데 몸통이 다가가는 칸만의 최솟값 (vb·wb = 몸통 속도)
DEV void sense_map_gaps(const EnvBatch& b, const EnvState& e, int env, float vb, float wb, float* g_map, float* g_cam, float* g_dir, float* g_close) {
  const EnvCfg& c = b.cfg;
  const MapDev& m = b.maps[e.map];
  const int16_t* L = b.lmap + (size_t)env * c.size * c.size;
  const float px = e.x + e.ex, py = e.y + e.ey;
  float s, co;
  dm::sincosf_d(e.th + e.eth, &s, &co);
  const float hl = c.half_len + kSenseWin, hw = c.half_wid + kSenseWin, rad = sqrtf(hl * hl + hw * hw);
  int x0, y0, x1, y1;
  cell_of(c, m, px - rad, py - rad, &x0, &y0);
  cell_of(c, m, px + rad, py + rad, &x1, &y1);
  float gm = kSenseWin, gc = kSenseWin, gd = kSenseWin, gcl = 0.f;
  y0 = y0 < 0 ? 0 : y0;
  x0 = x0 < 0 ? 0 : x0;
  y1 = y1 > m.gh - 1 ? m.gh - 1 : y1;
  x1 = x1 > m.gw - 1 ? m.gw - 1 : x1;
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const bool occ = mdp::cell_class(L[y * c.size + x]) == mdp::kOcc, cam = cam_lethal(b, env, x, y);
      const bool cam_now = cam && cam_recent(b, e, env, x, y);   // 닿음(g_cam)은 최근 표시만 — 오래된 헛표시(실물 1124: 21 s 전 2.3 m 밖에서 찍힌 낮은 표시)가 범퍼 칸에 남아 섰음
      if (!occ && !cam) continue;
      const float wx = m.ox + ((float)x + 0.5f) * c.res - px, wy = m.oy + ((float)y + 0.5f) * c.res - py;
      const float u = co * wx + s * wy, v = co * wy - s * wx, g = rect_gap(c, u, v) - 0.5f * c.res;
      if (occ) gm = dm::minf(gm, g);
      if (cam_now) gc = dm::minf(gc, g);
      if (g < gd) {
        const float cl = rect_close(c, u, v, vb, wb);
        if (cl > 0.f) { gd = g; gcl = cl; }
      }
    }
  *g_map = gm;
  *g_cam = gc;
  *g_dir = gd;
  *g_close = gcl;
}

// 걸음 끝 (finish_step 바로 앞, 물리·지도 갱신 뒤): 간격 넷·멈춤 시계·닿음. sh = 이번 행동의 라이다 장 칸
DEV void sense_step(const EnvBatch& b, EnvState& e, int env, const Shared& sh) {
  const EnvCfg& c = b.cfg;
  if (e.collided) e.gt_touch |= e.people.hit_person ? 2 : 1;   // 정답 충돌 (기록 전용 — 학습에 안 씀)
  float dl, dm2, cl1, cl2;
  e.s_lid = sense_lidar_gap(c, sh, e.drive.wv, e.gyro, &dl, &cl1);   // 몸통 속도 = 바퀴 오도메트리 v · 자이로 ω (행동 끝)
  sense_map_gaps(b, e, env, e.drive.wv, e.gyro, &e.s_map, &e.s_cam, &dm2, &cl2);
  e.s_clear = dm::minf(dm::minf(e.s_lid, e.s_cam), e.s_map);
  e.s_dir = dm::minf(dl, dm2);   // 진행 방향 간격 (근접 항 — low_rl.h)
  e.s_close = dl <= dm2 ? cl1 : cl2;   // 그 점에 다가가는 속도 (충돌 시간 항)
  // 멈춤: 보낸 명령(/cmd_vel)이 움직이라는데 바퀴 오도메트리(drive.wv·ww)·자이로가 거의 0
  const bool cmd = dm::absf(e.cmd_v) >= c.con_cmd_v || dm::absf(e.cmd_w) >= c.con_cmd_w;
  const bool still = dm::absf(e.drive.wv) < c.con_odo_v && dm::absf(e.drive.ww) < c.con_odo_w && dm::absf(e.gyro) < c.con_odo_w;
  e.s_stall = cmd && still ? e.s_stall + 1 : 0;
  int k = 0;
  if (e.s_lid < c.con_lid) k |= kConLidar;
  if (e.s_cam < c.con_cam) k |= kConCam;
  if (e.s_stall >= c.con_stall) k |= kConStall;
  if (e.s_map < c.con_map) k |= kConMap;
  // 바퀴 오도메트리 ω vs 자이로 (실물 닿음: 바퀴가 헛돌며 몸통 회전과 어긋남) · IMU 수평 가속 튐 — 둘 다 로봇이 재는 값
  e.s_yaw = dm::absf(e.drive.ww - e.gyro) > c.con_yaw ? e.s_yaw + 1 : 0;
  e.a_h = sqrtf(e.imu.out[0] * e.imu.out[0] + e.imu.out[1] * e.imu.out[1]);
  if (e.s_yaw >= c.con_yaw_k) k |= kConYaw;
  if (e.a_h > c.con_acc) k |= kConAcc;
  e.contact = (k & c.con_mask) != 0 ? 1 : 0;
  e.s_kind = k;
}
