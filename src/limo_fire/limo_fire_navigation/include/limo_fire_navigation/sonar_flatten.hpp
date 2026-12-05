// 초음파 호 펴기 — 제자리 한 바퀴 메아리를 라이다 지도 벽 같은 곧은 선분으로 바꾼다. ROS 의존 없음.
//   smoke_replay(--spin-flat 첫 위치 찾기 · --sonar-flat 그림)가 쓴다.
//
// 왜: 메아리 하나는 "원뿔(15°) 안 가장 가까운 면까지 r" 이라 지도에 칠하면 반지름 r 의 호가 된다. 호는 벽 앞으로 휘어 나와
//   (1 m 에서 폭 0.26 m) 지도 벽과 몇 점만 겹치고, 호 전체로 매긴 점수는 벽 모양이 비슷한 다른 자리(90° 돌아간 곳)를 더 좋게 쳤다
//   (docs/smoke_sonar_report.md 5 절). 호를 "그 호에 닿는 벽 선분" 으로 펴면 라이다 지도의 벽과 같은 꼴끼리 비교할 수 있다.
//
// 방법
//   1. 거리 자르기: max_range 넘는 메아리는 버림 — 위 5° 장착이라 원뿔 아래 끝이 1.9 m 에서 바닥에 닿아 2.0 ~ 2.5 m 메아리는
//      바닥이다(보고서 4-2, 구역 2 의 351 개).
//   2. RCD(같은 거리 무리, Leonard & Durrant-Whyte 1991): 같은 센서에서 이어진 메아리가 rcd_tol 안으로 같은 거리면 한 무리.
//      평평한 벽은 법선이 원뿔 안 · 근처에 있는 동안 거의 같은 거리를 재므로 무리가 되고, 무리 가운데 방향 = 벽 법선이다.
//      도는 방향 폭이 min_span 보다 좁은 무리는 버린다 — 비스듬한 벽에서 거리가 천천히 변해 우연히 2 ~ 3 개 묶인 것으로,
//      방향이 벽과 30° 넘게 틀렸다(시뮬 test_sonar_flatten). 폭 넓은 무리는 벽 방향과 ±2° 안.
//   3. 같은 벽 묶기: 무리 선분끼리 법선이 snap_phi 안이고 서로의 선에서 snap_dist 안이면 한 벽 → 메아리 수 무게로 방향 · 거리 평균.
//   4. 늘리기: 모든 메아리(무리 아닌 것 포함) 중 "이 벽이 원뿔 안 가장 가까운 면이면 잴 거리" 와 잰 거리가 맞는 것의 닿은 점
//      (법선이 원뿔 안이면 수직 발, 밖이면 법선 쪽 원뿔 끝)으로 선분 끝을 늘린다. 비스듬한 벽에서 메아리는 원뿔 끝이 벽에 닿은
//      거리라 그 끝 점이 진짜 벽 점이다 — 들린 범위만큼만 벽이 길어진다.
//   Hough 공통 접선(sonar_lines.hpp)은 쓰지 않는다: 한 자리에서 돌면 센서가 반지름 0.17 m 원 위라 원뿔(±7.5°) 안 어느 방향 접선이나
//   다 맞아, 비스듬한 메아리 표가 섞이면 선이 7 ~ 13° 기울었다(시뮬). 근거: Leonard 1991 RCD, Choset 외 2003 ATM(호 교차는 여러 자리에서
//   볼 때만 — 제자리 한 바퀴엔 교차가 거의 없음).
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>


namespace limo_fire_navigation {

struct FlatEcho {
  int sensor = 0;          // 같은 센서끼리만 RCD 로 묶음
  double t = 0.0;          // s
  double sx = 0, sy = 0, syaw = 0;   // 센서 자리 · 방향
  double r = 0.0, fov = 0.0;
};

struct FlatParams {
  double max_range = 1.85;   // m, 이보다 먼 메아리는 버림 (바닥 — 원뿔 아래 끝이 1.9 m 에서 바닥)
  double rcd_tol = 0.04;     // m, 무리 안 거리 차 (센서 거리 흔들림 1 ~ 2 cm 의 2 배 남짓, 잠정)
  double rcd_gap = 0.3;      // s, 이어진 메아리로 볼 시각 차 (센서 14 Hz 번갈아)
  int rcd_min = 2;           // 무리로 칠 최소 메아리 수
  double min_span = 7.5 * M_PI / 180;   // rad, 무리의 도는 방향 폭(처음 ~ 끝) 최소 — 원뿔 폭의 절반
  double snap_dist = 0.06;   // m, 같은 벽으로 묶는 거리
  double snap_phi = 10.0 * M_PI / 180;   // 같은 벽으로 묶는 법선 차
  double ext_dist = 0.04;    // m, 이 벽으로 잴 거리와 잰 거리 차가 이 안인 메아리로 선분을 늘림
  double ext_angle = 50.0 * M_PI / 180;   // rad, 법선에서 이만큼 넘게 비스듬히 본 메아리는 늘리기에 안 씀 (잠정)
  double base_half = 0.05;   // m, 늘리기 전 무리 선분 반 길이 (수직 발 둘레)
  double refine_phi = 8.0 * M_PI / 180;   // rad, 벽 방향 다듬기 범위 ± (0 이면 무리 평균 방향 그대로)
  double min_len = 0.0;      // m, 다 늘린 선분이 이보다 짧으면 버림 — 의자 받침 · 발처럼 라이다 지도에 없는 낮은 물체
};

struct FlatWall {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;   // 선분 끝
  double vx = 0, vy = 0;                   // 본 자리 (센서 자리 평균) — 빈 곳 증거 줄의 시작
  int echoes = 0;                          // 이 벽을 만든 무리 메아리 수
  int groups = 0;                          // 묶인 무리 수 (2 이상 = 여러 무리를 이음)
  int extended = 0;                        // 늘리기에 쓴 원뿔 끝 · 가운데 점 수
};

// 같은 센서의 시각 순 메아리 → 무리(색인 목록). 입력 순서는 상관없음 (안에서 센서 · 시각 순으로 정렬한 색인을 씀)
inline std::vector<std::vector<size_t>> sonar_rcd_groups(const std::vector<FlatEcho>& es, double tol, double gap, int min_n) {
  std::vector<size_t> idx(es.size());
  for (size_t i = 0; i < idx.size(); ++i) idx[i] = i;
  std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return es[a].sensor != es[b].sensor ? es[a].sensor < es[b].sensor : es[a].t < es[b].t; });
  std::vector<std::vector<size_t>> out;
  size_t i = 0;
  while (i < idx.size()) {
    std::vector<size_t> g{idx[i]};
    double sum = es[idx[i]].r;
    size_t j = i + 1;
    while (j < idx.size() && es[idx[j]].sensor == es[idx[i]].sensor && es[idx[j]].t - es[idx[j - 1]].t < gap &&
           std::fabs(es[idx[j]].r - sum / g.size()) <= tol) {
      sum += es[idx[j]].r;
      g.push_back(idx[j++]);
    }
    if (static_cast<int>(g.size()) >= min_n) out.push_back(std::move(g));
    i = j;
  }
  return out;
}

inline std::vector<FlatWall> sonar_flatten(const std::vector<FlatEcho>& in, const FlatParams& p) {
  std::vector<FlatEcho> es;
  for (const auto& e : in)
    if (std::isfinite(e.r) && e.r > 0.0 && e.r <= p.max_range) es.push_back(e);
  // 2. 무리 → 법선 · 수직 발
  struct Seg {
    double phi, cx, cy, vx, vy;
    int n;
  };
  std::vector<Seg> segs;
  for (const auto& g : sonar_rcd_groups(es, p.rcd_tol, p.rcd_gap, p.rcd_min)) {
    double c = 0, s = 0, vx = 0, vy = 0, span = 0;
    std::vector<double> rs;
    for (size_t k : g) {
      c += std::cos(es[k].syaw), s += std::sin(es[k].syaw);
      vx += es[k].sx / g.size(), vy += es[k].sy / g.size();
      rs.push_back(es[k].r);
    }
    for (size_t k = 1; k < g.size(); ++k) span += std::fabs(std::remainder(es[g[k]].syaw - es[g[k - 1]].syaw, 2 * M_PI));
    if (span < p.min_span) continue;
    std::nth_element(rs.begin(), rs.begin() + rs.size() / 2, rs.end());
    const double r = rs[rs.size() / 2], phi = std::atan2(s, c);
    segs.push_back({phi, vx + r * std::cos(phi), vy + r * std::sin(phi), vx, vy, static_cast<int>(g.size())});
  }
  // 3. 같은 벽 묶기 (합집합 찾기)
  std::vector<int> par(segs.size());
  for (size_t i = 0; i < par.size(); ++i) par[i] = static_cast<int>(i);
  const std::function<int(int)> root = [&](int i) { return par[i] == i ? i : par[i] = root(par[i]); };
  for (size_t i = 0; i < segs.size(); ++i)
    for (size_t j = i + 1; j < segs.size(); ++j) {
      const Seg &a = segs[i], &b = segs[j];
      if (std::fabs(std::remainder(a.phi - b.phi, 2 * M_PI)) > p.snap_phi) continue;
      const double da = std::fabs(std::cos(a.phi) * (b.cx - a.cx) + std::sin(a.phi) * (b.cy - a.cy));
      const double db = std::fabs(std::cos(b.phi) * (a.cx - b.cx) + std::sin(b.phi) * (a.cy - b.cy));
      if (std::max(da, db) <= p.snap_dist) par[root(static_cast<int>(i))] = root(static_cast<int>(j));
    }
  std::vector<FlatWall> out;
  for (size_t ri = 0; ri < segs.size(); ++ri) {
    if (root(static_cast<int>(ri)) != static_cast<int>(ri)) continue;
    double c = 0, s = 0, vx = 0, vy = 0, w = 0;
    int n = 0, ng = 0;
    for (size_t i = 0; i < segs.size(); ++i)
      if (root(static_cast<int>(i)) == static_cast<int>(ri)) {
        c += segs[i].n * std::cos(segs[i].phi), s += segs[i].n * std::sin(segs[i].phi);
        vx += segs[i].n * segs[i].vx, vy += segs[i].n * segs[i].vy, w += segs[i].n;
        n += segs[i].n, ++ng;
      }
    double phi = std::atan2(s, c), nx = std::cos(phi), ny = std::sin(phi), tx = -ny, ty = nx;
    // 선: n·x = rho (무리 수직 발의 무게 평균), 기준점 = 무리 수직 발 무게 평균을 선에 투영
    double rho = 0, mx = 0, my = 0;
    for (size_t i = 0; i < segs.size(); ++i)
      if (root(static_cast<int>(i)) == static_cast<int>(ri)) {
        rho += segs[i].n * (nx * segs[i].cx + ny * segs[i].cy) / w;
        mx += segs[i].n * segs[i].cx / w, my += segs[i].n * segs[i].cy / w;
      }
    // 3-1. 다듬기: 법선 ± refine_phi 를 0.25° 씩 훑어, 메아리마다 "이 방향 벽이 원뿔 안 가장 가까운 면이면" 나오는 벽 거리
    //      ρ_i = r_i · cos(법선이 원뿔 밖으로 벗어난 각) + n·s_i 가 가장 많이 한 값(ext_dist 안)에 모이는 방향 · 거리.
    //      무리 평균 방향은 벽 일부가 가려져 무리가 한쪽만 남으면 치우친다(시뮬: 기둥에 가린 벽 5.6°)
    if (p.refine_phi > 0.0) {
      double best_n = -1, best_res = 1e9;
      const double phi0 = phi, rho_c = rho;
      for (double dphi = -p.refine_phi; dphi <= p.refine_phi + 1e-9; dphi += 0.25 * M_PI / 180) {
        const double ph = phi0 + dphi, cx2 = std::cos(ph), sy2 = std::sin(ph);
        std::vector<double> rr;
        for (const auto& e : es) {
          const double off2 = std::remainder(e.syaw - ph, 2 * M_PI);
          if (std::fabs(off2) > p.ext_angle) continue;
          const double ri = e.r * std::cos(std::max(0.0, std::fabs(off2) - 0.5 * e.fov)) + cx2 * e.sx + sy2 * e.sy;
          if (std::fabs(ri - rho_c) <= 3 * p.ext_dist) rr.push_back(ri);
        }
        if (rr.empty()) continue;
        std::nth_element(rr.begin(), rr.begin() + rr.size() / 2, rr.end());
        const double med = rr[rr.size() / 2];
        double n_in = 0, res = 0;
        for (double v : rr)
          if (std::fabs(v - med) <= p.ext_dist) n_in += 1, res += std::fabs(v - med);
        if (n_in > best_n || (n_in == best_n && res < best_res)) best_n = n_in, best_res = res, phi = ph, rho = med;
      }
      nx = std::cos(phi), ny = std::sin(phi), tx = -ny, ty = nx;
    }
    const double off = nx * mx + ny * my - rho;
    const double bx = mx - off * nx, by = my - off * ny;
    double t0 = 1e9, t1 = -1e9;
    for (size_t i = 0; i < segs.size(); ++i)
      if (root(static_cast<int>(i)) == static_cast<int>(ri)) {
        const double tc = (segs[i].cx - bx) * tx + (segs[i].cy - by) * ty;
        t0 = std::min(t0, tc - p.base_half), t1 = std::max(t1, tc + p.base_half);
      }
    // 4. 늘리기: 이 벽이 원뿔 안 가장 가까운 면이라면 잴 거리 r_pred 가 잰 거리와 ext_dist 안인 메아리만 — 그 메아리가 닿은 점은
    //    법선이 원뿔 안이면 수직 발, 밖이면 법선 쪽 원뿔 끝. 법선에서 ext_angle 넘게 비스듬한 메아리는 안 씀(매끈한 벽은 소리를 튕겨 냄)
    int ext = 0;
    for (const auto& e : es) {
      const double h = rho - (nx * e.sx + ny * e.sy);   // 센서에서 벽까지 수직 거리
      if (h <= 0.0) continue;                            // 센서가 벽 뒤
      const double off = std::remainder(e.syaw - phi, 2 * M_PI);
      if (std::fabs(off) > p.ext_angle) continue;
      const double over = std::max(0.0, std::fabs(off) - 0.5 * e.fov);
      if (std::fabs(e.r - h / std::cos(over)) > p.ext_dist) continue;
      const double a = over > 0.0 ? e.syaw - std::copysign(0.5 * e.fov, off) : phi;   // 닿은 방향
      const double qx = e.sx + e.r * std::cos(a), qy = e.sy + e.r * std::sin(a);
      const double t = (qx - bx) * tx + (qy - by) * ty;
      if (t < t0 - 0.3 || t > t1 + 0.3) continue;   // 이어진 벽만: 지금 끝에서 멀리 떨어진 점(같은 선 위 다른 물체)은 안 씀
      if (t < t0 || t > t1) ++ext;
      t0 = std::min(t0, t), t1 = std::max(t1, t);
    }
    FlatWall fw;
    fw.x0 = bx + t0 * tx, fw.y0 = by + t0 * ty, fw.x1 = bx + t1 * tx, fw.y1 = by + t1 * ty;
    fw.vx = vx / w, fw.vy = vy / w;
    fw.echoes = n, fw.groups = ng, fw.extended = ext;
    if ((t1 - t0) < p.min_len) continue;
    out.push_back(fw);
  }
  return out;
}

// 선분 위 step 간격 점 — (본 자리 → 점) 을 원뿔 폭 0 메아리로 바꿔 첫 위치 찾기(spin_localize)에 그대로 넣는다.
// 그러면 비용 = 펴진 벽 점과 지도 벽 거리(유사도), 빈 곳 증거 = 본 자리에서 그 점까지 지도 벽이 없어야 함
struct FlatPoint {
  double vx, vy, px, py;
};
inline std::vector<FlatPoint> sonar_flat_points(const std::vector<FlatWall>& ws, double step) {
  std::vector<FlatPoint> out;
  for (const auto& w : ws) {
    const double len = std::hypot(w.x1 - w.x0, w.y1 - w.y0);
    const int n = std::max(1, static_cast<int>(std::round(len / std::max(1e-3, step))));
    for (int k = 0; k <= n; ++k) out.push_back({w.vx, w.vy, w.x0 + (w.x1 - w.x0) * k / n, w.y0 + (w.y1 - w.y0) * k / n});
  }
  return out;
}

}  // namespace limo_fire_navigation
