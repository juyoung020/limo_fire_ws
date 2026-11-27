// 초음파 호 → 벽 선 (분석 도구용: smoke_replay --sonar-lines). ROS 의존 없음.
//
// 메아리 하나 = 원뿔(fov) 안 가장 가까운 면까지 거리 r. 평평한 벽이면 그 벽은 "센서를 중심으로 반지름 r 인 호에 닿는 직선" 이고,
// 벽의 법선 방향은 원뿔 안 어딘가다. 그래서 메아리마다 원뿔 안 법선 방향 φ 하나하나에 대해 그 직선 (φ, ρ = n·s + r) 에 한 표씩 준다.
// 여러 방향에서 같은 벽을 본 메아리들은 같은 (φ, ρ) 에 표가 모이고(호들의 공통 접선), 호가 벽 앞에 뜨던 문제(원뿔 끝만 벽에 닿음)가 없어진다.
// 근거: 초음파 호의 공통 접선을 Hough 로 찾음(Rochester 초음파 지도 과제 · Wang 외 ICRA 2007), 호 = RCD(Leonard 1991).
// 선분 끝: 표를 준 메아리마다 그 선 위 접점(센서에서 내린 수선의 발)을 찍고 그 범위.
// 맞추기(가중 최소 제곱)는 sparse-gslam ls_extractor(Zhou 외 IROS 2022, MIT) 의 선 맞추기 꼴 — 여기선 접점을 표 무게로 다시 맞춘다.
#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace limo_fire_navigation {

struct SonarEcho2 {
  double sx, sy, syaw;   // 센서 자리 · 방향 (지도 좌표)
  double r, fov;         // 잰 거리 · 원뿔 폭
};

struct SonarLineParams {
  double dphi = 1.0 * M_PI / 180;   // 법선 방향 칸
  double drho = 0.03;               // m, 거리 칸
  int min_votes = 6;                // 이보다 적은 표의 선은 버림 (메아리 몇 개가 같은 벽을 가리켜야 벽)
  double nms_phi = 8.0 * M_PI / 180;   // 1 등 둘레 이만큼 안 다른 꼭대기는 같은 벽으로 보고 지움
  double nms_rho = 0.15;            // m
  int max_lines = 12;
  double support_rho = 0.04;        // m, 이 선에 표를 준 메아리 = 그 φ 에서 ρ 차가 이 안
};

struct SonarLine {
  double phi = 0, rho = 0;   // 법선 방향 · 원점(ox, oy)에서 거리 — n·(p − o) = rho
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;   // 선분 끝 (지도 좌표)
  int votes = 0, support = 0;
};

// ox, oy: ρ 를 재는 원점 (로봇 자리 근처로 — 수치가 작게)
inline std::vector<SonarLine> sonar_hough_lines(const std::vector<SonarEcho2>& es, double ox, double oy, const SonarLineParams& p) {
  const int nphi = static_cast<int>(std::round(2 * M_PI / p.dphi));
  std::map<long long, int> acc;   // (φ 칸, ρ 칸) → 표
  const auto key = [&](int ip, int ir) { return static_cast<long long>(ip) * 100000 + (ir + 50000); };
  for (const auto& e : es) {
    const int k0 = static_cast<int>(std::floor((e.syaw - 0.5 * e.fov) / p.dphi)), k1 = static_cast<int>(std::ceil((e.syaw + 0.5 * e.fov) / p.dphi));
    int last = -1;
    long long last_key = -1;
    for (int k = k0; k <= k1; ++k) {
      const double phi = k * p.dphi;
      const int ip = ((k % nphi) + nphi) % nphi;
      const double rho = std::cos(phi) * (e.sx - ox) + std::sin(phi) * (e.sy - oy) + e.r;
      const int ir = static_cast<int>(std::lround(rho / p.drho));
      const long long kk = key(ip, ir);
      if (kk == last_key) continue;   // 같은 칸에 두 번 안 줌
      last_key = kk;
      ++acc[kk];
      last = ip;
    }
    (void)last;
  }
  // 꼭대기 고르기: 표 많은 칸부터, 이미 고른 선 둘레(nms)는 건너뜀
  std::vector<std::pair<int, long long>> cells;
  cells.reserve(acc.size());
  for (const auto& [k, v] : acc)
    if (v >= p.min_votes) cells.emplace_back(v, k);
  std::sort(cells.begin(), cells.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  std::vector<SonarLine> out;
  for (const auto& [v, k] : cells) {
    const int ip = static_cast<int>(k / 100000), ir = static_cast<int>(k % 100000) - 50000;
    const double phi = ip * p.dphi, rho = ir * p.drho;
    bool near = false;
    for (const auto& l : out)
      if (std::fabs(std::remainder(l.phi - phi, 2 * M_PI)) < p.nms_phi && std::fabs(l.rho - rho) < p.nms_rho) near = true;
    if (near) continue;
    // 표를 준 메아리와 접점 → 가중 최소 제곱으로 (φ, ρ) 다시 맞추고 선분 끝을 접점 범위로
    std::vector<std::pair<double, double>> pts;
    for (const auto& e : es) {
      if (std::fabs(std::remainder(phi - e.syaw, 2 * M_PI)) > 0.5 * e.fov + p.dphi) continue;
      const double rho_e = std::cos(phi) * (e.sx - ox) + std::sin(phi) * (e.sy - oy) + e.r;
      if (std::fabs(rho_e - rho) > p.support_rho) continue;
      pts.emplace_back(e.sx + e.r * std::cos(phi), e.sy + e.r * std::sin(phi));   // 센서에서 법선 방향 r = 그 선 위 수선의 발
    }
    if (static_cast<int>(pts.size()) < p.min_votes) continue;
    SonarLine l;
    l.phi = phi;
    l.rho = rho;
    l.votes = v;
    l.support = static_cast<int>(pts.size());
    // 접점들이 선 방향으로 퍼져 있으면(2 점 넘게 떨어짐) 그것으로 방향을 다시 맞춤 — 퍼짐이 작으면 표의 φ 그대로
    double mx = 0, my = 0;
    for (const auto& [x, y] : pts) mx += x / pts.size(), my += y / pts.size();
    double sxx = 0, syy = 0, sxy = 0;
    for (const auto& [x, y] : pts) sxx += (x - mx) * (x - mx), syy += (y - my) * (y - my), sxy += (x - mx) * (y - my);
    const double spread = std::sqrt(std::max(sxx, syy) / pts.size());
    if (spread > 0.10) {
      double th = 0.5 * std::atan2(-2 * sxy, syy - sxx);   // 법선 방향 (sparse-gslam leastSqFit 와 같은 식)
      if (std::cos(th - phi) < 0) th += M_PI;
      if (std::fabs(std::remainder(th - phi, 2 * M_PI)) < p.nms_phi) {
        l.phi = th;
        l.rho = std::cos(th) * (mx - ox) + std::sin(th) * (my - oy);
      }
    }
    const double nx = std::cos(l.phi), ny = std::sin(l.phi), tx = -ny, ty = nx;
    const double bx = ox + l.rho * nx, by = oy + l.rho * ny;   // 선 위 기준점
    double t0 = 1e9, t1 = -1e9;
    for (const auto& [x, y] : pts) {
      const double t = (x - bx) * tx + (y - by) * ty;
      t0 = std::min(t0, t), t1 = std::max(t1, t);
    }
    t0 -= 0.05, t1 += 0.05;
    l.x0 = bx + t0 * tx, l.y0 = by + t0 * ty, l.x1 = bx + t1 * tx, l.y1 = by + t1 * ty;
    out.push_back(l);
    if (static_cast<int>(out.size()) >= p.max_lines) break;
  }
  return out;
}

}  // namespace limo_fire_navigation
