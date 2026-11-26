// 연기 모드 진입 전 자세 검사 — 들어갈 때의 자세가 저장 지도와 맞는지 라이다로 본다.
// ROS 의존 없음(테스트용). 노드(smoke_mode_node.cpp)가 평상시 주기마다·들어가는 순간에 부른다.
//
// 연기 속에서는 들어갈 때의 자세를 바퀴 + IMU 가 끝까지 이어 가므로, 시작 자세가 틀리면 끝까지 틀린다.
// 검사: 마지막 라이다 끝점을 지금 자세로 지도 좌표에 놓고 벽 면까지 거리(DistField)를 잰다.
//   맞는 점 = |거리| ≤ inlier_dist. 맞는 비율 ≥ min_inlier_ratio · 맞는 점 rms ≤ max_rms 면 통과.
//   보조로 AMCL 공분산(σxy·σyaw)이 너무 크면 떨어뜨린다. Cartographer 자세(지도 만들기 중)는 공분산이 0 이라 늘 통과.
// 떨어져도 연기 모드는 들어간다(2026-11-25 사용자 결정) — 노드가 불확실성을 크게 잡고 상태에 알린다.
#pragma once

#include <cmath>
#include <utility>
#include <vector>

#include "limo_fire_navigation/sonar_wall.hpp"

namespace limo_fire_navigation {

struct EntryCheckParams {
  bool enabled = true;              // false 면 검사 없이 예전처럼 들어감
  double rate = 1.0;                // Hz, 평상시 검사 주기
  double scan_max_age = 0.5;        // s, 이보다 오래된 스캔은 없는 것으로
  double range_max = 8.0;           // m, 이보다 먼 빔은 안 씀
  int max_points = 360;             // 이보다 많으면 고르게 솎음
  int min_points = 60;              // 쓸 수 있는 끝점이 이보다 적으면 판단 못 함
  double inlier_dist = 0.10;        // m, 벽 면까지 이 안이면 맞는 점
  double min_inlier_ratio = 0.6;
  double max_rms = 0.05;            // m, 맞는 점의 rms
  double max_sigma_xy = 0.15;       // m, AMCL σ
  double max_sigma_yaw = 0.09;      // rad
  double good_max_age = 10.0;       // s, 지금 떨어지면 이 안에 통과한 자세로 시작
  double uncertain_init_xy = 0.3;   // m, 둘 다 없을 때 시작 σ
  double uncertain_init_yaw = 0.15; // rad
  double map_radius = 3.0;          // m, 이 안에서 지도가 채워진(모름이 아닌) 칸 비율을 잰다
  double min_known_fraction = 0.35; // 이보다 적으면 "지도가 거의 비어 있음" 알림 (잠정 — 아래 근거)
};

// (x, y) 둘레 radius 원 안에서 지도가 채워진(빈 칸·벽, 모름 −1 이 아닌) 칸의 비율 (0 ~ 1). 지도 밖은 모름으로 센다.
// 지도 만들기를 켜자마자 연기 모드로 들어가 얼린 지도처럼 거의 비어 있으면 초음파 메아리가 모름 칸에 떨어져 맞출 벽이 없다
// (2026-11-25 저녁 실물 21:03 ~ 21:17, 고침 0 번). 그 지도는 출발 자리에서 3 m 비율 0.25 ~ 0.33, 실험실 저장 지도들은 방 안에서
// 0.59 ~ 0.90(지도 가장자리 바깥쪽 자리만 0.40) → 문턱 0.35. 벽이 보이는 방향 비율은 둘 다 0.31 ~ 0.39 라 못 가렸다.
inline double known_fraction(const Grid& g, double x, double y, double radius) {
  if (radius <= 0.0 || g.resolution <= 0.0) return 0.0;
  const int n = static_cast<int>(std::ceil(radius / g.resolution));
  int all = 0, known = 0;
  for (int j = -n; j <= n; ++j)
    for (int i = -n; i <= n; ++i) {
      const double dx = i * g.resolution, dy = j * g.resolution;
      if (dx * dx + dy * dy > radius * radius) continue;
      ++all;
      const long c = cell_index(g, x + dx, y + dy);
      if (c >= 0 && g.data[static_cast<size_t>(c)] >= 0) ++known;
    }
  return all ? static_cast<double>(known) / all : 0.0;
}

struct ScanFit {
  int points = 0;    // 지도 안에 떨어진 끝점 (지도 밖은 셈에서 뺌)
  int inliers = 0;
  double ratio = 0.0;
  double rms = 0.0;  // 맞는 점의 벽 거리 rms (m)
};

// pts: 지도 좌표 끝점. 지도 밖 끝점은 거리를 알 수 없어 빼고, 모름(-1) 칸은 벽 거리 지도 값 그대로(멀면 안 맞음).
inline ScanFit scan_fit(const DistField& f, const std::vector<std::pair<double, double>>& pts, double inlier_dist) {
  ScanFit r;
  double ss = 0.0;
  for (const auto& [x, y] : pts) {
    double u, v;
    f.to_grid(x, y, u, v);
    if (u < -0.5 || v < -0.5 || u > f.width - 0.5 || v > f.height - 0.5) continue;
    ++r.points;
    const double d = f.at(x, y);
    if (std::fabs(d) <= inlier_dist) {
      ++r.inliers;
      ss += d * d;
    }
  }
  if (r.points > 0) r.ratio = static_cast<double>(r.inliers) / r.points;
  if (r.inliers > 0) r.rms = std::sqrt(ss / r.inliers);
  return r;
}

enum class EntryReason { kOk, kNoScan, kFewPoints, kMismatch, kUncertain };

inline const char* entry_text(EntryReason r) {
  switch (r) {
    case EntryReason::kOk: return "지도와 맞음";
    case EntryReason::kNoScan: return "라이다 스캔이 없음";
    case EntryReason::kFewPoints: return "지도 안에 떨어진 라이다 점이 너무 적음";
    case EntryReason::kMismatch: return "라이다가 지도와 안 맞음";
    case EntryReason::kUncertain: return "AMCL 이 자세를 확신하지 못함";
  }
  return "";
}

// scan_ok: 신선한 스캔으로 fit 을 구했나. sigma_*: 마지막 평상시 자세의 σ (모르면 0)
inline EntryReason judge_entry(bool scan_ok, const ScanFit& fit, double sigma_xy, double sigma_yaw,
                               const EntryCheckParams& p) {
  if (!scan_ok) return EntryReason::kNoScan;
  if (fit.points < p.min_points) return EntryReason::kFewPoints;
  if (fit.ratio < p.min_inlier_ratio || fit.rms > p.max_rms) return EntryReason::kMismatch;
  if (sigma_xy > p.max_sigma_xy || sigma_yaw > p.max_sigma_yaw) return EntryReason::kUncertain;
  return EntryReason::kOk;
}

}  // namespace limo_fire_navigation
