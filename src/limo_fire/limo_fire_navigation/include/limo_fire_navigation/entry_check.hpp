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
};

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
