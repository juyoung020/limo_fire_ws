// 물체까지 거리(광축 깊이) 재는 법 — 클래스마다 고름 (object_map 설정 class_depth_modes "이름=방법").
// ROS 없이 픽셀 목록만 받는 함수라 시험(test/test_object_depth.cpp)과 노드가 같은 코드를 쓴다.
//
//   default        : 지금까지 방법 (마스크 픽셀 깊이의 mask_depth_percentile 값, 바닥 광선은 prefer_floor_classes 만 앞섬)
//   floor_or_frame : 문. 바닥 광선(마스크 밑동 → 바닥면)이 먼저, 없으면 문틀 깊이(마스크 픽셀 중 상자 좌우 가장자리 띠에서 문틈 너머 먼 픽셀을 버린 가운데 값).
//                    열린 문은 마스크 가운데가 문틈 너머 다른 방이라 가운데 값이 문 너머로 간다 — 띠의 가까운 쪽(문틀·벽)만 본다.
//                    바닥 광선이 문틀보다 허용치 넘게 멀면(밑동이 가려짐) 문틀.
//   plane          : 벽에 붙은 판(비상구 유도등). 마스크 픽셀 깊이가 충분히 있으면 그 가운데 값, 빛나는 면이라 구멍이 많으면
//                    상자 둘레(판이 붙은 벽) 픽셀에 평면을 맞춰(RANSAC) 판 가운데에서 그 평면의 깊이. 평면이 안 맞으면 둘레 가운데 값.
#ifndef LIMO_FIRE_PERCEPTION__OBJECT_DEPTH_HPP_
#define LIMO_FIRE_PERCEPTION__OBJECT_DEPTH_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace limo_fire_perception
{

//   flame          : 진짜 불 (flame_depth 아래 설명). 불꽃은 빛을 내고 비쳐 보여 깊이 픽셀이 비거나 뒤 벽이 찍힌다
enum class DepthMode { kDefault, kFloorOrFrame, kPlane, kFlame };

// "default" · "floor_or_frame" · "plane" · "flame" → 방법. 모르는 글이면 false
inline bool parse_depth_mode(const std::string & s, DepthMode & m)
{
  if (s == "default") {m = DepthMode::kDefault; return true;}
  if (s == "floor_or_frame") {m = DepthMode::kFloorOrFrame; return true;}
  if (s == "plane") {m = DepthMode::kPlane; return true;}
  if (s == "flame") {m = DepthMode::kFlame; return true;}
  return false;
}

// 영상 픽셀 (마스크·컬러 영상 좌표 x, y) 과 그 깊이 d (m)
struct DepthPx
{
  float x, y, d;
};

// 값들의 하위 p 백분위 (0~1). 비면 NaN. work 는 바뀜
inline double percentile_of(std::vector<float> & work, double p)
{
  if (work.empty()) {return std::numeric_limits<double>::quiet_NaN();}
  const auto k = static_cast<size_t>(std::clamp(p, 0.0, 1.0) * static_cast<double>(work.size() - 1));
  std::nth_element(work.begin(), work.begin() + static_cast<std::ptrdiff_t>(k), work.end());
  return work[k];
}

// 띠 하나의 문틀 깊이: 하위 pct 값을 기준으로 그보다 gap_m 넘게 먼 픽셀(문틈 너머)을 버리고 남은 것의 가운데 값.
// 하위 백분위만 쓰면 깊이 잡음의 가까운 꼬리를 골라 가깝게 치우치므로(4 m 에서 약 0.1 m) 가운데 값으로
inline double near_cluster_median(std::vector<float> & work, double pct, double gap_m)
{
  if (work.empty()) {return std::numeric_limits<double>::quiet_NaN();}
  const double ref = percentile_of(work, pct);
  work.erase(std::remove_if(work.begin(), work.end(), [ref, gap_m](float d) {return d > ref + gap_m;}), work.end());
  return percentile_of(work, 0.5);
}

// 문틀 깊이: 물체 픽셀 가운데 상자 [x0, x1] 의 왼쪽·오른쪽 band_frac 띠마다 near_cluster_median(문틈 너머 먼 픽셀을 버린 문틀·벽 깊이)을 재고,
// 두 기둥이 다 있으면 그 사이를 역깊이로 이어(문틀이 놓인 벽 평면 — 비스듬히 봐도 가까운 쪽 기둥으로 끌리지 않게) 가운데 열 u 의 깊이.
// 두 기둥(띠 가운데 열 · 그 깊이)의 3D 수평 거리가 max_width_m 보다 크면 문 하나일 수 없으니 가까운 쪽은 문 앞을 가린 것
// (의자·탁자 다리 — 마스크가 번짐)으로 보고 먼 쪽 기둥 값. 깊이 차로 자르면 비스듬히 본 문(두 기둥 차 0.7 m 도 나옴)을 망친다.
// 한쪽만 있으면(문이 영상 끝에 잘림) 그쪽 값, 둘 다 min_px 보다 적으면 전체 물체 픽셀로 같은 값, 그것도 적으면 NaN
struct FrameCfg
{
  double band_frac = 0.15;    // 띠 너비 (상자 너비 비율, 좌우 각각)
  double pct = 0.2;           // 띠 기준 하위 백분위
  double gap_m = 0.3;         // 기준보다 이만큼 넘게 먼 픽셀은 문틈 너머
  double max_width_m = 1.2;   // 두 기둥 사이 3D 거리 한도
  size_t min_px = 10;         // 띠 하나에 필요한 픽셀 수
  double fx = 1.0, cx = 0.0;  // 카메라 (열 → 수평 위치)
};
inline double frame_depth(const std::vector<DepthPx> & px, double x0, double x1, double u, const FrameCfg & c,
  std::vector<float> & work)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double band_frac = c.band_frac, pct = c.pct, gap_m = c.gap_m;
  const size_t min_px = c.min_px;
  const double band = std::max(1.0, band_frac * (x1 - x0 + 1));
  double z[2] = {nan, nan}, xc[2] = {0, 0};
  for (int side = 0; side < 2; ++side) {
    work.clear();
    double sx = 0;
    for (const auto & p : px) {
      if (side == 0 ? p.x < x0 + band : p.x > x1 - band) {work.push_back(p.d); sx += p.x;}
    }
    if (work.size() >= min_px) {xc[side] = sx / work.size(); z[side] = near_cluster_median(work, pct, gap_m);}
  }
  if (std::isfinite(z[0]) && std::isfinite(z[1])) {
    const double dx = (xc[1] - c.cx) * z[1] / c.fx - (xc[0] - c.cx) * z[0] / c.fx;
    if (std::hypot(dx, z[1] - z[0]) > c.max_width_m) {return std::max(z[0], z[1]);}
    const double t = xc[1] > xc[0] ? std::clamp((u - xc[0]) / (xc[1] - xc[0]), 0.0, 1.0) : 0.5;
    return 1.0 / ((1.0 - t) / z[0] + t / z[1]);
  }
  if (std::isfinite(z[0])) {return z[0];}
  if (std::isfinite(z[1])) {return z[1];}
  work.clear();
  for (const auto & p : px) {work.push_back(p.d);}
  return work.size() < min_px ? nan : near_cluster_median(work, pct, gap_m);
}

// 문 거리 고르기: 바닥 광선이 있으면 그것. 단 문틀보다 tol_m + tol_frac × 문틀 넘게 멀면(밑동이 가려져 바닥이 더 멀리 찍힘) 문틀.
// 바닥 광선이 없으면 문틀 (둘 다 없으면 NaN)
inline double door_depth(bool floor_ok, double floor_z, double frame_z, double tol_m, double tol_frac)
{
  if (!floor_ok || !std::isfinite(floor_z)) {return frame_z;}
  if (std::isfinite(frame_z) && floor_z > frame_z + tol_m + tol_frac * frame_z) {return frame_z;}
  return floor_z;
}

// 평면은 역깊이로 맞춘다: 핀홀 카메라에서 평면 위 점의 1/z 는 영상 좌표 (u, v) 의 1 차식 1/z = a·u + b·v + c
struct InvPlane
{
  double a = 0, b = 0, c = 0;
  size_t inliers = 0;
  double depth_at(double u, double v) const
  {
    const double w = a * u + b * v + c;
    return w > 1e-6 ? 1.0 / w : std::numeric_limits<double>::quiet_NaN();
  }
};

// 3×3 연립 (최소 제곱 정규 방정식) — 크라메르. 특이하면 false
inline bool solve3(const double A[3][3], const double r[3], double out[3])
{
  auto det = [](double m00, double m01, double m02, double m10, double m11, double m12, double m20, double m21, double m22) {
      return m00 * (m11 * m22 - m12 * m21) - m01 * (m10 * m22 - m12 * m20) + m02 * (m10 * m21 - m11 * m20);
    };
  const double D = det(A[0][0], A[0][1], A[0][2], A[1][0], A[1][1], A[1][2], A[2][0], A[2][1], A[2][2]);
  if (std::fabs(D) < 1e-12) {return false;}
  out[0] = det(r[0], A[0][1], A[0][2], r[1], A[1][1], A[1][2], r[2], A[2][1], A[2][2]) / D;
  out[1] = det(A[0][0], r[0], A[0][2], A[1][0], r[1], A[1][2], A[2][0], r[2], A[2][2]) / D;
  out[2] = det(A[0][0], A[0][1], r[0], A[1][0], A[1][1], r[1], A[2][0], A[2][1], r[2]) / D;
  return true;
}

// 둘레 픽셀에 역깊이 평면을 RANSAC(무작위 표본 합의)으로 맞춘 뒤 들어맞는 점(깊이 차 inlier_m 안)으로 최소 제곱 다듬기.
// 뽑기는 고정 씨앗의 선형 합동 난수라 같은 입력이면 같은 답. 들어맞는 점이 min_inliers 보다 적으면 false
inline bool fit_inv_plane(const std::vector<DepthPx> & pts, int iters, double inlier_m, size_t min_inliers, InvPlane & best)
{
  best = InvPlane{};
  const size_t n = pts.size();
  if (n < std::max<size_t>(3, min_inliers)) {return false;}
  uint32_t seed = 12345u;
  auto rnd = [&seed, n]() {seed = seed * 1664525u + 1013904223u; return static_cast<size_t>((seed >> 8) % n);};
  auto count = [&](const InvPlane & pl) {
      size_t k = 0;
      for (const auto & p : pts) {
        const double z = pl.depth_at(p.x, p.y);
        if (std::isfinite(z) && std::fabs(z - p.d) < inlier_m) {++k;}
      }
      return k;
    };
  for (int it = 0; it < iters; ++it) {
    const DepthPx & p0 = pts[rnd()], & p1 = pts[rnd()], & p2 = pts[rnd()];
    const double A[3][3] = {{p0.x, p0.y, 1.0}, {p1.x, p1.y, 1.0}, {p2.x, p2.y, 1.0}};
    const double r[3] = {1.0 / p0.d, 1.0 / p1.d, 1.0 / p2.d};
    double s[3];
    if (!solve3(A, r, s)) {continue;}
    InvPlane pl{s[0], s[1], s[2], 0};
    pl.inliers = count(pl);
    if (pl.inliers > best.inliers) {best = pl;}
  }
  if (best.inliers < min_inliers) {return false;}
  // 다듬기: 들어맞는 점으로 정규 방정식
  double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, r[3] = {0, 0, 0};
  for (const auto & p : pts) {
    const double z = best.depth_at(p.x, p.y);
    if (!(std::isfinite(z) && std::fabs(z - p.d) < inlier_m)) {continue;}
    const double row[3] = {p.x, p.y, 1.0}, w = 1.0 / p.d;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {A[i][j] += row[i] * row[j];}
      r[i] += row[i] * w;
    }
  }
  double s[3];
  if (solve3(A, r, s)) {
    InvPlane pl{s[0], s[1], s[2], 0};
    pl.inliers = count(pl);
    if (pl.inliers >= best.inliers) {best = pl;}
  }
  return true;
}

// 판(plane 방법) 거리: 물체 픽셀 중 깊이가 있는 비율이 min_valid 이상이고 mask_z 가 있으면 mask_z,
// 아니면 둘레 평면의 (u, v) 깊이, 평면이 안 맞으면 둘레 깊이 가운데 값, 둘레도 비면 mask_z (NaN 일 수 있음)
inline double plane_depth(double mask_z, double valid_frac, double min_valid, const std::vector<DepthPx> & ring, double u, double v,
  int iters, double inlier_m, size_t min_inliers, std::vector<float> & work)
{
  if (std::isfinite(mask_z) && valid_frac >= min_valid) {return mask_z;}
  InvPlane pl;
  if (fit_inv_plane(ring, iters, inlier_m, min_inliers, pl)) {
    const double z = pl.depth_at(u, v);
    if (std::isfinite(z)) {return z;}
  }
  if (ring.size() >= min_inliers) {
    work.clear();
    for (const auto & p : ring) {work.push_back(p.d);}
    return percentile_of(work, 0.5);
  }
  return mask_z;
}

// flame 방법이 고른 거리의 출처 (~/detection_depth results[0].pose.covariance[0] 에 실어 운용 화면이 글로 보임)
enum class FlameSource { kNone = -1, kMask = 0, kBaseBand = 1, kFloor = 2 };

// 진짜 불 거리:
//   ① 불꽃 픽셀 깊이가 min_valid 비율 이상 있으면 그 가운데 값 mask_z (과녁 판처럼 깊이가 찍히는 경우 — 지금과 같음)
//   ② 아니면 마스크 바로 아래 띠(불이 붙은 물체·받침·바닥 — 깊이가 찍힘) 픽셀 깊이 band 의 가운데 값
//      단 바닥 광선(마스크 밑동 → 바닥면)과 허용치(tol_m + tol_frac·띠) 안에서 같으면 바닥에 놓인 불 → 바닥 광선(밑동 열 기준이라 더 곧음)
//   ③ 띠가 min_band_px 보다 적으면 바닥 광선 (바닥에 놓인 불에서만 맞음)
//   셋 다 없으면 NaN (그 장은 버림). band 는 순서가 바뀜
inline double flame_depth(double mask_z, double valid_frac, double min_valid, std::vector<float> & band, size_t min_band_px,
  bool floor_ok, double floor_z, double tol_m, double tol_frac, FlameSource & src)
{
  if (std::isfinite(mask_z) && valid_frac >= min_valid) {src = FlameSource::kMask; return mask_z;}
  const double band_z = band.size() >= min_band_px ? percentile_of(band, 0.5) : std::numeric_limits<double>::quiet_NaN();
  const bool fl = floor_ok && std::isfinite(floor_z);
  if (std::isfinite(band_z)) {
    if (fl && std::fabs(floor_z - band_z) <= tol_m + tol_frac * band_z) {src = FlameSource::kFloor; return floor_z;}
    src = FlameSource::kBaseBand;
    return band_z;
  }
  if (fl) {src = FlameSource::kFloor; return floor_z;}
  src = FlameSource::kNone;
  return std::numeric_limits<double>::quiet_NaN();
}

// 대략 거리 (rough_classes — 멀리 있는 작은 불): 제 방법으로 못 잰 장을 버리지 않고 지도에 "대략" 으로 올리려고
//   ① 물체 픽셀 깊이 몇 개라도(min_px) → ② 바로 아래 띠 → ③ 상자 둘레에서 가까운 쪽 30 % → ④ 바닥 광선. 다 없으면 NaN. 벡터는 순서가 바뀜
inline double rough_depth(std::vector<float> & mask_px, std::vector<float> & band, std::vector<float> & around, bool floor_ok, double floor_z,
  size_t min_px = 3, size_t min_band_px = 10)
{
  if (mask_px.size() >= min_px) {return percentile_of(mask_px, 0.5);}
  if (band.size() >= min_band_px) {return percentile_of(band, 0.5);}
  if (around.size() >= min_band_px) {return percentile_of(around, 0.3);}
  return floor_ok && std::isfinite(floor_z) ? floor_z : std::numeric_limits<double>::quiet_NaN();
}

// 카메라(cx, cy)에서 본 두 자리가 같은 물체일 수 있나: 방향 차가 bearing 안이고 거리 차가 range 안 (대략 잰 거리는 앞뒤로만 크게 틀림)
inline bool same_sight(double cx, double cy, double ax, double ay, double bx, double by, double bearing, double range)
{
  const double da = std::hypot(ax - cx, ay - cy), db = std::hypot(bx - cx, by - cy);
  if (da < 1e-3 || db < 1e-3) {return true;}
  const double turn = std::remainder(std::atan2(ay - cy, ax - cx) - std::atan2(by - cy, bx - cx), 2 * M_PI);
  return std::fabs(turn) <= bearing && std::fabs(da - db) <= range;
}

}  // namespace limo_fire_perception

#endif  // LIMO_FIRE_PERCEPTION__OBJECT_DEPTH_HPP_
