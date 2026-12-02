// 판 모양 표적(불꽃 과녁)의 정면 방향을 "카메라에 보이는 폭" 으로 찾는다 — ROS 없는 계산 (시험 test/test_target_facing.cpp).
//
// 판을 정면에서 보면 폭이 W, 판의 법선에서 Δ 만큼 비켜 보면 W·|cos Δ| + T·|sin Δ| (T = 판 두께) 로 줄어든다.
// 로봇이 다가가며 여러 방향(ψ = 표적 → 카메라 방향, 지도 yaw)에서 잰 겉보기 폭 w(ψ) 를 모아 이 꼴에 맞추면 법선 φ 가 나온다.
//   - 한 방향만 보면 φ = ψ ± acos(w/W) 두 답이라 못 고른다 → 서로 다른 방향 bin 이 둘 이상(W 를 알 때)·셋 이상(W 를 모를 때) 필요
//   - 판은 앞뒤가 같은 폭이라 φ 와 φ+π 를 못 가른다 → 로봇이 본 쪽(ψ 평균에 가까운 쪽)을 정면으로 고른다
// 겉보기 폭 = YOLO 상자 폭(px) × 거리 / fx (object_map 이 장마다 이미 셈). 진짜 불은 판이 아니라 쓰지 않는다(facing_classes 로 고름).
#ifndef LIMO_FIRE_PERCEPTION__TARGET_FACING_HPP_
#define LIMO_FIRE_PERCEPTION__TARGET_FACING_HPP_

#include <algorithm>
#include <cmath>
#include <map>

namespace limo_fire_perception
{

struct FacingCfg
{
  double width_m = 0.0;        // 정면 폭 W (0 = 모름 — 같이 맞춤)
  double thickness_m = 0.0;    // 판 두께 T
  double bin_deg = 5.0;        // 방향 묶음 폭
  double min_span_deg = 20.0;  // 본 방향들의 퍼짐 하한
  double max_rms_frac = 0.15;  // 맞춤 잔차 RMS / W 상한
  double ambiguity = 1.5;      // 다른 답(10° 넘게 떨어진 것) 잔차가 최선의 이 배수 + 3 mm 넘어야 믿음
};

struct FacingResult
{
  bool valid = false;
  double front_yaw = 0.0;   // 표적 → 정면 쪽 (지도 yaw, rad). 로봇이 서야 할 방향
  double width_m = 0.0;     // 맞춘 W
  double rms_m = 0.0;
  int bins = 0;
  double span_deg = 0.0;
  const char * why = "";    // valid 가 아닐 때 까닭
};

class FacingSamples
{
public:
  void clear() {bins_.clear();}
  // ψ = 표적 → 카메라 방향 (지도 yaw), w = 겉보기 폭 (m)
  void add(double psi, double w, double bin_deg)
  {
    if (!(std::isfinite(psi) && std::isfinite(w) && w > 0)) {return;}
    const double two_pi = 2 * M_PI;
    double a = std::fmod(psi, two_pi);
    if (a < 0) {a += two_pi;}
    const int k = static_cast<int>(std::floor(a / (bin_deg * M_PI / 180.0)));
    auto & b = bins_[k];
    // 묶음 안은 평균 (방향도 평균 — 묶음 가운데가 아니라 실제로 본 방향)
    b.n += 1;
    b.w += (w - b.w) / b.n;
    b.sx += std::cos(psi);
    b.sy += std::sin(psi);
  }
  size_t bins() const {return bins_.size();}

  FacingResult estimate(const FacingCfg & c) const
  {
    FacingResult r;
    r.bins = static_cast<int>(bins_.size());
    const size_t need = c.width_m > 0 ? 2 : 3;
    if (bins_.size() < need) {r.why = "본 방향이 모자람"; return r;}
    // 방향 퍼짐: 평균 방향에서 가장 먼 두 쪽
    double mx = 0, my = 0;
    for (const auto & kv : bins_) {mx += kv.second.sx; my += kv.second.sy;}
    const double mean = std::atan2(my, mx);
    double lo = 0, hi = 0;
    for (const auto & kv : bins_) {
      const double d = wrap(psi_of(kv.second) - mean);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
    r.span_deg = (hi - lo) * 180.0 / M_PI;
    if (r.span_deg < c.min_span_deg) {r.why = "본 방향 퍼짐이 좁음"; return r;}
    // 법선 φ ∈ [0, π) 를 0.5° 마다 훑어 잔차 최소
    double best = INFINITY, best_phi = 0, best_w = 0;
    struct Cand {double phi, rms;};
    Cand cands[360];
    for (int i = 0; i < 360; ++i) {
      const double phi = i * M_PI / 360.0;
      double W = c.width_m;
      if (W <= 0) {
        // W 를 모르면 최소 제곱으로: Σ (w − W·|cos| − T·|sin|)² 최소
        double num = 0, den = 0;
        for (const auto & kv : bins_) {
          const double d = psi_of(kv.second) - phi, cs = std::fabs(std::cos(d)), sn = std::fabs(std::sin(d));
          num += (kv.second.w - c.thickness_m * sn) * cs;
          den += cs * cs;
        }
        W = den > 1e-9 ? num / den : 0;
      }
      double ss = 0;
      for (const auto & kv : bins_) {
        const double d = psi_of(kv.second) - phi;
        const double e = kv.second.w - (W * std::fabs(std::cos(d)) + c.thickness_m * std::fabs(std::sin(d)));
        ss += e * e;
      }
      const double rms = W > 0 ? std::sqrt(ss / bins_.size()) : INFINITY;
      cands[i] = {phi, rms};
      if (rms < best) {best = rms; best_phi = phi; best_w = W;}
    }
    double second = INFINITY;
    for (const auto & cd : cands) {
      // 법선은 π 주기라 그 둘레에서 잰 거리
      const double d = std::fabs(wrap(2 * (cd.phi - best_phi))) / 2;
      if (d > 10.0 * M_PI / 180.0) {second = std::min(second, cd.rms);}
    }
    r.width_m = best_w;
    r.rms_m = best;
    if (!(best_w > 0) || best > c.max_rms_frac * best_w) {r.why = "폭 변화가 판 모양과 안 맞음"; return r;}
    if (!(second > c.ambiguity * best + 0.003)) {r.why = "답이 둘 — 다른 방향에서 더 볼 것"; return r;}
    // 앞뒤 중 로봇이 본 쪽
    r.front_yaw = std::fabs(wrap(best_phi - mean)) <= M_PI / 2 ? wrap(best_phi) : wrap(best_phi + M_PI);
    r.valid = true;
    return r;
  }

private:
  struct Bin {int n = 0; double w = 0, sx = 0, sy = 0;};
  static double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
  static double psi_of(const Bin & b) {return std::atan2(b.sy, b.sx);}
  std::map<int, Bin> bins_;
};

}  // namespace limo_fire_perception

#endif  // LIMO_FIRE_PERCEPTION__TARGET_FACING_HPP_
