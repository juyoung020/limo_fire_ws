// 초음파 거리 보정 — 펌웨어 원값(고정 음속 가정) → 온도 음속 → 센서마다 직선 보정 → 가운데값 필터. ROS 의존 없음(시험용).
//   1) 온도: 펌웨어는 음속 343 m/s(20 °C, config.h kSoundSpeedMmPerMs)로 mm 를 낸다. 실제 음속 c(T) 로 다시 잰다: 거리 × c(T) / 343.
//      c(T) = 331.3 √(1 + T/273.15) m/s (건조 공기, 20 °C 에서 343.21 — sengpielaudio.com "Speed of sound and temperature").
//   2) 직선: 보정 거리 = scale × (온도 보정 거리) + offset_m. scale·offset_m 은 줄자 측정으로 맞춘다(tools/real_calib range).
//   3) 가운데값: 최근 N 개(홀수) 중 가운데. 메아리 없음(+inf)도 값으로 넣는다 — 절반 넘게 없음이면 없음, 아니면 거리.
//      한 번 튀는 값·한 번 놓침이 사라지는 대신 지연이 (N−1)/2 번(14 Hz 에서 N=3 이면 약 70 ms) 늘어난다.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <vector>

namespace limo_fire_esp32_bridge {

inline double sound_speed(double temp_c) { return 331.3 * std::sqrt(1.0 + temp_c / 273.15); }

struct SonarCorrection {
  double scale = 1.0, offset_m = 0.0;
};

// raw_m: 펌웨어 거리(firmware_speed 가정, > 0). 메아리 없음은 이 함수에 넣지 않는다
inline double correct_range(double raw_m, double firmware_speed, double temp_c, const SonarCorrection& c) {
  return c.scale * raw_m * sound_speed(temp_c) / firmware_speed + c.offset_m;
}

// 최근 n 개의 가운데값. n = 1 이면 그대로. 아직 덜 찼으면 있는 것 중 아래쪽 가운데(없음 쪽으로 기울지 않게)
class MedianWindow {
 public:
  explicit MedianWindow(size_t n = 1) { resize(n); }
  void resize(size_t n) {
    n_ = std::max<size_t>(1, n);
    buf_.clear();
  }
  size_t size() const { return n_; }
  double push(double v) {
    buf_.push_back(v);
    while (buf_.size() > n_) buf_.pop_front();
    if (n_ == 1) return v;
    std::vector<double> s(buf_.begin(), buf_.end());
    std::sort(s.begin(), s.end());   // +inf 는 맨 뒤
    return s[(s.size() - 1) / 2];
  }

 private:
  size_t n_ = 1;
  std::deque<double> buf_;
};

// 보정에 쓸 기온 고르기: thermal_module 이면 열화상 모듈 온도 + 오프셋, 그 값이 오래됐거나 없으면 고정값으로 물러남
struct TempChoice {
  double c;
  bool from_thermal;
};
inline TempChoice choose_temperature(bool use_thermal, double fixed_c, double module_c, double module_age_s, double offset_c,
                                     double stale_s) {
  if (use_thermal && std::isfinite(module_c) && module_age_s >= 0.0 && module_age_s <= stale_s)
    return {module_c + offset_c, true};
  return {fixed_c, false};
}

}  // namespace limo_fire_esp32_bridge
