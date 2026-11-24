// 결과 영상(사람이 보는 덧칠·상자 영상)을 이 장에 만들지 — 카메라는 초당 30 장이지만 화면은 10 장만 그린다.
// 카메라 장 간격(33 ms)의 배수로만 고를 수 있으므로 간격의 85 % 가 지났으면 만든다 (100 ms 한도에 99.9 ms 로 온 셋째 장을 놓치지 않게).
#ifndef LIMO_FIRE_PERCEPTION__VIS_RATE_HPP_
#define LIMO_FIRE_PERCEPTION__VIS_RATE_HPP_

#include <chrono>

namespace limo_fire_perception
{

// period: 결과 영상 최소 간격(0 이하 = 장마다) · since_last: 마지막으로 만든 장부터 지난 시간 · have_last: 만든 적이 있나
inline bool vis_due(std::chrono::duration<double> period, std::chrono::duration<double> since_last, bool have_last)
{
  return !have_last || period.count() <= 0 || since_last.count() >= 0.85 * period.count();
}

}  // namespace limo_fire_perception

#endif  // LIMO_FIRE_PERCEPTION__VIS_RATE_HPP_
