// 초음파 거리 글 (운용 화면 오른쪽 위) — ROS 없는 부분: 상태 가르기와 HTML 만들기.
// 노드(src/sonar_overlay_node.cpp)가 /ultrasonic/* Range 를 받아 이 함수로 글을 만들어 OverlayText 로 낸다.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace limo_fire_rviz
{

enum class SonarState
{
  kNever,    // 아직 한 번도 안 옴
  kStale,    // 왔었는데 stale_s 넘게 끊김
  kNoEcho,   // 옴, 메아리 없음 (+inf — REP-117)
  kRange,    // 옴, 거리 있음
};

struct SonarReading
{
  std::string label;   // 좌 / 우
  std::string color;   // 이름 색 (화면 원뿔과 같게)
  SonarState state{SonarState::kNever};
  double range_m{0.0};
};

struct SonarStyle
{
  double near_m{0.6};                      // 이보다 가까우면 거리를 경고색으로
  std::string value_color{"#e8eaed"};
  std::string near_color{"#ffa040"};
  std::string dim_color{"#9aa0a6"};
};

// received: 한 번이라도 받았나, age_s: 마지막으로 받은 뒤 지난 시간, range: 마지막 값
inline SonarState classify(bool received, double age_s, double range, double stale_s)
{
  if (!received) {return SonarState::kNever;}
  if (age_s > stale_s) {return SonarState::kStale;}
  if (!std::isfinite(range)) {return SonarState::kNoEcho;}
  return SonarState::kRange;
}

inline std::string sonar_value(const SonarReading & r, const SonarStyle & s)
{
  auto span = [](const std::string & color, const std::string & text) {
      return "<span style='color:" + color + ";'>" + text + "</span>";
    };
  switch (r.state) {
    case SonarState::kNever: return span(s.dim_color, "—");
    case SonarState::kStale: return span(s.near_color, "끊김");
    case SonarState::kNoEcho: return span(s.dim_color, "메아리 없음");
    case SonarState::kRange: {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.2f m", r.range_m);
        return span(r.range_m < s.near_m ? s.near_color : s.value_color, std::string("<b>") + buf + "</b>");
      }
  }
  return {};
}

// 한 줄: "초음파  좌 0.38 m  ·  우 메아리 없음"
inline std::string sonar_html(const std::vector<SonarReading> & readings, const SonarStyle & style)
{
  std::string h = "<div style='font-size:large;'><span style='color:" + style.dim_color + ";'>초음파</span>";
  for (size_t i = 0; i < readings.size(); ++i) {
    const auto & r = readings[i];
    h += i == 0 ? "&nbsp;&nbsp;" : "&nbsp;&nbsp;·&nbsp;&nbsp;";
    h += "<span style='color:" + r.color + ";'>" + r.label + "</span>&nbsp;" + sonar_value(r, style);
  }
  return h + "</div>";
}

}  // namespace limo_fire_rviz
