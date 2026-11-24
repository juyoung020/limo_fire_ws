// env.yaml drive 절의 "돌 때" 값 읽기 (drive.h 머리말 "돌 때" — turn_slip · wheel_limit). 호스트 전용:
// 학습 환경 설정(src/env_cfg.cpp)과 구동 맞춤 도구(tools/motion_check.cpp)가 같은 함수로 읽는다.
#pragma once
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "drive.h"

namespace sim {

// dr = env.yaml drive (리모컨 경로 drive.rc 는 둘 다 없음 = 끔). 없는 절은 끔 (turn_slip 늘 1 · wheel_limit k 0)
inline void read_turn_model(const YAML::Node& dr, const std::string& where, DriveModel* m, WheelLimit* wl) {
  m->n_ts = 0;
  if (const YAML::Node ts = dr["turn_slip"]) {
    const YAML::Node tv = ts["v"], tg = ts["gain"];
    if (!tv || !tg || tv.size() != tg.size() || tv.size() < 2 || tv.size() > (size_t)kTurnSlipPts)
      throw std::runtime_error(where + ": drive.turn_slip 은 v · gain 같은 수 2~" + std::to_string(kTurnSlipPts) + " 개");
    m->n_ts = (int32_t)tv.size();
    for (int i = 0; i < m->n_ts; ++i) {
      m->ts_v[i] = tv[i].as<float>();
      m->ts_g[i] = tg[i].as<float>();
      if (i && !(m->ts_v[i] > m->ts_v[i - 1])) throw std::runtime_error(where + ": drive.turn_slip.v 는 커지는 차례");
      if (!(m->ts_g[i] > 0.f)) throw std::runtime_error(where + ": drive.turn_slip.gain 은 0 보다 커야");
    }
  }
  *wl = WheelLimit{};
  if (const YAML::Node w = dr["wheel_limit"]) {
    wl->k = w["k"].as<float>();
    wl->straight = w["straight"].as<float>();
    wl->turn = w["turn"].as<float>();
    wl->diff = w["diff"].as<float>();
    if (!(wl->k > 0.f) || !(wl->turn > 0.f) || wl->straight < wl->turn || wl->diff < 0.f)
      throw std::runtime_error(where + ": drive.wheel_limit (k > 0, straight ≥ turn > 0, diff ≥ 0)");
  }
}

}  // namespace sim
