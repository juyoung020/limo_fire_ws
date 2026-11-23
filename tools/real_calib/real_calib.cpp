// 실물 측정 CSV → 시뮬·연기 모드 파라미터 후보. 값을 직접 고치지는 않는다 — 나온 후보를 보고 config 주석에 근거(날짜·녹화)와 함께 옮긴다.
//   real_calib echo  <파일.csv> [--max-angle 10]   반사 각도별 메아리 비율·거리 오차, 정면 거리 잡음
//   real_calib slip  <파일.csv>                     줄자 이동 / odom 이동 비율 (바퀴 반지름 배율 후보)
//   real_calib drift <파일.csv>                     IMU yaw 드리프트 (deg/min)
//   real_calib range <맞추기.csv> [--validate 확인.csv] [--scale 지금값 --offset 지금값]
//                                                   초음파 직선 보정 후보 (다리 ultrasonic.scale·offset_m)
//   real_calib motion <motion_export.csv> [--tape 2.0] [--scale 지금 직진 배율 --ang-scale 지금 회전 배율]
//                                                   구간마다 바퀴 대 라이다(·줄자) 직진 거리, 바퀴 대 IMU·라이다 회전 → odom_linear_scale·odom_angular_scale 후보, 정지 IMU 드리프트
// 파일 형식은 real_calib.hpp 머리말. 맞추기(fit)와 확인(validate) 녹화는 따로 둔다(analysis/calibration.yaml).
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>

#include "real_calib.hpp"

using namespace real_calib;

namespace {
int usage() {
  std::fprintf(stderr,
               "사용: real_calib echo|slip|drift|range|motion <파일.csv> [--max-angle 도] [--validate 확인.csv] [--scale a --offset b] [--tape m --ang-scale a]\n"
               "  echo : angle_deg,true_m,range_m[,material]\n  slip : true_m,odom_m\n  drift: t_s,yaw_deg\n"
               "  range: true_m,range_m  (센서 하나에 파일 하나. range 가 비었거나 inf·0 이면 메아리 없음)\n"
               "         --scale·--offset: 측정 때 다리에 걸려 있던 값(기본 1, 0). 나오는 값은 그 위에 이은 새 값\n"
               "  motion: limo_fire_sim motion_export 출력 그대로. --tape: 직진마다 줄자로 같은 거리를 갔으면 그 m\n"
               "         --scale·--ang-scale: 녹화 때 드라이버 odom_linear_scale·odom_angular_scale (기본 1)\n");
  return 2;
}

int do_echo(std::istream& in, double max_angle) {
  size_t bad = 0;
  const auto rows = read_echo(in, &bad);
  if (rows.empty()) { std::fprintf(stderr, "읽은 줄이 없음\n"); return 1; }
  const auto bins = by_angle(rows);
  std::printf("# 반사 각도별 (줄 %zu, 건너뜀 %zu)\n각도°   n  메아리%%  편향 m  σ m  σ/참\n", rows.size(), bad);
  for (const auto& b : bins)
    std::printf("%5.1f %4zu %7.0f  %+.3f  %.3f  %.1f%%\n", b.angle, b.n, 100.0 * b.rate(), b.bias, b.sd, 100.0 * b.sd_rel);
  const auto sh = echo_shape(bins);
  std::printf("\n# 시뮬 반사 모양 후보 (잠정 기준: hard 22.5°, soft 25~55° 로 줄어듦 — isaac_sim_cross_check.md)\n");
  std::printf("항상 메아리(≥95%%)인 마지막 각도: %s\n", std::isnan(sh.full_deg) ? "없음(0° 근처도 95% 미만 — 마운트·벽 확인)" : (std::to_string(sh.full_deg) + "°").c_str());
  std::printf("거의 없음(≤5%%)이 되는 첫 각도: %s\n", std::isnan(sh.none_deg) ? "시험한 각도에서는 없음(더 큰 각도 필요)" : (std::to_string(sh.none_deg) + "°").c_str());
  const auto db = by_distance(rows, max_angle);
  if (!db.empty()) {
    std::printf("\n# 정면(|각도| ≤ %.0f°) 거리 잡음\n참 m    n  편향 m   σ m   σ/참\n", max_angle);
    std::vector<double> rel;
    for (const auto& d : db) {
      std::printf("%5.2f %4zu  %+.3f  %.3f  %.1f%%\n", d.true_m, d.n, d.bias, d.sd, 100.0 * d.sd / d.true_m);
      rel.push_back(d.sd / d.true_m);
    }
    std::printf("σ/참 평균 %.2f%% (시뮬 가정 1%%). 편향이 거리에 따라 늘면 음속(온도) 가정 확인(펌웨어 343 m/s, 20 °C).\n", 100.0 * stat(rel).mean);
  }
  return 0;
}

int do_slip(std::istream& in) {
  size_t used = 0;
  const auto s = read_slip(in, &used);
  if (!s) { std::fprintf(stderr, "읽은 줄이 없음 (true_m,odom_m)\n"); return 1; }
  std::printf("# 줄자 이동 / odom 이동 (줄 %zu)\n평균 %.4f  σ %.4f  (σ/√n %.4f)\n", used, s->ratio.mean, s->ratio.sd,
              used > 1 ? s->ratio.sd / std::sqrt(static_cast<double>(used)) : 0.0);
  std::printf("시뮬 가정 1.03: 실제 이동이 odom 의 1.03 배(odom 이 2.9%% 적게 셈). 값 > 1 이면 odom 이 실제보다 적게 셈.\n");
  return 0;
}

int do_drift(std::istream& in) {
  const auto d = read_drift(in);
  if (!d) { std::fprintf(stderr, "읽은 줄이 3 개 미만 (t_s,yaw_deg)\n"); return 1; }
  std::printf("# IMU yaw (줄 %zu)\n드리프트 %+.3f °/min, 직선에서 벗어남 σ %.3f°\n", d->n, d->deg_per_min, d->resid_sd_deg);
  std::printf("연기 모드 drift.yaw_per_rad·wall.q_yaw 근거로 쓴다(정지 기록과 주행 기록을 따로 재서 비교).\n");
  return 0;
}
void print_err(const char* title, const RangeErr& e) {
  std::printf("%s (RMS %.4f m)\n참 m    n  평균 오차 m   σ m\n", title, e.rms);
  for (const auto& d : e.bins) std::printf("%5.2f %4zu   %+.4f    %.4f\n", d.true_m, d.n, d.bias, d.sd);
}

int do_range(std::istream& in, std::istream* val, double scale0, double offset0) {
  size_t miss = 0;
  const auto rows = read_range(in, &miss);
  const auto fit = fit_range(rows);
  if (!fit) { std::fprintf(stderr, "메아리 있는 줄 %zu 개 — 서로 다른 거리가 2 개 이상 필요 (true_m,range_m)\n", rows.size()); return 1; }
  std::printf("# 맞추기: 줄 %zu (메아리 없음 %zu, 거리 %zu 곳)\n", fit->n, miss, fit->distances);
  if (fit->distances < 4) std::printf("주의: 거리가 %zu 곳뿐 — 0.3~2.5 m 사이 4 곳 이상을 권함\n", fit->distances);
  print_err("\n지금 값 그대로", range_error(rows, 1.0, 0.0));
  print_err("\n새 직선 적용", range_error(rows, fit->a, fit->b));
  const auto c = compose(*fit, scale0, offset0);
  std::printf("\n# 다리 값 후보 (측정 때 scale %.4f · offset %+.4f 위에 이음)\nscale %.4f   offset_m %+.4f\n", scale0, offset0, c.a, c.b);
  if (c.a < 0.5 || c.a > 1.5 || std::fabs(c.b) > 0.5)
    std::printf("다리가 받는 범위(scale 0.5~1.5, |offset| ≤ 0.5 m) 밖 — 측정·장착부터 확인\n");
  if (val) {
    size_t vm = 0;
    const auto vrows = read_range(*val, &vm);
    if (vrows.empty()) { std::fprintf(stderr, "확인 파일에 메아리 있는 줄이 없음\n"); return 1; }
    std::printf("\n# 확인(맞추기에 안 쓴 측정): 줄 %zu, 메아리 없음 %zu\n", vrows.size(), vm);
    const auto before = range_error(vrows, 1.0, 0.0), after = range_error(vrows, fit->a, fit->b);
    print_err("지금 값 그대로", before);
    print_err("\n새 직선 적용", after);
    std::printf("\n판정: 확인 RMS %.4f → %.4f m — %s\n", before.rms, after.rms,
                after.rms < before.rms ? "나아짐, 옮겨도 됨" : "안 나아짐, 옮기지 말 것");
  } else {
    std::printf("\n확인 측정(--validate)이 없음 — 맞추기와 다른 날·다른 측정으로 확인한 뒤 옮긴다(calibration.yaml)\n");
  }
  std::printf("기온 보정(ultrasonic.temperature_*)은 측정 때와 같은 설정으로 둔다 — 바꾸면 다시 잰다.\n");
  return 0;
}
int do_motion(std::istream& in, double tape, double lin0, double ang0) {
  std::string missing;
  const auto rows = read_motion(in, &missing);
  if (!rows) { std::fprintf(stderr, "motion_export 표가 아님 — 열 '%s' 없음 (새 motion_export 로 다시 뽑기)\n", missing.c_str()); return 1; }
  if (rows->empty()) { std::fprintf(stderr, "줄이 없음\n"); return 1; }
  const auto runs = find_runs(*rows);
  const double deg = 180.0 / M_PI;
  std::printf("# 움직인 구간 %zu 개 (줄 %zu, %.0f s)\n  시작 s   끝 s   바퀴 m  라이다 m   바퀴°    IMU°  라이다°  종류\n", runs.size(), rows->size(),
              rows->back().t - rows->front().t);
  std::vector<double> lin_lidar, lin_tape, ang_imu, ang_lidar;
  for (const auto& r : runs) {
    const bool straight = r.d_odom > 0.3 && std::fabs(r.yaw_imu) * deg < 10.0;
    const bool turn = std::fabs(r.yaw_imu) * deg > 45.0 && r.d_odom < 0.3;
    std::printf("%7.1f %7.1f  %6.3f  %7.3f  %7.1f %7.1f  %7.1f  %s\n", r.t0, r.t1, r.d_odom, r.d_lidar, r.yaw_odom * deg, r.yaw_imu * deg,
                r.yaw_lidar * deg, straight ? "직진" : turn ? "제자리 회전" : "섞임(안 씀)");
    if (straight) {
      if (std::isfinite(r.d_lidar) && r.d_lidar > 0.1) lin_lidar.push_back(r.d_lidar / r.d_odom);
      if (tape > 0) lin_tape.push_back(tape / r.d_odom);
    }
    if (turn && std::fabs(r.yaw_odom) > 0.1) {
      ang_imu.push_back(r.yaw_imu / r.yaw_odom);
      if (std::isfinite(r.yaw_lidar)) ang_lidar.push_back(r.yaw_lidar / r.yaw_odom);
    }
  }
  auto show = [](const char* what, const std::vector<double>& v, double cur, const char* param) {
    if (v.empty()) { std::printf("%-26s 구간 없음\n", what); return; }
    const Stat s = stat(v);
    std::printf("%-26s n %zu  평균 %.4f  σ %.4f  → %s 후보 %.4f (녹화 때 %.4f × 평균)\n", what, s.n, s.mean, s.sd, param, cur * s.mean, cur);
  };
  std::printf("\n# 배율 (참 / 바퀴). 직진은 0.3 m 넘고 IMU 10° 안, 회전은 IMU 45° 넘고 0.3 m 안\n");
  show("직진: 라이다 / 바퀴", lin_lidar, lin0, "odom_linear_scale");
  show("직진: 줄자 / 바퀴", lin_tape, lin0, "odom_linear_scale");
  show("회전: IMU / 바퀴", ang_imu, ang0, "odom_angular_scale");
  show("회전: 라이다 / 바퀴", ang_lidar, ang0, "odom_angular_scale");
  std::printf("라이다 이동은 스캔 맞추기 값이라 벽이 단조로우면 틀릴 수 있다 — 줄자(--tape)와 어긋나면 줄자를 믿는다. 회전 IMU 는 IMU 배율 오차를 그대로 탄다.\n");
  const auto dr = still_drift(*rows);
  std::printf("\n# 30 s 넘게 선 구간의 IMU yaw 드리프트\n");
  if (dr.empty()) std::printf("없음 — 켠 뒤 5 분 가만히 둔 녹화가 필요\n");
  for (const auto& d : dr) std::printf("%7.1f ~ %7.1f s (%.0f s): %+.3f °/min\n", d.t0, d.t1, d.t1 - d.t0, d.deg_per_min);
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) return usage();
  const std::string mode = argv[1];
  double max_angle = 10.0, scale0 = 1.0, offset0 = 0.0, tape = 0.0, ang0 = 1.0;
  const char* validate = nullptr;
  for (int i = 3; i + 1 < argc; i += 2) {
    if (std::strcmp(argv[i], "--max-angle") == 0) max_angle = std::atof(argv[i + 1]);
    else if (std::strcmp(argv[i], "--validate") == 0) validate = argv[i + 1];
    else if (std::strcmp(argv[i], "--scale") == 0) scale0 = std::atof(argv[i + 1]);
    else if (std::strcmp(argv[i], "--offset") == 0) offset0 = std::atof(argv[i + 1]);
    else if (std::strcmp(argv[i], "--tape") == 0) tape = std::atof(argv[i + 1]);
    else if (std::strcmp(argv[i], "--ang-scale") == 0) ang0 = std::atof(argv[i + 1]);
    else return usage();
  }
  std::ifstream f(argv[2]);
  if (!f) { std::fprintf(stderr, "파일을 못 엶: %s\n", argv[2]); return 1; }
  if (mode == "echo") return do_echo(f, max_angle);
  if (mode == "slip") return do_slip(f);
  if (mode == "drift") return do_drift(f);
  if (mode == "motion") return do_motion(f, tape, scale0, ang0);
  if (mode == "range") {
    std::ifstream v;
    if (validate) {
      v.open(validate);
      if (!v) { std::fprintf(stderr, "파일을 못 엶: %s\n", validate); return 1; }
    }
    return do_range(f, validate ? &v : nullptr, scale0, offset0);
  }
  return usage();
}
