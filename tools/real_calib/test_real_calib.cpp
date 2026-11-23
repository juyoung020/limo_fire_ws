// real_calib 계산 확인: 만든 자료로 알려진 답이 나오는지 (외부 의존 없음, 실패하면 1)
#include <cstdio>
#include <sstream>

#include "real_calib.hpp"

using namespace real_calib;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("실패 %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)
static bool near(double a, double b, double e) { return std::fabs(a - b) <= e; }

int main() {
  {  // 0~20° 는 늘 메아리, 30° 는 절반, 40° 부터 없음
    std::ostringstream o;
    o << "angle_deg,true_m,range_m\n";
    for (int a : {0, 10, 20}) for (int k = 0; k < 20; ++k) o << a << ",1.0," << 1.0 + 0.01 * ((k % 3) - 1) << "\n";
    for (int k = 0; k < 20; ++k) o << "30,1.0," << (k % 2 ? "1.0" : "inf") << "\n";
    for (int a : {40, 50}) for (int k = 0; k < 20; ++k) o << a << ",1.0,\n";
    std::istringstream in(o.str());
    size_t bad = 0;
    const auto rows = read_echo(in, &bad);
    CHECK(rows.size() == 120 && bad == 0);
    const auto bins = by_angle(rows);
    CHECK(bins.size() == 6);
    CHECK(near(bins[3].rate(), 0.5, 1e-9));
    const auto sh = echo_shape(bins);
    CHECK(near(sh.full_deg, 20.0, 1e-9));
    CHECK(near(sh.none_deg, 40.0, 1e-9));
    const auto db = by_distance(rows, 10.0);
    CHECK(db.size() == 1 && db[0].n == 40);
    CHECK(near(db[0].sd, 0.0082, 0.002));
  }
  {  // 0 도 메아리 없음, 머리글 무시
    std::istringstream in("a,b,c\n0,1.0,0\n0,1.0,1.0\n");
    const auto rows = read_echo(in);
    CHECK(rows.size() == 2 && !rows[0].range && rows[1].range);
  }
  {  // slip: 3 m 가면 odom 이 2.91 m
    std::istringstream in("true_m,odom_m\n3.0,2.912\n3.0,2.912\n");
    const auto s = read_slip(in);
    CHECK(s && near(s->ratio.mean, 1.0302, 0.001));
  }
  {  // drift: 0.5 °/min = 1/120 °/s, 360° 넘김 포함
    std::ostringstream o;
    o.precision(12);
    o << "t,yaw\n";
    for (int t = 0; t <= 600; t += 10) {
      double y = 179.0 + t / 120.0;
      if (y > 180.0) y -= 360.0;
      o << t << "," << y << "\n";
    }
    std::istringstream in(o.str());
    const auto d = read_drift(in);
    CHECK(d && near(d->deg_per_min, 0.5, 1e-6) && d->resid_sd_deg < 1e-6);
  }
  {  // range: 잰 값 = (참 − 0.02) / 1.03 → 참 = 1.03 × 잰 + 0.02, 메아리 없음 줄은 셈
    std::ostringstream o;
    o.precision(12);
    o << "true_m,range_m\n";
    for (double t : {0.3, 0.5, 1.0, 1.5, 2.0})
      for (int k = 0; k < 5; ++k) o << t << "," << (t - 0.02) / 1.03 + 0.001 * (k - 2) << "\n";
    o << "1.0,inf\n2.0,\n";
    std::istringstream in(o.str());
    size_t miss = 0;
    const auto rows = read_range(in, &miss);
    CHECK(rows.size() == 25 && miss == 2);
    const auto f = fit_range(rows);
    CHECK(f && f->distances == 5);
    CHECK(f && near(f->a, 1.03, 2e-3) && near(f->b, 0.02, 2e-3));   // 잰 값 잡음 ±2 mm 라 기울기가 아주 조금 눌림
    CHECK(f && range_error(rows, f->a, f->b).rms < 0.0016);   // 잡음 RMS √2 mm × 1.03 ≈ 1.46 mm
    CHECK(range_error(rows, 1.0, 0.0).rms > 0.02);
    // 측정 때 이미 scale 2·offset 0.1 이 걸려 있었으면 이은 값
    const auto c = compose(*f, 2.0, 0.1);
    CHECK(near(c.a, 2.0 * f->a, 1e-12) && near(c.b, f->a * 0.1 + f->b, 1e-12));
  }
  {  // range: 거리 하나뿐이면 기울기 없음
    std::istringstream in("true_m,range_m\n1.0,0.99\n1.0,1.01\n");
    CHECK(!fit_range(read_range(in)));
  }
  {  // motion: 2 m 직진(바퀴는 1.94 m 로 셈) → 서 있음 40 s (IMU 0.6 °/min 끌림) → 제자리 +90°(바퀴 85°), 열 순서는 섞어 둠
    std::ostringstream o;
    o.precision(12);
    o << "odom_yaw,t,imu_yaw,odom_x,odom_v,lo_x,odom_w,odom_y,lo_y,lo_yaw,extra\n";
    double t = 0, ox = 0, lx = 0, oyaw = 0, iyaw = 0;
    auto row = [&](double v, double w) {
      o << oyaw << "," << t << "," << iyaw << "," << ox << "," << v << "," << lx << "," << w << ",0,0," << iyaw << ",x\n";
    };
    for (int k = 0; k < 50; ++k) { row(0, 0); t += 0.02; }
    for (int k = 0; k < 400; ++k) { row(0.25, 0); ox += 0.25 * 0.97 * 0.02; lx += 0.25 * 0.02; t += 0.02; }   // 8 s × 0.25 = 2 m
    for (int k = 0; k < 2000; ++k) { row(0, 0); iyaw += (0.6 / 60.0) * (M_PI / 180.0) * 0.02; t += 0.02; }   // 40 s
    for (int k = 0; k < 100; ++k) { row(0, 0.785398); iyaw += M_PI / 2 / 100; oyaw += M_PI / 2 * (85.0 / 90.0) / 100; t += 0.02; }
    for (int k = 0; k < 50; ++k) { row(0, 0); t += 0.02; }
    std::istringstream in(o.str());
    const auto rows = read_motion(in);
    CHECK(rows && rows->size() == 2600);
    const auto runs = find_runs(*rows);
    CHECK(runs.size() == 2);
    CHECK(runs.size() == 2 && near(runs[0].d_lidar / runs[0].d_odom, 1.0 / 0.97, 1e-3));
    CHECK(runs.size() == 2 && near(runs[1].yaw_imu / runs[1].yaw_odom, 90.0 / 85.0, 2e-3));
    const auto dr = still_drift(*rows);
    CHECK(dr.size() == 1 && near(dr[0].deg_per_min, 0.6, 1e-3));
  }
  {  // motion: 필요한 열이 없으면 이름을 알려 줌
    std::istringstream in("t,odom_v\n0,0\n");
    std::string miss;
    CHECK(!read_motion(in, &miss) && miss == "odom_w");
  }
  std::printf(fails ? "실패 %d\n" : "통과\n", fails);
  return fails ? 1 : 0;
}
