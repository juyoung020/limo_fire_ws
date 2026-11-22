// Webots Pedestrian PROTO 걸음 — 다리를 실제 사람 걸음 꼴로 (우리 회피 9 차, 2026-11-22).
//
// Webots 기본 pedestrian 컨트롤러(projects/humans/pedestrian)는 빠르기와 상관없이 한 걸음 0.88 m(관절 표 한 바퀴 = 1.76 m) 이고 흔드는 다리의 무릎을
// 80 ~ 98° 접어 발목이 라이다 면(0.111 m) 위로 뜬다 → 0.4 m/s 에서 라이다에는 "디딘 발 하나가 2 s 쯤 제자리, 0.6 ~ 0.7 m 앞에 새로 나타남" 으로 보였다
// (reports/obstacle_nav.md 16-2, analysis/real_limo.md "Webots 사람의 라이다 모양"). 실제 사람은 0.4 m/s 에서 한 걸음 약 0.4 m · 약 1 s 이고
// 흔드는 발도 바닥 가까이 지나가 발목 높이 면에 두 다리가 늘 보인다.
// 이 컨트롤러는 같은 PROTO 관절을 쓰되 다리는 발목 자리를 정해 놓고 역기구학으로 푼다:
//   - 한 걸음 L(v) = 0.50 m × (v / 0.56)^0.577 — 2 km/h(0.56 m/s) 에서 0.50 ± 0.05 m (Yonsei 보행 연구, 아래 출처)와 걸음 길이 ∝ 빠르기^0.577
//     (Sci. Rep. 2019, s41598-019-54271-2). 0.4 m/s 면 0.41 m · 1.0 s.
//   - 디딤(stance) 몫 = --stance (기본 0.65 — 느린 걸음은 바닥 닿는 시간이 늚, 잠정): 디딘 발은 세계에 붙어 있고, 흔드는 발은 다음 디딜 자리로 옮겨 가며
//     발목이 --lift (기본 0.03 m, 잠정) 만큼만 뜸 → 라이다 면이 흔드는 정강이도 자름.
//   - 팔 · 머리는 Webots 기본 관절 표를 걸음 위상에 맞춰 그대로.
// 다리 굵기는 PROTO 그대로 (정강이 둘레 지름 0.15 m) — 실물 bag 1103_M_drive3 49.5 ~ 50.0 s 사람 다리 라이다 호 폭 0.12 ~ 0.16 m 와 같은 범위 (맞춤 녹화).
// 인자 (기본 pedestrian 과 같음 + 더): --trajectory="x1 y1, x2 y2, …" --speed=m/s [--step-length=m (0 = 위 식)] [--stance=몫] [--lift=m]
// 출처: Yonsei 보행 속도별 연구 https://ir.ymlib.yonsei.ac.kr/bitstream/22282913/96561/1/T200700687.pdf ·
//       Sci. Rep. 9, 18008 (2019) https://www.nature.com/articles/s41598-019-54271-2 · Webots pedestrian.py (R2025a) 관절 표
#include <webots/Field.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;
// Pedestrian.proto 다리 관절 자리 (몸 뿌리 기준 x 앞 · z 위, m): 엉덩이 (−0.04, −0.30) · 무릎 (−0.03, −0.76) · 발목 (−0.092, −1.165)
constexpr double kHipX = -0.04, kHipZ = -0.30, kKneeX = -0.03, kKneeZ = -0.76, kAnkX = -0.092, kAnkZ = -1.165;
constexpr double kAnkleGround = 0.105;   // 다리를 편 채 서면 발목 높이 (기본 뿌리 1.27 + kAnkZ)
// Webots pedestrian.py 의 팔 · 머리 관절 표 (8 위상 — 왼다리 디딤 시작이 0)
const char* kArm[7] = {"leftArmAngle", "leftLowerArmAngle", "leftHandAngle", "rightArmAngle", "rightLowerArmAngle", "rightHandAngle", "headAngle"};
const double kArmTab[7][8] = {{-0.52, -0.15, 0.58, 0.7, 0.52, 0.17, -0.36, -0.74},  {0.0, -0.16, -0.7, -0.38, -0.47, -0.3, -0.58, -0.21},
                              {0.12, 0.0, 0.12, 0.2, 0.0, -0.17, -0.25, 0.0},     {0.52, 0.17, -0.36, -0.74, -0.52, -0.15, 0.58, 0.7},
                              {-0.47, -0.3, -0.58, -0.21, 0.0, -0.16, -0.7, -0.38}, {0.0, -0.17, -0.25, 0.0, 0.12, 0.0, 0.12, 0.2},
                              {0.18, 0.09, 0.0, 0.09, 0.18, 0.09, 0.0, 0.09}};

std::string arg(int argc, char** argv, const char* key, const std::string& def) {
  const size_t n = std::strlen(key);
  for (int i = 1; i < argc; ++i)
    if (std::strncmp(argv[i], key, n) == 0 && argv[i][n] == '=') return std::string(argv[i] + n + 1);
  return def;
}

struct Leg {
  webots::Field *hip, *knee, *foot;
};

// 엉덩이 → 발목 (앞 dx, 위 dz, dz < 0) 을 무릎이 앞으로 굽는 두 마디로 풀어 관절 값 (Webots 축 y — 양수면 다리가 뒤로)
void solve_leg(const Leg& g, double dx, double dz) {
  const double l1 = std::hypot(kKneeX - kHipX, kKneeZ - kHipZ), l2 = std::hypot(kAnkX - kKneeX, kAnkZ - kKneeZ);
  const double rest1 = std::atan2(kKneeX - kHipX, -(kKneeZ - kHipZ)), rest2 = std::atan2(kAnkX - kKneeX, -(kAnkZ - kKneeZ));   // 편 다리 마디 앞 기울기
  double d = std::hypot(dx, dz);
  d = std::fmin(d, 0.999 * (l1 + l2));
  const double cos_k = (l1 * l1 + l2 * l2 - d * d) / (2.0 * l1 * l2);
  const double bend = kPi - std::acos(std::fmax(-1.0, std::fmin(1.0, cos_k)));                    // 무릎 굽힘 (0 = 폄)
  const double a = std::atan2(dx, -dz);                                                             // 엉덩이 → 발목 앞 기울기
  const double thigh = a + std::asin(std::fmin(1.0, l2 * std::sin(bend) / d));                     // 넓적다리 앞 기울기 (무릎이 앞)
  const double shank = thigh - bend;
  const double q1 = rest1 - thigh, q2 = rest2 - shank - q1;
  g.hip->setSFFloat(q1);
  g.knee->setSFFloat(q2);
  g.foot->setSFFloat(-(q1 + q2));   // 발바닥 수평
}
}  // namespace

int main(int argc, char** argv) {
  webots::Supervisor sv;
  const int step = (int)sv.getBasicTimeStep();
  const double speed = std::atof(arg(argc, argv, "--speed", "0.5").c_str());
  double L = std::atof(arg(argc, argv, "--step-length", "0").c_str());
  if (!(L > 0.0)) L = 0.50 * std::pow(speed / 0.56, 0.577);
  const double beta = std::atof(arg(argc, argv, "--stance", "0.65").c_str());
  const double lift = std::atof(arg(argc, argv, "--lift", "0.03").c_str());
  std::vector<double> wx, wy;
  {
    std::string t = arg(argc, argv, "--trajectory", "");
    for (size_t p = 0; p < t.size();) {
      size_t q = t.find(',', p);
      if (q == std::string::npos) q = t.size();
      double x, y;
      if (std::sscanf(t.substr(p, q - p).c_str(), "%lf %lf", &x, &y) == 2) { wx.push_back(x); wy.push_back(y); }
      p = q + 1;
    }
  }
  if (wx.size() < 2 || !(speed > 0.0)) {
    std::fprintf(stderr, "limo_fire_pedestrian: --trajectory 에 점 둘 이상 · --speed > 0 이 필요\n");
    return 1;
  }
  const size_t n = wx.size();
  std::vector<double> cum(n + 1, 0.0);   // 닫힌 길 (마지막 → 처음)
  for (size_t i = 0; i < n; ++i) cum[i + 1] = cum[i] + std::hypot(wx[(i + 1) % n] - wx[i], wy[(i + 1) % n] - wy[i]);
  webots::Node* self = sv.getSelf();
  webots::Field* ftr = self->getField("translation");
  webots::Field* frot = self->getField("rotation");
  const Leg left{self->getField("leftLegAngle"), self->getField("leftLowerLegAngle"), self->getField("leftFootAngle")};
  const Leg right{self->getField("rightLegAngle"), self->getField("rightLowerLegAngle"), self->getField("rightFootAngle")};
  webots::Field* arm[7];
  for (int i = 0; i < 7; ++i) arm[i] = self->getField(kArm[i]);
  const double S = 2.0 * L, half = 0.5 * beta * S;
  const double legmax = std::hypot(kKneeX - kHipX, kKneeZ - kHipZ) + std::hypot(kAnkX - kKneeX, kAnkZ - kKneeZ);
  const double hip_z = kAnkleGround + std::sqrt(std::fmax(0.0, 0.99 * legmax * 0.99 * legmax - half * half));   // 다리를 가장 벌릴 때도 닿는 엉덩이 높이
  std::printf("limo_fire_pedestrian: 빠르기 %.2f m/s · 한 걸음 %.2f m (%.2f s) · 디딤 몫 %.2f · 발목 뜸 %.2f m · 엉덩이 %.3f m\n", speed, L, L / speed, beta, lift, hip_z);
  while (sv.step(step) != -1) {
    const double d = sv.getTime() * speed;
    const double rel = std::fmod(d, cum[n]);
    size_t i = 0;
    while (i + 1 < n && cum[i + 1] <= rel) ++i;
    const double seg = cum[i + 1] - cum[i], f = seg > 0.0 ? (rel - cum[i]) / seg : 0.0;
    const double x0 = wx[i], y0 = wy[i], x1 = wx[(i + 1) % n], y1 = wy[(i + 1) % n];
    const double head = std::atan2(y1 - y0, x1 - x0);
    const double root[3] = {x0 + f * (x1 - x0), y0 + f * (y1 - y0), hip_z - kHipZ};
    const double rot[4] = {0.0, 0.0, 1.0, head};
    ftr->setSFVec3f(root);
    frot->setSFRotation(rot);
    const double phl = std::fmod(d / S, 1.0);
    for (int side = 0; side < 2; ++side) {
      const double ph = std::fmod(phl + 0.5 * side, 1.0);
      double ax, az = kAnkleGround;   // 발목 자리 (엉덩이 아래 기준 앞 · 바닥 위)
      if (ph < beta) {
        ax = half - ph * S;   // 디딤: 발은 세계에 붙음 (엉덩이가 지나감)
      } else {
        const double s = (ph - beta) / (1.0 - beta), sm = s - std::sin(2.0 * kPi * s) / (2.0 * kPi);   // 흔듦: 매끈하게 다음 디딜 자리로
        ax = -half + sm * 2.0 * half;
        az += lift * std::sin(kPi * s);
      }
      solve_leg(side == 0 ? left : right, ax, az - hip_z);
    }
    const double k = phl * 8.0;   // 팔 · 머리: 기본 관절 표 (8 위상)
    const int k0 = (int)k % 8, k1 = (k0 + 1) % 8;
    const double r = k - std::floor(k);
    for (int j = 0; j < 7; ++j) arm[j]->setSFFloat(kArmTab[j][k0] * (1.0 - r) + kArmTab[j][k1] * r);
  }
  return 0;
}
