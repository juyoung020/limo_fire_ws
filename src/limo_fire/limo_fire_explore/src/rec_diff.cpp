// 노드 녹화 둘(.rec — 꼴 train/explore/sim/tools/low_node_rec.h)을 걸음마다 견줌: 원 녹화의 판 하나 ↔ 그 판을 rec_to_bag 으로 노드에 다시 물린 녹화.
//   rec_diff 원.rec 다시.rec [--ep N (원 녹화의 판 번호, 1 부터 · 기본 1)] [--tsv 걸음.tsv]
// 견주는 것 (같은 걸음 번호끼리, 비트로): 고유 감각(Proprio) · 라이다 빔 · 지도 자세 · 관측 깊이 'D' · 층 'L' · 낸 명령 'A' (v, ω).
// 노드 쪽 거름(자세 매끈하게 · 자기 몸 점 거르기)은 RobotEnv 에 들어간 입력을 바꾸므로 자세 · 빔 칸에 그 몫이 드러남.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "limo_fire_explore/robot_env.h"
#include "low_node_rec.h"

namespace {
struct St {
  limo_fire_explore::Proprio p{};
  std::vector<float> r, in;
  float x = 0, y = 0, th = 0;
  bool has_scan = false, has_a = false;
  std::vector<uint8_t> d, l;
  float v = 0, w = 0;
};
// 판 ep (1 부터) 의 걸음들
std::vector<St> load(const std::string& path, int ep, int* n_ep) {
  lowrec::Reader rd(path);
  std::vector<St> out;
  int cur = 0;
  for (char ch = rd.next(); ch; ch = rd.next()) {
    try {
      if (ch == 'R') {
        ++cur;
        St s;
        float xyz[3], fov;
        lowrec::Window win;
        rd.reset(xyz, &s.p, &fov, &win);
        s.x = xyz[0]; s.y = xyz[1]; s.th = xyz[2];
        if (cur == ep) out.push_back(std::move(s));
      } else if (ch == 'S') {
        St s;
        limo_fire_explore::Scan sc;
        rd.step(&s.p, &sc);
        s.r = sc.ranges; s.in = sc.intensities; s.x = sc.x; s.y = sc.y; s.th = sc.th;
        s.has_scan = true;
        if (cur == ep) out.push_back(std::move(s));
      } else if (ch == 'D') {
        std::vector<uint8_t> d((size_t)mdp::obs::DEPTH_SIZE);
        rd.depth(d.data());
        if (cur == ep && !out.empty()) out.back().d = std::move(d);
      } else if (ch == 'L') {
        std::vector<uint8_t> d(rd.layer_n());
        rd.layer(d.data());
        if (cur == ep && !out.empty()) out.back().l = std::move(d);
      } else if (ch == 'A') {
        float v, w;
        lowrec::Goal g;
        rd.act(&v, &w, &g);
        if (cur == ep && !out.empty()) { out.back().v = v; out.back().w = w; out.back().has_a = true; }
      } else {
        throw std::runtime_error(std::string("녹화 사건 종류를 모름: ") + ch);
      }
    } catch (const std::runtime_error& ex) {
      if (std::string(ex.what()) != "녹화가 짧음") throw;
      break;
    }
  }
  *n_ep = cur;
  return out;
}
bool same_vec(const std::vector<float>& a, const std::vector<float>& b) {
  return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), 4 * a.size()) == 0);
}
bool same_f(float a, float b) { return std::memcmp(&a, &b, 4) == 0; }
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "rec_diff 원.rec 다시.rec [--ep N] [--tsv 걸음.tsv]\n");
    return 2;
  }
  try {
    int ep = 1;
    std::string tsv;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--ep" && i + 1 < argc) ep = std::stoi(argv[++i]);
      else if (a == "--tsv" && i + 1 < argc) tsv = argv[++i];
      else throw std::runtime_error("모르는 인자 " + a);
    }
    int na = 0, nb = 0;
    const std::vector<St> A = load(argv[1], ep, &na), B = load(argv[2], 1, &nb);
    const size_t n = std::min(A.size(), B.size());
    long p_bad = 0, s_bad = 0, pose_bad = 0, d_px = 0, d_bad = 0, l_px = 0, l_bad = 0, d_miss = 0, a_n = 0, a_bad = 0, a_zero_a = 0, a_zero_b = 0;
    double pose_max = 0, th_max = 0, dv_max = 0, dw_max = 0;
    long first_a = -1;
    FILE* f = tsv.empty() ? nullptr : std::fopen(tsv.c_str(), "w");
    if (f) std::fprintf(f, "step\tv_rec\tw_rec\tv_node\tw_node\tpose_dm\tscan_same\tdepth_bad\n");
    for (size_t k = 0; k < n; ++k) {
      const St &a = A[k], &b = B[k];
      p_bad += std::memcmp(&a.p, &b.p, sizeof(a.p)) != 0;
      const bool ss = !a.has_scan || !b.has_scan || (same_vec(a.r, b.r) && same_vec(a.in, b.in));
      s_bad += !ss;
      const bool ps = same_f(a.x, b.x) && same_f(a.y, b.y) && same_f(a.th, b.th);
      pose_bad += !ps;
      const double dm = std::hypot((double)a.x - b.x, (double)a.y - b.y);
      pose_max = std::max(pose_max, dm);
      th_max = std::max(th_max, std::fabs(std::remainder((double)a.th - b.th, 2.0 * M_PI)));
      long db = 0;
      if (a.d.size() == b.d.size() && !a.d.empty()) {
        for (size_t i = 0; i < a.d.size(); ++i) db += a.d[i] != b.d[i];
        d_px += (long)a.d.size();
      } else if (a.d.size() != b.d.size()) ++d_miss;
      d_bad += db;
      if (a.l.size() == b.l.size()) {
        for (size_t i = 0; i < a.l.size(); ++i) l_bad += a.l[i] != b.l[i];
        l_px += (long)a.l.size();
      } else ++d_miss;
      if (a.has_a && b.has_a) {
        ++a_n;
        const bool same = same_f(a.v, b.v) && same_f(a.w, b.w);
        a_bad += !same;
        if (!same && first_a < 0) first_a = (long)k;
        dv_max = std::max(dv_max, (double)std::fabs(a.v - b.v));
        dw_max = std::max(dw_max, (double)std::fabs(a.w - b.w));
        a_zero_a += a.v == 0.f && a.w == 0.f;
        a_zero_b += b.v == 0.f && b.w == 0.f;
      }
      if (f) std::fprintf(f, "%zu\t%.4f\t%.4f\t%.4f\t%.4f\t%.4f\t%d\t%ld\n", k, a.v, a.w, b.v, b.w, dm, ss ? 1 : 0, db);
    }
    if (f) std::fclose(f);
    std::printf("걸음: 원 판 %d/%d %zu · 다시 %zu (판 %d) — 견준 %zu\n", ep, na, A.size(), B.size(), nb, n);
    std::printf("입력: 고유 감각 다름 %ld · 라이다 빔 다름 %ld · 지도 자세 다름 %ld (최대 %.4f m · %.3f°) · 관측 깊이 다른 픽셀 %ld / %ld · 층 %ld / %ld · 깊이 사건 어긋남 %ld\n",
                p_bad, s_bad, pose_bad, pose_max, th_max * 57.2958, d_bad, d_px, l_bad, l_px, d_miss);
    std::printf("명령: 다름 %ld / %ld (첫 다름 걸음 %ld · 최대 |Δv| %.3f |Δω| %.3f) · v=ω=0 걸음 원 %ld · 다시 %ld\n", a_bad, a_n, first_a, dv_max, dw_max, a_zero_a, a_zero_b);
    return 0;
  } catch (const std::exception& ex) {
    std::fprintf(stderr, "rec_diff: %s\n", ex.what());
    return 2;
  }
}
