// 클래스별 거리 재기 (object_depth.hpp) 합성 시험: 640×480, fx = fy = 500 핀홀 카메라에 깊이 영상·마스크를 만들어
// 옛 방법(마스크 픽셀 깊이의 가운데 값 = mask_depth_percentile 0.5)과 새 방법(floor_or_frame · plane)의 거리 오차를 견준다.
// 결과 숫자는 시험 출력(RecordProperty 와 stdout)에 남는다: colcon test --packages-select limo_fire_perception --event-handlers console_direct+
#include <cmath>
#include <cstdio>
#include <vector>

#include <gtest/gtest.h>

#include "limo_fire_perception/object_depth.hpp"

using limo_fire_perception::DepthMode;
using limo_fire_perception::DepthPx;
using limo_fire_perception::door_depth;
using limo_fire_perception::frame_depth;
using limo_fire_perception::parse_depth_mode;
using limo_fire_perception::percentile_of;
using limo_fire_perception::plane_depth;
using limo_fire_perception::rough_depth;
using limo_fire_perception::same_sight;

namespace
{
constexpr int W = 640, H = 480;
constexpr double F = 500.0, CX = 320.0, CY = 240.0;
// config/yolo_fire.yaml frame_band_frac · frame_percentile · frame_gap_m · frame_max_width_m 과 같게
const limo_fire_perception::FrameCfg kFrame{0.15, 0.2, 0.3, 1.2, 10, F, CX};

struct Scene
{
  std::vector<float> depth = std::vector<float>(W * H, 0.0f);   // 0 = 깊이 없음
  std::vector<uint8_t> mask = std::vector<uint8_t>(W * H, 0);
  int x0, x1, y0, y1;   // 상자
};

// 노드 scan_mask 와 같은 규칙: 상자 안 물체(id 1) 픽셀 중 유효 깊이(0.2~5 m)
std::vector<DepthPx> mask_px(const Scene & s, size_t & n_mask)
{
  std::vector<DepthPx> px;
  n_mask = 0;
  for (int y = s.y0; y <= s.y1; ++y) {
    for (int x = s.x0; x <= s.x1; ++x) {
      if (s.mask[y * W + x] != 1) {continue;}
      ++n_mask;
      const float d = s.depth[y * W + x];
      if (d >= 0.2f && d <= 5.0f) {px.push_back({static_cast<float>(x), static_cast<float>(y), d});}
    }
  }
  return px;
}

// 노드 ring_pixels 와 같은 규칙 (stride 3, 넓힘 0.5)
std::vector<DepthPx> ring_px(const Scene & s, double frac = 0.5, int st = 3)
{
  std::vector<DepthPx> r;
  const int ex = static_cast<int>(frac * (s.x1 - s.x0 + 1)), ey = static_cast<int>(frac * (s.y1 - s.y0 + 1));
  for (int y = std::max(0, s.y0 - ey); y <= std::min(H - 1, s.y1 + ey); y += st) {
    for (int x = std::max(0, s.x0 - ex); x <= std::min(W - 1, s.x1 + ex); x += st) {
      if (y >= s.y0 && y <= s.y1 && x >= s.x0 && x <= s.x1) {continue;}
      if (s.mask[y * W + x] != 0) {continue;}
      const float d = s.depth[y * W + x];
      if (d >= 0.2f && d <= 5.0f) {r.push_back({static_cast<float>(x), static_cast<float>(y), d});}
    }
  }
  return r;
}

double old_median(const std::vector<DepthPx> & px)
{
  std::vector<float> v;
  for (const auto & p : px) {v.push_back(p.d);}
  if (v.size() < 10) {return std::nan("");}   // 노드 mask_measure: 10 개 안 되면 실패
  return percentile_of(v, 0.5);
}

void report(const char * name, double truth, double old_z, double new_z)
{
  std::printf("[거리 오차] %-34s 정답 %.2f m · 옛 %s%.2f m (오차 %.2f) · 새 %.2f m (오차 %.2f)\n", name, truth,
    std::isfinite(old_z) ? "" : "없음 ", old_z, std::isfinite(old_z) ? std::fabs(old_z - truth) : NAN, new_z, std::fabs(new_z - truth));
}

// 문 장면: 벽 z = wall_z 에 문 구멍 (너비 0.9 m, 높이 2.0 m, 바닥 높이 = 카메라 아래 0.25 m).
// 마스크는 문틀(양쪽 기둥 0.06 m)까지 포함한 문 자리 전체. 구멍 안은 문 너머 방 벽 far_z (문짝은 활짝 열려 안 보임)
Scene door_scene(double wall_z, double far_z, double cam_h = 0.25)
{
  Scene s;
  const double half = 0.45 + 0.06, top = 2.0 - cam_h;   // 문틀 바깥 반너비 · 문 윗변(카메라 위)
  s.x0 = static_cast<int>(CX - half * F / wall_z);
  s.x1 = static_cast<int>(CX + half * F / wall_z);
  s.y0 = static_cast<int>(CY - top * F / wall_z);
  s.y1 = static_cast<int>(CY + cam_h * F / wall_z);
  const int fx0 = static_cast<int>(CX - 0.45 * F / wall_z), fx1 = static_cast<int>(CX + 0.45 * F / wall_z);   // 구멍 안쪽
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const bool in_box = x >= s.x0 && x <= s.x1 && y >= std::max(0, s.y0) && y <= s.y1;
      const bool hole = in_box && x > fx0 && x < fx1;
      double z = wall_z;
      if (y > s.y1) {z = cam_h * F / (y - CY);}   // 문 밑 아래는 바닥 (바닥 광선 거리)
      if (hole) {z = far_z;}
      s.depth[y * W + x] = static_cast<float>(z);
      if (in_box) {s.mask[y * W + x] = 1;}
    }
  }
  s.y0 = std::max(0, s.y0);
  return s;
}
}  // namespace

TEST(ObjectDepth, ParseModes)
{
  DepthMode m;
  ASSERT_TRUE(parse_depth_mode("default", m));
  EXPECT_EQ(m, DepthMode::kDefault);
  ASSERT_TRUE(parse_depth_mode("floor_or_frame", m));
  EXPECT_EQ(m, DepthMode::kFloorOrFrame);
  ASSERT_TRUE(parse_depth_mode("plane", m));
  EXPECT_EQ(m, DepthMode::kPlane);
  EXPECT_FALSE(parse_depth_mode("floor", m));
}

// 열린 문, 문 너머 방 벽이 4.5 m (max_depth 안): 옛 가운데 값은 문 너머로 간다
TEST(ObjectDepth, OpenDoorFrameNotBeyond)
{
  const double wall = 2.0;
  const Scene s = door_scene(wall, 4.5);
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double old_z = old_median(px);
  const double frame = frame_depth(px, s.x0, s.x1, (s.x0 + s.x1) / 2.0, kFrame, work);
  report("열린 문 (너머 4.5 m) 문틀", wall, old_z, frame);
  EXPECT_GT(std::fabs(old_z - wall), 1.0);   // 옛 방법은 문 너머
  EXPECT_NEAR(frame, wall, 0.05);
}

// 열린 문, 문 너머가 깊이 범위(5 m) 밖이면 구멍 픽셀은 빠지고 문틀만 남는다 — 옛 방법도 맞는 경우 (새 방법이 망치지 않는지)
TEST(ObjectDepth, OpenDoorBeyondRange)
{
  const double wall = 2.0;
  const Scene s = door_scene(wall, 7.0);
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double old_z = old_median(px), frame = frame_depth(px, s.x0, s.x1, (s.x0 + s.x1) / 2.0, kFrame, work);
  report("열린 문 (너머 7 m, 범위 밖) 문틀", wall, old_z, frame);
  EXPECT_NEAR(frame, wall, 0.05);
}

// 바닥 광선이 있으면 그것, 밑동이 가려져 바닥 광선이 문틀보다 멀면 문틀
TEST(ObjectDepth, DoorFloorFirst)
{
  EXPECT_DOUBLE_EQ(door_depth(true, 2.05, 2.0, 0.3, 0.15), 2.05);
  EXPECT_DOUBLE_EQ(door_depth(true, 1.6, 2.0, 0.3, 0.15), 1.6);    // 바닥 광선이 더 가까움 (문턱) — 바닥 광선
  EXPECT_DOUBLE_EQ(door_depth(true, 3.5, 2.0, 0.3, 0.15), 2.0);    // 밑동 가려짐 — 문틀
  EXPECT_DOUBLE_EQ(door_depth(false, 0.0, 2.0, 0.3, 0.15), 2.0);
  EXPECT_TRUE(std::isnan(door_depth(false, 0.0, std::nan(""), 0.3, 0.15)));
  // 합성 장면의 바닥 광선: 마스크 밑동 줄 y1 의 광선이 카메라 아래 0.25 m 바닥과 만나는 광축 거리
  const double wall = 2.5;
  const Scene s = door_scene(wall, 4.5);
  const double floor_z = 0.25 * F / (s.y1 - CY);
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double z = door_depth(true, floor_z, frame_depth(px, s.x0, s.x1, (s.x0 + s.x1) / 2.0, kFrame, work), 0.3, 0.15);
  report("열린 문 (2.5 m) 바닥 광선", wall, old_median(px), z);
  EXPECT_NEAR(z, wall, 0.05);
}

// 닫힌 문 (구멍 없음 — 문짝이 벽과 같은 깊이): 새 방법도 같은 답
TEST(ObjectDepth, ClosedDoorSame)
{
  const double wall = 3.0;
  const Scene s = door_scene(wall, wall);
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double old_z = old_median(px), frame = frame_depth(px, s.x0, s.x1, (s.x0 + s.x1) / 2.0, kFrame, work);
  report("닫힌 문 (3 m)", wall, old_z, frame);
  EXPECT_NEAR(old_z, wall, 1e-3);
  EXPECT_NEAR(frame, wall, 1e-3);
}

// 비상구 유도등: 비스듬한 벽(역깊이 평면)에 붙은 0.36 × 0.12 m 판, 빛나는 면이라 깊이가 90 % 빔 + 남은 10 % 는 반사로 0.6 m 엉뚱한 값
TEST(ObjectDepth, ExitSignPlane)
{
  Scene s;
  // 벽: 1/z = a·u + b·v + c, 판 가운데(330, 120)에서 3.0 m, 오른쪽으로 갈수록 멀어짐
  const double u0 = 330, v0 = 120, z0 = 3.0, a = -0.0004, b = 0.0;
  const double c = 1.0 / z0 - a * u0 - b * v0;
  auto wall_z = [&](int x, int y) {return 1.0 / (a * x + b * y + c);};
  s.x0 = static_cast<int>(u0 - 0.18 * F / z0);
  s.x1 = static_cast<int>(u0 + 0.18 * F / z0);
  s.y0 = static_cast<int>(v0 - 0.06 * F / z0);
  s.y1 = static_cast<int>(v0 + 0.06 * F / z0);
  int k = 0;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const bool in = x >= s.x0 && x <= s.x1 && y >= s.y0 && y <= s.y1;
      s.depth[y * W + x] = static_cast<float>(wall_z(x, y));
      if (in) {
        s.mask[y * W + x] = 1;
        s.depth[y * W + x] = (k++ % 10 == 0) ? 0.6f : 0.0f;
      }
    }
  }
  size_t n = 0;
  const auto px = mask_px(s, n);
  const auto ring = ring_px(s);
  std::vector<float> work;
  const double old_z = old_median(px);
  const double valid = static_cast<double>(px.size()) / n;
  const double u = (s.x0 + s.x1) / 2.0, v = (s.y0 + s.y1) / 2.0;
  const double z = plane_depth(old_z, valid, 0.5, ring, u, v, 50, 0.05, 30, work);
  report("유도등 (구멍 90 % · 반사 0.6 m)", wall_z(static_cast<int>(u), static_cast<int>(v)), old_z, z);
  EXPECT_GT(std::fabs(old_z - z0), 1.0);
  EXPECT_NEAR(z, wall_z(static_cast<int>(u), static_cast<int>(v)), 0.02);
}

// 유도등 깊이가 다 빔 (옛 방법: 마스크·상자 깊이 없음 → 판이 바닥에 안 서 바닥 광선도 없음 → 버려짐)
TEST(ObjectDepth, ExitSignAllHoles)
{
  Scene s;
  s.x0 = 280; s.x1 = 340; s.y0 = 100; s.y1 = 120;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const bool in = x >= s.x0 && x <= s.x1 && y >= s.y0 && y <= s.y1;
      s.depth[y * W + x] = in ? 0.0f : 2.5f;
      if (in) {s.mask[y * W + x] = 1;}
    }
  }
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double old_z = old_median(px);
  const double z = plane_depth(old_z, 0.0, 0.5, ring_px(s), 310, 110, 50, 0.05, 30, work);
  report("유도등 (깊이 전부 빔)", 2.5, old_z, z);
  EXPECT_TRUE(std::isnan(old_z));
  EXPECT_NEAR(z, 2.5, 1e-3);
}

// 유도등 깊이가 잘 나오면 (매달린 판처럼 벽에서 떨어져 있어도) 마스크 가운데 값 그대로
TEST(ObjectDepth, ExitSignValidKeepsMask)
{
  std::vector<DepthPx> ring(100, DepthPx{0, 0, 4.0f});
  std::vector<float> work;
  EXPECT_DOUBLE_EQ(plane_depth(2.0, 0.9, 0.5, ring, 0, 0, 50, 0.05, 30, work), 2.0);
}

// 비스듬한 벽(오른쪽으로 갈수록 멀어짐)의 열린 문 + 깊이 잡음(σ 0.03 m, 고정 씨앗): 정답 = 마스크 가운데 열에서 벽 평면 깊이.
// 문틈 너머는 벽에서 1.5 m 뒤 방. 두 기둥 사이를 이어야 가까운 기둥으로 끌리지 않고, 띠의 가운데 값이라 잡음의 가까운 꼬리로 치우치지 않는다
TEST(ObjectDepth, ObliqueOpenDoorNoise)
{
  Scene s;
  const double z_c = 2.5, a = -0.00025;   // 1/z = a·(x − CX) + 1/z_c
  auto wall = [&](double x) {return 1.0 / (a * (x - CX) + 1.0 / z_c);};
  s.x0 = 200; s.x1 = 440; s.y0 = 20; s.y1 = 330;
  const int fx0 = s.x0 + 18, fx1 = s.x1 - 18;   // 문틀 기둥 18 px
  uint32_t seed = 7u;
  auto noise = [&seed]() {   // 대략 정규 (균등 12 개 합)
      double t = 0;
      for (int k = 0; k < 12; ++k) {seed = seed * 1664525u + 1013904223u; t += (seed >> 8) / 16777216.0;}
      return (t - 6.0) * 0.03;
    };
  double su = 0;
  size_t nm = 0;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const bool in = x >= s.x0 && x <= s.x1 && y >= s.y0 && y <= s.y1;
      double z = wall(x);
      if (in && x > fx0 && x < fx1) {z += 1.5;}
      s.depth[y * W + x] = static_cast<float>(z + noise());
      if (in) {s.mask[y * W + x] = 1; su += x; ++nm;}
    }
  }
  const double u = su / nm, truth = wall(u);
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double old_z = old_median(px);
  const double z = frame_depth(px, s.x0, s.x1, u, kFrame, work);
  report("비스듬한 열린 문 + 잡음", truth, old_z, z);
  EXPECT_GT(std::fabs(old_z - truth), 1.0);
  EXPECT_NEAR(z, truth, 0.05);
}

// 닫힌 문(4 m) 왼쪽 기둥 띠를 1.3 m 앞 탁자 다리가 가림 (마스크가 다리까지 번짐 — 1104 녹화에서 본 꼴): 먼 쪽 기둥 값
TEST(ObjectDepth, DoorOccludedBand)
{
  const double wall = 4.0;
  Scene s = door_scene(wall, wall);
  for (int y = s.y0; y <= s.y1; ++y) {
    for (int x = s.x0; x < s.x0 + 12; ++x) {s.depth[y * W + x] = 2.7f;}
  }
  size_t n = 0;
  const auto px = mask_px(s, n);
  std::vector<float> work;
  const double old_z = old_median(px);
  const double z = frame_depth(px, s.x0, s.x1, (s.x0 + s.x1) / 2.0, kFrame, work);
  report("닫힌 문 왼쪽 기둥 가림 (다리 2.7 m)", wall, old_z, z);
  EXPECT_NEAR(z, wall, 0.01);
}

// 대략 거리: 멀리 있는 작은 불처럼 깊이 픽셀이 모자랄 때 차례로 메운다
TEST(ObjectDepth, RoughDepthFallsBackInOrder)
{
  std::vector<float> few{1.9f, 1.8f, 2.0f}, one{1.9f}, none, band(12, 2.2f), around(40, 3.0f), thin(4, 2.2f);
  EXPECT_NEAR(rough_depth(few, band, around, true, 4.0), 1.9, 1e-5);
  EXPECT_NEAR(rough_depth(one, band, around, true, 4.0), 2.2, 1e-5);
  EXPECT_NEAR(rough_depth(none, thin, around, true, 4.0), 3.0, 1e-5);
  EXPECT_NEAR(rough_depth(none, none, none, true, 4.0), 4.0, 1e-9);
  EXPECT_TRUE(std::isnan(rough_depth(none, none, none, false, 4.0)));
}

TEST(ObjectDepth, SameSightIsAboutBearing)
{
  const double b = 10.0 * M_PI / 180.0;
  EXPECT_TRUE(same_sight(0, 0, 2.0, 0.1, 3.5, 0.1, b, 2.0));     // 같은 방향, 거리만 다름
  EXPECT_FALSE(same_sight(0, 0, 2.0, 0.0, 2.0, 0.8, b, 2.0));    // 22 도 옆: 다른 불
  EXPECT_FALSE(same_sight(0, 0, 1.0, 0.0, 4.0, 0.0, b, 2.0));    // 같은 방향이지만 3 m 뒤: 다른 불
  EXPECT_TRUE(same_sight(0, 0, -2.0, 0.05, -2.5, -0.05, b, 2.0));  // ±180 도 넘김
}
