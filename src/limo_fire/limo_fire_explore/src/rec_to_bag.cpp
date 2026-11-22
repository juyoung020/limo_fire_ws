// 노드 녹화(.rec — explorer record:=, 꼴 train/explore/sim/tools/low_node_rec.h) → rosbag2: 녹화한 그 입력을 실물 노드 경로(explorer · TF · 큐 · 노드 쪽
// 거름 — 자세 매끈하게 · 오래 맞은 칸 빼기 · 자기 몸 거름 …)로 다시 돌리려고 (README "녹화를 노드로 다시 돌리기"). low_explore_replay 는 RobotEnv 만 돌린다.
//   rec_to_bag 녹화.rec 출력폴더 [--scan-topic /scan] [--lead 1.0] [--t0 100]
//   → 출력폴더/ep1, ep2 … (판마다 rosbag2 하나 — 녹화의 'R' 마다 새 판. 판은 노드를 새로 띄워 하나씩 돌린다)
// 판 하나의 걸음 k (장 하나, 시각 t_k = t0 + lead + k · dt, dt = 걸음 0.1 s — 녹화에 시각이 없어 걸음 간격으로):
//   t_k − 30 ms  /odom (Odometry: 자세 = 바퀴 속도 · 자이로 적분, twist = Proprio 바퀴 v · vy · ω) · /imu (각속도 · 가속도 · roll · pitch 로 만든 자세)
//                깊이 /camera/depth/image_raw (16UC1) · camera_info — 녹화에 원본이 없어 관측 깊이 'D' · 층 'L' 바이트에서 합성 (아래)
//   t_k − 20 ms  /tf: odom → base_link (적분 자세) · map → odom = 녹화 지도 자세 ∘ (odom → base_link)⁻¹ — 둘 다 시각 t_k.
//                노드가 장 시각으로 찾는 map → base_link 가 녹화 자세와 float 까지 같게 tf2 로 맞춰 보고 고침 (pose_smooth 를 끄면 그대로 같음)
//   t_k          /scan (LaserScan: 녹화 빔 · 세기 · 각 · time_increment · scan_time). 'R' 걸음에는 장이 녹화에 없어 다음 'S' 장을 씀 (RobotEnv 는 리셋 장을 안 씀)
//   판 앞 lead s 동안 장 없이 /odom · /imu · /tf · 깊이 (노드가 장을 받기 전에 오도메트리 · TF 를 갖게)
// 깊이 합성: camera_info 를 시뮬 깊이 내부값(DepthSpec — env.yaml depth)으로 두면 RobotEnv::depth_from_image · layer_from_image 의 다시 투영이 같은 픽셀을 고른다.
//   관측 픽셀(64 × 40 · depth_uv)과 층 픽셀(cam_lw × cam_lh · cam_uv)이 고르는 원본 픽셀에 바이트 q 의 칸 가운데 깊이(mm — depth_u8 로 다시 q 가 되는 값)를 넣고
//   나머지는 0 (구멍). q = 255 (obs_max_z 넘음)는 obs_max_z + 0.1 m. 합성한 영상을 같은 함수로 다시 바이트로 바꿔 녹화와 견줘 다른 픽셀 수를 적는다.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/buffer_core.h>
#include <tf2_msgs/msg/tf_message.hpp>

#include "limo_fire_explore/robot_env.h"
#include "low_node_rec.h"

namespace {
using limo_fire_explore::Proprio;
using limo_fire_explore::RobotEnv;
using limo_fire_explore::Scan;

struct Step {
  Proprio p;
  Scan s;
  bool has_scan = false;   // 'R' 걸음은 false (다음 장을 씀)
  float x = 0, y = 0, th = 0;
  std::vector<uint8_t> dep, lay;
};
struct Episode {
  std::vector<Step> st;
};

double yaw_of(const geometry_msgs::msg::Quaternion& q) {   // explorer_node.cpp yaw_of 와 같은 식
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
geometry_msgs::msg::Quaternion yaw_q(double th) {
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * th);
  q.w = std::cos(0.5 * th);
  return q;
}
builtin_interfaces::msg::Time stamp(double t) {
  builtin_interfaces::msg::Time s;
  s.sec = (int32_t)std::floor(t);
  s.nanosec = (uint32_t)std::llround((t - std::floor(t)) * 1e9);
  if (s.nanosec >= 1000000000u) { s.sec += 1; s.nanosec -= 1000000000u; }
  return s;
}
geometry_msgs::msg::TransformStamped tfm(const std::string& parent, const std::string& child, double t, double x, double y, double th) {
  geometry_msgs::msg::TransformStamped T;
  T.header.frame_id = parent;
  T.header.stamp = stamp(t);
  T.child_frame_id = child;
  T.transform.translation.x = x;
  T.transform.translation.y = y;
  T.transform.rotation = yaw_q(th);
  return T;
}
// 노드가 장 시각에 찾는 map → base_link (tf2 합성 그대로 — pose_smooth 끔)를 float 로
void node_pose(const geometry_msgs::msg::TransformStamped& mo, const geometry_msgs::msg::TransformStamped& ob, float* x, float* y, float* th) {
  tf2::BufferCore bc;
  bc.setTransform(mo, "rec_to_bag");
  bc.setTransform(ob, "rec_to_bag");
  const auto T = bc.lookupTransform("map", "base_link", tf2::TimePoint(std::chrono::seconds(ob.header.stamp.sec) + std::chrono::nanoseconds(ob.header.stamp.nanosec)));
  *x = (float)T.transform.translation.x;
  *y = (float)T.transform.translation.y;
  *th = (float)yaw_of(T.transform.rotation);
}
// q → 깊이 mm 표: 1 ~ 65534 mm 를 depth_u8 로 바꿔 q 마다 그 q 가 되는 mm 들의 가운데 (q = 255 는 가장 작은 mm + 100 — obs_max_z 넘는 먼 값)
std::vector<uint16_t> mm_table(const sim::DepthModel& DM) {
  std::vector<long> lo(256, -1), hi(256, -1);
  for (long m = 1; m < 65535; ++m) {
    const uint8_t q = mdp::obsgen::depth_u8(DM, (float)m * 0.001f);
    if (lo[q] < 0) lo[q] = m;
    hi[q] = m;
  }
  std::vector<uint16_t> t(256, 0);
  for (int q = 1; q < 256; ++q) {
    if (lo[q] < 0) continue;   // 이 q 는 어떤 mm 로도 안 나옴 (녹화에 나오면 아래에서 알림)
    long m = q == 255 ? std::min(hi[q], lo[q] + 100) : (lo[q] + hi[q]) / 2;
    if (mdp::obsgen::depth_u8(DM, (float)m * 0.001f) != q) m = lo[q];
    t[(size_t)q] = (uint16_t)m;
  }
  return t;
}
// 관측 · 층 픽셀 → 원본 픽셀 (RobotEnv::depth_from_image · layer_from_image 와 같은 식 — fx = D.fx … 일 때)
bool src_px(const sim::DepthSpec& D, float u, float v, int* pu, int* pv) {
  if (!sim::depth_valid(D, u, v)) return false;
  const float fx = D.fx, fy = D.fy, cx = D.cx, cy = D.cy;
  const float ru = cx + (u - D.cx) * (fx / D.fx), rv = cy + (v - D.cy) * (fy / D.fy);
  *pu = (int)std::floor(ru + 0.5f);
  *pv = (int)std::floor(rv + 0.5f);
  return *pu >= 0 && *pv >= 0 && *pu < D.w && *pv < D.h;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "rec_to_bag 녹화.rec 출력폴더 [--scan-topic /scan] [--lead 1.0] [--t0 100]\n");
    return 2;
  }
  try {
    const std::string in = argv[1], out = argv[2];
    std::string scan_topic = "/scan";
    double lead = 1.0, t0 = 100.0;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      auto nx = [&]() -> std::string { if (i + 1 >= argc) throw std::runtime_error(a + " 뒤에 값"); return argv[++i]; };
      if (a == "--scan-topic") scan_topic = nx();
      else if (a == "--lead") lead = std::stod(nx());
      else if (a == "--t0") t0 = std::stod(nx());
      else throw std::runtime_error("모르는 인자 " + a);
    }
    lowrec::Reader rd(in);
    const sim::EnvCfg& c = rd.hc.cfg;
    const double dt = (double)c.substeps * c.dt;
    // ---- 녹화 읽기 (판 · 걸음)
    std::vector<Episode> eps;
    bool cut = false;
    for (char ch = rd.next(); ch; ch = rd.next()) {
      try {
        if (ch == 'R') {
          float xyz[3], fov;
          lowrec::Window win;
          Step s;
          rd.reset(xyz, &s.p, &fov, &win);
          s.x = xyz[0]; s.y = xyz[1]; s.th = xyz[2];
          s.s.angle_min = -0.5f * fov;
          eps.emplace_back();
          eps.back().st.push_back(std::move(s));
        } else if (ch == 'S') {
          if (eps.empty()) throw std::runtime_error("'R' 앞에 'S'");
          Step s;
          rd.step(&s.p, &s.s);
          s.has_scan = true;
          s.x = s.s.x; s.y = s.s.y; s.th = s.s.th;
          eps.back().st.push_back(std::move(s));
        } else if (ch == 'D') {
          std::vector<uint8_t> d((size_t)mdp::obs::DEPTH_SIZE);
          rd.depth(d.data());
          if (!eps.empty()) eps.back().st.back().dep = std::move(d);
        } else if (ch == 'L') {
          std::vector<uint8_t> d(rd.layer_n());
          rd.layer(d.data());
          if (!eps.empty()) eps.back().st.back().lay = std::move(d);
        } else if (ch == 'A') {
          float v, w;
          lowrec::Goal g;
          rd.act(&v, &w, &g);
        } else {
          throw std::runtime_error(std::string("녹화 사건 종류를 모름: ") + ch);
        }
      } catch (const std::runtime_error& ex) {
        if (std::string(ex.what()) != "녹화가 짧음") throw;
        cut = true;
        break;
      }
    }
    if (cut || rd.truncated) std::printf("녹화 끝 사건이 잘림 — 거기까지만\n");
    RobotEnv env(rd.hc);   // 깊이 다시 투영 확인용 (같은 함수)
    const std::vector<uint16_t> mm_t = mm_table(c.depth);
    const sim::DepthModel& DM = c.depth;
    const sim::DepthSpec& D = DM.spec;
    std::filesystem::create_directories(out);
    std::printf("녹화 %s (판 %d) · 판 %zu · 걸음 %.3f s · 깊이 합성 %d × %d (fx %.3f) · 층 격자 %d × %d\n", in.c_str(), rd.version, eps.size(), dt, D.w, D.h, D.fx, c.cam_lw, c.cam_lh);
    for (size_t ei = 0; ei < eps.size(); ++ei) {
      Episode& E = eps[ei];
      if (E.st.size() > 1 && !E.st[0].has_scan) {   // 'R' 장 = 다음 장 (빔만 — 자세는 'R' 의 것)
        const Scan& n = E.st[1].s;
        Scan& s0 = E.st[0].s;
        s0.ranges = n.ranges; s0.intensities = n.intensities; s0.angle_min = n.angle_min; s0.angle_increment = n.angle_increment;
        s0.time_increment = n.time_increment; s0.scan_time = n.scan_time;
      }
      const std::string uri = out + "/ep" + std::to_string(ei + 1);
      std::filesystem::remove_all(uri);
      rosbag2_cpp::Writer wr;
      rosbag2_storage::StorageOptions so;
      so.uri = uri;
      so.storage_id = "sqlite3";
      wr.open(so);
      long n_pose_bad = 0, n_rpy_bad = 0, n_conf = 0, n_dpx = 0, n_dbad = 0, n_lpx = 0, n_lbad = 0, n_dep = 0, n_cmdz = 0;
      double ox = 0, oy = 0, oth = 0;   // odom → base_link (적분)
      std::vector<uint16_t> img((size_t)D.w * D.h);
      std::vector<int> who((size_t)D.w * D.h);
      std::vector<uint8_t> chk((size_t)mdp::obs::DEPTH_SIZE), chkl((size_t)env.layer_n());
      const double tb = t0 + lead;
      const int n_lead = (int)std::lround(lead / dt);
      auto write_sensors = [&](double t, const Step& s, double px, double py, double pth) {
        // /odom
        nav_msgs::msg::Odometry od;
        od.header.stamp = stamp(t);
        od.header.frame_id = "odom";
        od.child_frame_id = "base_link";
        od.pose.pose.position.x = px;
        od.pose.pose.position.y = py;
        od.pose.pose.orientation = yaw_q(pth);
        od.twist.twist.linear.x = s.p.wheel_v;
        od.twist.twist.linear.y = s.p.wheel_vy;
        od.twist.twist.angular.z = s.p.wheel_w;
        wr.write(od, "/odom", rclcpp::Time(od.header.stamp, RCL_ROS_TIME) - rclcpp::Duration::from_seconds(0.03));
        // /imu: roll · pitch 를 노드(getRPY → float)가 녹화 값 그대로 읽게 (안 맞으면 ulp 씩 밀어 봄)
        sensor_msgs::msg::Imu im;
        im.header.stamp = stamp(t);
        im.header.frame_id = "imu_link";
        double r = s.p.imu[5], pi = s.p.imu[6];
        tf2::Quaternion q;
        bool ok = false;
        for (int k = 0; k < 64 && !ok; ++k) {
          q.setRPY(r, pi, 0.0);
          double rr, pp, yy;
          tf2::Matrix3x3(q).getRPY(rr, pp, yy);
          const float fr = (float)rr, fp = (float)pp;
          ok = std::memcmp(&fr, &s.p.imu[5], 4) == 0 && std::memcmp(&fp, &s.p.imu[6], 4) == 0;
          if (!ok) { r += (double)s.p.imu[5] - (double)fr; pi += (double)s.p.imu[6] - (double)fp; if (k > 8) { r = std::nextafter(r, k % 2 ? 1e9 : -1e9); } }
        }
        n_rpy_bad += !ok;
        im.orientation.x = q.x(); im.orientation.y = q.y(); im.orientation.z = q.z(); im.orientation.w = q.w();
        im.angular_velocity.x = s.p.imu[3];
        im.angular_velocity.y = s.p.imu[4];
        im.angular_velocity.z = s.p.gyro_z;
        im.linear_acceleration.x = s.p.imu[0];
        im.linear_acceleration.y = s.p.imu[1];
        im.linear_acceleration.z = s.p.imu[2];
        wr.write(im, "/imu", rclcpp::Time(im.header.stamp, RCL_ROS_TIME) - rclcpp::Duration::from_seconds(0.03));
      };
      auto write_depth = [&](double t, const Step& s) {
        if (s.dep.empty()) return;
        std::fill(img.begin(), img.end(), 0);
        std::fill(who.begin(), who.end(), -1);
        auto put = [&](int pu, int pv, uint8_t q, int tag) {
          const size_t k = (size_t)pv * D.w + pu;
          const uint16_t mm = mm_t[q];
          if (q != 0 && mm == 0) throw std::runtime_error("깊이 바이트 " + std::to_string(q) + " 로 돌아오는 mm 가 없음");
          if (who[k] >= 0 && img[k] != mm) { ++n_conf; return; }   // 관측 · 층 픽셀이 같은 원본 픽셀을 다른 값으로 — 먼저 넣은 것 (관측) 그대로
          img[k] = mm;
          who[k] = tag;
        };
        for (int i = 0; i < mdp::obs::DEPTH_SIZE; ++i) {
          float u, v;
          int pu, pv;
          mdp::obsgen::depth_uv(DM, i, &u, &v);
          if (src_px(D, u, v, &pu, &pv)) put(pu, pv, s.dep[(size_t)i], 0);
        }
        for (size_t i = 0; i < s.lay.size(); ++i) {
          float u, v;
          int pu, pv;
          sim::cam_uv(c, (int)i, &u, &v);
          if (src_px(D, u, v, &pu, &pv)) put(pu, pv, s.lay[i], 1);
        }
        // 노드와 같은 함수로 다시 바이트로 — 녹화와 견줌
        env.depth_from_image(img.data(), D.w, D.h, D.w, D.fx, D.fy, D.cx, D.cy, chk.data());
        for (int i = 0; i < mdp::obs::DEPTH_SIZE; ++i) { ++n_dpx; n_dbad += chk[(size_t)i] != s.dep[(size_t)i]; }
        if (!s.lay.empty()) {
          env.layer_from_image(img.data(), D.w, D.h, D.w, D.fx, D.fy, D.cx, D.cy, chkl.data());
          for (size_t i = 0; i < s.lay.size(); ++i) { ++n_lpx; n_lbad += chkl[i] != s.lay[i]; }
        }
        ++n_dep;
        sensor_msgs::msg::Image m;
        m.header.stamp = stamp(t - 0.03);
        m.header.frame_id = "camera_depth_optical_frame";
        m.width = (uint32_t)D.w;
        m.height = (uint32_t)D.h;
        m.encoding = "16UC1";
        m.is_bigendian = 0;
        m.step = (uint32_t)(2 * D.w);
        m.data.resize((size_t)2 * D.w * D.h);
        std::memcpy(m.data.data(), img.data(), m.data.size());
        wr.write(m, "/camera/depth/image_raw", rclcpp::Time(m.header.stamp, RCL_ROS_TIME));
        sensor_msgs::msg::CameraInfo ci;
        ci.header = m.header;
        ci.width = m.width;
        ci.height = m.height;
        ci.distortion_model = "plumb_bob";
        ci.d.assign(5, 0.0);
        ci.k = {D.fx, 0.0, D.cx, 0.0, D.fy, D.cy, 0.0, 0.0, 1.0};
        ci.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        ci.p = {D.fx, 0.0, D.cx, 0.0, 0.0, D.fy, D.cy, 0.0, 0.0, 0.0, 1.0, 0.0};
        wr.write(ci, "/camera/depth/camera_info", rclcpp::Time(m.header.stamp, RCL_ROS_TIME));
      };
      auto write_tf = [&](double t, const Step& s) {
        // map → odom = 녹화 자세 P ∘ O⁻¹ (O = odom → base_link) — tf2 로 합성해 P 와 float 까지 같게
        double mth = (double)s.th - oth;
        double mx = (double)s.x - (std::cos(mth) * ox - std::sin(mth) * oy), my = (double)s.y - (std::sin(mth) * ox + std::cos(mth) * oy);
        geometry_msgs::msg::TransformStamped ob = tfm("odom", "base_link", t, ox, oy, oth), mo;
        bool ok = false;
        for (int k = 0; k < 8 && !ok; ++k) {
          mo = tfm("map", "odom", t, mx, my, mth);
          float fx, fy, fth;
          node_pose(mo, ob, &fx, &fy, &fth);
          ok = std::memcmp(&fx, &s.x, 4) == 0 && std::memcmp(&fy, &s.y, 4) == 0 && std::memcmp(&fth, &s.th, 4) == 0;
          if (!ok) { mx += (double)s.x - (double)fx; my += (double)s.y - (double)fy; mth += (double)s.th - (double)fth; }
        }
        n_pose_bad += !ok;
        tf2_msgs::msg::TFMessage m;
        m.transforms.push_back(mo);
        m.transforms.push_back(ob);
        wr.write(m, "/tf", rclcpp::Time(ob.header.stamp, RCL_ROS_TIME) - rclcpp::Duration::from_seconds(0.02));
      };
      // 판 앞: 장 없이 (첫 걸음 감각 · 자세, 속도 0)
      {
        Step s0 = E.st[0];
        s0.p.wheel_v = s0.p.wheel_vy = s0.p.wheel_w = s0.p.gyro_z = 0.f;
        for (int k = -n_lead; k < 0; ++k) {
          const double t = tb + k * dt;
          write_sensors(t, s0, 0.0, 0.0, 0.0);
          write_depth(t, E.st[0]);
          write_tf(t, E.st[0]);
        }
        n_dpx = n_dbad = n_lpx = n_lbad = n_dep = n_conf = n_pose_bad = n_rpy_bad = 0;   // 판 앞은 셈에서 뺌 (첫 걸음 것 되풀이)
      }
      for (size_t k = 0; k < E.st.size(); ++k) {
        const Step& s = E.st[k];
        const double t = tb + (double)k * dt;
        if (k > 0) {   // 오도메트리 적분 (바퀴 v · vy, 자이로 ω — EKF odom → base_link 꼴)
          ox += (s.p.wheel_v * std::cos(oth) - s.p.wheel_vy * std::sin(oth)) * dt;
          oy += (s.p.wheel_v * std::sin(oth) + s.p.wheel_vy * std::cos(oth)) * dt;
          oth += s.p.gyro_z * dt;
        }
        n_cmdz += s.p.cmd_v != 0.f || s.p.cmd_w != 0.f;
        write_sensors(t, s, ox, oy, oth);
        write_depth(t, s);
        write_tf(t, s);
        sensor_msgs::msg::LaserScan ls;
        ls.header.stamp = stamp(t);
        ls.header.frame_id = "laser_link";
        ls.angle_min = s.s.angle_min;
        ls.angle_increment = s.s.angle_increment;
        ls.angle_max = s.s.angle_min + s.s.angle_increment * (float)(s.s.ranges.empty() ? 0 : s.s.ranges.size() - 1);
        ls.time_increment = s.s.time_increment;
        ls.scan_time = s.s.scan_time;
        ls.range_min = 0.01f;   // ydlidar.yaml range_min (RobotEnv 는 안 씀)
        ls.range_max = 12.0f;
        ls.ranges.assign(s.s.ranges.begin(), s.s.ranges.end());
        ls.intensities.assign(s.s.intensities.begin(), s.s.intensities.end());
        wr.write(ls, scan_topic, rclcpp::Time(ls.header.stamp, RCL_ROS_TIME));
      }
      std::printf("판 %zu → %s: 걸음 %zu (%.1f s) · 시각 %.1f ~ %.1f s · 자세가 녹화와 float 로 다른 걸음 %ld · roll/pitch 다른 걸음 %ld · 녹화 Proprio 명령 칸 0 아닌 걸음 %ld\n",
                  ei + 1, uri.c_str(), E.st.size(), E.st.size() * dt, tb, tb + (E.st.size() - 1) * dt, n_pose_bad, n_rpy_bad, n_cmdz);
      std::printf("  깊이 합성 %ld 장: 다시 바꾼 관측 바이트가 녹화와 다른 픽셀 %ld / %ld · 층 %ld / %ld · 관측·층 픽셀이 같은 원본 픽셀에 다른 값 %ld\n", n_dep, n_dbad, n_dpx, n_lbad,
                  n_lpx, n_conf);
    }
    return 0;
  } catch (const std::exception& ex) {
    std::fprintf(stderr, "rec_to_bag: %s\n", ex.what());
    return 2;
  }
}
