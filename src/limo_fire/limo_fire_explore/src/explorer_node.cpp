// 합친 탐사 실물 노드 /explore/explorer (limo_fire_explore/README "합친 탐사 — explorer"): 위층 판단 모델이 로봇 자기 지도에서 목표를 고르고, 아래층 규칙 추종기
// (로봇 지도 A* plan_ref + path_step_* 추종기 — RobotEnv::low_act 계층형 가지)가 몬다. 2026-11-16 아래층 강화학습을 그만둠 (archive/rl/README.md).
// /scan 한 장 = 시뮬 걸음 하나(0.1 s). 시뮬 low_explore_check --upper decider 와 같은 코드·같은 값 (판단 모델이 못 답할 때 대신 고르는 규칙은 --upper cand):
//   관측·지도·판 끝      RobotEnv 합친 탐사 모드 (sim 헤더 그대로 — env_ref.cpp step_env + low_prepare_env, combine_run 설정)
//   위층 결정·목표 넘기기  scripts/low_explore_ctl.h (combine_run 의 환경 하나 몫을 옮긴 것, 규칙 가지)
// 걸음 차례 (장 k): step(감각, 장 k) → 판 끝·닿음 → 위층 걸음 뒤 → 깊이 → [결정 차례면 위층 결정 → set_cmd] → set_slot · low_prepare → low_act → 명령
// 명령을 0 으로 만드는 멈춤 조건:
//   꺼짐(enable false · 처음) · 리모컨이 오토가 아님(/rc_state buttons[rc_button] ≠ rc_auto_value, 또는 rc_timeout 넘게 안 옴 — 꺼짐으로 바뀜, 다시 오토가 돼도
//   enable true 를 따로 불러야 감) · 입력 끊김(라이다·TF·오도메트리 input_timeout 넘게 — 0, 돌아오면 이어 감) · 닿음(시뮬 contact.h sense_step 정의 —
//   멈추고 꺼짐, contact_resume_s > 0 이면 그만큼 뒤 저절로 켬) · 끝(지도 닫힘 + 진척 없음 10 s · 진척 없음 · 시간 — 시뮬 판 끝 규칙).
// 위층 목표가 없는 걸음(판 시작·프론티어 없음)은 시뮬과 같게 규칙 추종기의 제자리 회전.
// dry_run:=true (기본): /cmd_vel 발행자를 아예 안 만들고 같은 명령을 cmd_debug 에만.
// 컴포넌트: app.launch.xml 이 인식(object_detector · object_map)과 한 프로세스 · 한 스레드 실행기에 올린다 (docs/runtime_io.md).
//   늦게 뜬 쪽도 받아야 하는 토픽(transient_local)만 프로세스 안 전달을 끔.
// 지시 "○○ 로 가": /explore/goal 글 하나 (빈 글 = 지움), 진행은 /explore/goal_status.
//   판단 모델을 쓰면(decider true) 탐지기 클래스를 물어(class_ask.h) 힌트로 위층이 고름. 안 쓰면(기본) 규칙(object_pick.h — 물체 이름 · 클래스 낱말 → 가장 가까운
//   그 물체)으로 물체를 골라 그 앞 설 자리를 주행 목표 서버로 감 — 탐사가 꺼져 있거나 끝났어도 바로 감, 도착하면 멈춤.
// 주행 목표 서버 (NavigateToPose, 기본 /explore/navigate_to_pose — README "주행 목표 서버"): 임무 BT 순찰·click_patrol 이 Nav2 대신 이 아래층
//   (A* + 지역 계획기 + 깊이 층 + 닿음 감지 + 막힘 처리)으로 목표까지 가게 함. 목표가 오면 위층(탐사)은 쉬고 상태는 navigating, 끝나면 idle.
//   저장 지도(/map)를 로봇 지도의 모르는 칸에 채워(RobotEnv::prime_map) 아직 안 본 곳까지 경로를 짬. 초음파 메아리는 깊이 열 점에 덧붙여 비켜 가기·멈춤에 씀.
// debug:=false 면 RViz 용 표시 토픽(candidates · candidates_text · decider_image · goal_marker)과 cmd_debug(dry run 이 아닐 때)를 안 만든다.
// 위층: 로봇 안 llama-server 판단 모델 (scripts/low_decider.h — 사건 때 비동기 요청, 기다리는 동안 지금 목표로 몰고, 답이 오면 바꿈). 후보는 scripts/cand_view.h,
//   답이 없거나 잇따라 틀리면 규칙(Ctl::cand_pick — 후보 0 번, 지금 목표 붙듦)이 대신. candidates 에 후보 그림 (결정마다).
//   fuel · slot0 · cand 기준선 위층은 시뮬 도구(low_explore_check · combine_run)에만 남음 (2026-11-18 노드에서 뺌).
//   지시(instruction)가 있으면 물체 지도의 물체 · 보이는 사람도 후보 — 물체로 가기(scripts/task_sup.h) · 사람 따라가기(scripts/obj_follow.h)는 노드가 목표를 쥠.
#include <chrono>
#include <array>
#include <deque>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <limo_fire_perception/shared_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <png.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rviz_2d_overlay_msgs/msg/overlay_text.hpp>

#include "limo_fire_explore/class_ask.h"
#include "limo_fire_explore/object_pick.h"
#include "limo_fire_explore/decider_client.h"
#include "limo_fire_explore/rc_watch.h"
#include "limo_fire_explore/robot_env.h"
#include "limo_fire_explore/scan_self.h"
#include "cam_floor.h"
#include "low_decider.h"
#include "low_explore_ctl.h"
#include "low_node_rec.h"
#include "obj_follow.h"
#include "task_sup.h"

namespace limo_fire_explore {

class ExplorerNode : public rclcpp::Node {
 public:
  explicit ExplorerNode(const rclcpp::NodeOptions& options) : Node("explorer", options) {
    env_yaml_ = declare_parameter<std::string>("env_yaml", LIMO_FIRE_EXPLORE_ENV_YAML);
    dry_run_ = declare_parameter<bool>("dry_run", true);
    enabled_ = declare_parameter<bool>("enabled", false);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    // 자세 매끈하게 (8 차 — try_scans): map → odom 보정을 초당 pose_smooth_mps · pose_smooth_dps 까지만 따라감, pose_smooth_snap_m · _deg 넘게 벌어지면 바로 맞춤
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    pose_smooth_ = declare_parameter<bool>("pose_smooth", true);
    pose_rate_mps_ = declare_parameter<double>("pose_smooth_mps", 0.05);
    pose_rate_rps_ = declare_parameter<double>("pose_smooth_dps", 1.0) * M_PI / 180.0;
    pose_snap_m_ = declare_parameter<double>("pose_smooth_snap_m", 1.0);
    pose_local_r_m_ = declare_parameter<double>("pose_local_r_m", 3.0);   // 지도 보정이 바뀔 때 깊이 층 표시를 옮겨 그리는 로봇 둘레 (m, 0 = 안 옮김)
    pose_snap_rad_ = declare_parameter<double>("pose_smooth_snap_deg", 45.0) * M_PI / 180.0;
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.2);
    scan_queue_max_ = (int)declare_parameter<int>("scan_queue_max", 3);   // TF 를 기다리는 장 줄 길이 상한 (넘으면 오래된 장을 버림)
    depth_timeout_ = declare_parameter<double>("depth_timeout", 0.5);
    input_timeout_ = declare_parameter<double>("input_timeout", 0.3);
    rc_timeout_ = declare_parameter<double>("rc_timeout", 0.5);
    rc_button_ = (int)declare_parameter<int>("rc_button", 1);
    rc_auto_ = (int)declare_parameter<int>("rc_auto_value", 2);
    require_rc_ = declare_parameter<bool>("require_rc", true);
    rc_resub_s_ = declare_parameter<double>("rc_resubscribe_s", 2.0);   // 발행자가 있는데 이만큼 못 받으면 /rc_state 구독을 새로 만듦 (rc_watch.h)
    contact_resume_s_ = declare_parameter<double>("contact_resume_s", 0.0);
    max_speed_ = declare_parameter<double>("max_speed", -1.0);
    record_ = declare_parameter<std::string>("record", "");
    debug_ = declare_parameter<bool>("debug", false);   // RViz 표시 토픽 (끄면 안 만듦 — 판단·명령은 같음)
    {   // 지시 → 클래스: 판단 모델이 탐지기 클래스 목록(인식 설정 class_names) 중에서 고름 (class_ask.h)
      const auto files = declare_parameter<std::vector<std::string>>("class_files", std::vector<std::string>{"yolo_coco.yaml"});
      try {
        cls_ask_ = ClassAsk(load_class_files(files, ament_index_cpp::get_package_share_directory("limo_fire_perception") + "/config"));
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "class_files 를 못 읽음 (%s) — 지시 클래스 없이 (물체 후보 칸 빔)", e.what());
      }
      RCLCPP_INFO(get_logger(), "지시 클래스: 판단 모델이 %zu 클래스 중에서 고름", cls_ask_.classes().size());
      // 판단 모델 없이 "○○ 로 가" (object_pick.h): 클래스 낱말 · 설 자리 (저장 지도 object_goto 와 같은 값 — explorer.yaml /explore/**)
      goal_words_ = limo_fire_explore::parse_class_words(declare_parameter<std::vector<std::string>>("goal_class_words", std::vector<std::string>{}));
      stand_.stand_dist = declare_parameter<double>("stand_dist", stand_.stand_dist);
      stand_.stand_band = declare_parameter<double>("stand_band", stand_.stand_band);
      stand_.robot_radius = declare_parameter<double>("robot_radius", stand_.robot_radius);
      stand_.occupied = (int)declare_parameter<int>("occupied_threshold", stand_.occupied);
    }
    const bool camera_layer = declare_parameter<bool>("camera_layer", true);
    {   // 라이다 자기 몸 점 거르기 (include/limo_fire_explore/scan_self.h — 몸 안 점은 늘, 켤 때 몸 곁 띠 점은 외워 판 끝까지). 값 근거는 config/explorer.yaml
      ScanSelfCfg k;
      k.on = declare_parameter<bool>("scan_self", true);
      k.zone = (float)declare_parameter<double>("scan_self_zone_m", k.zone);
      k.tol = (float)declare_parameter<double>("scan_self_tol_m", k.tol);
      k.max_extent = (float)declare_parameter<double>("scan_self_max_m", k.max_extent);
      k.cal_s = (float)declare_parameter<double>("scan_self_cal_s", k.cal_s);
      k.still_rad = (float)(declare_parameter<double>("scan_self_still_deg", k.still_rad * 57.2958) / 57.2958);
      k.still_m = (float)declare_parameter<double>("scan_self_still_m", k.still_m);
      scan_self_ = ScanSelf(k);
    }
    // 깊이 카메라 숙임 점검 (sim/include/cam_floor.h): 바닥 면으로 잰 숙임이 env.yaml body.camera_pitch 와 이만큼(°) 넘게 다르면 알림 (0 = 끔).
    // 더 숙였으면 먼 바닥이 깊이 층에 장애물로 찍혀 후보가 사라지고 제자리에서 돌다 '대충 다 앎' 으로 끝난다 (2026-11-20 실물 — README "깊이 카메라 숙임")
    pitch_check_deg_ = declare_parameter<double>("camera_pitch_check_deg", 1.0);
    pitch_check_s_ = declare_parameter<double>("camera_pitch_check_s", 5.0);   // 이 간격(s)마다 모은 바닥 점으로 맞춤 (점은 1 s 마다 마지막 깊이 영상 한 장)
    const std::string scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const std::string imu_topic = declare_parameter<std::string>("imu_topic", "/imu");
    const std::string depth_topic = declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    const std::string info_topic = declare_parameter<std::string>("depth_info_topic", "/camera/depth/camera_info");
    const std::string cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const std::string rc_topic = declare_parameter<std::string>("rc_topic", "/rc_state");
    // 닿음 정의 (학습 run.json con_cfg 와 같게 — 시뮬 env_cfg.cpp SIM_CON_* 기본값 위에 덮음. 음수 = env.yaml·환경변수 그대로)
    const int con_mask = (int)declare_parameter<int>("con_mask", -1);
    const int con_stall = (int)declare_parameter<int>("con_stall", -1);
    const double con_acc = declare_parameter<double>("con_acc", -1.0);
    // 위층 판단 모델 (scripts/low_decider.h). 사건 때만 물음 (event: 목표에 다가감 · 실패 · 후보 크게 바뀜 · 최대 간격), 지도 사진 + 후보 글
    // false: 판단 모델을 안 씀 — 요청(지도 그림 포함)을 안 만들고 decider_image 도 안 냄, 위층은 늘 규칙(Ctl::cand_pick — 시뮬 low_explore_check --upper cand 와 같은 길).
    // 지시(/explore/goal)는 판단 모델이 있어야 해서 받지 않음
    use_dec_ = declare_parameter<bool>("decider", true);
    const std::string dec_url = declare_parameter<std::string>("decider_url", "http://127.0.0.1:8171");
    const double dec_timeout = declare_parameter<double>("decider_timeout", 8.0);
    lxd::Params dp;
    dp.px = (int)declare_parameter<int>("decider_px", dp.px);   // 기본은 scripts/low_decider.h Params (시뮬·라벨과 같은 값)
    dp.compact = declare_parameter<bool>("decider_compact", dp.compact);   // 짧은 꼴 (미세조정 v1 꼴 · 로봇 약 2 s)
    dp.fmt = (int)declare_parameter<int>("decider_fmt", dp.fmt);           // 요청 꼴 1 = state JSON 객체 (v1) · 2 = state 글 하나 (짧은 표 — 토큰 적고 앞부분 캐시)
    dp.stop_cand = declare_parameter<bool>("decider_stop_cand", dp.stop_cand);   // 지시가 있을 때 멈춤 후보 (고르면 멈춤)
    dp.input = dec::kBoth;
    dp.match_r = (float)declare_parameter<double>("decider_match_r", 1.5);
    dp.hint = declare_parameter<bool>("decider_hint", true);          // 글의 "Rules of thumb"
    dp.mem_image = declare_parameter<bool>("decider_mem_image", true);   // 지도 사진에 지나온 길 · 지난 목표
    dp.image = declare_parameter<std::string>("decider_image", "A") == "B" ? 1 : 0;
    dp.max_cands = (int)declare_parameter<int>("decider_max_cands", dp.max_cands);   // 요청에 넣는 후보 수 상한 (0 = 다)
    dp.log_k = (int)declare_parameter<int>("decider_log_k", dp.log_k);   // 결정 기록 최근 K 개 (글 + 지도 번호), 0 = 끔
    // 녹화 다시 돌리기 (rec_to_bag — README "녹화를 노드로 다시 돌리기"): 비우지 않으면 env.yaml 대신 그 녹화 머리의 설정(EnvHostCfg)으로 — 그때 노드와 같은 값.
    // 아래 파라미터 덮어쓰기(camera_* · con_*)는 그 위에 그대로 (녹화 값을 지키려면 con_* 를 −1 로)
    const std::string env_rec = declare_parameter<std::string>("env_rec", "");
    if (env_rec.empty()) hc_ = sim::load_env_cfg(env_yaml_);
    else {
      hc_ = lowrec::Reader(env_rec).hc;
      RCLCPP_WARN(get_logger(), "설정을 녹화 머리에서 읽음: %s (env.yaml 안 씀)", env_rec.c_str());
    }
    {   // 깊이 카메라 자리 덮어쓰기 (시뮬 Webots 처럼 실물과 장착이 다를 때만 — 비면 env.yaml body.camera_mount · camera_pitch 그대로)
      const auto cm = declare_parameter<std::vector<double>>("camera_mount", std::vector<double>{});
      const double cp = declare_parameter<double>("camera_pitch", std::numeric_limits<double>::quiet_NaN());
      if (cm.size() == 3) { hc_.cfg.cam_x = (float)cm[0]; hc_.cfg.cam_y = (float)cm[1]; hc_.cfg.cam_z = (float)cm[2]; }
      if (std::isfinite(cp)) { hc_.cfg.cam_cp = (float)std::cos(cp); hc_.cfg.cam_sp = (float)std::sin(cp); }
      if (cm.size() == 3 || std::isfinite(cp))
        RCLCPP_WARN(get_logger(), "깊이 카메라 자리를 파라미터로 덮음: (%.3f, %.3f, %.3f) · 숙임 %.3f rad", hc_.cfg.cam_x, hc_.cfg.cam_y, hc_.cfg.cam_z,
                    std::atan2(hc_.cfg.cam_sp, hc_.cfg.cam_cp));
    }
    if (!camera_layer) hc_.cfg.cam_on = 0;
    if (con_mask >= 0) hc_.cfg.con_mask = con_mask;
    if (con_stall >= 0) hc_.cfg.con_stall = con_stall;
    if (con_acc >= 0.0) hc_.cfg.con_acc = (float)con_acc;
    if (dry_run_ && (hc_.cfg.con_mask & sim::kConStall)) {   // dry run: 명령이 안 나가 로봇이 안 움직이므로 "명령은 가라는데 바퀴가 섬"(멈춤 신호)은 늘 참 — 빼고 셈
      hc_.cfg.con_mask &= ~sim::kConStall;
      RCLCPP_WARN(get_logger(), "dry run: 닿음 신호에서 멈춤(명령 대비 바퀴 정지)을 뺌 — 명령이 실제로 안 나가서");
    }
    env_ = std::make_unique<RobotEnv>(hc_);   // 아래층 + 합친 탐사 모드
    const sim::EnvCfg& c = env_->cfg();
    if (!(max_speed_ > 0.0)) max_speed_ = c.act_v_fwd;   // 기본 = 시뮬 한도 (자르지 않음)
    lp_ = lxc::Params::from_cfg(c);
    lp_.use_cand = true;    // 위층 후보 scripts/cand_view.h (판단 모델 후보 · 대신 고르는 규칙은 그 0 번) — low_explore_check --upper decider|cand
    lp_.use_fuel = false;
    // 걸음마다 관측에서 쓰는 것만 (RobotEnv::set_obs): 계층형 후보 8 칸은 노드가 안 씀 (low_explore_check --node-obs 가 같은 설정으로 비교).
    // 걸음 사이 프론티어 칸 판정 기억은 RobotEnv 기본 켬 (값 같음 — low_explore_check --fc-check 가 처음부터 다시 센 값과 견줌)
    env_->set_obs(false);
    ctl_ = std::make_unique<lxc::Ctl>(lp_);
    {
      dp.mode = 1;   // event (scripts/low_decider.h — periodic 은 시뮬 비교에서 덮음이 같고 요청만 많아 실물에서 안 씀)
      dp.hold_extra = (int)declare_parameter<int>("decider_hold_extra", dp.hold_extra);      // 목표가 죽었는데 답이 오는 중이면 (지연 어림 + 이것) 걸음까지 기다림 (−1 = 바로 규칙)
      dp.ask_lead_s = (float)declare_parameter<double>("decider_ask_lead_s", dp.ask_lead_s);  // event: 남은 시간 ≤ 답 지연 + 이것 (s) 이면 미리 물음 (−1 = 끔)
      dp.obj_max = (int)declare_parameter<int>("decider_obj_max", dp.obj_max);              // 물체 후보 칸 (따라가기 포함, 합쳐 decider_max_cands)
      dp.obj_always = declare_parameter<bool>("decider_obj_always", dp.obj_always);          // 지시 없어도 물체 후보 (끄면 지시 없는 탐사 요청이 예전과 바이트 같음)
      dp.vis_s = (float)declare_parameter<double>("decider_vis_s", dp.vis_s);               // 이 안에 본 물체 = 지금 보임
      dp.front_max_instr = (int)declare_parameter<int>("decider_front_max_instr", dp.front_max_instr);   // 지시 있을 때 프론티어 칸 상한 (0 = 예전)
      dp.obj_fill = declare_parameter<bool>("decider_obj_fill", dp.obj_fill);               // 이름 물체 칸을 클래스 안 맞는 가까운 물체로도 채움
      dp.timeout_steps = std::max(1, (int)std::lround(dec_timeout / dt()));
      dec_up_ = std::make_unique<lxd::Upper>(dp);
      dec_obj_always_ = dp.obj_always;
      {   // 사람 따라가기 (scripts/obj_follow.h — 판단 모델이 kind follow 후보를 고르면)
        ofl::Params fp;
        fp.dist = (float)declare_parameter<double>("follow_dist", fp.dist);
        fp.stop = (float)declare_parameter<double>("follow_stop", fp.stop);
        fp.hyst = (float)declare_parameter<double>("follow_hyst", fp.hyst);
        fp.replan_s = (float)declare_parameter<double>("follow_replan_s", fp.replan_s);
        fp.gate = (float)declare_parameter<double>("follow_gate", fp.gate);
        fp.gate_v = (float)declare_parameter<double>("follow_gate_v", fp.gate_v);
        fp.lost_s = (float)declare_parameter<double>("follow_lost_s", fp.lost_s);
        fp.search_s = (float)declare_parameter<double>("follow_search_s", fp.search_s);
        fp.search_w = (float)declare_parameter<double>("follow_search_w", fp.search_w);
        fp.v_max = (float)declare_parameter<double>("follow_max_speed", fp.v_max);
        fp.reask_m = (float)declare_parameter<double>("follow_reask_m", fp.reask_m);
        fp.clear = (float)declare_parameter<double>("follow_clear", fp.clear);
        follower_ = ofl::Follower(fp);
        follow_classes_ = declare_parameter<std::vector<std::string>>("follow_classes", std::vector<std::string>{"person"});
      }
      dec_vis_s_ = dp.vis_s;
      dec_cli_ = std::make_unique<DeciderClient>(dec_url, (int)std::lround(dec_timeout * 1000.0));
      cls_cli_ = std::make_unique<DeciderClient>(dec_url, (int)std::lround(dec_timeout * 1000.0));
      if (use_dec_)
        RCLCPP_INFO(get_logger(), "위층 판단 모델 %s · 사건 때 물음 · 후보 최대 %d · 한도 %.1f s — 기다리는 동안 지금 목표로, 목표가 죽으면 답을 기다리고 답이 잇따라 틀리면 규칙이 대신",
                    dec_url.c_str(), dp.max_cands, dp.timeout_steps * dt());
      else
        RCLCPP_INFO(get_logger(), "위층 판단 모델 끔 (decider: false) — 규칙이 후보 0 번을 고름 (판단 모델 요청 · decider_image 없음 · 지시는 규칙으로 물체 앞까지)");
    }
    RCLCPP_INFO(get_logger(),
                "아래층 규칙 추종기 (A* + path_step) · 위층 %s · 결정 %d 걸음 · 피하기 %.2f m %.0f s · 닿음 마스크 %d "
                "멈춤 %d 걸음 가속 %.1f m/s² · 최고 속도 %.2f m/s%s — %s",
                use_dec_ ? "판단 모델" : "규칙", lp_.decide_steps,
                lp_.bl_r, lp_.bl_steps * dt(), c.con_mask, c.con_stall, c.con_acc, max_speed_, max_speed_ < c.act_v_fwd ? " (시뮬 한도보다 낮춤)" : "",
                dry_run_ ? "dry run: /cmd_vel 안 냄, /explore/cmd_debug 에만" : "실제 주행: /cmd_vel 냄");
    if (!record_.empty()) rec_ = std::make_unique<lowrec::Writer>(record_, hc_);

    tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    // 스레드 없이 이 노드의 실행기에서 받음 (노드 = 한 스레드). TF 는 다른 프로세스에서 오고 /tf_static 은 transient_local 이라 프로세스 안 전달을 끔 (object_map 과 같음)
    rclcpp::SubscriptionOptions tf_opt = tf2_ros::detail::get_default_transform_listener_sub_options<>();
    rclcpp::SubscriptionOptions tf_static_opt = tf2_ros::detail::get_default_transform_listener_static_sub_options<>();
    tf_opt.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    tf_static_opt.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    tf_lis_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_, this, false, tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(), tf_opt, tf_static_opt);
    const auto sensor = rclcpp::SensorDataQoS();
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, sensor, [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { on_scan(m); });
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      odom_ = m;
      odom_t_ = now();
    });
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic, 50, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { imu_ = m; });
    // 깊이: 같은 프로세스의 물체 지도(object_map)와 구독 하나를 나눠 씀 — 역직렬화 한 번, 같은 포인터 (limo_fire_perception/shared_image.hpp, SensorDataQoS)
    sub_depth_ = limo_fire_perception::SharedImageSubscription::create(this, depth_topic, [this](const sensor_msgs::msg::Image::ConstSharedPtr & m) { depth_ = m; });
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(info_topic, sensor, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { info_ = m; });
    rc_topic_ = rc_topic;
    subscribe_rc();
    // 늦게 뜬 RViz·BT 도 마지막 값을 받게 transient_local 인 것: 프로세스 안 전달은 volatile 만 되므로 이것들만 끔 (밖으로만 나가는 토픽)
    rclcpp::PublisherOptions latched;
    latched.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto tl = rclcpp::QoS(1).transient_local();
    if (!dry_run_) pub_cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);   // dry run 이면 발행자를 아예 안 만듦
    if (dry_run_ || debug_) pub_cmd_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_debug", 10);   // dry run 에서 명령을 보는 곳
    pub_status_ = create_publisher<std_msgs::msg::String>("status", 10);
    pub_state_ = create_publisher<std_msgs::msg::String>("state", tl, latched);
    pub_done_ = create_publisher<std_msgs::msg::Bool>("done", tl, latched);
    if (debug_) {
      pub_goal_ = create_publisher<visualization_msgs::msg::MarkerArray>("goal_marker", 10);
      pub_cand_ = create_publisher<visualization_msgs::msg::MarkerArray>("candidates", 10);
      // 판단 모델에 보낸 지도 그림 (보기만) — 판단 모델을 쓸 때만, 그리고 서버가 한 번이라도 답한 뒤부터 냄 (서버가 없으면 쓸모없는 그림을 안 띄움)
      if (use_dec_) pub_dec_img_ = create_publisher<sensor_msgs::msg::Image>("decider_image", tl, latched);
      pub_cand_txt_ = create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>("candidates_text", tl, latched);
    }
    // 지시 글 /explore/goal (판단 모델 글에 넣음) · 판단 모델이 물체 후보를 고르면 그 설 자리로 가기
    rerun_idle_max_s_ = declare_parameter<double>("rerun_idle_max_s", 3.0);   // 다시 켠 판에서 갈 곳이 이만큼 안 생기면 끝 (s)
    goto_resume_ = declare_parameter<bool>("goto_resume", false);   // 도착하면 멈춤 (true = 탐사 이어 감)
    {   // 지시 일 감독 (scripts/task_sup.h — 시뮬 low_explore_check 와 같은 코드): 설 자리로 가기 · 바라보기 · 못 가면 실패 · 지시 시간 한도
      tsk::Params tp;
      tp.arrive_m = (float)declare_parameter<double>("goto_arrive_m", tp.arrive_m);
      tp.arrive_far_m = (float)declare_parameter<double>("goto_arrive_far_m", tp.arrive_far_m);
      tp.face_tol = (float)declare_parameter<double>("goto_face_tol", tp.face_tol);
      tp.face_timeout_s = (float)declare_parameter<double>("goto_face_timeout_s", tp.face_timeout_s);
      tp.stall_s = (float)declare_parameter<double>("goto_stall_s", tp.stall_s);
      tp.stall_m = (float)declare_parameter<double>("goto_stall_m", tp.stall_m);
      tp.nopath_s = (float)declare_parameter<double>("goto_nopath_s", tp.nopath_s);
      tp.max_fail = (int)declare_parameter<int>("goto_max_fail", tp.max_fail);
      tp.fail_ttl_s = (float)declare_parameter<double>("goto_fail_ttl_s", tp.fail_ttl_s);
      tp.instr_limit_s = (float)declare_parameter<double>("instruction_limit_s", tp.instr_limit_s);
      goto_ = tsk::Goto(tp);
      fails_ = tsk::Fails(tp);
      instr_ = tsk::Instr(tp);
    }
    pub_goal_status_ = create_publisher<std_msgs::msg::String>("goal_status", tl, latched);
    // 계획 지도 · 경로 · 궤적 · 발자국 (통합 뷰어 limo_fire.rviz "우리 회피·탐사"): 지역 계획기 · A* 가 실제로 쓰는 막힘을 층별 값으로 —
    // 100 라이다 지도 막힘 · 99 약한 막힘(3 m 안 맞음 > 지나감) · 90 깊이 낮은 층(라이다 면 아래 — 낮은 물체·전선) · 70 깊이 높은 층(라이다 면 위 — 매달린 것) ·
    // 50 깊이 층(라이다 면 높이 포함) · 30 사람 예측 칸(지평 동안 예측 중심 둘레) · 0 빈 칸 · −1 모름. 로봇 둘레 viz_range_m 만, viz_period_s 마다 (Jetson 부하 — 기본 0.5 s)
    viz_on_ = declare_parameter<bool>("viz", true);
    viz_period_s_ = declare_parameter<double>("viz_period_s", 0.5);
    viz_range_m_ = declare_parameter<double>("viz_range_m", 4.0);
    if (viz_on_) {
      pub_plan_map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("plan_map", 1);
      pub_plan_path_ = create_publisher<nav_msgs::msg::Path>("plan_path", 1);
      pub_lp_traj_ = create_publisher<nav_msgs::msg::Path>("lp_traj", 1);
      pub_people_ = create_publisher<visualization_msgs::msg::MarkerArray>("people", 1);   // 사람 추적 · 예측 (8 차)
      pub_footprint_ = create_publisher<geometry_msgs::msg::PolygonStamped>("footprint", 1);
    }
    env_->set_lp_viz(true);   // 고른 궤적 (보기용)
    obj_stale_s_ = declare_parameter<double>("decider_obj_stale_s", 600.0);   // 이보다 오래 안 본 물체는 물체 후보에서 뺌 (s)
    sub_goal_ = create_subscription<std_msgs::msg::String>("goal", 10, [this](std_msgs::msg::String::ConstSharedPtr m) { on_goal(m->data); });
    // 물체 지도 (limo_fire_perception object_map): 지시가 있을 때 판단 모델 글에 아는 물체를 넣음.
    // 임무 BT 도 transient_local 로 받아 발행이 transient_local 이므로 프로세스 안 전달을 끔 (작은 글, 10 Hz)
    rclcpp::SubscriptionOptions latched_sub;
    latched_sub.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    sub_objects_ = create_subscription<vision_msgs::msg::Detection3DArray>("/perception/objects", tl,
      [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr m) { objects_ = m; }, latched_sub);
    srv_enable_ = create_service<std_srvs::srv::SetBool>("enable", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> q,
                                                                             std::shared_ptr<std_srvs::srv::SetBool::Response> r) { on_enable(q->data, r.get()); });
    {   // 주행 목표 서버 (NavigateToPose) — 끝 판정은 scripts/task_sup.h Goto (물체로 가기와 같은 코드), 값은 Nav2 goal checker 꼴
      tsk::Params np;
      np.arrive_m = (float)declare_parameter<double>("nav_arrive_m", 0.25);          // 목표 xy 허용 (Nav2 xy_goal_tolerance 와 같게)
      np.arrive_far_m = (float)declare_parameter<double>("nav_arrive_far_m", 0.5);   // 목표 칸이 막혀 경로가 그 앞에서 끝나면 이 안을 도착으로
      np.face_tol = (float)declare_parameter<double>("nav_yaw_tol", 0.25);           // 도착 뒤 목표 방향 허용 (rad — Nav2 yaw_goal_tolerance)
      np.face_timeout_s = (float)declare_parameter<double>("nav_face_timeout_s", 5.0);
      // 진척: 목표까지 직선 거리가 아니라 움직인 거리로 (Nav2 SimpleProgressChecker 꼴) — 장애물을 돌아가느라 목표에서 멀어져도 못 감이 아님.
      // task_sup Goto 의 "다가가지 못함" 판정은 끔 (stall_s 아주 큼)
      np.stall_s = 1e9f;
      nav_prog_m_ = declare_parameter<double>("nav_progress_m", 0.5);   // 이 거리만큼 움직이면 진척 (m — nav2_params progress_checker required_movement_radius)
      nav_prog_s_ = declare_parameter<double>("nav_progress_s", 15.0);  // 이 동안 진척이 없으면 못 감 (s — Nav2 movement_time_allowance 10 s 보다 길게: 막힘 처리·물러나기 시간)
      nav_timeout_s_ = declare_parameter<double>("nav_timeout_s", 0.0); // 목표 하나 시간 한도 (s, 0 = 없음 — 부르는 쪽(BT)이 정함)
      np.nopath_s = (float)declare_parameter<double>("nav_nopath_s", 5.0);           // 경로 없음이 이만큼 이어지면 못 감
      // 받아들이는 띠 (구석 붙기 — task_sup.h band_s): 허용 안에 들어와도 감속하며 더 다가가다가 nav_reach_m 안 · 아래층이 경로 끝 · nav_band_s 동안
      // nav_band_gain_m 더 못 가까워지면 끝. 아래층 경로 끝 허용도 nav_reach_m (LowCmd::goal_tol — 지역 계획기가 approach scaling 으로 다가감)
      np.band_s = (float)declare_parameter<double>("nav_band_s", 1.0);
      np.band_gain_m = (float)declare_parameter<double>("nav_band_gain_m", 0.01);
      np.reach_m = (float)declare_parameter<double>("nav_reach_m", 0.05);
      nav_ = tsk::Goto(np);
      nav_face_ = declare_parameter<bool>("nav_face_goal", true);
      nav_dump_dir_ = declare_parameter<std::string>("nav_dump_dir", "");   // 진단: 못 간 목표마다 둘레 로봇 지도 PGM (비면 안 씀)
      nav_prime_ = declare_parameter<bool>("nav_prime_map", true);
      // 저장 지도 벽 둘레 이 거리(m) 안의 깊이 카메라 층 표시는 지움 — 벽은 라이다·저장 지도가 알고, 깊이 표시는 자세 흔들림(AMCL 수 cm)만큼 문틈으로 번져
      // 0.70 m 문이 지도에서 약 0.45 m 로 좁아졌다 (2026-11-20 시뮬 limo_fire_obstacles, nav_dump_dir 그림). 벽에 붙은 낮은 물체는 못 봄 — 0 = 끔
      nav_wall_ring_m_ = declare_parameter<double>("nav_wall_ring_m", 0.15);
      nav_stuck_replan_s_ = declare_parameter<double>("nav_stuck_replan_s", 1.0);   // 경로 없음 · 충돌 검사 막힘 · 회전 막힘이 이만큼 이어지면 다시 계획 (물러나기 없음)
      // 라이다 지도 막힘 칸 둘레 이 거리(m) 안 깊이 표시는 지움 (0 = 끔) — 그 물체는 라이다가 알고, 깊이 표시는 자세 흔들림만큼 둘레로 번져
      // 문(0.70 m)과 문 앞 상자 사이 0.60 m 틈을 지도에서 닫았다 (2026-11-21 nav_dump: 깊이 층을 빼면 이어지고 넣으면 끊김)
      nav_occ_ring_m_ = declare_parameter<double>("nav_occ_ring_m", 0.15);
      // 바닥 위 이 높이(m) 안 깊이 점 = 바닥 → 그 칸의 라이다 면 높이 표시를 지움 (0 = 끔). 깊이 층 띠 아래 끝(env.yaml min_obstacle_height 0.02 — 전선)보다
      // 작아야 함 (같거나 크면 전선 점이 바닥으로도 읽힘 → 띠 아래 끝 − 0.002 로 자름). 0.02 → 0.018 (7 차, 잠정 — 0.012 로는 Webots 에서 달리며 몸통이
      // 기울 때 바닥 점이 거름 밖으로 나가 지나간 사람 자취를 못 지웠음. 실물은 깊이 σ · 숙임 오차로 다시)
      nav_floor_tol_ = declare_parameter<double>("nav_floor_tol", 0.018);
      if (env_->cfg().cam_on && nav_floor_tol_ >= env_->cfg().cam_min_h) {
        RCLCPP_WARN(get_logger(), "nav_floor_tol %.3f ≥ 깊이 층 띠 아래 끝 %.3f — %.3f 로 자름", nav_floor_tol_, env_->cfg().cam_min_h, env_->cfg().cam_min_h - 0.002);
        nav_floor_tol_ = env_->cfg().cam_min_h - 0.002;
      }
      nav_floor_range_ = declare_parameter<double>("nav_floor_range", 2.5);   // 그 점까지 깊이 (m)
      // 8 차: 칸(5 cm)에 바닥 높이 점이 nav_floor_min_pts 개 넘게 보여야 지움 (기본 1 = 7 차 — 3 은 실물 호스는 더 남기나 Webots 순찰에서 갇힘, explorer.yaml).
      // 깊이 구멍 광선 칸을 안 지우는 것도 해 봤으나 반들한 바닥(bag 1103_M_drive1)의 가까운 구멍이 가짜 표시를 남겨 앞길 가짜 3 → 21 장 — 뺌
      nav_floor_min_pts_ = (int)declare_parameter<int>("nav_floor_min_pts", 1);
      nav_retry_max_ = (int)declare_parameter<int>("nav_retries", 3);
      // 라이다 빔이 이 거리(m) 안에서 지나간 칸의 라이다 면 높이 깊이 표시를 지움 (0 = 끔) — 지나간 사람 자취가 사람 길을 막아 막다른 칸 · 구석으로 가는 경로가
      // 없던 것 (Webots 7 차 T4). 라이다 obstacle_max_range 3 m 와 같게
      nav_lidar_clear_m_ = declare_parameter<double>("nav_lidar_clear_m", 3.0);
      // 주행 목표 동안 지역 계획기 "그 자리 섬" 궤적 켬 (사람 길에서 앞 · 회전으로 비켜 선 뒤 기다림 — 탐사는 env.yaml predict_moving.hold 그대로)
      nav_people_hold_ = declare_parameter<bool>("nav_people_hold", true);
      // 10 차: 주행 목표 동안 다리 짝 — 폭 nav_leg_max_width_m 안 군집 둘의 중심이 nav_leg_pair_m 안이면 사람 하나로 (0 = 끔)
      nav_leg_pair_m_ = declare_parameter<double>("nav_leg_pair_m", 0.5);
      nav_leg_w_m_ = declare_parameter<double>("nav_leg_max_width_m", 0.25);
      // 10 차: 주행 목표 동안 사람 비켜나기 — 서 있어도 사람이 1 s 안에 틈 하한 안으로 오면, 예측 거리를 nav_people_escape_m 넘게 늘리는 궤적은 충돌로 안 봄
      nav_ppl_escape_ = declare_parameter<bool>("nav_people_escape", true);
      nav_ppl_esc_m_ = declare_parameter<double>("nav_people_escape_m", 0.05);
      // 10 차: 단단한 반지름 안에서 "처음보다 더 들어가면 충돌" 의 처음을 든 때로 붙듦 — 걸음마다 새로 잡아 벽 끝으로 조금씩 기어 들어가 닿았음 (Webots 10 차 L10d_r6)
      nav_inside_anchor_ = declare_parameter<bool>("nav_inside_anchor", true);
      // 추적 점에서 오래 맞은 칸 빼기 (RobotEnv::update_track_persist): 맞은 시간을 nav_track_static_tau_s 로 잊으며 쌓아 nav_track_static_s 넘으면 멈춘 물체 (0 = 끔)
      nav_trk_stau_ = declare_parameter<double>("nav_track_static_tau_s", 10.0);
      nav_trk_sthr_ = declare_parameter<double>("nav_track_static_s", 3.0);
      explore_trk_sthr_ = declare_parameter<double>("explore_track_static_s", 3.0);   // 탐사 모드 같은 거름 (0 = 끔 — 7 차 꼴)
      {   // 9 차: 추적 점은 라이다 빔이 최근 지나간(빈 칸으로 본) 칸만 (RobotEnv::set_track_free — 0 = 끔, 8 차 꼴). 탐사 · 주행 목표 둘 다
        const double fmin = declare_parameter<double>("track_free_s", 0.3), ftau = declare_parameter<double>("track_free_tau_s", 4.0);
        const double fback = declare_parameter<double>("track_free_back_m", 0.1);
        env_->set_track_free((float)ftau, (float)fmin, (float)fback);
        env_->set_track_jump((float)declare_parameter<double>("track_jump_m", 0.25));   // 9 차: 군집 가운데가 예측에서 이만큼 뛰면 추적을 처음부터 (0 = 끔)
      }
      // 주행 목표 동안 지역 계획기 "먼저 돌기" 켬 (당근이 90° 넘게 벗어나면 제자리 회전 먼저 — 좁은 틈 · 전선 끝에서 맴돌던 것, 탐사는 env.yaml turn_first 끔)
      nav_turn_first_ = declare_parameter<bool>("nav_turn_first", true);
      // 주행 목표 동안 사람 추적 점을 저장 지도(/map)가 빈 칸으로 아는 칸으로 거름 (false = 로봇 지도로 — 탐사와 같음). 같은 길을 오가는 사람 칸은 로봇 지도에서
      // 막힘으로 올라 추적에서 빠졌음 (Webots 7 차 T7: 사람 곁을 지날 때 움직이는 추적이 걸음의 8 % 만)
      nav_track_static_ = declare_parameter<bool>("nav_track_static_map", true);
      // 그 칸 중 저장 지도 막힘에서 이 거리(m) 안은 뺌 — 자세 추정이 어긋나면 탁자 · 소파 모서리 점이 빈 칸에 떨어지고 자세 보정 때 옮겨져 움직이는 것으로 잡혔음
      // (Webots 7 차 O7: 탁자 · 소파 곁에 1 m/s 쯤의 가짜 사람 예측). 벽 · 가구에 0.25 m 안으로 붙어 걷는 사람은 추적 못 함 — 거리 장(라이다 점)은 그대로 피함
      nav_track_margin_m_ = declare_parameter<double>("nav_track_margin_m", 0.25);
      // 추적한 사람이 nav_trail_from_s ~ nav_trail_to_s 전에 있던 자리 둘레 nav_trail_r_m 안 깊이 표시를 지움 (0 = 끔) — 사람 반지름 0.2 ~ 0.3 + 여유
      nav_trail_r_m_ = declare_parameter<double>("nav_trail_r_m", 0.35);
      // 주행 목표 동안 지역 계획기 무게 (음수 = env.yaml 값 그대로): 평균 속도 무게 · 틈 비용 무게 · 막힘 곁 감속 거리 (m)
      nav_lp_w_v_ = declare_parameter<double>("nav_lp_speed_weight", -1.0);
      nav_lp_w_clr_ = declare_parameter<double>("nav_lp_clearance_weight", -1.0);
      nav_lp_slow_ = declare_parameter<double>("nav_lp_slow_dist", -1.0);
      nav_trail_from_s_ = declare_parameter<double>("nav_trail_from_s", 0.5);
      nav_trail_to_s_ = declare_parameter<double>("nav_trail_to_s", 3.0);
      {   // 10 차: 비워진 칸 둘레 nav_trail_r_m 안 깊이 표시도 지움 (RobotEnv::set_vacate — 움직임 추적이 못 잡은 사람 자취, 0 = 끔)
        const double mem = declare_parameter<double>("nav_vacate_mem_s", 5.0);
        const int nf = (int)declare_parameter<int>("nav_vacate_free_scans", 3);
        const double nb = declare_parameter<double>("nav_vacate_nb_m", 0.1);
        const double kp = declare_parameter<double>("nav_vacate_keep_m", 0.6);
        // 움직이는 사람 둘레 nav_plan_skip_r_m 안(저장 지도 빈 칸)은 경로 계획에서 뺌 (0 = 끔) — 사람 반지름 0.25 + 다리 벌림 · 예측 0.1 s
        nav_plan_skip_r_ = declare_parameter<double>("nav_plan_skip_r_m", 0.45);
        nav_plan_skip_s_ = declare_parameter<double>("nav_plan_skip_s", 1.0);   // 라이다 면 아래 표시(발)는 이 안만 — 다리 굵기 0.12 ~ 0.16 m 의 반 + 칸   // 지금 움직이는 것(거름 통과 맞음) 둘레 이 안은 미룸 — 다리 벌림 0.5 + 칸
        env_->set_vacate((float)mem, nf, (float)nb, (float)kp);
      }
      // 경로 없음이 nav_stuck_replan_s 이어지면 목표 쪽을 바라봄 (최대 nav_look_s 동안, 목표 하나에 nav_looks 번) — 카메라 시야 밖 깊이 표시를 보고 걷어내게
      nav_look_s_ = declare_parameter<double>("nav_look_s", 3.0);
      nav_look_max_ = (int)declare_parameter<int>("nav_looks", 3);           // 아래층이 막힘 복구를 다 쓰고 포기해도 포기 목록을 비우고 다시 짜는 수 (목표 하나에)
      // 경로 미리 보기 (RobotEnv::path_ahead_blocked): nav_check_s 마다 로봇에서 경로를 따라 nav_check_from_m ~ nav_check_dist_m 사이가 새로 막혔으면 바로 다시 계획
      nav_check_s_ = declare_parameter<double>("nav_check_s", 0.2);
      nav_check_from_m_ = declare_parameter<double>("nav_check_from_m", 0.3);
      nav_check_dist_m_ = declare_parameter<double>("nav_check_dist_m", 2.0);
      // 주행 목표 동안 경로 무게 경계 (m, 0 = env.yaml weight_mid_dist 그대로 0.3). 0.25: 문(0.70 m) 앞 상자 사이 0.60 m 틈의 가운데 띠가 무게 2 가 되어
      // 경로가 틈 앞에서 지그재그로 꺾이지 않음 (2026-11-21 시뮬). 탐사에 같은 값을 쓰면 표준 묶음 AUC180 −0.05 라 주행 목표에만
      nav_weight_mid_ = declare_parameter<double>("nav_weight_mid_dist", 0.25);
      nav_contact_max_ = (int)declare_parameter<int>("nav_contacts", 3);          // 목표 하나에 닿음 뒤 재출발 수 (넘으면 닿음으로 멈추고 못 감)
      nav_contact_clear_s_ = declare_parameter<double>("nav_contact_clear_s", 1.0);   // 닿음 신호가 이만큼 없으면 원인이 사라졌다고 봄
      nav_contact_wait_s_ = declare_parameter<double>("nav_contact_wait_s", 5.0);     // 그래도 이만큼 기다린 뒤엔 물러나기 (Nav2 Wait 5 s)
      {
        const std::string lp = declare_parameter<std::string>("nav_log", "");      // 진단: 주행 목표 걸음 기록 파일 (비면 안 씀)
        if (!lp.empty()) nav_log_ = std::fopen(lp.c_str(), "w");
        const std::string td = declare_parameter<std::string>("trk_diag_log", "");   // 진단: 걸음마다 추적 거리 안 라이다 점 · 거름 비트 (비면 안 씀)
        if (!td.empty()) trk_diag_ = std::fopen(td.c_str(), "w");
      }
      const std::string map_topic = declare_parameter<std::string>("map_topic", "/map");
      const std::string nav_name = declare_parameter<std::string>("nav_action", "navigate_to_pose");   // 이름공간 explore 아래 → /explore/navigate_to_pose. 비면 서버 안 띄움
      if (nav_prime_) {
        rclcpp::SubscriptionOptions mo;
        mo.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        sub_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic, rclcpp::QoS(1).transient_local().reliable(),
                                                                     [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { map_ = m; }, mo);
      }
      if (!nav_name.empty())
        nav_srv_ = rclcpp_action::create_server<Nav>(
            this, nav_name, [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Nav::Goal> g) { return on_nav_goal(*g); },
            [](const std::shared_ptr<NavGH>) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](const std::shared_ptr<NavGH> gh) { on_nav_accepted(gh); });
      if (!nav_name.empty()) self_nav_ = rclcpp_action::create_client<Nav>(this, nav_name);   // 판단 모델 없이 "○○ 로 가" 가 자기 서버에 목표를 냄
    }
    {   // 초음파 (sensor_msgs/Range — limo_fire_esp32_bridge · Webots): sonar_max_m 안 메아리를 지도 점으로 깊이 열 점에 덧붙임 (지역 계획기 · 충돌 감시)
      const auto topics = declare_parameter<std::vector<std::string>>("sonar_topics", std::vector<std::string>{"/ultrasonic/front_left", "/ultrasonic/front_right"});
      sonar_max_m_ = declare_parameter<double>("sonar_max_m", 1.0);
      sonar_age_s_ = declare_parameter<double>("sonar_age_s", 0.3);
      sonar_pts_ = (int)declare_parameter<int>("sonar_points", 3);   // 메아리 하나를 원뿔 호의 이만큼 점으로 (가운데 + 양쪽 원뿔 반각의 절반)
      sonar_lidar_explain_ = declare_parameter<bool>("sonar_skip_lidar_seen", true);   // 라이다가 원뿔 안 메아리 거리 앞에 본 것이 있으면 그 메아리는 안 씀
      sonar_explain_m_ = declare_parameter<double>("sonar_explain_m", 0.15);           // 그 거리 여유 (m)
      sonar_.resize(topics.size());
      for (size_t i = 0; i < topics.size(); ++i)
        sub_sonar_.push_back(create_subscription<sensor_msgs::msg::Range>(topics[i], rclcpp::SensorDataQoS(), [this, i](sensor_msgs::msg::Range::ConstSharedPtr m) {
          sonar_[i].msg = m;
          sonar_[i].t = now();
        }));
    }
    watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this] { check_inputs(); });
    if (pitch_check_deg_ > 0.0) pitch_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { check_pitch(); });
    tf_retry_ = create_wall_timer(std::chrono::milliseconds(5), [this] { try_scans(); });   // 장 시각 TF 를 기다리는 장 (막지 않고 5 ms 마다)
    tf_retry_->cancel();   // 기다리는 장이 있을 때만 돎 (on_scan 이 켜고 try_scans 가 줄을 비우면 끔) — 늘 돌면 초당 200 번 실행기를 깨움 (2026-11-23 CPU)
    if (enabled_ && require_rc_) {   // 켠 채로 띄워도 리모컨 오토를 한 번 본 뒤에만
      enabled_ = false;
      RCLCPP_WARN(get_logger(), "enabled:=true 지만 리모컨 오토를 아직 못 봄 — /explore/enable true 로 켤 것");
    }
    set_state(enabled_ ? "running" : "idle", enabled_ ? "켬" : "꺼짐 — /explore/enable true (RViz 탐사 패널) 로 켬");
    std_msgs::msg::Bool d;
    d.data = false;
    pub_done_->publish(d);
  }

 private:
  double dt() const { return (double)env_->cfg().substeps * env_->cfg().dt; }

  // 깊이 영상을 mm (16UC1) 로: 실물 Orbbec 은 16UC1 그대로, 시뮬 Webots 는 32FC1 (m) → mm 로 바꿔 depth_mm_ 에 (0 = 값 없음). step = 줄당 픽셀 수
  const uint16_t* depth_mm(int* step) {
    if (depth_->encoding == "16UC1") {
      *step = (int)(depth_->step / 2);
      return reinterpret_cast<const uint16_t*>(depth_->data.data());
    }
    if (depth_->encoding != "32FC1") return nullptr;
    if (depth_mm_src_ != depth_.get()) {
      const int w = (int)depth_->width, h = (int)depth_->height;
      depth_mm_.assign((size_t)w * h, 0);
      for (int v = 0; v < h; ++v) {
        const float* row = reinterpret_cast<const float*>(depth_->data.data() + (size_t)v * depth_->step);
        for (int u = 0; u < w; ++u) {
          const float z = row[u];
          depth_mm_[(size_t)v * w + u] = (std::isfinite(z) && z > 0.f && z < 65.f) ? (uint16_t)std::lround(z * 1000.f) : 0;
        }
      }
      depth_mm_src_ = depth_.get();
    }
    *step = (int)depth_->width;
    return depth_mm_.data();
  }

  // ---- 주행 목표 서버 (NavigateToPose)
  using Nav = nav2_msgs::action::NavigateToPose;
  using NavGH = rclcpp_action::ServerGoalHandle<Nav>;
  rclcpp_action::GoalResponse on_nav_goal(const Nav::Goal& g) {
    const std::string& f = g.pose.header.frame_id;
    const char* why = nullptr;
    if (!f.empty() && f != map_frame_) why = "목표 틀이 지도 틀이 아님";
    else if (dry_run_) why = "dry run (/cmd_vel 안 냄)";
    else if (require_rc_ && !rc_auto_now()) why = "리모컨이 오토(SWB 위)가 아님";
    if (why) {
      RCLCPP_WARN(get_logger(), "주행 목표 (%.2f, %.2f) 거절: %s", g.pose.pose.position.x, g.pose.pose.position.y, why);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }
  void on_nav_accepted(const std::shared_ptr<NavGH>& gh) {
    if (nav_gh_) nav_result(false, "새 주행 목표가 들어옴");
    end_follow("");
    end_goto();
    instr_.stop();
    nav_gh_ = gh;
    nav_contacts_ = 0;
    nav_cphase_ = 0;
    nav_pending_ = true;   // 다음 장에서 (판이 없으면 그 장으로 판을 시작한 뒤) 지도 채우기 · 목표 칸
    nav_t0_ = now();
    finished_ = false;     // 탐사 판이 끝났어도 지도는 그대로 두고 감
    enabled_ = true;
    contact_t_ = -1.0;
    const auto& q = gh->get_goal()->pose.pose;
    char b[120];
    std::snprintf(b, sizeof b, "주행 목표 (%.2f, %.2f)", q.position.x, q.position.y);
    set_state("navigating", b);
  }
  void nav_begin() {
    nav_pending_ = false;
    if (!nav_gh_) return;
    const auto& q = nav_gh_->get_goal()->pose.pose;
    env_->clear_track_mask();   // 탐사 모드 거름(로봇 지도 바탕)을 주행 목표에 들고 오지 않음 — 저장 지도 거름이 없으면 주행 목표도 로봇 지도 바탕으로 다시 그림
    static_mask_on_ = false;
    if (nav_prime_ && map_) {
      const auto& mi = map_->info;
      const int n = env_->prime_map(map_->data.data(), (int)mi.width, (int)mi.height, (float)mi.resolution, (float)mi.origin.position.x,
                                    (float)mi.origin.position.y, 65, 25, (int16_t)(mdp::kOccL + env_->cfg().l_hit), (int16_t)(2 * env_->cfg().l_miss));
      if (n > 0) RCLCPP_INFO(get_logger(), "저장 지도(/map)로 모르는 칸 %d 개를 채움", n);
      env_->set_wall_ring(map_->data.data(), (int)mi.width, (int)mi.height, (float)mi.resolution, (float)mi.origin.position.x, (float)mi.origin.position.y, 65,
                          (float)nav_wall_ring_m_);
      env_->set_track_mask(map_->data.data(), (int)mi.width, (int)mi.height, (float)mi.resolution, (float)mi.origin.position.x, (float)mi.origin.position.y, 65, 25,
                           (float)nav_track_margin_m_, nav_track_static_);
      static_mask_on_ = nav_track_static_;
    } else if (nav_prime_) {
      RCLCPP_WARN(get_logger(), "/map 이 아직 없음 — 본 곳만으로 경로를 짬 (안 본 곳 목표는 못 갈 수 있음)");
    }
    const float gx = (float)q.position.x, gy = (float)q.position.y;
    if (xy_cell(gx, gy) < 0) {
      nav_end(false, "목표가 탐사 지도 창 밖");
      return;
    }
    const double yaw = yaw_of(q.orientation);
    nav_.start("주행 목표", "", "", gx, gy, nav_face_, gx + (float)std::cos(yaw), gy + (float)std::sin(yaw), now().seconds());
    nav_ax_ = env_->state().x;
    nav_ay_ = env_->state().y;
    nav_at_ = now().seconds();
    env_->clear_gaveup();
    if (nav_weight_mid_ > 0.0) env_->set_weight_mid((float)nav_weight_mid_);
    env_->set_goal_far((float)nav_.params().arrive_far_m);
    env_->set_people_hold(nav_people_hold_);
    env_->set_leg_pair((float)nav_leg_pair_m_, (float)nav_leg_w_m_);
    env_->set_people_escape(nav_ppl_escape_, (float)nav_ppl_esc_m_);
    env_->set_inside_anchor(nav_inside_anchor_);
    env_->set_turn_first(nav_turn_first_);
    {
      const sim::LpCfg& L0 = hc_.cfg.lp;
      env_->set_lp_speed(nav_lp_w_v_ >= 0.0 ? (float)nav_lp_w_v_ : L0.w_v, nav_lp_w_clr_ >= 0.0 ? (float)nav_lp_w_clr_ : L0.w_clr,
                         nav_lp_slow_ >= 0.0 ? (float)nav_lp_slow_ : L0.slow_dist);
    }   // 계획기가 받아들이는 먼 허용 = 노드 도착 판정 (B1 — 경로 끝이 그 사이면 아래층은 도착 · 위층은 아님으로 15 s 섰다)
    nav_gave0_ = env_->state().p_gaveup;
    nav_retries_ = 0;
    nav_looks_ = 0;
    nav_look_until_ = -1;
    nav_np_from_ = -1;
    nav_cphase_ = 0;
    nav_kick_ = -1000000;
    apply_nav_cmd();
  }
  void apply_nav_cmd() {
    if (nav_look_until_ >= 0) {   // 목표 쪽 바라보기 (경로 없음 복구): 목표 칸 없이 목표 쪽으로 돌아 섬
      sim::LowCmd c{-1, 1};
      c.face = xy_cell(nav_.gx(), nav_.gy());
      const sim::LowCmd& cur = env_->low_cmd();
      if (c.target != cur.target || c.face != cur.face) env_->set_cmd(c);
      return;
    }
    sim::LowCmd c = nav_.cmd([this](float x, float y) { return xy_cell(x, y); });
    if (nav_.params().band_s > 0.f) c.goal_tol = nav_.params().reach_m;   // 경로 끝 허용을 작게 — 지역 계획기가 감속하며 끝까지 다가감
    const sim::LowCmd& cur = env_->low_cmd();
    if (c.target != cur.target || c.follow != cur.follow || c.face != cur.face || c.goal_tol != cur.goal_tol) {
      env_->set_cmd(c);
      publish_goal(c.target);
    }
  }
  // 목표 핸들만 끝냄 (취소 중이면 canceled)
  void nav_result(bool ok, const std::string& why) {
    if (!nav_gh_) return;
    nav_cphase_ = 0;
    nav_look_until_ = -1;
    env_->set_weight_mid(hc_.cfg.path_r_mid);   // 탐사 값으로 되돌림
    env_->set_goal_far(hc_.cfg.path_goal_far);
    env_->set_people_hold(hc_.cfg.lp.ppl_hold != 0);
    env_->set_leg_pair(hc_.cfg.lp.trk_pair, hc_.cfg.lp.trk_leg_w);
    env_->set_people_escape(hc_.cfg.lp.ppl_escape != 0, hc_.cfg.lp.ppl_esc);
    env_->set_inside_anchor(hc_.cfg.lp.inside_anchor != 0);
    env_->set_turn_first(hc_.cfg.lp.turn_first != 0);
    env_->set_track_mask(nullptr, 0, 0, 0.f, 0.f, 0.f, 0, 0, 0.f, false);
    env_->set_lp_speed(hc_.cfg.lp.w_v, hc_.cfg.lp.w_clr, hc_.cfg.lp.slow_dist);
    auto res = std::make_shared<Nav::Result>();
    const char* how = "못 감";
    if (nav_gh_->is_canceling()) {
      nav_gh_->canceled(res);
      how = "취소";
    } else if (ok) {
      nav_gh_->succeed(res);
      how = "도착";
    } else {
      nav_gh_->abort(res);
    }
    RCLCPP_INFO(get_logger(), "주행 목표 %s (%.1f s) — %s", how, (now() - nav_t0_).seconds(), why.c_str());
    nav_last_why_ = why;
    nav_gh_.reset();
    nav_pending_ = false;
    nav_.cancel();
    env_->set_cmd(sim::LowCmd{-1, 0});
  }
  // 주행 목표를 못 갔을 때 그 자리 둘레 로봇 지도를 PGM 으로 (nav_dump_dir 가 비어 있지 않을 때만 — 진단용):
  // 254 빈 칸 · 0 막힘(지도) · 60 약한 막힘(path_lethal — 3 m 안 맞음 > 지나감) · 100 깊이 층 · 205 모름 · 30 로봇 · 160 목표 · 220 경로 점
  void nav_dump(const std::string& why) {
    if (nav_dump_dir_.empty()) return;
    const sim::EnvBatch& b = env_->batch();
    const sim::EnvState& e = env_->state();
    const sim::EnvCfg& c = b.cfg;
    const sim::MapDev& m = env_->map();
    const int R = (int)std::lround(3.0 / c.res);
    int rcx, rcy;
    sim::cell_of(c, m, e.x + e.ex, e.y + e.ey, &rcx, &rcy);
    std::vector<uint8_t> img((size_t)(2 * R) * (2 * R), 205);
    for (int j = 0; j < 2 * R; ++j)
      for (int i = 0; i < 2 * R; ++i) {
        const int x = rcx - R + i, y = rcy - R + j;
        if (x < 0 || y < 0 || x >= m.gw || y >= m.gh) continue;
        const int16_t l = b.lmap[(size_t)y * c.size + x];
        uint8_t v = mdp::cell_class(l) == mdp::kUnk ? 205 : mdp::cell_class(l) == mdp::kOcc ? 0 : 254;
        if (v == 254 && sim::path_lethal(b, e, 0, x, y, rcx, rcy)) v = 60;
        if (sim::cam_lethal(b, 0, x, y)) v = 100;
        img[(size_t)(2 * R - 1 - j) * (2 * R) + i] = v;
      }
    auto put = [&](int x, int y, uint8_t v) {
      const int i = x - rcx + R, j = y - rcy + R;
      if (i >= 0 && j >= 0 && i < 2 * R && j < 2 * R) img[(size_t)(2 * R - 1 - j) * (2 * R) + i] = v;
    };
    for (int k = 0; k < e.p_n; ++k) put(e.wp[2 * k], e.wp[2 * k + 1], 220);
    int gx, gy;
    sim::cell_of(c, m, nav_.gx(), nav_.gy(), &gx, &gy);
    put(gx, gy, 160);
    put(rcx, rcy, 30);
    char fn[300];
    std::snprintf(fn, sizeof fn, "%s/nav_fail_%d_%.2f_%.2f.pgm", nav_dump_dir_.c_str(), e.step, nav_.gx(), nav_.gy());
    if (FILE* f = std::fopen(fn, "wb")) {
      std::fprintf(f, "P5\n# %s robot (%.2f, %.2f) res %.2f\n%d %d\n255\n", why.c_str(), e.x, e.y, c.res, 2 * R, 2 * R);
      std::fwrite(img.data(), 1, img.size(), f);
      std::fclose(f);
      RCLCPP_INFO(get_logger(), "주행 목표 못 감 — 둘레 지도 %s", fn);
    }
  }
  // 주행 목표 모드: 깊이 영상에서 바닥이 보인 칸은 비었다고 보고 깊이 층 표시를 지움 (그 칸에 선 물체가 있으면 바닥이 안 보임).
  // 깊이 층은 띠 안 점으로만 지워서(Nav2 VoxelLayer 와 같음) 지나간 사람 자취·자세 흔들림 번짐이 열린 바닥에 남아 길을 막았다 (2026-11-20 시뮬, nav_dump 그림).
  // 7 차: 같은 장에서 띠 안 점이 든 칸(지금 보이는 물체 — 전선 곁 바닥 · 책상 밑 바닥)은 안 지우고, 바닥에 닿은 표시(라이다 면 아래 높이 칸이 켜진 칸 —
  // 사람 다리 자취 · 번짐)만 지움. 바닥에 안 닿은 표시(책상 상판 · 선반 밑처럼 매달린 것)는 바닥이 보여도 남음 (RobotEnv::clear_cam_cells)
  void clear_floor_cells() {
    if (nav_floor_tol_ <= 0.0 || !depth_ || !info_) return;
    int step = 0;
    const uint16_t* mm = depth_mm(&step);
    if (!mm) return;
    const sim::EnvCfg& c = env_->cfg();
    const sim::EnvState& e = env_->state();
    const float fx = (float)info_->k[0], fy = (float)info_->k[4], cx = (float)info_->k[2], cy = (float)info_->k[5];
    const float cp = c.cam_cp, sp = c.cam_sp, ct = std::cos(e.th), st = std::sin(e.th);
    floor_xy_.clear();
    band_xy_.clear();
    const int w = (int)depth_->width, h = (int)depth_->height, S = 4;
    for (int v = S / 2; v < h; v += S)
      for (int u = S / 2; u < w; u += S) {
        const uint16_t z = mm[(size_t)v * step + u];
        if (z == 0) continue;
        const float Z = z * 0.001f, X = (u - cx) * Z / fx, Y = (v - cy) * Z / fy;
        if (Z > nav_floor_range_) continue;
        const float xb = Z, yb = -X, zb = -Y;              // 카메라 몸 틀 (x 앞, y 왼쪽, z 위)
        const float xr = xb * cp + zb * sp, zr = -xb * sp + zb * cp;   // 숙임 (아래로 +)
        const float hgt = c.cam_z + zr;                    // 바닥 위 높이
        const bool fl = std::fabs(hgt) <= nav_floor_tol_, band = hgt >= c.cam_min_h && hgt <= c.cam_max_h;
        if (!fl && !band) continue;
        const float bx = c.cam_x + xr, by = c.cam_y + yb;
        std::vector<float>& V = fl ? floor_xy_ : band_xy_;
        V.push_back(e.x + ct * bx - st * by);
        V.push_back(e.y + st * bx + ct * by);
      }
    env_->clear_cam_cells(floor_xy_.data(), (int)(floor_xy_.size() / 2), band_xy_.data(), (int)(band_xy_.size() / 2), nav_floor_min_pts_);
  }
  // 추적한 사람이 지나간 자리의 깊이 표시를 걷어냄: 믿을 만한 움직이는 추적 중심을 걸음마다 기억해, nav_trail_from_s ~ nav_trail_to_s 전 자리 둘레
  // nav_trail_r_m 안 표시를 지움 (지금 장에 보이는 띠 안 점 칸은 빼고 — clear_floor_cells 가 모은 band_xy_). 사람이 서 있던 자리 · 다리 자취가 사람 길을 막아
  // 막다른 칸 · 북쪽 방 서쪽으로 경로가 없던 것 (Webots 7 차 T4 · T6). 깊이 층은 띠 안 점으로만 지우고(Nav2 VoxelLayer) 바닥 점은 지우기 광선을 안 쏘므로
  // 사람 다리 높이 표시는 라이다 면 높이 칸이 없으면 다른 지움으로도 안 지워짐
  void clear_mover_trails() {
    if (nav_trail_r_m_ <= 0.0) return;
    const sim::EnvState& e = env_->state();
    const sim::LpCfg& L = env_->cfg().lp;
    std::vector<float> now;
    for (int i = 0; i < sim::kTrk; ++i) {
      float x, y, vx, vy;
      if (sim::lp_mover(L, e.trk, i, &x, &y, &vx, &vy)) { now.push_back(x); now.push_back(y); }
    }
    trail_hist_.push_back({e.step, now});
    const int from = (int)std::lround(nav_trail_from_s_ / dt()), to = (int)std::lround(nav_trail_to_s_ / dt());
    while (!trail_hist_.empty() && e.step - trail_hist_.front().first > to) trail_hist_.pop_front();
    trail_xy_.clear();
    for (const auto& h : trail_hist_)
      if (e.step - h.first >= from) trail_xy_.insert(trail_xy_.end(), h.second.begin(), h.second.end());
    // 10 차: 비워진 칸 (추적 거름을 통과한 맞음이 떠난 자리) — nav_trail_r_m 안의 라이다 면 높이를 가로지르는 칸(바닥에서 선 다리 · 몸)만 지움 (정강이 · 발 높이만 찍힌
    // 칸은 남음 — 그것까지 지우는 방법들(모든 높이 · 사람 곁 칸 · 함께 생긴 칸 · 바닥 광선)은 실물 녹화 높은 · 낮은 칸 · 호스를 지워 뺌, reports 18-10). 라이다 면 위에만 있는 칸(매달린 상판 · 벤치 판)과 아래에만 있는 칸(바닥 물체 · 문턱)은 안 지움: 모든 높이를 지우면 멈춘 녹화에서도 자세 흔들림 맞음 곁 칸이 줄었음
    // (1103_M_drive1 · drive3 주행 목표 높은 칸 평균 48 → 27 · 27 → 13 — 조정자 검증 w10; 라이다 면 아래를 0.1 m 지우면 낮은 칸 47 → 39 — nav10 bag j1, 의자 바닥 관 12 → 8 / 20 — bag f)
    const std::vector<float>& vac = env_->vacated();
    if (!vac.empty())
      env_->clear_cam_discs(vac.data(), (int)(vac.size() / 2), (float)nav_trail_r_m_, band_xy_.data(), (int)(band_xy_.size() / 2), 0xff, true);
    nav_vacated_ += (long)(vac.size() / 2);
    env_->clear_cam_discs(trail_xy_.data(), (int)(trail_xy_.size() / 2), (float)nav_trail_r_m_, band_xy_.data(), (int)(band_xy_.size() / 2));
  }
  void nav_end(bool ok, const std::string& why) {
    if (!ok) nav_dump(why);
    nav_result(ok, why);
    stop("idle", std::string("주행 목표 끝: ") + why, true);
  }
  // 초음파 메아리 → 지도 점 (이번 걸음 로봇 지도 자세 · URDF 장착 TF) → 깊이 열 점 뒤에 (RobotEnv::add_points)
  void add_sonar() {
    std::vector<float> xy;
    const sim::EnvState& e = env_->state();
    const float c = std::cos(e.th), s = std::sin(e.th);
    for (auto& so : sonar_) {
      if (!so.msg || (now() - so.t).seconds() > sonar_age_s_) continue;
      const auto& r = *so.msg;
      if (!(r.range > r.min_range) || !(r.range < r.max_range) || r.range > sonar_max_m_) continue;
      if (!so.have_tf) {
        try {
          so.tf = tf_buf_->lookupTransform(base_frame_, r.header.frame_id, tf2::TimePointZero);
          so.have_tf = true;
        } catch (const std::exception& ex) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "초음파 TF %s → %s 없음: %s", r.header.frame_id.c_str(), base_frame_.c_str(), ex.what());
          continue;
        }
      }
      const auto& T = so.tf.transform;
      const tf2::Matrix3x3 R(tf2::Quaternion(T.rotation.x, T.rotation.y, T.rotation.z, T.rotation.w));
      if (sonar_lidar_explain_ && lidar_explains(T, r.range, 0.5 * r.field_of_view)) { ++n_sonar_skip_; continue; }
      ++n_sonar_use_;
      const int n = std::max(1, sonar_pts_);
      for (int k = 0; k < n; ++k) {
        const double a = n == 1 ? 0.0 : (-0.25 + 0.5 * k / (n - 1)) * r.field_of_view;   // 원뿔 반각의 절반 안
        const tf2::Vector3 pb = R * tf2::Vector3(r.range * std::cos(a), r.range * std::sin(a), 0.0) +
                                tf2::Vector3(T.translation.x, T.translation.y, T.translation.z);
        xy.push_back(e.x + (float)(c * pb.x() - s * pb.y()));
        xy.push_back(e.y + (float)(s * pb.x() + c * pb.y()));
      }
    }
    env_->add_points(xy.data(), (int)(xy.size() / 2));
  }
  // 지금 라이다 장에 초음파 원뿔(반각 half) 안 · 메아리 거리 + sonar_explain_m 안의 점이 있으면 true — 그 메아리는 라이다가 이미 본 것 (지도·지역 계획기에 있음).
  // 원뿔이 넓어 메아리 자리를 축 방향에 찍으면 옆 틈(문)을 가짜로 막으므로, 라이다가 못 보는 것(라이다 높이 아래 · 유리)만 초음파 점으로 넣음
  bool lidar_explains(const geometry_msgs::msg::Transform& T, double range, double half) {
    if (!cur_scan_) return false;
    if (!lidar_tf_ok_) {
      try {
        lidar_tf_ = tf_buf_->lookupTransform(base_frame_, cur_scan_->header.frame_id, tf2::TimePointZero).transform;
        lidar_tf_ok_ = true;
      } catch (const std::exception&) {
        return false;
      }
    }
    const tf2::Transform Ts(tf2::Quaternion(T.rotation.x, T.rotation.y, T.rotation.z, T.rotation.w), tf2::Vector3(T.translation.x, T.translation.y, T.translation.z));
    const tf2::Transform Tl(tf2::Quaternion(lidar_tf_.rotation.x, lidar_tf_.rotation.y, lidar_tf_.rotation.z, lidar_tf_.rotation.w),
                            tf2::Vector3(lidar_tf_.translation.x, lidar_tf_.translation.y, lidar_tf_.translation.z));
    const tf2::Transform L2S = Ts.inverse() * Tl;   // 라이다 틀 → 초음파 틀
    const auto& sc = *cur_scan_;
    for (size_t j = 0; j < sc.ranges.size(); ++j) {
      const float rl = sc.ranges[j];
      if (!(rl > sc.range_min) || !(rl < sc.range_max)) continue;
      const double a = sc.angle_min + (double)j * sc.angle_increment;
      const tf2::Vector3 q = L2S * tf2::Vector3(rl * std::cos(a), rl * std::sin(a), 0.0);
      const double d = std::hypot(q.x(), q.y());
      if (q.x() <= 0.0 || d > range + sonar_explain_m_) continue;
      if (std::fabs(std::atan2(q.y(), q.x())) <= half) return true;
    }
    return false;
  }

  // ---- 상태 (RViz 탐사 패널: state running 이면 켜짐, done, status)
  void set_state(const std::string& st, const std::string& why) {
    if (st != state_ || why != why_) RCLCPP_INFO(get_logger(), "상태 %s — %s", st.c_str(), why.c_str());
    state_ = st;
    why_ = why;
    std_msgs::msg::String m;
    m.data = st;
    pub_state_->publish(m);
  }
  bool running() const { return enabled_ && !finished_; }

  // 지시 "○○ 로 가" (/explore/goal): 먼저 판단 모델에 지시가 가리키는 탐지기 클래스를 묻고(class_ask.h), 답이 오면(또는 실패 · 시간 끝) 그 클래스를 힌트로
  // (그 클래스 물체만 물체 후보 칸에), 지시 글은 판단 모델 글에 그대로 넘김. 답을 기다리는 동안은 지시 없는 탐사.
  // 빈 글 = 지시 지움 → 보통 탐사. 지시가 바뀌면 하던 따라가기·물체로 가기는 끝내고 판단 모델이 새로 고름 (바로 물음 — Upper "new instruction")
  void on_goal(const std::string& text) {
    if (!use_dec_) {
      rule_goto(text);
      return;
    }
    instruction_ = text;
    target_class_.clear();
    end_follow("");
    end_goto();
    fails_.clear();
    dec_up_->set_class_hint("");
    dec_up_->set_instruction("");
    dec_up_->set_objects({});
    if (instruction_.empty()) {
      instr_.stop();
      say_goto("지시 없음 — 보통 탐사");
    } else {
      instr_.start(now().seconds());
      say_goto("지시: " + instruction_ + " — 판단 모델에 클래스를 묻는 중");
    }
    cls_ask_.ask(*cls_cli_, instruction_, env_->state().step);
  }
  // 판단 모델 없이 "○○ 로 가": 규칙으로 물체를 골라(object_pick.h) 그 앞 설 자리를 이 노드의 주행 목표 서버에 목표로 냄 —
  // 주행 목표와 같은 길(A* + 지역 계획기 · 도착 판정 · 못 감)이고 탐사가 꺼져 있거나 끝났어도 감. 빈 글 = 하던 가기 취소
  void rule_goto(const std::string& text) {
    if (text.empty()) {
      if (rule_gh_) self_nav_->async_cancel_goal(rule_gh_);
      say_goto("지시 지움");
      return;
    }
    if (!self_nav_) { say_goto("못 감: 주행 목표 서버가 꺼져 있음 (nav_action 비어 있음) — " + text); return; }
    std::vector<limo_fire_explore::PickObj> objs;
    if (objects_)
      for (const auto& d : objects_->detections) {
        limo_fire_explore::PickObj o;
        o.id = d.id;
        if (!d.results.empty()) o.cls = d.results[0].hypothesis.class_id;
        const auto& p = d.results.empty() ? d.bbox.center.position : d.results[0].pose.pose.position;
        o.x = p.x;
        o.y = p.y;
        objs.push_back(o);
      }
    std::optional<std::pair<double, double>> robot;   // 꺼져 있는 동안은 판 자세가 멈춰 있으므로 TF 로
    try {
      const auto T = tf_buf_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      robot = std::make_pair(T.transform.translation.x, T.transform.translation.y);
    } catch (const std::exception&) {
    }
    const auto pk = limo_fire_explore::pick_object(text, objs, cls_ask_.classes(), goal_words_, robot);
    if (pk.index < 0) { say_goto("못 감: " + pk.why + " — " + text); return; }
    const auto& o = objs[(size_t)pk.index];
    if (!map_ || !robot) { say_goto("못 감: 아직 지도·로봇 자리가 없음 — " + o.id); return; }
    const auto& mi = map_->info;
    const auto spot = limo_fire_explore::stand_spot(map_->data.data(), (int)mi.width, (int)mi.height, mi.resolution, mi.origin.position.x, mi.origin.position.y,
                                                    robot->first, robot->second, o.x, o.y, stand_);
    if (!spot) { say_goto("못 감: " + o.id + " 둘레에 설 자리가 없음 (지도에서 이어진 빈 칸 없음)"); return; }
    Nav::Goal g;
    g.pose.header.frame_id = map_frame_;
    g.pose.header.stamp = now();
    g.pose.pose.position.x = spot->first;
    g.pose.pose.position.y = spot->second;
    const double yaw = std::atan2(o.y - spot->second, o.x - spot->first);   // 물체를 봄
    g.pose.pose.orientation.z = std::sin(yaw / 2);
    g.pose.pose.orientation.w = std::cos(yaw / 2);
    const std::string label = o.id;
    rclcpp_action::Client<Nav>::SendGoalOptions so;
    so.goal_response_callback = [this, label](const rclcpp_action::ClientGoalHandle<Nav>::SharedPtr& gh) {
      if (!gh) say_goto("못 감: 주행 목표를 거절함 (리모컨 오토 · dry run 확인) — " + label);
      rule_gh_ = gh;
    };
    so.result_callback = [this, label](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult& r) {
      if (rule_gh_ && rule_gh_->get_goal_id() == r.goal_id) rule_gh_.reset();
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED) say_goto("도착: " + label + " 앞");
      else if (r.code == rclcpp_action::ResultCode::CANCELED) say_goto("멈춤: " + label + " 로 가기 취소");
      else say_goto("못 감: " + label + " — " + nav_last_why_);
    };
    char b[200];
    std::snprintf(b, sizeof b, "가는 중: %s (%s) 앞 (%.2f, %.2f)", o.id.c_str(), pk.how.c_str(), spot->first, spot->second);
    say_goto(b);
    self_nav_->async_send_goal(g, so);
  }
  // 클래스 답 (도는 동안 걸음마다 · 꺼진 동안 check_inputs 50 ms 마다): 답이 오면 힌트 · 지시를 위층에 (low_explore_check 와 같은 차례: 물체 후보 재료 앞)
  void poll_class() {
    if (!cls_ask_.poll(*cls_cli_, env_->state().step, dec_up_->params().timeout_steps) || instruction_.empty() || cls_ask_.instruction() != instruction_) return;
    target_class_ = cls_ask_.cls();
    dec_up_->set_class_hint(target_class_);
    dec_up_->set_instruction(instruction_);
    obj_dirty_ = true;   // 다음 걸음에 물체 후보를 새로 채움 (판단 모델이 "new instruction" 으로 바로 물을 때 같이 들어가게)
    say_goto("지시: " + instruction_ + (target_class_.empty() ? " → 클래스 없음 (" + (cls_ask_.err().empty() ? std::string("none") : cls_ask_.err()) + " — 판단 모델이 글을 읽음)"
                                                         : " → 클래스 " + target_class_) +
             " — 판단 모델이 후보(지도 물체 옆 · 프론티어) 중에서 고름");
  }
  void send_zero(const char* why) {   // 멈춤: 0 명령 (실제 주행이면 /cmd_vel 도)
    if (pub_cmd_) {
      geometry_msgs::msg::TwistStamped c;
      c.header.stamp = now();
      c.header.frame_id = base_frame_;
      pub_cmd_->publish(c);
    }
    if (pub_cmd_vel_) pub_cmd_vel_->publish(geometry_msgs::msg::Twist());
    (void)why;
  }
  void stop(const std::string& st, const std::string& why, bool disable) {
    if (nav_gh_) nav_result(false, why);   // 주행 목표 중에 멈춤(닿음 · 리모컨 · 끔 · 입력) → 그 목표는 못 감
    if (disable) enabled_ = false;
    send_zero(why.c_str());
    set_state(st, why);
  }

  void on_enable(bool on, std_srvs::srv::SetBool::Response* r) {
    if (on && nav_gh_) nav_result(false, "탐사를 켬");   // 탐사 버튼이 주행 목표보다 나중 — 목표는 못 감으로 끝냄
    if (on) {
      if (require_rc_ && !rc_auto_now()) {
        r->success = false;
        r->message = "리모컨이 오토(SWB 위)가 아니거나 /rc_state 가 안 옴 — 켜지 않음 · " + rc_info();
        RCLCPP_WARN(get_logger(), "%s", r->message.c_str());
        return;
      }
      if (finished_) {   // 끝난 뒤 다시 켜면 새 판: 다음 장에서 지금 자리로 판 시작 (지도를 /map 으로 채워 이미 다 돈 곳이면 곧 끝 — rerun_idle_max_s)
        finished_ = false;
        rerun_ = true;
        started_ = false;
        std_msgs::msg::Bool d;
        d.data = false;
        pub_done_->publish(d);
      }
      enabled_ = true;
      contact_t_ = -1.0;
      ctl_->force_redo();   // 다시 켜면 바로 위층 결정 (지도·피하는 칸은 그대로)
      set_state("running", "켬");
      r->success = true;
      r->message = dry_run_ ? "켬 (dry run — /explore/cmd_debug 에만)" : "켬 — 주행";
    } else {
      stop("idle", "꺼짐 (/explore/enable false)", true);
      r->success = true;
      r->message = "멈춤";
    }
  }

  bool rc_auto_now() const {
    if (!rc_) return false;
    if (rc_watch_.age_s(std::chrono::steady_clock::now()) > rc_timeout_) return false;
    return (int)rc_->buttons.size() > rc_button_ && rc_->buttons[rc_button_] == rc_auto_;
  }
  // /rc_state 구독 (best effort — rc_watch.h). 다시 구독할 때도 이것
  void subscribe_rc() {
    sub_rc_ = create_subscription<sensor_msgs::msg::Joy>(rc_topic_, limo_fire_explore::rc_qos(), [this](sensor_msgs::msg::Joy::ConstSharedPtr m) { on_rc(m); });
    rc_watch_.subscribed(std::chrono::steady_clock::now());
  }
  // 리모컨 받기 상태 한 줄 (status · 켜기 거절 글)
  std::string rc_info() const {
    char b[160];
    const double age = rc_watch_.age_s(std::chrono::steady_clock::now());
    std::snprintf(b, sizeof b, "리모컨 %s (마지막 %s 전, 받음 %ld, 발행자 %zu, 다시 구독 %d, buttons[%d]=%d)", rc_auto_now() ? "오토" : "오토 아님",
                  age > 1e8 ? "없음" : (std::to_string((int)std::lround(age * 1000)) + " ms").c_str(), rc_watch_.count(), sub_rc_ ? sub_rc_->get_publisher_count() : (size_t)0,
                  rc_watch_.resubs(), rc_button_, rc_ && (int)rc_->buttons.size() > rc_button_ ? rc_->buttons[rc_button_] : -1);
    return b;
  }
  void on_rc(const sensor_msgs::msg::Joy::ConstSharedPtr& m) {
    rc_ = m;
    rc_watch_.got(std::chrono::steady_clock::now());
    rc_auto_ok_ = rc_auto_now();
    if (!rc_auto_ok_ && require_rc_ && enabled_) stop("paused", "리모컨이 오토가 아님 (SWB) — 다시 오토로 바꾸고 /explore/enable true", true);
  }

  // 20 Hz: 입력 끊김 · 리모컨 끊김 · 닿음 뒤 저절로 켜기
  void check_inputs() {
    const rclcpp::Time t = now();
    if (nav_gh_ && nav_gh_->is_canceling()) nav_end(false, "취소됨");
    if (!running()) poll_class();   // 꺼진 동안 받은 지시도 클래스 답을 받음 (도는 동안은 걸음마다 decide 가 — 시뮬과 같은 차례)
    if (sub_rc_ && rc_watch_.want_resub(std::chrono::steady_clock::now(), sub_rc_->get_publisher_count(), rc_resub_s_)) {
      RCLCPP_WARN(get_logger(), "/rc_state 발행자는 있는데 %.1f s 넘게 못 받음 — 구독을 새로 만듦 (%s)", rc_resub_s_, rc_info().c_str());
      subscribe_rc();
    }
    if (require_rc_ && enabled_ && !rc_auto_now()) stop("paused", "/rc_state 가 안 옴(" + std::to_string((int)std::lround(rc_timeout_ * 1000)) + " ms 넘게) 또는 오토 아님 — /explore/enable true 로 다시", true);
    const bool stale = (last_scan_t_.nanoseconds() == 0 || (t - last_scan_t_).seconds() > input_timeout_) ||
                       (last_tf_t_.nanoseconds() == 0 || (t - last_tf_t_).seconds() > input_timeout_) ||
                       (odom_t_.nanoseconds() == 0 || (t - odom_t_).seconds() > input_timeout_);
    if (running() && stale) {
      if (!stale_) RCLCPP_WARN(get_logger(), "입력 끊김 (라이다·TF·오도메트리 %.2f s 넘게) — 명령 0", input_timeout_);
      stale_ = true;
      send_zero("입력 끊김");
    } else if (stale_ && !stale) {
      stale_ = false;
      RCLCPP_INFO(get_logger(), "입력 돌아옴");
    }
    if (!enabled_ && contact_t_ >= 0.0 && contact_resume_s_ > 0.0 && t.seconds() - contact_t_ >= contact_resume_s_ && !finished_ && (!require_rc_ || rc_auto_now())) {
      enabled_ = true;
      contact_t_ = -1.0;
      ctl_->force_redo();
      set_state("running", "닿음 뒤 저절로 켬 (contact_resume_s)");
    }
  }

  // 깊이 카메라 숙임 점검 (1 s 마다, 켜짐·꺼짐 상관없이 — 켜기 전에 알 수 있게): 마지막 깊이 영상을 관측 깊이로 바꿔 바닥 점을 모으고 pitch_check_s 마다 맞춤.
  // 판단·명령은 안 바꿈 (설정 그대로 — 시뮬과 같은 값). 어긋나면 경고와 /explore/status 에 실측 값
  void check_pitch() {
    int dstep = 0;
    const uint16_t* dmm = depth_ ? depth_mm(&dstep) : nullptr;
    if (!dmm || !info_ || (now() - rclcpp::Time(depth_->header.stamp)).seconds() > depth_timeout_) return;
    std::vector<uint8_t> dep((size_t)mdp::obs::DEPTH_SIZE, 0);
    env_->depth_from_image(dmm, (int)depth_->width, (int)depth_->height, dstep,
                           (float)info_->k[0], (float)info_->k[4], (float)info_->k[2], (float)info_->k[5], dep.data());
    floor_fit_.add(env_->cfg(), dep.data());
    if (++pitch_n_ < std::max(1, (int)std::lround(pitch_check_s_)) || floor_fit_.size() < kPitchPts) return;   // 반들한 바닥은 1 m 밖이 구멍이라 점이 모일 때까지
    pitch_n_ = 0;
    const sim::FloorFit::Res r = floor_fit_.fit(env_->cfg());
    if (!r.ok || r.rms > 0.01) return;   // 바닥이 덜 보이거나 바닥 아닌 낮은 물체가 많음 — 판정 안 함
    const double cfg_deg = sim::cfg_pitch(env_->cfg()) * 57.2958, fit_deg = r.pitch * 57.2958;
    char b[220];
    if (std::fabs(fit_deg - cfg_deg) > pitch_check_deg_) {
      std::snprintf(b, sizeof b, "깊이 카메라 숙임 실측 %.1f° · 설정 %.1f° (높이 실측 %.3f m) — 먼 바닥이 장애물로 찍혀 후보가 사라질 수 있음: env.yaml body.camera_pitch 를 고칠 것",
                    fit_deg, cfg_deg, r.h);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000, "%s", b);
    } else {
      std::snprintf(b, sizeof b, "깊이 카메라 숙임 실측 %.1f° · 설정 %.1f° 맞음", fit_deg, cfg_deg);
      if (pitch_msg_.empty()) RCLCPP_INFO(get_logger(), "%s (바닥 점 %ld · 잔차 %.1f mm)", b, r.n, r.rms * 1000.0);
    }
    pitch_msg_ = b;
    floor_fit_.clear();
  }

  Proprio proprio() const {
    Proprio p;
    p.wheel_v = (float)odom_->twist.twist.linear.x;
    p.wheel_vy = (float)odom_->twist.twist.linear.y;
    p.wheel_w = (float)odom_->twist.twist.angular.z;
    p.gyro_z = (float)imu_->angular_velocity.z;
    p.imu[0] = (float)imu_->linear_acceleration.x;
    p.imu[1] = (float)imu_->linear_acceleration.y;
    p.imu[2] = (float)imu_->linear_acceleration.z;
    p.imu[3] = (float)imu_->angular_velocity.x;
    p.imu[4] = (float)imu_->angular_velocity.y;
    tf2::Quaternion q(imu_->orientation.x, imu_->orientation.y, imu_->orientation.z, imu_->orientation.w);
    double r, pi, yw;
    tf2::Matrix3x3(q).getRPY(r, pi, yw);
    p.imu[5] = (float)r;
    p.imu[6] = (float)pi;
    return p;
  }
  static double yaw_of(const geometry_msgs::msg::Quaternion& q) {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  // 장 도착: 장 시각의 map → base_link 가 오면 처리 (try_scans). 노드는 한 스레드라 TF 를 막고 기다리지 않고, 장과 그때의 감각 값(오도메트리·IMU·
  // 깊이 — 옛 막는 기다림 동안 바뀌지 않던 것)을 줄에 두고 tf_timeout 안에 TF 가 오면 차례대로 처리, 넘으면 그 장을 건너뜀
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr& m) {
    last_scan_t_ = now();
    if (finished_) return;
    if (!odom_ || !imu_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "오도메트리·IMU 기다림");
      return;
    }
    if (scans_.empty()) head_t_ = std::chrono::steady_clock::now();
    scans_.push_back(Pend{m, odom_, imu_, depth_, info_});
    // TF 를 기다리는 장이 쌓이면(지도 틀이 아직 없을 때 · 부하) 오래된 것부터 버림 — 안 버리면 장마다 tf_timeout 을 기다리며 몇십 초 뒤처진 장을 처리함
    // (2026-11-20 시뮬: map 틀이 늦게 생겨 16 s 뒤처진 장을 TF 캐시 밖이라 계속 건너뜀)
    while ((int)scans_.size() > scan_queue_max_) {
      scans_.pop_front();
      head_t_ = std::chrono::steady_clock::now();
    }
    if (tf_retry_ && tf_retry_->is_canceled()) tf_retry_->reset();
    try_scans();
  }
  void try_scans() {
    while (!scans_.empty()) {
      Pend& e = scans_.front();
      std::string err;
      geometry_msgs::msg::TransformStamped T;
      bool ok = false;
      const tf2::TimePoint ts = tf2_ros::fromMsg(e.scan->header.stamp);   // 기다리지 않는 BufferCore 판 (기다림 판은 TF 스레드가 있어야 함)
      if (pose_smooth_ && map_frame_ != odom_frame_) {
        // 자세 = (천천히 따라가는 map → odom 보정) ∘ odom → base_link (8 차). 지도 위치 추정(Cartographer · AMCL)의 map → odom 은 장 사이에 튐
        // (실물 bag: Cartographer yaw p95 7 ~ 9° · 최대 22°, odom 틀 0.35°) — 그 튐이 그대로 들어가면 깊이 표시 · 사람 추적 · 지역 계획기가 쌓는 짧은 창이 어긋나
        // 가짜 막힘 · 가짜 사람 · 닿음 멈춤이 됨. Nav2 가 지역 지도를 odom 틀에 두고 전역만 map 틀에 두는 것과 같은 뜻: 짧은 시간 안에서는 odom 처럼 매끈하고,
        // 길게는 map 을 따라감 (보정이 pose_smooth_snap_* 넘게 벌어지면 — 다시 위치 잡기 — 바로 맞춤)
        if (tf_buf_->canTransform(odom_frame_, base_frame_, ts, &err) && tf_buf_->canTransform(map_frame_, odom_frame_, tf2::TimePointZero, &err)) {
          try {
            const auto Tob = tf_buf_->lookupTransform(odom_frame_, base_frame_, ts);
            const auto Tmo = tf_buf_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
            const double t = rclcpp::Time(e.scan->header.stamp).seconds();
            // 로봇 자세 공간에서 견줌: 목표 = (지금 map → odom) ∘ odom → base, 지금 = (따라가는 보정) ∘ odom → base. map → odom 자체로 견주면 원점에서 먼 로봇은
            // 작은 회전에도 0.5 m 넘게 옮겨 보여 바로 맞춤이 되풀이됐음 (bag 1116 148 번). Cartographer map → odom 은 오도메트리 TF 사이를 톱니(장마다 ±10 ~ 20°)로 메움 —
            // 이 꼴은 따라가지 않고 평균만 (bag 1103_M_drive1: 20 ms 마다 2.5° 오르다 되돌아감)
            const double bx = Tob.transform.translation.x, by = Tob.transform.translation.y, bth = yaw_of(Tob.transform.rotation);
            const double cx = Tmo.transform.translation.x, cy = Tmo.transform.translation.y, cth = yaw_of(Tmo.transform.rotation);
            const auto compose = [&](double ox, double oy, double oth, double* px, double* py, double* pth) {
              *px = ox + std::cos(oth) * bx - std::sin(oth) * by;
              *py = oy + std::sin(oth) * bx + std::cos(oth) * by;
              *pth = oth + bth;
            };
            double tx, ty, tth;
            compose(cx, cy, cth, &tx, &ty, &tth);
            if (!corr_ok_) { corr_x_ = cx; corr_y_ = cy; corr_th_ = cth; corr_ok_ = true; }
            else {
              double ux, uy, uth;
              compose(corr_x_, corr_y_, corr_th_, &ux, &uy, &uth);
              const double dtc = std::clamp(t - corr_t_, 0.0, 1.0);
              const double dx = tx - ux, dy = ty - uy, dth = std::remainder(tth - uth, 2.0 * M_PI), dd = std::hypot(dx, dy);
              if (dd > pose_snap_m_ || std::fabs(dth) > pose_snap_rad_) {
                corr_x_ = cx; corr_y_ = cy; corr_th_ = cth;
                RCLCPP_INFO(get_logger(), "지도 자세가 %.2f m · %.1f° 벌어져 바로 맞춤 (다시 위치 잡기)", dd, dth * 57.2958);
              } else {
                const double sm = pose_rate_mps_ * dtc, sa = pose_rate_rps_ * dtc, k = dd > sm ? sm / dd : 1.0;
                const double nx = ux + dx * k, ny = uy + dy * k, nth = uth + std::clamp(dth, -sa, sa);
                corr_th_ = nth - bth;   // 보정 = 새 자세 ∘ (odom → base)⁻¹
                corr_x_ = nx - (std::cos(corr_th_) * bx - std::sin(corr_th_) * by);
                corr_y_ = ny - (std::sin(corr_th_) * bx + std::cos(corr_th_) * by);
              }
            }
            corr_t_ = t;
            // 지역 층 (깊이 표시 · 사람 추적)은 odom 에 붙여 둠: 그려 둔 보정(corr_app)과 지금 보정이 로봇 둘레 pose_local_r_m 안에서 칸 반 넘게 어긋나면
            // 그 차이 Δ = 지금 ∘ 그려 둔⁻¹ 만큼 옮겨 그림 (Nav2 지역 지도 = odom 틀 — 지도 보정이 바뀌어도 지역 표시는 로봇과 같이 안 움직임)
            if (!app_ok_ || !started_) { app_x_ = corr_x_; app_y_ = corr_y_; app_th_ = corr_th_; app_ok_ = true; }
            else {
              const double dth = std::remainder(corr_th_ - app_th_, 2.0 * M_PI), co = std::cos(dth), sn = std::sin(dth);
              const double dx = corr_x_ - (co * app_x_ - sn * app_y_), dy = corr_y_ - (sn * app_x_ + co * app_y_);
              const double rx = T.transform.translation.x, ry = T.transform.translation.y;   // 로봇 (새 지도 좌표) — 옛 자리와의 차이
              const double ox = co * rx - sn * ry + dx - rx, oy = sn * rx + co * ry + dy - ry;
              const double disp = std::hypot(ox, oy) + std::fabs(dth) * pose_local_r_m_;
              if (disp > 0.5 * env_->cfg().res) {
                env_->shift_local(dx, dy, dth, (float)pose_local_r_m_);
                app_x_ = corr_x_; app_y_ = corr_y_; app_th_ = corr_th_;
              }
            }
            const auto& bt = Tob.transform.translation;
            const auto& bq = Tob.transform.rotation;
            const double co = std::cos(corr_th_), sn = std::sin(corr_th_);
            const tf2::Quaternion q = tf2::Quaternion(tf2::Vector3(0, 0, 1), corr_th_) * tf2::Quaternion(bq.x, bq.y, bq.z, bq.w);
            T = Tob;
            T.header.frame_id = map_frame_;
            T.transform.translation.x = corr_x_ + co * bt.x - sn * bt.y;
            T.transform.translation.y = corr_y_ + sn * bt.x + co * bt.y;
            T.transform.translation.z = Tmo.transform.translation.z + bt.z;
            T.transform.rotation.x = q.x(); T.transform.rotation.y = q.y(); T.transform.rotation.z = q.z(); T.transform.rotation.w = q.w();
            ok = true;
          } catch (const std::exception& ex) {
            err = ex.what();
          }
        }
      } else if (tf_buf_->canTransform(map_frame_, base_frame_, ts, &err)) {
        try {
          T = tf_buf_->lookupTransform(map_frame_, base_frame_, ts);
          ok = true;
        } catch (const std::exception& ex) {
          err = ex.what();
        }
      }
      if (!ok && std::chrono::duration<double>(std::chrono::steady_clock::now() - head_t_).count() < tf_timeout_) return;   // 아직 기다림
      const Pend p = std::move(e);
      scans_.pop_front();
      head_t_ = std::chrono::steady_clock::now();
      if (!ok) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF %s → %s (장 시각) 없음: %s — 이 장 건너뜀", map_frame_.c_str(), base_frame_.c_str(), err.c_str());
        continue;
      }
      // 장이 왔을 때의 감각 값으로 처리 (그 사이 온 값은 다음 장에)
      auto o = odom_; auto i = imu_; auto d = depth_; auto f = info_;
      odom_ = p.odom; imu_ = p.imu; depth_ = p.depth; info_ = p.info;
      on_scan_tf(p.scan, T);
      odom_ = o; imu_ = i; depth_ = d; info_ = f;
    }
    if (tf_retry_) tf_retry_->cancel();   // 줄이 빔 — 다음 장이 올 때까지 쉼
  }
  // ---- 걸음 하나 (장 한 장, 0.1 s) — 위에서 아래로: 감각 → 판 끝 → 깊이 → 위층 결정 → 아래층 추종 → 명령·상태 발행
  using clk = std::chrono::steady_clock;
  static double ms_since(clk::time_point t) { return std::chrono::duration<double, std::milli>(clk::now() - t).count(); }

  void on_scan_tf(const sensor_msgs::msg::LaserScan::ConstSharedPtr& m, const geometry_msgs::msg::TransformStamped& T) {
    if (finished_) return;
    last_tf_t_ = now();
    // 꺼짐·멈춤 동안은 판을 세움: 판 시계(진척 없음·시간·닫힘)는 켠 동안만 감. 판은 처음 켤 때 시작
    if (!running()) return;
    Scan s = to_scan(*m, T);
    cur_scan_ = m;
    const Proprio p = proprio();
    const auto t0 = clk::now();
    if (!started_) scan_self_.reset();
    self_filter(s, p);
    if (!started_) start_episode(s, p);
    else if (!sense(s, p)) return;   // 판이 끝남
    if (nav_pending_) nav_begin();
    const double step_ms = ms_since(t0);
    read_depth();
    const double dec_ms = decide();
    const auto t2 = clk::now();
    // 규칙 추종기: 경로 계획 후보 (combine_run 의 act[0] — 다음 결정까지 그대로). 따라가기 · 물체로 가기는 목표 칸을 노드가 줌 — 행동 칸 0 (low_follow 의 그 칸)
    env_->set_slot(follower_.active() || goto_.active() || nav_gh_ ? 0 : ctl_->slot());   // 주행 목표도 노드가 목표 칸을 쥠
    if (nav_gh_) {   // 주행 목표: 저장 지도 벽 둘레 · 라이다 막힘 둘레 · 바닥이 보인 칸 · 라이다 빔이 지나간 칸의 깊이 표시를 걷어내고 계획
      // (nav_wall_ring_m · nav_occ_ring_m · nav_floor_tol · nav_lidar_clear_m — 앞 둘 · 마지막은 라이다 면 높이에 걸친 표시만)
      env_->mask_cam_wall();
      env_->mask_cam_near_occ((float)nav_occ_ring_m_, 3.0f);
      if (nav_lidar_clear_m_ > 0.0) env_->clear_cam_by_lidar((float)nav_lidar_clear_m_);
      clear_floor_cells();
    }
    if (nav_gh_) {   // 10 차: 움직이는 사람 둘레(최근 nav_plan_skip_s 동안 자리)는 경로 계획에서 뺌 — 지역 계획기가 예측으로 피함
      plan_skip_xy_.clear();
      const int keep = (int)std::lround(nav_plan_skip_s_ / dt());
      for (const auto& h : trail_hist_)
        if (env_->steps() - h.first <= keep) plan_skip_xy_.insert(plan_skip_xy_.end(), h.second.begin(), h.second.end());
      env_->set_plan_skip(plan_skip_xy_.data(), (int)(plan_skip_xy_.size() / 2), (float)nav_plan_skip_r_);
    } else {
      env_->set_plan_skip(nullptr, 0, 0.f);
    }
    env_->low_prepare();
    if (!nav_gh_ && explore_trk_sthr_ > 0.0)   // 탐사 모드도 오래 맞은 칸(가구 다리 · 모서리)을 사람 추적에서 뺌 (8 차 — 실물 bag 1116 가구 곁 가짜 사람)
      env_->update_track_persist((float)nav_trk_stau_, (float)explore_trk_sthr_, env_->cfg().lp.trk_range, true);
    if (nav_gh_) {
      env_->update_track_persist((float)nav_trk_stau_, (float)nav_trk_sthr_, env_->cfg().lp.trk_range, !static_mask_on_);
      env_->mask_cam_wall();
      env_->mask_cam_near_occ((float)nav_occ_ring_m_, 3.0f);
      if (nav_lidar_clear_m_ > 0.0) env_->clear_cam_by_lidar((float)nav_lidar_clear_m_);
      clear_floor_cells();
      clear_mover_trails();
      // 경로 미리 보기: 지금 경로 앞쪽이 새로 막혔으면(깊이로 막 본 낮은·매달린 것 · 사람) 다음 계획 차례를 기다리지 않고 바로 다시 짬
      if (nav_.active() && env_->steps() - nav_check_at_ >= (int)std::lround(nav_check_s_ / dt())) {
        nav_check_at_ = env_->steps();
        if (env_->path_ahead_blocked((float)nav_check_from_m_, (float)nav_check_dist_m_)) {
          env_->force_replan();
          env_->low_prepare();
          ++nav_checks_;
        }
      }
    }
    add_sonar();
    const double obs_ms = ms_since(t2);
    float v = 0.f, w = 0.f;
    if (running() && !(nav_gh_ && nav_cphase_ == 1)) env_->low_act(&v, &w);
    else env_->hold();   // 멈춤: 명령 0 (주행 목표 닿음 뒤 기다림도)
    if (nav_log_) {   // 진단: 주행 목표 걸음마다 한 줄
      const sim::EnvState& e = env_->state();
      const sim::EnvBatch& b = env_->batch();
      // 끼임 원인 칸: 지금 패딩 발자국이 걸림 · 물러나기 검사 통과 · 제자리 회전 두 쪽 막힘 · 앞 틈 · 닿음 신호(s_kind)
      const int now_hit = sim::path_now_hits(b, e, 0) ? 1 : 0, bk_ok = sim::path_backup_ok(b, e, 0, 0.1f) ? 1 : 0;
      const int rp = sim::path_imminent(b, e, 0, 0.f, b.cfg.rot_w, 1e9f) ? 1 : 0, rn = sim::path_imminent(b, e, 0, 0.f, -b.cfg.rot_w, 1e9f) ? 1 : 0;
      // 지역 계획기 거리 장으로 지금 자세의 가운데 틈 (막힘 표면까지, local_planner.h lp_follow 와 같은 창) · 믿을 만한 움직이는 추적 수
      float lf = -1.f, lr = -1.f, lc = -1.f;
      if (b.cfg.lp.on) {
        const sim::MapDev& m = env_->map();
        const sim::EnvCfg& c = b.cfg;
        const float px = e.x + e.ex, py = e.y + e.ey, pth = e.th + e.eth;
        const sim::LpWin lw = sim::lp_window(c, m, px, py, pth);
        std::vector<float> D(sim::kLpW * sim::kLpW);
        sim::lp_field(b, e, 0, lw, D.data());
        bool o = false;
        lc = sim::lp_dist(c, m, lw, D.data(), px, py, &o);
        lf = c.lp.hard_r;
        int nm = 0;
        for (int i = 0; i < sim::kTrk; ++i) {
          float a, b2, cc, d;
          nm += sim::lp_mover(c.lp, e.trk, i, &a, &b2, &cc, &d) ? 1 : 0;
        }
        lr = (float)nm;
      }
      std::fprintf(nav_log_, "%d\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d%d\t%.3f\t%d\t%d\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f", e.step, e.x, e.y, e.th, v, w,
                   (int)env_->low_ep().kind, e.p_n, e.goal_cell, e.p_blk, e.p_rec, nav_cphase_, nav_gh_ ? 1 : 0, now_hit, bk_ok, rp, rn,
                   sim::front_gap(b, e, 0), e.contact, e.s_kind, e.ex, e.ey, lf, lr, lc);
      // 8 차 덧칸: 장 시각 (s) · 추적 (hit > 0) 마다 x y vx vy hit 움직임(1 = 예측에 씀)
      std::fprintf(nav_log_, "\t%.2f", rclcpp::Time(m->header.stamp).seconds());
      for (int i = 0; i < sim::kTrk; ++i) {
        if (e.trk.hit[i] <= 0) continue;
        float a, b2, cc, d;
        const int mv = sim::lp_mover(b.cfg.lp, e.trk, i, &a, &b2, &cc, &d) ? 1 : 0;
        if (!mv) { a = e.trk.x[i]; b2 = e.trk.y[i]; cc = e.trk.vx[i]; d = e.trk.vy[i]; }   // 움직임이 아니면 lp_mover 가 안 채움 — 칼만 값
        std::fprintf(nav_log_, "\t%.2f %.2f %.2f %.2f %d %d", a, b2, cc, d, e.trk.hit[i], mv);
      }
      std::fputc('\n', nav_log_);
    }
    if (trk_diag_) {   // 진단: 장 시각 · 지도 자세 · 점마다 "각도칸 x y 비트" (RobotEnv::track_point)
      const sim::EnvState& e = env_->state();
      std::fprintf(trk_diag_, "%.2f\t%.3f\t%.3f\t%.3f\t%d", rclcpp::Time(m->header.stamp).seconds(), e.x + e.ex, e.y + e.ey, e.th + e.eth, nav_gh_ ? 1 : 0);
      for (int k = 0; k < mdp::obs::LIDAR_BINS; ++k) {
        float x, y;
        const int f = env_->track_point(k, &x, &y);
        if (f >= 0) std::fprintf(trk_diag_, "\t%d %.3f %.3f %d", k, x, y, f);
      }
      std::fputc('\n', trk_diag_);
    }
    publish_cmd(m->header.stamp, v, w);
    publish_plan_viz(m->header.stamp);
    if (nav_gh_ && nav_.active() && env_->steps() % 2 == 0) {
      auto fb = std::make_shared<Nav::Feedback>();
      const sim::EnvState& e = env_->state();
      fb->current_pose.header.frame_id = map_frame_;
      fb->current_pose.header.stamp = m->header.stamp;
      fb->current_pose.pose.position.x = e.x;
      fb->current_pose.pose.position.y = e.y;
      fb->current_pose.pose.orientation.z = std::sin(0.5 * e.th);
      fb->current_pose.pose.orientation.w = std::cos(0.5 * e.th);
      fb->distance_remaining = std::hypot(nav_.gx() - e.x, nav_.gy() - e.y);
      fb->navigation_time = rclcpp::Duration::from_seconds((now() - nav_t0_).seconds());
      nav_gh_->publish_feedback(fb);
    }
    publish_status(step_ms, obs_ms, dec_ms, v, w);
  }

  // 계획 지도 · 경로 · 지역 계획기 궤적 · 발자국 (머리말 viz). 궤적 · 발자국은 걸음마다(작음), 지도 · 경로는 viz_period_s 마다
  // 사람 추적 표시 (/explore/people, 8 차): 움직이는 사람(예측에 쓰는 추적)은 주황 원기둥 + 예측 길(지역 계획기 지평 동안 등속 — 선) ·
  // 아직 움직임으로 안 본 추적은 회색 작은 원. 걸음마다 다 지우고 새로
  void publish_people(const builtin_interfaces::msg::Time& stamp) {
    const sim::EnvState& e = env_->state();
    const sim::EnvBatch& b = env_->batch();
    const sim::LpCfg& L = b.cfg.lp;
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker del;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);
    int id = 0;
    const auto mk = [&](int type, const char* ns) {
      visualization_msgs::msg::Marker k;
      k.header.frame_id = map_frame_;
      k.header.stamp = stamp;
      k.ns = ns;
      k.id = id++;
      k.type = type;
      k.action = visualization_msgs::msg::Marker::ADD;
      k.pose.orientation.w = 1.0;
      return k;
    };
    for (int i = 0; i < sim::kTrk; ++i) {
      if (e.trk.hit[i] <= 0) continue;
      float x, y, vx, vy;
      const bool mv = sim::lp_mover(L, e.trk, i, &x, &y, &vx, &vy);
      if (!mv) {
        auto k = mk(visualization_msgs::msg::Marker::CYLINDER, "track");
        k.pose.position.x = e.trk.x[i]; k.pose.position.y = e.trk.y[i]; k.pose.position.z = 0.05;
        k.scale.x = k.scale.y = 0.15; k.scale.z = 0.1;
        k.color.r = k.color.g = k.color.b = 0.6f; k.color.a = 0.6f;
        ma.markers.push_back(k);
        continue;
      }
      auto k = mk(visualization_msgs::msg::Marker::CYLINDER, "person");
      k.pose.position.x = x; k.pose.position.y = y; k.pose.position.z = 0.4;
      k.scale.x = k.scale.y = 0.5; k.scale.z = 0.8;
      k.color.r = 1.0f; k.color.g = 0.5f; k.color.b = 0.0f; k.color.a = 0.8f;
      ma.markers.push_back(k);
      // 예측 길: 지역 계획기가 보는 지평(local_planner.h — n_steps 걸음) 동안 등속
      const float T1 = (float)L.n_steps * (float)dt();
      auto ln = mk(visualization_msgs::msg::Marker::LINE_STRIP, "predict");
      ln.scale.x = 0.05;
      ln.color.r = 1.0f; ln.color.g = 0.5f; ln.color.b = 0.0f; ln.color.a = 0.9f;
      const auto pt = [&](float px, float py) { geometry_msgs::msg::Point q; q.x = px; q.y = py; q.z = 0.02; ln.points.push_back(q); };
      pt(x, y);
      pt(x + vx * T1, y + vy * T1);
      ma.markers.push_back(ln);
    }
    pub_people_->publish(ma);
  }
  void publish_plan_viz(const builtin_interfaces::msg::Time& stamp) {
    if (!viz_on_ || !env_) return;
    const sim::EnvState& e = env_->state();
    const sim::EnvBatch& b = env_->batch();
    const sim::EnvCfg& c = b.cfg;
    const sim::MapDev& m = env_->map();
    {   // 발자국 (지도 자세)
      geometry_msgs::msg::PolygonStamped fp;
      fp.header.frame_id = map_frame_;
      fp.header.stamp = stamp;
      const float co = std::cos(e.th + e.eth), si = std::sin(e.th + e.eth), hl = c.half_len, hw = c.half_wid;
      const float cx[4] = {hl, -hl, -hl, hl}, cy[4] = {hw, hw, -hw, -hw};
      for (int k = 0; k < 4; ++k) {
        geometry_msgs::msg::Point32 q;
        q.x = e.x + e.ex + co * cx[k] - si * cy[k];
        q.y = e.y + e.ey + si * cx[k] + co * cy[k];
        fp.polygon.points.push_back(q);
      }
      pub_footprint_->publish(fp);
    }
    if (const float* V = env_->lp_viz()) {   // 고른 궤적
      nav_msgs::msg::Path P;
      P.header.frame_id = map_frame_;
      P.header.stamp = stamp;
      const int n = running() ? (int)V[0] : 0;
      for (int k = 0; k < n; ++k) {
        geometry_msgs::msg::PoseStamped q;
        q.header = P.header;
        q.pose.position.x = V[1 + 2 * k];
        q.pose.position.y = V[2 + 2 * k];
        q.pose.orientation.w = 1.0;
        P.poses.push_back(q);
      }
      pub_lp_traj_->publish(P);
    }
    if (pub_people_) publish_people(stamp);
    if (env_->steps() - viz_at_ < (int)std::lround(viz_period_s_ / dt())) return;
    viz_at_ = env_->steps();
    {   // A* 경로 (웨이포인트)
      nav_msgs::msg::Path P;
      P.header.frame_id = map_frame_;
      P.header.stamp = stamp;
      for (int k = std::max(0, e.p_i); k < e.p_n; ++k) {
        geometry_msgs::msg::PoseStamped q;
        q.header = P.header;
        q.pose.position.x = m.ox + (e.wp[2 * k] + 0.5f) * c.res;
        q.pose.position.y = m.oy + (e.wp[2 * k + 1] + 0.5f) * c.res;
        q.pose.orientation.w = 1.0;
        P.poses.push_back(q);
      }
      pub_plan_path_->publish(P);
    }
    // 계획 지도 (로봇 둘레 창)
    int rcx, rcy;
    sim::cell_of(c, m, e.x + e.ex, e.y + e.ey, &rcx, &rcy);
    const int R = (int)std::lround(viz_range_m_ / c.res);
    const int x0 = std::max(0, rcx - R), y0 = std::max(0, rcy - R), x1 = std::min(m.gw - 1, rcx + R), y1 = std::min(m.gh - 1, rcy + R);
    if (x1 < x0 || y1 < y0) return;
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = map_frame_;
    g.header.stamp = stamp;
    g.info.resolution = c.res;
    g.info.width = x1 - x0 + 1;
    g.info.height = y1 - y0 + 1;
    g.info.origin.position.x = m.ox + x0 * c.res;
    g.info.origin.position.y = m.oy + y0 * c.res;
    g.info.origin.orientation.w = 1.0;
    g.data.assign((size_t)g.info.width * g.info.height, 0);
    const uint8_t lb = env_->lidar_bits();
    uint8_t below = 0;   // 라이다 면 아래 높이 칸 비트
    for (int k = 0; k < c.cam_nz; ++k)
      if (c.cam_min_h + (k + 1) * (c.cam_max_h - c.cam_min_h) / c.cam_nz <= c.lidar_z) below |= (uint8_t)(1u << k);
    const uint8_t* V = env_->cam_layer();
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) {
        const int16_t l = b.lmap[(size_t)y * c.size + x];
        int8_t v = mdp::cell_class(l) == mdp::kUnk ? -1 : 0;
        if (mdp::cell_class(l) == mdp::kOcc) v = 100;
        else if (sim::path_lethal(b, e, 0, x, y, rcx, rcy) && (!V || !V[(size_t)y * c.size + x])) v = 99;
        else if (V && V[(size_t)y * c.size + x]) {
          const uint8_t bits = V[(size_t)y * c.size + x];
          v = (bits & lb) ? 50 : ((bits & ~below) == 0 ? 90 : 70);
        }
        g.data[(size_t)(y - y0) * g.info.width + (x - x0)] = v;
      }
    {   // 사람 예측 칸: 믿을 만한 움직이는 추적의 지평 동안 예측 중심 (0.1 s 마다) 둘레 사람 반지름 0.25 m
      const float T = (float)c.lp.n_steps * dt();
      for (int i = 0; i < sim::kTrk; ++i) {
        float px, py, vx, vy;
        if (!sim::lp_mover(c.lp, e.trk, i, &px, &py, &vx, &vy)) continue;
        for (float t = 0.f; t <= T + 1e-3f; t += (float)dt()) {
          const float qx = px + vx * t, qy = py + vy * t;
          for (int dy = -5; dy <= 5; ++dy)
            for (int dx = -5; dx <= 5; ++dx) {
              if ((dx * dx + dy * dy) * c.res * c.res > 0.0625f) continue;
              int gx, gy;
              if (sim::cell_of(c, m, qx + dx * c.res, qy + dy * c.res, &gx, &gy) < 0 || gx < x0 || gy < y0 || gx > x1 || gy > y1) continue;
              int8_t& d = g.data[(size_t)(gy - y0) * g.info.width + (gx - x0)];
              if (d < 30) d = 30;
            }
        }
      }
    }
    pub_plan_map_->publish(g);
  }

  Scan to_scan(const sensor_msgs::msg::LaserScan& m, const geometry_msgs::msg::TransformStamped& T) const {
    Scan s;
    s.ranges.assign(m.ranges.begin(), m.ranges.end());
    s.intensities.assign(m.intensities.begin(), m.intensities.end());
    s.angle_min = m.angle_min;
    s.angle_increment = m.angle_increment;
    s.time_increment = m.time_increment;
    s.x = (float)T.transform.translation.x;
    s.y = (float)T.transform.translation.y;
    s.th = (float)yaw_of(T.transform.rotation);
    s.w = (float)imu_->angular_velocity.z;
    return s;
  }

  // 라이다 자기 몸 점을 장에서 뺌 (RobotEnv · 녹화에 들어가기 전 — scan_self.h). 알림: 켤 때 외운 것 한 번 · 몸 안 점(자기 몸 거름이 안 도는 표시) 5 s 마다
  void self_filter(Scan& s, const Proprio& p) {
    scan_self_.apply(env_->cfg(), p, (float)dt(), s);
    if (scan_self_.just_done()) {
      if (scan_self_.rejected())
        RCLCPP_WARN(get_logger(), "켤 때 몸 곁 %.0f cm 안 라이다 점이 %.2f m 넘게 퍼짐 — 자기 몸이 아니라고 봄 (벽·물체에 붙여 켰으면 떼고 다시 켤 것)",
                    scan_self_.cfg().zone * 100.0, scan_self_.cfg().max_extent);
      else if (scan_self_.n_points() > 0) {
        char b[512];
        std::snprintf(b, sizeof b, "켤 때 몸 곁 라이다 점을 자기 몸으로 봄 (판 끝까지 뺌): 자리 %d 곳 · 라이다 방위 %.0f ~ %.0f° · 몸통에서 %.3f ~ %.3f m · 크기 %.3f m — "
                      "선·부품이면 정리하고(bringup scan_self_filter), 실제 물체면 치우고 다시 켤 것", scan_self_.n_points(), scan_self_.deg_lo(), scan_self_.deg_hi(),
                      scan_self_.gap_lo(), scan_self_.gap_hi(), scan_self_.extent());
        self_msg_ = b;
        RCLCPP_WARN(get_logger(), "%s", b);
      }
    }
    if (scan_self_.n_body() > 0) {
      ++n_self_body_scans_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "라이다 장에 몸통 안 점 %d 개 — 뺌 (bringup scan_self_filter 가 안 도는지 확인)", scan_self_.n_body());
    }
    n_self_drop_ += scan_self_.n_body() + scan_self_.n_self();
  }

  // 판 시작 (시뮬 리셋 관측 — 장 없음): 관측·결정만
  void start_episode(const Scan& s, const Proprio& p) {
    env_->reset(s.x, s.y, s.th, p, -2.f * s.angle_min);
    // 걸음 수로 잰 표시는 판마다 0 부터 (RobotEnv::reset 이 걸음 수를 0 으로) — 안 되돌리면 앞 판 걸음 수만큼 계획 지도 발행 · 경로 미리 보기 · 다시 계획 차례가 꺼졌음
    // (8 차, 실물 bag 1103_M_drive3: 탐사가 56.6 s 에 끝나 다시 켠 뒤 79 s 까지 /explore/plan_map 이 안 나옴)
    viz_at_ = -1000000;
    nav_check_at_ = -1000000;
    nav_kick_ = -1000000;
    nav_np_from_ = -1;
    if (nav_look_until_ >= 0) nav_look_until_ = 0;
    nav_cwait_from_ = 0;
    trail_hist_.clear();
    const sim::MapDev& md = env_->map();
    world_.gw = md.gw; world_.gh = md.gh; world_.ox = md.ox; world_.oy = md.oy;
    ctl_->restart();   // 새 판: 위층 피하는 칸·목표도 처음부터
    if (dec_up_) dec_up_->restart();
    ctl_->set_geom(md.gw, env_->cfg().res);
    if (rec_) rec_->reset(s.x, s.y, s.th, p, -2.f * s.angle_min, RobotEnv::Window{md.ox, md.oy, md.gw, md.gh});
    started_ = true;
    rerun_idle_ = 0;
    if (rerun_ && map_) {   // 다시 켬: 지금까지 만든 지도(/map)로 로봇 지도의 모르는 칸을 채움 — 남은 프론티어가 없으면 제자리 회전을 길게 안 하고 끝냄
      // 빈 칸 문턱 64: 막힘(≥ 65)이 아닌 아는 칸은 모두 빈 칸 — 로봇 지도도 "건드렸는데 막힘 아님" 을 빈 칸으로 본다 (mdp/frontier.h). 저장 지도용 25 를 쓰면
      // Cartographer(miss 0.49 — 0.25 까지 빔 약 27 번)가 막 그린 빈 칸이 거의 다 빠져 이미 본 곳에 프론티어가 남음 (Webots 2026-11-23: 25 → 0 칸 · 64 → 5663 칸, reports explore_speed2)
      const auto& mi = map_->info;
      const int n = env_->prime_map(map_->data.data(), (int)mi.width, (int)mi.height, (float)mi.resolution, (float)mi.origin.position.x,
                                    (float)mi.origin.position.y, 65, 64, (int16_t)(mdp::kOccL + env_->cfg().l_hit), (int16_t)(2 * env_->cfg().l_miss));
      RCLCPP_INFO(get_logger(), "다시 켬: /map 으로 모르는 칸 %d 개를 채움", n);
    }
    RCLCPP_INFO(get_logger(), "시작 자세 (%.2f, %.2f, %.1f°) — 지도 창 %.1f m", s.x, s.y, s.th * 57.2958, md.gw * env_->cfg().res);
  }

  // 감각 한 걸음 (지도·관측) + 닿음 · 물체로 가기 · 지시 감독 · 판 끝. 판이 끝나면 false
  bool sense(const Scan& s, const Proprio& p) {
    if (rec_) rec_->step(p, s);
    env_->step(p, s);
    const sim::EnvState& e = env_->state();
    const bool nav_on = nav_gh_ != nullptr;   // 주행 목표 중: 탐사 판 끝(닫힘 · 진척 없음 · 대충 다 앎)은 안 봄
    // 닿음 (시뮬 contact.h sense_step — e.contact = 닿음 신호 & con_mask): 멈추고 끔
    if (e.contact && running() && nav_gh_ && nav_contacts_ < nav_contact_max_) {   // 목표를 받은 첫 걸음(아직 nav_begin 전)도
      // 주행 목표: 닿으면 목표를 버리지 않고 멈춤 → 닿음 신호가 nav_contact_clear_s 동안 없으면(사람이 비킴 등) 다시 계획 — 뒤로 물러나지 않음
      // (Nav2 기본 BT 복구 차례 ClearCostmap → Spin → Wait 5 s → BackUp 중 기다림 · 다시 계획. 지역 계획기가 제자리 회전 · 앞으로 빠져나옴). 목표 하나에 nav_contacts 번까지
      if (nav_cphase_ != 1) {
        ++nav_contacts_;
        nav_cphase_ = 1;
        nav_cwait_from_ = e.step;
        RCLCPP_WARN(get_logger(), "주행 목표: 닿음 (신호 %d) — 멈추고 기다림 (%d/%d)", e.s_kind, nav_contacts_, nav_contact_max_);
      }
      nav_cclear_ = 0;
    } else if (e.contact && running()) {
      contact_t_ = now().seconds();
      char b[200];
      std::snprintf(b, sizeof b, "닿음 (신호 %d: 라이다 1 · 깊이 2 · 멈춤 4 · 지도 8 · 사람 16 · 바퀴·자이로 32 · 가속 64, 가속 %.1f m/s²) — %s", e.s_kind, e.a_h,
                    contact_resume_s_ > 0.0 ? "멈춤, 잠시 뒤 저절로 켬" : "멈춤, /explore/enable true 로 다시");
      stop("paused", b, true);
    }
    // 물체로 가기 (task_sup.h): 닿으면 물체 쪽으로 돌아 선 뒤 끝 (goto_resume 이면 탐사 이어 감, 아니면 멈춤), 못 가면 그 물체를 잠시 빼고 다시 물음
    if (goto_.active() && running()) {
      const tsk::Ev ev = goto_.step(now().seconds(), e.x + e.ex, e.y + e.ey, e.th + e.eth, e.goal_cell >= 0 && e.p_n <= 0,
                                    tsk::path_end(e, world_.ox, world_.oy, env_->cfg().res, env_->cfg().goal_tol));
      if (ev == tsk::kArrived) finish_goto();
      else if (ev == tsk::kFailed) fail_goto();
    }
    if (nav_.active() && running() && nav_cphase_ != 0) {   // 닿음 뒤 재출발 단계
      const double tn = now().seconds();
      nav_at_ = tn;   // 기다리는 · 물러나는 동안은 진척 시계를 새로
      if (nav_cphase_ == 1) {
        if (!e.contact) ++nav_cclear_;
        const bool clear = nav_cclear_ >= (int)std::lround(nav_contact_clear_s_ / dt());
        const bool timeout = e.step - nav_cwait_from_ >= (int)std::lround(nav_contact_wait_s_ / dt());
        if (clear || timeout) {
          env_->force_replan();
          nav_cphase_ = 0;
          RCLCPP_INFO(get_logger(), "주행 목표: 닿음 %s — 다시 계획", clear ? "원인이 사라짐" : "기다림 시간 끝");
        }
      }
    }
    if (nav_.active() && running()) {   // 주행 목표: 닿으면 목표 방향으로 돈 뒤 끝, 못 가면(막힘 · 경로 없음) 못 감
      const tsk::Ev ev = nav_.step(now().seconds(), e.x + e.ex, e.y + e.ey, e.th + e.eth, e.goal_cell >= 0 && e.p_n <= 0,
                                   tsk::path_end(e, world_.ox, world_.oy, env_->cfg().res,
                                                 nav_.params().band_s > 0.f ? nav_.params().reach_m + 0.02f : env_->cfg().goal_tol));
      const double tn = now().seconds();
      if (std::hypot(e.x - nav_ax_, e.y - nav_ay_) > nav_prog_m_) { nav_ax_ = e.x; nav_ay_ = e.y; nav_at_ = tn; }
      if (ev == tsk::kArrived) nav_end(true, "도착");
      else if (e.p_gaveup > nav_gave0_ && nav_retries_ >= nav_retry_max_) nav_end(false, "아래층이 막힘 복구(다시 계획 · 회전)를 다 쓰고 포기");
      else if (e.p_gaveup > nav_gave0_) {   // 아래층은 포기했지만 다시 짤 수가 남음 — 포기 목록을 비우고 다시
        env_->clear_gaveup();
        nav_gave0_ = e.p_gaveup;
        env_->force_replan();
        ++nav_retries_;
        RCLCPP_INFO(get_logger(), "주행 목표: 아래층 포기 — 다시 계획 (%d/%d)", nav_retries_, nav_retry_max_);
      }
      else if (tn - nav_at_ > nav_prog_s_) nav_end(false, "진척 없음 (움직인 거리)");
      else if (nav_timeout_s_ > 0.0 && tn - nav_t0_.seconds() > nav_timeout_s_) nav_end(false, "시간 한도");
      else if (ev == tsk::kFailed) nav_end(false, nav_.why());
    }
    if (nav_on) {
      // 아래층 결정이 끝나 쉬는데(경로 끝 · 막힘 신호) 목표에 못 닿았으면 다시 결정하게 함 — 탐사에서는 위층이 새 목표로 이 일을 함
      // 경로 없음 · 충돌 검사 막힘 · 회전 막힘이 nav_stuck_replan_s 이어지면 다시 계획 (물러나기 없음 — 지역 계획기는 제자리에서 돌 수 있는 곳에만 서므로
      // 돌아서 앞으로 빠져나옴, local_planner.h 불변 조건)
      const int lk = env_->low_ep().kind;
      if (lk == sim::kLowNoPath || lk == sim::kLowImm || lk == sim::kLowRotBlocked) {
        if (nav_np_from_ < 0) nav_np_from_ = e.step;
        if (e.step - nav_np_from_ >= (int)std::lround(nav_stuck_replan_s_ / dt())) {
          nav_np_from_ = -1;
          if (lk == sim::kLowNoPath && nav_looks_ < nav_look_max_ && nav_look_until_ < 0) {
            // 경로 없음: 목표 쪽을 바라봄 (Nav2 BT Spin 복구 자리) — 깊이 층은 카메라가 본 곳만 지우므로, 카메라 시야 밖(옆 · 뒤)에 남은 지나간 사람 자취 ·
            // 번짐이 길을 막으면 그쪽을 봐야 바닥 칸 지움이 걷어냄 (Webots 7 차 첫 판: 막다른 칸 입구의 사람 자취로 경로 없음 15 s)
            nav_look_until_ = e.step + (int)std::lround(nav_look_s_ / dt());
            ++nav_looks_;
            RCLCPP_INFO(get_logger(), "주행 목표: 경로 없음 %.1f s — 목표 쪽 바라보기 (%d/%d)", nav_stuck_replan_s_, nav_looks_, nav_look_max_);
          } else {
            env_->force_replan();
            RCLCPP_INFO(get_logger(), "주행 목표: 막힘(아래층 분류 %d) %.1f s — 다시 계획", lk, nav_stuck_replan_s_);
          }
        }
      } else {
        nav_np_from_ = -1;
      }
      if (nav_look_until_ >= 0) {
        nav_at_ = now().seconds();   // 바라보는 동안은 진척 시계를 새로
        const float err = std::remainder(std::atan2(nav_.gy() - (e.y + e.ey), nav_.gx() - (e.x + e.ex)) - (e.th + e.eth), 6.2831853f);
        if (e.step >= nav_look_until_ || std::fabs(err) < env_->cfg().face_tol) {   // 다 봤으면 다시 계획
          nav_look_until_ = -1;
          apply_nav_cmd();
          env_->force_replan();
        }
      }
      // 1 s 에 한 번까지 (다시 짜도 못 가면 path_recovery 의 막힘 판정이 쌓여 물러나기 → 포기 → 못 감)
      if (nav_.active() && running() && (env_->low_ep().hold != 0 || env_->low_rl().stall) && e.step - nav_kick_ >= lp_.decide_steps) {
        env_->force_replan();
        nav_kick_ = e.step;
      }
      ctl_->after_step(e, env_->low_rl(), env_->low_ep());
      return true;
    }
    if (instr_.active() && running()) {   // 지시 감독: 실패가 잇따르거나 시간이 넘으면 멈추고 알림
      if (const char* g = instr_.give_up(now().seconds())) {
        end_follow("");
        end_goto();
        instr_.stop();
        say_goto(std::string(std::strcmp(g, "could not reach") == 0 ? "못 감: " : "못 찾음: ") + instruction_ + " — " + g);
        stop("paused", std::string("지시를 끝내지 못함 (") + g + ")", true);
      }
    }
    // 다시 켠 판: rerun_idle_max_s 안에 위층이 "후보 0 · 모두 구멍"(대충 다 앎 판정의 시작)이면 10 s 를 기다리지 않고 바로 끝 (이미 다 돈 지도에서
    // 제자리 회전·구멍 훑기를 10 s 넘게 하던 것 — 2026-11-23 시연). 그 안에 아니면 보통 탐사 규칙 그대로. 처음 켠 판(시뮬과 같은 길)은 안 건드림
    if (rerun_) {
      if (nav_gh_ || goto_.active() || follower_.active()) {
        rerun_ = false;
      } else if (ctl_->rough_since() >= 0) {   // 지도를 채운 뒤 첫 결정부터 "후보 0 · 모두 구멍" — 10 s 기다리지 않고 끝
        rerun_ = false;
        finish("끝: 다시 켰지만 갈 곳(프론티어)이 없음 — 이미 다 돎");
        return false;
      } else if (++rerun_idle_ * dt() > rerun_idle_max_s_) {
        rerun_ = false;   // 그만큼 지나도 "후보 0" 이 아니면 갈 곳이 있음 — 보통 탐사 규칙
      }
    }
    // 판 끝 (시뮬 finish_step 의 합친 탐사 규칙 — combine_run.cpp:1270). 물체로 가는 중이면 끝내지 않음
    if (goto_.active() || follower_.active()) {
    } else if (ctl_->rough_done(e.step) && instr_.active()) {   // 지시가 남았는데 "대충 다 앎": 판을 끝내지 않고 물체 후보로 (판단 모델에 물음), 물체도 없으면 못 찾음
      if (!dec_up_ || !objects_ || map_objects().empty()) {
        instr_.stop();
        say_goto("못 찾음: " + instruction_ + " — 다 탐사했는데 지도에 맞는 물체가 없음");
        stop("paused", "지시를 끝내지 못함 (다 탐사함)", true);
      } else if (!dec_up_->waiting() && e.step % lp_.decide_steps == 0) dec_up_->ask("exploration is done but the instruction is not");
    } else if (ctl_->rough_done(e.step)) {   // 후보 모드 "대충 다 앎" 끝 (Ctl::rough_done — low_explore_check 끝 코드 11 과 같은 판정)
      finish("끝: 대충 다 앎 (후보 0 · 남은 덩어리는 대충 아는 곳 안 구멍뿐 10 s)");
      return false;
    }
    const int dn = (goto_.active() || follower_.active() || instr_.active()) ? 0 : env_->done();
    if (dn == mdp::cur::kDeclareOk || dn == mdp::cur::kNoProgress || dn == mdp::cur::kTruncated) {
      finish(dn == mdp::cur::kDeclareOk ? "끝: 지도 닫힘 + 진척 없음 10 s (시뮬 성공 판정)" : dn == mdp::cur::kNoProgress ? "끝: 지도 진척 없음 (시뮬 실패 판정)" : "끝: 시간 한도");
      return false;
    }
    ctl_->after_step(e, env_->low_rl(), env_->low_ep());   // 판단 모델도 피하는 칸 · 다시 고름은 Ctl 이 셈
    return true;
  }
  void finish(const std::string& why) {
    finished_ = true;
    stop("done", why, true);
    std_msgs::msg::Bool d;
    d.data = true;
    pub_done_->publish(d);
  }

  // 깊이 (센서 입력): 장 시각에 가까운 깊이 영상 → 관측 깊이 · 깊이 카메라 층 격자 (없거나 오래되면 0 칸 = 구멍)
  void read_depth() {
    std::vector<uint8_t> dep((size_t)mdp::obs::DEPTH_SIZE, 0), ldep((size_t)env_->layer_n(), 0);
    int dstep = 0;
    const uint16_t* dmm = depth_ ? depth_mm(&dstep) : nullptr;
    if (dmm && info_ && (now() - rclcpp::Time(depth_->header.stamp)).seconds() < depth_timeout_) {
      env_->depth_from_image(dmm, (int)depth_->width, (int)depth_->height, dstep,
                             (float)info_->k[0], (float)info_->k[4], (float)info_->k[2], (float)info_->k[5], dep.data());
      if (!ldep.empty())
        env_->layer_from_image(dmm, (int)depth_->width, (int)depth_->height, dstep,
                               (float)info_->k[0], (float)info_->k[4], (float)info_->k[2], (float)info_->k[5], ldep.data());
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "깊이 영상 없음·오래됨·16UC1·32FC1 아님 — 깊이 관측 0 (구멍)");
    }
    env_->set_depth(dep.data());
    if (rec_) rec_->depth(dep.data());
    if (!ldep.empty()) {
      env_->set_layer_depth(ldep.data());
      if (rec_) rec_->layer(ldep.data(), ldep.size());
    }
  }

  // 위층: 판단 모델 (기다리지 않음 — 요청은 비차단 소켓으로 걸음마다 조금씩, 답은 다음 걸음들에서 꺼냄) · 물체로 가기 · 따라가기.
  // 걸린 ms (꺼져 있으면 −1)
  double decide() {
    poll_class();
    if (!running()) {
      if (env_->low_cmd().follow != 0) env_->set_cmd(sim::LowCmd{-1, 0});
      return -1.0;
    }
    if (nav_gh_) {   // 주행 목표 중: 위층 쉼, 목표 칸만 (task_sup Goto — 닿으면 바라보기)
      if (nav_.active()) apply_nav_cmd();
      return 0.0;
    }
    const auto t1 = clk::now();
    const lxc::View v{&env_->cfg(), &world_, env_->lmap(), env_->trail(), env_->cam_layer(), &env_->state(), env_->cand(), (uint32_t)env_->cand_cur(), env_->reach_keep()};
    sim::LowCmd cmd;
    int why = 0;
    if (!use_dec_) {   // 규칙만 (시뮬 low_explore_check --upper cand 와 같은 차례: 결정 차례에 Ctl::decide → 후보 만들기 · cand_pick)
      if (ctl_->due(env_->state())) {
        cmd = ctl_->decide(v, fwork_, &why);
        env_->set_cmd(cmd);
        why_dec_ = why;
        publish_goal(cmd.target);
      }
      const double dec_ms = ms_since(t1);
      if (env_->state().step % lp_.decide_steps == 0) publish_cands();
      return dec_ms;
    }
    if ((!instruction_.empty() || dec_obj_always_) && objects_ && (env_->state().step % lp_.decide_steps == 0 || obj_dirty_)) {
      obj_dirty_ = false;
      dec_up_->set_known_objects(known_objects());
      dec_up_->set_objects(map_objects());   // 지도 물체 모두 (설 자리는 Upper::object_spots 가 탐사 지도에서, 칸 고르기는 Upper::pick_objects)
    }
    const bool stepped_change = dec_up_->step(v, *ctl_, *dec_cli_, &cmd, &why);
    if (stepped_change) {
      env_->set_cmd(cmd);
      why_dec_ = why;
      publish_goal(cmd.target);
    }
    if (env_->state().step % lp_.decide_steps == 0) publish_object_cands();
    if (dec_up_->take_stop_pick()) {   // 판단 모델이 멈춤 후보를 고름 ("멈춰" · "거기 서") → 따라가기 · 물체로 가기 끝, 꺼짐 (다시 켜면 이어 감)
      end_follow("");
      end_goto();
      instr_.stop();
      say_goto("판단 모델이 멈춤을 고름 — 멈춤 (지시: " + instruction_ + ")");
      stop("paused", "판단 모델이 멈춤을 고름", true);
    }
    lxd::Params::Obj pick;
    const bool picked = dec_up_->take_object_pick(&pick);
    if (follower_.active() && stepped_change) end_follow("판단 모델이 따라가기 대신 탐사 자리를 고름");
    if (goto_.active() && stepped_change) { end_goto(); say_goto("판단 모델이 물체 대신 탐사 자리를 고름"); }
    if (picked && pick.follow) {   // 판단 모델이 따라가기 후보를 고름 → 그 사람을 따라감 (목표는 노드가 쥠 — 판단 모델은 답만 받고, 사람이 많이 옮기면 다시 물음)
      end_follow("");
      follower_.start(pick.oid, pick.x, pick.y, now().seconds());
      dec_up_->set_external(true);
      char b[160];
      std::snprintf(b, sizeof b, "판단 모델이 따라가기를 고름: %s (%.2f, %.2f) — %.1f m 뒤에서 최대 %.1f m/s", pick.oid.c_str(), pick.x, pick.y, follower_.params().dist,
                    follower_.params().v_max);
      say_goto(b);
    } else if (picked) end_follow("");
    if (follower_.active()) follow_step();
    if (picked && !pick.follow) start_goto(pick);
    if (goto_.active()) apply_goto_cmd();
    if (dec_up_->n_ans() > 0 && dec_cli_->n_png() != n_png_pub_ && !dec_cli_->last_png().empty()) {   // 서버가 답한 적 있고 새 요청을 보냈으면 그 지도 그림을 RViz 로
      n_png_pub_ = dec_cli_->n_png();
      publish_dec_png(dec_cli_->last_png());
    }
    const double dec_ms = ms_since(t1);
    if (env_->state().step % lp_.decide_steps == 0) publish_cands();   // candidates: 판단 모델이 마지막으로 만든 후보 목록 그대로 (따로 안 만듦)
    return dec_ms;
  }
  // 판단 모델(또는 지시 쪽 규칙)이 물체 후보를 고름 → 그 설 자리로, 닿으면 물체를 바라보고 멈춤
  void start_goto(const lxd::Params::Obj& pick) {
    float gx = 0.f, gy = 0.f;
    const auto* d = find_object(pick.oid);
    if (!d || std::hypot(d->bbox.center.position.x - pick.x, d->bbox.center.position.y - pick.y) > 1.0) {   // 요청 뒤 물체가 지도에서 빠지거나 옮김 → 옛 자리로 안 가고 다시 물음
      say_goto("고른 물체가 지도에서 빠지거나 옮김: " + pick.oid + " — 다시 물음");
      dec_up_->ask("chosen object is gone or moved");
    } else if (env_->cell_xy(pick.vp, &gx, &gy)) {
      goto_.start(pick.oid, pick.oid, pick.cls, gx, gy, true, pick.x, pick.y, now().seconds());
      dec_up_->set_external(true);
      char b[160];
      std::snprintf(b, sizeof b, "물체 후보를 고름: %s — 설 자리 (%.2f, %.2f) 로%s", pick.oid.c_str(), gx, gy, dec_up_->n_fb_obj() > fb_obj_seen_ ? " (판단 모델 대신 규칙)" : "");
      fb_obj_seen_ = dec_up_->n_fb_obj();
      say_goto(b);
    }
  }

  // 명령 발행: 녹화 · 멈춤이면 0 · 속도 한도 → cmd_debug (dry run·debug) · /cmd_vel (실제 주행이고 켜짐·입력 정상일 때만)
  void publish_cmd(const builtin_interfaces::msg::Time& stamp, float& v, float& w) {
    if (rec_) {   // 그때 아래층 목적지도 (다시 못 내는 판단 모델 위층의 목표 — node_stats)
      float gx = NAN, gy = NAN;
      const sim::LowCmd& lc = env_->low_cmd();
      if (lc.follow != 0) env_->cell_xy(lc.target, &gx, &gy);
      rec_->act(v, w, gx, gy);
    }
    if (!running() || stale_) { v = 0.f; w = 0.f; }
    if (std::fabs(v) > max_speed_) v = v > 0.f ? (float)max_speed_ : -(float)max_speed_;   // max_speed (기본 = 시뮬 한도라 안 자름)
    geometry_msgs::msg::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    if (pub_cmd_) {
      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = stamp;
      cmd.header.frame_id = base_frame_;
      cmd.twist = t;
      pub_cmd_->publish(cmd);
    }
    if (pub_cmd_vel_ && running() && !stale_) pub_cmd_vel_->publish(t);
  }

  // /explore/status 한 줄 (10 걸음 = 1 s 마다)
  void publish_status(double step_ms, double obs_ms, double dec_ms, float v, float w) {
    sum_step_ += step_ms;
    sum_obs_ += obs_ms;
    if (dec_ms >= 0.0) { sum_dec_ += dec_ms; ++n_dec_; max_dec_ = std::max(max_dec_, dec_ms); }
    ++n_;
    if (n_ % 10 != 0) return;
    std_msgs::msg::String st;
    char buf[512];
    const sim::LowCmd& lc = env_->low_cmd();
    std::snprintf(buf, sizeof(buf), "%s (%s) · 리모컨 %s · 걸음 %d · 목표 칸 %d%s · 명령 v %.2f ω %.2f · 결정 %ld 통과 %ld 막힘 %ld · 평균 ms: 걸음 %.2f 관측 %.2f 위층 %.1f (최대 %.1f)",
                  state_.c_str(), why_.c_str(), rc_auto_now() ? "오토" : "오토 아님", env_->steps(), lc.target, why_dec_ == 2 ? " (목표 없음)" : "", v, w,
                  ctl_->n_dec(), ctl_->n_reach(), ctl_->n_stall(), sum_step_ / n_, sum_obs_ / n_, n_dec_ ? sum_dec_ / n_dec_ : 0.0, max_dec_);
    st.data = buf;
    st.data += " · " + rc_info();
    if (!pitch_msg_.empty()) st.data += " · " + pitch_msg_;
    if (n_self_drop_ > 0) st.data += " · 라이다 자기 몸 점 뺌 " + std::to_string(n_self_drop_) + " (몸 안 장 " + std::to_string(n_self_body_scans_) + ")" + (self_msg_.empty() ? "" : " — " + self_msg_);
    {   // 아래층 상태 (막힘·복구를 밖에서 보려고): 걸음 분류(low_task.h kLow*) · 쉼 · 막힘 판정 · 포기 · 물러나기 남은 걸음 · 초음파 씀/뺌
      const sim::EnvState& e = env_->state();
      char lb[200];
      std::snprintf(lb, sizeof lb, " · 아래층 분류 %d 쉼 %d 막힘판정 %d 포기 %d 물러나기 %d · 초음파 씀 %ld 뺌 %ld", (int)env_->low_ep().kind, (int)env_->low_ep().hold, (int)e.p_blk,
                    (int)e.p_gaveup, (int)e.p_rec, n_sonar_use_, n_sonar_skip_);
      st.data += lb;
    }
    if (nav_vacated_ > 0) st.data += " · 비워진 칸 " + std::to_string(nav_vacated_);
    if (!use_dec_) st.data += " · 위층 규칙 (판단 모델 끔)";
    else if (dec_up_) {
      char b2[300];
      std::snprintf(b2, sizeof b2, " · 판단 모델: 보냄 %ld 답 %ld (마지막 %.0f ms) 시간 끝 %ld 실패 %ld%s%s 후보 안 맞음 %ld 규칙 대신 %ld%s", dec_up_->n_sent(), dec_up_->n_ans(), dec_up_->last_ms(),
                    dec_up_->n_timeout(), dec_up_->n_fail(), dec_up_->last_err().empty() ? "" : " — ", dec_up_->last_err().c_str(), dec_up_->n_nomatch(), dec_up_->n_fallback(),
                    dec_up_->waiting() ? " · 기다리는 중" : "");
      st.data += b2;
    }
    pub_status_->publish(st);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "%s", st.data.c_str());
  }

  // candidates (map 틀, 결정마다): DELETEALL 뒤 후보마다 구(시점) · 글(판단 모델 글자 · 번호 · 넓이/시간) · 시점→덩어리 대표 칸 선 · 덩어리 프론티어 칸(작은 상자),
  // 색 = 보통 초록 · 지금 목표 파랑 · 실패 기억(이 번호 포기 또는 1 m 안 실패 자리) 주황 · 쉬는 덩어리 회색, 판단 모델 마지막 답 시간 글, 로봇 자취(최근 60 s, 오래될수록 옅음)
  void publish_cands() {
    if (!debug_) return;
    const cand::Out& o = ctl_->cands();
    const cand::Mem& mem = ctl_->cand_mem();
    visualization_msgs::msg::MarkerArray ma;
    const rclcpp::Time t = now();
    const auto base = [&](const char* ns, int id, int type) {
      visualization_msgs::msg::Marker mk;
      mk.header.frame_id = map_frame_;
      mk.header.stamp = t;
      mk.ns = ns;
      mk.id = id;
      mk.type = type;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.orientation.w = 1.0;
      return mk;
    };
    visualization_msgs::msg::Marker del;
    del.header.frame_id = map_frame_;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);
    const auto color = [](visualization_msgs::msg::Marker& mk, float r, float g, float b, float a) { mk.color.r = r; mk.color.g = g; mk.color.b = b; mk.color.a = a; };
    const auto pt = [&](int cell) {
      geometry_msgs::msg::Point p;
      float x = 0.f, y = 0.f;
      env_->cell_xy(cell, &x, &y);
      p.x = x; p.y = y; p.z = 0.05;
      return p;
    };
    for (size_t i = 0; i < o.c.size(); ++i) {
      const cand::Cand& c = o.c[i];
      float r = 0.1f, g = 0.8f, b = 0.2f;
      if (c.aborts > 0 || c.fail_near > 0) { r = 1.0f; g = 0.55f; b = 0.0f; }
      if (c.id == ctl_->cur_id() && ctl_->cmd().follow != 0) { r = 0.1f; g = 0.4f; b = 1.0f; }
      auto sp = base("cand", (int)i, visualization_msgs::msg::Marker::SPHERE);
      sp.pose.position = pt(c.vp);
      sp.scale.x = sp.scale.y = sp.scale.z = 0.22;
      color(sp, r, g, b, 0.9f);
      ma.markers.push_back(sp);
      const bool asked = dec_up_ && dec_up_->last_pick_id() == c.id;   // 판단 모델의 마지막 답이 고른 후보
      char buf[96];
      std::snprintf(buf, sizeof buf, "%c#%d:%.0fm2/%.0fs%s%s", 'A' + (int)i, c.id, c.gain_m2, c.t_s, c.aborts > 0 ? "!" : "", asked ? "<" : "");   // RViz 글은 빈칸이 넓어 빈칸 없이
      const double tsz = 0.30;   // 글 높이 (m) — 지도 위에서 읽히게
      const geometry_msgs::msg::Point at = pt(c.vp);
      auto bg = base("cand_text_bg", (int)i, visualization_msgs::msg::Marker::CUBE);   // 글 밑 어두운 판 (TEXT 는 배경이 없음)
      bg.pose.position = at;
      bg.pose.position.x += 0.0;
      bg.pose.position.y += 0.30;
      bg.pose.position.z = 0.30;
      bg.scale.x = 0.55 * tsz * (double)std::strlen(buf) + 0.1;
      bg.scale.y = 1.25 * tsz;
      bg.scale.z = 0.01;
      color(bg, 0.f, 0.f, 0.f, 0.65f);
      ma.markers.push_back(bg);
      auto tx = base("cand_text", (int)i, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      tx.pose.position = at;
      tx.pose.position.y += 0.30;
      tx.pose.position.z = 0.35;
      tx.scale.z = tsz;
      tx.text = buf;
      color(tx, std::min(1.f, r + 0.4f), std::min(1.f, g + 0.3f), std::min(1.f, b + 0.4f), 1.0f);   // 어두운 판 위 밝은 색
      ma.markers.push_back(tx);
      auto ln = base("cand_link", (int)i, visualization_msgs::msg::Marker::LINE_LIST);
      ln.points.push_back(pt(c.vp));
      ln.points.push_back(pt(c.anc));
      ln.scale.x = 0.02;
      color(ln, r, g, b, 0.8f);
      ma.markers.push_back(ln);
      auto cl = base("cand_frontier", (int)i, visualization_msgs::msg::Marker::CUBE_LIST);
      if (i < o.cells.size())
        for (size_t q = 0; q < o.cells[i].size(); q += 2) cl.points.push_back(pt(o.cells[i][q]));   // 2 칸마다 (메시지 크기)
      cl.scale.x = cl.scale.y = 0.05;
      cl.scale.z = 0.02;
      color(cl, r, g, b, 0.7f);
      ma.markers.push_back(cl);
    }
    {
      auto dm = base("cand_dormant", 0, visualization_msgs::msg::Marker::SPHERE_LIST);
      for (int cell : o.dormant) dm.points.push_back(pt(cell));
      dm.scale.x = dm.scale.y = dm.scale.z = 0.12;
      color(dm, 0.5f, 0.5f, 0.5f, 0.8f);
      if (!dm.points.empty()) ma.markers.push_back(dm);
    }
    if (!mem.trail.empty()) {   // 자취: 오래될수록 옅게
      auto tr = base("trail", 0, visualization_msgs::msg::Marker::LINE_STRIP);
      tr.scale.x = 0.03;
      const int n = (int)mem.trail.size();
      for (int k = 0; k < n; ++k) {
        geometry_msgs::msg::Point p;
        p.x = mem.trail[k].x; p.y = mem.trail[k].y; p.z = 0.02;
        tr.points.push_back(p);
        std_msgs::msg::ColorRGBA cc;
        cc.r = 0.8f; cc.g = 0.2f; cc.b = 0.8f; cc.a = 0.15f + 0.85f * (float)(k + 1) / n;
        tr.colors.push_back(cc);
      }
      color(tr, 0.8f, 0.2f, 0.8f, 1.0f);
      ma.markers.push_back(tr);
    }
    pub_cand_->publish(ma);
    {   // 상태 글 (화면 고정 · 어두운 바탕 — RViz TextOverlay "Candidates text"): 후보 수 · 쉬는 덩어리 · 후보 시간 · 지금 목표 · 판단 모델 마지막 답 글자·지연
      rviz_2d_overlay_msgs::msg::OverlayText ot;
      ot.action = rviz_2d_overlay_msgs::msg::OverlayText::ADD;
      ot.width = 640; ot.height = 90;
      ot.horizontal_alignment = rviz_2d_overlay_msgs::msg::OverlayText::LEFT;
      ot.vertical_alignment = rviz_2d_overlay_msgs::msg::OverlayText::TOP;
      ot.horizontal_distance = 10; ot.vertical_distance = 10;
      ot.bg_color.r = ot.bg_color.g = ot.bg_color.b = 0.f; ot.bg_color.a = 0.75f;
      ot.fg_color.r = 1.f; ot.fg_color.g = 1.f; ot.fg_color.b = 0.6f; ot.fg_color.a = 1.f;
      ot.text_size = 13.f; ot.line_width = 2; ot.font = "DejaVu Sans Mono";
      int cur_k = -1;
      for (size_t i = 0; i < o.c.size(); ++i) if (o.c[i].id == ctl_->cur_id()) cur_k = (int)i;
      const double dt_s = (double)env_->cfg().substeps * env_->cfg().dt;
      char buf[400];
      int n = std::snprintf(buf, sizeof buf, "candidates %zu  dormant %d  build %.1f ms%s\ngoal: %s", o.c.size(), o.n_dormant, o.ms, o.rotate ? "  (rotate)" : "",
                            cur_k >= 0 ? (std::string(1, (char)('A' + cur_k)) + " #" + std::to_string(ctl_->cur_id())).c_str() : "none");
      if (dec_up_) {
        const int as = dec_up_->last_ans_step();
        n += std::snprintf(buf + n, sizeof buf - (size_t)n, "\ndecider: %s #%d  %.1f s ago  latency %.1f s  ans %ld/%ld%s%s", dec_up_->last_choice().empty() ? "-" : dec_up_->last_choice().c_str(),
                           dec_up_->last_pick_id(), as >= 0 ? (env_->state().step - as) * dt_s : -1.0, dec_up_->last_ms() / 1000.0, dec_up_->n_ans(), dec_up_->n_sent(),
                           dec_up_->last_err().empty() ? "" : "  err: ", dec_up_->last_err().c_str());
        if (!dec_up_->last_trigger().empty() && n < (int)sizeof buf)
          n += std::snprintf(buf + n, sizeof buf - (size_t)n, "\nasked because: %s%s", dec_up_->last_trigger().c_str(), dec_up_->waiting() ? " (waiting)" : "");
      }
      ot.text = buf;
      if (!instruction_.empty()) ot.text += "\ngoal: " + instruction_ + " — " + goal_status_;   // 지시와 마지막 진행 (/explore/goal_status)
      pub_cand_txt_->publish(ot);
    }
  }

  // 물체 지도의 마지막으로 본 뒤 초: 물체 지도(/perception/object_map)가 낸 때 값(covariance[35]) + 그 뒤 지난 시간 (/perception/objects 는 10 Hz 로 늘 다시 나오므로 덧셈은 0.1 s 안팎)
  double seen_s_of(const vision_msgs::msg::Detection3D& d) const {
    const double age = objects_ ? std::max(0.0, (now() - rclcpp::Time(objects_->header.stamp, get_clock()->get_clock_type())).seconds()) : 0.0;
    return d.results[0].pose.covariance[35] + (objects_ && objects_->header.stamp.sec > 0 ? age : 0.0);
  }
  // 판단 모델 물체 후보 재료: 지도 물체 모두 (obj_stale_s 넘게 안 본 것 빼고), class_hint 클래스면 match 1
  std::vector<lxd::Params::Obj> map_objects() const {
    std::vector<lxd::Params::Obj> ob;
    for (const auto& d : objects_->detections) {
      if (d.results.empty()) continue;
      lxd::Params::Obj o;
      o.oid = d.id;
      o.cls = d.results[0].hypothesis.class_id;
      o.x = (float)d.bbox.center.position.x;
      o.y = (float)d.bbox.center.position.y;
      o.match = !target_class_.empty() && o.cls == target_class_ ? 1.f : 0.f;
      o.seen_s = (float)seen_s_of(d);
      if (o.seen_s > obj_stale_s_) continue;
      if (fails_.blocked(o.oid, o.cls, o.x, o.y, now().seconds())) continue;   // 못 간 물체는 잠시 뺌 (task_sup.h Fails)
      ob.push_back(o);
      if (is_follow_class(o.cls) && o.seen_s <= dec_vis_s_) { o.follow = true; ob.push_back(o); }   // 지금 보이는 사람: 따라가기 후보도
    }
    return ob;
  }
  bool is_follow_class(const std::string& c) const { for (const auto& f : follow_classes_) if (f == c) return true; return false; }
  // 따라가기 입력: 물체 지도의 따라갈 클래스 항목 (사람은 object_map 이 최신 측정으로 옮김)
  std::vector<ofl::Person> persons() const {
    std::vector<ofl::Person> v;
    if (!objects_) return v;
    for (const auto& d : objects_->detections)
      if (!d.results.empty() && is_follow_class(d.results[0].hypothesis.class_id))
        v.push_back({d.id, (float)d.bbox.center.position.x, (float)d.bbox.center.position.y, (float)seen_s_of(d)});
    return v;
  }
  // 따라가기 끝 (why 가 있으면 알림)
  void end_follow(const std::string& why) {
    if (!follower_.active() && why.empty()) return;
    follower_.stop();
    if (dec_up_) dec_up_->set_external(false);
    if (!why.empty()) say_goto(why);
  }
  // 따라가기 한 걸음: 아래층 명령을 정하고 (다시 묻기 · 포기 처리)
  void follow_step() {
    const sim::EnvState& e = env_->state();
    const float res = env_->cfg().res;
    const auto spot = [&](float x, float y, float px, float py, float* gx, float* gy) {
      const ofl::Params& fp = follower_.params();
      return ofl::spot_on_map(env_->lmap(), env_->cfg().size, world_.gw, world_.gh, world_.ox, world_.oy, res, x, y, px, py, fp.stop, fp.clear, fp.search, gx, gy);
    };
    const auto cell = [&](float x, float y) {
      const int cx = (int)std::floor((x - world_.ox) / res), cy = (int)std::floor((y - world_.oy) / res);
      return cx < 0 || cy < 0 || cx >= world_.gw || cy >= world_.gh ? -1 : cy * world_.gw + cx;
    };
    const ofl::Out o = follower_.step(now().seconds(), e.x + e.ex, e.y + e.ey, persons(), spot);
    follow_out_ = o;
    if (o.mode == ofl::kGiveUp) {
      env_->set_cmd(sim::LowCmd{-1, 1});
      end_follow("사람을 놓침: " + follower_.oid() + " — " + std::to_string((int)(follower_.params().lost_s + follower_.params().search_s)) + " s 못 찾아 멈춤");
      stop("paused", "따라가던 사람을 놓침 (찾기 시간 끝)", true);
      publish_follow();
      return;
    }
    const sim::LowCmd c = ofl::cmd_of(o, follower_.params(), cell);
    const sim::LowCmd& cur = env_->low_cmd();
    if (c.target != cur.target || c.follow != cur.follow || c.face != cur.face || c.w_idle != cur.w_idle || c.vmax != cur.vmax) {
      env_->set_cmd(c);
      publish_goal(c.target);
    }
    if (o.reask) dec_up_->ask("followed person moved");
    if (env_->state().step % lp_.decide_steps == 0) publish_follow();
  }
  // RViz candidates (ns follow): 따라가는 사람 (주황 원기둥 + 글 — 모드 · 거리), 없으면 지움
  void publish_follow() {
    if (!debug_) return;
    visualization_msgs::msg::MarkerArray ma;
    for (int k = 0; k < 2; ++k) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = now();
      m.ns = "follow";
      m.id = k;
      if (!follower_.active()) { m.action = m.DELETE; ma.markers.push_back(m); continue; }
      m.pose.position.x = follow_out_.px;
      m.pose.position.y = follow_out_.py;
      m.pose.orientation.w = 1.0;
      static const char* mn[5] = {"끔", "따라감", "섬", "찾는 중", "놓침"};
      if (k == 0) { m.type = m.CYLINDER; m.pose.position.z = 0.6; m.scale.x = m.scale.y = 0.4; m.scale.z = 1.2; m.color.r = 1.0f; m.color.g = 0.5f; m.color.a = 0.5f; }
      else {
        m.type = m.TEXT_VIEW_FACING; m.pose.position.z = 1.5; m.scale.z = 0.25; m.color.r = m.color.g = m.color.b = m.color.a = 1.0f;
        char b[96];
        std::snprintf(b, sizeof b, "%s %s %.1f m", follower_.oid().c_str(), follow_out_.searching ? mn[3] : mn[std::clamp(follow_out_.mode, 0, 4)], follow_out_.d);
        m.text = b;
      }
      ma.markers.push_back(m);
    }
    pub_cand_->publish(ma);
  }
  // 판단 모델 글에 넣을 아는 물체: 가까운 10 개 "chair-3 chair 1.2 m front-left seen 4 s" (+ " visible" — 지금 보임) — lxd::Upper::known_lines (시뮬과 같은 함수)
  std::vector<std::string> known_objects() const {
    const sim::EnvState& s = env_->state();
    std::vector<lxd::Upper::Known> k;
    for (const auto& d : objects_->detections)
      if (!d.results.empty())
        k.push_back({d.id, d.results[0].hypothesis.class_id, d.bbox.center.position.x, d.bbox.center.position.y, seen_s_of(d)});
    return lxd::Upper::known_lines(k, s.x + s.ex, s.y + s.ey, s.th + s.eth, dec_vis_s_);
  }
  // 판단 모델 요청의 물체 후보 글자 (A … — 프론티어 후보보다 앞 글자) 를 candidates 에 (ns cand_obj): 흰 바탕 원 + 글자 + 물체 이름
  void publish_object_cands() {
    if (!debug_) return;
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker del;
    del.header.frame_id = map_frame_;
    del.ns = "cand_obj";
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);
    const auto& ob = dec_up_->last_objects();
    for (size_t i = 0; i < ob.size() && (!instruction_.empty() || dec_obj_always_); ++i) {
      float x = 0.f, y = 0.f;
      if (!env_->cell_xy(ob[i].vp, &x, &y)) continue;
      for (int k = 0; k < 2; ++k) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = map_frame_;
        m.header.stamp = now();
        m.ns = "cand_obj";
        m.id = (int)i * 2 + k;
        m.pose.position.x = x;
        m.pose.position.y = y;
        m.pose.orientation.w = 1.0;
        if (k == 0) { m.type = m.CYLINDER; m.pose.position.z = 0.05; m.scale.x = m.scale.y = 0.42; m.scale.z = 0.02; m.color.r = m.color.g = m.color.b = 1.0f; m.color.a = 0.95f; }
        else { m.type = m.TEXT_VIEW_FACING; m.pose.position.z = 0.4; m.scale.z = 0.3; m.color.r = 0.1f; m.color.g = 0.1f; m.color.b = 0.1f; m.color.a = 1.0f;
               m.text = std::string(1, (char)('A' + (int)i)) + " " + ob[i].oid; }
        ma.markers.push_back(m);
      }
    }
    pub_cand_->publish(ma);
  }
  // 지도 좌표 → 탐사 지도 칸 (창 밖이면 −1)
  int xy_cell(float x, float y) const {
    const float res = env_->cfg().res;
    const int cx = (int)std::floor((x - world_.ox) / res), cy = (int)std::floor((y - world_.oy) / res);
    if (cx < 0 || cy < 0 || cx >= world_.gw || cy >= world_.gh) return -1;
    return cy * world_.gw + cx;
  }
  const vision_msgs::msg::Detection3D* find_object(const std::string& oid) const {
    if (!objects_) return nullptr;
    for (const auto& d : objects_->detections) if (d.id == oid && !d.results.empty()) return &d;
    return nullptr;
  }
  // 물체로 가기 명령 (task_sup.h — 판단 모델이 고른 물체의 설 자리 · 닿으면 물체 쪽으로 돌기)
  void apply_goto_cmd() {
    const sim::LowCmd c = goto_.cmd([this](float x, float y) { return xy_cell(x, y); });
    const sim::LowCmd& cur = env_->low_cmd();
    if (c.target != cur.target || c.follow != cur.follow || c.face != cur.face) {
      env_->set_cmd(c);
      publish_goal(c.target);
    }
  }
  void end_goto() {
    if (!goto_.active()) return;
    goto_.cancel();
    env_->set_cmd(sim::LowCmd{-1, 0});
    if (dec_up_) dec_up_->set_external(false);
  }
  void finish_goto() {
    if (dec_up_) dec_up_->set_external(false);
    env_->set_cmd(sim::LowCmd{-1, 0});
    instr_.stop();
    say_goto("도착: " + goto_.label() + (goto_resume_ ? " — 탐사를 이어 감" : " — 멈춤"));
    if (!goto_resume_) stop("paused", "물체에 도착 (goto_resume false)", true);
  }
  // 못 감 (막힘 · 경로 없음 — 뒤로 물러나지 않음): 그 물체를 잠시 후보에서 빼고 판단 모델에 다시 물음
  void fail_goto() {
    const double t = now().seconds();
    if (!goto_.oid().empty()) fails_.add(goto_.oid(), goto_.cls(), goto_.fx(), goto_.fy(), t);
    instr_.failed();
    if (dec_up_) {
      dec_up_->set_external(false);
      dec_up_->ask("could not reach " + (goto_.oid().empty() ? std::string("the spot") : goto_.oid()));
    }
    env_->set_cmd(sim::LowCmd{-1, 1});   // 목표 없음 — 다음 답까지 제자리
    char b[200];
    std::snprintf(b, sizeof b, "못 감: %s (%s) — 그 물체를 %.0f s 빼고 다시 물음 (이 지시 실패 %d/%d)", goto_.label().c_str(), goto_.why(), goto_.params().fail_ttl_s,
                  instr_.fails(), goto_.params().max_fail);
    say_goto(b);
  }
  void say_goto(const std::string& s) {
    std_msgs::msg::String m;
    m.data = s;
    pub_goal_status_->publish(m);
    goal_status_ = s;
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
  }
  void publish_goal(int cell) {
    if (!debug_) return;
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker mk;
    mk.header.frame_id = map_frame_;
    mk.header.stamp = now();
    mk.ns = "goal";
    mk.id = 0;
    float x = 0.f, y = 0.f;
    if (cell >= 0 && env_->cell_xy(cell, &x, &y)) {
      mk.type = visualization_msgs::msg::Marker::CYLINDER;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.position.x = x;
      mk.pose.position.y = y;
      mk.pose.orientation.w = 1.0;
      mk.scale.x = mk.scale.y = 0.3;
      mk.scale.z = 0.05;
      mk.color.g = 1.0f;
      mk.color.a = 0.8f;
    } else {
      mk.action = visualization_msgs::msg::Marker::DELETE;
    }
    ma.markers.push_back(mk);
    pub_goal_->publish(ma);
  }

  std::string env_yaml_, map_frame_, base_frame_, record_, state_, why_;
  bool rerun_ = false;          // 끝난 뒤 다시 켠 판 (갈 곳이 생기기 전)
  int rerun_idle_ = 0;
  double rerun_idle_max_s_ = 3.0;
  bool dry_run_ = true, enabled_ = false, started_ = false, finished_ = false, stale_ = false, require_rc_ = true, rc_auto_ok_ = false;
  double tf_timeout_ = 0.2, depth_timeout_ = 0.5, input_timeout_ = 0.3, rc_timeout_ = 0.5, contact_resume_s_ = 0.0, max_speed_ = -1.0, contact_t_ = -1.0;
  double sum_step_ = 0, sum_obs_ = 0, sum_dec_ = 0, max_dec_ = 0;
  long n_ = 0, n_dec_ = 0;
  int rc_button_ = 1, rc_auto_ = 2, why_dec_ = 0;
  sim::EnvHostCfg hc_;
  ScanSelf scan_self_;
  std::string self_msg_;
  long n_self_drop_ = 0, n_self_body_scans_ = 0;
  sim::World world_;
  std::unique_ptr<RobotEnv> env_;
  lxc::Params lp_;
  std::unique_ptr<lxc::Ctl> ctl_;
  std::unique_ptr<lxd::Upper> dec_up_;
  std::unique_ptr<DeciderClient> dec_cli_;
  std::unique_ptr<lowrec::Writer> rec_;
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_lis_;
  sensor_msgs::msg::Imu::ConstSharedPtr imu_;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  sensor_msgs::msg::Image::ConstSharedPtr depth_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  sensor_msgs::msg::Joy::ConstSharedPtr rc_;
  rclcpp::Time last_scan_t_{0, 0, RCL_ROS_TIME}, last_tf_t_{0, 0, RCL_ROS_TIME}, odom_t_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  std::shared_ptr<limo_fire_perception::SharedImageSubscription> sub_depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_rc_;
  limo_fire_explore::RcWatch rc_watch_;
  std::string rc_topic_;
  double rc_resub_s_ = 2.0;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_, pub_state_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_dec_img_;
  // 판단 모델에 보낸 PNG 를 rgb8 로 풀어 decider_image 로 (보기만 — 요청에는 손대지 않음)
  void publish_dec_png(const std::vector<uint8_t>& png) {
    if (!pub_dec_img_) return;
    png_image pi{};
    pi.version = PNG_IMAGE_VERSION;
    if (!png_image_begin_read_from_memory(&pi, png.data(), png.size())) return;
    pi.format = PNG_FORMAT_RGB;
    sensor_msgs::msg::Image im;
    im.data.resize(PNG_IMAGE_SIZE(pi));
    if (!png_image_finish_read(&pi, nullptr, im.data.data(), 0, nullptr)) { png_image_free(&pi); return; }
    im.header.stamp = now();
    im.header.frame_id = "map";
    im.width = pi.width;
    im.height = pi.height;
    im.encoding = "rgb8";
    im.step = pi.width * 3;
    pub_dec_img_->publish(im);
  }
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_goal_status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_goal_;
  std::string target_class_, goal_status_;
  ClassAsk cls_ask_;
  std::vector<std::pair<std::string, std::string>> goal_words_;   // 판단 모델 없이 "○○ 로 가": 클래스 낱말 (goal_class_words)
  limo_fire_explore::StandCfg stand_;
  std::string nav_last_why_;   // 마지막 주행 목표가 끝난 까닭 (goal_status 글)
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr self_nav_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr rule_gh_;
  std::unique_ptr<DeciderClient> cls_cli_;   // 지시 클래스 묻기 (위층 요청과 따로 — 답이 섞이지 않게)
  bool debug_ = false;
  bool use_dec_ = true;   // decider 파라미터 (false = 규칙만)
  fu::Work fwork_;        // Ctl::decide 자리 (후보 모드에선 안 씀)
  double pitch_check_deg_ = 1.0, pitch_check_s_ = 5.0;   // 깊이 카메라 숙임 점검 (check_pitch)
  int pitch_n_ = 0;
  static constexpr size_t kPitchPts = 3000;   // 맞춤에 쓸 바닥 후보 점 하한 (정지 한 장 ≈ 600 점 · 1116 강의실 ≈ 60 점)
  sim::FloorFit floor_fit_{20000};
  std::string pitch_msg_;
  rclcpp::TimerBase::SharedPtr pitch_timer_;
  double obj_stale_s_ = 600.0;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_objects_;
  vision_msgs::msg::Detection3DArray::ConstSharedPtr objects_;
  bool obj_dirty_ = false;
  ofl::Follower follower_;
  ofl::Out follow_out_;
  std::vector<std::string> follow_classes_;
  bool dec_obj_always_ = false;   // decider_obj_always
  double dec_vis_s_ = 1.0;        // decider_vis_s
  bool goto_resume_ = false;
  tsk::Goto goto_;
  tsk::Fails fails_;
  tsk::Instr instr_;
  long fb_obj_seen_ = 0;
  std::string instruction_;
  long n_png_pub_ = 0;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_done_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_goal_, pub_cand_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr pub_cand_txt_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_enable_;
  rclcpp::TimerBase::SharedPtr watchdog_, tf_retry_;
  struct Pend {   // TF 를 기다리는 장과 그때의 감각 값
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    nav_msgs::msg::Odometry::ConstSharedPtr odom;
    sensor_msgs::msg::Imu::ConstSharedPtr imu;
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
  };
  std::deque<Pend> scans_;
  int scan_queue_max_ = 3;
  // 주행 목표 서버
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_plan_map_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_plan_path_, pub_lp_traj_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_people_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr pub_footprint_;
  bool viz_on_ = true;
  double viz_period_s_ = 0.5, viz_range_m_ = 4.0;
  int viz_at_ = -1000000;
  rclcpp_action::Server<Nav>::SharedPtr nav_srv_;
  std::shared_ptr<NavGH> nav_gh_;
  tsk::Goto nav_;
  bool nav_pending_ = false, nav_face_ = true, nav_prime_ = true;
  std::string nav_dump_dir_;
  double nav_occ_ring_m_ = 0.15;
  double nav_wall_ring_m_ = 0.15, nav_stuck_replan_s_ = 1.0, nav_floor_tol_ = 0.018, nav_floor_range_ = 2.5;
  double nav_check_s_ = 0.2, nav_check_from_m_ = 0.3, nav_check_dist_m_ = 2.0, nav_lidar_clear_m_ = 3.0;
  std::string odom_frame_ = "odom";
  bool pose_smooth_ = true, corr_ok_ = false, app_ok_ = false;
  double app_x_ = 0, app_y_ = 0, app_th_ = 0, pose_local_r_m_ = 3.0;
  double pose_rate_mps_ = 0.1, pose_rate_rps_ = 0.05, pose_snap_m_ = 0.5, pose_snap_rad_ = 0.44, corr_x_ = 0, corr_y_ = 0, corr_th_ = 0, corr_t_ = 0;
  bool static_mask_on_ = false;
  int nav_floor_min_pts_ = 1;
  bool nav_people_hold_ = true, nav_track_static_ = true, nav_turn_first_ = true;
  double nav_leg_pair_m_ = 0.5, nav_leg_w_m_ = 0.25, nav_ppl_esc_m_ = 0.05;
  bool nav_ppl_escape_ = true, nav_inside_anchor_ = true;
  double nav_trk_stau_ = 10.0, nav_trk_sthr_ = 3.0, explore_trk_sthr_ = 3.0;
  double nav_track_margin_m_ = 0.25;
  double nav_trail_r_m_ = 0.35, nav_trail_from_s_ = 0.5, nav_trail_to_s_ = 3.0;
  double nav_lp_w_v_ = -1.0, nav_lp_w_clr_ = -1.0, nav_lp_slow_ = -1.0;
  int nav_check_at_ = -1000000, nav_checks_ = 0, nav_retries_ = 0, nav_retry_max_ = 3;
  int nav_looks_ = 0, nav_look_max_ = 3, nav_look_until_ = -1;
  double nav_look_s_ = 3.0;
  std::vector<float> floor_xy_, band_xy_, trail_xy_;
  std::deque<std::pair<int, std::vector<float>>> trail_hist_;
  int nav_np_from_ = -1;
  int nav_contact_max_ = 3, nav_contacts_ = 0, nav_cphase_ = 0, nav_cwait_from_ = 0, nav_cclear_ = 0;   // 닿음 뒤 재출발: 단계 0 없음 · 1 멈춰 기다림
  double nav_contact_clear_s_ = 1.0, nav_contact_wait_s_ = 5.0, nav_weight_mid_ = 0.25;
  FILE* nav_log_ = nullptr;
  FILE* trk_diag_ = nullptr;
  long nav_vacated_ = 0;   // 비워진 칸 수 (진단)
  double nav_plan_skip_r_ = 0.45, nav_plan_skip_s_ = 1.0;
  std::vector<float> plan_skip_xy_;
  int nav_gave0_ = 0, nav_kick_ = -1000000;   // 마지막으로 다시 짜게 한 걸음
  double nav_prog_m_ = 0.5, nav_prog_s_ = 15.0, nav_timeout_s_ = 0.0, nav_ax_ = 0, nav_ay_ = 0, nav_at_ = 0;
  rclcpp::Time nav_t0_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  // 깊이 32FC1 → mm
  std::vector<uint16_t> depth_mm_;
  const void* depth_mm_src_ = nullptr;
  // 초음파
  struct Sonar {
    sensor_msgs::msg::Range::ConstSharedPtr msg;
    rclcpp::Time t{0, 0, RCL_ROS_TIME};
    bool have_tf = false;
    geometry_msgs::msg::TransformStamped tf;
  };
  std::vector<Sonar> sonar_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> sub_sonar_;
  double sonar_max_m_ = 1.0, sonar_age_s_ = 0.3;
  int sonar_pts_ = 3;
  bool sonar_lidar_explain_ = true;
  double sonar_explain_m_ = 0.15;
  long n_sonar_use_ = 0, n_sonar_skip_ = 0;
  sensor_msgs::msg::LaserScan::ConstSharedPtr cur_scan_;
  geometry_msgs::msg::Transform lidar_tf_;
  bool lidar_tf_ok_ = false;
  std::chrono::steady_clock::time_point head_t_;
};

}  // namespace limo_fire_explore

RCLCPP_COMPONENTS_REGISTER_NODE(limo_fire_explore::ExplorerNode)
