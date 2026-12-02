# 발사대 조준 노드(limo_fire_hardware approach_aim)가 5 Hz 로 내는 점검·수치 — 운용 화면이 "쏘기 전 점검"과 거리·좌우 막대로 보인다.
# 점검 값은 조준 노드가 시작할 때 보는 조건과 같은 기준이다(true = 통과). 숫자는 geometry_valid 일 때만 뜻이 있다.
std_msgs/Header header        # map 틀
string state                  # ~/state 와 같은 짧은 영문 (idle · planning · … · aim_ready · shot_done · failed)

# ---- 쏘기 전 점검
bool target_ok                # 신선한 불 관측(지도 좌표·신뢰도 문턱 이상)
string target_id
float32 target_confidence
float32 target_age_s
bool pose_ok                  # 지도 위치 TF(map → base_link) 신선
bool odom_ok                  # 오도메트리 신선
bool stopped                  # 차체 정지
bool costmap_ok               # global costmap 신선
bool mount_ok                 # 발사대 TF(base_link → launcher_pivot) 있음·수평
bool drive_mode_ok            # 제자리 회전 모드면: 확인됨 + 최근 /limo_status 가 차동·메카넘
bool remote_auto_ok           # 리모컨 오토(SWB 위) — /limo_status control_mode
int8 control_mode             # −1 = 받은 적 없음
bool launcher_ok              # 자동 발사면: 발사대 상태 ready·off
string launcher_state
bool motion_enabled
bool auto_fire_enabled
bool mount_calibrated

# ---- 지금 자리 수치 (보정 반영)
bool geometry_valid
float64 pivot_distance_m      # 회전축 → 표적 수평 거리
float64 desired_distance_m
float64 distance_tolerance_m
float64 lateral_deg           # 보정 반영 좌우 오차, 표적이 축 왼쪽이면 +
float64 yaw_tolerance_deg
float64 aim_yaw_bias_deg
float64 max_travel_m          # 한 번에 움직이는 경로 길이 한도

# ---- 표적 정면 (prefer_target_front 일 때 후보 고리를 정면부터)
bool facing_valid             # 표적 정면 방향을 맞췄음 (object_map facing_classes)
float64 front_offset_deg      # 지금 회전축→표적 방향에서 정면 쪽 쏘는 방향까지 (+ = 왼쪽으로 돌아감)
bool prefer_target_front
