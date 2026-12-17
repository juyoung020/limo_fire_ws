//! 설정 파일(config/viewer.yaml) 형식. 표시(display)·패널·도구는 모두 여기서 정한다 — 새 표시는 yaml 에 항목만 더하면 된다.
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Config {
    #[serde(default = "d_fixed_frame")]
    pub fixed_frame: String,
    /// 화면 갱신(초당 장). RViz 설정 Frame Rate 와 같은 뜻
    #[serde(default = "d_frame_rate")]
    pub frame_rate: f32,
    #[serde(default = "d_bg")]
    pub background: [u8; 3],
    pub view: ViewCfg,
    /// 한글 글꼴 후보(앞에서부터 처음 읽히는 것)
    #[serde(default)]
    pub fonts: Vec<String>,
    /// 굵은(600) 글꼴 후보 — 단추·제목
    #[serde(default)]
    pub fonts_bold: Vec<String>,
    /// 화면 칸 너비 비율 (영상 칸 · 조작 칸), 창이 이보다 좁으면(px) 영상 칸을 접음
    #[serde(default = "d_left_frac")]
    pub left_frac: f32,
    #[serde(default = "d_right_frac")]
    pub right_frac: f32,
    #[serde(default = "d_narrow")]
    pub narrow_px: f32,
    /// 입력 상태 점: 이 초를 넘으면 주황, 그 다음 값을 넘으면 빨강
    #[serde(default = "d_late")]
    pub input_late_s: [f32; 2],
    #[serde(default = "d_tf_history")]
    pub tf_history_s: f64,
    /// 서비스가 떠 있는지 다시 보는 간격(초) — RViz 패널의 0.5 s 타이머와 같음
    #[serde(default = "d_poll")]
    pub service_poll_s: f64,
    /// 요청을 보내고 답을 기다리는 최대 시간(초) — 넘으면 버튼을 다시 살리고 알림
    #[serde(default = "d_reply")]
    pub reply_timeout_s: f64,
    pub tools: ToolsCfg,
    pub panels: PanelsCfg,
    /// 표시 묶음(RViz Group): 끈 묶음의 표시는 다 꺼짐
    #[serde(default)]
    pub groups: Vec<GroupCfg>,
    pub displays: Vec<DisplayCfg>,
    /// 영상 칸(왼쪽) 폭(px)
    #[serde(default = "d_image_w")]
    pub image_panel_width: f32,
    /// 터치스크린 입력 (단추 높이·누름 허용 거리·스크롤 막대 굵기)
    #[serde(default)]
    pub touch: crate::touch::TouchCfg,
}

#[derive(Debug, Clone, Deserialize)]
pub struct GroupCfg {
    pub name: String,
    #[serde(default = "d_true")]
    pub enabled: bool,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ViewCfg {
    /// px / m (RViz TopDownOrtho Scale)
    pub scale: f32,
    /// 화면 가운데가 따라갈 프레임 (빈 글이면 고정)
    pub target_frame: String,
    /// 화면 회전(rad, RViz TopDownOrtho Angle)
    #[serde(default)]
    pub angle: f32,
}

/// 도구 (RViz Publish Point · 2D Pose Estimate · 2D Goal Pose 와 같은 토픽·공분산)
#[derive(Debug, Clone, Deserialize)]
pub struct ToolsCfg {
    pub publish_point_topic: String,
    pub initial_pose_topic: String,
    pub initial_pose_cov_x: f64,
    pub initial_pose_cov_y: f64,
    pub initial_pose_cov_yaw: f64,
    pub goal_topic: String,
    /// 바퀴를 모는 것은 한 번에 하나: 다른 모드를 시작하면 Nav2 목표를 모두 취소 (NavigateToPose 액션의 cancel_goal 서비스, 빈 id = 모두)
    pub nav_cancel_service: String,
}

/// 패널이 부르는 토픽·서비스 (발사대 터미널과 같은 이름 — 값은 config/viewer.yaml)
#[derive(Debug, Clone, Deserialize)]
pub struct PanelsCfg {
    /// 불이 왜 감지되지 않는지 보이는 단추
    #[serde(default)]
    pub fire: FirePanelCfg,
    pub explore: ExplorePanelCfg,
    pub smoke: SmokePanelCfg,
    pub patrol: PatrolPanelCfg,
    pub launcher: LauncherPanelCfg,
    pub sensors: SensorsCfg,
    pub objects: ObjectsPanelCfg,
    pub map_reset: MapResetCfg,
    pub recorder: RecorderCfg,
}

/// 녹화 (limo_fire_recorder): 위 띠 단추 하나로 시작·멈춤 — 이름은 녹화 노드가 MMDD_HHMM_<모드>
#[derive(Debug, Clone, Deserialize)]
pub struct RecorderCfg {
    /// limo_fire_msgs/srv/Record
    pub record: String,
    /// limo_fire_msgs/msg/RecorderStatus (transient_local)
    pub status: String,
    /// 상태가 이만큼(초) 안 오면 "녹화 노드 소식 없음"
    pub stale_s: f64,
}

/// 지도 초기화 (limo_fire_navigation map_reset): SLAM 지도를 비우고 로봇 자리에서 새로. 단추는 두 번 눌러야 보냄
#[derive(Debug, Clone, Deserialize)]
pub struct MapResetCfg {
    /// std_srvs/Trigger — 다 끝난 뒤 답
    pub reset: String,
    /// std_msgs/UInt32 (latched) — 값이 바뀌면 이 화면도 지도·경로·물체 그림을 비움 (다른 데서 초기화했을 때도)
    pub epoch: String,
    /// std_msgs/String (latched) — 지금 단계 한 줄
    pub status: String,
    /// 첫 누름 뒤 이 시간(초) 안에 다시 누르면 보냄
    pub confirm_s: f64,
    /// 답을 기다리는 시간(초): Cartographer 를 다시 띄우고 새 지도 첫 장까지 (map_reset.yaml 시간 합보다 길게)
    pub timeout_s: f64,
    /// 비울 지도 표시의 토픽 — 늘 통째로 다시 오는 것만 (SLAM 지도·탐사 계획 지도). costmap 은 증분만 와서 비우면 다시 안 그려질 수 있어 뺌
    pub clear_maps: Vec<String>,
}

/// 물체 목록 칸: 물체 지도(/perception/objects)의 물체를 고르면 탐사에 "그리로 가" 지시(/explore/goal, std_msgs/String 글)
#[derive(Debug, Clone, Deserialize)]
pub struct ObjectsPanelCfg {
    pub goal_topic: String,
    pub goal_status_topic: String,
    /// 지시 글 틀: {label} = 물체 이름(예: fire-1), {class} = 클래스
    pub goal_text: String,
    /// 이 시간(초) 안에 goal_status 가 안 오면 "탐사 노드 응답 없음"
    pub reply_timeout_s: f64,
    /// 리모컨 상태 (sensor_msgs/Joy) — 탐사 노드(explorer.yaml rc_*)와 같은 값. 오토가 아니면 "가기" 옆에 까닭을 미리 보임
    pub rc_topic: String,
    pub rc_button: usize,
    pub rc_auto_value: i32,
    /// 이만큼 안 오면 오토 아님으로 봄 (초)
    pub rc_timeout_s: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ExplorePanelCfg {
    /// 탐사 노드 이름공간: <ns>/enable · state · done · status
    pub ns: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct SmokePanelCfg {
    pub set: String,
    pub status: String,
    pub pose: String,
    pub save_map: String,
    /// std_msgs/String (latched, 1 s 마다) — 연기 속 수색이 사람을 찾는 센서: radar · thermal · thermal_only · none
    pub people_sensor: String,
    /// 이만큼(초) 안 오면 수색 노드가 없는 것으로 보고 안내를 안 보임
    pub people_sensor_stale_s: f64,
    /// 연기 모드 노드가 저장할 때 부르는 지도 저장 서비스 — 떠 있을 때만 저장 단추를 보임
    pub map_saver: String,
    /// std_srvs/SetBool — 💾 지도 저장(true: 지도 만들기를 멈추고 얼려 저장, false: 지도 만들기 이어 감). 지도 만들기(slam) 때만 뜸
    pub freeze: String,
    /// std_msgs/Bool (latched) — 저장한 지도로 멈춰 있음
    pub frozen: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct PatrolPanelCfg {
    pub set_patrol: String,
    pub active: String,
    pub route: String,
    pub undo: String,
    pub clear: String,
    /// 순찰점 사이 계획 경로를 묻는 곳 (nav2_msgs/ComputePathToPose 액션, 비면 직선)
    #[serde(default)]
    pub plan_action: String,
    #[serde(default = "d_replan")]
    pub replan_s: f64,
    /// 찍어서 순찰을 멈춤 (다른 모드를 시작할 때 — click_patrol 을 직접 출발시킨 경우까지)
    pub stop: String,
    /// 찍어서 순찰 출발 — 임무 BT(set_patrol)가 없을 때 순찰 단추가 이것으로 (real.launch.xml 기본)
    pub start: String,
    /// 임무 BT 현황판 (OverlayText) — 그 "단계" 줄을 위 흐름 띠에 보임
    pub mission_overlay: String,
    /// 임무 BT 불 대응 켜기·끄기 (SetBool) 와 지금 켜져 있는지 (Bool, 늘 남음)
    #[serde(default = "d_mission_set")]
    pub mission_set: String,
    #[serde(default = "d_mission_enabled")]
    pub mission_enabled: String,
    /// 임무 알림 (std_msgs/String 한 줄 JSON) — {"event":"CALL_119",...} 이면 화면 가운데 '소방당국에 연락함' 카드
    #[serde(default = "d_mission_events")]
    pub mission_events: String,
}

fn d_mission_set() -> String {
    "/mission/set_enabled".into()
}
fn d_mission_enabled() -> String {
    "/mission/enabled".into()
}
fn d_mission_events() -> String {
    "/mission/events".into()
}

/// "불 감지" 단추. 기준은 임무 BT IsFireDetected(min_score·min_hits·hit_window_s)와 같게
#[derive(Debug, Clone, Deserialize)]
#[serde(default)]
pub struct FirePanelCfg {
    pub detections: String,
    /// 거리를 잰 탐지만 담긴 토픽 (object_map)
    pub depth: String,
    pub class: String,
    pub min_score: f64,
    pub min_hits: usize,
    pub window_s: f32,
    /// 탐지가 이만큼 안 오면 꺼진 것
    pub stale_s: f32,
}

impl Default for FirePanelCfg {
    fn default() -> Self {
        FirePanelCfg {
            detections: "/perception/detections".into(),
            depth: "/perception/detection_depth".into(),
            class: "fire".into(),
            min_score: 0.5,
            min_hits: 3,
            window_s: 1.0,
            stale_s: 2.0,
        }
    }
}

/// 발사 모드: 상태 보기 + 조준 시작(누르면 바로)·취소. 장전·발사는 발사대 터미널에서만
#[derive(Debug, Clone, Deserialize)]
pub struct LauncherPanelCfg {
    pub state: String,
    pub status: String,
    /// 조준 노드 이름: <aim>/state · status · start · cancel
    pub aim: String,
}

/// 센서 값 글 (초음파 좌우 거리 — 끊김·가까움 규칙)
#[derive(Debug, Clone, Deserialize)]
pub struct SensorsCfg {
    pub stale_s: f64,
    pub near_m: f64,
}

/// QoS (RViz 설정의 Topic 아래 Reliability·Durability·Depth 와 같은 뜻)
#[derive(Debug, Clone, Deserialize)]
pub struct QosCfg {
    #[serde(default = "d_depth")]
    pub depth: usize,
    #[serde(default)]
    pub reliable: Option<bool>,
    #[serde(default)]
    pub transient_local: bool,
}
impl Default for QosCfg {
    fn default() -> Self {
        QosCfg { depth: d_depth(), reliable: None, transient_local: false }
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct DisplayCfg {
    pub name: String,
    #[serde(rename = "type")]
    pub kind: DisplayKind,
    #[serde(default)]
    pub group: String,
    #[serde(default = "d_true")]
    pub enabled: bool,
    #[serde(default)]
    pub topic: String,
    #[serde(default)]
    pub update_topic: String,
    #[serde(default)]
    pub qos: QosCfg,
    #[serde(default)]
    pub update_qos: QosCfg,
    #[serde(default = "d_one")]
    pub alpha: f32,
    #[serde(default)]
    pub color: Option<[u8; 3]>,
    /// map: "map" · "costmap" · "raw"
    #[serde(default = "d_scheme")]
    pub scheme: String,
    #[serde(default)]
    pub draw_behind: bool,
    /// 선 굵기(m, 0 이면 1 px 선 — RViz Line Style Lines)
    #[serde(default)]
    pub line_width: f32,
    /// path: 자세마다 화살표 (RViz Pose Style Arrows)
    #[serde(default)]
    pub pose_arrows: bool,
    /// 점 크기(px, LaserScan·PointCloud2 Size (Pixels))
    #[serde(default = "d_point_px")]
    pub point_px: f32,
    /// 화살표·축 길이(m)
    #[serde(default = "d_len")]
    pub length: f32,
    #[serde(default)]
    pub min_length: f32,
    /// 축 굵기(m)
    #[serde(default = "d_radius")]
    pub radius: f32,
    /// 프레임 (axes 표시: 그릴 프레임, grid: 기준 프레임)
    #[serde(default)]
    pub frame: String,
    /// grid
    #[serde(default = "d_one")]
    pub cell_size: f32,
    #[serde(default = "d_cells")]
    pub cell_count: u32,
    /// image: 부동소수 영상의 범위(정규화 끄면 이 범위로)
    #[serde(default)]
    pub normalize: bool,
    #[serde(default)]
    pub min_value: f32,
    #[serde(default = "d_one")]
    pub max_value: f32,
    /// image: 이 폭(px)을 넘으면 줄여서 풂·올림 (0 = 그대로). 영상 칸 폭이면 충분
    #[serde(default)]
    pub max_width: u32,
    /// image: 부동소수·16 비트 영상의 색 — "gray"(RViz 와 같음) · "heat"(열 색: 검정→보라→빨강→노랑→흰색)
    #[serde(default = "d_gray")]
    pub colormap: String,
    /// image: 초당 이보다 많이 오면 남는 장은 풀지 않음 (0 = 다 풂)
    #[serde(default)]
    pub max_hz: f32,
    /// point_cloud2: n 점마다 하나 (원격·CPU 절약)
    #[serde(default = "d_stride")]
    pub stride: usize,
    /// marker_array: 보일 이름공간(비면 모두)
    #[serde(default)]
    pub namespaces: Vec<String>,
    /// text_overlay: 메시지 값 대신 설정 색을 쓸지(RViz Overtake ... Properties)
    #[serde(default)]
    pub fg_color: Option<[u8; 3]>,
    #[serde(default)]
    pub bg_color: Option<[u8; 3]>,
    #[serde(default)]
    pub overtake_colors: bool,
    /// pose_cov: 공분산(위치 타원·방향 부채꼴)을 그릴지
    #[serde(default = "d_true")]
    pub covariance: bool,
    /// tf: 프레임 이름 글
    #[serde(default)]
    pub show_names: bool,
    /// range·temperature·pose_array: 센서 값 글에 넣을 이름 (비면 안 넣음)
    #[serde(default)]
    pub label: String,
    /// pose_array: 센서 표적(레이더) — 0 보다 크면 화살 대신 시야 부채꼴(전체 각, 도 · view_m 까지)과 센서에서 잇는 선·점·"이름 거리 m" 로 그림
    #[serde(default)]
    pub fov_deg: f32,
    #[serde(default)]
    pub view_m: f32,
    /// image: 이 토픽(이미 그려 낸 결과 영상)이 fallback_after_s 넘게 안 오면 대신 볼 영상 (카메라 원본 압축).
    /// 그때에만 구독한다 — 구독자가 있으면 카메라 드라이버가 장마다 JPEG 을 만들기 때문
    #[serde(default)]
    pub fallback_topic: String,
    /// image: 결과 영상이 이 초 넘게 안 오면 대신 볼 영상으로 (구독을 걸고 그것을 그림)
    #[serde(default = "d_fallback_after")]
    pub fallback_after_s: f32,
    /// image: 대신 볼 영상을 한 번 구독하면 결과 영상이 돌아와도 적어도 이 초는 둔다 (결과 영상이 띄엄띄엄 올 때 구독을 걸었다 끊었다 하지 않게)
    #[serde(default = "d_fallback_hold")]
    pub fallback_hold_s: f32,
    /// image: 대신 볼 영상 위에 겹칠 탐지(vision_msgs/Detection2DArray)·분할(mono8, k = detections[k-1]) 토픽
    #[serde(default)]
    pub overlay_detections: String,
    #[serde(default)]
    pub overlay_mask: String,
    /// image: 분할 마스크 깊이로 잰 탐지(vision_msgs/Detection2DArray, results[0].pose 위치 z = 거리 m — object_map ~/detection_depth).
    /// 결과 영상·대신 볼 영상 어느 쪽이든 상자 아래에 거리 글로 그림
    #[serde(default)]
    pub overlay_depth: String,
    /// axes: 축 대신 로봇 표시(안전 노랑 화살 꼴)로 그림
    #[serde(default)]
    pub marker: bool,
    /// patrol: 순찰점을 가진 노드의 마커(지금 가는 점이 초록) — click_patrol ~/markers
    #[serde(default)]
    pub markers_topic: String,
    /// patrol: 실제 주행 경로(nav_msgs/Path — Nav2 /plan · 우리 회피 /explore/plan_path). 순찰 중 지금 가는 구간을 이것으로 굵게,
    /// 임무 BT 순찰 중에는 이 끝에 가장 가까운 순찰점을 지금 가는 점으로 봄
    #[serde(default)]
    pub plan_topics: Vec<String>,
}

#[derive(Debug, Clone, Copy, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DisplayKind {
    Grid,
    Map,
    Path,
    Polygon,
    MarkerArray,
    ParticleCloud,
    PoseCov,
    LaserScan,
    RobotModel,
    Axes,
    TextOverlay,
    Image,
    Range,
    PoseArray,
    PointCloud2,
    Tf,
    Temperature,
    /// vision_msgs/Detection3DArray 물체 지도 — 물체 목록 칸 + 고른 물체 표시 (아이콘·이름은 marker_array 가 그림)
    Objects,
    /// 순찰점 (nav_msgs/Path, click_patrol 이 내는 /patrol/route): 번호 핀 + 도는 순서 선 + 지금 가는 점 + 막 찍은 점
    Patrol,
}

fn d_fixed_frame() -> String { "map".into() }
fn d_replan() -> f64 { 30.0 }
fn d_frame_rate() -> f32 { 10.0 }
fn d_bg() -> [u8; 3] { [24, 26, 31] }
fn d_tf_history() -> f64 { 10.0 }
fn d_poll() -> f64 { 0.5 }
fn d_reply() -> f64 { 5.0 }
fn d_image_w() -> f32 { 360.0 }
fn d_left_frac() -> f32 { 0.28 }
fn d_right_frac() -> f32 { 0.24 }
fn d_narrow() -> f32 { 1300.0 }
fn d_late() -> [f32; 2] { [0.3, 1.0] }
fn d_depth() -> usize { 5 }
fn d_true() -> bool { true }
fn d_one() -> f32 { 1.0 }
fn d_scheme() -> String { "map".into() }
fn d_gray() -> String { "gray".into() }
fn d_point_px() -> f32 { 3.0 }
fn d_len() -> f32 { 0.3 }
fn d_radius() -> f32 { 0.03 }
fn d_cells() -> u32 { 20 }
fn d_stride() -> usize { 1 }
fn d_fallback_after() -> f32 { 2.0 }
fn d_fallback_hold() -> f32 { 5.0 }

pub fn load(path: &str) -> Result<Config, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("설정 파일 {path} 를 못 읽음: {e}"))?;
    serde_yaml::from_str(&text).map_err(|e| format!("설정 파일 {path} 형식 오류: {e}"))
}
