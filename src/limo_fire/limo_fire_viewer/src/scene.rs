//! ROS 스레드가 채우고 화면 스레드가 읽는 공유 상태. 콜백은 값만 바꾸고 그리기는 화면 스레드가 한다.
use std::collections::HashMap;
use std::time::Instant;

use crate::robot::RobotModel;
use crate::tf::{Iso, TfBuffer};

pub type Rgba = [u8; 4];

/// 표시 하나의 받기 상태 (Displays 목록의 상태 줄)
#[derive(Default, Clone)]
pub struct DisplayStatus {
    pub count: u64,
    pub last: Option<Instant>,
    /// 최근 받은 간격 평균으로 낸 Hz
    pub hz: f32,
    pub error: String,
    recent: std::collections::VecDeque<Instant>,
}

impl DisplayStatus {
    /// 받을 때마다: 최근 5 s 안에 받은 개수로 Hz (몰려 온 두 장 사이 간격으로 튀지 않게)
    pub fn tick(&mut self) {
        let now = Instant::now();
        self.recent.push_back(now);
        while self.recent.front().map(|t| now.duration_since(*t).as_secs_f32() > 5.0).unwrap_or(false) {
            self.recent.pop_front();
        }
        let span = self.recent.front().map(|t| now.duration_since(*t).as_secs_f32()).unwrap_or(0.0);
        self.hz = if self.recent.len() >= 2 && span > 0.0 { (self.recent.len() - 1) as f32 / span } else { 0.0 };
        self.last = Some(now);
        self.count += 1;
    }
}

pub struct MapData {
    pub frame: String,
    pub res: f64,
    pub w: u32,
    pub h: u32,
    pub origin: Iso,
    pub raw: Vec<i8>,
    pub rgba: Vec<u8>,
    /// 바뀐 칸 (x, y, w, h) — 화면 스레드가 그 부분만 다시 올리고 비운다
    pub patches: Vec<[u32; 4]>,
    /// 크기·전체가 바뀌어 통째로 다시 올려야 함
    pub full: bool,
    pub version: u64,
}

pub struct PathData {
    pub frame: String,
    pub stamp: i64,
    pub poses: Vec<Iso>,
}

pub struct PolyData {
    pub frame: String,
    pub stamp: i64,
    pub pts: Vec<[f64; 3]>,
}

#[derive(Clone)]
pub struct MarkerEntry {
    pub m: r2r::visualization_msgs::msg::Marker,
    pub recv: Instant,
}

pub struct ParticleData {
    pub frame: String,
    pub stamp: i64,
    pub poses: Vec<(Iso, f64)>,
}

pub struct PoseCovData {
    pub frame: String,
    pub stamp: i64,
    pub pose: Iso,
    pub cov: [f64; 36],
}

pub struct ScanData {
    pub frame: String,
    pub stamp: i64,
    pub pts: Vec<[f64; 3]>,
}

pub struct OverlayData {
    pub msg: r2r::rviz_2d_overlay_msgs::msg::OverlayText,
}

pub struct ImageData {
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
    pub version: u64,
    pub encoding: String,
    /// 줄이기 전 원래 크기 (탐지 상자 좌표를 맞출 때)
    pub orig_w: usize,
    pub orig_h: usize,
    /// 부동소수 영상(열화상)의 가장 높은 값 자리 (원래 영상 px x, y, 값)
    pub hot: Option<[f32; 3]>,
    pub recv: Instant,
}

/// 영상 위에 겹칠 탐지 상자 하나 (원래 영상 px)
#[derive(Clone)]
pub struct Det2 {
    pub cx: f64,
    pub cy: f64,
    pub w: f64,
    pub h: f64,
    pub class: String,
    pub score: f64,
}

/// 결과 영상이 없을 때 카메라 원본 + 탐지·분할을 뷰어가 겹침
#[derive(Default)]
pub struct CamOverlay {
    pub image: Option<ImageData>,
    pub dets: Vec<Det2>,
    pub dets_recv: Option<Instant>,
    /// 분할 영상 (w, h, 물체 번호 mono8, 판)
    pub mask: Option<(usize, usize, Vec<u8>, u64)>,
    /// 분할 마스크 깊이로 잰 탐지 (상자 + 거리 m) — 상자의 score 칸 대신 거리
    pub depths: Vec<(Det2, f64, i8)>,   // (탐지, 거리 m, 출처: 0 불꽃 깊이 · 1 아래 띠 · 2 바닥 광선 — object_map flame)
    pub depths_recv: Option<Instant>,
}

/// 토픽 보기 칸
#[derive(Default)]
pub struct TopicBrowser {
    /// 이름 · 형 · 내는 쪽 수
    pub topics: Vec<(String, String, usize)>,
    pub selected: Option<(String, String)>,
    pub json: Option<serde_json::Value>,
    pub image: Option<ImageData>,
    pub times: std::collections::VecDeque<Instant>,
    /// 값 그래프 (받은 때 s, 값) — Range.range · Temperature.temperature · 숫자 data
    pub series: std::collections::VecDeque<(f64, f64)>,
    pub error: String,
}

pub struct RangeData {
    pub frame: String,
    pub stamp: i64,
    pub fov: f32,
    pub range: f32,
    pub max: f32,
}

pub struct CloudData {
    pub frame: String,
    pub stamp: i64,
    pub pts: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
}

/// 물체 지도의 물체 하나 (docs/conventions.md "메시지": id = <클래스>-<번호>, covariance[35] = 마지막으로 본 뒤 지난 초)
#[derive(Clone)]
pub struct ObjectEntry {
    pub id: String,
    pub class: String,
    pub score: f64,
    /// map 틀
    pub pos: [f64; 3],
    pub seen_ago_s: f64,
}

pub struct ObjectsData {
    pub frame: String,
    pub objects: Vec<ObjectEntry>,
    pub recv: Instant,
}

#[derive(Default)]
pub enum Data {
    #[default]
    None,
    Map(MapData),
    Path(PathData),
    Poly(PolyData),
    Markers(HashMap<(String, i32), MarkerEntry>),
    Particles(ParticleData),
    PoseCov(PoseCovData),
    Scan(ScanData),
    Robot(Option<Box<RobotModel>>),
    Overlay(Option<OverlayData>),
    Image(Option<ImageData>),
    Range(RangeData),
    PoseArray(PathData),
    Cloud(CloudData),
    /// 값 하나 (열화상 최고 온도 등)
    Value(f64),
    /// 물체 지도 (/perception/objects)
    Objects(ObjectsData),
    /// 순찰점 (/patrol/route)
    Patrol(PatrolData),
}

#[derive(Default)]
pub struct PatrolData {
    pub frame: String,
    pub pts: Vec<[f64; 2]>,
    /// 순찰 노드 마커에서 초록(지금 가는 점) 번호
    pub target: Option<usize>,
    /// 주행 계획 경로 끝 (frame, x, y)
    pub plan_end: Option<(String, [f64; 2])>,
    /// 지금 실제 주행 경로 (frame, 점들, 받은 때) — 지금 가는 구간을 굵게
    pub plan: Option<(String, Vec<[f64; 2]>, Instant)>,
}

/// 순찰점 사이 구간 하나의 계획 경로 (Nav2 ComputePathToPose, 순찰점 틀)
#[derive(Clone, Debug, PartialEq)]
pub enum SegPath {
    /// 아직 묻는 중 · 계획기가 없음
    Pending,
    Ok(Vec<[f64; 2]>),
    /// 계획기가 경로를 못 냄 (막힘)
    NoPath,
}

#[derive(Clone, Debug)]
pub struct Seg {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub path: SegPath,
}

#[derive(Default, Clone)]
pub struct ExploreState {
    pub ready: bool,
    pub state: String,
    pub done: bool,
    pub enabled: bool,
    pub pending: Option<Instant>,
    pub status: String,
    pub error: String,
    /// /explore/goal_status — 지시("그리로 가") 진행 한 줄
    pub goal_status: String,
    /// goal_status 를 받은 횟수 (같은 글이 다시 와도 답이 온 것을 알게)
    pub goal_status_n: u64,
    /// 마지막으로 /explore/goal 에 실제로 낸 지시 (물체 목록 "가기")
    pub goal_sent: Option<GoalSent>,
    /// /rc_state (리모컨 SWB): 마지막으로 받은 때 · 오토인지. 한 번도 안 왔으면 None (시뮬)
    pub rc: Option<(Instant, bool)>,
}

/// 물체 목록 "가기" 한 번: 뷰어가 /explore/goal 에 낸 때와 그때의 답 횟수 — 탐사 노드가 답했는지 가린다
#[derive(Clone, Debug)]
pub struct GoalSent {
    pub at: Instant,
    pub text: String,
    /// 낸 순간 /explore/goal 을 받는 다른 프로세스 수 (0 이면 탐사 노드가 없음)
    pub subscribers: Option<usize>,
    /// 낸 순간의 goal_status_n — 이보다 커지면 탐사 노드가 답함
    pub status_n: u64,
}

impl ExploreState {
    /// 탐사 켜짐: state 가 왔으면 running 인지, 아직 안 왔으면 켜기 응답과 done 으로
    pub fn running(&self) -> bool {
        if !self.state.is_empty() {
            return self.state == "running";
        }
        self.enabled && !self.done
    }
}

#[derive(Default, Clone)]
pub struct SmokeState {
    pub ready: bool,
    pub save_ready: bool,
    /// /smoke_mode/status 를 한 번이라도 받음
    pub known: bool,
    pub active: bool,
    /// "wall" · "hold"
    pub localization: String,
    pub fallback: bool,
    pub reason: String,
    pub added_cells: u32,
    pub pending: Option<Instant>,
    pub saving: Option<Instant>,
    pub sigma_xy: f64,
    pub sigma_yaw: f64,
    pub message: String,
    pub error: String,
    pub saved: String,
    /// 연기 속 수색이 사람을 찾는 센서 (/smoke_search/people_sensor) 와 받은 때
    pub people_sensor: Option<(Instant, String)>,
    /// 지도 저장 서비스(map_saver)가 떠 있음 — 없으면 저장 단추를 숨김
    pub saver_ready: bool,
    /// 💾 지도 저장(얼리기) 서비스가 떠 있음 · 저장한 지도로 멈춰 있음 · 누르고 답 기다림 · 답 글
    pub freeze_ready: bool,
    pub frozen: bool,
    pub freezing: Option<Instant>,
    pub freeze_msg: String,
}

/// 발사 모드 상태 (ESP32 다리 /launcher/* · 조준 노드 /launcher/approach_aim/*)
#[derive(Default, Clone)]
pub struct LauncherState {
    pub lever_state: String,
    pub lever_status: String,
    pub aim_state: String,
    pub aim_status: String,
    pub start_ready: bool,
    pub cancel_ready: bool,
    pub pending: Option<Instant>,
    pub message: String,
    pub error: String,
    /// 조준 노드 점검·수치 (<aim>/metrics, 5 Hz) — 받은 때와 함께
    pub metrics: Option<(Instant, r2r::limo_fire_msgs::msg::AimMetrics)>,
    /// 이 화면을 켠 뒤 쏜 발 (쏘기 직전 수치 + 사람이 넣은 결과)
    pub shots: Vec<ShotRecord>,
    /// 결과 입력 칸의 cm 값
    pub miss_cm: f32,
    /// 앞뒤 결과 입력 칸의 cm 값
    pub range_cm: f32,
    /// 지금 시험 단계 (다음에 쏘는 발에 붙음)
    pub stage: String,
}

/// 사람이 본 탄착
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ShotKind {
    Hit,
    Topple,
    Left,
    Right,
    /// 응답은 왔는데 공이 안 나감 — 무효(분모에서 뺌)
    NoRelease,
}
impl ShotKind {
    pub fn key(self) -> &'static str {
        match self {
            ShotKind::Hit => "hit",
            ShotKind::Topple => "topple",
            ShotKind::Left => "left",
            ShotKind::Right => "right",
            ShotKind::NoRelease => "no_release",
        }
    }
    pub fn ko(self) -> &'static str {
        match self {
            ShotKind::Hit => "명중",
            ShotKind::Topple => "넘어짐",
            ShotKind::Left => "왼쪽",
            ShotKind::Right => "오른쪽",
            ShotKind::NoRelease => "방출 안 됨",
        }
    }
    /// 탄착이 표적보다 왼쪽인 cm (명중·넘어짐은 0)
    pub fn left_cm(self, cm: f32) -> f32 {
        match self {
            ShotKind::Left => cm.abs(),
            ShotKind::Right => -cm.abs(),
            _ => 0.0,
        }
    }
}

/// 쏜 발 하나 — 쏘기 직전(wait_shot) 조준 노드 수치
#[derive(Clone, Debug)]
pub struct ShotRecord {
    pub n: usize,
    pub clock: String,
    pub unix: f64,
    pub geometry: bool,
    pub distance_m: f64,
    pub lateral_deg: f64,
    pub bias_deg: f64,
    pub target_id: String,
    pub photo: String,
    pub result: Option<(ShotKind, f32)>,
    /// 시험 단계 (bracket · fixed20 · feedback · 빈칸 = 정하지 않음) — 쏠 때 화면에서 고른 것
    pub stage: String,
    /// 쏠 때 조준 노드 정지 거리 설정 (m)
    pub desired_m: f64,
    /// 사람이 본 앞뒤 탄착
    pub range: Option<(RangeKind, f32)>,
}

/// 앞뒤 탄착 (괄호 사격)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RangeKind {
    Short,
    Over,
    Good,
}
impl RangeKind {
    pub fn key(self) -> &'static str {
        match self {
            RangeKind::Short => "short",
            RangeKind::Over => "over",
            RangeKind::Good => "good",
        }
    }
    pub fn ko(self) -> &'static str {
        match self {
            RangeKind::Short => "짧음",
            RangeKind::Over => "넘어감",
            RangeKind::Good => "거리 맞음",
        }
    }
    /// 탄착이 표적 너머(+)·앞(−) cm
    pub fn over_cm(self, cm: f32) -> f32 {
        match self {
            RangeKind::Short => -cm.abs(),
            RangeKind::Over => cm.abs(),
            RangeKind::Good => 0.0,
        }
    }
}
#[derive(Default, Clone)]
pub struct PatrolState {
    pub ready: bool,
    pub cp_ready: bool,
    pub known: bool,
    pub active: bool,
    pub pending: Option<Instant>,
    /// 찍은 순찰점 수, -1 = 아직 모름
    pub points: i32,
    /// 막 누른 자리(고정 프레임) — 순찰 노드가 새 순찰점을 낼 때까지 임시 핀으로 그림
    pub clicks: Vec<[f64; 2]>,
    pub click_at: Option<Instant>,
    /// 순찰점 i → i+1 (셋 이상이면 끝 → 처음까지) 계획 경로 — ROS 스레드가 점이 바뀔 때마다 하나씩 물어 채움
    pub segs: Vec<Seg>,
    /// 경로 계획기(ComputePathToPose)가 떠 있음
    pub planner_ready: bool,
    pub message: String,
    pub error: String,
    /// 찍어서 순찰 ~/start 가 떠 있음 (임무 BT 가 없을 때 순찰 단추가 씀)
    pub cp_start_ready: bool,
    /// 이 화면이 찍어서 순찰을 출발시켰고 아직 멈추지 않음 (click_patrol 은 상태 토픽이 없어 화면이 기억)
    pub cp_running: bool,
}

impl PatrolState {
    /// 순찰을 켜고 끌 길이 있음: 임무 BT(/mission/set_patrol) 또는 찍어서 순찰(/click_patrol/start)
    pub fn can_run(&self) -> bool {
        self.ready || self.cp_start_ready
    }
    /// 순찰 중: 임무 BT 가 있으면 그 상태, 없으면 찍어서 순찰을 출발시킨 채인지
    pub fn on(&self) -> bool {
        if self.ready {
            self.known && self.active
        } else {
            self.cp_running
        }
    }
}

/// 임무 BT 불 대응 켜기·끄기 (위 띠 단추)
#[derive(Default, Clone)]
pub struct MissionSwitch {
    /// ~/set_enabled 가 떠 있음
    pub ready: bool,
    /// 마지막으로 받은 ~/enabled (None = 아직 모름)
    pub enabled: Option<bool>,
    pub pending: Option<Instant>,
    pub error: String,
    /// 마지막 119 신고 알림 (받은 때, 사람이 읽는 한 줄)
    pub call119: Option<(Instant, String)>,
}

impl MissionSwitch {
    pub fn on(&self) -> bool {
        self.ready && self.enabled == Some(true)
    }
    /// 떠 있지만 꺼져 있음 — 순찰은 찍어서 순찰로, 단계 띠는 임무 현황판 대신 모드 상태로
    pub fn off(&self) -> bool {
        self.ready && self.enabled == Some(false)
    }
}

/// 녹화 (limo_fire_recorder /recorder) — 위 띠 녹화 단추
#[derive(Default, Clone)]
pub struct RecorderState {
    /// ~/record 서비스가 떠 있음
    pub ready: bool,
    pub pending: Option<Instant>,
    /// 마지막으로 받은 ~/status 와 받은 때
    pub status: Option<(Instant, r2r::limo_fire_msgs::msg::RecorderStatus)>,
    pub error: String,
}

/// 지도 초기화 (limo_fire_navigation map_reset)
#[derive(Default, Clone)]
pub struct MapResetState {
    pub ready: bool,
    pub pending: Option<Instant>,
    /// 첫 누름 — 이 뒤 confirm_s 안에 다시 누르면 보냄
    pub armed: Option<Instant>,
    /// 마지막으로 받은 초기화 번호 (~/epoch)
    pub epoch: Option<u32>,
    pub status: String,
    pub message: String,
    pub error: String,
}

pub struct Scene {
    pub tf: TfBuffer,
    pub data: Vec<Data>,
    pub status: Vec<DisplayStatus>,
    pub explore: ExploreState,
    pub smoke: SmokeState,
    pub patrol: PatrolState,
    /// 임무 BT 현황판(/mission/overlay)의 "단계" 줄 — 임무 BT 가 없으면 빈 글
    pub mission_stage: String,
    pub mission: MissionSwitch,
    /// 불이 왜 감지되지 않는지 (위 띠 "불 감지" 단추)
    pub fire: crate::fire_watch::FireWatch,
    pub launcher: LauncherState,
    pub map_reset: MapResetState,
    pub recorder: RecorderState,
    /// 영상 표시별 대신 볼 카메라 + 겹침 (표시 번호)
    pub cam: HashMap<usize, CamOverlay>,
    pub browser: TopicBrowser,
    /// 시뮬 시간 등 ROS 시계 (ns)
    pub ros_now_ns: i64,
    pub log: Vec<String>,
}

impl Scene {
    pub fn new(n: usize, tf_history_s: f64) -> Self {
        let mut s = Scene {
            tf: TfBuffer::new(tf_history_s),
            data: Vec::with_capacity(n),
            status: vec![DisplayStatus::default(); n],
            explore: ExploreState::default(),
            smoke: SmokeState { sigma_xy: -1.0, sigma_yaw: -1.0, ..Default::default() },
            patrol: PatrolState { points: -1, ..Default::default() },
            mission_stage: String::new(),
            mission: Default::default(),
            fire: Default::default(),
            launcher: LauncherState::default(),
            map_reset: MapResetState::default(),
            recorder: RecorderState::default(),
            cam: HashMap::new(),
            browser: TopicBrowser::default(),
            ros_now_ns: 0,
            log: Vec::new(),
        };
        for _ in 0..n {
            s.data.push(Data::None);
        }
        s
    }

    pub fn push_log(&mut self, line: String) {
        eprintln!("[limo_fire_viewer] {line}");
        self.log.push(line);
        if self.log.len() > 50 {
            self.log.remove(0);
        }
    }
}

// ---- 지도 색 (RViz rviz_default_plugins map palette_builder.cpp 와 같은 값) ----

pub fn palette(scheme: &str) -> [Rgba; 256] {
    let mut p = [[0u8; 4]; 256];
    match scheme {
        "costmap" => {
            p[0] = [0, 0, 0, 0];
            for (i, c) in p.iter_mut().enumerate().take(99).skip(1) {
                let v = (255 * i / 100) as u8;
                *c = [v, 0, 255 - v, 255];
            }
            p[99] = [0, 255, 255, 255];
            p[100] = [255, 0, 255, 255];
            fill_illegal(&mut p);
        }
        // 피난 안내도 꼴 평면도: 빈 칸 #F3F5F7 → 벽 #2F3A46 (점유 확률대로 섞음), 모름 #C9D1D9
        "plan" => {
            let (a, b) = ([0xF3u8, 0xF5, 0xF7], [0x2Fu8, 0x3A, 0x46]);
            // 평면도처럼 또렷하게: 30 이하 = 빈 칸, 65 이상 = 벽, 사이만 섞음 (RViz map 색은 0~100 을 고르게 섞음 — 다른 점)
            for (i, c) in p.iter_mut().enumerate().take(101) {
                let t = ((i as f32 - 30.0) / 35.0).clamp(0.0, 1.0);
                let m = |k: usize| (a[k] as f32 + (b[k] as f32 - a[k] as f32) * t) as u8;
                *c = [m(0), m(1), m(2), 255];
            }
            for c in p.iter_mut().skip(101) {
                *c = [0xC9, 0xD1, 0xD9, 255];
            }
        }
        // 조용한 장애물 층(우리 회피 지도·costmap): 빈 칸·모름은 투명, 값이 클수록 짙은 청회 #7C8DA6
        // (낮은 값 20 밑은 빈 칸으로 보고 그리지 않음 — 지도가 온통 덮이지 않게)
        "quiet" => {
            for (i, c) in p.iter_mut().enumerate().take(101).skip(20) {
                let a = (60.0 + 120.0 * ((i - 20) as f32 / 80.0)) as u8;
                *c = [0x7C, 0x8D, 0xA6, a];
            }
        }
        // 점유 확률 지도 위에 막힌 칸(65 이상)만 청회로 (연기 갱신 지도: 저장 지도 + 초음파로 더한 장애물)
        "occupied" => {
            for c in p.iter_mut().take(101).skip(65) {
                *c = [0x7C, 0x8D, 0xA6, 200];
            }
        }
        "raw" => {
            for (i, c) in p.iter_mut().enumerate() {
                *c = [i as u8, i as u8, i as u8, 255];
            }
        }
        _ => {
            for (i, c) in p.iter_mut().enumerate().take(101) {
                let v = (255 - (255 * i) / 100) as u8;
                *c = [v, v, v, 255];
            }
            fill_illegal(&mut p);
        }
    }
    p
}

fn fill_illegal(p: &mut [Rgba; 256]) {
    for c in p.iter_mut().take(128).skip(101) {
        *c = [0, 255, 0, 255];
    }
    for (i, c) in p.iter_mut().enumerate().take(255).skip(128) {
        let g = (255 * (i - 128) / (254 - 128)) as u8;
        *c = [255, g, 0, 255];
    }
    p[255] = [0x70, 0x89, 0x86, 255];
}

pub fn stamp_ns(t: &r2r::builtin_interfaces::msg::Time) -> i64 {
    t.sec as i64 * 1_000_000_000 + t.nanosec as i64
}

pub fn pose_iso(p: &r2r::geometry_msgs::msg::Pose) -> Iso {
    Iso {
        t: [p.position.x, p.position.y, p.position.z],
        q: [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w],
    }
    .normalized()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn palettes_match_rviz() {
        let m = palette("map");
        assert_eq!(m[0], [255, 255, 255, 255]);
        assert_eq!(m[100], [0, 0, 0, 255]);
        assert_eq!(m[255], [0x70, 0x89, 0x86, 255]);
        let c = palette("costmap");
        assert_eq!(c[0][3], 0);
        assert_eq!(c[99], [0, 255, 255, 255]);
        assert_eq!(c[100], [255, 0, 255, 255]);
        assert_eq!(c[50], [127, 0, 128, 255]);
    }
}
