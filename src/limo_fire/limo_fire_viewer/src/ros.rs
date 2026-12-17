//! ROS 쪽 스레드: 노드 하나(/limo_fire_viewer)가 표시마다 토픽을 받아 Scene 을 채우고(subs.rs),
//! 화면에서 온 명령(패널 버튼·도구)을 서비스·토픽으로 보낸다. 꺼진 표시는 구독하지 않는다(RViz 와 같음 — 원격일 때 대역폭도 아낌).
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures::executor::{LocalPool, LocalSpawner};
use futures::future::{self, AbortHandle};
use futures::task::LocalSpawnExt;
use futures::StreamExt;
use r2r::{QosProfile, WrappedServiceTypeSupport, WrappedTypesupport};

use crate::config::{Config, DisplayKind, QosCfg};
use crate::subs::FallbackStep;
use crate::scene::*;
use crate::tf::Iso;

pub enum Cmd {
    ExploreToggle,
    SmokeToggle,
    SmokeSave,
    /// 💾 지도 저장 (true) · 지도 만들기 이어 감 (false)
    MapFreeze(bool),
    PatrolToggle,
    /// 임무 BT 불 대응 켜기·끄기
    MissionSet(bool),
    PatrolUndo,
    PatrolClear,
    /// 조준 — /launcher/approach_aim/start (누르면 바로)
    AimStart,
    AimCancel,
    /// 보정 각 바꾸기 — <aim>/set_parameters aim_yaw_bias_deg (다음 조준부터)
    AimBias(f64),
    /// 정지 거리 바꾸기 — <aim>/set_parameters desired_distance_m (다음 조준부터)
    AimDistance(f64),
    PublishPoint([f64; 3]),
    InitialPose([f64; 3]),
    Goal([f64; 3]),
    /// 탐사 지시 글 (빈 글 = 지시 지움)
    ExploreGoal(String),
    /// 지도 초기화 — 바퀴를 모는 것을 다 멈춘 뒤 /map_reset/reset
    MapReset,
    /// 녹화 시작(true, 이름 끝 말)·멈춤(false) — /recorder/record
    Record(bool, String),

    /// 토픽 보기 칸 열기·닫기 (열려 있을 때만 목록을 읽음)
    BrowserOpen(bool),
    /// 토픽 보기: 이 토픽(이름, 형)을 받아 내용·Hz·값 그래프 (None = 그만 받음)
    BrowseSelect(Option<(String, String)>),
}

pub type Shared = Arc<Mutex<Scene>>;

/// 새 메시지가 오면 "바뀜" 표시만 하고, ROS 루프가 frame_rate 간격으로 한 번씩만 화면에 다시 그리라고 청한다
/// — 아무것도 안 오면 그리지 않는다. (메시지마다 request_repaint_after 를 부르면 eframe 0.27 이 매번 깨어 10 Hz 를 넘겨 그렸다: 이 PC 실측 40 fps)
static REPAINT: std::sync::OnceLock<(eframe::egui::Context, Duration)> = std::sync::OnceLock::new();
static DIRTY: AtomicBool = AtomicBool::new(false);

pub fn set_repaint(ctx: eframe::egui::Context, every: Duration) {
    let _ = REPAINT.set((ctx, every));
}

pub fn repaint() {
    DIRTY.store(true, Ordering::Relaxed);
}

/// ROS 루프에서: 바뀐 것이 있고 앞 요청에서 한 장 간격이 지났으면 다시 그리기를 청함
fn flush_repaint(last: &mut Instant) {
    if let Some((c, d)) = REPAINT.get() {
        if last.elapsed() >= *d && DIRTY.swap(false, Ordering::Relaxed) {
            *last = Instant::now();
            // 0 이 아닌 지연: egui 는 request_repaint(0) 하나에 두 장을 그린다(context.rs "Each request results in two repaints")
            c.request_repaint_after(Duration::from_millis(1));
        }
    }
}

pub fn qos(q: &QosCfg) -> QosProfile {
    let mut p = QosProfile::default().keep_last(q.depth.max(1));
    p = if q.reliable.unwrap_or(true) { p.reliable() } else { p.best_effort() };
    if q.transient_local {
        p.transient_local()
    } else {
        p.volatile()
    }
}

fn latched() -> QosProfile {
    QosProfile::default().keep_last(1).reliable().transient_local()
}

pub fn spawn_sub<T, F>(node: &mut r2r::Node, sp: &LocalSpawner, topic: &str, q: QosProfile, mut f: F) -> Result<AbortHandle, String>
where
    T: WrappedTypesupport + 'static,
    F: FnMut(T) + 'static,
{
    let stream = node.subscribe::<T>(topic, q).map_err(|e| format!("{topic} 구독 실패: {e}"))?;
    let (fut, h) = future::abortable(stream.for_each(move |m| {
        f(m);
        repaint();
        future::ready(())
    }));
    sp.spawn_local(async move {
        let _ = fut.await;
    })
    .map_err(|e| format!("{e:?}"))?;
    Ok(h)
}

/// 요청을 보내고 답(또는 실패)을 done 으로 Scene 에 적는다
/// 임무 BT 현황판 HTML 표에서 `<td>이름</td><td ...>값</td>` 의 값 (HTML 이스케이프 풂, "-" 는 빈 값)
fn overlay_row(html: &str, key: &str) -> Option<String> {
    let k = format!(">{key}</td>");
    let p = html.find(&k)? + k.len();
    let rest = &html[p..];
    let b = rest.find('>')? + 1;
    let e = rest[b..].find("</td>")?;
    let v = rest[b..b + e].replace("&lt;", "<").replace("&gt;", ">").replace("&amp;", "&");
    if v == "-" { None } else { Some(v) }
}

type PlanAction = r2r::nav2_msgs::action::ComputePathToPose::Action;
type SegKey = (i64, i64, i64, i64);

/// 순찰점 사이 구간마다 실제 계획기(Nav2 planner_server ComputePathToPose)에 경로를 물음 — 점이 바뀔 때만, 한 번에 하나씩, 결과는 캐시.
/// 지도가 바뀌었으면 replan_s 마다 캐시를 비우고 다시 물음 (점을 안 바꿔도 새로 열린·막힌 길이 반영되게)
struct SegPlanner {
    cli: Option<r2r::ActionClient<PlanAction>>,
    ready: Arc<AtomicBool>,
    busy: Arc<AtomicBool>,
    busy_since: Instant,
    cache: Arc<Mutex<std::collections::HashMap<SegKey, SegPath>>>,
    disp: Option<usize>,
    map_disp: Option<usize>,
    last_route: Vec<[f64; 2]>,
    last_map_count: u64,
    next_replan: Instant,
    replan: Duration,
    frame: String,
}

fn seg_key(a: [f64; 2], b: [f64; 2]) -> SegKey {
    let r = |v: f64| (v * 100.0).round() as i64;
    (r(a[0]), r(a[1]), r(b[0]), r(b[1]))
}

impl SegPlanner {
    fn new(node: &mut r2r::Node, sp: &LocalSpawner, cfg: &Config) -> Self {
        let pc = &cfg.panels.patrol;
        let ready = Arc::new(AtomicBool::new(false));
        let cli = if pc.plan_action.is_empty() { None } else { node.create_action_client::<PlanAction>(&pc.plan_action).ok() };
        if let Some(c) = &cli {
            if let Ok(f) = r2r::Node::is_available(c) {
                let rd = ready.clone();
                let _ = sp.spawn_local(async move {
                    if f.await.is_ok() {
                        rd.store(true, Ordering::SeqCst);
                    }
                });
            }
        }
        SegPlanner {
            cli,
            ready,
            busy: Arc::new(AtomicBool::new(false)),
            busy_since: Instant::now(),
            cache: Arc::new(Mutex::new(Default::default())),
            disp: cfg.displays.iter().position(|d| d.kind == crate::config::DisplayKind::Patrol),
            map_disp: cfg.displays.iter().position(|d| d.kind == crate::config::DisplayKind::Map),
            last_route: Vec::new(),
            last_map_count: 0,
            next_replan: Instant::now(),
            replan: Duration::from_secs_f64(pc.replan_s.max(1.0)),
            frame: cfg.fixed_frame.clone(),
        }
    }

    fn tick(&mut self, sp: &LocalSpawner, scene: &Shared) {
        let Some(di) = self.disp else { return };
        let ready = self.ready.load(Ordering::SeqCst);
        let (route, frame, map_count) = {
            let sc = scene.lock().unwrap();
            let (r, f) = match &sc.data[di] {
                Data::Patrol(p) => (p.pts.clone(), p.frame.clone()),
                _ => (Vec::new(), String::new()),
            };
            (r, f, self.map_disp.map(|m| sc.status[m].count).unwrap_or(0))
        };
        let map_changed = map_count != self.last_map_count && Instant::now() >= self.next_replan;
        if route != self.last_route || map_changed || scene.lock().unwrap().patrol.planner_ready != ready {
            if map_changed {
                self.cache.lock().unwrap().clear();
                self.last_map_count = map_count;
            }
            self.next_replan = Instant::now() + self.replan;
            self.last_route = route.clone();
            if !frame.is_empty() {
                self.frame = frame;
            }
            let n = route.len();
            let mut segs = Vec::new();
            // 1→2 … (셋 이상이면 끝 → 처음도 — click_patrol loop 기본). 둘이면 되돌아오는 길은 같은 길이라 하나만
            let m = if n >= 3 { n } else { n.saturating_sub(1) };
            let cache = self.cache.lock().unwrap();
            for k in 0..m {
                let (a, b) = (route[k], route[(k + 1) % n]);
                let path = cache.get(&seg_key(a, b)).cloned().unwrap_or(SegPath::Pending);
                segs.push(Seg { from: a, to: b, path });
            }
            let mut sc = scene.lock().unwrap();
            sc.patrol.segs = segs;
            sc.patrol.planner_ready = ready;
            drop(sc);
            repaint();
        }
        // 한 번에 하나: 아직 안 물은 첫 구간. 답이 10 s 넘게 안 오면 놓고 다음 차례에 다시
        if self.busy.load(Ordering::SeqCst) && self.busy_since.elapsed() > Duration::from_secs(10) {
            self.busy.store(false, Ordering::SeqCst);
        }
        if !ready || self.busy.load(Ordering::SeqCst) {
            return;
        }
        let Some(cli) = &self.cli else { return };
        let next = scene.lock().unwrap().patrol.segs.iter().find(|s| s.path == SegPath::Pending).map(|s| (s.from, s.to));
        let Some((a, b)) = next else { return };
        let mut goal = r2r::nav2_msgs::action::ComputePathToPose::Goal::default();
        for (p, q) in [(&mut goal.start, a), (&mut goal.goal, b)] {
            p.header.frame_id = self.frame.clone();
            p.pose.position.x = q[0];
            p.pose.position.y = q[1];
            p.pose.orientation.w = 1.0;
        }
        goal.use_start = true;
        let key = seg_key(a, b);
        let req = match cli.send_goal_request(goal) {
            Ok(f) => f,
            Err(_) => return,
        };
        self.busy.store(true, Ordering::SeqCst);
        self.busy_since = Instant::now();
        let (busy, cache, s) = (self.busy.clone(), self.cache.clone(), scene.clone());
        let _ = sp.spawn_local(async move {
            let res = match req.await {
                Ok((_g, result, _fb)) => match result.await {
                    Ok((status, r)) if status == r2r::GoalStatus::Succeeded && r.path.poses.len() >= 2 => {
                        SegPath::Ok(r.path.poses.iter().map(|p| [p.pose.position.x, p.pose.position.y]).collect())
                    }
                    _ => SegPath::NoPath,
                },
                Err(_) => SegPath::NoPath,   // 거절 = 이 구간은 못 감
            };
            cache.lock().unwrap().insert(key, res.clone());
            {
                let mut sc = s.lock().unwrap();
                for sg in sc.patrol.segs.iter_mut() {
                    if seg_key(sg.from, sg.to) == key {
                        sg.path = res.clone();
                    }
                }
            }
            busy.store(false, Ordering::SeqCst);
            repaint();
        });
    }
}

/// 바퀴를 모는 것 (한 번에 하나)
#[derive(Clone, Copy, PartialEq, Eq)]
enum Driver {
    Explore,
    Patrol,
    Goto,
    Nav2,
    Aim,
    /// 아무것도 몰지 않음 (지도 초기화 전에 다 멈춤)
    Stop,
}

/// 한 모드를 시작하기 전에 다른 것들을 멈춤 — 둘이 같이 /cmd_vel 을 내면 로봇이 제자리에서 돌거나 떤다 (섀시 앞에 mux 가 없음).
/// 탐사 끄기(탐사 노드의 물체로 가기·주행 목표도 같이 끝남) · 순찰 끄기(임무 BT + click_patrol) · Nav2 목표 모두 취소 · 조준 취소 · 물체로 가기 지시 지움
#[allow(clippy::too_many_arguments)]
fn quiet(
    d: Driver,
    scene: &Shared,
    cl: &Clients,
    sp: &LocalSpawner,
    node: &r2r::Node,
    nav_cancel_ok: bool,
    cp_stop_ok: bool,
    pub_instr: &r2r::Result<r2r::Publisher<r2r::std_msgs::msg::String>>,
) {
    let (explore_on, goto_on, patrol_on, aim_on, explore_ready, patrol_ready, cancel_ready) = {
        let sc = scene.lock().unwrap();
        let a = sc.launcher.aim_state.as_str();
        (
            sc.explore.running() || sc.explore.state == "navigating",
            sc.explore.goal_status.starts_with("가는 중"),
            sc.patrol.ready && sc.patrol.known && sc.patrol.active,
            !matches!(a, "" | "idle" | "cancelled" | "failed" | "aim_ready" | "preview_ready" | "shot_done" | "shot_rejected" | "shot_unconfirmed" | "stop_unconfirmed"),
            sc.explore.ready,
            sc.patrol.ready,
            sc.launcher.cancel_ready,
        )
    };
    let mut did: Vec<&str> = Vec::new();
    let log = |sc: &mut Scene, what: &str, r: Result<String, String>| {
        if let Err(e) = r {
            sc.push_log(format!("다른 모드 멈춤 실패 ({what}): {e}"));
        }
    };
    if d != Driver::Goto && goto_on {
        if let Ok(pb) = pub_instr {
            let _ = pb.publish(&r2r::std_msgs::msg::String { data: String::new() });
            did.push("물체로 가기");
        }
    }
    if !matches!(d, Driver::Explore | Driver::Goto) && explore_on && explore_ready {
        request(sp, &cl.explore, &r2r::std_srvs::srv::SetBool::Request { data: false }, scene, move |sc, r| log(sc, "탐사", r.map(|x| x.message)));
        did.push("탐사");
    }
    if d != Driver::Patrol {
        if patrol_on && patrol_ready {
            request(sp, &cl.patrol, &r2r::std_srvs::srv::SetBool::Request { data: false }, scene, move |sc, r| log(sc, "순찰", r.map(|x| x.message)));
            did.push("순찰");
        }
        if cp_stop_ok {
            let was = scene.lock().unwrap().patrol.cp_running;
            request(sp, &cl.cp_stop, &r2r::std_srvs::srv::Trigger::Request {}, scene, move |sc, r| {
                if r.is_ok() {
                    sc.patrol.cp_running = false;
                }
                log(sc, "찍어서 순찰", r.map(|x| x.message))
            });
            if was {
                did.push("순찰");
            }
        }
    }
    if !matches!(d, Driver::Nav2 | Driver::Patrol) && nav_cancel_ok {
        // 빈 id · 지금 시각 = 이 시각까지 받은 목표를 모두 취소 (action_msgs/CancelGoal 규약) — 뒤에 새로 오는 목표는 안 건드림
        let mut req = r2r::action_msgs::srv::CancelGoal::Request::default();
        req.goal_info.stamp = now_msg(node);
        request(sp, &cl.nav_cancel, &req, scene, move |sc, r| log(sc, "Nav2 목표", r.map(|_| String::new())));
    }
    if d != Driver::Aim && aim_on && cancel_ready {
        request(sp, &cl.aim_cancel, &r2r::std_srvs::srv::Trigger::Request {}, scene, move |sc, r| log(sc, "조준", r.map(|x| x.message)));
        did.push("조준");
    }
    if !did.is_empty() {
        scene.lock().unwrap().push_log(format!("바퀴는 한 모드만: {} 멈춤", did.join(" · ")));
    }
}

/// 지도 초기화 뒤: 옛 지도 틀(map)로 그린 것을 비움 — SLAM 지도·경로·마커·입자·자세·물체·순찰점, 찍다 만 핀, 구간 경로, map → odom 이력
fn clear_for_new_map(sc: &mut Scene, clear: &[bool], fixed_frame: &str) {
    for (i, c) in clear.iter().enumerate() {
        if *c {
            sc.data[i] = Data::None;
        }
    }
    sc.patrol.segs.clear();
    sc.patrol.clicks.clear();
    sc.patrol.click_at = None;
    sc.tf.forget_children_of(fixed_frame);
    sc.push_log("지도 초기화: 지도·경로·물체·순찰점 그림을 비움".into());
}

fn request<T, F>(sp: &LocalSpawner, cli: &r2r::Client<T>, req: &T::Request, scene: &Shared, done: F)
where
    T: WrappedServiceTypeSupport + 'static,
    F: FnOnce(&mut Scene, Result<T::Response, String>) + 'static,
{
    match cli.request(req) {
        Ok(f) => {
            let s = scene.clone();
            let _ = sp.spawn_local(async move {
                let r = f.await.map_err(|e| e.to_string());
                done(&mut s.lock().unwrap(), r);
                repaint();
            });
        }
        Err(e) => done(&mut scene.lock().unwrap(), Err(e.to_string())),
    }
}

/// 서비스가 떠 있는지: is_available 미래가 지난 간격 안에 풀렸으면 떠 있음 (RViz 패널 service_is_ready 를 0.5 s 마다 보는 것과 같은 뜻)
struct Avail {
    flag: Arc<AtomicBool>,
    waiting: bool,
    ready: bool,
}
impl Avail {
    fn new() -> Self {
        Avail { flag: Arc::new(AtomicBool::new(false)), waiting: false, ready: false }
    }
    fn poll<T: 'static + WrappedServiceTypeSupport>(&mut self, c: &r2r::Client<T>, sp: &LocalSpawner) -> bool {
        if self.flag.swap(false, Ordering::SeqCst) {
            self.ready = true;
            self.waiting = false;
        } else if self.waiting {
            self.ready = false;
        }
        if !self.waiting {
            if let Ok(f) = r2r::Node::is_available(c) {
                let flag = self.flag.clone();
                self.waiting = true;
                let _ = sp.spawn_local(async move {
                    if f.await.is_ok() {
                        flag.store(true, Ordering::SeqCst);
                    }
                });
            }
        }
        self.ready
    }
}

fn now_msg(node: &r2r::Node) -> r2r::builtin_interfaces::msg::Time {
    let d = node.get_ros_clock().lock().unwrap().get_now().unwrap_or_default();
    r2r::Clock::to_builtin_time(&d)
}

fn set_pose(p: &mut r2r::geometry_msgs::msg::Pose, xyyaw: [f64; 3]) {
    p.position.x = xyyaw[0];
    p.position.y = xyyaw[1];
    p.orientation.z = (xyyaw[2] * 0.5).sin();
    p.orientation.w = (xyyaw[2] * 0.5).cos();
}

pub fn default_config_path() -> String {
    // 설치된 share/limo_fire_viewer/config/viewer.yaml, 없으면 소스 옆
    if let Ok(pre) = std::env::var("AMENT_PREFIX_PATH") {
        for p in pre.split(':') {
            let f = std::path::Path::new(p).join("share/limo_fire_viewer/config/viewer.yaml");
            if f.exists() {
                return f.to_string_lossy().into_owned();
            }
        }
    }
    concat!(env!("CARGO_MANIFEST_DIR"), "/config/viewer.yaml").to_string()
}

type SetBool = r2r::std_srvs::srv::SetBool::Service;
type Trigger = r2r::std_srvs::srv::Trigger::Service;

struct Clients {
    explore: r2r::Client<SetBool>,
    smoke: r2r::Client<SetBool>,
    smoke_save: r2r::Client<Trigger>,
    freeze: r2r::Client<SetBool>,
    patrol: r2r::Client<SetBool>,
    mission: r2r::Client<SetBool>,
    undo: r2r::Client<Trigger>,
    clear: r2r::Client<Trigger>,
    aim_start: r2r::Client<Trigger>,
    aim_cancel: r2r::Client<Trigger>,
    aim_params: r2r::Client<r2r::rcl_interfaces::srv::SetParameters::Service>,
    cp_stop: r2r::Client<Trigger>,
    cp_start: r2r::Client<Trigger>,
    map_reset: r2r::Client<Trigger>,
    recorder: r2r::Client<r2r::limo_fire_msgs::srv::Record::Service>,
    nav_cancel: r2r::Client<r2r::action_msgs::srv::CancelGoal::Service>,
    /// 연기 모드 노드가 저장 때 부르는 Nav2 map_saver — 떠 있는지만 봄
    map_saver: r2r::Client<r2r::nav2_msgs::srv::SaveMap::Service>,
}

pub fn start(scene_slot: Arc<Mutex<Option<Shared>>>, tx_started: Sender<Result<Config, String>>, rx: Receiver<Cmd>, quit: Arc<AtomicBool>) {
    let ctx = match r2r::Context::create() {
        Ok(c) => c,
        Err(e) => {
            let _ = tx_started.send(Err(format!("ROS 컨텍스트 실패: {e}")));
            return;
        }
    };
    let mut node = match r2r::Node::create(ctx, "limo_fire_viewer", "") {
        Ok(n) => n,
        Err(e) => {
            let _ = tx_started.send(Err(format!("노드 만들기 실패: {e}")));
            return;
        }
    };
    let param_str = |node: &r2r::Node, k: &str| match node.params.lock().unwrap().get(k).map(|x| x.value.clone()) {
        Some(r2r::ParameterValue::String(s)) if !s.is_empty() => Some(s),
        _ => None,
    };
    let config_path = param_str(&node, "config").unwrap_or_else(default_config_path);
    let use_sim_time = matches!(node.params.lock().unwrap().get("use_sim_time").map(|x| &x.value), Some(r2r::ParameterValue::Bool(true)));
    let mut cfg = match crate::config::load(&config_path) {
        Ok(c) => c,
        Err(e) => {
            let _ = tx_started.send(Err(e));
            return;
        }
    };
    if let Some(f) = param_str(&node, "fixed_frame") {
        cfg.fixed_frame = f;
    }
    if use_sim_time {
        let ts = node.get_time_source();
        if let Err(e) = ts.enable_sim_time(&mut node) {
            eprintln!("[limo_fire_viewer] use_sim_time 켜기 실패: {e}");
        }
    }
    let scene: Shared = Arc::new(Mutex::new(Scene::new(cfg.displays.len(), cfg.tf_history_s)));
    *scene_slot.lock().unwrap() = Some(scene.clone());
    scene.lock().unwrap().push_log(format!("설정: {config_path}"));
    let _ = tx_started.send(Ok(cfg.clone()));

    let mut pool = LocalPool::new();
    let sp = pool.spawner();
    let mut errs: Vec<String> = Vec::new();

    // ---- TF (늘 받음) ----
    let tfq = QosProfile::default().keep_last(100).reliable().volatile();
    let tfsq = QosProfile::default().keep_last(100).reliable().transient_local();
    for (topic, q, st) in [("/tf", tfq, false), ("/tf_static", tfsq, true)] {
        let s = scene.clone();
        if let Err(e) = spawn_sub::<r2r::tf2_msgs::msg::TFMessage, _>(&mut node, &sp, topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            for t in m.transforms {
                let tr = &t.transform;
                let iso = Iso {
                    t: [tr.translation.x, tr.translation.y, tr.translation.z],
                    q: [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w],
                }
                .normalized();
                sc.tf.insert(&t.header.frame_id, &t.child_frame_id, stamp_ns(&t.header.stamp), iso, st);
            }
        }) {
            errs.push(e);
        }
    }

    // ---- 패널 상태 토픽 (발사대 터미널과 같은 토픽) ----
    let pc = cfg.panels.clone();
    let ns = pc.explore.ns.trim_end_matches('/').to_string();
    let aim = pc.launcher.aim.trim_end_matches('/').to_string();
    macro_rules! sub {
        ($t:ty, $topic:expr, $q:expr, |$sc:ident, $m:ident| $body:block) => {{
            let s = scene.clone();
            if let Err(e) = spawn_sub::<$t, _>(&mut node, &sp, &$topic, $q, move |$m| {
                let mut $sc = s.lock().unwrap();
                $body
            }) {
                errs.push(e);
            }
        }};
    }
    use r2r::std_msgs::msg::{Bool as RBool, String as RString};
    sub!(RString, format!("{ns}/state"), latched(), |sc, m| { sc.explore.state = m.data; });
    sub!(RBool, format!("{ns}/done"), latched(), |sc, m| { sc.explore.done = m.data; });
    sub!(RString, format!("{ns}/status"), QosProfile::default().keep_last(10), |sc, m| { sc.explore.status = m.data; });
    sub!(RString, pc.objects.goal_status_topic, latched(), |sc, m| {
        sc.explore.goal_status = m.data;
        sc.explore.goal_status_n += 1;
    });
    {
        // 리모컨 SWB (탐사 노드 rc_qos 와 같이 best effort) — "가기" 전에 오토가 아니면 까닭을 미리 보임
        let (b, auto) = (pc.objects.rc_button, pc.objects.rc_auto_value);
        sub!(r2r::sensor_msgs::msg::Joy, pc.objects.rc_topic, QosProfile::default().keep_last(5).best_effort().volatile(), |sc, m| {
            sc.explore.rc = Some((Instant::now(), m.buttons.get(b).copied() == Some(auto)));
        });
    }
    sub!(r2r::limo_fire_msgs::msg::SmokeStatus, pc.smoke.status, latched(), |sc, m| {
        if sc.smoke.known && sc.smoke.active != m.active {
            sc.smoke.sigma_xy = -1.0;
            sc.smoke.sigma_yaw = -1.0;
        }
        sc.smoke.known = true;
        sc.smoke.active = m.active;
        sc.smoke.localization = m.localization;
        sc.smoke.fallback = m.fallback;
        sc.smoke.reason = m.reason;
        sc.smoke.added_cells = m.added_cells;
    });
    sub!(RString, pc.smoke.people_sensor, latched(), |sc, m| { sc.smoke.people_sensor = Some((Instant::now(), m.data)); });
    sub!(RBool, pc.smoke.frozen, latched(), |sc, m| { sc.smoke.frozen = m.data; });
    // "불 감지" 단추: 탐지 상자와 잰 거리 (영상이 아니라 상자 글이라 가벼움)
    {
        use r2r::vision_msgs::msg::Detection2DArray;
        let (c, class) = (pc.fire.clone(), pc.fire.class.clone());
        sub!(Detection2DArray, pc.fire.detections, QosProfile::sensor_data().keep_last(2), |sc, m| {
            let best = |d: &r2r::vision_msgs::msg::Detection2D| d.results.first().map(|r| (r.hypothesis.class_id.clone(), r.hypothesis.score, d.bbox.size_x));
            let dets: Vec<_> = m.detections.iter().filter_map(best).collect();
            sc.fire.frame(dets.iter().map(|d| (d.0.as_str(), d.1, d.2)), &c, Instant::now());
        });
        sub!(Detection2DArray, pc.fire.depth, QosProfile::sensor_data().keep_last(2), |sc, m| {
            let ok = |d: &r2r::vision_msgs::msg::Detection2D| d.results.first().is_some_and(|r| r.hypothesis.class_id == class && r.pose.pose.position.z.is_finite() && r.pose.pose.position.z > 0.0);
            if m.detections.iter().any(ok) {
                sc.fire.measured(Instant::now());
            }
        });
    }
    // 임무 BT 현황판: "단계" 줄만 꺼내 위 흐름 띠에 (임무 BT status_overlay.cpp 의 표 형식)
    if !pc.patrol.mission_overlay.is_empty() {
        sub!(r2r::rviz_2d_overlay_msgs::msg::OverlayText, pc.patrol.mission_overlay, latched(), |sc, m| {
            sc.mission_stage = overlay_row(&m.text, "단계").unwrap_or_default();
        });
    }
    sub!(r2r::geometry_msgs::msg::PoseWithCovarianceStamped, pc.smoke.pose, QosProfile::default().keep_last(10), |sc, m| {
        let c = &m.pose.covariance;
        if c.len() == 36 {
            sc.smoke.sigma_xy = c[0].max(c[7]).max(0.0).sqrt();
            sc.smoke.sigma_yaw = c[35].max(0.0).sqrt();
        }
    });
    sub!(RBool, pc.patrol.mission_enabled, latched(), |sc, m| { sc.mission.enabled = Some(m.data); });
    sub!(RString, pc.patrol.mission_events, QosProfile::default().keep_last(50).reliable(), |sc, m| {
        if let Some(t) = call119_text(&m.data) {
            sc.mission.call119 = Some((Instant::now(), t));
        }
    });
    sub!(RBool, pc.patrol.active, latched(), |sc, m| {
        sc.patrol.known = true;
        sc.patrol.active = m.data;
    });
    sub!(r2r::nav_msgs::msg::Path, pc.patrol.route, latched(), |sc, m| {
        sc.patrol.points = m.poses.len() as i32;
        if m.poses.is_empty() {
            sc.patrol.cp_running = false; // 점이 없으면 찍어서 순찰은 스스로 멈춤
        }
    });
    // 지도 초기화: 번호가 바뀌면(이 화면이 누르지 않았어도) 옛 지도 틀의 그림을 비움
    {
        let clear: Vec<bool> = cfg
            .displays
            .iter()
            .map(|d| match d.kind {
                crate::config::DisplayKind::Map => pc.map_reset.clear_maps.contains(&d.topic),
                crate::config::DisplayKind::Path
                | crate::config::DisplayKind::MarkerArray
                | crate::config::DisplayKind::ParticleCloud
                | crate::config::DisplayKind::PoseCov
                | crate::config::DisplayKind::Objects
                | crate::config::DisplayKind::Patrol => true,
                _ => false,
            })
            .collect();
        let fixed = cfg.fixed_frame.clone();
        sub!(r2r::std_msgs::msg::UInt32, pc.map_reset.epoch, latched(), |sc, m| {
            if sc.map_reset.epoch.map(|e| e != m.data).unwrap_or(false) {
                clear_for_new_map(&mut sc, &clear, &fixed);
            }
            sc.map_reset.epoch = Some(m.data);
        });
    }
    sub!(RString, pc.map_reset.status, latched(), |sc, m| { sc.map_reset.status = m.data; });
    sub!(r2r::limo_fire_msgs::msg::RecorderStatus, pc.recorder.status, latched(), |sc, m| { sc.recorder.status = Some((Instant::now(), m)); });
    sub!(RString, pc.launcher.state, latched(), |sc, m| { sc.launcher.lever_state = m.data; });
    sub!(RString, pc.launcher.status, latched(), |sc, m| { sc.launcher.lever_status = m.data; });
    sub!(RString, format!("{aim}/state"), latched(), |sc, m| {
        // 쏘기 직전(wait_shot)으로 바뀌면 그때 수치·영상을 발사 기록에 (처음 붙을 때 다시 오는 지난 상태는 record 가 거름)
        if m.data == "wait_shot" && sc.launcher.aim_state != "wait_shot" {
            crate::shots::record(&mut sc);
        }
        sc.launcher.aim_state = m.data;
    });
    sub!(r2r::limo_fire_msgs::msg::AimMetrics, format!("{aim}/metrics"), QosProfile::default().keep_last(2), |sc, m| {
        sc.launcher.metrics = Some((Instant::now(), m));
    });
    sub!(RString, format!("{aim}/status"), latched(), |sc, m| { sc.launcher.aim_status = m.data; });

    let svc = QosProfile::services_default();
    let clients = (|| -> r2r::Result<Clients> {
        Ok(Clients {
            explore: node.create_client::<SetBool>(&format!("{ns}/enable"), svc.clone())?,
            smoke: node.create_client::<SetBool>(&pc.smoke.set, svc.clone())?,
            smoke_save: node.create_client::<Trigger>(&pc.smoke.save_map, svc.clone())?,
            freeze: node.create_client::<SetBool>(&pc.smoke.freeze, svc.clone())?,
            patrol: node.create_client::<SetBool>(&pc.patrol.set_patrol, svc.clone())?,
            mission: node.create_client::<SetBool>(&pc.patrol.mission_set, svc.clone())?,
            undo: node.create_client::<Trigger>(&pc.patrol.undo, svc.clone())?,
            clear: node.create_client::<Trigger>(&pc.patrol.clear, svc.clone())?,
            aim_start: node.create_client::<Trigger>(&format!("{aim}/start"), svc.clone())?,
            aim_cancel: node.create_client::<Trigger>(&format!("{aim}/cancel"), svc.clone())?,
            aim_params: node.create_client::<r2r::rcl_interfaces::srv::SetParameters::Service>(&format!("{aim}/set_parameters"), svc.clone())?,
            cp_stop: node.create_client::<Trigger>(&pc.patrol.stop, svc.clone())?,
            cp_start: node.create_client::<Trigger>(&pc.patrol.start, svc.clone())?,
            map_reset: node.create_client::<Trigger>(&pc.map_reset.reset, svc.clone())?,
            recorder: node.create_client::<r2r::limo_fire_msgs::srv::Record::Service>(&pc.recorder.record, svc.clone())?,
            nav_cancel: node.create_client::<r2r::action_msgs::srv::CancelGoal::Service>(&cfg.tools.nav_cancel_service, svc.clone())?,
            map_saver: node.create_client::<r2r::nav2_msgs::srv::SaveMap::Service>(&pc.smoke.map_saver, svc.clone())?,
        })
    })();
    let cl = match clients {
        Ok(c) => c,
        Err(e) => {
            scene.lock().unwrap().push_log(format!("서비스 클라이언트 만들기 실패: {e}"));
            return;
        }
    };
    let mut av: Vec<Avail> = (0..15).map(|_| Avail::new()).collect();

    // ---- 도구 (RViz Publish Point · 2D Pose Estimate · 2D Goal Pose 와 같은 토픽) ----
    let tq = QosProfile::default().keep_last(5).reliable().volatile();
    let pub_point = node.create_publisher::<r2r::geometry_msgs::msg::PointStamped>(&cfg.tools.publish_point_topic, tq.clone());
    let pub_init = node.create_publisher::<r2r::geometry_msgs::msg::PoseWithCovarianceStamped>(&cfg.tools.initial_pose_topic, tq.clone());
    let pub_goal = node.create_publisher::<r2r::geometry_msgs::msg::PoseStamped>(&cfg.tools.goal_topic, tq);
    // 물체 목록 칸 "그리로 가": 탐사 지시 글 (limo_fire_explore /explore/goal, std_msgs/String)
    let pub_instr = node.create_publisher::<r2r::std_msgs::msg::String>(&pc.objects.goal_topic, QosProfile::default().keep_last(10));

    // ---- 표시 ----
    let mut handles: Vec<Vec<AbortHandle>> = (0..cfg.displays.len()).map(|_| Vec::new()).collect();
    for (i, d) in cfg.displays.iter().enumerate() {
        let group_on = cfg.groups.iter().find(|g| g.name == d.group).map(|g| g.enabled).unwrap_or(true);
        if d.enabled && group_on {
            handles[i] = crate::subs::enable(&mut node, &sp, &scene, i, d);
        }
    }
    for e in errs {
        scene.lock().unwrap().push_log(e);
    }
    // 대신 볼 영상(fallback_topic)·겹칠 탐지·분할: 결과 영상이 안 올 때만 구독 (아래 poll 마다 — subs::fallback_step)
    let mut fallbacks: Vec<(usize, Vec<AbortHandle>, Option<Instant>)> = cfg
        .displays
        .iter()
        .enumerate()
        .filter(|(i, d)| d.kind == DisplayKind::Image && !d.fallback_topic.is_empty() && d.enabled && !handles[*i].is_empty())
        .map(|(i, _)| (i, Vec::new(), None))
        .collect();

    let poll = Duration::from_secs_f64(cfg.service_poll_s.max(0.1));
    let mut next_poll = Instant::now();
    let reply_timeout = Duration::from_secs_f64(cfg.reply_timeout_s.max(0.5));
    let mut last_repaint = Instant::now();
    let mut browser_open = false;
    let (mut nav_cancel_ok, mut cp_stop_ok) = (false, false);
    let mut next_topics = Instant::now();
    let mut browse_handle: Option<AbortHandle> = None;
    let mut planner = SegPlanner::new(&mut node, &sp, &cfg);
    while !quit.load(Ordering::SeqCst) {
        node.spin_once(Duration::from_millis(20));
        pool.run_until_stalled();
        while let Ok(cmd) = rx.try_recv() {
            match cmd {
                Cmd::BrowserOpen(on) => {
                    browser_open = on;
                    next_topics = Instant::now();
                    if !on {
                        if let Some(h) = browse_handle.take() {
                            h.abort();
                        }
                    }
                }
                Cmd::BrowseSelect(sel) => {
                    if let Some(h) = browse_handle.take() {
                        h.abort();
                    }
                    {
                        let mut sc = scene.lock().unwrap();
                        let b = &mut sc.browser;
                        b.json = None;
                        b.image = None;
                        b.times.clear();
                        b.series.clear();
                        b.error.clear();
                        b.selected = sel.clone();
                    }
                    if let Some((name, typ)) = sel {
                        browse_handle = crate::subs::browse(&mut node, &sp, &scene, &name, &typ);
                    }
                }
                Cmd::ExploreGoal(text) => {
                    if !text.is_empty() {
                        quiet(Driver::Goto, &scene, &cl, &sp, &node, nav_cancel_ok, cp_stop_ok, &pub_instr);
                    }
                    // 낸 때·받는 노드 수·그때의 답 횟수를 남김 → 물체 목록 칸이 "보냄 → 탐사 노드 답 / 응답 없음" 을 보임
                    let mut sc = scene.lock().unwrap();
                    match &pub_instr {
                        Ok(pb) => {
                            let subscribers = pb.get_inter_process_subscription_count().ok();
                            match pb.publish(&r2r::std_msgs::msg::String { data: text.clone() }) {
                                Ok(()) if !text.is_empty() => {
                                    let status_n = sc.explore.goal_status_n;
                                    sc.explore.goal_sent = Some(GoalSent { at: Instant::now(), text, subscribers, status_n });
                                }
                                Ok(()) => sc.explore.goal_sent = None,
                                Err(e) => sc.push_log(format!("{} 발행 실패: {e}", pc.objects.goal_topic)),
                            }
                        }
                        Err(e) => sc.push_log(format!("{} 발행자 없음: {e}", pc.objects.goal_topic)),
                    }
                }
                Cmd::ExploreToggle => {
                    let want = {
                        let mut sc = scene.lock().unwrap();
                        if !sc.explore.ready {
                            sc.explore.error = format!("{ns}/enable 서비스 없음 — 탐사 노드를 띄웠나? (README)");
                            continue;
                        }
                        sc.explore.pending = Some(Instant::now());
                        sc.explore.error.clear();
                        !sc.explore.running()
                    };
                    if want {
                        quiet(Driver::Explore, &scene, &cl, &sp, &node, nav_cancel_ok, cp_stop_ok, &pub_instr);
                    }
                    request(&sp, &cl.explore, &r2r::std_srvs::srv::SetBool::Request { data: want }, &scene, move |sc, r| {
                        sc.explore.pending = None;
                        match r {
                            Ok(r) if r.success => {
                                sc.explore.enabled = want;
                                if want {
                                    sc.explore.done = false;
                                }
                            }
                            Ok(r) => sc.explore.error = format!("거절: {}", r.message),
                            Err(e) => sc.explore.error = format!("요청 실패: {e}"),
                        }
                    });
                }
                Cmd::SmokeToggle => {
                    let want = {
                        let mut sc = scene.lock().unwrap();
                        if !sc.smoke.ready {
                            sc.smoke.error =
                                format!("{} 서비스 없음 — 연기 모드 노드가 안 떠 있음", pc.smoke.set);
                            continue;
                        }
                        sc.smoke.pending = Some(Instant::now());
                        sc.smoke.error.clear();
                        !sc.smoke.active
                    };
                    request(&sp, &cl.smoke, &r2r::std_srvs::srv::SetBool::Request { data: want }, &scene, |sc, r| {
                        sc.smoke.pending = None;
                        match r {
                            Ok(r) if r.success => sc.smoke.message = r.message,
                            Ok(r) => sc.smoke.error = format!("거절: {}", r.message),
                            Err(e) => sc.smoke.error = format!("요청 실패: {e}"),
                        }
                    });
                }
                Cmd::MapFreeze(on) => {
                    {
                        let mut sc = scene.lock().unwrap();
                        sc.smoke.freezing = Some(Instant::now());
                        sc.smoke.freeze_msg.clear();
                    }
                    request(&sp, &cl.freeze, &r2r::std_srvs::srv::SetBool::Request { data: on }, &scene, |sc, r| {
                        sc.smoke.freezing = None;
                        sc.smoke.freeze_msg = match r {
                            Ok(r) if r.success => r.message,
                            Ok(r) => format!("거절: {}", r.message),
                            Err(e) => format!("요청 실패: {e}"),
                        };
                    });
                }
                Cmd::SmokeSave => {
                    {
                        let mut sc = scene.lock().unwrap();
                        sc.smoke.saving = Some(Instant::now());
                        sc.smoke.error.clear();
                    }
                    request(&sp, &cl.smoke_save, &r2r::std_srvs::srv::Trigger::Request {}, &scene, |sc, r| {
                        sc.smoke.saving = None;
                        match r {
                            Ok(r) if r.success => sc.smoke.saved = r.message,
                            Ok(r) => sc.smoke.error = format!("저장 거절: {}", r.message),
                            Err(e) => sc.smoke.error = format!("저장 요청 실패: {e}"),
                        }
                    });
                }
                Cmd::MissionSet(on) => {
                    {
                        let mut sc = scene.lock().unwrap();
                        sc.mission.pending = Some(Instant::now());
                        sc.mission.error.clear();
                    }
                    // 켜면 주행을 임무 BT 에 넘김: 찍어서 순찰이 돌고 있으면 멈춤 (둘이 같이 목표를 내지 않게)
                    if on && cp_stop_ok && scene.lock().unwrap().patrol.cp_running {
                        request(&sp, &cl.cp_stop, &r2r::std_srvs::srv::Trigger::Request {}, &scene, |sc, r| match r {
                            Ok(_) => sc.patrol.cp_running = false,
                            Err(e) => sc.push_log(format!("찍어서 순찰 멈춤 실패: {e}")),
                        });
                    }
                    request(&sp, &cl.mission, &r2r::std_srvs::srv::SetBool::Request { data: on }, &scene, |sc, r| {
                        sc.mission.pending = None;
                        match r {
                            Ok(r) if r.success => {}
                            Ok(r) => sc.mission.error = format!("거절: {}", r.message),
                            Err(e) => sc.mission.error = format!("요청 실패: {e}"),
                        }
                    });
                }
                Cmd::PatrolToggle => {
                    // 임무 BT(/mission/set_patrol)가 있으면 그것으로, 없으면 찍어서 순찰(click_patrol ~/start·~/stop)로 — real.launch.xml 기본은 뒤
                    let (want, mission) = {
                        let mut sc = scene.lock().unwrap();
                        if !sc.patrol.can_run() {
                            sc.patrol.error = format!("{} · {} 서비스 없음 — 순찰 노드가 안 떠 있음 (real.launch.xml 이 띄움)", pc.patrol.set_patrol, pc.patrol.start);
                            continue;
                        }
                        sc.patrol.pending = Some(Instant::now());
                        sc.patrol.error.clear();
                        (!sc.patrol.on(), sc.patrol.ready)
                    };
                    if want {
                        quiet(Driver::Patrol, &scene, &cl, &sp, &node, nav_cancel_ok, cp_stop_ok, &pub_instr);
                    }
                    if mission {
                        request(&sp, &cl.patrol, &r2r::std_srvs::srv::SetBool::Request { data: want }, &scene, |sc, r| {
                            sc.patrol.pending = None;
                            match r {
                                Ok(r) if r.success => sc.patrol.message = r.message,
                                Ok(r) => sc.patrol.error = format!("거절: {}", r.message),
                                Err(e) => sc.patrol.error = format!("요청 실패: {e}"),
                            }
                        });
                    } else {
                        let c = if want { &cl.cp_start } else { &cl.cp_stop };
                        request(&sp, c, &r2r::std_srvs::srv::Trigger::Request {}, &scene, move |sc, r| {
                            sc.patrol.pending = None;
                            match r {
                                Ok(r) if r.success => {
                                    sc.patrol.cp_running = want;
                                    sc.patrol.message = r.message;
                                }
                                Ok(r) => sc.patrol.error = format!("거절: {}", r.message),
                                Err(e) => sc.patrol.error = format!("요청 실패: {e}"),
                            }
                        });
                    }
                }
                Cmd::MapReset => {
                    {
                        let mut sc = scene.lock().unwrap();
                        if !sc.map_reset.ready {
                            sc.map_reset.error = format!("{} 서비스 없음 — 지도 만들기(slam:=true)로 띄웠나?", pc.map_reset.reset);
                            continue;
                        }
                        if sc.smoke.known && sc.smoke.active {
                            sc.map_reset.error = "연기 모드가 켜져 있음 — 끈 뒤 초기화".into();
                            continue;
                        }
                        sc.map_reset.pending = Some(Instant::now());
                        sc.map_reset.error.clear();
                        sc.map_reset.message.clear();
                    }
                    // 탐사·순찰·Nav2 목표·조준·물체로 가기를 먼저 멈춤 (탐사 판은 map_reset 이 /explore/reset 으로 비움)
                    quiet(Driver::Stop, &scene, &cl, &sp, &node, nav_cancel_ok, cp_stop_ok, &pub_instr);
                    request(&sp, &cl.map_reset, &r2r::std_srvs::srv::Trigger::Request {}, &scene, |sc, r| {
                        sc.map_reset.pending = None;
                        match r {
                            Ok(r) if r.success => sc.map_reset.message = r.message,
                            Ok(r) => sc.map_reset.error = format!("거절: {}", r.message),
                            Err(e) => sc.map_reset.error = format!("요청 실패: {e}"),
                        }
                    });
                }
                Cmd::Record(start, label) => {
                    {
                        let mut sc = scene.lock().unwrap();
                        if !sc.recorder.ready {
                            sc.recorder.error = format!("{} 서비스 없음 — 녹화 노드(limo_fire_recorder)가 안 떠 있음", pc.recorder.record);
                            continue;
                        }
                        sc.recorder.pending = Some(Instant::now());
                        sc.recorder.error.clear();
                    }
                    request(&sp, &cl.recorder, &r2r::limo_fire_msgs::srv::Record::Request { start, label }, &scene, |sc, r| {
                        sc.recorder.pending = None;
                        match r {
                            Ok(r) if r.success => {}
                            Ok(r) => sc.recorder.error = format!("녹화 거절: {}", r.message),
                            Err(e) => sc.recorder.error = format!("녹화 요청 실패: {e}"),
                        }
                    });
                }
                Cmd::PatrolUndo | Cmd::PatrolClear => {
                    let (c, name) = if matches!(cmd, Cmd::PatrolUndo) { (&cl.undo, &pc.patrol.undo) } else { (&cl.clear, &pc.patrol.clear) };
                    {
                        let mut sc = scene.lock().unwrap();
                        if !sc.patrol.cp_ready {
                            sc.patrol.error = format!("{name} 서비스 없음 — 찍어서 순찰(click_patrol)을 띄웠나?");
                            continue;
                        }
                        sc.patrol.error.clear();
                    }
                    request(&sp, c, &r2r::std_srvs::srv::Trigger::Request {}, &scene, |sc, r| match r {
                        Ok(r) => sc.patrol.message = r.message,
                        Err(e) => sc.patrol.error = format!("요청 실패: {e}"),
                    });
                }
                Cmd::AimStart => {
                    quiet(Driver::Aim, &scene, &cl, &sp, &node, nav_cancel_ok, cp_stop_ok, &pub_instr);
                    // 누르면 바로 조준 노드 ~/start. 움직임 안전은 리모컨 오토(섀시)와 조준 노드 자체 조건이 맡고, 거절하면 그 까닭만 보임
                    {
                        let mut sc = scene.lock().unwrap();
                        sc.launcher.pending = Some(Instant::now());
                        sc.launcher.error.clear();
                    }
                    request(&sp, &cl.aim_start, &r2r::std_srvs::srv::Trigger::Request {}, &scene, |sc, r| {
                        sc.launcher.pending = None;
                        match r {
                            Ok(r) if r.success => sc.launcher.message = String::new(),
                            Ok(r) => sc.launcher.error = format!("조준 거절: {}", r.message),
                            Err(e) => sc.launcher.error = format!("조준 요청 실패: {e}"),
                        }
                    });
                }
                Cmd::AimCancel => {
                    scene.lock().unwrap().launcher.error.clear();
                    request(&sp, &cl.aim_cancel, &r2r::std_srvs::srv::Trigger::Request {}, &scene, |sc, r| match r {
                        Ok(r) => sc.launcher.message = format!("취소: {}", r.message),
                        Err(e) => sc.launcher.error = format!("취소 요청 실패: {e} — 로봇 정지를 직접 확인"),
                    });
                }
                Cmd::AimBias(v) => {
                    scene.lock().unwrap().launcher.error.clear();
                    let mut req = r2r::rcl_interfaces::srv::SetParameters::Request::default();
                    let mut p = r2r::rcl_interfaces::msg::Parameter::default();
                    p.name = "aim_yaw_bias_deg".into();
                    p.value.type_ = 3; // rcl_interfaces/ParameterType PARAMETER_DOUBLE
                    p.value.double_value = v;
                    req.parameters.push(p);
                    request(&sp, &cl.aim_params, &req, &scene, move |sc, r| match r {
                        Ok(r) if r.results.first().map_or(false, |x| x.successful) => {
                            sc.launcher.message = format!("보정 각 {v:+.4}° 적용 — 다음 조준부터, 다시 켜도 씀")
                        }
                        Ok(r) => sc.launcher.error = format!("보정 각 거절: {}", r.results.first().map(|x| x.reason.clone()).unwrap_or_default()),
                        Err(e) => sc.launcher.error = format!("보정 각 요청 실패: {e}"),
                    });
                }
                Cmd::AimDistance(v) => {
                    scene.lock().unwrap().launcher.error.clear();
                    let mut req = r2r::rcl_interfaces::srv::SetParameters::Request::default();
                    let mut p = r2r::rcl_interfaces::msg::Parameter::default();
                    p.name = "desired_distance_m".into();
                    p.value.type_ = 3; // PARAMETER_DOUBLE
                    p.value.double_value = v;
                    req.parameters.push(p);
                    request(&sp, &cl.aim_params, &req, &scene, move |sc, r| match r {
                        Ok(r) if r.results.first().map_or(false, |x| x.successful) => {
                            sc.launcher.message = format!("정지 거리 {v:.2} m 적용 — 다음 조준부터, 다시 켜도 씀")
                        }
                        Ok(r) => sc.launcher.error = format!("정지 거리 거절: {}", r.results.first().map(|x| x.reason.clone()).unwrap_or_default()),
                        Err(e) => sc.launcher.error = format!("정지 거리 요청 실패: {e}"),
                    });
                }
                Cmd::PublishPoint(p) => {
                    if let Ok(pb) = &pub_point {
                        let mut m = r2r::geometry_msgs::msg::PointStamped::default();
                        m.header.frame_id = cfg.fixed_frame.clone();
                        m.header.stamp = now_msg(&node);
                        m.point.x = p[0];
                        m.point.y = p[1];
                        m.point.z = p[2];
                        let _ = pb.publish(&m);
                    }
                }
                Cmd::InitialPose(p) => {
                    if let Ok(pb) = &pub_init {
                        let mut m = r2r::geometry_msgs::msg::PoseWithCovarianceStamped::default();
                        m.header.frame_id = cfg.fixed_frame.clone();
                        m.header.stamp = now_msg(&node);
                        set_pose(&mut m.pose.pose, p);
                        let mut c = vec![0.0; 36];
                        c[0] = cfg.tools.initial_pose_cov_x;
                        c[7] = cfg.tools.initial_pose_cov_y;
                        c[35] = cfg.tools.initial_pose_cov_yaw;
                        m.pose.covariance = c;
                        let _ = pb.publish(&m);
                    }
                }
                Cmd::Goal(p) => {
                    quiet(Driver::Nav2, &scene, &cl, &sp, &node, nav_cancel_ok, cp_stop_ok, &pub_instr);
                    if let Ok(pb) = &pub_goal {
                        let mut m = r2r::geometry_msgs::msg::PoseStamped::default();
                        m.header.frame_id = cfg.fixed_frame.clone();
                        m.header.stamp = now_msg(&node);
                        set_pose(&mut m.pose, p);
                        let _ = pb.publish(&m);
                    }
                }
            }
        }
        pool.run_until_stalled();
        planner.tick(&sp, &scene);
        flush_repaint(&mut last_repaint);
        // 토픽 보기 칸이 열려 있을 때만 2 s 마다 토픽 목록
        if browser_open && next_topics <= Instant::now() {
            next_topics = Instant::now() + Duration::from_secs(2);
            if let Ok(map) = node.get_topic_names_and_types() {
                let mut v: Vec<(String, String, usize)> = map
                    .into_iter()
                    .map(|(n, t)| {
                        let pubs = node.get_publishers_info_by_topic(&n, false).map(|p| p.len()).unwrap_or(0);
                        (n, t.first().cloned().unwrap_or_default(), pubs)
                    })
                    .collect();
                v.sort();
                scene.lock().unwrap().browser.topics = v;
                repaint();
            }
        }
        if Instant::now() >= next_poll {
            next_poll = Instant::now() + poll;
            for (i, hs, since) in fallbacks.iter_mut() {
                let d = &cfg.displays[*i];
                let main_age = match &scene.lock().unwrap().data[*i] {
                    Data::Image(Some(o)) => Some(o.recv.elapsed().as_secs_f32()),
                    _ => None,
                };
                match crate::subs::fallback_step(main_age, since.map(|t| t.elapsed().as_secs_f32()), d.fallback_after_s, d.fallback_hold_s) {
                    FallbackStep::Subscribe => {
                        *hs = crate::subs::enable_fallback(&mut node, &sp, &scene, *i, d);
                        *since = Some(Instant::now());
                    }
                    FallbackStep::Unsubscribe => {
                        // 손잡이를 끊으면 r2r 가 그 토픽의 다음 메시지에서 구독을 없앤다
                        hs.drain(..).for_each(|h| h.abort());
                        *since = None;
                    }
                    FallbackStep::Keep => {}
                }
            }
            let r = [
                av[0].poll(&cl.explore, &sp),
                av[1].poll(&cl.smoke, &sp),
                av[2].poll(&cl.smoke_save, &sp),
                av[3].poll(&cl.patrol, &sp),
                av[4].poll(&cl.undo, &sp),
                av[5].poll(&cl.aim_start, &sp),
                av[6].poll(&cl.aim_cancel, &sp),
                av[8].poll(&cl.map_saver, &sp),
                av[7].poll(&cl.nav_cancel, &sp),
                av[9].poll(&cl.cp_stop, &sp),
                av[10].poll(&cl.cp_start, &sp),
                av[11].poll(&cl.map_reset, &sp),
                av[12].poll(&cl.recorder, &sp),
                av[13].poll(&cl.mission, &sp),
                av[14].poll(&cl.freeze, &sp),
            ];
            let now_ns = node.get_ros_clock().lock().unwrap().get_now().unwrap_or_default().as_nanos() as i64;
            let mut sc = scene.lock().unwrap();
            sc.explore.ready = r[0];
            sc.smoke.ready = r[1];
            sc.smoke.save_ready = r[2];
            sc.mission.ready = r[13];
            sc.smoke.freeze_ready = r[14];
            // 꺼진 임무 BT 는 순찰을 안 돌림 — 그때 순찰 단추는 찍어서 순찰로
            sc.patrol.ready = r[3] && !sc.mission.off();
            sc.patrol.cp_ready = r[4];
            sc.launcher.start_ready = r[5];
            sc.launcher.cancel_ready = r[6];
            sc.smoke.saver_ready = r[7];
            nav_cancel_ok = r[8];
            cp_stop_ok = r[9];
            sc.patrol.cp_start_ready = r[10];
            sc.map_reset.ready = r[11];
            sc.recorder.ready = r[12];
            sc.ros_now_ns = now_ns;
            repaint(); // 서비스가 뜨고 짐·답 없음 같은 패널 글 (0.5 s 마다)
            // 답이 안 오는 요청은 버튼을 다시 살리고 알린다 (RViz 패널은 영영 기다림)
            let msg = format!("답 없음 ({:.0} s) — 노드가 바쁘거나 멈춤", reply_timeout.as_secs_f64());
            let st = &mut *sc;
            for (pending, err) in [
                (&mut st.explore.pending, &mut st.explore.error),
                (&mut st.smoke.pending, &mut st.smoke.error),
                (&mut st.smoke.freezing, &mut st.smoke.freeze_msg),
                (&mut st.patrol.pending, &mut st.patrol.error),
                (&mut st.mission.pending, &mut st.mission.error),
                (&mut st.launcher.pending, &mut st.launcher.error),
            ] {
                if pending.map(|t| t.elapsed() > reply_timeout).unwrap_or(false) {
                    *pending = None;
                    *err = msg.clone();
                }
            }
            // 지도 초기화는 Cartographer 를 다시 띄우고 새 지도 첫 장까지 기다려 답이 늦음 — 따로 긴 시간
            if st.map_reset.pending.map(|t| t.elapsed().as_secs_f64() > pc.map_reset.timeout_s).unwrap_or(false) {
                st.map_reset.pending = None;
                st.map_reset.error = format!("답 없음 ({:.0} s) — map_reset 로그 확인", pc.map_reset.timeout_s);
            }
            if st.recorder.pending.map(|t| t.elapsed() > reply_timeout).unwrap_or(false) {
                st.recorder.pending = None;
                st.recorder.error = msg.clone();
            }
            if st.smoke.saving.map(|t| t.elapsed() > reply_timeout).unwrap_or(false) {
                st.smoke.saving = None;
                st.smoke.error = msg;
            }
        }
    }
}

/// 임무 알림 한 줄 JSON 이 119 신고면 사람이 읽는 글: 어디서 봤나 · 사건 · 위치
fn call119_text(json: &str) -> Option<String> {
    let v: serde_json::Value = serde_json::from_str(json).ok()?;
    if v.get("event")?.as_str()? != "CALL_119" {
        return None;
    }
    let mut t = if v.get("source").and_then(|s| s.as_str()) == Some("smoke_search") { "열화상으로 불 발견 (연기 속)".to_string() } else { "카메라로 불 발견".to_string() };
    if let Some(n) = v.get("incident").and_then(|n| n.as_i64()) {
        t += &format!(" · 사건 {n}");
    }
    if let Some(p) = v.get("location").and_then(|p| p.as_array()) {
        if let (Some(x), Some(y)) = (p.first().and_then(|x| x.as_f64()), p.get(1).and_then(|y| y.as_f64())) {
            t += &format!(" · 위치 ({x:.1}, {y:.1}) m");
        }
    }
    if let Some(c) = v.get("temp_c").and_then(|c| c.as_f64()) {
        t += &format!(" · {c:.0} °C");
    }
    Some(t)
}
