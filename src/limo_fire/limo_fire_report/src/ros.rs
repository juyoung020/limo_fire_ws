//! ROS 스레드: 토픽을 받아 Robot 을 채우고, 폰에서 온 비상정지·복귀를 로봇에 보낸다.
//! 이름·QoS 는 운용 화면(limo_fire_viewer)과 같은 것을 쓴다 — 로봇 쪽 노드는 바꾸지 않는다.
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures::executor::{LocalPool, LocalSpawner};
use futures::future::{self, AbortHandle};
use futures::task::LocalSpawnExt;
use futures::StreamExt;
use r2r::limo_fire_msgs::action::Launch;
use r2r::nav2_msgs::action::NavigateToPose;
use r2r::rcl_interfaces::srv::SetParameters;
use r2r::std_msgs::msg::{Bool as RBool, String as RString};
use r2r::std_srvs::srv::{SetBool, Trigger};
use r2r::{QosProfile, WrappedServiceTypeSupport, WrappedTypesupport};

use crate::config::Config;
use crate::http::{Cmd, Hub, Reply};
use crate::robot::{map_json, overlay_row, temp_byte, Return, Robot, Shot, Thing};
use crate::tf::Iso;

type Shared = Arc<Mutex<Robot>>;
/// 발사대가 받은 발사 — 비상정지가 취소할 수 있게 들고 있는다
type ShotGoal = Arc<Mutex<Option<r2r::ActionClientGoal<Launch::Action>>>>;

fn latched() -> QosProfile {
    QosProfile::default().keep_last(1).reliable().transient_local()
}
fn sensor() -> QosProfile {
    QosProfile::default().keep_last(2).best_effort().volatile()
}

fn sub<T, F>(node: &mut r2r::Node, sp: &LocalSpawner, topic: &str, q: QosProfile, mut f: F) -> Option<AbortHandle>
where
    T: WrappedTypesupport + 'static,
    F: FnMut(T) + 'static,
{
    let stream = match node.subscribe::<T>(topic, q) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[limo_fire_report] {topic} 구독 실패: {e}");
            return None;
        }
    };
    let (fut, h) = future::abortable(stream.for_each(move |m| {
        f(m);
        future::ready(())
    }));
    let _ = sp.spawn_local(async move {
        let _ = fut.await;
    });
    Some(h)
}

struct Clients {
    explore: r2r::Client<SetBool::Service>,
    smoke: r2r::Client<SetBool::Service>,
    search: r2r::Client<SetBool::Service>,
    mission: r2r::Client<SetBool::Service>,
    patrol: r2r::Client<SetBool::Service>,
    click_patrol: r2r::Client<Trigger::Service>,
    aim: r2r::Client<Trigger::Service>,
    speaker: r2r::Client<SetBool::Service>,
    nav_cancel: r2r::Client<r2r::action_msgs::srv::CancelGoal::Service>,
    nav: r2r::ActionClient<NavigateToPose::Action>,
    launch: r2r::ActionClient<Launch::Action>,
    zero: r2r::Publisher<r2r::geometry_msgs::msg::Twist>,
    goto: r2r::Publisher<RString>,
    speed: Vec<r2r::Client<SetParameters::Service>>,
}

/// 보내고, 실패나 거절만 로그에 남긴다 (서비스가 없으면 답이 안 올 뿐 — 그 노드가 안 떠 있는 것이라 멈출 것도 없다)
fn call<T, F>(sp: &LocalSpawner, c: &r2r::Client<T>, q: &T::Request, what: &'static str, ok: F)
where
    T: WrappedServiceTypeSupport + 'static,
    F: FnOnce(&T::Response) -> Option<String> + 'static,
{
    match c.request(q) {
        Ok(f) => {
            let _ = sp.spawn_local(async move {
                if let Ok(r) = f.await {
                    if let Some(w) = ok(&r) {
                        eprintln!("[limo_fire_report] {what} 멈춤 거절: {w}");
                    }
                }
            });
        }
        Err(e) => eprintln!("[limo_fire_report] {what} 멈춤 요청 실패: {e}"),
    }
}

impl Clients {
    /// 바퀴를 모는 것을 모두 멈춘다. first 면 상태를 묻지 않고 다 보내고, 아니면 아직 도는 것만 다시 보낸다
    fn quiet(&self, sp: &LocalSpawner, r: &Robot, first: bool, stamp: r2r::builtin_interfaces::msg::Time) {
        let off = SetBool::Request { data: false };
        if first || r.mission_on {
            call(sp, &self.mission, &off, "불 대응", refused);
        }
        if first || r.exploring() {
            call(sp, &self.explore, &off, "탐사", refused);
        }
        if first || r.searching() {
            call(sp, &self.search, &off, "연기 속 수색", refused);
        }
        // 제자리 한 바퀴는 smoke_mode 가 /cmd_vel 을 직접 내고 따로 멈추는 길이 없어 연기 모드를 끈다.
        // 그 밖엔 켠 채로 둔다 — 끄면 연기 속 위치를 잃어 복귀할 수 없다
        if r.smoke.localizing {
            call(sp, &self.smoke, &off, "위치 찾기", refused);
        }
        self.clear_way(sp, r, first, stamp);
    }

    /// 순찰·조준·물체로 가기·Nav2 목표만 멈춘다 — 앱에서 탐사·수색을 새로 켜기 전에 (둘이 같이 바퀴를 몰지 않게). 불 대응은 그대로 둔다
    fn clear_way(&self, sp: &LocalSpawner, r: &Robot, first: bool, stamp: r2r::builtin_interfaces::msg::Time) {
        if first {
            let _ = self.goto.publish(&RString { data: String::new() }); // "○○ 로 가" 지시 지움
        }
        if first || r.patrol {
            call(sp, &self.patrol, &SetBool::Request { data: false }, "순찰", refused);
            call(sp, &self.click_patrol, &Trigger::Request {}, "찍어서 순찰", |_| None);
        }
        if r.aiming() {
            call(sp, &self.aim, &Trigger::Request {}, "조준", |r| (!r.success).then(|| r.message.clone()));
        }
        // 빈 id + 이 시각 = 이 시각까지 받은 목표를 모두 취소 (action_msgs/CancelGoal) — 뒤에 보낼 복귀 목표는 안 건드림
        let mut q = r2r::action_msgs::srv::CancelGoal::Request::default();
        q.goal_info.stamp = stamp;
        call(sp, &self.nav_cancel, &q, "Nav2", |_| None);
    }
}

fn refused(r: &SetBool::Response) -> Option<String> {
    (!r.success).then(|| r.message.clone())
}

/// 켜기·끄기를 보내고 노드의 답을 기다림
async fn set(f: r2r::Result<impl std::future::Future<Output = r2r::Result<SetBool::Response>>>) -> Result<(), String> {
    match f {
        Ok(f) => match f.await {
            Ok(r) if r.success => Ok(()),
            Ok(r) => Err(r.message),
            Err(e) => Err(e.to_string()),
        },
        Err(e) => Err(e.to_string()),
    }
}

/// 노드가 받은 것을 보고 폰에 답한다. 켜졌으면 기록에도 남김
fn switch(sp: &LocalSpawner, robot: &Shared, c: &r2r::Client<SetBool::Service>, on: bool, reply: Sender<Reply>, done: &'static str, note: Option<&'static str>) {
    let (f, robot) = (c.request(&SetBool::Request { data: on }), robot.clone());
    let _ = sp.spawn_local(async move {
        let out = set(f).await;
        if let (Ok(()), Some(n)) = (&out, note) {
            robot.lock().unwrap().say("info", n);
        }
        let _ = reply.send(out.map(|_| done.to_string()).map_err(|w| format!("로봇이 거절했습니다: {w}")));
    });
}

/// 연기 모드를 켜거나 끈다. 몇 초 걸려(지도 고정·SLAM 되돌리기) 폰에는 먼저 답하고, 안 되면 기록에 남긴다
fn smoke(sp: &LocalSpawner, robot: &Shared, cl: &Clients, on: bool) {
    let (f, robot) = (cl.smoke.request(&SetBool::Request { data: on }), robot.clone());
    let _ = sp.spawn_local(async move {
        let out = set(f).await;
        let mut r = robot.lock().unwrap();
        r.switching = None;
        if on && out.is_ok() && r.estop.is_some() {
            r.smoke_off = Some(Instant::now()); // 켜는 사이 비상정지 — 이제부터 끄므로 탐사가 되살아날 수 있음
        }
        if let Err(w) = out {
            r.say("warn", format!("연기 모드를 {} 못함: {w}", if on { "켜지" } else { "끄지" }));
        }
    });
}

/// 최고 속도를 노드마다 보낸 한 번. 답은 나중에 하나씩 온다 (안 떠 있는 노드는 답이 없다)
struct SpeedAsk {
    at: Instant,
    /// 사람이 누른 것이면 폰에 돌려줄 곳
    reply: Option<Sender<Reply>>,
    got: Arc<Mutex<Vec<Option<Result<(), String>>>>>,
}
impl SpeedAsk {
    fn send(cl: &Clients, sp: &LocalSpawner, cfg: &Config, v: f64, reply: Option<Sender<Reply>>) -> Self {
        let got = Arc::new(Mutex::new(vec![None; cl.speed.len()]));
        for (i, (c, t)) in cl.speed.iter().zip(&cfg.speed.targets).enumerate() {
            let mut p = r2r::rcl_interfaces::msg::Parameter { name: t.param.clone(), ..Default::default() };
            p.value.type_ = 3; // rcl_interfaces/ParameterType PARAMETER_DOUBLE
            p.value.double_value = v;
            if let Ok(f) = c.request(&SetParameters::Request { parameters: vec![p] }) {
                let got = got.clone();
                let _ = sp.spawn_local(async move {
                    if let Ok(r) = f.await {
                        got.lock().unwrap()[i] = Some(match r.results.first() {
                            Some(x) if x.successful => Ok(()),
                            Some(x) => Err(x.reason.clone()),
                            None => Err("답이 비었음".into()),
                        });
                    }
                });
            }
        }
        SpeedAsk { at: Instant::now(), reply, got }
    }
    /// 다 답했거나 1.5 s 가 지났으면 안 받은 노드 이름들
    fn done(&self, cfg: &Config) -> Option<Vec<String>> {
        let g = self.got.lock().unwrap();
        if g.iter().any(|x| x.is_none()) && self.at.elapsed() < Duration::from_millis(1500) {
            return None;
        }
        for (x, t) in g.iter().zip(&cfg.speed.targets) {
            if let Some(Err(why)) = x {
                eprintln!("[limo_fire_report] {} 최고 속도 거절: {why}", t.name);
            }
        }
        Some(g.iter().zip(&cfg.speed.targets).filter(|(x, _)| !matches!(x, Some(Ok(())))).map(|(_, t)| t.name.clone()).collect())
    }
}

fn stamp(node: &r2r::Node) -> r2r::builtin_interfaces::msg::Time {
    let d = node.get_ros_clock().lock().unwrap().get_now().unwrap_or_default();
    r2r::Clock::to_builtin_time(&d)
}

pub fn run(mut node: r2r::Node, cfg: Config, hub: Arc<Hub>, rx: Receiver<(Cmd, Sender<Reply>)>) -> Result<(), String> {
    let mut pool = LocalPool::new();
    let sp = pool.spawner();
    let robot: Shared = Arc::new(Mutex::new(Robot::new()));
    subscribe(&mut node, &sp, &robot, &cfg, &hub);

    let e = |e: r2r::Error| e.to_string();
    let svc = QosProfile::services_default();
    let mut speed = Vec::new();
    for t in &cfg.speed.targets {
        speed.push(node.create_client(&format!("{}/set_parameters", t.node), svc.clone()).map_err(e)?);
    }
    let cl = Clients {
        speed,
        explore: node.create_client("/explore/enable", svc.clone()).map_err(e)?,
        smoke: node.create_client("/smoke_mode/set", svc.clone()).map_err(e)?,
        search: node.create_client("/smoke_search/set", svc.clone()).map_err(e)?,
        mission: node.create_client("/mission/set_enabled", svc.clone()).map_err(e)?,
        patrol: node.create_client("/mission/set_patrol", svc.clone()).map_err(e)?,
        click_patrol: node.create_client("/click_patrol/stop", svc.clone()).map_err(e)?,
        aim: node.create_client("/launcher/approach_aim/cancel", svc.clone()).map_err(e)?,
        speaker: node.create_client("/speaker/evacuation", svc.clone()).map_err(e)?,
        nav_cancel: node.create_client(&format!("{}/_action/cancel_goal", cfg.home.nav_action), svc).map_err(e)?,
        nav: node.create_action_client(&cfg.home.nav_action).map_err(e)?,
        launch: node.create_action_client(&cfg.fire.action).map_err(e)?,
        zero: node.create_publisher(&cfg.stop.cmd_vel, QosProfile::default()).map_err(e)?,
        goto: node.create_publisher("/explore/goal", QosProfile::default()).map_err(e)?,
    };

    let secs = Duration::from_secs_f64;
    let (mut next_state, mut next_zero, mut next_quiet) = (Instant::now(), Instant::now(), Instant::now());
    let mut cam = Camera { subs: Vec::new(), since: Instant::now() };
    // 복귀를 새로 시작하거나 멈출 때마다 커진다 — 지난 목표의 늦은 답이 지금 상태를 덮지 않게
    let mut ask: Option<SpeedAsk> = None;
    let mut next_speed = Instant::now();
    let trip = Arc::new(Mutex::new(0u64));
    let shot_goal: ShotGoal = Arc::new(Mutex::new(None));
    // 수색 예약이 받아들여졌다는 신호 — 연기 모드는 이 루프에서 켠다 (비상정지를 본 뒤)
    let (arm_tx, arm_rx) = channel::<()>();
    loop {
        node.spin_once(Duration::from_millis(5));
        pool.run_until_stalled();

        while let Ok((cmd, reply)) = rx.try_recv() {
            let mut r = robot.lock().unwrap();
            let out = match cmd {
                Cmd::Stop => {
                    let _ = cl.zero.publish(&Default::default());
                    cancel_shot(&sp, &shot_goal);
                    if r.estop.is_none() {
                        r.say("stop", "비상정지");
                        r.estop = Some(Instant::now());
                    }
                    r.ret = Return::None;
                    *trip.lock().unwrap() += 1;
                    if r.smoke.localizing {
                        r.smoke_off = Some(Instant::now());
                    }
                    cl.quiet(&sp, &r, true, stamp(&node));
                    next_quiet = Instant::now() + secs(cfg.stop.resend_s);
                    Ok("비상정지를 걸었습니다.".to_string())
                }
                Cmd::Release if r.release_refusal(&cfg).is_some() => Err(r.release_refusal(&cfg).unwrap_or_default()),
                Cmd::Release => {
                    r.smoke_off = None;
                    if r.estop.take().is_some() {
                        r.say("info", "비상정지 해제, 로봇은 제자리에서 기다림");
                    }
                    Ok("해제했습니다. 로봇은 새 명령이 올 때까지 움직이지 않습니다.".into())
                }
                Cmd::Home => match r.home_refusal(&cfg) {
                    Some(w) => Err(w),
                    None => {
                        r.say("info", "복귀 시작");
                        *trip.lock().unwrap() += 1;
                        cl.quiet(&sp, &r, true, stamp(&node));
                        r.ret = Return::Stopping(Instant::now());
                        Ok("복귀를 시작합니다.".into())
                    }
                },
                Cmd::Halt if r.estop.is_some() => Err("이미 비상정지가 걸려 있습니다.".into()),
                // 한 바퀴를 끊으려면 연기 모드를 꺼야 하고 그러면 탐사가 되살아난다 (stop.smoke_off_s) — 잠그지 않는 멈춤으로는 못 막음
                Cmd::Halt if r.smoke.localizing => Err("위치를 찾는 중입니다. 끝난 뒤 다시 누르세요.".into()),
                Cmd::Halt => {
                    r.say("info", "하던 일을 멈춤");
                    r.ret = Return::None;
                    *trip.lock().unwrap() += 1;
                    cl.quiet(&sp, &r, true, stamp(&node));
                    let _ = cl.zero.publish(&Default::default());
                    Ok("하던 일을 멈췄습니다.".into())
                }
                Cmd::Explore(false) => {
                    switch(&sp, &robot, &cl.explore, false, reply, "탐사를 일시정지했습니다.", Some("탐사 일시정지"));
                    continue; // 답은 노드가 받은 뒤
                }
                Cmd::Explore(true) => match r.explore_refusal(&cfg) {
                    Some(w) => Err(w.into()),
                    None => {
                        r.ret = Return::None;
                        *trip.lock().unwrap() += 1;
                        cl.clear_way(&sp, &r, true, stamp(&node));
                        switch(&sp, &robot, &cl.explore, true, reply, "탐사를 시작합니다.", Some("앱에서 탐사 시작"));
                        continue;
                    }
                },
                // 한 바퀴 중에 끄면 연기 모드까지 꺼야 해서 Halt 와 같은 까닭으로 안 받음
                Cmd::Search(false) if r.smoke.localizing || r.switching.is_some() => Err("위치를 찾는 중입니다. 급하면 비상정지를 누르세요.".into()),
                Cmd::Search(false) => {
                    switch(&sp, &robot, &cl.search, false, reply, "수색을 일시정지했습니다. 다시 시작하면 처음부터 훑습니다.", Some("수색 일시정지"));
                    continue;
                }
                Cmd::Search(true) => match r.search_refusal(&cfg) {
                    Some(w) => Err(w.into()),
                    None if r.searching() => Ok("이미 수색하고 있습니다.".into()),
                    None => {
                        r.ret = Return::None;
                        *trip.lock().unwrap() += 1;
                        // 탐사는 안 끔: 연기 모드로 넘어갈 때 넘겨받기 노드가 멈추고, 끌 때 이어 준다
                        cl.clear_way(&sp, &r, true, stamp(&node));
                        r.say("info", "앱에서 수색 시작");
                        if r.smoke.active {
                            switch(&sp, &robot, &cl.search, true, reply, "수색을 시작합니다.", None);
                            continue;
                        }
                        // 예약(연기 모드가 켜지면 수색까지) → 연기 모드 켜기. 예약이 안 되면 켜지 않는다
                        r.switching = Some(Instant::now());
                        let f = cl.search.request(&SetBool::Request { data: true });
                        let (robot, start) = (robot.clone(), arm_tx.clone());
                        let _ = sp.spawn_local(async move {
                            let out = set(f).await;
                            let mut r = robot.lock().unwrap();
                            let _ = reply.send(match out {
                                Ok(()) if r.estop.is_none() => {
                                    let _ = start.send(());
                                    Ok("수색을 준비합니다. 지도를 고정하고 제자리에서 한 바퀴 돕니다.".into())
                                }
                                Ok(()) => {
                                    r.switching = None;
                                    Err("비상정지가 걸려 시작하지 않았습니다.".into())
                                }
                                Err(w) => {
                                    r.switching = None;
                                    Err(format!("로봇이 거절했습니다: {w}"))
                                }
                            });
                        });
                        continue;
                    }
                },
                Cmd::SmokeOff => match r.drive_refusal(&cfg) {
                    Some(w) => Err(w.into()),
                    None if !r.smoke.active => Ok("연기 모드가 이미 꺼져 있습니다.".into()),
                    None => {
                        r.switching = Some(Instant::now());
                        smoke(&sp, &robot, &cl, false);
                        Ok("연기 모드를 끕니다. 탐사하던 중이었다면 탐사를 이어 갑니다.".into())
                    }
                },
                Cmd::Speaker(on) => match r.speaker_refusal() {
                    Some(w) => Err(w.into()),
                    None => {
                        let (done, note) = if on { ("대피 방송을 켰습니다.", None) } else { ("대피 방송을 껐습니다.", Some("대피 안내 방송 끔")) };
                        switch(&sp, &robot, &cl.speaker, on, reply, done, note);
                        continue;
                    }
                },
                Cmd::Fire => match r.fire_refusal(&cfg) {
                    Some(w) => Err(w.into()),
                    None => {
                        let at = Instant::now();
                        r.say("fire", "수동 발사");
                        r.shot = Some(Shot { at, phase: String::new() });
                        // 이미 장전돼 있으면 쏘기만
                        shoot(&cl, &sp, &robot, &shot_goal, at, if r.launcher == "cocked" { 2 } else { 3 });
                        Ok("장전한 뒤 발사합니다. 취소하려면 비상정지를 누르세요.".into())
                    }
                },
                Cmd::SetHome => match r.pose() {
                    Some(p) => {
                        r.home = Some(p);
                        r.say("info", "복귀 지점을 지금 자리로 바꿈");
                        Ok("지금 자리를 복귀 지점으로 정했습니다.".into())
                    }
                    None => Err("로봇 위치를 모릅니다.".into()),
                },
                Cmd::Speed(i) => match cfg.speed.steps.get(i) {
                    Some(&v) => {
                        if r.speed != Some(v) {
                            r.say("info", format!("최고 속도 {v} m/s"));
                        }
                        r.speed = Some(v);
                        if let Some(old) = ask.take().and_then(|a| a.reply) {
                            let _ = old.send(Ok("새로 고른 속도로 바꿉니다.".into())); // 잇달아 누름
                        }
                        ask = Some(SpeedAsk::send(&cl, &sp, &cfg, v, Some(reply)));
                        next_speed = Instant::now() + secs(cfg.speed.resend_s);
                        continue; // 답은 노드들이 받은 것을 보고 아래에서
                    }
                    None => Err("없는 속도입니다.".into()),
                },
            };
            let _ = reply.send(out);
        }

        let now = Instant::now();
        {
            let mut r = robot.lock().unwrap();
            if r.estop.is_some() {
                if now >= next_zero {
                    let _ = cl.zero.publish(&Default::default());
                    next_zero = now + secs(1.0 / cfg.stop.zero_hz);
                }
                if now >= next_quiet {
                    if r.smoke.localizing {
                        r.smoke_off = Some(now);
                    }
                    cl.quiet(&sp, &r, false, stamp(&node));
                    next_quiet = now + secs(cfg.stop.resend_s);
                }
            }
            if arm_rx.try_recv().is_ok() {
                if r.estop.is_none() {
                    smoke(&sp, &robot, &cl, true);
                } else {
                    r.switching = None;
                    call(&sp, &cl.search, &SetBool::Request { data: false }, "수색 예약", refused);
                }
            }
            if r.switching.is_some_and(|t| t.elapsed() > Duration::from_secs(30)) {
                r.switching = None;
                r.say("warn", "연기 모드 노드가 답하지 않음");
            }
            if r.shot.as_ref().is_some_and(|s| s.at.elapsed().as_secs_f64() > cfg.fire.timeout_s) {
                cancel_shot(&sp, &shot_goal);
                *shot_goal.lock().unwrap() = None;
                r.shot = None;
                r.say("warn", "발사대가 답하지 않음. 발사됐는지 직접 확인");
            }
            if let (Return::Stopping(t), Some(home)) = (r.ret.clone(), r.home) {
                if t.elapsed().as_secs_f64() >= cfg.home.settle_s {
                    if r.exploring() || r.searching() || r.aiming() || r.mission_on {
                        if t.elapsed() > Duration::from_secs(8) {
                            r.ret = Return::Failed("다른 작업이 멈추지 않아 출발하지 않음".into());
                            r.say("warn", "복귀 실패: 다른 작업이 멈추지 않음");
                        }
                    } else {
                        r.ret = Return::Driving(-1.0);
                        go_home(&cl, &sp, &robot, home, stamp(&node), &trip);
                    }
                }
            }
            if let Some(miss) = ask.as_ref().and_then(|a| a.done(&cfg)) {
                if let Some(to) = ask.take().and_then(|a| a.reply) {
                    let v = r.speed.unwrap_or_default();
                    let _ = to.send(if miss.len() == cfg.speed.targets.len() {
                        Err("속도를 바꾸지 못했습니다. 로봇이 답하지 않습니다.".into())
                    } else if miss.is_empty() {
                        Ok(format!("최고 속도를 {v} m/s로 정했습니다."))
                    } else {
                        Ok(format!("최고 속도 {v} m/s. 아직 안 바뀐 것: {}", miss.join(", ")))
                    });
                }
                r.speed_miss = miss;
            }
            if let (Some(v), None, true) = (r.speed, &ask, now >= next_speed) {
                ask = Some(SpeedAsk::send(&cl, &sp, &cfg, v, None));
                next_speed = now + secs(cfg.speed.resend_s);
            }
            if now >= next_state {
                next_state = now + secs(1.0 / cfg.state_hz);
                r.notice(&cfg);
                hub.publish(r.json(&cfg));
            }
        }
        cam.tick(&mut node, &sp, &cfg, &hub);
    }
}

fn go_home(cl: &Clients, sp: &LocalSpawner, robot: &Shared, home: [f64; 3], stamp: r2r::builtin_interfaces::msg::Time, trip: &Arc<Mutex<u64>>) {
    let mut g = NavigateToPose::Goal::default();
    g.pose.header.frame_id = "map".into();
    g.pose.header.stamp = stamp;
    g.pose.pose.position.x = home[0];
    g.pose.pose.position.y = home[1];
    g.pose.pose.orientation.z = (home[2] / 2.0).sin();
    g.pose.pose.orientation.w = (home[2] / 2.0).cos();
    let id = *trip.lock().unwrap();
    let req = cl.nav.send_goal_request(g);
    let (robot, trip, sp2) = (robot.clone(), trip.clone(), sp.clone());
    let _ = sp.spawn_local(async move {
        let fail = |why: &str| {
            if *trip.lock().unwrap() == id {
                let mut r = robot.lock().unwrap();
                r.ret = Return::Failed(why.into());
                r.say("warn", format!("복귀 실패: {why}"));
            }
        };
        let Ok(req) = req else { return fail("주행 프로그램(Nav2)에 보내지 못함") };
        let Ok((_, result, mut feedback)) = req.await else { return fail("주행 프로그램(Nav2)이 목표를 받지 않음") };
        {
            let (robot, trip) = (robot.clone(), trip.clone());
            let _ = sp2.spawn_local(async move {
                while let Some(f) = feedback.next().await {
                    let mut r = robot.lock().unwrap();
                    if *trip.lock().unwrap() != id || !matches!(r.ret, Return::Driving(_)) {
                        break;
                    }
                    r.ret = Return::Driving(f.distance_remaining as f64);
                }
            });
        }
        match result.await {
            Ok((r2r::GoalStatus::Succeeded, _)) => {
                if *trip.lock().unwrap() == id {
                    let mut r = robot.lock().unwrap();
                    r.ret = Return::Arrived;
                    r.say("info", "복귀 지점 도착");
                }
            }
            Ok((r2r::GoalStatus::Canceled, _)) => fail("다른 명령이 주행을 취소함"),
            _ => fail("가는 길을 찾지 못함"),
        }
    });
}

fn cancel_shot(sp: &LocalSpawner, goal: &ShotGoal) {
    match goal.lock().unwrap().as_ref().map(|g| g.cancel()) {
        Some(Ok(f)) => {
            let _ = sp.spawn_local(async move {
                if let Err(e) = f.await {
                    eprintln!("[limo_fire_report] 발사 취소 거절: {e}");
                }
            });
        }
        Some(Err(e)) => eprintln!("[limo_fire_report] 발사 취소 실패: {e}"),
        None => {}
    }
}

/// at 은 이 발사의 표 — 기한이 지나 버린 발사의 늦은 답이 다음 발사를 덮지 않게
fn shoot(cl: &Clients, sp: &LocalSpawner, robot: &Shared, goal: &ShotGoal, at: Instant, mode: u8) {
    let req = cl.launch.send_goal_request(Launch::Goal { mode });
    let (robot, goal, sp2) = (robot.clone(), goal.clone(), sp.clone());
    let _ = sp.spawn_local(async move {
        let mine = |r: &Robot| r.shot.as_ref().is_some_and(|s| s.at == at);
        let end = |kind: &'static str, text: String| {
            let mut r = robot.lock().unwrap();
            if mine(&r) {
                r.shot = None;
                *goal.lock().unwrap() = None;
                r.say(kind, text);
            }
        };
        let Ok(req) = req else { return end("warn", "발사 실패: 발사대에 보내지 못함".into()) };
        let Ok((handle, result, mut feedback)) = req.await else { return end("warn", "발사 실패: 발사대가 받지 않음".into()) };
        {
            let r = robot.lock().unwrap();
            let keep = mine(&r) && r.estop.is_none();
            *goal.lock().unwrap() = Some(handle);
            if !keep {
                cancel_shot(&sp2, &goal); // 받아들여지기 전에 비상정지가 눌렸거나 기한이 지남
            }
        }
        {
            let robot = robot.clone();
            let _ = sp2.spawn_local(async move {
                while let Some(f) = feedback.next().await {
                    match robot.lock().unwrap().shot.as_mut().filter(|s| s.at == at) {
                        Some(s) => s.phase = f.phase,
                        None => break,
                    }
                }
            });
        }
        match result.await {
            Ok((r2r::GoalStatus::Succeeded, _)) => end("fire", "발사 끝 (맞았는지는 영상으로 확인)".into()),
            Ok((r2r::GoalStatus::Canceled, _)) => end("warn", "발사 취소됨. 공이 장전돼 있을 수 있음".into()),
            Ok((_, m)) => end("warn", format!("발사 실패: {}", m.message)),
            Err(_) => end("warn", "발사 결과를 모름. 직접 확인".into()),
        }
    });
}

/// 카메라는 폰에서 볼 때만 구독한다 — 구독자가 있으면 로봇이 장마다 JPEG 을 만든다
struct Camera {
    subs: Vec<AbortHandle>,
    since: Instant,
}
impl Camera {
    fn tick(&mut self, node: &mut r2r::Node, sp: &LocalSpawner, cfg: &Config, hub: &Arc<Hub>) {
        let wanted = hub.camera_want.lock().unwrap().is_some_and(|t| t.elapsed().as_secs_f64() < cfg.camera.idle_s);
        if !wanted {
            self.subs.drain(..).for_each(|h| h.abort());
            return;
        }
        // 첫 토픽부터, 영상이 stale_s 동안 안 오면 다음 것도 더 건다
        let dry = hub.camera.lock().unwrap().as_ref().map_or(true, |(t, _)| t.elapsed().as_secs_f64() > cfg.camera.stale_s);
        let n = self.subs.len();
        if n < cfg.camera.topics.len() && (n == 0 || (dry && self.since.elapsed().as_secs_f64() > cfg.camera.stale_s)) {
            let h = hub.clone();
            let got = sub::<r2r::sensor_msgs::msg::CompressedImage, _>(node, sp, &cfg.camera.topics[n], sensor(), move |m| {
                if m.data.starts_with(&[0xff, 0xd8]) {
                    *h.camera.lock().unwrap() = Some((Instant::now(), m.data));
                }
            });
            self.subs.extend(got);
            self.since = Instant::now();
        }
    }
}

fn subscribe(node: &mut r2r::Node, sp: &LocalSpawner, robot: &Shared, cfg: &Config, hub: &Arc<Hub>) {
    macro_rules! on {
        ($t:ty, $topic:expr, $q:expr, |$r:ident, $m:ident| $body:block) => {{
            let s = robot.clone();
            #[allow(unused_mut)]
            sub::<$t, _>(node, sp, &$topic, $q, move |mut $m| {
                let mut $r = s.lock().unwrap();
                $body
            });
        }};
    }
    let rel = || QosProfile::default().keep_last(5);
    for (topic, q, fixed) in [
        ("/tf", QosProfile::default().keep_last(100).reliable().volatile(), false),
        ("/tf_static", QosProfile::default().keep_last(100).reliable().transient_local(), true),
    ] {
        on!(r2r::tf2_msgs::msg::TFMessage, topic, q, |r, m| {
            for t in &m.transforms {
                let (p, o) = (&t.transform.translation, &t.transform.rotation);
                let ns = t.header.stamp.sec as i64 * 1_000_000_000 + t.header.stamp.nanosec as i64;
                r.tf.insert(&t.header.frame_id, &t.child_frame_id, ns, Iso { t: [p.x, p.y, p.z], q: [o.x, o.y, o.z, o.w] }.normalized(), fixed);
            }
        });
    }
    // 지도: 연기 모드 중에도 바탕은 같은 /map (얼린 지도)
    {
        let (s, h) = (robot.clone(), hub.clone());
        sub::<r2r::nav_msgs::msg::OccupancyGrid, _>(node, sp, "/map", latched(), move |m| {
            let i = &m.info;
            if i.width == 0 || i.height == 0 || m.data.len() != i.width as usize * i.height as usize {
                return;
            }
            let o = &i.origin;
            let yaw = Iso { t: [0.0; 3], q: [o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w] }.normalized().yaw();
            let mut r = s.lock().unwrap();
            let j = map_json(r.map_rev + 1, i.width, i.height, i.resolution as f64, [o.position.x, o.position.y, yaw], &m.data);
            *h.map.lock().unwrap() = j.to_string();
            r.map_rev += 1;
        });
    }
    // 지도 초기화, 또는 로봇 프로그램을 다시 켬(map_reset 노드는 뜰 때도 한 번 낸다): 옛 지도 틀의 자리들은 뜻이 없어진다.
    // 앱이 뜬 뒤 처음 받은 것은 이미 있던 값이라 넘긴다
    {
        let s = robot.clone();
        let mut heard = false;
        sub::<r2r::std_msgs::msg::UInt32, _>(node, sp, "/map_reset/epoch", latched(), move |_| {
            if std::mem::replace(&mut heard, true) {
                s.lock().unwrap().new_map();
            }
        });
    }
    on!(r2r::sensor_msgs::msg::LaserScan, "/scan", sensor(), |r, m| {
        let step = (m.ranges.len() / 180).max(1);
        let pts = m.ranges.iter().enumerate().step_by(step).filter(|(_, d)| d.is_finite() && **d > m.range_min && **d < m.range_max)
            .map(|(i, d)| {
                let a = (m.angle_min + m.angle_increment * i as f32) as f64;
                [*d as f64 * a.cos(), *d as f64 * a.sin()]
            })
            .collect();
        r.scan = Some((Instant::now(), (std::mem::take(&mut m.header.frame_id), pts)));
    });
    let c = cfg.clone();
    on!(r2r::nav_msgs::msg::Odometry, "/odom", sensor(), |r, m| { r.on_twist(m.twist.twist.linear.x.hypot(m.twist.twist.linear.y) * m.twist.twist.linear.x.signum(), m.twist.twist.angular.z, &c); });
    on!(r2r::vision_msgs::msg::Detection2DArray, "/perception/detections", sensor(), |r, m| {
        let _ = &m;
        r.detections = Some(Instant::now());
    });
    on!(r2r::vision_msgs::msg::Detection3DArray, "/perception/objects", latched(), |r, m| {
        r.things = m.detections.iter().map(|d| match d.results.first() {
            Some(h) => Thing { class: h.hypothesis.class_id.clone(), pos: [h.pose.pose.position.x, h.pose.pose.position.y] },
            None => Thing { class: String::new(), pos: [d.bbox.center.position.x, d.bbox.center.position.y] },
        }).collect();
    });
    on!(r2r::sensor_msgs::msg::Image, "/thermal/image", sensor(), |r, m| {
        let n = m.width as usize * m.height as usize;
        if m.encoding != "32FC1" || n == 0 || n > 20_000 || m.data.len() < n * 4 || m.step != m.width * 4 {
            return;
        }
        let be = m.is_bigendian != 0;
        let t: Vec<f32> = m.data.chunks_exact(4).take(n).map(|b| { let b = [b[0], b[1], b[2], b[3]]; if be { f32::from_be_bytes(b) } else { f32::from_le_bytes(b) } }).collect();
        let (i, hot) = t.iter().enumerate().filter(|(_, v)| v.is_finite()).fold((0, f32::MIN), |a, (i, v)| if *v > a.1 { (i, *v) } else { a });
        let at = [(i % m.width as usize) as f64, (i / m.width as usize) as f64];
        r.thermal = Some((Instant::now(), (m.width, m.height, t.iter().map(|v| temp_byte(*v)).collect(), hot, at)));
    });
    on!(r2r::geometry_msgs::msg::PoseArray, "/radar/targets", sensor(), |r, m| {
        r.radar = Some((Instant::now(), (std::mem::take(&mut m.header.frame_id), m.poses.iter().map(|p| [p.position.x, p.position.y]).collect())));
    });
    for (i, t) in ["/ultrasonic/front_left", "/ultrasonic/front_right"].into_iter().enumerate() {
        on!(r2r::sensor_msgs::msg::Range, t, sensor(), |r, m| { r.sonar[i] = Some((Instant::now(), if m.range < m.max_range { m.range } else { f32::INFINITY })); });
    }
    let (b, auto) = (cfg.rc.button, cfg.rc.auto_value);
    on!(r2r::sensor_msgs::msg::Joy, cfg.rc.topic, sensor(), |r, m| { r.rc_auto = Some((Instant::now(), m.buttons.get(b) == Some(&auto))); });
    on!(r2r::limo_msgs::msg::LimoStatus, "/limo_status", sensor(), |r, m| { r.chassis = Some((Instant::now(), (m.battery_voltage, m.error_code))); });

    on!(RString, "/explore/state", latched(), |r, m| { r.explore = std::mem::take(&mut m.data); });
    on!(RString, "/launcher/state", latched(), |r, m| { r.launcher = std::mem::take(&mut m.data); });
    on!(RString, "/launcher/approach_aim/state", latched(), |r, m| { r.aim = std::mem::take(&mut m.data); });
    on!(RString, "/launcher/approach_aim/status", latched(), |r, m| { r.aim_status = std::mem::take(&mut m.data); });
    on!(r2r::limo_fire_msgs::msg::SmokeStatus, "/smoke_mode/status", latched(), |r, m| {
        r.smoke = crate::robot::Smoke { active: m.active, localizing: m.localizing, uncertain: m.entry_uncertain, note: if m.fallback { m.reason.clone() } else { m.entry_note.clone() } };
    });
    on!(RString, "/smoke_search/state", latched(), |r, m| { r.search = std::mem::take(&mut m.data); });
    on!(RString, "/smoke_search/status", latched(), |r, m| { r.search_status = std::mem::take(&mut m.data); });
    on!(RString, "/smoke_search/people_sensor", latched(), |r, m| { r.people_sensor = std::mem::take(&mut m.data); });
    on!(r2r::geometry_msgs::msg::PoseArray, "/smoke_search/people", latched(), |r, m| { r.search_people = m.poses.iter().map(|p| [p.position.x, p.position.y]).collect(); });
    on!(r2r::visualization_msgs::msg::MarkerArray, "/smoke_search/markers", latched(), |r, m| {
        // 수색 노드는 표시를 늘 통째로 다시 낸다. 열화상으로 찾은 불은 여기에만 있음
        r.search_fires = m.markers.iter().filter(|k| k.ns == "fire" && k.action == 0).map(|k| [k.pose.position.x, k.pose.position.y]).collect();
    });
    on!(RBool, "/mission/enabled", latched(), |r, m| { r.mission_on = m.data; });
    on!(RBool, "/mission/patrol_active", latched(), |r, m| { r.patrol = m.data; });
    on!(r2r::rviz_2d_overlay_msgs::msg::OverlayText, "/mission/overlay", latched(), |r, m| { r.mission_stage = overlay_row(&m.text, "단계").unwrap_or_default(); });
    on!(RString, "/mission/events", rel(), |r, m| {
        if let Ok(v) = serde_json::from_str::<serde_json::Value>(&m.data) {
            match v["event"].as_str().unwrap_or("") {
                "CALL_119" => r.say("fire", "119 신고 요청 (시험 중이라 기록만 남김)"),
                "HAZARD_DETECTED" => r.say("fire", "임무: 화재 위험 감지"),
                _ => {}
            }
        }
    });
    on!(RString, "/speaker/state", QosProfile::default().keep_last(10).reliable().transient_local(), |r, m| { r.speaker = std::mem::take(&mut m.data); });
    for t in ["/plan", "/explore/plan_path"] {
        on!(r2r::nav_msgs::msg::Path, t, rel(), |r, m| {
            let step = (m.poses.len() / 60).max(1);
            let mut p: Vec<[f64; 2]> = m.poses.iter().step_by(step).map(|q| [q.pose.position.x, q.pose.position.y]).collect();
            if let Some(q) = m.poses.last() {
                p.push([q.pose.position.x, q.pose.position.y]);
            }
            r.path = Some((Instant::now(), p));
        });
    }
}
