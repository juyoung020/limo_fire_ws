//! 로봇에서 받은 마지막 값들과, 그것을 폰에 보낼 JSON 으로 바꾸는 일 (ROS 호출 없음 — 시험할 수 있게)
use std::collections::VecDeque;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

use crate::config::Config;
use crate::tf::{Iso, TfBuffer};

pub type P2 = [f64; 2];

#[derive(Clone, Debug, PartialEq)]
pub enum Return {
    None,
    /// 다른 주행을 멈추는 중
    Stopping(Instant),
    /// 가는 중 — 남은 거리 (모르면 음수)
    Driving(f64),
    Arrived,
    Failed(String),
}

#[derive(Clone, Debug)]
pub struct Thing {
    pub class: String,
    pub pos: P2,
}

#[derive(Default, Clone)]
pub struct Smoke {
    pub active: bool,
    pub localizing: bool,
    pub uncertain: bool,
    pub note: String,
}

/// 앱이 시킨 발사 한 번
#[derive(Clone, Debug)]
pub struct Shot {
    pub at: Instant,
    /// Launch.action 피드백 (enabling · cocking · firing), 아직이면 빈 글
    pub phase: String,
}

/// 받은 때와 값
pub type Seen<T> = Option<(Instant, T)>;

pub struct Robot {
    pub tf: TfBuffer,
    pub map: Option<Value>,
    pub map_rev: u64,
    pub scan: Seen<(String, Vec<P2>)>,
    pub twist: Seen<P2>,
    pub still_since: Option<Instant>,
    pub detections: Option<Instant>,
    pub thermal: Seen<(u32, u32, Vec<u8>, f32, P2)>,
    pub radar: Seen<(String, Vec<P2>)>,
    pub sonar: [Seen<f32>; 2],
    pub rc_auto: Seen<bool>,
    pub chassis: Seen<(f64, u16)>,
    pub explore: String,
    pub aim: String,
    pub aim_status: String,
    pub smoke: Smoke,
    pub search: String,
    pub search_status: String,
    pub people_sensor: String,
    pub search_people: Vec<P2>,
    pub search_fires: Vec<P2>,
    pub things: Vec<Thing>,
    pub mission_on: bool,
    pub mission_stage: String,
    pub patrol: bool,
    pub speaker: String,
    pub path: Seen<Vec<P2>>,
    pub home: Option<[f64; 3]>,
    pub estop: Option<Instant>,
    /// 비상정지로 연기 모드를 끈 때 — 이 뒤 한동안 탐사가 저절로 다시 켜질 수 있음
    pub smoke_off: Option<Instant>,
    /// 앱이 연기 모드를 켜거나 끄는 중 (지도 고정·SLAM 되돌리기에 몇 초) — 끝날 때까지 해제·다른 주행을 안 받음
    pub switching: Option<Instant>,
    /// 앱에서 고른 최고 속도 (None = 손대지 않음)와, 그것을 아직 안 받은 노드
    pub speed: Option<f64>,
    pub speed_miss: Vec<String>,
    /// 발사대 상태 (esp32_bridge launcher_logic.hpp state_name, 안 왔으면 빈 글)
    pub launcher: String,
    pub shot: Option<Shot>,
    pub ret: Return,
    pub events: VecDeque<(u64, u64, &'static str, String)>,
    pub next_event: u64,
    people_told: usize,
    fires_told: usize,
    /// 값은 있는데 0 이 될 수 있는 "아직 아무것도 안 온 때" 와 구별
    was: (bool, bool, String, bool),
}

impl Robot {
    pub fn new() -> Self {
        Robot {
            tf: TfBuffer::new(5.0), map: None, map_rev: 0, scan: None, twist: None, still_since: None, detections: None, thermal: None, radar: None,
            sonar: [None, None], rc_auto: None, chassis: None, explore: String::new(), aim: String::new(), aim_status: String::new(), smoke: Smoke::default(),
            search: String::new(), search_status: String::new(), people_sensor: String::new(), search_people: vec![], search_fires: vec![], things: vec![],
            mission_on: false, mission_stage: String::new(), patrol: false, speaker: String::new(), path: None, home: None, estop: None, smoke_off: None, switching: None, speed: None, speed_miss: vec![], launcher: String::new(), shot: None, ret: Return::None,
            events: VecDeque::new(), next_event: 1, people_told: 0, fires_told: 0, was: (false, false, String::new(), false),
        }
    }

    pub fn say(&mut self, kind: &'static str, text: impl Into<String>) {
        let ms = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_millis() as u64).unwrap_or(0);
        self.events.push_back((self.next_event, ms, kind, text.into()));
        self.next_event += 1;
        while self.events.len() > 60 {
            self.events.pop_front();
        }
    }

    /// 로봇 프로그램이 살아 있는지 — 바퀴·라이다 값이 3 s 안에 왔는지. 상태 글은 마지막 값이 남아 있어 그것만으로는 모른다
    pub fn alive(&self) -> bool {
        let fresh = |t: &Instant| t.elapsed() < Duration::from_secs(3);
        self.twist.as_ref().is_some_and(|(t, _)| fresh(t)) || self.scan.as_ref().is_some_and(|(t, _)| fresh(t))
    }

    /// 지도 틀이 바뀜: 옛 자리(복귀 지점·사람·불)로 가거나 그리지 않게 모두 잊음. 복귀 지점은 새 위치가 잡히면 다시 정한다
    pub fn new_map(&mut self) {
        self.tf.forget_children_of("map");
        self.home = None;
        self.path = None;
        self.things.clear();
        self.search_people.clear();
        self.search_fires.clear();
        (self.people_told, self.fires_told) = (0, 0);
        self.say("warn", "지도를 새로 만듦. 복귀 지점도 새로 정함");
    }

    /// 지도 위 위치. TF 가 2 s 넘게 안 오면 모름 — 옛 자리를 지금 자리처럼 보이거나 쓰지 않는다
    pub fn pose(&self) -> Option<[f64; 3]> {
        if ["odom", "base_link"].iter().any(|f| self.tf.age_of(f).map_or(true, |a| a > Duration::from_secs(2))) {
            return None;
        }
        let p = self.tf.lookup("map", "base_link", 0)?;
        Some([p.t[0], p.t[1], p.yaw()])
    }

    pub fn on_twist(&mut self, v: f64, w: f64, c: &Config) {
        let now = Instant::now();
        self.twist = Some((now, [v, w]));
        if v.abs() < c.stop.still_v && w.abs() < c.stop.still_w {
            self.still_since.get_or_insert(now);
        } else {
            self.still_since = None;
        }
    }

    /// 바퀴가 멈췄는지: true/false, 오도메트리가 안 오면 모름(None) — 모르는 것을 "멈춤" 이라 하지 않는다
    pub fn still(&self, c: &Config) -> Option<bool> {
        let (t, _) = self.twist.as_ref()?;
        if t.elapsed().as_secs_f64() > c.home.odom_stale_s {
            return None;
        }
        Some(self.still_since.is_some_and(|s| s.elapsed().as_secs_f64() >= c.stop.still_s))
    }

    /// 리모컨 오토인지. 한 번도 안 왔으면(시뮬) None, 끊겼으면 false
    pub fn auto(&self, c: &Config) -> Option<bool> {
        self.rc_auto.as_ref().map(|(t, a)| *a && t.elapsed().as_secs_f64() <= c.rc.timeout_s)
    }

    pub fn aiming(&self) -> bool {
        // 끝난 상태들 — limo_fire_viewer ros.rs quiet() 와 같은 목록
        !matches!(self.aim.as_str(), "" | "idle" | "cancelled" | "failed" | "aim_ready" | "preview_ready" | "shot_done" | "shot_rejected" | "shot_unconfirmed" | "stop_unconfirmed")
    }
    pub fn searching(&self) -> bool {
        !matches!(self.search.as_str(), "" | "idle" | "done" | "failed" | "armed")
    }
    pub fn exploring(&self) -> bool {
        matches!(self.explore.as_str(), "running" | "navigating")
    }

    /// 바퀴를 모는 일이 걸려 있는지 (잠깐 서 있어도 곧 다시 움직인다)
    pub fn on_the_move(&self) -> bool {
        self.exploring() || self.searching() || self.patrol || self.aiming() || self.smoke.localizing || self.switching.is_some() || matches!(self.ret, Return::Stopping(_) | Return::Driving(_))
    }

    /// 앱에서 새 주행을 시작할 수 없는 까닭 (탐사·수색이 같이 씀)
    pub fn drive_refusal(&self, c: &Config) -> Option<&'static str> {
        if self.estop.is_some() {
            return Some("비상정지가 걸려 있습니다. 먼저 정지를 해제하세요.");
        }
        if self.shot.is_some() {
            return Some("발사하는 중입니다. 끝난 뒤 다시 누르세요.");
        }
        if !self.alive() {
            return Some("로봇 프로그램이 응답하지 않습니다.");
        }
        if self.switching.is_some() {
            return Some("연기 모드를 바꾸는 중입니다. 잠시 기다리세요.");
        }
        if self.smoke.localizing {
            return Some("위치를 찾는 중입니다. 끝날 때까지 기다리세요.");
        }
        if self.auto(c) == Some(false) {
            return Some("리모컨이 수동입니다. SWB를 위(오토)로 올리세요.");
        }
        None
    }
    pub fn explore_refusal(&self, c: &Config) -> Option<&'static str> {
        if self.explore.is_empty() {
            return Some("탐사 프로그램이 안 떠 있습니다.");
        }
        self.drive_refusal(c).or_else(|| self.smoke.active.then_some("연기 모드에서는 탐사할 수 없습니다. 탐사는 라이다로 장애물을 피합니다."))
    }
    pub fn search_refusal(&self, c: &Config) -> Option<&'static str> {
        if self.search.is_empty() {
            return Some("수색 프로그램이 안 떠 있습니다.");
        }
        self.drive_refusal(c)
    }
    pub fn speaker_refusal(&self) -> Option<&'static str> {
        self.speaker.is_empty().then_some("스피커와 연결되지 않았습니다.")
    }

    /// 발사를 받아 줄 수 없는 까닭 (None = 받음)
    pub fn fire_refusal(&self, c: &Config) -> Option<&'static str> {
        if self.estop.is_some() {
            return Some("비상정지가 걸려 있습니다. 먼저 정지를 해제하세요.");
        }
        if self.shot.is_some() {
            return Some("이미 발사하는 중입니다.");
        }
        match self.launcher.as_str() {
            "" | "disconnected" => return Some("발사대와 연결되지 않았습니다."),
            "busy" => return Some("발사대가 다른 동작을 하는 중입니다."),
            _ => {}
        }
        if self.smoke.localizing {
            return Some("위치를 찾느라 도는 중입니다. 끝날 때까지 기다리세요.");
        }
        if self.on_the_move() || self.still(c) == Some(false) {
            return Some("로봇이 움직이는 중입니다. 먼저 로봇을 멈추세요.");
        }
        if self.still(c).is_none() {
            return Some("로봇이 멈췄는지 모릅니다. 바퀴 값이 안 옵니다.");
        }
        None
    }

    /// 복귀를 받아 줄 수 없는 까닭 (None = 받음)
    pub fn home_refusal(&self, c: &Config) -> Option<String> {
        if self.estop.is_some() {
            return Some("비상정지가 걸려 있습니다. 먼저 정지를 해제하세요.".into());
        }
        if self.shot.is_some() {
            return Some("발사하는 중입니다. 끝난 뒤 다시 누르세요.".into());
        }
        if self.home.is_none() {
            return Some("복귀 지점이 없습니다. 로봇 위치가 잡힌 뒤 지정하세요.".into());
        }
        if self.pose().is_none() {
            return Some("로봇 위치를 모릅니다.".into());
        }
        if self.smoke.localizing {
            return Some("위치를 찾는 중입니다. 끝난 뒤 다시 누르세요.".into());
        }
        if self.switching.is_some() {
            return Some("연기 모드를 바꾸는 중입니다. 잠시 기다리세요.".into());
        }
        if self.auto(c) == Some(false) {
            return Some("리모컨이 수동입니다. SWB를 위(오토)로 올리세요.".into());
        }
        None
    }

    /// 해제를 받아 줄 수 없는 까닭: 저절로 다시 켜질 탐사를 아직 못 막았을 때
    pub fn release_refusal(&self, c: &Config) -> Option<String> {
        if self.switching.is_some() {
            return Some("연기 모드를 바꾸는 중이라 끝나면 로봇이 움직일 수 있습니다. 잠시 뒤 해제하세요.".into());
        }
        let left = c.stop.smoke_off_s - self.smoke_off?.elapsed().as_secs_f64();
        (left > 0.0).then(|| format!("연기 모드를 끄는 중이라 탐사가 다시 켜질 수 있습니다. {}초 뒤 해제하세요.", left.ceil()))
    }

    /// 화면 위 모드 띠에서 불이 들어올 칸: idle · explore · patrol · search · fire · home · stop · none
    pub fn mode_key(&self) -> &'static str {
        match self.doing().0 {
            "비상정지" => "stop",
            "발사" | "화재 대응" => "fire",
            "복귀" => "home",
            "연기 모드" | "연기 속 수색" => "search",
            "탐사" => "explore",
            "순찰" => "patrol",
            "응답 없음" => "none",
            _ => "idle",
        }
    }

    /// 지금 하는 일: (짧은 이름, 한 줄 설명)
    pub fn doing(&self) -> (&'static str, String) {
        if self.estop.is_some() {
            return ("비상정지", "해제할 때까지 움직이지 않습니다".into());
        }
        if !self.alive() {
            return ("응답 없음", "로봇 프로그램이 꺼졌거나 값이 안 옵니다".into());
        }
        if let Some(s) = &self.shot {
            return ("발사", if s.phase == "firing" { "공을 쏘는 중".into() } else { "공을 장전하는 중. 비상정지를 누르면 취소됩니다".into() });
        }
        match &self.ret {
            Return::Stopping(_) => return ("복귀", "다른 작업을 멈추는 중".into()),
            Return::Driving(d) if *d >= 0.0 => return ("복귀", format!("복귀 지점까지 {d:.1} m")),
            Return::Driving(_) => return ("복귀", "복귀 지점으로 가는 중".into()),
            _ => {}
        }
        if self.aiming() {
            return ("화재 대응", if self.aim_status.is_empty() { "불에 다가가 조준하는 중".into() } else { self.aim_status.clone() });
        }
        if self.switching.is_some() {
            return ("연기 모드", if self.smoke.active { "평상시로 돌아가는 중".into() } else { "지도를 고정하고 연기 모드를 켜는 중".into() });
        }
        if self.smoke.localizing {
            return ("연기 모드", "제자리에서 돌며 위치를 찾는 중".into());
        }
        if self.searching() {
            return ("연기 속 수색", self.search_status.clone());
        }
        if self.smoke.active {
            let say = [&self.search_status, &self.smoke.note].into_iter().find(|s| !s.is_empty());
            return ("연기 모드", say.cloned().unwrap_or_else(|| "멈춰서 명령을 기다립니다".into()));
        }
        if self.exploring() {
            return ("탐사", "지도를 만들며 이동하는 중".into());
        }
        if self.patrol {
            return ("순찰", self.mission_stage.clone());
        }
        match &self.ret {
            Return::Arrived => ("대기", "복귀 지점에 도착했습니다".into()),
            Return::Failed(w) => ("대기", format!("복귀 실패: {w}")),
            _ => ("대기", if self.mission_on { "불을 감시하고 있습니다".into() } else { "명령을 기다립니다".into() }),
        }
    }

    pub fn people(&self, merge: f64) -> Vec<(P2, &'static str)> {
        let mut v: Vec<(P2, &'static str)> = self.search_people.iter().map(|p| (*p, "레이더·열화상")).collect();
        for t in self.things.iter().filter(|t| t.class == "person") {
            if !v.iter().any(|(p, _)| near(*p, t.pos, merge)) {
                v.push((t.pos, "카메라"));
            }
        }
        v
    }
    pub fn fires(&self, merge: f64) -> Vec<(P2, &'static str)> {
        let mut v: Vec<(P2, &'static str)> = Vec::new();
        for (p, s) in self.things.iter().filter(|t| t.class == "fire").map(|t| (t.pos, "카메라")).chain(self.search_fires.iter().map(|p| (*p, "열화상"))) {
            if !v.iter().any(|(q, _)| near(*q, p, merge)) {
                v.push((p, s));
            }
        }
        v
    }

    /// 바뀐 것을 기록에 남김 (state_hz 마다)
    pub fn notice(&mut self, c: &Config) {
        let (np, nf) = (self.people(c.people_merge_m).len(), self.fires(c.fire_merge_m).len());
        if np > self.people_told {
            self.say("person", format!("사람 발견, 모두 {np}명"));
        }
        if nf > self.fires_told {
            self.say("fire", format!("불 발견, 모두 {nf}곳"));
        }
        // 인식이 깜빡여 줄었다 늘어난 것을 새로 찾았다고 하지 않게 가장 많았던 수를 기억
        self.people_told = np.max(self.people_told);
        self.fires_told = nf.max(self.fires_told);
        let now = (self.smoke.active, self.searching(), self.search.clone(), self.speaker.starts_with("on"));
        if now.0 != self.was.0 {
            self.say("info", if now.0 { "연기 모드 켜짐" } else { "연기 모드 꺼짐" });
        }
        if now.2 != self.was.2 && (now.2 == "done" || now.2 == "failed") && self.was.1 {
            let s = self.search_status.clone();
            self.say("info", if s.is_empty() { "수색 끝".to_string() } else { s });
        }
        if now.3 && !self.was.3 {
            self.say("info", "대피 안내 방송 시작");
        }
        self.was = now;
        if self.ret == Return::Arrived && (self.exploring() || self.searching() || self.patrol || self.aiming()) {
            self.ret = Return::None;
        }
        // 복귀 지점: 처음 위치가 잡힌 자리(들어온 곳). 앱에서 바꿀 수 있음
        if self.home.is_none() {
            if let Some(p) = self.pose() {
                self.home = Some(p);
                self.say("info", "복귀 지점을 출발 자리로 정함");
            }
        }
    }

    fn to_map(&self, frame: &str, pts: &[P2]) -> Vec<P2> {
        let Some(f): Option<Iso> = self.tf.lookup("map", frame, 0) else { return vec![] };
        pts.iter().map(|p| f.apply([p[0], p[1], 0.0])).map(|p| [p[0], p[1]]).collect()
    }

    pub fn json(&self, c: &Config) -> String {
        let age = |t: Option<Instant>| t.map(|t| r2(t.elapsed().as_secs_f64()));
        let fresh = |t: &Instant| t.elapsed() < Duration::from_secs(2);
        let pts = |v: &[P2]| v.iter().map(|p| json!([r2(p[0]), r2(p[1])])).collect::<Vec<_>>();
        let (mode, detail) = self.doing();
        let tagged = |v: Vec<(P2, &'static str)>| v.into_iter().map(|(p, s)| json!({"x": r2(p[0]), "y": r2(p[1]), "by": s})).collect::<Vec<_>>();
        let pose_age = ["base_link", "odom"].iter().filter_map(|f| self.tf.age_of(f)).max();
        let (ret, ret_msg) = match &self.ret {
            Return::None => ("none", String::new()),
            Return::Stopping(_) | Return::Driving(_) => ("going", String::new()),
            Return::Arrived => ("arrived", String::new()),
            Return::Failed(w) => ("failed", w.clone()),
        };
        let man = json!({
            "explore": {"on": self.exploring(), "no": self.explore_refusal(c)},
            "search": {"on": self.searching() || self.smoke.localizing, "no": self.search_refusal(c)},
            "speaker": {"on": self.speaker.starts_with("on"), "no": self.speaker_refusal()},
        });
        json!({
            "pose": self.pose().map(|p| [r2(p[0]), r2(p[1]), r3(p[2])]),
            "pose_age": pose_age.map(|a| r2(a.as_secs_f64())),
            "pose_by": if self.smoke.active { "초음파·바퀴" } else { "라이다" },
            "pose_unsure": self.smoke.active && self.smoke.uncertain,
            "vel": self.twist.as_ref().filter(|(t, _)| fresh(t)).map(|(_, v)| [r2(v[0]), r2(v[1])]),
            "mode": mode, "detail": detail, "mode_key": self.mode_key(), "alive": self.alive(),
            "man": man,
            "auto": self.auto(c),
            "battery": self.chassis.as_ref().filter(|(t, _)| fresh(t)).map(|(_, b)| r2(b.0)),
            "fault": self.chassis.as_ref().map(|(_, b)| b.1),
            "chassis_age": age(self.chassis.as_ref().map(|x| x.0)),
            "smoke": self.smoke.active,
            "mission": self.mission_on,
            "speaker": self.speaker.starts_with("on"),
            "map_rev": self.map_rev,
            "scan": self.scan.as_ref().filter(|(t, _)| fresh(t)).map(|(_, (f, p))| pts(&self.to_map(f, p))),
            "path": self.path.as_ref().filter(|(t, _)| t.elapsed() < Duration::from_secs(4)).map(|(_, p)| pts(p)),
            "people": tagged(self.people(c.people_merge_m)),
            "people_by": self.people_sensor,
            "fires": tagged(self.fires(c.fire_merge_m)),
            "things": self.things.iter().filter(|t| t.class == "fire_extinguisher" || t.class == "exit_sign")
                .map(|t| json!({"c": t.class, "x": r2(t.pos[0]), "y": r2(t.pos[1])})).collect::<Vec<_>>(),
            "radar": self.radar.as_ref().filter(|(t, _)| fresh(t)).map(|(_, (_, p))| pts(p)),
            "radar_map": self.radar.as_ref().filter(|(t, _)| fresh(t)).map(|(_, (f, p))| pts(&self.to_map(f, p))),
            "sonar": self.sonar.iter().map(|s| s.as_ref().filter(|(t, v)| fresh(t) && v.is_finite()).map(|(_, v)| r2(*v as f64))).collect::<Vec<_>>(),
            "thermal": self.thermal.as_ref().filter(|(t, _)| fresh(t)).map(|(_, (w, h, px, hot, at))| json!({"w": w, "h": h, "px": b64(px), "max": r2(*hot as f64), "at": at})),
            "age": {
                "lidar": age(self.scan.as_ref().map(|x| x.0)), "camera": age(self.detections), "thermal": age(self.thermal.as_ref().map(|x| x.0)),
                "radar": age(self.radar.as_ref().map(|x| x.0)), "sonar": age(self.sonar.iter().flatten().map(|x| x.0).max()), "wheel": age(self.twist.as_ref().map(|x| x.0)),
            },
            "home": self.home.map(|p| [r2(p[0]), r2(p[1])]),
            "estop": self.estop.map(|t| json!({"for": r2(t.elapsed().as_secs_f64()), "still": self.still(c)})),
            "speed": self.speed, "speed_steps": c.speed.steps, "speed_miss": self.speed_miss, "speed_for": c.speed.targets.iter().map(|t| &t.name).collect::<Vec<_>>(),
            "fire": {"on": self.shot.is_some(), "no": self.fire_refusal(c), "moving": self.on_the_move() && !self.smoke.localizing},
            "ret": ret, "ret_msg": ret_msg,
            "events": self.events.iter().rev().take(40).map(|(n, t, k, s)| json!({"n": n, "t": t, "k": k, "s": s})).collect::<Vec<_>>(),
        })
        .to_string()
    }
}

/// 점유 격자를 폰에 보낼 꼴로: 칸 0 빈 곳 · 1 벽 · 2 모름 을 [값, 개수, …] 로 이어 세기
pub fn map_json(rev: u64, w: u32, h: u32, res: f64, origin: [f64; 3], data: &[i8]) -> Value {
    let mut rle: Vec<u32> = Vec::new();
    for &v in data {
        let k = if v < 0 { 2 } else if v >= 50 { 1 } else { 0 };
        let n = rle.len();
        if n > 0 && rle[n - 2] == k {
            rle[n - 1] += 1;
        } else {
            rle.extend([k, 1]);
        }
    }
    json!({"rev": rev, "w": w, "h": h, "res": res, "o": origin, "rle": rle})
}

/// 온도(°C) → 한 바이트: 0.5 °C 눈금, 0~127.5 °C
pub fn temp_byte(t: f32) -> u8 {
    if t.is_finite() { (t * 2.0).round().clamp(0.0, 255.0) as u8 } else { 0 }
}

/// 임무 BT 현황판 HTML 표에서 `<td>이름</td><td ...>값</td>` 의 값 (limo_fire_viewer 와 같은 형식)
pub fn overlay_row(html: &str, key: &str) -> Option<String> {
    let k = format!(">{key}</td>");
    let rest = &html[html.find(&k)? + k.len()..];
    let b = rest.find('>')? + 1;
    let v = &rest[b..b + rest[b..].find("</td>")?];
    let v = v.replace("&lt;", "<").replace("&gt;", ">").replace("&amp;", "&");
    if v == "-" { None } else { Some(v) }
}

fn near(a: P2, b: P2, d: f64) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) < d
}
fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}
fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn b64(d: &[u8]) -> String {
    const A: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::with_capacity(d.len() * 4 / 3 + 4);
    for c in d.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for i in 0..4 {
            s.push(if i <= c.len() { A[(n >> (18 - 6 * i) & 63) as usize] as char } else { '=' });
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cfg() -> Config {
        crate::config::load(concat!(env!("CARGO_MANIFEST_DIR"), "/config/report.yaml")).unwrap()
    }
    fn place(r: &mut Robot) {
        r.tf.insert("map", "odom", 1, Iso::IDENTITY, false);
        r.tf.insert("odom", "base_link", 1, Iso::from_xyz_yaw(1.0, 2.0, 0.0, 0.5), false);
    }

    #[test]
    fn base64_padding() {
        assert_eq!(b64(b"M"), "TQ==");
        assert_eq!(b64(b"Ma"), "TWE=");
        assert_eq!(b64(b"Man"), "TWFu");
    }
    #[test]
    fn map_runs() {
        let m = map_json(3, 3, 2, 0.05, [0.0; 3], &[-1, -1, 0, 0, 100, 100]);
        assert_eq!(m["rle"], json!([2, 2, 0, 2, 1, 2]));
    }
    #[test]
    fn same_person_counts_once() {
        let mut r = Robot::new();
        r.search_people = vec![[1.0, 1.0]];
        r.things = vec![Thing { class: "person".into(), pos: [1.3, 1.2] }, Thing { class: "person".into(), pos: [3.0, 1.0] }, Thing { class: "door".into(), pos: [0.0, 0.0] }];
        let p = r.people(0.6);
        assert_eq!(p.len(), 2);
        assert_eq!(p[0].1, "레이더·열화상");
    }
    #[test]
    fn still_is_unknown_without_odometry() {
        let (c, mut r) = (cfg(), Robot::new());
        assert_eq!(r.still(&c), None);
        r.on_twist(0.3, 0.0, &c);
        assert_eq!(r.still(&c), Some(false));
        r.on_twist(0.0, 0.0, &c);
        assert_eq!(r.still(&c), Some(false), "멈춘 지 0.3 s 가 안 됨");
        r.still_since = Some(Instant::now() - Duration::from_secs(1));
        assert_eq!(r.still(&c), Some(true));
    }
    #[test]
    fn home_is_refused_while_stopped_or_manual() {
        let (c, mut r) = (cfg(), Robot::new());
        assert!(r.home_refusal(&c).is_some());
        place(&mut r);
        r.notice(&c);
        assert_eq!(r.home, r.pose());
        assert_eq!(r.home_refusal(&c), None, "리모컨 소식이 없는 시뮬");
        r.rc_auto = Some((Instant::now(), false));
        assert!(r.home_refusal(&c).unwrap().contains("SWB"));
        r.rc_auto = Some((Instant::now(), true));
        r.estop = Some(Instant::now());
        assert!(r.home_refusal(&c).unwrap().contains("비상정지"));
    }
    #[test]
    fn fires_only_when_standing_still_and_idle() {
        let (c, mut r) = (cfg(), Robot::new());
        let no = |r: &Robot| r.fire_refusal(&c).unwrap_or("받음");
        assert!(no(&r).contains("연결되지"));
        r.launcher = "off".into();
        assert!(no(&r).contains("모릅니다"), "오도메트리가 없으면 안 쏨");
        r.on_twist(0.0, 0.0, &c);
        r.still_since = Some(Instant::now() - Duration::from_secs(1));
        assert_eq!(no(&r), "받음");
        r.explore = "running".into();
        assert!(no(&r).contains("움직이는"), "탐사 중 잠깐 선 것은 멈춘 것이 아님");
        r.explore = "idle".into();
        r.launcher = "busy".into();
        assert!(no(&r).contains("다른 동작"));
        r.launcher = "fault".into();
        assert_eq!(no(&r), "받음", "고장은 다음 요청이 풂 (launcher_logic.hpp)");
        r.shot = Some(Shot { at: Instant::now(), phase: "cocking".into() });
        assert!(no(&r).contains("이미"));
        assert!(r.home_refusal(&c).unwrap().contains("발사"));
        r.estop = Some(Instant::now());
        assert!(no(&r).contains("비상정지"));
    }
    #[test]
    fn lidar_exploring_is_refused_in_smoke_but_searching_is_not() {
        let (c, mut r) = (cfg(), Robot::new());
        r.on_twist(0.0, 0.0, &c);
        assert!(r.explore_refusal(&c).unwrap().contains("안 떠"));
        (r.explore, r.search) = ("idle".into(), "idle".into());
        assert_eq!((r.explore_refusal(&c), r.search_refusal(&c)), (None, None));
        r.smoke.active = true;
        assert!(r.explore_refusal(&c).unwrap().contains("라이다"));
        assert_eq!(r.search_refusal(&c), None);
        assert_eq!(r.mode_key(), "search");
        r.estop = Some(Instant::now());
        assert!(r.search_refusal(&c).unwrap().contains("비상정지"));
        assert_eq!(r.mode_key(), "stop");
    }
    #[test]
    fn a_dead_robot_is_not_shown_as_idle_at_its_last_place() {
        let (c, mut r) = (cfg(), Robot::new());
        assert_eq!(r.doing().0, "응답 없음");
        place(&mut r);
        r.on_twist(0.0, 0.0, &c);
        assert!(r.pose().is_some() && r.doing().0 == "대기");
        (r.explore, r.search) = ("running".into(), "idle".into());
        r.twist.as_mut().unwrap().0 = Instant::now() - Duration::from_secs(5);
        assert_eq!((r.doing().0, r.mode_key()), ("응답 없음", "none"), "마지막 상태 글이 running 이어도");
        assert!(r.search_refusal(&c).unwrap().contains("응답"));
    }
    #[test]
    fn a_new_map_forgets_the_old_home() {
        let (c, mut r) = (cfg(), Robot::new());
        place(&mut r);
        r.notice(&c);
        assert!(r.home.is_some());
        r.new_map();
        assert!(r.home.is_none() && r.pose().is_none() && r.home_refusal(&c).is_some());
    }
    #[test]
    fn nothing_starts_or_releases_while_smoke_mode_switches() {
        let (c, mut r) = (cfg(), Robot::new());
        (r.explore, r.search) = ("idle".into(), "idle".into());
        r.switching = Some(Instant::now());
        assert!(r.explore_refusal(&c).is_some() && r.search_refusal(&c).is_some() && r.release_refusal(&c).is_some());
        assert!(r.on_the_move(), "발사도 안 됨");
    }
    #[test]
    fn release_waits_for_the_handover_to_settle() {
        let (c, mut r) = (cfg(), Robot::new());
        assert_eq!(r.release_refusal(&c), None);
        r.smoke_off = Some(Instant::now());
        assert!(r.release_refusal(&c).unwrap().contains("16초"));
        r.smoke_off = Instant::now().checked_sub(Duration::from_secs(17));
        assert_eq!(r.release_refusal(&c), None);
    }
    #[test]
    fn stop_wins_over_everything() {
        let mut r = Robot::new();
        r.on_twist(0.0, 0.0, &cfg());
        r.explore = "running".into();
        r.ret = Return::Driving(2.0);
        assert_eq!(r.doing().0, "복귀");
        r.estop = Some(Instant::now());
        assert_eq!(r.doing().0, "비상정지");
    }
    #[test]
    fn events_fire_once() {
        let (c, mut r) = (cfg(), Robot::new());
        r.search_people = vec![[1.0, 1.0]];
        r.notice(&c);
        r.search_people.clear();
        r.notice(&c);
        r.search_people = vec![[1.0, 1.0]];
        r.notice(&c);
        assert_eq!(r.events.iter().filter(|e| e.2 == "person").count(), 1, "깜빡인 같은 사람");
    }
    #[test]
    fn json_is_complete_without_any_message() {
        let v: Value = serde_json::from_str(&Robot::new().json(&cfg())).unwrap();
        assert!(v["pose"].is_null() && v["vel"].is_null() && v["age"]["lidar"].is_null());
        assert_eq!(v["mode"], "응답 없음");
    }
}
