//! 화면 틀: 위 모드 띠(순찰·탐사·발사·연기 + 입력 상태 점 + 토픽 보기) · 왼쪽 영상 칸(카메라+YOLO 겹침, 열화상, 센서 값) ·
//! 가운데 지도 · 오른쪽 고른 모드의 큰 단추와 물체 목록. 조작은 전부 단추로 (지도 위 동작도 단추로 켠 뒤 지도를 누름).
use std::collections::HashMap;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use eframe::egui::{self, Color32, Pos2, Rect, RichText, Sense, Shape, Stroke, TextureHandle, TextureOptions};

use crate::config::{Config, DisplayKind};
use crate::draw::{self, Layers, View};
use crate::fire_watch::FireView;
use crate::html;
use crate::mapview::c32;
use crate::ros::Cmd;
use crate::scene::*;
use crate::theme::{self, font};
use crate::touch::{self, Tap};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Mode {
    Patrol,
    Explore,
    Launcher,
    Smoke,
}

/// 지도를 눌렀을 때 할 일 (단추로 켬)
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum MapAction {
    None,
    PatrolPoint,
    Goal,
    InitialPose,
}

pub struct App {
    pub(crate) cfg: Config,
    pub(crate) scene: Arc<Mutex<Scene>>,
    pub(crate) tx: Sender<Cmd>,
    pub(crate) follow: bool,
    /// 119 카드를 '확인'으로 닫은 알림의 받은 때 — 새 알림이 오면 다시 뜸
    pub(crate) call119_ack: Option<Instant>,
    pub(crate) center: [f64; 2],
    pub(crate) offset: [f64; 2],
    pub(crate) scale: f32,
    pub(crate) angle: f32,
    pub(crate) mode: Mode,
    pub(crate) action: MapAction,
    /// 지도를 누른 자리(화면 px) — 지도 위 단추가 아닌 곳을 누른 동안만. 떼면 순찰점·목표·위치를 보냄
    pub(crate) map_press: Option<Pos2>,
    /// 지도 위 단추·띠 자리 (앞 장) — 그 위 누름은 지도 누름·끌기가 아님
    map_chrome: Vec<Rect>,
    map_chrome_next: Vec<Rect>,
    pub(crate) map_tex: HashMap<usize, (TextureHandle, u64, u32, u32)>,
    pub(crate) img_tex: HashMap<String, (TextureHandle, u64)>,
    pub(crate) robot_tex: HashMap<(usize, usize), (TextureHandle, u64)>,
    pub(crate) icon_tex: HashMap<String, Option<TextureHandle>>,
    pub(crate) selected_obj: Option<String>,
    /// 물체 목록에 보인 줄 순서 (물체 id) · 지난 장에 마우스가 목록 위에 있었나 (있으면 순서 고정)
    obj_order: Vec<String>,
    obj_hot: bool,
    /// 오른쪽 칸 높이 · 안쪽 맨 위 y (스크롤 안에서 물체 목록 높이를 칸에 맞춤)
    right_h: f32,
    right_top: f32,
    browser_open: bool,
    /// "불 감지" 창이 열려 있나
    fire_open: bool,
    /// "불 대응 켜기" 확인 창이 열려 있나
    mission_ask: bool,
    /// 발사 기록 칸에서 고치는 중인 보정 각 (None = 조준 노드가 쓰는 값을 따라감)
    bias_edit: Option<f64>,
    /// 발사 기록 칸에서 고치는 중인 정지 거리 (None = 조준 노드 값)
    dist_edit: Option<f64>,
    left_open: bool,
    toast: Option<(String, Instant)>,
    cpu: (u64, Instant, f32),
}

impl App {
    pub fn new(cc: &eframe::CreationContext, cfg: Config, scene: Arc<Mutex<Scene>>, tx: Sender<Cmd>) -> Self {
        theme::install_fonts(&cc.egui_ctx, &cfg.fonts, &cfg.fonts_bold);
        theme::apply(&cc.egui_ctx);
        touch::install(&cc.egui_ctx, cfg.touch);
        App {
            follow: !cfg.view.target_frame.is_empty(),
            call119_ack: None,
            center: [0.0, 0.0],
            offset: [0.0, 0.0],
            scale: cfg.view.scale,
            angle: cfg.view.angle,
            mode: Mode::Explore,
            action: MapAction::None,
            map_press: None,
            map_chrome: Vec::new(),
            map_chrome_next: Vec::new(),
            map_tex: HashMap::new(),
            img_tex: HashMap::new(),
            robot_tex: HashMap::new(),
            icon_tex: HashMap::new(),
            selected_obj: None,
            obj_order: Vec::new(),
            obj_hot: false,
            right_h: 600.0,
            right_top: 0.0,
            browser_open: false,
            fire_open: false,
            mission_ask: false,
            bias_edit: None,
            dist_edit: None,
            left_open: true,
            toast: None,
            cpu: (0, Instant::now(), 0.0),
            cfg,
            scene,
            tx,
        }
    }

    /// 표시를 켤지는 설정 파일(viewer.yaml)로만 정함 — 화면에는 켜고 끄는 목록을 두지 않음
    pub(crate) fn effective(&self, i: usize) -> bool {
        let d = &self.cfg.displays[i];
        d.enabled && self.cfg.groups.iter().find(|g| g.name == d.group).map(|g| g.enabled).unwrap_or(true)
    }

    fn display_of(&self, kind: DisplayKind, label_contains: &str) -> Option<usize> {
        self.cfg.displays.iter().position(|d| d.kind == kind && (label_contains.is_empty() || d.topic.contains(label_contains)))
    }

    fn say(&mut self, s: impl Into<String>) {
        self.toast = Some((s.into(), Instant::now()));
    }

    /// 이 프로세스 CPU % (코어 하나 = 100) — /proc/self/stat, 1 s 마다
    fn cpu_pct(&mut self) -> f32 {
        if self.cpu.1.elapsed().as_secs_f32() >= 1.0 {
            if let Ok(s) = std::fs::read_to_string("/proc/self/stat") {
                let f: Vec<&str> = s.rsplit(')').next().unwrap_or("").split_whitespace().collect();
                let t: u64 = f.get(11).and_then(|v| v.parse::<u64>().ok()).unwrap_or(0) + f.get(12).and_then(|v| v.parse::<u64>().ok()).unwrap_or(0);
                let dt = self.cpu.1.elapsed().as_secs_f32();
                if self.cpu.0 > 0 {
                    self.cpu.2 = (t.saturating_sub(self.cpu.0)) as f32 / 100.0 / dt * 100.0;
                }
                self.cpu = (t, Instant::now(), self.cpu.2);
            }
        }
        self.cpu.2
    }
}

/// 큰 둥근 단추 (fill = 뜻 색이면 흰 글)
fn big(ui: &mut egui::Ui, text: &str, fill: Option<Color32>, enabled: bool) -> egui::Response {
    let txt = RichText::new(text).font(font(18.0, true));
    let mut b = egui::Button::new(if fill.is_some() { txt.color(Color32::WHITE) } else { txt }).min_size(egui::vec2(ui.available_width(), touch::cfg().button_h));
    if let Some(c) = fill {
        b = b.fill(c);
    }
    ui.add_enabled(enabled, b)
}

fn small_btn(ui: &mut egui::Ui, text: &str, enabled: bool) -> egui::Response {
    ui.add_enabled(enabled, egui::Button::new(RichText::new(text).font(font(14.0, true))).min_size(egui::vec2(0.0, touch::cfg().small_h)))
}

/// 늦음 정도 → (색, 글)
fn lateness(age: Option<f32>, th: [f32; 2]) -> (Color32, String) {
    match age {
        None => (theme::FIRE, "없음".into()),
        Some(a) if a > th[1] => (theme::FIRE, format!("{a:.1}s 끊김")),
        Some(a) if a > th[0] => (theme::WARN, format!("{a:.1}s 늦음")),
        Some(a) => (theme::OK, format!("{a:.1}s")),
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        touch::log_input(ctx);
        let narrow = ctx.screen_rect().width() < self.cfg.narrow_px;
        self.top_bar(ctx, narrow);
        let w = ctx.screen_rect().width();
        if !narrow || self.left_open {
            egui::SidePanel::left("left")
                .resizable(false)
                .exact_width((w * self.cfg.left_frac).max(300.0) - 24.0) // 칸 안 여백(12 × 2)은 너비 밖에 붙음
                .frame(egui::Frame::none().fill(theme::BG).inner_margin(egui::Margin::same(12.0)))
                .show(ctx, |ui| self.left_panel(ui));
        }
        egui::SidePanel::right("right")
            .resizable(false)
            .exact_width((w * self.cfg.right_frac).max(300.0) - 24.0)
            .frame(egui::Frame::none().fill(theme::BG).inner_margin(egui::Margin::same(12.0)))
            .show(ctx, |ui| self.right_panel(ui));
        egui::CentralPanel::default()
            .frame(egui::Frame::none().fill(theme::BG).inner_margin(egui::Margin::symmetric(0.0, 12.0)))
            .show(ctx, |ui| self.map_view(ui));
        self.topic_window(ctx);
        self.fire_window(ctx);
        self.mission_window(ctx);
        self.call119_card(ctx);
    }
}

// ---------------------------------------------------------------- 위 모드 띠

impl App {
    fn mode_status(&self, m: Mode, sc: &Scene) -> (Color32, String) {
        match m {
            Mode::Patrol => {
                let p = &sc.patrol;
                if !p.can_run() {
                    (theme::MUTED, "없음".into())
                } else if p.on() {
                    (theme::OK, "순찰 중".into())
                } else {
                    (theme::MUTED, "꺼짐".into())
                }
            }
            Mode::Explore => {
                let e = &sc.explore;
                if !e.ready {
                    return (theme::MUTED, "없음".into());
                }
                match e.state.as_str() {
                    "running" => (theme::OK, "프론티어 탐사 중".into()),
                    "done" => (theme::PATH, "끝".into()),
                    "paused" => (theme::WARN, "멈춤(리모컨)".into()),
                    "navigating" => (theme::OK, "목표로 가는 중".into()),
                    _ => (theme::MUTED, "멈춤".into()),
                }
            }
            Mode::Launcher => {
                let l = &sc.launcher;
                match l.aim_state.as_str() {
                    "" if l.lever_state.is_empty() => (theme::MUTED, "없음".into()),
                    "" | "idle" | "cancelled" => (theme::MUTED, "대기".into()),
                    "aim_ready" | "preview_ready" => (theme::OK, "조준 완료".into()),
                    "wait_shot" | "shot_done" => (theme::FIRE, "발사".into()),
                    "failed" | "shot_rejected" | "shot_unconfirmed" | "stop_unconfirmed" => (theme::WARN, "실패".into()),
                    _ => (theme::ROBOT, "조준 중".into()),
                }
            }
            Mode::Smoke => {
                let s = &sc.smoke;
                if !s.ready {
                    (theme::MUTED, "없음".into())
                } else if s.known && s.active {
                    if s.fallback { (theme::WARN, "켜짐(벽 맞추기 쉼)".into()) } else { (theme::OK, "켜짐".into()) }
                } else {
                    (theme::MUTED, "꺼짐".into())
                }
            }
        }
    }

    fn top_bar(&mut self, ctx: &egui::Context, narrow: bool) {
        let modes = [(Mode::Patrol, "📍 순찰"), (Mode::Explore, "🗺 프론티어 탐사"), (Mode::Launcher, "🎯 발사"), (Mode::Smoke, "💨 연기")];
        let (st, ages) = {
            let sc = self.scene.lock().unwrap();
            let st: Vec<(Color32, String)> = modes.iter().map(|(m, _)| self.mode_status(*m, &sc)).collect();
            let scan = self.display_of(DisplayKind::LaserScan, "/scan").and_then(|i| sc.status[i].last.map(|t| t.elapsed().as_secs_f32()));
            let pose = sc.tf.age_of("odom").map(|d| d.as_secs_f32());
            let wheel = sc.tf.age_of(&self.cfg.view.target_frame).map(|d| d.as_secs_f32());
            (st, [scan, pose, wheel])
        };
        let cpu = self.cpu_pct();
        let flow = { let sc = self.scene.lock().unwrap(); self.flow(&sc) };
        egui::TopBottomPanel::top("modes")
            .frame(egui::Frame::none().fill(theme::BG).inner_margin(egui::Margin::symmetric(12.0, 10.0)))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    for (k, (m, name)) in modes.iter().enumerate() {
                        let sel = self.mode == *m;
                        let (col, s) = &st[k];
                        let mut job = egui::text::LayoutJob::default();
                        job.append(name, 0.0, egui::TextFormat { font_id: font(18.0, true), color: theme::INK, ..Default::default() });
                        job.append("   ● ", 0.0, egui::TextFormat { font_id: font(14.0, false), color: *col, ..Default::default() });
                        job.append(s, 0.0, egui::TextFormat { font_id: font(14.0, false), color: theme::INK, ..Default::default() });
                        let mut b = egui::Button::new(job).min_size(egui::vec2(0.0, touch::cfg().button_h));
                        b = if sel { b.fill(theme::ROBOT.gamma_multiply(0.35)).stroke(Stroke::new(2.0, theme::ROBOT)) } else { b.fill(theme::CARD) };
                        if ui.add(b).on_hover_text("이 모드의 단추를 오른쪽에").tap(ui) {
                            self.mode = *m;
                            self.action = MapAction::None;
                        }
                    }
                    ui.add_space(12.0);
                    self.record_button(ui);
                    if !narrow {
                        self.record_status(ui);
                    }
                    // 좁은 화면(1024 등)에서는 상태 글이 모드 단추를 덮지 않게 둘째 줄로
                    if !narrow {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| self.top_right(ui, narrow, cpu, ages));
                    }
                });
                // 임무 흐름 한 줄: 순찰·탐사 → 불 발견 → 접근·조준 → 조준 완료 (임무 BT 가 있으면 그 단계 그대로)
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if narrow {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            self.top_right(ui, narrow, cpu, ages);
                            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| Self::flow_row(ui, &flow));
                        });
                    } else {
                        self.mission_button(ui);
                        self.fire_button(ui);
                        Self::flow_row(ui, &flow);
                    }
                });
                // 좁은 화면: 불 대응·불 감지 단추는 따로 한 줄 (둘째 줄은 상태 글로 참)
                if narrow {
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        self.mission_button(ui);
                        self.fire_button(ui);
                    });
                }
                // 좁은 화면: 녹화 상태 줄은 맨 아래 줄 (모드 단추 줄이 넘치지 않게)
                if narrow && self.record_has_status() {
                    ui.horizontal(|ui| self.record_status(ui));
                }
            });
    }

    /// 위 띠 둘째 줄: 지금 단계 흐름
    fn flow_row(ui: &mut egui::Ui, flow: &Flow) {
        ui.label(RichText::new("지금 단계").font(font(13.0, true)).color(theme::MUTED));
        match flow {
            Flow::Mission(stage) => {
                ui.label(RichText::new(format!("임무: {stage}")).font(font(14.0, true)).color(theme::INK));
            }
            Flow::Chain(steps, at) => {
                for (k, s) in steps.iter().enumerate() {
                    if k > 0 {
                        ui.label(RichText::new("→").font(font(14.0, false)).color(theme::MUTED));
                    }
                    let (fg, bg) = if k == *at { (theme::INK, theme::ROBOT.gamma_multiply(0.45)) } else if k < *at { (theme::INK, theme::CARD) } else { (theme::MUTED, theme::BG) };
                    egui::Frame::none().fill(bg).rounding(8.0).inner_margin(egui::Margin::symmetric(8.0, 3.0)).show(ui, |ui| {
                        ui.label(RichText::new(s).font(font(13.0, k == *at)).color(fg));
                    });
                }
            }
        }
    }

    /// 녹화 단추 하나 (확인 창 없음): 누르면 시작/멈춤. 녹화 중이면 옆에 빨간 점 · 경과 · 크기 · 남은 디스크, 경고는 주황 한 줄
    fn record_button(&mut self, ui: &mut egui::Ui) {
        let rc = self.cfg.panels.recorder.clone();
        let (st, fresh) = self.record_state();
        let on = fresh.as_ref().map(|s| s.recording).unwrap_or(false);
        let can = st.ready && st.pending.is_none();
        let (txt, fill) = if st.pending.is_some() {
            ("녹화 …", theme::CARD)
        } else if on {
            ("■ 녹화 멈춤", theme::FIRE)
        } else {
            ("⏺ 녹화", theme::CARD)
        };
        let fg = if on && st.pending.is_none() { Color32::WHITE } else { theme::INK };
        let b = egui::Button::new(RichText::new(txt).font(font(16.0, true)).color(fg)).fill(fill).min_size(egui::vec2(120.0, touch::cfg().button_h));
        let r = ui.add_enabled(can, b);
        let r = if st.ready {
            r.on_hover_text(if on { "녹화를 멈추고 파일을 닫음" } else { "지금 모드 이름으로 ~/limo_bags/MMDD_HHMM_<모드> 에 녹화 시작" })
        } else {
            r.on_disabled_hover_text(format!("녹화 노드가 안 떠 있음 ({}) — real·sim launch 가 띄움 (recorder:=false 였나?)", rc.record))
        };
        if r.tap(ui) {
            let label = match self.mode {
                Mode::Patrol => "patrol",
                Mode::Explore => "explore",
                Mode::Launcher => "aim",
                Mode::Smoke => "smoke",
            };
            let _ = self.tx.send(Cmd::Record(!on, label.to_string()));
            self.say(if on { "녹화 멈춤 보냄" } else { "녹화 시작 보냄" });
        }
    }

    /// 녹화 상태 (상태, 오래되지 않은 마지막 ~/status)
    fn record_state(&self) -> (RecorderState, Option<r2r::limo_fire_msgs::msg::RecorderStatus>) {
        let st = self.scene.lock().unwrap().recorder.clone();
        let stale = self.cfg.panels.recorder.stale_s;
        let fresh = st.status.as_ref().filter(|(t, _)| t.elapsed().as_secs_f64() < stale).map(|(_, s)| s.clone());
        (st, fresh)
    }

    fn record_has_status(&self) -> bool {
        let (st, fresh) = self.record_state();
        record_line(fresh.as_ref(), st.status.as_ref().map(|(t, _)| t.elapsed().as_secs_f64()), &st.error).is_some()
    }

    /// 녹화 상태 한 줄: 녹화 중이면 빨간 점 · 경과 · 크기 · 남은 디스크 · 구독 수, 경고는 주황
    fn record_status(&mut self, ui: &mut egui::Ui) {
        let (st, fresh) = self.record_state();
        let on = fresh.as_ref().map(|s| s.recording).unwrap_or(false);
        let age = st.status.as_ref().map(|(t, _)| t.elapsed().as_secs_f64());
        if let Some((line, tone)) = record_line(fresh.as_ref(), age, &st.error) {
            let col = match tone {
                GotoTone::Ok => theme::OK,
                GotoTone::Warn => theme::WARN,
                GotoTone::Ink => theme::INK,
                GotoTone::Muted => theme::MUTED,
            };
            if on {
                ui.label(RichText::new("●").font(font(18.0, true)).color(theme::FIRE));
            }
            let mut l = ui.label(RichText::new(line).font(font(13.0, on)).color(col));
            if let Some(s) = fresh.as_ref() {
                let mut tip = format!("{}\n구독 {}/{} 토픽", if s.path.is_empty() { "-" } else { s.path.as_str() }, s.topics_subscribed, s.topics_requested);
                if !s.missing_topics.is_empty() && s.recording {
                    tip.push_str(&format!("\n빠짐: {}", s.missing_topics.join(" ")));
                }
                if !s.message.is_empty() {
                    tip.push_str(&format!("\n{}", s.message));
                }
                l = l.on_hover_text(tip);
            }
            let _ = l;
        }
    }

    /// 위 띠 오른쪽: 토픽 보기·영상 접기 단추, 화면 CPU, 입력 상태 점 (오른쪽부터)
    fn top_right(&mut self, ui: &mut egui::Ui, narrow: bool, cpu: f32, ages: [Option<f32>; 3]) {
        if ui.add(egui::Button::new(RichText::new("🔎 토픽 보기").font(font(14.0, true))).min_size(egui::vec2(0.0, touch::cfg().small_h))).tap(ui) {
            self.browser_open = !self.browser_open;
            let _ = self.tx.send(Cmd::BrowserOpen(self.browser_open));
        }
        if narrow && ui.add(egui::Button::new(RichText::new(if self.left_open { "◀ 영상 접기" } else { "▶ 영상 펴기" }).font(font(14.0, true))).min_size(egui::vec2(0.0, touch::cfg().small_h))).tap(ui) {
            self.left_open = !self.left_open;
        }
        ui.add_space(8.0);
        ui.label(RichText::new(format!("화면 CPU {cpu:.0}%")).font(font(12.0, false)).color(theme::MUTED))
            .on_hover_text("이 뷰어 프로세스가 쓰는 CPU (코어 하나 = 100 %)");
        for (name, age, tip) in [
            ("바퀴", ages[2], "odom → base_link (EKF) 를 마지막으로 받은 뒤"),
            ("위치", ages[1], "map → odom (SLAM·AMCL) 을 마지막으로 받은 뒤"),
            ("라이다", ages[0], "/scan 을 마지막으로 받은 뒤"),
        ] {
            let (c, t) = lateness(age, self.cfg.input_late_s);
            ui.label(RichText::new(format!("{name} {t}")).font(font(14.0, false))).on_hover_text(tip);
            ui.label(RichText::new("●").color(c).font(font(14.0, false)));
        }
    }

    /// 위 흐름 띠: 임무 BT 현황판이 오면 그 단계, 아니면 모드 상태·물체 지도·조준 상태로 단계를 이어 보임
    fn flow(&self, sc: &Scene) -> Flow {
        if !sc.mission_stage.is_empty() && !sc.mission.off() {
            return Flow::Mission(sc.mission_stage.clone());
        }
        let first = if sc.smoke.known && sc.smoke.active {
            "연기 모드"
        } else if sc.patrol.on() {
            "순찰"
        } else if matches!(sc.explore.state.as_str(), "running" | "navigating") {
            "탐사"
        } else {
            "대기"
        };
        let fires = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Objects).map(|i| match &sc.data[i] {
            Data::Objects(o) => o.objects.iter().filter(|e| e.class == "fire").count(),
            _ => 0,
        }).unwrap_or(0);
        let a = sc.launcher.aim_state.as_str();
        let aiming = !matches!(a, "" | "idle" | "cancelled" | "failed" | "aim_ready" | "preview_ready" | "wait_shot" | "shot_done" | "shot_rejected" | "shot_unconfirmed" | "stop_unconfirmed");
        let at = if matches!(a, "aim_ready" | "preview_ready" | "wait_shot" | "shot_done") {
            3
        } else if aiming {
            2
        } else if fires > 0 {
            1
        } else {
            0
        };
        let fire = if fires > 0 { format!("불 발견 {fires}곳") } else { "불 발견".into() };
        let aim = if aiming { aim_ko(a) } else { "접근·조준".into() };
        Flow::Chain(vec![first.into(), fire, aim, "조준 완료".into()], at)
    }
}

// ---------------------------------------------------------------- 불 대응(임무 BT) 켜기·끄기

impl App {
    /// 끄기는 바로, 켜기는 확인 창을 거침 (오토면 불을 보는 순간 움직이고 쏨)
    fn mission_button(&mut self, ui: &mut egui::Ui) {
        let m = self.scene.lock().unwrap().mission.clone();
        let (text, fg, bg) = if m.pending.is_some() {
            ("불 대응 …", theme::MUTED, theme::CARD)
        } else if m.on() {
            ("● 불 대응 켜짐", Color32::WHITE, theme::OK)
        } else if m.off() {
            ("○ 불 대응 꺼짐", theme::INK, theme::CARD)
        } else {
            ("불 대응 없음", theme::MUTED, theme::CARD)
        };
        let mut b = egui::Button::new(RichText::new(text).font(font(15.0, true)).color(fg)).fill(bg).min_size(egui::vec2(0.0, touch::cfg().small_h));
        if self.mission_ask {
            b = b.stroke(Stroke::new(2.0, theme::ROBOT));
        }
        let r = ui.add_enabled(m.pending.is_none(), b).on_hover_text("임무 BT: 불을 보면 탐사·순찰을 멈추고 다가가 조준·발사");
        if r.tap(ui) {
            if m.on() {
                let _ = self.tx.send(Cmd::MissionSet(false));
                self.mission_ask = false;
            } else {
                self.mission_ask = !self.mission_ask;
            }
        }
        if !m.error.is_empty() {
            ui.label(RichText::new(&m.error).font(font(13.0, false)).color(theme::WARN));
        }
        ui.add_space(8.0);
    }

    fn mission_window(&mut self, ctx: &egui::Context) {
        if !self.mission_ask {
            return;
        }
        let (m, aim) = {
            let sc = self.scene.lock().unwrap();
            (sc.mission.clone(), sc.launcher.start_ready)
        };
        let mut open = true;
        let mut go = false;
        egui::Window::new(RichText::new("불 대응 켜기").font(font(18.0, true)))
            .id(egui::Id::new("mission_window"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_pos(egui::pos2(ctx.screen_rect().center().x - 230.0, 130.0))
            .show(ctx, |ui| {
                ui.set_width(460.0);
                if !m.ready {
                    ui.label(RichText::new("임무 BT 가 안 떠 있음").font(font(20.0, true)).color(theme::WARN));
                    ui.label(RichText::new("real.launch.xml 로 로봇을 켜면 같이 뜸").font(font(15.0, false)));
                    return;
                }
                ui.label(RichText::new("리모컨이 오토면 불을 보는 순간 로봇이 스스로 다가가 쏩니다.").font(font(15.0, true)).color(theme::WARN));
                ui.label(RichText::new("충전선을 빼고, 사람이 비켜났는지 확인하세요. 이미 쏜 불도 새로 봅니다.").font(font(15.0, false)));
                if !aim {
                    ui.label(RichText::new("조준 노드가 안 떠 있음 (aim:=false) — 불을 보고 멈추기만 하고 쏘지는 못함").font(font(15.0, true)).color(theme::WARN));
                }
                ui.add_space(6.0);
                go = big(ui, "▶ 불 대응 켜기", Some(theme::OK), m.pending.is_none()).tap(ui);
            });
        if go {
            let _ = self.tx.send(Cmd::MissionSet(true));
        }
        self.mission_ask = open && !go && !m.on();
    }
}

// ---------------------------------------------------------------- 불이 왜 감지되지 않는지

impl App {
    fn fire_view(&self) -> (FireView, Option<(Instant, FireView)>) {
        let now = Instant::now();
        let c = &self.cfg.panels.fire;
        let mut sc = self.scene.lock().unwrap();
        // 카메라: YOLO 결과 영상이나 대신 보는 원본이 오고 있나
        let recent = |t: Instant| now.duration_since(t).as_secs_f32() <= c.stale_s;
        let camera = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Image && !d.fallback_topic.is_empty()).is_some_and(|i| {
            matches!(&sc.data[i], Data::Image(Some(m)) if recent(m.recv)) || sc.cam.get(&i).and_then(|c| c.image.as_ref()).is_some_and(|m| recent(m.recv))
        });
        let on_map = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Objects).is_some_and(|i| matches!(&sc.data[i], Data::Objects(o) if o.objects.iter().any(|e| e.class == c.class)));
        let v = sc.fire.view(camera, on_map, c, now);
        (v, sc.fire.last())
    }

    /// 단추 하나 (단계 띠 앞): 막힌 곳이 있으면 주황과 짧은 까닭, 아니면 회색. 누르면 자세한 창
    fn fire_button(&mut self, ui: &mut egui::Ui) {
        let (v, _) = self.fire_view();
        let (short, ..) = v.text();
        let (text, fg, bg) = if v.warn() { (format!("⚠ 불 감지 안 됨: {short}"), Color32::WHITE, theme::WARN) } else { (format!("🔥 {short}"), theme::INK, theme::CARD) };
        let mut b = egui::Button::new(RichText::new(text).font(font(15.0, true)).color(fg)).fill(bg).min_size(egui::vec2(0.0, touch::cfg().small_h));
        if self.fire_open {
            b = b.stroke(Stroke::new(2.0, theme::ROBOT));
        }
        if ui.add(b).tap(ui) {
            self.fire_open = !self.fire_open;
        }
        ui.add_space(8.0);
        // 토픽이 다 끊겨도 "안 들어옴" 으로 바뀌게
        ui.ctx().request_repaint_after(std::time::Duration::from_secs(1));
    }

    fn fire_window(&mut self, ctx: &egui::Context) {
        if !self.fire_open {
            return;
        }
        let (v, last) = self.fire_view();
        egui::Window::new(RichText::new("불 감지").font(font(18.0, true)))
            .id(egui::Id::new("fire_window"))
            .open(&mut self.fire_open)
            .collapsible(false)
            .resizable(false)
            .default_pos(egui::pos2(ctx.screen_rect().center().x - 230.0, 130.0))
            .show(ctx, |ui| {
                ui.set_width(460.0);
                let (short, why, todo) = v.text();
                ui.label(RichText::new(short).font(font(20.0, true)).color(if v.warn() { theme::WARN } else { theme::INK }));
                ui.label(RichText::new(why).font(font(15.0, false)));
                if !todo.is_empty() {
                    ui.label(RichText::new(format!("할 일: {todo}")).font(font(15.0, true)));
                }
                if let Some((t, l)) = last.filter(|(_, l)| std::mem::discriminant(l) != std::mem::discriminant(&v)) {
                    ui.separator();
                    let (_, why, _) = l.text();
                    ui.label(RichText::new(format!("{:.0}초 전: {why}", t.elapsed().as_secs_f32())).font(font(13.0, false)).color(theme::MUTED));
                }
            });
    }
}

enum Flow {
    Mission(String),
    Chain(Vec<String>, usize),
}

// ---------------------------------------------------------------- 왼쪽 영상·센서

impl App {
    fn texture(&mut self, ctx: &egui::Context, key: &str, img: &ImageData) -> egui::TextureId {
        let need = self.img_tex.get(key).map(|t| t.1 != img.version).unwrap_or(true);
        if need {
            let ci = egui::ColorImage::from_rgba_unmultiplied([img.w, img.h], &img.rgba);
            let opt = if img.w < 128 { TextureOptions::NEAREST } else { TextureOptions::LINEAR };
            match self.img_tex.get_mut(key) {
                Some((t, v)) => {
                    t.set(ci, opt);
                    *v = img.version;
                }
                None => {
                    let t = ctx.load_texture(key.to_string(), ci, opt);
                    self.img_tex.insert(key.to_string(), (t, img.version));
                }
            }
        }
        self.img_tex[key].0.id()
    }

    fn left_panel(&mut self, ui: &mut egui::Ui) {
        // 작은 화면(1366×768)에서 아래가 잘리지 않게 세로로 굴림
        let h = ui.available_height();
        touch::scroll(ui, "left", h, |ui| self.left_panel_inner(ui));
    }

    /// 불을 찾아 119 에 알렸으면 화면 가운데 카드 (2026-12-16 사용자 결정) — '확인'으로 닫고, 새 신고가 오면 다시 뜸
    fn call119_card(&mut self, ctx: &egui::Context) {
        let Some((at, text)) = self.scene.lock().unwrap().mission.call119.clone() else { return };
        if self.call119_ack == Some(at) {
            return;
        }
        egui::Area::new(egui::Id::new("call119"))
            .order(egui::Order::Foreground)
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
            .show(ctx, |ui| {
                egui::Frame::none()
                    .fill(theme::FIRE)
                    .rounding(16.0)
                    .inner_margin(egui::Margin::same(28.0))
                    .shadow(egui::epaint::Shadow { offset: egui::vec2(0.0, 6.0), blur: 24.0, spread: 0.0, color: Color32::from_black_alpha(90) })
                    .show(ui, |ui| {
                        ui.set_min_width(420.0);
                        ui.vertical_centered(|ui| {
                            ui.label(RichText::new("🚒 소방당국(119)에 연락함").font(font(28.0, true)).color(Color32::WHITE));
                            ui.add_space(8.0);
                            ui.label(RichText::new(&text).font(font(16.0, false)).color(Color32::WHITE));
                            let ago = at.elapsed().as_secs();
                            ui.label(RichText::new(format!("{} 분 {} 초 전", ago / 60, ago % 60)).font(font(13.0, false)).color(Color32::WHITE));
                            ui.add_space(14.0);
                            if ui.add(egui::Button::new(RichText::new("확인").font(font(18.0, true)).color(theme::FIRE)).fill(Color32::WHITE).min_size(egui::vec2(200.0, touch::cfg().button_h))).tap(ui) {
                                self.call119_ack = Some(at);
                            }
                        });
                    });
            });
        ctx.request_repaint_after(std::time::Duration::from_secs(1));
    }

    fn left_panel_inner(&mut self, ui: &mut egui::Ui) {
        ui.set_max_width(ui.available_width());
        // 칸(card) 안 너비 = 칸 밖 너비 − 안 여백 12 × 2 (egui Frame 은 안 너비를 스스로 줄이지 않음)
        let cw = ui.available_width() - 24.0;
        // 1) 카메라 + YOLO (가장 큰 영상)
        let cam = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Image && !d.fallback_topic.is_empty());
        theme::card().show(ui, |ui| {
            let iw = cw;
            ui.set_max_width(iw);
            ui.set_width(iw);
            ui.label(RichText::new("카메라").font(font(18.0, true)));
            let Some(i) = cam else { return };
            let (main, fb, depths) = {
                let sc = self.scene.lock().unwrap();
                let after = self.cfg.displays[i].fallback_after_s;
                // 분할 마스크 깊이로 잰 거리 (1 s 안에 온 것만)
                let depths = sc.cam.get(&i).filter(|c| c.depths_recv.is_some_and(|t| t.elapsed().as_secs_f32() < 1.0)).map(|c| c.depths.clone()).unwrap_or_default();
                let main = match &sc.data[i] {
                    Data::Image(Some(img)) if img.recv.elapsed().as_secs_f32() < after => Some((img.w, img.h, img.version, img.rgba.clone(), img.orig_w, img.orig_h)),
                    _ => None,
                };
                // 대신 볼 영상은 결과 영상이 없을 때만 꺼낸다 (장마다 안 쓸 영상·분할을 베끼지 않게)
                let fb = if main.is_some() {
                    None
                } else {
                    // 원본도 끊겼으면(연기 모드에서 카메라를 끔 등) 마지막 장을 남기지 않고 '카메라 없음'
                    let stale = self.cfg.panels.sensors.stale_s;
                    sc.cam.get(&i).and_then(|c| {
                        c.image
                            .as_ref()
                            .filter(|img| img.recv.elapsed().as_secs_f64() < stale)
                            .map(|img| (img.w, img.h, img.version, img.rgba.clone(), img.orig_w, img.orig_h, c.dets.clone(), c.dets_recv, c.mask.clone()))
                    })
                };
                (main, fb, depths)
            };
            let avail = ui.available_width();
            if let Some((iw, ih, ver, rgba, ow, oh)) = main {
                let id = self.texture(ui.ctx(), "cam_main", &ImageData { w: iw, h: ih, rgba, version: ver, encoding: String::new(), orig_w: ow, orig_h: oh, hot: None, recv: Instant::now() });
                let resp = ui.image((id, egui::vec2(avail, avail * ih as f32 / iw as f32)));
                draw_depths(ui, resp.rect, ow, oh, &depths);
                ui.label(RichText::new("YOLO 결과 영상").font(font(12.0, false)).color(theme::MUTED));
            } else if let Some((iw, ih, ver, rgba, ow, oh, dets, dets_recv, mask)) = fb {
                let id = self.texture(ui.ctx(), "cam_fb", &ImageData { w: iw, h: ih, rgba, version: ver, encoding: String::new(), orig_w: ow, orig_h: oh, hot: None, recv: Instant::now() });
                let size = egui::vec2(avail, avail * ih as f32 / iw as f32);
                let resp = ui.image((id, size));
                let r = resp.rect;
                let fresh = dets_recv.map(|t| t.elapsed().as_secs_f32() < 1.0).unwrap_or(false);
                if fresh {
                    // 분할 겹침: 물체 번호 k → 그 탐지의 클래스 색, 반투명
                    if let Some((mw, mh, px, mv)) = mask {
                        let mut rgba = vec![0u8; mw * mh * 4];
                        for (k, v) in px.iter().enumerate() {
                            if *v > 0 {
                                if let Some(d) = dets.get(*v as usize - 1) {
                                    let c = class_color(&d.class);
                                    rgba[k * 4..k * 4 + 4].copy_from_slice(&[c.r(), c.g(), c.b(), 110]);
                                }
                            }
                        }
                        let mid = self.texture(ui.ctx(), "cam_mask", &ImageData { w: mw, h: mh, rgba, version: mv, encoding: String::new(), orig_w: mw, orig_h: mh, hot: None, recv: Instant::now() });
                        ui.painter().image(mid, r, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
                    }
                    let (sx, sy) = (r.width() / ow.max(1) as f32, r.height() / oh.max(1) as f32);
                    for d in &dets {
                        let c = class_color(&d.class);
                        let b = Rect::from_center_size(
                            Pos2::new(r.left() + d.cx as f32 * sx, r.top() + d.cy as f32 * sy),
                            egui::vec2(d.w as f32 * sx, d.h as f32 * sy),
                        );
                        ui.painter().rect_stroke(b, 4.0, Stroke::new(2.0, c));
                        let t = format!("{} {:.0}%", theme::class_ko(&d.class), d.score * 100.0);
                        let g = ui.painter().layout_no_wrap(t, font(12.0, true), Color32::WHITE);
                        let lr = Rect::from_min_size(b.left_top() - egui::vec2(0.0, g.size().y + 4.0), g.size() + egui::vec2(8.0, 4.0));
                        ui.painter().rect_filled(lr, 4.0, c);
                        ui.painter().galley(lr.min + egui::vec2(4.0, 2.0), g, Color32::WHITE);
                    }
                }
                draw_depths(ui, r, ow, oh, &depths);
                ui.label(RichText::new(if fresh { "카메라 + 탐지 겹침" } else { "카메라 (탐지 없음)" }).font(font(12.0, false)).color(theme::MUTED));
            } else {
                let h = (avail * 0.5).max(120.0);
                let (r, _) = ui.allocate_exact_size(egui::vec2(avail, h), egui::Sense::hover());
                ui.painter().rect_filled(r, 8.0, Color32::from_gray(40));
                ui.painter().text(r.center(), egui::Align2::CENTER_CENTER, "📷 카메라 없음", font(26.0, true), Color32::WHITE);
                ui.label(RichText::new("영상이 안 옴 — 연기 모드면 카메라를 꺼 둠, 아니면 카메라·인식(perception)이 떠 있는지 보세요").font(font(12.0, false)).color(theme::MUTED));
            }
        });
        ui.add_space(10.0);
        // 2) 열화상 | 레이더 나란히 (굴리지 않아도 둘 다 보이게). 칸이 좁으면 위아래로
        let full = ui.available_width();
        if full >= 400.0 {
            let tw = ((full - 10.0) * 0.42).floor();
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                ui.allocate_ui_with_layout(egui::vec2(tw, 0.0), egui::Layout::top_down(egui::Align::Min), |ui| self.thermal_card(ui, tw - 24.0));
                let rw = full - 10.0 - tw;
                ui.allocate_ui_with_layout(egui::vec2(rw, 0.0), egui::Layout::top_down(egui::Align::Min), |ui| self.radar_card(ui, rw - 24.0));
            });
        } else {
            self.radar_card(ui, cw);
            ui.add_space(10.0);
            self.thermal_card(ui, cw);
        }
        ui.add_space(10.0);
        // 3) 센서 값 (초음파 좌·우, 레이더) — 숫자는 여기 한 곳
        theme::card().show(ui, |ui| {
            let iw = cw;
            ui.set_max_width(iw);
            ui.set_width(iw);
            ui.label(RichText::new("가까운 장애물").font(font(18.0, true)));
            let rows = self.sensor_rows();
            let all_missing = !rows.is_empty() && rows.iter().all(|r| r.1 == "안 옴");
            egui::Grid::new("sensors").num_columns(2).spacing(egui::vec2(16.0, 6.0)).show(ui, |ui| {
                for (label, value, col) in rows {
                    ui.label(RichText::new(label).font(font(14.0, false)).color(theme::MUTED));
                    ui.label(RichText::new(value).font(font(18.0, true)).color(col));
                    ui.end_row();
                }
            });
            if all_missing {
                let why = esp32_hint(&self.scene.lock().unwrap().launcher.lever_state, "초음파·레이더");
                ui.label(RichText::new(why).font(font(12.0, false)).color(theme::MUTED));
            }
            if let Some((t, true)) = self.people_sensor() {
                ui.add_space(4.0);
                ui.label(RichText::new(t).font(font(14.0, true)).color(theme::WARN));
            }
        });
    }

    /// 열화상 칸 (cw = 칸 안 너비)
    fn thermal_card(&mut self, ui: &mut egui::Ui, cw: f32) {
        let th = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Image && d.colormap == "heat");
        let tmax = self.display_of(DisplayKind::Temperature, "").and_then(|i| match &self.scene.lock().unwrap().data[i] {
            Data::Value(v) => Some(*v),
            _ => None,
        });
        theme::card().show(ui, |ui| {
            let iw = cw;
            ui.set_max_width(iw);
            ui.set_width(iw);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("열화상").font(font(18.0, true)));
                if let Some(t) = tmax {
                    let c = if t > 60.0 { theme::FIRE } else { theme::INK };
                    ui.label(RichText::new(format!("최고 {t:.1} °C")).font(font(18.0, true)).color(c));
                }
            });
            let Some(i) = th else { return };
            let img = {
                let sc = self.scene.lock().unwrap();
                match &sc.data[i] {
                    Data::Image(Some(img)) => Some((img.w, img.h, img.version, img.rgba.clone(), img.orig_w, img.orig_h, img.hot)),
                    _ => None,
                }
            };
            let (mn, mx) = (self.cfg.displays[i].min_value, self.cfg.displays[i].max_value);
            if let Some((iw, ih, ver, rgba, ow, oh, hot)) = img {
                let id = self.texture(ui.ctx(), "thermal", &ImageData { w: iw, h: ih, rgba, version: ver, encoding: String::new(), orig_w: ow, orig_h: oh, hot, recv: Instant::now() });
                let avail = cw.min(260.0);
                let resp = ui.image((id, egui::vec2(avail, avail * ih as f32 / iw as f32)));
                if let Some([hx, hy, hv]) = hot {
                    let r = resp.rect;
                    let p = Pos2::new(r.left() + (hx + 0.5) * r.width() / ow as f32, r.top() + (hy + 0.5) * r.height() / oh as f32);
                    ui.painter().circle_stroke(p, 7.0, Stroke::new(2.0, Color32::WHITE));
                    ui.painter().circle_stroke(p, 9.0, Stroke::new(1.0, theme::INK));
                    // 오른쪽 끝이면 글을 왼쪽에 (영상 밖으로 안 나가게)
                    let (off, al) = if p.x > r.right() - 40.0 { (egui::vec2(-11.0, -11.0), egui::Align2::RIGHT_BOTTOM) } else { (egui::vec2(11.0, -11.0), egui::Align2::LEFT_BOTTOM) };
                    ui.painter().text(p + off, al, format!("{hv:.0}°"), font(12.0, true), Color32::WHITE);
                }
                let (bar, _) = ui.allocate_exact_size(egui::vec2(avail, 8.0), Sense::hover());
                theme::heat_bar(ui.painter(), bar);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("{mn:.0} °C")).font(font(12.0, false)).color(theme::MUTED));
                    ui.add_space(avail - 70.0);
                    ui.label(RichText::new(format!("{mx:.0} °C")).font(font(12.0, false)).color(theme::MUTED));
                });
            } else {
                let why = esp32_hint(&self.scene.lock().unwrap().launcher.lever_state, "열화상");
                ui.label(RichText::new(format!("열화상이 안 옴 — {why}")).color(theme::MUTED));
            }
        });
    }

    /// 레이더 화면: 로봇을 아래 가운데, 앞을 위로 둔 부채꼴(시야 fov_deg · view_m)에 표적을 점과 거리로. 안 오거나 끊기면 빈 부채꼴과 까닭
    fn radar_card(&mut self, ui: &mut egui::Ui, cw: f32) {
        let Some(i) = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::PoseArray && d.fov_deg > 0.0) else { return };
        let (half, view, rgb) = {
            let d = &self.cfg.displays[i];
            ((d.fov_deg as f64 / 2.0).to_radians(), d.view_m as f64, d.color.unwrap_or([130, 60, 190]))
        };
        // 표적 (앞, 왼쪽) m. None = 안 옴·끊김 (옛 점을 지금 사람처럼 남기지 않음)
        let (age, targets, why) = {
            let sc = self.scene.lock().unwrap();
            let age = sc.status[i].last.map(|t| t.elapsed().as_secs_f64());
            let live = age.is_some_and(|a| a <= self.cfg.panels.sensors.stale_s);
            let targets = match &sc.data[i] {
                Data::PoseArray(p) if live => Some(p.poses.iter().map(|q| [q.t[0], q.t[1]]).collect::<Vec<_>>()),
                _ => None,
            };
            (age, targets, esp32_hint(&sc.launcher.lever_state, "레이더"))
        };
        theme::card().show(ui, |ui| {
            ui.set_max_width(cw);
            ui.set_width(cw);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("레이더").font(font(18.0, true)));
                let (t, c) = match (&targets, age) {
                    (Some(v), _) if v.is_empty() => ("표적 없음".to_string(), theme::MUTED),
                    (Some(v), _) => (format!("표적 {} 개", v.len()), theme::INK),
                    (None, Some(_)) => ("끊김".to_string(), theme::FIRE),
                    (None, None) => ("안 옴".to_string(), theme::MUTED),
                };
                ui.label(RichText::new(t).font(font(18.0, true)).color(c));
            });
            radar_view(ui, cw, half, view, Color32::from_rgb(rgb[0], rgb[1], rgb[2]), targets.as_deref());
            let (t, c) = if targets.is_some() { (format!("위 = 로봇 앞 · 테두리 {view:.0} m"), theme::MUTED) } else { (why, theme::WARN) };
            ui.label(RichText::new(t).font(font(12.0, false)).color(c));
        });
    }

    /// 연기 속 수색이 사람을 무엇으로 찾는지 한 줄과, 눈에 띄게 알릴 일인지. 수색 노드 소식이 없으면 None
    fn people_sensor(&self) -> Option<(&'static str, bool)> {
        let pc = &self.cfg.panels.smoke;
        let sc = self.scene.lock().unwrap();
        let (t, s) = sc.smoke.people_sensor.as_ref()?;
        if t.elapsed().as_secs_f64() > pc.people_sensor_stale_s {
            return None;
        }
        people_sensor_ko(s)
    }

    /// 초음파·레이더 값 (1 s 끊김, 0.6 m 보다 가까우면 주황 — config sensors)
    fn sensor_rows(&self) -> Vec<(String, String, Color32)> {
        let sc = self.scene.lock().unwrap();
        let near = self.cfg.panels.sensors.near_m;
        let stale = self.cfg.panels.sensors.stale_s as f32;
        let mut out = Vec::new();
        for (i, d) in self.cfg.displays.iter().enumerate() {
            if d.label.is_empty() || !self.effective(i) || d.kind == DisplayKind::Temperature {
                continue;
            }
            let age = sc.status[i].last.map(|t| t.elapsed().as_secs_f32());
            let (txt, col) = match age {
                None => ("안 옴".to_string(), theme::MUTED),
                Some(a) if a > stale => ("끊김".to_string(), theme::FIRE),
                _ => match &sc.data[i] {
                    Data::Range(r) if !r.range.is_finite() => ("멀리 없음".to_string(), theme::MUTED),
                    Data::Range(r) if (r.range as f64) < near => (format!("{:.2} m  가까움", r.range), theme::WARN),
                    Data::Range(r) => (format!("{:.2} m", r.range), theme::INK),
                    Data::PoseArray(p) => {
                        let near = p.poses.iter().map(|q| q.t[0].hypot(q.t[1])).fold(f64::INFINITY, f64::min);
                        let far = if near.is_finite() { format!(" · 가까운 것 {near:.1} m") } else { String::new() };
                        (format!("사람·물체 {} 개{far}", p.poses.len()), theme::INK)
                    }
                    _ => ("—".to_string(), theme::MUTED),
                },
            };
            out.push((d.label.clone(), txt, col));
        }
        out
    }
}

/// 레이더 표적을 화면 자리로: 센서 = o, 앞(x) = 위, 왼쪽(y) = 왼쪽. 테두리(view) 밖이면 같은 방향 테두리에 두고 true
pub(crate) fn radar_point(o: Pos2, k: f32, view: f64, p: [f64; 2]) -> (Pos2, bool) {
    let d = p[0].hypot(p[1]);
    let s = if d > view { view / d } else { 1.0 };
    (Pos2::new(o.x - (p[1] * s) as f32 * k, o.y - (p[0] * s) as f32 * k), d > view)
}

/// 레이더 부채꼴 그림. targets None = 신호 없음 (회색 빈 부채꼴)
fn radar_view(ui: &mut egui::Ui, w: f32, half: f64, view: f64, col: Color32, targets: Option<&[[f64; 2]]>) {
    let pad = 12.0; // 테두리에 걸친 점이 안 잘리게
    let k = (w - 2.0 * pad) / (2.0 * view * half.min(std::f64::consts::FRAC_PI_2).sin()) as f32;
    let (r, _) = ui.allocate_exact_size(egui::vec2(w, view as f32 * k + 2.0 * pad), Sense::hover());
    let p = ui.painter().with_clip_rect(r.intersect(ui.clip_rect()));
    let o = Pos2::new(r.center().x, r.bottom() - pad);
    let col = if targets.is_some() { col } else { theme::MUTED };
    let arc = |d: f64| -> Vec<Pos2> {
        (0..=32).map(|n| { let a = -half + 2.0 * half * n as f64 / 32.0; radar_point(o, k, f64::INFINITY, [d * a.cos(), d * a.sin()]).0 }).collect()
    };
    // 부채꼴은 전체 각이 180° 이하일 때만 볼록 — 조각 삼각형으로 채워 각에 상관없게
    let rim = arc(view);
    let mut mesh = egui::Mesh::default();
    mesh.colored_vertex(o, col.gamma_multiply(0.12));
    for q in &rim {
        mesh.colored_vertex(*q, col.gamma_multiply(0.12));
    }
    for n in 1..rim.len() as u32 {
        mesh.add_triangle(0, n, n + 1);
    }
    p.add(egui::Shape::mesh(mesh));
    let mut edge = vec![o];
    edge.extend(&rim);
    edge.push(o);
    p.add(egui::Shape::line(edge, Stroke::new(1.5, col.gamma_multiply(0.7))));
    // 1 m 마다 눈금
    let mut m = 1.0;
    while m < view - 0.01 {
        p.add(egui::Shape::line(arc(m), Stroke::new(1.0, col.gamma_multiply(0.35))));
        p.text(Pos2::new(o.x + 3.0, o.y - m as f32 * k), egui::Align2::LEFT_BOTTOM, format!("{m:.0} m"), font(12.0, false), theme::MUTED);
        m += 1.0;
    }
    // 로봇 (지도와 같은 노랑 화살)
    p.add(egui::Shape::convex_polygon(
        vec![o + egui::vec2(0.0, -10.0), o + egui::vec2(8.0, 8.0), o + egui::vec2(-8.0, 8.0)],
        theme::ROBOT,
        Stroke::new(1.5, theme::INK),
    ));
    let Some(ts) = targets else {
        p.text(Pos2::new(o.x, o.y - view as f32 * k * 0.5), egui::Align2::CENTER_CENTER, "신호 없음", font(18.0, true), theme::MUTED);
        return;
    };
    // 먼 것부터 — 가까운 표적의 이름표가 위에
    let mut ts: Vec<[f64; 2]> = ts.to_vec();
    ts.sort_by(|a, b| b[0].hypot(b[1]).total_cmp(&a[0].hypot(a[1])));
    for t in ts {
        let (at, out) = radar_point(o, k, view, t);
        // 테두리 밖(수색이 안 세는 거리)은 속 빈 점
        if out {
            p.circle(at, 6.0, Color32::WHITE, Stroke::new(2.0, col.gamma_multiply(0.7)));
        } else {
            p.circle(at, 8.0, col, Stroke::new(2.0, Color32::WHITE));
        }
        let g = p.layout_no_wrap(format!("{:.1} m", t[0].hypot(t[1])), font(12.0, true), if out { col } else { Color32::WHITE });
        let size = g.size() + egui::vec2(8.0, 2.0);
        // 오른쪽에 자리가 없으면 왼쪽에, 위아래로도 그림 안에
        let x = if at.x + 11.0 + size.x > r.right() { at.x - 11.0 - size.x } else { at.x + 11.0 };
        let y = (at.y - 0.5 * size.y).clamp(r.top(), r.bottom() - size.y);
        let lr = Rect::from_min_size(Pos2::new(x, y), size);
        p.rect_filled(lr, 5.0, if out { Color32::WHITE } else { col });
        p.galley(lr.min + egui::vec2(4.0, 1.0), g, Color32::WHITE);
    }
}

/// ESP32 센서가 안 올 때 까닭 한 줄 — 다리가 내는 발사대 상태(/launcher/state, latched)로 다리가 떠 있는지·포트가 열렸는지 가림
fn esp32_hint(lever_state: &str, what: &str) -> String {
    match lever_state {
        "" => "ESP32 다리 노드 소식 없음 (실물은 real.launch.xml 이 띄움 — esp32:=false 였거나 다리가 죽음, 로그 확인)".into(),
        "disconnected" => "ESP32 와 연결 안 됨 — USB·포트(/dev/esp32 udev)·펌웨어 확인 (다리는 떠서 1 초마다 다시 엶)".into(),
        _ => format!("ESP32 는 연결됨, {what} 줄이 안 옴 — 그 센서 배선 확인 (/diagnostics esp32_bridge)"),
    }
}

/// 연기 속 수색의 사람 찾는 센서(/smoke_search/people_sensor) → 안내 글, 눈에 띄게 알릴지 (limo_fire_navigation README "연기 속 수색")
fn people_sensor_ko(s: &str) -> Option<(&'static str, bool)> {
    match s {
        "radar" => Some(("사람 찾기: 레이더", false)),
        "thermal" => Some(("레이더가 안 들어옴 — 레이더 대신 열화상으로 사람을 찾습니다", true)),
        "thermal_only" => Some(("사람 찾기: 열화상 (레이더는 설정에서 끔)", false)),
        "none" => Some(("레이더·열화상이 둘 다 안 들어옴 — 사람을 못 찾습니다", true)),
        _ => None,
    }
}

/// 발사대(ESP32 다리 /launcher/state) 짧은 영문 상태 → 한국어
fn lever_ko(s: &str) -> String {
    match s {
        "disconnected" => "연결 안 됨".into(),
        "off" => "레버 꺼짐".into(),
        "ready" => "준비".into(),
        "fault" | "error" => "고장 — 발사대 터미널 x 로 풂".into(),
        other => other.into(),
    }
}

/// 조준 노드(/launcher/approach_aim/state) 상태 → 한국어 (limo_fire_hardware README 표)
fn aim_ko(s: &str) -> String {
    match s {
        "idle" => "대기",
        "planning" => "자리 찾는 중",
        "approaching" => "다가가는 중",
        "wait_stop" => "멈추기 기다림",
        "reacquiring" | "aligning" | "yaw_aligning" | "distance_trim" => "맞추는 중",
        "wait_shot" => "발사 기다림",
        "preview_ready" => "미리보기 끝",
        "aim_ready" => "조준 완료",
        "shot_done" => "발사함",
        "shot_rejected" => "발사 거절됨",
        "shot_unconfirmed" => "발사 확인 못 함",
        "failed" => "실패",
        "cancelled" => "취소됨",
        "stop_unconfirmed" => "정지 확인 못 함 — 로봇을 직접 보세요",
        other => other,
    }
    .into()
}

/// 분할 마스크 깊이로 잰 거리를 상자 아래 가운데에 글로 (영상 칸 r, 원래 영상 크기 ow × oh px)
fn draw_depths(ui: &egui::Ui, r: Rect, ow: usize, oh: usize, depths: &[(Det2, f64, i8)]) {
    let (sx, sy) = (r.width() / ow.max(1) as f32, r.height() / oh.max(1) as f32);
    for (d, z, src) in depths {
        // 진짜 불(flame): 불꽃 깊이가 비어 다른 곳으로 잰 거리는 어디서 쟀는지 붙임
        let how = match *src { 1 => " (밑동)", 2 => " (바닥)", _ => "" };
        let c = class_color(&d.class);
        let g = ui.painter().layout_no_wrap(format!("{} {z:.2} m{how}", theme::class_ko(&d.class)), font(13.0, true), Color32::WHITE);
        let bottom = Pos2::new(r.left() + d.cx as f32 * sx, r.top() + (d.cy + d.h / 2.0) as f32 * sy);
        let size = g.size() + egui::vec2(10.0, 6.0);
        // 영상 칸 안에 들게 (상자가 아래 끝에 닿으면 상자 안쪽으로)
        let top = (bottom.y + 2.0).min(r.bottom() - size.y);
        let left = (bottom.x - size.x / 2.0).clamp(r.left(), (r.right() - size.x).max(r.left()));
        let lr = Rect::from_min_size(Pos2::new(left, top), size);
        ui.painter().rect_filled(lr, 4.0, Color32::from_black_alpha(190));
        ui.painter().rect_stroke(lr, 4.0, Stroke::new(1.5, c));
        ui.painter().galley(lr.min + egui::vec2(5.0, 3.0), g, Color32::WHITE);
    }
}

pub(crate) fn class_color(class: &str) -> Color32 {
    match class {
        "fire" => theme::FIRE,
        "fire_extinguisher" => theme::EXTINGUISHER,
        "exit_sign" => theme::OK,
        "person" => theme::PATH,
        "smoke" => theme::QUIET,
        _ => theme::MUTED,
    }
}

// ---------------------------------------------------------------- 오른쪽 모드 조작·물체 목록

impl App {
    fn right_panel(&mut self, ui: &mut egui::Ui) {
        ui.set_max_width(ui.available_width());
        // 작은 화면에서 아래가 잘리지 않게 세로로 굴림 (터치: 끌어 굴리기 없이 막대·▲▼ 로)
        let h = ui.available_height();
        self.right_h = h;
        touch::scroll(ui, "right", h, |ui| self.right_panel_inner(ui));
    }

    fn right_panel_inner(&mut self, ui: &mut egui::Ui) {
        ui.set_max_width(ui.available_width());
        self.right_top = ui.min_rect().top();
        // 칸(card) 안 너비 = 칸 밖 너비 − 안 여백 12 × 2 (egui Frame 은 안 너비를 스스로 줄이지 않음)
        // 오른쪽 칸: egui 가 칸 여백(12 × 2)을 정한 너비 밖에 더해 화면 오른쪽으로 24 px 넘침 → 그만큼 더 줄임
        let cw = ui.available_width() - 48.0;
        theme::card().show(ui, |ui| {
            let iw = cw;
            ui.set_max_width(iw);
            ui.set_width(iw);
            match self.mode {
                Mode::Patrol => self.patrol_panel(ui),
                Mode::Explore => self.explore_panel(ui),
                Mode::Launcher => self.launcher_panel(ui),
                Mode::Smoke => self.smoke_panel(ui),
            }
        });
        ui.add_space(10.0);
        theme::card().show(ui, |ui| {
            let iw = cw;
            ui.set_max_width(iw);
            ui.set_width(iw);
            self.objects_panel(ui);
        });
        if let Some((t, at)) = &self.toast {
            if at.elapsed().as_secs_f32() < 6.0 {
                ui.add_space(8.0);
                ui.label(RichText::new(t.clone()).font(font(12.0, false)).color(theme::MUTED));
            }
        }
    }

    fn title(ui: &mut egui::Ui, t: &str) {
        ui.label(RichText::new(t).font(font(18.0, true)));
    }

    fn missing(ui: &mut egui::Ui, t: &str) {
        ui.label(RichText::new(t).color(theme::WARN));
    }

    fn explore_panel(&mut self, ui: &mut egui::Ui) {
        let e = self.scene.lock().unwrap().explore.clone();
        Self::title(ui, "프론티어 탐사");
        if !e.ready {
            Self::missing(ui, "프론티어 탐사 노드가 안 떠 있음 — real.launch.xml 이 띄움 (explore:=false 였나?)");
            return;
        }
        let on = e.running();
        let line = match e.state.as_str() {
            "running" => "로봇이 새 곳을 찾아 다니는 중",
            "done" => "다 돌았음 — 다시 누르면 남은 곳만 (없으면 바로 끝)",
            "paused" => "멈춤 — 리모컨이 오토가 아니거나 닿음",
            "navigating" if e.goal_status.starts_with("가는 중") => "찾은 물체로 가는 중 — 누르면 탐사로 바꿈",
            "navigating" => "주행 목표로 가는 중 — 누르면 탐사로 바꿈",
            _ => "서 있음",
        };
        ui.label(line).on_hover_text(if e.status.is_empty() { "-".into() } else { e.status.clone() });
        if !e.error.is_empty() {
            ui.label(RichText::new(&e.error).color(theme::WARN));
        }
        ui.add_space(6.0);
        let (t, fill) = if on { ("■ 프론티어 탐사 멈춤", theme::MUTED) } else { ("▶ 프론티어 탐사 시작", theme::OK) };
        if big(ui, t, Some(fill), e.pending.is_none()).tap(ui) {
            let _ = self.tx.send(Cmd::ExploreToggle);
        }
        self.map_freeze_ui(ui);
    }

    /// 💾 지도 저장 (탐사·발사 칸): 지도 만들기를 멈추고 얼려 저장 → 로봇을 옮긴 뒤 연기 모드를 켜면 이 지도로 (2026-12-16 사용자 결정)
    fn map_freeze_ui(&mut self, ui: &mut egui::Ui) {
        let s = self.scene.lock().unwrap().smoke.clone();
        if !s.freeze_ready || s.active {
            return;   // 지도 만들기(slam) 가 아니거나 연기 모드 중
        }
        ui.add_space(4.0);
        let busy = s.freezing.is_some();
        let t = if busy { "저장 중…" } else if s.frozen { "↺ 지도 만들기 다시" } else { "💾 지도 저장" };
        if small_btn(ui, t, !busy)
            .on_hover_text(if s.frozen { "저장한 지도를 버리고 지금 자리에서 지도 만들기를 이어 감" } else { "탐사를 멈추고 지금 지도를 얼려 파일로 저장 — 그 뒤 로봇을 옮기고 연기 모드를 켜면 이 지도로" })
            .tap(ui)
        {
            let _ = self.tx.send(Cmd::MapFreeze(!s.frozen));
        }
        if s.frozen {
            ui.label(RichText::new("지도 저장됨 — 로봇을 시작 자리에 두고 📌 2D Pose Estimate 로 그 자리를 찍은 뒤 💨 연기 모드").color(theme::OK));
        }
        if !s.freeze_msg.is_empty() {
            ui.label(RichText::new(&s.freeze_msg).font(font(12.0, false)).color(theme::MUTED));
        }
    }

    fn patrol_panel(&mut self, ui: &mut egui::Ui) {
        let p = self.scene.lock().unwrap().patrol.clone();
        Self::title(ui, "순찰");
        if !p.can_run() {
            Self::missing(ui, "순찰 노드가 안 떠 있음 — real.launch.xml 이 띄움 (click_patrol)");
        } else if !p.ready {
            ui.label(RichText::new("찍은 점을 Nav2 로 돎 (불 대응까지 하려면 위 불 대응 단추를 켬)").font(font(12.0, false)).color(theme::MUTED));
        }
        let on = p.on();
        let pts = if p.points < 0 { "순찰점을 받는 노드(click_patrol)가 없음".to_string() } else { format!("순찰점 {} 개", p.points) };
        ui.label(if on { format!("찍은 점을 차례로 도는 중  ({pts})") } else { pts });
        if !p.error.is_empty() {
            ui.label(RichText::new(&p.error).color(theme::WARN));
        }
        ui.add_space(6.0);
        let (t, fill) = if on { ("■ 순찰 멈춤", theme::MUTED) } else { ("▶ 순찰 시작", theme::OK) };
        let known = if p.ready { p.known } else { p.cp_start_ready };
        if big(ui, t, Some(fill), known && p.pending.is_none() && (on || p.points > 0)).on_disabled_hover_text("순찰점을 먼저 찍으세요").tap(ui) {
            let _ = self.tx.send(Cmd::PatrolToggle);
        }
        ui.add_space(4.0);
        let picking = self.action == MapAction::PatrolPoint;
        let pick = big(ui, if picking { "✔ 점 찍기 끝" } else { "📍 순찰점 찍기" }, if picking { Some(theme::ROBOT) } else { None }, p.cp_ready || picking)
            .on_disabled_hover_text("순찰점을 받는 노드(click_patrol)가 없음");
        if p.click_at.map(|t| t.elapsed().as_secs_f32() > 3.0).unwrap_or(false) {
            ui.label(RichText::new("찍은 점을 순찰 노드가 받지 않음 (click_patrol 확인)").color(theme::WARN));
        }
        if pick.tap(ui) {
            self.action = if picking { MapAction::None } else { MapAction::PatrolPoint };
        }
        ui.horizontal(|ui| {
            if small_btn(ui, "↩ 마지막 점 지우기", p.cp_ready && p.points > 0).tap(ui) {
                let _ = self.tx.send(Cmd::PatrolUndo);
            }
            if small_btn(ui, "🗑 모두 지우기", p.cp_ready && p.points > 0).tap(ui) {
                let _ = self.tx.send(Cmd::PatrolClear);
            }
        });
    }

    fn launcher_panel(&mut self, ui: &mut egui::Ui) {
        let l = self.scene.lock().unwrap().launcher.clone();
        Self::title(ui, "발사");
        self.map_freeze_ui(ui);
        let lever = if l.lever_state.is_empty() { format!("발사대 소식 없음 — {}", esp32_hint("", "")) } else { format!("발사대: {}", lever_ko(&l.lever_state)) };
        ui.label(lever).on_hover_text(if l.lever_status.is_empty() { "-".into() } else { l.lever_status.clone() });
        let aim = if l.aim_state.is_empty() { "조준 노드가 안 떠 있음 — real.launch.xml 이 띄움 (aim:=false 였나?)".to_string() } else { format!("조준: {}", aim_ko(&l.aim_state)) };
        ui.label(aim).on_hover_text(if l.aim_status.is_empty() { "-".into() } else { l.aim_status.clone() });
        if ["wait_shot", "shot_done", "shot_rejected", "shot_unconfirmed"].contains(&l.aim_state.as_str()) {
            ui.label(RichText::new("발사했을 수 있음 — 공을 다시 넣고 발사대 터미널에서 r").color(theme::WARN));
        }
        let msg = if l.error.is_empty() { l.message.clone() } else { l.error.clone() };
        if !msg.is_empty() {
            ui.label(RichText::new(msg).font(font(12.0, false)).color(theme::MUTED));
        }
        ui.add_space(4.0);
        Self::aim_checks(ui, &l);
        ui.add_space(6.0);
        let can = l.start_ready && l.pending.is_none();
        if big(ui, "🎯 조준 시작", Some(theme::ROBOT), can).on_disabled_hover_text("조준 노드가 없거나 답을 기다리는 중").on_hover_text("불 앞으로 다가가 좌우를 맞춤 (공은 쏘지 않음)").tap(ui) {
            let _ = self.tx.send(Cmd::AimStart);
        }
        ui.add_space(4.0);
        if big(ui, "■ 조준 취소", None, l.cancel_ready).tap(ui) {
            let _ = self.tx.send(Cmd::AimCancel);
        }
        ui.add_space(6.0);
        self.shot_log(ui, &l);
    }

    /// 쏘기 전 점검 불빛 + 거리·좌우 막대 (조준 노드 <aim>/metrics)
    fn aim_checks(ui: &mut egui::Ui, l: &crate::scene::LauncherState) {
        let Some((at, m)) = &l.metrics else {
            ui.label(RichText::new("점검 소식 없음 — 조준 노드가 새 판(~/metrics)인지 확인").color(theme::MUTED).font(font(12.0, false)));
            return;
        };
        if at.elapsed().as_secs_f32() > 1.5 {
            ui.label(RichText::new(format!("점검 소식 {:.0} s 끊김", at.elapsed().as_secs_f32())).color(theme::WARN));
            return;
        }
        let tgt = if m.target_id.is_empty() {
            "표적: 지도에 불 없음".to_string()
        } else {
            format!("표적 {} · 신뢰 {:.2} · {:.1} s 전", m.target_id, m.target_confidence, m.target_age_s)
        };
        let cm = if m.control_mode < 0 { "못 받음".to_string() } else { m.control_mode.to_string() };
        // (통과, 글, 안 될 때 할 일)
        let rows: Vec<(bool, String, &str)> = vec![
            (m.target_ok, tgt, "물체 지도에 불이 올라가게 — 한 번 카메라로 보면 됨"),
            (m.remote_auto_ok, format!("리모컨 오토 (control_mode {cm})"), "리모컨 SWB 를 위로"),
            (m.drive_mode_ok, "주행 모드 (제자리 회전)".into(), "/limo_status 차동·메카넘 + yaw_rate_drive_mode_verified"),
            (m.pose_ok, "지도 위치 (map → base_link)".into(), "지도·위치 추정이 늦음 — 로봇 부하 확인"),
            (m.odom_ok && m.stopped, "오도메트리 · 정지".into(), "차체가 멈춘 뒤 시작"),
            (m.costmap_ok, "장애물 지도 (global costmap)".into(), "Nav2 가 떠 있는지 확인"),
            (m.mount_ok, "발사대 TF (launcher_pivot)".into(), "로봇 모델(robot_state_publisher) 확인"),
            (m.launcher_ok, format!("발사대 {}", if m.launcher_state.is_empty() { "-" } else { m.launcher_state.as_str() }), "발사대 터미널에서 상태 확인(x 로 풂)"),
        ];
        for (ok, text, fix) in rows {
            ui.horizontal(|ui| {
                ui.label(RichText::new("●").color(if ok { theme::OK } else { theme::FIRE }));
                ui.label(RichText::new(text).font(font(12.0, false)));
            });
            if !ok {
                ui.label(RichText::new(format!("   → {fix}")).font(font(12.0, false)).color(theme::FIRE));
            }
        }
        let flags = format!(
            "움직임 {} · 자동 발사 {} · 장착값 {} · 이동 한도 {:.2} m · 보정 {:+.4}°",
            if m.motion_enabled { "켜짐" } else { "꺼짐" },
            if m.auto_fire_enabled { "켜짐" } else { "꺼짐" },
            if m.mount_calibrated { "확인" } else { "임시" },
            m.max_travel_m,
            m.aim_yaw_bias_deg
        );
        ui.label(RichText::new(flags).font(font(12.0, false)).color(theme::MUTED));
        // 표적 정면 (object_map facing_classes 가 겉보기 폭으로 맞춤). 조준 노드 prefer_target_front 면 후보 고리를 정면부터
        let front = if m.facing_valid {
            let side = if m.front_offset_deg >= 0.0 { "왼쪽" } else { "오른쪽" };
            format!("표적 정면: 지금 방향에서 {side}으로 {:.0}° 돌아간 자리{}", m.front_offset_deg.abs(), if m.prefer_target_front { " — 거기부터 감" } else { " (prefer_target_front 꺼짐 — 참고만)" })
        } else {
            "표적 정면: 아직 모름 (판 표적을 두 방향 넘게 보면 맞춤 — facing_classes)".into()
        };
        ui.label(RichText::new(front).font(font(12.0, false)).color(if m.facing_valid { theme::PATH } else { theme::MUTED }));
        if m.geometry_valid {
            ui.add_space(2.0);
            Self::band_bar(ui, "거리", m.pivot_distance_m, m.desired_distance_m, m.distance_tolerance_m, 0.30, "m", 3);
            Self::band_bar(ui, "좌우", m.lateral_deg, 0.0, m.yaw_tolerance_deg, 6.0, "°", 1);
        }
    }

    /// 값 막대: 가운데 = 목표, 초록 띠 = 허용, 바늘 = 지금 (범위 밖이면 끝에 붙고 주황)
    fn band_bar(ui: &mut egui::Ui, name: &str, v: f64, goal: f64, tol: f64, half: f64, unit: &str, prec: usize) {
        let inside = (v - goal).abs() <= tol;
        ui.label(
            RichText::new(format!("{name} {v:.prec$} {unit} (목표 {goal:.prec$} ± {tol:.prec$})", prec = prec))
                .font(font(12.0, true))
                .color(if inside { theme::OK } else { theme::WARN }),
        );
        let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 12.0), Sense::hover());
        let p = ui.painter();
        p.rect_filled(rect, 3.0, theme::CARD);
        let x = |val: f64| rect.left() + rect.width() * (((val - goal) / half).clamp(-1.0, 1.0) * 0.5 + 0.5) as f32;
        p.rect_filled(Rect::from_x_y_ranges(x(goal - tol)..=x(goal + tol), rect.y_range()), 2.0, theme::OK.gamma_multiply(0.35));
        p.line_segment([Pos2::new(x(goal), rect.top()), Pos2::new(x(goal), rect.bottom())], Stroke::new(1.0, theme::MUTED));
        let nx = x(v);
        p.line_segment([Pos2::new(nx, rect.top() - 2.0), Pos2::new(nx, rect.bottom() + 2.0)], Stroke::new(3.0, if inside { theme::OK } else { theme::WARN }));
    }

    /// 발사 기록 + 결과 넣기 + 보정 각 추천 (~/launcher_shots/shots.jsonl, shot_*.png)
    /// 보정 각 바꾸기: 값(또는 추천값)을 골라 "적용" → 조준 노드 aim_yaw_bias_deg (다음 조준부터, 조준 중엔 거절)
    fn bias_row(&mut self, ui: &mut egui::Ui, l: &crate::scene::LauncherState) {
        let now = l.metrics.as_ref().map(|(_, m)| m.aim_yaw_bias_deg);
        let suggest = crate::shots::suggest(&l.shots).map(|x| x.0);
        let mut v = self.bias_edit.or(now).unwrap_or(0.0);
        let (mut edited, mut apply) = (false, false);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("보정 각").font(font(12.0, true)));
            if ui.add(egui::DragValue::new(&mut v).clamp_range(-10.0..=10.0).speed(0.005).fixed_decimals(4).suffix("°")).changed() {
                edited = true;
            }
            if let Some(s) = suggest {
                if small_btn(ui, &format!("추천 {s:+.4}° 넣기"), true).tap(ui) {
                    v = (s * 10000.0).round() / 10000.0;
                    edited = true;
                }
            }
            if small_btn(ui, "적용", now.is_some()).tap(ui) {
                apply = true;
            }
        });
        if edited {
            self.bias_edit = Some(v);
        }
        if apply {
            let _ = self.tx.send(Cmd::AimBias(v));
            self.bias_edit = None;
        }
        ui.label(
            RichText::new(match now {
                Some(b) => format!("지금 조준 노드 {b:+.4}° · 적용은 다음 조준부터 · 적용한 값은 남아서 다시 켜도 씀 (~/.ros/limo_fire_aim_yaw_bias_deg, 지우면 설정 파일 값)"),
                None => "조준 노드 소식 없음 — 적용 못 함".into(),
            })
            .font(font(12.0, false))
            .color(theme::MUTED),
        );
    }

    /// 시험 단계 (다음에 쏘는 발에 붙음) + 이 단계 명중률·신뢰 하한 + 다음 발 추천
    fn stage_row(&mut self, ui: &mut egui::Ui, l: &crate::scene::LauncherState) {
        let mut pick: Option<&str> = None;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("시험 단계").font(font(12.0, true)));
            for (k, ko) in [
                ("spread10", "분산 10 발"),
                ("bracket", "괄호 사격"),
                ("fixed20", "고정 20 발"),
                ("feedback", "탄착 피드백"),
                ("archer", "ARCHER"),
                ("", "정하지 않음"),
            ] {
                let on = l.stage == k;
                if small_btn(ui, &format!("{}{ko}", if on { "● " } else { "" }), !on).tap(ui) {
                    pick = Some(k);
                }
            }
        });
        if let Some(k) = pick {
            self.scene.lock().unwrap().launcher.stage = k.to_string();
        }
        if !l.stage.is_empty() {
            let (h, n, lb90, lb95) = crate::shots::stats(&l.shots, &l.stage);
            let rate = if n > 0 { format!("{:.0} %", 100.0 * h as f64 / n as f64) } else { "—".into() };
            ui.label(
                RichText::new(format!("이 단계 명중 {h}/{n} ({rate}) · 한쪽 하한 90 % {:.1} % · 95 % {:.1} % (유효 발사만, 방출 안 됨은 뺌)", 100.0 * lb90, 100.0 * lb95))
                    .font(font(12.0, true))
                    .color(theme::PATH),
            );
        }
        let now_d = l.metrics.as_ref().map(|(_, m)| m.desired_distance_m);
        let now_b = l.metrics.as_ref().map(|(_, m)| m.aim_yaw_bias_deg);
        if l.stage == "spread10" {
            // 같은 조건 10 발: 흩어짐이 과녁 반폭(약 3.5 cm)보다 크면 거리·보정을 고쳐도 명중이 크게 안 오름 — 기구부터
            match crate::shots::spread(&l.shots, "spread10") {
                Some((n, lm, lsd, nr, rm, rsd)) => {
                    ui.label(
                        RichText::new(format!(
                            "분산 {n} 발: 좌우 평균 {lm:+.1} cm(왼쪽 +) · sd {lsd:.1} cm  |  앞뒤 {nr} 발 평균 {rm:+.1} cm(넘어감 +) · sd {rsd:.1} cm"
                        ))
                        .font(font(12.0, true))
                        .color(theme::PATH),
                    );
                    let (msg, col) = if lsd > 3.5 {
                        ("좌우 sd 가 과녁 반폭 3.5 cm 보다 큼 — 보정·ARCHER 보다 발사 기구(대칭·공 회전)부터", theme::WARN)
                    } else {
                        ("좌우 sd 가 과녁 반폭 안 — 다음은 괄호 사격으로 거리 찾기", theme::OK)
                    };
                    ui.label(RichText::new(msg).font(font(12.0, false)).color(col));
                }
                None => {
                    ui.label(RichText::new("결과가 두 발 넘게 쌓이면 평균·흩어짐 (거리·보정 각은 10 발 동안 바꾸지 않음)").font(font(12.0, false)).color(theme::MUTED));
                }
            }
        }
        if l.stage == "archer" {
            if let (Some(d), Some(b)) = (now_d, now_b) {
                match crate::shots::archer_next(&l.shots, b, d) {
                    Some((nb, nd, why)) => {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new(format!("다음 발: 보정 {nb:+.2}° · 거리 {nd:.3} m — {why}")).font(font(12.0, false)));
                            if small_btn(ui, "칸에 넣기", true).tap(ui) {
                                self.bias_edit = Some((nb * 10000.0).round() / 10000.0);
                                self.dist_edit = Some((nd * 100.0).round() / 100.0);
                            }
                        });
                    }
                    None => {
                        ui.label(RichText::new("ARCHER 단계 결과가 아직 없음 — 한 발 쏘고 좌우·앞뒤 결과를 넣으면 다음 발 추천").font(font(12.0, false)).color(theme::MUTED));
                    }
                }
            }
        }
        if l.stage == "bracket" {
            if let Some(d) = now_d {
                let (next, why) = crate::shots::bracket_next(&l.shots, d);
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(format!("다음 거리 추천 {next:.2} m — {why}")).font(font(12.0, false)));
                    if (next - d).abs() > 0.004 && small_btn(ui, "거리 칸에 넣기", true).tap(ui) {
                        self.dist_edit = Some(next);
                    }
                });
            }
        }
        if l.stage == "feedback" {
            if let (Some(d), Some(b)) = (now_d, now_b) {
                match crate::shots::feedback_next(&l.shots, b, d) {
                    Some((nb, nd, why)) => {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new(format!("다음 발: 보정 {nb:+.2}° · 거리 {nd:.3} m — {why}")).font(font(12.0, false)));
                            if small_btn(ui, "칸에 넣기", true).tap(ui) {
                                self.bias_edit = Some((nb * 10000.0).round() / 10000.0);
                                self.dist_edit = Some((nd * 100.0).round() / 100.0);
                            }
                        });
                    }
                    None => {
                        ui.label(RichText::new("마지막 발이 명중이거나 결과 전 — 고치지 않음").font(font(12.0, false)).color(theme::MUTED));
                    }
                }
            }
        }
    }

    /// 정지 거리 바꾸기: 값을 넣고 "적용" → 조준 노드 desired_distance_m (다음 조준부터, 남아서 다시 켜도 씀)
    fn distance_row(&mut self, ui: &mut egui::Ui, l: &crate::scene::LauncherState) {
        let now = l.metrics.as_ref().map(|(_, m)| m.desired_distance_m);
        let mut v = self.dist_edit.or(now).unwrap_or(1.2);
        let (mut edited, mut apply) = (false, false);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("정지 거리").font(font(12.0, true)));
            if ui.add(egui::DragValue::new(&mut v).clamp_range(0.5..=3.0).speed(0.01).fixed_decimals(2).suffix(" m")).changed() {
                edited = true;
            }
            if small_btn(ui, "적용", now.is_some()).tap(ui) {
                apply = true;
            }
            if let Some(d) = now {
                ui.label(RichText::new(format!("지금 {d:.2} m")).font(font(12.0, false)).color(theme::MUTED));
            }
        });
        if edited {
            self.dist_edit = Some(v);
        }
        if apply {
            let _ = self.tx.send(Cmd::AimDistance(v));
            self.dist_edit = None;
        }
    }

    fn shot_log(&mut self, ui: &mut egui::Ui, l: &crate::scene::LauncherState) {
        Self::title(ui, "발사 기록");
        self.stage_row(ui, l);
        self.bias_row(ui, l);
        self.distance_row(ui, l);
        if l.shots.is_empty() {
            ui.label(RichText::new(format!("이 화면을 켠 뒤 쏜 발이 없음. 쏘면 그때 거리·좌우·영상이 남고 결과를 넣을 수 있음 ({})", crate::shots::dir().display())).font(font(12.0, false)).color(theme::MUTED));
            return;
        }
        for s in l.shots.iter().rev().take(5) {
            let res = match s.result {
                None => "결과 넣기 전".to_string(),
                Some((k, cm)) if matches!(k, ShotKind::Left | ShotKind::Right) => format!("{} {cm:.0} cm", k.ko()),
                Some((k, _)) => k.ko().to_string(),
            };
            let geo = if s.geometry { format!("{:.3} m · {:+.1}°", s.distance_m, s.lateral_deg) } else { "수치 없음".into() };
            let rg = match s.range {
                Some((k, cm)) if k != RangeKind::Good => format!(" · {} {cm:.0} cm", k.ko()),
                Some((k, _)) => format!(" · {}", k.ko()),
                None => String::new(),
            };
            let st = if s.stage.is_empty() { String::new() } else { format!("[{}] ", s.stage) };
            ui.label(RichText::new(format!("{st}{} {} · {geo} · 보정 {:+.4}° → {res}{rg}", s.n, s.clock, s.bias_deg)).font(font(12.0, false)));
        }
        // 마지막 발에 결과가 없으면 넣기
        let last = l.shots.len() - 1;
        if l.shots[last].result.is_none() {
            let mut cm = l.miss_cm;
            let mut pick: Option<ShotKind> = None;
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("{} 번 결과:", l.shots[last].n)).font(font(12.0, true)));
                if small_btn(ui, "명중", true).tap(ui) {
                    pick = Some(ShotKind::Hit);
                }
                if small_btn(ui, "넘어짐", true).tap(ui) {
                    pick = Some(ShotKind::Topple);
                }
                ui.add(egui::DragValue::new(&mut cm).clamp_range(0.0..=100.0).speed(0.5).suffix(" cm"));
                if small_btn(ui, "◀ 왼쪽", true).tap(ui) {
                    pick = Some(ShotKind::Left);
                }
                if small_btn(ui, "오른쪽 ▶", true).tap(ui) {
                    pick = Some(ShotKind::Right);
                }
                if small_btn(ui, "방출 안 됨", true).tap(ui) {
                    pick = Some(ShotKind::NoRelease);
                }
            });
            let mut sc = self.scene.lock().unwrap();
            sc.launcher.miss_cm = cm;
            if let Some(k) = pick {
                if let Err(e) = crate::shots::set_result(&mut sc, last, k, cm) {
                    sc.launcher.error = format!("발사 기록 쓰기 실패: {e}");
                }
            }
        }
        // 앞뒤 결과 (좌우 결과를 넣은 뒤, 방출된 발만)
        if matches!(l.shots[last].result, Some((k, _)) if k != ShotKind::NoRelease) && l.shots[last].range.is_none() {
            let mut cm = l.range_cm;
            let mut pick: Option<RangeKind> = None;
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("{} 번 앞뒤:", l.shots[last].n)).font(font(12.0, true)));
                ui.add(egui::DragValue::new(&mut cm).clamp_range(0.0..=200.0).speed(0.5).suffix(" cm"));
                if small_btn(ui, "짧음", true).tap(ui) {
                    pick = Some(RangeKind::Short);
                }
                if small_btn(ui, "넘어감", true).tap(ui) {
                    pick = Some(RangeKind::Over);
                }
                if small_btn(ui, "거리 맞음", true).tap(ui) {
                    pick = Some(RangeKind::Good);
                }
            });
            let mut sc = self.scene.lock().unwrap();
            sc.launcher.range_cm = cm;
            if let Some(k) = pick {
                if let Err(e) = crate::shots::set_range(&mut sc, last, k, cm) {
                    sc.launcher.error = format!("발사 기록 쓰기 실패: {e}");
                }
            }
        }
        match crate::shots::suggest(&l.shots) {
            Some((b, n, mean, sd)) => {
                ui.label(
                    RichText::new(format!("추천 aim_yaw_bias_deg {b:+.4}° ({n} 발: 남은 휨 평균 {mean:+.1} cm 왼쪽, 흩어짐 ±{sd:.1} cm)"))
                        .font(font(12.0, true))
                        .color(theme::PATH),
                );
                if sd > 3.0 {
                    ui.label(RichText::new("흩어짐이 과녁 반폭(3~4 cm)보다 큼 — 보정보다 발사 기구(공 회전)부터").font(font(12.0, false)).color(theme::WARN));
                }
            }
            None => {
                ui.label(RichText::new("결과가 두 발 넘게 쌓이면 보정 각을 추천").font(font(12.0, false)).color(theme::MUTED));
            }
        }
    }

    fn smoke_panel(&mut self, ui: &mut egui::Ui) {
        let s = self.scene.lock().unwrap().smoke.clone();
        Self::title(ui, "연기 모드");
        if !s.ready {
            Self::missing(ui, "연기 모드 노드가 안 떠 있음");
            return;
        }
        let on = s.known && s.active;
        if on {
            let how = if s.fallback { format!("바퀴 + IMU 만 (벽 맞추기 쉼: {})", s.reason) } else if s.localization == "wall" { "바퀴 + IMU + 초음파 벽 맞추기".into() } else { "바퀴 + IMU 만".into() };
            ui.label(RichText::new(how).color(if s.fallback { theme::WARN } else { theme::INK })).on_hover_text("라이다·카메라는 주행에 안 씀, 속도 한도 걸림");
            if s.sigma_xy >= 0.0 {
                ui.label(format!("추정 오차 범위 약 ±{:.2} m, 방향 ±{:.0}°", s.sigma_xy, s.sigma_yaw.to_degrees()))
                    .on_hover_text("실제 오차가 이 안에 들 가능성이 약 90 % (11-24·11-26 실물 녹화로 맞춤). 벽 맞추기가 고치는 동안은 천천히 커짐");
            }
        } else if s.pending.is_some() {
            // 켜는 중: 연기 모드 노드가 내는 까닭 글(예: 지도 얼리는 중)을 그대로
            ui.label(RichText::new(if s.reason.is_empty() { "연기 모드로 바꾸는 중…".to_string() } else { format!("{} …", s.reason) }).color(theme::ROBOT));
        } else {
            ui.label("평상시 — 라이다로 위치를 잡음");
            if !s.reason.is_empty() {
                ui.label(RichText::new(&s.reason).font(font(12.0, false)).color(theme::MUTED));
            }
        }
        if let Some((t, warn)) = self.people_sensor() {
            ui.label(RichText::new(t).color(if warn { theme::WARN } else { theme::INK }));
        }
        if !s.error.is_empty() {
            ui.label(RichText::new(&s.error).color(theme::WARN));
        }
        ui.add_space(6.0);
        let (t, fill) = if on { ("■ 연기 모드 끄기", theme::MUTED) } else { ("💨 연기 모드 켜기", theme::PATH) };
        if big(ui, t, Some(fill), s.known && s.pending.is_none()).tap(ui) {
            let _ = self.tx.send(Cmd::SmokeToggle);
        }
        // 저장은 연기 중 초음파로 더한 칸이 있고 지도 저장 서비스가 떠 있을 때만 보임 (누르고 거절당하지 않게)
        if s.added_cells > 0 && s.save_ready && s.saver_ready {
            ui.add_space(4.0);
            if small_btn(ui, if s.saving.is_some() { "저장 중…" } else { "💾 연기 중 찾은 장애물 지도로 저장" }, s.known && s.saving.is_none())
                .on_hover_text(format!("초음파로 더한 칸 {} 개를 넣은 지도를 원본과 다른 파일로", s.added_cells))
                .tap(ui)
            {
                let _ = self.tx.send(Cmd::SmokeSave);
            }
        }
        if !s.saved.is_empty() {
            ui.label(RichText::new(format!("저장함: {}", s.saved)).font(font(12.0, false)).color(theme::MUTED));
        }
    }

    fn objects_panel(&mut self, ui: &mut egui::Ui) {
        Self::title(ui, "찾은 물체");
        let Some(idx) = self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Objects) else { return };
        let (objs, frame, robot, ex) = {
            let sc = self.scene.lock().unwrap();
            let robot = sc.tf.lookup(&self.cfg.fixed_frame, &self.cfg.view.target_frame, 0).map(|f| [f.t[0], f.t[1]]);
            let (o, fr) = match &sc.data[idx] {
                Data::Objects(d) => (d.objects.clone(), d.frame.clone()),
                _ => (Vec::new(), String::new()),
            };
            (o, fr, robot, sc.explore.clone())
        };
        let oc = self.cfg.panels.objects.clone();
        // 리모컨이 오토가 아니면 탐사 노드가 주행 목표를 거절함 — 누르기 전에 까닭을 보임 (/rc_state 가 한 번도 안 왔으면 = 시뮬, 안 보임)
        let rc_why = rc_block_reason(ex.rc.map(|(t, a)| (t.elapsed().as_secs_f64(), a)), oc.rc_timeout_s);
        if let Some(w) = rc_why {
            ui.label(RichText::new(format!("가기 안 됨: {w}")).font(font(13.0, true)).color(theme::WARN));
        }
        if objs.is_empty() {
            ui.label(RichText::new("아직 없음 — 탐사하며 불·소화기·사람을 찾으면 여기와 지도에 나옴").color(theme::MUTED));
        } else {
            let to_fixed = self.scene.lock().unwrap().tf.lookup(&self.cfg.fixed_frame, if frame.is_empty() { &self.cfg.fixed_frame } else { &frame }, 0);
            let mut rows: Vec<(f64, ObjectEntry, [f64; 3])> = objs
                .into_iter()
                .map(|e| {
                    let p = to_fixed.map(|f| f.apply(e.pos)).unwrap_or(e.pos);
                    let d = robot.map(|r| ((p[0] - r[0]).powi(2) + (p[1] - r[1]).powi(2)).sqrt()).unwrap_or(f64::MAX);
                    (d, e, p)
                })
                .collect();
            rows.sort_by(|a, b| (a.1.class != "fire").cmp(&(b.1.class != "fire")).then(a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal)));
            // 마우스가 목록 위에 있는 동안은 줄 순서를 고정 (로봇이 움직여 거리 순서가 바뀌어도 누르려던 줄이 밀려나지 않게)
            let sorted: Vec<String> = rows.iter().map(|r| r.1.id.clone()).collect();
            self.obj_order = keep_order(&self.obj_order, &sorted, self.obj_hot);
            let by_id: HashMap<String, (f64, ObjectEntry, [f64; 3])> = rows.into_iter().map(|r| (r.1.id.clone(), r)).collect();
            // 높이: 오른쪽 칸에서 아래 진행 글 자리만 남기고 다 씀 · 끌어 굴리기 끔(터치: 누른 채 조금 움직이면 칸이 굴러 누름이 빠짐) · 막대·▲▼ 로 굴림
            let used = ui.cursor().top() - self.right_top;
            let h = (self.right_h - used - 150.0).max(180.0);
            let order = self.obj_order.clone();
            let (_, area) = touch::scroll(ui, "objects", h, |ui| {
                for id in &order {
                    let Some((d, e, p)) = by_id.get(id).cloned() else { continue };
                    // 줄 위젯 id = 물체 id (자리 번호가 아님): 누르는 사이 순서가 바뀌어도 다른 물체로 가지 않음
                    ui.push_id(&e.id, |ui| self.object_row(ui, d, &e, p, &oc, rc_why));
                }
            });
            // 손가락(마우스)이 목록 위에 있거나 누르고 있는 동안 줄 순서 고정
            self.obj_hot = ui.rect_contains_pointer(area) || ui.input(|i| i.pointer.any_down() && i.pointer.press_origin().is_some_and(|p| area.contains(p)));
        }
        // 가기 진행: 보냄 → 탐사 노드 답(/explore/goal_status: 가는 중 · 도착 · 못 감 까닭) 또는 응답 없음
        let now = Instant::now();
        let sent = ex.goal_sent.as_ref().map(|s| (now.duration_since(s.at).as_secs_f64(), s.text.as_str(), s.subscribers, s.status_n));
        if let Some((text, tone)) = goto_line(sent, ex.goal_status_n, &ex.goal_status, oc.reply_timeout_s) {
            ui.add_space(4.0);
            let col = match tone {
                GotoTone::Ok => theme::OK,
                GotoTone::Warn => theme::WARN,
                GotoTone::Ink => theme::INK,
                GotoTone::Muted => theme::MUTED,
            };
            ui.label(RichText::new(text).font(font(13.0, true)).color(col));
            if sent.is_some_and(|s| s.0 < oc.reply_timeout_s + 0.5) {
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(250)); // "응답 없음" 으로 넘어가는 때를 그림
            }
            if tone == GotoTone::Ink && ex.goal_status.starts_with("가는 중") && small_btn(ui, "■ 가기 멈춤", true).tap(ui) {
                let _ = self.tx.send(Cmd::ExploreGoal(String::new()));
            }
        }
    }

    /// 물체 목록 한 줄: 모양 · 이름 거리(누르면 지도에서 보기) · 가기 (누르는 순간 보냄)
    #[allow(clippy::too_many_arguments)]
    fn object_row(&mut self, ui: &mut egui::Ui, d: f64, e: &ObjectEntry, p: [f64; 3], oc: &crate::config::ObjectsPanelCfg, rc_why: Option<&str>) {
        ui.horizontal(|ui| {
            let (icon, _) = ui.allocate_exact_size(egui::vec2(22.0, 22.0), Sense::hover());
            for s in theme::sign_shapes(&e.class, icon.center(), 20.0) {
                ui.painter().add(s);
            }
            let sel = self.selected_obj.as_deref() == Some(e.id.as_str());
            let name = theme::object_name(&e.id, &e.class);
            let dist = if d < f64::MAX { format!("{d:.1} m") } else { "—".into() };
            if ui.selectable_label(sel, RichText::new(format!("{name}   {dist}")).font(font(14.0, true))).on_hover_text(format!("{} · 신뢰도 {:.2} · {:.0} s 전에 봄", e.id, e.score, e.seen_ago_s)).tap(ui) {
                self.selected_obj = Some(e.id.clone());
                self.follow = false;
                self.center = [p[0], p[1]];
                self.offset = [0.0, 0.0];
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let tip = match rc_why {
                    Some(w) => format!("그 물체 앞까지 감 — 지금은 {w} 라서 탐사 노드가 거절함"),
                    None => "그 물체 앞까지 감 (탐사가 꺼져 있어도 바로 출발, 닿으면 멈춤)".into(),
                };
                let r = ui.add(egui::Button::new(RichText::new("가기").font(font(16.0, true))).min_size(egui::vec2(88.0, touch::cfg().button_h))).on_hover_text(tip);
                // 떼는 때가 아니라 누르는 순간 보냄 (손가락이 미끄러지거나 오래 눌러도, 누름·뗌이 한 장에 와도 — touch.rs)
                if r.tap(ui) {
                    let text = oc.goal_text.replace("{label}", &e.id).replace("{class}", &e.class);
                    self.selected_obj = Some(e.id.clone());
                    let _ = self.tx.send(Cmd::ExploreGoal(text));
                    self.say(format!("{name} 로 가라고 보냄"));
                }
            });
        });
    }
}

/// 녹화 상태 한 줄. s = 새로 받은 상태(오래됐으면 None), age = 마지막 상태 뒤 초, err = 요청 실패
pub(crate) fn record_line(s: Option<&r2r::limo_fire_msgs::msg::RecorderStatus>, age: Option<f64>, err: &str) -> Option<(String, GotoTone)> {
    if !err.is_empty() {
        return Some((err.to_string(), GotoTone::Warn));
    }
    let Some(s) = s else {
        // 받다가 끊김 = 녹화 노드가 죽음. 한 번도 안 옴 = 안 띄움 (단추가 꺼지고 누르면 까닭)
        return age.map(|_| ("녹화 노드 소식 없음".to_string(), GotoTone::Warn));
    };
    let gb = |b: u64| b as f64 / 1e9;
    if s.recording {
        let t = s.elapsed_s.max(0.0) as u64;
        let el = if t >= 3600 { format!("{}:{:02}:{:02}", t / 3600, t / 60 % 60, t % 60) } else { format!("{:02}:{:02}", t / 60, t % 60) };
        let mut line = format!("{el} · {:.0} MB · 남은 {:.1} GB · 구독 {}/{}", s.size_bytes as f64 / 1e6, gb(s.free_bytes), s.topics_subscribed, s.topics_requested);
        if !s.warning.is_empty() {
            line = format!("{line} — ⚠ {}", s.warning);
            return Some((line, GotoTone::Warn));
        }
        return Some((line, GotoTone::Ink));
    }
    if !s.warning.is_empty() {
        return Some((format!("⚠ {}", s.warning), GotoTone::Warn));
    }
    if s.min_free_bytes > 0 && s.free_bytes < s.min_free_bytes {
        return Some((format!("디스크 남은 {:.1} GB — 녹화 못 함", gb(s.free_bytes)), GotoTone::Warn));
    }
    // 마지막 녹화를 멈춘 뒤: 그 결과(길이·크기·metadata 확인) 한 줄
    if !s.path.is_empty() && !s.message.is_empty() {
        let name = s.path.rsplit('/').next().unwrap_or(&s.path);
        return Some((format!("{name} {} · 남은 {:.0} GB", s.message, gb(s.free_bytes)), GotoTone::Muted));
    }
    Some((format!("남은 {:.0} GB", gb(s.free_bytes)), GotoTone::Muted))
}

/// 지도 누름·뗌 짝 맞추기. press = 지금 잡고 있는 누른 자리, events = 이 장의 (자리, 누름?) 차례대로,
/// accept = 지도 누름으로 칠 자리인가. 반환 = (새 누른 자리, 끝난 (누른 자리, 뗀 자리) 들)
pub(crate) fn map_gestures(mut press: Option<Pos2>, events: &[(Pos2, bool)], accept: impl Fn(Pos2) -> bool) -> (Option<Pos2>, Vec<(Pos2, Pos2)>) {
    let mut done = Vec::new();
    for &(p, pressed) in events {
        if pressed {
            press = if accept(p) { Some(p) } else { None };
        } else if let Some(p0) = press.take() {
            done.push((p0, p));
        }
    }
    (press, done)
}

/// 물체 목록 줄 순서: 고정 중이면 앞 순서를 지키고(없어진 것만 빼고 새 것은 뒤에), 아니면 새로 정렬한 순서
pub(crate) fn keep_order(prev: &[String], sorted: &[String], frozen: bool) -> Vec<String> {
    if !frozen {
        return sorted.to_vec();
    }
    let mut out: Vec<String> = prev.iter().filter(|id| sorted.contains(id)).cloned().collect();
    for id in sorted {
        if !out.contains(id) {
            out.push(id.clone());
        }
    }
    out
}

/// 리모컨 때문에 가기가 안 되는 까닭. rc = (마지막으로 받은 뒤 초, 오토인지), 한 번도 안 왔으면 None (시뮬 — 까닭 없음)
pub(crate) fn rc_block_reason(rc: Option<(f64, bool)>, timeout_s: f64) -> Option<&'static str> {
    match rc {
        Some((age, _)) if age > timeout_s => Some("리모컨 상태(/rc_state)가 안 옴 — 리모컨이 켜져 있나"),
        Some((_, false)) => Some("리모컨이 오토가 아님 (SWB 를 위로)"),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum GotoTone {
    Ok,
    Warn,
    Ink,
    Muted,
}

/// 가기 진행 한 줄. sent = (낸 뒤 초, 지시 글, 받는 노드 수, 낸 때 답 횟수), n = 지금까지 답 횟수, status = 마지막 답
pub(crate) fn goto_line(sent: Option<(f64, &str, Option<usize>, u64)>, n: u64, status: &str, timeout_s: f64) -> Option<(String, GotoTone)> {
    if let Some((age, text, subs, n0)) = sent {
        if n <= n0 {
            if subs == Some(0) {
                return Some((format!("보냄 '{text}' — 받는 탐사 노드가 없음 (/explore/goal 구독 0)"), GotoTone::Warn));
            }
            if age < timeout_s {
                return Some((format!("보냄 '{text}' → 탐사 노드 답 기다리는 중…"), GotoTone::Muted));
            }
            return Some((format!("탐사 노드 응답 없음 ({timeout_s:.0} s 넘게) — '{text}'"), GotoTone::Warn));
        }
    }
    if n == 0 || status.is_empty() {
        return None;
    }
    let tone = if status.starts_with("도착") {
        GotoTone::Ok
    } else if status.starts_with("못 감") {
        GotoTone::Warn
    } else if status.starts_with("가는 중") {
        GotoTone::Ink
    } else {
        GotoTone::Muted
    };
    Some((status.to_string(), tone))
}

// ---------------------------------------------------------------- 가운데 지도

impl App {
    fn map_view(&mut self, ui: &mut egui::Ui) {
        let (resp, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let rect = resp.rect;
        painter.rect_filled(rect, theme::R_CARD, theme::CARD);
        let fixed = self.cfg.fixed_frame.clone();
        if self.follow {
            if let Some(iso) = self.scene.lock().unwrap().tf.lookup(&fixed, &self.cfg.view.target_frame, 0) {
                self.center = [iso.t[0], iso.t[1]];
            }
        }
        let mut view = View { center: [self.center[0] + self.offset[0], self.center[1] + self.offset[1]], scale: self.scale, angle: self.angle, rect };
        // 바퀴: 확대·축소 (마우스 자리 기준)
        if let Some(hp) = resp.hover_pos() {
            let scroll = ui.input(|i| i.raw_scroll_delta.y);
            let factor = (scroll * 0.002).exp() * ui.input(|i| i.zoom_delta());
            if (factor - 1.0).abs() > 1e-4 {
                self.zoom_at(&mut view, hp, factor);
            }
        }
        // 끌기: 옮기기 (지도 동작 단추가 꺼져 있을 때) — 지도 위 단추를 누른 손가락이 미끄러져도 지도는 안 움직임.
        // 두 손가락이면 두 손가락 가운데의 움직임으로 옮김 (확대는 위 zoom_delta)
        let multi = ui.input(|i| i.multi_touch());
        let d = if let Some(mt) = multi {
            self.map_press = None; // 두 손가락 = 확대·옮기기, 누름 아님
            mt.translation_delta
        } else if self.map_press.is_some() && self.action == MapAction::None {
            ui.input(|i| if i.pointer.primary_down() { i.pointer.delta() } else { egui::Vec2::ZERO })
        } else {
            egui::Vec2::ZERO
        };
        if d != egui::Vec2::ZERO {
            let a = self.angle as f64;
            let (dx, dy) = (-(d.x as f64) / self.scale as f64, d.y as f64 / self.scale as f64);
            self.offset[0] += dx * a.cos() - dy * a.sin();
            self.offset[1] += dx * a.sin() + dy * a.cos();
            view.center = [self.center[0] + self.offset[0], self.center[1] + self.offset[1]];
            self.follow = false;
        }
        self.map_input(ui, rect, &view);

        let mut layers = Layers::default();
        let mut overlays: Vec<(usize, r2r::rviz_2d_overlay_msgs::msg::OverlayText)> = Vec::new();
        let painter = painter.with_clip_rect(rect.shrink(1.0));
        {
            let scene = self.scene.clone();
            let sc = scene.lock().unwrap();
            for i in 0..self.cfg.displays.len() {
                if self.effective(i) {
                    self.draw_display(ui.ctx(), &sc, i, &view, &mut layers, &mut overlays);
                }
            }
        }
        painter.extend(layers.finish());
        let cur = ui.input(|i| i.pointer.latest_pos());
        if let (Some(p0), Some(p), MapAction::Goal | MapAction::InitialPose) = (self.map_press, cur, self.action) {
            let (a, b) = (view.to_world(p0), view.to_world(p));
            let yaw = (b[1] - a[1]).atan2(b[0] - a[0]);
            let col = if self.action == MapAction::Goal { theme::PATH } else { theme::ROBOT };
            let mut out = Vec::new();
            draw::arrow(&view, a, [a[0] + 0.6 * yaw.cos(), a[1] + 0.6 * yaw.sin()], 0.06, 0.2, 0.2, col, &mut out);
            painter.extend(out);
        }
        self.draw_overlays(&painter, rect, overlays);
        self.map_buttons(ui, rect, &view);
        self.map_chrome = std::mem::take(&mut self.map_chrome_next);
    }

    fn zoom_at(&mut self, view: &mut View, at: Pos2, factor: f32) {
        let before = view.to_world(at);
        self.scale = (self.scale * factor).clamp(2.0, 3000.0);
        view.scale = self.scale;
        let after = view.to_world(at);
        self.offset[0] += before[0] - after[0];
        self.offset[1] += before[1] - after[1];
        view.center = [self.center[0] + self.offset[0], self.center[1] + self.offset[1]];
    }

    /// 지도 위 단추: 왼쪽 위 불 감지 띠, 가운데 위 지금 할 일 안내, 오른쪽 위 확대·따라가기, 왼쪽 아래 여기로 가기·위치 다시 잡기
    fn map_buttons(&mut self, ui: &mut egui::Ui, rect: Rect, view: &View) {
        // 불 감지 띠 (불이 있을 때만)
        let fire = {
            let sc = self.scene.lock().unwrap();
            let robot = sc.tf.lookup(&self.cfg.fixed_frame, &self.cfg.view.target_frame, 0).map(|f| [f.t[0], f.t[1]]);
            self.cfg.displays.iter().position(|d| d.kind == DisplayKind::Objects).and_then(|i| match &sc.data[i] {
                Data::Objects(o) => {
                    let to = sc.tf.lookup(&self.cfg.fixed_frame, &o.frame, 0);
                    let fires: Vec<([f64; 3], String)> = o.objects.iter().filter(|e| e.class == "fire").map(|e| (to.map(|f| f.apply(e.pos)).unwrap_or(e.pos), e.id.clone())).collect();
                    if fires.is_empty() {
                        return None;
                    }
                    let near = fires
                        .iter()
                        .map(|(p, id)| (robot.map(|r| ((p[0] - r[0]).powi(2) + (p[1] - r[1]).powi(2)).sqrt()).unwrap_or(f64::NAN), *p, id.clone()))
                        .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
                    near.map(|n| (fires.len(), n))
                }
                _ => None,
            })
        };
        if let Some((n, (d, p, id))) = fire {
            let (aim_ok, aim_busy) = {
                let sc = self.scene.lock().unwrap();
                (sc.launcher.start_ready, sc.launcher.pending.is_some())
            };
            let bh = touch::cfg().button_h;
            // 띠는 지도 안(오른쪽 위 확대 단추 왼쪽까지)에만 — 좁으면 "이 불로 조준" 은 빼고(발사 칸에 같은 단추) 줄임
            let room = rect.width() - 24.0 - bh - 12.0;
            let aim_ok = aim_ok && room >= 500.0;
            let r = Rect::from_min_size(rect.min + egui::vec2(12.0, 12.0), egui::vec2((if aim_ok { 500.0 } else { 340.0f32 }).min(room.max(200.0)), bh + 14.0));
            self.map_chrome_next.push(r);
            ui.painter().rect_filled(r, theme::R_BUTTON, theme::FIRE);
            let txt = if d.is_finite() { format!("🔥 불 {n}곳   가장 가까운 불 {d:.1} m") } else { format!("🔥 불 {n}곳") };
            ui.painter().text(r.left_center() + egui::vec2(14.0, 0.0), egui::Align2::LEFT_CENTER, txt, font(14.0, true), Color32::WHITE);
            let br = Rect::from_min_size(Pos2::new(r.right() - 84.0, r.top() + 7.0), egui::vec2(76.0, bh));
            if ui.put(br, egui::Button::new(RichText::new("보기").font(font(14.0, true))).fill(Color32::WHITE)).tap(ui) {
                self.follow = false;
                self.center = [p[0], p[1]];
                self.offset = [0.0, 0.0];
                self.selected_obj = Some(id);
            }
            // 불을 찾으면 바로 조준 (조준 노드가 떠 있을 때만 — 조준 칸의 "조준 시작"과 같은 요청)
            if aim_ok {
                let ar = Rect::from_min_size(Pos2::new(br.left() - 160.0, br.top()), egui::vec2(152.0, bh));
                if ui.put(ar, egui::Button::new(RichText::new("🎯 이 불로 조준").font(font(14.0, true))).fill(Color32::WHITE)).tap(ui) && !aim_busy {
                    let _ = self.tx.send(Cmd::AimStart);
                    self.say("조준 시작 보냄");
                }
            }
        }
        // 지도 동작 안내 (켜져 있을 때)
        let hint = match self.action {
            MapAction::PatrolPoint => Some("지도에서 순찰할 곳을 누르세요 (여러 번)"),
            MapAction::Goal => Some("갈 곳을 누른 채 바라볼 쪽으로 끌었다 놓으세요"),
            MapAction::InitialPose => Some("로봇이 실제로 있는 곳을 누른 채 앞쪽으로 끌었다 놓으세요"),
            MapAction::None => None,
        };
        if let Some(h) = hint {
            let g = ui.painter().layout_no_wrap(h.to_string(), font(14.0, true), theme::INK);
            // 불 감지 띠(왼쪽 위 48 px) 아래에 — 겹치지 않게
            let bh = touch::cfg().button_h;
            let r = Rect::from_center_size(Pos2::new(rect.center().x, rect.top() + 110.0), egui::vec2(g.size().x + 130.0, (g.size().y + 20.0).max(bh + 12.0)));
            self.map_chrome_next.push(r);
            ui.painter().rect_filled(r, theme::R_BUTTON, theme::ROBOT);
            ui.painter().galley(r.left_center() + egui::vec2(14.0, -g.size().y / 2.0), g, theme::INK);
            let br = Rect::from_min_size(Pos2::new(r.right() - 78.0, r.top() + 6.0), egui::vec2(70.0, r.height() - 12.0));
            if ui.put(br, egui::Button::new(RichText::new("끝").font(font(14.0, true))).fill(Color32::WHITE)).tap(ui) {
                self.action = MapAction::None;
                self.map_press = None;
            }
        }
        // 오른쪽 위: 확대·축소·로봇 따라가기
        let bh = touch::cfg().button_h;
        let bs = egui::vec2(bh, bh);
        let x = rect.right() - 12.0 - bs.x;
        let mut y = rect.top() + 12.0;
        let mut v2 = *view;
        for (t, tip) in [("+", "확대"), ("−", "축소")] {
            self.map_chrome_next.push(Rect::from_min_size(Pos2::new(x, y), bs));
            if ui.put(Rect::from_min_size(Pos2::new(x, y), bs), egui::Button::new(RichText::new(t).font(font(18.0, true))).fill(Color32::WHITE)).on_hover_text(tip).tap(ui) {
                self.zoom_at(&mut v2, rect.center(), if t == "+" { 1.25 } else { 0.8 });
            }
            y += bs.y + 6.0;
        }
        let fr = Rect::from_min_size(Pos2::new(rect.right() - 12.0 - 160.0, y), egui::vec2(160.0, bh));
        self.map_chrome_next.push(fr);
        let fb = egui::Button::new(RichText::new(if self.follow { "⌖ 로봇 따라가는 중" } else { "⌖ 로봇으로" }).font(font(12.0, true))).fill(if self.follow { theme::ROBOT.gamma_multiply(0.35) } else { Color32::WHITE });
        if ui.put(fr, fb).tap(ui) {
            self.follow = true;
            self.offset = [0.0, 0.0];
        }
        // 왼쪽 아래: 여기로 가기 · 위치 다시 잡기 (Nav2 목표·AMCL 위치)
        let mut x = rect.left() + 12.0;
        let yb = rect.bottom() - 12.0 - bh;
        for (a, t, tip) in [
            (MapAction::Goal, "🚩 2D Goal Pose", "Nav2 로 그 자리까지 (/goal_pose)"),
            (MapAction::InitialPose, "📌 2D Pose Estimate", "지도에서 로봇 위치를 알려 줌 (/initialpose)"),
        ] {
            let on = self.action == a;
            // 좁은 지도에서는 두 단추가 지도 안에 들게 줄임 (지도 밖으로 나가면 가운데 칸 바탕이 오른쪽 칸을 덮음)
            let w = (170.0f32).min(((rect.width() - 32.0) / 2.0).max(120.0));
            let b = egui::Button::new(RichText::new(t).font(font(14.0, true))).fill(if on { theme::ROBOT } else { Color32::WHITE });
            self.map_chrome_next.push(Rect::from_min_size(Pos2::new(x, yb), egui::vec2(w, bh)));
            if ui.put(Rect::from_min_size(Pos2::new(x, yb), egui::vec2(w, bh)), b).on_hover_text(tip).tap(ui) {
                self.action = if on { MapAction::None } else { a };
                self.map_press = None;
            }
            x += w + 8.0;
        }
        // 지도 초기화가 같은 줄에 안 들면 한 줄 위 왼쪽으로
        let at = if x + 200.0 > rect.right() - 12.0 { Pos2::new(rect.left() + 12.0, yb - bh - 8.0) } else { Pos2::new(x, yb) };
        self.map_reset_button(ui, at);
    }

    /// 지도 초기화: 지도 만들기(map_reset 이 떠 있음)일 때만 보임. 실수 방지로 두 번 누름 — 첫 누름은 confirm_s 동안 주황 "한 번 더"
    fn map_reset_button(&mut self, ui: &mut egui::Ui, at: Pos2) {
        let confirm_s = self.cfg.panels.map_reset.confirm_s as f32;
        let (st, smoke_on) = {
            let mut sc = self.scene.lock().unwrap();
            if sc.map_reset.armed.map(|t| t.elapsed().as_secs_f32() > confirm_s).unwrap_or(false) {
                sc.map_reset.armed = None;
            }
            (sc.map_reset.clone(), sc.smoke.known && sc.smoke.active)
        };
        if !st.ready && st.pending.is_none() && st.error.is_empty() {
            return;
        }
        let w = 200.0;
        let r = Rect::from_min_size(at, egui::vec2(w, touch::cfg().button_h));
        self.map_chrome_next.push(r);
        let (txt, fill) = if st.pending.is_some() {
            ("지도 비우는 중…".to_string(), theme::CARD)
        } else if let Some(t) = st.armed {
            (format!("한 번 더 누르면 비움 ({:.0})", (confirm_s - t.elapsed().as_secs_f32()).max(0.0).ceil()), theme::WARN)
        } else {
            ("🗑 지도 초기화".to_string(), Color32::WHITE)
        };
        let fg = if st.armed.is_some() && st.pending.is_none() { Color32::WHITE } else { theme::INK };
        let can = st.ready && st.pending.is_none() && !smoke_on;
        let b = egui::Button::new(RichText::new(txt).font(font(14.0, true)).color(fg)).fill(fill);
        let resp = ui.put(r, |ui: &mut egui::Ui| ui.add_enabled(can, b));
        let resp = if smoke_on {
            resp.on_disabled_hover_text("연기 모드를 끈 뒤 (연기 모드는 얼린 지도 위에서 돈다)")
        } else {
            resp.on_hover_text("지금 지도를 버리고 로봇이 선 자리에서 새로 그림 — 탐사·순찰·조준은 멈추고, 찾은 물체·순찰점도 지움")
        };
        if resp.tap(ui) {
            let mut sc = self.scene.lock().unwrap();
            if sc.map_reset.armed.is_some() {
                sc.map_reset.armed = None;
                drop(sc);
                let _ = self.tx.send(Cmd::MapReset);
                self.say("지도 초기화 보냄");
            } else {
                sc.map_reset.armed = Some(Instant::now());
            }
        }
        if st.armed.is_some() {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(250)); // 세는 글·되돌리기
        }
        // 단추 위 한 줄: 진행(map_reset ~/status) · 결과 · 거절 까닭
        let line = if !st.error.is_empty() {
            Some((st.error.clone(), theme::WARN))
        } else if st.pending.is_some() && !st.status.is_empty() {
            Some((st.status.clone(), theme::INK))
        } else if !st.message.is_empty() {
            Some((st.message.clone(), theme::MUTED))
        } else {
            None
        };
        if let Some((t, c)) = line {
            let g = ui.painter().layout(t, font(12.0, false), c, 420.0);
            let lr = Rect::from_min_size(Pos2::new(at.x, at.y - g.size().y - 12.0), g.size() + egui::vec2(12.0, 6.0));
            self.map_chrome_next.push(lr);
            ui.painter().rect_filled(lr, 6.0, Color32::WHITE.gamma_multiply(0.9));
            ui.painter().galley(lr.min + egui::vec2(6.0, 3.0), g, c);
        }
    }

    /// 지도 누름 (터치 우선): 지도 위 단추·띠가 아닌 곳을 누르면 그 자리를 잡고, 떼면 동작
    /// — 순찰점: 누른 자리에서 `tap_slop_px` 안에서 뗌, 목표·위치: 누른 자리 → 뗀 쪽으로 방향.
    /// egui 클릭(6 px·0.8 s 넘으면 버림) 대신 누름·뗌 이벤트를 직접 봐서 한 장에 같이 온 탭도 잡음
    fn map_input(&mut self, ui: &egui::Ui, rect: Rect, view: &View) {
        let radius = touch::cfg().interact_radius;
        let layer = ui.layer_id();
        let ctx = ui.ctx().clone();
        let chrome = self.map_chrome.clone();
        let accept = |p: Pos2| rect.contains(p) && !chrome.iter().any(|r| r.expand(radius).contains(p)) && ctx.layer_id_at(p).map_or(true, |l| l == layer);
        let events: Vec<(Pos2, bool)> = ui.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, .. } => Some((*pos, *pressed)),
                    _ => None,
                })
                .collect()
        });
        let (press, done) = map_gestures(self.map_press, &events, accept);
        self.map_press = press;
        let slop = touch::cfg().tap_slop_px;
        for (p, q) in done {
            match self.action {
                MapAction::Goal | MapAction::InitialPose => {
                    let (a, b) = (view.to_world(p), view.to_world(q));
                    // 손가락 떨림(slop 안)은 방향 없음(0) — 바라볼 쪽은 끌어서 줌
                    let yaw = if p.distance(q) > slop { (b[1] - a[1]).atan2(b[0] - a[0]) } else { 0.0 };
                    if self.action == MapAction::Goal {
                        let _ = self.tx.send(Cmd::Goal([a[0], a[1], yaw]));
                        self.say("그 자리로 가라고 보냄");
                    } else {
                        let _ = self.tx.send(Cmd::InitialPose([a[0], a[1], yaw]));
                        self.say("로봇 위치를 다시 알려 줌");
                    }
                    self.action = MapAction::None;
                }
                MapAction::PatrolPoint if p.distance(q) <= slop => {
                    let w = view.to_world(p);
                    let _ = self.tx.send(Cmd::PublishPoint([w[0], w[1], 0.0]));
                    {
                        // 순찰 노드가 새 목록을 낼 때까지 누른 자리에 임시 핀 (받으면 그 목록으로 바뀜)
                        let mut sc = self.scene.lock().unwrap();
                        sc.patrol.clicks.push([w[0], w[1]]);
                        sc.patrol.click_at = Some(std::time::Instant::now());
                    }
                    self.say("순찰점 찍음");
                }
                _ => {}
            }
        }
        if self.map_press.is_some() {
            ui.ctx().request_repaint(); // 끄는 화살표를 따라 그림
        }
    }

    /// 화면 글(OverlayText) — 설정에서 켠 것만 (기본은 꺼 둠: 같은 정보가 패널에 있음)
    fn draw_overlays(&self, painter: &egui::Painter, rect: Rect, overlays: Vec<(usize, r2r::rviz_2d_overlay_msgs::msg::OverlayText)>) {
        let mut used: HashMap<(u8, u8), f32> = HashMap::new();
        for (_, m) in overlays {
            let fg = c32(&m.fg_color);
            let size = if m.text_size > 0.0 { m.text_size * 1.33 } else { 14.0 };
            let w = if m.width > 0 { m.width as f32 } else { 400.0 };
            let galley = painter.layout_job(html::layout(&m.text, size, theme::INK, w - 12.0));
            let _ = fg;
            let h = (m.height as f32).max(galley.size().y + 12.0);
            let key = (m.horizontal_alignment, m.vertical_alignment);
            let stack = *used.get(&key).unwrap_or(&0.0);
            let x = match m.horizontal_alignment {
                1 => rect.right() - m.horizontal_distance as f32 - w,
                2 => rect.center().x - w / 2.0 + m.horizontal_distance as f32,
                _ => rect.left() + m.horizontal_distance as f32,
            };
            let vd = m.vertical_distance as f32 + stack;
            let y = match m.vertical_alignment {
                4 => rect.bottom() - vd - h - 60.0,
                2 => rect.center().y - h / 2.0 + vd,
                _ => rect.top() + vd + 60.0,
            };
            let r = Rect::from_min_size(Pos2::new(x, y), egui::vec2(w, h));
            painter.rect_filled(r, theme::R_BUTTON, Color32::from_rgba_unmultiplied(255, 255, 255, 235));
            painter.rect_stroke(r, theme::R_BUTTON, Stroke::new(1.0, theme::LINE));
            painter.galley(r.min + egui::vec2(6.0, 6.0), galley, theme::INK);
            used.insert(key, stack + h + 6.0);
        }
    }
}

// ---------------------------------------------------------------- 토픽 보기

impl App {
    fn topic_window(&mut self, ctx: &egui::Context) {
        if !self.browser_open {
            return;
        }
        let mut open = true;
        let (topics, selected, json, img, times, series, err, status_by_topic) = {
            let sc = self.scene.lock().unwrap();
            let b = &sc.browser;
            let st: HashMap<String, (f32, Option<f32>)> = self
                .cfg
                .displays
                .iter()
                .enumerate()
                .filter(|(i, _)| self.effective(*i))
                .map(|(i, d)| (d.topic.clone(), (sc.status[i].hz, sc.status[i].last.map(|t| t.elapsed().as_secs_f32()))))
                .collect();
            (
                b.topics.clone(),
                b.selected.clone(),
                b.json.clone(),
                b.image.as_ref().map(|i| (i.w, i.h, i.version, i.rgba.clone())),
                b.times.iter().map(|t| t.elapsed().as_secs_f32()).collect::<Vec<f32>>(),
                b.series.iter().cloned().collect::<Vec<(f64, f64)>>(),
                b.error.clone(),
                st,
            )
        };
        egui::Window::new(RichText::new("토픽 보기").font(font(18.0, true)))
            .open(&mut open)
            .default_size(egui::vec2(900.0, 560.0))
            .show(ctx, |ui| {
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.set_width(380.0);
                        ui.label(RichText::new(format!("{} 개 — 누르면 그 토픽만 받음", topics.len())).font(font(12.0, false)).color(theme::MUTED));
                        touch::scroll(ui, "tl", 480.0, |ui| {
                            for (name, typ, pubs) in &topics {
                                let (hz, age) = status_by_topic.get(name).cloned().unwrap_or((0.0, None));
                                let dead = *pubs == 0 || age.map(|a| a > 3.0).unwrap_or(false);
                                let sel = selected.as_ref().map(|s| &s.0 == name).unwrap_or(false);
                                let short = typ.rsplit('/').next().unwrap_or(typ);
                                let rate = match age {
                                    Some(a) if a <= 3.0 => format!("{hz:.1} Hz"),
                                    Some(a) => format!("{a:.0} s 전"),
                                    None => String::new(),
                                };
                                let txt = RichText::new(format!("{name}   {short}   {rate}")).font(font(12.0, false)).color(if dead { theme::FIRE } else { theme::INK });
                                if ui.selectable_label(sel, txt).on_hover_text(format!("{typ} · 내는 쪽 {pubs}")).tap(ui) {
                                    let _ = self.tx.send(Cmd::BrowseSelect(Some((name.clone(), typ.clone()))));
                                }
                            }
                        });
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        let Some((name, typ)) = &selected else {
                            ui.label(RichText::new("왼쪽에서 토픽을 고르세요").color(theme::MUTED));
                            return;
                        };
                        ui.label(RichText::new(name).font(font(14.0, true)));
                        // 받은 간격으로 Hz (최근 5 s)
                        let recent: Vec<f32> = times.iter().cloned().filter(|a| *a < 5.0).collect();
                        let hz = if recent.len() >= 2 { (recent.len() - 1) as f32 / (recent.first().unwrap() - recent.last().unwrap()).max(1e-3) } else { 0.0 };
                        ui.label(format!("{typ}   {hz:.1} Hz   마지막 {}", times.last().map(|a| format!("{a:.1} s 전")).unwrap_or("—".into())));
                        if !err.is_empty() {
                            ui.label(RichText::new(&err).color(theme::WARN));
                        }
                        sparkline(ui, "받은 간격 (s)", &times.windows(2).map(|w| (w[0] - w[1]) as f64).collect::<Vec<f64>>());
                        if !series.is_empty() {
                            sparkline(ui, "값", &series.iter().map(|s| s.1).collect::<Vec<f64>>());
                        }
                        if let Some((w, h, ver, rgba)) = img {
                            let id = self.texture(ui.ctx(), "browse", &ImageData { w, h, rgba, version: ver, encoding: String::new(), orig_w: w, orig_h: h, hot: None, recv: Instant::now() });
                            let aw = ui.available_width().min(460.0);
                            ui.image((id, egui::vec2(aw, aw * h as f32 / w as f32)));
                        }
                        if let Some(j) = &json {
                            touch::scroll(ui, "tj", 300.0, |ui| json_tree(ui, "msg", j, 0));
                        }
                    });
                });
            });
        if !open {
            self.browser_open = false;
            let _ = self.tx.send(Cmd::BrowserOpen(false));
            let _ = self.tx.send(Cmd::BrowseSelect(None));
        }
    }
}

fn sparkline(ui: &mut egui::Ui, label: &str, v: &[f64]) {
    ui.label(RichText::new(label).font(font(12.0, false)).color(theme::MUTED));
    let (r, _) = ui.allocate_exact_size(egui::vec2(ui.available_width().min(460.0), 56.0), Sense::hover());
    ui.painter().rect_filled(r, 6.0, theme::CARD);
    if v.len() < 2 {
        return;
    }
    let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(*x), b.max(*x)));
    let span = (hi - lo).max(1e-9);
    let pts: Vec<Pos2> = v
        .iter()
        .enumerate()
        .map(|(k, x)| Pos2::new(r.left() + r.width() * k as f32 / (v.len() - 1) as f32, r.bottom() - 4.0 - (r.height() - 8.0) * ((x - lo) / span) as f32))
        .collect();
    ui.painter().add(Shape::line(pts, Stroke::new(2.0, theme::PATH)));
    ui.painter().text(r.right_top() + egui::vec2(-4.0, 2.0), egui::Align2::RIGHT_TOP, format!("{hi:.3}"), font(12.0, false), theme::MUTED);
    ui.painter().text(r.right_bottom() + egui::vec2(-4.0, -2.0), egui::Align2::RIGHT_BOTTOM, format!("{lo:.3}"), font(12.0, false), theme::MUTED);
}

/// 메시지 내용 펼침 (긴 배열은 앞 16 개만)
fn json_tree(ui: &mut egui::Ui, key: &str, v: &serde_json::Value, depth: usize) {
    match v {
        serde_json::Value::Object(m) => {
            egui::CollapsingHeader::new(key).id_source((key, depth, ui.next_auto_id())).default_open(depth < 2).show(ui, |ui| {
                for (k, x) in m {
                    json_tree(ui, k, x, depth + 1);
                }
            });
        }
        serde_json::Value::Array(a) => {
            if a.iter().all(|x| !x.is_object() && !x.is_array()) {
                let shown: Vec<String> = a.iter().take(16).map(|x| x.to_string()).collect();
                ui.label(format!("{key} [{}]: {}{}", a.len(), shown.join(", "), if a.len() > 16 { " …" } else { "" }));
            } else {
                egui::CollapsingHeader::new(format!("{key} [{}]", a.len())).id_source((key, depth, ui.next_auto_id())).show(ui, |ui| {
                    for (k, x) in a.iter().take(16).enumerate() {
                        json_tree(ui, &k.to_string(), x, depth + 1);
                    }
                });
            }
        }
        other => {
            ui.label(format!("{key}: {other}"));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ids(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn record_line_shows_elapsed_size_free_and_warnings() {
        let mut s = r2r::limo_fire_msgs::msg::RecorderStatus { recording: true, elapsed_s: 192.4, size_bytes: 152_300_000, free_bytes: 230_400_000_000, min_free_bytes: 3_000_000_000, topics_requested: 39, topics_subscribed: 21, ..Default::default() };
        let (l, t) = record_line(Some(&s), Some(0.2), "").unwrap();
        assert_eq!(l, "03:12 · 152 MB · 남은 230.4 GB · 구독 21/39");
        assert_eq!(t, GotoTone::Ink);
        s.warning = "구독 0 — x".into();
        assert_eq!(record_line(Some(&s), Some(0.2), "").unwrap().1, GotoTone::Warn);
        s.recording = false;
        s.warning.clear();
        s.free_bytes = 2_000_000_000;
        assert!(record_line(Some(&s), Some(0.2), "").unwrap().0.contains("녹화 못 함"));
        s.free_bytes = 200_000_000_000;
        s.path = "/home/u/limo_bags/1124_2231_explore".into();
        s.message = "멈춤: 52 s · 8.3 MB · metadata.yaml 있음".into();
        assert_eq!(record_line(Some(&s), Some(0.2), "").unwrap().0, "1124_2231_explore 멈춤: 52 s · 8.3 MB · metadata.yaml 있음 · 남은 200 GB");
        // 상태가 끊김 · 노드 없음 · 요청 실패
        assert_eq!(record_line(None, Some(9.0), "").unwrap().0, "녹화 노드 소식 없음");
        assert!(record_line(None, None, "").is_none());
        assert_eq!(record_line(None, None, "녹화 거절: x").unwrap().1, GotoTone::Warn);
    }

    #[test]
    fn map_gesture_pairs_press_and_release_even_in_one_frame() {
        let ok = |p: Pos2| p.x < 500.0; // 오른쪽(x ≥ 500)은 지도 위 단추 자리로 침
        let a = Pos2::new(100.0, 100.0);
        let b = Pos2::new(112.0, 109.0); // 15 px 미끄러짐
        // 따로 온 누름·뗌
        let (press, done) = map_gestures(None, &[(a, true)], ok);
        assert_eq!(press, Some(a));
        assert!(done.is_empty());
        let (press, done) = map_gestures(press, &[(b, false)], ok);
        assert_eq!(press, None);
        assert_eq!(done, vec![(a, b)]);
        // 한 장에 같이 온 탭
        let (press, done) = map_gestures(None, &[(a, true), (a, false)], ok);
        assert_eq!(press, None);
        assert_eq!(done, vec![(a, a)]);
        // 지도 위 단추를 누른 손가락은 지도 누름이 아님
        let (press, done) = map_gestures(None, &[(Pos2::new(600.0, 10.0), true), (Pos2::new(400.0, 10.0), false)], ok);
        assert_eq!(press, None);
        assert!(done.is_empty());
    }

    #[test]
    fn order_frozen_keeps_rows_and_appends_new() {
        let prev = ids(&["fire-1", "fire_extinguisher-3", "door-6"]);
        // 로봇이 움직여 거리 순서가 바뀌고 door-6 이 빠지고 person-2 가 새로 생김
        let sorted = ids(&["fire-1", "person-2", "fire_extinguisher-3"]);
        assert_eq!(keep_order(&prev, &sorted, true), ids(&["fire-1", "fire_extinguisher-3", "person-2"]));
        assert_eq!(keep_order(&prev, &sorted, false), sorted);
    }

    #[test]
    fn radar_point_front_is_up_left_is_left_and_far_sits_on_rim() {
        let o = Pos2::new(100.0, 200.0);
        assert_eq!(radar_point(o, 40.0, 3.0, [2.0, 0.0]), (Pos2::new(100.0, 120.0), false));
        assert_eq!(radar_point(o, 40.0, 3.0, [0.0, 1.0]), (Pos2::new(60.0, 200.0), false));
        let (q, out) = radar_point(o, 40.0, 3.0, [0.0, -6.0]);
        assert!(out && (q.x - 220.0).abs() < 1e-3 && (q.y - 200.0).abs() < 1e-3);
    }

    #[test]
    fn rc_reason_only_when_rc_seen() {
        assert_eq!(rc_block_reason(None, 0.5), None); // 시뮬: /rc_state 없음
        assert_eq!(rc_block_reason(Some((0.1, true)), 0.5), None);
        assert!(rc_block_reason(Some((0.1, false)), 0.5).unwrap().contains("오토가 아님"));
        assert!(rc_block_reason(Some((2.0, true)), 0.5).unwrap().contains("안 옴"));
    }

    #[test]
    fn goto_line_waits_then_reports_no_reply() {
        let t = "fire-1 로 가";
        let (s, tone) = goto_line(Some((0.5, t, Some(1), 3)), 3, "가는 중: person-13 (이름) 앞", 3.0).unwrap();
        assert!(s.contains("기다리는 중") && tone == GotoTone::Muted, "{s}");
        let (s, tone) = goto_line(Some((3.5, t, Some(1), 3)), 3, "가는 중: person-13 (이름) 앞", 3.0).unwrap();
        assert!(s.contains("응답 없음") && tone == GotoTone::Warn, "{s}");
        let (s, _) = goto_line(Some((0.1, t, Some(0), 3)), 3, "", 3.0).unwrap();
        assert!(s.contains("구독 0"), "{s}");
        // 답이 오면 (같은 글이 다시 와도 횟수로 앎) 탐사 노드 답을 그대로
        let (s, tone) = goto_line(Some((0.5, t, Some(1), 3)), 4, "못 감: fire-1 — 리모컨이 오토가 아님", 3.0).unwrap();
        assert!(s.starts_with("못 감") && tone == GotoTone::Warn);
        assert_eq!(goto_line(None, 0, "", 3.0), None);
    }
}
