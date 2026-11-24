//! 터치 우선 입력 — 실물 로봇 화면은 터치스크린이다.
//!
//! egui 0.27 의 `clicked()` 는 손가락에 안 맞는다 (egui-0.27.2 src/input_state.rs·interaction.rs):
//!  - 누른 자리에서 6 px(MAX_CLICK_DIST, 설정 못 함) 넘게 움직이거나 0.8 s(MAX_CLICK_DURATION) 넘게 누르면 클릭이 버려진다.
//!    손가락은 누르는 동안 몇 px 씩 미끄러지고 천천히 뗀다.
//!  - ScrollArea 의 끌어 굴리기(drag_to_scroll, 기본 켬)는 안쪽을 Sense::drag 로 덮어, 단추를 누르는 순간 바로 "끌림"이 되고
//!    손가락이 조금만 움직여도 칸이 굴러 단추가 손가락 밑에서 빠져나간다.
//!  - 바쁜 장(영상·지도)에 짧은 탭의 누름·뗌이 한 장에 같이 들어오면 `is_pointer_button_down_on()` 은 그 장에 이미 거짓이다
//!    (뗌이 먼저 처리됨) — 누르는 순간만 보던 앞 고침(7313c862)이 짧은 탭을 놓친 까닭.
//!  - winit 0.29 X11 은 XI2 터치(XI_TouchBegin…)를 받아 egui-winit 가 "Touch + 왼쪽 단추 누름/뗌 + PointerGone" 으로 바꿔 넘긴다
//!    (egui-winit-0.27.2 src/lib.rs on_touch) — 그래서 위 마우스 규칙이 터치에 그대로 걸린다.
//!
//! 여기서는: 누르는 순간(같은 장에 뗀 탭도) 한 번 보내고, 끌어 굴리기는 모두 끄고 막대·▲▼ 단추로 굴리고, 누른 단추는 잠깐 빛나게 한다.
use std::sync::OnceLock;

use eframe::egui::{self, Color32, Id, Response, Rounding, Ui};
use serde::Deserialize;

/// 터치 설정 (config/viewer.yaml `touch:`)
#[derive(Debug, Clone, Copy, Deserialize)]
pub struct TouchCfg {
    /// 주요 단추 높이(px) — 손가락 끝 약 7~10 mm (Material 48 dp, Apple 44 pt)
    #[serde(default = "d_button_h")]
    pub button_h: f32,
    /// 작은 단추 높이(px)
    #[serde(default = "d_small_h")]
    pub small_h: f32,
    /// 지도 누름: 누른 자리에서 이만큼(px) 안에서 떼면 "그 자리 누름" (순찰점) — egui 클릭 6 px 대신
    #[serde(default = "d_slop")]
    pub tap_slop_px: f32,
    /// 스크롤 막대 굵기(px) — 손가락으로 잡게
    #[serde(default = "d_bar")]
    pub scroll_bar_px: f32,
    /// 위젯 가장자리 바깥 이 거리(px)까지 누름을 그 위젯으로 (egui interact_radius, 기본 5)
    #[serde(default = "d_radius")]
    pub interact_radius: f32,
    /// 누른 단추가 빛나는 시간(초)
    #[serde(default = "d_flash")]
    pub flash_s: f64,
}

fn d_button_h() -> f32 {
    48.0
}
fn d_small_h() -> f32 {
    44.0
}
fn d_slop() -> f32 {
    20.0
}
fn d_bar() -> f32 {
    22.0
}
fn d_radius() -> f32 {
    8.0
}
fn d_flash() -> f64 {
    0.35
}

impl Default for TouchCfg {
    fn default() -> Self {
        TouchCfg { button_h: d_button_h(), small_h: d_small_h(), tap_slop_px: d_slop(), scroll_bar_px: d_bar(), interact_radius: d_radius(), flash_s: d_flash() }
    }
}

static CFG: OnceLock<TouchCfg> = OnceLock::new();

pub fn cfg() -> TouchCfg {
    CFG.get().copied().unwrap_or_default()
}

/// 시작 때 한 번: 설정을 두고 스타일(굵은 스크롤 막대·넓은 누름 반경)을 바꿈
pub fn install(ctx: &egui::Context, c: TouchCfg) {
    let _ = CFG.set(c);
    let mut style = (*ctx.style()).clone();
    let mut s = egui::style::ScrollStyle::solid();
    s.bar_width = c.scroll_bar_px;
    s.handle_min_length = c.scroll_bar_px * 2.0;
    s.bar_inner_margin = 4.0;
    s.bar_outer_margin = 2.0;
    style.spacing.scroll = s;
    style.interaction.interact_radius = c.interact_radius;
    ctx.set_style(style);
}

/// 누르는 순간 한 번 참 — 손가락이 미끄러지거나 오래 눌러도, 누름·뗌이 한 장에 같이 와도.
/// 누른 단추는 `flash_s` 동안 빛남 (눌렸다는 것을 바로 보임).
pub fn tapped(ui: &Ui, r: &Response) -> bool {
    let pressed = ui.input(|i| i.pointer.primary_pressed());
    // 따로 온 누름: 이 장에 누름 + 이 위젯이 누름을 잡음 / 한 장에 같이 온 누름·뗌: 이 장에 누름 + 클릭
    let hit = r.enabled() && pressed && (r.is_pointer_button_down_on() || r.clicked());
    flash(ui, r, hit);
    hit
}

/// 입력 확인용: 환경 변수 LIMO_VIEWER_INPUT_LOG=1 이면 장마다 터치·누름 이벤트를 stderr 에 한 줄씩
/// (실물에서 "터치가 뷰어까지 오나·한 장에 몰리나" 를 볼 때)
pub fn log_input(ctx: &egui::Context) {
    static ON: OnceLock<bool> = OnceLock::new();
    if !*ON.get_or_init(|| std::env::var("LIMO_VIEWER_INPUT_LOG").map(|v| v == "1").unwrap_or(false)) {
        return;
    }
    ctx.input(|i| {
        let ev: Vec<String> = i
            .events
            .iter()
            .filter_map(|e| match e {
                egui::Event::Touch { phase, pos, .. } => Some(format!("touch {phase:?} ({:.0},{:.0})", pos.x, pos.y)),
                egui::Event::PointerButton { pos, pressed, .. } => Some(format!("{} ({:.0},{:.0})", if *pressed { "누름" } else { "뗌" }, pos.x, pos.y)),
                egui::Event::PointerGone => Some("gone".into()),
                _ => None,
            })
            .collect();
        if !ev.is_empty() {
            eprintln!("[limo_fire_viewer 입력] t={:.3} {}", i.time, ev.join(" · "));
        }
    });
}

/// `ui.button(..).tap(ui)` — `clicked()` 자리에 씀
pub trait Tap {
    fn tap(&self, ui: &Ui) -> bool;
}

impl Tap for Response {
    fn tap(&self, ui: &Ui) -> bool {
        tapped(ui, self)
    }
}

/// 누른 표시: hit 이면 지금부터 빛남, 빛나는 중이면 그림
pub fn flash(ui: &Ui, r: &Response, hit: bool) {
    let id = r.id.with("touch_flash");
    let now = ui.input(|i| i.time);
    if hit {
        ui.ctx().data_mut(|d| d.insert_temp(id, now));
    }
    let Some(t0) = ui.ctx().data(|d| d.get_temp::<f64>(id)) else { return };
    let dur = cfg().flash_s.max(0.05);
    let age = now - t0;
    if age < dur {
        let a = (1.0 - age / dur) as f32;
        let p = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Foreground, Id::new("touch_flash_layer")));
        p.rect_filled(r.rect.expand(2.0), Rounding::same(10.0), Color32::from_rgba_unmultiplied(0x2F, 0x7D, 0xD1, (110.0 * a) as u8));
        p.rect_stroke(r.rect.expand(2.0), Rounding::same(10.0), egui::Stroke::new(3.0, Color32::from_rgba_unmultiplied(0x2F, 0x7D, 0xD1, (255.0 * a) as u8)));
        ui.ctx().request_repaint();
    } else {
        ui.ctx().data_mut(|d| d.remove::<f64>(id));
    }
}

/// 세로 스크롤 칸 (터치용): 끌어 굴리기 끔·넘칠 때 굵은 막대, 내용이 넘치면 아래에 ▲ 위로 · ▼ 아래로 단추.
/// `max_h` = 칸 높이 한도. 반환 = 안쪽 결과와 칸 바깥 사각형(마우스가 위에 있나 볼 때)
pub fn scroll<R>(ui: &mut Ui, id: &str, max_h: f32, add: impl FnOnce(&mut Ui) -> R) -> (R, egui::Rect) {
    let sid = Id::new(("touch_scroll", id));
    // 앞 장의 (내용 높이, 보이는 높이, 지금 자리)
    let prev: Option<(f32, f32, f32)> = ui.ctx().data(|d| d.get_temp(sid));
    let overflow = prev.map(|(c, v, _)| c > v + 1.0).unwrap_or(false);
    let btn_h = cfg().small_h;
    let reserve = if overflow { btn_h + ui.spacing().item_spacing.y } else { 0.0 };
    let mut want: Option<f32> = ui.ctx().data(|d| d.get_temp(sid.with("want")));
    ui.ctx().data_mut(|d| d.remove::<f32>(sid.with("want")));
    let mut sa = egui::ScrollArea::vertical()
        .id_source(sid)
        .max_height((max_h - reserve).max(btn_h))
        .drag_to_scroll(false)
        .auto_shrink([false, true])
        .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded);
    if let Some(w) = want.take() {
        sa = sa.vertical_scroll_offset(w);
    }
    let out = sa.show(ui, add);
    let view_h = out.inner_rect.height();
    let content_h = out.content_size.y;
    let off = out.state.offset.y;
    ui.ctx().data_mut(|d| d.insert_temp(sid, (content_h, view_h, off)));
    let mut rect = out.inner_rect;
    if content_h > view_h + 1.0 {
        let step = (view_h * 0.8).max(40.0);
        let max_off = (content_h - view_h).max(0.0);
        let r = ui.horizontal(|ui| {
            let w = (ui.available_width() - ui.spacing().item_spacing.x) / 2.0;
            let up = ui.add_enabled(off > 0.5, egui::Button::new("▲ 위로").min_size(egui::vec2(w, btn_h)));
            if tapped(ui, &up) {
                ui.ctx().data_mut(|d| d.insert_temp(sid.with("want"), (off - step).max(0.0)));
                ui.ctx().request_repaint();
            }
            let down = ui.add_enabled(off < max_off - 0.5, egui::Button::new("▼ 아래로").min_size(egui::vec2(w, btn_h)));
            if tapped(ui, &down) {
                ui.ctx().data_mut(|d| d.insert_temp(sid.with("want"), (off + step).min(max_off)));
                ui.ctx().request_repaint();
            }
        });
        rect = rect.union(r.response.rect);
    } else if overflow != (content_h > view_h + 1.0) {
        ui.ctx().request_repaint(); // 단추 자리가 바뀜 — 한 장 더
    }
    (out.inner, rect)
}

#[cfg(test)]
mod tests {
    //! 터치 시험: egui-winit 가 X11 XI2 터치를 넘기는 모양 그대로 (Touch → PointerMoved → 단추 누름 / Touch → 단추 뗌 → PointerGone)
    use super::*;
    use egui::{Event, PointerButton, Pos2, RawInput, TouchDeviceId, TouchId, TouchPhase};

    struct Rig {
        ctx: egui::Context,
        t: f64,
    }

    #[derive(Default, Clone, Copy)]
    struct Hits {
        tap: u32,
        click: u32,
        /// 앞 고침(7313c862): 누르는 장에 is_pointer_button_down_on 만 봄
        old: u32,
        map_drag: f32,
    }

    impl Rig {
        fn new() -> Self {
            let ctx = egui::Context::default();
            install(&ctx, TouchCfg::default());
            Rig { ctx, t: 0.0 }
        }
        /// 한 장: 왼쪽에 바깥 스크롤(안에 물체 목록 스크롤과 "가기" 단추 40 개), 오른쪽에 끌 수 있는 지도와 그 위 단추
        fn frame(&mut self, events: Vec<Event>, dt: f64, h: &mut Hits, btn: &mut Option<egui::Rect>, map_btn: &mut Option<egui::Rect>) {
            self.t += dt;
            let input = RawInput {
                screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, egui::vec2(1024.0, 768.0))),
                time: Some(self.t),
                events,
                ..Default::default()
            };
            let _ = self.ctx.run(input, |ctx| {
                egui::SidePanel::left("l").exact_width(400.0).show(ctx, |ui| {
                    scroll(ui, "outer", 700.0, |ui| {
                        ui.label("바깥 칸");
                        scroll(ui, "objects", 300.0, |ui| {
                            for k in 0..40 {
                                ui.horizontal(|ui| {
                                    ui.label(format!("fire-{k}"));
                                    let r = ui.add(egui::Button::new("가기").min_size(egui::vec2(80.0, 44.0)));
                                    if k == 2 {
                                        *btn = Some(r.rect);
                                        if tapped(ui, &r) {
                                            h.tap += 1;
                                        }
                                        if r.clicked() {
                                            h.click += 1;
                                        }
                                        if r.is_pointer_button_down_on() && ui.input(|i| i.pointer.primary_pressed()) {
                                            h.old += 1;
                                        }
                                    }
                                });
                            }
                        });
                        for _ in 0..30 {
                            ui.label("아래 줄");
                        }
                    });
                });
                egui::CentralPanel::default().show(ctx, |ui| {
                    let (resp, _) = ui.allocate_painter(ui.available_size(), egui::Sense::click_and_drag());
                    if resp.dragged() {
                        h.map_drag += resp.drag_delta().length();
                    }
                    let r = ui.put(egui::Rect::from_min_size(resp.rect.min + egui::vec2(20.0, 20.0), egui::vec2(150.0, 48.0)), egui::Button::new("2D Goal Pose"));
                    *map_btn = Some(r.rect);
                    if tapped(ui, &r) {
                        h.tap += 100;
                    }
                });
            });
        }
    }

    fn down(p: Pos2) -> Vec<Event> {
        vec![
            Event::Touch { device_id: TouchDeviceId(1), id: TouchId(7), phase: TouchPhase::Start, pos: p, force: None },
            Event::PointerMoved(p),
            Event::PointerButton { pos: p, button: PointerButton::Primary, pressed: true, modifiers: Default::default() },
        ]
    }
    fn mv(p: Pos2) -> Vec<Event> {
        vec![Event::Touch { device_id: TouchDeviceId(1), id: TouchId(7), phase: TouchPhase::Move, pos: p, force: None }, Event::PointerMoved(p)]
    }
    fn up(p: Pos2) -> Vec<Event> {
        vec![
            Event::Touch { device_id: TouchDeviceId(1), id: TouchId(7), phase: TouchPhase::End, pos: p, force: None },
            Event::PointerButton { pos: p, button: PointerButton::Primary, pressed: false, modifiers: Default::default() },
            Event::PointerGone,
        ]
    }

    /// 손가락 하나: 누름 → (moves 만큼 dx 씩 움직임, 장마다 dt) → 뗌. same_frame 이면 누름·뗌을 한 장에
    fn gesture(target: impl Fn(&Option<egui::Rect>, &Option<egui::Rect>) -> Pos2, hold_s: f64, move_px: f32, same_frame: bool) -> (Hits, f32) {
        let mut rig = Rig::new();
        let mut h = Hits::default();
        let (mut b, mut m) = (None, None);
        for _ in 0..3 {
            rig.frame(vec![], 0.05, &mut h, &mut b, &mut m); // 자리 잡기 (앞 장 위젯 자리로 누름을 가림)
        }
        let p = target(&b, &m);
        let offset_before = rig.ctx.data(|d| d.get_temp::<(f32, f32, f32)>(Id::new(("touch_scroll", "objects")))).map(|s| s.2).unwrap_or(0.0);
        if same_frame {
            let mut ev = down(p);
            ev.extend(up(p));
            rig.frame(ev, 0.05, &mut h, &mut b, &mut m);
        } else {
            rig.frame(down(p), 0.016, &mut h, &mut b, &mut m);
            let steps = ((hold_s / 0.05).round() as usize).max(1);
            for k in 1..=steps {
                let q = p + egui::vec2(move_px * k as f32 / steps as f32, move_px * 0.5 * k as f32 / steps as f32);
                rig.frame(mv(q), hold_s / steps as f64, &mut h, &mut b, &mut m);
            }
            let q = p + egui::vec2(move_px, move_px * 0.5);
            rig.frame(up(q), 0.016, &mut h, &mut b, &mut m);
        }
        for _ in 0..2 {
            rig.frame(vec![], 0.05, &mut h, &mut b, &mut m);
        }
        let offset_after = rig.ctx.data(|d| d.get_temp::<(f32, f32, f32)>(Id::new(("touch_scroll", "objects")))).map(|s| s.2).unwrap_or(0.0);
        (h, offset_after - offset_before)
    }

    fn on_go(b: &Option<egui::Rect>, _m: &Option<egui::Rect>) -> Pos2 {
        b.expect("가기 단추").center()
    }
    fn on_map_btn(_b: &Option<egui::Rect>, m: &Option<egui::Rect>) -> Pos2 {
        m.expect("지도 단추").center()
    }

    #[test]
    fn short_tap_50ms_fires_once() {
        let (h, scrolled) = gesture(on_go, 0.05, 0.0, false);
        assert_eq!(h.tap, 1);
        assert_eq!(scrolled, 0.0);
    }

    #[test]
    fn tap_with_press_and_release_in_one_frame_fires_once() {
        // 바쁜 장: 누름·뗌이 같은 장에 — 앞 고침(누르는 순간만)은 여기서 놓쳤음
        let (h, _) = gesture(on_go, 0.0, 0.0, true);
        assert_eq!(h.tap, 1);
        assert_eq!(h.old, 0, "앞 고침은 한 장에 온 탭을 놓침 — 원인 확인");
    }

    #[test]
    fn long_press_1500ms_fires_once_where_click_does_not() {
        let (h, _) = gesture(on_go, 1.5, 0.0, false);
        assert_eq!(h.tap, 1);
        assert_eq!(h.click, 0, "egui clicked() 는 0.8 s 넘는 누름을 버림 — 원인 확인");
    }

    #[test]
    fn finger_slides_15px_and_20px_still_fires_and_list_does_not_scroll() {
        for px in [15.0, 20.0] {
            let (h, scrolled) = gesture(on_go, 0.3, px, false);
            assert_eq!(h.tap, 1, "{px} px");
            assert_eq!(h.click, 0, "egui clicked() 는 6 px 넘으면 버림 — 원인 확인 ({px} px)");
            assert_eq!(scrolled, 0.0, "끌어 굴리기가 꺼져 있어 목록이 안 굴러야 함 ({px} px)");
        }
    }

    #[test]
    fn map_button_press_is_not_eaten_by_map_drag() {
        let (h, _) = gesture(on_map_btn, 0.05, 0.0, false);
        assert_eq!(h.tap, 100);
        let (h, _) = gesture(on_map_btn, 0.4, 15.0, false);
        assert_eq!(h.tap, 100, "15 px 미끄러져도 지도 위 단추 누름");
        let (h, _) = gesture(on_map_btn, 0.0, 0.0, true);
        assert_eq!(h.tap, 100);
    }

    #[test]
    fn default_drag_to_scroll_would_steal_the_press() {
        // 원인 확인: 끌어 굴리기가 켜진 ScrollArea 안 단추를 누르면 그 장부터 칸이 "끌림" 이 됨
        let ctx = egui::Context::default();
        let mut t = 0.0;
        let mut dragged_area = false;
        let mut bt: Option<egui::Rect> = None;
        let mut run = |ev: Vec<Event>, ctx: &egui::Context, bt: &mut Option<egui::Rect>, dragged_area: &mut bool| {
            t += 0.05;
            let _ = ctx.run(RawInput { screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, egui::vec2(800.0, 600.0))), time: Some(t), events: ev, ..Default::default() }, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    egui::ScrollArea::vertical().id_source("s").max_height(200.0).show(ui, |ui| {
                        for k in 0..30 {
                            let r = ui.add(egui::Button::new(format!("b{k}")).min_size(egui::vec2(80.0, 30.0)));
                            if k == 1 {
                                *bt = Some(r.rect);
                            }
                        }
                    });
                    *dragged_area = ctx.dragged_id().is_some();
                });
            });
        };
        for _ in 0..3 {
            run(vec![], &ctx, &mut bt, &mut dragged_area);
        }
        let p = bt.unwrap().center();
        run(down(p), &ctx, &mut bt, &mut dragged_area);
        run(mv(p + egui::vec2(0.0, 3.0)), &ctx, &mut bt, &mut dragged_area);
        assert!(dragged_area, "기본 ScrollArea 는 누르자마자 끌림을 가져감");
    }
}
