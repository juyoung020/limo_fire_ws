//! 화면 모양: 밝고 평평한 캐주얼 판(흰 바탕·옅은 회색 칸·둥근 큰 단추), 뜻이 있는 색만, 글꼴 한 가족 두 굵기, 글 크기 12·14·18.
//! 물체 표지는 ISO 7010 비슷한 단순 꼴(빨간 네모 소화기, 불꽃, 초록 비상구, 사람).
use eframe::egui::{self, Color32, FontFamily, FontId, Pos2, Rect, Rounding, Shape, Stroke};

// 바탕·글
pub const BG: Color32 = Color32::from_rgb(0xFF, 0xFF, 0xFF);
pub const CARD: Color32 = Color32::from_rgb(0xF5, 0xF7, 0xFA);
pub const LINE: Color32 = Color32::from_rgb(0xE1, 0xE6, 0xEC);
pub const INK: Color32 = Color32::from_rgb(0x2B, 0x34, 0x40);
pub const MUTED: Color32 = Color32::from_rgb(0x7A, 0x85, 0x94);
// 뜻 색
pub const FIRE: Color32 = Color32::from_rgb(0xD7, 0x26, 0x3D);
pub const EXTINGUISHER: Color32 = Color32::from_rgb(0xC8, 0x10, 0x2E);
pub const OK: Color32 = Color32::from_rgb(0x1F, 0x9D, 0x55);
pub const ROBOT: Color32 = Color32::from_rgb(0xF2, 0xB7, 0x05);
pub const PATH: Color32 = Color32::from_rgb(0x2F, 0x7D, 0xD1);
pub const WARN: Color32 = Color32::from_rgb(0xE0, 0x7A, 0x1F);
pub const QUIET: Color32 = Color32::from_rgb(0x7C, 0x8D, 0xA6);

pub const R_BUTTON: f32 = 10.0;
pub const R_CARD: f32 = 12.0;

/// 글꼴: Pretendard 가 있으면 그것, 없으면 설치된 Noto Sans CJK. 굵게(600)는 "bold" 가족
pub fn install_fonts(ctx: &egui::Context, regular: &[String], bold: &[String]) {
    let mut fonts = egui::FontDefinitions::default();
    let home = std::env::var("HOME").unwrap_or_default();
    let first = |paths: &[String]| {
        paths.iter().find_map(|p| {
            let p = if let Some(rest) = p.strip_prefix("~/") { format!("{home}/{rest}") } else { p.clone() };
            std::fs::read(p).ok()
        })
    };
    if let Some(bytes) = first(regular) {
        fonts.font_data.insert("ui".into(), egui::FontData::from_owned(bytes));
        for fam in [FontFamily::Proportional, FontFamily::Monospace] {
            fonts.families.entry(fam).or_default().insert(0, "ui".into());
        }
    }
    let mut bold_list = vec![];
    if let Some(bytes) = first(bold) {
        fonts.font_data.insert("ui_bold".into(), egui::FontData::from_owned(bytes));
        bold_list.push("ui_bold".to_string());
    } else if fonts.font_data.contains_key("ui") {
        bold_list.push("ui".to_string());
    }
    // 그림 글자(▶ ■ 📍 💨 🎯)는 egui 기본 글꼴에서
    bold_list.extend(fonts.families.get(&FontFamily::Proportional).cloned().unwrap_or_default());
    fonts.families.insert(FontFamily::Name("bold".into()), bold_list);
    ctx.set_fonts(fonts);
}

pub fn font(size: f32, bold: bool) -> FontId {
    if bold { FontId::new(size, FontFamily::Name("bold".into())) } else { FontId::proportional(size) }
}

pub fn apply(ctx: &egui::Context) {
    let mut v = egui::Visuals::light();
    v.panel_fill = BG;
    v.window_fill = BG;
    v.extreme_bg_color = CARD;
    v.faint_bg_color = CARD;
    v.override_text_color = Some(INK);
    v.window_rounding = Rounding::same(R_CARD);
    v.window_shadow = egui::epaint::Shadow::NONE;
    v.popup_shadow = egui::epaint::Shadow::NONE;
    v.window_stroke = Stroke::new(1.0, LINE);
    v.selection.bg_fill = ROBOT.gamma_multiply(0.45);
    v.selection.stroke = Stroke::new(2.0, INK);
    v.hyperlink_color = PATH;
    for w in [&mut v.widgets.noninteractive, &mut v.widgets.inactive, &mut v.widgets.hovered, &mut v.widgets.active, &mut v.widgets.open] {
        w.rounding = Rounding::same(R_BUTTON);
    }
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, LINE);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, INK);
    v.widgets.inactive.weak_bg_fill = Color32::from_rgb(0xEC, 0xF0, 0xF4);
    v.widgets.inactive.bg_fill = Color32::from_rgb(0xEC, 0xF0, 0xF4);
    v.widgets.inactive.fg_stroke = Stroke::new(1.0, INK);
    // 확인 칸·단추 테두리가 흰 바탕에서 보이게
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, Color32::from_rgb(0xB8, 0xC2, 0xCE));
    v.widgets.hovered.weak_bg_fill = Color32::from_rgb(0xE0, 0xE6, 0xEE);
    v.widgets.hovered.bg_fill = Color32::from_rgb(0xE0, 0xE6, 0xEE);
    // 키보드 초점·마우스 올림은 진한 테두리로 보이게
    v.widgets.hovered.bg_stroke = Stroke::new(2.0, INK);
    v.widgets.hovered.fg_stroke = Stroke::new(1.0, INK);
    v.widgets.active.weak_bg_fill = Color32::from_rgb(0xD5, 0xDD, 0xE7);
    v.widgets.active.bg_fill = Color32::from_rgb(0xD5, 0xDD, 0xE7);
    v.widgets.active.fg_stroke = Stroke::new(1.0, INK);
    ctx.set_visuals(v);
    let mut style = (*ctx.style()).clone();
    use egui::TextStyle::*;
    style.text_styles = [
        (Small, font(12.0, false)),
        (Body, font(14.0, false)),
        (Button, font(14.0, true)),
        (Heading, font(18.0, true)),
        (Monospace, font(14.0, false)),
    ]
    .into();
    style.spacing.item_spacing = egui::vec2(10.0, 8.0);
    style.spacing.button_padding = egui::vec2(14.0, 8.0);
    style.spacing.window_margin = egui::Margin::same(14.0);
    ctx.set_style(style);
}

/// 둥근 옅은 회색 칸
pub fn card() -> egui::Frame {
    egui::Frame::none().fill(CARD).rounding(R_CARD).inner_margin(egui::Margin::same(12.0))
}

/// 물체 이름: 클래스 한국어 + 번호 ("fire-1" → "불 1")
pub fn object_name(id: &str, class: &str) -> String {
    let ko = class_ko(class);
    let num = id.rsplit('-').next().filter(|n| n.chars().all(|c| c.is_ascii_digit())).unwrap_or("");
    if num.is_empty() { ko.to_string() } else { format!("{ko} {num}") }
}

pub fn class_ko(class: &str) -> &str {
    match class {
        "fire" => "불",
        "smoke" => "연기",
        "fire_extinguisher" => "소화기",
        "exit_sign" => "비상구",
        "person" => "사람",
        "door" => "문",
        "stairs" => "계단",
        other => other,
    }
}

/// 표지 하나 (가운데 c, 한 변 s px). 단순한 흰 그림 + 뜻 색 바탕 — 색과 그림이 같이 뜻을 말함
pub fn sign_shapes(class: &str, c: Pos2, s: f32) -> Vec<Shape> {
    let r = Rect::from_center_size(c, egui::vec2(s, s));
    let w = Color32::WHITE;
    let p = |x: f32, y: f32| Pos2::new(c.x + x * s, c.y + y * s);
    let mut out = Vec::new();
    match class {
        "fire" => {
            // 둥근 빨간 네모 + 흰 불꽃(위가 뾰족한 물방울)
            out.push(Shape::rect_filled(r, s * 0.22, FIRE));
            let mut pts = vec![p(0.0, -0.34)];
            for k in 0..=10 {
                let a = std::f32::consts::PI * (k as f32 / 10.0);
                pts.push(p(0.2 * a.cos(), 0.12 + 0.2 * a.sin()));
            }
            out.push(Shape::convex_polygon(pts, w, Stroke::NONE));
            out.push(Shape::circle_filled(p(0.0, 0.16), s * 0.08, FIRE));
        }
        "fire_extinguisher" => {
            // 빨간 네모(ISO 7010 F001 꼴) + 흰 소화기 몸통·손잡이·호스
            out.push(Shape::rect_filled(r, s * 0.12, EXTINGUISHER));
            out.push(Shape::rect_filled(Rect::from_min_max(p(-0.12, -0.12), p(0.12, 0.34)), s * 0.06, w));
            out.push(Shape::rect_filled(Rect::from_min_max(p(-0.06, -0.24), p(0.06, -0.12)), 0.0, w));
            out.push(Shape::line_segment([p(0.06, -0.2), p(0.26, -0.08)], Stroke::new((s * 0.06).max(1.5), w)));
        }
        "exit_sign" => {
            // 초록 네모 + 흰 문틀과 나가는 화살
            out.push(Shape::rect_filled(r, s * 0.12, OK));
            out.push(Shape::rect_stroke(Rect::from_min_max(p(-0.3, -0.3), p(0.02, 0.32)), 0.0, Stroke::new((s * 0.07).max(1.5), w)));
            out.push(Shape::line_segment([p(-0.1, 0.0), p(0.3, 0.0)], Stroke::new((s * 0.08).max(1.5), w)));
            out.push(Shape::convex_polygon(vec![p(0.34, 0.0), p(0.2, -0.12), p(0.2, 0.12)], w, Stroke::NONE));
        }
        "person" => {
            out.push(Shape::circle_filled(c, s * 0.5, INK));
            out.push(Shape::circle_filled(p(0.0, -0.17), s * 0.11, w));
            out.push(Shape::convex_polygon(vec![p(-0.2, 0.3), p(-0.14, 0.0), p(0.14, 0.0), p(0.2, 0.3)], w, Stroke::NONE));
        }
        "door" => {
            out.push(Shape::rect_filled(r, s * 0.12, MUTED));
            out.push(Shape::rect_stroke(Rect::from_min_max(p(-0.18, -0.3), p(0.18, 0.32)), 0.0, Stroke::new((s * 0.07).max(1.5), w)));
            out.push(Shape::circle_filled(p(0.09, 0.02), s * 0.04, w));
        }
        "stairs" => {
            out.push(Shape::rect_filled(r, s * 0.12, MUTED));
            let st = Stroke::new((s * 0.07).max(1.5), w);
            out.push(Shape::line(vec![p(-0.3, 0.25), p(-0.1, 0.25), p(-0.1, 0.05), p(0.1, 0.05), p(0.1, -0.15), p(0.3, -0.15)], st));
        }
        "smoke" => {
            out.push(Shape::circle_filled(c, s * 0.5, QUIET));
            for (x, y, rr) in [(-0.15, 0.05, 0.14), (0.05, -0.05, 0.17), (0.18, 0.08, 0.12)] {
                out.push(Shape::circle_filled(p(x, y), s * rr, w));
            }
        }
        _ => {
            out.push(Shape::circle_filled(c, s * 0.42, MUTED));
            out.push(Shape::circle_filled(c, s * 0.12, w));
        }
    }
    out
}

/// 열화상 색 막대 (낮음 → 높음)
pub fn heat_bar(painter: &egui::Painter, r: Rect) {
    let n = 32;
    for k in 0..n {
        let t = k as f32 / (n - 1) as f32;
        let c = crate::subs::heat(t);
        let x0 = r.left() + r.width() * k as f32 / n as f32;
        let x1 = r.left() + r.width() * (k + 1) as f32 / n as f32;
        painter.rect_filled(Rect::from_min_max(Pos2::new(x0, r.top()), Pos2::new(x1 + 0.5, r.bottom())), 0.0, Color32::from_rgb(c[0], c[1], c[2]));
    }
}
