//! 위에서 본 2D 화면(RViz TopDownOrtho 와 같은 보기)에 그리는 도구: 좌표 바꾸기, 높이(z) 순으로 쌓는 그림 목록, 도형.
use eframe::egui::{self, epaint, Color32, Pos2, Rect, Shape, Stroke};

use crate::tf::Iso;

#[derive(Clone, Copy)]
pub struct View {
    pub center: [f64; 2],
    /// px / m
    pub scale: f32,
    /// 화면 회전(rad)
    pub angle: f32,
    pub rect: Rect,
}

impl View {
    pub fn to_screen(&self, p: [f64; 2]) -> Pos2 {
        let dx = p[0] - self.center[0];
        let dy = p[1] - self.center[1];
        let (s, c) = (-(self.angle as f64)).sin_cos();
        let rx = dx * c - dy * s;
        let ry = dx * s + dy * c;
        let k = self.scale as f64;
        Pos2::new(self.rect.center().x + (rx * k) as f32, self.rect.center().y - (ry * k) as f32)
    }
    pub fn to_world(&self, q: Pos2) -> [f64; 2] {
        let k = self.scale as f64;
        let rx = (q.x - self.rect.center().x) as f64 / k;
        let ry = -(q.y - self.rect.center().y) as f64 / k;
        let (s, c) = (self.angle as f64).sin_cos();
        [self.center[0] + rx * c - ry * s, self.center[1] + rx * s + ry * c]
    }
    pub fn px(&self, m: f64) -> f32 {
        (m * self.scale as f64) as f32
    }
}

/// 높이 순으로 쌓아 그리는 그림 목록 (RViz 의 깊이 비교 대신: 높은 것이 위)
#[derive(Default)]
pub struct Layers {
    items: Vec<(f64, u32, Shape)>,
    order: u32,
}

impl Layers {
    pub fn push(&mut self, z: f64, s: Shape) {
        self.order += 1;
        self.items.push((z, self.order, s));
    }
    pub fn finish(mut self) -> Vec<Shape> {
        self.items.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal).then(a.1.cmp(&b.1)));
        self.items.into_iter().map(|(_, _, s)| s).collect()
    }
}

pub fn rgba_f(r: f32, g: f32, b: f32, a: f32) -> Color32 {
    let c = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    Color32::from_rgba_unmultiplied(c(r), c(g), c(b), c(a))
}

pub fn rgb_a(c: [u8; 3], a: f32) -> Color32 {
    Color32::from_rgba_unmultiplied(c[0], c[1], c[2], (a.clamp(0.0, 1.0) * 255.0) as u8)
}

/// 2D 볼록 껍질 (단조 사슬)
pub fn hull(mut p: Vec<Pos2>) -> Vec<Pos2> {
    if p.len() < 3 {
        return p;
    }
    p.sort_by(|a, b| a.x.partial_cmp(&b.x).unwrap().then(a.y.partial_cmp(&b.y).unwrap()));
    let cross = |o: Pos2, a: Pos2, b: Pos2| (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    let mut lo: Vec<Pos2> = Vec::new();
    for &q in &p {
        while lo.len() >= 2 && cross(lo[lo.len() - 2], lo[lo.len() - 1], q) <= 0.0 {
            lo.pop();
        }
        lo.push(q);
    }
    let mut up: Vec<Pos2> = Vec::new();
    for &q in p.iter().rev() {
        while up.len() >= 2 && cross(up[up.len() - 2], up[up.len() - 1], q) <= 0.0 {
            up.pop();
        }
        up.push(q);
    }
    lo.pop();
    up.pop();
    lo.extend(up);
    lo
}

/// 상자(가운데 iso, 크기 sx·sy·sz)를 위에서 본 볼록 다각형
pub fn box_shape(v: &View, iso: &Iso, s: [f64; 3], fill: Color32) -> Shape {
    let mut pts = Vec::with_capacity(8);
    for dx in [-0.5, 0.5] {
        for dy in [-0.5, 0.5] {
            for dz in [-0.5, 0.5] {
                let p = iso.apply([dx * s[0], dy * s[1], dz * s[2]]);
                pts.push(v.to_screen([p[0], p[1]]));
            }
        }
    }
    Shape::convex_polygon(hull(pts), fill, Stroke::NONE)
}

/// 타원(반지름 rx·ry, 방향 yaw)
pub fn ellipse(v: &View, c: [f64; 2], rx: f64, ry: f64, yaw: f64, fill: Color32, stroke: Stroke) -> Shape {
    let n = 32;
    let (s, co) = yaw.sin_cos();
    let pts: Vec<Pos2> = (0..n)
        .map(|k| {
            let a = k as f64 / n as f64 * std::f64::consts::TAU;
            let (x, y) = (rx * a.cos(), ry * a.sin());
            v.to_screen([c[0] + x * co - y * s, c[1] + x * s + y * co])
        })
        .collect();
    Shape::convex_polygon(pts, fill, stroke)
}

/// 부채꼴 (꼭짓점 c, 방향 yaw, 반각 half, 반지름 r)
pub fn fan(v: &View, c: [f64; 2], yaw: f64, half: f64, r: f64, fill: Color32) -> Shape {
    let n = 16;
    let mut pts = vec![v.to_screen(c)];
    for k in 0..=n {
        let a = yaw - half + 2.0 * half * k as f64 / n as f64;
        pts.push(v.to_screen([c[0] + r * a.cos(), c[1] + r * a.sin()]));
    }
    Shape::convex_polygon(pts, fill, Stroke::NONE)
}

/// 화살표 (꼬리 a → 머리 b, 세상 좌표): 몸통 굵기 shaft_w(m, 0 이면 1 px 선), 머리 길이·폭(m)
pub fn arrow(v: &View, a: [f64; 2], b: [f64; 2], shaft_w: f64, head_len: f64, head_w: f64, color: Color32, out: &mut Vec<Shape>) {
    let d = [b[0] - a[0], b[1] - a[1]];
    let len = (d[0] * d[0] + d[1] * d[1]).sqrt();
    if len < 1e-9 {
        return;
    }
    let u = [d[0] / len, d[1] / len];
    let n = [-u[1], u[0]];
    let hl = head_len.min(len);
    let neck = [b[0] - u[0] * hl, b[1] - u[1] * hl];
    if shaft_w > 0.0 && v.px(shaft_w) >= 1.0 {
        let h = shaft_w / 2.0;
        let q = |p: [f64; 2], s: f64| v.to_screen([p[0] + n[0] * s, p[1] + n[1] * s]);
        out.push(Shape::convex_polygon(vec![q(a, -h), q(neck, -h), q(neck, h), q(a, h)], color, Stroke::NONE));
    } else {
        out.push(Shape::line_segment([v.to_screen(a), v.to_screen(neck)], Stroke::new(1.0, color)));
    }
    let hw = head_w / 2.0;
    out.push(Shape::convex_polygon(
        vec![
            v.to_screen([neck[0] + n[0] * hw, neck[1] + n[1] * hw]),
            v.to_screen(b),
            v.to_screen([neck[0] - n[0] * hw, neck[1] - n[1] * hw]),
        ],
        color,
        Stroke::NONE,
    ));
}

/// 납작한 화살표(선 셋) — RViz "Arrow (Flat)"
pub fn flat_arrow(v: &View, p: [f64; 2], yaw: f64, len: f64, color: Color32, out: &mut Vec<Shape>) {
    let tip = [p[0] + len * yaw.cos(), p[1] + len * yaw.sin()];
    let st = Stroke::new(1.0, color);
    out.push(Shape::line_segment([v.to_screen(p), v.to_screen(tip)], st));
    for s in [-1.0, 1.0] {
        let a = yaw + std::f64::consts::PI + s * 0.5;
        let w = [tip[0] + 0.3 * len * a.cos(), tip[1] + 0.3 * len * a.sin()];
        out.push(Shape::line_segment([v.to_screen(tip), v.to_screen(w)], st));
    }
}

/// 사각 점들 하나의 메시로 (라이다·점구름·CUBE_LIST 를 가볍게)
pub fn points_mesh(pts: &[(Pos2, Color32)], half_px: f32) -> Shape {
    let mut m = epaint::Mesh::default();
    m.reserve_triangles(pts.len() * 2);
    m.reserve_vertices(pts.len() * 4);
    for (p, c) in pts {
        let r = Rect::from_center_size(*p, egui::vec2(half_px * 2.0, half_px * 2.0));
        m.add_colored_rect(r, *c);
    }
    Shape::mesh(m)
}

/// 텍스처 붙인 네모 (세상 좌표의 네 꼭짓점, uv 는 왼위·오위·오아·왼아)
pub fn textured_quad(tex: egui::TextureId, corners: [Pos2; 4], tint: Color32) -> Shape {
    let mut m = epaint::Mesh::with_texture(tex);
    let uv = [Pos2::new(0.0, 0.0), Pos2::new(1.0, 0.0), Pos2::new(1.0, 1.0), Pos2::new(0.0, 1.0)];
    for k in 0..4 {
        m.vertices.push(epaint::Vertex { pos: corners[k], uv: uv[k], color: tint });
    }
    m.add_triangle(0, 1, 2);
    m.add_triangle(0, 2, 3);
    Shape::mesh(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn view_roundtrip() {
        let v = View { center: [1.0, 2.0], scale: 50.0, angle: 0.7, rect: Rect::from_min_size(Pos2::ZERO, egui::vec2(800.0, 600.0)) };
        let p = [3.5, -1.25];
        let q = v.to_world(v.to_screen(p));
        assert!((q[0] - p[0]).abs() < 1e-3 && (q[1] - p[1]).abs() < 1e-3);
        // 회전 없으면 +x 는 오른쪽, +y 는 위
        let v0 = View { angle: 0.0, ..v };
        let a = v0.to_screen([2.0, 2.0]);
        let b = v0.to_screen([1.0, 3.0]);
        assert!(a.x > v0.rect.center().x && b.y < v0.rect.center().y);
    }
    #[test]
    fn hull_square() {
        let h = hull(vec![Pos2::new(0., 0.), Pos2::new(1., 0.), Pos2::new(0.5, 0.5), Pos2::new(1., 1.), Pos2::new(0., 1.)]);
        assert_eq!(h.len(), 4);
    }
}
