//! 지도 위에 그리기: 표시(display)마다 모양을 만들고, 물체는 표지 꼴로, 이름표는 겹치지 않게.

use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke, TextureOptions};

use crate::app::App;
use crate::config::DisplayKind;
use crate::draw::{self, Layers, View};
use crate::robot::{self, Shape as RShape};
use crate::scene::*;
use crate::theme;
use crate::tf::Iso;

pub(crate) fn c32(c: &r2r::std_msgs::msg::ColorRGBA) -> Color32 {
    draw::rgba_f(c.r, c.g, c.b, c.a)
}

impl App {
    fn icon(&mut self, ctx: &egui::Context, uri: &str) -> Option<egui::TextureId> {
        if let Some(t) = self.icon_tex.get(uri) {
            return t.as_ref().map(|t| t.id());
        }
        let tex = (|| {
            let obj = robot::resolve_uri(uri)?;
            // .mtl 의 map_Kd, 없으면 같은 이름 .png
            let mut png = obj.with_extension("png");
            if let Ok(mtl) = std::fs::read_to_string(obj.with_extension("mtl")) {
                if let Some(l) = mtl.lines().find(|l| l.trim_start().starts_with("map_Kd")) {
                    if let Some(f) = l.split_whitespace().nth(1) {
                        png = obj.with_file_name(f);
                    }
                }
            }
            let img = image::open(&png).ok()?.to_rgba8();
            let ci = egui::ColorImage::from_rgba_unmultiplied([img.width() as usize, img.height() as usize], img.as_raw());
            Some(ctx.load_texture(uri.to_string(), ci, TextureOptions::LINEAR))
        })();
        let id = tex.as_ref().map(|t| t.id());
        self.icon_tex.insert(uri.to_string(), tex);
        id
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn draw_display(
        &mut self,
        ctx: &egui::Context,
        sc: &Scene,
        i: usize,
        v: &View,
        layers: &mut Layers,
        overlays: &mut Vec<(usize, r2r::rviz_2d_overlay_msgs::msg::OverlayText)>,
    ) {
        let d = self.cfg.displays[i].clone();
        let fixed = self.cfg.fixed_frame.clone();
        let color = |a: f32| draw::rgb_a(d.color.unwrap_or([255, 255, 255]), a);
        match (&d.kind, &sc.data[i]) {
            (DisplayKind::Grid, _) => {
                let frame = if d.frame.is_empty() { fixed.clone() } else { d.frame.clone() };
                let Some(f) = sc.tf.lookup(&fixed, &frame, 0) else { return };
                let n = d.cell_count as f64;
                let c = d.cell_size as f64;
                let half = n * c / 2.0;
                let st = Stroke::new(1.0, color(d.alpha));
                for k in 0..=d.cell_count {
                    let o = -half + k as f64 * c;
                    for (a, b) in [([o, -half], [o, half]), ([-half, o], [half, o])] {
                        let pa = f.apply([a[0], a[1], 0.0]);
                        let pb = f.apply([b[0], b[1], 0.0]);
                        layers.push(-1e6, Shape::line_segment([v.to_screen([pa[0], pa[1]]), v.to_screen([pb[0], pb[1]])], st));
                    }
                }
            }
            (DisplayKind::Map, Data::Map(m)) => {
                // 텍스처 올리기 (바뀐 칸만)
                let need_full = match self.map_tex.get(&i) {
                    Some((_, _, w, h)) => m.full || *w != m.w || *h != m.h,
                    None => true,
                };
                let ver = self.map_tex.get(&i).map(|t| t.1).unwrap_or(0);
                if need_full || ver != m.version {
                    if need_full || m.patches.is_empty() {
                        let ci = egui::ColorImage::from_rgba_unmultiplied([m.w as usize, m.h as usize], &m.rgba);
                        let t = ctx.load_texture(format!("map{i}"), ci, TextureOptions::NEAREST);
                        self.map_tex.insert(i, (t, m.version, m.w, m.h));
                    } else if let Some((t, vv, _, _)) = self.map_tex.get_mut(&i) {
                        for p in &m.patches {
                            let mut sub = vec![0u8; (p[2] * p[3] * 4) as usize];
                            for r in 0..p[3] {
                                let src = (((p[1] + r) * m.w + p[0]) * 4) as usize;
                                let dst = (r * p[2] * 4) as usize;
                                sub[dst..dst + (p[2] * 4) as usize].copy_from_slice(&m.rgba[src..src + (p[2] * 4) as usize]);
                            }
                            let ci = egui::ColorImage::from_rgba_unmultiplied([p[2] as usize, p[3] as usize], &sub);
                            t.set_partial([p[0] as usize, p[1] as usize], ci, TextureOptions::NEAREST);
                        }
                        *vv = m.version;
                    }
                    // 화면 스레드만 지도를 바꾸지 않으므로 patches·full 은 ROS 쪽에서 덮인다 — 여기서는 판(version)만 본다
                }
                let Some(f) = sc.tf.lookup(&fixed, &m.frame, 0) else { return };
                let o = f.mul(&m.origin);
                let (wm, hm) = (m.w as f64 * m.res, m.h as f64 * m.res);
                let cs = [[0.0, 0.0], [wm, 0.0], [wm, hm], [0.0, hm]].map(|c| {
                    let p = o.apply([c[0], c[1], 0.0]);
                    v.to_screen([p[0], p[1]])
                });
                let a = (d.alpha.clamp(0.0, 1.0) * 255.0) as u8;
                if let Some((t, _, _, _)) = self.map_tex.get(&i) {
                    let z = if d.draw_behind { -1e7 } else { o.t[2] - 1e-3 * (100 - i.min(100)) as f64 };
                    layers.push(z, draw::textured_quad(t.id(), cs, Color32::from_white_alpha(a)));
                }
            }
            (DisplayKind::Path, Data::Path(p)) => {
                let Some(f) = sc.tf.lookup(&fixed, &p.frame, p.stamp) else { return };
                let pts: Vec<[f64; 3]> = p.poses.iter().map(|q| f.apply(q.t)).collect();
                let col = color(d.alpha);
                let z = pts.first().map(|q| q[2]).unwrap_or(0.0) + 0.001;
                if pts.len() >= 2 {
                    let w = if d.line_width > 0.0 { v.px(d.line_width as f64).max(1.0) } else { 1.0 };
                    layers.push(z, Shape::line(pts.iter().map(|q| v.to_screen([q[0], q[1]])).collect(), Stroke::new(w, col)));
                }
                if d.pose_arrows {
                    let mut out = Vec::new();
                    for q in &p.poses {
                        let g = f.mul(q);
                        let yaw = g.yaw();
                        let a = [g.t[0], g.t[1]];
                        let b = [a[0] + 0.04 * yaw.cos(), a[1] + 0.04 * yaw.sin()];
                        draw::arrow(v, a, b, 0.005, 0.02, 0.02, Color32::from_rgb(255, 85, 255), &mut out);
                    }
                    for s in out {
                        layers.push(z, s);
                    }
                }
            }
            (DisplayKind::PoseArray, Data::PoseArray(p)) if d.fov_deg > 0.0 => {
                // 레이더: 끊기면(sensors.stale_s) 마지막 표적을 남기지 않는다 — 옛 점이 지금 사람처럼 보이지 않게
                if sc.status[i].last.map_or(true, |t| t.elapsed().as_secs_f64() > self.cfg.panels.sensors.stale_s) {
                    return;
                }
                let Some(f) = sc.tf.lookup(&fixed, &p.frame, p.stamp) else { return };
                let col = color(d.alpha);
                let o = [f.t[0], f.t[1]];
                let (half, view) = ((d.fov_deg as f64 / 2.0).to_radians(), d.view_m as f64);
                layers.push(f.t[2], draw::fan(v, o, f.yaw(), half, view, col.gamma_multiply(0.10)));
                let mut edge = vec![v.to_screen(o)];
                edge.extend((0..=24).map(|k| {
                    let a = f.yaw() - half + 2.0 * half * k as f64 / 24.0;
                    v.to_screen([o[0] + view * a.cos(), o[1] + view * a.sin()])
                }));
                edge.push(edge[0]);
                layers.push(f.t[2] + 0.001, Shape::line(edge, Stroke::new(1.5, col.gamma_multiply(0.6))));
                for q in &p.poses {
                    let g = f.mul(q);
                    let at = v.to_screen([g.t[0], g.t[1]]);
                    let dist = (q.t[0].powi(2) + q.t[1].powi(2)).sqrt();
                    // 수색이 세는 거리(view_m) 밖은 옅게
                    let c = if dist <= view { col } else { col.gamma_multiply(0.5) };
                    layers.push(260.0, Shape::line_segment([v.to_screen(o), at], Stroke::new(2.0, c.gamma_multiply(0.6))));
                    layers.push(303.0, Shape::circle_filled(at, 9.0, c));
                    layers.push(303.1, Shape::circle_stroke(at, 9.0, Stroke::new(2.0, Color32::WHITE)));
                    let t = ctx.fonts(|fo| fo.layout_no_wrap(format!("{} {:.1} m", d.label, dist), theme::font(13.0, true), Color32::WHITE));
                    let r = Rect::from_min_size(at + egui::vec2(13.0, -0.5 * t.size().y - 2.0), t.size() + egui::vec2(10.0, 4.0));
                    layers.push(304.0, Shape::rect_filled(r, 6.0, c));
                    layers.push(304.1, Shape::galley(r.min + egui::vec2(5.0, 2.0), t, Color32::WHITE));
                }
            }
            (DisplayKind::PoseArray, Data::PoseArray(p)) => {
                let Some(f) = sc.tf.lookup(&fixed, &p.frame, p.stamp) else { return };
                let col = color(d.alpha);
                for q in &p.poses {
                    let g = f.mul(q);
                    let yaw = g.yaw();
                    let a = [g.t[0], g.t[1]];
                    let l = d.length as f64;
                    let b = [a[0] + l * yaw.cos(), a[1] + l * yaw.sin()];
                    let mut out = Vec::new();
                    draw::arrow(v, a, b, l * 0.1, l * 0.3, l * 0.2, col, &mut out);
                    // 레이더 표적은 점으로도 (작은 화면 배율에서 화살표만으로는 안 보임): 테두리 원 6 px
                    out.push(Shape::circle_filled(v.to_screen(a), 6.0, col));
                    out.push(Shape::circle_stroke(v.to_screen(a), 6.0, Stroke::new(1.5, Color32::WHITE)));
                    for s in out {
                        layers.push(g.t[2], s);
                    }
                }
            }
            (DisplayKind::Patrol, Data::Patrol(pd)) => {
                // 순찰점: 번호 핀(1, 2, 3…) + 도는 순서 선(끝 → 처음), 지금 가는 점은 초록, 막 누른 자리는 빈 핀
                let mut pts: Vec<Pos2> = Vec::new();
                if !pd.pts.is_empty() {
                    let frame = if pd.frame.is_empty() { fixed.clone() } else { pd.frame.clone() };
                    let Some(f) = sc.tf.lookup(&fixed, &frame, 0) else { return };
                    pts = pd.pts.iter().map(|q| { let w = f.apply([q[0], q[1], 0.0]); v.to_screen([w[0], w[1]]) }).collect();
                }
                // 지금 가는 점: 순찰 노드 마커의 초록 점, 없으면 (임무 BT 순찰 중) 주행 계획 끝에 가장 가까운 점
                let mut target = pd.target.filter(|t| *t < pts.len());
                if target.is_none() && sc.patrol.on() {
                    if let Some((pf, e)) = &pd.plan_end {
                        if let Some(f) = sc.tf.lookup(&fixed, if pf.is_empty() { &fixed } else { pf }, 0) {
                            let w = f.apply([e[0], e[1], 0.0]);
                            let ps = v.to_screen([w[0], w[1]]);
                            target = pts.iter().enumerate().map(|(k, q)| (k, q.distance(ps))).filter(|(_, d)| *d <= v.px(0.6).max(6.0))
                                .min_by(|a, b| a.1.total_cmp(&b.1)).map(|(k, _)| k);
                        }
                    }
                }
                let clicks: Vec<Pos2> = sc.patrol.clicks.iter().map(|q| v.to_screen(*q)).collect();
                let all: Vec<Pos2> = pts.iter().chain(clicks.iter()).copied().collect();
                let col = theme::WARN;
                let faint = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 170);
                // 구간: 계획기가 낸 실제 경로(벽을 돌아감)를 얇게, 못 구한 구간만 점선 직선 + "경로 없음", 아직 묻는 중이면 옅은 점선
                let pf = if pd.frame.is_empty() { fixed.clone() } else { pd.frame.clone() };
                let to_scr = sc.tf.lookup(&fixed, &pf, 0);
                let dashed = |a: Pos2, b: Pos2, st: Stroke, layers: &mut Layers| {
                    let len = a.distance(b);
                    let n = (len / 10.0).ceil().max(1.0) as usize;
                    for k in (0..n).step_by(2) {
                        let t0 = k as f32 / n as f32;
                        let t1 = ((k + 1) as f32 / n as f32).min(1.0);
                        layers.push(250.0, Shape::line_segment([a.lerp(b, t0), a.lerp(b, t1)], st));
                    }
                };
                let n = pts.len();
                for (k, sg) in sc.patrol.segs.iter().enumerate() {
                    if k >= n {
                        break;
                    }
                    let (a, b) = (pts[k], pts[(k + 1) % n]);
                    match (&sg.path, &to_scr) {
                        (SegPath::Ok(path), Some(f)) => {
                            let line: Vec<Pos2> = path.iter().map(|q| { let w = f.apply([q[0], q[1], 0.0]); v.to_screen([w[0], w[1]]) }).collect();
                            layers.push(250.0, Shape::line(line, Stroke::new(2.5, faint)));
                        }
                        (SegPath::NoPath, _) => {
                            dashed(a, b, Stroke::new(2.5, theme::FIRE), layers);
                            let mid = a.lerp(b, 0.5);
                            let g = ctx.fonts(|fo| fo.layout_no_wrap("경로 없음".to_string(), theme::font(12.0, true), Color32::WHITE));
                            let r = Rect::from_center_size(mid, g.size() + egui::vec2(10.0, 4.0));
                            // 물체 이름표(301~302)보다 위 — 막힌 구간은 꼭 보여야 함
                            layers.push(310.0, Shape::rect_filled(r, 6.0, theme::FIRE));
                            layers.push(311.0, Shape::galley(r.min + egui::vec2(5.0, 2.0), g, Color32::WHITE));
                        }
                        _ => dashed(a, b, Stroke::new(1.5, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110)), layers),
                    }
                }
                // 계획 구간이 아직 없으면(점 하나 · 계획기가 꺼짐) 옅은 점선으로 차례만
                if sc.patrol.segs.is_empty() && n > 1 {
                    for k in 0..n - 1 {
                        dashed(pts[k], pts[k + 1], Stroke::new(1.5, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110)), layers);
                    }
                }
                // 막 누른 자리까지 (받기 전) 옅은 점선
                if !clicks.is_empty() {
                    let mut prev = pts.last().copied();
                    for c in &clicks {
                        if let Some(p) = prev {
                            dashed(p, *c, Stroke::new(1.5, Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 110)), layers);
                        }
                        prev = Some(*c);
                    }
                }
                // 지금 가는 구간: 실제 주행 경로(/plan · /explore/plan_path)를 굵게 (순찰 중 · 3 s 안에 받은 것만)
                if let Some((ff, path, t)) = &pd.plan {
                    if sc.patrol.on() && t.elapsed().as_secs_f32() < 3.0 {
                        if let Some(f) = sc.tf.lookup(&fixed, if ff.is_empty() { &fixed } else { ff }, 0) {
                            let line: Vec<Pos2> = path.iter().map(|q| { let w = f.apply([q[0], q[1], 0.0]); v.to_screen([w[0], w[1]]) }).collect();
                            if line.len() > 1 {
                                layers.push(251.0, Shape::line(line, Stroke::new(5.0, col)));
                            }
                        }
                    }
                }
                let r = 12.0;
                for (k, c) in all.iter().enumerate() {
                    let temp = k >= pts.len();
                    let now = target == Some(k);
                    let fill = if now { theme::OK } else if temp { Color32::WHITE } else { col };
                    let rr = if now { r + 3.0 } else { r };
                    // 핀: 아래 꼭지(그 자리) + 위 동그라미
                    let head = *c + egui::vec2(0.0, -rr - 8.0);
                    layers.push(260.0, Shape::convex_polygon(vec![*c, head + egui::vec2(-rr * 0.6, rr * 0.6), head + egui::vec2(rr * 0.6, rr * 0.6)], fill, Stroke::NONE));
                    layers.push(260.0, Shape::circle_filled(head, rr, fill));
                    layers.push(261.0, Shape::circle_stroke(head, rr, Stroke::new(2.0, if temp { col } else { Color32::WHITE })));
                    if now {
                        layers.push(259.0, Shape::circle_stroke(head, rr + 5.0, Stroke::new(2.0, theme::OK)));
                    }
                    let txt = format!("{}", k + 1);
                    let galley = ctx.fonts(|fo| fo.layout_no_wrap(txt, theme::font(13.0, true), if temp { col } else { Color32::WHITE }));
                    let gp = head - galley.size() / 2.0;
                    layers.push(262.0, Shape::galley(gp, galley, Color32::WHITE));
                }
            }
            (DisplayKind::Objects, Data::Objects(o)) => {
                // 물체 지도를 피난 안내도의 표지 꼴로: 클래스별 단순 표지(ISO 7010 비슷) + 겹치지 않는 이름표(이름·로봇에서 거리)
                let Some(f) = sc.tf.lookup(&fixed, &o.frame, 0) else { return };
                let robot = sc.tf.lookup(&fixed, &self.cfg.view.target_frame, 0).map(|r| [r.t[0], r.t[1]]);
                let size = v.px(0.45).clamp(20.0, 38.0);
                let mut taken: Vec<Rect> = Vec::new();
                let mut items: Vec<(Pos2, &ObjectEntry, [f64; 3])> = o
                    .objects
                    .iter()
                    .map(|e| {
                        let p = f.apply(e.pos);
                        (v.to_screen([p[0], p[1]]), e, p)
                    })
                    .collect();
                // 불이 먼저 자리를 잡게
                items.sort_by_key(|(_, e, _)| if e.class == "fire" { 0 } else { 1 });
                for (c, e, _) in &items {
                    if e.class == "fire" {
                        // 위험 반경 1 m (object_map fire_zone_radius 와 같은 값)
                        let r = v.px(1.0);
                        layers.push(-1.0, Shape::circle_filled(*c, r, Color32::from_rgba_unmultiplied(215, 38, 61, 36)));
                        layers.push(-1.0, Shape::circle_stroke(*c, r, Stroke::new(1.5, Color32::from_rgba_unmultiplied(215, 38, 61, 140))));
                    }
                    for s in theme::sign_shapes(&e.class, *c, size) {
                        layers.push(300.0, s);
                    }
                    taken.push(Rect::from_center_size(*c, egui::vec2(size, size)));
                }
                for (c, e, p) in &items {
                    let dist = robot.map(|r| ((p[0] - r[0]).powi(2) + (p[1] - r[1]).powi(2)).sqrt());
                    let text = match dist {
                        Some(dd) => format!("{}  {:.1} m", theme::object_name(&e.id, &e.class), dd),
                        None => theme::object_name(&e.id, &e.class),
                    };
                    let galley = ctx.fonts(|fo| fo.layout_no_wrap(text, theme::font(12.0, true), theme::INK));
                    let sz = galley.size() + egui::vec2(10.0, 4.0);
                    let off = size / 2.0 + 4.0;
                    let cands = [
                        Rect::from_min_size(*c + egui::vec2(off, -sz.y / 2.0), sz),
                        Rect::from_min_size(*c + egui::vec2(-off - sz.x, -sz.y / 2.0), sz),
                        Rect::from_min_size(*c + egui::vec2(-sz.x / 2.0, -off - sz.y), sz),
                        Rect::from_min_size(*c + egui::vec2(-sz.x / 2.0, off), sz),
                    ];
                    // 다른 이름표·표지와 안 겹치는 첫 자리, 없으면 이름표를 숨김(표지는 남김)
                    if let Some(r) = cands.into_iter().find(|r| v.rect.contains_rect(*r) && !taken.iter().any(|t| t.intersects(*r))) {
                        taken.push(r);
                        let sel = self.selected_obj.as_deref() == Some(e.id.as_str());
                        let fill = if sel { theme::ROBOT } else { Color32::from_rgba_unmultiplied(255, 255, 255, 235) };
                        layers.push(301.0, Shape::rect_filled(r, 6.0, fill));
                        layers.push(301.0, Shape::rect_stroke(r, 6.0, Stroke::new(1.0, theme::LINE)));
                        layers.push(302.0, Shape::galley(r.min + egui::vec2(5.0, 2.0), galley, theme::INK));
                    }
                    if self.selected_obj.as_deref() == Some(e.id.as_str()) {
                        layers.push(303.0, Shape::circle_stroke(*c, size * 0.85, Stroke::new(3.0, theme::ROBOT)));
                    }
                }
            }
            (DisplayKind::Polygon, Data::Poly(p)) => {
                let Some(f) = sc.tf.lookup(&fixed, &p.frame, p.stamp) else { return };
                if p.pts.len() >= 2 {
                    let mut s: Vec<Pos2> = p.pts.iter().map(|q| {
                        let w = f.apply(*q);
                        v.to_screen([w[0], w[1]])
                    }).collect();
                    s.push(s[0]);
                    layers.push(f.t[2] + 0.002, Shape::line(s, Stroke::new(1.0, color(d.alpha))));
                }
            }
            (DisplayKind::ParticleCloud, Data::Particles(p)) => {
                let Some(f) = sc.tf.lookup(&fixed, &p.frame, p.stamp) else { return };
                let maxw = p.poses.iter().map(|x| x.1).fold(0.0f64, f64::max).max(1e-12);
                let col = color(d.alpha);
                let mut out = Vec::with_capacity(p.poses.len() * 3);
                for (q, w) in &p.poses {
                    let g = f.mul(q);
                    let len = d.min_length as f64 + (d.length - d.min_length) as f64 * (w / maxw);
                    draw::flat_arrow(v, [g.t[0], g.t[1]], g.yaw(), len, col, &mut out);
                }
                for s in out {
                    layers.push(0.01, s);
                }
            }
            (DisplayKind::PoseCov, Data::PoseCov(p)) => {
                let Some(f) = sc.tf.lookup(&fixed, &p.frame, p.stamp) else { return };
                let g = f.mul(&p.pose);
                let yaw = g.yaw();
                let a = [g.t[0], g.t[1]];
                let z = g.t[2] + 0.02;
                if d.covariance {
                    // 위치 1σ 타원 (x·y 2×2 공분산의 고유값)
                    let (cxx, cxy, cyy) = (p.cov[0], p.cov[1], p.cov[7]);
                    let tr = cxx + cyy;
                    let det = cxx * cyy - cxy * cxy;
                    let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
                    let (l1, l2) = (tr / 2.0 + disc, (tr / 2.0 - disc).max(0.0));
                    let ang = 0.5 * (2.0 * cxy).atan2(cxx - cyy) + f.yaw();
                    layers.push(z - 0.01, draw::ellipse(v, a, l1.sqrt(), l2.sqrt(), ang, Color32::from_rgba_unmultiplied(120, 120, 120, 77), Stroke::NONE));
                    // 방향 1σ 부채꼴 (Offset 1 m)
                    let sy = p.cov[35].max(0.0).sqrt();
                    if sy > 0.0 {
                        layers.push(z - 0.005, draw::fan(v, a, yaw, sy.min(std::f64::consts::PI), 1.0, Color32::from_rgba_unmultiplied(255, 255, 127, 90)));
                    }
                }
                let mut out = Vec::new();
                draw::arrow(v, a, [a[0] + 0.4 * yaw.cos(), a[1] + 0.4 * yaw.sin()], 0.06, 0.1, 0.2, color(d.alpha), &mut out);
                for s in out {
                    layers.push(z, s);
                }
            }
            (DisplayKind::LaserScan, Data::Scan(s)) => {
                let Some(f) = sc.tf.lookup(&fixed, &s.frame, s.stamp) else { return };
                let col = color(d.alpha);
                let pts: Vec<(Pos2, Color32)> = s.pts.iter().map(|q| {
                    let w = f.apply(*q);
                    (v.to_screen([w[0], w[1]]), col)
                }).collect();
                layers.push(f.t[2], draw::points_mesh(&pts, d.point_px / 2.0));
            }
            (DisplayKind::PointCloud2, Data::Cloud(c)) => {
                let Some(f) = sc.tf.lookup(&fixed, &c.frame, c.stamp) else { return };
                let a = (d.alpha * 255.0) as u8;
                let mut pts: Vec<(f64, Pos2, Color32)> = c.pts.iter().zip(c.colors.iter()).map(|(q, col)| {
                    let w = f.apply([q[0] as f64, q[1] as f64, q[2] as f64]);
                    (w[2], v.to_screen([w[0], w[1]]), Color32::from_rgba_unmultiplied(col[0], col[1], col[2], a))
                }).collect();
                // 위에서 보므로 높은 점이 위에
                pts.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
                let zs = pts.last().map(|x| x.0).unwrap_or(0.0);
                let flat: Vec<(Pos2, Color32)> = pts.into_iter().map(|x| (x.1, x.2)).collect();
                layers.push(zs, draw::points_mesh(&flat, d.point_px / 2.0));
            }
            (DisplayKind::Range, Data::Range(r)) => {
                let Some(f) = sc.tf.lookup(&fixed, &r.frame, r.stamp) else { return };
                // 메아리 없음(+inf, REP-117)은 그리지 않음 — RViz Range 표시와 같음. 숫자는 영상 칸 아래 센서 칸 한 곳에만
                if !r.range.is_finite() {
                    return;
                }
                let range = r.range.min(r.max) as f64;
                let o = [f.t[0], f.t[1]];
                let near = range < self.cfg.panels.sensors.near_m;
                let col = if near { theme::WARN } else { color(1.0) };
                layers.push(f.t[2], draw::fan(v, o, f.yaw(), r.fov as f64 / 2.0, range, col.gamma_multiply(0.35)));

                let arc: Vec<Pos2> = (0..=12)
                    .map(|k| {
                        let a = f.yaw() - r.fov as f64 / 2.0 + r.fov as f64 * k as f64 / 12.0;
                        v.to_screen([o[0] + range * a.cos(), o[1] + range * a.sin()])
                    })
                    .collect();
                layers.push(f.t[2] + 0.001, Shape::line(arc, Stroke::new(2.0, col)));
            }
            (DisplayKind::Axes, _) => {
                let Some(f) = sc.tf.lookup(&fixed, &d.frame, 0) else { return };
                if d.marker {
                    robot_marker(v, &f, layers);
                } else {
                    axes(v, &f, d.length as f64, d.radius as f64, layers);
                }
            }
            (DisplayKind::Tf, _) => {
                for fr in sc.tf.frames() {
                    if let Some(f) = sc.tf.lookup(&fixed, &fr, 0) {
                        axes(v, &f, d.length as f64, 0.0, layers);
                        if d.show_names {
                            let p = v.to_screen([f.t[0], f.t[1]]);
                            let s = ctx.fonts(|fo| Shape::text(fo, p, egui::Align2::LEFT_BOTTOM, &fr, egui::FontId::proportional(11.0), Color32::WHITE));
                            layers.push(f.t[2] + 10.0, s);
                        }
                    }
                }
            }
            (DisplayKind::RobotModel, Data::Robot(Some(model))) => {
                for (k, vis) in model.visuals.iter().enumerate() {
                    let Some(lf) = sc.tf.lookup(&fixed, &vis.link, 0) else { continue };
                    let g = lf.mul(&vis.origin);
                    // 위에서 보므로 링크의 x·y·yaw 만
                    let g2 = Iso::from_xyz_yaw(g.t[0], g.t[1], g.t[2], g.yaw());
                    let lf2 = Iso::from_xyz_yaw(lf.t[0], lf.t[1], lf.t[2], lf.yaw());
                    let col = Color32::from_rgba_unmultiplied(vis.color[0], vis.color[1], vis.color[2], (vis.color[3] as f32 * d.alpha) as u8);
                    let z = lf.t[2] + vis.top_z;
                    match &vis.shape {
                        RShape::Box { x, y } => layers.push(z, draw::box_shape(v, &g2, [*x, *y, 0.0], col)),
                        RShape::Circle { r } => layers.push(z, draw::ellipse(v, [g2.t[0], g2.t[1]], *r, *r, 0.0, col, Stroke::NONE)),
                        RShape::Image { rgba, w, h, min, px } => {
                            if *w == 0 {
                                continue;
                            }
                            let need = self.robot_tex.get(&(i, k)).map(|t| t.1 != model.version).unwrap_or(true);
                            if need {
                                let ci = egui::ColorImage::from_rgba_unmultiplied([*w, *h], rgba);
                                let t = ctx.load_texture(format!("robot{i}_{k}"), ci, TextureOptions::LINEAR);
                                self.robot_tex.insert((i, k), (t, model.version));
                            }
                            let (x0, y0, x1, y1) = (min[0], min[1], min[0] + *w as f64 * px, min[1] + *h as f64 * px);
                            let cs = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]].map(|c| {
                                let p = lf2.apply([c[0], c[1], 0.0]);
                                v.to_screen([p[0], p[1]])
                            });
                            let a = (d.alpha * 255.0) as u8;
                            if let Some((t, _)) = self.robot_tex.get(&(i, k)) {
                                layers.push(z, draw::textured_quad(t.id(), cs, Color32::from_white_alpha(a)));
                            }
                        }
                    }
                }
            }
            (DisplayKind::TextOverlay, Data::Overlay(Some(o))) => overlays.push((i, o.msg.clone())),
            (DisplayKind::MarkerArray, Data::Markers(ms)) => {
                let mut list: Vec<&MarkerEntry> = ms.values().collect();
                list.sort_by(|a, b| (a.m.ns.as_str(), a.m.id).cmp(&(b.m.ns.as_str(), b.m.id)));
                for e in list {
                    if !d.namespaces.is_empty() && !d.namespaces.contains(&e.m.ns) {
                        continue;
                    }
                    let lt = e.m.lifetime.sec as f64 + e.m.lifetime.nanosec as f64 * 1e-9;
                    if lt > 0.0 && e.recv.elapsed().as_secs_f64() > lt {
                        continue;
                    }
                    let stamp = if e.m.frame_locked { 0 } else { stamp_ns(&e.m.header.stamp) };
                    let Some(f) = sc.tf.lookup(&fixed, &e.m.header.frame_id, stamp) else { continue };
                    self.draw_marker(ctx, v, &f.mul(&pose_iso(&e.m.pose)), &e.m, layers);
                }
            }
            _ => {}
        }
    }

    fn draw_marker(&mut self, ctx: &egui::Context, v: &View, g: &Iso, m: &r2r::visualization_msgs::msg::Marker, layers: &mut Layers) {
        let col = c32(&m.color);
        let s = [m.scale.x, m.scale.y, m.scale.z];
        let z = g.t[2];
        let pc = |k: usize| -> Color32 { m.colors.get(k).map(c32).unwrap_or(col) };
        let world = |p: &r2r::geometry_msgs::msg::Point| g.apply([p.x, p.y, p.z]);
        match m.type_ {
            0 => {
                // ARROW
                let mut out = Vec::new();
                if m.points.len() >= 2 {
                    let a = world(&m.points[0]);
                    let b = world(&m.points[1]);
                    let hl = if s[2] > 0.0 { s[2] } else { s[1] };
                    draw::arrow(v, [a[0], a[1]], [b[0], b[1]], s[0], hl, s[1], col, &mut out);
                } else {
                    let yaw = g.yaw();
                    let a = [g.t[0], g.t[1]];
                    let b = [a[0] + s[0] * yaw.cos(), a[1] + s[0] * yaw.sin()];
                    draw::arrow(v, a, b, s[1], s[0] * 0.23, s[1] * 2.0, col, &mut out);
                }
                for sh in out {
                    layers.push(z, sh);
                }
            }
            1 => layers.push(z + s[2] / 2.0, draw::box_shape(v, g, s, col)),
            2 | 3 => layers.push(z + s[2] / 2.0, draw::ellipse(v, [g.t[0], g.t[1]], s[0] / 2.0, s[1] / 2.0, g.yaw(), col, Stroke::NONE)),
            4 | 5 => {
                let w = v.px(s[0]).max(1.0);
                let pts: Vec<[f64; 3]> = m.points.iter().map(world).collect();
                let step = if m.type_ == 4 { 1 } else { 2 };
                let mut k = 0;
                while k + 1 < pts.len() {
                    let (a, b) = (pts[k], pts[k + 1]);
                    let c = if m.colors.is_empty() { col } else { pc(k + 1) };
                    layers.push(a[2].max(b[2]), Shape::line_segment([v.to_screen([a[0], a[1]]), v.to_screen([b[0], b[1]])], Stroke::new(w, c)));
                    k += step;
                }
            }
            6 | 7 | 8 => {
                // CUBE_LIST · SPHERE_LIST · POINTS
                let mut zs = z;
                if m.type_ == 6 && (g.yaw().abs() > 1e-3) {
                    for (k, p) in m.points.iter().enumerate() {
                        let w = world(p);
                        let ci = Iso { t: w, q: g.q };
                        zs = zs.max(w[2]);
                        layers.push(w[2], draw::box_shape(v, &ci, s, pc(k)));
                    }
                } else if m.type_ == 7 {
                    for (k, p) in m.points.iter().enumerate() {
                        let w = world(p);
                        layers.push(w[2], draw::ellipse(v, [w[0], w[1]], s[0] / 2.0, s[1] / 2.0, 0.0, pc(k), Stroke::NONE));
                    }
                } else {
                    let half = if m.type_ == 8 { v.px(s[0]).max(1.0) / 2.0 } else { v.px(s[0]).max(1.0) / 2.0 };
                    let mut pts = Vec::with_capacity(m.points.len());
                    for (k, p) in m.points.iter().enumerate() {
                        let w = world(p);
                        zs = zs.max(w[2]);
                        pts.push((v.to_screen([w[0], w[1]]), pc(k)));
                    }
                    layers.push(zs, draw::points_mesh(&pts, half));
                }
            }
            9 => {
                // TEXT_VIEW_FACING
                let px = v.px(s[2]);
                if px >= 3.0 && !m.text.is_empty() {
                    let p = v.to_screen([g.t[0], g.t[1]]);
                    let sh = ctx.fonts(|fo| Shape::text(fo, p, egui::Align2::CENTER_CENTER, &m.text, egui::FontId::proportional(px), col));
                    layers.push(z + 100.0, sh);
                }
            }
            10 => {
                // MESH_RESOURCE: 지도 아이콘(.obj 원판 + 그림) — 그림을 원판 모양으로
                let uri = if !m.mesh_resource.is_empty() { m.mesh_resource.clone() } else { String::new() };
                if let Some(tex) = self.icon(ctx, &uri) {
                    let mut mesh = egui::epaint::Mesh::with_texture(tex);
                    let n = 48;
                    let tint = if m.mesh_use_embedded_materials || col.a() == 0 { Color32::WHITE } else { col };
                    mesh.vertices.push(egui::epaint::Vertex { pos: v.to_screen([g.t[0], g.t[1]]), uv: Pos2::new(0.5, 0.5), color: tint });
                    for k in 0..=n {
                        let a = k as f64 / n as f64 * std::f64::consts::TAU;
                        let (lx, ly) = (0.5 * a.cos(), 0.5 * a.sin());
                        let w = g.apply([lx * s[0], ly * s[1], 0.0]);
                        mesh.vertices.push(egui::epaint::Vertex {
                            pos: v.to_screen([w[0], w[1]]),
                            uv: Pos2::new((0.5 + lx) as f32, (0.5 - ly) as f32),
                            color: tint,
                        });
                        if k > 0 {
                            mesh.add_triangle(0, k as u32, k as u32 + 1);
                        }
                    }
                    layers.push(z, Shape::mesh(mesh));
                } else {
                    layers.push(z, draw::ellipse(v, [g.t[0], g.t[1]], s[0] / 2.0, s[1] / 2.0, 0.0, Color32::from_rgb(200, 200, 200), Stroke::NONE));
                }
            }
            11 => {
                // TRIANGLE_LIST
                let mut k = 0;
                while k + 2 < m.points.len() {
                    let ps: Vec<Pos2> = (0..3).map(|j| {
                        let w = world(&m.points[k + j]);
                        v.to_screen([w[0], w[1]])
                    }).collect();
                    layers.push(z, Shape::convex_polygon(ps, pc(k), Stroke::NONE));
                    k += 3;
                }
            }
            _ => {}
        }
    }
}

fn axes(v: &View, f: &Iso, len: f64, radius: f64, layers: &mut Layers) {
    let o = [f.t[0], f.t[1]];
    let w = if radius > 0.0 { v.px(radius * 2.0).max(1.0) } else { 2.0 };
    for (dir, col) in [([1.0, 0.0, 0.0], Color32::RED), ([0.0, 1.0, 0.0], Color32::GREEN)] {
        let e = f.apply([dir[0] * len, dir[1] * len, dir[2] * len]);
        layers.push(f.t[2] + 0.001, Shape::line_segment([v.to_screen(o), v.to_screen([e[0], e[1]])], Stroke::new(w, col)));
    }
    let zc = f.apply([0.0, 0.0, len]);
    layers.push(zc[2], Shape::circle_filled(v.to_screen([zc[0], zc[1]]), (w / 2.0).max(1.5), Color32::BLUE));
}

/// 로봇 자리: 안전 노랑 화살(앞쪽 뾰족) + 짙은 테두리. 배율이 작아도 보이게 화면 px 로 최소 크기
fn robot_marker(v: &View, f: &Iso, layers: &mut Layers) {
    let c = v.to_screen([f.t[0], f.t[1]]);
    let yaw = f.yaw();
    let tip = v.to_screen([f.t[0] + yaw.cos(), f.t[1] + yaw.sin()]);
    let dir = (tip - c).normalized();
    let n = egui::vec2(-dir.y, dir.x);
    let s = v.px(0.22).max(11.0);
    let pts = vec![c + dir * s * 1.3, c - dir * s * 0.7 + n * s * 0.8, c - dir * s * 0.35, c - dir * s * 0.7 - n * s * 0.8];
    layers.push(500.0, Shape::convex_polygon(vec![pts[0], pts[1], pts[2]], theme::ROBOT, Stroke::NONE));
    layers.push(500.0, Shape::convex_polygon(vec![pts[0], pts[2], pts[3]], theme::ROBOT, Stroke::NONE));
    let mut outline = pts.clone();
    outline.push(pts[0]);
    layers.push(500.5, Shape::line(outline, Stroke::new(1.5, theme::INK)));
}

