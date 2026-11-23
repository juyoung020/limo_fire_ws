//! 로봇 모델(/robot_description URDF)을 위에서 본 모습으로.
//! 상자·원기둥·구는 도형으로, 메시는 한 번 위에서 내려다본 그림(높이 음영)으로 구워 두고 링크 TF 위치·방향으로 그린다.
//! (RViz RobotModel 을 TopDownOrtho 로 보는 것과 같은 모습. 위에서 보므로 링크의 x·y·yaw 만 쓴다.)
use std::path::PathBuf;

use crate::tf::Iso;

pub enum Shape {
    Box { x: f64, y: f64 },
    Circle { r: f64 },
    /// 위에서 본 그림: rgba, 가로·세로 칸 수, (min_x, min_y) 링크 프레임 m, 칸 크기 m
    Image { rgba: Vec<u8>, w: usize, h: usize, min: [f64; 2], px: f64 },
}

pub struct Visual {
    pub link: String,
    pub origin: Iso,
    pub shape: Shape,
    pub color: [u8; 4],
    /// 겹칠 때 그리는 차례(높을수록 위) — 링크 프레임 기준 위 끝 높이
    pub top_z: f64,
}

pub struct RobotModel {
    pub visuals: Vec<Visual>,
    pub version: u64,
}

fn parse_vec(s: Option<&str>, n: usize, def: f64) -> Vec<f64> {
    let mut v: Vec<f64> = s.unwrap_or("").split_whitespace().filter_map(|t| t.parse().ok()).collect();
    v.resize(n, def);
    v
}

fn rpy_iso(xyz: &[f64], rpy: &[f64]) -> Iso {
    let (r, p, y) = (rpy[0] * 0.5, rpy[1] * 0.5, rpy[2] * 0.5);
    let (sr, cr, sp, cp, sy, cy) = (r.sin(), r.cos(), p.sin(), p.cos(), y.sin(), y.cos());
    Iso {
        t: [xyz[0], xyz[1], xyz[2]],
        q: [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ],
    }
}

/// package://pkg/rest · file:///abs → 파일 경로 (AMENT_PREFIX_PATH 의 share/<pkg>)
pub fn resolve_uri(uri: &str) -> Option<PathBuf> {
    if let Some(rest) = uri.strip_prefix("file://") {
        return Some(PathBuf::from(rest));
    }
    if let Some(rest) = uri.strip_prefix("package://") {
        let (pkg, path) = rest.split_once('/')?;
        let prefixes = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
        for pre in prefixes.split(':').filter(|s| !s.is_empty()) {
            let p = PathBuf::from(pre).join("share").join(pkg).join(path);
            if p.exists() {
                return Some(p);
            }
        }
        return None;
    }
    Some(PathBuf::from(uri))
}

/// URDF 를 읽어 모양 목록. 메시는 STL 만 굽는다(.dae 는 옆에 같은 이름 .stl 이 있으면 그것을)
pub fn load(urdf: &str, log: &mut Vec<String>) -> Result<RobotModel, String> {
    let doc = roxmltree::Document::parse(urdf).map_err(|e| format!("URDF 파싱 실패: {e}"))?;
    let root = doc.root_element();
    // 이름 붙은 재질 색
    let mut named: std::collections::HashMap<String, [u8; 4]> = Default::default();
    for m in root.children().filter(|n| n.has_tag_name("material")) {
        if let (Some(name), Some(c)) = (m.attribute("name"), m.children().find(|n| n.has_tag_name("color"))) {
            named.insert(name.to_string(), rgba_of(c.attribute("rgba")));
        }
    }
    let mut visuals = Vec::new();
    for link in root.children().filter(|n| n.has_tag_name("link")) {
        let lname = link.attribute("name").unwrap_or("").to_string();
        for vis in link.children().filter(|n| n.has_tag_name("visual")) {
            let origin = vis.children().find(|n| n.has_tag_name("origin"));
            let xyz = parse_vec(origin.and_then(|o| o.attribute("xyz")), 3, 0.0);
            let rpy = parse_vec(origin.and_then(|o| o.attribute("rpy")), 3, 0.0);
            let iso = rpy_iso(&xyz, &rpy).normalized();
            let mut color = [178, 178, 178, 255];
            if let Some(m) = vis.children().find(|n| n.has_tag_name("material")) {
                if let Some(c) = m.children().find(|n| n.has_tag_name("color")) {
                    color = rgba_of(c.attribute("rgba"));
                } else if let Some(c) = m.attribute("name").and_then(|n| named.get(n)) {
                    color = *c;
                }
            }
            let Some(geom) = vis.children().find(|n| n.has_tag_name("geometry")) else { continue };
            let Some(g) = geom.children().find(|n| n.is_element()) else { continue };
            let (shape, top) = match g.tag_name().name() {
                "box" => {
                    let s = parse_vec(g.attribute("size"), 3, 0.0);
                    (Shape::Box { x: s[0], y: s[1] }, xyz[2] + s[2] * 0.5)
                }
                "cylinder" => {
                    let r: f64 = g.attribute("radius").and_then(|v| v.parse().ok()).unwrap_or(0.0);
                    let l: f64 = g.attribute("length").and_then(|v| v.parse().ok()).unwrap_or(0.0);
                    // 축이 옆으로 누운 원기둥(바퀴 등)은 위에서 보면 사각형
                    let axis = iso.rotate([0.0, 0.0, 1.0]);
                    if axis[2].abs() > 0.7 {
                        (Shape::Circle { r }, xyz[2] + l * 0.5)
                    } else {
                        bake_cylinder(r, l, &iso, color)
                    }
                }
                "sphere" => {
                    let r: f64 = g.attribute("radius").and_then(|v| v.parse().ok()).unwrap_or(0.0);
                    (Shape::Circle { r }, xyz[2] + r)
                }
                "mesh" => {
                    let file = g.attribute("filename").unwrap_or("");
                    let scale = parse_vec(g.attribute("scale"), 3, 1.0);
                    match load_mesh(file, &scale, &iso, color) {
                        Ok(v) => v,
                        Err(e) => {
                            log.push(format!("로봇 모델 {lname}: {e}"));
                            continue;
                        }
                    }
                }
                _ => continue,
            };
            // 메시 그림은 이미 visual origin 을 넣어 구웠다
            let origin_used = match shape {
                Shape::Image { .. } => Iso::IDENTITY,
                _ => iso,
            };
            visuals.push(Visual { link: lname.clone(), origin: origin_used, shape, color, top_z: top });
        }
    }
    visuals.sort_by(|a, b| a.top_z.partial_cmp(&b.top_z).unwrap_or(std::cmp::Ordering::Equal));
    Ok(RobotModel { visuals, version: 0 })
}

/// 누운 원기둥: 삼각형으로 만들어 위에서 본 그림으로 굽는다
fn bake_cylinder(r: f64, l: f64, iso: &Iso, color: [u8; 4]) -> (Shape, f64) {
        let n = 24;
        let mut tris = Vec::new();
        for k in 0..n {
            let a0 = k as f64 / n as f64 * std::f64::consts::TAU;
            let a1 = (k + 1) as f64 / n as f64 * std::f64::consts::TAU;
            let p = |a: f64, z: f64| iso.apply([r * a.cos(), r * a.sin(), z]);
            let (b0, b1, t0, t1) = (p(a0, -l / 2.0), p(a1, -l / 2.0), p(a0, l / 2.0), p(a1, l / 2.0));
            tris.push([b0, b1, t1]);
            tris.push([b0, t1, t0]);
        }
        bake(&tris, color)
}

fn rgba_of(s: Option<&str>) -> [u8; 4] {
    let v = parse_vec(s, 4, 1.0);
    [(v[0] * 255.0) as u8, (v[1] * 255.0) as u8, (v[2] * 255.0) as u8, (v[3] * 255.0) as u8]
}

fn load_mesh(uri: &str, scale: &[f64], iso: &Iso, color: [u8; 4]) -> Result<(Shape, f64), String> {
    let mut path = resolve_uri(uri).ok_or_else(|| format!("메시 경로를 못 찾음: {uri}"))?;
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if ext != "stl" {
        let stl = path.with_extension("stl");
        if stl.exists() {
            path = stl;
        } else {
            return Err(format!("{} — STL 만 읽음(옆에 .stl 없음)", path.display()));
        }
    }
    let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let raw = parse_stl(&bytes).ok_or_else(|| format!("{}: STL 형식 아님", path.display()))?;
    // STL 은 단위를 적지 않는다. .dae 대신 옆 .stl 을 쓸 때 그 STL 이 mm 일 수 있다
    // (limo_description limo_base.stl: 폭 190 — 같은 .dae 는 m). 로봇 부품이 10 m 넘으면 mm 로 본다
    let ext = raw.iter().flat_map(|t| t.iter()).fold(0f32, |m, v| m.max(v[0].abs()).max(v[1].abs()).max(v[2].abs()));
    let unit = if ext > 10.0 { 0.001 } else { 1.0 };
    let tris: Vec<[[f64; 3]; 3]> = raw
        .iter()
        .map(|t| {
            let f = |p: [f32; 3]| iso.apply([p[0] as f64 * unit * scale[0], p[1] as f64 * unit * scale[1], p[2] as f64 * unit * scale[2]]);
            [f(t[0]), f(t[1]), f(t[2])]
        })
        .collect();
    Ok(bake(&tris, color))
}

pub fn parse_stl(b: &[u8]) -> Option<Vec<[[f32; 3]; 3]>> {
    if b.len() >= 84 {
        let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
        if 84 + n * 50 == b.len() {
            let mut out = Vec::with_capacity(n);
            for i in 0..n {
                let o = 84 + i * 50 + 12;
                let f = |k: usize| f32::from_le_bytes([b[o + k * 4], b[o + k * 4 + 1], b[o + k * 4 + 2], b[o + k * 4 + 3]]);
                out.push([[f(0), f(1), f(2)], [f(3), f(4), f(5)], [f(6), f(7), f(8)]]);
            }
            return Some(out);
        }
    }
    // ASCII STL
    let s = std::str::from_utf8(b).ok()?;
    let mut out = Vec::new();
    let mut cur: Vec<[f32; 3]> = Vec::new();
    for line in s.lines() {
        let mut it = line.split_whitespace();
        if it.next() == Some("vertex") {
            let v: Vec<f32> = it.filter_map(|t| t.parse().ok()).collect();
            if v.len() == 3 {
                cur.push([v[0], v[1], v[2]]);
                if cur.len() == 3 {
                    out.push([cur[0], cur[1], cur[2]]);
                    cur.clear();
                }
            }
        }
    }
    if out.is_empty() { None } else { Some(out) }
}

/// 삼각형들을 위에서 내려다본 그림으로: 칸마다 가장 높은 면, 면 기울기로 음영 (칸 3 mm)
fn bake(tris: &[[[f64; 3]; 3]], color: [u8; 4]) -> (Shape, f64) {
    let px = 0.003;
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for t in tris {
        for p in t {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    if tris.is_empty() {
        return (Shape::Circle { r: 0.0 }, 0.0);
    }
    let w = (((hi[0] - lo[0]) / px).ceil() as usize + 1).min(2048);
    let h = (((hi[1] - lo[1]) / px).ceil() as usize + 1).min(2048);
    let mut zbuf = vec![f64::MIN; w * h];
    let mut shade = vec![0f32; w * h];
    for t in tris {
        let a = [(t[0][0] - lo[0]) / px, (t[0][1] - lo[1]) / px];
        let b = [(t[1][0] - lo[0]) / px, (t[1][1] - lo[1]) / px];
        let c = [(t[2][0] - lo[0]) / px, (t[2][1] - lo[1]) / px];
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if area.abs() < 1e-9 {
            continue;
        }
        // 면의 법선 z (위를 향할수록 밝게)
        let u = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
        let v = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
        let nrm = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let nl = (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]).sqrt().max(1e-12);
        let nz = (nrm[2] / nl).abs() as f32;
        let x0 = a[0].min(b[0]).min(c[0]).floor().max(0.0) as usize;
        let x1 = (a[0].max(b[0]).max(c[0]).ceil() as usize).min(w - 1);
        let y0 = a[1].min(b[1]).min(c[1]).floor().max(0.0) as usize;
        let y1 = (a[1].max(b[1]).max(c[1]).ceil() as usize).min(h - 1);
        for y in y0..=y1 {
            for x in x0..=x1 {
                let p = [x as f64 + 0.5, y as f64 + 0.5];
                let w0 = ((b[0] - p[0]) * (c[1] - p[1]) - (b[1] - p[1]) * (c[0] - p[0])) / area;
                let w1 = ((c[0] - p[0]) * (a[1] - p[1]) - (c[1] - p[1]) * (a[0] - p[0])) / area;
                let w2 = 1.0 - w0 - w1;
                // 작은 삼각형이 칸 사이로 빠지지 않게 약간 너그럽게
                if w0 < -0.05 || w1 < -0.05 || w2 < -0.05 {
                    continue;
                }
                let z = w0 * t[0][2] + w1 * t[1][2] + w2 * t[2][2];
                let i = y * w + x;
                if z > zbuf[i] {
                    zbuf[i] = z;
                    shade[i] = nz;
                }
            }
        }
    }
    let zr = (hi[2] - lo[2]).max(1e-6);
    let mut rgba = vec![0u8; w * h * 4];
    for i in 0..w * h {
        if zbuf[i] > f64::MIN {
            let hgt = ((zbuf[i] - lo[2]) / zr) as f32;
            let k = 0.45 + 0.35 * shade[i] + 0.2 * hgt;
            rgba[i * 4] = (color[0] as f32 * k).min(255.0) as u8;
            rgba[i * 4 + 1] = (color[1] as f32 * k).min(255.0) as u8;
            rgba[i * 4 + 2] = (color[2] as f32 * k).min(255.0) as u8;
            rgba[i * 4 + 3] = color[3];
        }
    }
    (Shape::Image { rgba, w, h, min: [lo[0], lo[1]], px }, hi[2])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parses_primitives() {
        let urdf = r#"<robot name="r"><material name="red"><color rgba="1 0 0 1"/></material>
          <link name="base_link"><visual><origin xyz="0 0 0.1"/><geometry><box size="0.3 0.2 0.1"/></geometry><material name="red"/></visual></link>
          <link name="wheel"><visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.05" length="0.04"/></geometry></visual></link>
        </robot>"#;
        let mut log = Vec::new();
        let m = load(urdf, &mut log).unwrap();
        assert_eq!(m.visuals.len(), 2);
        let b = m.visuals.iter().find(|v| v.link == "base_link").unwrap();
        assert_eq!(b.color, [255, 0, 0, 255]);
        assert!(matches!(b.shape, Shape::Box { .. }));
        let w = m.visuals.iter().find(|v| v.link == "wheel").unwrap();
        // 누운 원기둥 → 위에서 본 사각형 그림: 폭 ≈ 지름 0.1 m, 깊이 ≈ 길이 0.04 m
        if let Shape::Image { w: iw, h: ih, px, .. } = w.shape {
            assert!(((iw as f64) * px - 0.1).abs() < 0.01, "{iw}");
            assert!(((ih as f64) * px - 0.04).abs() < 0.01, "{ih}");
        } else {
            panic!("wheel not baked");
        }
    }
}
