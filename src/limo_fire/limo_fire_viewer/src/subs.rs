//! 표시(display)마다 토픽 구독: 메시지를 화면이 바로 그릴 수 있는 꼴로 바꿔 Scene 에 넣는다.
use std::time::Instant;

use futures::executor::LocalSpawner;
use futures::future::AbortHandle;
use r2r::QosProfile;

use crate::config::{DisplayCfg, DisplayKind, QosCfg};
use crate::ros::{qos, spawn_sub, Shared};
use crate::scene::*;

fn status_ok(s: &Shared, i: usize) {
    s.lock().unwrap().status[i].tick();
}

pub fn enable(node: &mut r2r::Node, sp: &LocalSpawner, scene: &Shared, i: usize, d: &DisplayCfg) -> Vec<AbortHandle> {
    let mut hs = Vec::new();
    let q = qos(&d.qos);
    let s = scene.clone();
    let r: Result<AbortHandle, String> = match d.kind {
        DisplayKind::Grid | DisplayKind::Axes | DisplayKind::Tf => return hs,
        DisplayKind::Objects => spawn_sub::<r2r::vision_msgs::msg::Detection3DArray, _>(node, sp, &d.topic, q, move |m| {
            let objects = m
                .detections
                .iter()
                .map(|det| {
                    let (class, score, pos, ago) = match det.results.first() {
                        Some(r) => {
                            let p = &r.pose.pose.position;
                            (r.hypothesis.class_id.clone(), r.hypothesis.score, [p.x, p.y, p.z], r.pose.covariance.get(35).copied().unwrap_or(0.0))
                        }
                        None => {
                            let p = &det.bbox.center.position;
                            (String::new(), 0.0, [p.x, p.y, p.z], 0.0)
                        }
                    };
                    ObjectEntry { id: det.id.clone(), class, score, pos, seen_ago_s: ago }
                })
                .collect();
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Objects(ObjectsData { frame: m.header.frame_id.clone(), objects, recv: Instant::now() });
            sc.status[i].tick();
        }),
        DisplayKind::Temperature => spawn_sub::<r2r::sensor_msgs::msg::Temperature, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Value(m.temperature);
            sc.status[i].tick();
        }),
        DisplayKind::Map => {
            let pal = palette(&d.scheme);
            let pal2 = pal;
            let s2 = scene.clone();
            if !d.update_topic.is_empty() {
                match spawn_sub::<r2r::map_msgs::msg::OccupancyGridUpdate, _>(node, sp, &d.update_topic, qos(&d.update_qos), move |u| {
                    let mut sc = s2.lock().unwrap();
                    if let Data::Map(m) = &mut sc.data[i] {
                        if apply_update(m, &u, &pal2) {
                            sc.status[i].tick();
                        }
                    }
                }) {
                    Ok(h) => hs.push(h),
                    Err(e) => scene.lock().unwrap().push_log(e),
                }
            }
            spawn_sub::<r2r::nav_msgs::msg::OccupancyGrid, _>(node, sp, &d.topic, q, move |m| {
                let w = m.info.width;
                let h = m.info.height;
                let n = (w as usize) * (h as usize);
                if m.data.len() != n {
                    s.lock().unwrap().status[i].error = format!("칸 수가 안 맞음 ({} ≠ {}×{})", m.data.len(), w, h);
                    return;
                }
                let mut rgba = vec![0u8; n * 4];
                for (k, v) in m.data.iter().enumerate() {
                    rgba[k * 4..k * 4 + 4].copy_from_slice(&pal[*v as u8 as usize]);
                }
                let md = MapData {
                    frame: m.header.frame_id.clone(),
                    res: m.info.resolution as f64,
                    w,
                    h,
                    origin: pose_iso(&m.info.origin),
                    raw: m.data,
                    rgba,
                    patches: Vec::new(),
                    full: true,
                    version: 0,
                };
                let mut sc = s.lock().unwrap();
                let ver = if let Data::Map(old) = &sc.data[i] { old.version + 1 } else { 1 };
                sc.data[i] = Data::Map(MapData { version: ver, ..md });
                sc.status[i].tick();
                sc.status[i].error.clear();
            })
        }
        DisplayKind::Patrol => {
            if !d.markers_topic.is_empty() {
                let s2 = scene.clone();
                match spawn_sub::<r2r::visualization_msgs::msg::MarkerArray, _>(node, sp, &d.markers_topic, qos(&QosCfg { depth: 5, reliable: None, transient_local: true }), move |m| {
                    // click_patrol draw(): ns "point" 의 초록 점 = 지금 가는 점
                    let target = m.markers.iter().find(|k| k.ns == "point" && k.color.g > 0.8 && k.color.r < 0.5).map(|k| k.id.max(0) as usize);
                    let mut sc = s2.lock().unwrap();
                    if let Data::Patrol(p) = &mut sc.data[i] {
                        p.target = target;
                    } else {
                        sc.data[i] = Data::Patrol(PatrolData { target, ..Default::default() });
                    }
                }) {
                    Ok(h) => hs.push(h),
                    Err(e) => scene.lock().unwrap().push_log(e),
                }
            }
            for pt in &d.plan_topics {
                let s3 = scene.clone();
                match spawn_sub::<r2r::nav_msgs::msg::Path, _>(node, sp, pt, qos(&QosCfg::default()), move |m| {
                    let end = m.poses.last().map(|p| (m.header.frame_id.clone(), [p.pose.position.x, p.pose.position.y]));
                    let pts: Vec<[f64; 2]> = m.poses.iter().map(|p| [p.pose.position.x, p.pose.position.y]).collect();
                    let mut sc = s3.lock().unwrap();
                    let active = sc.patrol.on();
                    if let Data::Patrol(p) = &mut sc.data[i] {
                        p.plan_end = end;
                        // 순찰 중일 때만 그림 (탐사 · 가기의 경로까지 순찰 구간에 덧그리지 않게)
                        p.plan = if active { Some((m.header.frame_id.clone(), pts, Instant::now())) } else { None };
                    }
                }) {
                    Ok(h) => hs.push(h),
                    Err(e) => scene.lock().unwrap().push_log(e),
                }
            }
            spawn_sub::<r2r::nav_msgs::msg::Path, _>(node, sp, &d.topic, q, move |m| {
                let pts: Vec<[f64; 2]> = m.poses.iter().map(|p| [p.pose.position.x, p.pose.position.y]).collect();
                let mut sc = s.lock().unwrap();
                let (target, plan_end, plan) = match std::mem::take(&mut sc.data[i]) {
                    Data::Patrol(p) => (p.target, p.plan_end, p.plan),
                    _ => (None, None, None),
                };
                sc.data[i] = Data::Patrol(PatrolData { frame: m.header.frame_id.clone(), pts, target, plan_end, plan });
                // 순찰 노드가 새 목록을 냈으니 임시 핀은 그만
                sc.patrol.clicks.clear();
                sc.patrol.click_at = None;
                sc.status[i].tick();
            })
        }
        DisplayKind::Path => spawn_sub::<r2r::nav_msgs::msg::Path, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Path(PathData {
                frame: m.header.frame_id.clone(),
                stamp: stamp_ns(&m.header.stamp),
                poses: m.poses.iter().map(|p| pose_iso(&p.pose)).collect(),
            });
            sc.status[i].tick();
        }),
        DisplayKind::PoseArray => spawn_sub::<r2r::geometry_msgs::msg::PoseArray, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::PoseArray(PathData {
                frame: m.header.frame_id.clone(),
                stamp: stamp_ns(&m.header.stamp),
                poses: m.poses.iter().map(pose_iso).collect(),
            });
            sc.status[i].tick();
        }),
        DisplayKind::Polygon => spawn_sub::<r2r::geometry_msgs::msg::PolygonStamped, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Poly(PolyData {
                frame: m.header.frame_id.clone(),
                stamp: stamp_ns(&m.header.stamp),
                pts: m.polygon.points.iter().map(|p| [p.x as f64, p.y as f64, p.z as f64]).collect(),
            });
            sc.status[i].tick();
        }),
        DisplayKind::MarkerArray => spawn_sub::<r2r::visualization_msgs::msg::MarkerArray, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            if !matches!(sc.data[i], Data::Markers(_)) {
                sc.data[i] = Data::Markers(Default::default());
            }
            if let Data::Markers(map) = &mut sc.data[i] {
                let now = Instant::now();
                for mk in m.markers {
                    match mk.action {
                        3 => {
                            // DELETEALL (ns 상관없이 이 표시의 것 모두)
                            map.clear();
                        }
                        2 => {
                            map.remove(&(mk.ns.clone(), mk.id));
                        }
                        _ => {
                            map.insert((mk.ns.clone(), mk.id), MarkerEntry { m: mk, recv: now });
                        }
                    }
                }
            }
            sc.status[i].tick();
        }),
        DisplayKind::ParticleCloud => spawn_sub::<r2r::nav2_msgs::msg::ParticleCloud, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Particles(ParticleData {
                frame: m.header.frame_id.clone(),
                stamp: stamp_ns(&m.header.stamp),
                poses: m.particles.iter().map(|p| (pose_iso(&p.pose), p.weight)).collect(),
            });
            sc.status[i].tick();
        }),
        DisplayKind::PoseCov => spawn_sub::<r2r::geometry_msgs::msg::PoseWithCovarianceStamped, _>(node, sp, &d.topic, q, move |m| {
            let mut cov = [0.0; 36];
            for (k, v) in m.pose.covariance.iter().take(36).enumerate() {
                cov[k] = *v;
            }
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::PoseCov(PoseCovData {
                frame: m.header.frame_id.clone(),
                stamp: stamp_ns(&m.header.stamp),
                pose: pose_iso(&m.pose.pose),
                cov,
            });
            sc.status[i].tick();
        }),
        DisplayKind::LaserScan => spawn_sub::<r2r::sensor_msgs::msg::LaserScan, _>(node, sp, &d.topic, q, move |m| {
            let mut pts = Vec::with_capacity(m.ranges.len());
            for (k, r) in m.ranges.iter().enumerate() {
                if !r.is_finite() || *r < m.range_min || *r > m.range_max {
                    continue;
                }
                let a = m.angle_min + m.angle_increment * k as f32;
                pts.push([(*r * a.cos()) as f64, (*r * a.sin()) as f64, 0.0]);
            }
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Scan(ScanData { frame: m.header.frame_id.clone(), stamp: stamp_ns(&m.header.stamp), pts });
            sc.status[i].tick();
        }),
        DisplayKind::RobotModel => spawn_sub::<r2r::std_msgs::msg::String, _>(node, sp, &d.topic, q, move |m| {
            status_ok(&s, i);
            // 메시 굽기는 무거우니 따로 스레드에서
            let s3 = s.clone();
            std::thread::spawn(move || {
                let mut log = Vec::new();
                let r = crate::robot::load(&m.data, &mut log);
                let mut sc = s3.lock().unwrap();
                for l in log {
                    sc.push_log(l.clone());
                    sc.status[i].error = l;
                }
                match r {
                    Ok(mut model) => {
                        let v = if let Data::Robot(Some(old)) = &sc.data[i] { old.version + 1 } else { 1 };
                        model.version = v;
                        let n_img = model.visuals.iter().filter(|v| matches!(v.shape, crate::robot::Shape::Image { .. })).count();
                        sc.push_log(format!("로봇 모델: 모양 {} 개 (위에서 구운 메시·원기둥 {} 개)", model.visuals.len(), n_img));
                        sc.data[i] = Data::Robot(Some(Box::new(model)));
                    }
                    Err(e) => sc.status[i].error = e,
                }
            });
        }),
        DisplayKind::TextOverlay => spawn_sub::<r2r::rviz_2d_overlay_msgs::msg::OverlayText, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = if m.action == 1 { Data::Overlay(None) } else { Data::Overlay(Some(OverlayData { msg: m })) };
            sc.status[i].tick();
        }),
        DisplayKind::Image => {
            let (mn, mx, norm) = (d.min_value, d.max_value, d.normalize);
            let cmap = d.colormap.clone();
            let max_w = d.max_width as usize;
            // 화면은 frame_rate(10 장/s)보다 자주 안 그리므로 그보다 빨리 오는 장은 풀지 않고 버린다 (max_hz, 0 = 다 풂)
            let min_dt = if d.max_hz > 0.0 { std::time::Duration::from_secs_f32(1.0 / d.max_hz) } else { std::time::Duration::ZERO };
            // 대신 볼 카메라(결과 영상이 없을 때)와 그 위 탐지·분할은 여기서 구독하지 않는다 — enable_fallback (ROS 루프가 필요할 때만)
            image_sub(node, sp, &d.topic, q, max_w, min_dt, (mn, mx, norm), cmap, move |img| {
                let mut sc = s.lock().unwrap();
                let ver = if let Data::Image(Some(o)) = &sc.data[i] { o.version + 1 } else { 1 };
                sc.data[i] = Data::Image(Some(ImageData { version: ver, ..img }));
                sc.status[i].tick();
                sc.status[i].error.clear();
            }, || true)
        }
        DisplayKind::Range => spawn_sub::<r2r::sensor_msgs::msg::Range, _>(node, sp, &d.topic, q, move |m| {
            let mut sc = s.lock().unwrap();
            sc.data[i] = Data::Range(RangeData {
                frame: m.header.frame_id.clone(),
                stamp: stamp_ns(&m.header.stamp),
                fov: m.field_of_view,
                range: m.range,
                max: m.max_range,
            });
            sc.status[i].tick();
        }),
        DisplayKind::PointCloud2 => {
            let stride = d.stride.max(1);
            spawn_sub::<r2r::sensor_msgs::msg::PointCloud2, _>(node, sp, &d.topic, q, move |m| {
                let r = parse_cloud(&m, stride);
                let mut sc = s.lock().unwrap();
                match r {
                    Ok((pts, colors)) => {
                        sc.data[i] =
                            Data::Cloud(CloudData { frame: m.header.frame_id.clone(), stamp: stamp_ns(&m.header.stamp), pts, colors });
                        sc.status[i].tick();
                    }
                    Err(e) => sc.status[i].error = e,
                }
            })
        }
    };
    match r {
        Ok(h) => hs.push(h),
        Err(e) => {
            let mut sc = scene.lock().unwrap();
            sc.status[i].error = e.clone();
            sc.push_log(e);
        }
    }
    hs
}

fn apply_update(m: &mut MapData, u: &r2r::map_msgs::msg::OccupancyGridUpdate, pal: &[Rgba; 256]) -> bool {
    if u.x < 0 || u.y < 0 || u.data.len() != (u.width * u.height) as usize {
        return false;
    }
    let (x0, y0) = (u.x as u32, u.y as u32);
    if x0 + u.width > m.w || y0 + u.height > m.h {
        return false;
    }
    for r in 0..u.height {
        for c in 0..u.width {
            let v = u.data[(r * u.width + c) as usize];
            let k = ((y0 + r) * m.w + x0 + c) as usize;
            m.raw[k] = v;
            m.rgba[k * 4..k * 4 + 4].copy_from_slice(&pal[v as u8 as usize]);
        }
    }
    m.patches.push([x0, y0, u.width, u.height]);
    m.version += 1;
    true
}

/// sensor_msgs/Image → RGBA (RViz Image 표시: 부동·16 비트는 정규화 또는 min~max 를 회색으로)
/// 열 색 (0 → 1): 검정 → 남보라 → 빨강 → 주황 → 노랑 → 흰색 (열화상 카메라에서 흔한 "iron" 꼴)
pub fn heat(t: f32) -> [u8; 3] {
    const P: [(f32, [f32; 3]); 6] = [
        (0.0, [0.0, 0.0, 0.0]),
        (0.25, [70.0, 10.0, 130.0]),
        (0.5, [200.0, 30.0, 60.0]),
        (0.7, [245.0, 110.0, 10.0]),
        (0.88, [255.0, 220.0, 40.0]),
        (1.0, [255.0, 255.0, 240.0]),
    ];
    let t = t.clamp(0.0, 1.0);
    for w in P.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if t <= t1 {
            let s = (t - t0) / (t1 - t0);
            return [
                (c0[0] + (c1[0] - c0[0]) * s) as u8,
                (c0[1] + (c1[1] - c0[1]) * s) as u8,
                (c0[2] + (c1[2] - c0[2]) * s) as u8,
            ];
        }
    }
    [255, 255, 240]
}

pub fn to_rgba(m: &r2r::sensor_msgs::msg::Image, normalize: bool, mn: f32, mx: f32, colormap: &str) -> Result<Vec<u8>, String> {
    let (w, h, step) = (m.width as usize, m.height as usize, m.step as usize);
    let need = step * h;
    if m.data.len() < need || w == 0 || h == 0 {
        return Err(format!("영상 크기가 안 맞음 ({} B, {}×{} step {})", m.data.len(), w, h, step));
    }
    let mut out = vec![255u8; w * h * 4];
    let enc = m.encoding.as_str();
    let use_heat = colormap == "heat";
    let gray = |vals: &mut dyn Iterator<Item = (usize, f32)>, out: &mut Vec<u8>, lo: f32, hi: f32| {
        let span = (hi - lo).max(1e-6);
        for (k, v) in vals {
            let t = if v.is_finite() { ((v - lo) / span).clamp(0.0, 1.0) } else { 0.0 };
            let c = if use_heat {
                heat(t)
            } else {
                let g = (t * 255.0) as u8;
                [g, g, g]
            };
            out[k * 4..k * 4 + 3].copy_from_slice(&c);
        }
    };
    match enc {
        "rgb8" | "bgr8" | "rgba8" | "bgra8" | "8UC3" | "8UC4" => {
            let ch = if enc.contains('a') || enc == "8UC4" { 4 } else { 3 };
            let swap = enc.starts_with("bgr") || enc == "8UC3" || enc == "8UC4";
            for y in 0..h {
                let row = &m.data[y * step..];
                for x in 0..w {
                    let p = &row[x * ch..x * ch + ch];
                    let o = (y * w + x) * 4;
                    if swap {
                        out[o] = p[2];
                        out[o + 2] = p[0];
                    } else {
                        out[o] = p[0];
                        out[o + 2] = p[2];
                    }
                    out[o + 1] = p[1];
                }
            }
        }
        "mono8" | "8UC1" => {
            for y in 0..h {
                for x in 0..w {
                    let g = m.data[y * step + x];
                    let o = (y * w + x) * 4;
                    out[o] = g;
                    out[o + 1] = g;
                    out[o + 2] = g;
                }
            }
        }
        "mono16" | "16UC1" | "32FC1" => {
            let mut vals: Vec<f32> = Vec::with_capacity(w * h);
            for y in 0..h {
                for x in 0..w {
                    let v = if enc == "32FC1" {
                        let o = y * step + x * 4;
                        let b = [m.data[o], m.data[o + 1], m.data[o + 2], m.data[o + 3]];
                        if m.is_bigendian != 0 { f32::from_be_bytes(b) } else { f32::from_le_bytes(b) }
                    } else {
                        let o = y * step + x * 2;
                        let b = [m.data[o], m.data[o + 1]];
                        (if m.is_bigendian != 0 { u16::from_be_bytes(b) } else { u16::from_le_bytes(b) }) as f32
                    };
                    vals.push(v);
                }
            }
            let (lo, hi) = if normalize {
                let mut lo = f32::MAX;
                let mut hi = f32::MIN;
                for v in vals.iter().filter(|v| v.is_finite()) {
                    lo = lo.min(*v);
                    hi = hi.max(*v);
                }
                (lo, hi)
            } else {
                (mn, mx)
            };
            gray(&mut vals.into_iter().enumerate(), &mut out, lo, hi);
        }
        _ => return Err(format!("영상 형식 {enc} 은 아직 못 그림")),
    }
    Ok(out)
}

/// PointCloud2 → 점·색 (x y z 와 rgb(float 안 묶음) 또는 없으면 흰색)
pub fn parse_cloud(m: &r2r::sensor_msgs::msg::PointCloud2, stride: usize) -> Result<(Vec<[f32; 3]>, Vec<[u8; 3]>), String> {
    let off = |n: &str| m.fields.iter().find(|f| f.name == n).map(|f| f.offset as usize);
    let (Some(ox), Some(oy), Some(oz)) = (off("x"), off("y"), off("z")) else {
        return Err("x·y·z 칸이 없음".into());
    };
    let orgb = off("rgb").or_else(|| off("rgba"));
    let ps = m.point_step as usize;
    let n = (m.width * m.height) as usize;
    if ps == 0 || m.data.len() < n * ps {
        return Err("점 자료 크기가 안 맞음".into());
    }
    let f = |o: usize| f32::from_le_bytes([m.data[o], m.data[o + 1], m.data[o + 2], m.data[o + 3]]);
    let mut pts = Vec::with_capacity(n / stride + 1);
    let mut cols = Vec::with_capacity(n / stride + 1);
    let mut k = 0;
    while k < n {
        // 줄(row) 사이 빈 바이트가 있을 수 있어 row_step 으로 찾음
        let (r, c) = if m.width > 0 { (k / m.width as usize, k % m.width as usize) } else { (0, k) };
        let base = r * m.row_step as usize + c * ps;
        if base + ps <= m.data.len() {
            let p = [f(base + ox), f(base + oy), f(base + oz)];
            if p.iter().all(|v| v.is_finite()) {
                pts.push(p);
                cols.push(match orgb {
                    Some(o) => [m.data[base + o + 2], m.data[base + o + 1], m.data[base + o]],
                    None => [255, 255, 255],
                });
            }
        }
        k += stride;
    }
    Ok((pts, cols))
}

/// 압축 영상 풀기. JPEG 이면 max_w 에 맞는 가장 작은 DCT 축소로(풀기 계산이 1/4~1/64 로 줄어듦), PNG 는 그대로 푼 뒤 줄임
/// 압축 영상 풀기 → (폭, 높이, rgba, 원래 폭, 원래 높이)
pub fn decode_compressed(data: &[u8], max_w: usize) -> Result<(usize, usize, Vec<u8>, usize, usize), String> {
    use image::ImageDecoder;
    let is_jpeg = data.len() > 2 && data[0] == 0xFF && data[1] == 0xD8;
    let (img, ow, oh) = if is_jpeg && max_w > 0 {
        let mut dec = image::codecs::jpeg::JpegDecoder::new(std::io::Cursor::new(data)).map_err(|e| e.to_string())?;
        let (ow, oh) = dec.dimensions();
        let req = max_w.min(u16::MAX as usize) as u16;
        dec.scale(req, req).map_err(|e| e.to_string())?;
        (image::DynamicImage::from_decoder(dec).map_err(|e| e.to_string())?, ow as usize, oh as usize)
    } else {
        let im = image::load_from_memory(data).map_err(|e| e.to_string())?;
        let (w, h) = (im.width() as usize, im.height() as usize);
        (im, w, h)
    };
    let rgba = img.to_rgba8();
    let (w, h) = (rgba.width() as usize, rgba.height() as usize);
    let (w2, h2, px) = shrink(rgba.into_raw(), w, h, max_w);
    Ok((w2, h2, px, ow, oh))
}

/// 32FC1 영상에서 가장 높은 값과 그 자리 (열화상 최고 온도 자리)
pub fn float_hot(m: &r2r::sensor_msgs::msg::Image) -> Option<[f32; 3]> {
    if m.encoding != "32FC1" {
        return None;
    }
    let (w, h, step) = (m.width as usize, m.height as usize, m.step as usize);
    let mut best: Option<[f32; 3]> = None;
    for y in 0..h {
        for x in 0..w {
            let o = y * step + x * 4;
            if o + 4 > m.data.len() {
                return best;
            }
            let b = [m.data[o], m.data[o + 1], m.data[o + 2], m.data[o + 3]];
            let v = if m.is_bigendian != 0 { f32::from_be_bytes(b) } else { f32::from_le_bytes(b) };
            if v.is_finite() && best.map(|b| v > b[2]).unwrap_or(true) {
                best = Some([x as f32, y as f32, v]);
            }
        }
    }
    best
}

/// 대신 볼 영상 구독을 지금 어떻게 할지: 결과 영상이 after_s 넘게 안 왔으면(한 번도 안 왔으면 None) 걸고,
/// 돌아왔으면 건 지 hold_s 가 지난 뒤에 끊는다
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum FallbackStep {
    Keep,
    Subscribe,
    Unsubscribe,
}

pub fn fallback_step(main_age_s: Option<f32>, subscribed_for_s: Option<f32>, after_s: f32, hold_s: f32) -> FallbackStep {
    let main_alive = main_age_s.map(|a| a < after_s).unwrap_or(false);
    match (main_alive, subscribed_for_s) {
        (false, None) => FallbackStep::Subscribe,
        (true, Some(t)) if t >= hold_s => FallbackStep::Unsubscribe,
        _ => FallbackStep::Keep,
    }
}

/// 영상 표시의 "대신 볼 카메라"(fallback_topic)와 그 위에 겹칠 탐지·분할을 구독한다 — 결과 영상(d.topic)이 안 올 때만 ROS 루프가 부르고,
/// 결과 영상이 돌아오면 돌려받은 손잡이를 끊는다. 늘 구독해 두면 풀지는 않아도 구독자가 있다는 것만으로 카메라 드라이버가
/// 장마다 JPEG 을 만들고(image_transport 는 구독자가 있을 때만 압축) 분할 영상이 프로세스 밖으로 한 번 더 나간다
pub fn enable_fallback(node: &mut r2r::Node, sp: &LocalSpawner, scene: &Shared, i: usize, d: &DisplayCfg) -> Vec<AbortHandle> {
    let mut hs = Vec::new();
    if d.kind != DisplayKind::Image || d.fallback_topic.is_empty() {
        return hs;
    }
    let q = qos(&d.qos);
    let (mn, mx, norm) = (d.min_value, d.max_value, d.normalize);
    let cmap = d.colormap.clone();
    let max_w = d.max_width as usize;
    let min_dt = if d.max_hz > 0.0 { std::time::Duration::from_secs_f32(1.0 / d.max_hz) } else { std::time::Duration::ZERO };
    let s2 = scene.clone();
    let s2b = scene.clone();
    let on = move |img: ImageData| {
        let mut sc = s2.lock().unwrap();
        let ver = sc.cam.get(&i).and_then(|c| c.image.as_ref()).map(|o| o.version + 1).unwrap_or(1);
        sc.cam.entry(i).or_default().image = Some(ImageData { version: ver, ..img });
    };
    // 결과 영상이 fallback_after_s 안에 왔으면 카메라 원본은 풀지 않음 (구독을 끊기 전 fallback_hold_s 동안에도 가볍게)
    let after = d.fallback_after_s;
    let want = move || {
        let sc = s2b.lock().unwrap();
        !matches!(&sc.data[i], Data::Image(Some(o)) if o.recv.elapsed().as_secs_f32() < after)
    };
    match image_sub(node, sp, &d.fallback_topic, q, max_w, min_dt, (mn, mx, norm), cmap, on, want) {
        Ok(h) => hs.push(h),
        Err(e) => scene.lock().unwrap().push_log(e),
    }
    if !d.overlay_detections.is_empty() {
        let s3 = scene.clone();
        match spawn_sub::<r2r::vision_msgs::msg::Detection2DArray, _>(node, sp, &d.overlay_detections, QosProfile::default().keep_last(5), move |m| {
            let dets = m
                .detections
                .iter()
                .map(|d| {
                    let (class, score) = d.results.first().map(|r| (r.hypothesis.class_id.clone(), r.hypothesis.score)).unwrap_or_default();
                    Det2 { cx: d.bbox.center.position.x, cy: d.bbox.center.position.y, w: d.bbox.size_x, h: d.bbox.size_y, class, score }
                })
                .collect();
            let mut sc = s3.lock().unwrap();
            let c = sc.cam.entry(i).or_default();
            c.dets = dets;
            c.dets_recv = Some(Instant::now());
        }) {
            Ok(h) => hs.push(h),
            Err(e) => scene.lock().unwrap().push_log(e),
        }
    }
    if !d.overlay_depth.is_empty() {
        let s5 = scene.clone();
        match spawn_sub::<r2r::vision_msgs::msg::Detection2DArray, _>(node, sp, &d.overlay_depth, QosProfile::sensor_data().keep_last(2), move |m| {
            let depths = m
                .detections
                .iter()
                .filter_map(|d| {
                    let r = d.results.first()?;
                    let z = r.pose.pose.position.z;
                    (z.is_finite() && z > 0.0).then(|| {
                        let det = Det2 { cx: d.bbox.center.position.x, cy: d.bbox.center.position.y, w: d.bbox.size_x, h: d.bbox.size_y, class: r.hypothesis.class_id.clone(), score: r.hypothesis.score };
                        (det, z, r.pose.covariance[0].round() as i8)
                    })
                })
                .collect();
            let mut sc = s5.lock().unwrap();
            let c = sc.cam.entry(i).or_default();
            c.depths = depths;
            c.depths_recv = Some(Instant::now());
        }) {
            Ok(h) => hs.push(h),
            Err(e) => scene.lock().unwrap().push_log(e),
        }
    }
    if !d.overlay_mask.is_empty() {
        let s4 = scene.clone();
        let mut last_m: Option<Instant> = None;
        match spawn_sub::<r2r::sensor_msgs::msg::Image, _>(node, sp, &d.overlay_mask, QosProfile::default().keep_last(2), move |m| {
            if !due(&mut last_m, min_dt) || m.encoding != "mono8" {
                return;
            }
            let (w, h, step) = (m.width as usize, m.height as usize, m.step as usize);
            if m.data.len() < step * h {
                return;
            }
            let mut px = Vec::with_capacity(w * h);
            for y in 0..h {
                px.extend_from_slice(&m.data[y * step..y * step + w]);
            }
            let mut sc = s4.lock().unwrap();
            let c = sc.cam.entry(i).or_default();
            let v = c.mask.as_ref().map(|m| m.3 + 1).unwrap_or(1);
            c.mask = Some((w, h, px, v));
        }) {
            Ok(h) => hs.push(h),
            Err(e) => scene.lock().unwrap().push_log(e),
        }
    }
    hs
}

/// 영상 토픽 하나 구독 (압축이면 필요한 크기로만 풂, min_dt 보다 자주 오면 버림, want() 가 false 면 풀지 않음)
#[allow(clippy::too_many_arguments)]
pub fn image_sub<F, W>(
    node: &mut r2r::Node,
    sp: &LocalSpawner,
    topic: &str,
    q: QosProfile,
    max_w: usize,
    min_dt: std::time::Duration,
    range: (f32, f32, bool),
    cmap: String,
    mut on: F,
    mut want: W,
) -> Result<AbortHandle, String>
where
    F: FnMut(ImageData) + 'static,
    W: FnMut() -> bool + 'static,
{
    let mut last: Option<Instant> = None;
    if topic.ends_with("/compressed") {
        spawn_sub::<r2r::sensor_msgs::msg::CompressedImage, _>(node, sp, topic, q, move |m| {
            if !due(&mut last, min_dt) || !want() {
                return;
            }
            // 필요한 크기로만 푼다: JPEG 은 DCT 축소(1/2·1/4·1/8)로 풀어 계산을 줄임
            if let Ok((w, h, rgba, ow, oh)) = decode_compressed(&m.data, max_w) {
                on(ImageData { w, h, rgba, version: 0, encoding: m.format, orig_w: ow, orig_h: oh, hot: None, recv: Instant::now() });
            }
        })
    } else {
        spawn_sub::<r2r::sensor_msgs::msg::Image, _>(node, sp, topic, q, move |m| {
            if !due(&mut last, min_dt) || !want() {
                return;
            }
            let (mn, mx, norm) = range;
            if let Ok((w, h, rgba)) = to_rgba(&m, norm, mn, mx, &cmap).map(|rgba| shrink(rgba, m.width as usize, m.height as usize, max_w)) {
                on(ImageData {
                    w,
                    h,
                    rgba,
                    version: 0,
                    encoding: m.encoding.clone(),
                    orig_w: m.width as usize,
                    orig_h: m.height as usize,
                    hot: float_hot(&m),
                    recv: Instant::now(),
                });
            }
        })
    }
}

/// 폭이 max_w 를 넘으면 정수 배로 솎아 줄임 (가까운 칸). 0 이면 그대로
pub fn shrink(rgba: Vec<u8>, w: usize, h: usize, max_w: usize) -> (usize, usize, Vec<u8>) {
    if max_w == 0 || w <= max_w {
        return (w, h, rgba);
    }
    let k = w.div_ceil(max_w);
    let (w2, h2) = (w / k, h / k);
    let mut out = vec![0u8; w2 * h2 * 4];
    for y in 0..h2 {
        for x in 0..w2 {
            let s = ((y * k) * w + x * k) * 4;
            let d = (y * w2 + x) * 4;
            out[d..d + 4].copy_from_slice(&rgba[s..s + 4]);
        }
    }
    (w2, h2, out)
}

/// 앞서 받아들인 때에서 min_dt 가 지났으면 true (그리고 지금으로 적음)
fn due(last: &mut Option<Instant>, min_dt: std::time::Duration) -> bool {
    let now = Instant::now();
    if let Some(t) = *last {
        if now.duration_since(t) < min_dt {
            return false;
        }
    }
    *last = Some(now);
    true
}

fn browse_tick(b: &mut TopicBrowser) {
    b.times.push_back(Instant::now());
    while b.times.len() > 200 {
        b.times.pop_front();
    }
}

/// 토픽 보기 칸: 고른 토픽 하나만 받음. 영상이면 그 영상, 그 밖은 내용(JSON)·받은 때(Hz)·숫자 값 그래프
pub fn browse(node: &mut r2r::Node, sp: &LocalSpawner, scene: &Shared, name: &str, typ: &str) -> Option<AbortHandle> {
    let q = QosProfile::default().keep_last(5).best_effort().volatile();
    let s = scene.clone();
    let t0 = Instant::now();
    let is_img = typ == "sensor_msgs/msg/Image" || (typ == "sensor_msgs/msg/CompressedImage" && name.ends_with("/compressed"));
    if is_img {
        let s2 = s.clone();
        let on = move |img: ImageData| {
            let mut sc = s2.lock().unwrap();
            browse_tick(&mut sc.browser);
            sc.browser.image = Some(img);
        };
        return image_sub(node, sp, name, q, 480, std::time::Duration::from_millis(100), (0.0, 1.0, true), "heat".into(), on, || true).ok();
    }
    let stream = match node.subscribe_untyped(name, typ, q) {
        Ok(st) => st,
        Err(e) => {
            s.lock().unwrap().browser.error = format!("이 형은 볼 수 없음: {typ} ({e})");
            return None;
        }
    };
    let (fut, h) = futures::future::abortable(futures::StreamExt::for_each(stream, move |m| {
        if let Ok(v) = m {
            let mut sc = s.lock().unwrap();
            let b = &mut sc.browser;
            browse_tick(b);
            let num = ["range", "temperature", "data"].iter().find_map(|k| v.get(*k).and_then(|x| x.as_f64()));
            if let Some(x) = num {
                b.series.push_back((t0.elapsed().as_secs_f64(), x));
                while b.series.len() > 300 {
                    b.series.pop_front();
                }
            }
            b.json = Some(v);
            drop(sc);
            crate::ros::repaint();
        }
        futures::future::ready(())
    }));
    futures::task::LocalSpawnExt::spawn_local(sp, async move {
        let _ = fut.await;
    })
    .ok()?;
    Some(h)
}


#[cfg(test)]
mod tests {
    use super::*;

    /// 대신 볼 영상은 결과 영상이 안 올 때만 구독하고, 돌아오면 hold 뒤에 끊는다 (늘 구독하면 카메라가 장마다 JPEG 을 만듦)
    #[test]
    fn fallback_subscribes_only_while_main_is_missing() {
        use FallbackStep::*;
        let (after, hold) = (2.0, 5.0);
        // 켠 직후: 결과 영상이 한 번도 안 옴 → 바로 구독
        assert_eq!(fallback_step(None, None, after, hold), Subscribe);
        // 구독한 채 결과 영상이 아직 없음 → 그대로
        assert_eq!(fallback_step(None, Some(1.0), after, hold), Keep);
        assert_eq!(fallback_step(Some(3.0), Some(60.0), after, hold), Keep);
        // 결과 영상이 옴: hold 전에는 두고, 지나면 끊음
        assert_eq!(fallback_step(Some(0.1), Some(4.9), after, hold), Keep);
        assert_eq!(fallback_step(Some(0.1), Some(5.0), after, hold), Unsubscribe);
        // 결과 영상이 오는 동안에는 구독하지 않음
        assert_eq!(fallback_step(Some(0.1), None, after, hold), Keep);
        assert_eq!(fallback_step(Some(1.9), None, after, hold), Keep);
        // 결과 영상이 끊김(after 넘음) → 다시 구독
        assert_eq!(fallback_step(Some(2.0), None, after, hold), Subscribe);
    }
}
