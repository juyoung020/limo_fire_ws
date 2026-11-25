//! 발사 기록: 조준 노드가 쏘기 직전(wait_shot) 의 거리·좌우·보정 각과 그때 영상을 남기고, 사람이 결과(명중·넘어짐·왼쪽/오른쪽 cm)를 넣으면
//! `~/launcher_shots/shots.jsonl` 에 한 줄씩 쓴다. 결과가 쌓이면 공이 휘는 양을 다시 계산해 `aim_yaw_bias_deg` 추천값을 낸다.
//! (2026-11-23 실물: 결과를 대화로 모아 손으로 계산했다 — 그 계산을 화면이 한다)

use std::io::Write;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::scene::{Data, Scene, ShotKind, ShotRecord};

pub fn dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_else(|_| ".".into());
    PathBuf::from(home).join("launcher_shots")
}

fn unix_now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

/// 이 컴퓨터 시각 HH:MM:SS (표준 라이브러리에 지역 시각이 없어 date 를 부른다 — 쏠 때 한 번)
fn clock() -> String {
    std::process::Command::new("date")
        .arg("+%H:%M:%S")
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .unwrap_or_default()
}

/// 조준 노드가 wait_shot 으로 바뀐 순간: 최근 점검·수치(1 s 안)가 있을 때만 기록 (처음 붙을 때 다시 오는 지난 상태는 거름)
pub fn record(sc: &mut Scene) {
    let Some((at, m)) = sc.launcher.metrics.clone() else { return };
    if at.elapsed().as_secs_f32() > 1.0 {
        return;
    }
    let unix = unix_now();
    let n = sc.launcher.shots.len() + 1;
    let photo = save_photo(sc, unix);
    sc.launcher.shots.push(ShotRecord {
        n,
        clock: clock(),
        unix,
        geometry: m.geometry_valid,
        distance_m: m.pivot_distance_m,
        lateral_deg: m.lateral_deg,
        bias_deg: m.aim_yaw_bias_deg,
        target_id: m.target_id.clone(),
        photo,
        result: None,
    });
}

/// 화면이 가진 가장 최근 영상(1 s 안)을 PNG 로 — 결과 영상(YOLO 겹침) 또는 카메라
fn save_photo(sc: &Scene, unix: f64) -> String {
    // 열화상(부동소수, hot 이 있음)은 빼고 1 s 안에 받은 영상 중 가장 최근 것
    let mut list: Vec<&crate::scene::ImageData> = Vec::new();
    for d in &sc.data {
        if let Data::Image(Some(img)) = d {
            list.push(img);
        }
    }
    for c in sc.cam.values() {
        if let Some(img) = &c.image {
            list.push(img);
        }
    }
    let best = list
        .into_iter()
        .filter(|i| i.hot.is_none() && i.recv.elapsed().as_secs_f32() < 1.0 && i.rgba.len() == i.w * i.h * 4)
        .max_by_key(|i| i.recv);
    let Some(img) = best else { return String::new() };
    let (w, h, rgba) = (img.w as u32, img.h as u32, img.rgba.clone());
    let path = dir().join(format!("shot_{:.0}.png", unix));
    let p2 = path.clone();
    std::thread::spawn(move || {
        let _ = std::fs::create_dir_all(dir());
        let _ = image::save_buffer(&p2, &rgba, w, h, image::ColorType::Rgba8);
    });
    path.to_string_lossy().into_owned()
}

/// 결과를 넣고 jsonl 에 한 줄
pub fn set_result(sc: &mut Scene, idx: usize, kind: ShotKind, cm: f32) -> Result<(), String> {
    let Some(s) = sc.launcher.shots.get_mut(idx) else { return Err("기록 없음".into()) };
    s.result = Some((kind, cm));
    let line = serde_json::json!({
        "n": s.n, "clock": s.clock, "unix": s.unix, "target_id": s.target_id,
        "geometry_valid": s.geometry, "pivot_distance_m": s.distance_m, "lateral_deg": s.lateral_deg, "aim_yaw_bias_deg": s.bias_deg,
        "result": kind.key(), "miss_left_cm": kind.left_cm(cm), "photo": s.photo,
    });
    std::fs::create_dir_all(dir()).map_err(|e| e.to_string())?;
    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(dir().join("shots.jsonl")).map_err(|e| e.to_string())?;
    writeln!(f, "{line}").map_err(|e| e.to_string())
}

/// 공이 휘는 양 다시 재기: 결과가 들어간 발마다 "탄착이 표적보다 왼쪽(m)" + "쏠 때 표적이 축 왼쪽(°)" 만큼이 남은 휨.
/// 평균을 보정 각에 더한 값을 추천. (추천, 쏜 수, 남은 휨 평균 cm, 흩어짐 cm)
pub fn suggest(shots: &[ShotRecord]) -> Option<(f64, usize, f64, f64)> {
    let mut v = Vec::new();
    // 보정 각을 바꾼 뒤에는 그 뒤에 쏜 발만 본다 (남은 휨은 쏠 때의 보정 각 기준이라 섞으면 틀림)
    let Some(last) = shots.iter().rev().find(|s| s.result.is_some() && s.geometry).map(|s| s.bias_deg) else { return None };
    let bias = last;
    for s in shots {
        let (Some((kind, cm)), true) = (s.result, s.geometry) else { continue };
        if (s.bias_deg - last).abs() > 0.05 {
            continue;
        }
        let d = s.distance_m.max(0.3);
        // 표적이 축 왼쪽으로 e° 면 휨이 없을 때 공은 표적 오른쪽 d·tan(e) 에 떨어진다
        let residual = kind.left_cm(cm) as f64 / 100.0 + d * s.lateral_deg.to_radians().tan();
        v.push((residual, d));
    }
    if v.len() < 2 {
        return None;
    }
    let n = v.len() as f64;
    let mean = v.iter().map(|x| x.0).sum::<f64>() / n;
    let d = v.iter().map(|x| x.1).sum::<f64>() / n;
    let sd = (v.iter().map(|x| (x.0 - mean).powi(2)).sum::<f64>() / (n - 1.0)).sqrt();
    Some((bias + (mean / d).atan().to_degrees(), v.len(), mean * 100.0, sd * 100.0))
}
