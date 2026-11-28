//! 발사 기록: 조준 노드가 쏘기 직전(wait_shot) 의 거리·좌우·보정 각과 그때 영상을 남기고, 사람이 결과(명중·넘어짐·왼쪽/오른쪽 cm)를 넣으면
//! `~/launcher_shots/shots.jsonl` 에 한 줄씩 쓴다. 결과가 쌓이면 공이 휘는 양을 다시 계산해 `aim_yaw_bias_deg` 추천값을 낸다.
//! (2026-11-23 실물: 결과를 대화로 모아 손으로 계산했다 — 그 계산을 화면이 한다)

use std::io::Write;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::scene::{Data, RangeKind, Scene, ShotKind, ShotRecord};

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
        stage: sc.launcher.stage.clone(),
        desired_m: m.desired_distance_m,
        range: None,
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

/// 좌우 결과를 넣고 jsonl 에 한 줄
pub fn set_result(sc: &mut Scene, idx: usize, kind: ShotKind, cm: f32) -> Result<(), String> {
    let Some(s) = sc.launcher.shots.get_mut(idx) else { return Err("기록 없음".into()) };
    s.result = Some((kind, cm));
    write_line(s)
}

/// 앞뒤 결과를 넣고 jsonl 에 한 줄 (같은 발의 줄이 여럿이면 마지막 줄이 최종)
pub fn set_range(sc: &mut Scene, idx: usize, kind: RangeKind, cm: f32) -> Result<(), String> {
    let Some(s) = sc.launcher.shots.get_mut(idx) else { return Err("기록 없음".into()) };
    s.range = Some((kind, cm));
    write_line(s)
}

fn write_line(s: &ShotRecord) -> Result<(), String> {
    let line = serde_json::json!({
        "n": s.n, "clock": s.clock, "unix": s.unix, "stage": s.stage, "target_id": s.target_id,
        "geometry_valid": s.geometry, "pivot_distance_m": s.distance_m, "desired_distance_m": s.desired_m,
        "lateral_deg": s.lateral_deg, "aim_yaw_bias_deg": s.bias_deg,
        "result": s.result.map(|(k, _)| k.key()), "miss_left_cm": s.result.map(|(k, cm)| k.left_cm(cm)),
        "range": s.range.map(|(k, _)| k.key()), "over_cm": s.range.map(|(k, cm)| k.over_cm(cm)),
        "photo": s.photo,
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
        if kind == ShotKind::NoRelease {
            continue;
        }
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

/// 유효 발사(결과가 있고 방출됨) 중 명중(맞음·넘어짐) 수와 한쪽 정확 이항(Clopper–Pearson) 하한 90 %·95 %
pub fn stats(shots: &[ShotRecord], stage: &str) -> (usize, usize, f64, f64) {
    let valid: Vec<&ShotRecord> = shots
        .iter()
        .filter(|s| s.stage == stage && matches!(s.result, Some((k, _)) if k != ShotKind::NoRelease))
        .collect();
    let hits = valid.iter().filter(|s| matches!(s.result, Some((ShotKind::Hit | ShotKind::Topple, _)))).count();
    (hits, valid.len(), cp_lower(hits, valid.len(), 0.10), cp_lower(hits, valid.len(), 0.05))
}

/// P(X ≥ k | n, p) = alpha 를 푸는 p (k = 0 이면 0)
pub fn cp_lower(k: usize, n: usize, alpha: f64) -> f64 {
    if k == 0 || n == 0 {
        return 0.0;
    }
    let tail = |p: f64| -> f64 {
        // P(X >= k)
        let mut sum = 0.0;
        let mut c = 1.0f64; // C(n, i) 를 차례로
        for i in 0..=n {
            if i > 0 {
                c = c * (n - i + 1) as f64 / i as f64;
            }
            if i >= k {
                sum += c * p.powi(i as i32) * (1.0 - p).powi((n - i) as i32);
            }
        }
        sum
    };
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..60 {
        let m = 0.5 * (lo + hi);
        if tail(m) < alpha {
            lo = m;
        } else {
            hi = m;
        }
    }
    0.5 * (lo + hi)
}

/// 괄호 사격 다음 거리: 지금 거리에서 앞뒤 결과가 난 마지막 두 발이 모두 넘어감 → 멀리, 모두 짧음 → 가까이, 아니면 그대로.
/// 넘어감·짧음이 서로 다른 거리에서 한 번씩 나왔으면(괄호) 간격 0.05 m, 아니면 0.10 m. (다음 거리, 까닭)
pub fn bracket_next(shots: &[ShotRecord], current_m: f64) -> (f64, String) {
    let b: Vec<&ShotRecord> = shots.iter().filter(|s| s.stage == "bracket" && s.range.is_some()).collect();
    let over_at: Vec<f64> = b.iter().filter(|s| matches!(s.range, Some((RangeKind::Over, _)))).map(|s| s.desired_m).collect();
    let short_at: Vec<f64> = b.iter().filter(|s| matches!(s.range, Some((RangeKind::Short, _)))).map(|s| s.desired_m).collect();
    let bracketed = over_at.iter().any(|o| short_at.iter().any(|s| (o - s).abs() > 0.01));
    let step = if bracketed { 0.05 } else { 0.10 };
    let here: Vec<RangeKind> = b.iter().filter(|s| (s.desired_m - current_m).abs() < 0.005).filter_map(|s| s.range.map(|r| r.0)).collect();
    if here.len() < 2 {
        return (current_m, format!("이 거리({current_m:.2} m)에서 앞뒤 결과 {} 발 — 2 발까지 쏨", here.len()));
    }
    let last2 = &here[here.len() - 2..];
    let to = |d: f64| (d * 100.0).round() / 100.0;
    if last2.iter().all(|r| *r == RangeKind::Over) {
        (to(current_m + step), format!("두 발 넘어감 → {step:.2} m 멀리"))
    } else if last2.iter().all(|r| *r == RangeKind::Short) {
        (to(current_m - step), format!("두 발 짧음 → {step:.2} m 가까이"))
    } else {
        (current_m, "섞였거나 거리 맞음 → 이 거리에서 2 발 더".into())
    }
}

/// 탄착 피드백(빗맞은 반대로, 절반만): 마지막 발이 빗맞았으면 (새 보정 각, 새 정지 거리). 한 번에 ±1° · ±0.05 m 까지
pub fn feedback_next(shots: &[ShotRecord], bias_deg: f64, current_m: f64) -> Option<(f64, f64, String)> {
    let s = shots.iter().rev().find(|s| s.stage == "feedback" && s.result.is_some())?;
    let (kind, cm) = s.result?;
    if matches!(kind, ShotKind::Hit | ShotKind::Topple | ShotKind::NoRelease) {
        return None;
    }
    let d = if s.geometry && s.distance_m > 0.3 { s.distance_m } else { current_m };
    let db = (0.5 * (kind.left_cm(cm) as f64 / 100.0 / d).atan().to_degrees()).clamp(-1.0, 1.0);
    let dd = s.range.map(|(k, c)| (0.5 * k.over_cm(c) as f64 / 100.0).clamp(-0.05, 0.05)).unwrap_or(0.0);
    Some((bias_deg + db, current_m + dd, format!("{} 번 {} → 보정 {db:+.2}° · 거리 {dd:+.3} m (빗나간 양의 절반)", s.n, kind.ko())))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shot(stage: &str, d: f64, r: Option<(ShotKind, f32)>, rg: Option<(RangeKind, f32)>) -> ShotRecord {
        ShotRecord {
            n: 1, clock: String::new(), unix: 0.0, geometry: true, distance_m: d, lateral_deg: 0.0, bias_deg: 1.2,
            target_id: String::new(), photo: String::new(), result: r, stage: stage.into(), desired_m: d, range: rg,
        }
    }

    #[test]
    fn clopper_pearson_matches_table() {
        // docs/benchmarks/launcher-aim-20261127 표와 같은 값
        assert!((cp_lower(20, 20, 0.05) - 0.861).abs() < 0.001);
        assert!((cp_lower(18, 20, 0.05) - 0.717).abs() < 0.001);
        assert!((cp_lower(18, 20, 0.10) - 0.755).abs() < 0.001);
        assert_eq!(cp_lower(0, 20, 0.05), 0.0);
    }

    #[test]
    fn stats_skip_no_release_and_other_stages() {
        let v = vec![
            shot("fixed20", 1.2, Some((ShotKind::Hit, 0.0)), None),
            shot("fixed20", 1.2, Some((ShotKind::Left, 3.0)), None),
            shot("fixed20", 1.2, Some((ShotKind::NoRelease, 0.0)), None),
            shot("bracket", 1.2, Some((ShotKind::Hit, 0.0)), None),
        ];
        let (h, n, _, _) = stats(&v, "fixed20");
        assert_eq!((h, n), (1, 2));
    }

    #[test]
    fn bracket_steps_then_halves() {
        let over = Some((RangeKind::Over, 10.0));
        let short = Some((RangeKind::Short, 5.0));
        let mut v = vec![shot("bracket", 1.2, None, over), shot("bracket", 1.2, None, over)];
        assert!((bracket_next(&v, 1.2).0 - 1.3).abs() < 1e-9);
        v.push(shot("bracket", 1.3, None, short));
        v.push(shot("bracket", 1.3, None, short));
        assert!((bracket_next(&v, 1.3).0 - 1.25).abs() < 1e-9);   // 괄호 잡힘 → 0.05
        v.push(shot("bracket", 1.25, None, over));
        assert!((bracket_next(&v, 1.25).0 - 1.25).abs() < 1e-9);  // 1 발뿐 → 그대로
    }

    #[test]
    fn feedback_moves_half_toward_miss() {
        let v = vec![shot("feedback", 1.2, Some((ShotKind::Left, 4.0)), Some((RangeKind::Over, 6.0)))];
        let (b, d, _) = feedback_next(&v, 1.2, 1.2).unwrap();
        assert!((b - (1.2 + 0.5 * (0.04f64 / 1.2).atan().to_degrees())).abs() < 1e-9);
        assert!((d - 1.23).abs() < 1e-9);
        let hit = vec![shot("feedback", 1.2, Some((ShotKind::Hit, 0.0)), None)];
        assert!(feedback_next(&hit, 1.2, 1.2).is_none());
    }
}
