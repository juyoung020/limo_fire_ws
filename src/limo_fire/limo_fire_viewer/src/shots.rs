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

/// 한 발의 좌우 탄착(왼쪽 +, m)과 앞뒤 탄착(넘어감 +, m). 명중·넘어짐은 과녁 몸통 안이라 좌우 0, 앞뒤 결과가 없으면 0 으로 본다.
/// 방출 안 됨·결과 전이면 None
fn impact_m(s: &ShotRecord) -> Option<(f64, f64)> {
    let (kind, cm) = s.result?;
    if kind == ShotKind::NoRelease {
        return None;
    }
    let left = kind.left_cm(cm) as f64 / 100.0;
    let over = s.range.map(|(k, c)| k.over_cm(c) as f64 / 100.0).unwrap_or(0.0);
    Some((left, over))
}

/// 분산 10 발(같은 조건): 유효 발사의 좌우·앞뒤 탄착 평균과 표본 표준편차 (cm).
/// (유효 발 수, 좌우 평균, 좌우 sd, 앞뒤 결과 있는 발 수, 앞뒤 평균, 앞뒤 sd). 두 발 안 되면 None
pub fn spread(shots: &[ShotRecord], stage: &str) -> Option<(usize, f64, f64, usize, f64, f64)> {
    let v: Vec<&ShotRecord> = shots.iter().filter(|s| s.stage == stage && impact_m(s).is_some()).collect();
    if v.len() < 2 {
        return None;
    }
    let ms = |xs: &[f64]| -> (f64, f64) {
        let n = xs.len() as f64;
        let m = xs.iter().sum::<f64>() / n;
        let sd = if xs.len() > 1 { (xs.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (n - 1.0)).sqrt() } else { 0.0 };
        (m * 100.0, sd * 100.0)
    };
    let lat: Vec<f64> = v.iter().filter_map(|s| impact_m(s)).map(|x| x.0).collect();
    let rng: Vec<f64> = v.iter().filter(|s| s.range.is_some()).filter_map(|s| impact_m(s)).map(|x| x.1).collect();
    let (lm, lsd) = ms(&lat);
    let (rm, rsd) = if rng.is_empty() { (0.0, 0.0) } else { ms(&rng) };
    Some((lat.len(), lm, lsd, rng.len(), rm, rsd))
}

/// 최소 제곱 직선 y = a·x + c. x 퍼짐이 min_spread 보다 작으면 None
fn line_fit(pts: &[(f64, f64)], min_spread: f64) -> Option<(f64, f64)> {
    if pts.len() < 2 {
        return None;
    }
    let n = pts.len() as f64;
    let mx = pts.iter().map(|p| p.0).sum::<f64>() / n;
    let my = pts.iter().map(|p| p.1).sum::<f64>() / n;
    let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p.0), hi.max(p.0)));
    if hi - lo < min_spread {
        return None;
    }
    let sxx = pts.iter().map(|p| (p.0 - mx).powi(2)).sum::<f64>();
    let sxy = pts.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum::<f64>();
    let a = sxy / sxx;
    Some((a, my - a * mx))
}

/// ARCHER 방식 다음 발 (Kormushev 2013 의 "가까운 N 발의 (조준값, 2D 탄착 오차) 로 국소 선형 회귀 → 오차 0 이 되는 조준값" 을
/// 이 발사대에 맞게 줄인 것 — 좌우는 보정 각, 앞뒤는 정지 거리, 서로 따로 1 차 회귀). 논문 전체 재현이 아니다.
///
/// - 좌우: 오차 e = 탄착 왼쪽 각(°, 쏠 때 남은 좌우 오차 포함) 을 보정 각 b 에 맞춰 e = a·b + c. 기대 기울기 −1
///   (보정 +1° = 축을 오른쪽 1° → 탄착 1° 오른쪽). 최근 ARCHER 발 N(=5) 개, 보정 각 퍼짐 0.3° 이상이고 a 가 −2 ~ −0.5 면 회귀값,
///   아니면 기울기 −1 로 마지막 발에서 한 번에 다 고침(피드백 단계는 절반).
/// - 앞뒤: 넘어감 o(m) 를 정지 거리 D 에 맞춰 o = k·D + c. 기대 기울기 −1 (가까이 설수록 더 넘어감). 퍼짐 0.03 m 이상, k 가 −3 ~ −0.3 이면 회귀.
/// - 한 번에 ±1° · ±0.05 m 까지. 마지막 발이 명중이고 앞뒤도 맞음이면 그대로.
/// (새 보정 각, 새 정지 거리, 까닭)
pub fn archer_next(shots: &[ShotRecord], bias_deg: f64, current_m: f64) -> Option<(f64, f64, String)> {
    const N: usize = 5;
    let rows: Vec<(&ShotRecord, (f64, f64))> =
        shots.iter().filter(|s| s.stage == "archer").filter_map(|s| impact_m(s).map(|i| (s, i))).collect();
    let (last, (l_left, l_over)) = *rows.last()?;
    let recent = &rows[rows.len().saturating_sub(N)..];
    let dist = |s: &ShotRecord| if s.geometry && s.distance_m > 0.3 { s.distance_m } else { current_m.max(0.3) };
    // 좌우 오차 (°): 탄착이 표적 왼쪽인 각 + 쏠 때 표적이 축 왼쪽이던 각(그만큼은 조준 잘못 — 보정 각 탓이 아님)
    let lat_err = |s: &ShotRecord, left: f64| (left / dist(s)).atan().to_degrees() + if s.geometry { s.lateral_deg } else { 0.0 };
    let lat_pts: Vec<(f64, f64)> = recent.iter().map(|(s, (l, _))| (s.bias_deg, lat_err(*s, *l))).collect();
    let rng_pts: Vec<(f64, f64)> = recent.iter().filter(|(s, _)| s.range.is_some() || matches!(s.result, Some((ShotKind::Hit | ShotKind::Topple, _)))).map(|(s, (_, o))| (s.desired_m, *o)).collect();
    let hit = matches!(last.result, Some((ShotKind::Hit | ShotKind::Topple, _)));
    let range_good = last.range.map_or(true, |(k, _)| k == RangeKind::Good);
    if hit && range_good {
        return Some((bias_deg, current_m, format!("{} 번 명중 — 그대로", last.n)));
    }
    // 좌우
    let (b_target, lat_how) = match line_fit(&lat_pts, 0.3) {
        Some((a, c)) if (-2.0..=-0.5).contains(&a) => (-c / a, format!("회귀 {} 발 (기울기 {a:.2})", lat_pts.len())),
        _ => (last.bias_deg + lat_err(last, l_left), "기울기 −1 가정 (보정 각 퍼짐 부족 또는 기울기 이상)".to_string()),
    };
    let db = if hit { 0.0 } else { (b_target - bias_deg).clamp(-1.0, 1.0) };
    // 앞뒤
    let (d_target, rng_how) = match line_fit(&rng_pts, 0.03) {
        Some((k, c)) if (-3.0..=-0.3).contains(&k) => (-c / k, format!("회귀 {} 발 (기울기 {k:.2})", rng_pts.len())),
        _ => (last.desired_m + l_over, "기울기 −1 가정".to_string()),
    };
    let dd = if range_good { 0.0 } else { (d_target - current_m).clamp(-0.05, 0.05) };
    Some((
        bias_deg + db,
        current_m + dd,
        format!("{} 번 기준 · 좌우 {lat_how} → {db:+.2}° · 앞뒤 {rng_how} → {dd:+.3} m (한 번에 ±1° · ±0.05 m)", last.n),
    ))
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

    #[test]
    fn spread_mean_and_sd_in_cm() {
        let v = vec![
            shot("spread10", 1.2, Some((ShotKind::Left, 2.0)), Some((RangeKind::Over, 4.0))),
            shot("spread10", 1.2, Some((ShotKind::Right, 2.0)), Some((RangeKind::Short, 4.0))),
            shot("spread10", 1.2, Some((ShotKind::NoRelease, 0.0)), None),
        ];
        let (n, lm, lsd, nr, rm, rsd) = spread(&v, "spread10").unwrap();
        assert_eq!((n, nr), (2, 2));
        assert!(lm.abs() < 1e-9 && rm.abs() < 1e-9);
        assert!((lsd - 8f64.sqrt()).abs() < 1e-9 && (rsd - 32f64.sqrt()).abs() < 1e-9);
    }

    fn archer(bias: f64, d: f64, left_cm: f32, over_cm: f32) -> ShotRecord {
        let r = if left_cm >= 0.0 { (ShotKind::Left, left_cm) } else { (ShotKind::Right, -left_cm) };
        let rg = if over_cm >= 0.0 { (RangeKind::Over, over_cm) } else { (RangeKind::Short, -over_cm) };
        ShotRecord { bias_deg: bias, ..shot("archer", d, Some(r), Some(rg)) }
    }

    #[test]
    fn archer_first_shot_corrects_fully_with_unit_slope() {
        // 왼쪽 1.8 cm (1.2 m 에서 약 0.86° — 한 번 한도 1° 안) · 넘어감 3 cm → 보정 +0.86°, 거리 +0.03 m
        let v = vec![archer(1.2, 1.2, 1.8, 3.0)];
        let (b, d, _) = archer_next(&v, 1.2, 1.2).unwrap();
        // 탄착 cm 는 f32 로 남으니 1e-6 까지
        assert!((b - (1.2 + (0.018f64 / 1.2).atan().to_degrees())).abs() < 1e-6);
        assert!((d - 1.23).abs() < 1e-6);
    }

    #[test]
    fn archer_regression_finds_zero_crossing() {
        // 참 모형: 왼쪽 각 = 2.0 − 1.0·보정 (°) → 보정 2.0° 에서 0. 넘어감 = 1.25 − D (m) → D 1.25
        let to_cm = |deg: f64, d: f64| (100.0 * d * deg.to_radians().tan()) as f32;
        let v = vec![
            archer(1.0, 1.20, to_cm(1.0, 1.20), 5.0),
            archer(1.5, 1.22, to_cm(0.5, 1.22), 3.0),
        ];
        let (b, d, why) = archer_next(&v, 1.5, 1.22).unwrap();
        assert!((b - 2.0).abs() < 0.02, "{b} {why}");
        assert!((d - 1.25).abs() < 0.002, "{d} {why}");
        assert!(why.contains("회귀"));
    }

    #[test]
    fn archer_clamps_and_keeps_hits() {
        let v = vec![archer(0.0, 1.2, 20.0, -30.0)];
        let (b, d, _) = archer_next(&v, 0.0, 1.2).unwrap();
        assert!((b - 1.0).abs() < 1e-9 && (d - 1.15).abs() < 1e-9);
        let hit = vec![shot("archer", 1.2, Some((ShotKind::Hit, 0.0)), Some((RangeKind::Good, 0.0)))];
        let (b, d, _) = archer_next(&hit, 1.2, 1.2).unwrap();
        assert!((b - 1.2).abs() < 1e-9 && (d - 1.2).abs() < 1e-9);
    }
}
