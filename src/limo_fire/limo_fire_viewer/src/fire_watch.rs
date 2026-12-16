//! 불이 왜 감지되지 않는지: 카메라 → 불 탐지(YOLO) → 점수 → 거리(깊이) 순서로 보고, 처음 막힌 곳을 까닭으로 낸다.
//! 임무 BT 없이도 동작한다. 기준 값(점수·장 수)은 임무 BT IsFireDetected·물체 지도와 같다 (viewer.yaml panels.fire).
use std::collections::VecDeque;
use std::time::Instant;

use crate::config::FirePanelCfg;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FireView {
    NoCamera,
    NoDetector,
    /// 화면에 불이 없음 (까닭이 아니라 평소)
    NotSeen,
    /// 불 같은 것이 있으나 점수가 낮음 (가장 높은 점수)
    LowScore(f64),
    /// 점수는 되는데 이어서 안 보임 (window_s 동안 본 장 수)
    Flicker(usize),
    /// 불은 확실한데 거리를 못 잼 (화면에서의 너비 px)
    NoDistance(f64),
    Detected,
}

impl FireView {
    /// 불이 보이기는 하는데 감지까지 못 간 것
    fn partial(&self) -> bool {
        matches!(self, FireView::LowScore(_) | FireView::Flicker(_) | FireView::NoDistance(_))
    }
    /// 단추를 주황으로
    pub fn warn(&self) -> bool {
        self.partial() || matches!(self, FireView::NoCamera | FireView::NoDetector)
    }
    /// (단추에 쓸 짧은 말, 무슨 일인지, 할 일)
    pub fn text(&self) -> (&'static str, String, &'static str) {
        match self {
            FireView::NoCamera => ("카메라 안 들어옴", "카메라 영상이 안 와서 불을 볼 수 없음".into(), "카메라 연결과 real.launch.xml 이 떠 있는지 확인"),
            FireView::NoDetector => ("불 탐지 꺼짐", "카메라는 오는데 불을 찾는 프로그램(YOLO)이 답하지 않음".into(), "perception:=false 로 켜지 않았는지 확인"),
            FireView::NotSeen => ("화면에 불 없음", "카메라와 불 탐지는 정상이고, 지금 카메라 화면에 불이 안 보임".into(), "불이 있다면 로봇을 불 쪽으로 돌리거나, 가리는 것을 치우기"),
            FireView::LowScore(s) => ("불인지 확실하지 않음", format!("불 같은 것이 보이지만 확신이 {:.0} % 로 낮아 불로 치지 않음", s * 100.0), "더 가까이 가거나, 불 모형이 정면으로 보이게 하고, 조명을 밝게"),
            FireView::Flicker(n) => ("불이 끊겨 보임", format!("불이 잠깐씩만 보임 (최근 1초에 {n}장)"), "로봇을 잠깐 세우기. 불이 가려지지 않았는지 확인"),
            FireView::NoDistance(w) => ("거리 못 잼", format!("불은 보이는데 거리를 못 재서 지도에 못 올리고 조준도 못 함 (화면에서 불 너비 {w:.0} px)"), "불을 1 m 안팎으로 가까이 두거나, 로봇을 불 쪽으로 다가가게"),
            FireView::Detected => ("불 감지됨", "불을 찾았고 거리도 쟀음".into(), ""),
        }
    }
}

#[derive(Debug, Default)]
pub struct FireWatch {
    det_at: Option<Instant>,
    /// 장마다 가장 확실한 불 (점수, 너비 px) — 불이 없는 장은 넣지 않음
    fires: VecDeque<(Instant, f64, f64)>,
    /// 불 거리를 마지막으로 잰 때
    depth_at: Option<Instant>,
    /// 보이기는 했는데 감지까지 못 간 마지막 까닭 (로봇이 돌면 금방 "화면에 불 없음" 이 되므로 남겨 둠)
    last: Option<(Instant, FireView)>,
}

impl FireWatch {
    /// 탐지 한 장 (클래스, 점수, 너비 px)
    pub fn frame<'a>(&mut self, dets: impl Iterator<Item = (&'a str, f64, f64)>, c: &FirePanelCfg, now: Instant) {
        self.det_at = Some(now);
        if let Some((_, s, w)) = dets.filter(|d| d.0 == c.class).max_by(|a, b| a.1.total_cmp(&b.1)) {
            self.fires.push_back((now, s, w));
        }
        self.trim(c, now);
    }

    pub fn measured(&mut self, now: Instant) {
        self.depth_at = Some(now);
    }

    fn trim(&mut self, c: &FirePanelCfg, now: Instant) {
        while self.fires.front().is_some_and(|f| now.duration_since(f.0).as_secs_f32() > c.window_s) {
            self.fires.pop_front();
        }
    }

    /// camera: 영상이 오고 있음, on_map: 물체 지도에 불이 있음 (거리를 재야 오른다)
    pub fn view(&mut self, camera: bool, on_map: bool, c: &FirePanelCfg, now: Instant) -> FireView {
        self.trim(c, now);
        let fresh = |t: Option<Instant>, s: f32| t.is_some_and(|t| now.duration_since(t).as_secs_f32() <= s);
        let v = if !fresh(self.det_at, c.stale_s) {
            if camera { FireView::NoDetector } else { FireView::NoCamera }
        } else if on_map {
            FireView::Detected
        } else {
            let strong = self.fires.iter().filter(|f| f.1 >= c.min_score).count();
            match self.fires.iter().max_by(|a, b| a.1.total_cmp(&b.1)) {
                None => FireView::NotSeen,
                Some(_) if strong >= c.min_hits => {
                    if fresh(self.depth_at, c.window_s) { FireView::Detected } else { FireView::NoDistance(self.fires.back().map(|f| f.2).unwrap_or(0.0)) }
                }
                Some(_) if strong > 0 => FireView::Flicker(strong),
                Some(best) => FireView::LowScore(best.1),
            }
        };
        if v.partial() {
            self.last = Some((now, v));
        } else if v == FireView::Detected {
            self.last = None;
        }
        v
    }

    pub fn last(&self) -> Option<(Instant, FireView)> {
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn ms(t: Instant, m: u64) -> Instant {
        t + Duration::from_millis(m)
    }
    /// 0.1 s 마다 10 장
    fn feed(w: &mut FireWatch, t: Instant, class: &str, score: f64, every: u64) {
        let c = FirePanelCfg::default();
        for k in 0..10 {
            let hit = k % every == 0;
            w.frame([("door", 0.9, 80.0), (class, score, 18.0)].into_iter().take(if hit { 2 } else { 1 }), &c, ms(t, k * 100));
        }
    }

    #[test]
    fn each_broken_stage_gives_its_own_reason() {
        let (t, c) = (Instant::now(), FirePanelCfg::default());
        let now = ms(t, 950);
        let mut w = FireWatch::default();
        assert_eq!(w.view(false, false, &c, t), FireView::NoCamera);
        assert_eq!(w.view(true, false, &c, t), FireView::NoDetector);
        feed(&mut w, t, "person", 0.9, 1);
        assert_eq!(w.view(true, false, &c, now), FireView::NotSeen);
        let mut w = FireWatch::default();
        feed(&mut w, t, "fire", 0.42, 1);
        assert_eq!(w.view(true, false, &c, now), FireView::LowScore(0.42));
        let mut w = FireWatch::default();
        feed(&mut w, t, "fire", 0.9, 5);
        assert_eq!(w.view(true, false, &c, now), FireView::Flicker(2)); // 3 장부터 불로 침 (BT IsFireDetected 와 같게)
        let mut w = FireWatch::default();
        feed(&mut w, t, "fire", 0.9, 4);
        assert_eq!(w.view(true, false, &c, now), FireView::NoDistance(18.0));
        let mut w = FireWatch::default();
        feed(&mut w, t, "fire", 0.9, 1); // 2026-12-15 실물: 18 px, 깊이 0/150
        assert_eq!(w.view(true, false, &c, now), FireView::NoDistance(18.0));
        w.measured(now);
        assert_eq!(w.view(true, false, &c, now), FireView::Detected);
    }

    #[test]
    fn fire_on_map_is_detected_even_when_looking_away_but_not_when_detector_is_dead() {
        let (t, c) = (Instant::now(), FirePanelCfg::default());
        let mut w = FireWatch::default();
        feed(&mut w, t, "person", 0.9, 1);
        assert_eq!(w.view(true, true, &c, ms(t, 950)), FireView::Detected);
        assert_eq!(w.view(true, true, &c, ms(t, 9000)), FireView::NoDetector);
    }

    #[test]
    fn last_reason_survives_turning_away_until_detected() {
        let (t, c) = (Instant::now(), FirePanelCfg::default());
        let mut w = FireWatch::default();
        feed(&mut w, t, "fire", 0.9, 1);
        w.view(true, false, &c, ms(t, 950));
        feed(&mut w, ms(t, 3000), "person", 0.9, 1);
        assert_eq!(w.view(true, false, &c, ms(t, 3950)), FireView::NotSeen);
        assert_eq!(w.last().unwrap().1, FireView::NoDistance(18.0));
        w.view(true, true, &c, ms(t, 3960));
        assert!(w.last().is_none());
    }
}
