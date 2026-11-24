//! 작은 TF 버퍼: /tf(시간마다 몇 초 이력)·/tf_static 을 모아 두고 두 프레임 사이 변환을 찾는다.
//! RViz 와 달리 범위 밖 시각은 가장 가까운 값으로 붙인다(화면만 그리므로 "extrapolation" 으로 안 그리는 것보다 낫다).
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Iso {
    /// 이동 (x, y, z)
    pub t: [f64; 3],
    /// 회전 사원수 (x, y, z, w)
    pub q: [f64; 4],
}

impl Iso {
    pub const IDENTITY: Iso = Iso { t: [0.0; 3], q: [0.0, 0.0, 0.0, 1.0] };

    pub fn from_xyz_yaw(x: f64, y: f64, z: f64, yaw: f64) -> Iso {
        Iso { t: [x, y, z], q: [0.0, 0.0, (yaw * 0.5).sin(), (yaw * 0.5).cos()] }
    }

    pub fn normalized(mut self) -> Iso {
        let n = (self.q.iter().map(|v| v * v).sum::<f64>()).sqrt();
        if n > 1e-12 {
            for v in self.q.iter_mut() {
                *v /= n;
            }
        } else {
            self.q = [0.0, 0.0, 0.0, 1.0];
        }
        self
    }

    pub fn rotate(&self, v: [f64; 3]) -> [f64; 3] {
        let [x, y, z, w] = self.q;
        // v' = q v q*  (전개식)
        let (ux, uy, uz) = (x, y, z);
        let dot_uv = ux * v[0] + uy * v[1] + uz * v[2];
        let dot_uu = ux * ux + uy * uy + uz * uz;
        let cross = [uy * v[2] - uz * v[1], uz * v[0] - ux * v[2], ux * v[1] - uy * v[0]];
        let s = w * w - dot_uu;
        [
            2.0 * dot_uv * ux + s * v[0] + 2.0 * w * cross[0],
            2.0 * dot_uv * uy + s * v[1] + 2.0 * w * cross[1],
            2.0 * dot_uv * uz + s * v[2] + 2.0 * w * cross[2],
        ]
    }

    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let r = self.rotate(p);
        [r[0] + self.t[0], r[1] + self.t[1], r[2] + self.t[2]]
    }

    /// self ∘ o (먼저 o, 다음 self)
    pub fn mul(&self, o: &Iso) -> Iso {
        let [x1, y1, z1, w1] = self.q;
        let [x2, y2, z2, w2] = o.q;
        let q = [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ];
        Iso { t: self.apply(o.t), q }
    }

    pub fn inverse(&self) -> Iso {
        let qi = [-self.q[0], -self.q[1], -self.q[2], self.q[3]];
        let inv = Iso { t: [0.0; 3], q: qi };
        let t = inv.rotate(self.t);
        Iso { t: [-t[0], -t[1], -t[2]], q: qi }
    }

    /// z 축 회전각(rad) — 위에서 본 방향
    pub fn yaw(&self) -> f64 {
        let [x, y, z, w] = self.q;
        (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
    }

    fn lerp(a: &Iso, b: &Iso, s: f64) -> Iso {
        let t = [
            a.t[0] + (b.t[0] - a.t[0]) * s,
            a.t[1] + (b.t[1] - a.t[1]) * s,
            a.t[2] + (b.t[2] - a.t[2]) * s,
        ];
        // 짧은 쪽 nlerp (몇 ms 사이라 slerp 와 차이 없음)
        let mut bq = b.q;
        let d: f64 = a.q.iter().zip(bq.iter()).map(|(x, y)| x * y).sum();
        if d < 0.0 {
            for v in bq.iter_mut() {
                *v = -*v;
            }
        }
        let q = [
            a.q[0] + (bq[0] - a.q[0]) * s,
            a.q[1] + (bq[1] - a.q[1]) * s,
            a.q[2] + (bq[2] - a.q[2]) * s,
            a.q[3] + (bq[3] - a.q[3]) * s,
        ];
        Iso { t, q }.normalized()
    }
}

struct Edge {
    parent: String,
    /// (시각 ns, 변환 child→parent) 시각 순
    hist: Vec<(i64, Iso)>,
    /// 마지막으로 받은 때 (입력 상태 점: 위치·바퀴가 늦는지)
    recv: std::time::Instant,
}

pub struct TfBuffer {
    dynamic: HashMap<String, Edge>,
    statics: HashMap<String, (String, Iso)>,
    history_ns: i64,
}

fn strip(f: &str) -> &str {
    f.trim_start_matches('/')
}

impl TfBuffer {
    pub fn new(history_s: f64) -> Self {
        TfBuffer { dynamic: HashMap::new(), statics: HashMap::new(), history_ns: (history_s * 1e9) as i64 }
    }

    pub fn insert(&mut self, parent: &str, child: &str, stamp_ns: i64, iso: Iso, is_static: bool) {
        let parent = strip(parent).to_string();
        let child = strip(child).to_string();
        if is_static {
            self.statics.insert(child, (parent, iso));
            return;
        }
        let hist_ns = self.history_ns;
        let e = self.dynamic.entry(child).or_insert_with(|| Edge { parent: parent.clone(), hist: Vec::new(), recv: std::time::Instant::now() });
        e.parent = parent;
        e.recv = std::time::Instant::now();
        if let Some(&(last, _)) = e.hist.last() {
            // 녹화를 처음부터 다시 틀면(시간이 1 s 넘게 뒤로) 이력을 버린다
            if stamp_ns + 1_000_000_000 < last {
                e.hist.clear();
            }
        }
        let pos = e.hist.partition_point(|(t, _)| *t <= stamp_ns);
        e.hist.insert(pos, (stamp_ns, iso));
        if let Some(&(newest, _)) = e.hist.last() {
            let cut = e.hist.partition_point(|(t, _)| *t < newest - hist_ns);
            if cut > 0 && e.hist.len() > 2 {
                e.hist.drain(0..cut.min(e.hist.len() - 2));
            }
        }
    }

    /// parent 가 이 프레임인 움직이는 변환을 모두 잊음 (지도 초기화: 옛 map → odom 이력으로 보간하지 않게)
    pub fn forget_children_of(&mut self, parent: &str) {
        let parent = strip(parent);
        self.dynamic.retain(|_, e| e.parent != parent);
    }

    /// child 프레임 변환을 마지막으로 받은 뒤 지난 시간 (정적이면 0, 없으면 None)
    pub fn age_of(&self, child: &str) -> Option<std::time::Duration> {
        let child = strip(child);
        if self.statics.contains_key(child) {
            return Some(std::time::Duration::ZERO);
        }
        self.dynamic.get(child).map(|e| e.recv.elapsed())
    }

    pub fn frames(&self) -> Vec<String> {
        let mut v: Vec<String> = self.dynamic.keys().chain(self.statics.keys()).cloned().collect();
        for e in self.dynamic.values() {
            v.push(e.parent.clone());
        }
        for (p, _) in self.statics.values() {
            v.push(p.clone());
        }
        v.sort();
        v.dedup();
        v
    }

    /// child→parent 한 단계. stamp 0 = 가장 최근
    fn step(&self, child: &str, stamp_ns: i64) -> Option<(&str, Iso)> {
        if let Some((p, iso)) = self.statics.get(child) {
            return Some((p.as_str(), *iso));
        }
        let e = self.dynamic.get(child)?;
        let h = &e.hist;
        if h.is_empty() {
            return None;
        }
        if stamp_ns == 0 || stamp_ns >= h[h.len() - 1].0 {
            return Some((e.parent.as_str(), h[h.len() - 1].1));
        }
        if stamp_ns <= h[0].0 {
            return Some((e.parent.as_str(), h[0].1));
        }
        let i = h.partition_point(|(t, _)| *t <= stamp_ns);
        let (t0, a) = &h[i - 1];
        let (t1, b) = &h[i];
        let s = if t1 > t0 { (stamp_ns - t0) as f64 / (t1 - t0) as f64 } else { 0.0 };
        Some((e.parent.as_str(), Iso::lerp(a, b, s)))
    }

    /// frame 에서 뿌리까지: (프레임 이름, frame→그 프레임 변환) 목록
    fn chain(&self, frame: &str, stamp_ns: i64) -> Vec<(String, Iso)> {
        let mut out = vec![(frame.to_string(), Iso::IDENTITY)];
        let mut cur = frame.to_string();
        let mut acc = Iso::IDENTITY;
        for _ in 0..64 {
            match self.step(&cur, stamp_ns) {
                Some((p, iso)) => {
                    acc = iso.mul(&acc);
                    cur = p.to_string();
                    out.push((cur.clone(), acc));
                }
                None => break,
            }
        }
        out
    }

    /// source 프레임의 점을 target 프레임으로 옮기는 변환
    pub fn lookup(&self, target: &str, source: &str, stamp_ns: i64) -> Option<Iso> {
        let target = strip(target);
        let source = strip(source);
        if target == source {
            return Some(Iso::IDENTITY);
        }
        let cs = self.chain(source, stamp_ns);
        let ct = self.chain(target, stamp_ns);
        for (fs, s_to_f) in &cs {
            if let Some((_, t_to_f)) = ct.iter().find(|(ft, _)| ft == fs) {
                return Some(t_to_f.inverse().mul(s_to_f));
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(b.iter()).all(|(x, y)| (x - y).abs() < 1e-9)
    }

    #[test]
    fn chain_and_inverse() {
        let mut tf = TfBuffer::new(10.0);
        tf.insert("map", "odom", 0, Iso::from_xyz_yaw(1.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2), true);
        tf.insert("odom", "base_link", 5, Iso::from_xyz_yaw(1.0, 0.0, 0.0, 0.0), false);
        tf.insert("base_link", "laser_link", 0, Iso::from_xyz_yaw(0.1, 0.0, 0.2, 0.0), true);
        // 레이저 원점 → map: odom 에서 (1.1,0,0.2), 90° 돌려 (0,1.1) + (1,0)
        let iso = tf.lookup("map", "laser_link", 0).unwrap();
        assert!(close(iso.apply([0.0, 0.0, 0.0]), [1.0, 1.1, 0.2]));
        let back = tf.lookup("laser_link", "map", 0).unwrap();
        assert!(close(back.apply([1.0, 1.1, 0.2]), [0.0, 0.0, 0.0]));
    }

    #[test]
    fn interpolates() {
        let mut tf = TfBuffer::new(10.0);
        tf.insert("odom", "base_link", 1_000_000_000, Iso::from_xyz_yaw(0.0, 0.0, 0.0, 0.0), false);
        tf.insert("odom", "base_link", 2_000_000_000, Iso::from_xyz_yaw(2.0, 0.0, 0.0, 0.0), false);
        let iso = tf.lookup("odom", "base_link", 1_500_000_000).unwrap();
        assert!(close(iso.t, [1.0, 0.0, 0.0]));
    }

    #[test]
    fn replay_resets_history() {
        let mut tf = TfBuffer::new(10.0);
        tf.insert("odom", "base_link", 50_000_000_000, Iso::from_xyz_yaw(5.0, 0.0, 0.0, 0.0), false);
        tf.insert("odom", "base_link", 1_000_000_000, Iso::from_xyz_yaw(1.0, 0.0, 0.0, 0.0), false);
        assert!(close(tf.lookup("odom", "base_link", 0).unwrap().t, [1.0, 0.0, 0.0]));
    }
}
