//! config/report.yaml
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub port: u16,
    pub state_hz: f64,
    pub max_clients: usize,
    pub stop: Stop,
    pub home: Home,
    pub fire: Fire,
    pub speed: Speed,
    pub rc: Rc,
    pub people_merge_m: f64,
    pub fire_merge_m: f64,
    pub camera: Camera,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stop {
    pub cmd_vel: String,
    pub zero_hz: f64,
    pub resend_s: f64,
    pub smoke_off_s: f64,
    pub still_v: f64,
    pub still_w: f64,
    pub still_s: f64,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Home {
    pub nav_action: String,
    pub settle_s: f64,
    pub odom_stale_s: f64,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fire {
    pub action: String,
    pub timeout_s: f64,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Speed {
    pub steps: Vec<f64>,
    pub resend_s: f64,
    pub targets: Vec<Target>,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Target {
    pub name: String,
    pub node: String,
    pub param: String,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rc {
    pub topic: String,
    pub button: usize,
    pub auto_value: i32,
    pub timeout_s: f64,
}
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Camera {
    pub topics: Vec<String>,
    pub idle_s: f64,
    pub stale_s: f64,
}

pub fn load(path: &str) -> Result<Config, String> {
    let t = std::fs::read_to_string(path).map_err(|e| format!("설정 {path}: {e}"))?;
    let c: Config = serde_yaml::from_str(&t).map_err(|e| format!("설정 {path}: {e}"))?;
    if !(c.state_hz > 0.0 && c.stop.zero_hz > 0.0 && c.stop.resend_s > 0.0 && c.max_clients > 0 && !c.camera.topics.is_empty()) {
        return Err(format!("설정 {path}: state_hz · stop.zero_hz · stop.resend_s · max_clients 는 0 보다 커야 하고 camera.topics 는 비면 안 됨"));
    }
    if c.speed.steps.is_empty() || c.speed.steps.iter().any(|v| !(*v > 0.0)) || !(c.speed.resend_s > 0.0) {
        return Err(format!("설정 {path}: speed.steps 와 speed.resend_s 는 0 보다 커야 함"));
    }
    if !(c.fire.timeout_s > 0.0) {
        return Err(format!("설정 {path}: fire.timeout_s 는 0 보다 커야 함"));
    }
    Ok(c)
}

pub fn default_path() -> String {
    for p in std::env::var("AMENT_PREFIX_PATH").unwrap_or_default().split(':') {
        let f = std::path::Path::new(p).join("share/limo_fire_report/config/report.yaml");
        if f.exists() {
            return f.to_string_lossy().into_owned();
        }
    }
    concat!(env!("CARGO_MANIFEST_DIR"), "/config/report.yaml").into()
}

#[cfg(test)]
mod tests {
    #[test]
    fn shipped_config_loads() {
        super::load(concat!(env!("CARGO_MANIFEST_DIR"), "/config/report.yaml")).unwrap();
    }
}
