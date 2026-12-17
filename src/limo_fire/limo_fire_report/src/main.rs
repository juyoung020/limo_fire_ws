//! limo_fire_report — 소방관용 보고 앱. 로봇에서 이 노드 하나를 띄우면 같은 와이파이의 폰 브라우저가 앱이 된다.
//!   ros2 launch limo_fire_report report.launch.xml [port:=8080] [pin:=1234]
#![recursion_limit = "256"] // robot.rs json() 의 항목 수

mod config;
mod http;
mod robot;
mod ros;
/// 좌표 변환은 운용 화면과 같은 코드 (두 벌 만들지 않음)
#[path = "../../limo_fire_viewer/src/tf.rs"]
#[allow(dead_code)]
mod tf;

use std::net::{TcpListener, UdpSocket};
use std::sync::{mpsc, Arc};
use std::time::Duration;

fn main() {
    if let Err(e) = start() {
        eprintln!("[limo_fire_report] {e}");
        std::process::exit(1);
    }
}

fn start() -> Result<(), String> {
    let ctx = r2r::Context::create().map_err(|e| format!("ROS 시작 실패: {e}"))?;
    let mut node = r2r::Node::create(ctx, "limo_fire_report", "").map_err(|e| format!("노드 만들기 실패: {e}"))?;
    let param = |k: &str| node.params.lock().unwrap().get(k).map(|p| p.value.clone());
    let text = |k: &str| match param(k) {
        Some(r2r::ParameterValue::String(s)) if !s.trim().is_empty() => Some(s.trim().to_string()),
        _ => None,
    };
    let path = text("config").unwrap_or_else(config::default_path);
    let mut cfg = config::load(&path)?;
    if let Some(r2r::ParameterValue::Integer(p)) = param("port") {
        if p != 0 {
            cfg.port = u16::try_from(p).map_err(|_| format!("port {p} 은 1~65535"))?;
        }
    }
    let bind = text("bind").unwrap_or_else(|| "0.0.0.0".into());
    let pin = match param("pin") {
        Some(r2r::ParameterValue::Integer(n)) => format!("{n:04}"),
        _ => text("pin").unwrap_or_else(new_pin),
    };
    if matches!(param("use_sim_time"), Some(r2r::ParameterValue::Bool(true))) {
        let ts = node.get_time_source();
        ts.enable_sim_time(&mut node).map_err(|e| format!("use_sim_time: {e}"))?;
    }

    let listener = TcpListener::bind((bind.as_str(), cfg.port)).map_err(|e| format!("{bind}:{} 를 열지 못함: {e}", cfg.port))?;
    let (tx, rx) = mpsc::channel();
    let hub = Arc::new(http::Hub::new(tx, pin.clone(), Duration::from_secs_f64(cfg.camera.stale_s), cfg.max_clients));
    {
        let hub = hub.clone();
        std::thread::Builder::new().name("listen".into()).spawn(move || http::serve(listener, hub)).map_err(|e| e.to_string())?;
    }
    eprintln!("[limo_fire_report] 폰에서 열 주소: http://{}:{}   조작 PIN: {pin}", if bind == "0.0.0.0" { my_ip() } else { bind }, cfg.port);
    ros::run(node, cfg, hub, rx)
}

/// 밖으로 나갈 때 쓰는 주소 (UDP connect 는 실제로 아무것도 보내지 않는다). 인터넷이 없으면 <로봇 IP> 로 보임
fn my_ip() -> String {
    UdpSocket::bind("0.0.0.0:0").and_then(|s| s.connect("8.8.8.8:53").and_then(|_| s.local_addr())).map(|a| a.ip().to_string()).unwrap_or_else(|_| "<로봇 IP>".into())
}

fn new_pin() -> String {
    use std::io::Read;
    let mut b = [0u8; 4];
    // 못 읽으면 추측할 수 있는 PIN 이 되므로 멈춘다
    std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut b)).expect("/dev/urandom");
    format!("{:04}", u32::from_le_bytes(b) % 10_000)
}
