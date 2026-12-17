//! 작은 웹 서버 (표준 라이브러리만 — 인터넷 없는 로봇에서 새 의존성 없이 빌드되게).
//! 보기: / · /api/map · /api/events(SSE, 상태 JSON) · /api/camera.jpg — 누구나. 조작: POST /api/cmd — PIN 이 맞아야
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{IpAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Sender};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Cmd {
    Stop,
    Release,
    Home,
    SetHome,
    /// 하던 일만 멈춤 (잠그지 않음)
    Halt,
    /// 장전하고 발사
    Fire,
    /// 탐사 켜기·끄기 (불 대응은 안 건드림)
    Explore(bool),
    /// 연기 속 수색 켜기·끄기 (켜면 연기 모드도 켬, 끄면 연기 모드는 그대로)
    Search(bool),
    /// 연기 모드 끄기
    SmokeOff,
    /// 대피 안내 방송
    Speaker(bool),
    /// 최고 속도: speed.steps 의 몇 번째
    Speed(usize),
}
pub type Reply = Result<String, String>;

/// ROS 스레드 ↔ 웹 스레드
pub struct Hub {
    pub state: Mutex<(u64, String)>,
    pub wake: Condvar,
    pub map: Mutex<String>,
    pub camera: Mutex<Option<(Instant, Vec<u8>)>>,
    /// 폰이 마지막으로 카메라를 달라고 한 때
    pub camera_want: Mutex<Option<Instant>>,
    pub cmds: Mutex<Sender<(Cmd, Sender<Reply>)>>,
    pub pin: String,
    pub camera_stale: Duration,
    pub max_clients: usize,
    clients: AtomicUsize,
    tries: Mutex<HashMap<IpAddr, (u32, Option<Instant>)>>,
}

impl Hub {
    pub fn new(cmds: Sender<(Cmd, Sender<Reply>)>, pin: String, camera_stale: Duration, max_clients: usize) -> Self {
        Hub {
            state: Mutex::new((0, "{}".into())), wake: Condvar::new(), map: Mutex::new("null".into()), camera: Mutex::new(None), camera_want: Mutex::new(None),
            cmds: Mutex::new(cmds), pin, camera_stale, max_clients, clients: AtomicUsize::new(0), tries: Mutex::new(HashMap::new()),
        }
    }
    pub fn publish(&self, s: String) {
        let mut g = self.state.lock().unwrap();
        g.0 += 1;
        g.1 = s;
        self.wake.notify_all();
    }
    /// PIN 확인. 같은 폰이 다섯 번 틀리면 그 폰만 20 s 막는다 (맞는 PIN 도) — 다 넣어 보지 못하게, 하지만 남이 틀려서 내 비상정지가 막히지는 않게
    pub fn check_pin(&self, from: IpAddr, pin: &str) -> Result<(), String> {
        let mut all = self.tries.lock().unwrap();
        if all.len() > 500 {
            all.retain(|_, t| t.1.is_some_and(|u| Instant::now() < u));
        }
        let t = all.entry(from).or_insert((0, None));
        if let Some(until) = t.1 {
            if Instant::now() < until {
                return Err("PIN을 여러 번 틀렸습니다. 20초 뒤 다시 하세요.".into());
            }
            *t = (0, None);
        }
        if pin == self.pin {
            t.0 = 0;
            return Ok(());
        }
        t.0 += 1;
        if t.0 >= 5 {
            t.1 = Some(Instant::now() + Duration::from_secs(20));
        }
        Err("PIN이 맞지 않습니다.".into())
    }
}

pub fn serve(listener: TcpListener, hub: Arc<Hub>) {
    for s in listener.incoming().flatten() {
        if hub.clients.fetch_add(1, Ordering::SeqCst) >= hub.max_clients * 3 {
            hub.clients.fetch_sub(1, Ordering::SeqCst);
            continue; // 닫힘
        }
        let h = hub.clone();
        let ok = std::thread::Builder::new().name("web".into()).stack_size(256 * 1024).spawn(move || {
            let _ = handle(s, &h);
            h.clients.fetch_sub(1, Ordering::SeqCst);
        });
        if ok.is_err() {
            hub.clients.fetch_sub(1, Ordering::SeqCst);
        }
    }
}

fn send(s: &mut TcpStream, code: &str, ty: &str, body: &[u8]) -> std::io::Result<()> {
    write!(s, "HTTP/1.1 {code}\r\nContent-Type: {ty}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nX-Frame-Options: DENY\r\nConnection: close\r\n\r\n", body.len())?;
    s.write_all(body)
}
const PAGE: &str = include_str!("../web/index.html");
const HTML: &str = "text/html; charset=utf-8";
const JSON: &str = "application/json; charset=utf-8";

fn handle(mut s: TcpStream, hub: &Hub) -> std::io::Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    s.set_write_timeout(Some(Duration::from_secs(5)))?;
    s.set_nodelay(true)?;
    let mut r = BufReader::new(s.try_clone()?).take(16 * 1024);
    let mut line = String::new();
    r.read_line(&mut line)?;
    let mut it = line.split_whitespace();
    let (method, target) = (it.next().unwrap_or("").to_string(), it.next().unwrap_or("").to_string());
    let path = target.split('?').next().unwrap_or("").to_string();
    let (mut len, mut json) = (0usize, false);
    loop {
        line.clear();
        if r.read_line(&mut line)? == 0 || line == "\r\n" || line == "\n" {
            break;
        }
        let l = line.to_ascii_lowercase();
        if let Some(v) = l.strip_prefix("content-length:") {
            len = v.trim().parse().unwrap_or(0);
        } else if let Some(v) = l.strip_prefix("content-type:") {
            json = v.trim().starts_with("application/json");
        }
    }
    match (method.as_str(), path.as_str()) {
        // 같은 화면 파일을 로봇용·시연용(/?demo, 로봇 없이 여는 링크)으로 같이 쓴다 — 여기서 열면 로봇 값을 받게 바꿔 보낸다
        ("GET", "/") if !target.ends_with("?demo") => send(&mut s, "200 OK", HTML, PAGE.replacen(r#"data-src="demo""#, r#"data-src="robot""#, 1).as_bytes()),
        ("GET", "/") => send(&mut s, "200 OK", HTML, PAGE.as_bytes()),
        ("GET", "/demo.js") => send(&mut s, "200 OK", "text/javascript; charset=utf-8", include_bytes!("../web/demo.js")),
        ("GET", "/manifest.json") => send(&mut s, "200 OK", JSON, include_bytes!("../web/manifest.json")),
        ("GET", "/icon.png") => send(&mut s, "200 OK", "image/png", include_bytes!("../web/icon.png")),
        ("GET", "/api/map") => {
            let m = hub.map.lock().unwrap().clone();
            send(&mut s, "200 OK", JSON, m.as_bytes())
        }
        ("GET", "/api/camera.jpg") => {
            *hub.camera_want.lock().unwrap() = Some(Instant::now());
            let img = hub.camera.lock().unwrap().as_ref().filter(|(t, _)| t.elapsed() < hub.camera_stale).map(|(_, d)| d.clone());
            match img {
                Some(d) => send(&mut s, "200 OK", "image/jpeg", &d),
                None => send(&mut s, "503 Service Unavailable", JSON, b"{}"),
            }
        }
        ("GET", "/api/events") => {
            write!(s, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: close\r\n\r\nretry: 1000\n\n")?;
            let mut seen = 0;
            loop {
                let text = {
                    let g = hub.state.lock().unwrap();
                    let (g, _) = hub.wake.wait_timeout_while(g, Duration::from_secs(2), |g| g.0 == seen).unwrap();
                    if g.0 == seen {
                        None // ROS 스레드가 멎음 — 새 상태가 없으니 폰이 "끊김" 으로 알게 빈 줄만
                    } else {
                        seen = g.0;
                        Some(g.1.clone())
                    }
                };
                match text {
                    Some(t) => write!(s, "data: {t}\n\n")?,
                    None => write!(s, ": \n\n")?,
                }
                s.flush()?;
            }
        }
        // JSON 형식만 받는다: 다른 누리집이 폰 브라우저를 시켜 몰래 보내는 요청(단순 폼 POST)은 이 형식을 못 쓴다
        ("POST", "/api/cmd") if json && len <= 1024 => {
            let mut b = vec![0; len];
            r.read_exact(&mut b)?;
            let out = run(s.peer_addr()?.ip(), &b, hub);
            let (ok, msg) = match out {
                Ok(m) => (true, m),
                Err(m) => (false, m),
            };
            send(&mut s, "200 OK", JSON, serde_json::json!({"ok": ok, "msg": msg}).to_string().as_bytes())
        }
        _ => send(&mut s, "404 Not Found", JSON, b"{}"),
    }
}

fn run(from: IpAddr, body: &[u8], hub: &Hub) -> Reply {
    let v: serde_json::Value = serde_json::from_slice(body).map_err(|_| "요청을 읽지 못했습니다.".to_string())?;
    hub.check_pin(from, v["pin"].as_str().unwrap_or(""))?;
    let cmd = match v["cmd"].as_str().unwrap_or("") {
        "login" => return Ok("조작할 수 있습니다.".into()),
        "stop" => Cmd::Stop,
        "release" => Cmd::Release,
        "home" => Cmd::Home,
        "sethome" => Cmd::SetHome,
        "halt" => Cmd::Halt,
        "fire" => Cmd::Fire,
        "explore" | "search" | "speaker" => {
            let on = v["on"].as_bool().ok_or("켤지 끌지 정하지 않았습니다.")?;
            match v["cmd"].as_str() {
                Some("explore") => Cmd::Explore(on),
                Some("search") => Cmd::Search(on),
                _ => Cmd::Speaker(on),
            }
        }
        "smoke_off" => Cmd::SmokeOff,
        "speed" => Cmd::Speed(v["step"].as_u64().ok_or("속도를 고르지 않았습니다.")? as usize),
        _ => return Err("모르는 명령입니다.".into()),
    };
    let (tx, rx) = channel();
    hub.cmds.lock().unwrap().send((cmd, tx)).map_err(|_| "로봇 쪽 프로그램이 멎었습니다. 리모컨으로 멈추세요.".to_string())?;
    rx.recv_timeout(Duration::from_secs(3)).map_err(|_| match cmd {
        Cmd::Stop => "로봇이 답하지 않습니다. 리모컨으로 멈추세요.".to_string(),
        _ => "로봇이 답하지 않습니다. 그 프로그램이 안 떠 있을 수 있습니다.".to_string(),
    })?
}

#[cfg(test)]
mod tests {
    use super::*;
    fn hub() -> (Arc<Hub>, std::sync::mpsc::Receiver<(Cmd, Sender<Reply>)>, u16) {
        let (tx, rx) = channel();
        let h = Arc::new(Hub::new(tx, "4821".into(), Duration::from_secs(2), 4));
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let h2 = h.clone();
        std::thread::spawn(move || serve(l, h2));
        (h, rx, port)
    }
    fn ask(port: u16, req: &str) -> String {
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.write_all(req.as_bytes()).unwrap();
        let mut out = String::new();
        s.read_to_string(&mut out).unwrap();
        out
    }
    fn post(port: u16, ty: &str, body: &str) -> String {
        ask(port, &format!("POST /api/cmd HTTP/1.1\r\nContent-Type: {ty}\r\nContent-Length: {}\r\n\r\n{body}", body.len()))
    }

    #[test]
    fn stop_needs_the_pin_and_reaches_the_robot() {
        let (_h, rx, port) = hub();
        assert!(post(port, "application/json", r#"{"cmd":"stop","pin":"0000"}"#).contains("\"ok\":false"));
        assert!(rx.try_recv().is_err(), "틀린 PIN 은 로봇에 안 감");
        let t = std::thread::spawn(move || {
            let (c, tx) = rx.recv_timeout(Duration::from_secs(2)).unwrap();
            assert_eq!(c, Cmd::Stop);
            tx.send(Ok("멈춤".into())).unwrap();
        });
        assert!(post(port, "application/json", r#"{"cmd":"stop","pin":"4821"}"#).contains("\"ok\":true"));
        t.join().unwrap();
    }
    #[test]
    fn on_off_commands_say_which() {
        let (_h, rx, port) = hub();
        let t = std::thread::spawn(move || {
            let mut got = vec![];
            while let Ok((c, tx)) = rx.recv_timeout(Duration::from_secs(1)) {
                got.push(c);
                tx.send(Ok(String::new())).unwrap();
            }
            got
        });
        for b in [r#""explore","on":true"#, r#""search","on":false"#, r#""speaker","on":true"#, r#""explore""#] {
            post(port, "application/json", &format!(r#"{{"cmd":{b},"pin":"4821"}}"#));
        }
        assert_eq!(t.join().unwrap(), [Cmd::Explore(true), Cmd::Search(false), Cmd::Speaker(true)], "on 이 없으면 아무것도 안 함");
    }
    #[test]
    fn plain_form_posts_are_ignored() {
        let (_h, rx, port) = hub();
        assert!(post(port, "text/plain", r#"{"cmd":"stop","pin":"4821"}"#).starts_with("HTTP/1.1 404"));
        assert!(rx.try_recv().is_err());
    }
    #[test]
    fn wrong_pins_lock_out_guessing_but_not_the_owner() {
        let (h, _rx, _) = hub();
        let (guesser, owner): (IpAddr, IpAddr) = ([10, 0, 0, 2].into(), [10, 0, 0, 3].into());
        for _ in 0..5 {
            assert!(h.check_pin(guesser, "1111").is_err());
        }
        assert!(h.check_pin(guesser, "4821").is_err(), "막힌 동안 맞는 PIN 을 받아 주면 계속 넣어 볼 수 있음");
        assert!(h.check_pin(owner, "4821").is_ok(), "남이 틀려도 비상정지는 막히지 않음");
    }
    #[test]
    fn robot_page_never_shows_made_up_data() {
        let (_h, _rx, port) = hub();
        assert!(ask(port, "GET / HTTP/1.1\r\n\r\n").contains(r#"<html lang="ko" data-src="robot">"#));
        assert!(ask(port, "GET /?demo HTTP/1.1\r\n\r\n").contains(r#"<html lang="ko" data-src="demo">"#));
    }
    #[test]
    fn events_stream_sends_the_state() {
        let (h, _rx, port) = hub();
        h.publish(r#"{"mode":"대기"}"#.into());
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.write_all(b"GET /api/events HTTP/1.1\r\n\r\n").unwrap();
        let mut got = String::new();
        let mut r = BufReader::new(s);
        while !got.contains("data:") {
            assert!(r.read_line(&mut got).unwrap() > 0);
        }
        assert!(got.contains("대기"));
    }
}
