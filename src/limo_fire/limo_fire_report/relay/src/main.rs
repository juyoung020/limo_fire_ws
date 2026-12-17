//! 보기 전용 중계: 보고 앱(limo_fire_report)의 상태·지도·카메라를 한 번만 받아 여러 폰에 나눠 준다.
//!   report_relay <로봇 주소:포트> <열 주소:포트>      예: report_relay 192.0.2.10:8080 127.0.0.1:8070
//! 로봇에 명령을 보내는 코드가 아예 없다 — 여기서 받는 것은 GET 세 가지뿐이고, 로봇에도 GET 만 보낸다.
use std::io::{BufRead, BufReader, Error, ErrorKind, Read, Result, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::sleep;
use std::time::{Duration, Instant};

const MAX_PHONES: usize = 150; // 동시에 여는 연결
const STALE: Duration = Duration::from_secs(4); // 이보다 오래된 값은 안 준다 — 멈춘 화면을 지금 것처럼 보이지 않게
const CAMERA_EVERY: Duration = Duration::from_millis(400);
const CAMERA_IDLE: Duration = Duration::from_secs(8); // 이만큼 아무도 안 보면 로봇에서 안 받음

type Slot = Mutex<Option<(Instant, Arc<Vec<u8>>)>>;
#[derive(Default)]
struct Hub {
    state: Slot,
    map: Slot,
    camera: Slot,
    camera_want: Mutex<Option<Instant>>,
    phones: AtomicUsize,
}

fn bad(m: &str) -> Error {
    Error::new(ErrorKind::InvalidData, m)
}

/// 로봇에 GET 하나 — 머리글을 지나 본문을 읽을 자리까지
fn get(robot: &str, path: &str) -> Result<BufReader<TcpStream>> {
    let addr = robot.parse().map_err(|_| bad("로봇 주소는 IP:포트"))?;
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(4))?;
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    write!(s, "GET {path} HTTP/1.1\r\nHost: robot\r\nConnection: close\r\n\r\n")?;
    let mut r = BufReader::new(s);
    let mut line = String::new();
    r.read_line(&mut line)?;
    if !line.contains(" 200 ") {
        return Err(bad(line.trim()));
    }
    while { line.clear(); r.read_line(&mut line)? > 2 } {}
    Ok(r)
}
fn body(robot: &str, path: &str) -> Result<Vec<u8>> {
    let mut b = Vec::new();
    get(robot, path)?.take(8 << 20).read_to_end(&mut b)?;
    Ok(b)
}
fn put(slot: &Slot, b: Vec<u8>) {
    *slot.lock().unwrap() = Some((Instant::now(), Arc::new(b)));
}

/// 상태 JSON 안의 지도 번호 ("map_rev":12)
fn map_rev(s: &str) -> Option<&str> {
    let t = &s[s.find("\"map_rev\":")? + 10..];
    Some(&t[..t.find(|c: char| !c.is_ascii_digit())?])
}

fn follow_state(robot: &str, hub: &Hub) -> Result<()> {
    let mut r = get(robot, "/api/events")?;
    let (mut line, mut rev) = (String::new(), String::new());
    loop {
        line.clear();
        if r.read_line(&mut line)? == 0 {
            return Err(bad("로봇이 연결을 닫음"));
        }
        let Some(s) = line.strip_prefix("data: ") else { continue };
        let s = s.trim_end();
        // 폰은 번호가 바뀌면 지도를 받아 가므로 지도를 먼저 갖춘다
        if let Some(now) = map_rev(s).filter(|n| *n != rev) {
            let now = now.to_string();
            if let Ok(m) = body(robot, "/api/map") {
                put(&hub.map, m);
                rev = now;
            }
        }
        put(&hub.state, s.as_bytes().to_vec());
    }
}

fn answer(s: &mut TcpStream, code: &str, ty: &str, b: &[u8]) -> Result<()> {
    // 공개 시연 페이지(다른 주소)에서 읽을 수 있게 — 읽기뿐이라 누가 읽어도 로봇에는 영향이 없다
    write!(s, "HTTP/1.1 {code}\r\nContent-Type: {ty}\r\nContent-Length: {}\r\nAccess-Control-Allow-Origin: *\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n", b.len())?;
    s.write_all(b)
}

fn phone(mut s: TcpStream, hub: &Hub) -> Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    s.set_write_timeout(Some(Duration::from_secs(8)))?;
    let mut r = BufReader::new(s.try_clone()?).take(16 << 10);
    let mut line = String::new();
    r.read_line(&mut line)?;
    let mut rest = String::new();
    while { rest.clear(); r.read_line(&mut rest)? > 2 } {}
    let mut it = line.split_whitespace();
    let (method, path) = (it.next().unwrap_or(""), it.next().unwrap_or("").split('?').next().unwrap_or(""));
    let (slot, ty, stale) = match (method, path) {
        ("GET", "/api/state") => {
            // 로봇이 카메라를 켜는 데 몇 초 걸려, 보는 폰이 하나라도 있으면 미리 받아 둔다
            *hub.camera_want.lock().unwrap() = Some(Instant::now());
            (&hub.state, "application/json; charset=utf-8", STALE)
        }
        ("GET", "/api/map") => (&hub.map, "application/json; charset=utf-8", Duration::MAX),
        ("GET", "/api/camera.jpg") => (&hub.camera, "image/jpeg", STALE),
        _ => return answer(&mut s, "404 Not Found", "text/plain", b""),
    };
    let got = slot.lock().unwrap().as_ref().filter(|(t, _)| t.elapsed() < stale).map(|(_, b)| b.clone());
    match got {
        Some(b) => answer(&mut s, "200 OK", ty, &b),
        None => answer(&mut s, "503 Service Unavailable", "text/plain", b""),
    }
}

fn serve(l: TcpListener, hub: Arc<Hub>) {
    for s in l.incoming().flatten() {
        if hub.phones.fetch_add(1, Ordering::SeqCst) >= MAX_PHONES {
            hub.phones.fetch_sub(1, Ordering::SeqCst);
            continue;
        }
        let h = hub.clone();
        std::thread::spawn(move || {
            let _ = phone(s, &h);
            h.phones.fetch_sub(1, Ordering::SeqCst);
        });
    }
}

fn run(robot: String, l: TcpListener) {
    let hub = Arc::new(Hub::default());
    {
        let (robot, hub) = (robot.clone(), hub.clone());
        std::thread::spawn(move || loop {
            if let Err(e) = follow_state(&robot, &hub) {
                eprintln!("[report_relay] 로봇 값이 안 옴: {e} — 1 초 뒤 다시");
            }
            sleep(Duration::from_secs(1));
        });
    }
    {
        let hub = hub.clone();
        std::thread::spawn(move || loop {
            let t = Instant::now();
            if hub.camera_want.lock().unwrap().is_some_and(|w| w.elapsed() < CAMERA_IDLE) {
                if let Ok(b) = body(&robot, "/api/camera.jpg") {
                    put(&hub.camera, b);
                }
            }
            sleep(CAMERA_EVERY.saturating_sub(t.elapsed()).max(Duration::from_millis(50)));
        });
    }
    serve(l, hub)
}

fn main() -> Result<()> {
    let a: Vec<String> = std::env::args().collect();
    let [_, robot, listen] = &a[..] else {
        eprintln!("쓰기: report_relay <로봇 IP:포트> <열 주소:포트>");
        std::process::exit(2);
    };
    let l = TcpListener::bind(listen)?;
    eprintln!("[report_relay] {robot} → {listen} (보기 전용)");
    run(robot.clone(), l);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ask(port: u16, req: &str) -> String {
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.write_all(req.as_bytes()).unwrap();
        let mut b = Vec::new();
        let _ = s.read_to_end(&mut b);
        String::from_utf8_lossy(&b).into_owned()
    }

    #[test]
    fn reads_map_number() {
        assert_eq!(map_rev(r#"{"a":1,"map_rev":12,"b":2}"#), Some("12"));
        assert_eq!(map_rev("{}"), None);
    }

    /// 로봇 흉내: 받은 요청 첫 줄을 모두 모은다
    #[test]
    fn phones_can_look_but_nothing_they_send_reaches_the_robot() {
        let seen = Arc::new(Mutex::new(Vec::<String>::new()));
        let robot = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = robot.local_addr().unwrap().to_string();
        let log = seen.clone();
        std::thread::spawn(move || {
            for mut s in robot.incoming().flatten() {
                let log = log.clone();
                std::thread::spawn(move || {
                    let mut l = String::new();
                    BufReader::new(s.try_clone().unwrap()).read_line(&mut l).unwrap();
                    log.lock().unwrap().push(l.clone());
                    let _ = s.write_all(b"HTTP/1.1 200 OK\r\n\r\n");
                    if l.contains("events") {
                        loop {
                            if s.write_all(b"data: {\"map_rev\":3,\"mode\":\"live\"}\n\n").is_err() { break }
                            sleep(Duration::from_millis(100));
                        }
                    }
                    let _ = s.write_all(b"BODY");
                });
            }
        });
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        std::thread::spawn(move || run(addr, l));
        sleep(Duration::from_millis(600));
        assert!(ask(port, "GET /api/state HTTP/1.1\r\n\r\n").contains(r#""mode":"live""#));
        assert!(ask(port, "GET /api/map HTTP/1.1\r\n\r\n").ends_with("BODY"));
        for r in ["POST /api/cmd HTTP/1.1\r\nContent-Type: application/json\r\nContent-Length: 14\r\n\r\n{\"cmd\":\"fire\"}", "GET /api/cmd HTTP/1.1\r\n\r\n", "GET /api/events HTTP/1.1\r\n\r\n", "POST /api/state HTTP/1.1\r\n\r\n"] {
            assert!(ask(port, r).starts_with("HTTP/1.1 404"), "{r}");
        }
        assert!(seen.lock().unwrap().iter().all(|l| l.starts_with("GET /api/events ") || l.starts_with("GET /api/map ") || l.starts_with("GET /api/camera.jpg ")));
    }
}
