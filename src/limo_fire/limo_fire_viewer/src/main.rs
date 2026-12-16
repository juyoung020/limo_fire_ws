//! limo_fire_viewer — 운용 화면 통합 뷰어. 창 하나·프로그램 하나에 지도·우리 회피 층·경로·사람·탐사 후보·물체,
//! YOLO·열화상 영상, 레이더·초음파, 로봇 모델, 탐사·순찰·연기·발사 패널을 모두 둔다.
//!   ros2 launch limo_fire_viewer viewer.launch.xml [use_sim_time:=true] [fixed_frame:=base_link]
mod app;
mod config;
mod draw;
mod fire_watch;
mod html;
mod mapview;
mod robot;
mod ros;
mod scene;
mod shots;
mod subs;
mod tf;
mod theme;
mod touch;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};

/// 원격(테일스케일)으로 로봇을 볼 때: 테일스케일은 멀티캐스트를 넘기지 않아 DDS 가 로봇을 못 찾는다.
/// LIMO_VIEWER_PEER(로봇 IP·MagicDNS 이름)가 있으면 이 프로세스만 쓰는 Fast DDS 설정을 만들어 그 주소로 직접(유니캐스트) 찾게 한다.
/// Humble 의 Fast DDS 2.6 은 XML 안의 ${환경변수} 를 펴지 않아(2026-11-23 이 PC 에서 확인) 파일을 여기서 쓴다.
/// 로봇이 이 PC 를 알게 되는 것은 이쪽이 보낸 알림으로 — 로봇 쪽은 UDP 를 127.0.0.1 로 묶지 않은 fastdds.xml 이면 된다.
fn remote_dds_profile() -> Option<String> {
    let peer = std::env::var("LIMO_VIEWER_PEER").ok().filter(|p| !p.trim().is_empty())?;
    let range: u32 = std::env::var("LIMO_VIEWER_PEER_RANGE").ok().and_then(|v| v.parse().ok()).unwrap_or(32);
    let xml = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<!-- limo_fire_viewer 가 만든 원격용 Fast DDS 설정 (main.rs remote_dds_profile) -->
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>udp_remote</transport_id>
        <type>UDPv4</type>
        <!-- 로봇 쪽 참가자(프로세스)마다 포트가 달라 처음 찾을 때 이만큼의 참가자 번호에 보낸다 (기본 4 는 로봇 프로세스 수보다 적음) -->
        <maxInitialPeersRange>{range}</maxInitialPeersRange>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="limo_fire_viewer_remote" is_default_profile="true">
      <rtps>
        <userTransports><transport_id>udp_remote</transport_id></userTransports>
        <useBuiltinTransports>false</useBuiltinTransports>
        <builtin>
          <initialPeersList>
            <locator><udpv4><address>{peer}</address></udpv4></locator>
          </initialPeersList>
        </builtin>
      </rtps>
    </participant>
  </profiles>
</dds>
"#
    );
    let dir = std::env::var("XDG_RUNTIME_DIR").unwrap_or_else(|_| std::env::temp_dir().to_string_lossy().into_owned());
    let path = format!("{dir}/limo_fire_viewer_fastdds_{}.xml", std::process::id());
    if let Err(e) = std::fs::write(&path, xml) {
        eprintln!("[limo_fire_viewer] 원격 DDS 설정을 못 씀 {path}: {e}");
        return None;
    }
    std::env::set_var("FASTRTPS_DEFAULT_PROFILES_FILE", &path);
    std::env::remove_var("ROS_LOCALHOST_ONLY");
    eprintln!("[limo_fire_viewer] 원격 보기: 로봇 {peer} 에 유니캐스트로 (참가자 {range} 개까지) — {path}");
    Some(path)
}

fn main() {
    let remote_profile = remote_dds_profile();
    let quit = Arc::new(AtomicBool::new(false));
    let (tx_cmd, rx_cmd) = mpsc::channel();
    let (tx_started, rx_started) = mpsc::channel();
    let slot = Arc::new(Mutex::new(None));
    let ros_thread = {
        let (slot, quit) = (slot.clone(), quit.clone());
        std::thread::Builder::new()
            .name("ros".into())
            .spawn(move || ros::start(slot, tx_started, rx_cmd, quit))
            .expect("ROS 스레드")
    };
    let cfg = match rx_started.recv() {
        Ok(Ok(c)) => c,
        Ok(Err(e)) => {
            eprintln!("[limo_fire_viewer] {e}");
            std::process::exit(1);
        }
        Err(_) => {
            eprintln!("[limo_fire_viewer] ROS 스레드가 시작하지 못함");
            std::process::exit(1);
        }
    };
    let scene = slot.lock().unwrap().clone().expect("scene");
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default().with_inner_size([1920.0, 1050.0]).with_title("limo_fire 운용 화면"),
        // 화면 갱신은 바뀔 때만 (ROS 스레드가 새 메시지를 받으면 frame_rate 한도 안에서 다시 그리기를 청함)
        run_and_return: true,
        vsync: true,
        ..Default::default()
    };
    let frame_interval = std::time::Duration::from_secs_f32(1.0 / cfg.frame_rate.max(1.0));
    let r = eframe::run_native(
        "limo_fire_viewer",
        options,
        Box::new(move |cc| {
            ros::set_repaint(cc.egui_ctx.clone(), frame_interval);
            Box::new(app::App::new(cc, cfg, scene, tx_cmd))
        }),
    );
    quit.store(true, Ordering::SeqCst);
    let _ = ros_thread.join();
    if let Some(p) = remote_profile {
        let _ = std::fs::remove_file(p);
    }
    if let Err(e) = r {
        eprintln!("[limo_fire_viewer] 화면 오류: {e}");
        std::process::exit(1);
    }
}
