// 배선·주기 설정 (잠정 — 실물 장착 때 확인해 고친다). 값의 근거는 README "초음파".
#pragma once
#include <stdint.h>

// HC-SR04 × 2 (ESP32-S3 개발 보드, docs/wiring.md 핀표): 순서 = ROS 쪽 이름 순서(esp32_bridge.yaml ultrasonic.names: front_left, front_right)
// Echo 는 5 V 라 전압 분배(1 kΩ / 2 kΩ, docs/wiring.md "초음파 ECHO 전압 분배") 뒤 ESP32 에
constexpr uint8_t kNumSonar = 2;
// 초음파 끄기: -DLF_SONAR=0 (env esp32s3_nosonar) — 초음파가 안 될 때 열화상·레이더만 시험
#ifndef LF_SONAR
#define LF_SONAR 1
#endif
#if defined(CONFIG_IDF_TARGET_ESP32C3)
// ESP32-C3 SuperMini: GPIO 15·16 이 없다. 부팅 핀(2·8·9)·USB(18·19)를 피한 자리 (잠정 — 실물 배선 때 확인, docs/wiring.md 에도 적을 것)
constexpr uint8_t kTrigPin[kNumSonar] = {3, 5};
constexpr uint8_t kEchoPin[kNumSonar] = {4, 6};
#else
constexpr uint8_t kTrigPin[kNumSonar] = {6, 15};
constexpr uint8_t kEchoPin[kNumSonar] = {7, 16};
#endif

// 번갈아 쏜다(동시에 쏘면 서로의 메아리를 받음 — docs/wiring.md, 60 ms 이상). 센서 하나당 35 ms → 2 개면 한 바퀴 70 ms ≈ 14 Hz
constexpr uint32_t kSlotMs = 35;
// 메아리 기다림 한도: 4 m 왕복 = 8 m / 343 m/s ≈ 23.3 ms → 25 ms. 넘으면 "메아리 없음"(0 mm 로 보냄)
constexpr uint32_t kEchoTimeoutUs = 25000;
// 음속 (m/s, 20 °C). 데이터시트 식은 340 m/s — 20 °C 공기 343 m/s 를 쓴다. 온도에 따라 약 0.6 m/s/°C 달라진다
constexpr uint32_t kSoundSpeedMmPerMs = 343;
// 데이터시트 측정 범위 2~400 cm. 밖이면 메아리 없음으로 보낸다
constexpr uint32_t kMinMm = 20, kMaxMm = 4000;

// 열화상 GY-MCU90640 (UART1)·레이더 HLK-LD2450 (UART2) — docs/wiring.md 핀표. 레이더는 전원 5 V (3.3 V 면 안 켜짐, docs/hardware.md)
// ESP32-C3 는 UART 가 둘뿐이고 초음파 핀과 겹쳐서 둘 다 끈다(C3 는 초음파만).
#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define LF_THERMAL 0
#define LF_RADAR 0
#else
#define LF_THERMAL 1
#define LF_RADAR 1
#endif
constexpr int kThermalRxPin = 10, kThermalTxPin = 11;   // 모듈 TX → ESP 받기 / 모듈 RX ← ESP 보내기
constexpr uint32_t kThermalBaud = 115200;
constexpr int kRadarRxPin = 17, kRadarTxPin = 18;
constexpr uint32_t kRadarBaud = 256000;

// 발사대 (include/launcher.h): 레버 서보(GPIO 4)만 움직인다. 각도 서보(GPIO 5)는 쓰지 않는다 — 발사대 각은 기구로 15° 고정(2026-11-20).
// 두 핀 모두 부팅하자마자 LOW 로 잡는다: 떠 있으면 잡음이 서보 펄스로 읽혀 서보가 제멋대로 돈다(2026-11-20 실물). GPIO 5 는 끝까지 LOW.
// C3 는 GPIO 4 가 초음파 Echo 라 발사대를 끈다.
#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define LF_LAUNCHER 0
constexpr uint8_t kNumServoHold = 0;
constexpr uint8_t kServoHoldPin[1] = {0};
#else
#define LF_LAUNCHER 1
constexpr uint8_t kNumServoHold = 2;
constexpr uint8_t kServoHoldPin[kNumServoHold] = {4, 5};
#endif
constexpr int kLeverPin = 4;
// 레버 서보 각(도, 500~2500 us = 0~180°). 쉼 = 레버가 핀 앞에서 비킨 자리, 장전 = 핀이 걸쇠 뒤로, 발사 = 손가락이 걸쇠 꼬리를 누르는 자리.
// 2026-12-10 사용자 지정(발사대 모델·MG996R 로 바꾼 뒤 뷰어로 찾음): 쉼 100° · 장전 170° · 발사 70°. 장전·발사 뒤 쉼 각에서 서보 힘을 푼다(launcher.h).
//   장전 순서(사용자 방법): 170° → 0.5 s 머묾 → 80° 를 한 번에 → 3 s 뒤 100° 를 한 번에(레버가 80° 로 가는 도중에 바꿈) = 쉼 → 힘 빼기.
//   100° 를 바로 보내면 레버가 안 돌아오고, 80° 까지 가면 발사됨 — 각은 실물에서 찾은 명령 값이다.
// 이전 값: 2026-11-26 쉼 95° · 장전 27° · 발사 93°, 그 앞 쉼 55° · 장전 30° · 발사 93°. 그 앞 값: 2026-11-25 장전 125° · 발사 25°, 2026-11-16 쉼 100° · 장전 30° · 발사 125°. 설계값 장전 +67° · 발사 −24° (hardware/modeling/탁구공발사대/v5/설계_v5.md)
constexpr float kLeverRest = 100.0f, kLeverCock = 170.0f, kLeverFire = 70.0f, kLeverTravelDeg = 180.0f;
constexpr float kLeverCockDrive = 80.0f;  // 장전 뒤 쉼으로 오기 전에 한 번에 주는 각
// 속도: 장전 쪽은 서보 최대에 가깝게, 복귀는 200°/s 이하(빠르면 공이 차여 굴러 나감 — 설계_v5.md 시뮬)
constexpr float kLeverCockDegPerS = 300.0f, kLeverReturnDegPerS = 150.0f, kLeverManualDegPerS = 60.0f;
// 장전 뒤 80° 를 보내고 100° 로 바꿀 때까지 3 s (2026-12-10 사용자) · 쉼 뒤 공이 자리 잡는 0.3 s · 발사 끝에서 0.2 s
// 장전 끝(170°)에서 0.5 s 머묾: 80° 를 한 번에 보내면 서보가 170° 에 닿기 전에 돌아섬(2026-12-10 실물 — 장전 안 됨)
constexpr uint32_t kCockHoldMs = 500, kCockDriveMs = 3000, kCockSettleMs = 300, kFireHoldMs = 200;

// 대피 안내 스피커 (include/speaker.h, src/speaker_i2s.cpp): I2S 앰프 MAX98357A + 3 W 8 Ω 스피커 (docs/wiring.md "스피커").
// 안내 소리는 include/evacuation_clip.h (16 kHz 16 비트 모노, tools/clip_header 로 만듦)를 끝까지 틀고 kSpeakerGapMs 쉰 뒤 다시 — 끌 때까지.
// C3 는 핀이 모자라 끈다.
#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define LF_SPEAKER 0
#else
#define LF_SPEAKER 1
#endif
constexpr int kI2sBclkPin = 12, kI2sLrcPin = 13, kI2sDinPin = 14;   // 앰프 BCLK · LRC(WS) · DIN
constexpr uint32_t kSpeakerGapMs = 1500;    // 한 번 끝나고 다음까지 쉼 (잠정)
// 소리 크기 % (소프트웨어 감쇠, 0~100 — 50 = −6 dB). 앰프 GAIN 핀은 비워 9 dB. 크게 울릴 때 5 V 줄이 4.8 V 아래로 처지면 낮춘다.
// 2026-12-15 실물에서 50 도 들어 본 뒤 100 으로 되돌림(사용자). 미로에서 다시 들어 보고 정한다 — 잠정
constexpr uint32_t kSpeakerVolumePct = 100;

// USB 시리얼 속도. 열화상 줄(약 3 KB × 4 Hz)이 있어 115200 으로는 모자라다(약 11 KB/s) — 브리지 esp32_bridge.yaml baud 와 같아야 한다
constexpr uint32_t kBaud = 921600;
constexpr uint32_t kHeartbeatMs = 1000;   // 살아 있음 줄 (브리지가 끊김을 안다)
