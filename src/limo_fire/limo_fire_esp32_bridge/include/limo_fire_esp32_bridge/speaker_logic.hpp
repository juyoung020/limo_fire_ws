// 대피 안내 스피커 상태 — ROS·시리얼과 떨어진 순수 로직(test_speaker_logic 이 시간을 넣어 가며 시험한다).
// 펌웨어 명령·응답은 firmware/limo_fire_esp32/include/speaker.h (p1 켜기 · p0 끄기 · p? 상태 → $SP,on · off · state,<on|off> · error,<까닭> · boot).
//
// 지키는 것
//   - 서비스 요청 하나에 펌웨어 응답 하나: SP,on / SP,off 를 받아야 성공으로 답한다. 기한(ack_timeout_s)을 넘기면 실패
//     (스피커 코드가 없는 옛 펌웨어는 아무 답도 안 하므로 여기서 걸린다).
//   - 켜 두어야 하는데(want_on) 펌웨어가 다시 켜지면(SP,boot) 또는 포트를 다시 열었을 때 꺼져 있으면, 다시 p1 을 보낸다 — 방송이 몰래 끊기지 않게.
//   - SP,error,i2s(앰프 쪽 I2S 를 못 엶) → 고장. 켜기 요청은 실패로 답하고 켜 둘 생각(want_on)도 버린다(되풀이해 보내지 않음).
// 응답은 펌웨어가 재생을 켜거나 껐다는 뜻이지, 스피커에서 소리가 났다는 뜻이 아니다(앰프·스피커 배선은 귀로 확인).
#pragma once

#include <functional>
#include <string>
#include <utility>

#include "limo_fire_esp32_bridge/protocol.hpp"

namespace limo_fire_esp32_bridge {

enum class SpeakerState { kUnknown, kOff, kOn, kFault };

inline const char* speaker_state_name(SpeakerState s) {
  switch (s) {
    case SpeakerState::kUnknown: return "unknown";
    case SpeakerState::kOff: return "off";
    case SpeakerState::kOn: return "on";
    case SpeakerState::kFault: return "fault";
  }
  return "fault";
}

class SpeakerLogic {
 public:
  struct Callbacks {
    std::function<bool(const std::string&)> send;             // 명령 한 줄(\n 없이). 쓰기 실패면 false
    std::function<void(bool ok, const std::string&)> done;    // request 의 결과 (request 가 "" 를 돌려줬을 때만 한 번)
    std::function<void()> changed;                            // 상태·글이 바뀜
  };

  SpeakerLogic(double ack_timeout_s, Callbacks cb) : ack_timeout_s_(ack_timeout_s), cb_(std::move(cb)) {}

  SpeakerState state() const { return state_; }
  bool want_on() const { return want_on_; }
  bool firmware_seen() const { return seen_; }   // 펌웨어가 SP 줄을 한 번이라도 보냈나 (스피커 코드가 있는 판)
  int reboots() const { return reboots_; }
  const std::string& last_result() const { return last_; }

  // 서비스 요청. "" = 보냄(결과는 done), 아니면 바로 거절한 까닭(done 은 안 부름)
  std::string request(bool on, double now) {
    if (pend_ != Pend::kNone && from_service_) return "앞선 켜기·끄기 요청이 아직 끝나지 않음";
    if (!cb_.send(on ? "p1" : "p0")) return "ESP32 포트가 열려 있지 않음";
    want_on_ = on;
    start(on ? Pend::kOn : Pend::kOff, true, now);
    return "";
  }

  void reply(const SpeakerReply& r, double now) {
    seen_ = true;
    switch (r.kind) {
      case SpeakerReply::kOn:
        set_state(SpeakerState::kOn);
        if (pend_ == Pend::kOn) finish(true, "대피 안내 방송 켬");
        break;
      case SpeakerReply::kOff:
        set_state(SpeakerState::kOff);
        if (pend_ == Pend::kOff) finish(true, "대피 안내 방송 끔");
        break;
      case SpeakerReply::kState:
        set_state(r.on ? SpeakerState::kOn : SpeakerState::kOff);
        if (pend_ == Pend::kQuery) pend_ = Pend::kNone;
        if (want_on_ && !r.on && pend_ == Pend::kNone) resume(now, "포트를 다시 열었더니 꺼져 있음 — 다시 켬");
        break;
      case SpeakerReply::kError: {
        set_state(SpeakerState::kFault);
        const std::string why = r.detail == "i2s" ? "펌웨어가 I2S 를 못 엶(앰프 핀·펌웨어 설정 확인)" : "펌웨어 거절: " + r.detail;
        if (pend_ == Pend::kOn) want_on_ = false;
        if (pend_ != Pend::kNone) finish(false, why);
        else note(why);
        break;
      }
      case SpeakerReply::kBoot:
        ++reboots_;
        set_state(SpeakerState::kOff);
        // 칩이 다시 켜지며 보낸 명령을 잃었을 수 있다 → 같은 명령을 다시(서비스 요청이면 기한도 새로)
        if (pend_ == Pend::kOn || pend_ == Pend::kOff) {
          const bool svc = from_service_;
          cb_.send(pend_ == Pend::kOn ? "p1" : "p0");
          start(pend_, svc, now);
        } else if (want_on_) {
          resume(now, "ESP32 가 다시 켜짐 — 방송을 다시 켬");
        } else {
          pend_ = Pend::kNone;
        }
        break;
    }
  }

  void tick(double now) {
    if (pend_ == Pend::kNone || now < deadline_) return;
    const bool was_on = pend_ == Pend::kOn;
    set_state(SpeakerState::kUnknown);
    if (was_on && from_service_) want_on_ = false;
    finish(false, seen_ ? "펌웨어 스피커 응답 없음" : "펌웨어 스피커 응답 없음 — 스피커 코드가 없는 펌웨어일 수 있음");
  }

  // 포트를 열었다: 지금 상태를 묻는다(켜 둘 것이면 꺼져 있을 때 다시 켬)
  void link_up(double now) {
    set_state(SpeakerState::kUnknown);
    if (pend_ != Pend::kNone) return;
    if (cb_.send("p?")) start(Pend::kQuery, false, now);
  }
  void link_down(double) {
    set_state(SpeakerState::kUnknown);
    if (pend_ == Pend::kOn && from_service_) want_on_ = false;   // 켜기를 실패로 답했으니 다시 붙어도 켜지 않음
    if (pend_ != Pend::kNone) finish(false, "ESP32 포트 끊김");
  }

 private:
  enum class Pend { kNone, kOn, kOff, kQuery };

  void start(Pend p, bool from_service, double now) {
    pend_ = p;
    from_service_ = from_service;
    deadline_ = now + ack_timeout_s_;
  }
  void resume(double now, const std::string& why) {
    note(why);
    if (cb_.send("p1")) start(Pend::kOn, false, now);
  }
  void finish(bool ok, const std::string& msg) {
    const bool svc = from_service_;
    pend_ = Pend::kNone;
    from_service_ = false;
    note(msg);
    if (svc && cb_.done) cb_.done(ok, msg);
  }
  void note(const std::string& msg) {
    last_ = msg;
    if (cb_.changed) cb_.changed();
  }
  void set_state(SpeakerState s) {
    if (s == state_) return;
    state_ = s;
    if (cb_.changed) cb_.changed();
  }

  double ack_timeout_s_;
  Callbacks cb_;
  SpeakerState state_ = SpeakerState::kUnknown;
  Pend pend_ = Pend::kNone;
  bool from_service_ = false, want_on_ = false, seen_ = false;
  double deadline_ = 0.0;
  int reboots_ = 0;
  std::string last_;
};

}  // namespace limo_fire_esp32_bridge
