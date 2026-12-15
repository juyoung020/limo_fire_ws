// 대피 안내 스피커 명령 — 소리를 내는 일은 Hw(펌웨어: src/speaker_i2s.cpp 의 I2S 태스크, 호스트 시험: 가짜)가 한다.
// 명령 (호스트 → ESP32, 글자 한 줄. 발사대 명령과 같은 포트 — 'p' 로 시작하는 줄만 여기로)
//   p1  안내 켜기(끌 때까지 되풀이)   p0  끄기   p?  상태
// 응답 (ESP32 → 호스트, $SP,… 틀·체크섬은 Hw.say 가 씌움)
//   SP,boot (칩이 켜짐 — 꺼진 상태)  SP,on  SP,off  SP,state,<on|off>
//   SP,error,i2s (부팅 때 I2S 를 못 엶 — 켜기 거절)  SP,error,bad (모르는 명령)
// 켜기·끄기는 바로 응답한다(소리가 실제로 났는지는 모른다 — 앰프·스피커 배선은 귀로 확인).
#pragma once
#include <stdio.h>
#include <string.h>

// I2S 쪽 (펌웨어 src/speaker_i2s.cpp, 호스트 시험 test/host_sim/host_main.cpp 가 정의)
bool speaker_hw_begin();          // setup() 에서 한 번: I2S 열고 소리 태스크 시작. 실패면 false
void speaker_hw_play(bool on);    // 되풀이 재생 켜기·끄기 (막지 않음)

namespace speaker {

struct Hw {
  bool (*ready)();                 // I2S 가 열렸나
  void (*play)(bool on);
  void (*say)(const char* body);   // 응답 몸통 ("SP,...")
};

class Speaker {
 public:
  explicit Speaker(const Hw& hw) : hw_(hw) {}

  bool on() const { return on_; }
  void boot() { hw_.say("SP,boot"); }

  // 'p' 로 시작하는 한 줄 (앞뒤 빈칸은 읽는 쪽이 이미 뗌)
  void line(const char* cmd) {
    if (strcmp(cmd, "p1") == 0) {
      if (!hw_.ready()) { hw_.say("SP,error,i2s"); return; }
      hw_.play(true);
      on_ = true;
      hw_.say("SP,on");
    } else if (strcmp(cmd, "p0") == 0) {
      hw_.play(false);
      on_ = false;
      hw_.say("SP,off");
    } else if (strcmp(cmd, "p?") == 0) {
      hw_.say(on_ ? "SP,state,on" : "SP,state,off");
    } else {
      hw_.say("SP,error,bad");
    }
  }

 private:
  const Hw hw_;
  bool on_ = false;
};

}  // namespace speaker
