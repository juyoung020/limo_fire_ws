// 호스트 시험: 스피커 명령(p1·p0·p?)과 응답, I2S 를 못 열었을 때 켜기 거절 (test/run.sh)
#include <cstdio>
#include <string>
#include <vector>

#include "speaker.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("실패 %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static std::vector<std::string> said;
static std::vector<int> plays;
static bool ready = true;
static bool hw_ready() { return ready; }
static void hw_play(bool on) { plays.push_back(on ? 1 : 0); }
static void hw_say(const char* b) { said.push_back(b); }

int main() {
  speaker::Speaker s({hw_ready, hw_play, hw_say});
  s.boot();
  CHECK(said.back() == "SP,boot");
  s.line("p?");
  CHECK(said.back() == "SP,state,off");
  s.line("p1");
  CHECK(said.back() == "SP,on" && s.on() && plays.back() == 1);
  s.line("p1");   // 켜진 채 다시 켜기: 그대로 on
  CHECK(said.back() == "SP,on" && s.on());
  s.line("p?");
  CHECK(said.back() == "SP,state,on");
  s.line("p0");
  CHECK(said.back() == "SP,off" && !s.on() && plays.back() == 0);
  s.line("p0");   // 꺼진 채 끄기도 받는다(다리가 끝낼 때 늘 보냄)
  CHECK(said.back() == "SP,off");
  s.line("p2");
  CHECK(said.back() == "SP,error,bad");
  s.line("px1");
  CHECK(said.back() == "SP,error,bad");
  ready = false;   // I2S 를 못 엶: 켜기는 거절, 끄기는 받음
  const size_t n_play = plays.size();
  s.line("p1");
  CHECK(said.back() == "SP,error,i2s" && !s.on() && plays.size() == n_play);
  s.line("p0");
  CHECK(said.back() == "SP,off");
  std::printf(fails ? "test_speaker: 실패 %d\n" : "test_speaker: 통과\n", fails);
  return fails ? 1 : 0;
}
