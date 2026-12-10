// 호스트 시험: 레버 서보 명령이 loop() 를 막지 않고 정한 응답·순서·속도로 움직이는지 (test/run.sh)
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "launcher.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("실패 %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

struct Said { uint32_t t; std::string body; };
static std::vector<Said> said;
static std::vector<int> lever_us;
static int other_pin_writes = 0;
static bool attached = false;
static uint32_t clock_ms = 0;

static bool hw_attach(int pin) { if (pin != kLeverPin) ++other_pin_writes; attached = true; return true; }
static void hw_detach(int) { attached = false; }
static void hw_write(int pin, int us) { if (pin == kLeverPin) lever_us.push_back(us); else ++other_pin_writes; }
static void hw_say(const char* b) { said.push_back({clock_ms, b}); }

static void run(launcher::Launcher& L, uint32_t ms) {   // loop() 가 1 ms 마다 돈다고 보고
  for (uint32_t i = 0; i < ms; ++i) { ++clock_ms; L.update(clock_ms); }
}
// 기대값은 config.h 의 각·속도·버팀에서 계산 — 실물에서 각을 다시 맞춰도 시험을 고치지 않게
static int us_of(float deg) { return 500 + static_cast<int>(2000.0f * deg / kLeverTravelDeg + 0.5f); }   // launcher.h write_deg (500~2500 us)
// launcher.h kMove 와 같게: 20 ms 걸음, 첫 걸음은 바로 → (걸음 수 − 1) × 20 ms. |a−b|/dps 로 세면 움직임마다 최대 20 ms 길게 나와
// 움직임이 넷인 s 에서 오차가 쌓여 near_ms 하한을 넘는다(2026-12-10 장전 170°·발사 70° 로 바꿨을 때 s 2441 ms 인데 계산 2499)
static uint32_t move_ms(float a, float b, float dps) { return static_cast<uint32_t>((std::ceil(std::fabs(a - b) / (dps * 0.02f) - 1e-3f) - 1) * 20); }
static const uint32_t kCockMs = move_ms(kLeverRest, kLeverCock, kLeverCockDegPerS) + kCockHoldMs +
                                kCockDriveMs + kCockSettleMs;   // 80°·쉼은 한 번에(jump)
static const uint32_t kFireMs = move_ms(kLeverRest, kLeverFire, kLeverCockDegPerS) + kFireHoldMs +
                                move_ms(kLeverFire, kLeverRest, kLeverReturnDegPerS);
static bool near_ms(uint32_t dt, uint32_t want) { return dt + 50 > want && dt < want + 150; }   // 움직임은 20 ms 걸음
static std::string state_str(float deg, bool on) {
  char b[48];
  std::snprintf(b, sizeof b, "LA,state,%.1f,%s,0", deg, on ? "on" : "off");
  return b;
}
static int farthest(const std::vector<int>& v, int from) {   // 쉼에서 가장 멀리 간 펄스
  int best = from;
  for (int us : v) if (std::abs(us - from) > std::abs(best - from)) best = us;
  return best;
}
static int find(const std::string& s) {
  for (size_t i = 0; i < said.size(); ++i) if (said[i].body == s) return static_cast<int>(i);
  return -1;
}

int main() {
  launcher::Launcher L({hw_attach, hw_detach, hw_write, hw_say});
  L.boot();
  CHECK(said.back().body == "LA,boot");

  // 켜기 전: 움직임 명령은 막힘, 펄스 없음
  for (const char* c : {"c", "f", "s", "h", "l90"}) { L.line(c); CHECK(said.back().body == "LA,blocked,off"); }
  CHECK(lever_us.empty() && !L.busy());
  L.line("?");
  CHECK(said.back().body == state_str(kLeverRest, false));

  // 켜면 쉼 자리로 한 번
  L.line("e");
  CHECK(said.back().body == "LA,on" && attached && lever_us.size() == 1 && lever_us.back() == us_of(kLeverRest));

  // 장전: 바로 돌아오고(막지 않음) kCockMs 뒤 cocked, 장전 각까지 갔다 쉼으로, 한 걸음 ≤ 6° (300°/s × 20 ms)
  said.clear();
  const uint32_t t0 = clock_ms;
  L.line("c");
  CHECK(L.busy() && said.empty());
  L.line("?");                        // 움직이는 중 상태 질문은 쌓였다가 끝난 뒤
  run(L, kCockMs + 500);
  CHECK(said.size() == 2 && said[0].body == "LA,cocked" && said[1].body == state_str(kLeverRest, false));   // 쉼 = 힘 풂
  CHECK(!attached);
  if (!said.empty()) { const uint32_t dt = said[0].t - t0; std::printf("c %u ms (계산 %u)\n", dt, kCockMs); CHECK(near_ms(dt, kCockMs)); }
  for (size_t i = 1; i < lever_us.size() && lever_us[i - 1] != us_of(kLeverCock); ++i) CHECK(std::abs(lever_us[i] - lever_us[i - 1]) <= 68);   // 장전 각까지만 나눠 걸음
  CHECK(std::find(lever_us.begin(), lever_us.end(), us_of(kLeverCockDrive)) != lever_us.end());
  CHECK(farthest(lever_us, us_of(kLeverRest)) == us_of(kLeverCock) && lever_us.back() == us_of(kLeverRest));

  // 발사: 발사 각까지 갔다 쉼으로, kFireMs (장전 뒤 힘이 풀려 있어 다시 켬)
  L.line("c"); CHECK(said.back().body == "LA,blocked,off");
  L.line("e");
  said.clear(); lever_us.clear();
  const uint32_t t1 = clock_ms;
  L.line("f");
  run(L, 1000);
  CHECK(find("LA,fired") == 0);
  if (!said.empty()) { const uint32_t dt = said[0].t - t1; std::printf("f %u ms (계산 %u)\n", dt, kFireMs); CHECK(near_ms(dt, kFireMs)); }
  CHECK(farthest(lever_us, us_of(kLeverRest)) == us_of(kLeverFire) && !attached);

  // 한 발: cocked 다음 fired, 힘은 끝에서만 풂(장전과 발사 사이엔 켜진 채)
  L.line("e");
  said.clear();
  const uint32_t t2 = clock_ms;
  L.line("s");
  run(L, kCockMs + kFireMs + 500);
  CHECK(said.size() == 2 && said[0].body == "LA,cocked" && said[1].body == "LA,fired" && !attached);
  if (said.size() == 2) { const uint32_t dt = said[1].t - t2; std::printf("s %u ms (계산 %u)\n", dt, kCockMs + kFireMs); CHECK(near_ms(dt, kCockMs + kFireMs)); }

  // 레버 각 직접 · 범위 밖 · 모르는 명령
  L.line("e");
  said.clear();
  L.line("l90"); run(L, 1000);   // 쉼 55° → 90° 는 35° · 60°/s ≈ 0.6 s
  CHECK(find("LA,lever,90.0") >= 0 && std::fabs(L.lever() - 90.0f) < 1e-3f);
  L.line("l181"); CHECK(said.back().body == "LA,error,bad");
  L.line("zz");   CHECK(said.back().body == "LA,error,bad");
  L.line("e5");   CHECK(said.back().body == "LA,error,bad");   // 각도 서보 명령은 없음
  L.line("a20");  CHECK(said.back().body == "LA,error,bad");
  L.line("h"); run(L, 500);
  CHECK(said.back().body == "LA,home" && std::fabs(L.lever() - kLeverRest) < 1e-3f);

  // x 는 움직이는 중에도 바로: 쌓인 것 버리고 끄고 그 뒤 응답 없음
  said.clear();
  L.line("s"); L.line("c");
  run(L, 50);
  L.line("x");
  CHECK(said.size() == 1 && said[0].body == "LA,off" && !L.busy() && !attached);
  run(L, 4000);
  CHECK(said.size() == 1);

  // 쌓을 자리(4) 넘침
  L.line("e"); said.clear();
  L.line("l30");
  for (int i = 0; i < 5; ++i) L.line("?");
  CHECK(find("LA,error,busy") >= 0);

  CHECK(other_pin_writes == 0);   // 각도 서보 핀은 한 번도 안 건드림
  std::printf(fails ? "발사대 시험 %d 실패\n" : "발사대 시험 통과\n", fails);
  return fails ? 1 : 0;
}
