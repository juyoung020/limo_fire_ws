// 스피커 상태 로직 (speaker_logic.hpp) — 보낸 줄·서비스 결과·다시 켜기를 시간을 넣어 가며 본다. 줄 해석(as_speaker)도 여기서.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "limo_fire_esp32_bridge/speaker_logic.hpp"

using namespace limo_fire_esp32_bridge;

namespace {

struct Rig {
  std::vector<std::string> sent;
  std::vector<std::pair<bool, std::string>> done;
  bool port_open = true;
  SpeakerLogic logic{2.0, {[this](const std::string& l) {
                             if (!port_open) return false;
                             sent.push_back(l);
                             return true;
                           },
                           [this](bool ok, const std::string& m) { done.emplace_back(ok, m); }, nullptr}};
  void in(const std::string& body, double t) {
    const auto line = parse_line("$" + body + "*" + checksum_hex(body));
    ASSERT_TRUE(line.has_value()) << body;
    const auto r = as_speaker(*line);
    ASSERT_TRUE(r.has_value()) << body;
    logic.reply(*r, t);
  }
  static std::string checksum_hex(const std::string& b) {
    unsigned c = 0;
    for (char ch : b) c ^= static_cast<unsigned char>(ch);
    char h[3];
    std::snprintf(h, sizeof h, "%02X", c);
    return h;
  }
};

}  // namespace

TEST(SpeakerProtocol, ParsesRepliesAndRejectsJunk) {
  auto p = [](const std::string& type, std::vector<std::string> f) { return as_speaker(Line{type, std::move(f)}); };
  EXPECT_EQ(p("SP", {"boot"})->kind, SpeakerReply::kBoot);
  EXPECT_EQ(p("SP", {"on"})->kind, SpeakerReply::kOn);
  EXPECT_EQ(p("SP", {"off"})->kind, SpeakerReply::kOff);
  const auto st = p("SP", {"state", "on"});
  ASSERT_TRUE(st);
  EXPECT_EQ(st->kind, SpeakerReply::kState);
  EXPECT_TRUE(st->on);
  const auto er = p("SP", {"error", "i2s"});
  ASSERT_TRUE(er);
  EXPECT_EQ(er->detail, "i2s");
  EXPECT_FALSE(p("SP", {}));
  EXPECT_FALSE(p("SP", {"loud"}));
  EXPECT_FALSE(p("SP", {"state", "maybe"}));
  EXPECT_FALSE(p("SP", {"error", ""}));
  EXPECT_FALSE(p("LA", {"on"}));
}

TEST(SpeakerLogic, OnOffAnswerAfterFirmwareReply) {
  Rig r;
  EXPECT_EQ(r.logic.request(true, 0.0), "");
  EXPECT_EQ(r.sent.back(), "p1");
  EXPECT_TRUE(r.done.empty());   // 펌웨어 답 전에는 답하지 않음
  EXPECT_NE(r.logic.request(false, 0.1), "");   // 앞선 요청이 끝나지 않음
  r.in("SP,on", 0.2);
  ASSERT_EQ(r.done.size(), 1u);
  EXPECT_TRUE(r.done[0].first);
  EXPECT_EQ(r.logic.state(), SpeakerState::kOn);
  EXPECT_EQ(r.logic.request(false, 1.0), "");
  EXPECT_EQ(r.sent.back(), "p0");
  r.in("SP,off", 1.1);
  ASSERT_EQ(r.done.size(), 2u);
  EXPECT_TRUE(r.done[1].first);
  EXPECT_EQ(r.logic.state(), SpeakerState::kOff);
  EXPECT_FALSE(r.logic.want_on());
}

TEST(SpeakerLogic, OldFirmwareTimesOut) {
  Rig r;
  r.logic.request(true, 0.0);
  r.logic.tick(1.9);
  EXPECT_TRUE(r.done.empty());
  r.logic.tick(2.1);
  ASSERT_EQ(r.done.size(), 1u);
  EXPECT_FALSE(r.done[0].first);
  EXPECT_NE(r.done[0].second.find("스피커 코드가 없는"), std::string::npos);
  EXPECT_FALSE(r.logic.want_on());   // 켜기 실패 → 켜 둘 생각도 버림(다시 켜기 안 함)
  r.in("SP,boot", 3.0);
  EXPECT_EQ(r.sent.size(), 1u);
}

TEST(SpeakerLogic, PortClosedRefusesAtOnce) {
  Rig r;
  r.port_open = false;
  EXPECT_NE(r.logic.request(true, 0.0), "");
  EXPECT_TRUE(r.done.empty());
  EXPECT_FALSE(r.logic.want_on());
}

TEST(SpeakerLogic, I2sErrorFailsRequestAndIsFault) {
  Rig r;
  r.logic.request(true, 0.0);
  r.in("SP,error,i2s", 0.1);
  ASSERT_EQ(r.done.size(), 1u);
  EXPECT_FALSE(r.done[0].first);
  EXPECT_NE(r.done[0].second.find("I2S"), std::string::npos);
  EXPECT_EQ(r.logic.state(), SpeakerState::kFault);
  EXPECT_FALSE(r.logic.want_on());
}

TEST(SpeakerLogic, FirmwareRebootWhilePlayingTurnsBackOn) {
  Rig r;
  r.logic.request(true, 0.0);
  r.in("SP,on", 0.1);
  r.in("SP,boot", 5.0);   // 칩 재시작 → 꺼짐 → 다시 p1
  EXPECT_EQ(r.sent.back(), "p1");
  EXPECT_EQ(r.logic.state(), SpeakerState::kOff);
  r.in("SP,on", 5.1);
  EXPECT_EQ(r.logic.state(), SpeakerState::kOn);
  EXPECT_EQ(r.done.size(), 1u);   // 서비스에 두 번 답하지 않음
  EXPECT_EQ(r.logic.reboots(), 1);
}

TEST(SpeakerLogic, RebootLosesPendingCommandSoItIsResent) {
  Rig r;
  r.logic.request(true, 0.0);
  r.in("SP,boot", 0.05);   // 포트를 연 직후 칩이 다시 켜지며 p1 을 잃음
  EXPECT_EQ(r.sent, (std::vector<std::string>{"p1", "p1"}));
  r.logic.tick(1.9);   // 기한은 다시 보낸 때부터
  EXPECT_TRUE(r.done.empty());
  r.in("SP,on", 2.0);
  ASSERT_EQ(r.done.size(), 1u);
  EXPECT_TRUE(r.done[0].first);
}

TEST(SpeakerLogic, ReconnectQueriesAndResumes) {
  Rig r;
  r.logic.request(true, 0.0);
  r.in("SP,on", 0.1);
  r.logic.link_down(1.0);
  EXPECT_EQ(r.logic.state(), SpeakerState::kUnknown);
  r.logic.link_up(2.0);
  EXPECT_EQ(r.sent.back(), "p?");
  r.in("SP,state,off", 2.1);   // (칩이 리셋되지 않는 포트) 꺼져 있음 → 다시 켬
  EXPECT_EQ(r.sent.back(), "p1");
  r.in("SP,on", 2.2);
  EXPECT_EQ(r.logic.state(), SpeakerState::kOn);
}

TEST(SpeakerLogic, PortDropFailsPendingRequest) {
  Rig r;
  r.logic.request(true, 0.0);
  r.logic.link_down(0.5);
  ASSERT_EQ(r.done.size(), 1u);
  EXPECT_FALSE(r.done[0].first);
}
