// 대피 안내 소리 — I2S 앰프 MAX98357A 로 include/evacuation_clip.h 를 되풀이해 튼다 (docs/wiring.md "스피커", 명령은 include/speaker.h).
// 소리는 코어 0 의 태스크가 I2S DMA 에 채운다: i2s.write 가 DMA 자리가 날 때까지 기다리므로 센서를 읽는 loop()(코어 1)를 막지 않는다.
// 끄면 쓰기를 멈추고, DMA 는 auto_clear(ESP_I2S 기본)라 0 을 내보낸다 → 무음. 클럭은 계속 돈다(앰프가 꺼졌다 켜지는 딸깍 소리를 피함).
// 앰프 SD 핀이 비어 있으면 (L+R)/2 를 내므로 왼·오른쪽에 같은 값을 넣는다(한쪽만 넣으면 −6 dB).
#include "config.h"
#if LF_SPEAKER
#include <Arduino.h>
#include <ESP_I2S.h>

#include "evacuation_clip.h"
#include "speaker.h"

namespace {

I2SClass i2s;
volatile bool g_play = false;
constexpr size_t kFrames = 256;   // 한 번에 쓰는 프레임 (16 kHz 에서 16 ms — 끄기가 이만큼 늦을 수 있음)

void audio_task(void*) {
  static int16_t buf[kFrames * 2];   // 왼·오른쪽
  uint32_t pos = 0, gap_left = 0;
  const uint32_t gap_frames = kSpeakerGapMs * kClipRate / 1000;
  for (;;) {
    if (!g_play) {
      pos = 0;
      gap_left = 0;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    size_t n = kFrames;
    if (gap_left > 0) {   // 쉼: 0 을 쓴다(쓰지 않으면 시간을 못 셈)
      n = gap_left < kFrames ? gap_left : kFrames;
      memset(buf, 0, n * 2 * sizeof(int16_t));
      gap_left -= n;
    } else {
      if (kClipSamples - pos < n) n = kClipSamples - pos;
      for (size_t i = 0; i < n; ++i) {
        const int16_t v = static_cast<int16_t>(static_cast<int32_t>(kClip[pos + i]) * static_cast<int32_t>(kSpeakerVolumePct) / 100);
        buf[2 * i] = buf[2 * i + 1] = v;
      }
      pos += n;
      if (pos >= kClipSamples) { pos = 0; gap_left = gap_frames; }
    }
    i2s.write(reinterpret_cast<const uint8_t*>(buf), n * 2 * sizeof(int16_t));
  }
}

bool g_ready = false;

}  // namespace

bool speaker_hw_begin() {
  i2s.setPins(kI2sBclkPin, kI2sLrcPin, kI2sDinPin);
  if (!i2s.begin(I2S_MODE_STD, kClipRate, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) return false;
  // 코어 0 (Wi-Fi 를 안 쓰므로 비어 있음), 우선순위는 loop() 태스크(1)보다 조금 높게 — 소리가 끊기지 않게. 대부분 DMA 를 기다리며 잔다
  if (xTaskCreatePinnedToCore(audio_task, "speaker", 4096, nullptr, 2, nullptr, 0) != pdPASS) {
    i2s.end();
    return false;
  }
  g_ready = true;
  return true;
}

void speaker_hw_play(bool on) { g_play = on && g_ready; }

#endif
