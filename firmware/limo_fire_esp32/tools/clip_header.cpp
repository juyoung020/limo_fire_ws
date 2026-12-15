// 안내 소리 WAV → 펌웨어 헤더 include/evacuation_clip.h (16 kHz 16 비트 모노 int16 배열, 플래시에 들어감).
//   g++ -std=c++17 -O2 -Wall -Wextra tools/clip_header.cpp -o /tmp/clip_header
//   /tmp/clip_header <입력.wav> [--out include/evacuation_clip.h] [--preview 미리듣기.wav] [--no-siren] [--max-s 8]
// 입력은 16 비트 PCM WAV, 16000 Hz (모노·스테레오). 다른 형식(휴대폰 녹음 m4a·mp3, 44.1/48 kHz)은 먼저
//   ffmpeg -i 녹음.m4a -ac 1 -ar 16000 -sample_fmt s16 입력.wav
// 하는 일: 스테레오면 평균 → 앞뒤 무음 자르기(최고값의 2 % 아래) → 최고값 −1 dBFS 로 맞춤 → 앞에 사이렌(--no-siren 이면 뺌)
// → 길이 한도(--max-s, 플래시 16 kHz × 2 B = 32 KB/s) 검사 → 헤더. --preview 는 펌웨어가 낼 소리 그대로의 WAV(귀로 확인용).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr uint32_t kRate = 16000;

uint32_t le32(const unsigned char* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<uint32_t>(p[3]) << 24); }
uint16_t le16(const unsigned char* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

bool read_wav(const std::string& path, std::vector<float>& out, std::string& err) {
  std::ifstream f(path, std::ios::binary);
  if (!f) { err = "열 수 없음"; return false; }
  std::vector<unsigned char> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(d.data() + 8, "WAVE", 4)) { err = "RIFF/WAVE 가 아님"; return false; }
  uint16_t fmt = 0, ch = 0, bits = 0;
  uint32_t rate = 0;
  size_t pos = 12;
  const unsigned char* data = nullptr;
  size_t data_n = 0;
  while (pos + 8 <= d.size()) {
    const uint32_t n = le32(&d[pos + 4]);
    const unsigned char* body = &d[pos + 8];
    if (pos + 8 + n > d.size()) { err = "조각 길이가 파일보다 김"; return false; }
    if (!std::memcmp(&d[pos], "fmt ", 4) && n >= 16) {
      fmt = le16(body); ch = le16(body + 2); rate = le32(body + 4); bits = le16(body + 14);
      if (fmt == 0xFFFE && n >= 26) fmt = le16(body + 24);   // WAVE_FORMAT_EXTENSIBLE → 하위 형식
    } else if (!std::memcmp(&d[pos], "data", 4)) {
      data = body;
      data_n = n;
    }
    pos += 8 + n + (n & 1);
  }
  if (!data) { err = "data 조각 없음"; return false; }
  if (fmt != 1 || bits != 16 || (ch != 1 && ch != 2)) { err = "16 비트 PCM 모노·스테레오가 아님 (ffmpeg 로 바꿀 것)"; return false; }
  if (rate != kRate) { err = std::to_string(rate) + " Hz — 16000 Hz 로 바꿀 것 (ffmpeg -ar 16000)"; return false; }
  const size_t frames = data_n / (2u * ch);
  out.resize(frames);
  for (size_t i = 0; i < frames; ++i) {
    float s = 0;
    for (uint16_t c = 0; c < ch; ++c) s += static_cast<int16_t>(le16(data + 2 * (i * ch + c)));
    out[i] = s / ch / 32768.0f;
  }
  return true;
}

void write_wav(const std::string& path, const std::vector<int16_t>& s) {
  std::ofstream f(path, std::ios::binary);
  auto u32 = [&](uint32_t v) { for (int i = 0; i < 4; ++i) f.put(static_cast<char>((v >> (8 * i)) & 0xFF)); };
  auto u16 = [&](uint16_t v) { f.put(static_cast<char>(v & 0xFF)); f.put(static_cast<char>(v >> 8)); };
  const uint32_t n = static_cast<uint32_t>(s.size() * 2);
  f.write("RIFF", 4); u32(36 + n); f.write("WAVEfmt ", 8); u32(16); u16(1); u16(1); u32(kRate); u32(kRate * 2); u16(2); u16(16);
  f.write("data", 4); u32(n);
  f.write(reinterpret_cast<const char*>(s.data()), n);   // 리틀 엔디언 PC
}

// 사이렌(웨일): 700 → 1400 → 700 Hz 를 0.7 s 에 한 번 오르내리며 3 번 = 2.1 s. 3 배음을 조금 섞어 작은 스피커에서도 날카롭게.
// 앞뒤 10 ms 페이드, 끝에 0.25 s 쉼 (크기는 음성 최고값의 80 %). 주파수는 위상을 쌓아 가며 바꿔 끊김 없이 미끄러진다
std::vector<float> siren() {
  constexpr float kLo = 700.0f, kHi = 1400.0f, kPeriodS = 0.7f;
  constexpr int kCycles = 3;
  const size_t n = static_cast<size_t>(kCycles * kPeriodS * kRate), fade = kRate / 100;
  std::vector<float> c;
  float phase = 0.0f;
  for (size_t i = 0; i < n; ++i) {
    const float u = std::fmod(static_cast<float>(i) / kRate, kPeriodS) / kPeriodS;   // 0~1
    const float tri = u < 0.5f ? 2.0f * u : 2.0f - 2.0f * u;                         // 0→1→0
    phase += 2.0f * static_cast<float>(M_PI) * (kLo + (kHi - kLo) * tri) / kRate;
    const float env = std::min({1.0f, i / static_cast<float>(fade), (n - i) / static_cast<float>(fade)});
    c.push_back(0.8f * env * (std::sin(phase) + 0.3f * std::sin(3.0f * phase)) / 1.3f);
  }
  c.insert(c.end(), kRate / 4, 0.0f);
  return c;
}

}  // namespace

int main(int argc, char** argv) {
  std::string in, out = "include/evacuation_clip.h", preview;
  bool with_siren = true;
  double max_s = 8.0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--out" && i + 1 < argc) out = argv[++i];
    else if (a == "--preview" && i + 1 < argc) preview = argv[++i];
    else if (a == "--max-s" && i + 1 < argc) max_s = std::atof(argv[++i]);
    else if (a == "--no-siren") with_siren = false;
    else if (in.empty() && a[0] != '-') in = a;
    else { std::fprintf(stderr, "사용: clip_header <입력.wav> [--out 헤더] [--preview 미리듣기.wav] [--no-siren] [--max-s 8]\n"); return 2; }
  }
  if (in.empty()) { std::fprintf(stderr, "입력 WAV 가 없음\n"); return 2; }
  std::vector<float> v;
  std::string err;
  if (!read_wav(in, v, err)) { std::fprintf(stderr, "%s: %s\n", in.c_str(), err.c_str()); return 1; }
  float peak = 0;
  for (float x : v) peak = std::max(peak, std::fabs(x));
  if (peak < 1e-3f) { std::fprintf(stderr, "%s: 소리가 없음\n", in.c_str()); return 1; }
  size_t b = 0, e = v.size();
  while (b < e && std::fabs(v[b]) < 0.02f * peak) ++b;
  while (e > b && std::fabs(v[e - 1]) < 0.02f * peak) --e;
  const size_t pad = kRate / 50;   // 자른 자리 앞뒤 20 ms 는 남김(말 첫소리가 잘리지 않게)
  b = b > pad ? b - pad : 0;
  e = std::min(v.size(), e + pad);
  const float gain = std::pow(10.0f, -1.0f / 20.0f) / peak;   // −1 dBFS
  std::vector<float> all = with_siren ? siren() : std::vector<float>{};
  for (size_t i = b; i < e; ++i) all.push_back(v[i] * gain);
  const double secs = static_cast<double>(all.size()) / kRate;
  if (secs > max_s) { std::fprintf(stderr, "%.1f s — 한도 %.1f s 를 넘음 (문장을 줄이거나 --max-s)\n", secs, max_s); return 1; }
  std::vector<int16_t> pcm(all.size());
  for (size_t i = 0; i < all.size(); ++i) pcm[i] = static_cast<int16_t>(std::lround(std::clamp(all[i], -1.0f, 1.0f) * 32767.0f));

  std::ofstream h(out);
  if (!h) { std::fprintf(stderr, "%s 를 쓸 수 없음\n", out.c_str()); return 1; }
  std::string src = in.substr(in.find_last_of('/') == std::string::npos ? 0 : in.find_last_of('/') + 1);
  h << "// 만든 것: tools/clip_header " << src << (with_siren ? "" : " --no-siren") << " — 손으로 고치지 않는다 (README \"스피커\")\n"
    << "// " << pcm.size() << " 샘플 = " << std::to_string(secs).substr(0, 4) << " s, 16 kHz 16 비트 모노, 플래시 " << pcm.size() * 2 / 1024 << " KB\n"
    << "#pragma once\n#include <stdint.h>\n\n"
    << "constexpr uint32_t kClipRate = " << kRate << ";\n"
    << "constexpr uint32_t kClipSamples = " << pcm.size() << ";\n"
    << "static const int16_t kClip[kClipSamples] = {\n";
  for (size_t i = 0; i < pcm.size(); ++i) h << pcm[i] << (i + 1 == pcm.size() ? "\n" : (i % 16 == 15 ? ",\n" : ","));
  h << "};\n";
  if (!preview.empty()) write_wav(preview, pcm);
  std::printf("%s: %.2f s (%zu 샘플, %zu KB)%s\n", out.c_str(), secs, pcm.size(), pcm.size() * 2 / 1024,
              preview.empty() ? "" : (" · 미리듣기 " + preview).c_str());
  return 0;
}
