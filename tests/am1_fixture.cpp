// Produce a deterministic stream with the same packed types as the ESP32.
#include "../src/continuous_logic.h"
#include <cassert>
#include <cstdio>

int main() {
  using namespace logic;
  am1::HeaderV3 h{};
  h.capture.base = {{'A','M','0','1'}, 3, 212, 0, 10};
  for (size_t i = 0; i < 4; ++i) {
    h.capture.sps[i] = i < 3 ? 306 : 0;
    h.capture.gain_code[i] = 1;
    h.capture.sh[i] = 160;
    h.capture.fs[i] = 40;
  }
  h.channels = 4;
  h.adc = 1;
  h.enabled = 7;
  h.frameSize = 14;
  h.calibrationVersion = 12;
  strcpy(h.serial, "112233445566");
  strcpy(h.hardware, "S1");
  strcpy(h.firmware, "fixture");
  continuous::setPart(h, 1700000000123456ULL, 2, 0, 1, 50.0f);
  assert(fwrite(&h, 1, sizeof(h), stdout) == sizeof(h));
  for (unsigned i = 0; i < 5; ++i) {
    const int16_t raw[4] = {960, -1, 0, 0};
    auto r = continuous::makeRecord(120000000 + i * 20000, raw, 3, 2);
    assert(fwrite(&r.frame, 1, sizeof(r.frame), stdout) == sizeof(r.frame));
  }
}
