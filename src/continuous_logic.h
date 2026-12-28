#pragma once

#include <stdio.h>
#include "am1_format.h"

namespace logic::continuous {

constexpr uint64_t kRunUs = 4ULL * 3600 * 1000000;
constexpr uint32_t kPartTicks = 120UL * 100000;
constexpr uint32_t kPartsPerRun = kRunUs / 10 / kPartTicks;
constexpr uint32_t kFreshMs = 5000;

struct Record {
  uint32_t generation;
  am1::FrameV3 frame;
};

inline Record makeRecord(uint64_t elapsedUs, const int16_t* raw, uint8_t converted, uint8_t range) {
  Record r{};
  r.generation = elapsedUs / kRunUs;
  r.frame.sample.t_10us = (elapsedUs % kRunUs) / 10;
  memcpy(r.frame.sample.raw, raw, sizeof(r.frame.sample.raw));
  r.frame.converted = converted;
  r.frame.outOfRange = range & converted;
  return r;
}

inline int16_t signedAdc(uint16_t word) {
  const int16_t code = word >> 4;
  return (code & 0x800) ? code - 4096 : code;
}

inline bool outOfRange(int16_t raw, float milliAmps) {
  return raw >= 2047 || !(milliAmps >= 4 && milliAmps <= 20);
}

inline bool confirmed(bool active, uint32_t now, uint32_t lastWrite) {
  return active && lastWrite && now - lastWrite < kFreshMs;
}

inline bool networkLed(bool up, uint32_t now, uint32_t lastAck, uint32_t periodS) {
  const uint32_t expiry = (periodS < 60 ? 60 : periodS) * 2000U + 5000U;
  return up && lastAck && now - lastAck <= expiry;
}

inline bool validPartSize(size_t bytes) {
  return bytes > sizeof(am1::HeaderV3) &&
    (bytes - sizeof(am1::HeaderV3)) % sizeof(am1::FrameV3) == 0;
}

inline bool expired(uint32_t now, uint32_t start, uint16_t days) {
  if (!days || !start || now <= start) return false;
  // Retain every part for at least the requested age, including the last part.
  return now - start > static_cast<uint64_t>(days)*86400 + kRunUs/1000000;
}

inline bool validRunId(const char* id) {
  if (!id || strlen(id) != 29 || strncmp(id, "v3_", 3)) return false;
  for (size_t i = 3; i < 29; ++i) {
    if (i == 11 || i == 20) {
      if (id[i] != '_') return false;
    } else if (!(id[i] >= '0' && id[i] <= '9') && !(id[i] >= 'a' && id[i] <= 'f')) {
      return false;
    }
  }
  return true;
}

inline void setPart(am1::HeaderV3& h, uint64_t runUtcUs, uint32_t nonce,
                    uint32_t generation, uint32_t part, float hz) {
  h.capture.base.start_epoch = runUtcUs / 1000000;
  h.startMicros = runUtcUs % 1000000;
  h.flags = runUtcUs ? 1 : 0;
  h.partIndex = part;
  h.measuredHz = hz;
  snprintf(h.runId, sizeof(h.runId), "v3_%08lx_%08lx_%08lx",
           static_cast<unsigned long>(h.capture.base.start_epoch),
           static_cast<unsigned long>(nonce), static_cast<unsigned long>(generation));
}

}  // namespace logic::continuous
