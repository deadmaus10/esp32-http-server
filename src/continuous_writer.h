#pragma once

// Included by the sketch after globals and the ADS1015 configuration helpers.
// Only the acquisition task enqueues frames. Only liveWriter touches the open
// capture. Network requests may block the Arduino loop for seconds, so neither
// worker takes the application lock held around a TLS session. Both SD and
// W5500 use the same Arduino SPIClass with per-transaction locking.
#if CONFIG_DISABLE_HAL_LOCKS
#error "Continuous recording requires SPI transaction locks"
#endif

namespace live = logic::continuous;
namespace am1 = logic::am1;
static QueueHandle_t liveFrames = nullptr;
static std::atomic<bool> liveWriting{false}, liveSampling{false}, liveFailed{false};
static std::atomic<uint32_t> queuedParts{0}, lastWriteMs{0}, queueStalls{0};
static uint32_t lastUploadMs = 0, damagedParts = 0;
static uint32_t uploadAttemptMs = 0, uploadFailures = 0;
static char deviceSerial[13] = {};
static String outboxRoot, stageRoot;
static portMUX_TYPE liveMux = portMUX_INITIALIZER_UNLOCKED;
static char liveRun[32] = {}, liveFile[160] = {};
static uint32_t liveCount = 0;
static uint64_t liveBytes = 0;
static uint8_t sampleValidMask = 0;
static int16_t sampleRaw[4] = {};
static uint32_t calibrationVersion = 1;

static void refreshLiveStatus() {
  char run[sizeof(liveRun)], file[sizeof(liveFile)];
  portENTER_CRITICAL(&liveMux);
  memcpy(run, liveRun, sizeof(run));
  memcpy(file, liveFile, sizeof(file));
  g_frameCount = liveCount;
  g_measBytes = liveBytes;
  portEXIT_CRITICAL(&liveMux);
  g_measId = run;
  g_measFile = file;
}

static bool recordingConfirmed() {
  if (cfg.continuous) return live::confirmed(g_measActive && !liveFailed, millis(), lastWriteMs.load());
  // Legacy files flush every 1024 frames, which can take much longer at
  // 128 SPS with four channels. Allow two batches before declaring a stall.
  const float hz = g_pairHz;
  const uint32_t ttl = hz >= 1 ? 5000U + uint32_t(2000U * BATCH_FRAMES / hz) : 120000U;
  const uint32_t last = lastWriteMs.load();
  return g_measActive && last && millis() - last < ttl;
}

static bool saveResumeIntent(bool resume) {
  Preferences store;
  if (!store.begin("app", false)) return false;
  bool saved = store.putBool("resumeV3", resume) == 1;
  store.end();
  if (saved) cfg.resume = resume;
  return saved;
}

// Name the outbox by hardware serial and an exact, case-sensitive device ID.
// Reassigning an instrument must never forward an older site's recordings.
static String liveOutbox() {
  uint8_t digest[32];
  mbedtls_sha256_ret(reinterpret_cast<const uint8_t*>(cfg.deviceId.c_str()),
                     cfg.deviceId.length(), digest, 0);
  String path = String("/queue_") + deviceSerial + "_";
  for (size_t i = 0; i < 12; i++) {
    char hex[3];
    snprintf(hex, sizeof(hex), "%02x", digest[i]);
    path += hex;
  }
  return path;
}

#include "continuous_files.h"

static uint64_t utcAt(uint64_t anchorUs) {
  timeval tv{};
  gettimeofday(&tv, nullptr);
  uint64_t now = monotonicMicros();
  if (!isEpochSane(tv.tv_sec) || now < anchorUs) return 0;
  return static_cast<uint64_t>(tv.tv_sec) * 1000000ULL + tv.tv_usec - (now - anchorUs);
}

static void liveWriterLoop() {
  // All settings are fixed until Stop drains the writer.
  const bool upload = cfg.cloudEnabled;
  const uint32_t nonce = esp_random();
  am1::HeaderV3 h{};
  memcpy(h.capture.base.magic, "AM01", 4);
  h.capture.base.ver = 3;
  h.capture.base.reserved = sizeof(h);
  h.capture.base.time_scale_us = 10;
  h.channels = 4;
  h.adc = 1;
  h.frameSize = sizeof(am1::FrameV3);
  h.calibrationVersion = calibrationVersion;
  snprintf(h.serial, sizeof(h.serial), "%s", deviceSerial);
  snprintf(h.hardware, sizeof(h.hardware), "%s", BOARD_REVISION);
  snprintf(h.firmware, sizeof(h.firmware), "%s", FIRMWARE_BUILD);
  for (uint8_t ch = 0; ch < NUM_SENSORS; ++ch) {
    if (g_adsActive[ch]) h.enabled |= 1U << ch;
    h.capture.sps[ch] = g_measSps[ch];
    h.capture.gain_code[ch] = gainToCode(g_gainCh[ch]);
    h.capture.sh[ch] = g_shuntCh[ch];
    h.capture.fs[ch] = g_engFSmm[ch];
    h.capture.off[ch] = g_engOffmm[ch];
  }

  am1::FrameV3 batch[128];
  size_t count = 0, partBytes = 0;
  String path, name;
  uint64_t runUtcUs = 0;
  uint32_t generation = UINT32_MAX;
  uint32_t since = millis();
  auto flush = [&]() {
    if (!count) return true;
    File f = SD.open(path, FILE_APPEND);
    size_t bytes = count * sizeof(batch[0]);
    if (!f || f.write(reinterpret_cast<const uint8_t*>(batch), bytes) != bytes) return false;
    // Arduino's buffered fwrite can succeed on a full card. Sync and
    // verify the file length before reporting any frames as recorded.
    f.flush();
    partBytes += bytes;
    if (f.size() != partBytes) return false;
    f.close();
    since = millis();
    lastWriteMs = since;
    portENTER_CRITICAL(&liveMux);
    liveBytes += bytes;
    liveCount += count;
    portEXIT_CRITICAL(&liveMux);
    count = 0;
    return true;
  };
  auto finish = [&]() {
    if (path.isEmpty()) return true;
    if (!flush() || !sealLivePart(path, name, upload)) return false;
    portENTER_CRITICAL(&liveMux);
    liveFile[0] = 0;  // There is no longer an active capture at the .open path.
    portEXIT_CRITICAL(&liveMux);
    return true;
  };

  bool ok = true;
  while (ok) {
    live::Record r;
    if (xQueueReceive(liveFrames, &r, pdMS_TO_TICKS(40)) != pdTRUE) {
      if (!g_measActive && !liveSampling && !uxQueueMessagesWaiting(liveFrames)) {
        ok = finish();
        break;
      }
      if (millis() - since >= 1000) ok = flush();
      continue;
    }
    const uint32_t index = r.frame.sample.t_10us / live::kPartTicks;
    if (r.generation != generation || h.partIndex != index) {
      if (!finish()) { ok = false; break; }
      if (r.generation != generation) {
        generation = r.generation;
        runUtcUs = utcAt(g_startUs + generation * live::kRunUs);
      }
      live::setPart(h, runUtcUs, nonce, generation, index, g_pairHz);
      name = partLeaf(h);
      path = stageRoot + "/" + name + ".open";
      if (SD.exists(path)) { ok = false; break; }
      File f = SD.open(path, FILE_WRITE);
      if (!f || f.write(reinterpret_cast<const uint8_t*>(&h), sizeof(h)) != sizeof(h)) {
        ok = false;
        break;
      }
      f.flush();
      partBytes = sizeof(h);
      if (f.size() != partBytes) { ok = false; break; }
      f.close();
      portENTER_CRITICAL(&liveMux);
      memcpy(liveRun, h.runId, sizeof(liveRun));
      strlcpy(liveFile, path.c_str(), sizeof(liveFile));
      liveBytes += sizeof(h);
      portEXIT_CRITICAL(&liveMux);
    }
    batch[count++] = r.frame;
    if (count == 128 || millis() - since >= 1000) ok = flush();
  }
  if (!ok) {
    liveFailed = true;
    g_measActive = false;
  }
}

static void liveWriter(void*) {
  liveWriterLoop();
  liveWriting = false;
  vTaskDelete(nullptr);
}

static bool startLiveWriter(String& err) {
  if (cfg.cloudEnabled && (!cfg.deviceId.length() || !cfg.apiKey.length())) {
    err = "cloud_credentials_required";
    return false;
  }
  stageRoot = cfg.cloudEnabled ? outboxRoot : String("/local_") + deviceSerial;
  if (!storageCanUseSd() || !ensureLiveDir("/meas") || !ensureLiveDir(stageRoot)) {
    err = "sd_unavailable";
    return false;
  }
  for (auto& batch: g_batch) { free(batch); batch = nullptr; }
  if (!liveFrames) liveFrames = xQueueCreate(1024, sizeof(live::Record));
  if (!liveFrames) { err = "queue_alloc"; return false; }
  xQueueReset(liveFrames);
  liveFailed = false;
  lastWriteMs = 0;
  liveRun[0] = liveFile[0] = 0;
  queueStalls = 0;
  liveBytes = liveCount = 0;
  g_measActive = true;
  liveWriting = true;
  g_startUs = monotonicMicros();
  if (xTaskCreatePinnedToCore(liveWriter, "am1_sd", 7168, nullptr, 2, nullptr, 1) != pdPASS) {
    liveWriting = false;
    g_measActive = false;
    err = "writer_alloc";
    return false;
  }
  return true;
}
