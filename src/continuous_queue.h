#pragma once

// The SD directory is the durable queue. No pending state depends on an
// in-memory cursor. Only acknowledged parts move to /meas/sess_v3_*.
static bool readLivePart(File& f, am1::HeaderV3& h) {
  return f && !f.isDirectory() && live::validPartSize(f.size()) &&
         f.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) == sizeof(h) &&
         am1::validHeader(h) && live::validRunId(h.runId) &&
         strcmp(h.serial, deviceSerial) == 0 && h.partIndex < live::kPartsPerRun;
}

static void recoverParts(const String& root, bool upload) {
  if (!SD.exists(root)) return;
  File dir = SD.open(root);
  if (!dir || !dir.isDirectory()) { ++damagedParts; return; }
  for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    const String name = baseName(f.name());
    if (f.isDirectory()) continue;
    if (!name.endsWith(".am1.open")) continue;
    am1::HeaderV3 h{};
    bool good = readLivePart(f, h) && name == partLeaf(h) + ".open";
    f.close();
    if (!good || !sealLivePart(root + "/" + name, partLeaf(h), upload)) {
      // Preserve torn files byte-for-byte for manual recovery.
      ++damagedParts;
    }
  }
}

static void restoreLiveQueue() {
  outboxRoot = liveOutbox();
  queuedParts = damagedParts = 0;
  uploadFailures = 0;
  if (!storageCanUseSd()) return;
  recoverParts(outboxRoot, true);
  recoverParts(String("/local_") + deviceSerial, false);
  // A rename during recovery can change directory iteration order.
  // Count ready items in a separate pass while the writer is stopped.
  queuedParts = 0;
  if (!SD.exists(outboxRoot)) return;
  File dir = SD.open(outboxRoot);
  if (!dir || !dir.isDirectory()) return;
  for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    if (!f.isDirectory() && baseName(f.name()).endsWith(".am1")) ++queuedParts;
  }
}

// Inspect only acknowledged archives belonging to this instrument. Leave
// legacy data, local-only captures, unsynced runs and pending files intact.
static void expireArchives() {
  static uint32_t previous = 0;
  if (!cfg.retentionDays || !g_timeSynced || !storageCanUseSd()) return;
  const time_t now = time(nullptr);
  if (!isEpochSane(now) || (previous && millis() - previous < 3600000UL)) return;
  previous = millis();
  File root = SD.open("/meas");
  if (!root || !root.isDirectory()) return;
  for (File dir = root.openNextFile(); dir; dir = root.openNextFile()) {
    if (!dir.isDirectory()) continue;
    const String folder = baseName(dir.name());
    if (!folder.startsWith("sess_v3_") || !live::validRunId(folder.c_str()+5)) continue;
    uint32_t runEpoch = strtoul(folder.c_str()+8, nullptr, 16);
    if (!live::expired(now, runEpoch, cfg.retentionDays)) continue;
    bool empty = true;
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
      am1::HeaderV3 h{};
      String file = folder + "/" + baseName(f.name());
      bool remove = readLivePart(f, h) && h.capture.base.start_epoch == runEpoch &&
                    file == relativePart(partLeaf(h));
      f.close();
      if (!remove || !SD.remove("/meas/" + file)) empty = false;
      delay(1);
    }
    dir.close();
    if (empty) SD.rmdir("/meas/" + folder);
  }
}

static void liveQueueTick() {
  if (!cfg.continuous || !cfg.cloudEnabled || !storageCanUseSd() ||
      otaInProgress || g_pendingRemoteReboot) return;
  expireArchives();
  if (!queuedParts.load() || !g_linkOk || !g_internetOk || !isEpochSane(time(nullptr))) return;
  const uint32_t backoff = uploadFailures ? upload_retry::retryDelayMsForAttempt(uploadFailures) : 1500;
  if (millis() - uploadAttemptMs < backoff) return;
  String path, name;
  File dir = SD.open(outboxRoot);
  if (dir && dir.isDirectory()) {
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
      String leaf = baseName(f.name());
      if (!leaf.endsWith(".am1")) continue;
      am1::HeaderV3 h{};
      if (!readLivePart(f, h) || leaf != partLeaf(h)) continue;
      name = relativePart(leaf);
      path = outboxRoot + "/" + leaf;
      break;
    }
    dir.close();
  }
  bool ok = false;
  if (path.length()) {
    const String archive = "/meas/" + name;
    const String folder = archive.substring(0, archive.lastIndexOf('/'));
    // Upload uses a stable path across retries, including a lost HTTP ACK.
    ok = ensureLiveDir("/meas") && ensureLiveDir(folder) && !SD.exists(archive) &&
         uploadCloudFilePath(cloudIngestUrlFromServerUrl(), path) && SD.rename(path, archive);
  }
  uploadAttemptMs = millis();
  if (ok) {
    --queuedParts;
    uploadFailures = 0;
    lastUploadMs = uploadAttemptMs;
  } else {
    ++uploadFailures;
    logLine("[AM1] queue retained, retry attempt " + String(uploadFailures));
  }
}
