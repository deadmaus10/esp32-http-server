#pragma once

static String partLeaf(const am1::HeaderV3& h) {
  char name[64];
  snprintf(name, sizeof(name), "%s_part_%04lu.am1", h.runId, (unsigned long)h.partIndex);
  return name;
}

static String relativePart(const String& name) {
  return "sess_" + name.substring(0, 29) + "/" + name.substring(30);
}

static bool ensureLiveDir(const String& path) {
  return SD.exists(path) || SD.mkdir(path);
}

// Only this rename publishes a file to the uploader. A power cut before the
// rename leaves an .open file which is validated at boot before recovery.
static bool sealLivePart(const String& openPath, const String& name, bool upload) {
  String finalPath;
  if (upload) {
    finalPath = outboxRoot + "/" + name;
  } else {
    String dir = "/meas/local_" + name.substring(0, 29);
    if (!ensureLiveDir(dir)) return false;
    finalPath = dir + "/" + name.substring(30);
  }
  if (SD.exists(finalPath) || !SD.rename(openPath, finalPath)) return false;
  if (upload) ++queuedParts;
  return true;
}
