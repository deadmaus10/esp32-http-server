// Exercise the production outbox with an in-memory SD card and simulated HTTP.
#include <atomic>
#include <cassert>
#include <ctime>
#include <map>
#include <string>
#include <vector>
#include "../src/continuous_logic.h"
#include "../src/upload_retry_state.h"
namespace live = logic::continuous;
namespace am1 = logic::am1;
namespace upload_retry = logic::upload_retry;

struct String : std::string {
  using std::string::string;
  String(const std::string& str) : std::string(str) {}
  explicit String(unsigned n) : std::string(std::to_string(n)) {}
  bool startsWith(const String& p) const { return compare(0, p.size(), p) == 0; }
  bool endsWith(const String& p) const { return size() >= p.size() && compare(size()-p.size(), p.size(), p) == 0; }
  size_t lastIndexOf(char c) const { return rfind(c); }
  String substring(size_t start) const { return substr(start); }
  String substring(size_t start, size_t end) const { return substr(start, end - start); }
};
String baseName(const String& path) { return path.substr(path.rfind('/') + 1); }
struct Node { bool dir; std::string body; };
std::map<String,Node> fs;
struct File {
  String path;
  std::vector<String> children;
  size_t pos = 0;
  explicit File(String p = "") : path(p) {
    if (isDirectory()) {
      for (auto& it: fs)
        if (it.first.substr(0, it.first.rfind('/')) == path) children.push_back(it.first);
    }
  }
  explicit operator bool() const { return fs.count(path); }
  bool isDirectory() const { return *this && fs.at(path).dir; }
  String name() const { return path; }
  size_t size() const { return fs.at(path).body.size(); }
  size_t read(uint8_t* out, size_t n) {
    if (n > size()) return 0;
    memcpy(out, fs.at(path).body.data(), n);
    return n;
  }
  File openNextFile() { return File(pos < children.size() ? children[pos++] : String()); }
  void close() { path.clear(); }
};
struct {
  bool failRename = false;
  File open(String path) { return File(path); }
  bool exists(String path) { return fs.count(path); }
  bool mkdir(String path) { fs[path] = {true,""}; return true; }
  bool rename(String a, String b) {
    if (failRename || exists(b) || !exists(a)) return false;
    fs[b] = fs.at(a);
    return fs.erase(a);
  }
  bool remove(String path) { return fs.erase(path); }
  bool rmdir(String path) { return fs.erase(path); }
} SD;
uint32_t clockMs = 10000;
uint32_t millis() { return clockMs; }
void delay(uint32_t n) { clockMs += n; }
std::atomic<uint32_t> queuedParts{0};
uint32_t damagedParts=0, uploadAttemptMs=0, uploadFailures=0, lastUploadMs=0;
String outboxRoot;
const char deviceSerial[] = "112233445566";
bool otaInProgress=false, g_pendingRemoteReboot=false, g_timeSynced=true;
bool g_linkOk=false, g_internetOk=false, httpAck=false;
struct { bool continuous=true, cloudEnabled=true; uint16_t retentionDays=0; } cfg;
bool storageCanUseSd() { return true; }
String liveOutbox() { return "/queue_test"; }
bool isEpochSane(time_t t) { return t > 1600000000; }
String cloudIngestUrlFromServerUrl() { return "test"; }
std::vector<String> attempts;
bool uploadCloudFilePath(const String&, const String& path) {
  attempts.push_back(path);
  return httpAck;
}
void logLine(const String&) {}

#include "../src/continuous_files.h"
#include "../src/continuous_queue.h"

int main() {
  am1::HeaderV3 h{};
  h.capture.base = {{'A','M','0','1'},3,212,0,10};
  strcpy(h.serial, deviceSerial);
  h.channels = 4;
  h.adc = 1;
  h.enabled = 7;
  h.frameSize = 14;
  live::setPart(h, 1700000000123456ULL, 2, 0, 1, 50.0f);
  String name = partLeaf(h);
  String path = liveOutbox() + "/" + name;
  String archive = "/meas/" + relativePart(name);
  assert(archive == "/meas/sess_v3_6553f100_00000002_00000000/part_0001.am1");
  SD.mkdir("/meas");
  SD.mkdir(liveOutbox());
  SD.mkdir("/local_112233445566");
  auto payload = std::string(reinterpret_cast<const char*>(&h), sizeof(h)) + std::string(14, 0);
  fs[path + ".open"] = {false, payload};
  fs[liveOutbox()+"/damaged.am1.open"] = {false, payload+"x"};
  fs["/local_112233445566/"+name+".open"] = {false, payload};

  restoreLiveQueue();
  assert(queuedParts==1 && damagedParts==1 && SD.exists(path));
  assert(SD.exists("/meas/local_v3_6553f100_00000002_00000000/part_0001.am1"));
  liveQueueTick();
  assert(attempts.empty() && queuedParts==1);
  g_linkOk=g_internetOk=true;
  liveQueueTick();
  assert(attempts.size()==1 && uploadFailures==1 && SD.exists(path));
  clockMs+=29999;
  liveQueueTick();
  assert(attempts.size()==1);

  httpAck=true;
  SD.failRename=true;
  ++clockMs;
  liveQueueTick();
  assert(attempts.size()==2 && SD.exists(path) && !SD.exists(archive));
  SD.failRename=false;
  clockMs+=60000;
  liveQueueTick();
  assert(attempts.size()==3 && attempts.front()==attempts.back());
  assert(queuedParts==0 && !SD.exists(path) && fs.at(archive).body==payload);
  restoreLiveQueue();
  liveQueueTick();
  assert(attempts.size()==3 && SD.exists(archive));
  cfg.retentionDays=1;
  liveQueueTick();
  assert(!SD.exists(archive) && SD.exists(liveOutbox()+"/damaged.am1.open"));
  assert(SD.exists("/meas/local_v3_6553f100_00000002_00000000/part_0001.am1"));
  puts("Continuous queue, recovery, offline, retry, lost ACK and retention passed");
}
