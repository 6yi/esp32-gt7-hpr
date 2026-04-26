#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

#include "esp32-hal-tinyusb.h"

#if !SOC_USB_OTG_SUPPORTED
#error "This firmware requires an ESP32 with USB OTG support."
#endif

#if !CONFIG_TINYUSB_ENABLED
#error "Select Tools > USB Mode > USB-OTG (TinyUSB) before compiling."
#endif

namespace {

constexpr uint16_t kDefaultVendorId = 0x0483;
constexpr uint16_t kDefaultProductId = 0x0525;
constexpr uint16_t kDefaultSendPort = 33739;
constexpr uint16_t kDefaultReceivePort = 33740;
constexpr uint32_t kHeartbeatIntervalMs = 1000;
constexpr uint32_t kStatusIntervalMs = 1000;
constexpr uint32_t kPacketTimeoutMs = 1500;
constexpr uint32_t kPhase2DelayMs = 60;
constexpr uint8_t kDesktopUsagePage = 0x01;
constexpr uint8_t kJoystickUsage = 0x04;
constexpr uint8_t kMaxHidCandidates = 8;

struct Settings {
  String wifiSsid;
  String wifiPassword;
  String ps5IP = "192.168.2.153";
  uint16_t sendPort = kDefaultSendPort;
  uint16_t receivePort = kDefaultReceivePort;
  uint16_t vendorID = kDefaultVendorId;
  uint16_t productID = kDefaultProductId;
  uint8_t absChannel = 1;
  uint8_t tcChannel = 2;
  bool disableABS = false;
  bool disableTC = false;
  bool tcToAbsChannel = false;
  float absStrengthPct = 100.0f;
  float absPulseHz = 9.0f;
  float absBrakeTriggerPct = 90.0f;
  uint8_t absFreqMin = 18;
  uint8_t absFreqMax = 34;
  uint8_t absAmpMin = 30;
  uint8_t absAmpMax = 100;
};

struct Telemetry {
  uint32_t packetID = 0;
  float speedKph = 0;
  float throttlePct = 0;
  float brakePct = 0;
  uint8_t currentGear = 0;
  uint16_t currentLap = 0;
  uint16_t flags = 0;
  bool inRace = false;
  bool isPaused = false;
  bool tcsFlag = false;
  float frontSlipRatio = 0;
  float rearSlipRatio = 0;
  float frontBlockRatio = 0;
  float rearSpinRatio = 0;
  float frontTractionLossRatio = 0;
  float frontBrakeSlipAvg = 0;
  float frontBrakeSlipMax = 0;
  float rearBrakeSlipAvg = 0;
  float frontRearBrakeSlipDelta = 0;
  float absRawPct = 0;
  float tcRawPct = 0;
};

struct EffectState {
  bool latched = false;
  float shapedPct = 0;
  float outputPct = 0;
};

struct AbsGateState {
  float onCandidateMs = 0;
  float offCandidateMs = 0;
  bool latched = false;
};

struct RuntimeState {
  Telemetry latest;
  EffectState absState;
  EffectState tcState;
  AbsGateState absGate;
  uint32_t lastHeartbeatAtMs = 0;
  uint32_t lastStatusAtMs = 0;
  uint32_t lastPacketAtMs = 0;
  uint64_t lastTickAtUs = 0;
  uint32_t manualAbsTestUntilMs = 0;
} gRuntime;

Settings gSettings;
Preferences gPrefs;
WebServer gServer(80);
WiFiUDP gUdp;
IPAddress gPs5Addr;
bool gUdpListening = false;
String gApSsid;
String gHostname;
uint32_t gNextWifiAttemptAtMs = 0;

static float clamp01(float v) {
  if (v < 0.0f) {
    return 0.0f;
  }
  if (v > 1.0f) {
    return 1.0f;
  }
  return v;
}

static float clampf(float v, float minV, float maxV) {
  if (v < minV) {
    return minV;
  }
  if (v > maxV) {
    return maxV;
  }
  return v;
}

static uint8_t clampByte(int v, int minV, int maxV) {
  if (v < minV) {
    return static_cast<uint8_t>(minV);
  }
  if (v > maxV) {
    return static_cast<uint8_t>(maxV);
  }
  return static_cast<uint8_t>(v);
}

static bool timeReached(uint32_t now, uint32_t target) {
  return static_cast<int32_t>(now - target) >= 0;
}

static float maxf(float a, float b) {
  return a > b ? a : b;
}

static float mapRangeClamped(float value, float inMin, float inMax, float outMin, float outMax) {
  if (inMax <= inMin) {
    return outMin;
  }
  const float ratio = clamp01((value - inMin) / (inMax - inMin));
  return outMin + ((outMax - outMin) * ratio);
}

static float moveTowards(float current, float target, float maxStep) {
  if (target > current) {
    return current + maxStep < target ? current + maxStep : target;
  }
  return current - maxStep > target ? current - maxStep : target;
}

static uint32_t loadLE32(const uint8_t *data, size_t offset) {
  return static_cast<uint32_t>(data[offset]) |
         (static_cast<uint32_t>(data[offset + 1]) << 8) |
         (static_cast<uint32_t>(data[offset + 2]) << 16) |
         (static_cast<uint32_t>(data[offset + 3]) << 24);
}

static uint16_t loadLE16(const uint8_t *data, size_t offset) {
  return static_cast<uint16_t>(data[offset]) |
         (static_cast<uint16_t>(data[offset + 1]) << 8);
}

static float loadFloat32(const uint8_t *data, size_t offset) {
  uint32_t bits = loadLE32(data, offset);
  float value = 0;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static uint32_t rotl32(uint32_t value, int shift) {
  return (value << shift) | (value >> (32 - shift));
}

static void salsa20Block(const uint8_t *key, const uint8_t *nonce, uint64_t counter, uint8_t out[64]) {
  const uint32_t sigma[4] = {0x61707865, 0x3320646e, 0x79622d32, 0x6b206574};
  uint32_t state[16] = {};
  uint32_t working[16] = {};

  state[0] = sigma[0];
  state[1] = loadLE32(key, 0);
  state[2] = loadLE32(key, 4);
  state[3] = loadLE32(key, 8);
  state[4] = loadLE32(key, 12);
  state[5] = sigma[1];
  state[6] = loadLE32(nonce, 0);
  state[7] = loadLE32(nonce, 4);
  state[8] = static_cast<uint32_t>(counter & 0xffffffffULL);
  state[9] = static_cast<uint32_t>((counter >> 32) & 0xffffffffULL);
  state[10] = sigma[2];
  state[11] = loadLE32(key, 16);
  state[12] = loadLE32(key, 20);
  state[13] = loadLE32(key, 24);
  state[14] = loadLE32(key, 28);
  state[15] = sigma[3];

  memcpy(working, state, sizeof(state));
  for (int i = 0; i < 10; ++i) {
    working[4] ^= rotl32(working[0] + working[12], 7);
    working[8] ^= rotl32(working[4] + working[0], 9);
    working[12] ^= rotl32(working[8] + working[4], 13);
    working[0] ^= rotl32(working[12] + working[8], 18);

    working[9] ^= rotl32(working[5] + working[1], 7);
    working[13] ^= rotl32(working[9] + working[5], 9);
    working[1] ^= rotl32(working[13] + working[9], 13);
    working[5] ^= rotl32(working[1] + working[13], 18);

    working[14] ^= rotl32(working[10] + working[6], 7);
    working[2] ^= rotl32(working[14] + working[10], 9);
    working[6] ^= rotl32(working[2] + working[14], 13);
    working[10] ^= rotl32(working[6] + working[2], 18);

    working[3] ^= rotl32(working[15] + working[11], 7);
    working[7] ^= rotl32(working[3] + working[15], 9);
    working[11] ^= rotl32(working[7] + working[3], 13);
    working[15] ^= rotl32(working[11] + working[7], 18);

    working[1] ^= rotl32(working[0] + working[3], 7);
    working[2] ^= rotl32(working[1] + working[0], 9);
    working[3] ^= rotl32(working[2] + working[1], 13);
    working[0] ^= rotl32(working[3] + working[2], 18);

    working[6] ^= rotl32(working[5] + working[4], 7);
    working[7] ^= rotl32(working[6] + working[5], 9);
    working[4] ^= rotl32(working[7] + working[6], 13);
    working[5] ^= rotl32(working[4] + working[7], 18);

    working[11] ^= rotl32(working[10] + working[9], 7);
    working[8] ^= rotl32(working[11] + working[10], 9);
    working[9] ^= rotl32(working[8] + working[11], 13);
    working[10] ^= rotl32(working[9] + working[8], 18);

    working[12] ^= rotl32(working[15] + working[14], 7);
    working[13] ^= rotl32(working[12] + working[15], 9);
    working[14] ^= rotl32(working[13] + working[12], 13);
    working[15] ^= rotl32(working[14] + working[13], 18);
  }

  for (int i = 0; i < 16; ++i) {
    const uint32_t word = working[i] + state[i];
    out[i * 4 + 0] = static_cast<uint8_t>(word & 0xff);
    out[i * 4 + 1] = static_cast<uint8_t>((word >> 8) & 0xff);
    out[i * 4 + 2] = static_cast<uint8_t>((word >> 16) & 0xff);
    out[i * 4 + 3] = static_cast<uint8_t>((word >> 24) & 0xff);
  }
}

static bool decryptGT7Packet(const uint8_t *packet, size_t length, uint8_t *out) {
  if (length < 0x44) {
    return false;
  }

  static const uint8_t key[32] = {
      0x53, 0x69, 0x6d, 0x75, 0x6c, 0x61, 0x74, 0x6f,
      0x72, 0x20, 0x49, 0x6e, 0x74, 0x65, 0x72, 0x66,
      0x61, 0x63, 0x65, 0x20, 0x50, 0x61, 0x63, 0x6b,
      0x65, 0x74, 0x20, 0x47, 0x54, 0x37, 0x20, 0x76,
  };

  const uint32_t iv1 = loadLE32(packet, 0x40);
  const uint32_t iv2 = iv1 ^ 0xDEADBEAF;
  const uint8_t nonce[8] = {
      static_cast<uint8_t>(iv2),
      static_cast<uint8_t>(iv2 >> 8),
      static_cast<uint8_t>(iv2 >> 16),
      static_cast<uint8_t>(iv2 >> 24),
      static_cast<uint8_t>(iv1),
      static_cast<uint8_t>(iv1 >> 8),
      static_cast<uint8_t>(iv1 >> 16),
      static_cast<uint8_t>(iv1 >> 24),
  };

  uint8_t stream[64] = {};
  uint64_t counter = 0;
  for (size_t offset = 0; offset < length; offset += 64, ++counter) {
    salsa20Block(key, nonce, counter, stream);
    const size_t chunk = min<size_t>(64, length - offset);
    for (size_t i = 0; i < chunk; ++i) {
      out[offset + i] = packet[offset + i] ^ stream[i];
    }
  }
  return loadLE32(out, 0) == 0x47375330;
}

static void buildFull64(uint8_t channel, uint8_t state, uint8_t frequency, uint8_t amplitude, uint8_t out[64]) {
  memset(out, 0, 64);
  out[0] = 0xF1;
  out[1] = 0xEC;
  out[2] = channel;
  out[3] = state;
  out[4] = frequency;
  out[5] = amplitude;
}

static void buildRidF1(uint8_t channel, uint8_t state, uint8_t frequency, uint8_t amplitude, uint8_t out[63]) {
  memset(out, 0, 63);
  out[0] = 0xEC;
  out[1] = channel;
  out[2] = state;
  out[3] = frequency;
  out[4] = amplitude;
}

class HprTransport {
 public:
  void setDesired(uint8_t channel, uint8_t state, uint8_t frequency, uint8_t amplitude) {
    if (channel > 2) {
      return;
    }
    desiredPacked_[channel] = packCommand(state, frequency, amplitude);
  }

  void addCandidate(uint8_t devAddr, uint8_t instance, bool preferred) {
    for (uint8_t i = 0; i < candidateCount_; ++i) {
      if (candidates_[i].devAddr == devAddr && candidates_[i].instance == instance) {
        candidates_[i].preferred = preferred || candidates_[i].preferred;
        if (preferred) {
          activeCandidate_ = i;
          useCandidate(i);
        }
        return;
      }
    }

    if (candidateCount_ >= kMaxHidCandidates) {
      return;
    }

    candidates_[candidateCount_] = {devAddr, instance, preferred};
    const uint8_t addedIndex = candidateCount_++;
    if (!connected_ || preferred) {
      activeCandidate_ = addedIndex;
      useCandidate(addedIndex);
    }
  }

  void removeCandidate(uint8_t devAddr, uint8_t instance) {
    int found = -1;
    for (uint8_t i = 0; i < candidateCount_; ++i) {
      if (candidates_[i].devAddr == devAddr && candidates_[i].instance == instance) {
        found = i;
        break;
      }
    }
    if (found < 0) {
      return;
    }

    const bool wasActive = connected_ && candidates_[found].devAddr == devAddr && candidates_[found].instance == instance;
    for (uint8_t i = found; i + 1 < candidateCount_; ++i) {
      candidates_[i] = candidates_[i + 1];
    }
    if (candidateCount_ > 0) {
      --candidateCount_;
    }

    if (candidateCount_ == 0) {
      clearActive();
      return;
    }

    if (wasActive) {
      activeCandidate_ = 0;
      useCandidate(activeCandidate_);
    } else if (activeCandidate_ >= candidateCount_) {
      activeCandidate_ = 0;
    }
  }

  void detachDevice(uint8_t devAddr) {
    for (int i = static_cast<int>(candidateCount_) - 1; i >= 0; --i) {
      if (candidates_[i].devAddr == devAddr) {
        removeCandidate(devAddr, candidates_[i].instance);
      }
    }
  }

  const char *lastResult() const {
    return lastResult_;
  }

  uint8_t candidateCount() const {
    return candidateCount_;
  }

  bool connected() const {
    return connected_;
  }

  uint8_t devAddr() const {
    return devAddr_;
  }

  uint8_t instance() const {
    return instance_;
  }

  void process() {
    if (!connected_) {
      return;
    }

    const uint32_t now = millis();
    if (inFlight_) {
      if (phase_ == 2 && timeReached(now, phaseDueAtMs_)) {
        startPhase2();
      }
      return;
    }

    for (uint8_t offset = 0; offset < 2; ++offset) {
      const uint8_t channel = ((roundRobinCursor_ + offset - 1) % 2) + 1;
      const uint32_t desired = desiredPacked_[channel];
      if (desired == lastPacked_[channel]) {
        continue;
      }
      if (startPhase1(channel, desired)) {
        roundRobinCursor_ = channel == 1 ? 2 : 1;
      }
      return;
    }
  }

  void onSetReportComplete(uint8_t devAddr, uint8_t instance, uint8_t reportId, uint8_t reportType, uint16_t len) {
    if (!connected_ || devAddr != devAddr_ || instance != instance_ || reportType != HID_REPORT_TYPE_FEATURE) {
      return;
    }

    if (phase_ == 1 && reportId == 0) {
      if (len == 0) {
        failAndRotate("phase1 failed");
        return;
      }
      strncpy(lastResult_, "phase1 ok", sizeof(lastResult_) - 1);
      phase_ = 2;
      phaseDueAtMs_ = millis() + kPhase2DelayMs;
      return;
    }

    if (phase_ == 3 && reportId == 0xF1) {
      if (len == 0) {
        failAndRotate("phase2 failed");
      } else {
        lastPacked_[currentChannel_] = currentPacked_;
        strncpy(lastResult_, "phase2 ok", sizeof(lastResult_) - 1);
        inFlight_ = false;
        phase_ = 0;
      }
    }
  }

 private:
  struct Candidate {
    uint8_t devAddr;
    uint8_t instance;
    bool preferred;
  };

  static uint32_t packCommand(uint8_t state, uint8_t frequency, uint8_t amplitude) {
    return static_cast<uint32_t>(state) |
           (static_cast<uint32_t>(frequency) << 8) |
           (static_cast<uint32_t>(amplitude) << 16);
  }

  static uint8_t stateOf(uint32_t packed) {
    return static_cast<uint8_t>(packed & 0xff);
  }

  static uint8_t frequencyOf(uint32_t packed) {
    return static_cast<uint8_t>((packed >> 8) & 0xff);
  }

  static uint8_t amplitudeOf(uint32_t packed) {
    return static_cast<uint8_t>((packed >> 16) & 0xff);
  }

  bool startPhase1(uint8_t channel, uint32_t packed) {
    if (!tuh_hid_mounted(devAddr_, instance_)) {
      failAndRotate("instance not mounted");
      return false;
    }

    currentChannel_ = channel;
    currentPacked_ = packed;
    buildFull64(channel, stateOf(packed), frequencyOf(packed), amplitudeOf(packed), report64_);
    if (!tuh_hid_set_report(devAddr_, instance_, 0, HID_REPORT_TYPE_FEATURE, report64_, sizeof(report64_))) {
      failAndRotate("queue phase1 failed");
      return false;
    }

    inFlight_ = true;
    phase_ = 1;
    return true;
  }

  void startPhase2() {
    buildRidF1(currentChannel_, stateOf(currentPacked_), frequencyOf(currentPacked_), amplitudeOf(currentPacked_), report63_);
    if (!tuh_hid_set_report(devAddr_, instance_, 0xF1, HID_REPORT_TYPE_FEATURE, report63_, sizeof(report63_))) {
      failAndRotate("queue phase2 failed");
      return;
    }
    phase_ = 3;
  }

  void useCandidate(uint8_t index) {
    if (index >= candidateCount_) {
      clearActive();
      return;
    }
    devAddr_ = candidates_[index].devAddr;
    instance_ = candidates_[index].instance;
    connected_ = true;
    inFlight_ = false;
    phase_ = 0;
    lastPacked_[0] = 0xffffffffUL;
    lastPacked_[1] = 0xffffffffUL;
    lastPacked_[2] = 0xffffffffUL;
    snprintf(lastResult_, sizeof(lastResult_), "selected dev=%u idx=%u", devAddr_, instance_);
    Serial.printf("HPR selected: dev=%u idx=%u preferred=%d candidates=%u\n", devAddr_, instance_, candidates_[index].preferred ? 1 : 0, candidateCount_);
  }

  void clearActive() {
    connected_ = false;
    inFlight_ = false;
    phase_ = 0;
    devAddr_ = 0;
    instance_ = 0;
    activeCandidate_ = 0;
    strncpy(lastResult_, "no candidate", sizeof(lastResult_) - 1);
    Serial.println("HPR detached");
  }

  void failAndRotate(const char *reason) {
    snprintf(lastResult_, sizeof(lastResult_), "%s on idx=%u", reason, instance_);
    inFlight_ = false;
    phase_ = 0;
    if (candidateCount_ <= 1) {
      return;
    }
    activeCandidate_ = (activeCandidate_ + 1) % candidateCount_;
    useCandidate(activeCandidate_);
  }

  volatile uint32_t desiredPacked_[3] = {};
  volatile uint32_t lastPacked_[3] = {};
  volatile bool connected_ = false;
  volatile uint8_t devAddr_ = 0;
  volatile uint8_t instance_ = 0;
  Candidate candidates_[kMaxHidCandidates] = {};
  uint8_t candidateCount_ = 0;
  uint8_t activeCandidate_ = 0;
  uint8_t roundRobinCursor_ = 1;
  bool inFlight_ = false;
  uint8_t phase_ = 0;
  uint8_t currentChannel_ = 0;
  uint32_t currentPacked_ = 0;
  uint32_t phaseDueAtMs_ = 0;
  uint8_t report64_[64] = {};
  uint8_t report63_[63] = {};
  char lastResult_[64] = "idle";
} gHpr;

static void loadSettings() {
  gPrefs.begin("gt7-hpr", false);
  gSettings.wifiSsid = gPrefs.getString("ssid", "");
  gSettings.wifiPassword = gPrefs.getString("wifiPass", "");
  gSettings.ps5IP = gPrefs.getString("ps5IP", gSettings.ps5IP);
  gSettings.absStrengthPct = gPrefs.getFloat("absStrPct", gSettings.absStrengthPct);
  gSettings.absPulseHz = gPrefs.getFloat("absPulseHz", gSettings.absPulseHz);
  gSettings.absBrakeTriggerPct = gPrefs.getFloat("absBrakePct", gSettings.absBrakeTriggerPct);
  gSettings.absFreqMin = gPrefs.getUChar("absFMin", gSettings.absFreqMin);
  gSettings.absFreqMax = gPrefs.getUChar("absFMax", gSettings.absFreqMax);
  gSettings.absAmpMin = gPrefs.getUChar("absAMin", gSettings.absAmpMin);
  gSettings.absAmpMax = gPrefs.getUChar("absAMax", gSettings.absAmpMax);

  gSettings.absStrengthPct = clampf(gSettings.absStrengthPct, 10.0f, 200.0f);
  gSettings.absPulseHz = clampf(gSettings.absPulseHz, 1.0f, 30.0f);
  gSettings.absBrakeTriggerPct = clampf(gSettings.absBrakeTriggerPct, 10.0f, 100.0f);
  gSettings.absFreqMin = clampByte(gSettings.absFreqMin, 1, 60);
  gSettings.absFreqMax = clampByte(gSettings.absFreqMax, gSettings.absFreqMin, 80);
  gSettings.absAmpMin = clampByte(gSettings.absAmpMin, 1, 100);
  gSettings.absAmpMax = clampByte(gSettings.absAmpMax, gSettings.absAmpMin, 100);
}

static void persistSettings() {
  gPrefs.putString("ssid", gSettings.wifiSsid);
  gPrefs.putString("wifiPass", gSettings.wifiPassword);
  gPrefs.putString("ps5IP", gSettings.ps5IP);
  gPrefs.putFloat("absStrPct", gSettings.absStrengthPct);
  gPrefs.putFloat("absPulseHz", gSettings.absPulseHz);
  gPrefs.putFloat("absBrakePct", gSettings.absBrakeTriggerPct);
  gPrefs.putUChar("absFMin", gSettings.absFreqMin);
  gPrefs.putUChar("absFMax", gSettings.absFreqMax);
  gPrefs.putUChar("absAMin", gSettings.absAmpMin);
  gPrefs.putUChar("absAMax", gSettings.absAmpMax);
}

static bool updatePs5Addr() {
  return gPs5Addr.fromString(gSettings.ps5IP);
}

static void ensureUdpState() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!gUdpListening) {
      gUdp.stop();
      gUdpListening = gUdp.begin(gSettings.receivePort);
      if (gUdpListening) {
        Serial.printf("UDP listening on port %u\n", gSettings.receivePort);
      }
    }
    return;
  }
  if (gUdpListening) {
    gUdp.stop();
    gUdpListening = false;
  }
}

static void connectWiFiIfNeeded() {
  if (gSettings.wifiSsid.isEmpty() || WiFi.status() == WL_CONNECTED) {
    return;
  }

  const uint32_t now = millis();
  if (!timeReached(now, gNextWifiAttemptAtMs)) {
    return;
  }

  Serial.printf("Connecting WiFi SSID=%s\n", gSettings.wifiSsid.c_str());
  WiFi.disconnect(false, false);
  WiFi.begin(gSettings.wifiSsid.c_str(), gSettings.wifiPassword.c_str());
  gNextWifiAttemptAtMs = now + 10000;
}

static String softApIP() {
  return WiFi.softAPIP().toString();
}

static String staIP() {
  return WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-");
}

static String wifiLabel() {
  if (WiFi.status() == WL_CONNECTED) {
    return "Connected";
  }
  if (gSettings.wifiSsid.isEmpty()) {
    return "AP only";
  }
  return "Connecting";
}

static String htmlEscape(const String &raw) {
  String out;
  out.reserve(raw.length() + 16);
  for (size_t i = 0; i < raw.length(); ++i) {
    switch (raw[i]) {
      case '&':
        out += F("&amp;");
        break;
      case '<':
        out += F("&lt;");
        break;
      case '>':
        out += F("&gt;");
        break;
      case '"':
        out += F("&quot;");
        break;
      default:
        out += raw[i];
        break;
    }
  }
  return out;
}

static String jsonEscape(const String &raw) {
  String out;
  out.reserve(raw.length() + 16);
  for (size_t i = 0; i < raw.length(); ++i) {
    const char c = raw[i];
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out;
}

static String buildStatusJson() {
  const uint32_t packetAgeMs = gRuntime.lastPacketAtMs == 0 ? 999999U : millis() - gRuntime.lastPacketAtMs;
  String out;
  out.reserve(512);
  out += F("{\"wifi\":\"");
  out += wifiLabel();
  out += F("\",\"ssid\":\"");
  out += jsonEscape(gSettings.wifiSsid);
  out += F("\",\"staIp\":\"");
  out += staIP();
  out += F("\",\"apSsid\":\"");
  out += jsonEscape(gApSsid);
  out += F("\",\"apIp\":\"");
  out += softApIP();
  out += F("\",\"hprConnected\":");
  out += gHpr.connected() ? F("true") : F("false");
  out += F(",\"hprCandidates\":");
  out += String(gHpr.candidateCount());
  out += F(",\"hprDev\":");
  out += String(gHpr.devAddr());
  out += F(",\"hprInstance\":");
  out += String(gHpr.instance());
  out += F(",\"hprLast\":\"");
  out += jsonEscape(gHpr.lastResult());
  out += F("\"");
  out += F(",\"packetAgeMs\":");
  out += String(packetAgeMs);
  out += F(",\"packetId\":");
  out += String(gRuntime.latest.packetID);
  out += F(",\"speedKph\":");
  out += String(gRuntime.latest.speedKph, 1);
  out += F(",\"brakePct\":");
  out += String(gRuntime.latest.brakePct, 1);
  out += F(",\"absRawPct\":");
  out += String(gRuntime.latest.absRawPct, 1);
  out += F(",\"absOutPct\":");
  out += String(gRuntime.absState.outputPct, 1);
  out += '}';
  return out;
}

static String buildPage(const String &message = String()) {
  String html;
  html.reserve(7000);
  html += F(
      "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>GT7 HPR S3</title><style>"
      ":root{--bg:#f3efe7;--card:#fffdf8;--ink:#1d1d1b;--accent:#af3b2f;--muted:#6e665d;--line:#ddd2c5;}"
      "*{box-sizing:border-box}body{margin:0;background:linear-gradient(180deg,#efe7db,#f7f3ed 38%,#ece2d3);color:var(--ink);font-family:ui-sans-serif,-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;}"
      ".wrap{max-width:980px;margin:0 auto;padding:20px}.hero{padding:22px 0 10px}.hero h1{margin:0;font-size:34px;letter-spacing:.02em}.hero p{margin:8px 0 0;color:var(--muted)}"
      ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:16px}.card{background:var(--card);border:1px solid var(--line);border-radius:20px;padding:18px;box-shadow:0 10px 30px rgba(0,0,0,.05)}"
      ".status{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:12px;margin-top:10px}.pill{background:#f2e5d8;border-radius:14px;padding:10px 12px}.pill b{display:block;font-size:12px;color:var(--muted);margin-bottom:4px}"
      "label{display:block;font-size:13px;color:var(--muted);margin:12px 0 6px}input{width:100%;padding:12px 13px;border-radius:12px;border:1px solid var(--line);background:#fff;font-size:15px}"
      ".row{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}.actions{display:flex;gap:12px;flex-wrap:wrap;margin-top:16px}.btn{appearance:none;border:none;border-radius:999px;padding:12px 18px;font-size:15px;font-weight:700;cursor:pointer}"
      ".btn-primary{background:var(--accent);color:#fff}.btn-secondary{background:#efe3d5;color:var(--ink)}.note{font-size:13px;color:var(--muted);margin-top:10px}.msg{margin:0 0 14px;padding:12px 14px;background:#fde8d7;border:1px solid #efc9aa;border-radius:12px}"
      "</style></head><body><div class='wrap'><div class='hero'><h1>GT7 HPR S3</h1><p>ESP32-S3 Web 配置页。支持 PS5 IP、Wi-Fi、ABS 力度、震动节奏和触发刹车阈值。</p></div>");

  if (!message.isEmpty()) {
    html += F("<p class='msg'>");
    html += htmlEscape(message);
    html += F("</p>");
  }

  html += F("<div class='card'><div class='status'>");
  html += F("<div class='pill'><b>Wi-Fi</b><span id='wifiState'>");
  html += wifiLabel();
  html += F("</span></div><div class='pill'><b>STA IP</b><span id='staIp'>");
  html += staIP();
  html += F("</span></div><div class='pill'><b>AP</b><span id='apIp'>");
  html += htmlEscape(gApSsid + " / " + softApIP());
  html += F("</span></div><div class='pill'><b>HPR USB</b><span id='hprState'>");
  html += gHpr.connected() ? F("Connected") : F("Waiting");
  html += F("</span></div><div class='pill'><b>HID Candidates</b><span id='hidCandidates'>");
  html += String(gHpr.candidateCount());
  html += F("</span></div><div class='pill'><b>HPR Detail</b><span id='hprDetail'>");
  html += htmlEscape(gHpr.lastResult());
  html += F("</span></div><div class='pill'><b>GT7 Packet</b><span id='packetInfo'>");
  html += String(gRuntime.latest.packetID);
  html += F("</span></div><div class='pill'><b>ABS Output</b><span id='absInfo'>");
  html += String(gRuntime.absState.outputPct, 1);
  html += F("%</span></div></div></div>");

  html += F("<div class='grid' style='margin-top:16px'>");
  html += F("<form class='card' method='post' action='/save'>");
  html += F("<h2>Network</h2>");
  html += F("<label>Wi-Fi SSID</label><input name='ssid' value='");
  html += htmlEscape(gSettings.wifiSsid);
  html += F("'>");
  html += F("<label>Wi-Fi Password</label><input type='password' name='wifiPass' value='");
  html += htmlEscape(gSettings.wifiPassword);
  html += F("'>");
  html += F("<label>PS5 IP Address</label><input name='ps5IP' value='");
  html += htmlEscape(gSettings.ps5IP);
  html += F("'>");
  html += F("<p class='note'>如果只需要修改 PS5 IP，也可以只改这一项后保存。</p>");
  html += F("<div class='actions'><button class='btn btn-primary' type='submit'>Save Config</button></div></form>");

  html += F("<form class='card' method='post' action='/save'>");
  html += F("<h2>ABS Tuning</h2>");
  html += F("<label>ABS Strength (%)</label><input type='number' min='10' max='200' step='1' name='absStrPct' value='");
  html += String(gSettings.absStrengthPct, 0);
  html += F("'>");
  html += F("<label>ABS Pulse Hz</label><input type='number' min='1' max='30' step='0.1' name='absPulseHz' value='");
  html += String(gSettings.absPulseHz, 1);
  html += F("'>");
  html += F("<label>Brake Trigger (%)</label><input type='number' min='10' max='100' step='0.5' name='absBrakePct' value='");
  html += String(gSettings.absBrakeTriggerPct, 1);
  html += F("'>");
  html += F("<div class='row'><div><label>HPR Freq Min</label><input type='number' min='1' max='60' step='1' name='absFMin' value='");
  html += String(gSettings.absFreqMin);
  html += F("'></div><div><label>HPR Freq Max</label><input type='number' min='1' max='80' step='1' name='absFMax' value='");
  html += String(gSettings.absFreqMax);
  html += F("'></div></div>");
  html += F("<div class='row'><div><label>Amplitude Min</label><input type='number' min='1' max='100' step='1' name='absAMin' value='");
  html += String(gSettings.absAmpMin);
  html += F("'></div><div><label>Amplitude Max</label><input type='number' min='1' max='100' step='1' name='absAMax' value='");
  html += String(gSettings.absAmpMax);
  html += F("'></div></div>");
  html += F("<div class='actions'><button class='btn btn-primary' type='submit'>Save ABS</button><button class='btn btn-secondary' type='submit' formaction='/test-abs'>Test ABS</button></div>");
  html += F("</form></div>");

  html += F("<script>"
            "async function poll(){try{const r=await fetch('/api/status');const s=await r.json();"
            "document.getElementById('wifiState').textContent=s.wifi;"
            "document.getElementById('staIp').textContent=s.staIp;"
            "document.getElementById('apIp').textContent=s.apSsid+' / '+s.apIp;"
            "document.getElementById('hprState').textContent=s.hprConnected?'Connected':'Waiting';"
            "document.getElementById('hidCandidates').textContent=s.hprCandidates;"
            "document.getElementById('hprDetail').textContent='dev '+s.hprDev+' idx '+s.hprInstance+' / '+s.hprLast;"
            "document.getElementById('packetInfo').textContent=s.packetId+' / '+s.packetAgeMs+'ms';"
            "document.getElementById('absInfo').textContent=s.absOutPct+'%';"
            "}catch(e){}} setInterval(poll,1000); poll();</script>");

  html += F("</div></body></html>");
  return html;
}

static void handleRoot() {
  gServer.send(200, "text/html; charset=utf-8", buildPage());
}

static void handleStatusApi() {
  gServer.send(200, "application/json", buildStatusJson());
}

static void applyPostedSettings() {
  if (gServer.hasArg("ssid")) {
    gSettings.wifiSsid = gServer.arg("ssid");
  }
  if (gServer.hasArg("wifiPass")) {
    gSettings.wifiPassword = gServer.arg("wifiPass");
  }
  if (gServer.hasArg("ps5IP")) {
    gSettings.ps5IP = gServer.arg("ps5IP");
  }
  if (gServer.hasArg("absStrPct")) {
    gSettings.absStrengthPct = clampf(gServer.arg("absStrPct").toFloat(), 10.0f, 200.0f);
  }
  if (gServer.hasArg("absPulseHz")) {
    gSettings.absPulseHz = clampf(gServer.arg("absPulseHz").toFloat(), 1.0f, 30.0f);
  }
  if (gServer.hasArg("absBrakePct")) {
    gSettings.absBrakeTriggerPct = clampf(gServer.arg("absBrakePct").toFloat(), 10.0f, 100.0f);
  }
  if (gServer.hasArg("absFMin")) {
    gSettings.absFreqMin = clampByte(gServer.arg("absFMin").toInt(), 1, 60);
  }
  if (gServer.hasArg("absFMax")) {
    gSettings.absFreqMax = clampByte(gServer.arg("absFMax").toInt(), gSettings.absFreqMin, 80);
  }
  if (gServer.hasArg("absAMin")) {
    gSettings.absAmpMin = clampByte(gServer.arg("absAMin").toInt(), 1, 100);
  }
  if (gServer.hasArg("absAMax")) {
    gSettings.absAmpMax = clampByte(gServer.arg("absAMax").toInt(), gSettings.absAmpMin, 100);
  }
}

static void handleSave() {
  applyPostedSettings();
  if (!updatePs5Addr()) {
    gServer.send(400, "text/html; charset=utf-8", buildPage("PS5 IP 格式不正确。"));
    return;
  }

  persistSettings();
  WiFi.disconnect(false, false);
  gNextWifiAttemptAtMs = 0;
  ensureUdpState();
  gServer.send(200, "text/html; charset=utf-8", buildPage("配置已保存。ESP32 会自动重连 Wi‑Fi。"));
}

static void handleTestAbs() {
  applyPostedSettings();
  persistSettings();
  gRuntime.manualAbsTestUntilMs = millis() + 900;
  gServer.send(200, "text/html; charset=utf-8", buildPage("已触发 ABS 测试脉冲。"));
}

static void setupWebServer() {
  gServer.on("/", HTTP_GET, handleRoot);
  gServer.on("/api/status", HTTP_GET, handleStatusApi);
  gServer.on("/save", HTTP_POST, handleSave);
  gServer.on("/test-abs", HTTP_POST, handleTestAbs);
  gServer.onNotFound([]() {
    gServer.sendHeader("Location", "/");
    gServer.send(302, "text/plain", "");
  });
  gServer.begin();
}

static Telemetry parseTelemetry(const uint8_t *data, size_t length, const Settings &settings, bool *ok) {
  Telemetry t;
  *ok = false;
  if (length < 0x128) {
    return t;
  }

  t.packetID = loadLE32(data, 0x70);
  t.currentLap = loadLE16(data, 0x74);
  t.speedKph = loadFloat32(data, 0x4C) * 3.6f;
  t.throttlePct = static_cast<float>(data[0x91]) / 2.55f;
  t.brakePct = static_cast<float>(data[0x92]) / 2.55f;
  t.currentGear = data[0x90] & 0x0f;

  const uint16_t flags = loadLE16(data, 0x8E);
  t.flags = flags;
  t.inRace = (flags & (1 << 0)) != 0;
  t.isPaused = (flags & (1 << 1)) != 0;
  t.tcsFlag = (flags & (1 << 11)) != 0;

  const float tyreDiameterFL = loadFloat32(data, 0xB4);
  const float tyreDiameterFR = loadFloat32(data, 0xB8);
  const float tyreDiameterRL = loadFloat32(data, 0xBC);
  const float tyreDiameterRR = loadFloat32(data, 0xC0);

  const float wheelFL = fabsf(3.6f * tyreDiameterFL * loadFloat32(data, 0xA4));
  const float wheelFR = fabsf(3.6f * tyreDiameterFR * loadFloat32(data, 0xA8));
  const float wheelRL = fabsf(3.6f * tyreDiameterRL * loadFloat32(data, 0xAC));
  const float wheelRR = fabsf(3.6f * tyreDiameterRR * loadFloat32(data, 0xB0));

  float carSpeedRef = t.speedKph;
  if (carSpeedRef < 1.0f) {
    carSpeedRef = 1.0f;
  }

  const float flRatio = wheelFL / carSpeedRef;
  const float frRatio = wheelFR / carSpeedRef;
  const float rlRatio = wheelRL / carSpeedRef;
  const float rrRatio = wheelRR / carSpeedRef;
  t.frontSlipRatio = (flRatio + frRatio) * 0.5f;
  t.rearSlipRatio = (rlRatio + rrRatio) * 0.5f;
  t.frontBlockRatio = clamp01(1.0f - t.frontSlipRatio);
  t.rearSpinRatio = clamp01(t.rearSlipRatio - 1.0f);
  t.frontTractionLossRatio = maxf(0.0f, t.rearSlipRatio - t.frontSlipRatio);

  const float flBrakeSlip = clamp01(1.0f - flRatio);
  const float frBrakeSlip = clamp01(1.0f - frRatio);
  const float rlBrakeSlip = clamp01(1.0f - rlRatio);
  const float rrBrakeSlip = clamp01(1.0f - rrRatio);
  t.frontBrakeSlipAvg = (flBrakeSlip + frBrakeSlip) * 0.5f;
  t.frontBrakeSlipMax = maxf(flBrakeSlip, frBrakeSlip);
  t.rearBrakeSlipAvg = (rlBrakeSlip + rrBrakeSlip) * 0.5f;
  t.frontRearBrakeSlipDelta = maxf(0.0f, t.frontBrakeSlipAvg - t.rearBrakeSlipAvg);

  const float brakeTrigger = settings.absBrakeTriggerPct;
  const bool absEligible = t.inRace &&
                           !t.isPaused &&
                           t.speedKph >= 18.0f &&
                           t.throttlePct < 12.0f &&
                           t.brakePct > brakeTrigger &&
                           t.frontBrakeSlipMax >= 0.06f &&
                           (t.frontBrakeSlipAvg >= 0.03f || t.frontRearBrakeSlipDelta >= 0.012f);
  if (absEligible) {
    const float brakeRange = maxf(1.0f, 100.0f - brakeTrigger);
    const float absBrakeFactor = clamp01((t.brakePct - brakeTrigger) / brakeRange);
    const float absMaxFactor = clamp01((t.frontBrakeSlipMax - 0.04f) / 0.18f);
    const float absAvgFactor = clamp01((t.frontBrakeSlipAvg - 0.025f) / 0.16f);
    const float absDeltaFactor = clamp01((t.frontRearBrakeSlipDelta - 0.01f) / 0.12f);
    const float absSupportFactor = maxf(absAvgFactor, absDeltaFactor);
    const float absEvidence = clamp01((0.7f * absMaxFactor) + (0.3f * absSupportFactor));
    t.absRawPct = 100.0f * clamp01(absEvidence * (0.6f + (0.4f * absBrakeFactor)));
  }

  const bool tcEligible = t.inRace && !t.isPaused && t.tcsFlag && t.speedKph >= 5.0f;
  if (tcEligible) {
    t.tcRawPct = 100.0f;
  }

  *ok = true;
  return t;
}

static void updateEffect(EffectState *state, float rawPct, bool triggerOn, bool triggerOff, float riseRate, float fallRate,
                         float pulseHz, float pulseBase, float dt, uint64_t nowUs) {
  if (!state->latched && triggerOn) {
    state->latched = true;
  } else if (state->latched && triggerOff) {
    state->latched = false;
  }

  float target = 0.0f;
  if (state->latched) {
    target = rawPct;
  }

  float maxStep = fallRate * dt;
  if (target >= state->shapedPct) {
    maxStep = riseRate * dt;
  }
  state->shapedPct = moveTowards(state->shapedPct, target, maxStep);

  if (state->latched && state->shapedPct > 0.0f) {
    const float shapedNorm = clamp01(state->shapedPct / 100.0f);
    const float phase = static_cast<float>(2.0 * PI) * pulseHz * static_cast<float>(nowUs) / 1000000.0f;
    const float pulse = 0.5f + (0.5f * sinf(phase));
    const float dynamic = maxf(0.0f, 1.0f - pulseBase);
    state->outputPct = 100.0f * clamp01(shapedNorm * (pulseBase + (dynamic * pulse)));
  } else {
    state->outputPct = 0.0f;
  }
}

static void updateAbsGate(AbsGateState *state, const Telemetry &t, const Settings &settings, bool effectsEnabled, float dt) {
  const float brakeOff = maxf(0.0f, settings.absBrakeTriggerPct - 6.0f);

  const bool candidateOn = effectsEnabled &&
                           t.brakePct > settings.absBrakeTriggerPct &&
                           t.throttlePct < 12.0f &&
                           t.speedKph >= 18.0f &&
                           t.frontBrakeSlipMax >= 0.06f &&
                           (t.frontBrakeSlipAvg >= 0.03f || t.frontRearBrakeSlipDelta >= 0.012f) &&
                           t.absRawPct >= 6.0f;

  const bool candidateOff = !effectsEnabled ||
                            t.brakePct < brakeOff ||
                            t.speedKph < 8.0f ||
                            t.frontBrakeSlipMax < 0.025f ||
                            (t.frontBrakeSlipAvg < 0.015f && t.frontRearBrakeSlipDelta < 0.006f) ||
                            t.absRawPct <= 1.5f;

  state->onCandidateMs = candidateOn ? state->onCandidateMs + (dt * 1000.0f) : 0.0f;
  state->offCandidateMs = candidateOff ? state->offCandidateMs + (dt * 1000.0f) : 0.0f;

  if (!state->latched && state->onCandidateMs >= 20.0f) {
    state->latched = true;
    state->offCandidateMs = 0.0f;
  } else if (state->latched && state->offCandidateMs >= 20.0f) {
    state->latched = false;
    state->onCandidateMs = 0.0f;
  }
}

static void makeAbsCommand(float outputPct, const Settings &settings, uint8_t *state, uint8_t *frequency, uint8_t *amplitude) {
  const float scaledPct = clamp01((outputPct * (settings.absStrengthPct / 100.0f)) / 100.0f) * 100.0f;
  if (scaledPct < 6.0f) {
    *state = 0;
    *frequency = 0;
    *amplitude = 0;
    return;
  }

  const float outputNorm = clamp01(scaledPct / 100.0f);
  const float amplitudeCurve = outputNorm * outputNorm;
  *state = 1;
  *frequency = static_cast<uint8_t>(roundf(mapRangeClamped(scaledPct, 0.0f, 100.0f, settings.absFreqMin, settings.absFreqMax)));
  *amplitude = static_cast<uint8_t>(roundf(mapRangeClamped(amplitudeCurve, 0.0f, 1.0f, settings.absAmpMin, settings.absAmpMax)));
}

static void makeTCCommand(float outputPct, uint8_t *state, uint8_t *frequency, uint8_t *amplitude) {
  if (outputPct < 6.0f) {
    *state = 0;
    *frequency = 0;
    *amplitude = 0;
    return;
  }
  *state = 1;
  *frequency = static_cast<uint8_t>(roundf(mapRangeClamped(outputPct, 0.0f, 100.0f, 12.0f, 42.0f)));
  *amplitude = static_cast<uint8_t>(roundf(mapRangeClamped(outputPct, 0.0f, 100.0f, 24.0f, 100.0f)));
}

static uint32_t strongerCommandPacked(uint32_t a, uint32_t b) {
  const uint8_t aState = static_cast<uint8_t>(a & 0xff);
  const uint8_t bState = static_cast<uint8_t>(b & 0xff);
  if (aState == 0) {
    return b;
  }
  if (bState == 0) {
    return a;
  }
  return ((a >> 16) & 0xff) >= ((b >> 16) & 0xff) ? a : b;
}

static void sendHeartbeat() {
  if (!gUdpListening || WiFi.status() != WL_CONNECTED || !gPs5Addr) {
    return;
  }
  gUdp.beginPacket(gPs5Addr, gSettings.sendPort);
  gUdp.write(static_cast<uint8_t>('A'));
  gUdp.endPacket();
}

static void serviceUdp() {
  ensureUdpState();
  if (!gUdpListening || !gPs5Addr) {
    return;
  }

  uint8_t packet[512] = {};
  uint8_t decrypted[512] = {};
  int packetSize = gUdp.parsePacket();
  while (packetSize > 0) {
    if (packetSize > static_cast<int>(sizeof(packet))) {
      packetSize = sizeof(packet);
    }
    const int readSize = gUdp.read(packet, packetSize);
    if (readSize > 0 && decryptGT7Packet(packet, static_cast<size_t>(readSize), decrypted)) {
      bool ok = false;
      Telemetry parsed = parseTelemetry(decrypted, static_cast<size_t>(readSize), gSettings, &ok);
      if (ok) {
        gRuntime.latest = parsed;
        gRuntime.lastPacketAtMs = millis();
      }
    }
    packetSize = gUdp.parsePacket();
  }

  const uint32_t now = millis();
  if (gRuntime.lastHeartbeatAtMs == 0 || now - gRuntime.lastHeartbeatAtMs >= kHeartbeatIntervalMs) {
    sendHeartbeat();
    gRuntime.lastHeartbeatAtMs = now;
  }
}

static void updateEffectsAndOutputs() {
  const uint64_t nowUs = esp_timer_get_time();
  if (gRuntime.lastTickAtUs == 0) {
    gRuntime.lastTickAtUs = nowUs;
  }
  float dt = static_cast<float>(nowUs - gRuntime.lastTickAtUs) / 1000000.0f;
  gRuntime.lastTickAtUs = nowUs;
  dt = clampf(dt, 0.001f, 0.1f);

  Telemetry effectTelemetry = gRuntime.latest;
  const uint32_t nowMs = millis();
  const uint32_t packetAgeMs = gRuntime.lastPacketAtMs == 0 ? 999999U : (nowMs - gRuntime.lastPacketAtMs);
  if (packetAgeMs > kPacketTimeoutMs || WiFi.status() != WL_CONNECTED) {
    effectTelemetry = Telemetry{};
  }

  const bool effectsEnabled = effectTelemetry.inRace && !effectTelemetry.isPaused;
  updateAbsGate(&gRuntime.absGate, effectTelemetry, gSettings, effectsEnabled, dt);
  updateEffect(&gRuntime.absState, gRuntime.absGate.latched ? effectTelemetry.absRawPct : 0.0f, gRuntime.absGate.latched,
               !gRuntime.absGate.latched, 650.0f, 900.0f, gSettings.absPulseHz, 0.18f, dt, nowUs);
  updateEffect(&gRuntime.tcState, effectsEnabled ? effectTelemetry.tcRawPct : 0.0f,
               effectsEnabled && effectTelemetry.tcsFlag && effectTelemetry.speedKph >= 5.0f,
               !effectsEnabled || !effectTelemetry.tcsFlag || effectTelemetry.speedKph < 3.0f,
               500.0f, 220.0f, 16.0f, 0.35f, dt, nowUs);

  uint8_t absState = 0;
  uint8_t absFreq = 0;
  uint8_t absAmp = 0;
  uint8_t tcState = 0;
  uint8_t tcFreq = 0;
  uint8_t tcAmp = 0;

  if (timeReached(nowMs, gRuntime.manualAbsTestUntilMs)) {
    gRuntime.manualAbsTestUntilMs = 0;
  }

  if (gRuntime.manualAbsTestUntilMs > 0) {
    absState = 1;
    absFreq = gSettings.absFreqMax;
    absAmp = gSettings.absAmpMax;
  } else {
    makeAbsCommand(gRuntime.absState.outputPct, gSettings, &absState, &absFreq, &absAmp);
    makeTCCommand(gRuntime.tcState.outputPct, &tcState, &tcFreq, &tcAmp);
  }

  if (gSettings.disableABS) {
    absState = 0;
    absFreq = 0;
    absAmp = 0;
  }
  if (gSettings.disableTC) {
    tcState = 0;
    tcFreq = 0;
    tcAmp = 0;
  }

  if (gSettings.tcToAbsChannel && !gSettings.disableABS && !gSettings.disableTC) {
    const uint32_t merged = strongerCommandPacked(static_cast<uint32_t>(absState) | (static_cast<uint32_t>(absFreq) << 8) | (static_cast<uint32_t>(absAmp) << 16),
                                                  static_cast<uint32_t>(tcState) | (static_cast<uint32_t>(tcFreq) << 8) | (static_cast<uint32_t>(tcAmp) << 16));
    gHpr.setDesired(gSettings.absChannel,
                    static_cast<uint8_t>(merged & 0xff),
                    static_cast<uint8_t>((merged >> 8) & 0xff),
                    static_cast<uint8_t>((merged >> 16) & 0xff));
  } else {
    gHpr.setDesired(gSettings.absChannel, absState, absFreq, absAmp);
  }

  const uint8_t tcChannel = gSettings.tcToAbsChannel ? gSettings.absChannel : gSettings.tcChannel;
  if (!(gSettings.tcToAbsChannel && !gSettings.disableABS && !gSettings.disableTC)) {
    gHpr.setDesired(tcChannel, tcState, tcFreq, tcAmp);
  }

  if (gRuntime.lastStatusAtMs == 0 || nowMs - gRuntime.lastStatusAtMs >= kStatusIntervalMs) {
    Serial.printf("pkt=%lu speed=%.1f brake=%.1f throttle=%.1f absRaw=%.1f absOn=%d absOut=%.1f tcRaw=%.1f tcOut=%.1f hpr=%d age=%lums\n",
                  static_cast<unsigned long>(gRuntime.latest.packetID),
                  gRuntime.latest.speedKph,
                  gRuntime.latest.brakePct,
                  gRuntime.latest.throttlePct,
                  gRuntime.latest.absRawPct,
                  gRuntime.absGate.latched ? 1 : 0,
                  gRuntime.absState.outputPct,
                  gRuntime.latest.tcRawPct,
                  gRuntime.tcState.outputPct,
                  gHpr.connected() ? 1 : 0,
                  static_cast<unsigned long>(packetAgeMs));
    gRuntime.lastStatusAtMs = nowMs;
  }
}

static bool reportLooksLikeHpr(const uint8_t *reportDesc, uint16_t descLen) {
  if (reportDesc == nullptr || descLen == 0) {
    return false;
  }
  tuh_hid_report_info_t infos[8] = {};
  const uint8_t count = tuh_hid_parse_report_descriptor(infos, 8, reportDesc, descLen);
  for (uint8_t i = 0; i < count; ++i) {
    if (infos[i].usage_page == kDesktopUsagePage && infos[i].usage == kJoystickUsage) {
      return true;
    }
  }
  return false;
}

static void usbHostTask(void *arg) {
  (void)arg;
  if (!tuh_init(BOARD_TUH_RHPORT)) {
    Serial.println("TinyUSB host init failed");
    vTaskDelete(nullptr);
    return;
  }

  for (;;) {
    tuh_task_ext(10, false);
    gHpr.process();
  }
}

}  // namespace

extern "C" void tuh_mount_cb(uint8_t devAddr) {
  uint16_t vid = 0;
  uint16_t pid = 0;
  tuh_vid_pid_get(devAddr, &vid, &pid);
  Serial.printf("USB mounted: dev=%u vid=0x%04x pid=0x%04x\n", devAddr, vid, pid);
}

extern "C" void tuh_umount_cb(uint8_t devAddr) {
  Serial.printf("USB unmounted: dev=%u\n", devAddr);
  gHpr.detachDevice(devAddr);
}

extern "C" void tuh_hid_mount_cb(uint8_t devAddr, uint8_t instance, const uint8_t *reportDesc, uint16_t descLen) {
  uint16_t vid = 0;
  uint16_t pid = 0;
  if (!tuh_vid_pid_get(devAddr, &vid, &pid)) {
    return;
  }
  if (vid != gSettings.vendorID || pid != gSettings.productID) {
    return;
  }

  const bool prefer = reportLooksLikeHpr(reportDesc, descLen);
  Serial.printf("HID candidate: dev=%u idx=%u prefer=%d descLen=%u\n", devAddr, instance, prefer ? 1 : 0, descLen);
  gHpr.addCandidate(devAddr, instance, prefer);
}

extern "C" void tuh_hid_umount_cb(uint8_t devAddr, uint8_t instance) {
  gHpr.removeCandidate(devAddr, instance);
}

extern "C" void tuh_hid_set_report_complete_cb(uint8_t devAddr, uint8_t instance, uint8_t reportId, uint8_t reportType, uint16_t len) {
  gHpr.onSetReportComplete(devAddr, instance, reportId, reportType, len);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("GT7 HPR S3 booting...");

#ifdef USB_HOST_EN
  usbHostEnable(true);
  delay(50);
#endif
#ifdef DEV_VBUS_EN
  usbHostPower(USB_HOST_POWER_VBUS);
  delay(200);
#endif

  loadSettings();
  updatePs5Addr();

  const uint64_t mac = ESP.getEfuseMac();
  char suffix[7] = {};
  snprintf(suffix, sizeof(suffix), "%02X%02X%02X",
           static_cast<unsigned int>((mac >> 16) & 0xff),
           static_cast<unsigned int>((mac >> 8) & 0xff),
           static_cast<unsigned int>(mac & 0xff));
  gApSsid = String("GT7-HPR-") + suffix;
  gHostname = String("gt7-hpr-") + suffix;

  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(gHostname.c_str());
  WiFi.softAP(gApSsid.c_str());

  Serial.printf("AP: %s  IP: %s\n", gApSsid.c_str(), softApIP().c_str());
  connectWiFiIfNeeded();
  setupWebServer();

  xTaskCreatePinnedToCore(usbHostTask, "usb-host", 8192, nullptr, 2, nullptr, 0);
}

void loop() {
  gServer.handleClient();
  connectWiFiIfNeeded();
  serviceUdp();
  updateEffectsAndOutputs();
  delay(4);
}
