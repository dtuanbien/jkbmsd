// =========================================================================
// ESP32 #1: SENERGY 4KW (1 PV) RS485 + CHỈNH DÀN XẢ BMS + TỰ BẮT IP + WEB + OTA
// =========================================================================
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <time.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";
const char* DEFAULT_BMS_IP    = "";

const char* AP_SSID = "ESP32_SolarMain";
const char* AP_PASS = "12345678";

const uint16_t      UDP_DISCOVERY_PORT = 4210;
const long          NTP_GMT_OFFSET_SEC = 7L * 3600L;
const int           NTP_DST_OFFSET_SEC = 0;
const unsigned long POLL_MS            = 2500;
const unsigned long NTP_RETRY_MS       = 60000;
const unsigned long NTP_RESYNC_MS      = 6UL * 3600UL * 1000UL;

#define RS485_TX_PIN        26
#define RS485_DEFAULT_RX    27
#define RS485_BAUD          9600
#define SENERGY_ID          1
#define RS485_LOOPBACK_TEST 0

#define REG_CHARGE_VOLT_X10 0x0105
#define REG_CHARGE_AH       0x0106
#define REG_GRID_CHARGE_W   0x0109
#define REG_AC_CHARGE_EN    0x010A

HardwareSerial Serial485(1);
WebServer server(80);
Preferences prefs;
WiFiUDP udp;

static inline int minI(int a, int b) { return (a < b) ? a : b; }
static inline int maxI(int a, int b) { return (a > b) ? a : b; }
static inline int clampI(int v, int lo, int hi) { return maxI(lo, minI(hi, v)); }
static inline float minF(float a, float b) { return (a < b) ? a : b; }
static inline float maxF(float a, float b) { return (a > b) ? a : b; }
static inline float clampF(float v, float lo, float hi) { return maxF(lo, minF(hi, v)); }

static inline uint32_t regsToU32(uint16_t hi, uint16_t lo) {
  return ((uint32_t)hi << 16) | (uint32_t)lo;
}

static inline int32_t regsToS32(uint16_t hi, uint16_t lo) {
  return (int32_t)regsToU32(hi, lo);
}

String formatPowerKwOrW(float watts) {
  float absW = std::fabs(watts);
  char buf[16];
  if (absW < 1000.0f) {
    snprintf(buf, sizeof(buf), "%.0f W", absW);
    return String(buf);
  }
  snprintf(buf, sizeof(buf), "%.2f kW", absW / 1000.0f);
  return String(buf);
}

struct SystemState {
  float pvW = 0.0f, pvKwhToday = 0.0f;
  float gridW = 0.0f, gridV = 230.0f, gridA = 0.0f;
  float gridBuyKwhToday = 0.0f, gridSellKwhToday = 0.0f;
  float loadW = 0.0f, loadA = 0.0f, loadKwhToday = 0.0f;
  float invTempC = 35.0f;
  bool  acChargeEnabled = false;

  float batW = 0.0f, batV = 0.0f, batA = 0.0f;
  float batChgKwhToday = 0.0f, batDisKwhToday = 0.0f;
  bool  invertBatSign = true;
  int   soc = 0;
  float cellV[8] = {0};
  float cellDeltaMv = 0.0f, packTempC = 25.0f;
  bool  bmsConnected = false, bmsMosChgOn = true, bmsMosDisOn = true;
  bool  canTxOk = false;
  String canStateLabel = "ĐANG TÌM ESP32 #2", canLastErr = "NONE";
  uint32_t canTxCount = 0, canErrCount = 0, canTxErrCnt = 0, canRxErrCnt = 0;

  float batNominalAh = 280.0f, totalCapWh = 7168.0f, remainCapWh = 0.0f;
  float kwhPriceVnd = 2200.0f;

  float chargeVoltV = 28.0f;
  int   chargeAh = 70, gridChargeMaxW = 1000;

  bool  dis1Enabled = true;
  int   dis1StartHour = 7, dis1EndHour = 16, dis1PowerW = 0;

  bool  dis2Enabled = false;
  int   dis2StartHour = 18, dis2EndHour = 23, dis2PowerW = 1500;

  int   invDischargeMaxW = 2000;
  float invDischargeCutV = 24.0f;
  int   gridExportLimitW = 0;
  float bmsMaxChargeA = 100.0f, bmsMaxDischargeA = 100.0f;

  uint16_t rawRegs[16] = {0};
  uint16_t probeRegBase = 0x100A;
  int      probeCount   = 64;
  String   scanHits     = "Chưa dò thanh ghi";
  String   rawProbeHex  = "Chưa nhận được gói RX nào";
  uint32_t rs485TxCount = 0, rs485OkCount = 0;

  String wifiSsid = "", wifiPass = "";
  String bmsNodeIp = DEFAULT_BMS_IP;
  bool   autoIpLocked = false;
  bool   staConnected = false, ntpSynced = false;
  String activeIp = "";
  bool   rs485Connected = false;

  int      rs485RxPin      = RS485_DEFAULT_RX;
  bool     rxPullupEn      = true;
  uint32_t activeRs485Baud = RS485_BAUD;
  uint32_t activeRs485Cfg  = SERIAL_8N1;
  uint8_t  activeRs485Id   = SENERGY_ID;
  uint8_t  activeRs485Fc   = 0x04;
  int      lastRxBytes     = 0;
  String   rs485Diag       = "Đang chờ quét RS485";
  bool     pendingPushCfg  = false;
};

SystemState st;
volatile bool otaBusy = false;
unsigned long lastPoll = 0, lastEnergyTick = 0, lastWifiRetry = 0;
unsigned long lastNtpAttempt = 0, lastNtpSuccess = 0, lastUdpSeen = 0;
int rs485ScanStep = 0;
bool udpListening = false;

const char* uartCfgLabel(uint32_t cfg) {
  if (cfg == SERIAL_8E1) return "8E1";
  if (cfg == SERIAL_8O1) return "8O1";
  return "8N1";
}

bool hasValidSystemTime(struct tm* outTm = nullptr) {
  struct tm ti;
  if (!getLocalTime(&ti, 20)) return false;
  if ((ti.tm_year + 1900) < 2024) return false;
  if (outTm) *outTm = ti;
  return true;
}

void triggerNtpSync(unsigned long now, bool force = false) {
  if (WiFi.status() != WL_CONNECTED) { st.ntpSynced = false; return; }
  struct tm ti;
  if (hasValidSystemTime(&ti)) {
    st.ntpSynced = true;
    if (!force && (lastNtpSuccess == 0 || (now - lastNtpSuccess) < NTP_RESYNC_MS)) return;
  } else {
    st.ntpSynced = false;
  }
  if (!force && lastNtpAttempt != 0 && (now - lastNtpAttempt) < NTP_RETRY_MS) return;

  lastNtpAttempt = now;
  configTime(NTP_GMT_OFFSET_SEC, NTP_DST_OFFSET_SEC, "pool.ntp.org", "time.nist.gov", "vn.pool.ntp.org");
  if (hasValidSystemTime(&ti)) { st.ntpSynced = true; lastNtpSuccess = now; }
}

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh = st.batNominalAh * refV;
  st.remainCapWh = st.totalCapWh * ((float)clampI(st.soc, 0, 100) / 100.0f);
}

int getActiveDischargePowerW() {
  int capW = clampI(st.invDischargeMaxW, 0, 4000);
  int rawW = 0;
  struct tm timeinfo;
  if (!hasValidSystemTime(&timeinfo)) {
    if (st.dis1Enabled) rawW = st.dis1PowerW;
    else if (st.dis2Enabled) rawW = st.dis2PowerW;
    return minI(clampI(rawW, 0, 4000), capW);
  }
  int h = timeinfo.tm_hour;
  auto inWindow = [h](int startH, int endH) -> bool {
    startH = clampI(startH, 0, 23);
    endH   = clampI(endH, 0, 23);
    if (startH == endH) return true;
    if (startH < endH) return (h >= startH && h < endH);
    return (h >= startH || h < endH);
  };
  if (st.dis1Enabled && inWindow(st.dis1StartHour, st.dis1EndHour)) rawW = st.dis1PowerW;
  else if (st.dis2Enabled && inWindow(st.dis2StartHour, st.dis2EndHour)) rawW = st.dis2PowerW;
  return minI(clampI(rawW, 0, 4000), capW);
}

void ensureUdpDiscoveryStarted() {
  if (WiFi.status() != WL_CONNECTED) { udpListening = false; return; }
  if (!udpListening && udp.begin(UDP_DISCOVERY_PORT)) udpListening = true;
}

void listenUdpDiscovery(unsigned long now) {
  ensureUdpDiscoveryStarted();
  if (!udpListening) return;
  int pktSize = udp.parsePacket();
  while (pktSize > 0) {
    char buf[96];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      String msg(buf);
      msg.trim();
      if (msg.startsWith("BMS_NODE_IP:")) {
        String detectedIp = msg.substring(12);
        detectedIp.trim();
        if (detectedIp.length() >= 7) {
          st.bmsNodeIp = detectedIp;
          st.autoIpLocked = true;
          lastUdpSeen = now;
        }
      }
    }
    pktSize = udp.parsePacket();
  }
}

static float extractJsonFloat(const String& body, const char* key, float defVal) {
  String pat = "\"" + String(key) + "\":";
  int idx = body.indexOf(pat);
  if (idx < 0) return defVal;
  int start = idx + pat.length();
  int end = start;
  while (end < (int)body.length()) {
    char c = body[end];
    if ((c >= '0' && c <= '9') || c == '-' || c == '.') end++;
    else break;
  }
  if (end == start) return defVal;
  return body.substring(start, end).toFloat();
}

static int extractJsonInt(const String& body, const char* key, int defVal) {
  return (int)std::lround(extractJsonFloat(body, key, (float)defVal));
}

static String extractJsonStr(const String& body, const char* key, const String& defVal) {
  String pat = "\"" + String(key) + "\":\"";
  int idx = body.indexOf(pat);
  if (idx < 0) return defVal;
  int start = idx + pat.length();
  int end = body.indexOf("\"", start);
  if (end < 0) return defVal;
  return body.substring(start, end);
}

void pollBmsCanNode() {
  if (WiFi.status() != WL_CONNECTED || st.bmsNodeIp.length() == 0) {
    st.bmsConnected = false; st.canTxOk = false;
    st.canStateLabel = (WiFi.status() != WL_CONNECTED) ? "CHỜ WI-FI" : "ĐANG BẮT IP ESP32 #2";
    return;
  }
  HTTPClient http;
  http.setTimeout(800);
  String url = "http://" + st.bmsNodeIp + "/api/bms";
  if (!http.begin(url)) {
    st.bmsConnected = false; st.canTxOk = false; st.canStateLabel = "LỖI URL ESP32 #2"; return;
  }
  int code = http.GET();
  if (code == 200) {
    String payload = http.getString();
    st.bmsConnected = (extractJsonInt(payload, "bms_ok", 0) != 0);
    st.canTxOk      = (extractJsonInt(payload, "can_ok", 0) != 0);
    st.canStateLabel= extractJsonStr(payload, "can_state", st.canTxOk ? "ĐANG PHÁT PYLON" : "LỖI CAN");
    st.canLastErr   = extractJsonStr(payload, "can_err", "OK");
    st.canTxCount   = (uint32_t)maxI(0, extractJsonInt(payload, "can_tx", (int)st.canTxCount));
    st.canErrCount  = (uint32_t)maxI(0, extractJsonInt(payload, "can_err_cnt", (int)st.canErrCount));
    st.canTxErrCnt  = (uint32_t)maxI(0, extractJsonInt(payload, "tec", (int)st.canTxErrCnt));
    st.canRxErrCnt  = (uint32_t)maxI(0, extractJsonInt(payload, "rec", (int)st.canRxErrCnt));

    st.soc          = clampI(extractJsonInt(payload, "soc", st.soc), 0, 100);
    st.batV         = extractJsonFloat(payload, "bat_v", st.batV);
    st.batA         = extractJsonFloat(payload, "bat_a", st.batA);
    st.batW         = extractJsonFloat(payload, "bat_w", st.batV * st.batA);
