// ============================================================================
// ESP32 #1: SENERGY 4KW RS485 (2 NÚT GỘP CỤM: LƯU THANH GHI + DÒ RS485)
// ============================================================================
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
const unsigned long KWH_SAVE_MS        = 60000;
const unsigned long NTP_RETRY_MS       = 60000;
const unsigned long NTP_RESYNC_MS      = 6UL * 3600UL * 1000UL;

#define RS485_TX_PIN        26
#define RS485_DEFAULT_RX    27
#define RS485_BAUD          9600
#define SENERGY_ID          1
#define RS485_LOOPBACK_TEST 0

#define REG_METER_BASE      0x1300
#define REG_METER_COUNT     64

#define REG_CHARGE_VOLT_X10 0x0105
#define REG_CHARGE_AH       0x0106
#define REG_GRID_EXPORT_W   0x010A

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

  uint16_t pvRegAddr   = 0xFFFF;
  uint16_t gridRegAddr = 0xFFFF;
  uint16_t loadRegAddr = 0xFFFF;
  bool     gridSigned  = false;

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
  int   chargeAh = 70;

  bool  dis1Enabled = true;
  int   dis1StartHour = 7, dis1EndHour = 16, dis1PowerW = 0;

  bool  dis2Enabled = false;
  int   dis2StartHour = 16, dis2EndHour = 7, dis2PowerW = 1800;

  int   invDischargeMaxW = 2000;
  float invDischargeCutV = 24.0f;
  int   gridExportLimitW = 0;
  float bmsMaxChargeA = 100.0f, bmsMaxDischargeA = 80.0f;

  uint16_t rawRegs[16] = {0};
  uint16_t meterCache[REG_METER_COUNT] = {0};
  uint16_t meterPrev[REG_METER_COUNT]  = {0};
  bool     meterCacheValid[REG_METER_COUNT] = {false};
  bool     meterPrevValid[REG_METER_COUNT]  = {false};
  uint16_t probeRegBase = 0x1300;
  int      probeCount   = 64;
  String   scanHits     = "Chưa dò thanh ghi";
  String   rawProbeHex  = "Chưa nhận được gói RX nào";
  String   lastAsciiFrame = "";
  String   asciiDecodeInfo = "";
  uint32_t rs485TxCount = 0, rs485OkCount = 0, rs485ExCount = 0, rs485CrcErrCount = 0;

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
  uint8_t  activeRs485Fc   = 0x03;
  int      lastRxBytes     = 0;
  String   rs485Diag       = "Đang chờ quét RS485";
  String   lastActionMsg   = "Sẵn sàng";
  bool     pendingPushCfg  = false;
};

SystemState st;
volatile bool otaBusy = false;
unsigned long lastPoll = 0, lastEnergyTick = 0, lastKwhSave = 0, lastWifiRetry = 0;
unsigned long lastNtpAttempt = 0, lastNtpSuccess = 0, lastUdpSeen = 0;
int rs485ScanStep = 0;
int asciiProbeStep = 0;
int lastDayOfYear = -1;
bool udpListening = false;

uint16_t parseHexOrDecReg(const String& raw, uint16_t defVal = 0xFFFF) {
  String s = raw;
  s.trim();
  s.toLowerCase();
  if (s.length() == 0 || s == "auto" || s == "ffff" || s == "0xffff" || s == "-") return 0xFFFF;
  long v = strtol(s.c_str(), nullptr, 0);
  if (v < 0 || v > 0xFFFF) return defVal;
  return (uint16_t)v;
}

String fmtRegAddr(uint16_t addr) {
  if (addr == 0xFFFF) return "AUTO";
  char b[8];
  snprintf(b, sizeof(b), "0x%04X", addr);
  return String(b);
}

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

void saveKwhToFlash() {
  prefs.begin("hub1_cfg", false);
  prefs.putFloat("pv_kwh", st.pvKwhToday);
  prefs.putFloat("buy_kwh", st.gridBuyKwhToday);
  prefs.putFloat("sell_kwh", st.gridSellKwhToday);
  prefs.putFloat("load_kwh", st.loadKwhToday);
  prefs.putFloat("bchg_kwh", st.batChgKwhToday);
  prefs.putFloat("bdis_kwh", st.batDisKwhToday);
  prefs.end();
  lastKwhSave = millis();
}

void resetDailyKwhCounters() {
  st.pvKwhToday = 0.0f;
  st.gridBuyKwhToday = 0.0f;
  st.gridSellKwhToday = 0.0f;
  st.loadKwhToday = 0.0f;
  st.batChgKwhToday = 0.0f;
  st.batDisKwhToday = 0.0f;
  saveKwhToFlash();
}

void checkNewDayReset() {
  struct tm ti;
  if (!hasValidSystemTime(&ti)) return;
  if (lastDayOfYear != -1 && ti.tm_yday != lastDayOfYear) {
    resetDailyKwhCounters();
  }
  lastDayOfYear = ti.tm_yday;
}

void triggerNtpSync(unsigned long now, bool force = false) {
  if (WiFi.status() != WL_CONNECTED) { st.ntpSynced = false; return; }
  struct tm ti;
  if (hasValidSystemTime(&ti)) {
    st.ntpSynced = true;
    checkNewDayReset();
    if (!force && (lastNtpSuccess == 0 || (now - lastNtpSuccess) < NTP_RESYNC_MS)) return;
  } else {
    st.ntpSynced = false;
  }
  if (!force && lastNtpAttempt != 0 && (now - lastNtpAttempt) < NTP_RETRY_MS) return;

  lastNtpAttempt = now;
  configTime(NTP_GMT_OFFSET_SEC, NTP_DST_OFFSET_SEC, "pool.ntp.org", "time.nist.gov", "vn.pool.ntp.org");
  if (hasValidSystemTime(&ti)) { st.ntpSynced = true; lastNtpSuccess = now; checkNewDayReset(); }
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
  http.setTimeout(600);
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
    st.cellDeltaMv  = extractJsonFloat(payload, "delta_mv", st.cellDeltaMv);
    st.packTempC    = extractJsonFloat(payload, "temp_c", st.packTempC);
    st.bmsMosChgOn  = (extractJsonInt(payload, "mos_chg", 1) != 0);
    st.bmsMosDisOn  = (extractJsonInt(payload, "mos_dis", 1) != 0);

    for (int i = 0; i < 8; i++) {
      char cname[8];
      snprintf(cname, sizeof(cname), "c%d", i + 1);
      st.cellV[i] = extractJsonFloat(payload, cname, st.cellV[i]);
    }
    updateBatteryCapacityCalc();
  } else {
    st.bmsConnected = false; st.canTxOk = false;
    st.canStateLabel = "CHỜ ESP32 #2 (" + String(code) + ")";
  }
  http.end();
}

uint16_t modbusCRC(const uint8_t* p, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
  }
  return crc;
}

String formatHexShort(const uint8_t* p, size_t len, size_t maxShow = 48) {
  String s = "";
  size_t n = (len < maxShow) ? len : maxShow;
  for (size_t i = 0; i < n; i++) {
    char hb[4];
    snprintf(hb, sizeof(hb), "%02X", p[i]);
    s += hb;
    if (i + 1 < n) s += " ";
  }
  if (len > maxShow) s += " ...";
  return s;
}

uint16_t hexNibblesToU16(const String& s, int pos, int len) {
  if (pos < 0 || pos + len > (int)s.length()) return 0;
  char buf[12];
  int n = minI(len, 8);
  for (int i = 0; i < n; i++) buf[i] = s[pos + i];
  buf[n] = '\0';
  return (uint16_t)strtoul(buf, nullptr, 16);
}

bool tryParseAsciiFrame7E0D(const uint8_t* resp, size_t idx, String& outAscii) {
  for (size_t s = 0; s < idx; s++) {
    if (resp[s] == 0x7E) {
      for (size_t e = s + 2; e < idx; e++) {
        if (resp[e] == 0x0D) {
          outAscii = "";
          outAscii.reserve(e - s - 1);
          for (size_t k = s + 1; k < e; k++) {
            uint8_t b = resp[k];
            if (b >= 0x20 && b <= 0x7E) outAscii += (char)b;
          }
          if (outAscii.length() >= 14) {
            uint16_t ver  = hexNibblesToU16(outAscii, 0, 2);
            uint16_t adr  = hexNibblesToU16(outAscii, 2, 2);
            uint16_t cid1 = hexNibblesToU16(outAscii, 4, 2);
            uint16_t cid2 = hexNibblesToU16(outAscii, 6, 2);
            uint16_t lenF = hexNibblesToU16(outAscii, 8, 4);
            uint16_t lenId = lenF & 0x0FFF;

            char infoBuf[96];
            snprintf(infoBuf, sizeof(infoBuf), "Pylon ASCII VER:%02X ADR:%02X CID1:%02X CID2:%02X LEN:%u",
                     ver, adr, cid1, cid2, (unsigned)lenId);
            st.asciiDecodeInfo = String(infoBuf);

            if (lenId >= 16 && (int)outAscii.length() >= (12 + (int)lenId)) {
              String info = outAscii.substring(12, 12 + lenId);
              int words = minI(16, (int)info.length() / 4);
              for (int w = 0; w < words; w++) {
                st.rawRegs[w] = hexNibblesToU16(info, w * 4, 4);
              }
            } else if (lenId == 0) {
              st.asciiDecodeInfo += " (Gói rỗng)";
            }
            return true;
          }
        }
      }
    }
  }
  return false;
}

void initRs485Uart(uint32_t baud, uint32_t cfg = SERIAL_8N1) {
  st.activeRs485Baud = baud;
  st.activeRs485Cfg  = cfg;
  Serial485.end();
  delay(10);
  pinMode(st.rs485RxPin, st.rxPullupEn ? INPUT_PULLUP : INPUT);
  Serial485.setRxBufferSize(512);
  Serial485.begin(baud, cfg, st.rs485RxPin, RS485_TX_PIN);
  while (Serial485.available()) Serial485.read();
}

void setRs485Line(uint32_t baud, uint32_t cfg = SERIAL_8N1) {
  if (st.activeRs485Baud == baud && st.activeRs485Cfg == cfg) return;
  initRs485Uart(baud, cfg);
}

void sendModbusFrameAutoDir(const uint8_t* frame, size_t len) {
  while (Serial485.available()) Serial485.read();
  Serial485.write(frame, len);
  Serial485.flush();
  delayMicroseconds(1500);
}

bool sendPylonAsciiQuery(const char* asciiCmd) {
  st.rs485TxCount++;
  sendModbusFrameAutoDir((const uint8_t*)asciiCmd, strlen(asciiCmd));

  uint8_t resp[256];
  size_t idx = 0;
  unsigned long t0 = millis();
  unsigned long lastRx = t0;
  while (idx < sizeof(resp) && (millis() - t0) < 260) {
    while (Serial485.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial485.read();
      lastRx = millis();
    }
    if (idx > 0 && (millis() - lastRx) >= 35) break;
    yield();
  }

  st.lastRxBytes = (int)idx;
  if (idx == 0) return false;

  String ascFrame;
  if (tryParseAsciiFrame7E0D(resp, idx, ascFrame)) {
    st.lastAsciiFrame = ascFrame;
    st.rawProbeHex = "ASCII 7E..0D (" + String(idx) + "B): [" + ascFrame + "]";
    st.rs485Diag = "OK " + st.asciiDecodeInfo;
    st.rs485OkCount++;
    st.rs485Connected = true;
    return true;
  }
  return false;
}

void sendRawProbeFrame() {
  initRs485Uart(RS485_BAUD, st.activeRs485Cfg);
  int p0 = digitalRead(st.rs485RxPin);

  uint8_t frame[8] = {st.activeRs485Id, st.activeRs485Fc, 0x13, 0x00, 0x00, 0x10, 0x00, 0x00};
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF; frame[7] = crc >> 8;

  sendModbusFrameAutoDir(frame, 8);

  uint8_t resp[160]; size_t idx = 0;
  int lowCount = 0, highCount = 0;
  unsigned long t0 = millis();
  unsigned long lastRx = t0;
  while (idx < sizeof(resp) && (millis() - t0) < 260) {
    int lv = digitalRead(st.rs485RxPin);
    if (lv == 0) lowCount++; else highCount++;
    while (Serial485.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial485.read();
      lastRx = millis();
    }
    if (idx > 0 && (millis() - lastRx) >= 35) break;
    yield();
  }

  int p1 = digitalRead(st.rs485RxPin);
  st.lastRxBytes = (int)idx;

  if (idx == 0) {
    char txBuf[32];
    snprintf(txBuf, sizeof(txBuf), "%02X %02X 13 00 00 10", frame[0], frame[1]);
    st.rawProbeHex = String(RS485_BAUD) + uartCfgLabel(st.activeRs485Cfg) +
                     " TX:[" + String(txBuf) + "] -> RX: 0B | G" + String(st.rs485RxPin) + ":" +
                     String(p0) + "->" + String(p1) + " (L:" + String(lowCount) + "/H:" + String(highCount) + ")";
  } else {
    String asc;
    if (tryParseAsciiFrame7E0D(resp, idx, asc)) {
      st.lastAsciiFrame = asc;
      st.rawProbeHex = "ASCII 7E..0D (" + String(idx) + "B): [" + asc + "] | HEX: [" + formatHexShort(resp, idx, 32) + "]";
    } else {
      st.rawProbeHex = "RX(" + String(idx) + "B @ " + String(RS485_BAUD) + uartCfgLabel(st.activeRs485Cfg) +
                       "): [" + formatHexShort(resp, idx, 48) + "]";
    }
  }
}

bool readRegsOnceFc(uint8_t id, uint8_t fc, uint16_t reg, uint16_t count, uint16_t* out) {
  st.rs485TxCount++;

  uint8_t frame[8] = {
    id, fc,
    (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
    (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
    0, 0
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF; frame[7] = crc >> 8;

  sendModbusFrameAutoDir(frame, 8);

  size_t need = 5 + count * 2;
  if (need > 160) need = 160;
  uint8_t resp[160]; size_t idx = 0;
  unsigned long t0 = millis();
  unsigned long lastRx = t0;

  while (idx < sizeof(resp) && (millis() - t0) < 240) {
    while (Serial485.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial485.read();
      lastRx = millis();
    }
    if (idx >= need && (millis() - lastRx) >= 8) break;
    if (idx > 0 && (millis() - lastRx) >= 35) break;
    yield();
  }

  st.lastRxBytes = (int)idx;
  if (idx == 0) return false;

  String ascFrame;
  if (tryParseAsciiFrame7E0D(resp, idx, ascFrame)) {
    st.lastAsciiFrame = ascFrame;
    st.rawProbeHex = "ASCII 7E..0D (" + String(idx) + "B): [" + ascFrame + "]";
    st.rs485Diag = "OK " + st.asciiDecodeInfo;
    st.rs485OkCount++;
    st.rs485Connected = true;
    return false;
  }

  st.rawProbeHex = "RX(" + String(idx) + "B @ " + String(st.activeRs485Baud) + uartCfgLabel(st.activeRs485Cfg) +
                   "): [" + formatHexShort(resp, idx, 48) + "]";

#if RS485_LOOPBACK_TEST
  st.rs485Diag = "LOOPBACK RX(" + String(idx) + "B): [" + formatHexShort(resp, idx, 24) + "]";
  return false;
#endif

  int validOffset = -1;
  bool sawException = false;
  for (size_t off = 0; off + 5 <= idx; off++) {
    if (resp[off] == id) {
      if (resp[off + 1] == (fc | 0x80)) {
        uint16_t exCrc = ((uint16_t)resp[off + 4] << 8) | resp[off + 3];
        if (modbusCRC(&resp[off], 3) == exCrc) {
          sawException = true;
          st.rs485ExCount++;
          st.rs485Diag = "EX ID:" + String(resp[off]) + " FC:0x" + String(resp[off + 1], HEX) +
                         " Err:" + String(resp[off + 2]) + " [" + formatHexShort(&resp[off], 5) + "]";
          return false;
        }
      }
      if (resp[off + 1] == fc && resp[off + 2] == (count * 2) && (off + need) <= idx) {
        uint16_t rCrc = ((uint16_t)resp[off + need - 1] << 8) | resp[off + need - 2];
        if (modbusCRC(&resp[off], need - 2) == rCrc) {
          validOffset = (int)off;
          break;
        }
      }
    }
  }

  if (validOffset < 0) {
    if (!sawException) {
      st.rs485CrcErrCount++;
      st.rs485Diag = "Sai CRC/Khung (" + String(idx) + "B) [" + formatHexShort(resp, idx, 24) + "]";
    }
    return false;
  }

  const uint8_t* p = &resp[validOffset];
  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)p[3 + i * 2] << 8) | p[4 + i * 2];
  }
  return true;
}

bool readRegsOnce(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  if (readRegsOnceFc(id, st.activeRs485Fc, reg, count, out)) return true;
  if (!st.rs485Connected) {
    uint8_t altFc = (st.activeRs485Fc == 0x03) ? 0x04 : 0x03;
    if (readRegsOnceFc(id, altFc, reg, count, out)) {
      st.activeRs485Fc = altFc;
      return true;
    }
  }
  return false;
}

void cacheBlock(uint16_t startReg, const uint16_t* vals, int count) {
  for (int i = 0; i < count; i++) {
    uint16_t rAddr = (uint16_t)(startReg + i);
    if (rAddr >= REG_METER_BASE && rAddr < (REG_METER_BASE + REG_METER_COUNT)) {
      int k = (int)(rAddr - REG_METER_BASE);
      if (st.meterCacheValid[k]) {
        st.meterPrev[k] = st.meterCache[k];
        st.meterPrevValid[k] = true;
      }
      st.meterCache[k] = vals[i];
      st.meterCacheValid[k] = true;
    }
  }
}

void scanRegisterRange(uint16_t startReg, int totalRegs) {
  sendRawProbeFrame();
  if (st.lastAsciiFrame.length() > 0) {
    st.scanHits = "Khung Pylon ASCII 7E..0D: " + st.lastAsciiFrame;
    return;
  }
  totalRegs = clampI(totalRegs, 8, 64);
  const int chunk = 8;
  uint16_t buf[8] = {0};
  String hits = "";
  int hitCount = 0;

  for (int offset = 0; offset < totalRegs; offset += chunk) {
    server.handleClient();
    listenUdpDiscovery(millis());
    int n = minI(chunk, totalRegs - offset);
    uint16_t addr = (uint16_t)(startReg + offset);
    if (readRegsOnce(st.activeRs485Id, addr, (uint16_t)n, buf)) {
      cacheBlock(addr, buf, n);
      for (int i = 0; i < n; i++) {
        if (buf[i] != 0 && buf[i] != 0xFFFF) {
          char item[48];
          snprintf(item, sizeof(item), "0x%04X(%u)", (unsigned)(addr + i), (unsigned)buf[i]);
          if (hitCount > 0) hits += " | ";
          hits += item;
          hitCount++;
          if (hitCount >= 24) break;
        }
      }
    }
    if (hitCount >= 24) break;
    delay(50);
  }
  char hdr[32];
  snprintf(hdr, sizeof(hdr), "0x%04X..+%d: ", startReg, totalRegs);
  st.scanHits = (hitCount > 0) ? (String(hdr) + hits) : (String(hdr) + "Không có thanh ghi khác 0/FFFF");
}

bool stepScanSenergyRs485(uint16_t* out) {
  const uint8_t  ids[]   = {1, 2, 3};
  const uint16_t bases[] = {0x1300, 0x1310, 0x1320, 0x1330};
  const int nId = 3, nBase = 4;
  const int totalCombos = nId * nBase;

  setRs485Line(RS485_BAUD, SERIAL_8N1);

  server.handleClient();
  listenUdpDiscovery(millis());
  int idx = rs485ScanStep % totalCombos;
  rs485ScanStep = (rs485ScanStep + 1) % totalCombos;

  uint8_t id    = ids[idx / nBase];
  uint16_t base = bases[idx % nBase];

  uint16_t part[2] = {0};
  if (readRegsOnceFc(id, 0x03, base, 2, part)) {
    st.activeRs485Fc = 0x03; st.activeRs485Id = id; out[0] = part[0]; out[1] = part[1]; return true;
  }
  if (readRegsOnceFc(id, 0x04, base, 2, part)) {
    st.activeRs485Fc = 0x04; st.activeRs485Id = id; out[0] = part[0]; out[1] = part[1]; return true;
  }
  return false;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  uint8_t targetId = (st.rs485Connected) ? st.activeRs485Id : id;
  for (int attempt = 0; attempt < 2; attempt++) {
    uint8_t frame[8] = {
      targetId, 0x06,
      (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
      (uint8_t)(val >> 8), (uint8_t)(val & 0xFF),
      0, 0
    };
    uint16_t crc = modbusCRC(frame, 6);
    frame[6] = crc & 0xFF; frame[7] = crc >> 8;

    sendModbusFrameAutoDir(frame, 8);

    uint8_t resp[16]; size_t idx = 0; unsigned long t0 = millis();
    while (idx < sizeof(resp) && (millis() - t0) < 200) {
      if (Serial485.available()) resp[idx++] = Serial485.read();
    }
    for (size_t off = 0; off + 8 <= idx; off++) {
      if (resp[off] == targetId && resp[off + 1] == 0x06) {
        uint16_t rCrc = ((uint16_t)resp[off + 7] << 8) | resp[off + 6];
        if (modbusCRC(&resp[off], 6) == rCrc) return true;
      }
    }
    delay(20);
  }
  return false;
}

void updateEnergyCounters() {
  unsigned long now = millis();
  if (lastEnergyTick == 0) { lastEnergyTick = now; return; }
  float dtHours = (float)(now - lastEnergyTick) / 3600000.0f;
  lastEnergyTick = now;
  if (dtHours <= 0.0f || dtHours > 0.25f) return;

  if (st.pvW > 0.0f)   st.pvKwhToday += (st.pvW / 1000.0f) * dtHours;
  if (st.gridW > 0.0f) st.gridBuyKwhToday += (st.gridW / 1000.0f) * dtHours;
  if (st.gridW < 0.0f) st.gridSellKwhToday += (std::fabs(st.gridW) / 1000.0f) * dtHours;
  if (st.loadW > 0.0f) st.loadKwhToday += (st.loadW / 1000.0f) * dtHours;
  if (st.batW > 0.0f)  st.batChgKwhToday += (st.batW / 1000.0f) * dtHours;
  if (st.batW < 0.0f)  st.batDisKwhToday += (std::fabs(st.batW) / 1000.0f) * dtHours;
  if (st.gridV > 50.0f) { st.gridA = std::fabs(st.gridW) / st.gridV; st.loadA = st.loadW / st.gridV; }

  if (lastKwhSave == 0 || (now - lastKwhSave) >= KWH_SAVE_MS) {
    saveKwhToFlash();
  }
}

static inline bool isReasonablePowerW(float w) { return (std::fabs(w) <= 6000.0f); }

static bool readCachedU16(uint16_t regAddr, uint16_t& outVal) {
  if (regAddr == 0xFFFF) return false;
  if (regAddr < REG_METER_BASE || regAddr >= (REG_METER_BASE + REG_METER_COUNT)) return false;
  int idx = (int)(regAddr - REG_METER_BASE);
  if (!st.meterCacheValid[idx]) return false;
  outVal = st.meterCache[idx];
  return true;
}

static bool hasChangedRecently(uint16_t regAddr) {
  if (regAddr < REG_METER_BASE || regAddr >= (REG_METER_BASE + REG_METER_COUNT)) return false;
  int idx = (int)(regAddr - REG_METER_BASE);
  if (!st.meterCacheValid[idx] || !st.meterPrevValid[idx]) return false;
  return (st.meterCache[idx] != st.meterPrev[idx]);
}

static void applyMeterPowersFromCache() {
  uint16_t v = 0;

  if (st.pvRegAddr != 0xFFFF && readCachedU16(st.pvRegAddr, v)) {
    float pv = (float)v;
    st.pvW = (isReasonablePowerW(pv) && pv >= 0.0f) ? pv : 0.0f;
  } else {
    st.pvW = 0.0f;
  }

  if (st.gridRegAddr != 0xFFFF && readCachedU16(st.gridRegAddr, v)) {
    float gw = st.gridSigned ? (float)((int16_t)v) : (float)v;
    st.gridW = isReasonablePowerW(gw) ? gw : 0.0f;
  } else {
    float fallbackGridW = 0.0f;
    const uint16_t gridCandidates[] = {0x1327, 0x1333, 0x1337, 0x1335};
    for (uint16_t addr : gridCandidates) {
      if (readCachedU16(addr, v) && v <= 1500 && (hasChangedRecently(addr) || addr == 0x1327)) {
        fallbackGridW = (float)v;
        break;
      }
    }
    if (fallbackGridW == 0.0f) {
      for (uint16_t addr : gridCandidates) {
        if (readCachedU16(addr, v) && v > 0 && v <= 1500) {
          fallbackGridW = (float)v;
          break;
        }
      }
    }
    st.gridW = fallbackGridW;
  }

  uint16_t usedGridRaw = 0;
  bool hasGridRaw = (st.gridRegAddr != 0xFFFF) && readCachedU16(st.gridRegAddr, usedGridRaw);

  if (st.loadRegAddr != 0xFFFF && readCachedU16(st.loadRegAddr, v)) {
    float lw = (float)v;
    st.loadW = (isReasonablePowerW(lw) && lw >= 0.0f) ? lw : 0.0f;
  } else {
    float fallbackLoadW = 0.0f;
    const uint16_t loadCandidates[] = {0x1337, 0x1335, 0x1333, 0x1327, 0x130B};
    for (uint16_t addr : loadCandidates) {
      uint16_t candVal = 0;
      if (!readCachedU16(addr, candVal) || candVal < 10 || candVal > 2500) continue;
      if (hasGridRaw && candVal == usedGridRaw) continue;
      if (!hasGridRaw && (float)candVal == st.gridW) continue;
      if (hasChangedRecently(addr)) {
        fallbackLoadW = (float)candVal;
        break;
      }
    }
    if (fallbackLoadW == 0.0f) {
      for (uint16_t addr : loadCandidates) {
        uint16_t candVal = 0;
        if (!readCachedU16(addr, candVal) || candVal < 10 || candVal > 2500) continue;
        if (hasGridRaw && candVal == usedGridRaw) continue;
        if (!hasGridRaw && (float)candVal == st.gridW) continue;
        fallbackLoadW = (float)candVal;
        break;
      }
    }
    st.loadW = fallbackLoadW;
  }
}

void pollSenergy() {
  setRs485Line(RS485_BAUD, st.activeRs485Cfg);
  uint16_t pBuf[16] = {0};
  bool anyOk = false;

  if (readRegsOnce(st.activeRs485Id, st.probeRegBase, 16, pBuf)) {
    anyOk = true;
    for (int k = 0; k < 16; k++) st.rawRegs[k] = pBuf[k];
    cacheBlock(st.probeRegBase, pBuf, 16);
  }

  uint16_t midBuf[16] = {0};
  if (readRegsOnce(st.activeRs485Id, 0x1310, 16, midBuf)) {
    anyOk = true;
    cacheBlock(0x1310, midBuf, 16);
  }

  uint16_t extBuf[16] = {0};
  if (readRegsOnce(st.activeRs485Id, 0x1320, 16, extBuf)) {
    anyOk = true;
    cacheBlock(0x1320, extBuf, 16);
  }

  uint16_t hiBuf[16] = {0};
  if (readRegsOnce(st.activeRs485Id, 0x1330, 16, hiBuf)) {
    anyOk = true;
    cacheBlock(0x1330, hiBuf, 16);
  }

  if (!anyOk && !st.rs485Connected) {
    uint16_t scanPair[2] = {0};
    anyOk = stepScanSenergyRs485(scanPair);
  }

  if (!anyOk && !st.rs485Connected) {
    const char* asciiQueries[] = {
      "~20024642E00202FD34\r",
      "~20014642E00201FD35\r",
      "~2002464F0000FD99\r"
    };
    const char* q = asciiQueries[asciiProbeStep % 3];
    asciiProbeStep = (asciiProbeStep + 1) % 3;
    if (sendPylonAsciiQuery(q)) {
      updateEnergyCounters();
      return;
    }
  }

  if (!anyOk) {
    updateEnergyCounters();
    if (st.lastRxBytes == 0 && st.lastAsciiFrame.length() == 0) {
      st.rs485Connected = false;
      st.rs485Diag = "RX=0B trên GPIO " + String(st.rs485RxPin) + " (" + String(st.activeRs485Baud) + uartCfgLabel(st.activeRs485Cfg) + ")";
    }
    return;
  }

  bool wasDisconnected = !st.rs485Connected;
  st.rs485Connected = true;
  st.rs485OkCount++;

  applyMeterPowersFromCache();

  char hexBuf[12]; snprintf(hexBuf, sizeof(hexBuf), "0x%04X", st.probeRegBase);
  st.rs485Diag = "OK @" + String(hexBuf) + " (" + String(st.activeRs485Baud) + uartCfgLabel(st.activeRs485Cfg) +
                 ", ID=" + String(st.activeRs485Id) + ", FC=" + String(st.activeRs485Fc) +
                 ", EX=" + String(st.rs485ExCount) + ", CRC=" + String(st.rs485CrcErrCount) + ")";
  updateEnergyCounters();

  if (wasDisconnected && st.pendingPushCfg) {
    writeSingleReg(st.activeRs485Id, REG_CHARGE_VOLT_X10, (uint16_t)std::lround(clampF(st.chargeVoltV, 24.0f, 30.0f) * 10.0f));
    writeSingleReg(st.activeRs485Id, REG_CHARGE_AH, (uint16_t)clampI(st.chargeAh, 10, 100));
    writeSingleReg(st.activeRs485Id, REG_GRID_EXPORT_W, (uint16_t)clampI(st.gridExportLimitW, 0, 4000));
    writeSingleReg(st.activeRs485Id, 0x0118, (uint16_t)clampI(getActiveDischargePowerW(), 0, 4000));
    st.pendingPushCfg = false;
  }
}

void pushCfgToBmsNode() {
  if (WiFi.status() != WL_CONNECTED || st.bmsNodeIp.length() == 0) return;
  HTTPClient http;
  http.setTimeout(600);
  String url = "http://" + st.bmsNodeIp + "/api/cfg?chg_v=" + String(st.chargeVoltV, 1) +
               "&chg_ah=" + String(st.chargeAh) +
               "&cut_v=" + String(st.invDischargeCutV, 1) +
               "&ca=" + String(st.bmsMaxChargeA, 0) +
               "&da=" + String(st.bmsMaxDischargeA, 0) +
               "&inv=" + String(st.invertBatSign ? 1 : 0);
  if (http.begin(url)) { http.GET(); http.end(); }
}

void loadCfgFromFlash() {
  prefs.begin("hub1_cfg", true);
  st.wifiSsid       = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  st.wifiPass       = prefs.getString("pass", DEFAULT_WIFI_PASS);
  st.bmsNodeIp      = prefs.getString("bms_ip", DEFAULT_BMS_IP);
  st.rs485RxPin     = prefs.getInt("rx_pin", RS485_DEFAULT_RX);
  if (st.rs485RxPin != 27 && st.rs485RxPin != 16 && st.rs485RxPin != 18) st.rs485RxPin = RS485_DEFAULT_RX;
  st.rxPullupEn     = prefs.getBool("rx_pu", true);

  st.pvRegAddr      = prefs.getUShort("pv_reg", 0xFFFF);
  st.gridRegAddr    = prefs.getUShort("grid_reg", 0xFFFF);
  st.loadRegAddr    = prefs.getUShort("load_reg", 0xFFFF);
  st.gridSigned     = prefs.getBool("grid_sgn", false);

  st.chargeVoltV    = prefs.getFloat("chg_v", 28.0f);
  st.chargeAh       = clampI((int)prefs.getInt("chg_ah", 70), 10, 100);
  st.invertBatSign  = prefs.getBool("inv_sign", true);
  st.pvKwhToday     = prefs.getFloat("pv_kwh", 0.0f);
  st.gridBuyKwhToday= prefs.getFloat("buy_kwh", 0.0f);
  st.gridSellKwhToday=prefs.getFloat("sell_kwh", 0.0f);
  st.loadKwhToday   = prefs.getFloat("load_kwh", 0.0f);
  st.batChgKwhToday = prefs.getFloat("bchg_kwh", 0.0f);
  st.batDisKwhToday = prefs.getFloat("bdis_kwh", 0.0f);
  st.kwhPriceVnd    = clampF(prefs.getFloat("kwh_vnd", 2200.0f), 500.0f, 10000.0f);
  st.probeRegBase   = (uint16_t)prefs.getUShort("probe_reg", 0x1300);
  st.probeCount     = clampI((int)prefs.getInt("probe_cnt", 64), 8, 64);

  st.dis1Enabled    = prefs.getBool("d1_en", true);
  st.dis1StartHour  = clampI((int)prefs.getInt("d1_s", 7), 0, 23);
  st.dis1EndHour    = clampI((int)prefs.getInt("d1_e", 16), 0, 23);
  st.dis1PowerW     = clampI((int)prefs.getInt("d1_w", 0), 0, 4000);

  st.dis2Enabled    = prefs.getBool("d2_en", false);
  st.dis2StartHour  = clampI((int)prefs.getInt("d2_s", 16), 0, 23);
  st.dis2EndHour    = clampI((int)prefs.getInt("d2_e", 7), 0, 23);
  st.dis2PowerW     = clampI((int)prefs.getInt("d2_w", 1800), 0, 4000);

  st.invDischargeMaxW= clampI((int)prefs.getInt("dis_max_w", 2000), 0, 4000);
  st.invDischargeCutV= clampF(prefs.getFloat("dis_cut_v", 24.0f), 18.0f, 28.5f);
  st.gridExportLimitW= clampI((int)prefs.getInt("exp_w", 0), 0, 4000);
  st.bmsMaxChargeA   = clampF(prefs.getFloat("bms_ca", 100.0f), 0.0f, 200.0f);
  st.bmsMaxDischargeA= clampF(prefs.getFloat("bms_da", 80.0f), 0.0f, 200.0f);
  prefs.end();
}

void saveCfgToFlash() {
  prefs.begin("hub1_cfg", false);
  prefs.putString("bms_ip", st.bmsNodeIp);
  prefs.putInt("rx_pin", st.rs485RxPin);
  prefs.putBool("rx_pu", st.rxPullupEn);

  prefs.putUShort("pv_reg", st.pvRegAddr);
  prefs.putUShort("grid_reg", st.gridRegAddr);
  prefs.putUShort("load_reg", st.loadRegAddr);
  prefs.putBool("grid_sgn", st.gridSigned);

  prefs.putFloat("chg_v", st.chargeVoltV);
  prefs.putInt("chg_ah", st.chargeAh);
  prefs.putBool("inv_sign", st.invertBatSign);
  prefs.putFloat("kwh_vnd", st.kwhPriceVnd);
  prefs.putUShort("probe_reg", st.probeRegBase);
  prefs.putInt("probe_cnt", st.probeCount);

  prefs.putBool("d1_en", st.dis1Enabled);
  prefs.putInt("d1_s", st.dis1StartHour);
  prefs.putInt("d1_e", st.dis1EndHour);
  prefs.putInt("d1_w", st.dis1PowerW);

  prefs.putBool("d2_en", st.dis2Enabled);
  prefs.putInt("d2_s", st.dis2StartHour);
  prefs.putInt("d2_e", st.dis2EndHour);
  prefs.putInt("d2_w", st.dis2PowerW);

  prefs.putInt("dis_max_w", st.invDischargeMaxW);
  prefs.putFloat("dis_cut_v", st.invDischargeCutV);
  prefs.putInt("exp_w", st.gridExportLimitW);
  prefs.putFloat("bms_ca", st.bmsMaxChargeA);
  prefs.putFloat("bms_da", st.bmsMaxDischargeA);
  prefs.end();
}

void applyRegFormArgs() {
  if (server.hasArg("pv_reg"))   st.pvRegAddr   = parseHexOrDecReg(server.arg("pv_reg"), st.pvRegAddr);
  if (server.hasArg("grid_reg")) st.gridRegAddr = parseHexOrDecReg(server.arg("grid_reg"), st.gridRegAddr);
  if (server.hasArg("load_reg")) st.loadRegAddr = parseHexOrDecReg(server.arg("load_reg"), st.loadRegAddr);
  if (server.hasArg("grid_sgn")) st.gridSigned  = (server.arg("grid_sgn").toInt() != 0);

  if (server.hasArg("rx_pin")) {
    int p = server.arg("rx_pin").toInt();
    if (p == 27 || p == 16 || p == 18) st.rs485RxPin = p;
  }
  if (server.hasArg("rx_pu")) st.rxPullupEn = (server.arg("rx_pu").toInt() != 0);
  if (server.hasArg("scan_base")) {
    uint16_t sb = parseHexOrDecReg(server.arg("scan_base"), st.probeRegBase);
    if (sb != 0xFFFF) st.probeRegBase = sb;
  }
  if (server.hasArg("scan_cnt")) st.probeCount = clampI(server.arg("scan_cnt").toInt(), 8, 64);
}

void initWifiWithFallback() {
  loadCfgFromFlash();
  updateBatteryCapacityCalc();
  WiFi.persistent(false); WiFi.setSleep(false); WiFi.setAutoReconnect(true);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  st.activeIp = WiFi.softAPIP().toString();
  WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 5000) { server.handleClient(); delay(50); }
  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true; st.activeIp = WiFi.localIP().toString();
    ensureUdpDiscoveryStarted();
    triggerNtpSync(millis(), true);
  } else lastWifiRetry = millis();
}

void maintainWifiConnection(unsigned long now) {
  if (otaBusy) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (!st.staConnected) {
      st.staConnected = true; st.activeIp = WiFi.localIP().toString();
      ensureUdpDiscoveryStarted();
      triggerNtpSync(now, true);
    } else {
      ensureUdpDiscoveryStarted();
      triggerNtpSync(now, false);
    }
    return;
  }
  st.staConnected = false; st.ntpSynced = false; udpListening = false;
  st.activeIp = WiFi.softAPIP().toString();
  if (now - lastWifiRetry >= 15000) { lastWifiRetry = now; WiFi.disconnect(); WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str()); }
}

void sendMainPage() {
  int activeDisW = getActiveDischargePowerW();
  struct tm ti;
  char clockBuf[16] = "--:--:--";
  if (hasValidSystemTime(&ti)) snprintf(clockBuf, sizeof(clockBuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);

  char probeHex[8]; snprintf(probeHex, sizeof(probeHex), "0x%04X", st.probeRegBase);

  String cells = "";
  for (int i = 0; i < 8; i++) cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";

  String rawList = "";
  for (int i = 0; i < 16; i++) { rawList += "R" + String(i) + "=" + String(st.rawRegs[i]); if (i < 15) rawList += " | "; }

  String rs485Line = "RS485 (ID=" + String(st.activeRs485Id) + ", TX:" + String(RS485_TX_PIN) + "/RX:" +
    String(st.rs485RxPin) + (st.rxPullupEn ? "+PU" : "") + "): " + st.rs485Diag +
    " | Gửi: " + String(st.rs485TxCount) + " | OK: " + String(st.rs485OkCount);

  String bmsHostShow = (st.bmsNodeIp.length() > 0) ? st.bmsNodeIp : "Chưa nhận";
  String canBadgeTxt = "CAN Pylon (ESP32 #2 @ " + bmsHostShow + (st.autoIpLocked ? " [AutoIP]" : "") + "): " + st.canStateLabel +
    " | Mã: " + st.canLastErr + " | TX:" + String(st.canTxCount) + " | ERR:" + String(st.canErrCount) +
    " | TEC:" + String(st.canTxErrCnt) + " | REC:" + String(st.canRxErrCnt);

  String pvTopTxt = formatPowerKwOrW(st.pvW);
  String gridLabel = (st.gridW < -5.0f) ? "LƯỚI · BÁN" : ((st.gridW > 5.0f) ? "LƯỚI · MUA" : "LƯỚI · 0 W");
  String gridValTxt = formatPowerKwOrW(st.gridW);
  String loadValTxt = formatPowerKwOrW(st.loadW);
  String batPwrTxt = formatPowerKwOrW(st.batW);
  String batStateShort = (st.batW > 5.0f) ? ("PIN · SẠC " + batPwrTxt) : ((st.batW < -5.0f) ? ("PIN · XẢ " + batPwrTxt) : "PIN · 0 W");

  int litBars = clampI((st.soc + 9) / 10, 0, 10);
  String batBars = "";
  for (int b = 0; b < 10; b++) batBars += "<span class='bseg" + String(b < litBars ? " on" : "") + "'></span>";

  float estSavedVnd = maxF(0.0f, (st.pvKwhToday + st.gridSellKwhToday) * st.kwhPriceVnd);
  float estGridVnd  = maxF(0.0f, st.gridBuyKwhToday * st.kwhPriceVnd);

  int pvFlow   = (st.pvW > 15.0f) ? 1 : 0;
  int gridFlow = (st.gridW < -15.0f) ? -1 : ((st.gridW > 15.0f) ? 1 : 0);
  int loadFlow = (st.loadW > 15.0f) ? 1 : 0;
  int batFlow  = (st.batW > 15.0f) ? 1 : ((st.batW < -15.0f) ? -1 : 0);

  String html;
  html.reserve(24000);
  html += "<!doctype html><html lang='vi'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Senergy 4kW · Web Gộp</title><style>"
    "*{box-sizing:border-box}body{font-family:-apple-system,sans-serif;background:#070c17;color:#f1f5f9;margin:0;padding:12px 12px 72px 12px;max-width:680px;margin-inline:auto}"
    ".top{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px;flex-wrap:wrap}"
    ".clk{background:#111c33;border:1px solid #24365c;padding:6px 10px;border-radius:10px;font-size:12px;font-weight:700}"
    ".hero3d{background:radial-gradient(circle at 50% 42%,#15284c 0%,#0b1426 62%,#070c17 100%);border:1px solid #1e3154;border-radius:18px;padding:10px 8px 14px 8px;margin-bottom:12px}"
    ".hz-top{text-align:center}.hz-num{font-size:28px;font-weight:900;color:#fff}.hz-lbl{font-size:11px;font-weight:800;color:#fbbf24}"
    ".hero-mid{display:grid;grid-template-columns:84px 1fr 84px;align-items:center;gap:4px}"
    ".side-stat{text-align:center}.side-num{font-size:18px;font-weight:900;color:#fff}.side-sub{font-size:10px;font-weight:800;color:#94a3b8}"
    ".iso-svg{width:100%;height:auto;display:block}.bat-bot{text-align:center}.bat-pct{font-size:28px;font-weight:900;color:#fff}.bat-sub{font-size:11px;font-weight:800;color:#4ade80}"
    ".mini-tags{display:flex;justify-content:center;gap:6px;flex-wrap:wrap;margin-top:8px}"
    ".mtag{font-size:11px;font-weight:700;padding:3px 9px;border-radius:999px;background:#0d1b30;border:1px solid #23385e;color:#cbd5e1}"
    ".two-col{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}"
    ".card2,.en-panel,.bms-card,.box{background:#111827;border:1px solid #222f47;border-radius:14px;padding:12px;margin-bottom:12px}"
    ".c2-big{font-size:24px;font-weight:900;color:#fff;margin:8px 0}.c2-foot{font-size:12px;color:#cbd5e1}"
    ".bseg-row{display:grid;grid-template-columns:repeat(10,1fr);gap:3px;margin:8px 0}.bseg{height:10px;border-radius:3px;background:#1e293b}.bseg.on{background:#10b981}"
    ".en-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}"
    ".en-tile{background:#0b1220;border:1px solid #1e293b;border-radius:10px;padding:8px}.en-t-val{font-size:18px;font-weight:900;color:#fff;margin-top:3px}"
    ".money-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}.m-item{background:#0b1220;border:1px solid #1e293b;border-radius:10px;padding:8px;text-align:center}"
    ".cells{display:grid;grid-template-columns:repeat(4,1fr);gap:7px;margin-top:8px}.c{background:#0b1220;border:1px solid #1e293b;border-radius:10px;padding:6px;text-align:center;font-size:11px}.c b{display:block;color:#38bdf8;font-size:14px}"
    ".diag-box{background:#081426;border:1px solid #0284c7;border-radius:10px;padding:8px;margin:7px 0;font-size:12px;color:#7dd3fc;font-weight:700}"
    ".can-pill{background:#081f18;border:1px solid #16a34a;border-radius:10px;padding:8px;margin:7px 0;font-size:12px;color:#86efac;font-weight:700}"
    ".act-pill{background:#172554;border:1px solid #3b82f6;border-radius:10px;padding:7px 9px;margin:7px 0;font-size:12px;color:#bfdbfe;font-weight:700}"
    ".raw-box{background:#0b1220;border:1px dashed #33486e;border-radius:10px;padding:8px;margin-top:7px;font-family:monospace;font-size:11px;word-break:break-word}"
    ".row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;gap:8px;font-size:13px}"
    ".chk-lbl{display:inline-flex;align-items:center;gap:6px;cursor:pointer;font-weight:700}"
    "input[type='checkbox']{width:17px;height:17px;accent-color:#0284c7}"
    "input[type='number'],input[type='text'],select{width:126px;padding:6px 8px;border-radius:7px;border:1px solid #3b4d70;background:#0b1220;color:#fff}"
    ".btn-pair{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:10px}"
    "button.act,a.btn{display:block;text-align:center;text-decoration:none;padding:10px;border-radius:9px;border:0;background:#0284c7;color:#fff;font-weight:700;width:100%;cursor:pointer}"
    ".btn-pair button.act{margin-top:0}"
    "button.scan{background:#0d9488}button.rst{background:#b91c1c;margin-top:10px}a.sec{background:#334155;margin-top:8px}"
    ".bnav{position:fixed;left:0;right:0;bottom:0;background:#0c1322;border-top:1px solid #1e293b;display:grid;grid-template-columns:repeat(3,1fr);padding:7px 6px}"
    ".bnav a{text-align:center;text-decoration:none;color:#94a3b8;font-size:11px;font-weight:700}"
    "</style></head><body><div id='app-root'>";

  html += "<div class='top'><b>Senergy 4kW · Web Gộp</b><div class='clk'>● " + String(clockBuf) + " · " + st.activeIp + "</div></div>";

  html += "<div id='sec-3d' class='hero3d'><div class='hz-top'><div class='hz-num'>" + pvTopTxt + "</div><div class='hz-lbl'>PV (" + fmtRegAddr(st.pvRegAddr) + ")</div></div>"
    "<div class='hero-mid'><div class='side-stat'><div class='side-num'>" + gridValTxt + "</div><div class='side-sub'>" + gridLabel + " (" + fmtRegAddr(st.gridRegAddr) + ")</div></div>"
    "<svg class='iso-svg' viewBox='0 0 360 210' xmlns='http://www.w3.org/2000/svg'>"
    "<polygon points='180,46 332,120 180,194 28,120' fill='#0c182e' stroke='#264575' stroke-width='1.3'/>"
    "<polygon points='108,98 166,68 166,126 108,152' fill='#1e335c' stroke='#37517d'/>"
    "<polygon points='166,68 236,102 236,156 166,126' fill='#15233d' stroke='#2d4369'/>"
    "<polygon points='112,90 164,50 176,57 124,97' fill='#0ea5e9' stroke='#93c5fd'/>"
    "<rect x='152' y='99' width='24' height='22' rx='4' fill='#0f172a' stroke='#22c55e' stroke-width='1.6'/>"
    "<polygon points='242,116 284,96 284,148 242,168' fill='#16243d' stroke='#22c55e' stroke-width='1.3'/>"
    "<path id='pPv' d='M 148,72 L 164,86 L 164,99' fill='none' stroke='#f59e0b' stroke-width='2.2' stroke-dasharray='4 4'/>"
    "<path id='pGrid' d='M 45,120 L 106,144 L 152,118' fill='none' stroke='#38bdf8' stroke-width='2.2' stroke-dasharray='4 4'/>"
    "<path id='pBat' d='M 176,118 L 222,140 L 242,132' fill='none' stroke='#22c55e' stroke-width='2.4' stroke-dasharray='4 4'/>"
    "<path id='pLoad' d='M 214,128 L 288,162' fill='none' stroke='#fb923c' stroke-width='2' stroke-dasharray='4 4'/>"
    "<circle r='3.6' fill='#fbbf24' opacity='" + String(pvFlow ? "1" : "0.15") + "'><animateMotion dur='1.6s' repeatCount='indefinite' keyPoints='" + String(pvFlow ? "0;1" : "0;0") + "' keyTimes='0;1'><mpath href='#pPv'/></animateMotion></circle>"
    "<circle r='3.6' fill='#38bdf8' opacity='" + String(gridFlow != 0 ? "1" : "0.15") + "'><animateMotion dur='1.8s' repeatCount='indefinite' keyPoints='" + String(gridFlow < 0 ? "1;0" : "0;1") + "' keyTimes='0;1'><mpath href='#pGrid'/></animateMotion></circle>"
    "<circle r='3.8' fill='#4ade80' opacity='" + String(batFlow != 0 ? "1" : "0.15") + "'><animateMotion dur='1.7s' repeatCount='indefinite' keyPoints='" + String(batFlow < 0 ? "1;0" : "0;1") + "' keyTimes='0;1'><mpath href='#pBat'/></animateMotion></circle>"
    "<circle r='3.4' fill='#fb923c' opacity='" + String(loadFlow ? "1" : "0.15") + "'><animateMotion dur='1.5s' repeatCount='indefinite' keyPoints='" + String(loadFlow ? "0;1" : "0;0") + "' keyTimes='0;1'><mpath href='#pLoad'/></animateMotion></circle>"
    "</svg>"
    "<div class='side-stat'><div class='side-num'>" + loadValTxt + "</div><div class='side-sub'>LOAD (" + fmtRegAddr(st.loadRegAddr) + ")</div></div></div>"
    "<div class='bat-bot'><div class='bat-pct'>" + String(st.soc) + "%</div><div class='bat-sub'>" + batStateShort + "</div></div>"
    "<div class='mini-tags'>"
    "<span class='mtag'>" + String(st.rs485Connected ? "RS485 OK" : "RS485 CHỜ") + "</span>"
    "<span class='mtag'>" + String(st.bmsConnected ? "BMS OK" : "BMS CHỜ") + "</span>"
    "<span class='mtag'>CAN 500K: " + String(st.canTxOk ? "OK" : "ERR") + "</span>"
    "<span class='mtag'>Xả lịch: " + formatPowerKwOrW((float)activeDisW) + "</span>"
    "</div></div>";

  html += "<div id='sec-stat' class='two-col'>"
    "<div class='card2'><div><b>PV hôm nay</b></div><div class='c2-big'>" + String(st.pvKwhToday, 2) + " kWh</div><div class='c2-foot'>CS: " + pvTopTxt + "</div></div>"
    "<div class='card2'><div><b>Pin (8S 280Ah)</b></div><div class='c2-big'>" + batPwrTxt + "</div><div class='bseg-row'>" + batBars + "</div><div class='c2-foot'>" + String(st.soc) + "% · " + String(st.batV, 1) + "V · " + String(st.batA, 1) + "A</div></div></div>";

  html += "<div class='en-panel'><b>Năng lượng hôm nay</b> (" + String(st.remainCapWh / 1000.0f, 1) + " kWh còn · Lệch " + String(st.cellDeltaMv, 0) + " mV)"
    "<div class='en-grid'>"
    "<div class='en-tile'><small>PV</small><div class='en-t-val'>" + String(st.pvKwhToday, 2) + " kWh</div></div>"
    "<div class='en-tile'><small>Sạc pin</small><div class='en-t-val'>" + String(st.batChgKwhToday, 2) + " kWh</div></div>"
    "<div class='en-tile'><small>Xả pin</small><div class='en-t-val'>" + String(st.batDisKwhToday, 2) + " kWh</div></div>"
    "<div class='en-tile'><small>Mua lưới</small><div class='en-t-val'>" + String(st.gridBuyKwhToday, 2) + " kWh</div></div>"
    "<div class='en-tile'><small>Bán lưới</small><div class='en-t-val'>" + String(st.gridSellKwhToday, 2) + " kWh</div></div>"
    "<div class='en-tile'><small>Load</small><div class='en-t-val'>" + String(st.loadKwhToday, 2) + " kWh</div></div>"
    "</div><div class='money-grid'>"
    "<div class='m-item'><small>Tiết kiệm</small><b style='color:#4ade80'>" + String(estSavedVnd, 0) + " đ</b></div>"
    "<div class='m-item'><small>Mua lưới</small><b style='color:#f87171'>" + String(estGridVnd, 0) + " đ</b></div>"
    "</div>"
    "<form method='POST' action='/reset-kwh'><button class='act rst' type='submit'>Reset kWh hôm nay (lưu Flash)</button></form></div>";

  html += "<div id='sec-info' class='bms-card'><b>Chi tiết 8 Cell JK-BMS (từ ESP32 #2)</b><div class='cells'>" + cells + "</div></div>";

  html += "<div class='box'><b>Chẩn đoán RS485 & Gán thanh ghi (Lưu Flash)</b>"
    "<div class='diag-box'>" + rs485Line + "</div>"
    "<div class='can-pill'>" + canBadgeTxt + "</div>"
    "<div class='act-pill'>Trạng thái thao tác: " + st.lastActionMsg + "</div>"
    "<div class='raw-box'><b>Test TX/RX thô:</b><br>" + st.rawProbeHex +
    (st.lastAsciiFrame.length() > 0 ? ("<br><b>ASCII 7E..0D:</b> " + st.lastAsciiFrame + "<br><b>Giải mã:</b> " + st.asciiDecodeInfo) : "") + "</div>"
    "<div class='raw-box'><b>Raw " + String(probeHex) + ":</b><br>" + rawList + "</div>"
    "<div class='raw-box'><b>Kết quả dò:</b><br>" + st.scanHits + "</div>"
    "<form method='POST' action='/save-regs'>"
    "<div class='row'><span>Thanh ghi PV (Hex/AUTO)</span><input type='text' name='pv_reg' value='" + fmtRegAddr(st.pvRegAddr) + "'></div>"
    "<div class='row'><span>Thanh ghi Lưới (Hex/AUTO)</span><input type='text' name='grid_reg' value='" + fmtRegAddr(st.gridRegAddr) + "'></div>"
    "<div class='row'><span>Thanh ghi Load (Hex/AUTO)</span><input type='text' name='load_reg' value='" + fmtRegAddr(st.loadRegAddr) + "'></div>"
    "<div class='row'><span>Lưới có số âm (Bán lưới)</span><select name='grid_sgn'>"
    "<option value='0'" + String(!st.gridSigned ? " selected" : "") + ">Không (0..65535)</option>"
    "<option value='1'" + String(st.gridSigned ? " selected" : "") + ">Có (int16 âm/dương)</option>"
    "</select></div>"
    "<div class='row'><span>Chân RX test</span><select name='rx_pin'>"
    "<option value='27'" + String(st.rs485RxPin == 27 ? " selected" : "") + ">GPIO 27</option>"
    "<option value='16'" + String(st.rs485RxPin == 16 ? " selected" : "") + ">GPIO 16</option>"
    "<option value='18'" + String(st.rs485RxPin == 18 ? " selected" : "") + ">GPIO 18</option>"
    "</select></div>"
    "<div class='row'><span>Pull-up RX</span><select name='rx_pu'>"
    "<option value='1'" + String(st.rxPullupEn ? " selected" : "") + ">Bật (INPUT_PULLUP)</option>"
    "<option value='0'" + String(!st.rxPullupEn ? " selected" : "") + ">Tắt (INPUT)</option>"
    "</select></div>"
    "<div class='row'><span>Địa chỉ dò (Hex)</span><input type='text' name='scan_base' value='" + String(probeHex) + "'></div>"
    "<div class='row'><span>Số thanh ghi</span><input type='number' min='8' max='64' step='8' name='scan_cnt' value='" + String(st.probeCount) + "'></div>"
    "<div class='btn-pair'>"
    "<button class='act' type='submit'>Lưu thanh ghi</button>"
    "<button class='act scan' type='submit' formaction='/scan-only'>Dò RS485</button>"
    "</div></form>"
    "<a class='btn sec' href='/wifi'>Cài lại Wi-Fi</a></div>";

  html += "<form class='box' method='POST' action='/save'><b>Thiết lập dàn xả BMS & Pin (IP ESP32 #2 tự nhận)</b>"
    "<div class='row'><span>IP ESP32 #2 (Auto DHCP)</span><input type='text' name='bms_ip' value='" + st.bmsNodeIp + "' placeholder='Tự nhận'></div>"
    "<div class='row'><span>Áp sạc (V)</span><input type='number' step='0.1' name='chg_v' value='" + String(st.chargeVoltV, 1) + "'></div>"
    "<div class='row'><span>Ah sạc</span><input type='number' name='chg_ah' value='" + String(st.chargeAh) + "'></div>"
    "<div class='row'><span>Áp ngắt xả pin (V)</span><input type='number' step='0.1' min='18.0' max='28.5' name='dis_cut_v' value='" + String(st.invDischargeCutV, 1) + "'></div>"
    "<div class='row'><span>CS lưu trữ (W)</span><input type='number' min='0' max='4000' name='dis_max_w' value='" + String(st.invDischargeMaxW) + "'></div>"
    "<div class='row'><span>CS hòa lưới (W)</span><input type='number' min='0' max='4000' name='grid_exp_w' value='" + String(st.gridExportLimitW) + "'></div>"
    "<div class='row'><span>Dòng sạc/xả BMS (A)</span><div><input type='number' name='bms_ca' value='" + String(st.bmsMaxChargeA, 0) + "' style='width:72px'><input type='number' name='bms_da' value='" + String(st.bmsMaxDischargeA, 0) + "' style='width:72px'></div></div>"
    "<div class='row'><label class='chk-lbl'><input type='checkbox' name='d1_en' value='1'" + String(st.dis1Enabled ? " checked" : "") + "> Lịch xả 1 (s-e-W)</label><div><input type='number' name='d1_s' value='" + String(st.dis1StartHour) + "' style='width:48px'><input type='number' name='d1_e' value='" + String(st.dis1EndHour) + "' style='width:48px'><input type='number' name='d1_w' value='" + String(st.dis1PowerW) + "' style='width:68px'></div></div>"
    "<div class='row'><label class='chk-lbl'><input type='checkbox' name='d2_en' value='1'" + String(st.dis2Enabled ? " checked" : "") + "> Lịch xả 2 (s-e-W)</label><div><input type='number' name='d2_s' value='" + String(st.dis2StartHour) + "' style='width:48px'><input type='number' name='d2_e' value='" + String(st.dis2EndHour) + "' style='width:48px'><input type='number' name='d2_w' value='" + String(st.dis2PowerW) + "' style='width:68px'></div></div>"
    "<button class='act' type='submit'>Lưu & Đồng bộ dàn xả</button></form>";

  html += "<form class='box' method='POST' action='/update' enctype='multipart/form-data'><b>OTA ESP32 #1 (.bin)</b>"
    "<input type='file' name='update' accept='.bin' required style='width:100%;margin-top:6px'><button class='act' type='submit'>Nạp OTA</button></form>"
    "</div><nav class='bnav'><a href='#sec-3d'>Tổng quan</a><a href='#sec-stat'>Thống kê</a><a href='#sec-info'>8 Cell</a></nav>"
    "<script>(function(){var busy=false;setInterval(function(){if(busy)return;if(document.activeElement&&['INPUT','TEXTAREA','SELECT'].includes(document.activeElement.tagName))return;busy=true;fetch('/',{cache:'no-store'}).then(function(r){return r.text();}).then(function(t){var d=new DOMParser().parseFromString(t,'text/html');var nr=d.getElementById('app-root');var cr=document.getElementById('app-root');if(nr&&cr){cr.innerHTML=nr.innerHTML;}}).catch(function(){}).finally(function(){busy=false;});},3000);})();</script></body></html>";

  server.send(200, "text/html; charset=utf-8", html);
}

void setupWeb() {
  server.on("/", HTTP_GET, sendMainPage);

  // Nút 1: Lưu thanh ghi & cấu hình chân RX (không chặn quét dài)
  server.on("/save-regs", HTTP_POST, []() {
    applyRegFormArgs();
    saveCfgToFlash();
    initRs485Uart(RS485_BAUD, st.activeRs485Cfg);
    applyMeterPowersFromCache();
    st.lastActionMsg = "Đã lưu thanh ghi: PV=" + fmtRegAddr(st.pvRegAddr) +
                       ", Lưới=" + fmtRegAddr(st.gridRegAddr) +
                       ", Load=" + fmtRegAddr(st.loadRegAddr);
    server.sendHeader("Location", "/"); server.send(303);
  });

  // Nút 2: Chỉ dò RS485 theo dải đã chọn
  server.on("/scan-only", HTTP_POST, []() {
    applyRegFormArgs();
    saveCfgToFlash();
    initRs485Uart(RS485_BAUD, st.activeRs485Cfg);
    scanRegisterRange(st.probeRegBase, st.probeCount);
    applyMeterPowersFromCache();
    char b[12]; snprintf(b, sizeof(b), "0x%04X", st.probeRegBase);
    st.lastActionMsg = "Đã dò RS485 @" + String(b) + " (+" + String(st.probeCount) + " reg)";
    server.sendHeader("Location", "/"); server.send(303);
  });

  // Giữ tương thích nếu có gọi /scan-regs
  server.on("/scan-regs", HTTP_POST, []() {
    applyRegFormArgs();
    saveCfgToFlash();
    initRs485Uart(RS485_BAUD, st.activeRs485Cfg);
    scanRegisterRange(st.probeRegBase, st.probeCount);
    applyMeterPowersFromCache();
    server.sendHeader("Location", "/"); server.send(303);
  });

  server.on("/save", HTTP_POST, []() {
    if (server.hasArg("bms_ip")) {
      String ip = server.arg("bms_ip"); ip.trim();
      st.bmsNodeIp = ip;
      st.autoIpLocked = false;
    }
    if (server.hasArg("chg_v")) st.chargeVoltV = clampF(server.arg("chg_v").toFloat(), 24.0f, 30.0f);
    if (server.hasArg("chg_ah")) st.chargeAh = clampI(server.arg("chg_ah").toInt(), 10, 100);
    if (server.hasArg("dis_cut_v")) st.invDischargeCutV = clampF(server.arg("dis_cut_v").toFloat(), 18.0f, 28.5f);
    if (server.hasArg("dis_max_w")) st.invDischargeMaxW = clampI(server.arg("dis_max_w").toInt(), 0, 4000);
    if (server.hasArg("grid_exp_w")) st.gridExportLimitW = clampI(server.arg("grid_exp_w").toInt(), 0, 4000);

    st.dis1Enabled = server.hasArg("d1_en");
    if (server.hasArg("d1_s")) st.dis1StartHour = clampI(server.arg("d1_s").toInt(), 0, 23);
    if (server.hasArg("d1_e")) st.dis1EndHour = clampI(server.arg("d1_e").toInt(), 0, 23);
    if (server.hasArg("d1_w")) st.dis1PowerW = clampI(server.arg("d1_w").toInt(), 0, 4000);

    st.dis2Enabled = server.hasArg("d2_en");
    if (server.hasArg("d2_s")) st.dis2StartHour = clampI(server.arg("d2_s").toInt(), 0, 23);
    if (server.hasArg("d2_e")) st.dis2EndHour = clampI(server.arg("d2_e").toInt(), 0, 23);
    if (server.hasArg("d2_w")) st.dis2PowerW = clampI(server.arg("d2_w").toInt(), 0, 4000);

    if (server.hasArg("bms_ca")) st.bmsMaxChargeA = clampF(server.arg("bms_ca").toFloat(), 0.0f, 200.0f);
    if (server.hasArg("bms_da")) st.bmsMaxDischargeA = clampF(server.arg("bms_da").toFloat(), 0.0f, 200.0f);

    saveCfgToFlash();
    saveKwhToFlash();
    pushCfgToBmsNode();
    if (st.rs485Connected) {
      writeSingleReg(st.activeRs485Id, REG_CHARGE_VOLT_X10, (uint16_t)std::lround(clampF(st.chargeVoltV, 24.0f, 30.0f) * 10.0f));
      writeSingleReg(st.activeRs485Id, REG_CHARGE_AH, (uint16_t)clampI(st.chargeAh, 10, 100));
      writeSingleReg(st.activeRs485Id, REG_GRID_EXPORT_W, (uint16_t)clampI(st.gridExportLimitW, 0, 4000));
      writeSingleReg(st.activeRs485Id, 0x0118, (uint16_t)clampI(getActiveDischargePowerW(), 0, 4000));
    } else st.pendingPushCfg = true;

    st.lastActionMsg = "Đã lưu cấu hình dàn xả & pin";
    server.sendHeader("Location", "/"); server.send(303);
  });
  server.on("/reset-kwh", HTTP_POST, []() {
    resetDailyKwhCounters();
    st.lastActionMsg = "Đã reset kWh hôm nay";
    server.sendHeader("Location", "/"); server.send(303);
  });
  server.on("/wifi", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8",
      "<form method='POST' action='/wifi-save' style='font-family:sans-serif;padding:16px'>SSID:<input name='ssid' value='" + st.wifiSsid + "'><br>Pass:<input name='pass' value='" + st.wifiPass + "'><br><button type='submit'>Lưu & Khởi động lại</button></form>");
  });
  server.on("/wifi-save", HTTP_POST, []() {
    String s = server.arg("ssid"); s.trim();
    if (s.length() > 0) {
      saveKwhToFlash();
      prefs.begin("hub1_cfg", false); prefs.putString("ssid", s); prefs.putString("pass", server.arg("pass")); prefs.end();
      server.send(200, "text/plain", "OK, restarting..."); delay(800); ESP.restart();
    } else server.send(400, "text/plain", "SSID empty");
  });
  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError() && Update.isFinished(); otaBusy = false;
    server.send(200, "text/plain", ok ? "OTA OK" : String(Update.errorString()));
    if (ok) { delay(800); ESP.restart(); }
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) { otaBusy = true; saveKwhToFlash(); Update.abort(); if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaBusy = false; }
    else if (up.status == UPLOAD_FILE_WRITE) { if (Update.isRunning()) Update.write(up.buf, up.currentSize); }
    else if (up.status == UPLOAD_FILE_END) { if (Update.isRunning()) Update.end(true); otaBusy = false; }
    else if (up.status == UPLOAD_FILE_ABORTED) { Update.abort(); otaBusy = false; }
  });
  server.begin();
}

void setup() {
  Serial.begin(115200);
  initWifiWithFallback();
  setupWeb();
  initRs485Uart(RS485_BAUD, SERIAL_8N1);
  st.pendingPushCfg = true;
}

void loop() {
  server.handleClient();
  unsigned long now = millis();
  maintainWifiConnection(now);
  listenUdpDiscovery(now);
  if (otaBusy) { delay(1); return; }
  if (now - lastPoll >= POLL_MS) {
    lastPoll = now;
    pollSenergy();
    pollBmsCanNode();
    st.staConnected = (WiFi.status() == WL_CONNECTED);
    st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
    triggerNtpSync(now, false);
  }
}
