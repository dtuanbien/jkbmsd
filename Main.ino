#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <math.h>

// ===== CẤU HÌNH MẶC ĐỊNH =====
static const char* DEFAULT_SSID = "TUAN BIEN";
static const char* DEFAULT_PASS = "76767676";

static const char* AP_SSID = "Senergy_Setup";
static const char* AP_PASS = "12345678";

static const IPAddress STATIC_IP(192, 168, 1, 68);
static const IPAddress STATIC_GW(192, 168, 1, 2);
static const IPAddress STATIC_SN(255, 255, 255, 0);
static const IPAddress STATIC_DNS(8, 8, 8, 8);

static const int RS485_TX_PIN = 26;
static const int RS485_RX_PIN = 27;
static const uint32_t RS485_BAUD = 9600;
static const uint8_t INV_SLAVE_ID = 1;

static const char* DEFAULT_BMS_IP = "192.168.1.2";

Preferences prefs;
WebServer server(80);
HardwareSerial RS485(2);

String wifiSsid = "";
String wifiPass = "";
String bmsIp = DEFAULT_BMS_IP;

String pvRegStr = "AUTO";
String gridRegStr = "AUTO";
String loadRegStr = "AUTO";

int pwrScaleMode = 0;        // 0: AUTO, 1: x1 W, 2: x0.1 W
int gridSignedMode = 0;      // 0: 0..65535, 1: signed 16-bit
int rxPullupMode = 1;        // 1: INPUT_PULLUP, 0: INPUT
uint16_t scanStartAddr = 0x1300;
uint16_t scanCount = 64;

float chargeVolt = 28.0f;
int chargeAh = 70;
float cutOffVolt = 24.0f;
int schedDayW = 0;
int schedNightW = 1700;
int activeSchedW = 0;

float pvTodayKwh = 1.68f;
float chgTodayKwh = 4.00f;
float disTodayKwh = 1.15f;
float buyTodayKwh = 0.84f;
float sellTodayKwh = 0.00f;
float loadTodayKwh = 1.56f;

static const uint16_t CACHE_SIZE = 128;
uint16_t regCache[CACHE_SIZE];
bool regValid[CACHE_SIZE];
uint16_t cacheBaseAddr = 0x1300;

String opStatus = "Sẵn sàng";
String scanSummary = "Chưa dò thanh ghi";
String rawHexDump = "";
String rawRegDump = "";
bool apFallbackActive = false;

uint32_t txCount = 0;
uint32_t okCount = 0;
uint32_t exCount = 0;
uint32_t crcErrCount = 0;
bool rs485Ok = false;

bool bmsOk = false;
float packSoc = 56.0f;
float packVolt = 27.0f;
float packCurr = 0.0f;
float packPowerKw = 0.0f;
float maxDeltaMv = 6.0f;
float cellVolts[8] = {3.38f, 3.38f, 3.38f, 3.38f, 3.38f, 3.37f, 3.37f, 3.37f};
String canStatusText = "CAN 500K: OK";

int pvW = 0;
int gridW = 0;
int loadW = 0;
bool gridIsExport = false;

uint16_t modbusCRC(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

uint16_t parseHexOrDec(const String& s, bool* okOut = nullptr) {
  String t = s;
  t.trim();
  t.toUpperCase();
  if (t.length() == 0 || t == "AUTO") {
    if (okOut) *okOut = false;
    return 0;
  }
  uint32_t val = 0;
  if (t.startsWith("0X")) {
    val = strtoul(t.c_str() + 2, nullptr, 16);
  } else {
    bool hasHex = false;
    for (size_t i = 0; i < t.length(); i++) {
      char c = t[i];
      if ((c >= 'A' && c <= 'F')) hasHex = true;
    }
    val = hasHex ? strtoul(t.c_str(), nullptr, 16) : strtoul(t.c_str(), nullptr, 10);
  }
  if (okOut) *okOut = true;
  return (uint16_t)(val & 0xFFFF);
}

String fmtHex4(uint16_t v) {
  char buf[8];
  snprintf(buf, sizeof(buf), "0x%04X", v);
  return String(buf);
}

bool readModbusBlock(uint16_t startReg, uint16_t count, uint16_t* outRegs, String* errReason = nullptr) {
  if (count == 0 || count > 64) {
    if (errReason) *errReason = "Count invalid";
    return false;
  }
  while (RS485.available()) RS485.read();

  uint8_t req[8];
  req[0] = INV_SLAVE_ID;
  req[1] = 0x03;
  req[2] = (uint8_t)(startReg >> 8);
  req[3] = (uint8_t)(startReg & 0xFF);
  req[4] = (uint8_t)(count >> 8);
  req[5] = (uint8_t)(count & 0xFF);
  uint16_t crc = modbusCRC(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)(crc >> 8);

  RS485.write(req, 8);
  RS485.flush();
  txCount++;

  size_t expectedLen = 5 + (size_t)count * 2;
  uint8_t resp[260];
  size_t got = 0;
  uint32_t startMs = millis();

  while (millis() - startMs < 450) {
    while (RS485.available() && got < sizeof(resp)) {
      resp[got++] = (uint8_t)RS485.read();
    }
    if (got >= 5 && resp[1] == 0x83) {
      exCount++;
      if (errReason) *errReason = "EX=0x83";
      return false;
    }
    if (got >= expectedLen) break;
    delay(2);
  }

  if (got == 0) {
    if (errReason) *errReason = "Timeout";
    return false;
  }

  String hexStr = "[";
  for (size_t i = 0; i < got; i++) {
    char b[5];
    snprintf(b, sizeof(b), "%02X%s", resp[i], (i + 1 < got) ? " " : "");
    hexStr += b;
  }
  hexStr += "]";
  rawHexDump = "RX(" + String(got) + "B @ 96008N1): " + hexStr;

  if (got < expectedLen) {
    if (errReason) *errReason = "Short frame";
    return false;
  }

  uint16_t recvCrc = (uint16_t)resp[expectedLen - 2] | ((uint16_t)resp[expectedLen - 1] << 8);
  uint16_t calcCrc = modbusCRC(resp, expectedLen - 2);
  if (recvCrc != calcCrc) {
    crcErrCount++;
    if (errReason) *errReason = "CRC error";
    return false;
  }

  if (resp[0] != INV_SLAVE_ID || resp[1] != 0x03 || resp[2] != (uint8_t)(count * 2)) {
    if (errReason) *errReason = "Header mismatch";
    return false;
  }

  for (uint16_t i = 0; i < count; i++) {
    outRegs[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }
  okCount++;
  rs485Ok = true;
  return true;
}

void storeToCache(uint16_t startReg, uint16_t count, const uint16_t* vals) {
  cacheBaseAddr = startReg;
  for (uint16_t i = 0; i < CACHE_SIZE; i++) {
    regValid[i] = false;
    regCache[i] = 0;
  }
  for (uint16_t i = 0; i < count && i < CACHE_SIZE; i++) {
    regCache[i] = vals[i];
    regValid[i] = true;
  }
}

bool getCachedReg(uint16_t addr, uint16_t* outVal) {
  if (addr < cacheBaseAddr) return false;
  uint16_t idx = addr - cacheBaseAddr;
  if (idx >= CACHE_SIZE || !regValid[idx]) return false;
  *outVal = regCache[idx];
  return true;
}

int scalePowerValue(uint16_t raw, bool signed16, bool isGrid) {
  int32_t v = signed16 ? (int16_t)raw : (int32_t)raw;
  if (isGrid && v < 0) {
    gridIsExport = true;
    v = -v;
  } else if (v < 0) {
    v = -v;
  }
  if (pwrScaleMode == 2) {
    v = (v + 5) / 10;
  } else if (pwrScaleMode == 0 && v > 5000) {
    v = (v + 5) / 10;
  }
  if (v > 12000) v = 0;
  return (int)v;
}

void computePowersFromCache() {
  gridIsExport = false;
  uint16_t rawVal = 0;

  bool pvOk = false;
  uint16_t pvAddr = parseHexOrDec(pvRegStr, &pvOk);
  if (pvOk) {
    if (getCachedReg(pvAddr, &rawVal)) pvW = scalePowerValue(rawVal, false, false);
  } else {
    int foundPv = 0;
    const uint16_t pvScan[] = {0x1327, 0x1307, 0x1309, 0x1311};
    for (size_t i = 0; i < 4; i++) {
      if (getCachedReg(pvScan[i], &rawVal) && rawVal > 0 && rawVal <= 45000) {
        foundPv = scalePowerValue(rawVal, false, false);
        break;
      }
    }
    pvW = foundPv;
  }

  bool gridOk = false;
  uint16_t gridAddr = parseHexOrDec(gridRegStr, &gridOk);
  if (gridOk) {
    if (getCachedReg(gridAddr, &rawVal)) gridW = scalePowerValue(rawVal, gridSignedMode == 1, true);
  } else if (getCachedReg(0x1333, &rawVal)) {
    gridW = scalePowerValue(rawVal, gridSignedMode == 1, true);
  }

  bool loadOk = false;
  uint16_t loadAddr = parseHexOrDec(loadRegStr, &loadOk);
  if (loadOk) {
    if (getCachedReg(loadAddr, &rawVal)) loadW = scalePowerValue(rawVal, false, false);
  } else if (getCachedReg(0x1337, &rawVal)) {
    loadW = scalePowerValue(rawVal, false, false);
  }
}

void runScan(uint16_t startReg, uint16_t count) {
  if (count < 1) count = 1;
  if (count > 64) count = 64;
  scanStartAddr = startReg;
  scanCount = count;

  uint16_t buf[64] = {0};
  String reason = "";
  if (!readModbusBlock(startReg, count, buf, &reason)) {
    opStatus = "Dò RS485 lỗi (" + reason + ") @ " + fmtHex4(startReg);
    return;
  }

  storeToCache(startReg, count, buf);
  computePowersFromCache();

  rawRegDump = "";
  for (uint16_t i = 0; i < count && i < 16; i++) {
    rawRegDump += "R" + String(i) + "=" + String(buf[i]);
    if (i + 1 < count && i + 1 < 16) rawRegDump += " | ";
  }

  String listStr = fmtHex4(startReg) + "..+" + String(count) + ": ";
  int nonZero = 0;
  for (uint16_t i = 0; i < count; i++) {
    if (buf[i] != 0) {
      if (nonZero > 0) listStr += " | ";
      listStr += fmtHex4((uint16_t)(startReg + i)) + "(" + String(buf[i]) + ")";
      nonZero++;
    }
  }
  if (nonZero == 0) listStr += "Tất cả bằng 0";
  scanSummary = listStr;
  opStatus = "Đã dò RS485 @" + fmtHex4(startReg) + " (+" + String(count) + " reg)";
}

void fetchBmsStatus() {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.setTimeout(600);
  if (!http.begin("http://" + bmsIp + "/status")) return;
  if (http.GET() == 200) {
    StaticJsonDocument<768> doc;
    if (deserializeJson(doc, http.getString()) == DeserializationError::Ok) {
      bmsOk = true;
      packSoc = doc["soc"] | packSoc;
      packVolt = doc["volt"] | packVolt;
      packCurr = doc["curr"] | packCurr;
      packPowerKw = (packVolt * packCurr) / 1000.0f;
      maxDeltaMv = doc["delta_mv"] | maxDeltaMv;
      canStatusText = String((const char*)(doc["can"] | "CAN 500K: OK"));
      if (doc["cells"].is<JsonArray>()) {
        JsonArray arr = doc["cells"].as<JsonArray>();
        for (size_t i = 0; i < 8 && i < arr.size(); i++) {
          cellVolts[i] = arr[i] | cellVolts[i];
        }
      }
      http.end();
      return;
    }
  }
  bmsOk = false;
  http.end();
}

void setupNetwork() {
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.config(STATIC_IP, STATIC_GW, STATIC_SN, STATIC_DNS);

  if (wifiSsid.length() > 0 && wifiSsid != "YOUR_WIFI_SSID") {
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(250);
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS);
    apFallbackActive = true;
    opStatus = "AP dự phòng: " + String(AP_SSID) + " (192.168.4.1)";
  } else {
    apFallbackActive = false;
    opStatus = "Wi-Fi OK @ " + WiFi.localIP().toString();
  }
}

void checkReconnectWifi() {
  if (wifiSsid.length() == 0 || wifiSsid == "YOUR_WIFI_SSID") return;
  if (WiFi.status() == WL_CONNECTED) {
    if (apFallbackActive) {
      WiFi.mode(WIFI_STA);
      WiFi.config(STATIC_IP, STATIC_GW, STATIC_SN, STATIC_DNS);
      apFallbackActive = false;
    }
    return;
  }
  static uint32_t lastRetry = 0;
  if (millis() - lastRetry >= 10000) {
    lastRetry = millis();
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS);
    apFallbackActive = true;
    WiFi.config(STATIC_IP, STATIC_GW, STATIC_SN, STATIC_DNS);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  }
}

void loadPrefs() {
  prefs.begin("senergy_web", true);
  wifiSsid = prefs.getString("ssid", DEFAULT_SSID);
  wifiPass = prefs.getString("pass", DEFAULT_PASS);
  bmsIp = prefs.getString("bms_ip", DEFAULT_BMS_IP);
  pvRegStr = prefs.getString("pv_reg", "AUTO");
  gridRegStr = prefs.getString("grid_reg", "AUTO");
  loadRegStr = prefs.getString("load_reg", "AUTO");
  pwrScaleMode = prefs.getInt("pwr_scl", 0);
  gridSignedMode = prefs.getInt("grid_sgn", 0);
  rxPullupMode = prefs.getInt("rx_pu", 1);
  scanStartAddr = prefs.getUShort("sc_start", 0x1300);
  scanCount = prefs.getUShort("sc_cnt", 64);
  chargeVolt = prefs.getFloat("chg_v", 28.0f);
  chargeAh = prefs.getInt("chg_ah", 70);
  cutOffVolt = prefs.getFloat("cut_v", 24.0f);
  schedDayW = prefs.getInt("sch_day", 0);
  schedNightW = prefs.getInt("sch_ngt", 1700);
  prefs.end();
}

void saveRegsPrefs() {
  prefs.begin("senergy_web", false);
  prefs.putString("pv_reg", pvRegStr);
  prefs.putString("grid_reg", gridRegStr);
  prefs.putString("load_reg", loadRegStr);
  prefs.putInt("pwr_scl", pwrScaleMode);
  prefs.putInt("grid_sgn", gridSignedMode);
  prefs.putInt("rx_pu", rxPullupMode);
  prefs.putUShort("sc_start", scanStartAddr);
  prefs.putUShort("sc_cnt", scanCount);
  prefs.end();
}

void saveBmsPrefs() {
  prefs.begin("senergy_web", false);
  prefs.putString("bms_ip", bmsIp);
  prefs.putFloat("chg_v", chargeVolt);
  prefs.putInt("chg_ah", chargeAh);
  prefs.putFloat("cut_v", cutOffVolt);
  prefs.putInt("sch_day", schedDayW);
  prefs.putInt("sch_ngt", schedNightW);
  prefs.end();
}

void saveWifiPrefs() {
  prefs.begin("senergy_web", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.end();
}

String buildHtmlPage() {
  String ipNow = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String pwrBadge = (packPowerKw >= 0.0f)
                      ? ("PIN · SẠC " + String(packPowerKw, 2) + " kW")
                      : ("PIN · XẢ " + String(-packPowerKw, 2) + " kW");
  String gridLabel = gridIsExport ? "LƯỚI · BÁN" : "LƯỚI · MUA";

  String pvCol = (pvW > 0) ? "#22c55e" : "#475569";
  String gridCol = (gridW > 0) ? "#f59e0b" : "#475569";
  String loadCol = (loadW > 0) ? "#38bdf8" : "#475569";
  String batCol = (fabs(packPowerKw) > 0.05f) ? "#22c55e" : "#475569";

  String cellsHtml = "<div class='cells'>";
  for (int i = 0; i < 8; i++) {
    cellsHtml += "<div class='cell'>C" + String(i + 1) + ": " + String(cellVolts[i], 3) + "V</div>";
  }
  cellsHtml += "</div>";

  String h = R"rawliteral(<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4kW · Web Gộp 3D</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#070d19;color:#f1f5f9;font-family:system-ui,-apple-system,sans-serif;padding:12px}
.card{background:#0f172a;border:1px solid #1e293b;border-radius:18px;padding:16px;margin-bottom:12px;box-shadow:0 10px 25px rgba(0,0,0,.35)}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.pill{background:#111c33;border:1px solid #2563eb;color:#7dd3fc;border-radius:999px;padding:4px 10px;font-size:12px;font-weight:600}
.pv-box{text-align:center;margin:6px 0}
.pv-val{font-size:32px;font-weight:800}
.sub{font-size:12px;color:#94a3b8}
.flow-wrap{display:flex;align-items:center;justify-content:space-between;gap:6px;margin:10px 0}
.side-col{width:27%;text-align:center}
.side-val{font-size:22px;font-weight:800}
.center-3d{width:46%;text-align:center;background:radial-gradient(circle at center,rgba(14,165,233,.16),rgba(15,23,42,.2) 72%);border:1px solid rgba(56,189,248,.25);border-radius:16px;padding:8px}
.soc-big{font-size:28px;font-weight:800;color:#22c55e;margin-top:2px}
.badges{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin-top:10px}
.badge{background:#111827;border:1px solid #334155;border-radius:10px;padding:5px 9px;font-size:11px;font-weight:600}
.ok{color:#4ade80;border-color:#15803d}
.warn{color:#facc15;border-color:#a16207}
.two-col{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.stat-num{font-size:22px;font-weight:800;margin-top:4px}
.energy-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px}
.e-box{background:#111827;border:1px solid #1f2937;border-radius:12px;padding:10px;text-align:center}
.e-val{font-size:15px;font-weight:700;margin-top:4px}
.cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:10px}
.cell{background:#111827;border:1px solid #1e293b;border-radius:8px;padding:6px;font-size:11px;text-align:center;color:#cbd5e1}
.row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;gap:8px}
.row label{font-size:13px;color:#cbd5e1}
input,select{background:#090f1d;color:#f8fafc;border:1px solid #334155;border-radius:9px;padding:8px 10px;width:54%}
button{width:100%;border:none;border-radius:11px;padding:11px;font-weight:700;font-size:14px;cursor:pointer;margin-top:6px}
.btn-blue{background:#0284c7;color:#fff}
.btn-teal{background:#0d9488;color:#fff}
.btn-slate{background:#334155;color:#fff}
.mono{background:#070b14;border:1px solid #1e293b;border-radius:11px;padding:10px;font-family:monospace;font-size:12px;white-space:pre-wrap;word-break:break-all;margin:8px 0;color:#cbd5e1}
</style></head><body>)rawliteral";

  h += "<div class='card'><div class='top'><b>Senergy 4kW · Web Gộp 3D</b><span class='pill'>" + ipNow + "</span></div>";
  h += "<div class='pv-box'><div class='pv-val'>" + String(pvW) + " W</div><div class='sub'>PV (" + pvRegStr + ")</div></div>";

  h += "<div class='flow-wrap'>";
  h += "<div class='side-col'><div class='side-val'>" + String(gridW) + " W</div><div class='sub'>" + gridLabel + " (" + gridRegStr + ")</div></div>";

  // Giao diện 3D kiểu khối đẳng cự (isometric box)
  h += "<div class='center-3d'>";
  h += "<svg viewBox='0 0 180 105' width='100%' height='86'>";
  h += "<polygon points='90,14 146,38 90,62 34,38' fill='rgba(56,189,248,.08)' stroke='#38bdf8' stroke-width='1.2'/>";
  h += "<polygon points='62,36 90,24 118,36 90,48' fill='#3b82f6' stroke='#93c5fd' stroke-width='1.5'/>";
  h += "<polygon points='62,36 90,48 90,78 62,66' fill='#1d4ed8' stroke='#60a5fa' stroke-width='1.5'/>";
  h += "<polygon points='118,36 90,48 90,78 118,66' fill='#0f172a' stroke='#38bdf8' stroke-width='1.5'/>";
  h += "<circle cx='90' cy='58' r='5' fill='" + String(pvW > 0 ? "#4ade80" : "#94a3b8") + "'/>";
  h += "<polyline points='90,10 90,24' fill='none' stroke='" + pvCol + "' stroke-width='2.5'/>";
  h += "<polyline points='16,44 34,44 62,56' fill='none' stroke='" + gridCol + "' stroke-width='2.2' stroke-dasharray='3,2'/>";
  h += "<polyline points='118,56 146,44 164,44' fill='none' stroke='" + loadCol + "' stroke-width='2.2' stroke-dasharray='3,2'/>";
  h += "<polyline points='90,78 90,98' fill='none' stroke='" + batCol + "' stroke-width='2.5'/>";
  h += "</svg>";
  h += "<div class='soc-big'>" + String(packSoc, 0) + "%</div>";
  h += "<div class='sub' style='color:#4ade80;font-weight:700'>" + pwrBadge + "</div>";
  h += "</div>";

  h += "<div class='side-col'><div class='side-val'>" + String(loadW) + " W</div><div class='sub'>LOAD (" + loadRegStr + ")</div></div>";
  h += "</div>";

  h += "<div class='badges'>";
  h += "<span class='badge " + String(rs485Ok ? "ok" : "warn") + "'>RS485 " + String(rs485Ok ? "OK" : "WAIT") + "</span>";
  h += "<span class='badge " + String(bmsOk ? "ok" : "warn") + "'>BMS " + String(bmsOk ? "OK" : "OFF") + "</span>";
  h += "<span class='badge ok'>" + canStatusText + "</span>";
  h += "<span class='badge'>Xả lịch: " + String(activeSchedW) + " W</span>";
  h += "</div></div>";

  h += "<div class='two-col'>";
  h += "<div class='card'><div class='sub'>PV hôm nay</div><div class='stat-num'>" + String(pvTodayKwh, 2) + " kWh</div><div class='sub' style='margin-top:8px'>CS: " + String(pvW) + " W</div></div>";
  h += "<div class='card'><div class='sub'>Pin (8S 280Ah)</div><div class='stat-num'>" + String(fabs(packPowerKw), 2) + " kW</div><div class='sub' style='margin-top:8px'>" + String(packSoc, 0) + "% · " + String(packVolt, 1) + "V · " + String(packCurr, 1) + "A</div></div>";
  h += "</div>";

  h += "<div class='card'><div style='display:flex;justify-content:space-between'><b>Năng lượng hôm nay</b><span class='sub'>Lệch " + String(maxDeltaMv, 0) + " mV</span></div>";
  h += "<div class='energy-grid'>";
  h += "<div class='e-box'><div class='sub'>PV</div><div class='e-val'>" + String(pvTodayKwh, 2) + " kWh</div></div>";
  h += "<div class='e-box'><div class='sub'>Sạc pin</div><div class='e-val'>" + String(chgTodayKwh, 2) + " kWh</div></div>";
  h += "<div class='e-box'><div class='sub'>Xả pin</div><div class='e-val'>" + String(disTodayKwh, 2) + " kWh</div></div>";
  h += "<div class='e-box'><div class='sub'>Mua lưới</div><div class='e-val'>" + String(buyTodayKwh, 2) + " kWh</div></div>";
  h += "<div class='e-box'><div class='sub'>Bán lưới</div><div class='e-val'>" + String(sellTodayKwh, 2) + " kWh</div></div>";
  h += "<div class='e-box'><div class='sub'>Load</div><div class='e-val'>" + String(loadTodayKwh, 2) + " kWh</div></div>";
  h += "</div>";
  h += cellsHtml + "</div>";

  h += "<div class='card'><b>Chẩn đoán RS485 & Gán thanh ghi (Lưu Flash)</b>";
  h += "<div class='mono'>Trạng thái: " + opStatus + "\nRS485 TX:" + String(txCount) + " | OK:" + String(okCount) + " | EX:" + String(exCount) + " | CRC:" + String(crcErrCount) + "</div>";
  if (rawHexDump.length() > 0) h += "<div class='mono'>" + rawHexDump + "</div>";
  if (rawRegDump.length() > 0) h += "<div class='mono'>Raw: " + rawRegDump + "</div>";
  h += "<div class='mono'>Kết quả dò:\n" + scanSummary + "</div>";

  h += "<form method='POST' action='/save_regs'>";
  h += "<div class='row'><label>Thanh ghi PV</label><input name='pv_reg' value='" + pvRegStr + "'></div>";
  h += "<div class='row'><label>Thanh ghi Lưới</label><input name='grid_reg' value='" + gridRegStr + "'></div>";
  h += "<div class='row'><label>Thanh ghi Load</label><input name='load_reg' value='" + loadRegStr + "'></div>";
  h += "<div class='row'><label>Hệ số công suất</label><select name='pwr_scl'><option value='0'" + String(pwrScaleMode == 0 ? " selected" : "") + ">Tự động (AUTO)</option><option value='1'" + String(pwrScaleMode == 1 ? " selected" : "") + ">Nhân 1 (x1 W)</option><option value='2'" + String(pwrScaleMode == 2 ? " selected" : "") + ">Chia 10 (x0.1 W)</option></select></div>";
  h += "<div class='row'><label>Lưới số âm</label><select name='grid_sgn'><option value='0'" + String(gridSignedMode == 0 ? " selected" : "") + ">Không (0..65535)</option><option value='1'" + String(gridSignedMode == 1 ? " selected" : "") + ">Có (Signed 16-bit)</option></select></div>";
  h += "<div class='row'><label>Địa chỉ dò (Hex)</label><input name='sc_start' value='" + fmtHex4(scanStartAddr) + "'></div>";
  h += "<div class='row'><label>Số thanh ghi</label><input name='sc_cnt' value='" + String(scanCount) + "'></div>";
  h += "<button class='btn-blue' type='submit'>Lưu thanh ghi</button></form>";

  h += "<form method='POST' action='/scan'><input type='hidden' name='sc_start' value='" + fmtHex4(scanStartAddr) + "'><input type='hidden' name='sc_cnt' value='" + String(scanCount) + "'><button class='btn-teal' type='submit'>Dò RS485</button></form></div>";

  h += "<div class='card'><b>Thiết lập Pin, Lịch xả & Wi-Fi</b><form method='POST' action='/save_bms'>";
  h += "<div class='row'><label>IP ESP32 #2</label><input name='bms_ip' value='" + bmsIp + "'></div>";
  h += "<div class='row'><label>Áp sạc (V)</label><input name='chg_v' value='" + String(chargeVolt, 1) + "'></div>";
  h += "<div class='row'><label>Ah sạc</label><input name='chg_ah' value='" + String(chargeAh) + "'></div>";
  h += "<div class='row'><label>Áp ngắt xả (V)</label><input name='cut_v' value='" + String(cutOffVolt, 1) + "'></div>";
  h += "<div class='row'><label>Xả 7h-16h (W)</label><input name='sch_day' value='" + String(schedDayW) + "'></div>";
  h += "<div class='row'><label>Xả 16h-7h (W)</label><input name='sch_ngt' value='" + String(schedNightW) + "'></div>";
  h += "<button class='btn-slate' type='submit'>Lưu Pin & Lịch xả</button></form>";

  h += "<form method='POST' action='/save_wifi' style='margin-top:10px'>";
  h += "<div class='row'><label>Wi-Fi SSID</label><input name='ssid' value='" + wifiSsid + "'></div>";
  h += "<div class='row'><label>Wi-Fi Pass</label><input type='password' name='pass' value='" + wifiPass + "'></div>";
  h += "<button class='btn-slate' type='submit'>Lưu & Kết nối Wi-Fi</button></form>";
  h += "<p class='sub' style='text-align:center'>OTA Firmware: <a style='color:#38bdf8' href='/update'>/update</a></p></div>";

  h += "<script>setInterval(function(){if(document.activeElement.tagName!=='INPUT'&&document.activeElement.tagName!=='SELECT'){location.reload();}},3000);</script></body></html>";
  return h;
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8", buildHtmlPage());
}

void handleSaveRegs() {
  if (server.hasArg("pv_reg")) { pvRegStr = server.arg("pv_reg"); pvRegStr.trim(); if (pvRegStr == "") pvRegStr = "AUTO"; }
  if (server.hasArg("grid_reg")) { gridRegStr = server.arg("grid_reg"); gridRegStr.trim(); if (gridRegStr == "") gridRegStr = "AUTO"; }
  if (server.hasArg("load_reg")) { loadRegStr = server.arg("load_reg"); loadRegStr.trim(); if (loadRegStr == "") loadRegStr = "AUTO"; }
  if (server.hasArg("pwr_scl")) pwrScaleMode = server.arg("pwr_scl").toInt();
  if (server.hasArg("grid_sgn")) gridSignedMode = server.arg("grid_sgn").toInt();
  if (server.hasArg("sc_start")) {
    bool ok = false;
    uint16_t v = parseHexOrDec(server.arg("sc_start"), &ok);
    if (ok) scanStartAddr = v;
  }
  if (server.hasArg("sc_cnt")) {
    int c = server.arg("sc_cnt").toInt();
    if (c >= 1 && c <= 64) scanCount = (uint16_t)c;
  }
  saveRegsPrefs();
  computePowersFromCache();
  opStatus = "Đã lưu thanh ghi vào Flash";
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleScan() {
  if (server.hasArg("sc_start")) {
    bool ok = false;
    uint16_t v = parseHexOrDec(server.arg("sc_start"), &ok);
    if (ok) scanStartAddr = v;
  }
  if (server.hasArg("sc_cnt")) {
    int c = server.arg("sc_cnt").toInt();
    if (c >= 1 && c <= 64) scanCount = (uint16_t)c;
  }
  saveRegsPrefs();
  runScan(scanStartAddr, scanCount);
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleSaveBms() {
  if (server.hasArg("bms_ip")) { String s = server.arg("bms_ip"); s.trim(); if (s.length() > 0) bmsIp = s; }
  if (server.hasArg("chg_v")) chargeVolt = server.arg("chg_v").toFloat();
  if (server.hasArg("chg_ah")) chargeAh = server.arg("chg_ah").toInt();
  if (server.hasArg("cut_v")) cutOffVolt = server.arg("cut_v").toFloat();
  if (server.hasArg("sch_day")) schedDayW = server.arg("sch_day").toInt();
  if (server.hasArg("sch_ngt")) schedNightW = server.arg("sch_ngt").toInt();
  saveBmsPrefs();
  opStatus = "Đã lưu thiết lập Pin & Lịch xả";
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleSaveWifi() {
  if (server.hasArg("ssid")) wifiSsid = server.arg("ssid");
  if (server.hasArg("pass")) wifiPass = server.arg("pass");
  saveWifiPrefs();
  setupNetwork();
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleUpdatePage() {
  server.send(200, "text/html; charset=utf-8",
              "<!DOCTYPE html><html><meta name='viewport' content='width=device-width,initial-scale=1'><body>"
              "<h3>OTA Firmware (.bin)</h3>"
              "<form method='POST' action='/update' enctype='multipart/form-data'>"
              "<input type='file' name='firmware' accept='.bin'><br><br>"
              "<button type='submit'>Nạp .bin</button></form></body></html>");
}

void handleUpdateUpload() {
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    Update.write(upload.buf, upload.currentSize);
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      server.send(200, "text/plain; charset=utf-8", "Nạp thành công, đang khởi động lại...");
      delay(800);
      ESP.restart();
    } else {
      server.send(500, "text/plain; charset=utf-8", "Lỗi nạp OTA");
    }
  }
}

void setup() {
  Serial.begin(115200);
  loadPrefs();

  pinMode(RS485_RX_PIN, rxPullupMode ? INPUT_PULLUP : INPUT);
  RS485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  setupNetwork();

  server.on("/", handleRoot);
  server.on("/save_regs", HTTP_POST, handleSaveRegs);
  server.on("/scan", HTTP_POST, handleScan);
  server.on("/save_bms", HTTP_POST, handleSaveBms);
  server.on("/save_wifi", HTTP_POST, handleSaveWifi);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain", Update.hasError() ? "FAIL" : "OK");
  }, handleUpdateUpload);
  server.begin();

  runScan(scanStartAddr, scanCount);
  fetchBmsStatus();
}

uint32_t lastPollMs = 0;
void loop() {
  server.handleClient();
  checkReconnectWifi();
  if (millis() - lastPollMs >= 2500) {
    lastPollMs = millis();
    uint16_t buf[64] = {0};
    if (readModbusBlock(scanStartAddr, scanCount, buf, nullptr)) {
      storeToCache(scanStartAddr, scanCount, buf);
      computePowersFromCache();
    }
    fetchBmsStatus();
  }
}
