#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Update.h>

// ===== CẤU HÌNH MẶC ĐỊNH =====
static const char* DEFAULT_SSID = "YOUR_WIFI_SSID";
static const char* DEFAULT_PASS = "YOUR_WIFI_PASS";

static const IPAddress STATIC_IP(192, 168, 1, 68);
static const IPAddress STATIC_GW(192, 168, 1, 1);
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

String wifiSsid = DEFAULT_SSID;
String wifiPass = DEFAULT_PASS;
String bmsIp = DEFAULT_BMS_IP;

String pvRegStr = "AUTO";
String gridRegStr = "AUTO";
String loadRegStr = "AUTO";

int gridSignedMode = 0;      // 0: 0..65535, 1: signed 16-bit
int rxTestPin = 27;
int rxPullupMode = 1;        // 1: INPUT_PULLUP, 0: INPUT
uint16_t scanStartAddr = 0x1300;
uint16_t scanCount = 64;
bool antiGhostOffGrid = true;
bool gridOffline = true;

// Thông số Pin & Lịch xả
float chargeVolt = 28.0f;
int chargeAh = 70;
float cutOffVolt = 24.0f;
int schedDayW = 0;
int schedNightW = 1700;
int activeSchedW = 0;

// Thống kê năng lượng ngày
float pvTodayKwh = 1.68f;
float chgTodayKwh = 4.00f;
float disTodayKwh = 1.15f;
float buyTodayKwh = 0.84f;
float sellTodayKwh = 0.00f;
float loadTodayKwh = 1.56f;

// Cache thanh ghi
static const uint16_t CACHE_SIZE = 128;
uint16_t regCache[CACHE_SIZE];
bool regValid[CACHE_SIZE];
uint16_t cacheBaseAddr = 0x1300;

String opStatus = "Sẵn sàng (IP 192.168.1.68)";
String scanSummary = "Chưa dò thanh ghi";
String rawHexDump = "";
String rawRegDump = "";

uint32_t txCount = 0;
uint32_t okCount = 0;
uint32_t exCount = 0;
uint32_t crcErrCount = 0;
bool rs485Ok = false;

// Dữ liệu BMS / PIN từ ESP32 #2
bool bmsOk = false;
float packSoc = 56.0f;
float packVolt = 27.0f;
float packCurr = 0.0f;
float packPowerKw = 0.0f;
float maxDeltaMv = 6.0f;
float cellVolts[8] = {3.38f, 3.38f, 3.38f, 3.38f, 3.38f, 3.37f, 3.37f, 3.37f};
String canStatusText = "CAN 500K: OK";

// Công suất tức thời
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
  if (t.length() == 0) {
    if (okOut) *okOut = false;
    return 0;
  }
  uint32_t val = 0;
  if (t.startsWith("0X")) {
    val = strtoul(t.c_str() + 2, nullptr, 16);
  } else {
    bool hasHex = false;
    for (size_t i = 0; i < t.length(); i++) {
      if (t[i] >= 'A' && t[i] <= 'F') hasHex = true;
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

int scalePowerValue(uint16_t raw, bool signed16) {
  int32_t v = signed16 ? (int16_t)raw : (int32_t)raw;
  if (v < 0) {
    gridIsExport = true;
    v = -v;
  }
  if (v > 4500 && v <= 60000) {
    v = (v + 5) / 10;
  }
  if (v > 10000) v = 0;
  return (int)v;
}

void computePowersFromCache() {
  gridIsExport = false;
  uint16_t rawVal = 0;

  // PV
  bool pvOk = false;
  uint16_t pvAddr = parseHexOrDec(pvRegStr, &pvOk);
  if (pvOk && pvRegStr != "AUTO") {
    pvW = getCachedReg(pvAddr, &rawVal) ? scalePowerValue(rawVal, false) : 0;
  } else {
    int foundPv = 0;
    const uint16_t pvCandidates[] = {0x1327, 0x1307, 0x1309, 0x1311};
    for (size_t i = 0; i < 4; i++) {
      if (getCachedReg(pvCandidates[i], &rawVal)) {
        int s = scalePowerValue(rawVal, false);
        if (s > 0 && s <= 4500 && rawVal != 2203 && rawVal != 3983 && rawVal != 8219) {
          foundPv = s;
          break;
        }
      }
    }
    pvW = foundPv;
  }

  // GRID
  bool gridOk = false;
  uint16_t gridAddr = parseHexOrDec(gridRegStr, &gridOk);
  if (gridOk && gridRegStr != "AUTO") {
    if (getCachedReg(gridAddr, &rawVal)) {
      int g = scalePowerValue(rawVal, gridSignedMode == 1);
      gridW = (antiGhostOffGrid && gridOffline && g <= 120) ? 0 : g;
    }
  } else {
    if (antiGhostOffGrid && gridOffline) {
      gridW = 0;
    } else if (getCachedReg(0x1333, &rawVal)) {
      gridW = scalePowerValue(rawVal, gridSignedMode == 1);
    } else {
      gridW = 0;
    }
  }

  // LOAD
  bool loadOk = false;
  uint16_t loadAddr = parseHexOrDec(loadRegStr, &loadOk);
  if (loadOk && loadRegStr != "AUTO") {
    loadW = getCachedReg(loadAddr, &rawVal) ? scalePowerValue(rawVal, false) : 0;
  } else {
    if (antiGhostOffGrid && gridOffline) {
      if (getCachedReg(0x1337, &rawVal)) {
        int l = scalePowerValue(rawVal, false);
        loadW = (l > 160) ? l : 0;
      } else {
        loadW = 0;
      }
    } else if (getCachedReg(0x1337, &rawVal)) {
      loadW = scalePowerValue(rawVal, false);
    } else {
      loadW = 0;
    }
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

void loadPrefs() {
  prefs.begin("senergy_web", true);
  wifiSsid = prefs.getString("ssid", DEFAULT_SSID);
  wifiPass = prefs.getString("pass", DEFAULT_PASS);
  bmsIp = prefs.getString("bms_ip", DEFAULT_BMS_IP);
  pvRegStr = prefs.getString("pv_reg", "AUTO");
  gridRegStr = prefs.getString("grid_reg", "AUTO");
  loadRegStr = prefs.getString("load_reg", "AUTO");
  gridSignedMode = prefs.getInt("grid_sgn", 0);
  rxTestPin = prefs.getInt("rx_pin", 27);
  rxPullupMode = prefs.getInt("rx_pu", 1);
  scanStartAddr = prefs.getUShort("sc_start", 0x1300);
  scanCount = prefs.getUShort("sc_cnt", 64);
  antiGhostOffGrid = prefs.getBool("anti_ghost", true);
  gridOffline = prefs.getBool("grid_off", true);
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
  prefs.putInt("grid_sgn", gridSignedMode);
  prefs.putInt("rx_pin", rxTestPin);
  prefs.putInt("rx_pu", rxPullupMode);
  prefs.putUShort("sc_start", scanStartAddr);
  prefs.putUShort("sc_cnt", scanCount);
  prefs.putBool("anti_ghost", antiGhostOffGrid);
  prefs.putBool("grid_off", gridOffline);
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
  String pwrBadge = (packPowerKw >= 0.0f)
                      ? ("PIN · SẠC " + String(packPowerKw, 2) + " kW")
                      : ("PIN · XẢ " + String(-packPowerKw, 2) + " kW");
  String gridLabel = gridOffline ? "LƯỚI · MẤT LƯỚI" : (gridIsExport ? "LƯỚI · BÁN" : "LƯỚI · MUA");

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
.pv-val{font-size:32px;font-weight:800;letter-spacing:.5px}
.sub{font-size:12px;color:#94a3b8}
.flow-wrap{position:relative;display:flex;align-items:center;justify-content:space-between;gap:6px;margin:10px 0}
.side-col{width:28%;text-align:center}
.side-val{font-size:22px;font-weight:800}
.center-3d{width:44%;text-align:center;background:radial-gradient(circle at center,rgba(34,197,94,.14),transparent 70%);border:1px solid rgba(56,189,248,.22);border-radius:16px;padding:8px}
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

  h += "<div class='card'><div class='top'><b>Senergy 4kW · Web Gộp 3D</b><span class='pill'>192.168.1.68</span></div>";
  h += "<div class='pv-box'><div class='pv-val'>" + String(pvW) + " W</div><div class='sub'>PV (" + pvRegStr + ")</div></div>";

  h += "<div class='flow-wrap'>";
  h += "<div class='side-col'><div class='side-val'>" + String(gridW) + " W</div><div class='sub'>" + gridLabel + " (" + gridRegStr + ")</div></div>";

  // Sơ đồ 3D mô phỏng khối inverter & dòng năng lượng
  h += "<div class='center-3d'>";
  h += "<svg viewBox='0 0 160 90' width='100%' height='74'>";
  h += "<polygon points='80,10 135,34 80,58 25,34' fill='none' stroke='#38bdf8' stroke-width='1.5' stroke-dasharray='3,3'/>";
  h += "<polygon points='55,30 105,30 105,64 55,64' fill='#1e293b' stroke='#60a5fa' stroke-width='2'/>";
  h += "<polygon points='55,30 80,20 105,30 80,40' fill='#2563eb' opacity='0.65'/>";
  h += "<circle cx='80' cy='48' r='6' fill='" + String(pvW > 0 ? "#22c55e" : "#64748b") + "'/>";
  h += "<line x1='80' y1='10' x2='80' y2='28' stroke='" + String(pvW > 0 ? "#22c55e" : "#475569") + "' stroke-width='2.5'/>";
  h += "<line x1='55' y1='47' x2='22' y2='47' stroke='" + String(!gridOffline && gridW > 0 ? "#f59e0b" : "#475569") + "' stroke-width='2' stroke-dasharray='2,2'/>";
  h += "<line x1='105' y1='47' x2='138' y2='47' stroke='" + String(loadW > 0 ? "#38bdf8" : "#475569") + "' stroke-width='2' stroke-dasharray='2,2'/>";
  h += "<line x1='80' y1='64' x2='80' y2='84' stroke='" + String(fabs(packPowerKw) > 0.05f ? "#22c55e" : "#475569") + "' stroke-width='2.5'/>";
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

  // 2 thẻ giữa
  h += "<div class='two-col'>";
  h += "<div class='card'><div class='sub'>PV hôm nay</div><div class='stat-num'>" + String(pvTodayKwh, 2) + " kWh</div><div class='sub' style='margin-top:8px'>CS: " + String(pvW) + " W</div></div>";
  h += "<div class='card'><div class='sub'>Pin (8S 280Ah)</div><div class='stat-num'>" + String(fabs(packPowerKw), 2) + " kW</div><div class='sub' style='margin-top:8px'>" + String(packSoc, 0) + "% · " + String(packVolt, 1) + "V · " + String(packCurr, 1) + "A</div></div>";
  h += "</div>";

  // Thống kê năng lượng & 8 cell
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

  // Chẩn đoán RS485 & Gán thanh ghi
  h += "<div class='card'><b>Chẩn đoán RS485 & Gán thanh ghi (Lưu Flash)</b>";
  h += "<div class='mono'>Trạng thái: " + opStatus + "\nRS485 TX:" + String(txCount) + " | OK:" + String(okCount) + " | EX:" + String(exCount) + " | CRC:" + String(crcErrCount) + "</div>";
  if (rawHexDump.length() > 0) h += "<div class='mono'>" + rawHexDump + "</div>";
  if (rawRegDump.length() > 0) h += "<div class='mono'>Raw: " + rawRegDump + "</div>";
  h += "<div class='mono'>Kết quả dò:\n" + scanSummary + "</div>";

  h += "<form method='POST' action='/save_regs'>";
  h += "<div class='row'><label>Thanh ghi PV</label><input name='pv_reg' value='" + pvRegStr + "'></div>";
  h += "<div class='row'><label>Thanh ghi Lưới</label><input name='grid_reg' value='" + gridRegStr + "'></div>";
  h += "<div class='row'><label>Thanh ghi Load</label><input name='load_reg' value='" + loadRegStr + "'></div>";
  h += "<div class='row'><label>Trạng thái lưới</label><select name='grid_off'><option value='1'" + String(gridOffline ? " selected" : "") + ">Đang mất lưới / Off-grid</option><option value='0'" + String(!gridOffline ? " selected" : "") + ">Có nối lưới</option></select></div>";
  h += "<div class='row'><label>Bỏ Lưới/Load ảo</label><select name='anti_ghost'><option value='1'" + String(antiGhostOffGrid ? " selected" : "") + ">Bật (Chống số ảo)</option><option value='0'" + String(!antiGhostOffGrid ? " selected" : "") + ">Tắt</option></select></div>";
  h += "<div class='row'><label>Lưới số âm</label><select name='grid_sgn'><option value='0'" + String(gridSignedMode == 0 ? " selected" : "") + ">Không (0..65535)</option><option value='1'" + String(gridSignedMode == 1 ? " selected" : "") + ">Có (Signed 16-bit)</option></select></div>";
  h += "<div class='row'><label>Địa chỉ dò (Hex)</label><input name='sc_start' value='" + fmtHex4(scanStartAddr) + "'></div>";
  h += "<div class='row'><label>Số thanh ghi</label><input name='sc_cnt' value='" + String(scanCount) + "'></div>";
  h += "<button class='btn-blue' type='submit'>Lưu thanh ghi</button></form>";

  h += "<form method='POST' action='/scan'><input type='hidden' name='sc_start' value='" + fmtHex4(scanStartAddr) + "'><input type='hidden' name='sc_cnt' value='" + String(scanCount) + "'><button class='btn-teal' type='submit'>Dò RS485</button></form></div>";

  // Thiết lập Pin & Lịch xả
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
  h += "<button class='btn-slate' type='submit'>Lưu Wi-Fi</button></form>";
  h += "<p class='sub' style='text-align:center'>OTA Firmware: <a style='color:#38bdf8' href='/update'>/update</a></p></div>";

  h += "</body></html>";
  return h;
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8", buildHtmlPage());
}

void handleSaveRegs() {
  if (server.hasArg("pv_reg")) { pvRegStr = server.arg("pv_reg"); pvRegStr.trim(); if (pvRegStr == "") pvRegStr = "AUTO"; }
  if (server.hasArg("grid_reg")) { gridRegStr = server.arg("grid_reg"); gridRegStr.trim(); if (gridRegStr == "") gridRegStr = "AUTO"; }
  if (server.hasArg("load_reg")) { loadRegStr = server.arg("load_reg"); loadRegStr.trim(); if (loadRegStr == "") loadRegStr = "AUTO"; }
  if (server.hasArg("grid_off")) gridOffline = (server.arg("grid_off").toInt() == 1);
  if (server.hasArg("anti_ghost")) antiGhostOffGrid = (server.arg("anti_ghost").toInt() == 1);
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
  opStatus = "Đã lưu Wi-Fi";
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleUpdatePage() {
  server.send(200, "text/html; charset=utf-8",
              "<!DOCTYPE html><html><meta name='viewport' content='width=device-width,initial-scale=1'><body>"
              "<h3>OTA Firmware (.bin) · 192.168.1.68</h3>"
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

  WiFi.mode(WIFI_STA);
  WiFi.config(STATIC_IP, STATIC_GW, STATIC_SN, STATIC_DNS);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
    delay(250);
  }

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
