#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Update.h>
#include <time.h>
#include "driver/twai.h"

// ===== CẤU HÌNH MẠNG & ĐỊA CHỈ =====
static const char* DEFAULT_SSID = "TUAN BIEN";
static const char* DEFAULT_PASS = "76767676";

static const IPAddress STATIC_IP(192, 168, 1, 2);
static const IPAddress STATIC_GW(192, 168, 1, 1);
static const IPAddress STATIC_SN(255, 255, 255, 0);
static const IPAddress STATIC_DNS(8, 8, 8, 8);

static const char* DEFAULT_IOT_IP = "192.168.1.6";
static const IPAddress DONGLE_IP(192, 168, 1, 54);
static const uint16_t DONGLE_PORT = 502;
static const uint8_t MODBUS_UNIT_ID = 1;

static const char* AP_SSID = "Senergy_Setup";
static const char* AP_PASS = "12345678";

// JK-BMS UART (GPIO 16 RX, GPIO 17 TX)
static const int BMS_RX_PIN = 16;
static const int BMS_TX_PIN = 17;
static const uint32_t BMS_BAUD = 115200;

// CAN Bus SN65HVD230 (GPIO 5 TX, GPIO 4 RX, 500kbps)
static const gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static const gpio_num_t CAN_RX_PIN = GPIO_NUM_4;

Preferences prefs;
WebServer server(80);

String wifiSsid = "";
String wifiPass = "";
String iotIpStr = DEFAULT_IOT_IP;

// Cấu hình sạc / xả & lịch xả (lưu Flash)
float chargeVolt = 28.0f;
float maxChargeAmp = 70.0f;
float cutOffVolt = 24.0f;
float maxDisAmp = 70.0f;
int schedDayW = 0;        // 7h - 16h (W)
int schedNightW = 1700;   // 16h - 7h (W)
int activeDisLimitW = 0;
bool autoScheduleEn = true;

// Trạng thái JK-BMS & CAN
bool bmsUartOnline = false;
uint32_t bmsUartRxBytes = 0;
uint32_t lastBmsUartMs = 0;

bool canDriverOk = false;
bool bmsCanOnline = false;
uint32_t canRxCount = 0;
uint32_t canTxCount = 0;
uint32_t lastCanRxMs = 0;

float jkVolt = 0.0f;
float jkCurr = 0.0f;
int jkSoc = 0;
bool hasBmsData = false;

// Công suất lấy từ bên IoT (192.168.1.6) / dự phòng Dongle (.54)
uint32_t iotReqCount = 0;
uint32_t iotOkCount = 0;
uint32_t iotErrCount = 0;
bool iotReachable = false;
String powerSourceLabel = "IoT 192.168.1.6";
int pvW = 0;
int gridW = 0;   // > 0: bán/xuất lưới, < 0: lấy lưới
int loadW = 0;
String sysMsg = "Khởi động";

static uint8_t uartBuf[512];
static size_t uartBufLen = 0;

int16_t scalePowerW(uint16_t raw) {
  int16_t s = (int16_t)raw;
  if (abs((int)s) > 6000) return (int16_t)(s / 10);
  return s;
}

bool parseNumberField(const String& text, const char* key, int* outVal) {
  int pos = text.indexOf(key);
  if (pos < 0) return false;
  int i = pos + strlen(key);
  while (i < (int)text.length() && !isDigit(text[i]) && text[i] != '-') i++;
  if (i >= (int)text.length()) return false;
  int j = i;
  while (j < (int)text.length() && (isDigit(text[j]) || text[j] == '-' || text[j] == '.')) j++;
  String s = text.substring(i, j);
  if (s.length() == 0) return false;
  *outVal = (int)round(s.toFloat());
  return true;
}

bool tryFetchIoTEndpoint(const String& url) {
  HTTPClient http;
  http.setTimeout(1500);
  if (!http.begin(url)) return false;

  int code = http.GET();
  if (code <= 0) {
    http.end();
    return false;
  }

  String payload = http.getString();
  http.end();
  if (payload.length() == 0) return false;

  int vPv = 0, vGrid = 0, vLoad = 0;
  bool okPv = parseNumberField(payload, "\"pv\"", &vPv) ||
              parseNumberField(payload, "\"pv_w\"", &vPv) ||
              parseNumberField(payload, "\"pvW\"", &vPv) ||
              parseNumberField(payload, "pv=", &vPv) ||
              parseNumberField(payload, "PV:", &vPv);

  bool okGrid = parseNumberField(payload, "\"grid\"", &vGrid) ||
                parseNumberField(payload, "\"grid_w\"", &vGrid) ||
                parseNumberField(payload, "\"gridW\"", &vGrid) ||
                parseNumberField(payload, "grid=", &vGrid) ||
                parseNumberField(payload, "Grid:", &vGrid);

  bool okLoad = parseNumberField(payload, "\"load\"", &vLoad) ||
                parseNumberField(payload, "\"load_w\"", &vLoad) ||
                parseNumberField(payload, "\"loadW\"", &vLoad) ||
                parseNumberField(payload, "load=", &vLoad) ||
                parseNumberField(payload, "Load:", &vLoad);

  if (okPv || okGrid || okLoad) {
    if (okPv) pvW = vPv;
    if (okGrid) gridW = vGrid;
    if (okLoad) loadW = vLoad;
    iotReachable = true;
    powerSourceLabel = "IoT " + iotIpStr;
    return true;
  }
  return false;
}

bool fetchFromIoTSide() {
  if (WiFi.status() != WL_CONNECTED || iotIpStr.length() == 0) {
    iotReachable = false;
    return false;
  }

  String base = "http://" + iotIpStr;
  if (tryFetchIoTEndpoint(base + "/data") ||
      tryFetchIoTEndpoint(base + "/api") ||
      tryFetchIoTEndpoint(base + "/status") ||
      tryFetchIoTEndpoint(base + "/")) {
    return true;
  }

  iotReachable = false;
  return false;
}

bool readDongleRegOnce(uint16_t regAddr, uint16_t count, uint16_t* outRegs) {
  if (count == 0 || count > 8 || WiFi.status() != WL_CONNECTED) return false;
  WiFiClient client;
  client.setTimeout(1500);
  if (!client.connect(DONGLE_IP, DONGLE_PORT, 1500)) {
    client.stop();
    return false;
  }

  static uint16_t tid = 1;
  uint16_t id = tid++;
  uint8_t req[12] = {
    (uint8_t)(id >> 8), (uint8_t)(id & 0xFF), 0x00, 0x00, 0x00, 0x06,
    MODBUS_UNIT_ID, 0x03,
    (uint8_t)(regAddr >> 8), (uint8_t)(regAddr & 0xFF),
    (uint8_t)(count >> 8), (uint8_t)(count & 0xFF)
  };
  if (client.write(req, 12) != 12) {
    client.stop();
    return false;
  }

  size_t expectedLen = 9 + (size_t)count * 2;
  uint8_t resp[64];
  size_t got = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    while (client.available() && got < sizeof(resp)) resp[got++] = (uint8_t)client.read();
    if (got >= 9 && (resp[7] & 0x80)) {
      client.stop();
      return false;
    }
    if (got >= expectedLen) break;
    delay(5);
  }
  client.stop();
  if (got < expectedLen) return false;

  for (uint16_t i = 0; i < count; i++) {
    outRegs[i] = ((uint16_t)resp[9 + i * 2] << 8) | resp[10 + i * 2];
  }
  return true;
}

bool readDongleReg(uint16_t regAddr, uint16_t* outVal) {
  uint16_t v = 0;
  for (int k = 0; k < 2; k++) {
    if (readDongleRegOnce(regAddr, 1, &v)) {
      *outVal = v;
      return true;
    }
    delay(100);
  }
  return false;
}

bool fetchFromDongleFallback() {
  uint16_t rPv = 0, rGrid = 0, rLoad = 0;
  bool okPv = readDongleReg(0x1327, &rPv);
  delay(80);
  bool okGrid = readDongleReg(0x1333, &rGrid);
  delay(80);
  bool okLoad = readDongleReg(0x1337, &rLoad);

  if (okPv) pvW = scalePowerW(rPv);
  if (okGrid) gridW = scalePowerW(rGrid);
  if (okLoad) loadW = scalePowerW(rLoad);

  if (okPv || okGrid || okLoad) {
    powerSourceLabel = "Dongle .54";
    return true;
  }
  return false;
}

void pollPowerMetrics() {
  iotReqCount++;
  if (fetchFromIoTSide() || fetchFromDongleFallback()) {
    iotOkCount++;
  } else {
    iotErrCount++;
  }
}

void initJkBmsUart() {
  Serial2.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);
}

void requestJkBmsUartPoll() {
  static const uint8_t jkReq[] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  Serial2.write(jkReq, sizeof(jkReq));
}

void parseJkBmsFrame(const uint8_t* f, size_t len) {
  for (size_t i = 0; i + 4 < len; i++) {
    if (f[i] == 0x79) {
      uint16_t rawV = ((uint16_t)f[i + 1] << 8) | f[i + 2];
      if (rawV > 1000 && rawV < 10000) {
        jkVolt = rawV / 100.0f;
        hasBmsData = true;
      }
    } else if (f[i] == 0x80) {
      int16_t rawI = (int16_t)(((uint16_t)f[i + 1] << 8) | f[i + 2]);
      if (rawI & 0x8000) rawI = -(int16_t)(rawI & 0x7FFF);
      jkCurr = rawI / 100.0f;
      hasBmsData = true;
    } else if (f[i] == 0x85) {
      int socVal = (int)f[i + 1];
      if (socVal >= 0 && socVal <= 100) {
        jkSoc = socVal;
        hasBmsData = true;
      }
    }
  }
}

void pollJkBmsUart() {
  while (Serial2.available()) {
    uint8_t b = (uint8_t)Serial2.read();
    bmsUartRxBytes++;
    lastBmsUartMs = millis();
    bmsUartOnline = true;

    if (uartBufLen < sizeof(uartBuf)) {
      uartBuf[uartBufLen++] = b;
    } else {
      memmove(uartBuf, uartBuf + 1, sizeof(uartBuf) - 1);
      uartBuf[sizeof(uartBuf) - 1] = b;
    }

    if (uartBufLen >= 20 && uartBuf[0] == 0x4E && uartBuf[1] == 0x57) {
      parseJkBmsFrame(uartBuf, uartBufLen);
      if (uartBufLen >= 120) uartBufLen = 0;
    } else if (uartBufLen >= 64 && (uartBuf[0] != 0x4E || uartBuf[1] != 0x57)) {
      uartBufLen = 0;
    }
  }
  if (lastBmsUartMs == 0 || (millis() - lastBmsUartMs > 10000)) bmsUartOnline = false;
}

void initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canDriverOk = (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK);
}

void sendJkBmsCanFrames() {
  if (!canDriverOk) return;
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
    return;
  }

  uint16_t chgV10 = (uint16_t)constrain((int)(chargeVolt * 10.0f), 200, 600);
  int16_t chgA10 = (int16_t)constrain((int)(maxChargeAmp * 10.0f), 0, 2000);
  int16_t disA10 = (int16_t)constrain((int)(maxDisAmp * 10.0f), 0, 2000);
  uint16_t cutV10 = (uint16_t)constrain((int)(cutOffVolt * 10.0f), 180, 550);

  twai_message_t msg351 = {};
  msg351.identifier = 0x351;
  msg351.data_length_code = 8;
  msg351.data[0] = (uint8_t)(chgV10 & 0xFF);
  msg351.data[1] = (uint8_t)(chgV10 >> 8);
  msg351.data[2] = (uint8_t)(chgA10 & 0xFF);
  msg351.data[3] = (uint8_t)(chgA10 >> 8);
  msg351.data[4] = (uint8_t)(disA10 & 0xFF);
  msg351.data[5] = (uint8_t)(disA10 >> 8);
  msg351.data[6] = (uint8_t)(cutV10 & 0xFF);
  msg351.data[7] = (uint8_t)(cutV10 >> 8);
  if (twai_transmit(&msg351, pdMS_TO_TICKS(50)) == ESP_OK) canTxCount++;

  uint16_t disW = (uint16_t)constrain(activeDisLimitW, 0, 10000);
  twai_message_t msg380 = {};
  msg380.identifier = 0x380;
  msg380.data_length_code = 6;
  msg380.data[0] = (uint8_t)(disW & 0xFF);
  msg380.data[1] = (uint8_t)(disW >> 8);
  msg380.data[2] = autoScheduleEn ? 1 : 0;
  msg380.data[3] = (uint8_t)(schedDayW & 0xFF);
  msg380.data[4] = (uint8_t)(schedNightW & 0xFF);
  msg380.data[5] = (uint8_t)((schedNightW >> 8) & 0xFF);
  if (twai_transmit(&msg380, pdMS_TO_TICKS(50)) == ESP_OK) canTxCount++;
}

void pollCanFrames() {
  if (!canDriverOk) return;
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    canRxCount++;
    lastCanRxMs = millis();
    bmsCanOnline = true;

    if (rx.identifier == 0x355 && rx.data_length_code >= 2) {
      int socVal = (int)((uint16_t)rx.data[0] | ((uint16_t)rx.data[1] << 8));
      jkSoc = constrain(socVal, 0, 100);
      hasBmsData = true;
    } else if (rx.identifier == 0x356 && rx.data_length_code >= 4) {
      uint16_t uV = (uint16_t)rx.data[0] | ((uint16_t)rx.data[1] << 8);
      int16_t sI = (int16_t)((uint16_t)rx.data[2] | ((uint16_t)rx.data[3] << 8));
      jkVolt = uV / 100.0f;
      jkCurr = sI / 10.0f;
      hasBmsData = true;
    }
  }
  if (lastCanRxMs == 0 || (millis() - lastCanRxMs > 8000)) bmsCanOnline = false;
}

void updateDischargeSchedule() {
  if (!autoScheduleEn) {
    activeDisLimitW = schedNightW;
    return;
  }
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) {
    activeDisLimitW = schedNightW;
    return;
  }
  int mins = timeinfo.tm_hour * 60 + timeinfo.tm_min;
  activeDisLimitW = (mins >= 420 && mins < 960) ? schedDayW : schedNightW;
}

void loadPrefs() {
  prefs.begin("senergy_3d", true);
  wifiSsid = prefs.getString("ssid", DEFAULT_SSID);
  wifiPass = prefs.getString("pass", DEFAULT_PASS);
  iotIpStr = prefs.getString("iot_ip", DEFAULT_IOT_IP);
  if (wifiSsid.length() == 0) wifiSsid = DEFAULT_SSID;
  if (wifiPass.length() == 0) wifiPass = DEFAULT_PASS;
  if (iotIpStr.length() == 0) iotIpStr = DEFAULT_IOT_IP;

  chargeVolt = prefs.getFloat("chg_v", 28.0f);
  maxChargeAmp = prefs.getFloat("chg_a", 70.0f);
  cutOffVolt = prefs.getFloat("cut_v", 24.0f);
  maxDisAmp = prefs.getFloat("dis_a", 70.0f);
  schedDayW = prefs.getInt("sch_day", 0);
  schedNightW = prefs.getInt("sch_ngt", 1700);
  autoScheduleEn = prefs.getBool("sch_en", true);
  prefs.end();
}

void saveBmsPrefs() {
  prefs.begin("senergy_3d", false);
  prefs.putFloat("chg_v", chargeVolt);
  prefs.putFloat("chg_a", maxChargeAmp);
  prefs.putFloat("cut_v", cutOffVolt);
  prefs.putFloat("dis_a", maxDisAmp);
  prefs.putInt("sch_day", schedDayW);
  prefs.putInt("sch_ngt", schedNightW);
  prefs.putBool("sch_en", autoScheduleEn);
  prefs.end();
}

void saveNetPrefs() {
  prefs.begin("senergy_3d", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.putString("iot_ip", iotIpStr);
  prefs.end();
}

void setupNetwork() {
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.config(STATIC_IP, STATIC_GW, STATIC_SN, STATIC_DNS);

  if (wifiSsid.length() > 0) {
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    sysMsg = "Wi-Fi OK @ " + WiFi.localIP().toString();
  } else {
    sysMsg = "AP " + String(AP_SSID) + " (192.168.4.1)";
  }
}

String buildHtml() {
  String ipNow = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  float batKw = hasBmsData ? ((jkVolt * jkCurr) / 1000.0f) : 0.0f;
  String batStateText = !hasBmsData ? "Chờ BMS" : (jkCurr > 0.3f ? ("Sạc " + String(fabs(batKw), 2) + " kW") : (jkCurr < -0.3f ? ("Xả " + String(fabs(batKw), 2) + " kW") : "Ổn định"));
  String gridLabel = (gridW >= 0) ? "LƯỚI · BÁN" : "LƯỚI · MUA";
  int gridAbs = abs(gridW);

  String html = R"rawliteral(<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 3D Flow</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#070d19;color:#f1f5f9;font-family:system-ui,-apple-system,sans-serif;padding:10px;max-width:640px;margin-inline:auto}
.top{background:#0e172a;border:1px solid #1e293b;border-radius:16px;padding:12px 14px;display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.top-t{font-size:15px;font-weight:800}
.top-s{font-size:11px;color:#94a3b8;margin-top:2px}
.ip-tag{background:#09212e;color:#38bdf8;border:1px solid #0284c7;border-radius:999px;padding:4px 10px;font-size:12px;font-weight:700}
.scene{background:radial-gradient(circle at 50% 25%,#13223e,#070c17 72%);border:1px solid #1e293b;border-radius:18px;padding:10px;margin-bottom:10px;position:relative;overflow:hidden}
.scene-head{display:flex;justify-content:space-between;align-items:center;padding:2px 6px 6px}
.state-txt{font-size:14px;font-weight:800;color:#34d399}
.src-txt{font-size:11px;color:#94a3b8}
svg{width:100%;height:auto;display:block}
.metric-big{font-size:20px;font-weight:800;fill:#f8fafc}
.metric-sub{font-size:10px;font-weight:700;letter-spacing:.5px}
.soc-big{font-size:24px;font-weight:800;fill:#34d399}
.flow-pv{stroke:#facc15;stroke-width:2.5;fill:none;stroke-dasharray:5 5;animation:dash 1.2s linear infinite}
.flow-grid{stroke:#38bdf8;stroke-width:2.5;fill:none;stroke-dasharray:5 5;animation:dash 1.2s linear infinite}
.flow-bat{stroke:#34d399;stroke-width:2.5;fill:none;stroke-dasharray:5 5;animation:dash 1.2s linear infinite}
.flow-load{stroke:#fb7185;stroke-width:2;fill:none;stroke-dasharray:4 4;animation:dash 1.4s linear infinite}
@keyframes dash{to{stroke-dashoffset:-20}}
.mini-bar{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:10px}
.m-box{background:#0e172a;border:1px solid #1e293b;border-radius:12px;padding:9px;text-align:center}
.m-box .k{font-size:11px;color:#94a3b8}
.m-box .v{font-size:13px;font-weight:700;margin-top:3px;color:#e2e8f0}
.card{background:#0e172a;border:1px solid #1e293b;border-radius:16px;padding:13px;margin-bottom:10px}
.card-h{font-size:14px;font-weight:700;margin-bottom:8px;color:#f8fafc}
.row{display:flex;justify-content:space-between;align-items:center;margin:7px 0;gap:10px}
.row label{font-size:13px;color:#cbd5e1}
input,select{width:52%;background:#070d19;color:#f8fafc;border:1px solid #334155;border-radius:9px;padding:8px 10px;font-size:13px}
.btn{width:100%;border:0;border-radius:11px;padding:11px;font-size:14px;font-weight:700;cursor:pointer;margin-top:8px}
.btn-g{background:#10b981;color:#052e16}
.btn-b{background:#1e293b;color:#f8fafc;border:1px solid #334155}
.foot{text-align:center;font-size:12px;color:#64748b;padding:4px 0 12px}
.foot a{color:#38bdf8;text-decoration:none}
</style></head><body>)rawliteral";

  html += "<div class='top'><div><div class='top-t'>Senergy SE 4K · JK-BMS</div><div class='top-s'>" + sysMsg + "</div></div><span class='ip-tag'>" + ipNow + "</span></div>";

  html += "<div class='scene'><div class='scene-head'><div class='state-txt'>" + batStateText + "</div><div class='src-txt'>" + powerSourceLabel + " (OK:" + String(iotOkCount) + "/ERR:" + String(iotErrCount) + ")</div></div>";

  // Sơ đồ 3D isometric mô phỏng ảnh mẫu
  html += R"rawliteral(<svg viewBox="0 0 420 265" xmlns="http://www.w3.org/2000/svg">
  <defs>
    <polygon id="tile" points="210,72 340,147 210,222 80,147" fill="none" stroke="#1e3a5f" stroke-width="1"/>
  </defs>
  <!-- Nền lưới 3D -->
  <polygon points="210,66 355,149 210,232 65,149" fill="#0b1528" stroke="#1e293b" stroke-width="1.2"/>
  <line x1="137" y1="107" x2="282" y2="190" stroke="#162844" stroke-width="1"/>
  <line x1="282" y1="107" x2="137" y2="190" stroke="#162844" stroke-width="1"/>

  <!-- Cột điện lưới bên trái -->
  <line x1="78" y1="68" x2="78" y2="152" stroke="#64748b" stroke-width="3"/>
  <line x1="64" y1="82" x2="92" y2="82" stroke="#64748b" stroke-width="2.5"/>
  <line x1="68" y1="96" x2="88" y2="96" stroke="#64748b" stroke-width="2"/>

  <!-- Ngôi nhà 3D ở giữa -->
  <polygon points="150,122 210,88 270,122 270,172 210,206 150,172" fill="#1e293b" stroke="#334155" stroke-width="1.5"/>
  <!-- Mái nhà & dàn pin mặt trời -->
  <polygon points="142,118 210,78 278,118 210,156" fill="#0f294a" stroke="#38bdf8" stroke-width="1.5"/>
  <line x1="168" y1="103" x2="236" y2="141" stroke="#60a5fa" stroke-width="1"/>
  <line x1="190" y1="90" x2="258" y2="128" stroke="#60a5fa" stroke-width="1"/>
  <line x1="165" y1="129" x2="233" y2="91" stroke="#60a5fa" stroke-width="1"/>
  <!-- Cửa sổ nhà -->
  <polygon points="166,144 182,153 182,167 166,158" fill="#0f172a" stroke="#475569"/>
  <polygon points="236,144 252,135 252,149 236,158" fill="#f59e0b" opacity="0.75"/>

  <!-- Tủ pin lưu trữ 3D bên phải dưới -->
  <polygon points="274,154 304,137 334,154 334,196 304,213 274,196" fill="#132238" stroke="#10b981" stroke-width="1.5"/>
  <rect x="284" y="162" width="14" height="6" rx="1" fill="#34d399"/>
  <rect x="284" y="172" width="14" height="6" rx="1" fill="#34d399"/>
  <circle cx="322" cy="164" r="3" fill="#34d399"/>

  <!-- Đường dây điện chạy năng lượng -->
  <path d="M210,118 L210,145" class="flow-pv"/>
  <path d="M78,152 L115,173 L165,145" class="flow-grid"/>
  <path d="M245,172 L274,172" class="flow-bat"/>
  <path d="M270,148 L335,112" class="flow-load"/>
)rawliteral";

  // Số liệu hiển thị quanh mô hình 3D
  html += "<text x='210' y='36' text-anchor='middle' class='metric-big'>" + String(pvW) + " <tspan font-size='12'>W</tspan></text>";
  html += "<text x='210' y='50' text-anchor='middle' class='metric-sub' fill='#facc15'>MẶT TRỜI</text>";

  html += "<text x='62' y='118' text-anchor='middle' class='metric-big'>" + String(gridAbs) + " <tspan font-size='12'>W</tspan></text>";
  html += "<text x='62' y='132' text-anchor='middle' class='metric-sub' fill='#38bdf8'>" + gridLabel + "</text>";

  html += "<text x='360' y='100' text-anchor='middle' class='metric-big'>" + String(loadW) + " <tspan font-size='12'>W</tspan></text>";
  html += "<text x='360' y='114' text-anchor='middle' class='metric-sub' fill='#fb7185'>TẢI</text>";

  html += "<text x='304' y='238' text-anchor='middle' class='soc-big'>" + String(jkSoc) + "<tspan font-size='13'>%</tspan></text>";
  html += "<text x='304' y='253' text-anchor='middle' class='metric-sub' fill='#34d399'>PIN · " + String(jkVolt, 1) + "V · " + String(jkCurr, 1) + "A</text>";
  html += "</svg></div>";

  // Thanh trạng thái nhanh BMS UART (16/17), CAN (5/4), Lịch xả
  html += "<div class='mini-bar'>";
  html += "<div class='m-box'><div class='k'>JK-BMS 16/17</div><div class='v'>" + String(bmsUartOnline ? "OK" : "WAIT") + " (" + String(bmsUartRxBytes) + "B)</div></div>";
  html += "<div class='m-box'><div class='k'>CAN 5/4</div><div class='v'>" + String(bmsCanOnline ? "OK" : "WAIT") + " (R:" + String(canRxCount) + "/T:" + String(canTxCount) + ")</div></div>";
  html += "<div class='m-box'><div class='k'>Lịch xả hiện tại</div><div class='v'>" + String(activeDisLimitW) + " W</div></div>";
  html += "</div>";

  // Form sạc/xả & lịch xả
  html += "<div class='card'><div class='card-h'>Cài đặt Pin &amp; Lịch xả (7h–16h / 16h–7h)</div><form method='POST' action='/save_bms'>";
  html += "<div class='row'><label>Áp sạc đầy (V)</label><input name='chg_v' value='" + String(chargeVolt, 1) + "'></div>";
  html += "<div class='row'><label>Dòng sạc tối đa (A)</label><input name='chg_a' value='" + String(maxChargeAmp, 1) + "'></div>";
  html += "<div class='row'><label>Áp ngắt xả (V)</label><input name='cut_v' value='" + String(cutOffVolt, 1) + "'></div>";
  html += "<div class='row'><label>Dòng xả tối đa (A)</label><input name='dis_a' value='" + String(maxDisAmp, 1) + "'></div>";
  html += "<div class='row'><label>Xả 7h - 16h (W)</label><input name='sch_day' value='" + String(schedDayW) + "'></div>";
  html += "<div class='row'><label>Xả 16h - 7h (W)</label><input name='sch_ngt' value='" + String(schedNightW) + "'></div>";
  html += "<div class='row'><label>Tự theo khung giờ</label><select name='sch_en'><option value='1'" + String(autoScheduleEn ? " selected" : "") + ">Bật</option><option value='0'" + String(!autoScheduleEn ? " selected" : "") + ">Tắt</option></select></div>";
  html += "<button class='btn btn-g' type='submit'>Lưu &amp; Gửi CAN</button></form></div>";

  // Form IP IoT & Wi-Fi
  html += "<div class='card'><div class='card-h'>IP Bên IoT &amp; Wi-Fi</div><form method='POST' action='/save_net'>";
  html += "<div class='row'><label>IP Bên IoT</label><input name='iot_ip' value='" + iotIpStr + "'></div>";
  html += "<div class='row'><label>Wi-Fi SSID</label><input name='ssid' value='" + wifiSsid + "'></div>";
  html += "<div class='row'><label>Wi-Fi Pass</label><input type='password' name='pass' value='" + wifiPass + "'></div>";
  html += "<button class='btn btn-b' type='submit'>Lưu IP IoT &amp; Wi-Fi</button></form></div>";

  html += "<div class='foot'>OTA: <a href='/update'>/update</a> · Tự làm mới 3s</div>";
  html += "<script>setInterval(function(){var a=document.activeElement;if(a&&a.tagName!=='INPUT'&&a.tagName!=='SELECT')location.reload();},3000);</script></body></html>";
  return html;
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8", buildHtml());
}

void handleSaveBms() {
  if (server.hasArg("chg_v")) chargeVolt = server.arg("chg_v").toFloat();
  if (server.hasArg("chg_a")) maxChargeAmp = server.arg("chg_a").toFloat();
  if (server.hasArg("cut_v")) cutOffVolt = server.arg("cut_v").toFloat();
  if (server.hasArg("dis_a")) maxDisAmp = server.arg("dis_a").toFloat();
  if (server.hasArg("sch_day")) schedDayW = server.arg("sch_day").toInt();
  if (server.hasArg("sch_ngt")) schedNightW = server.arg("sch_ngt").toInt();
  if (server.hasArg("sch_en")) autoScheduleEn = (server.arg("sch_en").toInt() == 1);

  saveBmsPrefs();
  updateDischargeSchedule();
  sendJkBmsCanFrames();
  sysMsg = "Đã lưu & gửi CAN";
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleSaveNet() {
  if (server.hasArg("iot_ip")) iotIpStr = server.arg("iot_ip");
  if (server.hasArg("ssid")) wifiSsid = server.arg("ssid");
  if (server.hasArg("pass")) wifiPass = server.arg("pass");
  iotIpStr.trim();
  saveNetPrefs();
  setupNetwork();
  pollPowerMetrics();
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
      server.send(500, "text/plain; charset=utf-8", "Lỗi OTA");
    }
  }
}

void setup() {
  Serial.begin(115200);
  loadPrefs();
  initJkBmsUart();
  initCanBus();
  setupNetwork();
  updateDischargeSchedule();
  sendJkBmsCanFrames();
  requestJkBmsUartPoll();
  pollPowerMetrics();

  server.on("/", handleRoot);
  server.on("/save_bms", HTTP_POST, handleSaveBms);
  server.on("/save_net", HTTP_POST, handleSaveNet);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain", Update.hasError() ? "FAIL" : "OK");
  }, handleUpdateUpload);
  server.begin();
}

uint32_t lastPollMs = 0;
uint32_t lastCanSendMs = 0;
uint32_t lastBmsReqMs = 0;

void loop() {
  server.handleClient();
  pollJkBmsUart();
  pollCanFrames();

  if (millis() - lastPollMs >= 4000) {
    lastPollMs = millis();
    pollPowerMetrics();
    updateDischargeSchedule();
  }
  if (millis() - lastBmsReqMs >= 2000) {
    lastBmsReqMs = millis();
    requestJkBmsUartPoll();
  }
  if (millis() - lastCanSendMs >= 2000) {
    lastCanSendMs = millis();
    sendJkBmsCanFrames();
  }
}
