// ==========================================
// ESP32 #2: JK-BMS UART + CAN PYLON 500KBPS + PHÁT IP ĐỘNG UDP + OTA
// ==========================================
#include <cmath>
#include <cstdio>
#include <cstring>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include "driver/twai.h"
#include "esp_err.h"

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";
const char* AP_SSID = "ESP32_BmsCanNode";
const char* AP_PASS = "12345678";

const uint16_t      UDP_DISCOVERY_PORT = 4210;
const unsigned long UDP_BEACON_MS      = 3000;
const unsigned long POLL_MS            = 2000;
const unsigned long CAN_MS             = 1000;

#define BMS_RX_PIN    16
#define BMS_TX_PIN    17
#define BMS_BAUD      115200
#define CAN_TX_PIN    GPIO_NUM_5
#define CAN_RX_PIN    GPIO_NUM_4
#define CAN_BAUD_KBPS 500

HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;
WiFiUDP udp;

static inline int minI(int a, int b) { return (a < b) ? a : b; }
static inline int maxI(int a, int b) { return (a > b) ? a : b; }
static inline int clampI(int v, int lo, int hi) { return maxI(lo, minI(hi, v)); }
static inline float minF(float a, float b) { return (a < b) ? a : b; }
static inline float clampF(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }
static inline void putLe16(uint8_t* p, int16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }

struct NodeState {
  float batV = 0.0f, batA = 0.0f, batW = 0.0f;
  int   soc = 0;
  float cellV[8] = {0};
  float cellDeltaMv = 0.0f, packTempC = 25.0f;
  float bmsPackOvpV = 28.4f, bmsPackUvpV = 24.0f;
  float bmsReadChgMaxA = 100.0f, bmsReadDisMaxA = 100.0f;
  bool  bmsMosChgOn = true, bmsMosDisOn = true;

  float batNominalAh = 280.0f, chargeVoltV = 28.0f;
  int   chargeAh = 70;
  float invDischargeCutV = 24.0f, bmsMaxChargeA = 100.0f, bmsMaxDischargeA = 100.0f;
  bool  invertBatSign = true;

  bool   bmsConnected = false, canReady = false, canTxOk = false;
  String canStateLabel = "CHƯA KHỞI TẠO", canLastErr = "NONE";
  uint32_t canTxCount = 0, canErrCount = 0, canTxErrCnt = 0, canRxErrCnt = 0;

  String wifiSsid = "", wifiPass = "", activeIp = "";
  bool   staConnected = false;
};

NodeState st;
volatile bool otaBusy = false;
unsigned long lastPoll = 0, lastWifiRetry = 0, lastUdpBeacon = 0;

const char* twaiStateToStr(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default:                    return "UNKNOWN";
  }
}

void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;
  float mn = 99.0f, mx = 0.0f;
  bool foundCell = false, found0x8A = false;
  uint8_t raw0x8A = 0;
  size_t i = 0;
  while (i + 2 < len) {
    uint8_t tag = buf[i];
    if (tag == 0x79) {
      uint8_t byteLen = buf[i + 1];
      int nCells = minI(8, (int)(byteLen / 3));
      if (nCells > 0 && byteLen <= 96 && (i + 2 + (size_t)byteLen) <= len) {
        for (int c = 0; c < nCells; c++) {
          size_t pos = i + 2 + (size_t)c * 3;
          float v = (((uint16_t)buf[pos + 1] << 8) | buf[pos + 2]) / 1000.0f;
          if (v > 0.5f && v < 5.0f) { st.cellV[c] = v; foundCell = true; if (v < mn) mn = v; if (v > mx) mx = v; }
        }
        i += (size_t)(2 + byteLen);
      } else i += 1;
    } else if (tag == 0x80) { int16_t t = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]); if (t > -40 && t < 150) st.packTempC = (float)t; i += 3; }
    else if (tag == 0x83) { float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f; if (v > 10.0f && v < 120.0f) st.batV = v; i += 3; }
    else if (tag == 0x84) { uint16_t u = ((uint16_t)buf[i + 1] << 8) | buf[i + 2]; float a = (float)(u & 0x7FFF) * 0.01f; if (u & 0x8000) a = -a; if (st.invertBatSign) a = -a; if (std::fabs(a) <= 300.0f) st.batA = a; i += 3; }
    else if (tag == 0x85) { if (buf[i + 1] <= 100) st.soc = (int)buf[i + 1]; i += 2; }
    else if (tag == 0x8A) { if (buf[i + 1] <= 0x07) { raw0x8A = buf[i + 1]; found0x8A = true; } i += 2; }
    else if (tag == 0x8E) { float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f; if (v > 20.0f && v < 32.0f) st.bmsPackOvpV = v; i += 3; }
    else if (tag == 0x97) { uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2]; if (a > 0 && a <= 300) st.bmsReadChgMaxA = (float)a; i += 3; }
    else if (tag == 0x99) { uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2]; if (a > 0 && a <= 300) st.bmsReadDisMaxA = (float)a; i += 3; }
    else i += 1;
  }
  if (found0x8A) { st.bmsMosChgOn = (raw0x8A & 0x01) != 0; st.bmsMosDisOn = (raw0x8A & 0x02) != 0; }
  if (foundCell && mx >= mn) st.cellDeltaMv = (mx - mn) * 1000.0f;
  if (st.batV > 1.0f) st.batW = st.batV * st.batA;
}

void pollJKBMS() {
  uint8_t req[21] = { 0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00, 0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00, 0x01, 0x29 };
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(req, sizeof(req)); SerialBMS.flush();
  uint8_t buf[350]; size_t len = 0; unsigned long t0 = millis();
  while (len < sizeof(buf) && (millis() - t0) < 130) { if (SerialBMS.available()) { buf[len++] = SerialBMS.read(); t0 = millis(); } }
  if (len >= 60 && buf[0] == 0x4E && buf[1] == 0x57) { st.bmsConnected = true; parseJKPacket(buf, len); }
  else st.bmsConnected = false;
}

bool initCanBus() {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_cfg.tx_queue_len = 16; g_cfg.rx_queue_len = 16;
  twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_500KBITS();
  if (twai_driver_install(&g_cfg, &t_cfg, &f_cfg) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  st.canStateLabel = "ĐANG PHÁT PYLON"; st.canLastErr = "OK"; return true;
}

void canSendFrame(uint32_t id, const uint8_t* d, uint8_t len, bool* anyFail) {
  twai_message_t m = {}; m.identifier = id; m.data_length_code = len; memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) st.canTxCount++;
  else { st.canErrCount++; if (anyFail) *anyFail = true; }
}

void sendCanFrames() {
  if (!st.canReady) return;
  twai_message_t rx; int drained = 0;
  while (drained++ < 10 && twai_receive(&rx, 0) == ESP_OK) {}
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) return;
  st.canTxErrCnt = info.tx_error_counter; st.canRxErrCnt = info.rx_error_counter;
  if (info.state == TWAI_STATE_BUS_OFF) { st.canTxOk = false; twai_initiate_recovery(); return; }
  if (info.state == TWAI_STATE_STOPPED) { st.canTxOk = false; twai_start(); return; }

  float chgV = (st.bmsPackOvpV > 20.0f) ? st.bmsPackOvpV : st.chargeVoltV;
  float disV = st.invDischargeCutV;
  float chgA = st.bmsConnected ? minF((float)st.chargeAh, st.bmsReadChgMaxA) : (float)st.chargeAh;
  float disA = st.bmsConnected ? minF(st.bmsMaxDischargeA, st.bmsReadDisMaxA) : st.bmsMaxDischargeA;

  bool anyFail = false; uint8_t d[8];
  memset(d, 0, 8); putLe16(&d[0], (int16_t)std::lround(clampF(chgV, 20.0f, 30.0f) * 10.0f)); putLe16(&d[2], (int16_t)std::lround(clampF(chgA, 0.0f, 200.0f) * 10.0f));
  putLe16(&d[4], (int16_t)std::lround(clampF(disA, 0.0f, 200.0f) * 10.0f)); putLe16(&d[6], (int16_t)std::lround(clampF(disV, 18.0f, 28.0f) * 10.0f));
  canSendFrame(0x351, d, 8, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8); putLe16(&d[0], (int16_t)clampI(st.soc, 1, 100)); putLe16(&d[2], 100);
  canSendFrame(0x355, d, 4, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  float packV = (st.batV > 10.0f) ? st.batV : 25.6f;
  memset(d, 0, 8); putLe16(&d[0], (int16_t)std::lround(packV * 100.0f)); putLe16(&d[2], (int16_t)std::lround(st.batA * 10.0f)); putLe16(&d[4], (int16_t)std::lround(st.packTempC * 10.0f));
  canSendFrame(0x356, d, 6, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8); d[4] = 1; d[5] = 'P'; d[6] = 'N';
  canSendFrame(0x359, d, 7, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8); if (chgA > 0.1f) d[0] |= 0x80; if (disA > 0.1f) d[0] |= 0x40;
  canSendFrame(0x35C, d, 2, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  const uint8_t pylonName[8] = {'P', 'Y', 'L', 'O', 'N', ' ', ' ', ' '};
  canSendFrame(0x35E, pylonName, 8, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8); putLe16(&d[0], (int16_t)std::lround(st.batNominalAh));
  canSendFrame(0x379, d, 8, &anyFail);

  st.canTxOk = !anyFail;
  st.canLastErr = !anyFail ? ("OK (" + String(twaiStateToStr(info.state)) + ")") : "TX_FAIL";
  st.canStateLabel = !anyFail ? "ĐANG PHÁT PYLON" : "LỖI GỬI KHUNG";
}

void canTaskCode(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) { if (!otaBusy && st.canReady) sendCanFrames(); vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CAN_MS)); }
}

void broadcastIpBeacon(unsigned long now, bool force = false) {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!force && (now - lastUdpBeacon) < UDP_BEACON_MS) return;
  lastUdpBeacon = now;

  IPAddress localIp = WiFi.localIP();
  IPAddress subnet  = WiFi.subnetMask();
  IPAddress bcastIp(
    (localIp[0] & subnet[0]) | (~subnet[0] & 0xFF),
    (localIp[1] & subnet[1]) | (~subnet[1] & 0xFF),
    (localIp[2] & subnet[2]) | (~subnet[2] & 0xFF),
    (localIp[3] & subnet[3]) | (~subnet[3] & 0xFF)
  );

  String pkt = "BMS_NODE_IP:" + localIp.toString();
  udp.beginPacket(bcastIp, UDP_DISCOVERY_PORT);
  udp.print(pkt);
  udp.endPacket();
}

void loadCfg() {
  prefs.begin("node2_cfg", true);
  st.chargeVoltV = prefs.getFloat("chg_v", 28.0f); st.chargeAh = clampI((int)prefs.getInt("chg_ah", 70), 10, 100);
  st.invDischargeCutV = clampF(prefs.getFloat("cut_v", 24.0f), 18.0f, 28.5f);
  st.bmsMaxChargeA = clampF(prefs.getFloat("ca", 100.0f), 0.0f, 200.0f);
  st.bmsMaxDischargeA = clampF(prefs.getFloat("da", 100.0f), 0.0f, 200.0f);
  st.invertBatSign = prefs.getBool("inv_s", true);
  st.wifiSsid = prefs.getString("ssid", DEFAULT_WIFI_SSID); st.wifiPass = prefs.getString("pass", DEFAULT_WIFI_PASS);
  prefs.end();
}

void saveCfg() {
  prefs.begin("node2_cfg", false);
  prefs.putFloat("chg_v", st.chargeVoltV); prefs.putInt("chg_ah", st.chargeAh);
  prefs.putFloat("cut_v", st.invDischargeCutV); prefs.putFloat("ca", st.bmsMaxChargeA);
  prefs.putFloat("da", st.bmsMaxDischargeA); prefs.putBool("inv_s", st.invertBatSign);
  prefs.end();
}

void initWifi() {
  WiFi.persistent(false); WiFi.setSleep(false); WiFi.setAutoReconnect(true);
  WiFi.mode(WIFI_AP_STA); WiFi.softAP(AP_SSID, AP_PASS);
  st.activeIp = WiFi.softAPIP().toString();
  WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 5000) { server.handleClient(); delay(50); }
  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true; st.activeIp = WiFi.localIP().toString();
    broadcastIpBeacon(millis(), true);
  }
}

void setupWeb() {
  server.on("/api/bms", HTTP_GET, []() {
    char buf[512];
    snprintf(buf, sizeof(buf),
      "{\"bms_ok\":%d,\"can_ok\":%d,\"can_state\":\"%s\",\"can_err\":\"%s\",\"can_tx\":%lu,\"can_err_cnt\":%lu,\"tec\":%lu,\"rec\":%lu,"
      "\"soc\":%d,\"bat_v\":%.2f,\"bat_a\":%.2f,\"bat_w\":%.1f,\"delta_mv\":%.0f,\"temp_c\":%.1f,\"mos_chg\":%d,\"mos_dis\":%d,"
      "\"c1\":%.3f,\"c2\":%.3f,\"c3\":%.3f,\"c4\":%.3f,\"c5\":%.3f,\"c6\":%.3f,\"c7\":%.3f,\"c8\":%.3f}",
      st.bmsConnected ? 1 : 0, st.canTxOk ? 1 : 0, st.canStateLabel.c_str(), st.canLastErr.c_str(),
      (unsigned long)st.canTxCount, (unsigned long)st.canErrCount, (unsigned long)st.canTxErrCnt, (unsigned long)st.canRxErrCnt,
      st.soc, st.batV, st.batA, st.batW, st.cellDeltaMv, st.packTempC, st.bmsMosChgOn ? 1 : 0, st.bmsMosDisOn ? 1 : 0,
      st.cellV[0], st.cellV[1], st.cellV[2], st.cellV[3], st.cellV[4], st.cellV[5], st.cellV[6], st.cellV[7]);
    server.send(200, "application/json; charset=utf-8", buf);
  });

  server.on("/api/cfg", HTTP_GET, []() {
    if (server.hasArg("chg_v")) st.chargeVoltV = server.arg("chg_v").toFloat();
    if (server.hasArg("chg_ah")) st.chargeAh = server.arg("chg_ah").toInt();
    if (server.hasArg("cut_v")) st.invDischargeCutV = server.arg("cut_v").toFloat();
    if (server.hasArg("ca")) st.bmsMaxChargeA = server.arg("ca").toFloat();
    if (server.hasArg("da")) st.bmsMaxDischargeA = server.arg("da").toFloat();
    if (server.hasArg("inv")) st.invertBatSign = (server.arg("inv").toInt() != 0);
    saveCfg();
    server.send(200, "text/plain", "OK");
  });

  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8",
      "<body style='font-family:sans-serif;background:#070c17;color:#f1f5f9;padding:16px'>"
      "<h3>ESP32 #2 · JK-BMS & CAN Node (DHCP + Auto IP)</h3>"
      "<p>IP động hiện tại: <b>" + st.activeIp + "</b> · BMS: <b>" + String(st.bmsConnected ? "OK" : "CHỜ") + "</b> · CAN: <b>" + st.canStateLabel + "</b></p>"
      "<p>ESP32 #2 tự phát IP động qua UDP port 4210 để ESP32 #1 tự bắt và hiển thị lên Web gộp.</p>"
      "<form method='POST' action='/update' enctype='multipart/form-data'><b>OTA ESP32 #2 (.bin)</b><br><input type='file' name='update' accept='.bin' required><br><br><button type='submit'>Nạp OTA</button></form>"
      "</body>");
  });

  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError() && Update.isFinished(); otaBusy = false;
    server.send(200, "text/plain", ok ? "OTA OK" : String(Update.errorString()));
    if (ok) { delay(800); ESP.restart(); }
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) { otaBusy = true; Update.abort(); if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaBusy = false; }
    else if (up.status == UPLOAD_FILE_WRITE) { if (Update.isRunning()) Update.write(up.buf, up.currentSize); }
    else if (up.status == UPLOAD_FILE_END) { if (Update.isRunning()) Update.end(true); otaBusy = false; }
    else if (up.status == UPLOAD_FILE_ABORTED) { Update.abort(); otaBusy = false; }
  });
  server.begin();
}

void setup() {
  Serial.begin(115200);
  loadCfg(); initWifi(); setupWeb();
  SerialBMS.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);
  st.canReady = initCanBus();
  if (st.canReady) xTaskCreatePinnedToCore(canTaskCode, "CanPylonTask", 4096, nullptr, 3, nullptr, 0);
}

void loop() {
  server.handleClient();
  unsigned long now = millis();
  if (otaBusy) { delay(1); return; }
  if (WiFi.status() != WL_CONNECTED && (now - lastWifiRetry >= 15000)) {
    lastWifiRetry = now; WiFi.disconnect(); WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  }
  st.staConnected = (WiFi.status() == WL_CONNECTED);
  st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  if (st.staConnected) broadcastIpBeacon(now, false);
  if (now - lastPoll >= POLL_MS) { lastPoll = now; pollJKBMS(); }
}
