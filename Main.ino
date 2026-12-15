#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Update.h>
#include <time.h>
#include "driver/twai.h"

// ===== CẤU HÌNH MẠNG, DONGLE & CAN =====
static const char* DEFAULT_SSID = "TUAN BIEN";
static const char* DEFAULT_PASS = "76767676";

static const IPAddress STATIC_IP(192, 168, 1, 2);
static const IPAddress STATIC_GW(192, 168, 1, 1);
static const IPAddress STATIC_SN(255, 255, 255, 0);
static const IPAddress STATIC_DNS(8, 8, 8, 8);

static const IPAddress DONGLE_IP(192, 168, 1, 54);
static const uint16_t DONGLE_PORT = 502;
static const uint8_t MODBUS_UNIT_ID = 1;

static const char* AP_SSID = "Senergy_Setup";
static const char* AP_PASS = "12345678";

static const gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static const gpio_num_t CAN_RX_PIN = GPIO_NUM_4;

Preferences prefs;
WebServer server(80);

String wifiSsid = "";
String wifiPass = "";

// Cấu hình sạc / xả & lịch xả (lưu Flash)
float chargeVolt = 28.0f;
float maxChargeAmp = 70.0f;
float cutOffVolt = 24.0f;
float maxDisAmp = 70.0f;
int schedDayW = 0;        // 7h - 16h (W)
int schedNightW = 1700;   // 16h - 7h hôm sau (W)
int activeDisLimitW = 0;
bool autoScheduleEn = true;

// Trạng thái CAN & BMS
bool canDriverOk = false;
bool bmsCanOnline = false;
uint32_t canRxCount = 0;
uint32_t canTxCount = 0;
uint32_t lastCanRxMs = 0;
float bmsVolt = 27.0f;
float bmsCurr = 0.0f;
int bmsSoc = 56;

// Trạng thái Dongle ModbusTCP
uint32_t tcpReqCount = 0;
uint32_t tcpOkCount = 0;
uint32_t tcpErrCount = 0;
bool dongleOnline = false;
int pvW = 0;
int gridW = 0;
int loadW = 0;
String opStatus = "Sẵn sàng";

int16_t scalePowerW(uint16_t raw) {
  int16_t s = (int16_t)raw;
  if (abs((int)s) > 6000) {
    return (int16_t)(s / 10);
  }
  return s;
}

bool readDongleRegOnce(uint16_t regAddr, uint16_t count, uint16_t* outRegs) {
  if (count == 0 || count > 8 || WiFi.status() != WL_CONNECTED) return false;

  WiFiClient client;
  client.setTimeout(1500);
  if (!client.connect(DONGLE_IP, DONGLE_PORT, 1500)) {
    client.stop();
    return false;
  }

  static uint16_t transId = 1;
  uint16_t tid = transId++;
  uint8_t req[12];
  req[0] = (uint8_t)(tid >> 8);
  req[1] = (uint8_t)(tid & 0xFF);
  req[2] = 0x00;
  req[3] = 0x00;
  req[4] = 0x00;
  req[5] = 0x06;
  req[6] = MODBUS_UNIT_ID;
  req[7] = 0x03;
  req[8] = (uint8_t)(regAddr >> 8);
  req[9] = (uint8_t)(regAddr & 0xFF);
  req[10] = (uint8_t)(count >> 8);
  req[11] = (uint8_t)(count & 0xFF);

  if (client.write(req, 12) != 12) {
    client.stop();
    return false;
  }

  size_t expectedLen = 9 + (size_t)count * 2;
  uint8_t resp[64];
  size_t got = 0;
  uint32_t t0 = millis();

  while (millis() - t0 < 1500) {
    while (client.available() && got < sizeof(resp)) {
      resp[got++] = (uint8_t)client.read();
    }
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
  tcpReqCount++;
  uint16_t v = 0;
  for (int attempt = 0; attempt < 2; attempt++) {
    if (readDongleRegOnce(regAddr, 1, &v)) {
      *outVal = v;
      tcpOkCount++;
      dongleOnline = true;
      return true;
    }
    delay(120);
  }
  tcpErrCount++;
  return false;
}

void pollDongle() {
  uint16_t rPv = 0, rGrid = 0, rLoad = 0;
  bool okPv = readDongleReg(0x1327, &rPv);
  delay(120);
  bool okGrid = readDongleReg(0x1333, &rGrid);
  delay(120);
  bool okLoad = readDongleReg(0x1337, &rLoad);

  if (okPv) pvW = scalePowerW(rPv);
  if (okGrid) gridW = scalePowerW(rGrid);
  if (okLoad) loadW = scalePowerW(rLoad);

  if (!okPv && !okGrid && !okLoad && tcpOkCount == 0) {
    dongleOnline = false;
  }
}

void initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  canDriverOk = (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK);
}

void sendBmsLimitsCan() {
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

  twai_message_t msg351;
  memset(&msg351, 0, sizeof(msg351));
  msg351.identifier = 0x351;
  msg351.extd = 0;
  msg351.data_length_code = 8;
  msg351.data[0] = (uint8_t)(chgV10 & 0xFF);
  msg351.data[1] = (uint8_t)(chgV10 >> 8);
  msg351.data[2] = (uint8_t)(chgA10 & 0xFF);
  msg351.data[3] = (uint8_t)(chgA10 >> 8);
  msg351.data[4] = (uint8_t)(disA10 & 0xFF);
  msg351.data[5] = (uint8_t)(disA10 >> 8);
  msg351.data[6] = (uint8_t)(cutV10 & 0xFF);
  msg351.data[7] = (uint8_t)(cutV10 >> 8);
  if (twai_transmit(&msg351, pdMS_TO_TICKS(50)) == ESP_OK) {
    canTxCount++;
  }

  uint16_t disW = (uint16_t)constrain(activeDisLimitW, 0, 10000);
  twai_message_t msg380;
  memset(&msg380, 0, sizeof(msg380));
  msg380.identifier = 0x380;
  msg380.extd = 0;
  msg380.data_length_code = 4;
  msg380.data[0] = (uint8_t)(disW & 0xFF);
  msg380.data[1] = (uint8_t)(disW >> 8);
  msg380.data[2] = autoScheduleEn ? 1 : 0;
  msg380.data[3] = 0;
  if (twai_transmit(&msg380, pdMS_TO_TICKS(50)) == ESP_OK) {
    canTxCount++;
  }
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
      bmsSoc = constrain(socVal, 0, 100);
    } else if (rx.identifier == 0x356 && rx.data_length_code >= 4) {
      uint16_t uV = (uint16_t)rx.data[0] | ((uint16_t)rx.data[1] << 8);
      int16_t sI = (int16_t)((uint16_t)rx.data[2] | ((uint16_t)rx.data[3] << 8));
      bmsVolt = uV / 100.0f;
      bmsCurr = sI / 10.0f;
    }
  }

  if (lastCanRxMs == 0 || (millis() - lastCanRxMs > 8000)) {
    bmsCanOnline = false;
  }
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
  prefs.begin("senergy_dongle", true);
  wifiSsid = prefs.getString("ssid", DEFAULT_SSID);
  wifiPass = prefs.getString("pass", DEFAULT_PASS);
  if (wifiSsid.length() == 0) wifiSsid = DEFAULT_SSID;
  if (wifiPass.length() == 0) wifiPass = DEFAULT_PASS;

  chargeVolt = prefs.getFloat("chg_v", 28.0f);
  maxChargeAmp = prefs.getFloat("chg_a", 70.0f);
  cutOffVolt = prefs.getFloat("cut_v", 24.0f);
  maxDisAmp = prefs.getFloat("dis_a", 70.0f);
  schedDayW = prefs.getInt("sch_day", 0);
  schedNightW = prefs.getInt("sch_ngt", 1700);
  autoScheduleEn = prefs.getBool("sch_en", true);
  prefs.end();
}

void saveBmsCanPrefs() {
  prefs.begin("senergy_dongle", false);
  prefs.putFloat("chg_v", chargeVolt);
  prefs.putFloat("chg_a", maxChargeAmp);
  prefs.putFloat("cut_v", cutOffVolt);
  prefs.putFloat("dis_a", maxDisAmp);
  prefs.putInt("sch_day", schedDayW);
  prefs.putInt("sch_ngt", schedNightW);
  prefs.putBool("sch_en", autoScheduleEn);
  prefs.end();
}

void saveWifiPrefs() {
  prefs.begin("senergy_dongle", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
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
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(250);
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    opStatus = "Wi-Fi OK @ " + WiFi.localIP().toString();
  } else {
    opStatus = "Chưa nối Wi-Fi · AP " + String(AP_SSID) + " (192.168.4.1)";
  }
}

String buildHtml() {
  String ipNow = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  float kwBat = (bmsVolt * bmsCurr) / 1000.0f;

  String h = R"rawliteral(<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>3D Senergy Dongle &amp; CAN BMS</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#070d19;color:#f1f5f9;font-family:system-ui,-apple-system,sans-serif;padding:12px}
.card{background:#0f172a;border:1px solid #1e293b;border-radius:16px;padding:15px;margin-bottom:12px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}
.pill{background:#111c33;border:1px solid #2563eb;color:#7dd3fc;border-radius:999px;padding:4px 10px;font-size:12px}
.iso-stage{background:radial-gradient(circle at 50% 20%,#162544,#070c17);border:1px solid #1e293b;border-radius:14px;padding:14px;perspective:900px;overflow:hidden}
.iso-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:14px;transform:rotateX(22deg) rotateZ(-14deg);transform-style:preserve-3d;margin:8px 0}
.cube3d{background:linear-gradient(145deg,#172554,#0f172a);border:1px solid #38bdf8;border-radius:14px;padding:12px;box-shadow:0 12px 24px rgba(2,6,23,.75),inset 0 1px 0 rgba(255,255,255,.15)}
.cube3d.pv{border-color:#facc15}
.cube3d.bat{border-color:#22c55e}
.cube3d.grid{border-color:#60a5fa}
.cube3d.load{border-color:#f472b6}
.c-title{font-size:11px;text-transform:uppercase;letter-spacing:.6px;color:#94a3b8}
.c-val{font-size:19px;font-weight:800;margin-top:4px}
.c-sub{font-size:11px;color:#cbd5e1;margin-top:2px}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}
.box{background:#111827;border:1px solid #1f2937;border-radius:12px;padding:10px;text-align:center}
.val{font-size:18px;font-weight:800;margin-top:3px}
.sub{font-size:12px;color:#94a3b8}
.row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;gap:8px}
.row label{font-size:13px;color:#cbd5e1}
input,select{background:#090f1d;color:#f8fafc;border:1px solid #334155;border-radius:9px;padding:8px 10px;width:52%}
button{width:100%;border:none;border-radius:11px;padding:11px;font-weight:700;font-size:14px;cursor:pointer;margin-top:8px}
.btn-blue{background:#0284c7;color:#fff}
.btn-slate{background:#334155;color:#fff}
.mono{background:#070b14;border:1px solid #1e293b;border-radius:10px;padding:9px;font-family:monospace;font-size:12px;color:#cbd5e1}
</style></head><body>)rawliteral";

  h += "<div class='card'><div class='top'><b>3D Dongle 192.168.1.54 &amp; CAN BMS</b><span class='pill'>" + ipNow + "</span></div>";
  h += "<div class='mono'>" + opStatus +
       "<br>Dongle TCP REQ:" + String(tcpReqCount) + " OK:" + String(tcpOkCount) + " ERR:" + String(tcpErrCount) + " (" + String(dongleOnline ? "ONLINE" : "WAIT") + ")" +
       "<br>CAN RX:" + String(canRxCount) + " TX:" + String(canTxCount) + " | " + String(bmsCanOnline ? "BMS OK" : "BMS WAIT") + "</div>";

  h += "<div class='iso-stage'><div class='iso-grid'>";
  h += "<div class='cube3d pv'><div class='c-title'>Mặt trời (PV)</div><div class='c-val'>" + String(pvW) + " W</div><div class='c-sub'>Dongle .54</div></div>";
  h += "<div class='cube3d bat'><div class='c-title'>Pin 8S · JK-BMS</div><div class='c-val'>" + String(bmsSoc) + "%</div><div class='c-sub'>" + String(bmsVolt, 1) + "V · " + String(bmsCurr, 1) + "A (" + String(kwBat, 2) + "kW)</div></div>";
  h += "<div class='cube3d grid'><div class='c-title'>Điện lưới</div><div class='c-val'>" + String(gridW) + " W</div><div class='c-sub'>Xả cho phép: " + String(activeDisLimitW) + " W</div></div>";
  h += "<div class='cube3d load'><div class='c-title'>Tải tiêu thụ</div><div class='c-val'>" + String(loadW) + " W</div><div class='c-sub'>Lịch 7h-16h / 16h-7h</div></div>";
  h += "</div></div>";

  h += "<div class='grid3'>";
  h += "<div class='box'><div class='sub'>PV</div><div class='val'>" + String(pvW) + " W</div></div>";
  h += "<div class='box'><div class='sub'>Lưới</div><div class='val'>" + String(gridW) + " W</div></div>";
  h += "<div class='box'><div class='sub'>Tải</div><div class='val'>" + String(loadW) + " W</div></div>";
  h += "</div></div>";

  h += "<div class='card'><b>Cài đặt Sạc / Xả &amp; Lịch xả qua CAN BMS</b>";
  h += "<form method='POST' action='/save_bms_can'>";
  h += "<div class='row'><label>Áp sạc đầy (V)</label><input name='chg_v' value='" + String(chargeVolt, 1) + "'></div>";
  h += "<div class='row'><label>Dòng sạc tối đa (A)</label><input name='chg_a' value='" + String(maxChargeAmp, 1) + "'></div>";
  h += "<div class='row'><label>Áp ngắt xả (V)</label><input name='cut_v' value='" + String(cutOffVolt, 1) + "'></div>";
  h += "<div class='row'><label>Dòng xả tối đa (A)</label><input name='dis_a' value='" + String(maxDisAmp, 1) + "'></div>";
  h += "<div class='row'><label>Xả 7h - 16h (W)</label><input name='sch_day' value='" + String(schedDayW) + "'></div>";
  h += "<div class='row'><label>Xả 16h - 7h (W)</label><input name='sch_ngt' value='" + String(schedNightW) + "'></div>";
  h += "<div class='row'><label>Tự theo khung giờ</label><select name='sch_en'><option value='1'" + String(autoScheduleEn ? " selected" : "") + ">Bật (7h-16h / 16h-7h)</option><option value='0'" + String(!autoScheduleEn ? " selected" : "") + ">Tắt (Dùng mức 16h-7h)</option></select></div>";
  h += "<button class='btn-blue' type='submit'>Lưu &amp; Gửi cấu hình CAN</button></form></div>";

  h += "<div class='card'><b>Wi-Fi &amp; OTA</b><form method='POST' action='/save_wifi'>";
  h += "<div class='row'><label>Wi-Fi SSID</label><input name='ssid' value='" + wifiSsid + "'></div>";
  h += "<div class='row'><label>Wi-Fi Pass</label><input type='password' name='pass' value='" + wifiPass + "'></div>";
  h += "<button class='btn-slate' type='submit'>Lưu &amp; Kết nối Wi-Fi</button></form>";
  h += "<p class='sub' style='text-align:center;margin-top:10px'>Cập nhật firmware: <a style='color:#38bdf8' href='/update'>/update</a></p></div>";

  h += "<script>setInterval(function(){if(document.activeElement.tagName!=='INPUT'&&document.activeElement.tagName!=='SELECT'){location.reload();}},3000);</script></body></html>";
  return h;
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8", buildHtml());
}

void handleSaveBmsCan() {
  if (server.hasArg("chg_v")) chargeVolt = server.arg("chg_v").toFloat();
  if (server.hasArg("chg_a")) maxChargeAmp = server.arg("chg_a").toFloat();
  if (server.hasArg("cut_v")) cutOffVolt = server.arg("cut_v").toFloat();
  if (server.hasArg("dis_a")) maxDisAmp = server.arg("dis_a").toFloat();
  if (server.hasArg("sch_day")) schedDayW = server.arg("sch_day").toInt();
  if (server.hasArg("sch_ngt")) schedNightW = server.arg("sch_ngt").toInt();
  if (server.hasArg("sch_en")) autoScheduleEn = (server.arg("sch_en").toInt() == 1);

  saveBmsCanPrefs();
  updateDischargeSchedule();
  sendBmsLimitsCan();
  opStatus = "Đã lưu & gửi CAN";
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

  initCanBus();
  setupNetwork();
  updateDischargeSchedule();
  sendBmsLimitsCan();

  server.on("/", handleRoot);
  server.on("/save_bms_can", HTTP_POST, handleSaveBmsCan);
  server.on("/save_wifi", HTTP_POST, handleSaveWifi);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain", Update.hasError() ? "FAIL" : "OK");
  }, handleUpdateUpload);
  server.begin();
}

uint32_t lastPollMs = 0;
uint32_t lastCanSendMs = 0;

void loop() {
  server.handleClient();
  pollCanFrames();

  if (millis() - lastPollMs >= 5000) {
    lastPollMs = millis();
    pollDongle();
    updateDischargeSchedule();
  }

  if (millis() - lastCanSendMs >= 2000) {
    lastCanSendMs = millis();
    sendBmsLimitsCan();
  }
}
