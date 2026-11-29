// ==========================================
// 1. CẤU HÌNH BLYNK & WIFI
// ==========================================
#define BLYNK_TEMPLATE_ID   "TMPLxxxxxx"
#define BLYNK_TEMPLATE_NAME "SolarBMSMonitor"
#define BLYNK_AUTH_TOKEN    "YApwHwb_atq5PAiQzC-0qHsb74EPLW6e"

#define BLYNK_PRINT Serial
#include <WiFi.h>
#include <Preferences.h>
#include <BlynkSimpleEsp32.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const unsigned long POLL_MS  = 3000;
const unsigned long BLYNK_MS = 3000;

// ==========================================
// 2. CHÂN GIAO TIẾP PHẦN CỨNG
// ==========================================
#define RS485_RX_PIN 27
#define RS485_TX_PIN 26
#define RS485_BAUD   9600
#define SENERGY_ID   1

#define BMS_RX_PIN   16
#define BMS_TX_PIN   17
#define BMS_BAUD     115200

HardwareSerial Serial485(1);
HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC & CÀI ĐẶT
// ==========================================
struct SystemState {
  float pvW = 0.0f;
  float gridW = 0.0f;
  float loadW = 0.0f;
  float backupLoadW = 0.0f;
  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  float cellDeltaMv = 0.0f;

  int   invChargeMaxW = 2000;
  int   invDischargeMaxW = 2000;
  float invChargeVolt = 27.6f;
  float invDischargeCutV = 23.2f;
  int   chgStartHour = 9;
  int   chgEndHour = 15;
  int   disStartHour = 18;
  int   disEndHour = 23;
  int   gridExportLimitW = 0;

  float bmsMaxChargeA = 100.0f;
  float bmsMaxDischargeA = 100.0f;

  String wifiSsid = "";
  String wifiPass = "";
  bool   staConnected = false;
  String activeIp = "";
};

SystemState st;
unsigned long lastPoll  = 0;
unsigned long lastBlynk = 0;

// ==========================================
// 4. MODBUS RTU CHO SENERGY 4KW
// ==========================================
uint16_t modbusCRC(const uint8_t* p, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

bool readRegs(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  while (Serial485.available()) Serial485.read();
  uint8_t frame[8] = {
    id, 0x03,
    (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
    (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
    0, 0
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = crc >> 8;

  Serial485.write(frame, 8);
  Serial485.flush();

  size_t need = 5 + count * 2;
  uint8_t resp[160];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < need && (millis() - t0) < 600) {
    if (Serial485.available()) resp[idx++] = Serial485.read();
  }
  if (idx < need || resp[0] != id || resp[1] != 0x03) return false;
  uint16_t rCrc = ((uint16_t)resp[need - 1] << 8) | resp[need - 2];
  if (modbusCRC(resp, need - 2) != rCrc) return false;

  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }
  return true;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  while (Serial485.available()) Serial485.read();
  uint8_t frame[8] = {
    id, 0x06,
    (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
    (uint8_t)(val >> 8), (uint8_t)(val & 0xFF),
    0, 0
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = crc >> 8;

  Serial485.write(frame, 8);
  Serial485.flush();

  uint8_t resp[8];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < 8 && (millis() - t0) < 600) {
    if (Serial485.available()) resp[idx++] = Serial485.read();
  }
  return (idx == 8 && resp[0] == id && resp[1] == 0x06);
}

void applySenergySettings() {
  const uint16_t REG_CHG_MAX_W      = 0x0100;
  const uint16_t REG_DISCHG_MAX_W   = 0x0101;
  const uint16_t REG_CHG_VOLT_X10   = 0x0102;
  const uint16_t REG_DISCHG_CUT_X10 = 0x0103;
  const uint16_t REG_CHG_START_H    = 0x0104;
  const uint16_t REG_CHG_END_H      = 0x0105;
  const uint16_t REG_DIS_START_H    = 0x0106;
  const uint16_t REG_DIS_END_H      = 0x0107;
  const uint16_t REG_EXPORT_LIMIT_W = 0x0108;

  writeSingleReg(SENERGY_ID, REG_CHG_MAX_W,      (uint16_t)max(0, min(4000, st.invChargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_DISCHG_MAX_W,   (uint16_t)max(0, min(4000, st.invDischargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_CHG_VOLT_X10,   (uint16_t)(st.invChargeVolt * 10.0f));
  writeSingleReg(SENERGY_ID, REG_DISCHG_CUT_X10, (uint16_t)(st.invDischargeCutV * 10.0f));
  writeSingleReg(SENERGY_ID, REG_CHG_START_H,    (uint16_t)max(0, min(23, st.chgStartHour)));
  writeSingleReg(SENERGY_ID, REG_CHG_END_H,      (uint16_t)max(0, min(23, st.chgEndHour)));
  writeSingleReg(SENERGY_ID, REG_DIS_START_H,    (uint16_t)max(0, min(23, st.disStartHour)));
  writeSingleReg(SENERGY_ID, REG_DIS_END_H,      (uint16_t)max(0, min(23, st.disEndHour)));
  writeSingleReg(SENERGY_ID, REG_EXPORT_LIMIT_W, (uint16_t)max(0, min(4000, st.gridExportLimitW)));
}

void pollSenergy() {
  uint16_t r[12] = {0};
  if (!readRegs(SENERGY_ID, 0x0000, 10, r)) return;
  st.pvW         = (float)r[0];
  st.gridW       = (float)((int16_t)r[1]);
  st.loadW       = (float)r[2];
  st.backupLoadW = (float)r[3];
  st.batW        = (float)((int16_t)r[4]);
}

// ==========================================
// 5. ĐỌC & GHI DÒNG SẠC/XẢ JK-BMS UART
// ==========================================
void sendJKFrameWithCrc(uint8_t* frame, size_t lenWithoutCrc) {
  uint32_t sum = 0;
  for (size_t i = 0; i < lenWithoutCrc; i++) sum += frame[i];
  frame[lenWithoutCrc]     = (sum >> 8) & 0xFF;
  frame[lenWithoutCrc + 1] = sum & 0xFF;
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(frame, lenWithoutCrc + 2);
  SerialBMS.flush();
}

void applyJKBmsCurrentLimits() {
  uint16_t chgA = (uint16_t)max(0.0f, min(200.0f, st.bmsMaxChargeA));
  uint16_t disA = (uint16_t)max(0.0f, min(200.0f, st.bmsMaxDischargeA));

  uint8_t cmdChg[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x01,
    (uint8_t)(chgA >> 8), (uint8_t)(chgA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdChg, 19);
  delay(120);

  uint8_t cmdDis[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x02,
    (uint8_t)(disA >> 8), (uint8_t)(disA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdDis, 19);
}

void pollJKBMS() {
  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(req, sizeof(req));
  SerialBMS.flush();

  uint8_t buf[320];
  size_t len = 0;
  unsigned long t0 = millis();
  while (len < sizeof(buf) && (millis() - t0) < 500) {
    if (SerialBMS.available()) {
      buf[len++] = SerialBMS.read();
      t0 = millis();
    }
  }
  if (len < 60 || buf[0] != 0x4E || buf[1] != 0x57) return;

  float mn = 99.0f, mx = 0.0f;
  for (size_t i = 10; i + 4 < len; i++) {
    if (buf[i] == 0x79) {
      int nCells = min(8, (int)(buf[i + 1] / 3));
      for (int c = 0; c < nCells; c++) {
        size_t pos = i + 2 + c * 3;
        if (pos + 2 < len) {
          float v = (((uint16_t)buf[pos + 1] << 8) | buf[pos + 2]) / 1000.0f;
          st.cellV[c] = v;
          if (v > 0.5f) {
            if (v < mn) mn = v;
            if (v > mx) mx = v;
          }
        }
      }
    } else if (buf[i] == 0x83 && i + 2 < len) {
      st.batV = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
    } else if (buf[i] == 0x84 && i + 2 < len) {
      st.batA = ((int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2])) * 0.01f;
    } else if (buf[i] == 0x85 && i + 1 < len) {
      st.soc = buf[i + 1];
    }
  }

  if (mn < 90.0f && mx > 0.0f) {
    st.cellMinV = mn;
    st.cellMaxV = mx;
    st.cellDeltaMv = (mx - mn) * 1000.0f;
  }
  if (st.batV > 1.0f) st.batW = st.batV * st.batA;
}

// ==========================================
// 6. ĐẨY & NHẬN LỆNH QUA BLYNK
// ==========================================
BLYNK_WRITE(V11) {
  st.gridExportLimitW = max(0, min(4000, param.asInt()));
  applySenergySettings();
}

BLYNK_WRITE(V12) {
  st.invChargeMaxW = max(0, min(4000, param.asInt()));
  applySenergySettings();
}

BLYNK_WRITE(V13) {
  st.invDischargeMaxW = max(0, min(4000, param.asInt()));
  applySenergySettings();
}

BLYNK_WRITE(V14) {
  st.bmsMaxChargeA = max(0.0f, min(200.0f, param.asFloat()));
  applyJKBmsCurrentLimits();
}

BLYNK_WRITE(V15) {
  st.bmsMaxDischargeA = max(0.0f, min(200.0f, param.asFloat()));
  applyJKBmsCurrentLimits();
}

void pushToBlynk() {
  if (!st.staConnected || !Blynk.connected()) return;
  Blynk.virtualWrite(V0, st.pvW);
  Blynk.virtualWrite(V1, st.gridW);
  Blynk.virtualWrite(V2, st.loadW);
  Blynk.virtualWrite(V3, st.backupLoadW);
  Blynk.virtualWrite(V4, st.batW);
  Blynk.virtualWrite(V5, st.batV);
  Blynk.virtualWrite(V6, st.batA);
  Blynk.virtualWrite(V7, st.soc);
  Blynk.virtualWrite(V8, st.cellDeltaMv);
  Blynk.virtualWrite(V9, st.cellMinV);
  Blynk.virtualWrite(V10, st.cellMaxV);
}

// ==========================================
// 7. LƯU & ĐỔI WIFI QUA AP DỰ PHÒNG
// ==========================================
void loadSavedWifi() {
  prefs.begin("solar_wifi", true);
  st.wifiSsid = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  st.wifiPass = prefs.getString("pass", DEFAULT_WIFI_PASS);
  prefs.end();
}

void saveWifiToFlash(const String& ssid, const String& pass) {
  prefs.begin("solar_wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

void initWifiWithFallback() {
  loadSavedWifi();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  st.activeIp = WiFi.softAPIP().toString();

  WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 15000) {
    delay(300);
  }

  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true;
    st.activeIp = WiFi.localIP().toString();
    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect(5000);
  } else {
    st.staConnected = false;
  }
}

// ==========================================
// 8. WEB GIÁM SÁT, CÀI ĐẶT, ĐỔI WIFI & OTA
// ==========================================
String renderMainPage() {
  String cells = "";
  for (int i = 0; i < 8; i++) {
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";
  }
  String netInfo = st.staConnected
    ? ("Đã nối Wi-Fi: " + st.wifiSsid + " (IP: " + st.activeIp + ")")
    : ("Chưa nối Wi-Fi nhà — Đang phát Wi-Fi nội bộ: " + String(AP_SSID) + " (192.168.4.1)");

  String h = R"rawliteral(
<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4kW & JK-BMS</title>
<style>
body{font-family:system-ui,sans-serif;background:#0b1220;color:#e5e7eb;margin:0;padding:12px}
.g{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-bottom:10px}
.box{background:#162033;border:1px solid #293855;border-radius:10px;padding:10px;margin-bottom:10px}
.lbl{font-size:12px;color:#94a3b8}.big{font-size:17px;font-weight:700;margin-top:3px}
.cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:10px}
.c{background:#162033;border:1px solid #293855;border-radius:8px;padding:6px;text-align:center;font-size:12px}
.c b{display:block;color:#38bdf8;font-size:14px}
.row{display:flex;justify-content:space-between;align-items:center;margin:6px 0;gap:8px}
input{width:95px;padding:6px;border-radius:6px;border:1px solid #3b4d70;background:#0b1220;color:#fff}
a.btn,button{display:block;text-align:center;text-decoration:none;padding:9px 12px;border-radius:8px;border:0;background:#0284c7;color:#fff;font-weight:600;width:100%;box-sizing:border-box;margin-top:8px}
a.sec{background:#334155}
</style></head><body>
<h3>Senergy 4kW & JK-BMS 8S 280Ah</h3>
<div class="box"><div class="lbl">Trạng thái mạng</div><div>)rawliteral";
  h += netInfo + R"rawliteral(</div>
  <a class="btn sec" href="/wifi">Cài lại Wi-Fi nhà (khi đổi Wi-Fi)</a>
</div>
<div class="g">
  <div class="box"><div class="lbl">PV / Hòa lưới</div><div class="big">)rawliteral";
  h += String(st.pvW, 0) + "W / " + String(st.gridW, 0) + "W</div></div>
  <div class="box"><div class="lbl">Tải / Dự phòng</div><div class="big">" + String(st.loadW, 0) + "W / " + String(st.backupLoadW, 0) + "W</div></div>
  <div class="box"><div class="lbl">Pin (W / V / A)</div><div class="big">" + String(st.batW, 0) + "W (" + String(st.batV, 2) + "V, " + String(st.batA, 1) + "A)</div></div>
  <div class="box"><div class="lbl">SOC / Lệch Cell</div><div class="big">" + String(st.soc) + "% / " + String(st.cellDeltaMv, 0) + "mV</div></div>
</div>
<div class="cells">" + cells + R"rawliteral(</div>

<form class="box" action="/save" method="POST">
  <b>Cài đặt Inverter Senergy 4kW & JK-BMS</b>
  <div class="row"><span>CS sạc tối đa (W)</span><input type="number" name="chg_w" value=")rawliteral";
  h += String(st.invChargeMaxW) + R"rawliteral("></div>
  <div class="row"><span>CS xả tối đa (W)</span><input type="number" name="dis_w" value=")rawliteral";
  h += String(st.invDischargeMaxW) + R"rawliteral("></div>
  <div class="row"><span>Áp sạc (V)</span><input type="number" step="0.1" name="chg_v" value=")rawliteral";
  h += String(st.invChargeVolt, 1) + R"rawliteral("></div>
  <div class="row"><span>Áp xả cắt (V)</span><input type="number" step="0.1" name="dis_v" value=")rawliteral";
  h += String(st.invDischargeCutV, 1) + R"rawliteral("></div>
  <div class="row"><span>Giờ sạc (từ - đến)</span><div><input type="number" min="0" max="23" name="cs_h" value=")rawliteral";
  h += String(st.chgStartHour) + R"rawliteral(" style="width:45px"> <input type="number" min="0" max="23" name="ce_h" value=")rawliteral";
  h += String(st.chgEndHour) + R"rawliteral(" style="width:45px"></div></div>
  <div class="row"><span>Giờ xả (từ - đến)</span><div><input type="number" min="0" max="23" name="ds_h" value=")rawliteral";
  h += String(st.disStartHour) + R"rawliteral(" style="width:45px"> <input type="number" min="0" max="23" name="de_h" value=")rawliteral";
  h += String(st.disEndHour) + R"rawliteral(" style="width:45px"></div></div>
  <div class="row"><span>CS đẩy lưới (W)</span><input type="number" name="exp_w" value=")rawliteral";
  h += String(st.gridExportLimitW) + R"rawliteral("></div>
  <div class="row"><span>Dòng sạc BMS (A)</span><input type="number" step="1" name="bms_ca" value=")rawliteral";
