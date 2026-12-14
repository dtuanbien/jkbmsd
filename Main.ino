#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>

// ================= CẤU HÌNH WIFI & AP DỰ PHÒNG =================
static const char* WIFI_SSID = "TUAN BIEN";
static const char* WIFI_PASS = "76767676";
static const char* AP_SSID   = "ESP32_SENERGY_HUB";
static const char* AP_PASS   = "12345678";
static const uint16_t UDP_BEACON_PORT = 4210;

// ================= CẤU HÌNH RS485 SENERGY (ESP32 #1) =================
// Mặc định theo bản tháng 12: TX = 26, RX = 27, 9600 8N1
static const int RS485_TX_PIN = 26;
static int rs485RxPin = 27;          // Hỗ trợ đổi: 27, 16, 18
static bool rs485Pullup = true;      // Bật/tắt INPUT_PULLUP
static uint32_t rs485Baud = 9600;
static uint8_t rs485ParityMode = 0; // 0 = 8N1, 1 = 8E1
static const uint8_t INVERTER_ID = 0x01;

// Chỉ đọc 1 chuỗi PV: ưu tiên 0x100A, dự phòng 0x1004
static const uint16_t PV_REG_MAIN = 0x100A;
static const uint16_t PV_REG_ALT  = 0x1004;

HardwareSerial SenergyUart(1);
WebServer server(80);
WiFiUDP udpBeacon;
Preferences prefs;

// ================= THÔNG SỐ XẢ PIN (GỬI SANG ESP32 #2) =================
struct DischargeCfg {
  float dis_cut_v = 24.8f;   // Điện áp cắt xả (V) - 8S LFP
  int dis_max_w   = 1500;    // Công suất xả tối đa (W)
  int bms_da      = 60;      // Dòng xả tối đa BMS (A)
  char t1_start[6] = "16:00";
  char t1_end[6]   = "23:59";
  int t1_w         = 1700;
  char t2_start[6] = "00:00";
  char t2_end[6]   = "07:00";
  int t2_w         = 500;
} cfg;

// ================= TRẠNG THÁI CHẨN ĐOÁN RS485 & ESP32 #2 =================
bool apModeActive = false;
String esp2Ip = "";
uint32_t lastEsp2BeaconMs = 0;
String lastEsp2Status = "Chua nhan beacon UDP";
String lastBmsJson = "{}";
String lastPushResult = "Chua gui";

uint32_t txCount = 0;
uint32_t okCount = 0;
size_t lastRxBytes = 0;
uint32_t lastLowSamples = 0;
uint32_t lastHighSamples = 0;
String lastRawDiag = "Chua test";
uint16_t scanStartAddr = 0x100A;
uint16_t scanCount = 16;
uint16_t scanRegs[64] = {0};
uint16_t scanGot = 0;
String scanSummary = "Chua do thanh ghi";
uint16_t pvRawVal = 0;
uint16_t pvActiveReg = 0x100A;

uint16_t modbusCRC16(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x0001) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

uint32_t currentSerialConfig() {
  return (rs485ParityMode == 1) ? SERIAL_8E1 : SERIAL_8N1;
}

const char* parityLabel() {
  return (rs485ParityMode == 1) ? "8E1" : "8N1";
}

void applyRs485Pins() {
  SenergyUart.end();
  delay(30);
  if (rs485Pullup) {
    pinMode(rs485RxPin, INPUT_PULLUP);
  } else {
    pinMode(rs485RxPin, INPUT);
  }
  SenergyUart.begin(rs485Baud, currentSerialConfig(), rs485RxPin, RS485_TX_PIN);
  if (rs485Pullup) {
    pinMode(rs485RxPin, INPUT_PULLUP);
  }
}

void saveSettings() {
  prefs.begin("senergy_hub", false);
  prefs.putInt("rx_pin", rs485RxPin);
  prefs.putBool("rx_pu", rs485Pullup);
  prefs.putUInt("baud", rs485Baud);
  prefs.putUChar("parity", rs485ParityMode);
  prefs.putFloat("cut_v", cfg.dis_cut_v);
  prefs.putInt("max_w", cfg.dis_max_w);
  prefs.putInt("bms_da", cfg.bms_da);
  prefs.putString("t1s", cfg.t1_start);
  prefs.putString("t1e", cfg.t1_end);
  prefs.putInt("t1w", cfg.t1_w);
  prefs.putString("t2s", cfg.t2_start);
  prefs.putString("t2e", cfg.t2_end);
  prefs.putInt("t2w", cfg.t2_w);
  prefs.putString("esp2_ip", esp2Ip);
  prefs.end();
}

void loadSettings() {
  prefs.begin("senergy_hub", true);
  rs485RxPin = prefs.getInt("rx_pin", 27);
  if (rs485RxPin != 27 && rs485RxPin != 16 && rs485RxPin != 18) rs485RxPin = 27;
  rs485Pullup = prefs.getBool("rx_pu", true);
  rs485Baud = prefs.getUInt("baud", 9600);
  rs485ParityMode = prefs.getUChar("parity", 0);
  cfg.dis_cut_v = prefs.getFloat("cut_v", 24.8f);
  cfg.dis_max_w = prefs.getInt("max_w", 1500);
  cfg.bms_da = prefs.getInt("bms_da", 60);
  prefs.getString("t1s", "16:00").toCharArray(cfg.t1_start, sizeof(cfg.t1_start));
  prefs.getString("t1e", "23:59").toCharArray(cfg.t1_end, sizeof(cfg.t1_end));
  cfg.t1_w = prefs.getInt("t1w", 1700);
  prefs.getString("t2s", "00:00").toCharArray(cfg.t2_start, sizeof(cfg.t2_start));
  prefs.getString("t2e", "07:00").toCharArray(cfg.t2_end, sizeof(cfg.t2_end));
  cfg.t2_w = prefs.getInt("t2w", 500);
  esp2Ip = prefs.getString("esp2_ip", "");
  prefs.end();
}

bool modbusRead(uint8_t funcCode, uint16_t regAddr, uint16_t count,
                uint8_t* outRx, size_t& outLen, uint32_t& lowCnt, uint32_t& highCnt) {
  uint8_t req[8];
  req[0] = INVERTER_ID;
  req[1] = funcCode;
  req[2] = (regAddr >> 8) & 0xFF;
  req[3] = regAddr & 0xFF;
  req[4] = (count >> 8) & 0xFF;
  req[5] = count & 0xFF;
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  while (SenergyUart.available() > 0) SenergyUart.read();

  txCount++;
  SenergyUart.write(req, 8);
  SenergyUart.flush();

  uint32_t t0 = millis();
  outLen = 0;
  lowCnt = 0;
  highCnt = 0;

  while (millis() - t0 < 700) {
    if (digitalRead(rs485RxPin) == HIGH) highCnt++;
    else lowCnt++;

    while (SenergyUart.available() > 0 && outLen < 256) {
      outRx[outLen++] = (uint8_t)SenergyUart.read();
    }
    delay(1);
  }

  lastRxBytes = outLen;
  lastLowSamples = lowCnt;
  lastHighSamples = highCnt;

  char txHex[48];
  snprintf(txHex, sizeof(txHex), "%02X %02X %02X %02X %02X %02X %02X %02X",
           req[0], req[1], req[2], req[3], req[4], req[5], req[6], req[7]);

  lastRawDiag = String(rs485Baud) + parityLabel() + " TX:[" + txHex + "] -> RX: " +
                String(outLen) + "B | G" + String(rs485RxPin) + " (L:" +
                String(lowCnt) + "/H:" + String(highCnt) + ")";

  if (outLen >= 5 && outRx[0] == INVERTER_ID && (outRx[1] & 0x7F) == funcCode && !(outRx[1] & 0x80)) {
    uint8_t byteCnt = outRx[2];
    if (outLen >= (size_t)(3 + byteCnt + 2)) {
      uint16_t calc = modbusCRC16(outRx, 3 + byteCnt);
      uint16_t pktCrc = (uint16_t)outRx[3 + byteCnt] | ((uint16_t)outRx[4 + byteCnt] << 8);
      if (calc == pktCrc) {
        okCount++;
        return true;
      }
    }
  }
  return false;
}

void pollSinglePvString() {
  uint8_t rx[256];
  size_t len = 0;
  uint32_t lC = 0, hC = 0;

  if (modbusRead(0x04, PV_REG_MAIN, 1, rx, len, lC, hC) && len >= 7) {
    pvActiveReg = PV_REG_MAIN;
    pvRawVal = ((uint16_t)rx[3] << 8) | rx[4];
    return;
  }
  if (modbusRead(0x04, PV_REG_ALT, 1, rx, len, lC, hC) && len >= 7) {
    pvActiveReg = PV_REG_ALT;
    pvRawVal = ((uint16_t)rx[3] << 8) | rx[4];
    return;
  }
  pvRawVal = 0;
}

void scanRegisters(uint16_t startAddr, uint16_t count) {
  if (count == 0) count = 1;
  if (count > 64) count = 64;
  scanStartAddr = startAddr;
  scanCount = count;
  scanGot = 0;

  // Quét từng khối tối đa 8 thanh ghi để dễ bắt phản hồi
  for (uint16_t off = 0; off < count; off += 8) {
    uint16_t chunk = min<uint16_t>(8, count - off);
    uint8_t rx[256];
    size_t len = 0;
    uint32_t lC = 0, hC = 0;
    if (modbusRead(0x04, startAddr + off, chunk, rx, len, lC, hC) && len >= (size_t)(5 + chunk * 2)) {
      for (uint16_t i = 0; i < chunk; i++) {
        scanRegs[off + i] = ((uint16_t)rx[3 + i * 2] << 8) | rx[4 + i * 2];
        scanGot++;
      }
    }
  }

  if (scanGot > 0) {
    scanSummary = "Nhan duoc " + String(scanGot) + "/" + String(count) + " thanh ghi tu 0x" + String(startAddr, HEX);
  } else {
    scanSummary = "Khong nhan duoc thanh ghi nao (RX=" + String(lastRxBytes) + "B)";
  }
}

void pollUdpBeacon() {
  int pktSize = udpBeacon.parsePacket();
  if (pktSize > 0) {
    char buf[128];
    int n = udpBeacon.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      String msg(buf);
      msg.trim();
      String senderIp = udpBeacon.remoteIP().toString();
      if (msg.indexOf("ESP32_2") >= 0 || msg.indexOf("BMS") >= 0 || senderIp.length() > 0) {
        if (senderIp != esp2Ip && senderIp.length() > 0) {
          esp2Ip = senderIp;
          saveSettings();
        }
        lastEsp2BeaconMs = millis();
        lastEsp2Status = "Online @ " + esp2Ip + " (" + msg + ")";
      }
    }
  }
}

void pushConfigToEsp2() {
  if (WiFi.status() != WL_CONNECTED || esp2Ip.length() == 0) {
    lastPushResult = "Chua co IP ESP32 #2 hoac chua ket noi Wi-Fi";
    return;
  }
  HTTPClient http;
  String url = "http://" + esp2Ip + "/api/cfg";
  http.begin(url);
  http.setTimeout(1500);
  http.addHeader("Content-Type", "application/json");

  String body = "{\"dis_cut_v\":" + String(cfg.dis_cut_v, 2) +
                ",\"dis_max_w\":" + String(cfg.dis_max_w) +
                ",\"bms_da\":" + String(cfg.bms_da) +
                ",\"t1\":[\"" + String(cfg.t1_start) + "\",\"" + String(cfg.t1_end) + "\"," + String(cfg.t1_w) + "]" +
                ",\"t2\":[\"" + String(cfg.t2_start) + "\",\"" + String(cfg.t2_end) + "\"," + String(cfg.t2_w) + "]}";

  int code = http.POST(body);
  if (code > 0) {
    lastPushResult = "HTTP " + String(code) + " -> " + esp2Ip + "/api/cfg";
  } else {
    lastPushResult = "Loi gui (" + String(code) + ") -> " + esp2Ip;
  }
  http.end();
}

void fetchBmsFromEsp2() {
  if (WiFi.status() != WL_CONNECTED || esp2Ip.length() == 0) return;
  HTTPClient http;
  String url = "http://" + esp2Ip + "/api/bms";
  http.begin(url);
  http.setTimeout(1500);
  int code = http.GET();
  if (code == 200) {
    lastBmsJson = http.getString();
  }
  http.end();
}

String htmlEscape(const String& s) {
  String out = s;
  out.replace("&", "&amp;");
  out.replace("<", "&lt;");
  out.replace(">", "&gt;");
  return out;
}

void handleRoot() {
  String netInfo = (WiFi.status() == WL_CONNECTED)
                     ? ("STA: " + WiFi.localIP().toString() + " (" + String(WIFI_SSID) + ")")
                     : ("AP: " + WiFi.softAPIP().toString() + " (" + String(AP_SSID) + ")");

  String regsPreview = "";
  for (uint16_t i = 0; i < min<uint16_t>(16, scanCount); i++) {
    regsPreview += "R" + String(i) + "=" + String(scanRegs[i]);
    if (i < min<uint16_t>(16, scanCount) - 1) regsPreview += " | ";
  }

  String page = R"HTML(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 #1 Hub (RS485 + Discharge)</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:12px}
.card{background:#1e293b;border-radius:10px;padding:12px;margin-bottom:12px}
h2{margin:0 0 8px;font-size:17px;color:#38bdf8}
label{display:block;font-size:13px;color:#94a3b8;margin-top:8px}
input,select,button{width:100%;box-sizing:border-box;padding:9px;margin-top:4px;border-radius:6px;border:1px solid #334155;font-size:15px}
input,select{background:#0f172a;color:#f8fafc}
button{background:#0284c7;color:#fff;font-weight:700;border:none;cursor:pointer;margin-top:12px}
.mono{font-family:monospace;font-size:13px;background:#0b1120;padding:8px;border-radius:6px;white-space:pre-wrap;word-break:break-all}
.row{display:flex;gap:8px}.row>div{flex:1}
</style></head><body>

<div class="card">
  <h2>1. Trang thai mang &amp; ESP32 #2</h2>
  <div class="mono">Mang ESP32 #1: )HTML" + htmlEscape(netInfo) + R"HTML(
IP ESP32 #2: )HTML" + htmlEscape(esp2Ip.length() ? esp2Ip : "Chua co") + R"HTML(
Beacon: )HTML" + htmlEscape(lastEsp2Status) + R"HTML(
Gui /api/cfg: )HTML" + htmlEscape(lastPushResult) + R"HTML(
BMS (/api/bms): )HTML" + htmlEscape(lastBmsJson) + R"HTML(</div>
  <form action="/sync_bms" method="POST"><button type="submit">Cap nhat BMS &amp; Gui lai cau hinh xa</button></form>
</div>

<div class="card">
  <h2>2. Chan doan RS485 Senergy (1 chuoi PV)</h2>
  <div class="mono">PV Reg 0x)HTML" + String(pvActiveReg, HEX) + R"HTML(: )HTML" + String(pvRawVal) + R"HTML(
TX: )HTML" + String(txCount) + R"HTML( | OK: )HTML" + String(okCount) + R"HTML( | RX: )HTML" + String(lastRxBytes) + R"HTML(B
)HTML" + htmlEscape(lastRawDiag) + R"HTML(
)HTML" + htmlEscape(scanSummary) + R"HTML(
)HTML" + htmlEscape(regsPreview) + R"HTML(</div>

  <form action="/rs485_test" method="POST">
    <div class="row">
      <div>
        <label>Chan RX test</label>
        <select name="rx_pin">
          <option value="27")HTML" + String(rs485RxPin == 27 ? " selected" : "") + R"HTML(>GPIO 27</option>
          <option value="16")HTML" + String(rs485RxPin == 16 ? " selected" : "") + R"HTML(>GPIO 16</option>
          <option value="18")HTML" + String(rs485RxPin == 18 ? " selected" : "") + R"HTML(>GPIO 18</option>
        </select>
      </div>
      <div>
        <label>Pull-up RX</label>
        <select name="pullup">
          <option value="1")HTML" + String(rs485Pullup ? " selected" : "") + R"HTML(>Bat (INPUT_PU)</option>
          <option value="0")HTML" + String(!rs485Pullup ? " selected" : "") + R"HTML(>Tat</option>
        </select>
      </div>
    </div>
    <div class="row">
      <div>
        <label>Baud &amp; Parity</label>
        <select name="parity">
          <option value="0")HTML" + String(rs485ParityMode == 0 ? " selected" : "") + R"HTML(>9600 8N1</option>
          <option value="1")HTML" + String(rs485ParityMode == 1 ? " selected" : "") + R"HTML(>9600 8E1</option>
        </select>
      </div>
      <div>
        <label>Dia chi do (Hex)</label>
        <input type="text" name="addr_hex" value="0x)HTML" + String(scanStartAddr, HEX) + R"HTML(">
      </div>
    </div>
    <label>So thanh ghi (1..64)</label>
    <input type="number" name="reg_cnt" min="1" max="64" value=")HTML" + String(scanCount) + R"HTML(">
    <button type="submit">Ap dung RX &amp; Do thanh ghi</button>
  </form>
</div>

<div class="card">
  <h2>3. Thiet lap xa pin (Gui sang ESP32 #2)</h2>
  <form action="/save_cfg" method="POST">
    <div class="row">
      <div><label>Cut-off (V)</label><input type="number" step="0.1" name="dis_cut_v" value=")HTML" + String(cfg.dis_cut_v, 1) + R"HTML("></div>
      <div><label>Max xa (W)</label><input type="number" name="dis_max_w" value=")HTML" + String(cfg.dis_max_w) + R"HTML("></div>
      <div><label>BMS Max (A)</label><input type="number" name="bms_da" value=")HTML" + String(cfg.bms_da) + R"HTML("></div>
    </div>
    <div class="row">
      <div><label>Khung 1 Tu</label><input type="text" name="t1s" value=")HTML" + String(cfg.t1_start) + R"HTML("></div>
      <div><label>Den</label><input type="text" name="t1e" value=")HTML" + String(cfg.t1_end) + R"HTML("></div>
      <div><label>Cong suat (W)</label><input type="number" name="t1w" value=")HTML" + String(cfg.t1_w) + R"HTML("></div>
    </div>
    <div class="row">
      <div><label>Khung 2 Tu</label><input type="text" name="t2s" value=")HTML" + String(cfg.t2_start) + R"HTML("></div>
      <div><label>Den</label><input type="text" name="t2e" value=")HTML" + String(cfg.t2_end) + R"HTML("></div>
      <div><label>Cong suat (W)</label><input type="number" name="t2w" value=")HTML" + String(cfg.t2_w) + R"HTML("></div>
    </div>
    <button type="submit">Luu &amp; Gui cau hinh xa</button>
  </form>
</div>

</body></html>
)HTML";

  server.send(200, "text/html; charset=utf-8", page);
}

void handleRs485Test() {
  if (server.hasArg("rx_pin")) {
    int p = server.arg("rx_pin").toInt();
    if (p == 27 || p == 16 || p == 18) rs485RxPin = p;
  }
  if (server.hasArg("pullup")) {
    rs485Pullup = (server.arg("pullup").toInt() != 0);
  }
  if (server.hasArg("parity")) {
    rs485ParityMode = (server.arg("parity").toInt() == 1) ? 1 : 0;
  }
  uint16_t addr = scanStartAddr;
  if (server.hasArg("addr_hex")) {
    String s = server.arg("addr_hex");
    s.trim();
    addr = (uint16_t)strtoul(s.c_str(), nullptr, 0);
  }
  uint16_t cnt = scanCount;
  if (server.hasArg("reg_cnt")) {
    cnt = (uint16_t)server.arg("reg_cnt").toInt();
  }

  applyRs485Pins();
  pollSinglePvString();
  scanRegisters(addr, cnt);
  saveSettings();

  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSaveCfg() {
  if (server.hasArg("dis_cut_v")) cfg.dis_cut_v = server.arg("dis_cut_v").toFloat();
  if (server.hasArg("dis_max_w")) cfg.dis_max_w = server.arg("dis_max_w").toInt();
  if (server.hasArg("bms_da")) cfg.bms_da = server.arg("bms_da").toInt();
  if (server.hasArg("t1s")) server.arg("t1s").toCharArray(cfg.t1_start, sizeof(cfg.t1_start));
  if (server.hasArg("t1e")) server.arg("t1e").toCharArray(cfg.t1_end, sizeof(cfg.t1_end));
  if (server.hasArg("t1w")) cfg.t1_w = server.arg("t1w").toInt();
  if (server.hasArg("t2s")) server.arg("t2s").toCharArray(cfg.t2_start, sizeof(cfg.t2_start));
  if (server.hasArg("t2e")) server.arg("t2e").toCharArray(cfg.t2_end, sizeof(cfg.t2_end));
  if (server.hasArg("t2w")) cfg.t2_w = server.arg("t2w").toInt();

  saveSettings();
  pushConfigToEsp2();

  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSyncBms() {
  pollUdpBeacon();
  fetchBmsFromEsp2();
  pushConfigToEsp2();
  server.sendHeader("Location", "/");
  server.send(303);
}

void setup() {
  Serial.begin(115200);
  loadSettings();
  applyRs485Pins();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250);
  }

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    apModeActive = true;
  }

  udpBeacon.begin(UDP_BEACON_PORT);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/rs485_test", HTTP_POST, handleRs485Test);
  server.on("/save_cfg", HTTP_POST, handleSaveCfg);
  server.on("/sync_bms", HTTP_POST, handleSyncBms);
  server.begin();

  pollSinglePvString();
  fetchBmsFromEsp2();
}

void loop() {
  server.handleClient();
  pollUdpBeacon();

  static uint32_t lastPollMs = 0;
  if (millis() - lastPollMs >= 3000) {
    lastPollMs = millis();
    pollSinglePvString();
    fetchBmsFromEsp2();
  }
}
