#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

static const char* WIFI_SSID = "TUAN BIEN";
static const char* WIFI_PASS = "76767676";
static const char* AP_SSID   = "ESP32_RS485_SCAN";
static const char* AP_PASS   = "12345678";

static const int RS485_TX_PIN = 26;
static int rxPin = 27;            // 27, 16, 18
static bool usePullup = true;
static uint8_t parityMode = 0;    // 0 = 8N1, 1 = 8E1
static uint8_t slaveId = 0x01;
static uint8_t funcCode = 0x04;   // 0x04 hoặc 0x03
static uint16_t startReg = 0x100A;
static uint16_t regCount = 2;

HardwareSerial Rs485(1);
WebServer server(80);

bool uartReady = false;
uint32_t txFrames = 0;
uint32_t rxTotalBytes = 0;
uint32_t validFrames = 0;
String lastTxHex = "-";
String lastRxHex = "(chua co byte nao)";
String scanLog = "Chua quet";
String lastStatus = "Web da len - san sang test";

uint16_t crc16Modbus(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x0001) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

void setupRs485() {
  if (uartReady) {
    Rs485.end();
    delay(10);
  }
  pinMode(rxPin, usePullup ? INPUT_PULLUP : INPUT);
  uint32_t cfg = (parityMode == 1) ? SERIAL_8E1 : SERIAL_8N1;
  Rs485.begin(9600, cfg, rxPin, RS485_TX_PIN);
  if (usePullup) {
    pinMode(rxPin, INPUT_PULLUP);
  }
  uartReady = true;
}

bool sendAndReceive(uint8_t fn, uint16_t reg, uint16_t cnt, String& outRxHex, bool& outCrcOk, size_t& outLen) {
  uint8_t frame[8];
  frame[0] = slaveId;
  frame[1] = fn;
  frame[2] = (reg >> 8) & 0xFF;
  frame[3] = reg & 0xFF;
  frame[4] = (cnt >> 8) & 0xFF;
  frame[5] = cnt & 0xFF;
  uint16_t crc = crc16Modbus(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (Rs485.available() > 0) Rs485.read();

  lastTxHex = "";
  for (int i = 0; i < 8; i++) {
    char tmp[4];
    snprintf(tmp, sizeof(tmp), "%02X", frame[i]);
    lastTxHex += tmp;
    if (i < 7) lastTxHex += " ";
  }

  txFrames++;
  Rs485.write(frame, 8);
  Rs485.flush();

  uint8_t buf[256];
  size_t len = 0;
  uint32_t startMs = millis();
  uint32_t lastByteMs = startMs;

  while (millis() - startMs < 400) {
    while (Rs485.available() > 0 && len < sizeof(buf)) {
      buf[len++] = (uint8_t)Rs485.read();
      lastByteMs = millis();
    }
    if (len > 0 && (millis() - lastByteMs > 40)) {
      break;
    }
    server.handleClient();
    yield();
  }

  outLen = len;
  rxTotalBytes += len;
  outCrcOk = false;

  if (len == 0) {
    outRxHex = "(0 byte)";
    return false;
  }

  outRxHex = "";
  for (size_t i = 0; i < len; i++) {
    char tmp[4];
    snprintf(tmp, sizeof(tmp), "%02X", buf[i]);
    outRxHex += tmp;
    if (i < len - 1) outRxHex += " ";
  }

  if (len >= 5) {
    uint16_t calc = crc16Modbus(buf, len - 2);
    uint16_t gotCrc = (uint16_t)buf[len - 2] | ((uint16_t)buf[len - 1] << 8);
    if (calc == gotCrc) {
      outCrcOk = true;
      validFrames++;
    }
  }
  return true;
}

void triggerSinglePoll() {
  setupRs485();
  String rxHex;
  bool crcOk = false;
  size_t len = 0;
  bool got = sendAndReceive(funcCode, startReg, regCount, rxHex, crcOk, len);
  lastRxHex = rxHex;

  if (!got || len == 0) {
    lastStatus = "0 byte tra ve (F=0x" + String(funcCode, HEX) + ", Reg=0x" + String(startReg, HEX) + ")";
  } else if (crcOk) {
    lastStatus = "NHAN KHUNG HOP LE (CRC OK) tai F=0x" + String(funcCode, HEX) + " Reg=0x" + String(startReg, HEX);
  } else {
    lastStatus = "CO " + String(len) + " BYTE NHUNG CHUA KHOP CRC";
  }
}

void triggerAutoScan() {
  struct Probe {
    uint8_t fn;
    uint16_t reg;
    uint16_t cnt;
  };

  static const Probe probes[] = {
    {0x04, 0x100A, 2},
    {0x03, 0x100A, 2},
    {0x04, 0x1004, 2},
    {0x03, 0x1004, 2},
    {0x04, 0x1000, 4},
    {0x03, 0x1000, 4},
    {0x04, 0x0000, 4},
    {0x03, 0x0000, 4}
  };

  scanLog = "";
  bool foundAny = false;

  for (uint8_t p = 0; p < 2; p++) {
    parityMode = p;
    setupRs485();
    const char* pName = (p == 0) ? "8N1" : "8E1";

    for (size_t i = 0; i < sizeof(probes) / sizeof(probes[0]); i++) {
      String rxHex;
      bool crcOk = false;
      size_t len = 0;
      sendAndReceive(probes[i].fn, probes[i].reg, probes[i].cnt, rxHex, crcOk, len);

      if (len > 0) {
        foundAny = true;
        funcCode = probes[i].fn;
        startReg = probes[i].reg;
        regCount = probes[i].cnt;
        lastRxHex = rxHex;

        scanLog += String(pName) + " | F=0x" + String(probes[i].fn, HEX) +
                   " | Reg=0x" + String(probes[i].reg, HEX) +
                   " -> " + String(len) + "B" + (crcOk ? " [CRC OK]" : " [RAW]") +
                   " : " + rxHex + "\n";

        if (crcOk) {
          lastStatus = "TIM THAY PHAN HOI HOP LE (" + String(pName) + " F=0x" +
                       String(probes[i].fn, HEX) + " Reg=0x" + String(probes[i].reg, HEX) + ")";
          return;
        }
      }
      server.handleClient();
      delay(15);
    }
  }

  if (!foundAny) {
    scanLog = "Quet xong 8N1 & 8E1 (16 lenh) nhung van 0 byte tra ve.";
    lastStatus = "Khong co byte RX nao trong dot quet";
  } else {
    lastStatus = "Co byte tho trong dot quet (xem Scan Log)";
  }
}

void handleRoot() {
  String ipStr = (WiFi.status() == WL_CONNECTED)
                     ? ("STA: " + WiFi.localIP().toString())
                     : ("AP: " + WiFi.softAPIP().toString() + " (" + String(AP_SSID) + ")");

  String html = R"HTML(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RS485 RX &amp; Scan</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:12px}
.card{background:#1e293b;border-radius:10px;padding:12px;margin-bottom:12px}
h2{margin:0 0 8px;font-size:17px;color:#38bdf8}
.box{font-family:monospace;font-size:13px;background:#0b1120;padding:10px;border-radius:8px;white-space:pre-wrap;word-break:break-all}
label{display:block;font-size:13px;color:#94a3b8;margin-top:8px}
input,select,button{width:100%;box-sizing:border-box;padding:9px;margin-top:4px;border-radius:6px;border:1px solid #334155;font-size:15px}
input,select{background:#0f172a;color:#f8fafc}
button{background:#0284c7;color:#fff;font-weight:700;border:none;margin-top:10px}
button.scan{background:#16a34a}
.row{display:flex;gap:8px}.row>div{flex:1}
</style></head><body>

<div class="card">
  <h2>Trang thai nhan RS485</h2>
  <div class="box">Mang: )HTML" + ipStr + R"HTML(
TX: GPIO 26 | RX: GPIO )HTML" + String(rxPin) + R"HTML( | Format: )HTML" + String(parityMode == 1 ? "9600 8E1" : "9600 8N1") + R"HTML(
TX: )HTML" + String(txFrames) + R"HTML( | RX total: )HTML" + String(rxTotalBytes) + R"HTML(B | CRC OK: )HTML" + String(validFrames) + R"HTML(
Trang thai: )HTML" + lastStatus + R"HTML(
TX HEX: )HTML" + lastTxHex + R"HTML(
RX HEX: )HTML" + lastRxHex + R"HTML(</div>

  <form action="/poll" method="POST">
    <div class="row">
      <div>
        <label>Chan RX</label>
        <select name="rx">
          <option value="27")HTML" + String(rxPin == 27 ? " selected" : "") + R"HTML(>GPIO 27</option>
          <option value="16")HTML" + String(rxPin == 16 ? " selected" : "") + R"HTML(>GPIO 16</option>
          <option value="18")HTML" + String(rxPin == 18 ? " selected" : "") + R"HTML(>GPIO 18</option>
        </select>
      </div>
      <div>
        <label>Format</label>
        <select name="par">
          <option value="0")HTML" + String(parityMode == 0 ? " selected" : "") + R"HTML(>9600 8N1</option>
          <option value="1")HTML" + String(parityMode == 1 ? " selected" : "") + R"HTML(>9600 8E1</option>
        </select>
      </div>
    </div>
    <div class="row">
      <div>
        <label>Func</label>
        <select name="fn">
          <option value="4")HTML" + String(funcCode == 4 ? " selected" : "") + R"HTML(>0x04</option>
          <option value="3")HTML" + String(funcCode == 3 ? " selected" : "") + R"HTML(>0x03</option>
        </select>
      </div>
      <div>
        <label>Thanh ghi (Hex)</label>
        <input type="text" name="reg" value="0x)HTML" + String(startReg, HEX) + R"HTML(">
      </div>
      <div>
        <label>So reg</label>
        <input type="number" name="cnt" min="1" max="32" value=")HTML" + String(regCount) + R"HTML(">
      </div>
    </div>
    <button type="submit">Gui 1 lenh &amp; Nhan</button>
  </form>

  <form action="/scan" method="POST">
    <button class="scan" type="submit">Quet tu dong (8N1 &amp; 8E1 / 0x04 &amp; 0x03)</button>
  </form>
</div>

<div class="card">
  <h2>Ket qua quet (Scan Log)</h2>
  <div class="box">)HTML" + scanLog + R"HTML(</div>
</div>

</body></html>
)HTML";

  server.send(200, "text/html; charset=utf-8", html);
}

void handlePoll() {
  if (server.hasArg("rx")) {
    int p = server.arg("rx").toInt();
    if (p == 27 || p == 16 || p == 18) rxPin = p;
  }
  if (server.hasArg("par")) parityMode = (server.arg("par").toInt() == 1) ? 1 : 0;
  if (server.hasArg("fn")) {
    int f = server.arg("fn").toInt();
    if (f == 3 || f == 4) funcCode = (uint8_t)f;
  }
  if (server.hasArg("reg")) {
    String s = server.arg("reg");
    s.trim();
    startReg = (uint16_t)strtoul(s.c_str(), nullptr, 0);
  }
  if (server.hasArg("cnt")) {
    uint16_t c = (uint16_t)server.arg("cnt").toInt();
    if (c >= 1 && c <= 32) regCount = c;
  }

  triggerSinglePoll();
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleScan() {
  triggerAutoScan();
  server.sendHeader("Location", "/");
  server.send(303);
}

void setup() {
  Serial.begin(115200);

  // Luôn bật Wi-Fi + WebServer trước để không bao giờ mất web khi RS485 có vấn đề
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/poll", HTTP_POST, handlePoll);
  server.on("/scan", HTTP_POST, handleScan);
  server.begin();

  setupRs485();
}

void loop() {
  server.handleClient();
  yield();
}
