#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

static const char* WIFI_SSID = "TUAN BIEN";
static const char* WIFI_PASS = "76767676";
static const char* AP_SSID   = "ESP32_RS485_RX";
static const char* AP_PASS   = "12345678";

static const int RS485_TX_PIN = 26;
static int rxPin = 27;            // 27, 16, 18
static bool usePullup = true;     // Bật INPUT_PULLUP để tránh chân RX thả nổi
static uint8_t parityMode = 0;    // 0 = 8N1, 1 = 8E1
static uint8_t slaveId = 0x01;
static uint8_t funcCode = 0x04;   // 0x04 (Input Reg) hoặc 0x03 (Holding Reg)
static uint16_t startReg = 0x100A;
static uint16_t regCount = 2;

HardwareSerial Rs485(1);
WebServer server(80);

uint32_t txFrames = 0;
uint32_t rxTotalBytes = 0;
uint32_t validFrames = 0;
uint32_t lowTicks = 0;
uint32_t highTicks = 0;
int idlePinLevel = -1;
String lastTxHex = "-";
String lastRxHex = "(chua co byte nao)";
String lastStatus = "San sang";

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
  Rs485.end();
  delay(20);
  pinMode(rxPin, usePullup ? INPUT_PULLUP : INPUT);
  uint32_t cfg = (parityMode == 1) ? SERIAL_8E1 : SERIAL_8N1;
  Rs485.begin(9600, cfg, rxPin, RS485_TX_PIN);
  if (usePullup) {
    pinMode(rxPin, INPUT_PULLUP);
  }
  idlePinLevel = digitalRead(rxPin);
}

void triggerRxPoll() {
  setupRs485();

  uint8_t frame[8];
  frame[0] = slaveId;
  frame[1] = funcCode;
  frame[2] = (startReg >> 8) & 0xFF;
  frame[3] = startReg & 0xFF;
  frame[4] = (regCount >> 8) & 0xFF;
  frame[5] = regCount & 0xFF;
  uint16_t crc = crc16Modbus(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  // Xóa sạch byte cũ trước khi phát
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
  lowTicks = 0;
  highTicks = 0;

  // Đợi tối đa 900ms và gom tiếp nếu byte đến ngắt quãng
  uint32_t startMs = millis();
  uint32_t lastByteMs = startMs;
  while (millis() - startMs < 900) {
    if (digitalRead(rxPin) == HIGH) highTicks++;
    else lowTicks++;

    while (Rs485.available() > 0 && len < sizeof(buf)) {
      buf[len++] = (uint8_t)Rs485.read();
      lastByteMs = millis();
    }
    if (len > 0 && (millis() - lastByteMs > 60)) {
      break;
    }
    delay(1);
  }

  rxTotalBytes += len;

  if (len == 0) {
    lastRxHex = "(0 byte - khong co tin hieu vao RX)";
    lastStatus = (highTicks == 0)
                     ? "CANH BAO: Chan RX luon muc LOW (bi keo 0 hoac loi thu RS485)"
                     : "Chua co byte nao tra ve tu bus RS485";
    return;
  }

  lastRxHex = "";
  for (size_t i = 0; i < len; i++) {
    char tmp[4];
    snprintf(tmp, sizeof(tmp), "%02X", buf[i]);
    lastRxHex += tmp;
    if (i < len - 1) lastRxHex += " ";
  }

  // Kiểm tra khung Modbus hợp lệ nếu đủ độ dài
  bool crcOk = false;
  if (len >= 5) {
    uint16_t calc = crc16Modbus(buf, len - 2);
    uint16_t gotCrc = (uint16_t)buf[len - 2] | ((uint16_t)buf[len - 1] << 8);
    if (calc == gotCrc) crcOk = true;
  }

  if (crcOk) {
    validFrames++;
    lastStatus = "NHAN DUOC KHUNG MODBUS HOP LE (CRC OK)";
  } else {
    lastStatus = "DA NHAN " + String(len) + " BYTE THO (kiem tra CRC / baud / polarity)";
  }
}

void handleRoot() {
  String ipStr = (WiFi.status() == WL_CONNECTED)
                     ? ("STA: " + WiFi.localIP().toString())
                     : ("AP: " + WiFi.softAPIP().toString() + " (" + String(AP_SSID) + ")");

  String html = R"HTML(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Test Nhan RS485</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:12px}
.card{background:#1e293b;border-radius:10px;padding:12px;margin-bottom:12px}
h2{margin:0 0 8px;font-size:17px;color:#38bdf8}
.box{font-family:monospace;font-size:13px;background:#0b1120;padding:10px;border-radius:8px;white-space:pre-wrap;word-break:break-all}
label{display:block;font-size:13px;color:#94a3b8;margin-top:8px}
input,select,button{width:100%;box-sizing:border-box;padding:9px;margin-top:4px;border-radius:6px;border:1px solid #334155;font-size:15px}
input,select{background:#0f172a;color:#f8fafc}
button{background:#0284c7;color:#fff;font-weight:700;border:none;margin-top:12px}
.row{display:flex;gap:8px}.row>div{flex:1}
</style></head><body>

<div class="card">
  <h2>Trang thai nhan RS485</h2>
  <div class="box">Mang: )HTML" + ipStr + R"HTML(
TX: GPIO 26 | RX: GPIO )HTML" + String(rxPin) + R"HTML( | Pullup: )HTML" + String(usePullup ? "ON" : "OFF") + R"HTML( | Idle: )HTML" + String(idlePinLevel) + R"HTML(
TX frames: )HTML" + String(txFrames) + R"HTML( | RX total: )HTML" + String(rxTotalBytes) + R"HTML(B | CRC OK: )HTML" + String(validFrames) + R"HTML(
Pin samples: L=)HTML" + String(lowTicks) + R"HTML( / H=)HTML" + String(highTicks) + R"HTML(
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
        <label>Pull-up</label>
        <select name="pu">
          <option value="1")HTML" + String(usePullup ? " selected" : "") + R"HTML(>Bat</option>
          <option value="0")HTML" + String(!usePullup ? " selected" : "") + R"HTML(>Tat</option>
        </select>
      </div>
    </div>
    <div class="row">
      <div>
        <label>Format</label>
        <select name="par">
          <option value="0")HTML" + String(parityMode == 0 ? " selected" : "") + R"HTML(>9600 8N1</option>
          <option value="1")HTML" + String(parityMode == 1 ? " selected" : "") + R"HTML(>9600 8E1</option>
        </select>
      </div>
      <div>
        <label>Func (0x04 / 0x03)</label>
        <select name="fn">
          <option value="4")HTML" + String(funcCode == 4 ? " selected" : "") + R"HTML(>0x04 (Input)</option>
          <option value="3")HTML" + String(funcCode == 3 ? " selected" : "") + R"HTML(>0x03 (Holding)</option>
        </select>
      </div>
    </div>
    <div class="row">
      <div>
        <label>Dia chi (Hex)</label>
        <input type="text" name="reg" value="0x)HTML" + String(startReg, HEX) + R"HTML(">
      </div>
      <div>
        <label>So thanh ghi</label>
        <input type="number" name="cnt" min="1" max="32" value=")HTML" + String(regCount) + R"HTML(">
      </div>
    </div>
    <button type="submit">Gui &amp; Nhan RS485</button>
  </form>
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
  if (server.hasArg("pu")) usePullup = (server.arg("pu").toInt() != 0);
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

  triggerRxPoll();
  server.sendHeader("Location", "/");
  server.send(303);
}

void setup() {
  Serial.begin(115200);
  setupRs485();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/poll", HTTP_POST, handlePoll);
  server.begin();

  triggerRxPoll();
}

void loop() {
  server.handleClient();
}
