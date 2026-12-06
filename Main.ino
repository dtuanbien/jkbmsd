// ============================================================================
// SENERGY 4KW (RS485) + JK-BMS 8S 280AH (UART) - QUET NHIEU DAI THANH GHI
// ============================================================================
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Update.h>

// --- Cau hinh chan UART & RS485 ---
#define RS485_RX_PIN 26
#define RS485_TX_PIN 27
#define BMS_RX_PIN   16
#define BMS_TX_PIN   17
#define SENERGY_ID   1

// --- Wi-Fi mac dinh & AP du phong ---
static const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
static const char* DEFAULT_WIFI_PASS = "76767676";
static const char* AP_SSID           = "ESP32_SolarBMS";
static const char* AP_PASS           = "12345678";

Preferences prefs;
WebServer server(80);

String wifiSsid = DEFAULT_WIFI_SSID;
String wifiPass = DEFAULT_WIFI_PASS;

// --- Cac dai thanh ghi can quet thu ---
static const uint16_t SCAN_REGS[] = {
  0x1300, 0x2000, 0x1000, 0x1100, 0x1200, 0x1400, 0x0000, 0x3000
};
static const size_t SCAN_REG_COUNT = sizeof(SCAN_REGS) / sizeof(SCAN_REGS[0]);

// --- Bien thong ke & du lieu Senergy 4kW ---
uint32_t rs485TxCount = 0;
uint32_t rs485OkCount = 0;
uint16_t raw1300[16]  = {0};
uint16_t scanBuf[16]  = {0};
uint16_t activeScanReg = 0x1300;
bool     hasAnyScanHit = false;
String   scanSummary = "Chua quet";

uint16_t reg2000 = 0, reg2002 = 0, reg2006 = 0, reg2008 = 0, reg200A = 0, reg200C = 0, reg200E = 0, reg2010 = 0;

float pvPowerW   = 0.0f;
float pvVoltV    = 0.0f;
float pvCurrA    = 0.0f;
float gridVoltV  = 0.0f;
float gridPowerW = 0.0f;
float gridCurrA  = 0.0f;
float gridFreqHz = 50.0f;
float loadPowerW = 0.0f;
float loadCurrA  = 0.0f;
float invTempC   = 0.0f;

// --- Bien du lieu JK-BMS 8S ---
const float PACK_CAPACITY_AH = 280.0f;
float cellVolt[8] = {3.30, 3.30, 3.30, 3.30, 3.30, 3.30, 3.30, 3.30};
float batVoltV    = 26.40f;
float batCurrA    = 0.0f;
float batPowerW   = 0.0f;
float batTempC    = 28.0f;
int   batSocPct   = 80;
bool  bmsChargeOn = true;
bool  bmsDischgOn = true;
bool  bmsOnline   = false;
unsigned long lastBmsOkMs = 0;

// --- Frame hoi JK-BMS ---
const uint8_t JK_REQ_FRAME[21] = {
  0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
  0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x68, 0x00, 0x00, 0x01, 0x29
};

// ============================================================================
// MODBUS RTU FUNCTION 0x03 (KHONG CAN THU VIEN NGOAI)
// ============================================================================
uint16_t modbusCrc16(const uint8_t* buf, size_t len) {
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

bool readHoldingBlock(uint16_t startReg, uint16_t count, uint16_t* dest) {
  if (count == 0 || count > 32) return false;
  rs485TxCount++;

  uint8_t req[8];
  req[0] = SENERGY_ID;
  req[1] = 0x03;
  req[2] = (uint8_t)((startReg >> 8) & 0xFF);
  req[3] = (uint8_t)(startReg & 0xFF);
  req[4] = (uint8_t)((count >> 8) & 0xFF);
  req[5] = (uint8_t)(count & 0xFF);
  uint16_t crc = modbusCrc16(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)((crc >> 8) & 0xFF);

  while (Serial1.available()) Serial1.read();
  Serial1.write(req, sizeof(req));
  Serial1.flush();

  const size_t expectedLen = 5 + (size_t)count * 2;
  uint8_t resp[80];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 250 && idx < expectedLen && idx < sizeof(resp)) {
    if (Serial1.available()) {
      resp[idx++] = (uint8_t)Serial1.read();
    }
  }

  if (idx < expectedLen) return false;
  if (resp[0] != SENERGY_ID || resp[1] != 0x03 || resp[2] != (uint8_t)(count * 2)) return false;

  uint16_t rxCrc = ((uint16_t)resp[expectedLen - 1] << 8) | resp[expectedLen - 2];
  uint16_t calcCrc = modbusCrc16(resp, expectedLen - 2);
  if (rxCrc != calcCrc) return false;

  for (uint16_t i = 0; i < count; i++) {
    dest[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }

  rs485OkCount++;
  return true;
}

float extractPvVoltageFromRaw1300(const uint16_t* r) {
  const int candidates[] = {0, 2, 3, 4, 5, 6, 7, 8, 10, 11, 12, 13, 14, 15};
  for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
    uint16_t v = r[candidates[i]];
    if (v >= 400 && v <= 5500) {
      return v * 0.1f;
    }
  }
  for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
    uint16_t v = r[candidates[i]];
    if (v >= 40 && v <= 550) {
      return (float)v;
    }
  }
  return 0.0f;
}

void scanAlternateRegisterRanges() {
  String hits = "";
  hasAnyScanHit = false;

  for (size_t i = 0; i < SCAN_REG_COUNT; i++) {
    uint16_t addr = SCAN_REGS[i];
    if (addr == 0x1300) continue;
    uint16_t tmp[16] = {0};
    if (readHoldingBlock(addr, 16, tmp)) {
      hasAnyScanHit = true;
      activeScanReg = addr;
      memcpy(scanBuf, tmp, sizeof(scanBuf));
      char hexBuf[10];
      snprintf(hexBuf, sizeof(hexBuf), "0x%04X", addr);
      if (hits.length() > 0) hits += ", ";
      hits += String(hexBuf);
    }
    delay(20);
  }

  if (hits.length() > 0) {
    scanSummary = "Co phan hoi tai: " + hits;
  } else {
    scanSummary = "Khong thay phan hoi o 0x2000/0x1000/0x1100/0x1200/0x1400/0x0000/0x3000";
  }
}

void pollSenergyInverter() {
  uint16_t buf[16];
  if (readHoldingBlock(0x1300, 16, buf)) {
    memcpy(raw1300, buf, sizeof(raw1300));
    activeScanReg = 0x1300;
    memcpy(scanBuf, buf, sizeof(scanBuf));
    hasAnyScanHit = true;
    scanSummary = "0x1300 OK";

    int16_t signedGridW = (int16_t)raw1300[1];
    gridPowerW = (float)signedGridW;

    pvCurrA = raw1300[9] * 0.01f;
    float detectedPvV = extractPvVoltageFromRaw1300(raw1300);
    if (detectedPvV > 10.0f) {
      pvVoltV = detectedPvV;
    } else if (pvCurrA <= 0.01f) {
      pvVoltV = 0.0f;
    }

    if (pvVoltV > 10.0f && pvCurrA > 0.01f) {
      pvPowerW = pvVoltV * pvCurrA;
    } else {
      pvPowerW = 0.0f;
    }
  } else {
    scanAlternateRegisterRanges();
  }

  uint16_t aux[17];
  if (readHoldingBlock(0x2000, 17, aux)) {
    reg2000 = aux[0];
    reg2002 = aux[2];
    reg2006 = aux[6];
    reg2008 = aux[8];
    reg200A = aux[10];
    reg200C = aux[12];
    reg200E = aux[14];
    reg2010 = aux[16];

    if (reg2000 > 100 && reg2000 < 3000) gridVoltV = reg2000 * 0.1f;
    if (gridVoltV > 100.0f) gridCurrA = fabsf(gridPowerW) / gridVoltV;
  }
}

// ============================================================================
// DOC DU LIEU JK-BMS 8S QUA UART2
// ============================================================================
void pollJkBms() {
  while (Serial2.available()) Serial2.read();
  Serial2.write(JK_REQ_FRAME, sizeof(JK_REQ_FRAME));
  Serial2.flush();

  uint8_t rx[320];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 220 && idx < sizeof(rx)) {
    if (Serial2.available()) {
      rx[idx++] = (uint8_t)Serial2.read();
    }
  }

  if (idx < 40 || rx[0] != 0x4E || rx[1] != 0x57) {
    if (millis() - lastBmsOkMs > 10000) bmsOnline = false;
    return;
  }

  size_t pos = 11;
  while (pos + 2 < idx - 4) {
    uint8_t tag = rx[pos++];
    if (tag == 0x79) {
      uint8_t bytesLen = rx[pos++];
      uint8_t numCells = bytesLen / 3;
      for (uint8_t c = 0; c < numCells && pos + 2 < idx; c++) {
        uint8_t cellId = rx[pos];
        uint16_t mv = ((uint16_t)rx[pos + 1] << 8) | rx[pos + 2];
        if (cellId >= 1 && cellId <= 8) {
          cellVolt[cellId - 1] = mv / 1000.0f;
        }
        pos += 3;
      }
    } else if (tag == 0x80 || tag == 0x81 || tag == 0x82) {
      uint16_t rawT = ((uint16_t)rx[pos] << 8) | rx[pos + 1];
      if (tag == 0x82) {
        batTempC = (rawT > 100) ? (100.0f - (float)rawT) : (float)rawT;
      }
      pos += 2;
    } else if (tag == 0x83) {
      uint16_t rawV = ((uint16_t)rx[pos] << 8) | rx[pos + 1];
      batVoltV = rawV * 0.01f;
      pos += 2;
    } else if (tag == 0x84) {
      uint16_t rawI = ((uint16_t)rx[pos] << 8) | rx[pos + 1];
      float amps = (rawI & 0x7FFF) * 0.01f;
      batCurrA = (rawI & 0x8000) ? amps : -amps;
      batPowerW = batVoltV * batCurrA;
      pos += 2;
    } else if (tag == 0x85) {
      batSocPct = rx[pos++];
    } else if (tag == 0x86) {
      pos += 1;
    } else if (tag == 0x87) {
      pos += 2;
    } else if (tag == 0x89) {
      pos += 4;
    } else if (tag == 0x8A) {
      pos += 2;
    } else if (tag == 0x8B) {
      pos += 2;
    } else if (tag == 0x8C) {
      uint16_t st = ((uint16_t)rx[pos] << 8) | rx[pos + 1];
      bmsChargeOn = (st & 0x0001) != 0;
      bmsDischgOn = (st & 0x0002) != 0;
      pos += 2;
    } else {
      break;
    }
  }

  bmsOnline = true;
  lastBmsOkMs = millis();
}

// ============================================================================
// GIAO DIEN WEB DASHBOARD & API JSON
// ============================================================================
String escapeJson(const String& s) {
  String out = s;
  out.replace("\\", "\\\\");
  out.replace("\"", "\\\"");
  return out;
}

String buildJsonData() {
  float minC = cellVolt[0], maxC = cellVolt[0];
  for (int i = 1; i < 8; i++) {
    if (cellVolt[i] < minC) minC = cellVolt[i];
    if (cellVolt[i] > maxC) maxC = cellVolt[i];
  }
  int deltaMv = (int)roundf((maxC - minC) * 1000.0f);
  float totalKwh = (batVoltV * PACK_CAPACITY_AH) / 1000.0f;
  float remAh    = PACK_CAPACITY_AH * (batSocPct / 100.0f);
  float remKwh   = totalKwh * (batSocPct / 100.0f);

  char regHex[10];
  snprintf(regHex, sizeof(regHex), "0x%04X", activeScanReg);

  String j = "{";
  j += "\"ip\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString()) + "\",";
  j += "\"ssid\":\"" + escapeJson(wifiSsid) + "\",";
  j += "\"tx\":" + String(rs485TxCount) + ",\"ok\":" + String(rs485OkCount) + ",";
  j += "\"scanReg\":\"" + String(regHex) + "\",";
  j += "\"scanInfo\":\"" + escapeJson(scanSummary) + "\",";
  j += "\"pvW\":" + String(pvPowerW, 0) + ",\"pvV\":" + String(pvVoltV, 1) + ",\"pvA\":" + String(pvCurrA, 2) + ",";
  j += "\"gV\":" + String(gridVoltV, 0) + ",\"gW\":" + String(gridPowerW, 0) + ",\"gA\":" + String(gridCurrA, 1) + ",\"gF\":" + String(gridFreqHz, 2) + ",";
  j += "\"lW\":" + String(loadPowerW, 0) + ",\"lA\":" + String(loadCurrA, 1) + ",";
  j += "\"invT\":" + String(invTempC, 1) + ",";
  j += "\"bV\":" + String(batVoltV, 2) + ",\"bA\":" + String(batCurrA, 2) + ",\"bW\":" + String(batPowerW, 0) + ",";
  j += "\"bT\":" + String(batTempC, 1) + ",\"soc\":" + String(batSocPct) + ",";
  j += "\"totKwh\":" + String(totalKwh, 1) + ",\"remKwh\":" + String(remKwh, 1) + ",\"remAh\":" + String(remAh, 0) + ",";
  j += "\"chg\":" + String(bmsChargeOn ? 1 : 0) + ",\"dis\":" + String(bmsDischgOn ? 1 : 0) + ",";
  j += "\"deltaMv\":" + String(deltaMv) + ",";
  j += "\"cells\":[";
  for (int i = 0; i < 8; i++) {
    if (i) j += ",";
    j += String(cellVolt[i], 3);
  }
  j += "],\"raw\":[";
  for (int i = 0; i < 16; i++) {
    if (i) j += ",";
    j += String(scanBuf[i]);
  }
  j += "]}";
  return j;
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4kW & JK-BMS</title>
<style>
  *{box-sizing:border-box}
  body{margin:0;padding:12px;background:#070d1a;color:#f1f5f9;font-family:system-ui,-apple-system,sans-serif}
  .card{background:#0f192e;border:1px solid #1e3256;border-radius:14px;padding:12px;margin-bottom:12px}
  .top{display:flex;justify-content:space-between;align-items:center;font-size:12px;color:#94a3b8;margin-bottom:10px}
  .pill{background:#11223d;border:1px solid #274472;padding:4px 10px;border-radius:999px;color:#e2e8f0}
  .pvBox{border:1px solid #10b981;background:#091f23;border-radius:12px;padding:10px;text-align:center;margin-bottom:10px}
  .grid3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;align-items:center}
  .boxR{border:1px solid #ef4444;background:#1c1322;border-radius:12px;padding:8px;text-align:center}
  .boxG{border:1px solid #22c55e;background:#0b2420;border-radius:12px;padding:10px;text-align:center}
  .boxY{border:1px solid #f59e0b;background:#211b19;border-radius:12px;padding:8px;text-align:center}
  .batBox{border:1px solid #22c55e;background:#0a1f24;border-radius:12px;padding:12px;margin-top:10px}
  .batRow{display:flex;justify-content:space-between;align-items:center}
  .bigG{font-size:22px;font-weight:800;color:#22c55e}
  .bigR{font-size:18px;font-weight:800;color:#ef4444}
  .bigY{font-size:18px;font-weight:800;color:#f59e0b}
  .bigC{font-size:18px;font-weight:800;color:#38bdf8}
  .lbl{font-size:11px;color:#94a3b8;margin-top:2px}
  .cells{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:10px}
  .cell{background:#091224;border:1px solid #1e3256;border-radius:10px;padding:8px;text-align:center}
  .mono{font-family:monospace;font-size:12px;background:#070d1a;border:1px solid #1e3256;border-radius:10px;padding:10px;color:#cbd5e1;line-height:1.5;margin-top:8px}
  input,button{width:100%;padding:10px;border-radius:10px;border:1px solid #274472;background:#091224;color:#fff;margin-top:8px;font-size:14px}
  button{background:#0284c7;border:0;font-weight:700;cursor:pointer}
  button.grn{background:#059669}
</style>
</head>
<body>
  <div class="top">
    <span class="pill">HW SENERGY-4K-RS485</span>
    <span class="pill" id="netInfo">Dang tai...</span>
  </div>

  <div class="card">
    <div class="pvBox">
      <div class="bigG" id="pvW">0 W</div>
      <div class="lbl" id="pvSub">0.0 V | 0.00 A (R9 x0.01) - CONG SUAT PV</div>
    </div>

    <div class="grid3">
      <div class="boxR">
        <div class="bigR" id="gV">0 V</div>
        <div class="lbl">DIEN AP LUOI</div>
        <div class="bigR" id="gW" style="margin-top:4px">0 W</div>
        <div class="lbl" id="gAF">0.0 A | 50.00 Hz</div>
      </div>

      <div class="boxG">
        <div style="font-weight:800;color:#22c55e">SENERGY<br>4KW</div>
        <div class="lbl" id="invT" style="margin-top:6px">0.0 °C</div>
        <div class="pill" style="margin-top:6px;font-size:11px;color:#22c55e">RS485<br>(9600 ID1)</div>
      </div>

      <div class="boxY">
        <div class="bigY" id="lW">0 W</div>
        <div class="lbl">CONG SUAT TAI</div>
        <div class="lbl" id="lA" style="margin-top:4px">0.0 A</div>
      </div>
    </div>

    <div class="batBox">
      <div style="text-align:center" class="bigG" id="bW">0 W</div>
      <div class="batRow" style="margin-top:8px">
        <div>
          <div class="bigC" id="bV">26.40 V</div>
          <div class="lbl">DIEN AP</div>
          <div class="bigG" id="bA" style="margin-top:6px">0.00 A</div>
          <div class="lbl">DONG DIEN</div>
          <div class="lbl" id="totCap" style="margin-top:6px">7.6 kWh · 280 Ah</div>
        </div>
        <div style="text-align:right">
          <div class="bigC" id="soc">80 %</div>
          <div class="lbl">DUNG LUONG</div>
          <div class="bigY" id="bT" style="margin-top:6px">28.0 °C</div>
          <div class="lbl">NHIET DO</div>
          <div class="lbl" id="remCap" style="margin-top:6px">6.1 kWh · 224 Ah</div>
        </div>
      </div>
    </div>
  </div>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <b>BMS PIN LUU TRU (8S 280Ah)</b>
      <span class="lbl" id="deltaMv">Lech cell: 0 mV</span>
    </div>
    <div class="cells" id="cellsGrid"></div>
    <div class="lbl" id="bmsState" style="margin-top:10px">JK-BMS UART: Dang doc...</div>
  </div>

  <div class="card">
    <b>Trang thai RS485 & Quet thanh ghi</b>
    <div class="mono" id="rsStat">RS485: ...</div>
    <div class="mono" id="scanInfo">Quet dai: ...</div>
    <div class="mono" id="rawBox">Raw: ...</div>
    <button class="grn" onclick="fetch('/poll').then(loadData)">Quet lai RS485 ngay</button>
  </div>

  <div class="card">
    <b>Cai lai Wi-Fi & Cap nhat OTA (.bin)</b>
    <form method="POST" action="/wifi">
      <input name="ssid" placeholder="Ten Wi-Fi moi" required>
      <input name="pass" type="password" placeholder="Mat khau Wi-Fi">
      <button type="submit">Luu Wi-Fi & Khoi dong lai</button>
    </form>
    <form method="POST" action="/update" enctype="multipart/form-data" style="margin-top:12px">
      <input type="file" name="update" accept=".bin" required>
      <button type="submit">Nap OTA (.bin)</button>
    </form>
  </div>

<script>
async function loadData(){
  try{
    const r = await fetch('/api');
    const d = await r.json();
    document.getElementById('netInfo').textContent = 'WI-FI: ' + d.ssid + ' (' + d.ip + ')';
    document.getElementById('pvW').textContent = d.pvW + ' W';
    document.getElementById('pvSub').textContent = d.pvV.toFixed(1) + ' V | ' + d.pvA.toFixed(2) + ' A (R9 x0.01) - CONG SUAT PV';
    document.getElementById('gV').textContent = d.gV + ' V';
    document.getElementById('gW').textContent = d.gW + ' W';
    document.getElementById('gAF').textContent = d.gA.toFixed(1) + ' A | ' + d.gF.toFixed(2) + ' Hz';
    document.getElementById('invT').textContent = d.invT.toFixed(1) + ' °C';
    document.getElementById('lW').textContent = d.lW + ' W';
    document.getElementById('lA').textContent = d.lA.toFixed(1) + ' A';
    document.getElementById('bW').textContent = d.bW + ' W';
    document.getElementById('bV').textContent = d.bV.toFixed(2) + ' V';
    document.getElementById('bA').textContent = (d.bA >= 0 ? '+' : '') + d.bA.toFixed(2) + ' A';
    document.getElementById('soc').textContent = d.soc + ' %';
    document.getElementById('bT').textContent = d.bT.toFixed(1) + ' °C';
    document.getElementById('totCap').textContent = d.totKwh.toFixed(1) + ' kWh · 280 Ah';
    document.getElementById('remCap').textContent = d.remKwh.toFixed(1) + ' kWh · ' + d.remAh + ' Ah';
    document.getElementById('deltaMv').textContent = 'Lech cell ' + d.deltaMv + ' mV';
    document.getElementById('bmsState').textContent = 'JK-BMS UART: Sac ' + (d.chg ? 'SAN SANG' : 'NGAT') + ' | Xa ' + (d.dis ? 'SAN SANG' : 'NGAT');
    document.getElementById('rsStat').textContent = 'RS485 (9600bps, ID=1, GPIO 26/27): Gui ' + d.tx + ' | OK ' + d.ok;
    document.getElementById('scanInfo').textContent = 'Quet dai: ' + d.scanInfo;
    document.getElementById('rawBox').textContent = 'Raw ' + d.scanReg + ': ' + d.raw.map((v,i)=>'R'+i+'='+v).join(' | ');

    let cHtml = '';
    d.cells.forEach((v, idx) => {
      cHtml += '<div class="cell"><div class="lbl">C' + (idx+1) + '</div><div class="bigC" style="font-size:15px">' + v.toFixed(3) + 'V</div></div>';
    });
    document.getElementById('cellsGrid').innerHTML = cHtml;
  }catch(e){}
}
loadData();
setInterval(loadData, 2500);
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);

  prefs.begin("solar_cfg", false);
  wifiSsid = prefs.getString("ssid", DEFAULT_WIFI_SSID);
  wifiPass = prefs.getString("pass", DEFAULT_WIFI_PASS);

  Serial1.begin(9600, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  Serial2.begin(115200, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
    delay(250);
  }

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
  });
  server.on("/api", HTTP_GET, []() {
    server.send(200, "application/json", buildJsonData());
  });
  server.on("/poll", HTTP_GET, []() {
    pollSenergyInverter();
    pollJkBms();
    server.send(200, "text/plain", "OK");
  });
  server.on("/wifi", HTTP_POST, []() {
    String s = server.arg("ssid");
    String p = server.arg("pass");
    if (s.length() > 0) {
      prefs.putString("ssid", s);
      prefs.putString("pass", p);
    }
    server.send(200, "text/plain; charset=utf-8", "Da luu Wi-Fi, dang khoi dong lai...");
    delay(1000);
    ESP.restart();
  });
  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain; charset=utf-8", Update.hasError() ? "OTA Loi!" : "OTA Thanh cong! Dang khoi dong lai...");
    delay(1000);
    ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.begin();
  pollSenergyInverter();
  pollJkBms();
}

void loop() {
  server.handleClient();

  static unsigned long lastPollMs = 0;
  if (millis() - lastPollMs >= 2500) {
    lastPollMs = millis();
    pollSenergyInverter();
    pollJkBms();
  }

  static unsigned long lastWifiCheckMs = 0;
  if (millis() - lastWifiCheckMs >= 15000) {
    lastWifiCheckMs = millis();
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect();
      WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    }
  }
}
