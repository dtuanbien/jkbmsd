#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Update.h>
#include <time.h>

// =====================================================================
// 1. KHU VỰC DỄ CHỈNH SỬA NHANH (WIFI, AP, NTP, CHÂN GPIO, BAUD)
// =====================================================================
const char* WIFI_SSID = "TUAN BIEN";
const char* WIFI_PASS = "76767676";

const char* AP_SSID   = "SolarGateway_ESP32";
const char* AP_PASS   = "12345678";

const char* NTP_SERVER_1 = "vn.pool.ntp.org";
const char* NTP_SERVER_2 = "pool.ntp.org";
const char* NTP_SERVER_3 = "time.google.com";
const long  GMT_OFFSET_SEC = 7 * 3600; // GMT+7
const int   DAYLIGHT_OFFSET_SEC = 0;

// Cặp chân 16, 17 cho JK-BMS (UART2)
#define BMS_RX_PIN      16
#define BMS_TX_PIN      17
#define BMS_BAUD        115200   // Đổi thành 9600 nếu BMS của bạn chạy 9600

// Cặp chân 26, 27 cho RS485 biến tần (UART1)
#define INV485_RX_PIN   26
#define INV485_TX_PIN   27
#define INV485_BAUD     9600
#define INV_SLAVE_ID    1

// Bật true khi đã xác nhận đúng thanh ghi Modbus của Senergy 4kW
static const bool ENABLE_MODBUS_WRITE = false;

static const uint16_t REG_MAX_DISCHARGE_W = 0x1000;
static const uint16_t REG_EXPORT_LIMIT_W  = 0x1001;
static const uint16_t REG_MAX_CHG_VOLT_01 = 0x1002;
static const uint16_t REG_MIN_SOC_CUTOFF  = 0x1003;

HardwareSerial BmsSerial(2);
HardwareSerial InvSerial(1);
WebServer server(80);
Preferences prefs;

// =====================================================================
// 2. DỮ LIỆU HỆ THỐNG, LỊCH ĐIỀU KHIỂN & LOG DEBUG
// =====================================================================
struct SystemState {
  float pvPowerW = 0.0f;
  float gridPowerW = 0.0f;
  float loadPowerW = 0.0f;
  float batPowerW = 0.0f;
  float batVoltageV = 0.0f;
  float batCurrentA = 0.0f;
  int   batSoc = 0;
  float batTempC = 0.0f;
  float cellVoltV[24] = {0};
  int   cellCount = 8;
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  bool  bmsOnline = false;
  bool  invOnline = false;
  unsigned long lastBmsMs = 0;
  unsigned long lastInvMs = 0;
  unsigned long bmsRxBytes = 0;
  unsigned long bmsFramesOk = 0;
  int   activeMaxDischargeW = 0;
  int   activeExportLimitW = 0;
  String lastBmsHex = "";
} state;

struct ScheduleConfig {
  int   s1StartMin = 7 * 60;
  int   s1EndMin   = 16 * 60;
  int   s1MaxDischargeW = 100;
  int   s1ExportLimitW  = 500;

  int   s2StartMin = 16 * 60;
  int   s2EndMin   = 7 * 60;
  int   s2MaxDischargeW = 1700;
  int   s2ExportLimitW  = 0;

  int   minSocCutoff = 20;
  float maxChargeVolt = 27.6f;
  bool  autoScheduleEnabled = true;
} cfg;

// =====================================================================
// 3. GIAO DIỆN WEB (HTML + CSS + JS)
// =====================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Senergy 4kW & JK-BMS Controller</title>
<style>
  :root {
    --bg: #0a1120;
    --card: #121e36;
    --card2: #182746;
    --line: #29406e;
    --text: #eef4ff;
    --muted: #93a7c9;
    --green: #22c55e;
    --blue: #38bdf8;
    --amber: #f59e0b;
    --red: #ef4444;
  }
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: var(--bg); color: var(--text); padding: 12px; }
  .wrap { max-width: 1020px; margin: 0 auto; }
  .topbar {
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
    gap: 10px; background: var(--card); border: 1px solid var(--line);
    border-radius: 14px; padding: 12px 16px; margin-bottom: 12px;
  }
  .sub { font-size: 12px; color: var(--muted); }
  .badge {
    display: inline-block; padding: 4px 10px; border-radius: 999px; font-size: 12px;
    border: 1px solid var(--line); background: var(--card2); margin-left: 6px;
  }
  .ok { color: #86efac; border-color: rgba(34,197,94,0.4); background: rgba(34,197,94,0.14); }
  .warn { color: #fca5a5; border-color: rgba(239,68,68,0.4); background: rgba(239,68,68,0.14); }
  .card {
    background: var(--card); border: 1px solid var(--line);
    border-radius: 14px; padding: 14px; margin-bottom: 12px;
  }
  .card h3 { margin: 0 0 10px 0; font-size: 13px; letter-spacing: 0.3px; color: var(--muted); text-transform: uppercase; }
  .flow-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(160px, 1fr)); gap: 10px; }
  .node {
    background: var(--card2); border: 1px solid var(--line);
    border-radius: 12px; padding: 12px; text-align: center;
  }
  .node .pwr { font-size: 21px; font-weight: 700; margin-top: 4px; }
  .bms-layout { display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); gap: 12px; }
  .ring {
    width: 84px; height: 84px; border-radius: 50%;
    border: 6px solid var(--green); display: flex; flex-direction: column;
    align-items: center; justify-content: center; margin: 6px auto 10px auto;
    background: rgba(34,197,94,0.08);
  }
  .ring strong { font-size: 19px; }
  .ring span { font-size: 11px; color: var(--muted); }
  .val-big { font-size: 24px; font-weight: 700; text-align: center; }
  .cells-box {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(95px, 1fr));
    gap: 8px; margin-top: 10px;
  }
  .cell-item {
    background: var(--card2); border: 1px solid var(--line);
    border-radius: 8px; padding: 7px 8px; text-align: center; font-size: 12px;
  }
  .cell-item strong { display: block; font-size: 13px; margin-top: 2px; color: #bae6fd; }
  .form-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(185px, 1fr)); gap: 10px; }
  label { display: block; font-size: 12px; color: var(--muted); margin-bottom: 4px; }
  input[type="number"], input[type="time"], input[type="file"] {
    width: 100%; padding: 8px 10px; border-radius: 8px;
    border: 1px solid var(--line); background: var(--bg); color: var(--text); font-size: 14px;
  }
  .chk-row { display: flex; align-items: center; gap: 8px; margin-top: 10px; }
  .chk-row input { width: auto; }
  button {
    background: #2563eb; color: #fff; border: none; border-radius: 10px;
    padding: 10px 16px; font-weight: 600; cursor: pointer; margin-top: 12px;
  }
  button:hover { background: #1d4ed8; }
  .msg { margin-top: 8px; font-size: 13px; color: #86efac; min-height: 18px; }
  .mono {
    font-family: monospace; font-size: 12px; word-break: break-all;
    background: var(--bg); border: 1px solid var(--line); border-radius: 8px; padding: 8px;
  }
  hr { border: 0; border-top: 1px solid var(--line); margin: 12px 0; }
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <div>
      <strong>SENERGY 4KW HYBRID + JK-BMS</strong>
      <div class="sub" id="clockStr">Đang đồng bộ thời gian...</div>
    </div>
    <div>
      <span class="badge warn" id="bmsBadge">BMS: Offline</span>
      <span class="badge warn" id="invBadge">INV: Offline</span>
    </div>
  </div>

  <div class="card">
    <h3>Luồng năng lượng & biến tần</h3>
    <div class="flow-grid">
      <div class="node">
        <div class="sub">Mặt trời (PV)</div>
        <div class="pwr" id="pvW" style="color:var(--green);">0 W</div>
      </div>
      <div class="node">
        <div class="sub">Tải sử dụng</div>
        <div class="pwr" id="loadW" style="color:var(--amber);">0 W</div>
      </div>
      <div class="node">
        <div class="sub">Lưới điện (+Mua / -Đẩy)</div>
        <div class="pwr" id="gridW" style="color:var(--blue);">0 W</div>
      </div>
      <div class="node">
        <div class="sub">Ắc quy (+Xả / -Sạc)</div>
        <div class="pwr" id="batW">0 W</div>
      </div>
    </div>
    <div class="sub" style="margin-top:10px;" id="activeLimitsStr">
      Đang áp dụng: Xả tối đa -- W | Giới hạn đẩy lưới -- W
    </div>
  </div>

  <div class="bms-layout">
    <div class="card">
      <h3>Thông số JK-BMS</h3>
      <div class="ring">
        <strong id="socVal">--%</strong>
        <span>SOC</span>
      </div>
      <div class="val-big" id="voltVal">-- V</div>
      <div class="sub" style="text-align:center; margin-top:4px;" id="currTempVal">
        Dòng: -- A | Nhiệt: -- °C
      </div>
      <div class="sub" style="text-align:center; margin-top:4px;" id="cellDeltaVal">
        Cell Min/Max: -- / -- V (Lệch: -- mV)
      </div>
      <div class="sub" style="text-align:center; margin-top:6px;" id="bmsDiagStr">
        UART RX bytes: 0 | Frames OK: 0
      </div>
      <div class="cells-box" id="cellsBox"></div>
    </div>

    <div class="card">
      <h3>Cài đặt thông số lưu trữ</h3>
      <label for="minSocCutoff">SOC ngắt xả bảo vệ (%)</label>
      <input type="number" id="minSocCutoff" min="5" max="85" step="1">

      <label for="maxChargeVolt" style="margin-top:10px;">Điện áp sạc tối đa (V)</label>
      <input type="number" id="maxChargeVolt" min="20.0" max="60.0" step="0.1">

      <div class="chk-row">
        <input type="checkbox" id="autoScheduleEnabled">
        <label for="autoScheduleEnabled" style="margin:0;">Bật tự động điều khiển theo lịch giờ</label>
      </div>

      <div style="margin-top:12px;">
        <div class="sub" style="margin-bottom:4px;">Dữ liệu thô UART BMS (HEX):</div>
        <div class="mono" id="rawHexBox">Chưa nhận byte nào từ GPIO16/17</div>
      </div>
    </div>
  </div>

  <div class="card">
    <h3>Lịch công suất xả & đẩy lưới (nhập số trực tiếp)</h3>
    <div class="form-grid">
      <div>
        <label for="s1Start">Khung 1 - Bắt đầu</label>
        <input type="time" id="s1Start">
      </div>
      <div>
        <label for="s1End">Khung 1 - Kết thúc</label>
        <input type="time" id="s1End">
      </div>
      <div>
        <label for="s1MaxDischargeW">Khung 1 - Công suất xả tối đa (W)</label>
        <input type="number" id="s1MaxDischargeW" min="0" max="4000" step="10">
      </div>
      <div>
        <label for="s1ExportLimitW">Khung 1 - Giới hạn đẩy lưới (W)</label>
        <input type="number" id="s1ExportLimitW" min="0" max="4000" step="10">
      </div>
    </div>

    <hr>

    <div class="form-grid">
      <div>
        <label for="s2Start">Khung 2 - Bắt đầu</label>
        <input type="time" id="s2Start">
      </div>
      <div>
        <label for="s2End">Khung 2 - Kết thúc</label>
        <input type="time" id="s2End">
      </div>
      <div>
        <label for="s2MaxDischargeW">Khung 2 - Công suất xả tối đa (W)</label>
        <input type="number" id="s2MaxDischargeW" min="0" max="4000" step="10">
      </div>
      <div>
        <label for="s2ExportLimitW">Khung 2 - Giới hạn đẩy lưới (W)</label>
        <input type="number" id="s2ExportLimitW" min="0" max="4000" step="10">
      </div>
    </div>

    <button type="button" onclick="saveConfig()">Lưu & Áp dụng cấu hình</button>
    <div class="msg" id="saveMsg"></div>
  </div>

  <div class="card">
    <h3>Cập nhật firmware OTA (.bin)</h3>
    <form method="POST" action="/update" enctype="multipart/form-data">
      <input type="file" name="update" accept=".bin" required>
      <button type="submit">Nạp firmware OTA</button>
    </form>
  </div>
</div>

<script>
function minToHHMM(m) {
  m = ((m % 1440) + 1440) % 1440;
  const h = String(Math.floor(m / 60)).padStart(2, '0');
  const mi = String(m % 60).padStart(2, '0');
  return `${h}:${mi}`;
}
function hhmmToMin(str) {
  const parts = (str || "00:00").split(':').map(Number);
  return ((parts[0] || 0) * 60 + (parts[1] || 0)) % 1440;
}

async function loadConfig() {
  const res = await fetch('/api/config');
  if (!res.ok) return;
  const c = await res.json();
  s1Start.value = minToHHMM(c.s1StartMin);
  s1End.value = minToHHMM(c.s1EndMin);
  s1MaxDischargeW.value = c.s1MaxDischargeW;
  s1ExportLimitW.value = c.s1ExportLimitW;

  s2Start.value = minToHHMM(c.s2StartMin);
  s2End.value = minToHHMM(c.s2EndMin);
  s2MaxDischargeW.value = c.s2MaxDischargeW;
  s2ExportLimitW.value = c.s2ExportLimitW;

  minSocCutoff.value = c.minSocCutoff;
  maxChargeVolt.value = c.maxChargeVolt;
  autoScheduleEnabled.checked = !!c.autoScheduleEnabled;
}

async function saveConfig() {
  const payload = {
    s1StartMin: hhmmToMin(s1Start.value),
    s1EndMin: hhmmToMin(s1End.value),
    s1MaxDischargeW: Number(s1MaxDischargeW.value),
    s1ExportLimitW: Number(s1ExportLimitW.value),
    s2StartMin: hhmmToMin(s2Start.value),
    s2EndMin: hhmmToMin(s2End.value),
    s2MaxDischargeW: Number(s2MaxDischargeW.value),
    s2ExportLimitW: Number(s2ExportLimitW.value),
    minSocCutoff: Number(minSocCutoff.value),
    maxChargeVolt: Number(maxChargeVolt.value),
    autoScheduleEnabled: autoScheduleEnabled.checked
  };
  const res = await fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  });
  saveMsg.textContent = res.ok ? 'Đã lưu và cập nhật lịch điều khiển!' : 'Lỗi lưu cấu hình!';
  setTimeout(() => { saveMsg.textContent = ''; }, 3000);
}

function renderCells(cells) {
  if (!Array.isArray(cells) || cells.length === 0) return;
  cellsBox.innerHTML = cells.map((v, i) =>
    `<div class="cell-item">Cell ${i + 1}<strong>${Number(v).toFixed(3)}V</strong></div>`
  ).join('');
}

async function pollState() {
  try {
    const res = await fetch('/api/state');
    if (!res.ok) return;
    const d = await res.json();

    clockStr.textContent = 'Thời gian: ' + d.timeStr + ' | Mạng: ' + d.netInfo;
    bmsBadge.textContent = 'BMS: ' + (d.bmsOnline ? 'Online' : 'Offline');
    bmsBadge.className = 'badge ' + (d.bmsOnline ? 'ok' : 'warn');
    invBadge.textContent = 'INV: ' + (d.invOnline ? 'Online' : 'Offline');
    invBadge.className = 'badge ' + (d.invOnline ? 'ok' : 'warn');

    pvW.textContent = Math.round(d.pvPowerW) + ' W';
    loadW.textContent = Math.round(d.loadPowerW) + ' W';
    gridW.textContent = Math.round(d.gridPowerW) + ' W';
    batW.textContent = Math.round(d.batPowerW) + ' W';

    socVal.textContent = d.batSoc + '%';
    voltVal.textContent = Number(d.batVoltageV).toFixed(2) + ' V';
    currTempVal.textContent =
      `Dòng: ${Number(d.batCurrentA).toFixed(1)} A | Nhiệt: ${Number(d.batTempC).toFixed(1)} °C`;
    const deltaMv = Math.round((Number(d.cellMaxV) - Number(d.cellMinV)) * 1000);
    cellDeltaVal.textContent =
      `Cell Min/Max: ${Number(d.cellMinV).toFixed(3)} / ${Number(d.cellMaxV).toFixed(3)} V (Lệch: ${deltaMv} mV)`;
    activeLimitsStr.textContent =
      `Đang áp dụng: Xả tối đa ${d.activeMaxDischargeW} W | Giới hạn đẩy lưới ${d.activeExportLimitW} W`;
    bmsDiagStr.textContent =
      `UART RX bytes: ${d.bmsRxBytes} | Frames OK: ${d.bmsFramesOk}`;
    if (d.lastBmsHex && d.lastBmsHex.length > 0) {
      rawHexBox.textContent = d.lastBmsHex;
    }

    renderCells(d.cells);
  } catch (e) {}
}

loadConfig();
pollState();
setInterval(pollState, 1500);
</script>
</body>
</html>
)rawliteral";

// =====================================================================
// 4. XỬ LÝ THỜI GIAN & LỊCH THEO KHUNG GIỜ
// =====================================================================
bool isMinuteInWindow(int nowMin, int startMin, int endMin) {
  startMin = ((startMin % 1440) + 1440) % 1440;
  endMin   = ((endMin % 1440) + 1440) % 1440;
  if (startMin == endMin) return true;
  if (startMin < endMin) {
    return (nowMin >= startMin && nowMin < endMin);
  }
  return (nowMin >= startMin || nowMin < endMin);
}

int getCurrentMinutesOfDay() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 100)) return -1;
  return timeinfo.tm_hour * 60 + timeinfo.tm_min;
}

String getCurrentTimeString() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 100)) return "Chưa đồng bộ NTP";
  char buf[24];
  strftime(buf, sizeof(buf), "%H:%M:%S %d/%m/%Y", &timeinfo);
  return String(buf);
}

// =====================================================================
// 5. ĐỌC KHUNG DỮ LIỆU JK-BMS (UART 0x4E 0x57)
// =====================================================================
uint8_t bmsBuf[512];
size_t  bmsIdx = 0;

uint16_t readBe16(const uint8_t* p) {
  return ((uint16_t)p[0] << 8) | (uint16_t)p[1];
}

void recordHexSample(const uint8_t* buf, size_t len) {
  size_t showLen = (len > 48) ? 48 : len;
  char out[160];
  size_t pos = 0;
  for (size_t i = 0; i < showLen && pos + 4 < sizeof(out); i++) {
    pos += snprintf(out + pos, sizeof(out) - pos, "%02X ", buf[i]);
  }
  out[pos] = '\0';
  state.lastBmsHex = String(out);
}

void parseJkFrame(const uint8_t* frame, size_t len) {
  if (len < 11 || frame[0] != 0x4E || frame[1] != 0x57) return;

  size_t i = 11;
  float minV = 99.0f, maxV = 0.0f;
  int foundCells = 0;

  while (i + 1 < len) {
    uint8_t id = frame[i++];
    if (id == 0x79) {
      if (i >= len) break;
      uint8_t nCells = frame[i++];
      if (i + (size_t)nCells * 3 > len) break;
      if (nCells > 24) nCells = 24;
      state.cellCount = nCells;
      for (int c = 0; c < nCells; c++) {
        uint16_t mv = readBe16(&frame[i + c * 3 + 1]);
        float v = mv / 1000.0f;
        if (v > 1.0f && v < 5.0f) {
          state.cellVoltV[c] = v;
          if (v < minV) minV = v;
          if (v > maxV) maxV = v;
          foundCells++;
        }
      }
      i += (size_t)nCells * 3;
    } else if (id == 0x80 && i + 1 < len) {
      state.batTempC = (int16_t)readBe16(&frame[i]);
      i += 2;
    } else if (id == 0x83 && i + 1 < len) {
      state.batVoltageV = readBe16(&frame[i]) * 0.01f;
      i += 2;
    } else if (id == 0x84 && i + 1 < len) {
      int16_t rawI = (int16_t)readBe16(&frame[i]);
      float curA = (rawI < 0) ? -((rawI & 0x7FFF) * 0.01f) : (rawI * 0.01f);
      state.batCurrentA = curA;
      i += 2;
    } else if (id == 0x85 && i < len) {
      state.batSoc = frame[i];
      i += 1;
    } else if (id == 0x86 && i < len) {
      i += 1;
    } else if (id == 0x87 && i + 1 < len) {
      i += 2;
    } else if (id == 0x89 && i + 3 < len) {
      i += 4;
    } else if (id == 0x8A && i + 1 < len) {
      i += 2;
    } else if (id == 0x8B && i + 1 < len) {
      i += 2;
    } else if (id == 0x8E && i + 1 < len) {
      i += 2;
    } else {
      break;
    }
  }

  if (foundCells > 0) {
    state.cellMinV = minV;
    state.cellMaxV = maxV;
  }
  state.batPowerW = state.batVoltageV * state.batCurrentA;
  state.bmsOnline = true;
  state.bmsFramesOk++;
  state.lastBmsMs = millis();
}

void requestJkPoll() {
  static const uint8_t reqCmd[13] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00, 0x06, 0x03, 0x00, 0x00, 0x6E
  };
  BmsSerial.write(reqCmd, sizeof(reqCmd));
}

void pollBmsSerial() {
  while (BmsSerial.available()) {
    uint8_t b = BmsSerial.read();
    state.bmsRxBytes++;
    if (bmsIdx == 0 && b != 0x4E) {
      continue;
    }
    bmsBuf[bmsIdx++] = b;
    recordHexSample(bmsBuf, bmsIdx);
    if (bmsIdx >= 4) {
      uint16_t frameLen = readBe16(&bmsBuf[2]) + 2;
      if (frameLen > sizeof(bmsBuf)) {
        bmsIdx = 0;
        continue;
      }
      if (bmsIdx >= frameLen) {
        parseJkFrame(bmsBuf, frameLen);
        bmsIdx = 0;
      }
    }
  }
  if (state.bmsOnline && (millis() - state.lastBmsMs > 10000)) {
    state.bmsOnline = false;
  }
}

// =====================================================================
// 6. MODBUS RTU RS485 VỚI BIẾN TẦN SENERGY 4KW
// =====================================================================
uint16_t modbusCRC16(const uint8_t* buf, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (int i = 8; i != 0; i--) {
      if ((crc & 0x0001) != 0) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

bool writeInverterHoldingReg(uint8_t slaveId, uint16_t regAddr, uint16_t value) {
  uint8_t frame[8];
  frame[0] = slaveId;
  frame[1] = 0x06;
  frame[2] = (regAddr >> 8) & 0xFF;
  frame[3] = regAddr & 0xFF;
  frame[4] = (value >> 8) & 0xFF;
  frame[5] = value & 0xFF;
  uint16_t crc = modbusCRC16(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (InvSerial.available()) InvSerial.read();
  InvSerial.write(frame, 8);
  InvSerial.flush();

  uint8_t resp[8];
  int idx = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 250 && idx < 8) {
    if (InvSerial.available()) {
      resp[idx++] = InvSerial.read();
    }
  }
  bool ok = (idx >= 6 && resp[0] == slaveId && resp[1] == 0x06);
  if (ok) {
    state.invOnline = true;
    state.lastInvMs = millis();
  }
  return ok;
}

void applyScheduleToInverter() {
  int nowMin = getCurrentMinutesOfDay();
  int targetDischargeW = cfg.s1MaxDischargeW;
  int targetExportW    = cfg.s1ExportLimitW;

  if (cfg.autoScheduleEnabled && nowMin >= 0) {
    if (isMinuteInWindow(nowMin, cfg.s2StartMin, cfg.s2EndMin)) {
      targetDischargeW = cfg.s2MaxDischargeW;
      targetExportW    = cfg.s2ExportLimitW;
    } else if (isMinuteInWindow(nowMin, cfg.s1StartMin, cfg.s1EndMin)) {
      targetDischargeW = cfg.s1MaxDischargeW;
      targetExportW    = cfg.s1ExportLimitW;
    }
  }

  if (state.bmsOnline && state.batSoc <= cfg.minSocCutoff) {
    targetDischargeW = 0;
  }

  state.activeMaxDischargeW = targetDischargeW;
  state.activeExportLimitW    = targetExportW;

  if (ENABLE_MODBUS_WRITE) {
    writeInverterHoldingReg(INV_SLAVE_ID, REG_MAX_DISCHARGE_W, (uint16_t)targetDischargeW);
    writeInverterHoldingReg(INV_SLAVE_ID, REG_EXPORT_LIMIT_W,  (uint16_t)targetExportW);
    writeInverterHoldingReg(INV_SLAVE_ID, REG_MAX_CHG_VOLT_01, (uint16_t)(cfg.maxChargeVolt * 10.0f));
    writeInverterHoldingReg(INV_SLAVE_ID, REG_MIN_SOC_CUTOFF,  (uint16_t)cfg.minSocCutoff);
  }

  if (state.invOnline && (millis() - state.lastInvMs > 15000)) {
    state.invOnline = false;
  }
}

// =====================================================================
// 7. LƯU & ĐỌC CẤU HÌNH NVS
// =====================================================================
void loadConfig() {
  prefs.begin("solar_cfg", true);
  cfg.s1StartMin = prefs.getInt("s1Start", 7 * 60);
  cfg.s1EndMin   = prefs.getInt("s1End", 16 * 60);
  cfg.s1MaxDischargeW = prefs.getInt("s1Dis", 100);
  cfg.s1ExportLimitW  = prefs.getInt("s1Exp", 500);

  cfg.s2StartMin = prefs.getInt("s2Start", 16 * 60);
  cfg.s2EndMin   = prefs.getInt("s2End", 7 * 60);
  cfg.s2MaxDischargeW = prefs.getInt("s2Dis", 1700);
  cfg.s2ExportLimitW  = prefs.getInt("s2Exp", 0);

  cfg.minSocCutoff = prefs.getInt("minSoc", 20);
  cfg.maxChargeVolt = prefs.getFloat("maxV", 27.6f);
  cfg.autoScheduleEnabled = prefs.getBool("autoSch", true);
  prefs.end();
}

void saveConfig() {
  prefs.begin("solar_cfg", false);
  prefs.putInt("s1Start", cfg.s1StartMin);
  prefs.putInt("s1End", cfg.s1EndMin);
  prefs.putInt("s1Dis", cfg.s1MaxDischargeW);
  prefs.putInt("s1Exp", cfg.s1ExportLimitW);

  prefs.putInt("s2Start", cfg.s2StartMin);
  prefs.putInt("s2End", cfg.s2EndMin);
  prefs.putInt("s2Dis", cfg.s2MaxDischargeW);
  prefs.putInt("s2Exp", cfg.s2ExportLimitW);

  prefs.putInt("minSoc", cfg.minSocCutoff);
  prefs.putFloat("maxV", cfg.maxChargeVolt);
  prefs.putBool("autoSch", cfg.autoScheduleEnabled);
  prefs.end();
}

// =====================================================================
// 8. CÁC ROUTE HTTP & OTA
// =====================================================================
String getNetworkInfoString() {
  bool staOk = (WiFi.status() == WL_CONNECTED);
  bool apOn  = (WiFi.getMode() & WIFI_AP);
  String info = "";
  if (staOk) {
    info += "STA " + WiFi.localIP().toString();
  }
  if (apOn) {
    if (info.length() > 0) info += " | ";
    info += "AP (" + String(AP_SSID) + ") " + WiFi.softAPIP().toString();
  }
  return (info.length() > 0) ? info : "Offline";
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleGetConfig() {
  JsonDocument doc;
  doc["s1StartMin"] = cfg.s1StartMin;
  doc["s1EndMin"]   = cfg.s1EndMin;
  doc["s1MaxDischargeW"] = cfg.s1MaxDischargeW;
  doc["s1ExportLimitW"]  = cfg.s1ExportLimitW;

  doc["s2StartMin"] = cfg.s2StartMin;
  doc["s2EndMin"]   = cfg.s2EndMin;
  doc["s2MaxDischargeW"] = cfg.s2MaxDischargeW;
  doc["s2ExportLimitW"]  = cfg.s2ExportLimitW;

  doc["minSocCutoff"] = cfg.minSocCutoff;
  doc["maxChargeVolt"] = cfg.maxChargeVolt;
  doc["autoScheduleEnabled"] = cfg.autoScheduleEnabled;

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handlePostConfig() {
  if (!server.hasArg("plain")) {
    server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  JsonDocument doc;
  if (deserializeJson(doc, server.arg("plain"))) {
    server.send(400, "application/json", "{\"ok\":false}");
    return;
  }

  cfg.s1StartMin = doc["s1StartMin"] | cfg.s1StartMin;
  cfg.s1EndMin   = doc["s1EndMin"]   | cfg.s1EndMin;
  cfg.s1MaxDischargeW = doc["s1MaxDischargeW"] | cfg.s1MaxDischargeW;
  cfg.s1ExportLimitW  = doc["s1ExportLimitW"]  | cfg.s1ExportLimitW;

  cfg.s2StartMin = doc["s2StartMin"] | cfg.s2StartMin;
  cfg.s2EndMin   = doc["s2EndMin"]   | cfg.s2EndMin;
  cfg.s2MaxDischargeW = doc["s2MaxDischargeW"] | cfg.s2MaxDischargeW;
  cfg.s2ExportLimitW  = doc["s2ExportLimitW"]  | cfg.s2ExportLimitW;

  cfg.minSocCutoff = doc["minSocCutoff"] | cfg.minSocCutoff;
  cfg.maxChargeVolt = doc["maxChargeVolt"] | cfg.maxChargeVolt;
  cfg.autoScheduleEnabled = doc["autoScheduleEnabled"] | cfg.autoScheduleEnabled;

  saveConfig();
  applyScheduleToInverter();
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleGetState() {
  JsonDocument doc;
  doc["timeStr"] = getCurrentTimeString();
  doc["netInfo"] = getNetworkInfoString();
  doc["bmsOnline"] = state.bmsOnline;
  doc["invOnline"] = state.invOnline;
  doc["pvPowerW"] = state.pvPowerW;
  doc["loadPowerW"] = state.loadPowerW;
  doc["gridPowerW"] = state.gridPowerW;
  doc["batPowerW"] = state.batPowerW;
  doc["batSoc"] = state.batSoc;
  doc["batVoltageV"] = state.batVoltageV;
  doc["batCurrentA"] = state.batCurrentA;
  doc["batTempC"] = state.batTempC;
  doc["cellMinV"] = state.cellMinV;
  doc["cellMaxV"] = state.cellMaxV;
  doc["activeMaxDischargeW"] = state.activeMaxDischargeW;
  doc["activeExportLimitW"] = state.activeExportLimitW;
  doc["bmsRxBytes"] = state.bmsRxBytes;
  doc["bmsFramesOk"] = state.bmsFramesOk;
  doc["lastBmsHex"] = state.lastBmsHex;

  JsonArray cellsArr = doc["cells"].to<JsonArray>();
  int n = (state.cellCount > 0 && state.cellCount <= 24) ? state.cellCount : 8;
  for (int i = 0; i < n; i++) {
    cellsArr.add(state.cellVoltV[i]);
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleUpdateUpload() {
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    Update.write(upload.buf, upload.currentSize);
  } else if (upload.status == UPLOAD_FILE_END) {
    Update.end(true);
  }
}

void handleUpdateDone() {
  if (Update.hasError()) {
    server.send(500, "text/plain; charset=utf-8", "Nạp OTA thất bại!");
  } else {
    server.send(200, "text/plain; charset=utf-8", "Nạp OTA thành công! Đang khởi động lại...");
    delay(1000);
    ESP.restart();
  }
}

// =====================================================================
// 9. SETUP & LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  BmsSerial.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);
  InvSerial.begin(INV485_BAUD, SERIAL_8N1, INV485_RX_PIN, INV485_TX_PIN);

  loadConfig();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
  }

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }

  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3);
  applyScheduleToInverter();
  requestJkPoll();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/config", HTTP_GET, handleGetConfig);
  server.on("/api/config", HTTP_POST, handlePostConfig);
  server.on("/api/state", HTTP_GET, handleGetState);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.begin();
}

unsigned long lastPollMs = 0;
unsigned long lastSchedMs = 0;

void loop() {
  server.handleClient();
  pollBmsSerial();

  if (millis() - lastPollMs >= 2000) {
    lastPollMs = millis();
    requestJkPoll();
  }

  if (millis() - lastSchedMs >= 5000) {
    lastSchedMs = millis();
    applyScheduleToInverter();
  }
}
