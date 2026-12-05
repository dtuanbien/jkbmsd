#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Update.h>
#include <time.h>

// ================= CẤU HÌNH WIFI & NTP =================
const char* WIFI_SSID = "TEN_WIFI_NHA_BAN";
const char* WIFI_PASS = "MAT_KHAU_WIFI";
const char* NTP_SERVER = "pool.ntp.org";
const long  GMT_OFFSET_SEC = 7 * 3600; // GMT+7 (Việt Nam)
const int   DAYLIGHT_OFFSET_SEC = 0;

// ================= ĐỊNH NGHĨA CHÂN GPIO =================
#define BMS_RX_PIN    16
#define BMS_TX_PIN    17

#define INV485_RX_PIN 27
#define INV485_TX_PIN 26

HardwareSerial BmsSerial(2);
HardwareSerial InvSerial(1);
WebServer server(80);
Preferences prefs;

// ================= DỮ LIỆU TRẠNG THÁI HỆ THỐNG =================
struct SystemState {
  float pvPowerW = 0.0;
  float gridPowerW = 0.0;     // Dương: mua lưới, Âm: đẩy lưới
  float loadPowerW = 0.0;
  float batPowerW = 0.0;      // Dương: xả pin, Âm: sạc pin
  float batVoltageV = 52.8;
  float batCurrentA = 0.0;
  int   batSoc = 85;
  float batTempC = 28.0;
  float cellMinV = 3.290;
  float cellMaxV = 3.305;
  String invStatus = "Online (RS485)";
  String bmsStatus = "Online (JK UART)";
  int activeMaxDischargeW = 0;
  int activeExportLimitW = 0;
} state;

// ================= CẤU HÌNH LỊCH XẢ & ĐẨY LƯỚI =================
struct ScheduleConfig {
  // Khung 1 (mặc định ban ngày 07:00 - 16:00: hạn chế xả)
  int s1StartMin = 7 * 60;
  int s1EndMin   = 16 * 60;
  int s1MaxDischargeW = 100;
  int s1ExportLimitW  = 500;

  // Khung 2 (mặc định chiều tối đến sáng 16:00 - 07:00: xả tối đa 1700W)
  int s2StartMin = 16 * 60;
  int s2EndMin   = 7 * 60;
  int s2MaxDischargeW = 1700;
  int s2ExportLimitW  = 0;

  // Ngưỡng bảo vệ lưu trữ
  int minSocCutoff = 20;
  float maxChargeVolt = 55.2;
  bool autoScheduleEnabled = true;
} cfg;

// ================= GIAO DIỆN WEB (HTML + CSS + JS) =================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Solar & JK-BMS Monitor</title>
<style>
  :root {
    --bg: #0b1324;
    --card: #13203a;
    --card2: #182847;
    --line: #283f6b;
    --text: #eef4ff;
    --muted: #93a7c8;
    --green: #22c55e;
    --blue: #38bdf8;
    --amber: #f59e0b;
    --red: #ef4444;
  }
  * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: var(--bg); color: var(--text); padding: 14px; }
  .wrap { max-width: 980px; margin: 0 auto; }
  .topbar {
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
    gap: 10px; background: var(--card); border: 1px solid var(--line);
    border-radius: 14px; padding: 12px 16px; margin-bottom: 14px;
  }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; background: rgba(34,197,94,0.16); color: #86efac; border: 1px solid rgba(34,197,94,0.35); }
  .grid3 { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; margin-bottom: 14px; }
  .card {
    background: var(--card); border: 1px solid var(--line);
    border-radius: 14px; padding: 14px;
  }
  .card h3 { margin: 0 0 8px 0; font-size: 14px; color: var(--muted); font-weight: 600; }
  .val-big { font-size: 24px; font-weight: 700; margin: 4px 0; }
  .sub { font-size: 12px; color: var(--muted); }
  .flow-box {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
    gap: 10px; align-items: center; text-align: center;
  }
  .node {
    background: var(--card2); border: 1px solid var(--line);
    border-radius: 12px; padding: 12px 8px;
  }
  .node .lbl { font-size: 12px; color: var(--muted); }
  .node .pwr { font-size: 19px; font-weight: 700; margin-top: 4px; color: var(--blue); }
  .bms-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 12px; margin-bottom: 14px; }
  .ring {
    width: 78px; height: 78px; border-radius: 50%;
    border: 6px solid var(--green); display: flex; flex-direction: column;
    align-items: center; justify-content: center; margin: 8px auto;
    background: rgba(34,197,94,0.08);
  }
  .ring strong { font-size: 18px; }
  .ring span { font-size: 11px; color: var(--muted); }
  .form-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(190px, 1fr)); gap: 10px; }
  label { display: block; font-size: 12px; color: var(--muted); margin-bottom: 4px; }
  input[type="number"], input[type="time"], input[type="file"] {
    width: 100%; padding: 8px 10px; border-radius: 8px;
    border: 1px solid var(--line); background: var(--bg); color: var(--text); font-size: 14px;
  }
  .row-inline { display: flex; align-items: center; gap: 8px; margin-top: 8px; }
  .row-inline input[type="checkbox"] { width: auto; }
  button {
    background: #2563eb; color: #fff; border: none; border-radius: 10px;
    padding: 10px 16px; font-weight: 600; cursor: pointer; margin-top: 12px;
  }
  button:hover { background: #1d4ed8; }
  .msg { margin-top: 8px; font-size: 13px; color: #86efac; min-height: 18px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <div>
      <strong>SENERGY 4KW + JK-BMS GATEWAY</strong>
      <div class="sub" id="clockStr">Đang đồng bộ thời gian...</div>
    </div>
    <div>
      <span class="badge" id="bmsBadge">BMS: --</span>
      <span class="badge" id="invBadge">INV: --</span>
    </div>
  </div>

  <!-- SƠ ĐỒ LUỒNG NĂNG LƯỢNG -->
  <div class="card" style="margin-bottom:14px;">
    <h3>LUỒNG NĂNG LƯỢNG HỆ THỐNG</h3>
    <div class="flow-box">
      <div class="node">
        <div class="lbl">MẶT TRỜI (PV)</div>
        <div class="pwr" id="pvW" style="color:var(--green);">0 W</div>
      </div>
      <div class="node">
        <div class="lbl">BIẾN TẦN / TẢI</div>
        <div class="pwr" id="loadW" style="color:var(--amber);">0 W</div>
      </div>
      <div class="node">
        <div class="lbl">LƯỚI ĐIỆN (+Mua / -Đẩy)</div>
        <div class="pwr" id="gridW" style="color:var(--blue);">0 W</div>
      </div>
      <div class="node">
        <div class="lbl">PIN (+Xả / -Sạc)</div>
        <div class="pwr" id="batW">0 W</div>
      </div>
    </div>
    <div class="sub" style="margin-top:10px;" id="activeLimitsStr">
      Đang áp dụng: Xả tối đa -- W | Giới hạn đẩy lưới -- W
    </div>
  </div>

  <!-- THÔNG SỐ BMS & LƯU TRỮ -->
  <div class="bms-grid">
    <div class="card" style="text-align:center;">
      <h3>KHỐI PIN 8S (JK-BMS)</h3>
      <div class="ring">
        <strong id="socVal">--%</strong>
        <span>SOC</span>
      </div>
      <div class="val-big" id="voltVal">-- V</div>
      <div class="sub" id="currTempVal">Dòng: -- A | Nhiệt: -- °C</div>
      <div class="sub" id="cellDeltaVal" style="margin-top:4px;">Cell Min/Max: -- / -- V</div>
    </div>

    <div class="card">
      <h3>CÀI ĐẶT THÔNG SỐ LƯU TRỮ</h3>
      <label>SOC ngắt xả bảo vệ (%)</label>
      <input type="number" id="minSocCutoff" min="5" max="80" step="1">

      <label style="margin-top:8px;">Điện áp sạc tối đa (V)</label>
      <input type="number" id="maxChargeVolt" min="48.0" max="60.0" step="0.1">

      <div class="row-inline">
        <input type="checkbox" id="autoScheduleEnabled">
        <label for="autoScheduleEnabled" style="margin:0;">Bật tự động điều khiển theo khung giờ</label>
      </div>
    </div>
  </div>

  <!-- CÀI ĐẶT CÔNG SUẤT XẢ & ĐẨY LƯỚI THEO LỊCH -->
  <div class="card" style="margin-bottom:14px;">
    <h3>LỊCH CÔNG SUẤT XẢ & ĐẨY LƯỚI (NHẬP SỐ TRỰC TIẾP)</h3>
    <div class="form-grid">
      <div>
        <label>Khung 1 - Bắt đầu</label>
        <input type="time" id="s1Start">
      </div>
      <div>
        <label>Khung 1 - Kết thúc</label>
        <input type="time" id="s1End">
      </div>
      <div>
        <label>Khung 1 - Công suất xả tối đa (W)</label>
        <input type="number" id="s1MaxDischargeW" min="0" max="4000" step="10">
      </div>
      <div>
        <label>Khung 1 - Giới hạn đẩy lưới (W)</label>
        <input type="number" id="s1ExportLimitW" min="0" max="4000" step="10">
      </div>
    </div>

    <hr style="border:0; border-top:1px solid var(--line); margin:12px 0;">

    <div class="form-grid">
      <div>
        <label>Khung 2 - Bắt đầu</label>
        <input type="time" id="s2Start">
      </div>
      <div>
        <label>Khung 2 - Kết thúc</label>
        <input type="time" id="s2End">
      </div>
      <div>
        <label>Khung 2 - Công suất xả tối đa (W)</label>
        <input type="number" id="s2MaxDischargeW" min="0" max="4000" step="10">
      </div>
      <div>
        <label>Khung 2 - Giới hạn đẩy lưới (W)</label>
        <input type="number" id="s2ExportLimitW" min="0" max="4000" step="10">
      </div>
    </div>

    <button onclick="saveConfig()">Lưu & Áp dụng ngay</button>
    <div class="msg" id="saveMsg"></div>
  </div>

  <!-- CẬP NHẬT FIRMWARE OTA -->
  <div class="card">
    <h3>CẬP NHẬT FIRMWARE OTA (.BIN)</h3>
    <form method="POST" action="/update" enctype="multipart/form-data">
      <input type="file" name="update" accept=".bin" required>
      <button type="submit">Nạp Firmware OTA</button>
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
  const [h, m] = str.split(':').map(Number);
  return (h || 0) * 60 + (m || 0);
}

async function loadInitialConfig() {
  const res = await fetch('/api/config');
  const c = await res.json();
  document.getElementById('s1Start').value = minToHHMM(c.s1StartMin);
  document.getElementById('s1End').value = minToHHMM(c.s1EndMin);
  document.getElementById('s1MaxDischargeW').value = c.s1MaxDischargeW;
  document.getElementById('s1ExportLimitW').value = c.s1ExportLimitW;

  document.getElementById('s2Start').value = minToHHMM(c.s2StartMin);
  document.getElementById('s2End').value = minToHHMM(c.s2EndMin);
  document.getElementById('s2MaxDischargeW').value = c.s2MaxDischargeW;
  document.getElementById('s2ExportLimitW').value = c.s2ExportLimitW;

  document.getElementById('minSocCutoff').value = c.minSocCutoff;
  document.getElementById('maxChargeVolt').value = c.maxChargeVolt;
  document.getElementById('autoScheduleEnabled').checked = c.autoScheduleEnabled;
}

async function saveConfig() {
  const payload = {
    s1StartMin: hhmmToMin(document.getElementById('s1Start').value),
    s1EndMin: hhmmToMin(document.getElementById('s1End').value),
    s1MaxDischargeW: Number(document.getElementById('s1MaxDischargeW').value),
    s1ExportLimitW: Number(document.getElementById('s1ExportLimitW').value),
    s2StartMin: hhmmToMin(document.getElementById('s2Start').value),
    s2EndMin: hhmmToMin(document.getElementById('s2End').value),
    s2MaxDischargeW: Number(document.getElementById('s2MaxDischargeW').value),
    s2ExportLimitW: Number(document.getElementById('s2ExportLimitW').value),
    minSocCutoff: Number(document.getElementById('minSocCutoff').value),
    maxChargeVolt: Number(document.getElementById('maxChargeVolt').value),
    autoScheduleEnabled: document.getElementById('autoScheduleEnabled').checked
  };
  const res = await fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  });
  const msg = document.getElementById('saveMsg');
  msg.textContent = res.ok ? 'Đã lưu cấu hình thành công!' : 'Lỗi lưu cấu hình!';
  setTimeout(() => msg.textContent = '', 3000);
}

async function pollState() {
  try {
    const res = await fetch('/api/state');
    const d = await res.json();
    document.getElementById('clockStr').textContent = 'Thời gian hệ thống: ' + d.timeStr;
    document.getElementById('bmsBadge').textContent = 'BMS: ' + d.bmsStatus;
    document.getElementById('invBadge').textContent = 'INV: ' + d.invStatus;

    document.getElementById('pvW').textContent = Math.round(d.pvPowerW) + ' W';
    document.getElementById('loadW').textContent = Math.round(d.loadPowerW) + ' W';
    document.getElementById('gridW').textContent = Math.round(d.gridPowerW) + ' W';
    document.getElementById('batW').textContent = Math.round(d.batPowerW) + ' W';

    document.getElementById('socVal').textContent = d.batSoc + '%';
    document.getElementById('voltVal').textContent = Number(d.batVoltageV).toFixed(2) + ' V';
    document.getElementById('currTempVal').textContent =
      `Dòng: ${Number(d.batCurrentA).toFixed(1)} A | Nhiệt: ${Number(d.batTempC).toFixed(1)} °C`;
    document.getElementById('cellDeltaVal').textContent =
      `Cell Min/Max: ${Number(d.cellMinV).toFixed(3)} / ${Number(d.cellMaxV).toFixed(3)} V`;
    document.getElementById('activeLimitsStr').textContent =
      `Đang áp dụng: Xả tối đa ${d.activeMaxDischargeW} W | Giới hạn đẩy lưới ${d.activeExportLimitW} W`;
  } catch (e) {}
}

loadInitialConfig();
pollState();
setInterval(pollState, 1500);
</script>
</body>
</html>
)rawliteral";

// ================= XỬ LÝ LỊCH THEO THỜI GIAN =================
bool isMinuteInWindow(int nowMin, int startMin, int endMin) {
  startMin = ((startMin % 1440) + 1440) % 1440;
  endMin   = ((endMin % 1440) + 1440) % 1440;
  if (startMin == endMin) return true;
  if (startMin < endMin) {
    return (nowMin >= startMin && nowMin < endMin);
  }
  // Qua nửa đêm (ví dụ 16:00 -> 07:00)
  return (nowMin >= startMin || nowMin < endMin);
}

int getCurrentMinutesOfDay() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 200)) return -1;
  return timeinfo.tm_hour * 60 + timeinfo.tm_min;
}

String getCurrentTimeString() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 200)) return "Chưa đồng bộ NTP";
  char buf[24];
  strftime(buf, sizeof(buf), "%H:%M:%S %d/%m/%Y", &timeinfo);
  return String(buf);
}

// ================= MODBUS RTU CRC16 & GỬI LỆNH BIẾN TẦN =================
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

// Hàm mẫu ghi 1 thanh ghi Holding (Function 0x06) qua RS485 biến tần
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
  delay(50);

  uint8_t resp[8];
  int idx = 0;
  unsigned long start = millis();
  while (millis() - start < 250 && idx < 8) {
    if (InvSerial.available()) {
      resp[idx++] = InvSerial.read();
    }
  }
  return (idx >= 6 && resp[0] == slaveId && resp[1] == 0x06);
}

// Áp dụng thông số lưu trữ & công suất xả/đẩy lưới xuống biến tần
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

  // Nếu pin chạm ngưỡng SOC ngắt xả bảo vệ thì ép xả = 0W
  if (state.batSoc <= cfg.minSocCutoff) {
    targetDischargeW = 0;
  }

  state.activeMaxDischargeW = targetDischargeW;
  state.activeExportLimitW    = targetExportW;

  // TODO: Thay địa chỉ thanh ghi (REG_MAX_DISCHARGE_W, REG_EXPORT_LIMIT_W, REG_MAX_CHG_VOLT)
  // theo đúng tài liệu Modbus của biến tần Senergy 4kW thực tế của bạn.
  // Ví dụ minh họa gọi hàm:
  // writeInverterHoldingReg(1, 0x1000, (uint16_t)targetDischargeW);
  // writeInverterHoldingReg(1, 0x1001, (uint16_t)targetExportW);
  // writeInverterHoldingReg(1, 0x1002, (uint16_t)(cfg.maxChargeVolt * 10));
}

// ================= ĐỌC DỮ LIỆU JK-BMS (UART) =================
// Lưu ý: Khung giao tiếp JK-BMS có thể là giao thức JK chuẩn (header 0x55 0xAA / 0x4E 0x57)
// tùy phiên bản firmware BMS; hàm dưới giữ luồng đọc non-blocking để không chặn web.
void pollBmsData() {
  while (BmsSerial.available()) {
    uint8_t b = BmsSerial.read();
    (void)b;
    // Phân tích khung dữ liệu BMS tại đây và cập nhật state.batVoltageV, state.batCurrentA,
    // state.batSoc, state.batTempC, state.cellMinV, state.cellMaxV, state.batPowerW
  }
}

// ================= LƯU & ĐỌC CẤU HÌNH NVS =================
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
  cfg.maxChargeVolt = prefs.getFloat("maxV", 55.2f);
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

// ================= ROUTES HTTP =================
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
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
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
  doc["bmsStatus"] = state.bmsStatus;
  doc["invStatus"] = state.invStatus;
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
    server.send(200, "text/plain; charset=utf-8", "Nạp OTA thành công! ESP32 đang khởi động lại...");
    delay(1000);
    ESP.restart();
  }
}

void setup() {
  Serial.begin(115200);
  BmsSerial.begin(115200, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);
  InvSerial.begin(9600, SERIAL_8N1, INV485_RX_PIN, INV485_TX_PIN);

  loadConfig();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(300);
  }

  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER);
  applyScheduleToInverter();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/config", HTTP_GET, handleGetConfig);
  server.on("/api/config", HTTP_POST, handlePostConfig);
  server.on("/api/state", HTTP_GET, handleGetState);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.begin();
}

unsigned long lastTick = 0;
void loop() {
  server.handleClient();
  pollBmsData();

  if (millis() - lastTick >= 5000) {
    lastTick = millis();
    applyScheduleToInverter();
  }
}
