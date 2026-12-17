#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Update.h>
#include <time.h>
#include "driver/twai.h"

// ================= PHAN CUNG (PINOUT) =================
// RS485 Senergy (Serial1)
#define RS485_RX_PIN    27
#define RS485_TX_PIN    26
#define RS485_BAUD      9600
#define MODBUS_SLAVE_ID 1

// JK-BMS UART (Serial2)
#define BMS_RX_PIN      16
#define BMS_TX_PIN      17
#define BMS_BAUD        115200

// CAN Pylon 500kbps (SN65HVD230)
#define CAN_TX_PIN      5
#define CAN_RX_PIN      4

// ================= CAU HINH MAC DINH =================
String apSsid   = "Senergy-4K-ESP32";
String apPass   = "12345678";
String staSsid  = "TUAN BIEN";
String staPass  = "76767676";

// Chi so & he so thanh ghi Modbus (0x1300..+32)
int   gridIdx   = 1;
float gridScale = 0.1f;
int   loadIdx   = 11;
float loadScale = 0.1f;
int   pvIdx     = 0;
float pvScale   = 0.1f;

// Lich xa theo tung khung gio (toi da 4 khung gio)
struct TimeSlot {
  int startHour;
  int endHour;
  int dischargeW;
};

#define MAX_SLOTS 4
TimeSlot slots[MAX_SLOTS] = {
  {7, 16, 5},
  {16, 24, 1700},
  {0, 7, 1700},
  {-1, -1, 0}
};
int defaultDischargeW = 1700;

// Nguong loc dong xa/sac nho cua BMS (W)
float bmsDeadbandW = 20.0f;

// ================= BIEN TRANG THAI =================
WebServer server(80);
Preferences prefs;

// Du lieu Inverter (Modbus)
float invGridW = 0;
float invLoadW = 0;
float invPvW   = 0;
bool  rs485Ok  = false;
uint32_t lastModbusMs = 0;

// Du lieu JK-BMS (UART)
float bmsVoltage = 0;
float bmsCurrent = 0;
float bmsPowerW  = 0;
int   bmsSoc     = 0;
float bmsTemp    = 0;
bool  bmsOk      = false;
uint32_t bmsFrames = 0;
uint32_t lastBmsMs = 0;

// Du lieu CAN
bool canOk = false;
uint32_t canTxCount = 0;
uint32_t canErrCount = 0;
uint32_t lastCanMs = 0;

// ================= HAM CRC16 MODBUS =================
uint16_t modbusCRC(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t pos = 0; pos < len; pos++) {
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

// ================= DOC RS485 SENERGY =================
void pollSenergyModbus() {
  uint8_t req[8];
  req[0] = MODBUS_SLAVE_ID;
  req[1] = 0x03;
  req[2] = 0x13;
  req[3] = 0x00;
  req[4] = 0x00;
  req[5] = 0x20;
  uint16_t crc = modbusCRC(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  while (Serial1.available()) Serial1.read();
  Serial1.write(req, 8);
  Serial1.flush();

  uint8_t resp[128];
  size_t idx = 0;
  uint32_t start = millis();
  while (millis() - start < 350 && idx < sizeof(resp)) {
    if (Serial1.available()) {
      resp[idx++] = Serial1.read();
    }
  }

  if (idx >= 5 + 64 && resp[0] == MODBUS_SLAVE_ID && resp[1] == 0x03) {
    uint16_t calcCrc = modbusCRC(resp, idx - 2);
    uint16_t rxCrc   = resp[idx - 2] | (resp[idx - 1] << 8);
    if (calcCrc == rxCrc) {
      auto getReg = [&](int rIdx) -> int16_t {
        if (rIdx < 0 || rIdx >= 32) return 0;
        return (int16_t)((resp[3 + rIdx * 2] << 8) | resp[4 + rIdx * 2]);
      };
      invGridW = getReg(gridIdx) * gridScale;
      invLoadW = abs(getReg(loadIdx)) * loadScale;
      if (pvIdx > 0 && pvIdx < 32) {
        invPvW = max(0.0f, getReg(pvIdx) * pvScale);
      } else {
        invPvW = 0;
      }
      rs485Ok = true;
      return;
    }
  }
  rs485Ok = false;
}

// ================= DOC JK-BMS UART =================
void pollJkBms() {
  static const uint8_t jkCmd[] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  while (Serial2.available()) Serial2.read();
  Serial2.write(jkCmd, sizeof(jkCmd));
  Serial2.flush();

  uint8_t buf[300];
  size_t len = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 250 && len < sizeof(buf)) {
    if (Serial2.available()) {
      buf[len++] = Serial2.read();
    }
  }

  if (len > 100 && buf[0] == 0x4E && buf[1] == 0x57) {
    for (size_t i = 11; i < len - 5; ) {
      uint8_t id = buf[i];
      if (id == 0x79) {
        uint8_t cellLen = buf[i + 1];
        i += 2 + cellLen;
      } else if (id == 0x80) {
        bmsTemp = (int16_t)((buf[i + 1] << 8) | buf[i + 2]);
        i += 3;
      } else if (id == 0x83) {
        bmsVoltage = ((buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
        i += 3;
      } else if (id == 0x84) {
        uint16_t rawI = (buf[i + 1] << 8) | buf[i + 2];
        float amp = (rawI & 0x7FFF) * 0.01f;
        bool isCharge = (rawI & 0x8000) != 0;
        bmsCurrent = isCharge ? amp : -amp;
        i += 3;
      } else if (id == 0x85) {
        bmsSoc = buf[i + 1];
        i += 2;
      } else if (id == 0x68) {
        break;
      } else {
        i++;
      }
    }

    float rawW = bmsVoltage * bmsCurrent;
    if (fabs(rawW) < bmsDeadbandW) {
      bmsPowerW = 0;
      bmsCurrent = 0;
    } else {
      bmsPowerW = rawW;
    }
    bmsFrames++;
    lastBmsMs = millis();
    bmsOk = true;
  } else if (millis() - lastBmsMs > 5000) {
    bmsOk = false;
  }
}

// ================= KHOI TAO & GUI CAN PYLON =================
void initCan() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
    canOk = true;
  } else {
    canOk = false;
  }
}

void sendCanFrame(uint32_t id, const uint8_t *data, uint8_t len) {
  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = 0;
  msg.data_length_code = len;
  memcpy(msg.data, data, len);
  if (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK) {
    canTxCount++;
  } else {
    canErrCount++;
  }
}

// Tra ve cong suat xa (W) theo gio hien tai (0..23)
int getCurrentTargetDischargeW() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    return defaultDischargeW;
  }
  int h = timeinfo.tm_hour;
  for (int i = 0; i < MAX_SLOTS; i++) {
    int s = slots[i].startHour;
    int e = slots[i].endHour;
    if (s >= 0 && s <= 23 && e >= 0 && e <= 24 && s != e) {
      if (s < e) {
        if (h >= s && h < e) return slots[i].dischargeW;
      } else {
        // Ho tro khung gio vuot qua 24h (vi du 22 -> 6)
        if (h >= s || h < e) return slots[i].dischargeW;
      }
    }
  }
  return defaultDischargeW;
}

void sendPylonCan() {
  if (!canOk) return;

  int targetW = getCurrentTargetDischargeW();
  float v = (bmsVoltage > 20.0f) ? bmsVoltage : 26.4f;
  float maxDisA = targetW / v;
  if (maxDisA < 0) maxDisA = 0;
  if (maxDisA > 90.0f) maxDisA = 90.0f;

  uint16_t maxChargeV = 284;
  uint16_t maxChargeA = 800;
  uint16_t maxDisA10  = (uint16_t)(maxDisA * 10.0f);
  uint16_t minDisV    = 240;

  uint8_t d351[8] = {
    (uint8_t)(maxChargeV & 0xFF), (uint8_t)(maxChargeV >> 8),
    (uint8_t)(maxChargeA & 0xFF), (uint8_t)(maxChargeA >> 8),
    (uint8_t)(maxDisA10 & 0xFF),  (uint8_t)(maxDisA10 >> 8),
    (uint8_t)(minDisV & 0xFF),    (uint8_t)(minDisV >> 8)
  };
  sendCanFrame(0x351, d351, 8);

  uint16_t socVal = (uint16_t)constrain(bmsSoc, 0, 100);
  uint16_t sohVal = 100;
  uint8_t d355[8] = {
    (uint8_t)(socVal & 0xFF), (uint8_t)(socVal >> 8),
    (uint8_t)(sohVal & 0xFF), (uint8_t)(sohVal >> 8),
    0, 0, 0, 0
  };
  sendCanFrame(0x355, d355, 8);

  uint16_t v100 = (uint16_t)(v * 100.0f);
  int16_t  i10  = (int16_t)(bmsCurrent * 10.0f);
  int16_t  t10  = (int16_t)(bmsTemp * 10.0f);
  uint8_t d356[8] = {
    (uint8_t)(v100 & 0xFF), (uint8_t)(v100 >> 8),
    (uint8_t)(i10 & 0xFF),  (uint8_t)(i10 >> 8),
    (uint8_t)(t10 & 0xFF),  (uint8_t)(t10 >> 8),
    0, 0
  };
  sendCanFrame(0x356, d356, 8);
}

// ================= LUU / DOC CAU HINH =================
void loadSettings() {
  prefs.begin("senergy", true);
  staSsid           = prefs.getString("staSsid", staSsid);
  staPass           = prefs.getString("staPass", staPass);
  gridIdx           = prefs.getInt("gridIdx", gridIdx);
  gridScale         = prefs.getFloat("gridScale", gridScale);
  loadIdx           = prefs.getInt("loadIdx", loadIdx);
  loadScale         = prefs.getFloat("loadScale", loadScale);
  pvIdx             = prefs.getInt("pvIdx", pvIdx);
  pvScale           = prefs.getFloat("pvScale", pvScale);
  defaultDischargeW = prefs.getInt("defW", defaultDischargeW);
  bmsDeadbandW      = prefs.getFloat("deadW", bmsDeadbandW);

  for (int i = 0; i < MAX_SLOTS; i++) {
    char ks[12], ke[12], kw[12];
    snprintf(ks, sizeof(ks), "s%d", i);
    snprintf(ke, sizeof(ke), "e%d", i);
    snprintf(kw, sizeof(kw), "w%d", i);
    slots[i].startHour  = prefs.getInt(ks, slots[i].startHour);
    slots[i].endHour    = prefs.getInt(ke, slots[i].endHour);
    slots[i].dischargeW = prefs.getInt(kw, slots[i].dischargeW);
  }
  prefs.end();
}

void saveSettings() {
  prefs.begin("senergy", false);
  prefs.putString("staSsid", staSsid);
  prefs.putString("staPass", staPass);
  prefs.putInt("gridIdx", gridIdx);
  prefs.putFloat("gridScale", gridScale);
  prefs.putInt("loadIdx", loadIdx);
  prefs.putFloat("loadScale", loadScale);
  prefs.putInt("pvIdx", pvIdx);
  prefs.putFloat("pvScale", pvScale);
  prefs.putInt("defW", defaultDischargeW);
  prefs.putFloat("deadW", bmsDeadbandW);

  for (int i = 0; i < MAX_SLOTS; i++) {
    char ks[12], ke[12], kw[12];
    snprintf(ks, sizeof(ks), "s%d", i);
    snprintf(ke, sizeof(ke), "e%d", i);
    snprintf(kw, sizeof(kw), "w%d", i);
    prefs.putInt(ks, slots[i].startHour);
    prefs.putInt(ke, slots[i].endHour);
    prefs.putInt(kw, slots[i].dischargeW);
  }
  prefs.end();
}

// ================= GIAO DIEN WEB =================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4K Monitor</title>
<style>
  body{background:#0f172a;color:#f8fafc;font-family:system-ui,sans-serif;margin:0;padding:12px}
  .card{background:#1e293b;border-radius:14px;padding:16px;margin-bottom:12px;box-shadow:0 4px 12px rgba(0,0,0,.3)}
  h2{margin:0 0 12px;font-size:18px;color:#38bdf8}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .box{background:#0f172a;border-radius:10px;padding:12px;text-align:center}
  .val{font-size:24px;font-weight:700;margin:4px 0}
  .lbl{font-size:12px;color:#94a3b8}
  .badge{display:inline-block;padding:4px 8px;border-radius:6px;font-size:12px;margin:2px}
  .ok{background:#065f46;color:#6ee7b7}
  .err{background:#7f1d1d;color:#fca5a5}
  label{display:block;font-size:12px;color:#cbd5e1;margin:6px 0 3px}
  input{width:100%;box-sizing:border-box;background:#0f172a;border:1px solid #334155;color:#fff;padding:8px;border-radius:8px;font-size:14px}
  button{width:100%;background:#0284c7;color:#fff;border:none;padding:12px;border-radius:10px;font-size:15px;font-weight:600;margin-top:12px;cursor:pointer}
  button.green{background:#10b981}
  .row{display:flex;gap:8px;align-items:end}
  .row > div{flex:1}
  .nav{display:flex;gap:8px;margin-bottom:12px}
  .nav button{margin:0;padding:8px;background:#334155}
  .nav button.active{background:#0284c7}
  .hint{font-size:11px;color:#94a3b8;margin-top:4px}
</style>
</head>
<body>
  <div class="nav">
    <button id="btnDash" class="active" onclick="showTab('dash')">Tổng quan</button>
    <button id="btnSet" onclick="showTab('set')">Thiết lập</button>
    <button id="btnOta" onclick="showTab('ota')">OTA</button>
  </div>

  <div id="dash">
    <div class="card">
      <div style="display:flex;justify-content:space-between;align-items:center">
        <h2>Senergy 4K</h2>
        <span id="ipTxt" style="font-size:12px;color:#94a3b8">--</span>
      </div>
      <div class="grid">
        <div class="box"><div class="lbl">MẶT TRỜI (PV)</div><div class="val" style="color:#facc15" id="pvW">0 W</div></div>
        <div class="box"><div class="lbl">TẢI</div><div class="val" style="color:#38bdf8" id="loadW">0 W</div></div>
        <div class="box"><div class="lbl">LƯỚI</div><div class="val" id="gridW">0 W</div></div>
        <div class="box"><div class="lbl">PIN (8S 280Ah)</div><div class="val" style="color:#4ade80" id="soc">0%</div><div class="lbl" id="batDetail">0 V • 0 W</div></div>
      </div>
      <div style="margin-top:10px;text-align:center">
        <span id="bRs" class="badge err">RS485</span>
        <span id="bCan" class="badge err">CAN 500K</span>
        <span id="bBms" class="badge err">BMS</span>
      </div>
      <div style="text-align:center;font-size:12px;color:#94a3b8;margin-top:6px" id="schedInfo">Giờ: --:-- • Mức xả theo giờ: -- W</div>
    </div>
  </div>

  <div id="set" style="display:none">
    <form class="card" method="POST" action="/save">
      <h2>Thiết lập Wi-Fi & Hệ thống</h2>
      <div class="row">
        <div><label>Wi-Fi nhà (SSID)</label><input name="staSsid" id="staSsid"></div>
        <div><label>Mật khẩu Wi-Fi</label><input name="staPass" id="staPass" type="password"></div>
      </div>

      <h2 style="margin-top:16px">Lịch xả theo giờ (0..24)</h2>
      <div class="hint">Nhập giờ bắt đầu và kết thúc (ví dụ 7 đến 16, hoặc 16 đến 24). Đặt Giờ bắt đầu = -1 để tắt khung giờ đó.</div>

      <div class="row">
        <div><label>Khung 1: Từ giờ</label><input type="number" name="s0" id="s0" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e0" id="e0" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w0" id="w0"></div>
      </div>
      <div class="row">
        <div><label>Khung 2: Từ giờ</label><input type="number" name="s1" id="s1" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e1" id="e1" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w1" id="w1"></div>
      </div>
      <div class="row">
        <div><label>Khung 3: Từ giờ</label><input type="number" name="s2" id="s2" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e2" id="e2" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w2" id="w2"></div>
      </div>
      <div class="row">
        <div><label>Khung 4: Từ giờ</label><input type="number" name="s3" id="s3" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e3" id="e3" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w3" id="w3"></div>
      </div>
      <label>Mức xả ngoài khung giờ (W)</label>
      <input type="number" name="defW" id="defW">

      <h2 style="margin-top:16px">Chỉ số Modbus (0x1300..+32)</h2>
      <div class="row">
        <div><label>Chỉ số Lưới</label><input type="number" name="gridIdx" id="gridIdx"></div>
        <div><label>Hệ số Lưới</label><input type="number" step="0.01" name="gridScale" id="gridScale"></div>
      </div>
      <div class="row">
        <div><label>Chỉ số Tải</label><input type="number" name="loadIdx" id="loadIdx"></div>
        <div><label>Hệ số Tải</label><input type="number" step="0.01" name="loadScale" id="loadScale"></div>
      </div>
      <div class="row">
        <div><label>Chỉ số PV (0 = tắt)</label><input type="number" name="pvIdx" id="pvIdx"></div>
        <div><label>Hệ số PV</label><input type="number" step="0.01" name="pvScale" id="pvScale"></div>
      </div>
      <label>Lọc xả/sạc nhỏ BMS về 0 W (W)</label>
      <input type="number" step="1" name="deadW" id="deadW">

      <button type="submit" class="green">Lưu & Gửi xuống thiết bị</button>
    </form>
  </div>

  <div id="ota" style="display:none">
    <form class="card" method="POST" action="/update" enctype="multipart/form-data">
      <h2>Cập nhật Firmware (OTA .bin)</h2>
      <input type="file" name="update" accept=".bin" required>
      <button type="submit">Tải lên & Nạp lại</button>
    </form>
  </div>

<script>
function showTab(t){
  ['dash','set','ota'].forEach(id=>{
    document.getElementById(id).style.display=(id===t?'block':'none');
  });
  document.getElementById('btnDash').className=(t==='dash'?'active':'');
  document.getElementById('btnSet').className=(t==='set'?'active':'');
  document.getElementById('btnOta').className=(t==='ota'?'active':'');
}
function loadData(){
  fetch('/api').then(r=>r.json()).then(d=>{
    document.getElementById('ipTxt').textContent='IP: '+d.ip;
    document.getElementById('pvW').textContent=d.pv.toFixed(0)+' W';
    document.getElementById('loadW').textContent=d.load.toFixed(0)+' W';
    document.getElementById('gridW').textContent=d.grid.toFixed(0)+' W';
    document.getElementById('soc').textContent=d.soc+'%';
    let st = d.batW>0?'Sạc ':d.batW<0?'Xả ':'';
    document.getElementById('batDetail').textContent=d.batV.toFixed(2)+' V • '+st+Math.abs(d.batW).toFixed(0)+' W • '+d.temp.toFixed(1)+'°C';
    document.getElementById('bRs').className='badge '+(d.rsOk?'ok':'err');
    document.getElementById('bCan').className='badge '+(d.canOk?'ok':'err');
    document.getElementById('bBms').className='badge '+(d.bmsOk?'ok':'err');
    document.getElementById('schedInfo').textContent='Giờ: '+d.time+' • Mức xả theo giờ: '+d.targetW+' W';
  }).catch(()=>{});
}
function loadCfg(){
  fetch('/cfg').then(r=>r.json()).then(c=>{
    for(let k in c){ let el=document.getElementById(k); if(el) el.value=c[k]; }
  });
}
loadCfg(); loadData(); setInterval(loadData, 2000);
</script>
</body>
</html>
)rawliteral";

// ================= HTTP HANDLERS =================
void handleApi() {
  struct tm ti;
  char tStr[16] = "--:--";
  if (getLocalTime(&ti)) {
    snprintf(tStr, sizeof(tStr), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  }
  String ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String json = "{";
  json += "\"ip\":\"" + ip + "\",";
  json += "\"time\":\"" + String(tStr) + "\",";
  json += "\"pv\":" + String(invPvW, 1) + ",";
  json += "\"load\":" + String(invLoadW, 1) + ",";
  json += "\"grid\":" + String(invGridW, 1) + ",";
  json += "\"soc\":" + String(bmsSoc) + ",";
  json += "\"batV\":" + String(bmsVoltage, 2) + ",";
  json += "\"batW\":" + String(bmsPowerW, 1) + ",";
  json += "\"temp\":" + String(bmsTemp, 1) + ",";
  json += "\"rsOk\":" + String(rs485Ok ? "true" : "false") + ",";
  json += "\"canOk\":" + String(canOk ? "true" : "false") + ",";
  json += "\"bmsOk\":" + String(bmsOk ? "true" : "false") + ",";
  json += "\"targetW\":" + String(getCurrentTargetDischargeW());
  json += "}";
  server.send(200, "application/json", json);
}

void handleCfg() {
  String json = "{";
  json += "\"staSsid\":\"" + staSsid + "\",";
  json += "\"staPass\":\"" + staPass + "\",";
  json += "\"defW\":" + String(defaultDischargeW) + ",";
  for (int i = 0; i < MAX_SLOTS; i++) {
    json += "\"s" + String(i) + "\":" + String(slots[i].startHour) + ",";
    json += "\"e" + String(i) + "\":" + String(slots[i].endHour) + ",";
    json += "\"w" + String(i) + "\":" + String(slots[i].dischargeW) + ",";
  }
  json += "\"gridIdx\":" + String(gridIdx) + ",";
  json += "\"gridScale\":" + String(gridScale, 2) + ",";
  json += "\"loadIdx\":" + String(loadIdx) + ",";
  json += "\"loadScale\":" + String(loadScale, 2) + ",";
  json += "\"pvIdx\":" + String(pvIdx) + ",";
  json += "\"pvScale\":" + String(pvScale, 2) + ",";
  json += "\"deadW\":" + String(bmsDeadbandW, 0);
  json += "}";
  server.send(200, "application/json", json);
}

void handleSave() {
  if (server.hasArg("staSsid"))   staSsid           = server.arg("staSsid");
  if (server.hasArg("staPass"))   staPass           = server.arg("staPass");
  if (server.hasArg("defW"))      defaultDischargeW = server.arg("defW").toInt();
  for (int i = 0; i < MAX_SLOTS; i++) {
    String ks = "s" + String(i);
    String ke = "e" + String(i);
    String kw = "w" + String(i);
    if (server.hasArg(ks)) slots[i].startHour  = server.arg(ks).toInt();
    if (server.hasArg(ke)) slots[i].endHour    = server.arg(ke).toInt();
    if (server.hasArg(kw)) slots[i].dischargeW = server.arg(kw).toInt();
  }
  if (server.hasArg("gridIdx"))   gridIdx         = server.arg("gridIdx").toInt();
  if (server.hasArg("gridScale")) gridScale       = server.arg("gridScale").toFloat();
  if (server.hasArg("loadIdx"))   loadIdx         = server.arg("loadIdx").toInt();
  if (server.hasArg("loadScale")) loadScale       = server.arg("loadScale").toFloat();
  if (server.hasArg("pvIdx"))     pvIdx           = server.arg("pvIdx").toInt();
  if (server.hasArg("pvScale"))   pvScale         = server.arg("pvScale").toFloat();
  if (server.hasArg("deadW"))     bmsDeadbandW    = server.arg("deadW").toFloat();
  saveSettings();
  server.sendHeader("Location", "/");
  server.send(303);
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  Serial1.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  Serial2.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  loadSettings();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(apSsid.c_str(), apPass.c_str());
  WiFi.begin(staSsid.c_str(), staPass.c_str());

  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  initCan();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });
  server.on("/api", HTTP_GET, handleApi);
  server.on("/cfg", HTTP_GET, handleCfg);
  server.on("/save", HTTP_POST, handleSave);

  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", (Update.hasError()) ? "Loi nap OTA" : "Nap thanh cong! Dang khoi dong lai...");
    delay(500);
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
}

void loop() {
  server.handleClient();

  uint32_t now = millis();
  if (now - lastModbusMs >= 2000) {
    lastModbusMs = now;
    pollSenergyModbus();
  }
  if (now - lastBmsMs >= 1500) {
    lastBmsMs = now;
    pollJkBms();
  }
  if (now - lastCanMs >= 1000) {
    lastCanMs = now;
    sendPylonCan();
  }
}
