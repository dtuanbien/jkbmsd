#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Update.h>
#include <time.h>
#include "driver/twai.h"

// =====================================================================
// 1. CAU HINH PHAN CUNG (PINOUT)
// =====================================================================
#define RS485_RX_PIN      27
#define RS485_TX_PIN      26
#define RS485_BAUD        9600
#define MODBUS_SLAVE_ID   1

#define BMS_RX_PIN        16
#define BMS_TX_PIN        17
#define BMS_BAUD          115200

#define CAN_TX_PIN        5
#define CAN_RX_PIN        4

#define MAX_TIME_SLOTS    4

// =====================================================================
// 2. CAU TRUC DU LIEU & CAU HINH
// =====================================================================
struct DischargeSlot {
  int startHour;
  int endHour;
  int dischargeW;
};

struct SystemConfig {
  String apSsid;
  String apPass;
  String staSsid;
  String staPass;

  int   gridIdx;
  float gridScale;
  int   loadIdx;
  float loadScale;
  int   pvIdx;
  float pvScale;

  int   maxChargeV10;
  int   maxChargeA;
  int   minDischargeV10;
  int   defaultDischargeW;
  float bmsDeadbandW;

  DischargeSlot slots[MAX_TIME_SLOTS];
};

struct TelemetryData {
  bool     rs485Ok;
  uint32_t rs485Frames;
  uint32_t lastRs485Ms;

  bool     canOk;
  uint32_t canTxCount;
  uint32_t canErrCount;
  uint32_t lastCanMs;
  float    activeCanDisA;

  bool     bmsOk;
  uint32_t bmsFrames;
  uint32_t lastBmsMs;
  float    bmsVoltage;
  float    bmsCurrent;
  float    bmsPowerW;
  int      bmsSoc;
  float    bmsTemp;
  uint16_t bmsCellsMv[8];
  uint8_t  bmsCellCount;

  float    pvW;
  float    loadW;
  float    gridW;
  float    pvTodayKwh;
  int      currentTargetW;
};

SystemConfig cfg = {
  "Senergy-4K-ESP32",
  "12345678",
  "TUAN BIEN",
  "76767676",

  1, 0.1f,
  11, 0.1f,
  0, 0.1f,

  284,
  80,
  240,
  1700,
  20.0f,

  {
    {7, 16, 5},
    {16, 24, 1700},
    {0, 7, 1700},
    {-1, -1, 0}
  }
};

TelemetryData state = {};
WebServer server(80);
Preferences prefs;

uint32_t lastModbusPollMs = 0;
uint32_t lastBmsPollMs    = 0;
uint32_t lastCanSendMs    = 0;
uint32_t lastEnergyAccMs  = 0;

// =====================================================================
// 3. TIEN ICH MODBUS CRC16 & THOI GIAN
// =====================================================================
uint16_t calcModbusCRC16(const uint8_t *buf, size_t len) {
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

String getClockString() {
  struct tm ti;
  if (!getLocalTime(&ti, 50)) {
    return "--:--:--";
  }
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  return String(buf);
}

int getTargetDischargeW() {
  struct tm ti;
  if (!getLocalTime(&ti, 50)) {
    return cfg.defaultDischargeW;
  }
  int h = ti.tm_hour;
  for (int i = 0; i < MAX_TIME_SLOTS; i++) {
    int s = cfg.slots[i].startHour;
    int e = cfg.slots[i].endHour;
    if (s >= 0 && s <= 23 && e >= 0 && e <= 24 && s != e) {
      if (s < e) {
        if (h >= s && h < e) return cfg.slots[i].dischargeW;
      } else {
        if (h >= s || h < e) return cfg.slots[i].dischargeW;
      }
    }
  }
  return cfg.defaultDischargeW;
}

// =====================================================================
// 4. GIAO TIEP MODBUS RS485 SENERGY
// =====================================================================
void readSenergyRegisters() {
  uint8_t req[8];
  req[0] = MODBUS_SLAVE_ID;
  req[1] = 0x03;
  req[2] = 0x13;
  req[3] = 0x00;
  req[4] = 0x00;
  req[5] = 0x20;
  uint16_t crc = calcModbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  while (Serial1.available()) Serial1.read();
  Serial1.write(req, sizeof(req));
  Serial1.flush();

  uint8_t resp[128];
  size_t len = 0;
  uint32_t tStart = millis();
  while (millis() - tStart < 350 && len < sizeof(resp)) {
    if (Serial1.available()) {
      resp[len++] = Serial1.read();
    }
  }

  if (len >= 69 && resp[0] == MODBUS_SLAVE_ID && resp[1] == 0x03 && resp[2] == 64) {
    uint16_t rxCrc   = (uint16_t)resp[len - 2] | ((uint16_t)resp[len - 1] << 8);
    uint16_t calcCrc = calcModbusCRC16(resp, len - 2);
    if (rxCrc == calcCrc) {
      auto readRegS16 = [&](int idx) -> int16_t {
        if (idx < 0 || idx >= 32) return 0;
        return (int16_t)(((uint16_t)resp[3 + idx * 2] << 8) | resp[4 + idx * 2]);
      };

      state.gridW = readRegS16(cfg.gridIdx) * cfg.gridScale;
      state.loadW = fabsf(readRegS16(cfg.loadIdx) * cfg.loadScale);

      if (cfg.pvIdx > 0 && cfg.pvIdx < 32) {
        float rawPv = readRegS16(cfg.pvIdx) * cfg.pvScale;
        state.pvW = (rawPv > 0.0f) ? rawPv : 0.0f;
      } else {
        state.pvW = 0.0f;
      }

      state.rs485Ok = true;
      state.rs485Frames++;
      state.lastRs485Ms = millis();
      return;
    }
  }

  if (millis() - state.lastRs485Ms > 6000) {
    state.rs485Ok = false;
  }
}

// =====================================================================
// 5. GIAO TIEP JK-BMS UART (GPIO 16/17)
// =====================================================================
void readJkBmsUart() {
  static const uint8_t cmdJkStatus[] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };

  while (Serial2.available()) Serial2.read();
  Serial2.write(cmdJkStatus, sizeof(cmdJkStatus));
  Serial2.flush();

  uint8_t buf[320];
  size_t len = 0;
  uint32_t tStart = millis();
  while (millis() - tStart < 260 && len < sizeof(buf)) {
    if (Serial2.available()) {
      buf[len++] = Serial2.read();
    }
  }

  if (len >= 120 && buf[0] == 0x4E && buf[1] == 0x57) {
    size_t i = 11;
    while (i + 1 < len) {
      uint8_t tag = buf[i];
      if (tag == 0x79) {
        uint8_t byteLen = buf[i + 1];
        uint8_t nCells = byteLen / 3;
        if (nCells > 8) nCells = 8;
        state.bmsCellCount = nCells;
        for (uint8_t c = 0; c < nCells; c++) {
          size_t base = i + 2 + c * 3;
          if (base + 2 < len) {
            state.bmsCellsMv[c] = ((uint16_t)buf[base + 1] << 8) | buf[base + 2];
          }
        }
        i += 2 + byteLen;
      } else if (tag == 0x80 && i + 2 < len) {
        state.bmsTemp = (float)((int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]));
        i += 3;
      } else if (tag == 0x83 && i + 2 < len) {
        uint16_t rawV = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
        state.bmsVoltage = rawV * 0.01f;
        i += 3;
      } else if (tag == 0x84 && i + 2 < len) {
        uint16_t rawI = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
        float amps = (rawI & 0x7FFF) * 0.01f;
        bool isCharging = ((rawI & 0x8000) != 0);
        state.bmsCurrent = isCharging ? amps : -amps;
        i += 3;
      } else if (tag == 0x85 && i + 1 < len) {
        int rawSoc = buf[i + 1];
        state.bmsSoc = constrain(rawSoc, 0, 100);
        i += 2;
      } else if (tag == 0x68) {
        break;
      } else {
        i++;
      }
    }

    float rawPower = state.bmsVoltage * state.bmsCurrent;
    if (fabsf(rawPower) < cfg.bmsDeadbandW) {
      state.bmsPowerW = 0.0f;
      state.bmsCurrent = 0.0f;
    } else {
      state.bmsPowerW = rawPower;
    }

    state.bmsOk = true;
    state.bmsFrames++;
    state.lastBmsMs = millis();
  } else if (millis() - state.lastBmsMs > 6000) {
    state.bmsOk = false;
  }
}

// =====================================================================
// 6. GIAO TIEP CAN PYLON 500KBPS (SN65HVD230 - GPIO 5/4)
// =====================================================================
void setupCanBus() {
  twai_general_config_t gCfg = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CAN_TX_PIN,
    (gpio_num_t)CAN_RX_PIN,
    TWAI_MODE_NORMAL
  );
  twai_timing_config_t tCfg = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fCfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&gCfg, &tCfg, &fCfg) == ESP_OK && twai_start() == ESP_OK) {
    state.canOk = true;
  } else {
    state.canOk = false;
  }
}

void transmitCanFrame(uint32_t id, const uint8_t *payload, uint8_t dlc) {
  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = dlc;
  memcpy(msg.data, payload, dlc);

  if (twai_transmit(&msg, pdMS_TO_TICKS(15)) == ESP_OK) {
    state.canTxCount++;
    state.lastCanMs = millis();
  } else {
    state.canErrCount++;
  }
}

void sendPylonFrames() {
  if (!state.canOk) return;

  state.currentTargetW = getTargetDischargeW();
  float vPack = (state.bmsVoltage > 20.0f) ? state.bmsVoltage : 26.4f;
  float disAmps = (float)state.currentTargetW / vPack;
  if (disAmps < 0.0f) disAmps = 0.0f;
  if (disAmps > 90.0f) disAmps = 90.0f;
  state.activeCanDisA = disAmps;

  uint16_t chgV10   = (uint16_t)cfg.maxChargeV10;
  uint16_t chgA10   = (uint16_t)(cfg.maxChargeA * 10);
  uint16_t disA10   = (uint16_t)(disAmps * 10.0f);
  uint16_t minV10   = (uint16_t)cfg.minDischargeV10;

  uint8_t frame351[8] = {
    (uint8_t)(chgV10 & 0xFF), (uint8_t)(chgV10 >> 8),
    (uint8_t)(chgA10 & 0xFF), (uint8_t)(chgA10 >> 8),
    (uint8_t)(disA10 & 0xFF), (uint8_t)(disA10 >> 8),
    (uint8_t)(minV10 & 0xFF), (uint8_t)(minV10 >> 8)
  };
  transmitCanFrame(0x351, frame351, 8);

  uint16_t soc = (uint16_t)constrain(state.bmsSoc, 0, 100);
  uint16_t soh = 100;
  uint8_t frame355[8] = {
    (uint8_t)(soc & 0xFF), (uint8_t)(soc >> 8),
    (uint8_t)(soh & 0xFF), (uint8_t)(soh >> 8),
    0, 0, 0, 0
  };
  transmitCanFrame(0x355, frame355, 8);

  uint16_t v100 = (uint16_t)(vPack * 100.0f);
  int16_t  i10  = (int16_t)(state.bmsCurrent * 10.0f);
  int16_t  t10  = (int16_t)(state.bmsTemp * 10.0f);
  uint8_t frame356[8] = {
    (uint8_t)(v100 & 0xFF), (uint8_t)(v100 >> 8),
    (uint8_t)(i10 & 0xFF),  (uint8_t)(i10 >> 8),
    (uint8_t)(t10 & 0xFF),  (uint8_t)(t10 >> 8),
    0, 0
  };
  transmitCanFrame(0x356, frame356, 8);
}

// =====================================================================
// 7. LUU & KHOI PHUC CAU HINH (PREFERENCES)
// =====================================================================
void loadConfigFromFlash() {
  prefs.begin("senergy_cfg", true);
  cfg.staSsid           = prefs.getString("staSsid", cfg.staSsid);
  cfg.staPass           = prefs.getString("staPass", cfg.staPass);
  cfg.gridIdx           = prefs.getInt("gridIdx", cfg.gridIdx);
  cfg.gridScale         = prefs.getFloat("gridScale", cfg.gridScale);
  cfg.loadIdx           = prefs.getInt("loadIdx", cfg.loadIdx);
  cfg.loadScale         = prefs.getFloat("loadScale", cfg.loadScale);
  cfg.pvIdx             = prefs.getInt("pvIdx", cfg.pvIdx);
  cfg.pvScale           = prefs.getFloat("pvScale", cfg.pvScale);
  cfg.maxChargeV10      = prefs.getInt("chgV10", cfg.maxChargeV10);
  cfg.maxChargeA        = prefs.getInt("chgA", cfg.maxChargeA);
  cfg.minDischargeV10   = prefs.getInt("minV10", cfg.minDischargeV10);
  cfg.defaultDischargeW = prefs.getInt("defDisW", cfg.defaultDischargeW);
  cfg.bmsDeadbandW      = prefs.getFloat("deadW", cfg.bmsDeadbandW);

  for (int i = 0; i < MAX_TIME_SLOTS; i++) {
    char kS[12], kE[12], kW[12];
    snprintf(kS, sizeof(kS), "sl_s%d", i);
    snprintf(kE, sizeof(kE), "sl_e%d", i);
    snprintf(kW, sizeof(kW), "sl_w%d", i);
    cfg.slots[i].startHour  = prefs.getInt(kS, cfg.slots[i].startHour);
    cfg.slots[i].endHour    = prefs.getInt(kE, cfg.slots[i].endHour);
    cfg.slots[i].dischargeW = prefs.getInt(kW, cfg.slots[i].dischargeW);
  }
  prefs.end();
}

void saveConfigToFlash() {
  prefs.begin("senergy_cfg", false);
  prefs.putString("staSsid", cfg.staSsid);
  prefs.putString("staPass", cfg.staPass);
  prefs.putInt("gridIdx", cfg.gridIdx);
  prefs.putFloat("gridScale", cfg.gridScale);
  prefs.putInt("loadIdx", cfg.loadIdx);
  prefs.putFloat("loadScale", cfg.loadScale);
  prefs.putInt("pvIdx", cfg.pvIdx);
  prefs.putFloat("pvScale", cfg.pvScale);
  prefs.putInt("chgV10", cfg.maxChargeV10);
  prefs.putInt("chgA", cfg.maxChargeA);
  prefs.putInt("minV10", cfg.minDischargeV10);
  prefs.putInt("defDisW", cfg.defaultDischargeW);
  prefs.putFloat("deadW", cfg.bmsDeadbandW);

  for (int i = 0; i < MAX_TIME_SLOTS; i++) {
    char kS[12], kE[12], kW[12];
    snprintf(kS, sizeof(kS), "sl_s%d", i);
    snprintf(kE, sizeof(kE), "sl_e%d", i);
    snprintf(kW, sizeof(kW), "sl_w%d", i);
    prefs.putInt(kS, cfg.slots[i].startHour);
    prefs.putInt(kE, cfg.slots[i].endHour);
    prefs.putInt(kW, cfg.slots[i].dischargeW);
  }
  prefs.end();
}

// =====================================================================
// 8. GIAO DIEN WEB CO SO DO NHA 3D (ISOMETRIC SVG)
// =====================================================================
const char WEB_PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Senergy 4K 3D</title>
<style>
  *{box-sizing:border-box}
  body{margin:0;padding:12px;background:#0b1120;color:#f1f5f9;font-family:system-ui,-apple-system,sans-serif}
  .wrap{max-width:640px;margin:0 auto}
  .topbar{display:flex;gap:8px;margin-bottom:12px}
  .tab-btn{flex:1;padding:10px;border:none;border-radius:10px;background:#1e293b;color:#cbd5e1;font-weight:600;font-size:14px;cursor:pointer}
  .tab-btn.active{background:#0284c7;color:#ffffff}
  .card{background:#1e293b;border:1px solid #334155;border-radius:14px;padding:14px;margin-bottom:12px}
  .head-row{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}
  .title{margin:0;font-size:17px;color:#38bdf8}
  .sub{font-size:12px;color:#94a3b8}
  .scene-3d{background:radial-gradient(circle at 50% 30%,#172554,#090d16 75%);border:1px solid #1e3a8a;border-radius:12px;padding:8px;margin-bottom:10px}
  .scene-3d svg{width:100%;height:auto;display:block}
  .flow-line{stroke-dasharray:6 6;animation:flowDash 1.1s linear infinite}
  @keyframes flowDash{to{stroke-dashoffset:-12}}
  .grid2{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .metric{background:#0f172a;border-radius:10px;padding:10px;text-align:center}
  .m-lbl{font-size:12px;color:#94a3b8}
  .m-val{font-size:22px;font-weight:700;margin-top:2px}
  .m-sub{font-size:12px;color:#94a3b8;margin-top:2px}
  .status-bar{display:flex;flex-wrap:wrap;justify-content:center;gap:6px;margin-top:10px}
  .pill{padding:4px 10px;border-radius:999px;font-size:12px;font-weight:600}
  .pill.ok{background:#064e3b;color:#6ee7b7}
  .pill.bad{background:#7f1d1d;color:#fca5a5}
  .sec-title{margin:14px 0 6px;font-size:14px;font-weight:700;color:#7dd3fc}
  .hint{font-size:12px;color:#94a3b8;margin-bottom:8px}
  label{display:block;font-size:12px;color:#cbd5e1;margin:6px 0 3px}
  input{width:100%;padding:8px 10px;border-radius:8px;border:1px solid #475569;background:#0f172a;color:#f8fafc;font-size:14px}
  .row3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-bottom:6px}
  .row2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:6px}
  .save-btn{width:100%;padding:12px;border:none;border-radius:10px;background:#10b981;color:#fff;font-size:15px;font-weight:700;margin-top:12px;cursor:pointer}
  .ota-btn{width:100%;padding:12px;border:none;border-radius:10px;background:#0284c7;color:#fff;font-size:15px;font-weight:700;margin-top:12px;cursor:pointer}
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <button id="tDash" class="tab-btn active" onclick="openTab('dash')">Tổng quan 3D</button>
    <button id="tSet" class="tab-btn" onclick="openTab('set')">Thiết lập</button>
    <button id="tOta" class="tab-btn" onclick="openTab('ota')">OTA</button>
  </div>

  <div id="dash">
    <div class="card">
      <div class="head-row">
        <h2 class="title">Senergy 4K Hybrid</h2>
        <span id="clockIp" class="sub">--:--:-- • IP: --</span>
      </div>

      <div class="scene-3d">
        <svg viewBox="0 0 460 230" xmlns="http://www.w3.org/2000/svg">
          <!-- Nen san 3D -->
          <polygon points="230,36 410,122 230,208 50,122" fill="#0f172a" stroke="#1e293b" stroke-width="2"/>

          <!-- Cot dien Luoi (ben trai) -->
          <line x1="95" y1="62" x2="95" y2="128" stroke="#94a3b8" stroke-width="4"/>
          <line x1="80" y1="76" x2="110" y2="76" stroke="#94a3b8" stroke-width="3"/>
          <line x1="84" y1="90" x2="106" y2="90" stroke="#94a3b8" stroke-width="2.5"/>
          <text x="95" y="144" fill="#cbd5e1" font-size="11" text-anchor="middle">LƯỚI</text>
          <text id="svgGrid" x="95" y="158" fill="#f8fafc" font-size="12" font-weight="700" text-anchor="middle">0 W</text>

          <!-- Ngoi nha 3D -->
          <polygon points="175,112 230,86 285,112 230,138" fill="#334155"/>
          <polygon points="175,112 230,138 230,182 175,156" fill="#1e293b"/>
          <polygon points="230,138 285,112 285,156 230,182" fill="#0f172a"/>
          <!-- Cua so sang -->
          <polygon points="242,144 256,137 256,151 242,158" fill="#fde047" opacity="0.85"/>
          <polygon points="262,134 274,128 274,142 262,148" fill="#fde047" opacity="0.85"/>
          <text x="230" y="198" fill="#38bdf8" font-size="11" font-weight="700" text-anchor="middle">TẢI: <tspan id="svgLoad">0 W</tspan></text>

          <!-- Gian pin 3D (ben phai) -->
          <polygon points="325,118 355,104 385,118 355,132" fill="#10b981"/>
          <polygon points="325,118 355,132 355,164 325,150" fill="#065f46"/>
          <polygon points="355,132 385,118 385,150 355,164" fill="#064e3b"/>
          <text x="355" y="178" fill="#4ade80" font-size="11" font-weight="700" text-anchor="middle">PIN <tspan id="svgSoc">0%</tspan></text>
          <text id="svgBatW" x="355" y="192" fill="#a7f3d0" font-size="11" text-anchor="middle">0 W</text>

          <!-- Dan pin mat troi 3D (phia tren) -->
          <g transform="translate(185,22)">
            <polygon points="0,24 45,4 90,24 45,44" fill="#1d4ed8" stroke="#60a5fa" stroke-width="1.5"/>
            <line x1="22" y1="14" x2="67" y2="34" stroke="#93c5fd" stroke-width="1"/>
            <line x1="45" y1="4" x2="45" y2="44" stroke="#93c5fd" stroke-width="1"/>
          </g>
          <text x="230" y="16" fill="#facc15" font-size="12" font-weight="700" text-anchor="middle">PV: <tspan id="svgPv">0 W</tspan></text>

          <!-- Duong luong nang luong dong -->
          <line id="linePv" x1="230" y1="66" x2="230" y2="108" stroke="#facc15" stroke-width="2.5" class="flow-line"/>
          <line id="lineGrid" x1="108" y1="115" x2="180" y2="132" stroke="#94a3b8" stroke-width="2.5" class="flow-line"/>
          <line id="lineBat" x1="325" y1="138" x2="282" y2="146" stroke="#4ade80" stroke-width="2.5" class="flow-line"/>
        </svg>
      </div>

      <div class="grid2">
        <div class="metric">
          <div class="m-lbl">MẶT TRỜI (PV)</div>
          <div id="pvW" class="m-val" style="color:#facc15">0 W</div>
          <div id="pvKwh" class="m-sub">Hôm nay: 0.00 kWh</div>
        </div>
        <div class="metric">
          <div class="m-lbl">TẢI</div>
          <div id="loadW" class="m-val" style="color:#38bdf8">0 W</div>
          <div class="m-sub">Tiêu thụ tức thời</div>
        </div>
        <div class="metric">
          <div class="m-lbl">LƯỚI</div>
          <div id="gridW" class="m-val">0 W</div>
          <div id="gridDir" class="m-sub">Cân bằng</div>
        </div>
        <div class="metric">
          <div class="m-lbl">PIN (8S 280Ah)</div>
          <div id="batSoc" class="m-val" style="color:#4ade80">0%</div>
          <div id="batInfo" class="m-sub">0.00 V • 0 W • 0.0°C</div>
        </div>
      </div>

      <div class="status-bar">
        <span id="pRs" class="pill bad">RS485</span>
        <span id="pCan" class="pill bad">CAN 500K</span>
        <span id="pBms" class="pill bad">BMS UART</span>
      </div>
      <div id="schedBox" class="m-sub" style="text-align:center;margin-top:10px">
        Lịch xả theo giờ: -- W (CAN: -- A)
      </div>
    </div>
  </div>

  <div id="set" style="display:none">
    <form class="card" method="POST" action="/save">
      <h2 class="title">Thiết lập hệ thống</h2>

      <div class="sec-title">Wi-Fi nhà (DHCP IP động)</div>
      <div class="row2">
        <div><label>Tên Wi-Fi (SSID)</label><input name="staSsid" id="staSsid"></div>
        <div><label>Mật khẩu</label><input name="staPass" id="staPass" type="password"></div>
      </div>

      <div class="sec-title">Lịch xả theo giờ (0..24)</div>
      <div class="hint">Đặt Từ giờ = -1 để tắt khung giờ. Ví dụ: 7 đến 16 xả 5 W; 16 đến 24 xả 1700 W.</div>
      <div class="row3">
        <div><label>K1: Từ giờ</label><input type="number" name="s0" id="s0" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e0" id="e0" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w0" id="w0"></div>
      </div>
      <div class="row3">
        <div><label>K2: Từ giờ</label><input type="number" name="s1" id="s1" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e1" id="e1" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w1" id="w1"></div>
      </div>
      <div class="row3">
        <div><label>K3: Từ giờ</label><input type="number" name="s2" id="s2" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e2" id="e2" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w2" id="w2"></div>
      </div>
      <div class="row3">
        <div><label>K4: Từ giờ</label><input type="number" name="s3" id="s3" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e3" id="e3" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w3" id="w3"></div>
      </div>

      <div class="row2">
        <div><label>Mức xả ngoài khung (W)</label><input type="number" name="defDisW" id="defDisW"></div>
        <div><label>Lọc xả/sạc nhỏ BMS (W)</label><input type="number" step="1" name="deadW" id="deadW"></div>
      </div>

      <div class="sec-title">Sạc / Xả tối thiểu pin</div>
      <div class="row3">
        <div><label>Sạc tối đa (0.1V)</label><input type="number" name="chgV10" id="chgV10"></div>
        <div><label>Dòng sạc tối đa (A)</label><input type="number" name="chgA" id="chgA"></div>
        <div><label>Áp xả thấp nhất (0.1V)</label><input type="number" name="minV10" id="minV10"></div>
      </div>

      <div class="sec-title">Chỉ số thanh ghi Modbus (0x1300..+32)</div>
      <div class="row2">
        <div><label>Chỉ số Lưới</label><input type="number" name="gridIdx" id="gridIdx"></div>
        <div><label>Hệ số Lưới</label><input type="number" step="0.01" name="gridScale" id="gridScale"></div>
      </div>
      <div class="row2">
        <div><label>Chỉ số Tải</label><input type="number" name="loadIdx" id="loadIdx"></div>
        <div><label>Hệ số Tải</label><input type="number" step="0.01" name="loadScale" id="loadScale"></div>
      </div>
      <div class="row2">
        <div><label>Chỉ số PV (0 = tắt)</label><input type="number" name="pvIdx" id="pvIdx"></div>
        <div><label>Hệ số PV</label><input type="number" step="0.01" name="pvScale" id="pvScale"></div>
      </div>

      <button type="submit" class="save-btn">Lưu & Áp dụng</button>
    </form>
  </div>

  <div id="ota" style="display:none">
    <form class="card" method="POST" action="/update" enctype="multipart/form-data">
      <h2 class="title">Cập nhật Firmware (.bin)</h2>
      <div class="hint">Chọn file .bin đã biên dịch rồi bấm Nạp firmware.</div>
      <input type="file" name="update" accept=".bin" required>
      <button type="submit" class="ota-btn">Nạp firmware</button>
    </form>
  </div>
</div>

<script>
function openTab(name){
  ['dash','set','ota'].forEach(id=>{
    document.getElementById(id).style.display=(id===name?'block':'none');
  });
  document.getElementById('tDash').className='tab-btn'+(name==='dash'?' active':'');
  document.getElementById('tSet').className='tab-btn'+(name==='set'?' active':'');
  document.getElementById('tOta').className='tab-btn'+(name==='ota'?' active':'');
}

function refreshTelemetry(){
  fetch('/api').then(r=>r.json()).then(d=>{
    let pv = Math.round(d.pv);
    let ld = Math.round(d.load);
    let gr = Math.round(d.grid);
    let bw = Math.round(d.batW);

    document.getElementById('clockIp').textContent=d.time+' • IP: '+d.ip;
    document.getElementById('pvW').textContent=pv+' W';
    document.getElementById('svgPv').textContent=pv+' W';
    document.getElementById('pvKwh').textContent='Hôm nay: '+d.pvKwh.toFixed(2)+' kWh';

    document.getElementById('loadW').textContent=ld+' W';
    document.getElementById('svgLoad').textContent=ld+' W';

    document.getElementById('gridW').textContent=Math.abs(gr)+' W';
    document.getElementById('svgGrid').textContent=Math.abs(gr)+' W';
    document.getElementById('gridDir').textContent=gr>5?'Đang mua lưới':(gr<-5?'Đang phát lưới':'Không trao đổi lưới');

    document.getElementById('batSoc').textContent=d.soc+'%';
    document.getElementById('svgSoc').textContent=d.soc+'%';
    let modeTxt = bw>0?'Sạc ':bw<0?'Xả ':'';
    document.getElementById('svgBatW').textContent=(modeTxt?modeTxt: '')+Math.abs(bw)+' W';
    document.getElementById('batInfo').textContent=
      d.batV.toFixed(2)+' V • '+modeTxt+Math.abs(bw)+' W • '+d.temp.toFixed(1)+'°C';

    document.getElementById('linePv').setAttribute('stroke', pv>5?'#facc15':'#334155');
    document.getElementById('lineGrid').setAttribute('stroke', Math.abs(gr)>5?'#38bdf8':'#334155');
    document.getElementById('lineBat').setAttribute('stroke', bw>5?'#4ade80':(bw<-5?'#fb923c':'#334155'));

    document.getElementById('pRs').className='pill '+(d.rsOk?'ok':'bad');
    document.getElementById('pCan').className='pill '+(d.canOk?'ok':'bad');
    document.getElementById('pBms').className='pill '+(d.bmsOk?'ok':'bad');
    document.getElementById('schedBox').textContent=
      'Lịch xả theo giờ: '+d.targetW+' W (CAN: '+d.canA.toFixed(1)+' A)';
  }).catch(()=>{});
}

function refreshConfig(){
  fetch('/cfg').then(r=>r.json()).then(c=>{
    Object.keys(c).forEach(k=>{
      let el = document.getElementById(k);
      if(el) el.value = c[k];
    });
  }).catch(()=>{});
}

refreshConfig();
refreshTelemetry();
setInterval(refreshTelemetry, 2000);
</script>
</body>
</html>
)rawliteral";

// =====================================================================
// 9. HTTP ROUTES & OTA
// =====================================================================
void handleApiJson() {
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String json = "{";
  json += "\"time\":\"" + getClockString() + "\",";
  json += "\"ip\":\"" + ipStr + "\",";
  json += "\"pv\":" + String(state.pvW, 1) + ",";
  json += "\"pvKwh\":" + String(state.pvTodayKwh, 3) + ",";
  json += "\"load\":" + String(state.loadW, 1) + ",";
  json += "\"grid\":" + String(state.gridW, 1) + ",";
  json += "\"soc\":" + String(state.bmsSoc) + ",";
  json += "\"batV\":" + String(state.bmsVoltage, 2) + ",";
  json += "\"batW\":" + String(state.bmsPowerW, 1) + ",";
  json += "\"temp\":" + String(state.bmsTemp, 1) + ",";
  json += "\"rsOk\":" + String(state.rs485Ok ? "true" : "false") + ",";
  json += "\"canOk\":" + String(state.canOk ? "true" : "false") + ",";
  json += "\"bmsOk\":" + String(state.bmsOk ? "true" : "false") + ",";
  json += "\"targetW\":" + String(state.currentTargetW) + ",";
  json += "\"canA\":" + String(state.activeCanDisA, 1);
  json += "}";
  server.send(200, "application/json", json);
}

void handleCfgJson() {
  String json = "{";
  json += "\"staSsid\":\"" + cfg.staSsid + "\",";
  json += "\"staPass\":\"" + cfg.staPass + "\",";
  for (int i = 0; i < MAX_TIME_SLOTS; i++) {
    json += "\"s" + String(i) + "\":" + String(cfg.slots[i].startHour) + ",";
    json += "\"e" + String(i) + "\":" + String(cfg.slots[i].endHour) + ",";
    json += "\"w" + String(i) + "\":" + String(cfg.slots[i].dischargeW) + ",";
  }
  json += "\"defDisW\":" + String(cfg.defaultDischargeW) + ",";
  json += "\"deadW\":" + String(cfg.bmsDeadbandW, 0) + ",";
  json += "\"chgV10\":" + String(cfg.maxChargeV10) + ",";
  json += "\"chgA\":" + String(cfg.maxChargeA) + ",";
  json += "\"minV10\":" + String(cfg.minDischargeV10) + ",";
  json += "\"gridIdx\":" + String(cfg.gridIdx) + ",";
  json += "\"gridScale\":" + String(cfg.gridScale, 2) + ",";
  json += "\"loadIdx\":" + String(cfg.loadIdx) + ",";
  json += "\"loadScale\":" + String(cfg.loadScale, 2) + ",";
  json += "\"pvIdx\":" + String(cfg.pvIdx) + ",";
  json += "\"pvScale\":" + String(cfg.pvScale, 2);
  json += "}";
  server.send(200, "application/json", json);
}

void handleSaveForm() {
  if (server.hasArg("staSsid"))   cfg.staSsid = server.arg("staSsid");
  if (server.hasArg("staPass"))   cfg.staPass = server.arg("staPass");

  for (int i = 0; i < MAX_TIME_SLOTS; i++) {
    String ks = "s" + String(i);
    String ke = "e" + String(i);
    String kw = "w" + String(i);
    if (server.hasArg(ks)) cfg.slots[i].startHour  = server.arg(ks).toInt();
    if (server.hasArg(ke)) cfg.slots[i].endHour    = server.arg(ke).toInt();
    if (server.hasArg(kw)) cfg.slots[i].dischargeW = server.arg(kw).toInt();
  }

  if (server.hasArg("defDisW"))   cfg.defaultDischargeW = server.arg("defDisW").toInt();
  if (server.hasArg("deadW"))     cfg.bmsDeadbandW    = server.arg("deadW").toFloat();
  if (server.hasArg("chgV10"))    cfg.maxChargeV10    = server.arg("chgV10").toInt();
  if (server.hasArg("chgA"))      cfg.maxChargeA      = server.arg("chgA").toInt();
  if (server.hasArg("minV10"))    cfg.minDischargeV10 = server.arg("minV10").toInt();

  if (server.hasArg("gridIdx"))   cfg.gridIdx   = server.arg("gridIdx").toInt();
  if (server.hasArg("gridScale")) cfg.gridScale = server.arg("gridScale").toFloat();
  if (server.hasArg("loadIdx"))   cfg.loadIdx   = server.arg("loadIdx").toInt();
  if (server.hasArg("loadScale")) cfg.loadScale = server.arg("loadScale").toFloat();
  if (server.hasArg("pvIdx"))     cfg.pvIdx     = server.arg("pvIdx").toInt();
  if (server.hasArg("pvScale"))   cfg.pvScale   = server.arg("pvScale").toFloat();

  saveConfigToFlash();
  server.sendHeader("Location", "/");
  server.send(303);
}

void setupHttpServer() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", WEB_PAGE_HTML);
  });
  server.on("/api", HTTP_GET, handleApiJson);
  server.on("/cfg", HTTP_GET, handleCfgJson);
  server.on("/save", HTTP_POST, handleSaveForm);

  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", Update.hasError() ? "Loi OTA" : "Nap OTA thanh cong, dang khoi dong lai...");
    delay(400);
    ESP.restart();
  }, []() {
    HTTPUpload &up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      Update.write(up.buf, up.currentSize);
    } else if (up.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.begin();
}

// =====================================================================
// 10. SETUP & LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial1.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  Serial2.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  loadConfigFromFlash();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(cfg.apSsid.c_str(), cfg.apPass.c_str());
  WiFi.begin(cfg.staSsid.c_str(), cfg.staPass.c_str());

  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  setupCanBus();
  setupHttpServer();

  lastEnergyAccMs = millis();
}

void loop() {
  server.handleClient();

  uint32_t now = millis();

  if (now - lastEnergyAccMs >= 1000) {
    float dtHours = (now - lastEnergyAccMs) / 3600000.0f;
    lastEnergyAccMs = now;
    if (state.pvW > 0.0f) {
      state.pvTodayKwh += (state.pvW * dtHours) / 1000.0f;
    }
  }

  if (now - lastModbusPollMs >= 2000) {
    lastModbusPollMs = now;
    readSenergyRegisters();
  }

  if (now - lastBmsPollMs >= 1500) {
    lastBmsPollMs = now;
    readJkBmsUart();
  }

  if (now - lastCanSendMs >= 1000) {
    lastCanSendMs = now;
    sendPylonFrames();
  }
}
