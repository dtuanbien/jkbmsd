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
#define PV_HIST_LEN       24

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

  int   batteryCapacityAh;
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

  float    pvHist[PV_HIST_LEN];
  uint8_t  pvHistCount;
};

SystemConfig cfg = {
  "Senergy-4K-ESP32",
  "12345678",
  "TUAN BIEN",
  "76767676",

  1, 0.1f,
  11, 0.1f,
  0, 0.1f,

  280,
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
uint32_t lastPvHistMs     = 0;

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

void pushPvHistory(float val) {
  if (state.pvHistCount < PV_HIST_LEN) {
    state.pvHist[state.pvHistCount++] = val;
  } else {
    for (uint8_t i = 0; i < PV_HIST_LEN - 1; i++) {
      state.pvHist[i] = state.pvHist[i + 1];
    }
    state.pvHist[PV_HIST_LEN - 1] = val;
  }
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

  uint16_t chgV10 = (uint16_t)cfg.maxChargeV10;
  uint16_t chgA10 = (uint16_t)(cfg.maxChargeA * 10);
  uint16_t disA10 = (uint16_t)(disAmps * 10.0f);
  uint16_t minV10 = (uint16_t)cfg.minDischargeV10;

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

  uint16_t capAh = (uint16_t)constrain(cfg.batteryCapacityAh, 10, 2000);
  uint8_t frame35f[8] = {
    (uint8_t)(capAh & 0xFF), (uint8_t)(capAh >> 8),
    0, 0, 0, 0, 0, 0
  };
  transmitCanFrame(0x35F, frame35f, 8);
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
  cfg.batteryCapacityAh = prefs.getInt("batAh", cfg.batteryCapacityAh);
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
  prefs.putInt("batAh", cfg.batteryCapacityAh);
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
// 8. GIAO DIEN WEB 3D CO BIEU DO PV & WIFI DAU TRANG
// =====================================================================
const char WEB_PAGE_HTML[] PROGMEM = R"WEB_UI(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Senergy SE 4K</title>
<style>
  *{box-sizing:border-box}
  body{margin:0;padding:10px 10px 76px;background:#050811;color:#f8fafc;font-family:system-ui,-apple-system,sans-serif}
  .wrap{max-width:560px;margin:0 auto}
  .top-wifi{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:8px;background:#0c1324;border:1px solid #1e293b;border-radius:14px;padding:8px 12px;margin-bottom:10px;font-size:12px}
  .wifi-badge{display:inline-flex;align-items:center;gap:6px;font-weight:700;color:#4ade80}
  .wifi-meta{color:#94a3b8}
  .hero{background:linear-gradient(180deg,#0c1324 0%,#060a14 100%);border:1px solid #1e293b;border-radius:18px;padding:14px;margin-bottom:12px}
  .site-name{font-size:20px;font-weight:800;margin:0}
  .site-sub{font-size:13px;font-weight:600;color:#22c55e;margin-top:2px}
  .meta-strip{display:flex;flex-wrap:wrap;justify-content:space-between;gap:6px;margin-top:8px;font-size:11px;color:#94a3b8}
  .stage{position:relative;margin:8px 0 6px}
  .stage svg{width:100%;height:auto;display:block}
  .floater{position:absolute;line-height:1.15}
  .f-pv{top:4px;left:50%;transform:translateX(-50%);text-align:center}
  .f-grid{top:68px;left:6px;text-align:left}
  .f-load{top:72px;right:6px;text-align:right}
  .f-bat{bottom:8px;left:50%;transform:translateX(-50%);text-align:center}
  .big-w{font-size:22px;font-weight:800;letter-spacing:-0.5px}
  .tag-lbl{font-size:11px;font-weight:700;letter-spacing:0.6px;margin-top:2px}
  .dots{stroke-dasharray:4 6;animation:dashMove 1s linear infinite}
  @keyframes dashMove{to{stroke-dashoffset:-10}}
  .bottom-cards{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .sub-card{background:#0e1526;border:1px solid #1e293b;border-radius:16px;padding:12px;min-height:112px;display:flex;flex-direction:column;justify-content:space-between}
  .sc-head{font-size:12px;font-weight:700;display:flex;align-items:center;gap:6px}
  .sc-val{font-size:24px;font-weight:800;margin:4px 0 2px}
  .sc-foot{font-size:12px;color:#94a3b8}
  .cell-bars{display:grid;grid-template-columns:repeat(8,1fr);gap:4px;margin:6px 0}
  .cell-bar{height:7px;border-radius:4px;background:#1e293b}
  .cell-bar.on{background:#22c55e}
  .status-mini{display:flex;justify-content:center;gap:6px;flex-wrap:wrap;margin-top:10px;font-size:11px}
  .st-chip{padding:3px 8px;border-radius:999px;background:#111827;border:1px solid #1f2937;color:#94a3b8}
  .st-chip.ok{color:#4ade80;border-color:#14532d}
  .dock{position:fixed;left:0;right:0;bottom:0;background:#0b1120;border-top:1px solid #1e293b;display:grid;grid-template-columns:repeat(4,1fr);padding:6px 4px;z-index:20}
  .dock button{background:none;border:none;color:#94a3b8;font-size:12px;font-weight:700;padding:6px 2px;cursor:pointer;border-radius:8px}
  .dock button.active{color:#38bdf8;background:#0f172a}
  .panel{background:#0e1526;border:1px solid #1e293b;border-radius:16px;padding:14px;margin-bottom:12px}
  .sec{font-size:13px;font-weight:700;color:#38bdf8;margin:12px 0 6px}
  .hint{font-size:12px;color:#94a3b8;margin-bottom:8px}
  label{display:block;font-size:12px;color:#cbd5e1;margin:6px 0 3px}
  input{width:100%;padding:8px 10px;border-radius:8px;border:1px solid #334155;background:#060a14;color:#f8fafc;font-size:14px}
  .r3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-bottom:6px}
  .r2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:6px}
  .btn-save{width:100%;padding:12px;border:none;border-radius:10px;background:#10b981;color:#fff;font-size:15px;font-weight:700;margin-top:12px;cursor:pointer}
  .btn-ota{width:100%;padding:12px;border:none;border-radius:10px;background:#0284c7;color:#fff;font-size:15px;font-weight:700;margin-top:12px;cursor:pointer}
  .stat-row{display:flex;justify-content:space-between;padding:8px 0;border-bottom:1px solid #1e293b;font-size:13px}
</style>
</head>
<body>
<div class="wrap">
  <div class="top-wifi">
    <span id="wifiBadge" class="wifi-badge">Wi-Fi: --</span>
    <span id="wifiMeta" class="wifi-meta">IP: --</span>
  </div>

  <div id="tab-overview">
    <div class="hero">
      <div class="site-name">Tuấn Biên</div>
      <div class="site-sub">Bình thường</div>
      <div class="meta-strip">
        <span id="clockTxt">--:--:--</span>
        <span id="schedTxt">Lịch: -- W</span>
      </div>

      <div class="stage">
        <div class="floater f-pv">
          <div id="pvBig" class="big-w" style="color:#f8fafc">0 <span style="font-size:13px;font-weight:600">W</span></div>
          <div class="tag-lbl" style="color:#facc15">MẶT TRỜI</div>
        </div>

        <div class="floater f-grid">
          <div id="gridBig" class="big-w" style="color:#f8fafc">0 <span style="font-size:13px;font-weight:600">W</span></div>
          <div id="gridLbl" class="tag-lbl" style="color:#60a5fa">LƯỚI</div>
        </div>

        <div class="floater f-load">
          <div id="loadBig" class="big-w" style="color:#f8fafc">0 <span style="font-size:13px;font-weight:600">W</span></div>
          <div class="tag-lbl" style="color:#38bdf8">TẢI</div>
        </div>

        <svg viewBox="0 0 420 265" xmlns="http://www.w3.org/2000/svg">
          <defs>
            <linearGradient id="roofGrad" x1="0" y1="0" x2="1" y2="1">
              <stop offset="0%" stop-color="#1e3a8a"/>
              <stop offset="100%" stop-color="#0f172a"/>
            </linearGradient>
            <pattern id="gridPat" width="14" height="14" patternUnits="userSpaceOnUse">
              <path d="M 14 0 L 0 0 0 14" fill="none" stroke="#1e293b" stroke-width="0.7"/>
            </pattern>
          </defs>

          <polygon points="210,72 365,146 210,220 55,146" fill="#090f1d" stroke="#1e3a8a" stroke-width="1.2"/>
          <polygon points="210,72 365,146 210,220 55,146" fill="url(#gridPat)" opacity="0.55"/>

          <line x1="92" y1="78" x2="92" y2="152" stroke="#64748b" stroke-width="3.5"/>
          <line x1="76" y1="92" x2="108" y2="92" stroke="#64748b" stroke-width="2.5"/>
          <line x1="80" y1="106" x2="104" y2="106" stroke="#64748b" stroke-width="2"/>
          <circle cx="92" cy="152" r="3" fill="#60a5fa"/>

          <polygon points="155,118 225,84 295,118 225,152" fill="#1e293b" stroke="#334155"/>
          <polygon points="164,114 225,85 274,108 213,137" fill="url(#roofGrad)" stroke="#3b82f6" stroke-width="1.2"/>
          <line x1="185" y1="104" x2="234" y2="127" stroke="#60a5fa" stroke-width="0.8" opacity="0.7"/>
          <line x1="205" y1="94" x2="254" y2="117" stroke="#60a5fa" stroke-width="0.8" opacity="0.7"/>
          <line x1="188" y1="125" x2="249" y2="96" stroke="#60a5fa" stroke-width="0.8" opacity="0.7"/>

          <polygon points="155,118 225,152 225,196 155,162" fill="#111827"/>
          <polygon points="225,152 295,118 295,162 225,196" fill="#0b101d"/>
          <polygon points="168,136 184,144 184,158 168,150" fill="#f59e0b" opacity="0.9"/>
          <polygon points="256,148 274,139 274,153 256,162" fill="#f59e0b" opacity="0.9"/>

          <rect x="206" y="144" width="18" height="22" rx="3" fill="#0f172a" stroke="#38bdf8" stroke-width="1.2"/>
          <rect x="210" y="148" width="10" height="5" fill="#22c55e"/>

          <polygon points="282,136 306,124 330,136 306,148" fill="#1e293b" stroke="#22c55e" stroke-width="1"/>
          <polygon points="282,136 306,148 306,192 282,180" fill="#0f172a" stroke="#334155"/>
          <polygon points="306,148 330,136 330,180 306,192" fill="#090e1a" stroke="#1e293b"/>
          <line x1="288" y1="146" x2="300" y2="152" stroke="#22c55e" stroke-width="1.5"/>
          <line x1="288" y1="151" x2="300" y2="157" stroke="#22c55e" stroke-width="1.5"/>
          <line x1="288" y1="156" x2="300" y2="162" stroke="#22c55e" stroke-width="1.5"/>
          <circle cx="318" cy="162" r="4" fill="#22c55e" opacity="0.85"/>

          <path id="pathPv" d="M 218,112 L 218,144" fill="none" stroke="#facc15" stroke-width="2.5" class="dots"/>
          <path id="pathGrid" d="M 92,152 L 155,182 L 206,156" fill="none" stroke="#60a5fa" stroke-width="2.5" class="dots"/>
          <path id="pathBat" d="M 282,162 L 224,156" fill="none" stroke="#22c55e" stroke-width="2.5" class="dots"/>
        </svg>

        <div class="floater f-bat">
          <div id="socBig" class="big-w" style="color:#f8fafc">0<span style="font-size:14px;font-weight:600">%</span></div>
          <div id="batSubLbl" class="tag-lbl" style="color:#22c55e">PIN</div>
        </div>
      </div>

      <div class="status-mini">
        <span id="cRs" class="st-chip">RS485</span>
        <span id="cCan" class="st-chip">CAN 500K</span>
        <span id="cBms" class="st-chip">BMS UART</span>
      </div>
    </div>

    <div class="bottom-cards">
      <div class="sub-card">
        <div class="sc-head"><span style="color:#facc15">●</span><span>Mặt trời hôm nay</span></div>
        <div id="kwhTxt" class="sc-val">0.0<span style="font-size:13px;font-weight:600"> kWh</span></div>
        <svg viewBox="0 0 180 28" style="width:100%;height:26px;display:block">
          <polyline id="pvSpark" points="2,25 178,25" fill="none" stroke="#f59e0b" stroke-width="2"/>
        </svg>
        <div id="pvNowTxt" class="sc-foot">Công suất: 0 W</div>
      </div>

      <div class="sub-card">
        <div class="sc-head"><span style="color:#22c55e">●</span><span>Pin (8S <span id="ahTxt">280</span>Ah)</span></div>
        <div id="socCardTxt" class="sc-val">0<span style="font-size:14px;font-weight:600">%</span></div>
        <div id="cellBars" class="cell-bars"></div>
        <div id="batDetailTxt" class="sc-foot">0.0 V · 0.0 A · 0°C</div>
      </div>
    </div>
  </div>

  <div id="tab-stats" style="display:none">
    <div class="panel">
      <div class="sec" style="margin-top:0">Thông số chi tiết</div>
      <div class="stat-row"><span>Điện áp pin (BMS)</span><strong id="stV">0.00 V</strong></div>
      <div class="stat-row"><span>Dòng / Công suất pin</span><strong id="stI">0.0 A / 0 W</strong></div>
      <div class="stat-row"><span>Nhiệt độ pin</span><strong id="stT">0.0 °C</strong></div>
      <div class="stat-row"><span>Mục tiêu xả theo giờ</span><strong id="stTarget">0 W</strong></div>
      <div class="stat-row"><span>Dòng xả gửi CAN</span><strong id="stCanA">0.0 A</strong></div>
      <div class="stat-row" style="border-bottom:none"><span>Gói CAN đã gửi</span><strong id="stCanCnt">0</strong></div>
    </div>
  </div>

  <div id="tab-setup" style="display:none">
    <form class="panel" method="POST" action="/save">
      <div class="sec" style="margin-top:0">Wi-Fi nhà (DHCP IP động)</div>
      <div class="r2">
        <div><label>Tên Wi-Fi (SSID)</label><input name="staSsid" id="staSsid"></div>
        <div><label>Mật khẩu</label><input name="staPass" id="staPass" type="password"></div>
      </div>

      <div class="sec">Lịch xả theo giờ (0..24)</div>
      <div class="hint">Đặt Từ giờ = -1 để tắt khung giờ. VD: 7 đến 16 xả 5 W; 16 đến 24 xả 1700 W.</div>
      <div class="r3">
        <div><label>K1: Từ giờ</label><input type="number" name="s0" id="s0" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e0" id="e0" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w0" id="w0"></div>
      </div>
      <div class="r3">
        <div><label>K2: Từ giờ</label><input type="number" name="s1" id="s1" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e1" id="e1" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w1" id="w1"></div>
      </div>
      <div class="r3">
        <div><label>K3: Từ giờ</label><input type="number" name="s2" id="s2" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e2" id="e2" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w2" id="w2"></div>
      </div>
      <div class="r3">
        <div><label>K4: Từ giờ</label><input type="number" name="s3" id="s3" min="-1" max="23"></div>
        <div><label>Đến giờ</label><input type="number" name="e3" id="e3" min="0" max="24"></div>
        <div><label>Xả (W)</label><input type="number" name="w3" id="w3"></div>
      </div>

      <div class="r2">
        <div><label>Xả ngoài khung (W)</label><input type="number" name="defDisW" id="defDisW"></div>
        <div><label>Lọc xả/sạc nhỏ BMS (W)</label><input type="number" step="1" name="deadW" id="deadW"></div>
      </div>

      <div class="sec">Dung lượng & Sạc / Xả tối thiểu pin</div>
      <div class="r2">
        <div><label>Dung lượng CAN (Ah)</label><input type="number" name="batAh" id="batAh"></div>
        <div><label>Dòng sạc tối đa (A)</label><input type="number" name="chgA" id="chgA"></div>
      </div>
      <div class="r2">
        <div><label>Sạc tối đa (0.1V)</label><input type="number" name="chgV10" id="chgV10"></div>
        <div><label>Áp xả thấp nhất (0.1V)</label><input type="number" name="minV10" id="minV10"></div>
      </div>

      <div class="sec">Chỉ số thanh ghi Modbus (0x1300..+32)</div>
      <div class="r2">
        <div><label>Chỉ số Lưới</label><input type="number" name="gridIdx" id="gridIdx"></div>
        <div><label>Hệ số Lưới</label><input type="number" step="0.01" name="gridScale" id="gridScale"></div>
      </div>
      <div class="r2">
        <div><label>Chỉ số Tải</label><input type="number" name="loadIdx" id="loadIdx"></div>
        <div><label>Hệ số Tải</label><input type="number" step="0.01" name="loadScale" id="loadScale"></div>
      </div>
      <div class="r2">
        <div><label>Chỉ số PV (0 = tắt)</label><input type="number" name="pvIdx" id="pvIdx"></div>
        <div><label>Hệ số PV</label><input type="number" step="0.01" name="pvScale" id="pvScale"></div>
      </div>

      <button type="submit" class="btn-save">Lưu & Áp dụng</button>
    </form>
  </div>

  <div id="tab-ota" style="display:none">
    <form class="panel" method="POST" action="/update" enctype="multipart/form-data">
      <div class="sec" style="margin-top:0">Cập nhật Firmware (.bin)</div>
      <div class="hint">Chọn file .bin đã biên dịch rồi bấm Nạp firmware.</div>
      <input type="file" name="update" accept=".bin" required>
      <button type="submit" class="btn-ota">Nạp firmware</button>
    </form>
  </div>
</div>

<div class="dock">
  <button id="b-overview" class="active" onclick="showTab('overview')">Tổng quan</button>
  <button id="b-stats" onclick="showTab('stats')">Thống kê</button>
  <button id="b-setup" onclick="showTab('setup')">Thiết lập</button>
  <button id="b-ota" onclick="showTab('ota')">OTA (.bin)</button>
</div>

<script>
(function initBars(){
  var box = document.getElementById('cellBars');
  for(var i=0;i<8;i++){
    var d = document.createElement('div');
    d.className = 'cell-bar';
    d.id = 'cb'+i;
    box.appendChild(d);
  }
})();

function showTab(t){
  ['overview','stats','setup','ota'].forEach(function(k){
    document.getElementById('tab-'+k).style.display = (k===t?'block':'none');
    document.getElementById('b-'+k).className = (k===t?'active':'');
  });
}

function drawSpark(arr){
  var el = document.getElementById('pvSpark');
  if(!el) return;
  if(!Array.isArray(arr) || arr.length < 2){
    el.setAttribute('points', '2,25 178,25');
    return;
  }
  var maxV = 100;
  for(var i=0;i<arr.length;i++){
    var v = Number(arr[i]) || 0;
    if(v > maxV) maxV = v;
  }
  var pts = [];
  for(var j=0;j<arr.length;j++){
    var x = 2 + (j / (arr.length - 1)) * 176;
    var val = Math.max(0, Number(arr[j]) || 0);
    var y = 25 - Math.min(22, (val / maxV) * 22);
    pts.push(x.toFixed(1)+','+y.toFixed(1));
  }
  el.setAttribute('points', pts.join(' '));
}

function poll(){
  fetch('/api').then(function(r){ return r.json(); }).then(function(d){
    var pv = Math.round(d.pv);
    var ld = Math.round(d.load);
    var gr = Math.round(d.grid);
    var bw = Math.round(d.batW);

    document.getElementById('wifiBadge').textContent = 'Wi-Fi: ' + (d.wifiSsid || '--') + (d.rssi ? (' ('+d.rssi+'dBm)') : '');
    document.getElementById('wifiMeta').textContent = 'IP: ' + d.ip;

    document.getElementById('clockTxt').textContent = d.time;
    document.getElementById('schedTxt').textContent = 'Lịch: '+d.targetW+' W ('+d.canA.toFixed(1)+'A)';
    document.getElementById('ahTxt').textContent = d.batAh;

    document.getElementById('pvBig').innerHTML = pv+' <span style="font-size:13px;font-weight:600">W</span>';
    document.getElementById('gridBig').innerHTML = Math.abs(gr)+' <span style="font-size:13px;font-weight:600">W</span>';
    document.getElementById('gridLbl').textContent = gr>5?'LƯỚI · MUA':(gr<-5?'LƯỚI · PHÁT':'LƯỚI');
    document.getElementById('loadBig').innerHTML = ld+' <span style="font-size:13px;font-weight:600">W</span>';

    document.getElementById('socBig').innerHTML = d.soc+'<span style="font-size:14px;font-weight:600">%</span>';
    document.getElementById('batSubLbl').textContent = bw>5?'PIN · SẠC':(bw<-5?'PIN · XẢ':'PIN');

    document.getElementById('pathPv').setAttribute('stroke', pv>5?'#facc15':'#1e293b');
    document.getElementById('pathGrid').setAttribute('stroke', Math.abs(gr)>5?'#60a5fa':'#1e293b');
    document.getElementById('pathBat').setAttribute('stroke', bw>5?'#22c55e':(bw<-5?'#fb923c':'#1e293b'));

    document.getElementById('kwhTxt').innerHTML = d.pvKwh.toFixed(1)+'<span style="font-size:13px;font-weight:600"> kWh</span>';
    document.getElementById('pvNowTxt').textContent = 'Công suất: '+pv+' W';
    drawSpark(d.hist);

    document.getElementById('socCardTxt').innerHTML = d.soc+'<span style="font-size:14px;font-weight:600">%</span>';
    var lit = Math.round((d.soc / 100) * 8);
    for(var i=0;i<8;i++){
      document.getElementById('cb'+i).className = 'cell-bar'+(i<lit?' on':'');
    }
    document.getElementById('batDetailTxt').textContent =
      d.batV.toFixed(1)+' V · '+Math.abs(d.batA).toFixed(1)+' A · '+Math.round(d.temp)+'°C';

    document.getElementById('cRs').className = 'st-chip'+(d.rsOk?' ok':'');
    document.getElementById('cRs').textContent = d.rsOk?'RS485 OK':'RS485 --';
    document.getElementById('cCan').className = 'st-chip'+(d.canOk?' ok':'');
    document.getElementById('cCan').textContent = d.canOk?'CAN 500K OK':'CAN --';
    document.getElementById('cBms').className = 'st-chip'+(d.bmsOk?' ok':'');
    document.getElementById('cBms').textContent = d.bmsOk?'BMS OK':'BMS --';

    document.getElementById('stV').textContent = d.batV.toFixed(2)+' V';
    document.getElementById('stI').textContent = d.batA.toFixed(1)+' A / '+bw+' W';
    document.getElementById('stT').textContent = d.temp.toFixed(1)+' °C';
    document.getElementById('stTarget').textContent = d.targetW+' W';
    document.getElementById('stCanA').textContent = d.canA.toFixed(1)+' A';
    document.getElementById('stCanCnt').textContent = d.canTx;
  }).catch(function(){});
}

function loadCfg(){
  fetch('/cfg').then(function(r){ return r.json(); }).then(function(c){
    Object.keys(c).forEach(function(k){
      var el = document.getElementById(k);
      if(el) el.value = c[k];
    });
  }).catch(function(){});
}

loadCfg();
poll();
setInterval(poll, 2000);
</script>
</body>
</html>
)WEB_UI";

// =====================================================================
// 9. HTTP ROUTES & OTA
// =====================================================================
void handleApiJson() {
  bool staConn = (WiFi.status() == WL_CONNECTED);
  String ipStr = staConn ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String ssidStr = staConn ? WiFi.SSID() : cfg.apSsid;
  int rssiVal = staConn ? WiFi.RSSI() : 0;

  String histJson = "[";
  for (uint8_t i = 0; i < state.pvHistCount; i++) {
    if (i > 0) histJson += ",";
    histJson += String(state.pvHist[i], 0);
  }
  histJson += "]";

  String json = "{";
  json += "\"time\":\"" + getClockString() + "\",";
  json += "\"ip\":\"" + ipStr + "\",";
  json += "\"wifiSsid\":\"" + ssidStr + "\",";
  json += "\"rssi\":" + String(rssiVal) + ",";
  json += "\"pv\":" + String(state.pvW, 1) + ",";
  json += "\"pvKwh\":" + String(state.pvTodayKwh, 3) + ",";
  json += "\"load\":" + String(state.loadW, 1) + ",";
  json += "\"grid\":" + String(state.gridW, 1) + ",";
  json += "\"soc\":" + String(state.bmsSoc) + ",";
  json += "\"batAh\":" + String(cfg.batteryCapacityAh) + ",";
  json += "\"batV\":" + String(state.bmsVoltage, 2) + ",";
  json += "\"batA\":" + String(state.bmsCurrent, 1) + ",";
  json += "\"batW\":" + String(state.bmsPowerW, 1) + ",";
  json += "\"temp\":" + String(state.bmsTemp, 1) + ",";
  json += "\"rsOk\":" + String(state.rs485Ok ? "true" : "false") + ",";
  json += "\"canOk\":" + String(state.canOk ? "true" : "false") + ",";
  json += "\"bmsOk\":" + String(state.bmsOk ? "true" : "false") + ",";
  json += "\"targetW\":" + String(state.currentTargetW) + ",";
  json += "\"canA\":" + String(state.activeCanDisA, 1) + ",";
  json += "\"canTx\":" + String(state.canTxCount) + ",";
  json += "\"hist\":" + histJson;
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
  json += "\"batAh\":" + String(cfg.batteryCapacityAh) + ",";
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
  if (server.hasArg("batAh"))     cfg.batteryCapacityAh = server.arg("batAh").toInt();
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
  lastPvHistMs    = millis();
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

  if (now - lastPvHistMs >= 15000) {
    lastPvHistMs = now;
    pushPvHistory(state.pvW);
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
