// ==========================================
// 1. CẤU HÌNH WIFI (JK-BMS + SENERGY 4KW RS485)
// ==========================================
#include <cmath>
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const char* TARGET_BMS_MAC = "c8:47:8c:10:79:7a";

const unsigned long POLL_MS = 2000;

// ==========================================
// 2. CHÂN GIAO TIẾP PHẦN CỨNG (CHỈ RS485 + UART BMS)
// ==========================================
#define RS485_RX_PIN 27
#define RS485_TX_PIN 26
#define DEFAULT_RS485_BAUD 9600
#define DEFAULT_SENERGY_ID 1

#define BMS_RX_PIN   16
#define BMS_TX_PIN   17
#define BMS_BAUD     115200

#define REG_CHARGE_VOLT_X10 0x0105
#define REG_CHARGE_AH       0x0106
#define REG_CHARGE_CURR_ALT 0x0107
#define REG_GRID_CHARGE_W   0x0109
#define REG_AC_CHARGE_EN    0x010A
#define REG_AC_CHARGE_AH    0x010B

HardwareSerial Serial485(1);
HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

const uint8_t SCAN_IDS[] = {1, 2, 3};
const size_t NUM_SCAN_IDS = sizeof(SCAN_IDS) / sizeof(SCAN_IDS[0]);
const uint16_t SCAN_REGS[] = {0x1300, 0x1000, 0x0000, 0x2000};
const size_t NUM_SCAN_REGS = sizeof(SCAN_REGS) / sizeof(SCAN_REGS[0]);

static inline int minI(int a, int b) { return (a < b) ? a : b; }
static inline int maxI(int a, int b) { return (a > b) ? a : b; }
static inline int clampI(int v, int lo, int hi) { return maxI(lo, minI(hi, v)); }

static inline float minF(float a, float b) { return (a < b) ? a : b; }
static inline float maxF(float a, float b) { return (a > b) ? a : b; }
static inline float clampF(float v, float lo, float hi) { return maxF(lo, minF(hi, v)); }

float parseDecimalFlexible(String raw, float fallbackVal) {
  raw.trim();
  raw.replace(",", ".");
  if (raw.length() == 0) return fallbackVal;
  float v = raw.toFloat();
  if (!std::isfinite(v)) return fallbackVal;
  return v;
}

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC, SẠC & 2 LỊCH XẢ (8S 280AH)
// ==========================================
struct SystemState {
  float pvW = 0.0f;
  float pvV = 0.0f;
  float pvA = 0.0f;
  int   pvRegIdx = 9;
  float pvScale = 0.01f;
  float pvOffsetW = 0.0f;
  float pvLowCutW = 25.0f;

  float gridW = 0.0f;
  float gridScale = 0.1f;
  float gridV = 238.0f;
  float gridA = 0.0f;
  float gridHz = 50.0f;
  float gridBuyKwhToday = 0.0f;

  float loadW = 0.0f;
  float loadScale = 0.1f;
  float loadEstScale = 0.905f;
  float loadA = 0.0f;
  float loadKwhToday = 0.0f;

  float invTempC = 35.0f;

  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;
  bool  invertBatSign = true;
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  float cellDeltaMv = 0.0f;
  float packTempC = 25.0f;

  float bmsPackOvpV    = 28.4f;
  float bmsPackUvpV    = 24.0f;
  float bmsCellOvpV    = 3.55f;
  float bmsReadChgMaxA = 100.0f;
  float bmsReadDisMaxA = 100.0f;
  bool  bmsMosChgOn    = true;
  bool  bmsMosDisOn    = true;

  float batNominalAh = 280.0f;
  float totalCapWh   = 7168.0f;
  float remainCapWh  = 0.0f;
  float remainCapAh  = 0.0f;

  float chargeVoltV    = 28.0f;
  int   chargeAh       = 70;
  int   gridChargeMaxW = 1000;

  bool  dis1Enabled = true;
  int   dis1StartHour = 7;
  int   dis1EndHour = 16;
  int   dis1PowerW = 0;

  bool  dis2Enabled = false;
  int   dis2StartHour = 18;
  int   dis2EndHour = 23;
  int   dis2PowerW = 1500;

  int   invDischargeMaxW = 2000;
  float invDischargeCutV = 25.2f;
  int   gridExportLimitW = 0;

  float bmsMaxChargeA = 100.0f;
  float bmsMaxDischargeA = 100.0f;

  String wifiSsid = "";
  String wifiPass = "";
  bool   staConnected = false;
  String activeIp = "";
  bool   bmsConnected = false;
  uint8_t bmsMissCount = 0;

  uint32_t rs485Baud = DEFAULT_RS485_BAUD;
  uint8_t  senergyId = DEFAULT_SENERGY_ID;
  bool   rs485Connected = false;
  String rs485Diag = "Chưa quét";
  String rs485ScanReport = "Chưa chạy tự dò";
  String raw1300Dump = "Chưa đọc block 0x1300";
  uint16_t lastRaw1300[16] = {0};
  uint32_t rs485OkCount = 0;
  uint32_t rs485TxCount = 0;
  uint8_t  rs485FailStreak = 0;
};

SystemState st;
unsigned long lastPoll = 0;
unsigned long lastEnergyTick = 0;

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh  = st.batNominalAh * refV;
  float ratio    = (float)clampI(st.soc, 0, 100) / 100.0f;
  st.remainCapAh = st.batNominalAh * ratio;
  st.remainCapWh = st.totalCapWh * ratio;
}

int getActiveDischargePowerW() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 20)) {
    if (st.dis1Enabled) return st.dis1PowerW;
    if (st.dis2Enabled) return st.dis2PowerW;
    return 0;
  }

  int h = timeinfo.tm_hour;
  auto inWindow = [h](int startH, int endH) -> bool {
    startH = clampI(startH, 0, 23);
    endH   = clampI(endH, 0, 23);
    if (startH == endH) return true;
    if (startH < endH) return (h >= startH && h < endH);
    return (h >= startH || h < endH);
  };

  if (st.dis1Enabled && inWindow(st.dis1StartHour, st.dis1EndHour)) {
    return st.dis1PowerW;
  }
  if (st.dis2Enabled && inWindow(st.dis2StartHour, st.dis2EndHour)) {
    return st.dis2PowerW;
  }
  return 0;
}

// ==========================================
// 4. PHÂN TÍCH GÓI DỮ LIỆU JK-BMS
// ==========================================
void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;

  float mn = 99.0f;
  float mx = 0.0f;
  bool foundCell = false;
  bool found0x8A = false;
  uint8_t raw0x8A = 0;
  bool validPacket = false;

  size_t i = 0;
  while (i + 2 < len) {
    uint8_t tag = buf[i];

    if (tag == 0x79) {
      uint8_t byteLen = buf[i + 1];
      int nCells = minI(8, (int)(byteLen / 3));
      if (nCells > 0 && byteLen <= 96 && (i + 2 + (size_t)nCells * 3) <= len) {
        float tmpCell[8] = {0};
        int okCells = 0;
        float tMin = 99.0f, tMax = 0.0f;
        for (int c = 0; c < nCells; c++) {
          size_t pos = i + 2 + (size_t)c * 3;
          float v = (((uint16_t)buf[pos + 1] << 8) | buf[pos + 2]) / 1000.0f;
          if (v >= 2.0f && v <= 4.5f) {
            tmpCell[c] = v;
            okCells++;
            if (v < tMin) tMin = v;
            if (v > tMax) tMax = v;
          }
        }
        if (okCells >= 4) {
          for (int c = 0; c < nCells; c++) {
            if (tmpCell[c] >= 2.0f && tmpCell[c] <= 4.5f) st.cellV[c] = tmpCell[c];
          }
          foundCell = true;
          validPacket = true;
          mn = tMin;
          mx = tMax;
        }
        i += (size_t)(1 + byteLen);
      } else {
        i += 1;
      }
    } else if (tag == 0x80) {
      int16_t rawT = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      if (rawT > -30 && rawT < 120) {
        st.packTempC = (float)rawT;
        validPacket = true;
      }
      i += 3;
    } else if (tag == 0x83) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v >= 16.0f && v <= 40.0f) {
        st.batV = v;
        validPacket = true;
      }
      i += 3;
    } else if (tag == 0x84) {
      uint16_t rawU = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      float magA = (float)(rawU & 0x7FFF) * 0.01f;
      bool bitNeg = (rawU & 0x8000) != 0;
      float curA = bitNeg ? -magA : magA;
      if (st.invertBatSign) curA = -curA;
      if (std::fabs(curA) <= 250.0f) {
        st.batA = curA;
        validPacket = true;
      }
      i += 3;
    } else if (tag == 0x85) {
      uint8_t s = buf[i + 1];
      if (s <= 100) {
        st.soc = (int)s;
        validPacket = true;
      }
      i += 2;
    } else if (tag == 0x8A) {
      uint8_t sw = buf[i + 1];
      if (sw <= 0x07) {
        raw0x8A = sw;
        found0x8A = true;
      }
      i += 2;
    } else if (tag == 0x8E) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v >= 24.0f && v <= 32.0f) st.bmsPackOvpV = v;
      i += 3;
    } else if (tag == 0x90) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) / 1000.0f;
      if (v >= 2.8f && v <= 4.2f) st.bmsCellOvpV = v;
      i += 3;
    } else if (tag == 0x97) {
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 250) st.bmsReadChgMaxA = (float)a;
      i += 3;
    } else if (tag == 0x99) {
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 250) st.bmsReadDisMaxA = (float)a;
      i += 3;
    } else {
      i += 1;
    }
  }

  if (found0x8A) {
    st.bmsMosChgOn = (raw0x8A & 0x01) != 0;
    st.bmsMosDisOn = (raw0x8A & 0x02) != 0;
  }

  if (foundCell && mn < 90.0f && mx > 0.0f && mx >= mn) {
    st.cellMinV = mn;
    st.cellMaxV = mx;
    st.cellDeltaMv = (mx - mn) * 1000.0f;
  }

  if (st.batV > 10.0f && validPacket) {
    st.batW = st.batV * st.batA;
  }

  updateBatteryCapacityCalc();
}

// ==========================================
// 5. MODBUS RTU RS485 (KHÓA 9600BPS & ĐỌC 0x1300)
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

int readRegsOnce(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out, unsigned long timeoutMs = 240) {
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
  st.rs485TxCount++;

  size_t need = 5 + count * 2;
  uint8_t resp[160];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < need && (millis() - t0) < timeoutMs) {
    if (Serial485.available()) {
      resp[idx++] = Serial485.read();
      t0 = millis();
    }
  }
  if (idx == 0) return -1;
  if (idx < need) return -2;
  if (resp[0] != id) return -3;
  if (resp[1] & 0x80) return -4;
  if (resp[1] != 0x03) return -5;
  uint16_t rCrc = ((uint16_t)resp[need - 1] << 8) | resp[need - 2];
  if (modbusCRC(resp, need - 2) != rCrc) return -6;

  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }
  return 0;
}

bool readRegs(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out, int* lastCode, unsigned long timeoutMs = 260) {
  for (int attempt = 0; attempt < 2; attempt++) {
    int rc = readRegsOnce(id, reg, count, out, timeoutMs);
    if (lastCode) *lastCode = rc;
    if (rc == 0) return true;
    delay(20);
  }
  return false;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  for (int attempt = 0; attempt < 2; attempt++) {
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
    st.rs485TxCount++;

    uint8_t resp[8];
    size_t idx = 0;
    unsigned long t0 = millis();
    while (idx < 8 && (millis() - t0) < 350) {
      if (Serial485.available()) {
        resp[idx++] = Serial485.read();
        t0 = millis();
      }
    }
    if (idx == 8 && resp[0] == id && resp[1] == 0x06) return true;
    delay(25);
  }
  return false;
}

void saveRs485BusConfigToFlash() {
  prefs.begin("senergy_cfg", false);
  prefs.putULong("rs_baud", DEFAULT_RS485_BAUD);
  prefs.putInt("rs_id", (int)st.senergyId);
  prefs.putInt("pv_idx", st.pvRegIdx);
  prefs.putFloat("pv_scl", st.pvScale);
  prefs.putFloat("pv_off", st.pvOffsetW);
  prefs.putFloat("pv_cut", st.pvLowCutW);
  prefs.putFloat("grd_scl", st.gridScale);
  prefs.putFloat("lod_scl", st.loadScale);
  prefs.putFloat("lod_escl", st.loadEstScale);
  prefs.end();
}

void refreshLoadEstimateIfNeeded() {
  if (st.loadW <= 0.5f) {
    float batDisW = (st.batW < 0.0f) ? std::fabs(st.batW) : 0.0f;
    float gridImpW = (st.gridW > 0.0f) ? st.gridW : 0.0f;
    float estScl = clampF(st.loadEstScale, 0.5f, 1.5f);
    float estLoad = (st.pvW + batDisW + gridImpW) * estScl;
    if (estLoad > 1.0f && estLoad <= 8000.0f) {
      st.loadW = estLoad;
    }
  }
  if (st.gridV > 50.0f) {
    st.gridA = std::fabs(st.gridW) / st.gridV;
    st.loadA = st.loadW / st.gridV;
  }
}

void updateEnergyCounters() {
  refreshLoadEstimateIfNeeded();
  unsigned long now = millis();
  if (lastEnergyTick == 0) {
    lastEnergyTick = now;
    return;
  }
  float dtHours = (float)(now - lastEnergyTick) / 3600000.0f;
  lastEnergyTick = now;
  if (dtHours <= 0.0f || dtHours > 0.25f) return;

  if (st.gridW > 0.0f) st.gridBuyKwhToday += (st.gridW / 1000.0f) * dtHours;
  if (st.loadW > 0.0f) st.loadKwhToday += (st.loadW / 1000.0f) * dtHours;
}

void formatRaw1300Dump(const uint16_t* r, uint16_t count) {
  String s = "";
  uint16_t n = (count > 16) ? 16 : count;
  for (uint16_t i = 0; i < n; i++) {
    st.lastRaw1300[i] = r[i];
    char item[28];
    snprintf(item, sizeof(item), "R%u=%u", i, r[i]);
    if (i > 0) s += " | ";
    s += String(item);
  }
  st.raw1300Dump = s;
}

float computePvPowerFromRaw(uint16_t rawVal) {
  float scl = clampF(st.pvScale, 0.01f, 10.0f);
  float val = ((float)rawVal * scl) + st.pvOffsetW;
  if (val < 0.0f) return 0.0f;
  if (st.pvLowCutW > 0.0f && val < st.pvLowCutW) {
    return 0.0f;
  }
  return clampF(val, 0.0f, 8000.0f);
}

void applyDecodedSenergyRegs(uint16_t startReg, const uint16_t* r, uint16_t count) {
  float gScl = clampF(st.gridScale, 0.01f, 10.0f);
  float lScl = clampF(st.loadScale, 0.01f, 10.0f);

  if (startReg == 0x1300 && count >= 10) {
    formatRaw1300Dump(r, count);
    int pIdx = clampI(st.pvRegIdx, 0, (int)count - 1);
    st.pvW = computePvPowerFromRaw(r[pIdx]);

    float gw = (float)((int16_t)r[1]) * gScl;
    if (std::fabs(gw) <= 8000.0f) st.gridW = gw;
    float lw = (float)r[2] * lScl;
    if (lw <= 8000.0f) st.loadW = lw;
    if (!st.bmsConnected) {
      int16_t bw = (int16_t)r[4];
      if (std::abs(bw) <= 8000) st.batW = (float)bw;
    }
    if (r[5] >= 1500 && r[5] <= 3000) st.gridV = (float)r[5] * 0.1f;
    if (r[6] >= 4500 && r[6] <= 6500) st.gridHz = (float)r[6] * 0.01f;
    int16_t rawT = (int16_t)r[7];
    if (rawT > -200 && rawT < 1200) {
      st.invTempC = (std::abs(rawT) >= 150) ? ((float)rawT * 0.1f) : (float)rawT;
    }
  } else if (startReg == 0x1000 && count >= 8) {
    float gw = (float)((int16_t)r[1]) * gScl;
    if (std::fabs(gw) <= 8000.0f) st.gridW = gw;
    float lw = (float)r[2] * lScl;
    if (lw <= 8000.0f) st.loadW = lw;
    if (r[5] >= 1500 && r[5] <= 3000) st.gridV = (float)r[5] * 0.1f;
    if (r[6] >= 4500 && r[6] <= 6500) st.gridHz = (float)r[6] * 0.01f;
    int16_t rawT = (int16_t)r[7];
    if (rawT > -200 && rawT < 1200) st.invTempC = (float)rawT * 0.1f;
  } else if (startReg == 0x0000 && count >= 8) {
    float gw = (float)((int16_t)r[1]) * gScl;
    if (std::fabs(gw) <= 8000.0f) st.gridW = gw;
    float lw = (float)r[2] * lScl;
    if (lw <= 8000.0f) st.loadW = lw;
    if (!st.bmsConnected) st.batW = (float)((int16_t)r[4]);
    if (r[5] >= 1500 && r[5] <= 3000) st.gridV = (float)r[5] * 0.1f;
    if (r[6] >= 4500 && r[6] <= 6500) st.gridHz = (float)r[6] * 0.01f;
    int16_t rawInvT = (int16_t)r[7];
    if (rawInvT > -200 && rawInvT < 1200) st.invTempC = (float)rawInvT * 0.1f;
  }

  st.pvA = (st.pvV > 10.0f) ? (st.pvW / st.pvV) : 0.0f;
  refreshLoadEstimateIfNeeded();
}

void scanRs485IdAndRegs() {
  st.rs485Baud = DEFAULT_RS485_BAUD;
  Serial485.updateBaudRate(DEFAULT_RS485_BAUD);
  uint16_t r[16] = {0};
  String hits = "";
  bool foundId1 = false;

  for (size_t iIdx = 0; iIdx < NUM_SCAN_IDS; iIdx++) {
    uint8_t id = SCAN_IDS[iIdx];
    for (size_t rIdx = 0; rIdx < NUM_SCAN_REGS; rIdx++) {
      uint16_t reg = SCAN_REGS[rIdx];
      uint16_t cnt = (reg == 0x1300) ? 16 : ((reg == 0x0000) ? 10 : 8);
      if (readRegsOnce(id, reg, cnt, r, 220) == 0) {
        char item[48];
        snprintf(item, sizeof(item), "9600bps ID=%u @0x%04X", id, reg);
        if (hits.length() > 0) hits += " | ";
        hits += String(item);

        if (id == DEFAULT_SENERGY_ID && !foundId1) {
          st.senergyId = DEFAULT_SENERGY_ID;
          st.rs485Connected = true;
          st.rs485FailStreak = 0;
          st.rs485OkCount++;
          char diagBuf[64];
          snprintf(diagBuf, sizeof(diagBuf), "OK @0x%04X (9600bps, ID=1)", reg);
          st.rs485Diag = String(diagBuf);
          applyDecodedSenergyRegs(reg, r, cnt);
          saveRs485BusConfigToFlash();
          foundId1 = true;
        }
        break;
      }
      yield();
    }
  }

  if (hits.length() > 0) {
    st.rs485ScanReport = "Khớp: " + hits;
    updateEnergyCounters();
  } else {
    st.rs485ScanReport = "Đã dò 9600bps & ID 1/2/3 @0x1300/0x1000/0x0000: chưa có phản hồi";
  }
}

void loadChargeSettingsFromFlash() {
  prefs.begin("senergy_cfg", true);
  st.rs485Baud     = DEFAULT_RS485_BAUD;
  st.senergyId     = DEFAULT_SENERGY_ID;
  st.pvRegIdx      = clampI((int)prefs.getInt("pv_idx", 9), 0, 15);
  st.pvScale       = clampF(prefs.getFloat("pv_scl", 0.01f), 0.01f, 10.0f);
  st.pvOffsetW     = clampF(prefs.getFloat("pv_off", 0.0f), -500.0f, 500.0f);
  st.pvLowCutW     = clampF(prefs.getFloat("pv_cut", 25.0f), 0.0f, 500.0f);
  st.gridScale     = clampF(prefs.getFloat("grd_scl", 0.1f), 0.01f, 10.0f);
  st.loadScale     = clampF(prefs.getFloat("lod_scl", 0.1f), 0.01f, 10.0f);
  st.loadEstScale  = clampF(prefs.getFloat("lod_escl", 0.905f), 0.5f, 1.5f);

  st.chargeVoltV    = prefs.getFloat("chg_v", 28.0f);
  st.chargeAh       = clampI((int)prefs.getInt("chg_ah", 70), 10, 100);
  st.gridChargeMaxW = clampI((int)prefs.getInt("grid_chg_w", 1000), 0, 4000);
  st.invertBatSign  = true;
  st.gridBuyKwhToday = prefs.getFloat("buy_kwh", 0.0f);
  st.loadKwhToday    = prefs.getFloat("load_kwh", 0.0f);

  st.dis1Enabled    = prefs.getBool("d1_en", true);
  st.dis1StartHour  = clampI((int)prefs.getInt("d1_s", 7), 0, 23);
  st.dis1EndHour    = clampI((int)prefs.getInt("d1_e", 16), 0, 23);
  st.dis1PowerW     = clampI((int)prefs.getInt("d1_w", 0), 0, 4000);

  st.dis2Enabled    = prefs.getBool("d2_en", false);
  st.dis2StartHour  = clampI((int)prefs.getInt("d2_s", 18), 0, 23);
  st.dis2EndHour    = clampI((int)prefs.getInt("d2_e", 23), 0, 23);
  st.dis2PowerW     = clampI((int)prefs.getInt("d2_w", 1500), 0, 4000);

  st.invDischargeMaxW = clampI((int)prefs.getInt("dis_max_w", 2000), 0, 4000);
  st.invDischargeCutV = clampF(prefs.getFloat("dis_cut_v", 25.2f), 18.0f, 28.5f);
  st.gridExportLimitW = clampI((int)prefs.getInt("exp_w", 0), 0, 4000);
  st.bmsMaxChargeA    = clampF(prefs.getFloat("bms_ca", 100.0f), 0.0f, 200.0f);
  st.bmsMaxDischargeA = clampF(prefs.getFloat("bms_da", 100.0f), 0.0f, 200.0f);
  prefs.end();
}

void saveChargeSettingsToFlash() {
  prefs.begin("senergy_cfg", false);
  prefs.putULong("rs_baud", DEFAULT_RS485_BAUD);
  prefs.putInt("rs_id", (int)DEFAULT_SENERGY_ID);
  prefs.putInt("pv_idx", st.pvRegIdx);
  prefs.putFloat("pv_scl", st.pvScale);
  prefs.putFloat("pv_off", st.pvOffsetW);
  prefs.putFloat("pv_cut", st.pvLowCutW);
  prefs.putFloat("grd_scl", st.gridScale);
  prefs.putFloat("lod_scl", st.loadScale);
  prefs.putFloat("lod_escl", st.loadEstScale);
  prefs.putFloat("chg_v", st.chargeVoltV);
  prefs.putInt("chg_ah", st.chargeAh);
  prefs.putInt("grid_chg_w", st.gridChargeMaxW);
  prefs.putBool("inv_sign", st.invertBatSign);

  prefs.putBool("d1_en", st.dis1Enabled);
  prefs.putInt("d1_s", st.dis1StartHour);
  prefs.putInt("d1_e", st.dis1EndHour);
  prefs.putInt("d1_w", st.dis1PowerW);

  prefs.putBool("d2_en", st.dis2Enabled);
  prefs.putInt("d2_s", st.dis2StartHour);
  prefs.putInt("d2_e", st.dis2EndHour);
  prefs.putInt("d2_w", st.dis2PowerW);

  prefs.putInt("dis_max_w", st.invDischargeMaxW);
  prefs.putFloat("dis_cut_v", st.invDischargeCutV);
  prefs.putInt("exp_w", st.gridExportLimitW);
  prefs.putFloat("bms_ca", st.bmsMaxChargeA);
  prefs.putFloat("bms_da", st.bmsMaxDischargeA);
  prefs.end();
}

void saveEnergyStatsToFlash() {
  prefs.begin("senergy_cfg", false);
  prefs.putFloat("buy_kwh", st.gridBuyKwhToday);
  prefs.putFloat("load_kwh", st.loadKwhToday);
  prefs.end();
}

void applySenergyChargeSettings(bool forceSend = false) {
  if (!forceSend && !st.rs485Connected) return;
  st.chargeVoltV = clampF(st.chargeVoltV, 24.0f, 30.0f);
  st.chargeAh = clampI(st.chargeAh, 10, 100);
  st.gridChargeMaxW = clampI(st.gridChargeMaxW, 0, 4000);

  uint16_t rawVolt = (uint16_t)std::lround(st.chargeVoltV * 10.0f);
  uint16_t ahVal   = (uint16_t)st.chargeAh;

  writeSingleReg(st.senergyId, REG_CHARGE_VOLT_X10, rawVolt);
  delay(15);
  writeSingleReg(st.senergyId, REG_CHARGE_AH, ahVal);
  delay(15);
  writeSingleReg(st.senergyId, REG_CHARGE_CURR_ALT, ahVal);
  delay(15);
  writeSingleReg(st.senergyId, REG_GRID_CHARGE_W, (uint16_t)st.gridChargeMaxW);
  delay(15);
  writeSingleReg(st.senergyId, REG_AC_CHARGE_AH, ahVal);
}

void applySenergyDischargeSchedules(bool forceSend = false) {
  if (!forceSend && !st.rs485Connected) return;
  const uint16_t REG_DISCHG_MAX_W   = 0x0101;
  const uint16_t REG_DISCHG_CUT_X10 = 0x0103;
  const uint16_t REG_EXPORT_LIMIT_W = 0x0108;

  const uint16_t REG_DIS1_EN        = 0x0110;
  const uint16_t REG_DIS1_START_H   = 0x0111;
  const uint16_t REG_DIS1_END_H     = 0x0112;
  const uint16_t REG_DIS1_PWR_W     = 0x0113;

  const uint16_t REG_DIS2_EN        = 0x0114;
  const uint16_t REG_DIS2_START_H   = 0x0115;
  const uint16_t REG_DIS2_END_H     = 0x0116;
  const uint16_t REG_DIS2_PWR_W     = 0x0117;

  const uint16_t REG_CUR_DIS_PWR_W  = 0x0118;

  int activeW = getActiveDischargePowerW();

  writeSingleReg(st.senergyId, REG_DISCHG_MAX_W,   (uint16_t)clampI(st.invDischargeMaxW, 0, 4000));
  writeSingleReg(st.senergyId, REG_DISCHG_CUT_X10, (uint16_t)(clampF(st.invDischargeCutV, 18.0f, 28.5f) * 10.0f));
  writeSingleReg(st.senergyId, REG_EXPORT_LIMIT_W, (uint16_t)clampI(st.gridExportLimitW, 0, 4000));

  writeSingleReg(st.senergyId, REG_DIS1_EN,      st.dis1Enabled ? 1 : 0);
  writeSingleReg(st.senergyId, REG_DIS1_START_H, (uint16_t)clampI(st.dis1StartHour, 0, 23));
  writeSingleReg(st.senergyId, REG_DIS1_END_H,   (uint16_t)clampI(st.dis1EndHour, 0, 23));
  writeSingleReg(st.senergyId, REG_DIS1_PWR_W,   (uint16_t)clampI(st.dis1PowerW, 0, 4000));

  writeSingleReg(st.senergyId, REG_DIS2_EN,      st.dis2Enabled ? 1 : 0);
  writeSingleReg(st.senergyId, REG_DIS2_START_H, (uint16_t)clampI(st.dis2StartHour, 0, 23));
  writeSingleReg(st.senergyId, REG_DIS2_END_H,   (uint16_t)clampI(st.dis2EndHour, 0, 23));
  writeSingleReg(st.senergyId, REG_DIS2_PWR_W,   (uint16_t)clampI(st.dis2PowerW, 0, 4000));

  writeSingleReg(st.senergyId, REG_CUR_DIS_PWR_W,  (uint16_t)clampI(activeW, 0, 4000));
}

void pollSenergy() {
  st.rs485Baud = DEFAULT_RS485_BAUD;
  st.senergyId = DEFAULT_SENERGY_ID;
  Serial485.updateBaudRate(DEFAULT_RS485_BAUD);

  uint16_t r[16] = {0};
  int rc1300 = -1;
  if (readRegs(DEFAULT_SENERGY_ID, 0x1300, 16, r, &rc1300)) {
    st.rs485Connected = true;
    st.rs485FailStreak = 0;
    st.rs485OkCount++;
    st.rs485Diag = "OK @0x1300 (9600bps, ID=1)";
    applyDecodedSenergyRegs(0x1300, r, 16);
    updateEnergyCounters();
    return;
  }

  const uint16_t fallbackRegs[] = {0x1000, 0x0000, 0x2000};
  for (size_t idx = 0; idx < 3; idx++) {
    int rcp = -1;
    uint16_t cnt = (fallbackRegs[idx] == 0x0000) ? 10 : 8;
    if (readRegs(DEFAULT_SENERGY_ID, fallbackRegs[idx], cnt, r, &rcp)) {
      st.rs485Connected = true;
      st.rs485FailStreak = 0;
      st.rs485OkCount++;
      char buf[56];
      snprintf(buf, sizeof(buf), "OK @0x%04X (9600bps, ID=1)", fallbackRegs[idx]);
      st.rs485Diag = String(buf);
      applyDecodedSenergyRegs(fallbackRegs[idx], r, cnt);
      updateEnergyCounters();
      return;
    }
  }

  st.rs485FailStreak++;
  if (st.rs485FailStreak >= 6) {
    st.rs485Connected = false;
  }
  st.rs485Diag = "Tạm trễ (code=" + String(rc1300) + ", lần:" + String(st.rs485FailStreak) + ")";

  if (st.rs485FailStreak == 3 || (st.rs485FailStreak % 15 == 0)) {
    scanRs485IdAndRegs();
  }
}

// ==========================================
// 6. GIAO TIẾP UART JK-BMS & GỬI DÒNG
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
  uint16_t chgA = (uint16_t)clampF(st.bmsMaxChargeA, 0.0f, 200.0f);
  uint16_t disA = (uint16_t)clampF(st.bmsMaxDischargeA, 0.0f, 200.0f);

  uint8_t cmdChg[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x01,
    (uint8_t)(chgA >> 8), (uint8_t)(chgA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdChg, 19);
  delay(25);

  uint8_t cmdDis[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x02,
    (uint8_t)(disA >> 8), (uint8_t)(disA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdDis, 19);
}

bool readJKOnce(uint8_t* buf, size_t cap, size_t* outLen) {
  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(req, sizeof(req));
  SerialBMS.flush();

  size_t len = 0;
  unsigned long t0 = millis();
  while (len < cap && (millis() - t0) < 220) {
    if (SerialBMS.available()) {
      buf[len++] = SerialBMS.read();
      t0 = millis();
    }
  }
  *outLen = len;
  return (len >= 40 && buf[0] == 0x4E && buf[1] == 0x57);
}

void pollJKBMS() {
  uint8_t buf[512];
  size_t len = 0;
  bool ok = readJKOnce(buf, sizeof(buf), &len);
  if (!ok) {
    delay(20);
    ok = readJKOnce(buf, sizeof(buf), &len);
  }
  if (ok) {
    st.bmsMissCount = 0;
    st.bmsConnected = true;
    parseJKPacket(buf, len);
  } else {
    st.bmsMissCount++;
    if (st.bmsMissCount >= 3) {
      st.bmsConnected = false;
    }
  }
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
  updateBatteryCapacityCalc();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  st.activeIp = WiFi.softAPIP().toString();

  WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 15000) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true;
    st.activeIp = WiFi.localIP().toString();
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  } else {
    st.staConnected = false;
  }
}

// ==========================================
// 8. GIAO DIỆN WEB (SƠ ĐỒ NGANG ĐỒNG BỘ MẪU)
// ==========================================
void sendWebCss() {
  server.sendContent("<style>*{box-sizing:border-box}body{font-family:sans-serif;background:#070d1a;color:#f1f5f9;margin:0;padding:10px}");
  server.sendContent(".hdr{background:linear-gradient(180deg,#0f2342,#0a162c);border:1px solid #22395e;border-radius:14px;padding:10px 12px;margin-bottom:10px}");
  server.sendContent(".hdr-top{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap}");
  server.sendContent(".brand{display:flex;align-items:center;gap:8px;font-weight:800;font-size:15px;letter-spacing:.3px}");
  server.sendContent(".tag-lux{background:#2563eb;color:#fff;font-size:10px;padding:2px 6px;border-radius:5px;font-weight:800}");
  server.sendContent(".hdr-sub{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-top:8px;flex-wrap:wrap;font-size:11px;color:#cbd5e1}");
  server.sendContent(".pill-live{background:#064e3b;color:#6ee7b7;border:1px solid #10b981;padding:3px 8px;border-radius:999px;font-weight:700}");
  server.sendContent(".pill-hw{background:#111c33;border:1px solid #29406b;padding:3px 8px;border-radius:999px;font-family:monospace}");
  server.sendContent(".flow-panel{background:linear-gradient(180deg,#0c1930,#091224);border:1.5px solid #233b63;border-radius:16px;padding:12px;margin-bottom:10px}");
  server.sendContent(".flow-top-bar{display:flex;justify-content:flex-end;margin-bottom:8px}");
  server.sendContent(".clk-pill{background:#101d36;border:1px solid #263e69;color:#e2e8f0;font-size:11px;font-weight:700;padding:4px 10px;border-radius:999px}");
  server.sendContent(".pv-wrap{display:flex;flex-direction:column;align-items:center;margin-bottom:4px}");
  server.sendContent(".pv-node{min-width:190px;max-width:240px;background:#091f1d;border:1.5px solid #10b981;border-radius:12px;padding:8px 12px;text-align:center}");
  server.sendContent(".pv-main{font-size:16px;font-weight:800;color:#34d399}");
  server.sendContent(".pv-sub{font-size:11px;color:#a7f3d0;margin-top:2px}");
  server.sendContent(".v-line{width:2px;height:14px;background:repeating-linear-gradient(to bottom,#34d399 0 4px,transparent 4px 8px);margin:2px auto}");
  server.sendContent(".v-line.bat{background:repeating-linear-gradient(to bottom,#4ade80 0 4px,transparent 4px 8px)}");
  server.sendContent(".h-bus-row{display:grid;grid-template-columns:1.15fr auto 0.9fr auto 1.15fr;gap:6px;align-items:center}");
  server.sendContent(".h-wire{height:2px;min-width:18px;background:repeating-linear-gradient(to right,#94a3b8 0 4px,transparent 4px 8px)}");
  server.sendContent(".h-wire.grid{background:repeating-linear-gradient(to right,#f87171 0 4px,transparent 4px 8px)}");
  server.sendContent(".h-wire.load{background:repeating-linear-gradient(to right,#fbbf24 0 4px,transparent 4px 8px)}");
  server.sendContent(".side-col{display:flex;flex-direction:column;gap:8px}");
  server.sendContent(".node-grid{background:#0e192e;border:1.5px solid #ef4444;border-radius:12px;padding:8px;text-align:center}");
  server.sendContent(".node-load{background:#0e192e;border:1.5px solid #f59e0b;border-radius:12px;padding:8px;text-align:center}");
  server.sendContent(".n-val{font-size:15px;font-weight:800;line-height:1.2}");
  server.sendContent(".n-lbl{font-size:10px;color:#94a3b8;text-transform:uppercase;margin-top:2px}");
  server.sendContent(".n-sub{font-size:11px;color:#e2e8f0;font-weight:700;margin-top:2px}");
  server.sendContent(".inv-core{background:#091f1a;border:1.5px solid #22c55e;border-radius:14px;padding:10px 6px;text-align:center;display:flex;flex-direction:column;justify-content:center;align-items:center}");
  server.sendContent(".inv-ico{width:52px;height:64px;border-radius:10px;background:#16a34a;border:2px solid #86efac;display:flex;flex-direction:column;align-items:center;justify-content:space-between;padding:6px 4px;margin:5px 0}");
  server.sendContent(".inv-scr{width:100%;height:14px;border-radius:3px;background:#052e16}");
  server.sendContent(".inv-dot{width:8px;height:8px;border-radius:50%;background:#bbf7d0}");
  server.sendContent(".inv-temp{font-size:11px;color:#dcfce7;font-weight:700;margin-top:4px}");
  server.sendContent(".inv-badge{margin-top:5px;font-size:10px;font-weight:800;padding:3px 7px;border-radius:999px;background:" + String(st.rs485Connected ? "#16a34a" : "#d97706") + ";color:#fff}");
  server.sendContent(".bat-flow{margin-top:4px;background:#0d1a30;border:1.5px solid #22c55e;border-radius:14px;padding:10px}");
  server.sendContent(".bat-pwr-top{text-align:center;font-size:16px;font-weight:800;color:#4ade80;margin-bottom:8px}");
  server.sendContent(".bat-cols{display:grid;grid-template-columns:1fr auto 1fr;gap:8px;align
