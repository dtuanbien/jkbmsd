#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <time.h>
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include "driver/twai.h"
#include "esp_err.h"

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";
const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const long NTP_GMT_OFFSET_SEC = 7L * 3600L;
const int NTP_DST_OFFSET_SEC = 0;
const unsigned long POLL_MS = 2500;
const unsigned long CAN_MS = 1000;
const unsigned long NTP_RETRY_MS = 60000;
const unsigned long NTP_RESYNC_MS = 6UL * 3600UL * 1000UL;

#define RS485_RX_PIN 27
#define RS485_TX_PIN 26
#define RS485_BAUD 9600
#define SENERGY_ID 1
#define BMS_RX_PIN 16
#define BMS_TX_PIN 17
#define BMS_BAUD 115200
#define CAN_TX_PIN GPIO_NUM_5
#define CAN_RX_PIN GPIO_NUM_4
#define CAN_BAUD_KBPS 500

#define REG_CHARGE_VOLT_X10 0x0105
#define REG_CHARGE_AH 0x0106
#define REG_GRID_CHARGE_W 0x0109
#define REG_AC_CHARGE_EN 0x010A

HardwareSerial Serial485(1);
HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

static inline int minI(int a, int b) { return (a < b) ? a : b; }
static inline int maxI(int a, int b) { return (a > b) ? a : b; }
static inline int clampI(int v, int lo, int hi) { return maxI(lo, minI(hi, v)); }
static inline float minF(float a, float b) { return (a < b) ? a : b; }
static inline float maxF(float a, float b) { return (a > b) ? a : b; }
static inline float clampF(float v, float lo, float hi) { return maxF(lo, minF(hi, v)); }
static inline void putLe16(uint8_t* p, int16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }
static inline uint32_t regsToU32(uint16_t hi, uint16_t lo) { return ((uint32_t)hi << 16) | (uint32_t)lo; }
static inline int32_t regsToS32(uint16_t hi, uint16_t lo) { return (int32_t)regsToU32(hi, lo); }

String formatPowerKwOrW(float watts) {
  float absW = std::fabs(watts);
  char buf[16];
  if (absW < 1000.0f) { snprintf(buf, sizeof(buf), "%.0f W", absW); return String(buf); }
  snprintf(buf, sizeof(buf), "%.2f kW", absW / 1000.0f);
  return String(buf);
}

struct SystemState {
  float pvW = 0, pv1W = 0, pv2W = 0, pvKwhToday = 0;
  float gridW = 0, gridV = 230, gridA = 0, gridHz = 50, gridBuyKwhToday = 0, gridSellKwhToday = 0;
  float loadW = 0, loadA = 0, loadKwhToday = 0, backupLoadW = 0, invTempC = 35;
  bool acChargeEnabled = false;
  float batW = 0, batV = 0, batA = 0, batChgKwhToday = 0, batDisKwhToday = 0;
  bool invertBatSign = true;
  int soc = 0;
  float cellV[8] = {0}, cellMinV = 0, cellMaxV = 0, cellDeltaMv = 0, packTempC = 25;
  float bmsPackOvpV = 28.4f, bmsPackUvpV = 24.0f, bmsCellOvpV = 3.55f;
  float bmsReadChgMaxA = 100, bmsReadDisMaxA = 100;
  bool bmsMosChgOn = true, bmsMosDisOn = true;
  float batNominalAh = 280, totalCapWh = 7168, remainCapWh = 0, remainCapAh = 0, kwhPriceVnd = 2200;
  float chargeVoltV = 28.0f;
  int chargeAh = 70, gridChargeMaxW = 1000;
  bool dis1Enabled = true; int dis1StartHour = 7, dis1EndHour = 16, dis1PowerW = 0;
  bool dis2Enabled = false; int dis2StartHour = 18, dis2EndHour = 23, dis2PowerW = 1500;
  int invDischargeMaxW = 2000; float invDischargeCutV = 24.0f; int gridExportLimitW = 0;
  float bmsMaxChargeA = 100, bmsMaxDischargeA = 100;
  uint16_t raw1300[16] = {0}; bool has1300 = false;
  uint16_t probeRegBase = 0x100A; int probeCount = 64;
  String scanHits = "Chua do thanh ghi", rawProbeHex = "Chua nhan goi RX nao";
  uint32_t rs485TxCount = 0, rs485OkCount = 0;
  String wifiSsid = "", wifiPass = "", activeIp = "";
  bool staConnected = false, ntpSynced = false, bmsConnected = false, rs485Connected = false;
  bool canReady = false, canTxOk = false;
  String canStateLabel = "CHUA KHOI TAO", canLastErr = "NONE", canTwaiState = "UNKNOWN";
  uint32_t canTxCount = 0, canErrCount = 0, canTxErrCnt = 0, canRxErrCnt = 0;
  uint32_t activeRs485Baud = RS485_BAUD;
  uint8_t activeRs485Id = SENERGY_ID, activeRs485Fc = 0x03;
  uint16_t activeRs485Base = 0x100A;
  int lastRxBytes = 0; String rs485Diag = "Dang cho quet RS485";
  bool pendingPushCfg = false;
} st;

volatile bool otaBusy = false;
unsigned long lastPoll = 0, lastEnergyTick = 0, lastWifiRetry = 0, lastNtpAttempt = 0, lastNtpSuccess = 0;
int rs485ScanStep = 0;

const char* twaiStateToStr(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED: return "STOPPED";
    case TWAI_STATE_RUNNING: return "RUNNING";
    case TWAI_STATE_BUS_OFF: return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default: return "UNKNOWN";
  }
}

bool hasValidSystemTime(struct tm* outTm = nullptr) {
  struct tm ti;
  if (!getLocalTime(&ti, 20)) return false;
  if ((ti.tm_year + 1900) < 2024) return false;
  if (outTm) *outTm = ti;
  return true;
}

void triggerNtpSync(unsigned long now, bool force = false) {
  if (WiFi.status() != WL_CONNECTED) { st.ntpSynced = false; return; }
  struct tm ti;
  bool timeOk = hasValidSystemTime(&ti);
  if (timeOk) {
    st.ntpSynced = true;
    if (!force && (lastNtpSuccess == 0 || (now - lastNtpSuccess) < NTP_RESYNC_MS)) return;
  } else st.ntpSynced = false;
  if (!force && lastNtpAttempt != 0 && (now - lastNtpAttempt) < NTP_RETRY_MS) return;
  lastNtpAttempt = now;
  configTime(NTP_GMT_OFFSET_SEC, NTP_DST_OFFSET_SEC, "pool.ntp.org", "time.nist.gov", "vn.pool.ntp.org");
  if (hasValidSystemTime(&ti)) { st.ntpSynced = true; lastNtpSuccess = now; }
}

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh = st.batNominalAh * refV;
  float ratio = (float)clampI(st.soc, 0, 100) / 100.0f;
  st.remainCapAh = st.batNominalAh * ratio;
  st.remainCapWh = st.totalCapWh * ratio;
}

void syncFallbackPowersFromBms() {
  if (st.bmsConnected && st.batV > 1.0f && !st.rs485Connected) st.batW = st.batV * st.batA;
  if (!st.rs485Connected) { st.pvW = 0; st.gridW = 0; st.loadW = 0; }
}

int getActiveDischargePowerW() {
  struct tm timeinfo;
  if (!hasValidSystemTime(&timeinfo)) return st.dis1Enabled ? st.dis1PowerW : (st.dis2Enabled ? st.dis2PowerW : 0);
  int h = timeinfo.tm_hour;
  auto inWindow = [h](int s, int e) -> bool {
    s = clampI(s, 0, 23); e = clampI(e, 0, 23);
    if (s == e) return true;
    if (s < e) return (h >= s && h < e);
    return (h >= s || h < e);
  };
  if (st.dis1Enabled && inWindow(st.dis1StartHour, st.dis1EndHour)) return st.dis1PowerW;
  if (st.dis2Enabled && inWindow(st.dis2StartHour, st.dis2EndHour)) return st.dis2PowerW;
  return 0;
}

void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;
  float mn = 99, mx = 0; bool foundCell = false, found8A = false; uint8_t raw8A = 0;
  size_t i = 0;
  while (i + 2 < len) {
    uint8_t tag = buf[i];
    if (tag == 0x79) {
      uint8_t byteLen = buf[i + 1];
      int nCells = minI(8, (int)(byteLen / 3));
      if (nCells > 0 && byteLen <= 96 && (i + 2 + (size_t)byteLen) <= len) {
        for (int c = 0; c < nCells; c++) {
          size_t pos = i + 2 + (size_t)c * 3;
          if (pos + 2 < len) {
            float v = (((uint16_t)buf[pos + 1] << 8) | buf[pos + 2]) / 1000.0f;
            if (v > 0.5f && v < 5.0f) { st.cellV[c] = v; foundCell = true; if (v < mn) mn = v; if (v > mx) mx = v; }
          }
        }
        i += (size_t)(2 + byteLen);
      } else i += 1;
    } else if (tag == 0x80) {
      int16_t rawT = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      if (rawT > -40 && rawT < 150) st.packTempC = (float)rawT;
      i += 3;
    } else if (tag == 0x83) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 10.0f && v < 120.0f) st.batV = v;
      i += 3;
    } else if (tag == 0x84) {
      uint16_t rawU = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      float magA = (float)(rawU & 0x7FFF) * 0.01f;
      float curA = (rawU & 0x8000) ? -magA : magA;
      if (st.invertBatSign) curA = -curA;
      if (std::fabs(curA) <= 300.0f) st.batA = curA;
      i += 3;
    } else if (tag == 0x85) {
      uint8_t s = buf[i + 1]; if (s <= 100) st.soc = (int)s; i += 2;
    } else if (tag == 0x8A) {
      uint8_t sw = buf[i + 1]; if (sw <= 0x07) { raw8A = sw; found8A = true; } i += 2;
    } else if (tag == 0x8E) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 20.0f && v < 32.0f) st.bmsPackOvpV = v; i += 3;
    } else if (tag == 0x90) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) / 1000.0f;
      if (v > 2.5f && v < 4.5f) st.bmsCellOvpV = v; i += 3;
    } else if (tag == 0x97) {
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 300) st.bmsReadChgMaxA = (float)a; i += 3;
    } else if (tag == 0x99) {
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 300) st.bmsReadDisMaxA = (float)a; i += 3;
    } else i += 1;
  }
  if (found8A) { st.bmsMosChgOn = (raw8A & 0x01) != 0; st.bmsMosDisOn = (raw8A & 0x02) != 0; }
  if (st.batA > 0.2f) { st.bmsMosChgOn = true; st.bmsMosDisOn = true; }
  else if (st.batA < -0.2f) st.bmsMosDisOn = true;
  if (foundCell && mn < 90.0f && mx > 0.0f && mx >= mn) {
    st.cellMinV = mn; st.cellMaxV = mx; st.cellDeltaMv = (mx - mn) * 1000.0f;
  }
  syncFallbackPowersFromBms();
  updateBatteryCapacityCalc();
}

bool installTwaiWithBaud(int baudKbps) {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_cfg.tx_queue_len = 16; g_cfg.rx_queue_len = 16;
  twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t drvErr = ESP_FAIL;
  if (baudKbps == 500) { twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_500KBITS(); drvErr = twai_driver_install(&g_cfg, &t_cfg, &f_cfg); }
  else { twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_250KBITS(); drvErr = twai_driver_install(&g_cfg, &t_cfg, &f_cfg); }
  if (drvErr != ESP_OK) { st.canStateLabel = "LOI DRIVER"; st.canLastErr = String(esp_err_to_name(drvErr)); return false; }
  if (twai_start() != ESP_OK) { st.canStateLabel = "LOI START"; st.canLastErr = "START_FAIL"; return false; }
  st.canStateLabel = "DANG PHAT PYLON"; st.canTwaiState = "RUNNING"; st.canLastErr = "OK";
  return true;
}

bool initCanBus() { return installTwaiWithBaud(CAN_BAUD_KBPS); }

void canSendPylonFrame(uint32_t id, const uint8_t* d, uint8_t len, bool* anyFail) {
  twai_message_t m = {}; m.identifier = id; m.data_length_code = len; memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) st.canTxCount++;
  else { st.canErrCount++; if (anyFail) *anyFail = true; }
}

void sendCanFrames() {
  if (!st.canReady) { st.canTxOk = false; return; }
  twai_message_t rx; int drained = 0;
  while (drained++ < 10 && twai_receive(&rx, 0) == ESP_OK) {}
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) { st.canTxOk = false; return; }
  st.canTxErrCnt = info.tx_error_counter; st.canRxErrCnt = info.rx_error_counter;
  st.canTwaiState = twaiStateToStr(info.state);
  if (info.state == TWAI_STATE_BUS_OFF) { st.canTxOk = false; st.canStateLabel = "BUS-OFF"; twai_initiate_recovery(); return; }
  if (info.state == TWAI_STATE_RECOVERING) { st.canTxOk = false; st.canStateLabel = "DANG HOI PHUC"; return; }
  if (info.state == TWAI_STATE_STOPPED) { st.canTxOk = false; twai_start(); return; }

  float chgV = clampF((st.bmsPackOvpV > 20.0f) ? st.bmsPackOvpV : st.chargeVoltV, 20, 30);
  float disV = clampF((st.bmsPackUvpV > 18.0f) ? st.bmsPackUvpV : st.invDischargeCutV, 18, 28);
  float chgA = clampF(st.bmsConnected ? minF((float)st.chargeAh, st.bmsReadChgMaxA) : (float)st.chargeAh, 0, 200);
  float disA = clampF(st.bmsConnected ? minF(st.bmsMaxDischargeA, st.bmsReadDisMaxA) : st.bmsMaxDischargeA, 0, 200);

  bool anyFail = false; uint8_t d[8];
  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)std::lround(chgV * 10.0f)); putLe16(&d[2], (int16_t)std::lround(chgA * 10.0f));
  putLe16(&d[4], (int16_t)std::lround(disA * 10.0f)); putLe16(&d[6], (int16_t)std::lround(disV * 10.0f));
  canSendPylonFrame(0x351, d, 8, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)clampI(st.soc, 1, 100)); putLe16(&d[2], 100);
  canSendPylonFrame(0x355, d, 4, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  float packV = (st.batV > 10.0f) ? st.batV : 25.6f;
  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)std::lround(packV * 100.0f)); putLe16(&d[2], (int16_t)std::lround(st.batA * 10.0f));
  putLe16(&d[4], (int16_t)std::lround(st.packTempC * 10.0f));
  canSendPylonFrame(0x356, d, 6, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8); d[4] = 1; d[5] = 'P'; d[6] = 'N';
  canSendPylonFrame(0x359, d, 7, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8);
  if (chgA > 0.1f) d[0] |= 0x80; if (disA > 0.1f) d[0] |= 0x40;
  canSendPylonFrame(0x35C, d, 2, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  const uint8_t pylonName[8] = {'P','Y','L','O','N',' ',' ',' '};
  canSendPylonFrame(0x35E, pylonName, 8, &anyFail); vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8); putLe16(&d[0], (int16_t)std::lround(st.batNominalAh));
  canSendPylonFrame(0x379, d, 8, &anyFail);

  st.canTxOk = !anyFail;
  st.canLastErr = anyFail ? "TX_FAIL" : ("OK (" + st.canTwaiState + ")");
  st.canStateLabel = anyFail ? "LOI GUI KHUNG" : "DANG PHAT PYLON";
}

void canTaskCode(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    if (!otaBusy && st.canReady) sendCanFrames();
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CAN_MS));
  }
}

uint16_t modbusCRC(const uint8_t* p, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
  }
  return crc;
}

String formatHexShort(const uint8_t* p, size_t len, size_t maxShow = 48) {
  String s = ""; size_t n = (len < maxShow) ? len : maxShow;
  for (size_t i = 0; i < n; i++) { char hb[4]; snprintf(hb, sizeof(hb), "%02X", p[i]); s += hb; if (i + 1 < n) s += " "; }
  if (len > maxShow) s += " ...";
  return s;
}

void initRs485Uart(uint32_t baud) {
  st.activeRs485Baud = baud;
  Serial485.end();
  pinMode(RS485_RX_PIN, INPUT); pinMode(RS485_TX_PIN, OUTPUT);
  delay(10);
  Serial485.setRxBufferSize(512);
  Serial485.begin(baud, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  while (Serial485.available()) Serial485.read();
}

void setRs485Baud(uint32_t baud) { if (st.activeRs485Baud != baud) initRs485Uart(baud); }

void sendRawProbeFrame() {
  initRs485Uart(RS485_BAUD);
  uint8_t frame[8] = {st.activeRs485Id, 0x03, 0x10, 0x0A, 0x00, 0x02, 0x00, 0x00};
  uint16_t crc = modbusCRC(frame, 6); frame[6] = crc & 0xFF; frame[7] = crc >> 8;
  while (Serial485.available()) Serial485.read();
  Serial485.write(frame, 8); Serial485.flush(); delay(25);
  uint8_t resp[128]; size_t idx = 0; unsigned long t0 = millis();
  while (idx < sizeof(resp) && (millis() - t0) < 500) {
    while (Serial485.available() && idx < sizeof(resp)) { resp[idx++] = (uint8_t)Serial485.read(); t0 = millis(); }
    yield();
  }
  st.lastRxBytes = (int)idx;
  st.rawProbeHex = (idx == 0) ? "TX FC03 0x100A -> RX: 0B" : ("RX(" + String(idx) + "B): [" + formatHexShort(resp, idx, 48) + "]");
}

bool readRegsOnceFc(uint8_t id, uint8_t fc, uint16_t reg, uint16_t count, uint16_t* out) {
  for (int retry = 0; retry < 3; retry++) {
    while (Serial485.available()) Serial485.read();
    st.rs485TxCount++;
    uint8_t frame[8] = {id, fc, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), (uint8_t)(count >> 8), (uint8_t)(count & 0xFF), 0, 0};
    uint16_t crc = modbusCRC(frame, 6); frame[6] = crc & 0xFF; frame[7] = crc >> 8;
    Serial485.write(frame, 8); Serial485.flush(); delay(25);
    size_t need = 5 + count * 2; if (need > 160) need = 160;
    uint8_t resp[160]; size_t idx = 0; unsigned long t0 = millis();
    while (idx < sizeof(resp) && (millis() - t0) < 600) {
      while (Serial485.available() && idx < sizeof(resp)) { resp[idx++] = (uint8_t)Serial485.read(); t0 = millis(); }
      if (idx >= need && (millis() - t0) >= 20) break;
      yield();
    }
    st.lastRxBytes = (int)idx;
    if (idx == 0) { delay(20); continue; }
    size_t startOff = 0;
    for (size_t off = 0; off < 6 && (off + 5) <= idx; off++) {
      if (resp[off] == id && (resp[off + 1] == fc || resp[off + 1] == (fc | 0x80))) { startOff = off; break; }
    }
    const uint8_t* p = resp + startOff; size_t pLen = idx - startOff;
    if (pLen < need) { st.rs485Diag = "Khung ngan (" + String(pLen) + "/" + String(need) + "B)"; delay(20); continue; }
    if (p[0] != id || p[1] != fc) { st.rs485Diag = "Lech header"; return false; }
    uint16_t rCrc = ((uint16_t)p[need - 1] << 8) | p[need - 2];
    if (modbusCRC(p, need - 2) != rCrc) { st.rs485Diag = "Sai CRC"; delay(20); continue; }
    for (uint16_t i = 0; i < count; i++) out[i] = ((uint16_t)p[3 + i * 2] << 8) | p[4 + i * 2];
    st.rs485OkCount++;
    return true;
  }
  return false;
}

bool readRegsOnce(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  if (readRegsOnceFc(id, 0x03, reg, count, out)) { st.activeRs485Fc = 0x03; return true; }
  if (readRegsOnceFc(id, 0x04, reg, count, out)) { st.activeRs485Fc = 0x04; return true; }
  return false;
}

void scanRegisterRange(uint16_t startReg, int totalRegs) {
  sendRawProbeFrame(); totalRegs = clampI(totalRegs, 8, 64);
  uint16_t buf[2] = {0}; String hits = ""; int hitCount = 0;
  for (int offset = 0; offset < totalRegs; offset += 2) {
    server.handleClient();
    int n = minI(2, totalRegs - offset); uint16_t addr = (uint16_t)(startReg + offset);
    if (readRegsOnce(st.activeRs485Id, addr, (uint16_t)n, buf)) {
      uint32_t u32v = (n >= 2) ? regsToU32(buf[0], buf[1]) : (uint32_t)buf[0];
      if (u32v != 0 && u32v != 0xFFFFFFFFUL) {
        char item[48]; snprintf(item, sizeof(item), "0x%04X(%lu)", addr, (unsigned long)u32v);
        if (hitCount > 0) hits += " | "; hits += item; hitCount++;
        if (hitCount >= 20) break;
      }
    }
    if (hitCount >= 20) break;
  }
  char hdr[32]; snprintf(hdr, sizeof(hdr), "0x%04X..+%d: ", startReg, totalRegs);
  st.scanHits = (hitCount > 0) ? (String(hdr) + hits) : (String(hdr) + "Khong co thanh ghi khac 0");
}

bool stepScanSenergyRs485(uint16_t* out) {
  const uint8_t ids[] = {1, 2, 3}; const uint16_t bases[] = {0x100A, 0x1036, 0x103C, 0x1022};
  const int nId = 3, nBase = 4, totalCombos = nId * nBase;
  setRs485Baud(RS485_BAUD);
  int idx = rs485ScanStep % totalCombos; rs485ScanStep = (rs485ScanStep + 1) % totalCombos;
  uint8_t id = ids[idx / nBase]; uint16_t base = bases[idx % nBase];
  uint16_t part[2] = {0};
  if (readRegsOnceFc(id, 0x03, base, 2, part)) {
    st.activeRs485Fc = 0x03; st.activeRs485Id = id; st.activeRs485Base = base;
    out[0] = part[0]; out[1] = part[1]; return true;
  }
  return false;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  uint8_t targetId = (st.rs485Connected) ? st.activeRs485Id : id;
  for (int attempt = 0; attempt < 2; attempt++) {
    while (Serial485.available()) Serial485.read();
    uint8_t frame[8] = {targetId, 0x06, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), (uint8_t)(val >> 8), (uint8_t)(val & 0xFF), 0, 0};
    uint16_t crc = modbusCRC(frame, 6); frame[6] = crc & 0xFF; frame[7] = crc >> 8;
    Serial485.write(frame, 8); Serial485.flush(); delay(25);
    uint8_t resp[8]; size_t idx = 0; unsigned long t0 = millis();
    while (idx < 8 && (millis() - t0) < 200) { if (Serial485.available()) resp[idx++] = Serial485.read(); }
    if (idx == 8 && resp[0] == targetId && resp[1] == 0x06) {
      uint16_t rCrc = ((uint16_t)resp[7] << 8) | resp[6];
      if (modbusCRC(resp, 6) == rCrc) return true;
    }
    delay(15);
  }
  return false;
}

void loadChargeSettingsFromFlash() {
  prefs.begin("senergy_cfg", true);
  st.chargeVoltV = prefs.getFloat("chg_v", 28.0f);
  st.chargeAh = clampI((int)prefs.getInt("chg_ah", 70), 10, 100);
  st.gridChargeMaxW = clampI((int)prefs.getInt("grid_chg_w", 1000), 0, 4000);
  st.invertBatSign = prefs.getBool("inv_sign", true);
  st.acChargeEnabled = prefs.getBool("ac_chg", false);
  st.pvKwhToday = prefs.getFloat
