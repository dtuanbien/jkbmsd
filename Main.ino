// ==========================================
// 1. CẤU HÌNH WIFI, RS485, BMS & CAN 500KBPS
// ==========================================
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

const long          NTP_GMT_OFFSET_SEC = 7L * 3600L;
const int           NTP_DST_OFFSET_SEC = 0;
const unsigned long POLL_MS            = 2500;
const unsigned long CAN_MS             = 1000;
const unsigned long NTP_RETRY_MS       = 60000;
const unsigned long NTP_RESYNC_MS      = 6UL * 3600UL * 1000UL;

// ==========================================
// 2. CHÂN GIAO TIẾP PHẦN CỨNG
// ==========================================
#define RS485_RX_PIN 27
#define RS485_TX_PIN 26
#define RS485_BAUD   9600
#define SENERGY_ID   1

#define BMS_RX_PIN   16
#define BMS_TX_PIN   17
#define BMS_BAUD     115200

#define CAN_TX_PIN    GPIO_NUM_5
#define CAN_RX_PIN    GPIO_NUM_4
#define CAN_BAUD_KBPS 500

#define REG_CHARGE_VOLT_X10 0x0105
#define REG_CHARGE_AH       0x0106
#define REG_GRID_CHARGE_W   0x0109
#define REG_AC_CHARGE_EN    0x010A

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

static inline void putLe16(uint8_t* p, int16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
}
static inline uint32_t regsToU32(uint16_t hi, uint16_t lo) {
  return ((uint32_t)hi << 16) | (uint32_t)lo;
}
static inline int32_t regsToS32(uint16_t hi, uint16_t lo) {
  return (int32_t)regsToU32(hi, lo);
}

String formatPowerKwOrW(float watts) {
  float absW = std::fabs(watts);
  char buf[16];
  if (absW < 1000.0f) {
    snprintf(buf, sizeof(buf), "%.0f W", absW);
    return String(buf);
  }
  snprintf(buf, sizeof(buf), "%.2f kW", absW / 1000.0f);
  return String(buf);
}

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC, SẠC & 2 LỊCH XẢ
// ==========================================
struct SystemState {
  float pvW = 0.0f, pv1W = 0.0f, pv2W = 0.0f, pvKwhToday = 0.0f;
  float gridW = 0.0f, gridV = 230.0f, gridA = 0.0f, gridHz = 50.0f;
  float gridBuyKwhToday = 0.0f, gridSellKwhToday = 0.0f;
  float loadW = 0.0f, loadA = 0.0f, loadKwhToday = 0.0f, backupLoadW = 0.0f;
  float invTempC = 35.0f;
  bool  acChargeEnabled = false;

  float batW = 0.0f, batV = 0.0f, batA = 0.0f;
  float batChgKwhToday = 0.0f, batDisKwhToday = 0.0f;
  bool  invertBatSign = true;
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f, cellMaxV = 0.0f, cellDeltaMv = 0.0f;
  float packTempC = 25.0f;

  float bmsPackOvpV = 28.4f, bmsPackUvpV = 24.0f, bmsCellOvpV = 3.55f;
  float bmsReadChgMaxA = 100.0f, bmsReadDisMaxA = 100.0f;
  bool  bmsMosChgOn = true, bmsMosDisOn = true;

  float batNominalAh = 280.0f, totalCapWh = 7168.0f;
  float remainCapWh = 0.0f, remainCapAh = 0.0f;
  float kwhPriceVnd = 2200.0f;

  float chargeVoltV = 28.0f;
  int   chargeAh = 70, gridChargeMaxW = 1000;

  bool  dis1Enabled = true; int dis1StartHour = 7, dis1EndHour = 16, dis1PowerW = 0;
  bool  dis2Enabled = false; int dis2StartHour = 18, dis2EndHour = 23, dis2PowerW = 1500;

  int   invDischargeMaxW = 2000;
  float invDischargeCutV = 24.0f;
  int   gridExportLimitW = 0;
  float bmsMaxChargeA = 100.0f, bmsMaxDischargeA = 100.0f;

  uint16_t raw1300[16] = {0};
  bool     has1300 = false;
  uint16_t probeRegBase = 0x100A;
  int      probeCount = 64;
  String   scanHits = "Chưa dò thanh ghi";
  String   rawProbeHex = "Chưa nhận được gói RX nào";
  uint32_t rs485TxCount = 0;
  uint32_t rs485OkCount = 0;

  String wifiSsid = "", wifiPass = "";
  bool   staConnected = false, ntpSynced = false;
  String activeIp = "";
  bool   bmsConnected = false, rs485Connected = false;
  bool   canReady = false, canTxOk = false;
  String canStateLabel = "CHƯA KHỞI TẠO";
  String canLastErr = "NONE";
  String canTwaiState = "UNKNOWN";
  uint32_t canTxCount = 0, canErrCount = 0, canTxErrCnt = 0, canRxErrCnt = 0;

  uint32_t activeRs485Baud = RS485_BAUD;
  uint8_t  activeRs485Id   = SENERGY_ID;
  uint8_t  activeRs485Fc   = 0x03;
  uint16_t activeRs485Base = 0x100A;
  int      lastRxBytes     = 0;
  String   rs485Diag       = "Đang chờ quét RS485";
  bool     pendingPushCfg  = false;
};

SystemState st;
volatile bool otaBusy = false;
unsigned long lastPoll = 0, lastEnergyTick = 0, lastWifiRetry = 0;
unsigned long lastNtpAttempt = 0, lastNtpSuccess = 0;
int rs485ScanStep = 0;

const char* twaiStateToStr(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default:                    return "UNKNOWN";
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
  } else {
    st.ntpSynced = false;
  }
  if (!force && lastNtpAttempt != 0 && (now - lastNtpAttempt) < NTP_RETRY_MS) return;
  lastNtpAttempt = now;
  configTime(NTP_GMT_OFFSET_SEC, NTP_DST_OFFSET_SEC, "pool.ntp.org", "time.nist.gov", "vn.pool.ntp.org");
  if (hasValidSystemTime(&ti)) { st.ntpSynced = true; lastNtpSuccess = now; }
}

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh  = st.batNominalAh * refV;
  float ratio    = (float)clampI(st.soc, 0, 100) / 100.0f;
  st.remainCapAh = st.batNominalAh * ratio;
  st.remainCapWh = st.totalCapWh * ratio;
}

void syncFallbackPowersFromBms() {
  if (st.bmsConnected && st.batV > 1.0f && !st.rs485Connected) st.batW = st.batV * st.batA;
  if (!st.rs485Connected) { st.pvW = 0.0f; st.gridW = 0.0f; st.loadW = 0.0f; }
}

int getActiveDischargePowerW() {
  struct tm timeinfo;
  if (!hasValidSystemTime(&timeinfo)) {
    if (st.dis1Enabled) return st.dis1PowerW;
    if (st.dis2Enabled) return st.dis2PowerW;
    return 0;
  }
  int h = timeinfo.tm_hour;
  auto inWindow = [h](int startH, int endH) -> bool {
    startH = clampI(startH, 0, 23); endH = clampI(endH, 0, 23);
    if (startH == endH) return true;
    if (startH < endH) return (h >= startH && h < endH);
    return (h >= startH || h < endH);
  };
  if (st.dis1Enabled && inWindow(st.dis1StartHour, st.dis1EndHour)) return st.dis1PowerW;
  if (st.dis2Enabled && inWindow(st.dis2StartHour, st.dis2EndHour)) return st.dis2PowerW;
  return 0;
}

// ==========================================
// 4. PHÂN TÍCH GÓI DỮ LIỆU JK-BMS
// ==========================================
void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;
  float mn = 99.0f, mx = 0.0f;
  bool foundCell = false, found0x8A = false;
  uint8_t raw0x8A = 0;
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
            if (v > 0.5f && v < 5.0f) {
              st.cellV[c] = v; foundCell = true;
              if (v < mn) mn = v; if (v > mx) mx = v;
            }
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
      bool bitNeg = (rawU & 0x8000) != 0;
      float curA = bitNeg ? -magA : magA;
      if (st.invertBatSign) curA = -curA;
      if (std::fabs(curA) <= 300.0f) st.batA = curA;
      i += 3;
    } else if (tag == 0x85) {
      uint8_t s = buf[i + 1];
      if (s <= 100) st.soc = (int)s;
      i += 2;
    } else if (tag == 0x8A) {
      uint8_t sw = buf[i + 1];
      if (sw <= 0x07) { raw0x8A = sw; found0x8A = true; }
      i += 2;
    } else if (tag == 0x8E) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 20.0f && v < 32.0f) st.bmsPackOvpV = v;
      i += 3;
    } else if (tag == 0x90) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) / 1000.0f;
      if (v > 2.5f && v < 4.5f) st.bmsCellOvpV = v;
      i += 3;
    } else if (tag == 0x97) {
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 300) st.bmsReadChgMaxA = (float)a;
      i += 3;
    } else if (tag == 0x99) {
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 300) st.bmsReadDisMaxA = (float)a;
      i += 3;
    } else i += 1;
  }

  if (found0x8A) {
    st.bmsMosChgOn = (raw0x8A & 0x01) != 0;
    st.bmsMosDisOn = (raw0x8A & 0x02) != 0;
  }
  if (st.batA > 0.2f) { st.bmsMosChgOn = true; st.bmsMosDisOn = true; }
  else if (st.batA < -0.2f) { st.bmsMosDisOn = true; }

  if (foundCell && mn < 90.0f && mx > 0.0f && mx >= mn) {
    st.cellMinV = mn; st.cellMaxV = mx; st.cellDeltaMv = (mx - mn) * 1000.0f;
  }
  syncFallbackPowersFromBms();
  updateBatteryCapacityCalc();
}

// ==========================================
// 5. GIAO TIẾP CAN (TWAI) PYLON 500KBPS
// ==========================================
bool installTwaiWithBaud(int baudKbps) {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_cfg.tx_queue_len = 16; g_cfg.rx_queue_len = 16;
  twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t drvErr = ESP_FAIL;
  if (baudKbps == 500) {
    twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_500KBITS();
    drvErr = twai_driver_install(&g_cfg, &t_cfg, &f_cfg);
  } else {
    twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_250KBITS();
    drvErr = twai_driver_install(&g_cfg, &t_cfg, &f_cfg);
  }
  if (drvErr != ESP_OK) {
    st.canStateLabel = "LỖI DRIVER";
    st.canLastErr = String(esp_err_to_name(drvErr)) + " (" + String((int)drvErr) + ")";
    return false;
  }
  esp_err_t startErr = twai_start();
  if (startErr != ESP_OK) {
    st.canStateLabel = "LỖI START";
    st.canLastErr = String(esp_err_to_name(startErr)) + " (" + String((int)startErr) + ")";
    return false;
  }
  st.canStateLabel = "ĐANG PHÁT PYLON";
  st.canTwaiState = "RUNNING";
  st.canLastErr = "OK";
  return true;
}

bool initCanBus() { return installTwaiWithBaud(CAN_BAUD_KBPS); }

void canSendPylonFrame(uint32_t id, const uint8_t* d, uint8_t len, bool* anyFail) {
  twai_message_t m = {};
  m.identifier = id; m.data_length_code = len; memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) st.canTxCount++;
  else { st.canErrCount++; if (anyFail) *anyFail = true; }
}

void sendCanFrames() {
  if (!st.canReady) { st.canTxOk = false; st.canStateLabel = "LỖI KHỞI TẠO"; return; }
  twai_message_t rx;
  int drained = 0;
  while (drained++ < 10 && twai_receive(&rx, 0) == ESP_OK) {}
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) { st.canTxOk = false; st.canLastErr = "GET_STATUS_FAIL"; return; }
  st.canTxErrCnt = info.tx_error_counter; st.canRxErrCnt = info.rx_error_counter;
  st.canTwaiState = twaiStateToStr(info.state);
  if (info.state == TWAI_STATE_BUS_OFF) { st.canTxOk = false; st.canErrCount++; st.canStateLabel = "BUS-OFF (ĐANG HỒI PHỤC)"; st.canLastErr = "BUS_OFF"; twai_initiate_recovery(); return; }
  if (info.state == TWAI_STATE_RECOVERING) { st.canTxOk = false; st.canStateLabel = "ĐANG HỒI PHỤC BUS"; st.canLastErr = "RECOVERING"; return; }
  if (info.state == TWAI_STATE_STOPPED) { st.canTxOk = false; st.canStateLabel = "LỖI START"; twai_start(); return; }

  float chgV = (st.bmsPackOvpV > 20.0f) ? st.bmsPackOvpV : st.chargeVoltV;
  float disV = (st.bmsPackUvpV > 18.0f) ? st.bmsPackUvpV : st.invDischargeCutV;
  float chgA = st.bmsConnected ? minF((float)st.chargeAh, st.bmsReadChgMaxA) : (float)st.chargeAh;
  float disA = st.bmsConnected ? minF(st.bmsMaxDischargeA, st.bmsReadDisMaxA) : st.bmsMaxDischargeA;
  chgV = clampF(chgV, 20.0f, 30.0f); disV = clampF(disV, 18.0f, 28.0f);
  chgA = clampF(chgA, 0.0f, 200.0f); disA = clampF(disA, 0.0f, 200.0f);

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
  if (!anyFail) {
    st.canLastErr = "OK (" + st.canTwaiState + ")";
    st.canStateLabel = (st.canTxErrCnt >= 128) ? "PHÁT (NHIỄU BUS)" : "ĐANG PHÁT PYLON";
  } else {
    st.canLastErr = "TX_FAIL (" + st.canTwaiState + ")";
    st.canStateLabel = "LỖI GỬI KHUNG";
  }
}

void canTaskCode(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    if (!otaBusy && st.canReady) sendCanFrames();
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CAN_MS));
  }
}// ==========================================
// 6. MODBUS RTU CHO SENERGY 4KW (ĐÃ SỬA 485)
// ==========================================
uint16_t modbusCRC(const uint8_t* p, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
  }
  return crc;
}

String formatHexShort(const uint8_t* p, size_t len, size_t maxShow = 48) {
  String s = "";
  size_t n = (len < maxShow) ? len : maxShow;
  for (size_t i = 0; i < n; i++) {
    char hb[4]; snprintf(hb, sizeof(hb), "%02X", p[i]);
    s += hb; if (i + 1 < n) s += " ";
  }
  if (len > maxShow) s += " ...";
  return s;
}

void initRs485Uart(uint32_t baud) {
  st.activeRs485Baud = baud;
  Serial485.end();
  pinMode(RS485_RX_PIN, INPUT);
  pinMode(RS485_TX_PIN, OUTPUT);
  delay(10);
  Serial485.setRxBufferSize(512);
  Serial485.begin(baud, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  while (Serial485.available()) Serial485.read();
}

void setRs485Baud(uint32_t baud) {
  if (st.activeRs485Baud == baud) return;
  initRs485Uart(baud);
}

void sendRawProbeFrame() {
  initRs485Uart(RS485_BAUD);
  uint8_t frame[8] = {st.activeRs485Id, 0x03, 0x10, 0x0A, 0x00, 0x02, 0x00, 0x00};
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF; frame[7] = crc >> 8;

  while (Serial485.available()) Serial485.read();
  Serial485.write(frame, 8);
  Serial485.flush();
  delay(25);

  uint8_t resp[128]; size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < sizeof(resp) && (millis() - t0) < 500) {
    while (Serial485.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial485.read();
      t0 = millis();
    }
    yield();
  }

  st.lastRxBytes = (int)idx;
  if (idx == 0) {
    st.rawProbeHex = "TX FC03 0x100A -> RX: 0B";
  } else {
    st.rawProbeHex = "RX(" + String(idx) + "B @ " + String(RS485_BAUD) + "bps): [" +
                     formatHexShort(resp, idx, 48) + "]";
  }
}

bool readRegsOnceFc(uint8_t id, uint8_t fc, uint16_t reg, uint16_t count, uint16_t* out) {
  for (int retry = 0; retry < 3; retry++) {
    while (Serial485.available()) Serial485.read();
    st.rs485TxCount++;

    uint8_t frame[8] = {
      id, fc,
      (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
      (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
      0, 0
    };
    uint16_t crc = modbusCRC(frame, 6);
    frame[6] = crc & 0xFF; frame[7] = crc >> 8;

    Serial485.write(frame, 8);
    Serial485.flush();
    delay(25);

    size_t need = 5 + count * 2;
    if (need > 160) need = 160;
    uint8_t resp[160]; size_t idx = 0;
    unsigned long t0 = millis();
    while (idx < sizeof(resp) && (millis() - t0) < 600) {
      while (Serial485.available() && idx < sizeof(resp)) {
        resp[idx++] = (uint8_t)Serial485.read();
        t0 = millis();
      }
      if (idx >= need && (millis() - t0) >= 20) break;
      yield();
    }

    st.lastRxBytes = (int)idx;
    if (idx == 0) { delay(20); continue; }

    size_t startOff = 0;
    for (size_t off = 0; off < 6 && (off + 5) <= idx; off++) {
      if (resp[off] == id && (resp[off + 1] == fc || resp[off + 1] == (fc | 0x80))) {
        startOff = off; break;
      }
    }
    const uint8_t* p = resp + startOff;
    size_t pLen = idx - startOff;

    if (pLen < need) {
      st.rs485Diag = "Khung ngắn (" + String(pLen) + "/" + String(need) + "B)";
      delay(20); continue;
    }
    if (p[0] != id || p[1] != fc) {
      st.rs485Diag = "Lệch header ID:" + String(p[0]) + " FC:" + String(p[1]);
      return false;
    }

    uint16_t rCrc = ((uint16_t)p[need - 1] << 8) | p[need - 2];
    if (modbusCRC(p, need - 2) != rCrc) {
      st.rs485Diag = "Sai CRC [" + formatHexShort(p, pLen, 24) + "]";
      delay(20); continue;
    }

    for (uint16_t i = 0; i < count; i++)
      out[i] = ((uint16_t)p[3 + i * 2] << 8) | p[4 + i * 2];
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

bool readRegs(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  return readRegsOnce(id, reg, count, out);
}

void scanRegisterRange(uint16_t startReg, int totalRegs) {
  sendRawProbeFrame();
  totalRegs = clampI(totalRegs, 8, 64);
  const int chunk = 2;
  uint16_t buf[2] = {0};
  String hits = ""; int hitCount = 0;

  for (int offset = 0; offset < totalRegs; offset += chunk) {
    server.handleClient();
    int n = minI(chunk, totalRegs - offset);
    uint16_t addr = (uint16_t)(startReg + offset);
    if (readRegsOnce(st.activeRs485Id, addr, (uint16_t)n, buf)) {
      uint32_t u32v = (n >= 2) ? regsToU32(buf[0], buf[1]) : (uint32_t)buf[0];
      int32_t  s32v = (n >= 2) ? regsToS32(buf[0], buf[1]) : (int32_t)((int16_t)buf[0]);
      if (u32v != 0 && u32v != 0xFFFFFFFFUL) {
        char item[64];
        snprintf(item, sizeof(item), "0x%04X(U32:%lu/S32:%ld)", addr, (unsigned long)u32v, (long)s32v);
        if (hitCount > 0) hits += " | ";
        hits += item;
        hitCount++;
        if (hitCount >= 20) break;
      }
    }
    if (hitCount >= 20) break;
  }

  char hdr[32];
  snprintf(hdr, sizeof(hdr), "0x%04X..+%d: ", startReg, totalRegs);
  st.scanHits = (hitCount > 0) ? (String(hdr) + hits) : (String(hdr) + "Không có thanh ghi khác 0/FFFF");
}

bool stepScanSenergyRs485(uint16_t* out) {
  const uint8_t  ids[]   = {1, 2, 3};
  const uint16_t bases[] = {0x100A, 0x1036, 0x103C, 0x1022};
  const int nId   = 3;
  const int nBase = 4;
  const int totalCombos = nId * nBase;

  setRs485Baud(RS485_BAUD);
  int idx = rs485ScanStep % totalCombos;
  rs485ScanStep = (rs485ScanStep + 1) % totalCombos;

  uint8_t  id   = ids[idx / nBase];
  uint16_t base = bases[idx % nBase];

  uint16_t part[2] = {0};
  if (readRegsOnceFc(id, 0x03, base, 2, part)) {
    st.activeRs485Fc   = 0x03;
    st.activeRs485Id   = id;
    st.activeRs485Base = base;
    out[0] = part[0];
    out[1] = part[1];
    return true;
  }
  return false;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  uint8_t targetId = (st.rs485Connected) ? st.activeRs485Id : id;
  for (int attempt = 0; attempt < 2; attempt++) {
    while (Serial485.available()) Serial485.read();
    uint8_t frame[8] = {
      targetId, 0x06,
      (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
      (uint8_t)(val >> 8), (uint8_t)(val & 0xFF),
      0, 0
    };
    uint16_t crc = modbusCRC(frame, 6);
    frame[6] = crc & 0xFF; frame[7] = crc >> 8;

    Serial485.write(frame, 8);
    Serial485.flush();
    delay(25);

    uint8_t resp[8]; size_t idx = 0;
    unsigned long t0 = millis();
    while (idx < 8 && (millis() - t0) < 200) {
      if (Serial485.available()) resp[idx++] = Serial485.read();
    }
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
  st.chargeVoltV    = prefs.getFloat("chg_v", 28.0f);
  st.chargeAh       = clampI((int)prefs.getInt("chg_ah", 70), 10, 100);
  st.gridChargeMaxW = clampI((int)prefs.getInt("grid_chg_w", 1000), 0, 4000);
  st.invertBatSign  = prefs.getBool("inv_sign", true);
  st.acChargeEnabled = prefs.getBool("ac_chg", false);
  st.pvKwhToday      = prefs.getFloat("pv_kwh", 0.0f);
  st.gridBuyKwhToday = prefs.getFloat("buy_kwh", 0.0f);
  st.gridSellKwhToday = prefs.getFloat("sell_kwh", 0.0f);
  st.loadKwhToday    = prefs.getFloat("load_kwh", 0.0f);
  st.batChgKwhToday  = prefs.getFloat("bchg_kwh", 0.0f);
  st.batDisKwhToday  = prefs.getFloat("bdis_kwh", 0.0f);
  st.kwhPriceVnd     = clampF(prefs.getFloat("kwh_vnd", 2200.0f), 500.0f, 10000.0f);
  st.probeRegBase    = (uint16_t)prefs.getUShort("probe_reg", 0x100A);
  st.probeCount      = clampI((int)prefs.getInt("probe_cnt", 64), 8, 64);

  st.dis1Enabled    = prefs.getBool("d1_en", true);
  st.dis1StartHour  = clampI((int)prefs.getInt("d1_s", 7), 0, 23);
  st.dis1EndHour    = clampI((int)prefs.getInt("d1_e", 16), 0, 23);
  st.dis1PowerW     = clampI((int)prefs.getInt("d1_w", 0), 0, 4000);

  st.dis2Enabled    = prefs.getBool("d2_en", false);
  st.dis2StartHour  = clampI((int)prefs.getInt("d2_s", 18), 0, 23);
  st.dis2EndHour    = clampI((int)prefs.getInt("d2_e", 23), 0, 23);
  st.dis2PowerW     = clampI((int)prefs.getInt("d2_w", 1500), 0, 4000);

  st.invDischargeMaxW = clampI((int)prefs.getInt("dis_max_w", 2000), 0, 4000);
  st.invDischargeCutV = clampF(prefs.getFloat("dis_cut_v", 24.0f), 18.0f, 28.5f);
  st.gridExportLimitW = clampI((int)prefs.getInt("exp_w", 0), 0, 4000);
  st.bmsMaxChargeA    = clampF(prefs.getFloat("bms_ca", 100.0f), 0.0f, 200.0f);
  st.bmsMaxDischargeA = clampF(prefs.getFloat("bms_da", 100.0f), 0.0f, 200.0f);
  prefs.end();
}

void saveChargeSettingsToFlash() {
  prefs.begin("senergy_cfg", false);
  prefs.putFloat("chg_v", st.chargeVoltV);
  prefs.putInt("chg_ah", st.chargeAh);
  prefs.putInt("grid_chg_w", st.gridChargeMaxW);
  prefs.putBool("inv_sign", st.invertBatSign);
  prefs.putBool("ac_chg", st.acChargeEnabled);
  prefs.putFloat("kwh_vnd", st.kwhPriceVnd);
  prefs.putUShort("probe_reg", st.probeRegBase);
  prefs.putInt("probe_cnt", st.probeCount);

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
  prefs.putFloat("pv_kwh", st.pvKwhToday);
  prefs.putFloat("buy_kwh", st.gridBuyKwhToday);
  prefs.putFloat("sell_kwh", st.gridSellKwhToday);
  prefs.putFloat("load_kwh", st.loadKwhToday);
  prefs.putFloat("bchg_kwh", st.batChgKwhToday);
  prefs.putFloat("bdis_kwh", st.batDisKwhToday);
  prefs.end();
}

void applySenergyChargeSettings() {
  if (!st.rs485Connected) { st.pendingPushCfg = true; return; }
  st.chargeVoltV = clampF(st.chargeVoltV, 24.0f, 30.0f);
  st.chargeAh = clampI(st.chargeAh, 10, 100);
  st.gridChargeMaxW = clampI(st.gridChargeMaxW, 0, 4000);

  uint16_t rawVolt = (uint16_t)std::lround(st.chargeVoltV * 10.0f);
  uint16_t ahVal   = (uint16_t)st.chargeAh;

  writeSingleReg(st.activeRs485Id, REG_CHARGE_VOLT_X10, rawVolt);
  delay(10);
  writeSingleReg(st.activeRs485Id, REG_CHARGE_AH, ahVal);
  delay(10);
  writeSingleReg(st.activeRs485Id, REG_GRID_CHARGE_W, (uint16_t)st.gridChargeMaxW);
  delay(10);
  writeSingleReg(st.activeRs485Id, REG_AC_CHARGE_EN, st.acChargeEnabled ? 1 : 0);
  st.pendingPushCfg = false;
}

void applySenergyDischargeSchedules() {
  if (!st.rs485Connected) { st.pendingPushCfg = true; return; }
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

  writeSingleReg(st.activeRs485Id, REG_DISCHG_MAX_W,   (uint16_t)clampI(st.invDischargeMaxW, 0, 4000));
  writeSingleReg(st.activeRs485Id, REG_DISCHG_CUT_X10, (uint16_t)(clampF(st.invDischargeCutV, 18.0f, 28.5f) * 10.0f));
  writeSingleReg(st.activeRs485Id, REG_EXPORT_LIMIT_W, (uint16_t)clampI(st.gridExportLimitW, 0, 4000));

  writeSingleReg(st.activeRs485Id, REG_DIS1_EN,      st.dis1Enabled ? 1 : 0);
  writeSingleReg(st.activeRs485Id, REG_DIS1_START_H, (uint16_t)clampI(st.dis1StartHour, 0, 23));
  writeSingleReg(st.activeRs485Id, REG_DIS1_END_H,   (uint16_t)clampI(st.dis1EndHour, 0, 23));
  writeSingleReg(st.activeRs485Id, REG_DIS1_PWR_W,   (uint16_t)clampI(st.dis1PowerW, 0, 4000));

  writeSingleReg(st.activeRs485Id, REG_DIS2_EN,      st.dis2Enabled ? 1 : 0);
  writeSingleReg(st.activeRs485Id, REG_DIS2_START_H, (uint16_t)clampI(st.dis2StartHour, 0, 23));
  writeSingleReg(st.activeRs485Id, REG_DIS2_END_H,   (uint16_t)clampI(st.dis2EndHour, 0, 23));
  writeSingleReg(st.activeRs485Id, REG_DIS2_PWR_W,   (uint16_t)clampI(st.dis2PowerW, 0, 4000));

  writeSingleReg(st.activeRs485Id, REG_CUR_DIS_PWR_W,  (uint16_t)clampI(activeW, 0, 4000));
  st.pendingPushCfg = false;
}

void updateEnergyCounters() {
  unsigned long now = millis();
  if (lastEnergyTick == 0) { lastEnergyTick = now; return; }
  float dtHours = (float)(now - lastEnergyTick) / 3600000.0f;
  lastEnergyTick = now;
  if (dtHours <= 0.0f || dtHours > 0.25f) return;

  if (st.pvW > 0.0f)    st.pvKwhToday += (st.pvW / 1000.0f) * dtHours;
  if (st.gridW > 0.0f)  st.gridBuyKwhToday += (st.gridW / 1000.0f) * dtHours;
  if (st.gridW < 0.0f)  st.gridSellKwhToday += (std::fabs(st.gridW) / 1000.0f) * dtHours;
  if (st.loadW > 0.0f)  st.loadKwhToday += (st.loadW / 1000.0f) * dtHours;
  if (st.batW > 0.0f)   st.batChgKwhToday += (st.batW / 1000.0f) * dtHours;
  if (st.batW < 0.0f)   st.batDisKwhToday += (std::fabs(st.batW) / 1000.0f) * dtHours;

  if (st.gridV > 50.0f) {
    st.gridA = std::fabs(st.gridW) / st.gridV;
    st.loadA = st.loadW / st.gridV;
  }
}

static inline bool isReasonablePowerW(float w) {
  return (std::fabs(w) <= 10000.0f);
}

void pollSenergy() {
  setRs485Baud(RS485_BAUD);
  uint16_t pair[2] = {0};
  bool anyOk = false;

  if (readRegsOnceFc(st.activeRs485Id, 0x03, 0x100A, 2, pair)) {
    anyOk = true;
    float pvSum = (float)regsToU32(pair[0], pair[1]);
    if (isReasonablePowerW(pvSum) && pvSum >= 0.0f) st.pvW = pvSum;
  }
  if (readRegsOnceFc(st.activeRs485Id, 0x03, 0x1004, 2, pair)) {
    anyOk = true;
    float p1 = (float)regsToU32(pair[0], pair[1]);
    if (isReasonablePowerW(p1) && p1 >= 0.0f) st.pv1W = p1;
  }
  if (readRegsOnceFc(st.activeRs485Id, 0x03, 0x1008, 2, pair)) {
    anyOk = true;
    float p2 = (float)regsToU32(pair[0], pair[1]);
    if (isReasonablePowerW(p2) && p2 >= 0.0f) st.pv2W = p2;
  }
  if (st.pvW <= 0.1f && (st.pv1W > 0.1f || st.pv2W > 0.1f)) st.pvW = st.pv1W + st.pv2W;

  if (readRegsOnceFc(st.activeRs485Id, 0x03, 0x1036, 2, pair)) {
    anyOk = true;
    float gw = (float)regsToS32(pair[0], pair[1]);
    if (isReasonablePowerW(gw)) st.gridW = gw;
  }
  if (readRegsOnceFc(st.activeRs485Id, 0x03, 0x103C, 2, pair)) {
    anyOk = true;
    float lw = (float)regsToU32(pair[0], pair[1]);
    if (isReasonablePowerW(lw) && lw >= 0.0f) st.loadW = lw;
  }
  if (readRegsOnceFc(st.activeRs485Id, 0x03, 0x1022, 2, pair)) {
    anyOk = true;
    float bw = (float)regsToS32(pair[0], pair[1]);
    if (st.invertBatSign) bw = -bw;
    if (isReasonablePowerW(bw)) {
      st.batW = bw;
      if (!st.bmsConnected && st.batV > 10.0f) st.batA = st.batW / st.batV;
    }
  }

  if (!anyOk) {
    uint16_t scanPair[2] = {0};
    anyOk = stepScanSenergyRs485(scanPair);
  }

  if (!anyOk) {
    st.rs485Connected = false;
    syncFallbackPowersFromBms();
    updateEnergyCounters();
    if (st.lastRxBytes == 0) st.rs485Diag = "RX=0B trên GPIO 27 (9600bps)";
    return;
  }

  bool wasDisconnected = !st.rs485Connected;
  st.rs485Connected = true;
  st.rs485OkCount++;

  uint16_t pBuf[16] = {0};
  if (readRegsOnceFc(st.activeRs485Id, 0x03, st.probeRegBase, 16, pBuf)) {
    st.has1300 = true;
    for (int k = 0; k < 16; k++) st.raw1300[k] = pBuf[k];
  }

  char hexBuf[24];
  snprintf(hexBuf, sizeof(hexBuf), "0x%04X", st.probeRegBase);
  st.rs485Diag = "OK @" + String(hexBuf) + " (" + String(st.activeRs485Baud) + "bps, ID=" + String(st.activeRs485Id) + ", FC=0x03)";

  syncFallbackPowersFromBms();
  updateEnergyCounters();

  if (wasDisconnected && st.pendingPushCfg) {
    applySenergyChargeSettings();
    applySenergyDischargeSchedules();
  }
}

// ==========================================
// 7. GIAO TIẾP UART JK-BMS & GỬI DÒNG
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

void pollJKBMS() {
  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(req, sizeof(req));
  SerialBMS.flush();

  uint8_t buf[350];
  size_t len = 0;
  unsigned long t0 = millis();
  while (len < sizeof(buf) && (millis() - t0) < 130) {
    if (SerialBMS.available()) {
      buf[len++] = SerialBMS.read();
      t0 = millis();
    }
  }
  if (len >= 60 && buf[0] == 0x4E && buf[1] == 0x57) {
    st.bmsConnected = true;
    parseJKPacket(buf, len);
  } else {
    st.bmsConnected = false;
  }
}

// ==========================================
// 8. LƯU, ĐỔI WIFI & ĐỒNG BỘ GIỜ NTP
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

  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  st.activeIp = WiFi.softAPIP().toString();

  WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 5000) {
    server.handleClient();
    delay(50);
  }

  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true;
    st.activeIp = WiFi.localIP().toString();
    triggerNtpSync(millis(), true);
  } else {
    st.staConnected = false;
    st.ntpSynced = false;
    lastWifiRetry = millis();
  }
}

void maintainWifiConnection(unsigned long now) {
  if (otaBusy) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (!st.staConnected) {
      st.staConnected = true;
      st.activeIp = WiFi.localIP().toString();
      triggerNtpSync(now, true);
    } else {
      triggerNtpSync(now, false);
    }
    return;
  }
  st.staConnected = false;
  st.ntpSynced = false;
  st.activeIp = WiFi.softAPIP().toString();
  if (now - lastWifiRetry >= 15000) {
    lastWifiRetry = now;
    WiFi.disconnect();
    WiFi.begin(st.wifiSsid.c_str(), st.wifiPass.c_str());
  }
}

// ==========================================
// 9. WEB GIÁM SÁT 3D & ĐIỀU KHIỂN
// ==========================================
void sendMainPageStream() {
  syncFallbackPowersFromBms();
  updateBatteryCapacityCalc();
  int activeDisW = getActiveDischargePowerW();

  struct tm ti;
  char clockBuf[16] = "--:--:--";
  if (hasValidSystemTime(&ti)) {
    snprintf(clockBuf, sizeof(clockBuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  }

  char probeHex[8];
  snprintf(probeHex, sizeof(probeHex), "0x%04X", st.probeRegBase);

  String cells = "";
  for (int i = 0; i < 8; i++) {
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div
