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

static inline uint16_t getLeU16(const uint8_t* p) {
  return (uint16_t)(((uint16_t)p[1] << 8) | (uint16_t)p[0]);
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
// 3. DỮ LIỆU ĐO ĐẠC, SẠC & 2 LỊCH XẢ (8S 280AH)
// ==========================================
struct SystemState {
  float pvW = 0.0f;
  float pv1W = 0.0f;
  float pv2W = 0.0f;
  float pvKwhToday = 0.0f;
  int   pvRegIdx = 9;
  float pvScale  = 0.1f;

  float gridW = 0.0f;
  float gridV = 230.0f;
  float gridA = 0.0f;
  float gridHz = 50.0f;
  float gridBuyKwhToday = 0.0f;
  float gridSellKwhToday = 0.0f;
  int   gridRegIdx = -1;
  float gridScale  = 0.1f;

  float loadW = 0.0f;
  float loadA = 0.0f;
  float loadKwhToday = 0.0f;
  float backupLoadW = 0.0f;
  int   loadRegIdx = -1;
  float loadScale  = 0.1f;

  float invTempC = 35.0f;
  bool  acChargeEnabled = false;

  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;
  float batChgKwhToday = 0.0f;
  float batDisKwhToday = 0.0f;
  bool  invertBatSign = true;
  bool  invertSoc = false;
  bool  useCanData = true;
  bool  canRxSeen = false;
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

  float kwhPriceVnd  = 2200.0f;

  float chargeVoltV    = 28.0f;
  int   chargeAh       = 70;
  int   gridChargeMaxW = 1000;

  bool  dis1Enabled = true;
  int   dis1StartHour = 7;
  int   dis1EndHour = 16;
  int   dis1PowerW = 0;

  bool  dis2Enabled = true;
  int   dis2StartHour = 16;
  int   dis2EndHour = 7;
  int   dis2PowerW = 1700;

  int   invDischargeMaxW = 2000;
  float invDischargeCutV = 24.0f;
  int   gridExportLimitW = 0;

  float bmsMaxChargeA = 100.0f;
  float bmsMaxDischargeA = 100.0f;

  uint16_t raw1300[16] = {0};
  bool     has1300 = false;
  uint16_t probeRegBase = 0x1300;
  int      probeCount   = 32;
  String   scanHits     = "Chưa dò thanh ghi";
  String   canScanLog   = "Chưa quét CAN (bấm Quét CAN để thu thập khung)";
  String   rawProbeHex  = "Chưa nhận được gói RX nào";
  uint32_t rs485TxCount = 0;
  uint32_t rs485OkCount = 0;

  String wifiSsid = "";
  String wifiPass = "";
  bool   staConnected = false;
  bool   ntpSynced = false;
  String activeIp = "";
  bool   bmsConnected = false;
  bool   rs485Connected = false;
  bool   canReady = false;
  bool   canTxOk = false;
  String canStateLabel = "CHƯA KHỞI TẠO";
  String canLastErr = "NONE";
  String canTwaiState = "UNKNOWN";
  uint32_t canTxCount = 0;
  uint32_t canRxCount = 0;
  uint32_t canErrCount = 0;
  uint32_t canTxErrCnt = 0;
  uint32_t canRxErrCnt = 0;

  uint32_t activeRs485Baud = RS485_BAUD;
  uint8_t  activeRs485Id   = SENERGY_ID;
  uint8_t  activeRs485Fc   = 0x03;
  int      lastRxBytes     = 0;
  String   rs485Diag       = "Đang chờ đọc RS485";
  bool     pendingPushCfg  = false;
  int      lastAppliedDisW = -1;
};

SystemState st;
volatile bool otaBusy = false;
unsigned long lastPoll = 0;
unsigned long lastEnergyTick = 0;
unsigned long lastWifiRetry = 0;
unsigned long lastNtpAttempt = 0;
unsigned long lastNtpSuccess = 0;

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
  if (WiFi.status() != WL_CONNECTED) {
    st.ntpSynced = false;
    return;
  }

  struct tm ti;
  bool timeOk = hasValidSystemTime(&ti);
  if (timeOk) {
    st.ntpSynced = true;
    if (!force && (lastNtpSuccess == 0 || (now - lastNtpSuccess) < NTP_RESYNC_MS)) {
      return;
    }
  } else {
    st.ntpSynced = false;
  }

  if (!force && lastNtpAttempt != 0 && (now - lastNtpAttempt) < NTP_RETRY_MS) {
    return;
  }

  lastNtpAttempt = now;
  configTime(NTP_GMT_OFFSET_SEC, NTP_DST_OFFSET_SEC,
             "pool.ntp.org", "time.nist.gov", "vn.pool.ntp.org");

  if (hasValidSystemTime(&ti)) {
    st.ntpSynced = true;
    lastNtpSuccess = now;
  }
}

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh  = st.batNominalAh * refV;
  float ratio    = (float)clampI(st.soc, 0, 100) / 100.0f;
  st.remainCapAh = st.batNominalAh * ratio;
  st.remainCapWh = st.totalCapWh * ratio;
}

void syncFallbackPowersFromBms() {
  if ((st.bmsConnected || (st.useCanData && st.canRxSeen)) && st.batV > 1.0f) {
    st.batW = st.batV * st.batA;
  }
  if (!st.rs485Connected) {
    st.pvW = 0.0f;
    st.gridW = 0.0f;
    st.loadW = 0.0f;
  }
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
              st.cellV[c] = v;
              foundCell = true;
              if (v < mn) mn = v;
              if (v > mx) mx = v;
            }
          }
        }
        i += (size_t)(2 + byteLen);
      } else {
        i += 1;
      }
    } else if (tag == 0x80) {
      int16_t rawT = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      if (rawT > -40 && rawT < 150) st.packTempC = (float)rawT;
      i += 3;
    } else if (tag == 0x83) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 10.0f && v < 120.0f && (!st.useCanData || !st.canRxSeen)) {
        st.batV = v;
      }
      i += 3;
    } else if (tag == 0x84) {
      uint16_t rawU = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      float magA = (float)(rawU & 0x7FFF) * 0.01f;
      bool bitNeg = (rawU & 0x8000) != 0;
      float curA = bitNeg ? -magA : magA;
      if (st.invertBatSign) curA = -curA;
      if (std::fabs(curA) <= 300.0f && (!st.useCanData || !st.canRxSeen)) {
        st.batA = curA;
      }
      i += 3;
    } else if (tag == 0x85) {
      uint8_t s = buf[i + 1];
      if (s <= 100 && (!st.useCanData || !st.canRxSeen)) {
        int valSoc = (int)s;
        if (st.invertSoc) valSoc = 100 - valSoc;
        st.soc = clampI(valSoc, 0, 100);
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
    } else {
      i += 1;
    }
  }

  if (found0x8A) {
    st.bmsMosChgOn = (raw0x8A & 0x01) != 0;
    st.bmsMosDisOn = (raw0x8A & 0x02) != 0;
  }

  if (st.batA > 0.2f) {
    st.bmsMosChgOn = true;
    st.bmsMosDisOn = true;
  } else if (st.batA < -0.2f) {
    st.bmsMosDisOn = true;
  }

  if (foundCell && mn < 90.0f && mx > 0.0f && mx >= mn) {
    st.cellMinV = mn;
    st.cellMaxV = mx;
    st.cellDeltaMv = (mx - mn) * 1000.0f;
  }

  syncFallbackPowersFromBms();
  updateBatteryCapacityCalc();
}

// ==========================================
// 5. GIAO TIẾP CAN (TWAI) & QUÉT XOẮN CAN
// ==========================================
bool installTwaiWithBaud(int baudKbps) {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_cfg.tx_queue_len = 16;
  g_cfg.rx_queue_len = 16;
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

bool initCanBus() {
  return installTwaiWithBaud(CAN_BAUD_KBPS);
}

void canSendPylonFrame(uint32_t id, const uint8_t* d, uint8_t len, bool* anyFail) {
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = len;
  memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
    st.canTxCount++;
  } else {
    st.canErrCount++;
    if (anyFail) *anyFail = true;
  }
}

void processReceivedCanFrame(const twai_message_t& rx, String* scanSummary = nullptr) {
  if (rx.extd || rx.rtr || rx.data_length_code < 2) return;
  st.canRxCount++;
  st.canRxSeen = true;

  if (scanSummary && scanSummary->length() < 420) {
    char b[64];
    if (rx.identifier == 0x355 && rx.data_length_code >= 2) {
      snprintf(b, sizeof(b), "0x355(SOC:%u%%) ", (unsigned)getLeU16(&rx.data[0]));
    } else if (rx.identifier == 0x356 && rx.data_length_code >= 4) {
      float vv = (float)getLeU16(&rx.data[0]) * 0.01f;
      float aa = (float)getLeU16(&rx.data[2]) * 0.1f;
      snprintf(b, sizeof(b), "0x356(%.2fV,%.1fA) ", vv, aa);
    } else {
      snprintf(b, sizeof(b), "0x%03X[len:%u] ", (unsigned)rx.identifier, (unsigned)rx.data_length_code);
    }
    if (scanSummary->indexOf(b) < 0) {
      *scanSummary += b;
    }
  }

  if (!st.useCanData) return;

  if (rx.identifier == 0x355 && rx.data_length_code >= 2) {
    int rawSoc = (int)getLeU16(&rx.data[0]);
    if (rawSoc >= 0 && rawSoc <= 100) {
      int valSoc = st.invertSoc ? (100 - rawSoc) : rawSoc;
      st.soc = clampI(valSoc, 0, 100);
      updateBatteryCapacityCalc();
    }
  } else if (rx.identifier == 0x356 && rx.data_length_code >= 4) {
    float v = (float)getLeU16(&rx.data[0]) * 0.01f;
    float a = (float)getLeU16(&rx.data[2]) * 0.1f;
    if (st.invertBatSign) a = -a;
    if (v > 10.0f && v < 120.0f) st.batV = v;
    if (std::fabs(a) <= 300.0f) st.batA = a;
    if (rx.data_length_code >= 6) {
      float t = (float)getLeU16(&rx.data[4]) * 0.1f;
      if (t > -40.0f && t < 150.0f) st.packTempC = t;
    }
    syncFallbackPowersFromBms();
    updateBatteryCapacityCalc();
  } else if (rx.identifier == 0x379 && rx.data_length_code >= 2) {
    float ah = (float)getLeU16(&rx.data[0]);
    if (ah >= 20.0f && ah <= 1000.0f) {
      st.batNominalAh = ah;
      updateBatteryCapacityCalc();
    }
  }
}

void scanCanBusTwist(uint16_t sweepBase = 0x350, int sweepSlots = 32) {
  if (!st.canReady) {
    st.canScanLog = "CAN chưa sẵn sàng";
    return;
  }

  sweepSlots = clampI(sweepSlots, 8, 64);
  String found = "";
  twai_message_t rx;

  for (int step = 0; step < sweepSlots; step++) {
    server.handleClient();
    uint32_t probeId = (uint32_t)(sweepBase + (step % 16));
    uint8_t ping[2] = {(uint8_t)step, 0x00};
    canSendPylonFrame(probeId, ping, 2, nullptr);

    unsigned long t0 = millis();
    while ((millis() - t0) < 25) {
      if (twai_receive(&rx, pdMS_TO_TICKS(5)) == ESP_OK) {
        processReceivedCanFrame(rx, &found);
      }
    }
    delay(2);
  }

  char hdr[48];
  snprintf(hdr, sizeof(hdr), "Quét xoắn CAN 0x%04X (%d nhịp): ", sweepBase, sweepSlots);
  st.canScanLog = (found.length() > 0) ? (String(hdr) + found)
                                       : (String(hdr) + "Chưa thấy khung phản hồi trên bus");
}

void sendCanFrames() {
  if (!st.canReady) {
    st.canTxOk = false;
    st.canStateLabel = "LỖI KHỞI TẠO";
    return;
  }

  twai_message_t rx;
  int drained = 0;
  while (drained++ < 16 && twai_receive(&rx, 0) == ESP_OK) {
    processReceivedCanFrame(rx, nullptr);
  }

  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) {
    st.canTxOk = false;
    st.canLastErr = "GET_STATUS_FAIL";
    return;
  }

  st.canTxErrCnt = info.tx_error_counter;
  st.canRxErrCnt = info.rx_error_counter;
  st.canTwaiState = twaiStateToStr(info.state);

  if (info.state == TWAI_STATE_BUS_OFF) {
    st.canTxOk = false;
    st.canErrCount++;
    st.canStateLabel = "BUS-OFF (ĐANG HỒI PHỤC)";
    st.canLastErr = "BUS_OFF";
    twai_initiate_recovery();
    return;
  }

  if (info.state == TWAI_STATE_RECOVERING) {
    st.canTxOk = false;
    st.canStateLabel = "ĐANG HỒI PHỤC BUS";
    st.canLastErr = "RECOVERING";
    return;
  }

  if (info.state == TWAI_STATE_STOPPED) {
    st.canTxOk = false;
    st.canStateLabel = "LỖI START";
    twai_start();
    return;
  }

  float chgV = (st.bmsPackOvpV > 20.0f) ? st.bmsPackOvpV : st.chargeVoltV;
  float disV = (st.bmsPackUvpV > 18.0f) ? st.bmsPackUvpV : st.invDischargeCutV;
  float chgA = st.bmsConnected ? minF((float)st.chargeAh, st.bmsReadChgMaxA) : (float)st.chargeAh;
  float disA = st.bmsConnected ? minF(st.bmsMaxDischargeA, st.bmsReadDisMaxA) : st.bmsMaxDischargeA;

  chgV = clampF(chgV, 20.0f, 30.0f);
  disV = clampF(disV, 18.0f, 28.0f);
  chgA = clampF(chgA, 0.0f, 200.0f);
  disA = clampF(disA, 0.0f, 200.0f);

  bool anyFail = false;
  uint8_t d[8];

  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)std::lround(chgV * 10.0f));
  putLe16(&d[2], (int16_t)std::lround(chgA * 10.0f));
  putLe16(&d[4], (int16_t)std::lround(disA * 10.0f));
  putLe16(&d[6], (int16_t)std::lround(disV * 10.0f));
  canSendPylonFrame(0x351, d, 8, &anyFail);
  vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)clampI(st.soc, 1, 100));
  putLe16(&d[2], 100);
  canSendPylonFrame(0x355, d, 4, &anyFail);
  vTaskDelay(pdMS_TO_TICKS(3));

  float packV = (st.batV > 10.0f) ? st.batV : 25.6f;
  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)std::lround(packV * 100.0f));
  putLe16(&d[2], (int16_t)std::lround(st.batA * 10.0f));
  putLe16(&d[4], (int16_t)std::lround(st.packTempC * 10.0f));
  canSendPylonFrame(0x356, d, 6, &anyFail);
  vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8);
  d[4] = 1;
  d[5] = 'P';
  d[6] = 'N';
  canSendPylonFrame(0x359, d, 7, &anyFail);
  vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8);
  if (chgA > 0.1f) d[0] |= 0x80;
  if (disA > 0.1f) d[0] |= 0x40;
  canSendPylonFrame(0x35C, d, 2, &anyFail);
  vTaskDelay(pdMS_TO_TICKS(3));

  const uint8_t pylonName[8] = {'P', 'Y', 'L', 'O', 'N', ' ', ' ', ' '};
  canSendPylonFrame(0x35E, pylonName, 8, &anyFail);
  vTaskDelay(pdMS_TO_TICKS(3));

  memset(d, 0, 8);
  putLe16(&d[0], (int16_t)std::lround(st.batNominalAh));
  canSendPylonFrame(0x379, d, 8, &anyFail);

  st.canTxOk = !anyFail;
  if (!anyFail) {
    st.canLastErr = "OK (" + st.canTwaiState + ")";
    st.canStateLabel = (st.canTxErrCnt >= 128) ? "PHÁT (NHIỄU BUS)" :
                       (st.canRxSeen ? "CAN TX/RX PYLON" : "ĐANG PHÁT PYLON");
  } else {
    st.canLastErr = "TX_FAIL (" + st.canTwaiState + ")";
    st.canStateLabel = "LỖI GỬI KHUNG";
  }
}

void canTaskCode(void* pvParameters) {
  (void)pvParameters;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    if (!otaBusy && st.canReady) {
      sendCanFrames();
    }
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CAN_MS));
  }
}

// ==========================================
// 6. MODBUS RTU CHO SENERGY 4KW (FC 0x03)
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

String formatHexShort(const uint8_t* p, size_t len, size_t maxShow = 48) {
  String s = "";
  size_t n = (len < maxShow) ? len : maxShow;
  for (size_t i = 0; i < n; i++) {
    char hb[4];
    snprintf(hb, sizeof(hb), "%02X", p[i]);
    s += hb;
    if (i + 1 < n) s += " ";
  }
  if (len > maxShow) s += " ...";
  return s;
}

void initRs485Uart(uint32_t baud) {
  st.activeRs485Baud = baud;
  Serial485.end();
  delay(10);
  Serial485.setRxBufferSize(512);
  Serial485.begin(baud, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  while (Serial485.available()) Serial485.read();
}

void setRs485Baud(uint32_t baud) {
  if (st.activeRs485Baud == baud) return;
  initRs485Uart(baud);
}

bool readRegsOnceFc(uint8_t id, uint8_t fc, uint16_t reg, uint16_t count, uint16_t* out) {
  while (Serial485.available()) Serial485.read();
  st.rs485TxCount++;

  uint8_t frame[8] = {
    id, fc,
    (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
    (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
    0, 0
  };
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = crc >> 8;

  Serial485.write(frame, 8);
  Serial485.flush();

  size_t need = 5 + count * 2;
  if (need > 160) need = 160;
  uint8_t resp[160];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < sizeof(resp) && (millis() - t0) < 150) {
    while (Serial485.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial485.read();
      t0 = millis();
    }
    if (idx >= need && (millis() - t0) >= 8) break;
    yield();
  }

  st.lastRxBytes = (int)idx;
  if (idx == 0) {
    st.rawProbeHex = String(st.activeRs485Baud) + "bps TX:[" + formatHexShort(frame, 8) + "] -> RX: 0B";
    return false;
  }

  st.rawProbeHex = "RX(" + String(idx) + "B @ " + String(st.activeRs485Baud) + "bps): [" +
                   formatHexShort(resp, idx, 48) + "]";

  size_t startOff = 0;
  for (size_t off = 0; off < 6 && (off + 5) <= idx; off++) {
    if (resp[off] == id && (resp[off + 1] == fc || resp[off + 1] == (fc | 0x80))) {
      startOff = off;
      break;
    }
  }
  const uint8_t* p = resp + startOff;
  size_t pLen = idx - startOff;

  if (pLen >= 5 && p[0] >= 1 && p[0] <= 247 && (p[1] & 0x80) != 0 && p[2] <= 0x10) {
    uint16_t exCrc = ((uint16_t)p[4] << 8) | p[3];
    bool crcOk = (modbusCRC(p, 3) == exCrc);
    st.rs485Diag = "EX ID:" + String(p[0]) + " FC:0x" + String(p[1], HEX) +
                   " Err:" + String(p[2]) + (crcOk ? "" : " (CRC?)") +
                   " [" + formatHexShort(p, pLen) + "]";
    return false;
  }

  if (pLen < need) {
    st.rs485Diag = "Khung ngắn (" + String(pLen) + "/" + String(need) + "B) ID:" + String(id) +
                   " FC:" + String(fc) + " [" + formatHexShort(p, pLen) + "]";
    return false;
  }

  if (p[0] != id || p[1] != fc) {
    st.rs485Diag = "Lệch header ID:" + String(p[0]) + " FC:" + String(p[1]) +
                   " [" + formatHexShort(p, pLen) + "]";
    return false;
  }

  uint16_t rCrc = ((uint16_t)p[need - 1] << 8) | p[need - 2];
  if (modbusCRC(p, need - 2) != rCrc) {
    st.rs485Diag = "Sai CRC (ID:" + String(id) + " FC:" + String(fc) + " B:" + String(pLen) +
                   ") [" + formatHexShort(p, pLen) + "]";
    return false;
  }

  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)p[3 + i * 2] << 8) | p[4 + i * 2];
  }
  return true;
}

void scanRegisterRange(uint16_t startReg, int totalRegs) {
  totalRegs = clampI(totalRegs, 8, 64);
  const int chunk = 2;
  uint16_t buf[2] = {0};
  String hits = "";
  int hitCount = 0;

  for (int offset = 0; offset < totalRegs; offset += chunk) {
    server.handleClient();
    int n = minI(chunk, totalRegs - offset);
    uint16_t addr = (uint16_t)(startReg + offset);
    if (readRegsOnceFc(st.activeRs485Id, 0x03, addr, (uint16_t)n, buf)) {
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
  }

  char hdr[32];
  snprintf(hdr, sizeof(hdr), "0x%04X..+%d: ", startReg, totalRegs);
  st.scanHits = (hitCount > 0) ? (String(hdr) + hits) : (String(hdr) + "Không có thanh ghi khác 0/FFFF");

  scanCanBusTwist(0x350, totalRegs);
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
    frame[6] = crc & 0xFF;
    frame[7] = crc >> 8;

    Serial485.write(frame, 8);
    Serial485.flush();

    uint8_t resp[8];
    size_t idx = 0;
    unsigned long t0 = millis();
    while (idx < 8 && (millis() - t0) < 140) {
      if (Serial485.available()) resp[idx++] = Serial485.read();
    }
    if (idx == 8 && resp[0] == targetId && resp[1] == 0x06) {
      uint16_t rCrc = ((uint16_t)resp[7] << 8) | resp[6];
      if (modbusCRC(resp, 6) == rCrc) return true;
    }
    delay(10);
  }
  return false;
}

void loadChargeSettingsFromFlash() {
  prefs.begin("senergy_cfg", true);
  st.chargeVoltV    = prefs.getFloat("chg_v", 28.0f);
  st.chargeAh       = clampI((int)prefs.getInt("chg_ah", 70), 10, 100);
  st.gridChargeMaxW = clampI((int)prefs.getInt("grid_chg_w", 1000), 0, 4000);
  st.invertBatSign  = prefs.getBool("inv_sign", true);
  st.invertSoc      = prefs.getBool("inv_soc", false);
  st.useCanData     = prefs.getBool("use_can", true);
  st.acChargeEnabled = prefs.getBool("ac_chg", false);
  st.pvKwhToday      = prefs.getFloat("pv_kwh", 0.0f);
  st.gridBuyKwhToday = prefs.getFloat("buy_kwh", 0.0f);
  st.gridSellKwhToday = prefs.getFloat("sell_kwh", 0.0f);
  st.loadKwhToday    = prefs.getFloat("load_kwh", 0.0f);
  st.batChgKwhToday  = prefs.getFloat("bchg_kwh", 0.0f);
  st.batDisKwhToday  = prefs.getFloat("bdis_kwh", 0.0f);
  st.kwhPriceVnd     = clampF(prefs.getFloat("kwh_vnd", 2200.0f), 500.0f, 10000.0f);
  st.probeRegBase    = (uint16_t)prefs.getUShort("probe_reg", 0x1300);
  st.probeCount      = clampI((int)prefs.getInt("probe_cnt", 32), 8, 64);

  st.pvRegIdx   = clampI((int)prefs.getInt("pv_idx", 9), 0, 15);
  st.pvScale    = clampF(prefs.getFloat("pv_scl", 0.1f), 0.01f, 10.0f);
  st.gridRegIdx = clampI((int)prefs.getInt("grd_idx", -1), -1, 15);
  st.gridScale  = clampF(prefs.getFloat("grd_scl", 0.1f), 0.01f, 10.0f);
  st.loadRegIdx = clampI((int)prefs.getInt("lod_idx", -1), -1, 15);
  st.loadScale  = clampF(prefs.getFloat("lod_scl", 0.1f), 0.01f, 10.0f);

  st.dis1Enabled    = prefs.getBool("d1_en", true);
  st.dis1StartHour  = clampI((int)prefs.getInt("d1_s", 7), 0, 23);
  st.dis1EndHour    = clampI((int)prefs.getInt("d1_e", 16), 0, 23);
  st.dis1PowerW     = clampI((int)prefs.getInt("d1_w", 0), 0, 4000);

  st.dis2Enabled    = prefs.getBool("d2_en", true);
  st.dis2StartHour  = clampI((int)prefs.getInt("d2_s", 16), 0, 23);
  st.dis2EndHour    = clampI((int)prefs.getInt("d2_e", 7), 0, 23);
  st.dis2PowerW     = clampI((int)prefs.getInt("d2_w", 1700), 0, 4000);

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
  prefs.putBool("inv_soc", st.invertSoc);
  prefs.putBool("use_can", st.useCanData);
  prefs.putBool("ac_chg", st.acChargeEnabled);
  prefs.putFloat("kwh_vnd", st.kwhPriceVnd);
  prefs.putUShort("probe_reg", st.probeRegBase);
  prefs.putInt("probe_cnt", st.probeCount);

  prefs.putInt("pv_idx", st.pvRegIdx);
  prefs.putFloat("pv_scl", st.pvScale);
  prefs.putInt("grd_idx", st.gridRegIdx);
  prefs.putFloat("grd_scl", st.gridScale);
  prefs.putInt("lod_idx", st.loadRegIdx);
  prefs.putFloat("lod_scl", st.loadScale);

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
  if (!st.rs485Connected) {
    st.pendingPushCfg = true;
    return;
  }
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
  int activeW = getActiveDischargePowerW();
  st.lastAppliedDisW = activeW;

  if (!st.rs485Connected) {
    st.pendingPushCfg = true;
    return;
  }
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
  if (lastEnergyTick == 0) {
    lastEnergyTick = now;
    return;
  }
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
  st.activeRs485Fc = 0x03;
  uint16_t pair[2] = {0};
  uint16_t blk1300[32] = {0};
  bool anyOk = false;
  bool gotPv = false;
  bool gotGrid = false;
  bool gotLoad = false;

  st.pvW = 0.0f;
  st.gridW = 0.0f;
  st.loadW = 0.0f;

  bool ok1300 = readRegsOnceFc(st.activeRs485Id, 0x03, 0x1300, 32, blk1300);
  if (ok1300) {
    anyOk = true;
    st.has1300 = true;
    for (int k = 0; k < 16; k++) st.raw1300[k] = blk1300[k];

    if (st.pvRegIdx >= 0 && st.pvRegIdx < 16) {
      float pvVal = (float)st.raw1300[st.pvRegIdx] * st.pvScale;
      if (isReasonablePowerW(pvVal)) {
        st.pvW = maxF(0.0f, pvVal);
        gotPv = true;
      }
    }

    if (st.gridRegIdx >= 0 && st.gridRegIdx < 16) {
      float grdVal = (float)((int16_t)st.raw1300[st.gridRegIdx]) * st.gridScale;
      if (isReasonablePowerW(grdVal)) {
        st.gridW = grdVal;
        gotGrid = true;
      }
    }

    if (st.loadRegIdx >= 0 && st.loadRegIdx < 16) {
      float lodVal = (float)st.raw1300[st.loadRegIdx] * st.loadScale;
      if (isReasonablePowerW(lodVal)) {
        st.loadW = maxF(0.0f, lodVal);
        gotLoad = true;
      }
    }
  }

  if (!gotPv && readRegsOnceFc(st.activeRs485Id, 0x03, 0x100A, 2, pair)) {
    anyOk = true;
    float pvSum = (float)regsToU32(pair[0], pair[1]);
    if (isReasonablePowerW(pvSum)) {
      st.pvW = maxF(0.0f, pvSum);
      gotPv = true;
    }
  }

  if (!gotGrid && st.gridRegIdx < 0 && readRegsOnceFc(st.activeRs485Id, 0x03, 0x1036, 2, pair)) {
    anyOk = true;
    float gw = (float)regsToS32(pair[0], pair[1]);
    if (isReasonablePowerW(gw)) {
      st.gridW = gw;
      gotGrid = true;
    }
  }

  if (!gotLoad && st.loadRegIdx < 0 && readRegsOnceFc(st.activeRs485Id, 0x03, 0x103C, 2, pair)) {
    anyOk = true;
    float lw = (float)regsToU32(pair[0], pair[1]);
    if (isReasonablePowerW(lw)) {
      st.loadW = maxF(0.0f, lw);
      gotLoad = true;
    }
  }

  syncFallbackPowersFromBms();

  if (!anyOk) {
    st.rs485Connected = false;
    updateEnergyCounters();
    st.rs485Diag = "Không phản hồi RS485";
    return;
  }

  st.rs485Connected = true;
  st.rs485OkCount++;
  st.rs485Diag = "OK @" + String(st.activeRs485Baud) + "bps, ID=" + String(st.activeRs485Id);

  updateEnergyCounters();

  int nowDisW = getActiveDischargePowerW();
  if (st.pendingPushCfg || nowDisW != st.lastAppliedDisW) {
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
// 8. LƯU, ĐỔI WIFI (DHCP) & ĐỒNG BỘ GIỜ NTP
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

  WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);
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
    WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);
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
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";
  }

  String rawList = "";
  for (int i = 0; i < 16; i++) {
    rawList += "R" + String(i) + "=" + String(st.raw1300[i]);
    if (i < 15) rawList += " | ";
  }

  String rs485Line = "RS485 (" + String(st.activeRs485Baud) + "bps, ID=" + String(st.activeRs485Id) +
    ", GPIO " + String(RS485_TX_PIN) + "/" + String(RS485_RX_PIN) + "): " + st.rs485Diag +
    " | Gửi: " + String(st.rs485TxCount) + " | OK: " + String(st.rs485OkCount);

  String canBadgeTxt = "CAN Pylon (" + String(CAN_BAUD_KBPS) + "kbps): " + st.canStateLabel +
    " | Mã: " + st.canLastErr +
    " | TX:" + String(st.canTxCount) + " | RX:" + String(st.canRxCount) +
    " | ERR:" + String(st.canErrCount) + " | TEC:" + String(st.canTxErrCnt) + " | REC:" + String(st.canRxErrCnt);

  String ntpTxt = st.ntpSynced ? ("NTP GMT+7 OK (" + String(clockBuf) + ")") : "NTP GMT+7 CHỜ";
  String netInfo = st.staConnected
    ? ("Wi-Fi: " + st.wifiSsid + " (" + st.activeIp + " · DHCP) · " + ntpTxt)
    : ("AP dự phòng: " + String(AP_SSID) + " (192.168.4.1) · " + ntpTxt);
  String bmsInfo = st.bmsConnected
    ? ("JK-BMS UART: MOS Sạc " + String(st.bmsMosChgOn ? "BẬT" : "TẮT") + " | Xả " + String(st.bmsMosDisOn ? "BẬT" : "TẮT") +
       " | Nguồn pin: " + String(st.useCanData && st.canRxSeen ? "CAN Pylon" : "UART BMS"))
    : ("JK-BMS UART: Chờ dữ liệu (GPIO 16/17) | Nguồn pin: " + String(st.useCanData && st.canRxSeen ? "CAN Pylon" : "Chờ"));

  String pvTopTxt     = formatPowerKwOrW(st.pvW);
  String gridLabel    = (st.gridW < -5.0f) ? "LƯỚI · BÁN" : ((st.gridW > 5.0f) ? "LƯỚI · MUA" : "LƯỚI · 0 W");
  String gridValTxt   = formatPowerKwOrW(st.gridW);
  String loadValTxt   = formatPowerKwOrW(st.loadW);
  String batPwrTxt    = formatPowerKwOrW(st.batW);
  String activeDisTxt = formatPowerKwOrW((float)activeDisW);

  String batStateShort = (st.batW > 5.0f)
    ? ("PIN · SẠC " + batPwrTxt)
    : ((st.batW < -5.0f) ? ("PIN · XẢ " + batPwrTxt) : "PIN · 0 W");

  String batStatePill = (st.batW > 5.0f)
    ? ("Đang sạc +" + String(st.batA, 2) + "A (" + batPwrTxt + ")")
    : ((st.batW < -5.0f) ? ("Đang xả " + String(st.batA, 2) + "A (" + batPwrTxt + ")") : "Đứng yên 0.00A (0 W)");

  int litBars = clampI((st.soc + 9) / 10, 0, 10);
  String batBars = "";
  for (int b = 0; b < 10; b++) {
    batBars += "<span class='bseg" + String(b < litBars ? " on" : "") + "'></span>";
  }

  float estSavedVnd = maxF(0.0f, (st.pvKwhToday + st.gridSellKwhToday) * st.kwhPriceVnd);
  float estGridVnd  = maxF(0.0f, st.gridBuyKwhToday * st.kwhPriceVnd);

  int pvFlow   = (st.pvW > 15.0f) ? 1 : 0;
  int gridFlow = (st.gridW < -15.0f) ? -1 : ((st.gridW > 15.0f) ? 1 : 0);
  int loadFlow = (st.loadW > 15.0f) ? 1 : 0;
  int batFlow  = (st.batW > 15.0f) ? 1 : ((st.batW < -15.0f) ? -1 : 0);

  String html;
  html.reserve(22000);

  html += "<!doctype html><html lang='vi'><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Senergy 4kW 3D & JK-BMS</title>";
  html += "<style>";
  html += "*{box-sizing:border-box}body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:#070c17;color:#f1f5f9;margin:0;padding:12px 12px 72px 12px;max-width:680px;margin-inline:auto}";
  html += ".top{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px;flex-wrap:wrap}";
  html += ".top-btns{display:flex;gap:6px;align-items:center;flex-wrap:wrap}";
  html += ".inv-btn{padding:7px 10px;border-radius:10px;border:1px solid #33486e;font-weight:700;font-size:11px;color:#e2e8f0;background:#111c33;cursor:pointer}";
  html += ".clk{background:#111c33;border:1px solid #24365c;padding:6px 10px;border-radius:10px;font-size:12px;font-weight:700;color:#cbd5e1}";
  html += ".hero3d{position:relative;background:radial-gradient(circle at 50% 42%,#15284c 0%,#0b1426 62%,#070c17 100%);border:1px solid #1e3154;border-radius:18px;padding:10px 8px 14px 8px;margin-bottom:12px;overflow:hidden}";
  html += ".hz-top{text-align:center;margin-bottom:2px}";
  html += ".hz-num{font-size:28px;font-weight:900;letter-spacing:-0.5px;color:#fff;line-height:1.1}";
  html += ".hz-lbl{font-size:11px;font-weight:800;letter-spacing:1.2px;color:#fbbf24;margin-top:2px}";
  html += ".hero-mid{display:grid;grid-template-columns:84px 1fr 84px;align-items:center;gap:4px;margin-top:2px}";
  html += ".side-stat{text-align:center;z-index:2}";
  html += ".side-num{font-size:18px;font-weight:900;color:#fff;line-height:1.1}";
  html += ".side-sub{font-size:10px;font-weight:800;letter-spacing:.7px;color:#94a3b8;margin-top:3px}";
  html += ".iso-svg{width:100%;height:auto;display:block;filter:drop-shadow(0 12px 18px rgba(0,0,0,.45))}";
  html += ".bat-bot{text-align:center;margin-top:2px}";
  html += ".bat-pct{font-size:28px;font-weight:900;color:#fff;line-height:1.1}";
  html += ".bat-sub{font-size:11px;font-weight:800;letter-spacing:1px;color:#4ade80;margin-top:2px}";
  html += ".mini-tags{display:flex;justify-content:center;gap:6px;flex-wrap:wrap;margin-top:8px}";
  html += ".mtag{font-size:11px;font-weight:700;padding:3px 9px;border-radius:999px;background:#0d1b30;border:1px solid #23385e;color:#cbd5e1}";
  html += ".two-col{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}";
  html += ".card2{background:#111827;border:1px solid #222f47;border-radius:16px;padding:13px}";
  html += ".c2-head{font-size:13px;font-weight:700;color:#e2e8f0;display:flex;align-items:center;gap:6px}";
  html += ".dot-y{width:8px;height:8px;border-radius:50%;background:#f59e0b;display:inline-block}";
  html += ".dot-g{width:8px;height:8px;border-radius:50%;background:#22c55e;display:inline-block}";
  html += ".c2-big{font-size:26px;font-weight:900;color:#fff;margin:8px 0 6px 0;line-height:1.1}";
  html += ".c2-big small{font-size:13px;font-weight:600;color:#94a3b8}";
  html += ".bseg-row{display:grid;grid-template-columns:repeat(10,1fr);gap:3px;margin:10px 0 8px 0}";
  html += ".bseg{height:12px;border-radius:3px;background:#1e293b}";
  html += ".bseg.on{background:#10b981;box-shadow:0 0 6px rgba(16,185,129,.45)}";
  html += ".c2-foot{font-size:12px;font-weight:700;color:#cbd5e1}";
  html += ".en-panel{background:#111827;border:1px solid #222f47;border-radius:16px;padding:13px;margin-bottom:12px}";
  html += ".en-top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}";
  html += ".en-badge{background:#064e3b;color:#34d399;font-size:11px;font-weight:800;padding:4px 9px;border-radius:8px;margin-top:4px;display:inline-block}";
  html += ".en-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}";
  html += ".en-tile{background:#0b1220;border:1px solid #1e293b;border-radius:12px;padding:10px 8px}";
  html += ".en-t-lbl{font-size:11px;color:#94a3b8;font-weight:600}";
  html += ".en-t-val{font-size:19px;font-weight:900;color:#fff;margin-top:4px}";
  html += ".en-t-val small{font-size:11px;font-weight:600;color:#94a3b8}";
  html += ".money-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}";
  html += ".m-item{background:#0b1220;border:1px solid #1e293b;border-radius:11px;padding:8px;text-align:center}";
  html += ".m-item span{display:block;font-size:10px;color:#94a3b8;text-transform:uppercase}.m-item b{display:block;font-size:14px;margin-top:2px}";
  html += ".bms-card{background:#111827;border:1px solid #222f47;border-radius:16px;padding:13px;margin-bottom:12px}";
  html += ".cells{display:grid;grid-template-columns:repeat(4,1fr);gap:7px;margin-top:10px}";
  html += ".c{background:#0b1220;border:1px solid #1e293b;border-radius:10px;padding:7px 4px;text-align:center;font-size:11px;color:#cbd5e1}";
  html += ".c b{display:block;color:#38bdf8;font-size:14px;margin-top:2px}";
  html += ".box{background:#111827;border:1px solid #222f47;border-radius:14px;padding:12px;margin-bottom:12px}";
  html += ".lbl{font-size:13px;color:#94a3b8;font-weight:600}.sub{font-size:12px;color:#cbd5e1;margin-top:5px}";
  html += ".diag-box{background:#081426;border:1px solid #0284c7;border-radius:10px;padding:8px 10px;margin:7px 0;font-size:12px;color:#7dd3fc;font-weight:700;line-height:1.35}";
  html += ".can-pill{background:#081f18;border:1px solid #16a34a;border-radius:10px;padding:8px 10px;margin:7px 0;font-size:12px;color:#86efac;font-weight:700;line-height:1.35}";
  html += ".raw-box{background:#0b1220;border:1px dashed #33486e;border-radius:10px;padding:8px 10px;margin-top:7px;font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:11px;color:#cbd5e1;line-height:1.45;word-break:break-word}";
  html += ".row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;gap:8px;font-size:13px}";
  html += ".sec-title{display:block;color:#38bdf8;margin:11px 0 5px 0;font-weight:700;font-size:13px}";
  html += "input[type='number'],input[type='text']{width:104px;padding:6px 8px;border-radius:7px;border:1px solid #3b4d70;background:#0b1220;color:#fff;text-align:right}";
  html += "input[type='text']{text-align:left}input[type='checkbox']{width:18px;height:18px}";
  html += "a.btn,button.act{display:block;text-align:center;text-decoration:none;padding:10px 12px;border-radius:9px;border:0;background:#0284c7;color:#fff;font-weight:700;width:100%;margin-top:9px;cursor:pointer}";
  html += "button.scan{background:#0d9488}a.sec{background:#334155}";
  html += ".bnav{position:fixed;left:0;right:0;bottom:0;background:#0c1322;border-top:1px solid #1e293b;display:grid;grid-template-columns:repeat(3,1fr);padding:7px 6px;z-index:20}";
  html += ".bnav a{text-align:center;text-decoration:none;color:#94a3b8;font-size:11px;font-weight:700}";
  html += ".bnav a.actv{color:#38bdf8}";
  html += "</style></head><body>";

  html += "<div class='top'><div class='top-btns'>"
          "<form method='POST' action='/toggle-can' style='margin:0'><button class='inv-btn' type='submit'>" +
          String(st.useCanData ? "📡 Nguồn CAN: BẬT" : "📡 Nguồn CAN: TẮT") + "</button></form>"
          "<form method='POST' action='/scan-can' style='margin:0'><button class='inv-btn' type='submit'>📡 Quét CAN</button></form>"
          "<form method='POST' action='/toggle-inv' style='margin:0'><button class='inv-btn' type='submit'>" +
          String(st.invertBatSign ? "↕ Đảo dòng: BẬT" : "↕ Đảo dòng: TẮT") + "</button></form>"
          "<form method='POST' action='/toggle-soc' style='margin:0'><button class='inv-btn' type='submit'>" +
          String(st.invertSoc ? "🔋 Đảo SOC: BẬT" : "🔋 Đảo SOC: TẮT") + "</button></form>"
          "<form method='POST' action='/sync-ntp' style='margin:0'><button class='inv-btn' type='submit'>" +
          String(st.ntpSynced ? "🕒 NTP OK" : "🕒 Đồng bộ NTP") + "</button></form>"
          "</div><div class='clk' id='phoneClock'>● " + String(clockBuf) + "</div></div>";

  html += "<div id='sec-3d' class='hero3d'>"
          "<div class='hz-top'><div class='hz-num'>" + pvTopTxt + "</div><div class='hz-lbl'>MẶT TRỜI (PV1:" + formatPowerKwOrW(st.pv1W) + " · PV2:" + formatPowerKwOrW(st.pv2W) + ")</div></div>"
          "<div class='hero-mid'>"
          "<div class='side-stat'><div class='side-num'>" + gridValTxt + "</div><div class='side-sub'>" + gridLabel + "</div></div>";

  html += "<svg class='iso-svg' viewBox='0 0 360 225' xmlns='http://www.w3.org/2000/svg'>"
          "<defs>"
          "<linearGradient id='roofG' x1='0' y1='0' x2='1' y2='1'>"
          "<stop offset='0%' stop-color='#27467a'/><stop offset='100%' stop-color='#142547'/></linearGradient>"
          "<linearGradient id='wallL' x1='0' y1='0' x2='0' y2='1'>"
          "<stop offset='0%' stop-color='#253554'/><stop offset='100%' stop-color='#152036'/></linearGradient>"
          "<linearGradient id='wallR' x1='0' y1='0' x2='0' y2='1'>"
          "<stop offset='0%' stop-color='#1b2740'/><stop offset='100%' stop-color='#0f1729'/></linearGradient>"
          "<linearGradient id='panelG' x1='0' y1='0' x2='1' y2='1'>"
          "<stop offset='0%' stop-color='#2563eb'/><stop offset='100%' stop-color='#0ea5e9'/></linearGradient>"
          "</defs>"
          "<polygon points='180,52 332,126 180,200 28,126' fill='#0c182e' stroke='#264575' stroke-width='1.3'/>"
          "<line x1='104' y1='89' x2='256' y2='163' stroke='#1b3257' stroke-width='0.9'/>"
          "<line x1='256' y1='89' x2='104' y2='163' stroke='#1b3257' stroke-width='0.9'/>"
          "<line x1='142' y1='70' x2='294' y2='144' stroke='#1b3257' stroke-width='0.8'/>"
          "<line x1='66' y1='107' x2='218' y2='181' stroke='#1b3257' stroke-width='0.8'/>"
          "<line x1='54' y1='42' x2='54' y2='124' stroke='#94a3b8' stroke-width='3' stroke-linecap='round'/>"
          "<line x1='40' y1='56' x2='68' y2='56' stroke='#cbd5e1' stroke-width='2.4'/>"
          "<line x1='44' y1='70' x2='64' y2='70' stroke='#cbd5e1' stroke-width='2'/>"
          "<circle cx='54' cy='125' r='4' fill='#38bdf8'/>"
          "<polygon points='108,104 166,74 166,132 108,158' fill='url(#wallL)' stroke='#37517d' stroke-width='1'/>"
          "<polygon points='166,74 236,108 236,162 166,132' fill='url(#wallR)' stroke='#2d4369' stroke-width='1'/>"
          "<polygon points='96,102 166,46 184,56 114,112' fill='url(#roofG)' stroke='#60a5fa' stroke-width='1.1'/>"
          "<polygon points='166,46 248,96 236,108 166,74' fill='#1e335c' stroke='#3b82f6' stroke-width='1'/>"
          "<polygon points='122,120 142,110 142,126 122,136' fill='#0d172a' stroke='#475569' stroke-width='0.9'/>"
          "<polygon points='194,118 214,127 214,143 194,134' fill='#0d172a' stroke='#475569' stroke-width='0.9'/>"
          "<polygon points='112,96 164,56 176,63 124,103' fill='url(#panelG)' stroke='#93c5fd' stroke-width='1'/>"
          "<line x1='129' y1='83' x2='141' y2='90' stroke='#bfdbfe' stroke-width='0.8'/>"
          "<line x1='146' y1='70' x2='158' y2='77' stroke='#bfdbfe' stroke-width='0.8'/>"
          "<line x1='120' y1='88' x2='168' y2='59' stroke='#bfdbfe' stroke-width='0.7'/>"
          "<rect x='152' y='105' width='24' height='22' rx='4' fill='#0f172a' stroke='#22c55e' stroke-width='1.6'/>"
          "<circle cx='164' cy='116' r='4' fill='#4ade80'/>"
          "<polygon points='242,122 284,102 284,154 242,174' fill='#16243d' stroke='#22c55e' stroke-width='1.3'/>"
          "<polygon points='284,102 304,112 304,162 284,154' fill='#0e182b' stroke='#16a34a' stroke-width='1.2'/>"
          "<rect x='250' y='114' width='24' height='7' rx='2' fill='#070d1a' stroke='#34d399' stroke-width='0.9'/>"
          "<rect x='253' y='116' width='18' height='3' fill='#4ade80'/>"
          "<circle cx='294' cy='136' r='3.5' fill='#38bdf8'/>"
          "<path id='pPv' d='M 148,78 L 164,92 L 164,105' fill='none' stroke='#f59e0b' stroke-width='2.2' stroke-dasharray='4 4'/>"
          "<path id='pGrid' d='M 54,125 L 106,150 L 152,124' fill='none' stroke='#38bdf8' stroke-width='2.2' stroke-dasharray='4 4'/>"
          "<path id='pBat' d='M 176,124 L 222,146 L 242,138' fill='none' stroke='#22c55e' stroke-width='2.4' stroke-dasharray='4 4'/>"
          "<path id='pLoad' d='M 214,134 L 288,168' fill='none' stroke='#fb923c' stroke-width='2' stroke-dasharray='4 4'/>"
          "<circle r='3.6' fill='#fbbf24' opacity='" + String(pvFlow ? "1" : "0.15") + "'><animateMotion dur='1.6s' repeatCount='indefinite' keyPoints='" + String(pvFlow ? "0;1" : "0;0") + "' keyTimes='0;1'><mpath href='#pPv'/></animateMotion></circle>"
          "<circle r='3.6' fill='#38bdf8' opacity='" + String(gridFlow != 0 ? "1" : "0.15") + "'><animateMotion dur='1.8s' repeatCount='indefinite' keyPoints='" + String(gridFlow < 0 ? "1;0" : "0;1") + "' keyTimes='0;1'><mpath href='#pGrid'/></animateMotion></circle>"
          "<circle r='3.8' fill='#4ade80' opacity='" + String(batFlow != 0 ? "1" : "0.15") + "'><animateMotion dur='1.7s' repeatCount='indefinite' keyPoints='" + String(batFlow < 0 ? "1;0" : "0;1") + "' keyTimes='0;1'><mpath href='#pBat'/></animateMotion></circle>"
          "<circle r='3.4' fill='#fb923c' opacity='" + String(loadFlow ? "1" : "0.15") + "'><animateMotion dur='1.5s' repeatCount='indefinite' keyPoints='" + String(loadFlow ? "0;1" : "0;0") + "' keyTimes='0;1'><mpath href='#pLoad'/></animateMotion></circle>"
          "</svg>";

  html += "<div class='side-stat'><div class='side-num'>" + loadValTxt + "</div><div class='side-sub'>TẢI</div></div>"
          "</div>"
          "<div class='bat-bot'><div class='bat-pct'>" + String(st.soc) + "%</div><div class='bat-sub'>" + batStateShort + "</div></div>"
          "<div class='mini-tags'>"
          "<span class='mtag'>" + String(st.rs485Connected ? "RS485 OK" : "RS485 CHỜ") + "</span>"
          "<span class='mtag'>CAN " + String(CAN_BAUD_KBPS) + "K: " + String(st.canTxOk ? "OK" : "ERR") + "</span>"
          "<span class='mtag'>Inv: " + String(st.invTempC, 1) + "°C</span>"
          "<span class='mtag'>Xả lịch: " + activeDisTxt + "</span>"
          "</div></div>";

  html += "<div id='sec-stat' class='two-col'>"
          "<div class='card2'><div class='c2-head'><span class='dot-y'></span>Mặt trời hôm nay</div>"
          "<div class='c2-big'>" + String(st.pvKwhToday, 1) + " <small>kWh</small></div>"
          "<svg viewBox='0 0 140 36' style='width:100%;height:36px;display:block;margin:8px 0'>"
          "<polyline fill='none' stroke='#f59e0b' stroke-width='2.2' points='2,32 28,28 54,22 78,15 102,18 122,7 138,14'/>"
          "</svg>"
          "<div class='c2-foot'>Công suất: " + pvTopTxt + "</div></div>"

          "<div class='card2'><div class='c2-head'><span class='dot-g'></span>Pin (8S 280Ah)</div>"
          "<div class='c2-big'>" + batPwrTxt + "</div>"
          "<div class='bseg-row'>" + batBars + "</div>"
          "<div class='c2-foot'>" + String(st.soc) + "% · " + String(st.batV, 1) + " V · " + String(std::fabs(st.batA), 1) + " A " +
          String(st.batW > 5.0f ? "sạc" : (st.batW < -5.0f ? "xả" : "chờ")) + "</div></div></div>";

  html += "<div class='en-panel'><div class='en-top'><div>"
          "<div style='font-size:18px;font-weight:800;color:#fff'>Năng lượng hôm nay</div>"
          "<div class='en-badge'>" + String(st.remainCapWh / 1000.0f, 1) + " kWh còn · " + String(st.packTempC, 1) + "°C</div>"
          "</div><div style='text-align:right;font-size:12px;color:#94a3b8'><b>" + batStatePill + "</b><br>Lệch " + String(st.cellDeltaMv, 0) + " mV</div></div>"
          "<div class='en-grid'>"
          "<div class='en-tile'><div class='en-t-lbl'>☀ Mặt trời</div><div class='en-t-val'>" + String(st.pvKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>🔋 Sạc pin</div><div class='en-t-val'>" + String(st.batChgKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>🔋 Xả pin</div><div class='en-t-val'>" + String(st.batDisKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>⬇ Mua lưới</div><div class='en-t-val'>" + String(st.gridBuyKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>⬆ Bán lưới</div><div class='en-t-val'>" + String(st.gridSellKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>🏠 Tải dùng</div><div class='en-t-val'>" + String(st.loadKwhToday, 1) + " <small>kWh</small></div></div>"
          "</div>"
          "<div class='money-grid'>"
          "<div class='m-item'><span>Ước tính tiết kiệm (PV+Bán)</span><b style='color:#4ade80'>" + String(estSavedVnd, 0) + " đ</b></div>"
          "<div class='m-item'><span>Ước tính mua lưới</span><b style='color:#f87171'>" + String(estGridVnd, 0) + " đ</b></div>"
          "</div></div>";

  html += "<div id='sec-info' class='bms-card'><div style='display:flex;justify-content:space-between;align-items:center'>"
          "<b>Chi tiết 8 Cell JK-BMS</b><span class='lbl'>" + String(st.bmsConnected ? "UART OK" : (st.useCanData && st.canRxSeen ? "CAN OK" : "Chờ UART")) + "</span></div>"
          "<div class='cells'>" + cells + "</div></div>";

  html += "<div class='box'><div class='lbl'>Chẩn đoán RS485, CAN (" + String(CAN_BAUD_KBPS) + "kbps) & Quét xoắn (" + String(probeHex) + ")</div>"
          "<div class='diag-box'>" + rs485Line + "</div>"
          "<div class='can-pill'>" + canBadgeTxt + "</div>"
          "<div class='raw-box'><b>Kết quả quét CAN:</b><br>" + st.canScanLog + "</div>"
          "<div class='raw-box'><b>Test khung TX/RX thô:</b><br>" + st.rawProbeHex + "</div>"
          "<div class='raw-box'><b>Raw " + String(probeHex) + " (R0..R15):</b><br>" + rawList + "</div>"
          "<div class='raw-box'><b>Kết quả dò thanh ghi:</b><br>" + st.scanHits + "</div>"
          "<form method='POST' action='/scan-regs' style='margin:0'>"
          "<div class='row' style='margin-top:8px'><span>Địa chỉ dò (Hex)</span><input type='text' name='scan_base' value='" + String(probeHex) + "'></div>"
          "<div class='row'><span>Số thanh ghi (8..64)</span><input type='number' min='8' max='64' step='8' name='scan_cnt' value='" + String(st.probeCount) + "'></div>"
          "<button class='act scan' type='submit'>Quét xoắn CAN & Dò thanh ghi</button></form>"
          "<div class='sub' style='margin-top:7px'>" + bmsInfo + "</div>"
          "<div class='sub'>" + netInfo + "</div>"
          "<a class='btn sec' href='/wifi'>Cài lại Wi-Fi nhà (khi đổi Wi-Fi)</a></div>";

  html += "<form class='box' action='/save' method='POST'><b>Thiết lập Sạc Senergy 4kW, CAN, Ánh xạ & 2 lịch xả</b>"
          "<div class='sub'>Công suất xả đang áp dụng theo giờ: <b>" + String(activeDisW) + " W (" + activeDisTxt + ")</b></div>"
          "<span class='sec-title'>Nguồn CAN & Đảo chiều</span>"
          "<div class='row'><span>Lấy dữ liệu pin/SOC từ CAN</span><input type='checkbox' name='use_can' value='1' " + String(st.useCanData ? "checked" : "") + "></div>"
          "<div class='row'><span>Đảo chiều dòng sạc/xả</span><input type='checkbox' name='inv_sign' value='1' " + String(st.invertBatSign ? "checked" : "") + "></div>"
          "<div class='row'><span>Đảo ngược SOC (100 - SOC)</span><input type='checkbox' name='inv_soc' value='1' " + String(st.invertSoc ? "checked" : "") + "></div>"
          "<span class='sec-title'>Ánh xạ thanh ghi 0x1300 (R0..R15, -1 = không ép)</span>"
          "<div class='row'><span>Chỉ số PV (0..15) & Hệ số</span><div><input type='number' min='0' max='15' name='pv_idx' value='" + String(st.pvRegIdx) + "' style='width:54px'> <input type='number' min='0.01' max='10' step='0.01' name='pv_scl' value='" + String(st.pvScale, 2) + "' style='width:64px'></div></div>"
          "<div class='row'><span>Chỉ số Lưới (-1..15) & Hệ số</span><div><input type='number' min='-1' max='15' name='grd_idx' value='" + String(st.gridRegIdx) + "' style='width:54px'> <input type='number' min='0.01' max='10' step='0.01' name='grd_scl' value='" + String(st.gridScale, 2) + "' style='width:64px'></div></div>"
          "<div class='row'><span>Chỉ số Tải (-1..15) & Hệ số</span><div><input type='number' min='-1' max='15' name='lod_idx' value='" + String(st.loadRegIdx) + "' style='width:54px'> <input type='number' min='0.01' max='10' step='0.01' name='lod_scl' value='" + String(st.loadScale, 2) + "' style='width:64px'></div></div>"
          "<span class='sec-title'>Áp sạc, Ah sạc & CS sạc hòa lưới</span>"
          "<div class='row'><span>Áp sạc (24.0 - 30.0 V)</span><input type='number' min='24.0' max='30.0' step='0.1' name='chg_v' value='" + String(st.chargeVoltV, 1) + "'></div>"
          "<div class='row'><span>Ah sạc (10 - 100 Ah)</span><input type='number' min='10' max='100' step='1' name='chg_ah' value='" + String(st.chargeAh) + "'></div>"
          "<div class='row'><span>CS sạc hòa lưới (0 - 4000 W)</span><input type='number' min='0' max='4000' step='50' name='grid_chg_w' value='" + String(st.gridChargeMaxW) + "'></div>";

  html += "<span class='sec-title'>Lịch xả 1 (Ưu tiên mặt trời ban ngày)</span>"
          "<div class='row'><span>Bật lịch xả 1</span><input type='checkbox' name='d1_en' value='1' " + String(st.dis1Enabled ? "checked" : "") + "></div>"
          "<div class='row'><span>Giờ xả 1 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d1_s' value='" + String(st.dis1StartHour) + "' style='width:54px'> <input type='number' min='0' max='23' name='d1_e' value='" + String(st.dis1EndHour) + "' style='width:54px'></div></div>"
          "<div class='row'><span>Công suất xả 1 (W)</span><input type='number' min='0' max='4000' name='d1_w' value='" + String(st.dis1PowerW) + "'></div>";

  html += "<span class='sec-title'>Lịch xả 2 (Xả lưu trữ / hòa lưới)</span>"
          "<div class='row'><span>Bật lịch xả 2</span><input type='checkbox' name='d2_en' value='1' " + String(st.dis2Enabled ? "checked" : "") + "></div>"
          "<div class='row'><span>Giờ xả 2 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d2_s' value='" + String(st.dis2StartHour) + "' style='width:54px'> <input type='number' min='0' max='23' name='d2_e' value='" + String(st.dis2EndHour) + "' style='width:54px'></div></div>"
          "<div class='row'><span>Công suất xả 2 (W)</span><input type='number' min='0' max='4000' name='d2_w' value='" + String(st.dis2PowerW) + "'></div>";

  html += "<span class='sec-title'>Ngưỡng, giới hạn & đơn giá</span>"
          "<div class='row'><span>Đơn giá điện (đ/kWh)</span><input type='number' min='500' max='10000' step='50' name='kwh_vnd' value='" + String(st.kwhPriceVnd, 0) + "'></div>"
          "<div class='row'><span>CS đẩy lưới (W)</span><input type='number' min='0' max='4000' name='exp_w' value='" + String(st.gridExportLimitW) + "'></div>"
          "<div class='row'><span>CS xả tối đa (W)</span><input type='number' min='0' max='4000' name='dis_max_w' value='" + String(st.invDischargeMaxW) + "'></div>"
          "<div class='row'><span>Điện áp dừng xả (V)</span><input type='number' step='0.1' name='dis_cut_v' value='" + String(st.invDischargeCutV, 1) + "'></div>"
          "<div class='row'><span>Dòng sạc BMS (A)</span><input type='number' step='1' name='bms_ca' value='" + String(st.bmsMaxChargeA, 0) + "'></div>"
          "<div class='row'><span>Dòng xả BMS (A)</span><input type='number' step='1' name='bms_da' value='" + String(st.bmsMaxDischargeA, 0) + "'></div>"
          "<button class='act' type='submit'>Lưu & Gửi xuống thiết bị</button></form>";

  html += "<form class='box' method='POST' action='/update' enctype='multipart/form-data'><b>Cập nhật OTA (.bin) qua trình duyệt</b>"
          "<input type='file' name='update' accept='.bin' required style='width:100%;margin-top:6px'>"
          "<button class='act' type='submit'>Nạp OTA</button></form>"
          "<nav class='bnav'><a class='actv' href='#sec-3d'>🏠 Tổng quan</a><a href='#sec-stat'>📊 Thống kê</a><a href='#sec-info'>ℹ Thông tin</a></nav>"
          "<script>window.__otaPaused=false;(function(){var f=document.querySelector(\"form[action='/update']\");if(f){var inp=f.querySelector(\"input[type='file']\");if(inp)inp.addEventListener('change',function(){window.__otaPaused=true;});f.addEventListener('submit',function(){window.__otaPaused=true;});}})();function tickPhoneClock(){var el=document.getElementById('phoneClock');if(!el)return;var d=new Date();var hh=String(d.getHours()).padStart(2,'0');var mm=String(d.getMinutes()).padStart(2,'0');var ss=String(d.getSeconds()).padStart(2,'0');el.textContent='● '+hh+':'+mm+':'+ss;}tickPhoneClock();setInterval(tickPhoneClock,1000);setInterval(function(){if(window.__otaPaused)return;if(document.activeElement&&['INPUT','SELECT','TEXTAREA'].includes(document.activeElement.tagName))return;fetch('/',{cache:'no-store'}).then(function(r){return r.text();}).then(function(t){if(window.__otaPaused)return;var d=new DOMParser().parseFromString(t,'text/html');['.hero3d','.two-col','.en-panel','.bms-card'].forEach(function(s){var a=document.querySelector(s);var b=d.querySelector(s);if(a&&b)a.innerHTML=b.innerHTML;});var x1=document.querySelectorAll('.box')[0];var x2=d.querySelectorAll('.box')[0];if(x1&&x2)x1.innerHTML=x2.innerHTML;tickPhoneClock();}).catch(function(){});},3000);</script>"
          "</body></html>";

  server.send(200, "text/html; charset=utf-8", html);
}

String renderWifiPage() {
  String h = "<!doctype html><html lang='vi'><head><meta charset='utf-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1'><title>Cài đặt Wi-Fi</title>";
  h += "<style>body{font-family:sans-serif;background:#070d1a;color:#f1f5f9;margin:0;padding:12px}";
  h += ".box{background:#0f192e;border:1px solid #24365c;border-radius:12px;padding:12px}";
  h += "label{display:block;font-size:13px;color:#94a3b8;margin-top:10px}";
  h += "input{width:100%;box-sizing:border-box;padding:8px;margin-top:4px;border-radius:8px;border:1px solid #3b4d70;background:#070d1a;color:#fff}";
  h += "button,a{display:block;text-align:center;text-decoration:none;padding:9px 12px;border-radius:8px;border:0;background:#0284c7;color:#fff;font-weight:700;width:100%;box-sizing:border-box;margin-top:12px}";
  h += "a{background:#334155}</style></head><body><h3>Cài lại Wi-Fi nhà cho ESP32</h3>";
  h += "<form class='box' method='POST' action='/wifi-save'>";
  h += "<div style='font-size:13px;color:#38bdf8'>Wi-Fi nội bộ dự phòng: ESP32_SolarBMS (192.168.4.1)</div>";
  h += "<label>Tên Wi-Fi mới (SSID)</label><input type='text' name='ssid' value='" + st.wifiSsid + "' required>";
  h += "<label>Mật khẩu Wi-Fi mới</label><input type='text' name='pass' value='" + st.wifiPass + "'>";
  h += "<button type='submit'>Lưu Wi-Fi & Khởi động lại</button>";
  h += "<a href='/'>Quay lại trang giám sát</a></form></body></html>";
  return h;
}

void setupWeb() {
  server.on("/ping", HTTP_GET, []() {
    server.send(200, "text/plain; charset=utf-8", "OK - ESP32 WebServer đang chạy!");
  });

  server.on("/", HTTP_GET, []() {
    sendMainPageStream();
  });

  server.on("/sync-ntp", HTTP_POST, []() {
    triggerNtpSync(millis(), true);
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/scan-can", HTTP_POST, []() {
    scanCanBusTwist(0x350, st.probeCount);
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/scan-regs", HTTP_POST, []() {
    uint16_t base = st.probeRegBase;
    int cnt = st.probeCount;
    if (server.hasArg("scan_base")) {
      String sb = server.arg("scan_base");
      sb.trim();
      long parsed = strtol(sb.c_str(), nullptr, 0);
      if (parsed >= 0 && parsed <= 0xFFFF) {
        base = (uint16_t)parsed;
        st.probeRegBase = base;
      }
    }
    if (server.hasArg("scan_cnt")) {
      cnt = clampI(server.arg("scan_cnt").toInt(), 8, 64);
      st.probeCount = cnt;
    }
    saveChargeSettingsToFlash();
    scanRegisterRange(base, cnt);
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/toggle-can", HTTP_POST, []() {
    st.useCanData = !st.useCanData;
    syncFallbackPowersFromBms();
    updateBatteryCapacityCalc();
    saveChargeSettingsToFlash();
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/toggle-inv", HTTP_POST, []() {
    st.invertBatSign = !st.invertBatSign;
    st.batA = -st.batA;
    st.batW = -st.batW;
    syncFallbackPowersFromBms();
    saveChargeSettingsToFlash();
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/toggle-soc", HTTP_POST, []() {
    st.invertSoc = !st.invertSoc;
    st.soc = clampI(100 - st.soc, 0, 100);
    updateBatteryCapacityCalc();
    saveChargeSettingsToFlash();
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/save", HTTP_POST, []() {
    if (server.hasArg("chg_v"))      st.chargeVoltV    = server.arg("chg_v").toFloat();
    if (server.hasArg("chg_ah"))     st.chargeAh       = server.arg("chg_ah").toInt();
    if (server.hasArg("grid_chg_w")) st.gridChargeMaxW = server.arg("grid_chg_w").toInt();
    if (server.hasArg("kwh_vnd"))    st.kwhPriceVnd    = clampF(server.arg("kwh_vnd").toFloat(), 500.0f, 10000.0f);
    st.useCanData    = server.hasArg("use_can");
    st.invertBatSign = server.hasArg("inv_sign");
    st.invertSoc     = server.hasArg("inv_soc");

    if (server.hasArg("pv_idx"))  st.pvRegIdx   = clampI(server.arg("pv_idx").toInt(), 0, 15);
    if (server.hasArg("pv_scl"))  st.pvScale    = clampF(server.arg("pv_scl").toFloat(), 0.01f, 10.0f);
    if (server.hasArg("grd_idx")) st.gridRegIdx = clampI(server.arg("grd_idx").toInt(), -1, 15);
    if (server.hasArg("grd_scl")) st.gridScale  = clampF(server.arg("grd_scl").toFloat(), 0.01f, 10.0f);
    if (server.hasArg("lod_idx")) st.loadRegIdx = clampI(server.arg("lod_idx").toInt(), -1, 15);
    if (server.hasArg("lod_scl")) st.loadScale  = clampF(server.arg("lod_scl").toFloat(), 0.01f, 10.0f);

    st.dis1Enabled = server.hasArg("d1_en");
    if (server.hasArg("d1_s")) st.dis1StartHour = server.arg("d1_s").toInt();
    if (server.hasArg("d1_e")) st.dis1EndHour   = server.arg("d1_e").toInt();
    if (server.hasArg("d1_w")) st.dis1PowerW    = server.arg("d1_w").toInt();

    st.dis2Enabled = server.hasArg("d2_en");
    if (server.hasArg("d2_s")) st.dis2StartHour = server.arg("d2_s").toInt();
    if (server.hasArg("d2_e")) st.dis2EndHour   = server.arg("d2_e").toInt();
    if (server.hasArg("d2_w")) st.dis2PowerW    = server.arg("d2_w").toInt();

    if (server.hasArg("dis_max_w")) st.invDischargeMaxW = server.arg("dis_max_w").toInt();
    if (server.hasArg("dis_cut_v")) st.invDischargeCutV = server.arg("dis_cut_v").toFloat();
    if (server.hasArg("exp_w"))     st.gridExportLimitW = server.arg("exp_w").toInt();
    if (server.hasArg("bms_ca"))    st.bmsMaxChargeA    = server.arg("bms_ca").toFloat();
    if (server.hasArg("bms_da"))    st.bmsMaxDischargeA = server.arg("bms_da").toFloat();

    saveChargeSettingsToFlash();
    saveEnergyStatsToFlash();
    applySenergyChargeSettings();
    applySenergyDischargeSchedules();
    applyJKBmsCurrentLimits();

    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/wifi", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", renderWifiPage());
  });

  server.on("/wifi-save", HTTP_POST, []() {
    String newSsid = server.arg("ssid");
    String newPass = server.arg("pass");
    newSsid.trim();
    if (newSsid.length() > 0) {
      saveWifiToFlash(newSsid, newPass);
      server.send(200, "text/html; charset=utf-8",
        "<h3>Đã lưu Wi-Fi mới! ESP32 đang khởi động lại...</h3><p>Hãy đợi 10-15 giây rồi kiểm tra kết nối.</p>");
      delay(1000);
      ESP.restart();
    } else {
      server.send(400, "text/plain; charset=utf-8", "Tên Wi-Fi không được để trống.");
    }
  });

  server.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError() && Update.isFinished();
    otaBusy = false;
    server.send(200, "text/plain; charset=utf-8",
      ok ? "OTA Thành công, đang khởi động lại..." : ("OTA Lỗi: " + String(Update.errorString())));
    if (ok) {
      delay(800);
      ESP.restart();
    }
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      otaBusy = true;
      Update.abort();
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        otaBusy = false;
      }
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.isRunning()) {
        Update.write(up.buf, up.currentSize);
      }
    } else if (up.status == UPLOAD_FILE_END) {
      if (Update.isRunning()) {
        Update.end(true);
      }
      otaBusy = false;
    } else if (up.status == UPLOAD_FILE_ABORTED) {
      Update.abort();
      otaBusy = false;
    }
  });

  server.begin();
}

void setup() {
  Serial.begin(115200);
  loadChargeSettingsFromFlash();
  initWifiWithFallback();
  setupWeb();

  initRs485Uart(RS485_BAUD);
  SerialBMS.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  st.canReady = initCanBus();
  if (st.canReady) {
    xTaskCreatePinnedToCore(canTaskCode, "CanPylonTask", 4096, nullptr, 3, nullptr, 0);
  }
  st.pendingPushCfg = true;
}

void loop() {
  server.handleClient();

  unsigned long now = millis();
  maintainWifiConnection(now);
  if (otaBusy) {
    delay(1);
    return;
  }

  if (now - lastPoll >= POLL_MS) {
    lastPoll = now;
    pollJKBMS();
    pollSenergy();
    st.staConnected = (WiFi.status() == WL_CONNECTED);
    st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
    triggerNtpSync(now, false);
  }
}
