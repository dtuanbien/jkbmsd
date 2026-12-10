// ==========================================
// 1. CẤU HÌNH WIFI, RS485, BMS & CAN 500KBPS
// ==========================================
#include <cmath>
#include <cstdlib>
#include <cstdio>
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

const unsigned long POLL_MS = 2500;
const unsigned long CAN_MS  = 500;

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

// Dưới 1000W hiển thị W; từ 1000W trở lên nhảy sang kW
String formatPowerKwOrW(float watts) {
  float absW = std::fabs(watts);
  char buf[16];
  if (absW < 1000.0f) {
    snprintf(buf, sizeof(buf), "%.0f W", absW);
    return String(buf);
  }
  snprintf(buf, sizeof(buf), "%.1f kW", absW / 1000.0f);
  return String(buf);
}

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC, SẠC & 2 LỊCH XẢ (8S 280AH)
// ==========================================
struct SystemState {
  float pvW = 0.0f;
  float pvKwhToday = 0.0f;

  float gridW = 0.0f;
  float gridV = 230.0f;
  float gridA = 0.0f;
  float gridHz = 50.0f;
  float gridBuyKwhToday = 0.0f;
  float gridSellKwhToday = 0.0f;

  float loadW = 0.0f;
  float loadA = 0.0f;
  float loadKwhToday = 0.0f;
  float backupLoadW = 0.0f;

  float invTempC = 35.0f;
  bool  acChargeEnabled = false;

  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;
  float batChgKwhToday = 0.0f;
  float batDisKwhToday = 0.0f;
  bool  invertBatSign = false;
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

  bool  dis2Enabled = false;
  int   dis2StartHour = 18;
  int   dis2EndHour = 23;
  int   dis2PowerW = 1500;

  int   invDischargeMaxW = 2000;
  float invDischargeCutV = 25.2f;
  int   gridExportLimitW = 0;

  float bmsMaxChargeA = 100.0f;
  float bmsMaxDischargeA = 100.0f;

  // Block 0x1300 (R0..R15) và dải 0x2000..0x2010
  uint16_t raw1300[16] = {0};
  bool     has1300 = false;

  uint16_t reg2000 = 0;
  uint16_t reg2002 = 0;
  uint16_t reg2006 = 0;
  uint16_t reg2008 = 0;
  uint16_t reg200A = 0;
  uint16_t reg200C = 0;
  uint16_t reg200E = 0;
  uint16_t reg2010 = 0;
  bool     has2000 = false;

  uint16_t probeRegBase = 0x1300;
  uint32_t rs485TxCount = 0;
  uint32_t rs485OkCount = 0;

  String wifiSsid = "";
  String wifiPass = "";
  bool   staConnected = false;
  String activeIp = "";
  bool   bmsConnected = false;
  bool   rs485Connected = false;
  bool   canReady = false;
  bool   canTxOk = false;
  String canStateLabel = "CHƯA KHỞI TẠO";
  String canLastErr = "NONE";
  String canTwaiState = "UNKNOWN";
  uint32_t canTxCount = 0;
  uint32_t canErrCount = 0;
  uint32_t canTxErrCnt = 0;
  uint32_t canRxErrCnt = 0;

  uint32_t activeRs485Baud = RS485_BAUD;
  uint8_t  activeRs485Id   = SENERGY_ID;
  uint8_t  activeRs485Fc   = 0x03;
  uint16_t activeRs485Base = 0x1300;
  int      lastRxBytes     = 0;
  String   rs485Diag       = "Đang đọc 0x1300 & 0x2000";
  bool     pendingPushCfg  = false;
};

SystemState st;
volatile bool otaBusy = false;
unsigned long lastPoll = 0;
unsigned long lastEnergyTick = 0;
unsigned long lastWifiRetry = 0;

const char* twaiStateToStr(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default:                    return "UNKNOWN";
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
  if (st.bmsConnected && st.batV > 1.0f) {
    st.batW = st.batV * st.batA;
    if (!st.rs485Connected && st.batA < -0.1f) {
      st.loadW = std::fabs(st.batW);
    }
  }
}

int getActiveDischargePowerW() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) {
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
// 5. GIAO TIẾP CAN (TWAI) CHUẨN PYLON 500KBPS - CHẠY CORE 0
// ==========================================
bool installTwaiWithBaud(int baudKbps) {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_cfg.tx_queue_len = 32;
  g_cfg.rx_queue_len = 32;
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
  st.canStateLabel = "ĐANG CHẠY";
  st.canTwaiState = "RUNNING";
  st.canLastErr = "OK";
  return true;
}

bool initCanBus() {
  return installTwaiWithBaud(CAN_BAUD_KBPS);
}

bool ensureCanRunning() {
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) {
    st.canLastErr = "GET_STATUS_FAIL";
    return false;
  }

  st.canTxErrCnt = info.tx_error_counter;
  st.canRxErrCnt = info.rx_error_counter;
  st.canTwaiState = twaiStateToStr(info.state);

  if (info.state == TWAI_STATE_BUS_OFF) {
    st.canErrCount++;
    st.canStateLabel = "BUS-OFF (ĐANG HỒI PHỤC)";
    esp_err_t recErr = twai_initiate_recovery();
    if (recErr != ESP_OK) {
      st.canLastErr = "REC:" + String(esp_err_to_name(recErr));
    }
    return false;
  }

  if (info.state == TWAI_STATE_RECOVERING) {
    st.canStateLabel = "ĐANG HỒI PHỤC BUS";
    st.canLastErr = "RECOVERING";
    return false;
  }

  if (info.state == TWAI_STATE_STOPPED) {
    esp_err_t stErr = twai_start();
    if (stErr != ESP_OK) {
      st.canStateLabel = "LỖI START";
      st.canLastErr = "START:" + String(esp_err_to_name(stErr));
      return false;
    }
    if (twai_get_status_info(&info) == ESP_OK) {
      st.canTwaiState = twaiStateToStr(info.state);
    }
  }

  return (info.state == TWAI_STATE_RUNNING);
}

void sendCanFrames() {
  if (!st.canReady) {
    st.canTxOk = false;
    st.canStateLabel = "LỖI KHỞI TẠO";
    return;
  }

  if (!ensureCanRunning()) {
    st.canTxOk = false;
    return;
  }

  float targetChgV = (st.chargeVoltV > 20.0f) ? st.chargeVoltV : st.bmsPackOvpV;
  float rawChgA    = st.bmsConnected ? minF((float)st.chargeAh, st.bmsReadChgMaxA) : (float)st.chargeAh;
  float rawDisA    = st.bmsConnected ? minF(st.bmsMaxDischargeA, st.bmsReadDisMaxA) : st.bmsMaxDischargeA;

  float safeChgA = clampF(rawChgA, 5.0f, 200.0f);
  float safeDisA = clampF(rawDisA, 5.0f, 200.0f);

  uint16_t chgV10 = (uint16_t)std::lround(clampF(targetChgV, 24.0f, 30.0f) * 10.0f);
  int16_t  chgA10 = (int16_t)std::lround(safeChgA * 10.0f);
  int16_t  disA10 = (int16_t)std::lround(safeDisA * 10.0f);

  twai_message_t m351 = {};
  m351.identifier = 0x351;
  m351.data_length_code = 6;
  m351.data[0] = chgV10 & 0xFF;
  m351.data[1] = (chgV10 >> 8) & 0xFF;
  m351.data[2] = chgA10 & 0xFF;
  m351.data[3] = (chgA10 >> 8) & 0xFF;
  m351.data[4] = disA10 & 0xFF;
  m351.data[5] = (disA10 >> 8) & 0xFF;

  uint16_t socVal = (uint16_t)clampI(st.soc, 1, 100);
  uint16_t sohVal = 100;
  twai_message_t m355 = {};
  m355.identifier = 0x355;
  m355.data_length_code = 4;
  m355.data[0] = socVal & 0xFF;
  m355.data[1] = (socVal >> 8) & 0xFF;
  m355.data[2] = sohVal & 0xFF;
  m355.data[3] = (sohVal >> 8) & 0xFF;

  float useV = (st.batV > 10.0f) ? st.batV : 25.6f;
  int16_t v100 = (int16_t)std::lround(useV * 100.0f);
  int16_t a10  = (int16_t)std::
