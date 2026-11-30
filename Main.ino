// ==========================================
// 1. CẤU HÌNH BLYNK, WIFI & CAN
// ==========================================
#define BLYNK_TEMPLATE_ID   "TMPLxxxxxx"
#define BLYNK_TEMPLATE_NAME "SolarBMSMonitor"
#define BLYNK_AUTH_TOKEN    "YApwHwb_atq5PAiQzC-0qHsb74EPLW6e"

#define BLYNK_PRINT Serial
#include <algorithm>
#include <cmath>
#include <WiFi.h>
#include <Preferences.h>
#include <BlynkSimpleEsp32.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include "driver/twai.h"

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const char* TARGET_BMS_MAC = "c8:47:8c:10:79:7a";

const unsigned long POLL_MS  = 3000;
const unsigned long BLYNK_MS = 3000;
const unsigned long CAN_MS   = 1000;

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

// Module CAN 3.3V (SN65HVD230): 3.3V->3V3, GND->GND, TX->GPIO5, RX->GPIO4
#define CAN_TX_PIN    GPIO_NUM_5
#define CAN_RX_PIN    GPIO_NUM_4
#define CAN_BAUD_KBPS 500   // Đổi thành 250 nếu Senergy của bạn dùng 250kbps

// Thanh ghi Modbus Senergy 4kW cho Áp sạc & Ah sạc
#define REG_CHARGE_VOLT_X10 0x0105 // Ví dụ: 28.0V -> ghi 280 (đơn vị 0.1V)
#define REG_CHARGE_AH       0x0106 // Ví dụ: 70Ah -> ghi 70 (đơn vị 1Ah)

HardwareSerial Serial485(1);
HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC, SẠC & 2 LỊCH XẢ (8S 280AH)
// ==========================================
struct SystemState {
  float pvW = 0.0f;
  float gridW = 0.0f;
  float loadW = 0.0f;
  float backupLoadW = 0.0f;
  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;        // Dương (+) là đang sạc, Âm (-) là đang xả
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  float cellDeltaMv = 0.0f;
  float packTempC = 35.0f;

  // Thông số cài đặt đọc được trực tiếp từ JK-BMS
  float bmsPackOvpV    = 28.8f; // Áp cắt sạc tổng đọc từ BMS (mã 0x8E)
  float bmsPackUvpV    = 24.0f; // Áp cắt xả tổng đọc từ BMS (mã 0x8F)
  float bmsCellOvpV    = 3.60f; // Áp bảo vệ cell cao đọc từ BMS (mã 0x90)
  float bmsReadChgMaxA = 100.0f; // Giới hạn dòng sạc đọc từ BMS (mã 0x97)
  float bmsReadDisMaxA = 100.0f; // Giới hạn dòng xả đọc từ BMS (mã 0x99)
  bool  bmsMosChgOn    = true;   // Trạng thái công tắc MOSFET sạc (mã 0x8B)
  bool  bmsMosDisOn    = true;   // Trạng thái công tắc MOSFET xả (mã 0x8B)

  float batNominalAh = 280.0f;
  float totalCapWh   = 7168.0f;
  float remainCapWh  = 0.0f;
  float remainCapAh  = 0.0f;

  // Cấu hình sạc Senergy 4kW (Áp sạc V & Ah sạc 10-100, mặc định 70)
  float chargeVoltV = 28.0f;
  int   chargeAh    = 70;

  // 2 lịch xả độc lập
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
  bool   canReady = false;
  bool   canTxOk = false;
};

SystemState st;
unsigned long lastPoll  = 0;
unsigned long lastBlynk = 0;
unsigned long lastCan   = 0;

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh  = st.batNominalAh * refV;
  float ratio    = (float)std::max(0, std::min(100, st.soc)) / 100.0f;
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
    startH = std::max(0, std::min(23, startH));
    endH   = std::max(0, std::min(23, endH));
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
// 4. PHÂN TÍCH GÓI DỮ LIỆU JK-BMS (ĐO & CÀI ĐẶT SẠC)
// ==========================================
void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;

  float mn = 99.0f, mx = 0.0f;
  bool foundCell = false;

  for (size_t i = 0; i + 3 < len; i++) {
    uint8_t tag = buf[i];
    if (tag == 0x79) {
      uint8_t byteLen = buf[i + 1];
      int nCells = std::min(8, (int)(byteLen / 3));
      if (nCells > 0 && (i + 2 + nCells * 3) <= len) {
        for (int c = 0; c < nCells; c++) {
          size_t pos = i + 2 + c * 3;
          float v = (((uint16_t)buf[pos + 1] << 8) | buf[pos + 2]) / 1000.0f;
          if (v > 0.5f && v < 5.0f) {
            st.cellV[c] = v;
            foundCell = true;
            if (v < mn) mn = v;
            if (v > mx) mx = v;
          }
        }
        i += (1 + byteLen);
      }
    } else if (tag == 0x80 && (i + 2) < len) {
      int16_t rawT = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      if (rawT > -40 && rawT < 150) st.packTempC = (float)rawT;
    } else if (tag == 0x83 && (i + 2) < len) {
      // Điện áp tổng thực tế của JK-BMS (đơn vị 0.01V)
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 10.0f && v < 120.0f) st.batV = v;
    } else if (tag == 0x84 && (i + 2) < len) {
      // Dòng sạc/xả thực tế của JK-BMS (JK chuẩn: bit15=1 là sạc, bit15=0 là xả; hoặc bù 2)
      uint16_t rawU = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      float curA = 0.0f;
      if (rawU & 0x8000) {
        curA = (float)(rawU & 0x7FFF) * 0.01f;   // Đang SẠC (+A)
      } else {
        curA = -(float)(rawU & 0x7FFF) * 0.01f;  // Đang XẢ (-A)
      }
      if (std::fabs(curA) <= 300.0f) st.batA = curA;
    } else if (tag == 0x85 && (i + 1) < len) {
      uint8_t s = buf[i + 1];
      if (s <= 100) st.soc = (int)s;
    } else if (tag == 0x8B && (i + 2) < len) {
      // Trạng thái MOSFET sạc/xả (2 byte)
      uint16_t mos = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      st.bmsMosChgOn = (mos & 0x0001) != 0;
      st.bmsMosDisOn = (mos & 0x0002) != 0;
    } else if (tag == 0x8E && (i + 2) < len) {
      // Áp bảo vệ quá áp tổng (Áp cắt sạc tổng của BMS, 0.01V)
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 15.0f && v < 120.0f) st.bmsPackOvpV = v;
    } else if (tag == 0x8F && (i + 2) < len) {
      // Áp bảo vệ thấp áp tổng (0.01V)
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 10.0f && v < 100.0f) st.bmsPackUvpV = v;
    } else if (tag == 0x90 && (i + 2) < len) {
      // Áp bảo vệ quá áp từng cell (mV -> V)
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) / 1000.0f;
      if (v > 2.5f && v < 4.5f) st.bmsCellOvpV = v;
    } else if (tag == 0x97 && (i + 2) < len) {
      // Giới hạn dòng sạc đang cài trong BMS (A)
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 300) st.bmsReadChgMaxA = (float)a;
    } else if (tag == 0x99 && (i + 2) < len) {
      // Giới hạn dòng xả đang cài trong BMS (A)
      uint16_t a = ((uint16_t)buf[i + 1] << 8) | buf[i + 2];
      if (a > 0 && a <= 300) st.bmsReadDisMaxA = (float)a;
    }
  }

  if (foundCell && mn < 90.0f && mx > 0.0f && mx >= mn) {
    st.cellMinV = mn;
    st.cellMaxV = mx;
    st.cellDeltaMv = (mx - mn) * 1000.0f;
  }
  if (st.batV > 1.0f) {
    st.batW = st.batV * st.batA;
  }
  updateBatteryCapacityCalc();
}

// ==========================================
// 5. GIAO TIẾP CAN (TWAI) CHO SENERGY
// ==========================================
bool initCanBus() {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_cfg.tx_queue_len = 12;
  g_cfg.rx_queue_len = 12;

  twai_timing_config_t t_cfg;
  if (CAN_BAUD_KBPS == 250) {
    twai_timing_config_t tmp = TWAI_TIMING_CONFIG_250KBITS();
    t_cfg = tmp;
  } else {
    twai_timing_config_t tmp = TWAI_TIMING_CONFIG_500KBITS();
    t_cfg = tmp;
  }

  twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g_cfg, &t_cfg, &f_cfg) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

void sendCanFrames() {
  if (!st.canReady) return;

  // Khung 0x351: Áp sạc (0.1V), Dòng sạc tối đa (0.1A), Dòng xả tối đa (0.1A)
  float targetChgV = st.bmsConnected ? st.bmsPackOvpV : st.chargeVoltV;
  float targetChgA = st.bmsConnected ? std::min((float)st.chargeAh, st.bmsReadChgMaxA) : (float)st.chargeAh;
  float targetDisA = st.bmsConnected ? st.bmsReadDisMaxA : st.bmsMaxDischargeA;

  uint16_t chgV10 = (uint16_t)std::lround(std::max(20.0f, std::min(32.0f, targetChgV)) * 10.0f);
  int16_t  chgA10 = (int16_t)std::lround(std::max(0.0f, std::min(200.0f, targetChgA)) * 10.0f);
  int16_t  disA10 = (int16_t)std::lround(std::max(0.0f, std::min(200.0f, targetDisA)) * 10.0f);

  twai_message_t m351 = {};
  m351.identifier = 0x351;
  m351.data_length_code = 6;
  m351.data[0] = chgV10 & 0xFF;
  m351.data[1] = (chgV10 >> 8) & 0xFF;
  m351.data[2] = chgA10 & 0xFF;
  m351.data[3] = (chgA10 >> 8) & 0xFF;
  m351.data[4] = disA10 & 0xFF;
  m351.data[5] = (disA10 >> 8) & 0xFF;

  // Khung 0x355: SOC (%), SOH (%)
  uint16_t socVal = (uint16_t)std::max(0, std::min(100, st.soc));
  uint16_t sohVal = 100;
  twai_message_t m355 = {};
  m355.identifier = 0x355;
  m355.data_length_code = 4;
  m355.data[0] = socVal & 0xFF;
  m355.data[1] = (socVal >> 8) & 0xFF;
  m355.data[2] = sohVal & 0xFF;
  m355.data[3] = (sohVal >> 8) & 0xFF;

  // Khung 0x356: Điện áp pin (0.01V), Dòng pin (0.1A), Nhiệt độ (0.1°C)
  float useV = (st.batV > 1.0f) ? st.batV : 25.6f;
  int16_t v100 = (int16_t)std::lround(useV * 100.0f);
  int16_t a10  = (int16_t)std::lround(st.batA * 10.0f);
  int16_t t10  = (int16_t)std::lround(st.packTempC * 10.0f);

  twai_message_t m356 = {};
  m356.identifier = 0x356;
  m356.data_length_code = 6;
  m356.data[0] = v100 & 0xFF;
  m356.data[1] = (v100 >> 8) & 0xFF;
  m356.data[2] = a10 & 0xFF;
  m356.data[3] = (a10 >> 8) & 0xFF;
  m356.data[4] = t10 & 0xFF;
  m356.data[5] = (t10 >> 8) & 0xFF;

  esp_err_t e1 = twai_transmit(&m351, pdMS_TO_TICKS(30));
  esp_err_t e2 = twai_transmit(&m355, pdMS_TO_TICKS(30));
  esp_err_t e3 = twai_transmit(&m356, pdMS_TO_TICKS(30));

  st.canTxOk = (e1 == ESP_OK && e2 == ESP_OK && e3 == ESP_OK);
  if (!st.canTxOk) {
    twai_status_info_t info;
    if (twai_get_status_info(&info) == ESP_OK && info.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
    }
  }

  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    st.canTxOk = true;
  }
}

// ==========================================
// 6. MODBUS RTU CHO SENERGY 4KW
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

bool readRegs(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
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

  size_t need = 5 + count * 2;
  uint8_t resp[160];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < need && (millis() - t0) < 600) {
    if (Serial485.available()) resp[idx++] = Serial485.read();
  }
  if (idx < need || resp[0] != id || resp[1] != 0x03) return false;
  uint16_t rCrc = ((uint16_t)resp[need - 1] << 8) | resp[need - 2];
  if (modbusCRC(resp, need - 2) != rCrc) return false;

  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
  }
  return true;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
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

  uint8_t resp[8];
  size_t idx = 0;
  unsigned long t0 = millis();
  while (idx < 8 && (millis() - t0) < 600) {
    if (Serial485.available()) resp[idx++] = Serial485.read();
  }
  return (idx == 8 && resp[0] == id && resp[1] == 0x06);
}

void loadChargeSettingsFromFlash() {
  prefs.begin("senergy_cfg", true);
  st.chargeVoltV = prefs.getFloat("chg_v", 28.0f);
  int rawAh = (int)prefs.getInt("chg_ah", 70);
  if (rawAh < 10) rawAh = 10;
  if (rawAh > 100) rawAh = 100;
  st.chargeAh = rawAh;
  prefs.end();
}

void saveChargeSettingsToFlash() {
  prefs.begin("senergy_cfg", false);
  prefs.putFloat("chg_v", st.chargeVoltV);
  prefs.putInt("chg_ah", st.chargeAh);
  prefs.end();
}

void applySenergyChargeSettings() {
  st.chargeVoltV = std::max(24.0f, std::min(30.0f, st.chargeVoltV));
  int rawAh = st.chargeAh;
  if (rawAh < 10) rawAh = 10;
  if (rawAh > 100) rawAh = 100;
  st.chargeAh = rawAh;

  uint16_t rawVolt = (uint16_t)std::lround(st.chargeVoltV * 10.0f);
  uint16_t ahVal   = (uint16_t)st.chargeAh;

  writeSingleReg(SENERGY_ID, REG_CHARGE_VOLT_X10, rawVolt);
  delay(80);
  writeSingleReg(SENERGY_ID, REG_CHARGE_AH, ahVal);
}

void applySenergyDischargeSchedules() {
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

  writeSingleReg(SENERGY_ID, REG_DISCHG_MAX_W,   (uint16_t)std::max(0, std::min(4000, st.invDischargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_DISCHG_CUT_X10, (uint16_t)(std::max(18.0f, std::min(28.5f, st.invDischargeCutV)) * 10.0f));
  writeSingleReg(SENERGY_ID, REG_EXPORT_LIMIT_W, (uint16_t)std::max(0, std::min(4000, st.gridExportLimitW)));

  writeSingleReg(SENERGY_ID, REG_DIS1_EN,      st.dis1Enabled ? 1 : 0);
  writeSingleReg(SENERGY_ID, REG_DIS1_START_H, (uint16_t)std::max(0, std::min(23, st.dis1StartHour)));
  writeSingleReg(SENERGY_ID, REG_DIS1_END_H,   (uint16_t)std::max(0, std::min(23, st.dis1EndHour)));
  writeSingleReg(SENERGY_ID, REG_DIS1_PWR_W,   (uint16_t)std::max(0, std::min(4000, st.dis1PowerW)));

  writeSingleReg(SENERGY_ID, REG_DIS2_EN,      st.dis2Enabled ? 1 : 0);
  writeSingleReg(SENERGY_ID, REG_DIS2_START_H, (uint16_t)std::max(0, std::min(23, st.dis2StartHour)));
  writeSingleReg(SENERGY_ID, REG_DIS2_END_H,   (uint16_t)std::max(0, std::min(23, st.dis2EndHour)));
  writeSingleReg(SENERGY_ID, REG_DIS2_PWR_W,   (uint16_t)std::max(0, std::min(4000, st.dis2PowerW)));

  writeSingleReg(SENERGY_ID, REG_CUR_DIS_PWR_W,  (uint16_t)std::max(0, std::min(4000, activeW)));
}

void pollSenergy() {
  uint16_t r[12] = {0};
  if (!readRegs(SENERGY_ID, 0x0000, 10, r)) return;
  st.pvW         = (float)r[0];
  st.gridW       = (float)((int16_t)r[1]);
  st.loadW       = (float)r[2];
  st.backupLoadW = (float)r[3];
  if (!st.bmsConnected) {
    st.batW = (float)((int16_t)r[4]);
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
  uint16_t chgA = (uint16_t)std::max(0.0f, std::min(200.0f, st.bmsMaxChargeA));
  uint16_t disA = (uint16_t)std::max(0.0f, std::min(200.0f, st.bmsMaxDischargeA));

  uint8_t cmdChg[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x03, 0x01,
    (uint8_t)(chgA >> 8), (uint8_t)(chgA & 0xFF),
    0x00, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00
  };
  sendJKFrameWithCrc(cmdChg, 19);
  delay(120);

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
  while (len < sizeof(buf) && (millis() - t0) < 400) {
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
// 8. ĐẨY & NHẬN LỆNH QUA BLYNK
// ==========================================
BLYNK_WRITE(V11) {
  st.gridExportLimitW = std::max(0, std::min(4000, param.asInt()));
  applySenergyDischargeSchedules();
}

BLYNK_WRITE(V13) {
  st.invDischargeMaxW = std::max(0, std::min(4000, param.asInt()));
  applySenergyDischargeSchedules();
}

BLYNK_WRITE(V14) {
  st.bmsMaxChargeA = std::max(0.0f, std::min(200.0f, param.asFloat()));
  applyJKBmsCurrentLimits();
}

BLYNK_WRITE(V15) {
  st.bmsMaxDischargeA = std::max(0.0f, std::min(200.0f, param.asFloat()));
  applyJKBmsCurrentLimits();
}

BLYNK_WRITE(V16) {
  st.dis1PowerW = std::max(0, std::min(4000, param.asInt()));
  applySenergyDischargeSchedules();
}

void pushToBlynk() {
  if (!st.staConnected || !Blynk.connected()) return;
  Blynk.virtualWrite(V0, st.pvW);
  Blynk.virtualWrite(V1, st.gridW);
  Blynk.virtualWrite(V2, st.loadW);
  Blynk.virtualWrite(V3, st.backupLoadW);
  Blynk.virtualWrite(V4, st.batW);
  Blynk.virtualWrite(V5, st.batV);
  Blynk.virtualWrite(V6, st.batA);
  Blynk.virtualWrite(V7, st.soc);
  Blynk.virtualWrite(V8, st.cellDeltaMv);
  Blynk.virtualWrite(V9, st.cellMinV);
  Blynk.virtualWrite(V10, st.cellMaxV);
  Blynk.virtualWrite(V17, st.remainCapWh / 1000.0f);
  Blynk.virtualWrite(V18, st.totalCapWh / 1000.0f);
  Blynk.virtualWrite(V19, st.canTxOk ? 1 : 0);
  Blynk.virtualWrite(V20, st.bmsPackOvpV);
  Blynk.virtualWrite(V21, st.bmsReadChgMaxA);
  Blynk.virtualWrite(V22, st.bmsReadDisMaxA);
}

// ==========================================
// 9. LƯU & ĐỔI WIFI QUA AP DỰ PHÒNG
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
    delay(300);
  }

  if (WiFi.status() == WL_CONNECTED) {
    st.staConnected = true;
    st.activeIp = WiFi.localIP().toString();
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect(5000);
  } else {
    st.staConnected = false;
  }
}

// ==========================================
// 10. WEB GIÁM SÁT, SẠC, 2 LỊCH XẢ, WIFI & OTA
// ==========================================
String renderMainPage() {
  updateBatteryCapacityCalc();
  int activeDisW = getActiveDischargePowerW();

  String cells = "";
  for (int i = 0; i < 8; i++) {
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";
  }
  String netInfo = st.staConnected
    ? ("Đã nối Wi-Fi: " + st.wifiSsid + " (IP: " + st.activeIp + ")")
    : ("Chưa nối Wi-Fi nhà — Đang phát Wi-Fi nội bộ: " + String(AP_SSID) + " (192.168.4.1)");
  String bmsInfo = st.bmsConnected
    ? ("JK-BMS: Đã kết nối UART (MOS Sạc: " + String(st.bmsMosChgOn ? "BẬT" : "TẮT") + " | Xả: " + String(st.bmsMosDisOn ? "BẬT" : "TẮT") + ")")
    : ("JK-BMS: Chờ phản hồi UART (GPIO 16/17 — MAC: " + String(TARGET_BMS_MAC) + ")");
  String canInfo = !st.canReady
    ? "CAN Bus: Lỗi khởi tạo TWAI"
    : (st.canTxOk ? ("CAN Bus: Đang gửi khung (" + String(CAN_BAUD_KBPS) + "kbps, TX=5/RX=4)")
                  : ("CAN Bus: Đang chờ phản hồi/tải bus (" + String(CAN_BAUD_KBPS) + "kbps, TX=5/RX=4)"));

  String batStateTxt = (st.batA > 0.1f)
    ? ("Đang SẠC +" + String(st.batA, 2) + "A")
    : ((st.batA < -0.1f) ? ("Đang XẢ " + String(st.batA, 2) + "A") : "Đứng yên 0.00A");

  String h = "<!doctype html><html lang='vi'><head><meta charset='utf-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  h += "<title>Senergy 4kW & JK-BMS</title>";
  h += "<style>body{font-family:sans-serif;background:#0b1220;color:#e5e7eb;margin:0;padding:12px}";
  h += ".g{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-bottom:10px}";
  h += ".box{background:#162033;border:1px solid #293855;border-radius:10px;padding:10px;margin-bottom:10px}";
  h += ".lbl{font-size:12px;color:#94a3b8}.big{font-size:16px;font-weight:700;margin-top:3px}.sub{font-size:12px;color:#cbd5e1;margin-top:2px}";
  h += ".cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:10px}";
  h += ".c{background:#162033;border:1px solid #293855;border-radius:8px;padding:6px;text-align:center;font-size:12px}";
  h += ".c b{display:block;color:#38bdf8;font-size:14px}";
  h += ".row{display:flex;justify-content:space-between;align-items:center;margin:6px 0;gap:8px}";
  h += ".sec-title{display:block;color:#38bdf8;margin:8px 0 4px 0;font-weight:700}";
  h += "input[type='number']{width:95px;padding:6px;border-radius:6px;border:1px solid #3b4d70;background:#0b1220;color:#fff}";
  h += "input[type='range']{flex:1;accent-color:#38bdf8}";
  h += "input[type='checkbox']{width:18px;height:18px}";
  h += "a.btn,button{display:block;text-align:center;text-decoration:none;padding:9px 12px;border-radius:8px;border:0;background:#0284c7;color:#fff;font-weight:600;width:100%;box-sizing:border-box;margin-top:8px}";
  h += "a.sec{background:#334155}</style></head><body>";
  h += "<h3>Senergy 4kW & JK-BMS 8S 280Ah</h3>";
  h += "<div class='box'><div class='lbl'>Trạng thái mạng, BMS & CAN</div><div>" + netInfo + "</div><div class='sub'>" + bmsInfo + "</div><div class='sub'>" + canInfo + "</div>";
  h += "<a class='btn sec' href='/wifi'>Cài lại Wi-Fi nhà (khi đổi Wi-Fi)</a></div>";

  h += "<div class='g'>";
  h += "<div class='box'><div class='lbl'>PV / Hòa lưới</div><div class='big'>" + String(st.pvW, 0) + "W / " + String(st.gridW, 0) + "W</div></div>";
  h += "<div class='box'><div class='lbl'>Tải / Dự phòng</div><div class='big'>" + String(st.loadW, 0) + "W / " + String(st.backupLoadW, 0) + "W</div></div>";
  h += "<div class='box'><div class='lbl'>Áp & Dòng BMS Thực Tế</div><div class='big'>" + String(st.batV, 2) + "V | " + batStateTxt + "</div><div class='sub'>Công suất pin: " + String(st.batW, 0) + "W | Nhiệt: " + String(st.packTempC, 1) + "°C</div></div>";
  h += "<div class='box'><div class='lbl'>Ngưỡng Sạc/Xả Cài Trong BMS</div><div class='big'>Áp cắt sạc: " + String(st.bmsPackOvpV, 2) + "V</div><div class='sub'>Cell OVP: " + String(st.bmsCellOvpV, 3) + "V | Max Sạc/Xả: " + String(st.bmsReadChgMaxA, 0) + "A / " + String(st.bmsReadDisMaxA, 0) + "A</div></div>";
  h += "<div class='box'><div class='lbl'>SOC / Lệch Cell</div><div class='big'>" + String(st.soc) + "% / " + String(st.cellDeltaMv, 0) + "mV</div><div class='sub'>Min: " + String(st.cellMinV, 3) + "V | Max: " + String(st.cellMaxV, 3) + "V</div></div>";
  h += "<div class='box'><div class='lbl'>Dung lượng còn lại / Tổng</div><div class='big'>" + String(st.remainCapWh / 1000.0f, 2) + " / " + String(st.totalCapWh / 1000.0f, 2) + " kWh</div><div class='sub'>" + String(st.remainCapAh, 1) + " / " + String(st.batNominalAh, 0) + " Ah</div></div>";
  h += "</div>";

  h += "<div class='cells'>" + cells + "</div>";

  h += "<form class='box' action='/save' method='POST'><b>Thiết lập Sạc Senergy 4kW & 2 lịch xả</b>";
  h += "<div class='sub'>Công suất xả đang áp dụng theo giờ: <b>" + String(activeDisW) + " W</b></div>";

  h += "<span class='sec-title'>Chỉnh Áp sạc & Ah sạc (Senergy 4kW)</span>";
  h += "<div class='row'><span>Áp sạc (V)</span><b id='chgV_txt'>" + String(st.chargeVoltV, 1) + " V</b></div>";
  h += "<div class='row'><input id='chgV_rng' type='range' min='25.0' max='29.6' step='0.1' name='chg_v' value='" + String(st.chargeVoltV, 1) + "' oninput=\"document.getElementById('chgV_txt').innerText=parseFloat(this.value).toFixed(1)+' V'\"></div>";

  h += "<div class='row'><span>Ah sạc (10 - 100 Ah)</span><b id='chgAh_txt'>" + String(st.chargeAh) + " Ah</b></div>";
  h += "<div class='row'><input id='chgAh_rng' type='range' min='10' max='100' step='1' name='chg_ah' value='" + String(st.chargeAh) + "' oninput=\"document.getElementById('chgAh_txt').innerText=this.value+' Ah'\"></div>";

  h += "<span class='sec-title'>Lịch xả 1 (Chế độ Xả)</span>";
  h += "<div class='row'><span>Bật lịch xả 1</span><input type='checkbox' name='d1_en' value='1' " + String(st.dis1Enabled ? "checked" : "") + "></div>";
  h += "<div class='row'><span>Giờ xả 1 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d1_s' value='" + String(st.dis1StartHour) + "' style='width:48px'> <input type='number' min='0' max='23' name='d1_e' value='" + String(st.dis1EndHour) + "' style='width:48px'></div></div>";
  h += "<div class='row'><span>Công suất xả 1 (W)</span><input type='number' min='0' max='4000' name='d1_w' value='" + String(st.dis1PowerW) + "'></div>";

  h += "<span class='sec-title'>Lịch xả 2 (Chế độ Xả)</span>";
  h += "<div class='row'><span>Bật lịch xả 2</span><input type='checkbox' name='d2_en' value='1' " + String(st.dis2Enabled ? "checked" : "") + "></div>";
  h += "<div class='row'><span>Giờ xả 2 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d2_s' value='" + String(st.dis2StartHour) + "' style='width:48px'> <input type='number' min='0' max='23' name='d2_e' value='" + String(st.dis2EndHour) + "' style='width:48px'></div></div>";
  h += "<div class='row'><span>Công suất xả 2 (W)</span><input type='number' min='0' max='4000' name='d2_w' value='" + String(st.dis2PowerW) + "'></div>";

  h += "<span class='sec-title'>Ngưỡng & giới hạn chung</span>";
  h += "<div class='row'><span>CS xả tối đa (W)</span><input type='number' min='0' max='4000' name='dis_max_w' value='" + String(st.invDischargeMaxW) + "'></div>";
  h += "<div class='row'><span>Điện áp dừng xả (V)</span><input type='number' step='0.1' name='dis_cut_v' value='" + String(st.invDischargeCutV, 1) + "'></div>";
  h += "<div class='row'><span>CS đẩy lưới (W)</span><input type='number' min='0' max='4000' name='exp_w' value='" + String(st.gridExportLimitW) + "'></div>";
  h += "<div class='row'><span>Dòng sạc BMS (A)</span><input type='number' step='1' name='bms_ca' value='" + String(st.bmsMaxChargeA, 0) + "'></div>";
  h += "<div class='row'><span>Dòng xả BMS (A)</span><input type='number' step='1' name='bms_da' value='" + String(st.bmsMaxDischargeA, 0) + "'></div>";
  h += "<button type='submit'>Lưu & Gửi xuống thiết bị</button></form>";

  h += "<form class='box' method='POST' action='/update' enctype='multipart/form-data'><b>Cập nhật OTA (.bin) qua trình duyệt</b>";
  h += "<input type='file' name='update' accept='.bin' required style='width:100%;margin-top:6px'>";
  h += "<button type='submit'>Nạp OTA</button></form></body></html>";
  return h;
}

String renderWifiPage() {
  String h = "<!doctype html><html lang='vi'><head><meta charset='utf-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1'><title>Cài đặt Wi-Fi</title>";
  h += "<style>body{font-family:sans-serif;background:#0b1220;color:#e5e7eb;margin:0;padding:12px}";
  h += ".box{background:#162033;border:1px solid #293855;border-radius:10px;padding:12px}";
  h += "label{display:block;font-size:13px;color:#94a3b8;margin-top:10px}";
  h += "input{width:100%;box-sizing:border-box;padding:8px;margin-top:4px;border-radius:8px;border:1px solid #3b4d70;background:#0b1220;color:#fff}";
  h += "button,a{display:block;text-align:center;text-decoration:none;padding:9px 12px;border-radius:8px;border:0;background:#0284c7;color:#fff;font-weight:600;width:100%;box-sizing:border-box;margin-top:12px}";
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
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html; charset=utf-8", renderMainPage());
  });

  server.on("/save", HTTP_POST, []() {
    if (server.hasArg("chg_v"))  st.chargeVoltV = server.arg("chg_v").toFloat();
    if (server.hasArg("chg_ah")) st.chargeAh    = server.arg("chg_ah").toInt();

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
    server.send(200, "text/plain; charset=utf-8", Update.hasError() ? "OTA Lỗi" : "OTA Thành công, đang khởi động lại...");
    delay(1000);
    ESP.restart();
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) Update.begin(UPDATE_SIZE_UNKNOWN);
    else if (up.status == UPLOAD_FILE_WRITE) Update.write(up.buf, up.currentSize);
    else if (up.status == UPLOAD_FILE_END) Update.end(true);
  });

  server.begin();
}

void setup() {
  Serial.begin(115200);
  Serial485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  SerialBMS.begin(BMS_BAUD, SERIAL_8N1, BMS_RX_PIN, BMS_TX_PIN);

  st.canReady = initCanBus();

  loadChargeSettingsFromFlash();
  initWifiWithFallback();
  setupWeb();
  applySenergyChargeSettings();
  applySenergyDischargeSchedules();
}

void loop() {
  server.handleClient();
  if (st.staConnected && WiFi.status() == WL_CONNECTED) {
    Blynk.run();
  }

  unsigned long now = millis();
  if (now - lastCan >= CAN_MS) {
    lastCan = now;
    sendCanFrames();
  }
  if (now - lastPoll >= POLL_MS) {
    lastPoll = now;
    pollJKBMS();
    pollSenergy();
    applySenergyDischargeSchedules();
    st.staConnected = (WiFi.status() == WL_CONNECTED);
    st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  }
  if (now - lastBlynk >= BLYNK_MS) {
    lastBlynk = now;
    pushToBlynk();
  }
}
