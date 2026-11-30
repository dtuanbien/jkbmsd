// ==========================================
// 1. CẤU HÌNH WIFI & CAN (GIAO DIỆN MỚI + ĐẦY ĐỦ CHỨC NĂNG)
// ==========================================
#include <algorithm>
#include <cmath>
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include "driver/twai.h"

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const char* TARGET_BMS_MAC = "c8:47:8c:10:79:7a";

const unsigned long POLL_MS = 6000;
const unsigned long CAN_MS  = 1000;

// ==========================================
// 2. CHÂN GIAO TIẾP PHẦN CỨNG
// ==========================================
// Senergy RJ45: Pin 1 = RS485_A3, Pin 2 = RS485_B3, Pin 3 = GND_S
//               Pin 4,8 = CAN_H, Pin 5,7 = CAN_L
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

// Thanh ghi Modbus Senergy 4kW (chỉnh lại nếu bảng thanh ghi inverter khác)
#define REG_CHARGE_VOLT_X10 0x0105 // 28.0V -> ghi 280 (0.1V)
#define REG_CHARGE_AH       0x0106 // 70Ah -> ghi 70 (1Ah)
#define REG_GRID_CHARGE_W   0x0109 // CS sạc hòa lưới (W)
#define REG_AC_CHARGE_EN    0x010A // Bật/Tắt sạc AC (1/0)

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
  float gridV = 230.0f;
  float gridA = 0.0f;
  float gridHz = 50.0f;
  float gridBuyKwhToday = 0.0f;

  float loadW = 0.0f;
  float loadA = 0.0f;
  float loadKwhToday = 0.0f;
  float backupLoadW = 0.0f;

  float invTempC = 35.0f;
  bool  acChargeEnabled = false;

  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;        // Dương (+) là đang sạc, Âm (-) là đang xả
  bool  invertBatSign = true; // Bật/tắt đảo chiều dấu dòng pin trực tiếp trên web
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  float cellDeltaMv = 0.0f;
  float packTempC = 25.0f;

  float bmsPackOvpV    = 28.8f;
  float bmsPackUvpV    = 24.0f;
  float bmsCellOvpV    = 3.60f;
  float bmsReadChgMaxA = 100.0f;
  float bmsReadDisMaxA = 100.0f;
  bool  bmsMosChgOn    = true;
  bool  bmsMosDisOn    = true;

  float batNominalAh = 280.0f;
  float totalCapWh   = 7168.0f;
  float remainCapWh  = 0.0f;
  float remainCapAh  = 0.0f;

  // Cấu hình sạc Senergy 4kW
  float chargeVoltV    = 28.0f;
  int   chargeAh       = 70;
  int   gridChargeMaxW = 1000;   // CS sạc hòa lưới (0 - 4000W)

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
  bool   rs485Connected = false;
  bool   canReady = false;
  bool   canTxOk = false;
  uint32_t rs485OkCount = 0;
  uint32_t canTxCount = 0;
};

SystemState st;
unsigned long lastPoll = 0;
unsigned long lastCan  = 0;
unsigned long lastEnergyTick = 0;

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
// 4. PHÂN TÍCH GÓI DỮ LIỆU JK-BMS
// ==========================================
void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;

  float mn = 99.0f, mx = 0.0f;
  bool foundCell = false;
  bool found0x8A = false;
  uint8_t raw0x8A = 0;

  for (size_t i = 0; i + 2 < len; i++) {
    uint8_t tag = buf[i];
    if (tag == 0x79 && (i + 2) < len) {
      uint8_t byteLen = buf[i + 1];
      int nCells = std::min(8, (int)(byteLen / 3));
      if (nCells > 0 && byteLen <= 96 && (i + 2 + nCells * 3) <= len) {
        for (int c = 0; c < nCells; c++) {
          size_
