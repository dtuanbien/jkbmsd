#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>
#include <BLERemoteCharacteristic.h>
#include <time.h>
#include "driver/twai.h"

// =========================================================================
// 1. CẤU HÌNH WIFI CHÍNH, WIFI PHỤ, WIFI NỘI BỘ (AP), PIN 8S, RS485 & CAN
// =========================================================================
static const char* WIFI_SSID_1 = "TUAN BIEN";
static const char* WIFI_PASS_1 = "76767676";
static const char* WIFI_SSID_2 = "WIFI_PHU";        // Đổi thành tên WiFi phụ nếu cần
static const char* WIFI_PASS_2 = "12345678";        // Đổi thành mật khẩu WiFi phụ nếu cần

// WiFi nội bộ phát trực tiếp từ ESP32 (luôn có kể cả khi mất router/mất mạng)
static const char* AP_SSID = "SENERGY_4K_AP";
static const char* AP_PASS = "12345678";        // Tối thiểu 8 ký tự
static const IPAddress AP_LOCAL_IP(192, 168, 4, 1);
static const IPAddress AP_GATEWAY_IP(192, 168, 4, 1);
static const IPAddress AP_SUBNET_MASK(255, 255, 255, 0);

static const char* MDNS_HOST = "senergy4k";
static const char* NTP_SERVER_1 = "pool.ntp.org";
static const char* NTP_SERVER_2 = "time.google.com";
static const long GMT_OFFSET_SEC = 7 * 3600;

static const uint8_t CELL_COUNT = 8;               // 8S LiFePO4 (danh định 25.6V)
static const float PACK_CAPACITY_AH = 280.0f;     // Dung lượng 280Ah

// Tham số điều khiển (lưu NVS qua Preferences)
static float g_chargeTargetVolt = 27.6f;          // ~3.45V/cell
static float g_dischargeCutoffVolt = 23.2f;       // ~2.90V/cell
static float g_maxChargeCurrentA = 100.0f;        // Giới hạn dòng sạc (A)
static float g_maxDischargeCurrentA = 80.0f;      // Giới hạn dòng xả (A)
static uint16_t g_defaultDischargePowerW = 500;   // Công suất xả mặc định ngoài 2 khung lịch (W)
static uint16_t g_gridExportLimitW = 2000;        // Khung công suất đẩy lưới tối đa (W)
static uint8_t g_opMode = 1;                      // 0: Auto, 1: Solar Priority, 2: Schedule / Export Limit

// Chế độ theo mùa: 0 = Mùa nắng cố định theo lịch, 1 = Mùa mưa tùy ý theo lưu trữ trong ngày
static uint8_t g_seasonMode = 0;
static uint8_t g_minSocDischargePct = 20;         // SoC tối thiểu cho phép xả ở chế độ nắng cố định (%)
static uint8_t g_rainMinSocPct = 45;              // Mùa mưa: dưới SoC này hạn chế/khóa xả để giữ lưu trữ (%)
static uint16_t g_rainLowPvThresholdW = 300;      // Mùa mưa: tổng PV dưới ngưỡng này coi như trời mưa/ít nắng (W)
static uint16_t g_rainDischargePowerW = 800;      // Mùa mưa: công suất xả tối đa khi đủ lưu trữ (W)

// 2 khung lịch xả công suất tùy chọn (HH:MM -> HH:MM, công suất xả W)
struct DischargeSchedule {
  bool enabled;
  uint8_t startHour;
  uint8_t startMin;
  uint8_t endHour;
  uint8_t endMin;
  uint16_t powerW;
};

static DischargeSchedule g_sched1 = {true, 7, 0, 16, 0, 0};
static DischargeSchedule g_sched2 = {true, 16, 0, 7, 0, 1700};

// Dự phòng thời gian tay nếu chưa đồng bộ NTP
static bool g_manualTimeSet = false;
static uint8_t g_manualHour = 0;
static uint8_t g_manualMin = 0;
static uint32_t g_manualBaseMs = 0;

// Cấu hình BLE JK-BMS B1A8S10P
static const bool USE_BLE = true;
static const char* JK_BLE_NAME_FILTER = "JK";
static const char* JK_BLE_MAC_TARGET = "c8:47:80:10:79:7a";
static BLEUUID JK_SERVICE_UUID("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID JK_NOTIFY_CHAR_UUID("0000ffe1-0000-1000-8000-00805f9b34fb");

// Cấu hình RS485 giao tiếp biến tần Senergy 4kW (dùng Serial2)
static const int RS485_RX_PIN = 26;
static const int RS485_TX_PIN = 27;
static const int RS485_DE_RE_PIN = -1;
static uint32_t g_rs485Baud = 9600;
static uint8_t g_rs485SlaveId = 1;
static uint16_t g_rs485BaseReg = 1000;
static uint16_t g_rs485RegCount = 24;
static uint8_t g_rs485FuncCode = 3;

// Cấu hình CAN bus cho module SN65HVD230
static const gpio_num_t CAN_TX_PIN = GPIO_NUM_23;
static const gpio_num_t CAN_RX_PIN = GPIO_NUM_22;
static const uint32_t CAN_SEND_INTERVAL_MS = 1000;

// =========================================================================
// 2. CẤU TRÚC DỮ LIỆU BMS & BIẾN TẦN SENERGY 4KW
// =========================================================================
struct BmsTelemetry {
  bool valid = false;
  float cellVolt[16] = {0};
  uint8_t activeCells = CELL_COUNT;
  float minCellV = 3.25f;
  float maxCellV = 3.25f;
  uint8_t minCellIdx = 1;
  uint8_t maxCellIdx = 1;
  float packVolt = 26.0f;
  float currentA = 0.0f;
  float powerW = 0.0f;
  float socPct = 50.0f;
  float sohPct = 100.0f;
  float mosTempC = 25.0f;
  float temp1C = 25.0f;
  float temp2C = 25.0f;
  uint16_t alarms = 0;
  uint32_t lastUpdateMs = 0;
};

struct SenergyTelemetry {
  bool online = false;
  uint32_t lastOkMs = 0;
  uint32_t pollCount = 0;
  uint32_t errCount = 0;
  String lastStatus = "Chua doc RS485";
  uint16_t rawRegs[64] = {0};
  uint16_t rawCount = 0;

  float pv1PowerW = 0.0f;
  float pv2PowerW = 0.0f;
  float batVolt = 0.0f;
  float batCurrentA = 0.0f;
  float batPowerW = 0.0f;
  float gridPowerW = 0.0f;
  float loadPowerW = 0.0f;
  float invTempC = 0.0f;
  uint16_t faultCode = 0;

  uint16_t lastWriteReg = 0;
  uint16_t lastWriteVal = 0;
  String lastWriteResult = "Chua ghi";
};

BmsTelemetry bms;
SenergyTelemetry senergy;
WebServer server(80);
Preferences prefs;

static BLEAdvertisedDevice* targetDevice = nullptr;
static BLEClient* bleClient = nullptr;
static BLERemoteCharacteristic* notifyChar = nullptr;
static bool doConnect = false;
static bool bleConnected = false;
static volatile bool bleScanning = false;

static uint8_t rxBuf[512];
static size_t rxLen = 0;
static bool twaiStarted = false;
static uint32_t lastCanTxMs = 0;
static uint32_t lastRs485PollMs = 0;
static uint32_t lastLogMs = 0;
static String g_activePolicyLabel = "Khoi tao";
static String g_activeWifiSsid = "";
static bool g_netServicesReady = false;

// =========================================================================
// 3. LƯU / ĐỌC CẤU HÌNH NVS (PREFERENCES)
// =========================================================================
void loadSettingsFromNvs() {
  prefs.begin("senergy_cfg", true);
  g_chargeTargetVolt = prefs.getFloat("chgV", g_chargeTargetVolt);
  g_dischargeCutoffVolt = prefs.getFloat("disV", g_dischargeCutoffVolt);
  g_maxChargeCurrentA = prefs.getFloat("chgA", g_maxChargeCurrentA);
  g_maxDischargeCurrentA = prefs.getFloat("disA", g_maxDischargeCurrentA);
  g_defaultDischargePowerW = prefs.getUShort("defDisW", g_defaultDischargePowerW);
  g_gridExportLimitW = prefs.getUShort("gridExpW", g_gridExportLimitW);
  g_opMode = prefs.getUChar("opMode", g_opMode);

  g_seasonMode = prefs.getUChar("seasonMode", g_seasonMode);
  g_minSocDischargePct = prefs.getUChar("minSocDis", g_minSocDischargePct);
  g_rainMinSocPct = prefs.getUChar("rainMinSoc", g_rainMinSocPct);
  g_rainLowPvThresholdW = prefs.getUShort("rainPvW", g_rainLowPvThresholdW);
  g_rainDischargePowerW = prefs.getUShort("rainDisW", g_rainDischargePowerW);

  g_sched1.enabled = prefs.getBool("s1En", g_sched1.enabled);
  g_sched1.startHour = prefs.getUChar("s1Sh", g_sched1.startHour);
  g_sched1.startMin = prefs.getUChar("s1Sm", g_sched1.startMin);
  g_sched1.endHour = prefs.getUChar("s1Eh", g_sched1.endHour);
  g_sched1.endMin = prefs.getUChar("s1Em", g_sched1.endMin);
  g_sched1.powerW = prefs.getUShort("s1W", g_sched1.powerW);

  g_sched2.enabled = prefs.getBool("s2En", g_sched2.enabled);
  g_sched2.startHour = prefs.getUChar("s2Sh", g_sched2.startHour);
  g_sched2.startMin = prefs.getUChar("s2Sm", g_sched2.startMin);
  g_sched2.endHour = prefs.getUChar("s2Eh", g_sched2.endHour);
  g_sched2.endMin = prefs.getUChar("s2Em", g_sched2.endMin);
  g_sched2.powerW = prefs.getUShort("s2W", g_sched2.powerW);

  g_rs485Baud = prefs.getULong("rsBaud", g_rs485Baud);
  g_rs485SlaveId = prefs.getUChar("rsId", g_rs485SlaveId);
  g_rs485BaseReg = prefs.getUShort("rsReg", g_rs485BaseReg);
  g_rs485RegCount = prefs.getUShort("rsCnt", g_rs485RegCount);
  g_rs485FuncCode = prefs.getUChar("rsFc", g_rs485FuncCode);
  prefs.end();
}

void saveSettingsToNvs() {
  prefs.begin("senergy_cfg", false);
  prefs.putFloat("chgV", g_chargeTargetVolt);
  prefs.putFloat("disV", g_dischargeCutoffVolt);
  prefs.putFloat("chgA", g_maxChargeCurrentA);
  prefs.putFloat("disA", g_maxDischargeCurrentA);
  prefs.putUShort("defDisW", g_defaultDischargePowerW);
  prefs.putUShort("gridExpW", g_gridExportLimitW);
  prefs.putUChar("opMode", g_opMode);

  prefs.putUChar("seasonMode", g_seasonMode);
  prefs.putUChar("minSocDis", g_minSocDischargePct);
  prefs.putUChar("rainMinSoc", g_rainMinSocPct);
  prefs.putUShort("rainPvW", g_rainLowPvThresholdW);
  prefs.putUShort("rainDisW", g_rainDischargePowerW);

  prefs.putBool("s1En", g_sched1.enabled);
  prefs.putUChar("s1Sh", g_sched1.startHour);
  prefs.putUChar("s1Sm", g_sched1.startMin);
  prefs.putUChar("s1Eh", g_sched1.endHour);
  prefs.putUChar("s1Em", g_sched1.endMin);
  prefs.putUShort("s1W", g_sched1.powerW);

  prefs.putBool("s2En", g_sched2.enabled);
  prefs.putUChar("s2Sh", g_sched2.startHour);
  prefs.putUChar("s2Sm", g_sched2.startMin);
  prefs.putUChar("s2Eh", g_sched2.endHour);
  prefs.putUChar("s2Em", g_sched2.endMin);
  prefs.putUShort("s2W", g_sched2.powerW);

  prefs.putULong("rsBaud", g_rs485Baud);
  prefs.putUChar("rsId", g_rs485SlaveId);
  prefs.putUShort("rsReg", g_rs485BaseReg);
  prefs.putUShort("rsCnt", g_rs485RegCount);
  prefs.putUChar("rsFc", g_rs485FuncCode);
  prefs.end();
}

// =========================================================================
// 4. QUẢN LÝ THỜI GIAN, 2 LỊCH XẢ & CHẾ ĐỘ MÙA NẮNG / MÙA MƯA
// =========================================================================
bool getCurrentClock(uint8_t &hourOut, uint8_t &minOut, bool &fromNtp) {
  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 20) && timeinfo.tm_year >= (2024 - 1900)) {
    hourOut = (uint8_t)timeinfo.tm_hour;
    minOut = (uint8_t)timeinfo.tm_min;
    fromNtp = true;
    return true;
  }
  if (g_manualTimeSet) {
    uint32_t elapsedMin = (millis() - g_manualBaseMs) / 60000UL;
    uint32_t totalMin = ((uint32_t)g_manualHour * 60UL + g_manualMin + elapsedMin) % 1440UL;
    hourOut = (uint8_t)(totalMin / 60UL);
    minOut = (uint8_t)(totalMin % 60UL);
    fromNtp = false;
    return true;
  }
  hourOut = 0;
  minOut = 0;
  fromNtp = false;
  return false;
}

bool isInSchedule(const DischargeSchedule &sc, uint16_t nowMins) {
  if (!sc.enabled) return false;
  uint16_t startMins = (uint16_t)sc.startHour * 60U + sc.startMin;
  uint16_t endMins   = (uint16_t)sc.endHour * 60U + sc.endMin;

  if (startMins == endMins) return true;
  if (startMins < endMins) {
    return (nowMins >= startMins && nowMins < endMins);
  } else {
    return (nowMins >= startMins || nowMins < endMins);
  }
}

uint16_t getFixedScheduleDischargeW(uint8_t &activeSlot) {
  uint8_t h = 0, m = 0;
  bool ntpOk = false;
  if (!getCurrentClock(h, m, ntpOk)) {
    activeSlot = 0;
    return g_defaultDischargePowerW;
  }
  uint16_t nowMins = (uint16_t)h * 60U + m;
  if (isInSchedule(g_sched1, nowMins)) {
    activeSlot = 1;
    return g_sched1.powerW;
  }
  if (isInSchedule(g_sched2, nowMins)) {
    activeSlot = 2;
    return g_sched2.powerW;
  }
  activeSlot = 0;
  return g_defaultDischargePowerW;
}

uint16_t computeDynamicDischargePowerW(uint8_t &activeSlotOut) {
  activeSlotOut = 0;

  if (g_seasonMode == 0) {
    uint16_t schedW = getFixedScheduleDischargeW(activeSlotOut);
    if (bms.valid && bms.socPct <= (float)g_minSocDischargePct) {
      g_activePolicyLabel = "Nang co dinh (SoC thap -> 0W)";
      return 0;
    }
    g_activePolicyLabel = (activeSlotOut == 1) ? "Nang co dinh - Lich 1" :
                          (activeSlotOut == 2) ? "Nang co dinh - Lich 2" : "Nang co dinh - Mac dinh";
    return schedW;
  }

  float totalPvW = senergy.online ? (senergy.pv1PowerW + senergy.pv2PowerW) : 0.0f;
  float soc = bms.valid ? bms.socPct : 0.0f;

  if (!bms.valid || soc < (float)g_rainMinSocPct) {
    g_activePolicyLabel = "Mua tuy y: Giu tru (SoC < " + String(g_rainMinSocPct) + "%)";
    return 0;
  }

  if (senergy.online && totalPvW < (float)g_rainLowPvThresholdW && soc < ((float)g_rainMinSocPct + 15.0f)) {
    uint16_t lightW = g_rainDischargePowerW / 2;
    g_activePolicyLabel = "Mua tuy y: IT PV -> Xa nhe " + String(lightW) + "W";
    return lightW;
  }

  uint8_t slot = 0;
  uint16_t schedW = getFixedScheduleDischargeW(slot);
  activeSlotOut = slot;
  uint16_t rainCapW = g_rainDischargePowerW;
  if (slot > 0 && schedW < rainCapW) {
    rainCapW = schedW;
  }
  g_activePolicyLabel = "Mua tuy y: Xa " + String(rainCapW) + "W (SoC " + String((int)soc) + "%)";
  return rainCapW;
}

// =========================================================================
// 5. MODBUS RTU CRC16 & GIAO TIẾP RS485 SENERGY 4KW
// =========================================================================
uint16_t modbusCrc16(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)buf[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

static void rs485SetTxMode(bool txEnable) {
  if (RS485_DE_RE_PIN >= 0) {
    digitalWrite(RS485_DE_RE_PIN, txEnable ? HIGH : LOW);
    delayMicroseconds(100);
  }
}

void rs485FlushInput() {
  while (Serial2.available() > 0) Serial2.read();
}

bool rs485ReadRegisters(uint8_t slaveId, uint8_t funcCode, uint16_t startReg, uint16_t count,
                        uint16_t* outRegs, uint16_t &outCount) {
  if (count == 0 || count > 64) return false;
  if (funcCode != 3 && funcCode != 4) funcCode = 3;

  uint8_t req[8];
  req[0] = slaveId;
  req[1] = funcCode;
  req[2] = (uint8_t)((startReg >> 8) & 0xFF);
  req[3] = (uint8_t)(startReg & 0xFF);
  req[4] = (uint8_t)((count >> 8) & 0xFF);
  req[5] = (uint8_t)(count & 0xFF);
  uint16_t crc = modbusCrc16(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)((crc >> 8) & 0xFF);

  rs485FlushInput();
  rs485SetTxMode(true);
  Serial2.write(req, sizeof(req));
  Serial2.flush();
  rs485SetTxMode(false);

  size_t expectedLen = 5 + (size_t)count * 2;
  if (expectedLen > 256) expectedLen = 256;

  uint8_t resp[256];
  size_t rLen = 0;
  uint32_t startMs = millis();

  while (millis() - startMs < 350) {
    while (Serial2.available() > 0 && rLen < sizeof(resp)) {
      resp[rLen++] = (uint8_t)Serial2.read();
    }
    if (rLen >= 5 && resp[1] == (funcCode | 0x80)) break;
    if (rLen >= expectedLen) break;
    delay(2);
  }

  senergy.pollCount++;

  if (rLen < 5) {
    senergy.errCount++;
    senergy.online = (millis() - senergy.lastOkMs < 15000);
    senergy.lastStatus = "Timeout / khong co phan hoi";
    return false;
  }

  uint16_t calcCrc = modbusCrc16(resp, rLen - 2);
  uint16_t recvCrc = (uint16_t)resp[rLen - 2] | ((uint16_t)resp[rLen - 1] << 8);
  if (calcCrc != recvCrc) {
    senergy.errCount++;
    senergy.online = (millis() - senergy.lastOkMs < 15000);
    senergy.lastStatus = "Loi CRC Modbus";
    return false;
  }

  if (resp[0] != slaveId) {
    senergy.errCount++;
    senergy.lastStatus = "Sai Slave ID";
    return false;
  }

  if (resp[1] == (funcCode | 0x80)) {
    senergy.errCount++;
    senergy.lastStatus = "Modbus Exception ma " + String(resp[2]);
    return false;
  }

  uint8_t byteCount = resp[2];
  if (resp[1] != funcCode || rLen < (size_t)(3 + byteCount + 2)) {
    senergy.errCount++;
    senergy.lastStatus = "Khung phan hoi khong hop le";
    return false;
  }

  uint16_t regRecv = byteCount / 2;
  if (regRecv > count) regRecv = count;
  for (uint16_t i = 0; i < regRecv; i++) {
    outRegs[i] = ((uint16_t)resp[3 + i * 2] << 8) | (uint16_t)resp[3 + i * 2 + 1];
  }
  outCount = regRecv;
  senergy.online = true;
  senergy.lastOkMs = millis();
  senergy.lastStatus = "OK (FC0" + String(funcCode) + " reg " + String(startReg) + ")";
  return true;
}

bool rs485WriteSingleReg(uint8_t slaveId, uint16_t regAddr, uint16_t regVal) {
  uint8_t req[8];
  req[0] = slaveId;
  req[1] = 0x06;
  req[2] = (uint8_t)((regAddr >> 8) & 0xFF);
  req[3] = (uint8_t)(regAddr & 0xFF);
  req[4] = (uint8_t)((regVal >> 8) & 0xFF);
  req[5] = (uint8_t)(regVal & 0xFF);
  uint16_t crc = modbusCrc16(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)((crc >> 8) & 0xFF);

  rs485FlushInput();
  rs485SetTxMode(true);
  Serial2.write(req, sizeof(req));
  Serial2.flush();
  rs485SetTxMode(false);

  uint8_t resp[16];
  size_t rLen = 0;
  uint32_t startMs = millis();
  while (millis() - startMs < 400 && rLen < sizeof(resp)) {
    while (Serial2.available() > 0 && rLen < sizeof(resp)) {
      resp[rLen++] = (uint8_t)Serial2.read();
    }
    if (rLen >= 8) break;
    if (rLen >= 5 && resp[1] == 0x86) break;
    delay(2);
  }

  senergy.lastWriteReg = regAddr;
  senergy.lastWriteVal = regVal;

  if (rLen < 5) {
    senergy.lastWriteResult = "Timeout khi ghi thanh ghi";
    return false;
  }

  uint16_t calcCrc = modbusCrc16(resp, rLen - 2);
  uint16_t recvCrc = (uint16_t)resp[rLen - 2] | ((uint16_t)resp[rLen - 1] << 8);
  if (calcCrc != recvCrc) {
    senergy.lastWriteResult = "Loi CRC phan hoi ghi";
    return false;
  }

  if (resp[1] == 0x86) {
    senergy.lastWriteResult = "Tu choi ghi (Exception " + String(resp[2]) + ")";
    return false;
  }

  senergy.lastWriteResult = "Ghi thanh cong reg " + String(regAddr) + " = " + String(regVal);
  return true;
}

void pollSenergyRs485() {
  uint16_t nRead = 0;
  if (rs485ReadRegisters(g_rs485SlaveId, g_rs485FuncCode, g_rs485BaseReg, g_rs485RegCount,
                         senergy.rawRegs, nRead)) {
    senergy.rawCount = nRead;
    if (nRead >= 2) {
      senergy.batVolt = senergy.rawRegs[0] * 0.1f;
      senergy.batCurrentA = (int16_t)senergy.rawRegs[1] * 0.1f;
      senergy.batPowerW = senergy.batVolt * senergy.batCurrentA;
    }
    if (nRead >= 4) {
      senergy.pv1PowerW = (float)senergy.rawRegs[2];
      senergy.pv2PowerW = (float)senergy.rawRegs[3];
    }
    if (nRead >= 6) {
      senergy.gridPowerW = (float)((int16_t)senergy.rawRegs[4]);
      senergy.loadPowerW = (float)((int16_t)senergy.rawRegs[5]);
    }
    if (nRead >= 7) {
      senergy.invTempC = (int16_t)senergy.rawRegs[6] * 0.1f;
    }
  }
}

void applyRs485Baud(uint32_t newBaud) {
  if (newBaud < 1200 || newBaud > 115200) return;
  g_rs485Baud = newBaud;
  Serial2.end();
  delay(50);
  Serial2.begin(g_rs485Baud, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  if (RS485_DE_RE_PIN >= 0) {
    pinMode(RS485_DE_RE_PIN, OUTPUT);
    digitalWrite(RS485_DE_RE_PIN, LOW);
  }
}

// =========================================================================
// 6. LOGIC GIỚI HẠN SẠC / XẢ / ĐẨY LƯỚI & PHÂN TÍCH JK-BMS (0x4E 0x57)
// =========================================================================
void computeInverterLimits(float &reqChargeV, float &reqDischargeV,
                           float &reqChargeA, float &reqDischargeA,
                           uint8_t &reportedSoc, uint16_t &statusFlags,
                           uint16_t &effectiveDischW) {
  statusFlags = 0;

  if (!bms.valid || (millis() - bms.lastUpdateMs > 15000)) {
    reqChargeV = 27.2f;
    reqDischargeV = 24.0f;
    reqChargeA = 0.0f;
    reqDischargeA = 0.0f;
    effectiveDischW = 0;
    reportedSoc = 50;
    statusFlags |= 0x01;
    g_activePolicyLabel = "Mat du lieu BMS -> An toan";
    return;
  }

  uint8_t activeSlot = 0;
  uint16_t targetDischW = computeDynamicDischargePowerW(activeSlot);

  if (g_gridExportLimitW > 0 && senergy.online && senergy.gridPowerW > (float)g_gridExportLimitW) {
    float excessW = senergy.gridPowerW - (float)g_gridExportLimitW;
    targetDischW = (excessW >= targetDischW) ? 0 : (uint16_t)((float)targetDischW - excessW);
    statusFlags |= 0x08;
  }

  effectiveDischW = targetDischW;
  reqChargeV = g_chargeTargetVolt;
  reqDischargeV = g_dischargeCutoffVolt;
  reqChargeA = g_maxChargeCurrentA;
  reqDischargeA = g_maxDischargeCurrentA;

  if (bms.packVolt > 15.0f) {
    float maxBySchedA = (float)targetDischW / bms.packVolt;
    if (reqDischargeA > maxBySchedA) {
      reqDischargeA = maxBySchedA;
    }
  }

  if (g_opMode == 1 && bms.socPct < 25.0f) {
    reqDischargeA = min(reqDischargeA, 15.0f);
  }

  float cellDiff = bms.maxCellV - bms.minCellV;
  if (bms.maxCellV >= g_chargeTargetVolt / CELL_COUNT + 0.12f) {
    reqChargeA = 0.0f;
    statusFlags |= 0x02;
  } else if (bms.maxCellV >= 3.45f) {
    reqChargeA = min(reqChargeA, 20.0f);
  } else if (cellDiff > 0.08f) {
    reqChargeA = min(reqChargeA, 30.0f);
  }

  if (bms.minCellV <= 2.80f) {
    reqDischargeA = 0.0f;
    statusFlags |= 0x04;
  } else if (bms.minCellV <= 2.95f) {
    reqDischargeA = min(reqDischargeA, 30.0f);
  }

  int socInt = (int)roundf(constrain(bms.socPct, 0.0f, 100.0f));
  if (socInt >= 100 && bms.maxCellV < 3.45f) socInt = 99;
  if (bms.maxCellV >= 3.45f && bms.currentA >= -2.0f && bms.currentA <= 5.0f) socInt = 100;
  reportedSoc = (uint8_t)constrain(socInt, 0, 100);
}

static inline uint16_t readU16BE(const uint8_t* p) {
  return (uint16_t)((uint16_t)p[0] << 8) | (uint16_t)p[1];
}

static inline int16_t readI16BE(const uint8_t* p) {
  return (int16_t)readU16BE(p);
}

void parseJkFrame(const uint8_t* frame, size_t len) {
  if (len < 120 || frame[0] != 0x4E || frame[1] != 0x57) return;

  uint32_t sum = 0;
  for (size_t i = 0; i < len - 4; i++) sum += frame[i];
  uint32_t frameSum = ((uint32_t)frame[len - 4] << 24) |
                      ((uint32_t)frame[len - 3] << 16) |
                      ((uint32_t)frame[len - 2] << 8)  |
                      ((uint32_t)frame[len - 1]);
  if (sum != frameSum) return;

  size_t idx = 11;
  bool parsedCells = false;
  while (idx + 2 < len - 4) {
    uint8_t marker = frame[idx];
    if (marker == 0x79) {
      uint8_t byteLen = frame[idx + 1];
      if (byteLen > 0 && idx + 2 + byteLen <= len - 4) {
        float minV = 99.0f, maxV = 0.0f;
        uint8_t minId = 1, maxId = 1, count = 0;
        for (size_t off = 0; off + 2 < byteLen; off += 3) {
          uint8_t cId = frame[idx + 2 + off];
          uint16_t mv = readU16BE(&frame[idx + 2 + off + 1]);
          if (mv > 1000 && mv < 5000 && count < 16) {
            float v = mv / 1000.0f;
            bms.cellVolt[count] = v;
            if (v < minV) { minV = v; minId = (cId > 0) ? cId : (count + 1); }
            if (v > maxV) { maxV = v; maxId = (cId > 0) ? cId : (count + 1); }
            count++;
          }
        }
        if (count >= CELL_COUNT) {
          bms.activeCells = count;
          bms.minCellV = minV;
          bms.maxCellV = maxV;
          bms.minCellIdx = minId;
          bms.maxCellIdx = maxId;
          parsedCells = true;
        }
      }
      idx += 2 + byteLen;
    } else if (marker == 0x80 && idx + 2 < len - 4) {
      int16_t rawMos = readI16BE(&frame[idx + 1]);
      bms.mosTempC = (rawMos > 500) ? (rawMos / 10.0f) : (float)rawMos;
      idx += 3;
    } else if (marker == 0x81 && idx + 2 < len - 4) {
      int16_t rawT1 = readI16BE(&frame[idx + 1]);
      bms.temp1C = (rawT1 > 500) ? (rawT1 / 10.0f) : (float)rawT1;
      idx += 3;
    } else if (marker == 0x82 && idx + 2 < len - 4) {
      int16_t rawT2 = readI16BE(&frame[idx + 1]);
      bms.temp2C = (rawT2 > 500) ? (rawT2 / 10.0f) : (float)rawT2;
      idx += 3;
    } else if (marker == 0x83 && idx + 2 < len - 4) {
      bms.packVolt = readU16BE(&frame[idx + 1]) / 100.0f;
      idx += 3;
    } else if (marker == 0x84 && idx + 2 < len - 4) {
      uint16_t rawI = readU16BE(&frame[idx + 1]);
      float amp = (rawI & 0x8000) ? -((float)(rawI & 0x7FFF) / 100.0f) : ((float)rawI / 100.0f);
      bms.currentA = amp;
      idx += 3;
    } else if (marker == 0x85 && idx + 1 < len - 4) {
      bms.socPct = (float)frame[idx + 1];
      idx += 2;
    } else if (marker == 0x8A && idx + 2 < len - 4) {
      bms.alarms = readU16BE(&frame[idx + 1]);
      idx += 3;
    } else {
      idx++;
    }
  }

  if (!parsedCells) {
    float sumV = 0.0f, minV = 99.0f, maxV = 0.0f;
    uint8_t minId = 1, maxId = 1;
    for (uint8_t i = 0; i < CELL_COUNT; i++) {
      sumV += bms.cellVolt[i];
      if (bms.cellVolt[i] < minV) { minV = bms.cellVolt[i]; minId = i + 1; }
      if (bms.cellVolt[i] > maxV) { maxV = bms.cellVolt[i]; maxId = i + 1; }
    }
    if (sumV > 15.0f) {
      bms.packVolt = sumV;
      bms.minCellV = minV;
      bms.maxCellV = maxV;
      bms.minCellIdx = minId;
      bms.maxCellIdx = maxId;
    }
  }

  bms.powerW = bms.packVolt * bms.currentA;
  bms.valid = true;
  bms.lastUpdateMs = millis();
}

void feedJkBytes(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    if (rxLen == 0) {
      if (b == 0x4E) rxBuf[rxLen++] = b;
    } else if (rxLen == 1) {
      if (b == 0x57) rxBuf[rxLen++] = b;
      else rxLen = 0;
    } else {
      if (rxLen < sizeof(rxBuf)) rxBuf[rxLen++] = b;
      else rxLen = 0;

      if (rxLen >= 120) {
        uint32_t sum = 0;
        for (size_t k = 0; k < rxLen - 4; k++) sum += rxBuf[k];
        uint32_t frameSum = ((uint32_t)rxBuf[rxLen - 4] << 24) |
                            ((uint32_t)rxBuf[rxLen - 3] << 16) |
                            ((uint32_t)rxBuf[rxLen - 2] << 8)  |
                            ((uint32_t)rxBuf[rxLen - 1]);
        if (sum == frameSum) {
          parseJkFrame(rxBuf, rxLen);
          rxLen = 0;
        } else if (rxLen >= sizeof(rxBuf)) {
          rxLen = 0;
        }
      }
    }
  }
}

// =========================================================================
// 7. BLE CLIENT JK-BMS & CAN BUS (SN65HVD230)
// =========================================================================
static void onJkBleNotify(BLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  (void)pChar;
  (void)isNotify;
  feedJkBytes(pData, length);
}

class JkScanCallbacks : public BLEScanCallbacks {
  void onResult(BLEAdvertisedDevice* advertisedDevice) override {
    if (advertisedDevice == nullptr) return;
    String name = advertisedDevice->getName().c_str();
    String addr = advertisedDevice->getAddress().toString().c_str();
    addr.toLowerCase();
    String targetMac = String(JK_BLE_MAC_TARGET);
    targetMac.toLowerCase();

    bool matchMac = (targetMac.length() > 0 && addr == targetMac);
    bool matchName = (strlen(JK_BLE_NAME_FILTER) > 0 && name.indexOf(JK_BLE_NAME_FILTER) >= 0);

    if (matchMac || matchName) {
      targetDevice = new BLEAdvertisedDevice(*advertisedDevice);
      doConnect = true;
      bleScanning = false;
      BLEDevice::getScan()->stop();
    }
  }

  void onScanEnd(BLEScanResults results) override {
    (void)results;
    bleScanning = false;
  }
};

class JkClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient* pclient) override { (void)pclient; bleConnected = true; }
  void onDisconnect(BLEClient* pclient) override { (void)pclient; bleConnected = false; notifyChar = nullptr; }
};

static void startJkBleScan(uint32_t durationSec = 5) {
  BLEScan* pScan = BLEDevice::getScan();
  if (pScan == nullptr) return;
  bleScanning = true;
  pScan->start(durationSec, false);
}

bool connectToJkBle() {
  if (targetDevice == nullptr) return false;
  if (bleClient == nullptr) {
    bleClient = BLEDevice::createClient();
    bleClient->setClientCallbacks(new JkClientCallbacks());
  }
  if (!bleClient->connect(targetDevice)) {
    delete targetDevice;
    targetDevice = nullptr;
    return false;
  }
  BLERemoteService* pSvc = bleClient->getService(JK_SERVICE_UUID);
  if (pSvc == nullptr) { bleClient->disconnect(); return false; }
  notifyChar = pSvc->getCharacteristic(JK_NOTIFY_CHAR_UUID);
  if (notifyChar == nullptr) { bleClient->disconnect(); return false; }
  if (notifyChar->canNotify()) notifyChar->registerForNotify(onJkBleNotify);
  if (notifyChar->canWrite() || notifyChar->canWriteNoResponse()) {
    const uint8_t reqCmd[] = {
      0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
      0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x68, 0x00, 0x00, 0x01, 0x29
    };
    notifyChar->writeValue((uint8_t*)reqCmd, sizeof(reqCmd), false);
  }
  return true;
}

void initJkBle() {
  BLEDevice::init("ESP32_Senergy4K_OTA");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new JkScanCallbacks());
  pScan->setActiveScan(true);
  pScan->setInterval(1349);
  pScan->setWindow(449);
  startJkBleScan(5);
}

bool initCanBus() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 16;
  g_config.rx_queue_len = 16;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  twaiStarted = true;
  return true;
}

void sendCanFrame(uint32_t id, const uint8_t* data, uint8_t len) {
  if (!twaiStarted || len > 8) return;
  twai_message_t msg;
  memset(&msg, 0, sizeof(msg));
  msg.identifier = id;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = len;
  memcpy(msg.data, data, len);
  twai_transmit(&msg, pdMS_TO_TICKS(50));
}

void publishBmsToCan() {
  float reqChargeV = g_chargeTargetVolt;
  float reqDischargeV = g_dischargeCutoffVolt;
  float reqChargeA = 0.0f;
  float reqDischargeA = 0.0f;
  uint8_t reportedSoc = 50;
  uint16_t statusFlags = 0;
  uint16_t effectiveDischW = 0;

  computeInverterLimits(reqChargeV, reqDischargeV, reqChargeA, reqDischargeA,
                        reportedSoc, statusFlags, effectiveDischW);

  uint16_t vChargeRaw = (uint16_t)constrain((int)roundf(reqChargeV * 10.0f), 0, 600);
  int16_t iChargeRaw  = (int16_t)constrain((int)roundf(reqChargeA * 10.0f), -2000, 2000);
  int16_t iDischRaw  = (int16_t)constrain((int)roundf(reqDischargeA * 10.0f), 0, 2000);

  uint8_t f351[6] = {
    (uint8_t)(vChargeRaw & 0xFF), (uint8_t)((vChargeRaw >> 8) & 0xFF),
    (uint8_t)(iChargeRaw & 0xFF), (uint8_t)((iChargeRaw >> 8) & 0xFF),
    (uint8_t)(iDischRaw & 0xFF),  (uint8_t)((iDischRaw >> 8) & 0xFF)
  };
  sendCanFrame(0x351, f351, 6);

  uint16_t socRaw = (uint16_t)reportedSoc;
  uint16_t sohRaw = (uint16_t)constrain((int)roundf(bms.sohPct), 0, 100);
  uint8_t f355[4] = {
    (uint8_t)(socRaw & 0xFF), (uint8_t)((socRaw >> 8) & 0xFF),
    (uint8_t)(sohRaw & 0xFF), (uint8_t)((sohRaw >> 8) & 0xFF)
  };
  sendCanFrame(0x355, f355, 4);

  uint16_t vPackRaw = (uint16_t)constrain((int)roundf(bms.packVolt * 100.0f), 0, 6000);
  int16_t iPackRaw  = (int16_t)constrain((int)roundf(bms.currentA * 10.0f), -3000, 3000);
  int16_t tempRaw   = (int16_t)constrain((int)roundf(bms.temp1C * 10.0f), -400, 1200);
  uint8_t f356[6] = {
    (uint8_t)(vPackRaw & 0xFF), (uint8_t)((vPackRaw >> 8) & 0xFF),
    (uint8_t)(iPackRaw & 0xFF), (uint8_t)((iPackRaw >> 8) & 0xFF),
    (uint8_t)(tempRaw & 0xFF),  (uint8_t)((tempRaw >> 8) & 0xFF)
  };
  sendCanFrame(0x356, f356, 6);

  uint8_t f359[4] = {
    (uint8_t)(statusFlags & 0xFF), (uint8_t)((statusFlags >> 8) & 0xFF),
    (uint8_t)(bms.alarms & 0xFF),  (uint8_t)((bms.alarms >> 8) & 0xFF)
  };
  sendCanFrame(0x359, f359, 4);
}

// =========================================================================
// 8. GIAO DIỆN WEB & WEB OTA (/ota)
// =========================================================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Senergy 4kW RS485 - Lich Xa, Mua Nang/Mua &amp; OTA</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:14px}
  .wrap{max-width:1020px;margin:0 auto}
  .top{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:12px}
  h1{font-size:20px;margin:0;color:#38bdf8}
  .ota-btn{display:inline-block;background:#16a34a;color:#fff;text-decoration:none;padding:8px 14px;border-radius:8px;font-weight:700;font-size:13px}
  .ota-btn:hover{background:#15803d}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:12px;margin-bottom:12px}
  .card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:14px}
  .card h2{font-size:15px;margin:0 0 10px;color:#93c5fd;border-bottom:1px solid #334155;padding-bottom:6px}
  .kv{display:flex;justify-content:space-between;padding:4px 0;font-size:14px}
  .val{font-weight:700;color:#f8fafc}
  .ok{color:#4ade80}.err{color:#f87171}.hi{color:#fbbf24}
  .cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
  .cell{background:#0f172a;padding:6px;border-radius:6px;text-align:center;font-size:12px;border:1px solid #334155}
  label{display:block;font-size:12px;color:#94a3b8;margin-top:8px}
  input,select,button{width:100%;box-sizing:border-box;padding:8px;margin-top:4px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#f8fafc;font-size:14px}
  button{background:#0284c7;border:none;font-weight:700;cursor:pointer;margin-top:10px}
  button:hover{background:#0369a1}
  .row2{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .row3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px}
  .sched-box{background:#0f172a;border:1px solid #334155;border-radius:8px;padding:10px;margin-top:8px}
  .sched-title{font-size:13px;font-weight:700;color:#38bdf8;margin-bottom:4px}
  .chk{display:flex;align-items:center;gap:8px;margin-top:6px;font-size:13px}
  .chk input{width:auto;margin:0}
  .mono{font-family:monospace;font-size:12px;background:#0f172a;padding:8px;border-radius:6px;max-height:130px;overflow:auto;border:1px solid #334155;margin-top:8px}
  .msg{font-size:13px;color:#38bdf8;margin-top:8px;min-height:18px}
</style>
</head>
<body>
<div class="wrap">
  <div class="top">
    <h1>Senergy 4kW RS485 &bull; Lich Xa, Mua Nang/Mua &amp; 8S BMS</h1>
    <a class="ota-btn" href="/ota">Cap Nhat Firmware OTA (/ota)</a>
  </div>

  <div class="grid">
    <div class="card">
      <h2>Pin 8S 280Ah (JK-BMS B1A8S10P)</h2>
      <div class="kv"><span>Trang thai BLE:</span><span id="bms_st" class="val err">Dang quet...</span></div>
      <div class="kv"><span>Dien ap pack:</span><span id="bms_v" class="val">-- V</span></div>
      <div class="kv"><span>Dong dien (+Sac / -Xa):</span><span id="bms_i" class="val">-- A</span></div>
      <div class="kv"><span>Cong suat pin:</span><span id="bms_p" class="val">-- W</span></div>
      <div class="kv"><span>SoC:</span><span id="bms_soc" class="val">-- %</span></div>
      <div class="kv"><span>Cell Thap / Cao:</span><span id="bms_cell" class="val">-- V / -- V</span></div>
      <div class="cells" id="cell_grid"></div>
    </div>

    <div class="card">
      <h2>Bien Tan Senergy 4kW &amp; WiFi Noi Bo</h2>
      <div class="kv"><span>WiFi STA:</span><span id="wifi_cur" class="val ok">--</span></div>
      <div class="kv"><span>WiFi Noi Bo (AP):</span><span id="wifi_ap" class="val hi">--</span></div>
      <div class="kv"><span>Ket noi RS485:</span><span id="inv_st" class="val err">--</span></div>
      <div class="kv"><span>Dong ho / Nguon gio:</span><span id="clk_now" class="val hi">--:--</span></div>
      <div class="kv"><span>Chinh sach dang chay:</span><span id="pol_lbl" class="val hi">--</span></div>
      <div class="kv"><span>Cong suat xa ap dung:</span><span id="act_sched" class="val ok">-- W</span></div>
      <div class="kv"><span>Khung day luoi cai dat:</span><span id="exp_lim" class="val hi">-- W</span></div>
      <div class="kv"><span>PV1 / PV2:</span><span id="inv_pv" class="val">-- W / -- W</span></div>
      <div class="kv"><span>Luoi / Tai:</span><span id="inv_gl" class="val">-- W / -- W</span></div>
      <div class="kv"><span>Nhiet do / Loi RS485:</span><span id="inv_te" class="val">-- C / 0</span></div>
      <div class="mono" id="reg_dump">Chua co du lieu thanh ghi</div>
    </div>
  </div>

  <div class="grid">
    <div class="card">
      <h2>Che Do Mua Nang Co Dinh / Mua Mua Tuy Y</h2>
      <label>Che do theo mua</label>
      <select id="season_mode">
        <option value="0">0 - Mua nang: Co dinh theo 2 lich xa</option>
        <option value="1">1 - Mua mua: Tuy y theo luu tru SoC &amp; PV trong ngay</option>
      </select>
      <div class="row2">
        <div><label>SoC giu tru mua mua (%)</label><input id="rain_soc" type="number" min="10" max="95" step="1"></div>
        <div><label>Cong suat xa mua mua (W)</label><input id="rain_w" type="number" min="0" max="4500" step="50"></div>
      </div>
      <div class="row2">
        <div><label>Nguong PV it nang mua mua (W)</label><input id="rain_pv" type="number" min="0" max="4000" step="50"></div>
        <div><label>SoC toi thieu xa mua nang (%)</label><input id="min_soc_dis" type="number" min="5" max="80" step="1"></div>
      </div>

      <div class="sched-box">
        <div class="sched-title">Lich Xa 1 (VD: 07:00 - 16:00)</div>
        <label class="chk"><input type="checkbox" id="s1_en"> Bat Lich Xa 1</label>
        <div class="row3">
          <div><label>Bat dau</label><input id="s1_start" type="time"></div>
          <div><label>Ket thuc</label><input id="s1_end" type="time"></div>
          <div><label>Xa (W)</label><input id="s1_w" type="number" min="0" max="4500" step="50"></div>
        </div>
      </div>

      <div class="sched-box">
        <div class="sched-title">Lich Xa 2 (VD: 16:00 - 07:00)</div>
        <label class="chk"><input type="checkbox" id="s2_en"> Bat Lich Xa 2</label>
        <div class="row3">
          <div><label>Bat dau</label><input id="s2_start" type="time"></div>
          <div><label>Ket thuc</label><input id="s2_end" type="time"></div>
          <div><label>Xa (W)</label><input id="s2_w" type="number" min="0" max="4500" step="50"></div>
        </div>
      </div>

      <div class="row2">
        <div><label>Xa mac dinh ngoai lich (W)</label><input id="def_dis_w" type="number" min="0" max="4500" step="50"></div>
        <div><label>Khung cong suat day luoi (W)</label><input id="grid_exp_w" type="number" min="0" max="4500" step="50"></div>
      </div>
      <div class="row2">
        <div><label>Dien ap sac (V)</label><input id="chg_v" type="number" step="0.1" min="24.0" max="29.2"></div>
        <div><label>Ngat xa (V)</label><input id="dis_v" type="number" step="0.1" min="20.0" max="26.0"></div>
      </div>
      <div class="row2">
        <div><label>Dong sac toi da (A)</label><input id="chg_a" type="number" step="1" min="0" max="200"></div>
        <div><label>Dong xa toi da (A)</label><input id="dis_a" type="number" step="1" min="0" max="200"></div>
      </div>
      <label>Che do van hanh</label>
      <select id="op_mode">
        <option value="0">0 - Tu dong (Auto)</option>
        <option value="1">1 - Uu tien sac nang luong mat troi</option>
        <option value="2">2 - Gioi han lich xa &amp; day luoi</option>
      </select>
      <button onclick="saveScheduleAndLimits()">Luu &amp; Ghi NVS</button>

      <div class="row2">
        <div><label>Chinh gio tay</label><input id="man_time" type="time"></div>
        <div><label>&nbsp;</label><button type="button" onclick="setManualTime()">Dat Gio Tay</button></div>
      </div>
      <div class="msg" id="lim_msg"></div>
    </div>

    <div class="card">
      <h2>Cai Dat RS485 &amp; Thanh Ghi Senergy 4kW</h2>
      <div class="row2">
        <div>
          <label>Baudrate RS485</label>
          <select id="rs_baud">
            <option value="9600">9600</option>
            <option value="19200">19200</option>
            <option value="38400">38400</option>
            <option value="115200">115200</option>
          </select>
        </div>
        <div><label>Slave ID (1-247)</label><input id="rs_id" type="number" min="1" max="247"></div>
      </div>
      <div class="row2">
        <div><label>Thanh ghi bat dau</label><input id="rs_reg" type="number" min="0" max="65535"></div>
        <div><label>So luong thanh ghi (1-64)</label><input id="rs_cnt" type="number" min="1" max="64"></div>
      </div>
      <label>Ma lenh Modbus doc</label>
      <select id="rs_fc">
        <option value="3">0x03 - Read Holding Registers</option>
        <option value="4">0x04 - Read Input Registers</option>
      </select>
      <button onclick="saveRs485()">Cap Nhat RS485 &amp; Doc Ngay</button>

      <div class="row2">
        <div><label>Ghi thanh ghi (Reg Addr)</label><input id="wr_reg" type="number" min="0" max="65535" placeholder="VD: 1001"></div>
        <div><label>Gia tri ghi (Uint16)</label><input id="wr_val" type="number" min="0" max="65535" placeholder="VD: 1700"></div>
      </div>
      <button onclick="writeReg()">Gui Lenh Ghi Thanh Ghi (0x06)</button>
      <div class="msg" id="rs_msg"></div>
    </div>
  </div>
</div>

<script>
let firstLoad = true;
function pad2(n){ return String(n).padStart(2,'0'); }
function toHHMM(h,m){ return pad2(h)+':'+pad2(m); }

async function refreshData(){
  try{
    const r = await fetch('/api/status');
    const d = await r.json();
    const b = d.bms, s = d.senergy, c = d.config, t = d.time, w = d.wifi;

    const bst = document.getElementById('bms_st');
    bst.textContent = b.valid ? 'Da ket noi (OK)' : 'Dang cho du lieu';
    bst.className = 'val ' + (b.valid ? 'ok' : 'err');
    document.getElementById('bms_v').textContent = b.packV.toFixed(2) + ' V';
    document.getElementById('bms_i').textContent = b.currA.toFixed(2) + ' A';
    document.getElementById('bms_p').textContent = b.pwrW.toFixed(0) + ' W';
    document.getElementById('bms_soc').textContent = b.soc.toFixed(0) + ' %';
    document.getElementById('bms_cell').textContent =
      b.minV.toFixed(3) + 'V (#' + b.minId + ') / ' + b.maxV.toFixed(3) + 'V (#' + b.maxId + ')';

    let cg = '';
    for(let i=0;i<b.cells.length;i++){
      cg += '<div class="cell">C'+(i+1)+'<br><b>'+b.cells[i].toFixed(3)+'V</b></div>';
    }
    document.getElementById('cell_grid').innerHTML = cg;

    document.getElementById('wifi_cur').textContent =
      w.connected ? (w.ssid + ' (' + w.ip + ')') : 'Chua ket noi nha';
    document.getElementById('wifi_ap').textContent = w.apSsid + ' (' + w.apIp + ')';
    const ist = document.getElementById('inv_st');
    ist.textContent = s.online ? 'Online' : 'Offline';
    ist.className = 'val ' + (s.online ? 'ok' : 'err');
    document.getElementById('clk_now').textContent =
      (t.valid ? toHHMM(t.h, t.m) + (t.ntp ? ' (NTP)' : ' (Tay)') : 'Chua co gio');
    document.getElementById('pol_lbl').textContent = c.policyLabel || '--';
    document.getElementById('act_sched').textContent = c.activeDisW + ' W';
    document.getElementById('exp_lim').textContent = c.gridExpW + ' W';
    document.getElementById('inv_pv').textContent = s.pv1.toFixed(0) + ' W / ' + s.pv2.toFixed(0) + ' W';
    document.getElementById('inv_gl').textContent = s.gridW.toFixed(0) + ' W / ' + s.loadW.toFixed(0) + ' W';
    document.getElementById('inv_te').textContent = s.tempC.toFixed(1) + ' C / ' + s.errCount;
    document.getElementById('reg_dump').textContent = s.regsText || 'Chua co du lieu';

    if(firstLoad){
      document.getElementById('season_mode').value = c.seasonMode;
      document.getElementById('rain_soc').value = c.rainMinSoc;
      document.getElementById('rain_w').value = c.rainDisW;
      document.getElementById('rain_pv').value = c.rainPvW;
      document.getElementById('min_soc_dis').value = c.minSocDis;

      document.getElementById('s1_en').checked = c.s1.en;
      document.getElementById('s1_start').value = toHHMM(c.s1.sh, c.s1.sm);
      document.getElementById('s1_end').value = toHHMM(c.s1.eh, c.s1.em);
      document.getElementById('s1_w').value = c.s1.w;

      document.getElementById('s2_en').checked = c.s2.en;
      document.getElementById('s2_start').value = toHHMM(c.s2.sh, c.s2.sm);
      document.getElementById('s2_end').value = toHHMM(c.s2.eh, c.s2.em);
      document.getElementById('s2_w').value = c.s2.w;

      document.getElementById('def_dis_w').value = c.defDisW;
      document.getElementById('grid_exp_w').value = c.gridExpW;
      document.getElementById('op_mode').value = c.opMode;
      document.getElementById('chg_v').value = c.chgV;
      document.getElementById('dis_v').value = c.disV;
      document.getElementById('chg_a').value = c.chgA;
      document.getElementById('dis_a').value = c.disA;
      if(t.valid) document.getElementById('man_time').value = toHHMM(t.h, t.m);

      document.getElementById('rs_baud').value = c.rsBaud;
      document.getElementById('rs_id').value = c.rsId;
      document.getElementById('rs_reg').value = c.rsReg;
      document.getElementById('rs_cnt').value = c.rsCnt;
      document.getElementById('rs_fc').value = c.rsFc;
      firstLoad = false;
    }
  }catch(e){}
}

async function saveScheduleAndLimits(){
  const s1s = (document.getElementById('s1_start').value || '07:00').split(':');
  const s1e = (document.getElementById('s1_end').value || '16:00').split(':');
  const s2s = (document.getElementById('s2_start').value || '16:00').split(':');
  const s2e = (document.getElementById('s2_end').value || '07:00').split(':');

  const body = new URLSearchParams({
    seasonMode: document.getElementById('season_mode').value,
    rainMinSoc: document.getElementById('rain_soc').value,
    rainDisW: document.getElementById('rain_w').value,
    rainPvW: document.getElementById('rain_pv').value,
    minSocDis: document.getElementById('min_soc_dis').value,

    s1En: document.getElementById('s1_en').checked ? '1' : '0',
    s1Sh: s1s[0], s1Sm: s1s[1], s1Eh: s1e[0], s1Em: s1e[1],
    s1W: document.getElementById('s1_w').value,

    s2En: document.getElementById('s2_en').checked ? '1' : '0',
    s2Sh: s2s[0], s2Sm: s2s[1], s2Eh: s2e[0], s2Em: s2e[1],
    s2W: document.getElementById('s2_w').value,

    defDisW: document.getElementById('def_dis_w').value,
    gridExpW: document.getElementById('grid_exp_w').value,
    opMode: document.getElementById('op_mode').value,
    chgV: document.getElementById('chg_v').value,
    disV: document.getElementById('dis_v').value,
    chgA: document.getElementById('chg_a').value,
    disA: document.getElementById('dis_a').value
  });
  const r = await fetch('/api/limits', {method:'POST', body});
  document.getElementById('lim_msg').textContent = await r.text();
  refreshData();
}

async function setManualTime(){
  const parts = (document.getElementById('man_time').value || '00:00').split(':');
  const body = new URLSearchParams({h: parts[0], m: parts[1]});
  const r = await fetch('/api/time', {method:'POST', body});
  document.getElementById('lim_msg').textContent = await r.text();
  refreshData();
}

async function saveRs485(){
  const body = new URLSearchParams({
    rsBaud: document.getElementById('rs_baud').value,
    rsId: document.getElementById('rs_id').value,
    rsReg: document.getElementById('rs_reg').value,
    rsCnt: document.getElementById('rs_cnt').value,
    rsFc: document.getElementById('rs_fc').value
  });
  const r = await fetch('/api/rs485/config', {method:'POST', body});
  document.getElementById('rs_msg').textContent = await r.text();
  refreshData();
}

async function writeReg(){
  const body = new URLSearchParams({
    reg: document.getElementById('wr_reg').value,
    val: document.getElementById('wr_val').value
  });
  const r = await fetch('/api/rs485/write', {method:'POST', body});
  document.getElementById('rs_msg').textContent = await r.text();
  refreshData();
}

setInterval(refreshData, 1500);
refreshData();
</script>
</body>
</html>
)rawliteral";

static const char OTA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Web OTA Update - Senergy 4kW</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:18px}
  .box{max-width:520px;margin:0 auto;background:#1e293b;border:1px solid #334155;border-radius:12px;padding:18px}
  h1{font-size:19px;margin:0 0 12px;color:#38bdf8}
  p{font-size:13px;color:#94a3b8}
  input[type=file]{width:100%;padding:10px;background:#0f172a;border:1px solid #475569;border-radius:8px;color:#f8fafc;margin:12px 0}
  button{width:100%;padding:10px;background:#16a34a;border:none;border-radius:8px;color:#fff;font-weight:700;font-size:15px;cursor:pointer}
  button:hover{background:#15803d}
  .bar{width:100%;background:#0f172a;border-radius:8px;overflow:hidden;height:20px;margin-top:14px;border:1px solid #334155}
  .fill{height:100%;width:0%;background:#38bdf8;transition:width .2s}
  .st{margin-top:10px;font-size:13px;color:#4ade80}
  a{color:#38bdf8;display:inline-block;margin-top:14px;text-decoration:none;font-size:13px}
</style>
</head>
<body>
<div class="box">
  <h1>Cap Nhat Firmware Qua Web OTA</h1>
  <p>Chon file <b>.bin</b> da bien dich cho ESP32 (CP2102) de nap truc tiep qua WiFi.</p>
  <form id="otaForm" method="POST" action="/ota/upload" enctype="multipart/form-data">
    <input type="file" name="firmware" accept=".bin" required>
    <button type="submit">Bat Dau Nap OTA</button>
  </form>
  <div class="bar"><div class="fill" id="prog"></div></div>
  <div class="st" id="stText">San sang</div>
  <a href="/">&larr; Quay lai trang dieu khien</a>
</div>
<script>
const form = document.getElementById('otaForm');
form.addEventListener('submit', function(e){
  e.preventDefault();
  const fileInput = form.querySelector('input[type=file]');
  if(!fileInput.files.length) return;
  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/ota/upload', true);
  xhr.upload.onprogress = function(ev){
    if(ev.lengthComputable){
      const pct = Math.round((ev.loaded / ev.total) * 100);
      document.getElementById('prog').style.width = pct + '%';
      document.getElementById('stText').textContent = 'Dang tai len: ' + pct + '%';
    }
  };
  xhr.onload = function(){
    if(xhr.status === 200){
      document.getElementById('prog').style.width = '100%';
      document.getElementById('stText').textContent = 'Nap OTA thanh cong! ESP32 dang khoi dong lai...';
      setTimeout(()=>{ location.href = '/'; }, 6000);
    } else {
      document.getElementById('stText').textContent = 'Loi OTA: ' + xhr.responseText;
    }
  };
  const fd = new FormData();
  fd.append('firmware', fileInput.files[0]);
  xhr.send(fd);
});
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleOtaPage() {
  server.send_P(200, "text/html; charset=utf-8", OTA_HTML);
}

void handleOtaUpload() {
  HTTPUpload &upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("[OTA] Bat dau nap file: %s\n", upload.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      Serial.printf("[OTA] Thanh cong (%u bytes). Khoi dong lai...\n", upload.totalSize);
    } else {
      Update.printError(Serial);
    }
  }
}

void handleOtaDone() {
  if (Update.hasError()) {
    server.send(500, "text/plain; charset=utf-8", "Cap nhat OTA that bai");
  } else {
    server.send(200, "text/plain; charset=utf-8", "OK");
    delay(300);
    ESP.restart();
  }
}

void handleApiStatus() {
  uint8_t h = 0, m = 0, activeSlot = 0;
  bool ntpOk = false;
  bool timeValid = getCurrentClock(h, m, ntpOk);
  uint16_t activeDisW = computeDynamicDischargePowerW(activeSlot);
  bool wifiOk = (WiFi.status() == WL_CONNECTED);

  String cellsJson = "[";
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    if (i > 0) cellsJson += ",";
    cellsJson += String(bms.cellVolt[i], 3);
  }
  cellsJson += "]";

  String regsText = "";
  for (uint16_t i = 0; i < senergy.rawCount; i++) {
    if (i > 0) regsText += " ";
    regsText += "R" + String(g_rs485BaseReg + i) + ":" + String(senergy.rawRegs[i]);
  }

  String json = "{";
  json += "\"wifi\":{\"connected\":" + String(wifiOk ? "true" : "false") +
          ",\"ssid\":\"" + g_activeWifiSsid + "\"" +
          ",\"ip\":\"" + (wifiOk ? WiFi.localIP().toString() : String("0.0.0.0")) + "\"" +
          ",\"apSsid\":\"" + String(AP_SSID) + "\"" +
          ",\"apIp\":\"" + WiFi.softAPIP().toString() + "\"},";
  json += "\"time\":{\"valid\":" + String(timeValid ? "true" : "false") +
          ",\"ntp\":" + String(ntpOk ? "true" : "false") +
          ",\"h\":" + String(h) + ",\"m\":" + String(m) + "},";
  json += "\"bms\":{\"valid\":" + String(bms.valid ? "true" : "false") +
          ",\"packV\":" + String(bms.packVolt, 2) +
          ",\"currA\":" + String(bms.currentA, 2) +
          ",\"pwrW\":" + String(bms.powerW, 1) +
          ",\"soc\":" + String(bms.socPct, 1) +
          ",\"minV\":" + String(bms.minCellV, 3) +
          ",\"maxV\":" + String(bms.maxCellV, 3) +
          ",\"minId\":" + String(bms.minCellIdx) +
          ",\"maxId\":" + String(bms.maxCellIdx) +
          ",\"cells\":" + cellsJson + "},";
  json += "\"senergy\":{\"online\":" + String(senergy.online ? "true" : "false") +
          ",\"lastStatus\":\"" + senergy.lastStatus + "\"" +
          ",\"pv1\":" + String(senergy.pv1PowerW, 1) +
          ",\"pv2\":" + String(senergy.pv2PowerW, 1) +
          ",\"batV\":" + String(senergy.batVolt, 2) +
          ",\"batA\":" + String(senergy.batCurrentA, 2) +
          ",\"batW\":" + String(senergy.batPowerW, 1) +
          ",\"gridW\":" + String(senergy.gridPowerW, 1) +
          ",\"loadW\":" + String(senergy.loadPowerW, 1) +
          ",\"tempC\":" + String(senergy.invTempC, 1) +
          ",\"errCount\":" + String(senergy.errCount) +
          ",\"lastWrite\":\"" + senergy.lastWriteResult + "\"" +
          ",\"regsText\":\"" + regsText + "\"},";
  json += "\"config\":{\"opMode\":" + String(g_opMode) +
          ",\"seasonMode\":" + String(g_seasonMode) +
          ",\"minSocDis\":" + String(g_minSocDischargePct) +
          ",\"rainMinSoc\":" + String(g_rainMinSocPct) +
          ",\"rainPvW\":" + String(g_rainLowPvThresholdW) +
          ",\"rainDisW\":" + String(g_rainDischargePowerW) +
          ",\"policyLabel\":\"" + g_activePolicyLabel + "\"" +
          ",\"chgV\":" + String(g_chargeTargetVolt, 1) +
          ",\"disV\":" + String(g_dischargeCutoffVolt, 1) +
          ",\"chgA\":" + String(g_maxChargeCurrentA, 0) +
          ",\"disA\":" + String(g_maxDischargeCurrentA, 0) +
          ",\"defDisW\":" + String(g_defaultDischargePowerW) +
          ",\"gridExpW\":" + String(g_gridExportLimitW) +
          ",\"activeSlot\":" + String(activeSlot) +
          ",\"activeDisW\":" + String(activeDisW) +
          ",\"s1\":{\"en\":" + String(g_sched1.enabled ? "true" : "false") +
          ",\"sh\":" + String(g_sched1.startHour) + ",\"sm\":" + String(g_sched1.startMin) +
          ",\"eh\":" + String(g_sched1.endHour) + ",\"em\":" + String(g_sched1.endMin) +
          ",\"w\":" + String(g_sched1.powerW) + "}" +
          ",\"s2\":{\"en\":" + String(g_sched2.enabled ? "true" : "false") +
          ",\"sh\":" + String(g_sched2.startHour) + ",\"sm\":" + String(g_sched2.startMin) +
          ",\"eh\":" + String(g_sched2.endHour) + ",\"em\":" + String(g_sched2.endMin) +
          ",\"w\":" + String(g_sched2.powerW) + "}" +
          ",\"rsBaud\":" + String(g_rs485Baud) +
          ",\"rsId\":" + String(g_rs485SlaveId) +
          ",\"rsReg\":" + String(g_rs485BaseReg) +
          ",\"rsCnt\":" + String(g_rs485RegCount) +
          ",\"rsFc\":" + String(g_rs485FuncCode) + "}";
  json += "}";

  server.send(200, "application/json; charset=utf-8", json);
}

void handleApiLimits() {
  if (server.hasArg("seasonMode")) g_seasonMode = (uint8_t)constrain(server.arg("seasonMode").toInt(), 0, 1);
  if (server.hasArg("rainMinSoc")) g_rainMinSocPct = (uint8_t)constrain(server.arg("rainMinSoc").toInt(), 5, 95);
  if (server.hasArg("rainDisW")) g_rainDischargePowerW = (uint16_t)constrain(server.arg("rainDisW").toInt(), 0, 4500);
  if (server.hasArg("rainPvW")) g_rainLowPvThresholdW = (uint16_t)constrain(server.arg("rainPvW").toInt(), 0, 4500);
  if (server.hasArg("minSocDis")) g_minSocDischargePct = (uint8_t)constrain(server.arg("minSocDis").toInt(), 0, 85);

  if (server.hasArg("s1En")) g_sched1.enabled = (server.arg("s1En").toInt() != 0);
  if (server.hasArg("s1Sh")) g_sched1.startHour = (uint8_t)constrain(server.arg("s1Sh").toInt(), 0, 23);
  if (server.hasArg("s1Sm")) g_sched1.startMin = (uint8_t)constrain(server.arg("s1Sm").toInt(), 0, 59);
  if (server.hasArg("s1Eh")) g_sched1.endHour = (uint8_t)constrain(server.arg("s1Eh").toInt(), 0, 23);
  if (server.hasArg("s1Em")) g_sched1.endMin = (uint8_t)constrain(server.arg("s1Em").toInt(), 0, 59);
  if (server.hasArg("s1W"))  g_sched1.powerW = (uint16_t)constrain(server.arg("s1W").toInt(), 0, 4500);

  if (server.hasArg("s2En")) g_sched2.enabled = (server.arg("s2En").toInt() != 0);
  if (server.hasArg("s2Sh")) g_sched2.startHour = (uint8_t)constrain(server.arg("s2Sh").toInt(), 0, 23);
  if (server.hasArg("s2Sm")) g_sched2.startMin = (uint8_t)constrain(server.arg("s2Sm").toInt(), 0, 59);
  if (server.hasArg("s2Eh")) g_sched2.endHour = (uint8_t)constrain(server.arg("s2Eh").toInt(), 0, 23);
  if (server.hasArg("s2Em")) g_sched2.endMin = (uint8_t)constrain(server.arg("s2Em").toInt(), 0, 59);
  if (server.hasArg("s2W"))  g_sched2.powerW = (uint16_t)constrain(server.arg("s2W").toInt(), 0, 4500);

  if (server.hasArg("defDisW")) g_defaultDischargePowerW = (uint16_t)constrain(server.arg("defDisW").toInt(), 0, 4500);
  if (server.hasArg("gridExpW")) g_gridExportLimitW = (uint16_t)constrain(server.arg("gridExpW").toInt(), 0, 4500);
  if (server.hasArg("opMode")) g_opMode = (uint8_t)constrain(server.arg("opMode").toInt(), 0, 2);
  if (server.hasArg("chgV")) g_chargeTargetVolt = constrain(server.arg("chgV").toFloat(), 24.0f, 29.2f);
  if (server.hasArg("disV")) g_dischargeCutoffVolt = constrain(server.arg("disV").toFloat(), 20.0f, 26.0f);
  if (server.hasArg("chgA")) g_maxChargeCurrentA = constrain(server.arg("chgA").toFloat(), 0.0f, 200.0f);
  if (server.hasArg("disA")) g_maxDischargeCurrentA = constrain(server.arg("disA").toFloat(), 0.0f, 200.0f);

  saveSettingsToNvs();
  publishBmsToCan();
  server.send(200, "text/plain; charset=utf-8", "Da luu cau hinh & ghi NVS!");
}

void handleApiTime() {
  g_manualHour = (uint8_t)constrain(server.arg("h").toInt(), 0, 23);
  g_manualMin  = (uint8_t)constrain(server.arg("m").toInt(), 0, 59);
  g_manualBaseMs = millis();
  g_manualTimeSet = true;
  server.send(200, "text/plain; charset=utf-8",
              "Da dat gio tay: " + String(g_manualHour) + ":" + String(g_manualMin));
}

void handleApiRs485Config() {
  if (server.hasArg("rsBaud")) {
    uint32_t nb = (uint32_t)server.arg("rsBaud").toInt();
    if (nb != g_rs485Baud) applyRs485Baud(nb);
  }
  if (server.hasArg("rsId")) g_rs485SlaveId = (uint8_t)constrain(server.arg("rsId").toInt(), 1, 247);
  if (server.hasArg("rsReg")) g_rs485BaseReg = (uint16_t)constrain(server.arg("rsReg").toInt(), 0, 65535);
  if (server.hasArg("rsCnt")) g_rs485RegCount = (uint16_t)constrain(server.arg("rsCnt").toInt(), 1, 64);
  if (server.hasArg("rsFc")) {
    int fc = server.arg("rsFc").toInt();
    g_rs485FuncCode = (fc == 4) ? 4 : 3;
  }
  saveSettingsToNvs();
  pollSenergyRs485();
  server.send(200, "text/plain; charset=utf-8", senergy.lastStatus);
}

void handleApiRs485Write() {
  uint16_t reg = (uint16_t)constrain(server.arg("reg").toInt(), 0, 65535);
  uint16_t val = (uint16_t)constrain(server.arg("val").toInt(), 0, 65535);
  rs485WriteSingleReg(g_rs485SlaveId, reg, val);
  server.send(200, "text/plain; charset=utf-8", senergy.lastWriteResult);
}

void initOta() {
  ArduinoOTA.setHostname(MDNS_HOST);
  ArduinoOTA.onStart([]() {
    Serial.println("[ArduinoOTA] Bat dau cap nhat...");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("[ArduinoOTA] Hoan tat!");
  });
  ArduinoOTA.onError([](ota_error_t err) {
    Serial.printf("[ArduinoOTA] Loi: %u\n", err);
  });
  ArduinoOTA.begin();
}

void startLocalSoftAp() {
  WiFi.softAPConfig(AP_LOCAL_IP, AP_GATEWAY_IP, AP_SUBNET_MASK);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[AP] WiFi noi bo '%s' (%s) - IP: %s\n",
                AP_SSID, ok ? "OK" : "LOI", WiFi.softAPIP().toString().c_str());
}

void startNetworkServicesIfConnected() {
  if (WiFi.status() == WL_CONNECTED) {
    g_activeWifiSsid = WiFi.SSID();
    if (!g_netServicesReady) {
      Serial.printf("[WiFi] Ket noi '%s' thanh cong, IP: %s\n",
                    g_activeWifiSsid.c_str(), WiFi.localIP().toString().c_str());
      configTime(GMT_OFFSET_SEC, 0, NTP_SERVER_1, NTP_SERVER_2);
      if (MDNS.begin(MDNS_HOST)) {
        Serial.printf("[mDNS] http://%s.local\n", MDNS_HOST);
      }
      initOta();
      g_netServicesReady = true;
    }
  } else {
    g_activeWifiSsid = "";
    g_netServicesReady = false;
  }
}

bool tryConnectSingleWifi(const char* ssid, const char* pass, uint32_t timeoutMs) {
  if (ssid == nullptr || strlen(ssid) == 0) return false;
  Serial.printf("[WiFi] Thu ket noi: %s\n", ssid);
  WiFi.disconnect(false);
  WiFi.begin(ssid, pass);

  uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startMs < timeoutMs) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    startNetworkServicesIfConnected();
    return true;
  }
  return false;
}

void maintainDualWifi() {
  if (WiFi.status() == WL_CONNECTED) {
    startNetworkServicesIfConnected();
    return;
  }

  static uint32_t lastAttemptMs = 0;
  static uint8_t nextSlot = 0;
  uint32_t now = millis();
  if (lastAttemptMs != 0 && (now - lastAttemptMs < 8000)) {
    return;
  }
  lastAttemptMs = now;

  if (nextSlot == 0) {
    if (!tryConnectSingleWifi(WIFI_SSID_1, WIFI_PASS_1, 7000)) {
      nextSlot = 1;
      tryConnectSingleWifi(WIFI_SSID_2, WIFI_PASS_2, 7000);
    }
  } else {
    if (!tryConnectSingleWifi(WIFI_SSID_2, WIFI_PASS_2, 7000)) {
      nextSlot = 0;
      tryConnectSingleWifi(WIFI_SSID_1, WIFI_PASS_1, 7000);
    }
  }
}

void initWifiAndWeb() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  startLocalSoftAp();

  if (!tryConnectSingleWifi(WIFI_SSID_1, WIFI_PASS_1, 7000)) {
    tryConnectSingleWifi(WIFI_SSID_2, WIFI_PASS_2, 7000);
  }

  server.on("/", handleRoot);
  server.on("/ota", handleOtaPage);
  server.on("/ota/upload", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.on("/api/status", handleApiStatus);
  server.on("/api/limits", HTTP_POST, handleApiLimits);
  server.on("/api/time", HTTP_POST, handleApiTime);
  server.on("/api/rs485/config", HTTP_POST, handleApiRs485Config);
  server.on("/api/rs485/write", HTTP_POST, handleApiRs485Write);
  server.begin();
}

// =========================================================================
// 9. SETUP & LOOP CHÍNH
// =========================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Senergy 4kW RS485 + WiFi Noi Bo (AP) + Mua Nang/Mua + OTA ===");

  loadSettingsFromNvs();
  applyRs485Baud(g_rs485Baud);
  initCanBus();
  initWifiAndWeb();

  if (USE_BLE) {
    initJkBle();
  }
}

void loop() {
  uint32_t now = millis();
  server.handleClient();
  maintainDualWifi();
  if (WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
  }

  if (USE_BLE) {
    if (doConnect) {
      doConnect = false;
      if (!connectToJkBle()) {
        startJkBleScan(5);
      }
    } else if (!bleConnected && !bleScanning) {
      startJkBleScan(5);
    }
  }

  if (now - lastRs485PollMs >= 1500) {
    lastRs485PollMs = now;
    pollSenergyRs485();
  }

  if (now - lastCanTxMs >= CAN_SEND_INTERVAL_MS) {
    lastCanTxMs = now;
    publishBmsToCan();
  }

  if (now - lastLogMs >= 3000) {
    lastLogMs = now;
    uint8_t slot = 0;
    uint16_t disW = computeDynamicDischargePowerW(slot);
    Serial.printf("STA=%s (%s) | AP=%s | BMS=%.2fV %.1fA SOC=%.0f%% | %s (%uW)\n",
                  g_activeWifiSsid.length() > 0 ? g_activeWifiSsid.c_str() : "OFF",
                  WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "0.0.0.0",
                  WiFi.softAPIP().toString().c_str(),
                  bms.packVolt, bms.currentA, bms.socPct,
                  g_activePolicyLabel.c_str(), disW);
  }
}
