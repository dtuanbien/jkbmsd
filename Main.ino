#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <HardwareSerial.h>
#include <driver/twai.h>
#include <time.h>
#include <math.h>

// Sua YOUR_PASS_TUAN_BIEN thanh mat khau that cua Wi-Fi TUAN BIEN
const char* DEFAULT_SSID = "TUAN BIEN";
const char* DEFAULT_PASS = "YOUR_PASS_TUAN_BIEN";
const char* DEFAULT_AP_SSID = "Senergy-4K-ESP32";
const char* DEFAULT_AP_PASS = "12345678";

// IP tinh 192.168.5.2 chi ap dung khi ket noi mang nha TUAN BIEN; mang khac tu dong DHCP
IPAddress STATIC_LOCAL_IP(192, 168, 5, 2);
IPAddress STATIC_GATEWAY(192, 168, 5, 1);
IPAddress STATIC_SUBNET(255, 255, 255, 0);
IPAddress STATIC_DNS1(8, 8, 8, 8);
IPAddress STATIC_DNS2(1, 1, 1, 1);

#define RS485_RX 27
#define RS485_TX 26
HardwareSerial SerialInv(1);

#define BMS_RX 16
#define BMS_TX 17
HardwareSerial SerialBMS(2);

#define CAN_TX GPIO_NUM_5
#define CAN_RX GPIO_NUM_4

WebServer server(80);
Preferences prefs;
volatile bool otaUploading = false;
bool mdnsStarted = false;

struct SystemConfig {
  String wifi_ssid;
  String wifi_pass;
  String ap_ssid;
  String ap_pass;
  uint8_t modbus_id;
  uint16_t scan_addr;
  uint8_t scan_count;
  uint16_t pv_reg_addr;
  uint8_t pv_func;

  uint8_t idx_grid;
  float scale_grid;
  uint8_t idx_load;
  float scale_load;
  uint8_t idx_pv;
  float scale_pv;

  float max_charge_a;
  float max_discharge_a;
  int grid_export_w;
  uint16_t export_reg_addr;
  uint8_t dis1_en;
  uint8_t dis1_sh, dis1_sm, dis1_eh, dis1_em;
  int dis1_w;

  uint8_t dis2_en;
  uint8_t dis2_sh, dis2_sm, dis2_eh, dis2_em;
  int dis2_w;
} cfg;

uint16_t rawRegs[64] = {0};
uint16_t lastScan03[64] = {0};
uint16_t lastScan04[64] = {0};
uint16_t lastScanStartAddr = 0;
uint8_t lastScanCount = 0;
bool hasPrevScan = false;

float invGridW = 0.0f;
float invLoadW = 0.0f;
float invPvRawW = 0.0f;
float invPvEffW = 0.0f;
float invTemp = 0.0f;
uint32_t rs485TxCount = 0;
uint32_t rs485OkCount = 0;
bool rs485Ok = false;
String lastRawRxHex = "Chua co khung";
String scanResultText = "Chua do thanh ghi";
String writeResultText = "Chua ghi thanh ghi";

float cellV[8] = {0, 0, 0, 0, 0, 0, 0, 0};
float batVoltage = 0.0f;
float batCurrent = 0.0f;
float batSoc = 0.0f;
float batTemp = 0.0f;
bool mosCharge = true;
bool mosDischarge = true;
bool bmsOk = false;
bool bmsCurrentFromUart = false;
unsigned long lastBmsMs = 0;
uint32_t bmsFrameCount = 0;

float weatherTempC = NAN;
bool weatherOk = false;
unsigned long lastWeatherMs = 0;
bool ntpConfigured = false;
unsigned long lastWifiRetryMs = 0;

uint32_t canTxCount = 0;
uint32_t canErrCount = 0;
bool canOk = false;

float kwhPv = 0.0f, kwhChg = 0.0f, kwhDis = 0.0f, kwhBuy = 0.0f, kwhSell = 0.0f, kwhLoad = 0.0f;
unsigned long lastEnergyMs = 0;
unsigned long lastEnergySaveMs = 0;
int lastDay = -1;

struct SenCalStore {
  uint8_t magic;
  uint8_t savedMonth;
  uint16_t savedYear;
  uint32_t totalPv10;
  uint16_t dayPv10[31];
  uint16_t monthPv10[12];
};
SenCalStore senCal = {0};

int daysInMonthIno(int y, int m) {
  if (m < 1 || m > 12) return 31;
  if (m == 2) {
    bool leap = (y % 400 == 0) || ((y % 4 == 0) && (y % 100 != 0));
    return leap ? 29 : 28;
  }
  if (m == 4 || m == 6 || m == 9 || m == 11) return 30;
  return 31;
}

float sanitizeBmsCurrent(float rawA) {
  if (fabs(rawA) < 0.25f) return 0.0f;
  return rawA;
}

void initDefaultConfig() {
  cfg.wifi_ssid = DEFAULT_SSID;
  cfg.wifi_pass = DEFAULT_PASS;
  cfg.ap_ssid = DEFAULT_AP_SSID;
  cfg.ap_pass = DEFAULT_AP_PASS;
  cfg.modbus_id = 1;
  cfg.scan_addr = 0x1300;
  cfg.scan_count = 32;
  cfg.pv_reg_addr = 0x1013;
  cfg.pv_func = 0x03;
  cfg.idx_grid = 1;
  cfg.scale_grid = 0.1f;
  cfg.idx_load = 11;
  cfg.scale_load = 0.1f;
  cfg.idx_pv = 0;
  cfg.scale_pv = 0.1f;
  cfg.max_charge_a = 40.0f;
  cfg.max_discharge_a = 100.0f;
  cfg.grid_export_w = 0;
  cfg.dis1_en = 0; cfg.dis1_sh = 17; cfg.dis1_sm = 0; cfg.dis1_eh = 22; cfg.dis1_em = 0; cfg.dis1_w = 1500;
  cfg.dis2_en = 0; cfg.dis2_sh = 22; cfg.dis2_sm = 0; cfg.dis2_eh = 6;  cfg.dis2_em = 0; cfg.dis2_w = 500;
}

void loadConfig() {
  initDefaultConfig();
  prefs.begin("senergy_cfg", true);
  cfg.wifi_ssid = prefs.getString("ssid", DEFAULT_SSID);
  cfg.wifi_pass = prefs.getString("pass", DEFAULT_PASS);
  cfg.ap_ssid = prefs.getString("ap_ssid", DEFAULT_AP_SSID);
  cfg.ap_pass = prefs.getString("ap_pass", DEFAULT_AP_PASS);
  cfg.modbus_id = prefs.getUChar("mb_id", 1);
  cfg.scan_addr = prefs.getUShort("sc_addr", 0x1300);
  cfg.scan_count = prefs.getUChar("sc_cnt", 32);
  cfg.pv_reg_addr = prefs.getUShort("pv_reg", 0x1300);
  cfg.pv_func = prefs.getUChar("pv_fn", 0x03);
  cfg.idx_grid = prefs.getUChar("i_grid", 1);
  cfg.scale_grid = prefs.getFloat("s_grid", 0.1f);
  cfg.idx_load = prefs.getUChar("i_load", 11);
  cfg.scale_load = prefs.getFloat("s_load", 0.1f);
  cfg.idx_pv = prefs.getUChar("i_pv", 0);
  cfg.scale_pv = prefs.getFloat("s_pv", 0.1f);
  cfg.max_charge_a = prefs.getFloat("chg_a", 40.0f);
  cfg.max_discharge_a = prefs.getFloat("dis_a", 100.0f);
  cfg.grid_export_w = prefs.getInt("g_exp_w", 0);
  cfg.dis1_en = prefs.getUChar("d1_en", 1);
  cfg.dis1_sh = prefs.getUChar("d1_sh", 17); cfg.dis1_sm = prefs.getUChar("d1_sm", 30);
  cfg.dis1_eh = prefs.getUChar("d1_eh", 22); cfg.dis1_em = prefs.getUChar("d1_em", 0);
  cfg.dis1_w  = prefs.getInt("d1_w", 1500);

  cfg.dis2_en = prefs.getUChar("d2_en", 1);
  cfg.dis2_sh = prefs.getUChar("d2_sh", 22); cfg.dis2_sm = prefs.getUChar("d2_sm", 0);
  cfg.dis2_eh = prefs.getUChar("d2_eh", 6);  cfg.dis2_em = prefs.getUChar("d2_em", 0);
  cfg.dis2_w  = prefs.getInt("d2_w", 500);

  kwhPv = prefs.getFloat("k_pv", 0.0f);
  kwhChg = prefs.getFloat("k_chg", 0.0f);
  kwhDis = prefs.getFloat("k_dis", 0.0f);
  kwhBuy = prefs.getFloat("k_buy", 0.0f);
  kwhSell = prefs.getFloat("k_sell", 0.0f);
  kwhLoad = prefs.getFloat("k_load", 0.0f);
  lastDay = prefs.getInt("k_day", -1);
  prefs.end();

  String defPassStr = String(DEFAULT_PASS);
  if (defPassStr != "YOUR_PASS_TUAN_BIEN" && defPassStr.length() > 0 && cfg.wifi_pass == "YOUR_PASS_TUAN_BIEN") {
    cfg.wifi_ssid = DEFAULT_SSID;
    cfg.wifi_pass = DEFAULT_PASS;
    prefs.begin("senergy_cfg", false);
    prefs.putString("ssid", cfg.wifi_ssid);
    prefs.putString("pass", cfg.wifi_pass);
    prefs.end();
  }
}

void saveConfig() {
  prefs.begin("senergy_cfg", false);
  prefs.putString("ssid", cfg.wifi_ssid);
  prefs.putString("pass", cfg.wifi_pass);
  prefs.putString("ap_ssid", cfg.ap_ssid);
  prefs.putString("ap_pass", cfg.ap_pass);
  prefs.putUChar("mb_id", cfg.modbus_id);
  prefs.putUShort("sc_addr", cfg.scan_addr);
  prefs.putUChar("sc_cnt", cfg.scan_count);
  prefs.putUShort("pv_reg", cfg.pv_reg_addr);
  prefs.putUChar("pv_fn", cfg.pv_func);
  prefs.putUChar("i_grid", cfg.idx_grid);
  prefs.putFloat("s_grid", cfg.scale_grid);
  prefs.putUChar("i_load", cfg.idx_load);
  prefs.putFloat("s_load", cfg.scale_load);
  prefs.putUChar("i_pv", cfg.idx_pv);
  prefs.putFloat("s_pv", cfg.scale_pv);
  prefs.putFloat("chg_a", cfg.max_charge_a);
  prefs.putFloat("dis_a", cfg.max_discharge_a);
  prefs.putInt("g_exp_w", cfg.grid_export_w);
  prefs.putUChar("d1_en", cfg.dis1_en);
  prefs.putUChar("d1_sh", cfg.dis1_sh); prefs.putUChar("d1_sm", cfg.dis1_sm);
  prefs.putUChar("d1_eh", cfg.dis1_eh); prefs.putUChar("d1_em", cfg.dis1_em);
  prefs.putInt("d1_w", cfg.dis1_w);

  prefs.putUChar("d2_en", cfg.dis2_en);
  prefs.putUChar("d2_sh", cfg.dis2_sh); prefs.putUChar("d2_sm", cfg.dis2_sm);
  prefs.putUChar("d2_eh", cfg.dis2_eh); prefs.putUChar("d2_em", cfg.dis2_em);
  prefs.putInt("d2_w", cfg.dis2_w);
  prefs.end();
}

void startSoftApIfConfigured() {
  String apName = cfg.ap_ssid;
  apName.trim();
  if (apName.length() == 0) apName = DEFAULT_AP_SSID;

  String apKey = cfg.ap_pass;
  if (apKey.length() >= 8) {
    WiFi.softAP(apName.c_str(), apKey.c_str());
  } else {
    WiFi.softAP(apName.c_str());
  }
}

void startMdnsIfNeeded() {
  if (!mdnsStarted && WiFi.status() == WL_CONNECTED) {
    if (MDNS.begin("senergy")) {
      MDNS.addService("http", "tcp", 80);
      mdnsStarted = true;
    }
  }
}

void fetchWeatherTemp() {
  if (WiFi.status() != WL_CONNECTED) {
    weatherOk = false;
    return;
  }
  HTTPClient http;
  http.setTimeout(3500);
  const char* url = "http://api.open-meteo.com/v1/forecast?latitude=15.05&longitude=108.85&current=temperature_2m&timezone=Asia%2FBangkok";
  if (http.begin(url)) {
    int code = http.GET();
    if (code > 0) {
      String body = http.getString();
      int curIdx = body.indexOf("\"current\":");
      if (curIdx >= 0) {
        int tIdx = body.indexOf("\"temperature_2m\":", curIdx);
        if (tIdx >= 0) {
          int colonIdx = body.indexOf(":", tIdx);
          if (colonIdx >= 0) {
            float val = body.substring(colonIdx + 1).toFloat();
            if (val > -20.0f && val < 60.0f) {
              weatherTempC = val;
              weatherOk = true;
              lastWeatherMs = millis();
              http.end();
              return;
            }
          }
        }
      }
    }
    http.end();
  }
  if (millis() - lastWeatherMs > 3600000) {
    weatherOk = false;
  }
}

void startStaConnect() {
  String ssid = cfg.wifi_ssid;
  ssid.trim();
  if (ssid.length() == 0) return;

  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);

  if (ssid.equalsIgnoreCase(DEFAULT_SSID)) {
    WiFi.config(STATIC_LOCAL_IP, STATIC_GATEWAY, STATIC_SUBNET, STATIC_DNS1, STATIC_DNS2);
  } else {
    WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);
  }

  if (cfg.wifi_pass.length() > 0 && cfg.wifi_pass != "YOUR_PASS_TUAN_BIEN") {
    WiFi.begin(ssid.c_str(), cfg.wifi_pass.c_str());
  } else {
    WiFi.begin(ssid.c_str());
  }
  lastWifiRetryMs = millis();
}

void connectWiFiModes() {
  mdnsStarted = false;
  WiFi.mode(WIFI_AP_STA);
  delay(80);
  startSoftApIfConfigured();
  startStaConnect();

  unsigned long tStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - tStart < 6000) {
    server.handleClient();
    delay(200);
  }

  if (WiFi.status() == WL_CONNECTED) {
    startMdnsIfNeeded();
    if (!ntpConfigured) {
      configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
      ntpConfigured = true;
      fetchWeatherTemp();
    }
  }
}

void maintainWiFiSta() {
  if (otaUploading) return;
  if (WiFi.status() == WL_CONNECTED) {
    startMdnsIfNeeded();
    if (!ntpConfigured) {
      configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
      ntpConfigured = true;
    }
    return;
  }
  mdnsStarted = false;
  unsigned long now = millis();
  if (now - lastWifiRetryMs >= 15000) {
    WiFi.disconnect();
    delay(50);
    startStaConnect();
  }
}

String formatHexBytes(const uint8_t* buf, size_t len) {
  String s = "[";
  for (size_t i = 0; i < len; i++) {
    if (buf[i] < 0x10) s += "0";
    s += String(buf[i], HEX);
    if (i + 1 < len) s += " ";
  }
  s += "]";
  s.toUpperCase();
  return s;
}

uint16_t modbusCRC(const uint8_t* buf, size_t len) {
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

bool readModbusRegisters(uint8_t id, uint8_t func, uint16_t startAddr, uint16_t count, uint16_t* dest) {
  while (SerialInv.available()) SerialInv.read();

  uint8_t frame[8];
  frame[0] = id;
  frame[1] = func;
  frame[2] = (startAddr >> 8) & 0xFF;
  frame[3] = startAddr & 0xFF;
  frame[4] = (count >> 8) & 0xFF;
  frame[5] = count & 0xFF;
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  rs485TxCount++;
  SerialInv.write(frame, 8);
  SerialInv.flush();

  size_t expectedBytes = 5 + count * 2;
  uint8_t rxBuf[160];
  size_t rxLen = 0;
  unsigned long t0 = millis();

  while (millis() - t0 < 220) {
    while (SerialInv.available() && rxLen < sizeof(rxBuf)) {
      rxBuf[rxLen++] = SerialInv.read();
    }
    if (rxLen >= expectedBytes) break;
    delay(2);
  }

  if (rxLen > 0) {
    lastRawRxHex = "RX(" + String(rxLen) + "B @ 9600bps): " + formatHexBytes(rxBuf, rxLen);
  }

  if (rxLen >= 5 && rxBuf[0] == id && rxBuf[1] == func) {
    uint16_t rxCrc = rxBuf[rxLen - 2] | (rxBuf[rxLen - 1] << 8);
    if (rxCrc == modbusCRC(rxBuf, rxLen - 2)) {
      rs485OkCount++;
      rs485Ok = true;
      for (uint16_t i = 0; i < count && (3 + i * 2 + 1) < rxLen - 2; i++) {
        dest[i] = (rxBuf[3 + i * 2] << 8) | rxBuf[3 + i * 2 + 1];
      }
      return true;
    }
  }
  return false;
}

bool writeSingleRegister06(uint8_t id, uint16_t regAddr, uint16_t regVal) {
  while (SerialInv.available()) SerialInv.read();

  uint8_t frame[8];
  frame[0] = id;
  frame[1] = 0x06;
  frame[2] = (regAddr >> 8) & 0xFF;
  frame[3] = regAddr & 0xFF;
  frame[4] = (regVal >> 8) & 0xFF;
  frame[5] = regVal & 0xFF;
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  rs485TxCount++;
  SerialInv.write(frame, 8);
  SerialInv.flush();

  uint8_t rxBuf[32];
  size_t rxLen = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 250) {
    while (SerialInv.available() && rxLen < sizeof(rxBuf)) {
      rxBuf[rxLen++] = SerialInv.read();
    }
    if (rxLen >= 8) break;
    delay(2);
  }

  if (rxLen >= 8 && rxBuf[0] == id && rxBuf[1] == 0x06) {
    uint16_t rxCrc = rxBuf[6] | (rxBuf[7] << 8);
    if (rxCrc == modbusCRC(rxBuf, 6)) {
      rs485OkCount++;
      rs485Ok = true;
      return true;
    }
  }
  return false;
}

bool writeMultiRegisters10(uint8_t id, uint16_t startAddr, const uint16_t* vals, uint16_t count) {
  if (count == 0 || count > 8) return false;
  while (SerialInv.available()) SerialInv.read();

  size_t len = 7 + count * 2;
  uint8_t frame[40];
  frame[0] = id;
  frame[1] = 0x10;
  frame[2] = (startAddr >> 8) & 0xFF;
  frame[3] = startAddr & 0xFF;
  frame[4] = (count >> 8) & 0xFF;
  frame[5] = count & 0xFF;
  frame[6] = (uint8_t)(count * 2);
  for (uint16_t i = 0; i < count; i++) {
    frame[7 + i * 2] = (vals[i] >> 8) & 0xFF;
    frame[8 + i * 2] = vals[i] & 0xFF;
  }
  uint16_t crc = modbusCRC(frame, len);
  frame[len] = crc & 0xFF;
  frame[len + 1] = (crc >> 8) & 0xFF;

  rs485TxCount++;
  SerialInv.write(frame, len + 2);
  SerialInv.flush();

  uint8_t rxBuf[32];
  size_t rxLen = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 250) {
    while (SerialInv.available() && rxLen < sizeof(rxBuf)) {
      rxBuf[rxLen++] = SerialInv.read();
    }
    if (rxLen >= 8) break;
    delay(2);
  }

  if (rxLen >= 8 && rxBuf[0] == id && rxBuf[1] == 0x10) {
    uint16_t rxCrc = rxBuf[6] | (rxBuf[7] << 8);
    if (rxCrc == modbusCRC(rxBuf, 6)) {
      rs485OkCount++;
      rs485Ok = true;
      return true;
    }
  }
  return false;
}

bool isInTimeWindow(int nowM, int startM, int endM) {
  return (startM <= endM) ? (nowM >= startM && nowM < endM) : (nowM >= startM || nowM < endM);
}

float getActiveDischargeAmps(int* outAllowedW = nullptr) {
  float vRef = (bmsOk && batVoltage > 18.0f) ? batVoltage : 26.0f;
  int allowW = 0;

  struct tm ti;
  if (getLocalTime(&ti, 10)) {
    int nowM = ti.tm_hour * 60 + ti.tm_min;
    if (cfg.dis1_en && cfg.dis1_w > 0 && isInTimeWindow(nowM, cfg.dis1_sh * 60 + cfg.dis1_sm, cfg.dis1_eh * 60 + cfg.dis1_em)) {
      allowW = cfg.dis1_w;
    } else if (cfg.dis2_en && cfg.dis2_w > 0 && isInTimeWindow(nowM, cfg.dis2_sh * 60 + cfg.dis2_sm, cfg.dis2_eh * 60 + cfg.dis2_em)) {
      allowW = cfg.dis2_w;
    }
  } else {
    if (cfg.dis1_en && cfg.dis1_w > 0) allowW = cfg.dis1_w;
  }

  if (bmsOk && batSoc <= 15.0f) allowW = 0;
  float disA = constrain((float)allowW / vRef, 0.0f, 150.0f);
  if (outAllowedW) *outAllowedW = allowW;
  return disA;
}

void pollSenergy() {
  uint16_t buf[16] = {0};
  if (readModbusRegisters(cfg.modbus_id, 0x03, 0x1300, 16, buf)) {
    for (int i = 0; i < 16; i++) rawRegs[i] = buf[i];
    int16_t sGrid = (int16_t)rawRegs[cfg.idx_grid < 16 ? cfg.idx_grid : 1];
    uint16_t uLoad = rawRegs[cfg.idx_load < 16 ? cfg.idx_load : 11];
    invGridW = sGrid * cfg.scale_grid;
    invLoadW = uLoad * cfg.scale_load;

    if (cfg.pv_reg_addr >= 0x1300 && cfg.pv_reg_addr < 0x1310) {
      uint8_t pIdx = (uint8_t)(cfg.pv_reg_addr - 0x1300);
      invPvRawW = (float)rawRegs[pIdx] * cfg.scale_pv;
    } else {
      uint16_t pvSingle = 0;
      if (readModbusRegisters(cfg.modbus_id, cfg.pv_func == 0x04 ? 0x04 : 0x03, cfg.pv_reg_addr, 1, &pvSingle)) {
        invPvRawW = (float)pvSingle * cfg.scale_pv;
      }
    }
  }
  invPvEffW = (invPvRawW > 2.0f) ? invPvRawW : 0.0f;
}

void runCustomScan() {
  uint8_t cnt = constrain(cfg.scan_count, 8, 64);
  uint16_t buf03[64] = {0};
  uint16_t buf04[64] = {0};
  bool ok03 = readModbusRegisters(cfg.modbus_id, 0x03, cfg.scan_addr, cnt, buf03);
  bool ok04 = readModbusRegisters(cfg.modbus_id, 0x04, cfg.scan_addr, cnt, buf04);

  bool sameRangeAsPrev = hasPrevScan && (lastScanStartAddr == cfg.scan_addr) && (lastScanCount == cnt);

  if (!ok03 && !ok04) {
    scanResultText = "Loi: 0x03 va 0x04 deu khong phan hoi tai 0x" + String(cfg.scan_addr, HEX);
    return;
  }

  String out = "0x" + String(cfg.scan_addr, HEX) + "..+" + String(cnt);
  if (ok03) {
    out += " [0x03]: ";
    int found03 = 0;
    for (uint8_t i = 0; i < cnt; i++) {
      int32_t diff = sameRangeAsPrev ? ((int32_t)buf03[i] - (int32_t)lastScan03[i]) : 0;
      if (buf03[i] != 0 || diff != 0) {
        out += "0x" + String(cfg.scan_addr + i, HEX) + "=" + String(buf03[i]);
        if (sameRangeAsPrev && diff != 0) {
          out += "(" + String(diff > 0 ? "+" : "") + String(diff) + ")";
        }
        out += " | ";
        found03++;
      }
    }
    if (found03 == 0) out += "0 | ";
  }

  if (ok04) {
    out += "[0x04]: ";
    int found04 = 0;
    for (uint8_t i = 0; i < cnt; i++) {
      int32_t diff = sameRangeAsPrev ? ((int32_t)buf04[i] - (int32_t)lastScan04[i]) : 0;
      if (buf04[i] != 0 || diff != 0) {
        out += "0x" + String(cfg.scan_addr + i, HEX) + "=" + String(buf04[i]);
        if (sameRangeAsPrev && diff != 0) {
          out += "(" + String(diff > 0 ? "+" : "") + String(diff) + ")";
        }
        out += " | ";
        found04++;
      }
    }
    if (found04 == 0) out += "0";
  }

  for (uint8_t i = 0; i < cnt; i++) {
    lastScan03[i] = buf03[i];
    lastScan04[i] = buf04[i];
  }
  lastScanStartAddr = cfg.scan_addr;
  lastScanCount = cnt;
  hasPrevScan = true;
  scanResultText = out;
}

void requestJkBms() {
  uint8_t cmd[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  SerialBMS.write(cmd, sizeof(cmd));

  uint8_t cmdNew[20] = {
    0xAA, 0x55, 0x90, 0xEB, 0x97, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x10
  };
  SerialBMS.write(cmdNew, sizeof(cmdNew));
}

void decodeJkNewFrame(const uint8_t* f, size_t len) {
  if (len < 120) return;
  float sumCellV = 0.0f;
  int validCells = 0;
  for (int c = 0; c < 8; c++) {
    size_t pos = 6 + c * 2;
    if (pos + 1 < len) {
      uint16_t mv = (uint16_t)f[pos] | ((uint16_t)f[pos + 1] << 8);
      if (mv > 2000 && mv < 4500) {
        cellV[c] = mv / 1000.0f;
        sumCellV += cellV[c];
        validCells++;
      }
    }
  }
  if (validCells == 8) {
    batVoltage = sumCellV;
  }

  if (len >= 138) {
    int32_t iMa = (int32_t)((uint32_t)f[118] | ((uint32_t)f[119] << 8) | ((uint32_t)f[120] << 16) | ((uint32_t)f[121] << 24));
    if (abs(iMa) < 300000) {
      batCurrent = sanitizeBmsCurrent(iMa / 1000.0f);
      bmsCurrentFromUart = true;
    }
    uint8_t socVal = f[129];
    if (socVal <= 100) {
      batSoc = (float)socVal;
    }
    mosCharge = (f[134] != 0);
    mosDischarge = (f[135] != 0);
  } else {
    mosCharge = true;
    mosDischarge = true;
  }

  bmsOk = true;
  bmsFrameCount++;
  lastBmsMs = millis();
}

void parseJkBms() {
  static uint8_t bmsBuf[320];
  static size_t idx = 0;
  static uint8_t mode = 0;

  while (SerialBMS.available()) {
    uint8_t b = SerialBMS.read();
    if (mode == 0) {
      if (idx == 0 && (b == 0x4E || b == 0xAA)) {
        bmsBuf[idx++] = b;
      } else if (idx == 1 && bmsBuf[0] == 0x4E && b == 0x57) {
        bmsBuf[idx++] = b;
        mode = 1;
      } else if (idx == 1 && bmsBuf[0] == 0xAA && b == 0x55) {
        bmsBuf[idx++] = b;
        mode = 2;
      } else {
        idx = 0;
      }
      continue;
    }

    bmsBuf[idx++] = b;
    if (idx >= sizeof(bmsBuf)) {
      idx = 0;
      mode = 0;
      continue;
    }

    if (mode == 1 && idx >= 4) {
      uint16_t frameLen = ((uint16_t)bmsBuf[2] << 8) | bmsBuf[3];
      if (frameLen > 300) { idx = 0; mode = 0; continue; }
      if (idx >= (size_t)(frameLen + 2)) {
        size_t p = 11;
        while (p + 2 < (size_t)(frameLen - 4)) {
          uint8_t tag = bmsBuf[p++];
          if (tag == 0x79) {
            uint8_t len = bmsBuf[p++];
            for (uint8_t c = 0; c < len / 3; c++) {
              uint8_t cNum = bmsBuf[p];
              uint16_t mv = ((uint16_t)bmsBuf[p + 1] << 8) | bmsBuf[p + 2];
              if (cNum >= 1 && cNum <= 8) cellV[cNum - 1] = mv / 1000.0f;
              p += 3;
            }
          } else if (tag == 0x80 || tag == 0x81 || tag == 0x82) {
            uint16_t tRaw = ((uint16_t)bmsBuf[p] << 8) | bmsBuf[p + 1];
            if (tag == 0x82) batTemp = (tRaw > 100) ? -(tRaw - 100.0f) : (float)tRaw;
            p += 2;
          } else if (tag == 0x83) {
            uint16_t vRaw = ((uint16_t)bmsBuf[p] << 8) | bmsBuf[p + 1];
            batVoltage = vRaw * 0.01f;
            p += 2;
          } else if (tag == 0x84) {
            uint16_t iRaw = ((uint16_t)bmsBuf[p] << 8) | bmsBuf[p + 1];
            float amp = (iRaw & 0x7FFF) * 0.01f;
            bool isCharging = (iRaw & 0x8000) != 0;
            batCurrent = sanitizeBmsCurrent(isCharging ? amp : -amp);
            bmsCurrentFromUart = true;
            p += 2;
          } else if (tag == 0x85) {
            batSoc = (float)bmsBuf[p];
            p += 1;
          } else if (tag == 0x87) {
            p += 2;
          } else if (tag == 0x89) {
            p += 4;
          } else if (tag == 0x8A || tag == 0x8B) {
            p += 2;
          } else if (tag == 0x8C) {
            uint16_t st = ((uint16_t)bmsBuf[p] << 8) | bmsBuf[p + 1];
            mosCharge = (st & 0x01) != 0;
            mosDischarge = (st & 0x02) != 0;
            p += 2;
          } else {
            break;
          }
        }
        bmsOk = true;
        bmsFrameCount++;
        lastBmsMs = millis();
        idx = 0;
        mode = 0;
      }
    } else if (mode == 2 && idx >= 300) {
      decodeJkNewFrame(bmsBuf, idx);
      idx = 0;
      mode = 0;
    }
  }
  if (millis() - lastBmsMs > 6000) {
    bmsOk = false;
    bmsCurrentFromUart = false;
  }
}

void setupCan() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 16;
  g_config.rx_queue_len = 16;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    if (twai_start() == ESP_OK) {
      canOk = true;
    }
  }
}

void recoverCanIfNeeded() {
  twai_status_info_t status_info;
  if (twai_get_status_info(&status_info) == ESP_OK) {
    if (status_info.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
      canOk = false;
    } else if (status_info.state == TWAI_STATE_STOPPED) {
      twai_start();
    } else if (status_info.state == TWAI_STATE_RUNNING) {
      canOk = true;
    }
  }
}

int lastSentExportW = -1;
unsigned long lastAutoExportMs = 0;

int getPvGridExportWatts() {
  if (cfg.grid_export_w <= 0 || invPvEffW <= 1.0f) return 0;

  int reserveBatW = (bmsOk && batSoc >= 98.0f) ? 20 : 250;
  int cleanSurplusW = (int)invPvEffW - (int)invLoadW - reserveBatW;

  if (cleanSurplusW < 30) return 0;
  int maxExp = (cfg.grid_export_w == 100) ? 4000 : cfg.grid_export_w;
  int targetW = (cleanSurplusW < maxExp) ? cleanSurplusW : maxExp;
  return (targetW / 10) * 10;
}

void syncSenergyExportRegister() {
  if (millis() - lastAutoExportMs < 8000) return;
  lastAutoExportMs = millis();

  int targetW = getPvGridExportWatts();
  if ((targetW == 0 && lastSentExportW != 0) || abs(targetW - lastSentExportW) >= 20) {
    if (writeSingleRegister06(cfg.modbus_id, 0x30BA, (uint16_t)targetW)) {
      lastSentExportW = targetW;
    }
  }
}

void sendPylonCanFrames() {
  recoverCanIfNeeded();
  if (!canOk) return;

  twai_message_t rxMsg;
  while (twai_receive(&rxMsg, 0) == ESP_OK) {
  }

  static unsigned long stuckDisStartMs = 0;
  static unsigned long canPauseUntilMs = 0;
  static bool canWasStopped = false;
  unsigned long nowMs = millis();

  if (nowMs < canPauseUntilMs) {
    if (!canWasStopped) {
      twai_stop();
      canWasStopped = true;
    }
    return;
  } else if (canWasStopped) {
    twai_start();
    canWasStopped = false;
  }

  float curDisCheck = getActiveDischargeAmps();
  if (bmsOk && curDisCheck > 1.0f && batSoc > 20.0f && invGridW > 90.0f && batCurrent > -2.0f && invPvRawW < 50.0f) {
    if (stuckDisStartMs == 0) stuckDisStartMs = nowMs;
    if (nowMs - stuckDisStartMs >= 30000) {
      canPauseUntilMs = nowMs + 5000;
      stuckDisStartMs = 0;
      return;
    }
  } else {
    stuckDisStartMs = 0;
  }

  float disLimitA = getActiveDischargeAmps(nullptr);
  float chgLimitA = (cfg.max_charge_a > 0.0f) ? cfg.max_charge_a : 0.0f;
  if (chgLimitA > 150.0f) chgLimitA = 150.0f;

  bool allowChg = (chgLimitA > 0.05f) && (!bmsOk || mosCharge);
  bool allowDis = (disLimitA > 0.05f) && (!bmsOk || mosDischarge);

  uint16_t chgV = (uint16_t)(28.4f * 10);
  uint16_t chgA = (uint16_t)((allowChg ? chgLimitA : 0.0f) * 10);
  uint16_t disA = (uint16_t)((allowDis ? disLimitA : 0.0f) * 10);
  uint16_t disV = (uint16_t)(24.8f * 10);

  twai_message_t msg351 = {};
  msg351.identifier = 0x351;
  msg351.data_length_code = 8;
  msg351.data[0] = chgV & 0xFF; msg351.data[1] = (chgV >> 8) & 0xFF;
  msg351.data[2] = chgA & 0xFF; msg351.data[3] = (chgA >> 8) & 0xFF;
  msg351.data[4] = disA & 0xFF; msg351.data[5] = (disA >> 8) & 0xFF;
  msg351.data[6] = disV & 0xFF; msg351.data[7] = (disV >> 8) & 0xFF;

  float vSend = (bmsOk && batVoltage > 15.0f) ? batVoltage : 26.4f;
  float iSend = bmsOk ? sanitizeBmsCurrent(batCurrent) : 0.0f;
  float tSend = bmsOk ? batTemp : 30.0f;
  int socSend = bmsOk ? constrain((int)batSoc, 0, 100) : 50;

  uint16_t socU = (uint16_t)socSend;
  uint16_t sohU = 100;
  twai_message_t msg355 = {};
  msg355.identifier = 0x355;
  msg355.data_length_code = 4;
  msg355.data[0] = socU & 0xFF; msg355.data[1] = (socU >> 8) & 0xFF;
  msg355.data[2] = sohU & 0xFF; msg355.data[3] = (sohU >> 8) & 0xFF;

  uint16_t v100 = (uint16_t)(vSend * 100);
  int16_t  i10  = (int16_t)(iSend * 10);
  int16_t  t10  = (int16_t)(tSend * 10);
  twai_message_t msg356 = {};
  msg356.identifier = 0x356;
  msg356.data_length_code = 6;
  msg356.data[0] = v100 & 0xFF; msg356.data[1] = (v100 >> 8) & 0xFF;
  msg356.data[2] = i10 & 0xFF;  msg356.data[3] = (i10 >> 8) & 0xFF;
  msg356.data[4] = t10 & 0xFF;  msg356.data[5] = (t10 >> 8) & 0xFF;

  twai_message_t msg359 = {};
  msg359.identifier = 0x359;
  msg359.data_length_code = 8;
  msg359.data[6] = 0x01;
  msg359.data[7] = 0x50;

  twai_message_t msg35C = {};
  msg35C.identifier = 0x35C;
  msg35C.data_length_code = 2;
  uint8_t flags35C = 0;
  if (allowChg) flags35C |= 0x80;
  if (allowDis) flags35C |= 0x40;
  msg35C.data[0] = flags35C;

  twai_message_t msg35E = {};
  msg35E.identifier = 0x35E;
  msg35E.data_length_code = 8;
  memcpy(msg35E.data, "PYLON   ", 8);

  twai_message_t msg35F = {};
  msg35F.identifier = 0x35F;
  msg35F.data_length_code = 8;
  msg35F.data[2] = 0x02;

  uint16_t capAh = 280;
  twai_message_t msg379 = {};
  msg379.identifier = 0x379;
  msg379.data_length_code = 8;
  msg379.data[0] = capAh & 0xFF;
  msg379.data[1] = (capAh >> 8) & 0xFF;

  twai_message_t* list[8] = {&msg351, &msg355, &msg356, &msg359, &msg35C, &msg35E, &msg35F, &msg379};
  for (int i = 0; i < 8; i++) {
    if (twai_transmit(list[i], pdMS_TO_TICKS(10)) == ESP_OK) {
      canTxCount++;
    } else {
      canErrCount++;
    }
    delay(2);
  }
}

void saveSenHist() {
  prefs.begin("senergy_cfg", false);
  prefs.putBytes("sen_cal", &senCal, sizeof(senCal));
  prefs.end();
}

void loadSenHist() {
  prefs.begin("senergy_cfg", true);
  bool ok = (prefs.getBytesLength("sen_cal") == sizeof(senCal));
  if (ok) prefs.getBytes("sen_cal", &senCal, sizeof(senCal));
  prefs.end();

  if (!ok || senCal.magic != 0xB2) {
    memset(&senCal, 0, sizeof(senCal));
    senCal.magic = 0xB2;
    senCal.savedMonth = 0;
    senCal.savedYear = 0;
    uint16_t initDay = (uint16_t)round(max(0.0f, kwhPv) * 10.0f);
    senCal.dayPv10[0] = initDay;
    senCal.monthPv10[0] = initDay;
    senCal.totalPv10 = initDay;
  }
}

void updateTodaySenHist(bool persistFlash) {
  struct tm tiH;
  if (!getLocalTime(&tiH, 10)) return;
  uint8_t d = (uint8_t)tiH.tm_mday;
  uint8_t m = (uint8_t)(tiH.tm_mon + 1);
  uint16_t y = (uint16_t)(tiH.tm_year + 1900);
  int dim = daysInMonthIno((int)y, (int)m);
  if (d < 1 || d > dim || m < 1 || m > 12 || y < 2024) return;

  uint16_t v10 = (uint16_t)round(max(0.0f, kwhPv) * 10.0f);
  bool changed = false;

  if (senCal.savedYear != 0 && senCal.savedYear != y) {
    memset(senCal.monthPv10, 0, sizeof(senCal.monthPv10));
    changed = true;
  }
  if (senCal.savedMonth != m || senCal.savedYear != y) {
    memset(senCal.dayPv10, 0, sizeof(senCal.dayPv10));
    senCal.savedMonth = m;
    senCal.savedYear = y;
    changed = true;
  }

  if (v10 > senCal.dayPv10[d - 1]) {
    uint16_t delta = v10 - senCal.dayPv10[d - 1];
    senCal.dayPv10[d - 1] = v10;
    senCal.monthPv10[m - 1] += delta;
    senCal.totalPv10 += delta;
    changed = true;
  }
  if (changed && persistFlash) saveSenHist();
}

String buildHtmlPage() {
  String h = "";
  h += "<!DOCTYPE html><html lang='vi'><head><meta charset='UTF-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>";
  h += "<title>Senergy 4k</title><style>";
  h += ":root{--bg:#0b111e;--card:#131c2e;--border:#1f2d47;--text:#eef3fb;--muted:#8a9bb8;--green:#22c55e;--amber:#f59e0b;--blue:#38bdf8;--red:#f87171}";
  h += "*{box-sizing:border-box;margin:0;padding:0;font-family:sans-serif}";
  h += "body{background:var(--bg);color:var(--text);padding:12px 12px 82px;max-width:540px;margin:0 auto}";
  h += ".topbar{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px}";
  h += ".pill{background:#162238;border:1px solid var(--border);padding:8px 14px;border-radius:999px;font-size:13px;font-weight:700;display:flex;align-items:center;gap:6px}";
  h += ".pill.brand{color:#38bdf8;border-color:#26466d;background:#15253d}";
  h += ".dot{width:8px;height:8px;border-radius:50%;background:var(--green)}";
  h += ".sub-top{display:flex;justify-content:flex-end;margin-bottom:10px}";
  h += ".temp-pill{background:#131c2e;border:1px solid var(--border);color:#fbbf24;padding:5px 12px;border-radius:999px;font-size:12px;font-weight:700}";
  h += ".card{background:var(--card);border:1px solid var(--border);border-radius:22px;padding:18px 14px;margin-bottom:14px}";
  h += ".hero{text-align:center}";
  h += ".pv-val{font-size:40px;font-weight:800;letter-spacing:-0.5px}";
  h += ".pv-lbl{color:var(--amber);font-size:13px;font-weight:700;margin-top:4px;letter-spacing:0.6px}";
  h += ".mid-row{display:flex;align-items:center;justify-content:space-between;margin:8px 0 6px}";
  h += ".side-box{width:21%;text-align:center}";
  h += ".side-val{font-size:23px;font-weight:800}";
  h += ".side-lbl{font-size:11px;font-weight:700;margin-top:4px;color:var(--muted);letter-spacing:0.4px}";
  h += ".house-wrap{width:58%;display:flex;justify-content:center;align-items:center}";
  h += ".house-svg{width:100%;max-width:340px;height:auto;display:block;overflow:visible}";
  h += ".flow-base{fill:none;stroke-linecap:round;stroke-linejoin:round;opacity:0.28}";
  h += ".flow-stream{fill:none;stroke-linecap:round;stroke-linejoin:round;stroke-dasharray:14 10;animation:flowMove 1.15s linear infinite;opacity:0}";
  h += ".flow-stream.rev{animation-direction:reverse}";
  h += ".flow-stream.active{opacity:0.96}";
  h += "@keyframes flowMove{to{stroke-dashoffset:-48}}";
  h += ".ring-wrap{display:flex;flex-direction:column;align-items:center;margin:8px auto 4px;padding:12px 10px 10px;background:#09101c;border:1px solid #1a2942;border-radius:20px;max-width:310px}";
  h += ".ring-svg{width:248px;max-width:100%;height:auto;display:block}";
  h += ".bat-lbl{font-size:13px;font-weight:800;color:var(--green);margin-top:2px;letter-spacing:0.5px}";
  h += ".bat-meta{font-size:12px;color:#cbd5e1;margin-top:4px;font-weight:600}";
  h += ".bars{display:flex;gap:4px;width:100%;max-width:250px;margin:8px auto 0}";
  h += ".bar{height:8px;flex:1;border-radius:4px;background:#1e2d47}";
  h += ".bar.on{background:var(--green)}";
  h += ".badges{display:flex;flex-wrap:wrap;justify-content:center;gap:8px;margin-top:14px}";
  h += ".badge{background:#18243b;border:1px solid var(--border);padding:6px 13px;border-radius:999px;font-size:12px;font-weight:600}";
  h += ".grid2{display:grid;grid-template-columns:1fr 1fr;gap:12px}";
  h += ".grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}";
  h += ".grid4{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}";
  h += ".mini-title{font-size:13px;color:var(--muted);font-weight:600;margin-bottom:8px}";
  h += ".unit{font-size:14px;font-weight:600;color:var(--muted)}";
  h += ".stat-box{background:#0f1726;border:1px solid var(--border);border-radius:16px;padding:12px}";
  h += ".stat-box .k{font-size:12px;color:var(--muted);margin-bottom:6px}";
  h += ".stat-box .v{font-size:20px;font-weight:800}";
  h += ".cell-box{background:#0f1726;border:1px solid var(--border);border-radius:12px;padding:8px;text-align:center}";
  h += ".cell-box .cn{font-size:11px;color:var(--muted)}";
  h += ".cell-box .cv{font-size:14px;font-weight:700;color:var(--blue);margin-top:2px}";
  h += ".diag-box{background:#0b1220;border:1px dashed #2a3c5e;border-radius:12px;padding:10px;font-family:monospace;font-size:12px;margin-bottom:8px;word-break:break-all}";
  h += ".diag-ok{border-color:#10b981;color:#34d399;background:#091f1a}";
  h += ".wifi-strip{display:flex;justify-content:space-between;align-items:center;gap:8px;background:#0f1726;border:1px solid var(--border);border-radius:12px;padding:9px 12px;margin-bottom:10px;font-size:12px;flex-wrap:wrap}";
  h += ".wifi-strip b{color:var(--blue)}";
  h += ".form-row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}";
  h += "label{display:block;font-size:12px;color:var(--muted);margin-bottom:4px}";
  h += "input,select{width:100%;background:#0b1220;border:1px solid var(--border);color:var(--text);padding:9px 10px;border-radius:10px;font-size:14px;font-weight:600}";
  h += ".btn{width:100%;background:var(--green);color:#04130d;border:none;padding:12px;border-radius:12px;font-size:14px;font-weight:800;margin-top:4px}";
  h += ".btn.sec{background:#1e293b;color:var(--text);border:1px solid var(--border)}";
  h += ".btn.wrn{background:#2563eb;color:#ffffff}";
  h += ".grw-wrap{background:#0a1220;border:1px solid #1b2a44;border-radius:22px;padding:14px 12px;margin-bottom:14px}";
  h += ".grw-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}";
  h += ".grw-title{text-align:center;color:#38bdf8;font-size:14px;font-weight:800;letter-spacing:0.8px;margin-bottom:12px;text-transform:uppercase}";
  h += ".grw-flow{background:#08101d;border:1px solid #172742;border-radius:20px;padding:14px 10px 14px;margin-bottom:12px}";
  h += ".grw-sun{margin-left:14px;margin-bottom:4px}";
  h += ".grw-row{display:flex;align-items:center;justify-content:space-between;gap:4px}";
  h += ".grw-col{width:82px;text-align:center;flex-shrink:0}";
  h += ".grw-val{font-size:17px;font-weight:800;margin-top:6px}";
  h += ".grw-hub{position:relative;width:96px;height:96px;display:flex;align-items:center;justify-content:center;flex-shrink:0;border-radius:22px;overflow:hidden;border:2px solid #ea580c;background:radial-gradient(circle at 50% 35%,#172945,#091220);box-shadow:0 0 18px rgba(234,88,12,0.28)}";
  h += ".grw-hub img{width:100%;height:100%;object-fit:contain;padding:6px;display:none}";
  h += ".grw-art{width:76px;height:86px;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:2px}";
  h += ".grw-svg-line{flex:1;min-width:34px;height:28px;display:block;overflow:visible}";
  h += ".grw-track{stroke:#26354d;stroke-width:2.5;stroke-linecap:round;fill:none;opacity:0.65}";
  h += ".grw-pill{fill:#fb923c;filter:drop-shadow(0 0 4px rgba(251,146,60,0.8))}";
  h += ".grw-pill.ac{fill:#38bdf8;filter:drop-shadow(0 0 4px rgba(56,189,248,0.8))}";
  h += ".grw-pill.off{opacity:0}";
  h += ".grw-caption{text-align:center;color:#38bdf8;font-size:12px;font-weight:800;letter-spacing:1px;margin-top:12px}";
  h += ".grw-stat{background:#111b2d;border:1px solid #1e2f4b;border-radius:16px;padding:16px 10px;text-align:center}";
  h += ".grw-stat-v{font-size:24px;font-weight:800}";
  h += ".grw-stat-l{font-size:12px;color:#8fa3c2;margin-top:5px;font-weight:600}";
  h += ".grw-panel{background:#111b2d;border:1px solid #1e2f4b;border-radius:16px;padding:14px 15px;margin-bottom:12px}";
  h += ".grw-panel-hd{font-size:12px;font-weight:800;color:#8fa3c2;letter-spacing:0.8px;margin-bottom:8px;text-transform:uppercase}";
  h += ".grw-kv{display:flex;justify-content:space-between;align-items:baseline;gap:10px;padding:3px 0;font-size:14px}";
  h += ".grw-kv span{color:#94a3b8;font-weight:700;font-size:12px;white-space:nowrap}";
  h += ".grw-kv b{color:#f1f5f9;font-weight:700;font-size:14px;text-align:right;font-variant-numeric:tabular-nums}";
  h += ".nav{position:fixed;bottom:0;left:0;right:0;background:#0e1626;border-top:1px solid var(--border);display:flex;justify-content:space-around;padding:12px 6px;max-width:540px;margin:0 auto;z-index:99}";
  h += ".nav a{color:var(--text);text-decoration:none;font-size:13px;font-weight:700;padding:4px 8px;border-radius:8px;background:#162238}";
  h += ".nav a.ota-link{color:#38bdf8;border:1px solid #26466d}";
  h += "</style></head><body>";

  h += "<div class='topbar'>";
  h += "<div class='pill brand'>Senergy 4k</div>";
  h += "<div class='pill' id='ntpBadge'>IP: --</div>";
  h += "<div class='pill'><span class='dot'></span><span id='clock'>--:--:--</span></div>";
  h += "</div>";
  h += "<div class='sub-top'><div class='temp-pill' id='weatherTemp'>Thời tiết: --°C</div></div>";

  h += "<div class='card hero' id='sec-overview'>";
  h += "<div class='pv-val' id='pvW'>0 W</div>";
  h += "<div class='pv-lbl' id='pvLbl'>MẶT TRỜI (PV) · TỔNG 0.0 kWh</div>";
  h += "<div class='mid-row'>";
  h += "<div class='side-box'><div class='side-val' id='gridW'>0 W</div><div class='side-lbl' id='gridLbl'>LƯỚI · 0 W</div></div>";
  h += "<div class='house-wrap'>";
  h += "<svg class='house-svg' viewBox='0 0 360 280' xmlns='http://www.w3.org/2000/svg'>";
  h += "<polygon points='180,256 22,182 180,108 338,182' fill='#0d182b' stroke='#243a63' stroke-width='2'/>";
  h += "<polygon points='180,236 52,176 180,116 308,176' fill='none' stroke='#1b2d4d' stroke-width='1.2' stroke-dasharray='6 6'/>";
  h += "<line x1='34' y1='174' x2='34' y2='42' stroke='#64748b' stroke-width='3.6' stroke-linecap='round'/>";
  h += "<line x1='16' y1='60' x2='52' y2='60' stroke='#64748b' stroke-width='2.8' stroke-linecap='round'/>";
  h += "<line x1='20' y1='78' x2='48' y2='78' stroke='#64748b' stroke-width='2.8' stroke-linecap='round'/>";
  h += "<path id='pathGridBase' class='flow-base' d='M34,126 L124,168' stroke='#38bdf8' stroke-width='5'/>";
  h += "<path id='pathGridFlow' class='flow-stream' d='M34,126 L124,168' stroke='#38bdf8' stroke-width='5'/>";
  h += "<polygon points='92,174 180,216 180,128 92,86' fill='#162642' stroke='#335082' stroke-width='2'/>";
  h += "<polygon points='180,216 268,174 268,86 180,128' fill='#1b2f52' stroke='#3b5c94' stroke-width='2'/>";
  h += "<polygon points='110,132 136,145 136,170 110,157' fill='#f59e0b' opacity='0.9'/>";
  h += "<polygon points='222,145 248,132 248,157 222,170' fill='#f59e0b' opacity='0.9'/>";
  h += "<polygon points='68,88 180,26 292,86 180,144' fill='#0f294a' stroke='#38bdf8' stroke-width='2.6'/>";
  h += "<polygon points='90,84 180,34 270,84 180,132' fill='#1d4ed8' stroke='#7dd3fc' stroke-width='2.2'/>";
  h += "<line x1='120' y1='67' x2='210' y2='115' stroke='#93c5fd' stroke-width='1.5'/>";
  h += "<line x1='150' y1='50' x2='240' y2='99' stroke='#93c5fd' stroke-width='1.5'/>";
  h += "<line x1='180' y1='34' x2='135' y2='108' stroke='#93c5fd' stroke-width='1.5'/>";
  h += "<line x1='225' y1='59' x2='180' y2='132' stroke='#93c5fd' stroke-width='1.5'/>";
  h += "<path id='pathPvBase' class='flow-base' d='M180,104 L156,154' stroke='#f59e0b' stroke-width='5'/>";
  h += "<path id='pathPvFlow' class='flow-stream' d='M180,104 L156,154' stroke='#fbbf24' stroke-width='5'/>";
  h += "<rect x='142' y='152' width='28' height='34' rx='5' fill='#10b981' stroke='#ecfdf5' stroke-width='1.8'/>";
  h += "<polygon points='248,208 296,184 296,138 248,162' fill='#0f2922' stroke='#10b981' stroke-width='2.4'/>";
  h += "<polygon points='230,199 248,208 248,162 230,153' fill='#0b1f1a' stroke='#10b981' stroke-width='2'/>";
  h += "<polygon points='230,153 278,129 296,138 248,162' fill='#143b30' stroke='#34d399' stroke-width='1.6'/>";
  h += "<path id='pathBatBase' class='flow-base' d='M170,174 L230,178' stroke='#10b981' stroke-width='5'/>";
  h += "<path id='pathBatFlow' class='flow-stream' d='M170,174 L230,178' stroke='#34d399' stroke-width='5'/>";
  h += "<path id='pathLoadBase' class='flow-base' d='M268,142 L326,170' stroke='#f59e0b' stroke-width='4.5'/>";
  h += "<path id='pathLoadFlow' class='flow-stream' d='M268,142 L326,170' stroke='#fbbf24' stroke-width='4.5'/>";
  h += "<circle cx='326' cy='170' r='5' fill='#f59e0b' opacity='0.85'/>";
  h += "</svg></div>";
  h += "<div class='side-box'><div class='side-val' id='loadW'>0 W</div><div class='side-lbl'>TẢI</div></div>";
  h += "</div>";

  h += "<div class='ring-wrap'>";
  h += "<svg class='ring-svg' viewBox='0 0 260 220' xmlns='http://www.w3.org/2000/svg'>";
  h += "<circle cx='130' cy='112' r='92' fill='none' stroke='#1f2937' stroke-width='3'/>";
  h += "<circle cx='130' cy='112' r='81' fill='none' stroke='#111827' stroke-width='13' stroke-dasharray='418 91' stroke-dashoffset='-45.5' stroke-linecap='round'/>";
  h += "<path id='bmsRingArc' d='M 66 177 A 92 92 0 1 1 194 177' fill='none' stroke='#22c55e' stroke-width='13' stroke-linecap='round' stroke-dasharray='442' stroke-dashoffset='442'/>";
  h += "<line x1='66' y1='177' x2='55' y2='196' stroke='#22c55e' stroke-width='2.5' stroke-linecap='round'/>";
  h += "<line x1='194' y1='177' x2='205' y2='196' stroke='#22c55e' stroke-width='2.5' stroke-linecap='round'/>";
  h += "<text x='50' y='211' text-anchor='middle' fill='#94a3b8' font-size='12' font-weight='700'>0</text>";
  h += "<text x='212' y='211' text-anchor='middle' fill='#94a3b8' font-size='12' font-weight='700'>100</text>";
  h += "<text id='batSoc' x='130' y='98' text-anchor='middle' fill='#22c55e' font-size='44' font-weight='800'>--%</text>";
  h += "<rect x='76' y='112' width='108' height='26' rx='13' fill='#052e16' stroke='#22c55e' stroke-width='1.5'/>";
  h += "<text id='bmsRingV' x='130' y='130' text-anchor='middle' fill='#dcfce7' font-size='14' font-weight='700'>--.--V</text>";
  h += "<rect x='76' y='144' width='108' height='26' rx='13' fill='#052e16' stroke='#22c55e' stroke-width='1.5'/>";
  h += "<text id='bmsRingA' x='130' y='162' text-anchor='middle' fill='#dcfce7' font-size='14' font-weight='700'>--.--A</text>";
  h += "</svg>";
  h += "<div class='bat-lbl' id='batState'>PIN · CHỜ DỮ LIỆU BMS</div>";
  h += "<div class='bat-meta' id='batMeta'>8S 280Ah · -- W · --.-°C · -- Ah</div>";
  h += "<div class='bars' id='socBars'></div>";
  h += "</div>";

  h += "<div class='badges'>";
  h += "<span class='badge' id='bRs485'>RS485 --</span>";
  h += "<span class='badge' id='bCan'>CAN 500K: --</span>";
  h += "<span class='badge' id='bBms'>BMS: --</span>";
  h += "<span class='badge' id='bBatTemp'>Pin: --C</span>";
  h += "<span class='badge' id='bDisCap'>Xa CAN: 100.0A</span>";
  h += "<span class='badge' id='bExport'>Hoa luoi PV: 0 W</span>";
  h += "</div></div>";

  h += "<div class='grw-wrap'>";
  h += "<div class='grw-head'>";
  h += "<span id='g-st' style='font-size:11px;padding:3px 9px;border-radius:999px;background:#162238;color:#f87171;font-weight:700'>Offline 192.168.5.15</span>";
  h += "<a href='http://192.168.5.15' target='_self' style='font-size:11px;padding:3px 12px;border-radius:999px;background:#0ea5e9;color:#061322;text-decoration:none;font-weight:800'>Growatt 5K &#8599;</a></div>";
  h += "<div class='grw-title'>GROWATT MIN 5000TL-X LOCAL</div>";
  h += "<div class='grw-flow'>";
  h += "<div class='grw-sun'><svg width='24' height='24' viewBox='0 0 28 28' fill='none'><circle cx='14' cy='14' r='5.5' fill='#facc15'/><g stroke='#facc15' stroke-width='2' stroke-linecap='round'><line x1='14' y1='2' x2='14' y2='5.5'/><line x1='14' y1='22.5' x2='14' y2='26'/><line x1='2' y1='14' x2='5.5' y2='14'/><line x1='22.5' y1='14' x2='26' y2='14'/><line x1='5.5' y1='5.5' x2='8' y2='8'/><line x1='20' y1='20' x2='22.5' y2='22.5'/><line x1='22.5' y1='5.5' x2='20' y2='8'/><line x1='8' y1='20' x2='5.5' y2='22.5'/></g></svg></div>";
  h += "<div class='grw-row'>";
  h += "<div class='grw-col'><svg width='54' height='36' viewBox='0 0 58 40' fill='none'><polygon points='11,4 47,4 55,35 3,35' fill='#0d223e' stroke='#38bdf8' stroke-width='2' stroke-linejoin='round'/><line x1='29' y1='4' x2='29' y2='35' stroke='#38bdf8' stroke-width='1.5'/><line x1='7' y1='19' x2='51' y2='19' stroke='#38bdf8' stroke-width='1.5'/></svg><div class='grw-val' id='g-pv' style='color:#38bdf8'>0 W</div></div>";

  h += "<svg class='grw-svg-line' viewBox='0 0 120 28' xmlns='http://www.w3.org/2000/svg'>";
  h += "<line class='grw-track' x1='4' y1='14' x2='116' y2='14'/>";
  h += "<g id='g-pv-dots'>";
  h += "<rect class='grw-pill' x='0' y='11.5' width='18' height='5' rx='2.5'/>";
  h += "<rect class='grw-pill' x='0' y='11.5' width='18' height='5' rx='2.5'/>";
  h += "</g></svg>";

  h += "<div class='grw-hub'>";
  h += "<img id='grw-img' alt='Growatt MIN 5000TL-X' referrerpolicy='no-referrer' onload=\"this.style.display='block';document.getElementById('grw-art').style.display='none';\" onerror=\"this.style.display='none';document.getElementById('grw-art').style.display='flex';\">";
  h += "<div id='grw-art' class='grw-art'>";
  h += "<svg width='64' height='74' viewBox='0 0 64 74' fill='none' xmlns='http://www.w3.org/2000/svg'>";
  h += "<rect x='6' y='3' width='52' height='68' rx='9' fill='#e2e8f0' stroke='#94a3b8' stroke-width='2'/>";
  h += "<rect x='11' y='8' width='42' height='56' rx='6' fill='#f8fafc'/>";
  h += "<text x='32' y='21' text-anchor='middle' fill='#16a34a' font-size='9.5' font-weight='900'>GROWATT</text>";
  h += "<rect x='15' y='27' width='34' height='26' rx='6' fill='#0f172a' stroke='#334155' stroke-width='1.5'/>";
  h += "<path d='M32 33 C27 37 26 42 32 47 C38 42 37 37 32 33 Z' fill='#22c55e'/>";
  h += "<rect x='22' y='57' width='20' height='4' rx='2' fill='#64748b'/>";
  h += "</svg>";
  h += "<span style='font-size:8px;font-weight:800;color:#94a3b8;letter-spacing:0.4px'>MIN 5K</span>";
  h += "</div></div>";

  h += "<svg class='grw-svg-line' viewBox='0 0 120 28' xmlns='http://www.w3.org/2000/svg'>";
  h += "<line class='grw-track' x1='4' y1='14' x2='116' y2='14'/>";
  h += "<g id='g-ac-dots'>";
  h += "<rect class='grw-pill ac' x='0' y='11.5' width='18' height='5' rx='2.5'/>";
  h += "<rect class='grw-pill ac' x='0' y='11.5' width='18' height='5' rx='2.5'/>";
  h += "</g></svg>";

  h += "<div class='grw-col'><svg width='40' height='42' viewBox='0 0 44 46' fill='none'><line x1='22' y1='3' x2='22' y2='43' stroke='#cbd5e1' stroke-width='2.2' stroke-linecap='round'/><line x1='9' y1='13' x2='35' y2='13' stroke='#cbd5e1' stroke-width='2' stroke-linecap='round'/><line x1='12' y1='24' x2='32' y2='24' stroke='#cbd5e1' stroke-width='2' stroke-linecap='round'/><line x1='22' y1='13' x2='11' y2='24' stroke='#64748b' stroke-width='1.5'/><line x1='22' y1='13' x2='33' y2='24' stroke='#64748b' stroke-width='1.5'/></svg><div class='grw-val' id='g-ac' style='color:#22c55e'>0 W</div></div>";
  h += "</div>";
  h += "<div class='grw-caption'>GROWATT MIN 5000TL-X</div></div>";

  h += "<div class='grid2' style='margin-bottom:12px'>";
  h += "<div class='grw-stat'><div class='grw-stat-v' id='g-day' style='color:#22c55e'>0.0 kWh</div><div class='grw-stat-l'>San Luong Hom Nay</div></div>";
  h += "<div class='grw-stat'><div class='grw-stat-v' id='g-tot' style='color:#38bdf8'>0.0 kWh</div><div class='grw-stat-l'>Tong San Luong</div></div></div>";

  h += "<div class='grw-panel'><div class='grw-panel-hd'>DAN PIN MAT TROI (PV1 &amp; PV2)</div>";
  h += "<div class='grw-kv'><span>PV1:</span><b id='g-pv1'>-- V | -- A | -- W</b></div>";
  h += "<div class='grw-kv'><span>PV2:</span><b id='g-pv2'>-- V | -- A | -- W</b></div></div>";

  h += "<div class='grw-panel'><div class='grw-panel-hd'>LUOI DIEN AC &amp; NHIET DO</div>";
  h += "<div class='grw-kv'><span>AC:</span><b id='g-acinfo'>-- V | -- A | -- Hz</b></div>";
  h += "<div class='grw-kv'><span>Nhiet Do / Trang Thai:</span><b id='g-tempcode'>-- C | Code: --</b></div></div>";

  h += "<div class='diag-box' style='font-size:12px;margin-bottom:0'>";
  h += "<label style='display:flex;align-items:center;gap:8px;margin-bottom:6px;cursor:pointer'><input type='checkbox' id='g-full' onchange='saveGrw()' style='width:18px;height:18px'><b style='color:#4ade80'>Bat Hoa Luoi 100% (Tat Bam Tai)</b></label>";
  h += "<label style='display:flex;align-items:center;gap:8px;margin-bottom:8px;cursor:pointer'><input type='checkbox' id='g-meter' checked onchange='saveGrw()' style='width:18px;height:18px'><b style='color:#38bdf8'>Dung Meter ngoai (Reg 122/123)</b></label>";
  h += "<div style='display:flex;align-items:center;gap:6px'><span>CS du HL:</span><input type='number' id='g-pct' min='0' max='100' value='10' oninput='updGrwW()' style='width:62px;padding:6px;text-align:center'><b>%</b><span id='g-w' style='color:#f59e0b;font-weight:700'>(500W)</span><button type='button' class='btn' style='width:auto;padding:6px 12px' onclick='saveGrw()'>Luu</button></div></div></div>";

  h += "<div class='card' id='sec-stats'>";
  h += "<div style='display:flex;justify-content:space-between;margin-bottom:12px'><b>Năng lượng hôm nay</b><span style='font-size:12px;color:var(--muted)' id='deltaCell'>Lệch -- mV</span></div>";
  h += "<div class='grid3'>";
  h += "<div class='stat-box'><div class='k'>Mặt trời</div><div class='v' id='stPv'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Sạc pin</div><div class='v' id='stChg'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Xả pin</div><div class='v' id='stDis'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Mua lưới</div><div class='v' id='stBuy'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Bán lưới</div><div class='v' id='stSell'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Tải dùng</div><div class='v' id='stLoad'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "</div>";

  h += "<div class='grid2' style='margin-top:10px'>";
  h += "<div class='stat-box'><div class='k'>PV Tháng này</div><div class='v' style='color:#f59e0b' id='stPvMon'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Tổng PV</div><div class='v' style='color:#38bdf8' id='stPvTot'>0.0 <span class='unit'>kWh</span></div></div></div>";
  h += "<div style='margin-top:14px'><div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:8px'>";
  h += "<span class='mini-title' id='senMoTtl' style='margin:0'>NGÀY (SENERGY)</span>";
  h += "<span id='senSelDay' style='font-size:11px;color:#38bdf8;font-weight:700'>Chạm cột xem chi tiết</span></div>";
  h += "<div id='senChartD' style='display:flex;align-items:flex-end;justify-content:center;height:112px;background:#0b1222;border:1px solid #1e293b;border-radius:10px;padding:10px 8px 6px;overflow:hidden'></div></div>";
  h += "<div style='margin-top:14px'><div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:8px'>";
  h += "<span class='mini-title' id='senYrTtl' style='margin:0'>THÁNG (SENERGY)</span>";
  h += "<span id='senSelMon' style='font-size:11px;color:#f59e0b;font-weight:700'>Chạm cột xem chi tiết</span></div>";
  h += "<div id='senChartM' style='display:flex;align-items:flex-end;justify-content:center;height:112px;background:#0b1222;border:1px solid #1e293b;border-radius:10px;padding:10px 8px 6px;overflow:hidden'></div></div>";
  h += "</div>";

  h += "<div class='card'><div style='display:flex;justify-content:space-between;margin-bottom:10px'><b>Chi tiết 8 Cell JK-BMS</b><span style='font-size:12px;color:var(--red)' id='bmsStatus'>MẤT UART</span></div><div class='grid4' id='cellsGrid'></div></div>";

  h += "<button type='button' class='btn sec' style='margin-bottom:12px' onclick=\"var d=document.getElementById('sec-diag');d.style.display=(d.style.display==='none'?'block':'none');\">Hiện / Ẩn Chẩn đoán RS485 &amp; CAN</button>";
  h += "<div class='card' id='sec-diag' style='display:none'><h3>Chẩn đoán RS485, CAN (500kbps) &amp; Dò thanh ghi (0x1300)</h3>";
  h += "<div class='diag-box' id='diagRs485'>RS485 (9600bps, ID=1, GPIO 26/27): --</div>";
  h += "<div class='diag-box diag-ok' id='diagCan'>CAN Pylon (500kbps): ĐANG PHÁT PYLON | Mã: OK (RUNNING) | TX:0 | ERR:0 | TEC:0 | REC:0</div>";
  h += "<div class='diag-box' id='diagRawTxRx'>Test khung TX/RX thô: --</div>";
  h += "<div class='diag-box' id='diagRaw'>Raw 0x1300 (R0..R15): --</div>";
  h += "<div class='diag-box' id='diagScan'>Kết quả dò thanh ghi: Chưa dò thanh ghi</div>";
  h += "<div class='diag-box' id='diagWrite'>Kết quả ghi: Chưa ghi thanh ghi</div>";
  h += "<div class='form-row'><div><label>Địa chỉ dò (Hex)</label><input id='inScanAddr' value='0x1300'></div><div><label>Số thanh ghi (8..64)</label><input id='inScanCnt' type='number' value='32'></div></div>";
  h += "<div class='form-row'><div><label>Thanh ghi PV (Hex)</label><input id='inPvReg' value='0x1300'></div><div><label>Hệ số PV</label><input id='inPvScaleDiag' type='text' value='0.1'></div></div>";
  h += "<div class='form-row'><div><label>Lệnh đọc PV</label><select id='inPvFunc'><option value='3'>0x03 - Holding</option><option value='4'>0x04 - Input</option></select></div><div><label>Trạng thái PV</label><input id='inPvStatus' type='text' value='Chỉ đọc thanh ghi PV' readonly></div></div>";
  h += "<button class='btn sec' onclick='triggerScan()'>Dò dải thanh ghi</button>";
  h += "<div class='form-row' style='margin-top:12px'><div><label>Địa chỉ ghi (Hex)</label><input id='inWrAddr' value='0x2000'></div><div><label>Giá trị ghi (nhiều số cách dấu phẩy cho 0x10)</label><input id='inWrVal' value='0'></div></div>";
  h += "<div class='form-row'><div><label>Kiểu lệnh ghi</label><select id='inWrFunc'><option value='06'>0x06 - Ghi 1 thanh ghi</option><option value='10'>0x10 - Ghi nhiều thanh ghi</option></select></div><div><label>Modbus ID</label><input id='inMbId' type='text' value='1' readonly></div></div>";
  h += "<button class='btn wrn' onclick='triggerWrite()'>Ghi thanh ghi Senergy</button></div>";

  h += "<div class='card' id='sec-cfg'><b style='display:block;margin-bottom:10px'>Thiết lập Wi-Fi &amp; Thông số</b>";
  h += "<div class='wifi-strip'><span>AP ESP32: <b id='curApName'>Senergy-4K-ESP32</b></span><span>AP IP: <b id='curApIp'>192.168.4.1</b></span></div>";
  h += "<div class='wifi-strip'><span>Wi-Fi nhà: <b id='curWifiName'>TUAN BIEN</b></span><span id='curWifiIp'>STA IP: --</span></div>";
  h += "<div class='form-row'><div><label>Wi-Fi kết nối (STA SSID)</label><input id='wfSsid' type='text' value='TUAN BIEN'></div><div><label>Mật khẩu Wi-Fi</label><input id='wfPass' type='text' value=''></div></div>";
  h += "<div class='form-row' style='display:none'><div><label>Tên Wi-Fi phát (AP SSID)</label><input id='apSsid' type='text' value='Senergy-4K-ESP32'></div><div><label>Mật khẩu phát (8+ ký tự)</label><input id='apPass' type='text' value='12345678'></div></div>";
  h += "<div class='form-row'><div><label>Sạc lưu trữ tối đa (A)</label><input id='maxChg' type='number' step='0.5' value='80'></div><div><label>Mức xả CAN đang áp dụng</label><input id='curDisA' type='text' value='0.0 A (0W)' readonly></div></div>";
  h += "<div style='background:#0b1220;border:1px solid var(--border);border-radius:14px;padding:10px;margin-bottom:10px'>";
  h += "<label style='color:#34d399;font-weight:700;margin-bottom:8px'>Lịch xả pin lưu trữ (CAN Pylon)</label>";
  h += "<div style='display:flex;align-items:center;gap:5px;margin-bottom:8px'><input id='d1En' type='checkbox' style='width:18px;height:18px;accent-color:#10b981'><input id='d1St' type='time' value='17:30' style='padding:6px;text-align:center'><span style='font-size:12px;color:var(--muted)'>-</span><input id='d1Et' type='time' value='22:00' style='padding:6px;text-align:center'><input id='d1W' type='number' value='1500' placeholder='W' style='width:82px;padding:6px;text-align:center'></div>";
  h += "<div style='display:flex;align-items:center;gap:5px'><input id='d2En' type='checkbox' style='width:18px;height:18px;accent-color:#10b981'><input id='d2St' type='time' value='22:00' style='padding:6px;text-align:center'><span style='font-size:12px;color:var(--muted)'>-</span><input id='d2Et' type='time' value='06:00' style='padding:6px;text-align:center'><input id='d2W' type='number' value='500' placeholder='W' style='width:82px;padding:6px;text-align:center'></div>";
  h += "</div>";
  h += "<div style='background:#0b1220;border:1px solid var(--border);border-radius:14px;padding:10px;margin-bottom:10px'>";
  h += "<div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:8px'><label style='color:#60a5fa;font-weight:700;margin:0'>Đẩy lưới PV dư (Chừa Tải + 250W sạc)</label><span id='expBadgeTxt' style='font-size:12px;font-weight:700;color:#94a3b8'>Tắt (0W)</span></div>";
  h += "<input type='hidden' id='gridExpW' value='0'>";
  h += "<div style='display:grid;grid-template-columns:repeat(5,1fr);gap:5px'>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='100' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>100%</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='200' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>200W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='300' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>300W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='400' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>400W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='500' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>500W</b></label>";
  h += "</div></div>";

  h += "<button class='btn' onclick='saveSettings()'>Lưu &amp; Gửi xuống thiết bị</button></div>";
  h += "<div class='card' style='margin-top:10px;padding:10px;display:flex;align-items:center;justify-content:space-between;gap:6px;'>";
  h += "<span style='font-size:13px;'>Luoi Sen: <b id='ct_st' style='color:#10b981'>--</b></span>";
  h += "<div style='display:flex;gap:5px;'><select id='ct_sel' style='padding:5px;border-radius:6px;background:#0f172a;color:#fff;border:1px solid #334155;font-size:12px;'><option value='0'>Tu dong (15-20%)</option><option value='1'>Dong cung (Bat)</option><option value='2'>Ngat cung (Tat)</option></select>";
  h += "<button type='button' onclick='saveCt()' style='padding:5px 12px;background:#2563eb;color:#fff;border:none;border-radius:6px;font-size:12px;font-weight:bold;'>Luu</button></div></div>";

  h += "<div class='nav'><a href='#sec-overview'>Tổng quan</a><a href='#sec-stats'>Thống kê</a><a href='#sec-diag'>Thông tin</a><a href='#sec-cfg'>Thiết lập</a><a href='/update' class='ota-link'>OTA (.bin)</a></div>";

  h += "<script>";
  h += "var cfgLoaded=false;";
  h += "var GRW_IMG_URL='';";
  h += "(function(){var im=document.getElementById('grw-img');if(im&&GRW_IMG_URL){im.src=GRW_IMG_URL;}})();";
  h += "function normNum(v){return String(v||'').replace(',','.').trim();}";
  h += "function daysInMonth(y,m){if(!y||!m)return 31;return new Date(y,m,0).getDate();}";
  h += "function renderExpUI(){var cur=parseInt(document.getElementById('gridExpW').value)||0;var cs=document.querySelectorAll('.expcb');for(var i=0;i<cs.length;i++){var on=(parseInt(cs[i].value)===cur);cs[i].checked=on;cs[i].parentElement.style.borderColor=on?'#3b82f6':'#1f2d47';cs[i].parentElement.style.background=on?'rgba(37,99,235,0.22)':'transparent';}var b=document.getElementById('expBadgeTxt');b.innerText=cur>0?('Tối đa '+cur+' W'):'Tắt (0W)';b.style.color=cur>0?'#4ade80':'#94a3b8';}";
  h += "function onExpCb(el){document.getElementById('gridExpW').value=el.checked?el.value:0;renderExpUI();}";
  h += "function sCt(d){var e=document.getElementById('ct_st');if(e){e.textContent=d.on?'DONG':'NGAT';e.style.color=d.on?'#10b981':'#ef4444';}}";
  h += "fetch('/api/ct').then(r=>r.json()).then(d=>{sCt(d);var s=document.getElementById('ct_sel');if(s)s.value=d.mode;});";
  h += "setInterval(()=>fetch('/api/ct').then(r=>r.json()).then(sCt),4000);function saveCt(){var m=document.getElementById('ct_sel').value;fetch('/api/ct?mode='+m).then(r=>r.json()).then(d=>{sCt(d);alert('Da luu!');});}";

  h += "function renderBars(soc,ok){var n=ok?Math.round(soc/10):0,s='';for(var i=0;i<10;i++)s+='<div class=\"bar'+(i<n?' on':'')+'\"></div>';document.getElementById('socBars').innerHTML=s;}";
  h += "function renderBmsRing(d){var arc=document.getElementById('bmsRingArc'),socEl=document.getElementById('batSoc'),vEl=document.getElementById('bmsRingV'),aEl=document.getElementById('bmsRingA'),tot=442;";
  h += "if(d.bmsOk){var soc=Math.max(0,Math.min(100,Math.round(d.soc)));var col=(soc>=25)?'#22c55e':((soc>=15)?'#f59e0b':'#ef4444');";
  h += "arc.setAttribute('stroke',col);arc.setAttribute('stroke-dashoffset',String(tot-(tot*soc/100)));";
  h += "socEl.textContent=soc+'%';socEl.setAttribute('fill',col);";
  h += "vEl.textContent=Number(d.batV||0).toFixed(2)+'V';";
  h += "aEl.textContent=Number(d.batA||0).toFixed(2)+'A';}";
  h += "else{arc.setAttribute('stroke','#475569');arc.setAttribute('stroke-dashoffset',String(tot));socEl.textContent='--%';socEl.setAttribute('fill','#94a3b8');vEl.textContent='--.--V';aEl.textContent='--.--A';}}";
  h += "function updateFlows(d){";
  h += "var pvEl=document.getElementById('pathPvFlow');";
  h += "var gEl=document.getElementById('pathGridFlow');";
  h += "var bEl=document.getElementById('pathBatFlow');";
  h += "var lEl=document.getElementById('pathLoadFlow');";
  h += "pvEl.className.baseVal='flow-stream'+(d.pvW>5?' active':'');";
  h += "if(Math.abs(d.gridW)>5){gEl.className.baseVal='flow-stream active'+(d.gridW<-5?' rev':'');}else{gEl.className.baseVal='flow-stream';}";
  h += "if(d.bmsOk&&Math.abs(d.batA)>=0.25){bEl.className.baseVal='flow-stream active'+(d.batA<=-0.25?' rev':'');}else{bEl.className.baseVal='flow-stream';}";
  h += "lEl.className.baseVal='flow-stream'+(d.loadW>5?' active':'');";
  h += "}";

  // Cot kieu app Growatt: 1 cot gon o giua (khoang 58px), 2-6 cot can deu, 12-31 cot tu thu nho kin khung
  h += "function drawBarChart(boxId,arr,color,cols,activeIdx,lblId,fmtFn,labelPrefix){";
  h += "var box=document.getElementById(boxId);if(!box)return;";
  h += "var list=Array.isArray(arr)?arr:[];var n=Math.max(1,Math.min(cols,list.length||cols));var mx=0.5;";
  h += "for(var i=0;i<n;i++){var v=Number(list[i])||0;if(v>mx)mx=v;}";
  h += "var boxW=box.clientWidth||320;";
  h += "var gapPx=(n===1)?0:(n<=6?8:(n<=12?5:(n<=20?3:2)));";
  h += "var colW=(n===1)?58:Math.floor((boxW-gapPx*(n-1))/n);";
  h += "if(n>1&&colW<4)colW=4;";
  h += "var innerW=(n===1)?58:(colW*n+gapPx*(n-1));";
  h += "box.style.overflowX='hidden';box.style.justifyContent='center';box.style.gap='0';";
  h += "box.innerHTML='<div style=\"display:flex;align-items:flex-end;justify-content:center;width:'+innerW+'px;height:100%;gap:'+gapPx+'px\"></div>';";
  h += "var inner=box.firstChild;";
  h += "for(var i=0;i<n;i++){var v=Number(list[i])||0;var pct=Math.max(4,Math.round((v/mx)*100));";
  h += "var col=document.createElement('div');col.style.cssText='flex:0 0 '+colW+'px;width:'+colW+'px;min-width:0;display:flex;flex-direction:column;align-items:center;height:100%;justify-content:flex-end;cursor:pointer';";
  h += "col.onclick=(function(idx,val){return function(){var el=document.getElementById(lblId);if(el)el.innerText=fmtFn(idx,val);};})(i,v);";
  h += "var topLbl=document.createElement('div');topLbl.style.cssText='font-size:'+(n<=6?'11px':'0px')+';color:#fbbf24;font-weight:700;margin-bottom:2px;white-space:nowrap';topLbl.innerText=(n<=6?v.toFixed(1):'');";
  h += "var bar=document.createElement('div');bar.style.cssText='width:100%;height:'+pct+'%;background:'+(i===activeIdx?'linear-gradient(180deg,#4ade80,#16a34a)':color)+';border-radius:'+(n<=12?'4px 4px 0 0':'2px 2px 0 0')+';min-height:3px';";
  h += "var lbl=document.createElement('div');lbl.style.cssText='font-size:'+(n<=15?'10px':'8px')+';color:#94a3b8;font-weight:700;margin-top:4px;white-space:nowrap';";
  h += "var showTick=(n<=12)||(i===0)||((i+1)%5===0);";
  h += "lbl.innerText=showTick?(labelPrefix+(i+1)):'';";
  h += "col.appendChild(topLbl);col.appendChild(bar);col.appendChild(lbl);inner.appendChild(col);}";
  h += "if(activeIdx>=0&&activeIdx<n){var el=document.getElementById(lblId);if(el)el.innerText=fmtFn(activeIdx,Number(list[activeIdx])||0);}}";

  h += "function renderSenCalUI(d){";
  h += "var now=new Date();";
  h += "var y=d.ntp?Number(d.curY||now.getFullYear()):now.getFullYear();";
  h += "var m=d.ntp?Number(d.curM||(now.getMonth()+1)):(now.getMonth()+1);";
  h += "var cd=d.ntp?Number(d.curD||now.getDate()):now.getDate();";
  h += "var dim=daysInMonth(y,m);";
  h += "var showDays=Math.max(1,Math.min(dim,Number(d.showDays||cd)||1));";
  h += "var showMons=Math.max(1,Math.min(12,Number(d.showMons||m)||1));";
  h += "var mt=document.getElementById('senMoTtl');if(mt)mt.textContent='NGÀY T'+m+'/'+y+' (SENERGY)';";
  h += "var yt=document.getElementById('senYrTtl');if(yt)yt.textContent='THÁNG NĂM '+y+' (SENERGY)';";
  h += "document.getElementById('stPvMon').innerHTML=Number(d.pvMon||0).toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stPvTot').innerHTML=Number(d.pvTot||0).toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "var dArr=Array.isArray(d.dHist)?d.dHist.slice(0,showDays):[];while(dArr.length<showDays)dArr.push(0);";
  h += "var mArr=Array.isArray(d.mHist)?d.mHist.slice(0,showMons):[];while(mArr.length<showMons)mArr.push(0);";
  h += "drawBarChart('senChartD',dArr,'linear-gradient(180deg,#38bdf8,#0284c7)',showDays,showDays-1,'senSelDay',function(i,v){return 'Ngày '+(i+1)+'/'+m+'/'+y+': '+v.toFixed(1)+' kWh';},'');";
  h += "drawBarChart('senChartM',mArr,'linear-gradient(180deg,#fbbf24,#d97706)',showMons,showMons-1,'senSelMon',function(i,v){return 'Tháng '+(i+1)+'/'+y+': '+v.toFixed(1)+' kWh';},'T');";
  h += "}";

  h += "function fetchData(){var x=new XMLHttpRequest();x.onreadystatechange=function(){if(x.readyState===4&&x.status===200){var d=JSON.parse(x.responseText);";
  h += "document.getElementById('clock').innerText=d.time;";
  h += "document.getElementById('weatherTemp').innerText=d.weatherOk?('Thời tiết: '+d.weatherTemp.toFixed(1)+'°C'):'Thời tiết: --°C';";
  h += "document.getElementById('ntpBadge').innerText='IP: '+d.wifiIp;";
  h += "document.getElementById('curApName').innerText=d.apSsid;";
  h += "document.getElementById('curApIp').innerText=d.apIp;";
  h += "document.getElementById('curWifiName').innerText=d.wifiSsid+' ('+d.wifiRssi+'dBm)';";
  h += "document.getElementById('curWifiIp').innerHTML='STA IP: <b>'+d.wifiIp+'</b> ('+(d.isStatic?'Tĩnh':'Động')+')';";
  h += "document.getElementById('pvW').innerText=Math.round(d.pvW)+' W';";
  h += "document.getElementById('pvLbl').innerText='MẶT TRỜI (PV) · TỔNG '+d.kwhPv.toFixed(1)+' kWh';";
  h += "document.getElementById('gridW').innerText=(d.gridW<-5?'-':'')+Math.round(Math.abs(d.gridW))+' W';";
  h += "document.getElementById('gridLbl').innerText=d.gridW>5?'LƯỚI · MUA':(d.gridW<-5?'LƯỚI · ĐẨY LƯỚI':'LƯỚI · 0 W');";
  h += "document.getElementById('loadW').innerText=Math.round(d.loadW)+' W';";
  h += "renderBmsRing(d);";
  h += "var ahLeft=(280*(Math.max(0,Math.min(100,d.soc))/100)).toFixed(1);";
  h += "if(d.bmsOk){";
  h += "var bw=(Math.abs(d.batA)<0.25)?0:Math.round(Math.abs(d.batW));";
  h += "if(d.batA<=-0.25){document.getElementById('batState').innerText='PIN · XẢ '+bw+' W';}";
  h += "else if(d.batA>=0.25){document.getElementById('batState').innerText='PIN · SẠC '+bw+' W';}";
  h += "else{document.getElementById('batState').innerText='PIN · CHỜ 0 W';}";
  h += "document.getElementById('batMeta').innerText='8S 280Ah · '+bw+' W · '+d.batTemp.toFixed(1)+'°C · '+ahLeft+' Ah';";
  h += "}else{";
  h += "document.getElementById('batState').innerText='PIN · MẤT KẾT NỐI JK-BMS';";
  h += "document.getElementById('batMeta').innerText='8S 280Ah · Kiểm tra RX=16, TX=17';";
  h += "}";
  h += "renderBars(d.soc,d.bmsOk);updateFlows(d);renderSenCalUI(d);";
  h += "document.getElementById('bRs485').innerText=d.rs485Ok?'RS485 OK':'RS485 LỖI';";
  h += "document.getElementById('bCan').innerText=d.canOk?'CAN 500K: OK':'CAN LỖI';";
  h += "document.getElementById('bBms').innerText=d.bmsOk?'BMS: OK':'BMS: MẤT';";
  h += "document.getElementById('bBatTemp').innerText=d.bmsOk?('Pin: '+d.batTemp.toFixed(1)+'C'):'Pin: --C';";
  h += "document.getElementById('bDisCap').innerText='Xa CAN: '+d.effDisA.toFixed(1)+'A';";
  h += "document.getElementById('bExport').innerText='Hoa luoi PV: '+d.activeExportW+' W';";
  h += "document.getElementById('curDisA').value=d.effDisA.toFixed(1)+' A ('+d.allowedW+'W)';";
  h += "document.getElementById('stPv').innerHTML=d.kwhPv.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stChg').innerHTML=d.kwhChg.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stDis').innerHTML=d.kwhDis.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stBuy').innerHTML=d.kwhBuy.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stSell').innerHTML=d.kwhSell.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stLoad').innerHTML=d.kwhLoad.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "var ch='',mn=99,mx=0;for(var i=0;i<d.cells.length;i++){var v=d.cells[i];if(d.bmsOk&&v>0){if(v<mn)mn=v;if(v>mx)mx=v;}ch+='<div class=\"cell-box\"><div class=\"cn\">C'+(i+1)+'</div><div class=\"cv\">'+(d.bmsOk&&v>0?v.toFixed(3)+'V':'--')+'</div></div>';}";
  h += "document.getElementById('cellsGrid').innerHTML=ch;";
  h += "document.getElementById('deltaCell').innerText=(d.bmsOk&&mx>0)?('Lệch '+Math.round((mx-mn)*1000)+' mV'):'Lệch -- mV';";
  h += "var bs=document.getElementById('bmsStatus');bs.innerText=d.bmsOk?'UART OK':'MẤT UART';bs.style.color=d.bmsOk?'var(--green)':'var(--red)';";
  h += "document.getElementById('diagRs485').innerText='RS485 (9600bps, ID='+d.mbId+', GPIO 26/27): '+(d.rs485Ok?'OK @9600bps, ID='+d.mbId:'CHO PHAN HOI')+' | Gửi: '+d.rsTx+' | OK: '+d.rsOk;";
  h += "document.getElementById('diagCan').innerText='CAN Pylon (500kbps): '+(d.canOk?'ĐANG PHÁT PYLON | Mã: OK (RUNNING)':'LỖI')+' | TX:'+d.canTx+' | ERR:'+d.canErr+' | TEC:0 | REC:0';";
  h += "document.getElementById('diagRawTxRx').innerText='Test khung TX/RX thô: '+d.rawTxRx;";
  h += "var rw=[];for(var j=0;j<d.raw.length;j++)rw.push('R'+j+'='+d.raw[j]);document.getElementById('diagRaw').innerText='Raw 0x1300 (R0..R15): '+rw.join(' | ');";
  h += "document.getElementById('diagScan').innerText='Kết quả dò thanh ghi: '+d.scanRes;";
  h += "document.getElementById('diagWrite').innerText='Kết quả ghi: '+d.writeRes;";
  h += "document.getElementById('inMbId').value=d.mbId;";
  h += "if(!cfgLoaded){document.getElementById('apSsid').value=d.cfg.apSsid;document.getElementById('apPass').value=d.cfg.apPass;document.getElementById('wfSsid').value=d.cfg.ssid;document.getElementById('wfPass').value=d.cfg.pass;document.getElementById('inPvReg').value=d.cfg.pvRegHex;document.getElementById('inPvScaleDiag').value=d.cfg.sPv;document.getElementById('inPvFunc').value=d.cfg.pvFunc;document.getElementById('gridExpW').value=d.cfg.gridExpW;document.getElementById('maxChg').value=d.cfg.maxChg;document.getElementById('d1En').checked=(d.cfg.d1En==1);document.getElementById('d1St').value=d.cfg.d1St;document.getElementById('d1Et').value=d.cfg.d1Et;document.getElementById('d1W').value=d.cfg.d1W;document.getElementById('d2En').checked=(d.cfg.d2En==1);document.getElementById('d2St').value=d.cfg.d2St;document.getElementById('d2Et').value=d.cfg.d2Et;document.getElementById('d2W').value=d.cfg.d2W;renderExpUI();cfgLoaded=true;}";
  h += "}};x.open('GET','/api/status',true);x.send();}";
  h += "function triggerScan(){var a=encodeURIComponent(document.getElementById('inScanAddr').value);var c=document.getElementById('inScanCnt').value;var x=new XMLHttpRequest();x.onload=function(){fetchData();};x.open('GET','/api/scan?addr='+a+'&cnt='+c,true);x.send();}";
  h += "function triggerWrite(){var a=encodeURIComponent(document.getElementById('inWrAddr').value);var v=encodeURIComponent(document.getElementById('inWrVal').value);var f=encodeURIComponent(document.getElementById('inWrFunc').value);var x=new XMLHttpRequest();x.onload=function(){fetchData();};x.open('GET','/api/write?addr='+a+'&val='+v+'&func='+f,true);x.send();}";
  h += "function saveSettings(){var pvRegVal=document.getElementById('inPvReg').value;var pvScDiag=normNum(document.getElementById('inPvScaleDiag').value);var pvFnVal=document.getElementById('inPvFunc').value;";
  h += "var u='/api/save?apSsid='+encodeURIComponent(document.getElementById('apSsid').value)+'&apPass='+encodeURIComponent(document.getElementById('apPass').value)+'&ssid='+encodeURIComponent(document.getElementById('wfSsid').value)+'&pass='+encodeURIComponent(document.getElementById('wfPass').value)+'&sPv='+encodeURIComponent(pvScDiag)+'&pvReg='+encodeURIComponent(pvRegVal)+'&pvFunc='+encodeURIComponent(pvFnVal)+'&gridExpW='+document.getElementById('gridExpW').value+'&maxChg='+encodeURIComponent(normNum(document.getElementById('maxChg').value))+'&d1En='+(document.getElementById('d1En').checked?1:0)+'&d1St='+encodeURIComponent(document.getElementById('d1St').value)+'&d1Et='+encodeURIComponent(document.getElementById('d1Et').value)+'&d1W='+document.getElementById('d1W').value+'&d2En='+(document.getElementById('d2En').checked?1:0)+'&d2St='+encodeURIComponent(document.getElementById('d2St').value)+'&d2Et='+encodeURIComponent(document.getElementById('d2Et').value)+'&d2W='+document.getElementById('d2W').value;";
  h += "var x=new XMLHttpRequest();x.onload=function(){alert('Da luu!');cfgLoaded=false;fetchData();};x.open('GET',u,true);x.send();}";

  h += "var grwPvDir=0,grwAcDir=0,grwPhase=0;";
  h += "function animGrwFlow(){";
  h += "grwPhase=(grwPhase+0.018)%1;";
  h += "var pvG=document.getElementById('g-pv-dots'),acG=document.getElementById('g-ac-dots');";
  h += "if(pvG){var pr=pvG.querySelectorAll('rect');for(var i=0;i<pr.length;i++){";
  h += "if(grwPvDir===0){pr[i].setAttribute('class','grw-pill off');}";
  h += "else{var t=(grwPhase+i*0.5)%1;var x=(grwPvDir>0)?(t*102):(102-t*102);pr[i].setAttribute('class','grw-pill');pr[i].setAttribute('x',x.toFixed(1));}}}";
  h += "if(acG){var ar=acG.querySelectorAll('rect');for(var i=0;i<ar.length;i++){";
  h += "if(grwAcDir===0){ar[i].setAttribute('class','grw-pill ac off');}";
  h += "else{var t=(grwPhase+i*0.5)%1;var x=(grwAcDir>0)?(t*102):(102-t*102);ar[i].setAttribute('class','grw-pill ac');ar[i].setAttribute('x',x.toFixed(1));}}}";
  h += "requestAnimationFrame(animGrwFlow);}";
  h += "requestAnimationFrame(animGrwFlow);";

  h += "var GRW_HOST='http://192.168.5.15',grwInit=false;";
  h += "function updGrwW(){var p=Math.max(0,Math.min(100,parseInt(document.getElementById('g-pct').value||0)));document.getElementById('g-w').innerText='('+(p*50)+'W)';}";
  h += "function pollGrw(){fetch(GRW_HOST+'/api/status').then(r=>r.json()).then(d=>{";
  h += "var st=document.getElementById('g-st');st.innerText=d.ok?'Online 5.15':'Mat RS485';st.style.color=d.ok?'#4ade80':'#facc15';";
  h += "var pvW=Math.round(d.pvW||0),acW=Math.round(d.acW||0);";
  h += "document.getElementById('g-pv').innerText=pvW+' W';document.getElementById('g-ac').innerText=acW+' W';";
  h += "grwPvDir=(pvW>2)?1:0;";
  h += "grwAcDir=(acW>2)?1:((acW<-2)?-1:0);";
  h += "document.getElementById('g-day').innerText=Number(d.eToday||0).toFixed(1)+' kWh';document.getElementById('g-tot').innerText=Number(d.eTotal||0).toFixed(1)+' kWh';";
  h += "document.getElementById('g-pv1').innerText=Number(d.vpv1||0).toFixed(1)+' V | '+Number(d.ipv1||0).toFixed(1)+' A | '+Math.round(d.pv1W||0)+' W';";
  h += "document.getElementById('g-pv2').innerText=Number(d.vpv2||0).toFixed(1)+' V | '+Number(d.ipv2||0).toFixed(1)+' A | '+Math.round(d.pv2W||0)+' W';";
  h += "document.getElementById('g-acinfo').innerText=Number(d.vac||0).toFixed(1)+' V | '+Number(d.iac||0).toFixed(1)+' A | '+Number(d.fac||50).toFixed(2)+' Hz';";
  h += "document.getElementById('g-tempcode').innerText=Number(d.tempC||0).toFixed(1)+' C | Code: '+(d.code!==undefined?d.code:1);";
  h += "if(!grwInit&&document.activeElement.id!=='g-pct'){document.getElementById('g-full').checked=!!d.full;document.getElementById('g-meter').checked=(d.meter!==undefined?!!d.meter:true);document.getElementById('g-pct').value=(d.pct!==undefined?d.pct:10);updGrwW();grwInit=true;}";
  h += "}).catch(()=>{var st=document.getElementById('g-st');st.innerText='Offline 5.15';st.style.color='#f87171';grwPvDir=0;grwAcDir=0;});}";
  h += "function saveGrw(){var f=document.getElementById('g-full').checked?1:0,m=document.getElementById('g-meter').checked?1:0,p=document.getElementById('g-pct').value;updGrwW();";
  h += "fetch(GRW_HOST+'/api/ctrl?full='+f+'&meter='+m+'&pct='+p).then(r=>r.text()).then(t=>alert(t)).catch(()=>alert('Loi ket noi 192.168.5.15'));}";
  h += "setInterval(pollGrw,2500);pollGrw();";
  h += "setInterval(fetchData,2000);fetchData();";
  h += "</script></body></html>";
  return h;
}

String buildUpdatePage() {
  String p = "";
  p += "<!DOCTYPE html><html lang='vi'><head><meta charset='UTF-8'>";
  p += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  p += "<title>Nạp Firmware OTA (.bin)</title><style>";
  p += "*{box-sizing:border-box;margin:0;padding:0;font-family:sans-serif}";
  p += "body{background:#0b111e;color:#eef3fb;padding:20px;max-width:480px;margin:0 auto}";
  p += ".box{background:#131c2e;border:1px solid #1f2d47;border-radius:20px;padding:22px 20px}";
  p += "h2{margin-bottom:10px;color:#60a5fa;font-size:24px;font-weight:800}";
  p += "p{font-size:14px;color:#94a3b8;margin-bottom:18px;line-height:1.45}";
  p += ".file-wrap{background:#0b1220;border:1px solid #24334d;border-radius:14px;padding:12px;margin-bottom:18px}";
  p += "input[type=file]{width:100%;color:#eef3fb;font-size:14px}";
  p += ".btn{width:100%;background:#10b981;color:#04130d;border:none;padding:14px;border-radius:14px;font-size:16px;font-weight:800;cursor:pointer}";
  p += ".prog{width:100%;background:#0b1220;border:1px solid #1f2d47;border-radius:999px;height:16px;margin-top:18px;overflow:hidden;display:none}";
  p += ".bar{height:100%;width:0%;background:#22c55e;border-radius:999px;transition:width 0.15s}";
  p += "#st{margin-top:12px;font-size:15px;font-weight:700;color:#fbbf24}";
  p += "a{display:inline-flex;align-items:center;gap:6px;margin-top:18px;color:#60a5fa;text-decoration:none;font-size:15px;font-weight:700}";
  p += "</style></head><body><div class='box'>";
  p += "<h2>Nạp Firmware OTA (.bin)</h2>";
  p += "<p>Chọn file <b>.bin</b> rồi bấm Nạp lên ESP32. Không tắt nguồn khi đang nạp.</p>";
  p += "<div class='file-wrap'><input type='file' id='fwFile' accept='.bin'></div>";
  p += "<button class='btn' id='btnUpload' onclick='uploadFw()'>Nạp .bin lên ESP32</button>";
  p += "<div class='prog' id='progBox'><div class='bar' id='progBar'></div></div>";
  p += "<div id='st'></div>";
  p += "<a href='/'>&larr; Quay lại trang chính</a></div>";
  p += "<script>";
  p += "function uploadFw(){";
  p += "var inp=document.getElementById('fwFile');";
  p += "var f=inp.files&&inp.files[0];";
  p += "if(!f){alert('Hãy chọn file .bin trước!');return;}";
  p += "var btn=document.getElementById('btnUpload');";
  p += "var box=document.getElementById('progBox');";
  p += "var bar=document.getElementById('progBar');";
  p += "var st=document.getElementById('st');";
  p += "btn.disabled=true;btn.style.opacity='0.7';";
  p += "box.style.display='block';bar.style.width='0%';";
  p += "st.style.color='#fbbf24';st.innerText='Đang nạp: 0%';";
  p += "var fd=new FormData();fd.append('firmware',f,f.name);";
  p += "var x=new XMLHttpRequest();";
  p += "x.upload.onprogress=function(e){";
  p += "if(e.lengthComputable){var pct=Math.round((e.loaded/e.total)*100);bar.style.width=pct+'%';st.innerText='Đang nạp: '+pct+'%';}";
  p += "};";
  p += "function startBackTimer(){var sec=7;st.style.color='#22c55e';st.innerText='Nạp 100% thành công! Quay lại trang chính sau '+sec+'s...';var iv=setInterval(function(){sec--;if(sec>0){st.innerText='Nạp 100% thành công! Quay lại trang chính sau '+sec+'s...';}else{clearInterval(iv);location.href='/';}},1000);}";
  p += "x.onload=function(){if(x.status===200){bar.style.width='100%';startBackTimer();}else{btn.disabled=false;btn.style.opacity='1';st.style.color='#f87171';st.innerText='Lỗi nạp OTA ('+x.status+')';}};";
  p += "x.onerror=function(){if(bar.style.width==='100%'){startBackTimer();}else{btn.disabled=false;btn.style.opacity='1';st.style.color='#f87171';st.innerText='Mất kết nối khi đang nạp!';}};";
  p += "x.open('POST','/update',true);x.send(fd);";
  p += "}";
  p += "</script></body></html>";
  return p;
}

void handleRoot() {
  server.send(200, "text/html", buildHtmlPage());
}

void handleUpdateGet() {
  server.send(200, "text/html", buildUpdatePage());
}

void handleUpdateUpload() {
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    otaUploading = true;
    Update.abort();
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
      otaUploading = false;
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.isRunning()) {
      Update.write(upload.buf, upload.currentSize);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.isRunning() && Update.end(true)) {
      otaUploading = false;
      server.send(200, "text/plain", "OK");
      delay(500);
      ESP.restart();
    } else {
      otaUploading = false;
      server.send(500, "text/plain", "FAIL");
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    otaUploading = false;
  }
}

void handleStatus() {
  struct tm timeinfo;
  char timeStr[16] = "--:--:--";
  bool ntpOk = (WiFi.status() == WL_CONNECTED) && getLocalTime(&timeinfo, 5);
  if (ntpOk) {
    strftime(timeStr, sizeof(timeStr), "%H:%M:%S", &timeinfo);
  }

  updateTodaySenHist(false);

  float cleanA = bmsOk ? sanitizeBmsCurrent(batCurrent) : 0.0f;
  float batW = batVoltage * cleanA;
  int activeExportW = getPvGridExportWatts();
  int allowedW = 0;
  float effDisA = getActiveDischargeAmps(&allowedW);

  uint8_t curD = ntpOk ? (uint8_t)timeinfo.tm_mday : 1;
  uint8_t curM = ntpOk ? (uint8_t)(timeinfo.tm_mon + 1) : (senCal.savedMonth > 0 ? senCal.savedMonth : 1);
  uint16_t curY = ntpOk ? (uint16_t)(timeinfo.tm_year + 1900) : (senCal.savedYear > 0 ? senCal.savedYear : 2027);
  int dimNow = daysInMonthIno((int)curY, (int)curM);
  if ((int)curD > dimNow) curD = (uint8_t)dimNow;

  int showDays = constrain((int)curD, 1, dimNow);
  int showMons = constrain((int)curM, 1, 12);

  float dayStore = (curD >= 1 && curD <= dimNow && senCal.savedMonth == curM && senCal.savedYear == curY)
                     ? (senCal.dayPv10[curD - 1] * 0.1f)
                     : 0.0f;
  float showPvDay = max(kwhPv, dayStore);
  float deltaDay = max(0.0f, showPvDay - dayStore);

  float monStore = (curM >= 1 && curM <= 12 && senCal.savedYear == curY)
                     ? (senCal.monthPv10[curM - 1] * 0.1f)
                     : 0.0f;
  float showPvMon = monStore + deltaDay;
  float showPvTot = (senCal.totalPv10 * 0.1f) + deltaDay;

  String safeSsid = cfg.wifi_ssid; safeSsid.replace("\"", "'");
  String safePass = cfg.wifi_pass; safePass.replace("\"", "'");
  String safeApSsid = cfg.ap_ssid; safeApSsid.replace("\"", "'");
  String safeApPass = cfg.ap_pass; safeApPass.replace("\"", "'");
  String safeRawTxRx = lastRawRxHex; safeRawTxRx.replace("\"", "'");
  String staIpStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "0.0.0.0";
  int rssiVal = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  bool isStaticIp = cfg.wifi_ssid.equalsIgnoreCase(DEFAULT_SSID);

  String json = "{";
  json += "\"time\":\"" + String(timeStr) + "\",";
  json += "\"ntp\":" + String(ntpOk ? "true" : "false") + ",";
  json += "\"isStatic\":" + String(isStaticIp ? "true" : "false") + ",";
  json += "\"allowedW\":" + String(allowedW) + ",";
  json += "\"weatherOk\":" + String(weatherOk ? "true" : "false") + ",";
  json += "\"weatherTemp\":" + String(weatherOk ? weatherTempC : 0.0f, 1) + ",";
  json += "\"apSsid\":\"" + safeApSsid + "\",";
  json += "\"apIp\":\"" + WiFi.softAPIP().toString() + "\",";
  json += "\"wifiSsid\":\"" + safeSsid + "\",";
  json += "\"wifiIp\":\"" + staIpStr + "\",";
  json += "\"wifiRssi\":" + String(rssiVal) + ",";
  json += "\"pvW\":" + String(invPvEffW, 1) + ",";
  json += "\"pvRawW\":" + String(invPvRawW, 1) + ",";
  json += "\"gridW\":" + String(invGridW, 1) + ",";
  json += "\"loadW\":" + String(invLoadW, 1) + ",";
  json += "\"soc\":" + String(batSoc, 1) + ",";
  json += "\"batV\":" + String(batVoltage, 2) + ",";
  json += "\"batA\":" + String(cleanA, 2) + ",";
  json += "\"batW\":" + String(batW, 1) + ",";
  json += "\"batTemp\":" + String(batTemp, 1) + ",";
  json += "\"invTemp\":" + String(invTemp, 1) + ",";
  json += "\"effDisA\":" + String(effDisA, 1) + ",";
  json += "\"activeExportW\":" + String(activeExportW) + ",";
  json += "\"rs485Ok\":" + String(rs485Ok ? "true" : "false") + ",";
  json += "\"canOk\":" + String(canOk ? "true" : "false") + ",";
  json += "\"bmsOk\":" + String(bmsOk ? "true" : "false") + ",";
  json += "\"bmsUartA\":" + String(bmsCurrentFromUart ? "true" : "false") + ",";
  json += "\"bmsFrames\":" + String(bmsFrameCount) + ",";
  json += "\"mbId\":" + String(cfg.modbus_id) + ",";
  json += "\"rsTx\":" + String(rs485TxCount) + ",";
  json += "\"rsOk\":" + String(rs485OkCount) + ",";
  json += "\"canTx\":" + String(canTxCount) + ",";
  json += "\"canErr\":" + String(canErrCount) + ",";
  json += "\"rawTxRx\":\"" + safeRawTxRx + "\",";
  json += "\"kwhPv\":" + String(showPvDay, 2) + ",";
  json += "\"pvMon\":" + String(showPvMon, 1) + ",";
  json += "\"pvTot\":" + String(showPvTot, 1) + ",";
  json += "\"dim\":" + String(dimNow) + ",";
  json += "\"showDays\":" + String(showDays) + ",";
  json += "\"showMons\":" + String(showMons) + ",";
  json += "\"curD\":" + String(curD) + ",\"curM\":" + String(curM) + ",\"curY\":" + String(curY) + ",";
  json += "\"kwhChg\":" + String(kwhChg, 2) + ",";
  json += "\"kwhDis\":" + String(kwhDis, 2) + ",";
  json += "\"kwhBuy\":" + String(kwhBuy, 2) + ",";
  json += "\"kwhSell\":" + String(kwhSell, 2) + ",";
  json += "\"kwhLoad\":" + String(kwhLoad, 2) + ",";
  json += "\"dHist\":[";
  for (int i = 0; i < showDays; i++) {
    if (i > 0) json += ",";
    float vDay = (senCal.savedMonth == curM && senCal.savedYear == curY) ? (senCal.dayPv10[i] * 0.1f) : 0.0f;
    if (curD == (i + 1) && showPvDay > vDay) vDay = showPvDay;
    json += String(vDay, 1);
  }
  json += "],\"mHist\":[";
  for (int m = 0; m < showMons; m++) {
    if (m > 0) json += ",";
    float vMon = (senCal.savedYear == curY) ? (senCal.monthPv10[m] * 0.1f) : 0.0f;
    if (curM == (m + 1) && deltaDay > 0.0f) vMon += deltaDay;
    json += String(vMon, 1);
  }
  json += "],";

  json += "\"cells\":[";
  for (int i = 0; i < 8; i++) json += String(cellV[i], 3) + (i < 7 ? "," : "");
  json += "],";

  json += "\"raw\":[";
  for (int i = 0; i < 16; i++) json += String(rawRegs[i]) + (i < 15 ? "," : "");
  json += "],";

  String safeScan = scanResultText;
  safeScan.replace("\"", "'");
  json += "\"scanRes\":\"" + safeScan + "\",";

  String safeWrite = writeResultText;
  safeWrite.replace("\"", "'");
  json += "\"writeRes\":\"" + safeWrite + "\",";

  String pvRegHex = "0x" + String(cfg.pv_reg_addr, HEX);
  json += "\"cfg\":{";
  json += "\"apSsid\":\"" + safeApSsid + "\",\"apPass\":\"" + safeApPass + "\",";
  json += "\"ssid\":\"" + safeSsid + "\",\"pass\":\"" + safePass + "\",";
  json += "\"pvRegHex\":\"" + pvRegHex + "\",\"pvFunc\":" + String(cfg.pv_func) + ",";
  json += "\"iGrid\":" + String(cfg.idx_grid) + ",\"sGrid\":" + String(cfg.scale_grid, 3) + ",";
  json += "\"iLoad\":" + String(cfg.idx_load) + ",\"sLoad\":" + String(cfg.scale_load, 3) + ",";
  json += "\"iPv\":" + String(cfg.idx_pv) + ",\"sPv\":" + String(cfg.scale_pv, 3) + ",";
  json += "\"gridExpW\":" + String(cfg.grid_export_w) + ",";
  json += "\"maxChg\":" + String(cfg.max_charge_a, 1) + ",\"maxDis\":" + String(cfg.max_discharge_a, 1);
  char schBuf[160];
  snprintf(schBuf, sizeof(schBuf),
           ",\"d1En\":%d,\"d1St\":\"%02d:%02d\",\"d1Et\":\"%02d:%02d\",\"d1W\":%d,\"d2En\":%d,\"d2St\":\"%02d:%02d\",\"d2Et\":\"%02d:%02d\",\"d2W\":%d",
           cfg.dis1_en, cfg.dis1_sh, cfg.dis1_sm, cfg.dis1_eh, cfg.dis1_em, cfg.dis1_w,
           cfg.dis2_en, cfg.dis2_sh, cfg.dis2_sm, cfg.dis2_eh, cfg.dis2_em, cfg.dis2_w);
  json += String(schBuf);
  json += "}}";

  server.send(200, "application/json", json);
}

void handleScan() {
  if (server.hasArg("addr")) {
    String a = server.arg("addr");
    cfg.scan_addr = (uint16_t)strtol(a.c_str(), NULL, 0);
  }
  if (server.hasArg("cnt")) {
    cfg.scan_count = constrain(server.arg("cnt").toInt(), 8, 64);
  }
  runCustomScan();
  server.send(200, "text/plain", "OK");
}

void handleWrite() {
  uint16_t regAddr = 0x2000;
  if (server.hasArg("addr")) {
    String a = server.arg("addr");
    a.trim();
    regAddr = (uint16_t)strtol(a.c_str(), NULL, 0);
  }
  String fn = server.hasArg("func") ? server.arg("func") : "06";
  String valStr = server.hasArg("val") ? server.arg("val") : "0";
  valStr.trim();

  if (fn == "10") {
    uint16_t vals[8] = {0};
    int cnt = 0;
    int startIdx = 0;
    while (startIdx <= (int)valStr.length() && cnt < 8) {
      int commaIdx = valStr.indexOf(',', startIdx);
      String part = (commaIdx >= 0) ? valStr.substring(startIdx, commaIdx) : valStr.substring(startIdx);
      part.trim();
      if (part.length() > 0) {
        vals[cnt++] = (uint16_t)strtol(part.c_str(), NULL, 0);
      }
      if (commaIdx < 0) break;
      startIdx = commaIdx + 1;
    }
    if (cnt <= 0) {
      writeResultText = "Loi: chua nhap gia tri ghi";
    } else if (writeMultiRegisters10(cfg.modbus_id, regAddr, vals, (uint16_t)cnt)) {
      writeResultText = "Ghi OK (0x10) tai 0x" + String(regAddr, HEX) + " (" + String(cnt) + " thanh ghi)";
    } else {
      writeResultText = "Loi ghi (0x10) tai 0x" + String(regAddr, HEX);
    }
  } else {
    uint16_t regVal = (uint16_t)strtol(valStr.c_str(), NULL, 0);
    if (writeSingleRegister06(cfg.modbus_id, regAddr, regVal)) {
      writeResultText = "Ghi OK (0x06) tai 0x" + String(regAddr, HEX) + " = " + String(regVal);
    } else {
      writeResultText = "Loi ghi (0x06) tai 0x" + String(regAddr, HEX);
    }
  }
  server.send(200, "text/plain", "OK");
}

void handleSave() {
  bool wifiChanged = false;
  if (server.hasArg("apSsid") && server.arg("apSsid") != cfg.ap_ssid) {
    cfg.ap_ssid = server.arg("apSsid");
    wifiChanged = true;
  }
  if (server.hasArg("apPass") && server.arg("apPass") != cfg.ap_pass) {
    cfg.ap_pass = server.arg("apPass");
    wifiChanged = true;
  }
  if (server.hasArg("ssid") && server.arg("ssid") != cfg.wifi_ssid) {
    cfg.wifi_ssid = server.arg("ssid");
    wifiChanged = true;
  }
  if (server.hasArg("pass") && server.arg("pass") != cfg.wifi_pass) {
    cfg.wifi_pass = server.arg("pass");
    wifiChanged = true;
  }
  if (server.hasArg("pvReg")) {
    String rStr = server.arg("pvReg");
    rStr.trim();
    if (rStr.length() > 0) {
      uint16_t parsedAddr = (uint16_t)strtol(rStr.c_str(), NULL, 0);
      cfg.pv_reg_addr = parsedAddr;
      if (parsedAddr >= 0x1300 && parsedAddr < 0x1310) {
        cfg.idx_pv = (uint8_t)(parsedAddr - 0x1300);
      }
    }
  }
  if (server.hasArg("pvFunc")) {
    int fnVal = server.arg("pvFunc").toInt();
    cfg.pv_func = (fnVal == 4) ? 0x04 : 0x03;
  }
  if (server.hasArg("iGrid")) cfg.idx_grid = server.arg("iGrid").toInt();
  if (server.hasArg("sGrid")) { String s = server.arg("sGrid"); s.replace(',', '.'); cfg.scale_grid = s.toFloat(); }
  if (server.hasArg("iLoad")) cfg.idx_load = server.arg("iLoad").toInt();
  if (server.hasArg("sLoad")) { String s = server.arg("sLoad"); s.replace(',', '.'); cfg.scale_load = s.toFloat(); }
  if (server.hasArg("iPv"))   cfg.idx_pv = server.arg("iPv").toInt();
  if (server.hasArg("sPv"))   { String s = server.arg("sPv"); s.replace(',', '.'); cfg.scale_pv = s.toFloat(); }
  if (server.hasArg("gridExpW")) cfg.grid_export_w = (int)server.arg("gridExpW").toInt();
  if (server.hasArg("maxChg")) {
    String s = server.arg("maxChg"); s.replace(',', '.');
    float ca = s.toFloat();
    cfg.max_charge_a = (ca < 0.0f) ? 0.0f : ca;
  }
  if (server.hasArg("maxDis")) {
    String s = server.arg("maxDis"); s.replace(',', '.');
    float da = s.toFloat();
    cfg.max_discharge_a = (da < 0.0f) ? 0.0f : da;
  }
  if (server.hasArg("d1En")) cfg.dis1_en = server.arg("d1En").toInt();
  if (server.hasArg("d1St")) sscanf(server.arg("d1St").c_str(), "%hhu:%hhu", &cfg.dis1_sh, &cfg.dis1_sm);
  if (server.hasArg("d1Et")) sscanf(server.arg("d1Et").c_str(), "%hhu:%hhu", &cfg.dis1_eh, &cfg.dis1_em);
  if (server.hasArg("d1W"))  cfg.dis1_w  = server.arg("d1W").toInt();

  if (server.hasArg("d2En")) cfg.dis2_en = server.arg("d2En").toInt();
  if (server.hasArg("d2St")) sscanf(server.arg("d2St").c_str(), "%hhu:%hhu", &cfg.dis2_sh, &cfg.dis2_sm);
  if (server.hasArg("d2Et")) sscanf(server.arg("d2Et").c_str(), "%hhu:%hhu", &cfg.dis2_eh, &cfg.dis2_em);
  if (server.hasArg("d2W"))  cfg.dis2_w  = server.arg("d2W").toInt();

  if (cfg.grid_export_w == 0) {
    lastSentExportW = 0;
    writeSingleRegister06(cfg.modbus_id, 0x30BA, 0);
  } else {
    lastSentExportW = -1;
  }
  saveConfig();
  server.send(200, "text/plain", "SAVED");
  if (wifiChanged) {
    delay(300);
    ntpConfigured = false;
    connectWiFiModes();
  }
}

// === TU DONG NGAT LUOI SENERGY QUA RELAY OPTO (GPIO 25) ===
#define SEN_GRID_RELAY_PIN 25
bool senGridContactorOn = true;
uint8_t senCtMode = 0; // 0: Tu dong (15-20%), 1: Dong cung, 2: Ngat cung
float senOffSoc = 15.0f;
float senOnSoc  = 20.0f;
unsigned long lowSocTimerMs = 0;

void applyContactorState(bool turnOn) {
  digitalWrite(SEN_GRID_RELAY_PIN, turnOn ? HIGH : LOW);
  senGridContactorOn = turnOn;
}

void updateSenergyGridContactor() {
  if (senCtMode == 1) { if (!senGridContactorOn) applyContactorState(true); return; }
  if (senCtMode == 2) { if (senGridContactorOn) applyContactorState(false); return; }
  if (!bmsOk || batVoltage < 15.0f) return;

  unsigned long now = millis();
  if (senGridContactorOn) {
    if (batSoc < senOffSoc) {
      if (lowSocTimerMs == 0) lowSocTimerMs = now;
      if (now - lowSocTimerMs >= 15000) {
        applyContactorState(false);
        lowSocTimerMs = 0;
      }
    } else {
      lowSocTimerMs = 0;
    }
  } else {
    if (batSoc >= senOnSoc) {
      applyContactorState(true);
    }
  }
}

void setup() {
  Serial.begin(115200);
  loadConfig();
  loadSenHist();
  updateTodaySenHist(false);

  SerialInv.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);
  SerialBMS.begin(115200, SERIAL_8N1, BMS_RX, BMS_TX);
  setupCan();

  connectWiFiModes();
  ArduinoOTA.setHostname("Senergy-4K-ESP32");
  ArduinoOTA.begin();
  pinMode(SEN_GRID_RELAY_PIN, OUTPUT);
  prefs.begin("senergy_cfg", true);
  senCtMode = prefs.getUChar("ct_mode", 0);
  prefs.end();
  applyContactorState(senCtMode != 2);

  server.on("/api/ct", HTTP_GET, []() {
    if (server.hasArg("mode")) {
      senCtMode = (uint8_t)server.arg("mode").toInt();
      prefs.begin("senergy_cfg", false);
      prefs.putUChar("ct_mode", senCtMode);
      prefs.end();
      if (senCtMode == 1) applyContactorState(true);
      else if (senCtMode == 2) applyContactorState(false);
    }
    String json = "{\"on\":" + String(senGridContactorOn ? 1 : 0) + ",\"mode\":" + String(senCtMode) + "}";
    server.send(200, "application/json", json);
  });

  server.on("/", handleRoot);
  server.on("/api/status", handleStatus);
  server.on("/api/scan", handleScan);
  server.on("/api/write", handleWrite);
  server.on("/api/save", handleSave);
  server.on("/update", HTTP_GET, handleUpdateGet);
  server.on("/update", HTTP_POST, []() {
    if (!Update.hasError()) {
      server.send(200, "text/plain", "OK");
    }
  }, handleUpdateUpload);
  server.begin();

  lastEnergyMs = millis();
}

void loop() {
  server.handleClient();
  if (!otaUploading) {
    ArduinoOTA.handle();
    parseJkBms();
    maintainWiFiSta();
  }

  unsigned long now = millis();
  static unsigned long lastPoll = 0;
  if (!otaUploading && (now - lastPoll >= 1500)) {
    lastPoll = now;
    pollSenergy();
    syncSenergyExportRegister();

    requestJkBms();
    sendPylonCanFrames();
    updateSenergyGridContactor();
  }

  if (!otaUploading && WiFi.status() == WL_CONNECTED && (now - lastWeatherMs >= 600000 || lastWeatherMs == 0)) {
    lastWeatherMs = now;
    fetchWeatherTemp();
  }

  if (!otaUploading && (now - lastEnergyMs >= 2000)) {
    float hours = (now - lastEnergyMs) / 3600000.0f;
    lastEnergyMs = now;

    struct tm timeinfo;
    if (WiFi.status() == WL_CONNECTED && getLocalTime(&timeinfo, 5)) {
      if (lastDay != -1 && lastDay != timeinfo.tm_mday) {
        saveSenHist();
        kwhPv = kwhChg = kwhDis = kwhBuy = kwhSell = kwhLoad = 0.0f;
      }
      lastDay = timeinfo.tm_mday;
    }

    if (invPvEffW > 0) kwhPv += (invPvEffW / 1000.0f) * hours;
    if (invLoadW > 0) kwhLoad += (invLoadW / 1000.0f) * hours;
    if (invGridW > 0) kwhBuy += (invGridW / 1000.0f) * hours;
    else if (invGridW < 0) kwhSell += (-invGridW / 1000.0f) * hours;

    if (bmsOk) {
      float cleanA = sanitizeBmsCurrent(batCurrent);
      float batW = batVoltage * cleanA;
      if (batW > 0) kwhChg += (batW / 1000.0f) * hours;
      else if (batW < 0) kwhDis += (-batW / 1000.0f) * hours;
    }

    static unsigned long lastHistSaveMs = 0;
    bool persistNow = (now - lastHistSaveMs >= 60000);
    if (persistNow) lastHistSaveMs = now;
    updateTodaySenHist(persistNow);

    if (now - lastEnergySaveMs >= 900000) {
      lastEnergySaveMs = now;
      prefs.begin("senergy_cfg", false);
      prefs.putFloat("k_pv", kwhPv); prefs.putFloat("k_chg", kwhChg);
      prefs.putFloat("k_dis", kwhDis); prefs.putFloat("k_buy", kwhBuy);
      prefs.putFloat("k_sell", kwhSell); prefs.putFloat("k_load", kwhLoad);
      prefs.putInt("k_day", lastDay);
      prefs.end();
    }
  }
}
