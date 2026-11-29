// ==========================================
// 1. CẤU HÌNH BLYNK & WIFI
// ==========================================
#define BLYNK_TEMPLATE_ID   "TMPLxxxxxx"
#define BLYNK_TEMPLATE_NAME "SolarBMSMonitor"
#define BLYNK_AUTH_TOKEN    "YApwHwb_atq5PAiQzC-0qHsb74EPLW6e"

#define BLYNK_PRINT Serial
#include <algorithm>
#include <string>
#include <WiFi.h>
#include <Preferences.h>
#include <BlynkSimpleEsp32.h>
#include <WebServer.h>
#include <Update.h>
#include <HardwareSerial.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>

const char* DEFAULT_WIFI_SSID = "TUAN BIEN";
const char* DEFAULT_WIFI_PASS = "76767676";

const char* AP_SSID = "ESP32_SolarBMS";
const char* AP_PASS = "12345678";

const char* TARGET_BMS_MAC = "c8:47:8c:10:79:7a";

const unsigned long POLL_MS  = 3000;
const unsigned long BLYNK_MS = 3000;
const unsigned long BLE_SCAN_RETRY_MS = 8000;

// ==========================================
// 2. CHÂN GIAO TIẾP PHẦN CỨNG & BLE JK-BMS
// ==========================================
#define RS485_RX_PIN 27
#define RS485_TX_PIN 26
#define RS485_BAUD   9600
#define SENERGY_ID   1

#define BMS_RX_PIN   16
#define BMS_TX_PIN   17
#define BMS_BAUD     115200

static BLEUUID JK_SERVICE_UUID("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID JK_CHAR_UUID("0000ffe1-0000-1000-8000-00805f9b34fb");
static BLEUUID JK_ALT_SERVICE_UUID("0000ff00-0000-1000-8000-00805f9b34fb");
static BLEUUID JK_ALT_CHAR_UUID("0000ff01-0000-1000-8000-00805f9b34fb");

HardwareSerial Serial485(1);
HardwareSerial SerialBMS(2);
WebServer server(80);
Preferences prefs;

// ==========================================
// 3. DỮ LIỆU ĐO ĐẠC & CÀI ĐẶT (8S 280AH)
// ==========================================
struct SystemState {
  float pvW = 0.0f;
  float gridW = 0.0f;
  float loadW = 0.0f;
  float backupLoadW = 0.0f;
  float batW = 0.0f;
  float batV = 0.0f;
  float batA = 0.0f;
  int   soc = 0;
  float cellV[8] = {0};
  float cellMinV = 0.0f;
  float cellMaxV = 0.0f;
  float cellDeltaMv = 0.0f;

  float batNominalAh = 280.0f;
  float totalCapWh   = 7168.0f;
  float remainCapWh  = 0.0f;
  float remainCapAh  = 0.0f;

  int   invChargeMaxW = 2000;
  int   invDischargeMaxW = 2000;
  int   disWindowPowerW = 1500;
  float invChargeVolt = 27.6f;
  float invDischargeCutV = 23.2f;
  int   chgStartHour = 9;
  int   chgEndHour = 15;
  int   disStartHour = 18;
  int   disEndHour = 23;
  int   gridExportLimitW = 0;

  float bmsMaxChargeA = 100.0f;
  float bmsMaxDischargeA = 100.0f;

  String wifiSsid = "";
  String wifiPass = "";
  bool   staConnected = false;
  String activeIp = "";
  bool   bleConnected = false;
  String bleDeviceName = "";
};

SystemState st;
unsigned long lastPoll  = 0;
unsigned long lastBlynk = 0;
unsigned long lastBleTry = 0;

static bool hasFoundDevice = false;
static std::string foundMacStd = "";
static BLEClient* bleClient = nullptr;
static BLERemoteCharacteristic* bleWriteChar = nullptr;
static bool doBleConnect = false;

String normalizeMac(const char* raw) {
  String m(raw ? raw : "");
  m.trim();
  m.replace(" ", "");
  m.toLowerCase();
  return m;
}

void updateBatteryCapacityCalc() {
  float refV = (st.batV > 10.0f) ? st.batV : 25.6f;
  st.totalCapWh  = st.batNominalAh * refV;
  float ratio    = (float)std::max(0, std::min(100, st.soc)) / 100.0f;
  st.remainCapAh = st.batNominalAh * ratio;
  st.remainCapWh = st.totalCapWh * ratio;
}

// ==========================================
// 4. PHÂN TÍCH GÓI DỮ LIỆU JK-BMS
// ==========================================
void parseJKPacket(const uint8_t* buf, size_t len) {
  if (!buf || len < 20) return;

  float mn = 99.0f, mx = 0.0f;
  bool foundCell = false;

  for (size_t i = 0; i + 3 < len; i++) {
    if (buf[i] == 0x79) {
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
      }
    } else if (buf[i] == 0x83 && (i + 2) < len) {
      float v = (((uint16_t)buf[i + 1] << 8) | buf[i + 2]) * 0.01f;
      if (v > 10.0f && v < 120.0f) st.batV = v;
    } else if (buf[i] == 0x84 && (i + 2) < len) {
      int16_t rawA = (int16_t)(((uint16_t)buf[i + 1] << 8) | buf[i + 2]);
      st.batA = rawA * 0.01f;
    } else if (buf[i] == 0x85 && (i + 1) < len) {
      uint8_t s = buf[i + 1];
      if (s <= 100) st.soc = (int)s;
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
// 5. KẾT NỐI BLUETOOTH BLE (ESP32 4.0.0)
// ==========================================
class JKScanCallbacks : public BLEScanCallbacks {
  void onResult(BLEAdvertisedDevice* advertisedDevice) override {
    if (!advertisedDevice) return;
    std::string rawAddr = advertisedDevice->getAddress().toString();
    String addr = normalizeMac(rawAddr.c_str());
    String want = normalizeMac(TARGET_BMS_MAC);
    String devName(advertisedDevice->getName().c_str());
    String upperName = devName;
    upperName.toUpperCase();

    bool matchMac  = (addr == want);
    bool matchName = (upperName.indexOf("JK") >= 0) ||
                     (upperName.indexOf("BMS") >= 0) ||
                     (upperName.indexOf("JIKONG") >= 0);

    if (matchMac || matchName) {
      foundMacStd = rawAddr;
      hasFoundDevice = true;
      st.bleDeviceName = devName.length() > 0 ? (devName + " [" + addr + "]") : addr;
      doBleConnect = true;
      BLEDevice::getScan()->stop();
    }
  }
  void onScanEnd(BLEScanResults results) override {}
};

class JKClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient* pClient) override {
    st.bleConnected = true;
  }
  void onDisconnect(BLEClient* pClient) override {
    st.bleConnected = false;
    bleWriteChar = nullptr;
  }
};

static void jkNotifyCallback(
  BLERemoteCharacteristic* pBLERemoteCharacteristic,
  uint8_t* pData,
  size_t length,
  bool isNotify
) {
  parseJKPacket(pData, length);
}

void writeBleBytes(BLERemoteCharacteristic* chr, const uint8_t* data, size_t len) {
  if (!chr) return;
  bool useResp = !chr->canWriteNoResponse() && chr->canWrite();
  chr->writeValue(const_cast<uint8_t*>(data), len, useResp);
}

void requestJKStatusBLE() {
  if (!st.bleConnected || !bleWriteChar) return;
  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  writeBleBytes(bleWriteChar, req, sizeof(req));
}

bool connectToJKDevice() {
  if (!hasFoundDevice || foundMacStd.empty()) return false;
  if (bleClient == nullptr) {
    bleClient = BLEDevice::createClient();
    bleClient->setClientCallbacks(new JKClientCallbacks());
  }
  BLEAddress addrObj(foundMacStd);
  if (!bleClient->connect(addrObj)) {
    st.bleConnected = false;
    return false;
  }

  BLERemoteService* pSvc = bleClient->getService(JK_SERVICE_UUID);
  BLEUUID targetCharUuid = JK_CHAR_UUID;
  if (!pSvc) {
    pSvc = bleClient->getService(JK_ALT_SERVICE_UUID);
    targetCharUuid = JK_ALT_CHAR_UUID;
  }
  if (!pSvc) {
    bleClient->disconnect();
    st.bleConnected = false;
    return false;
  }

  BLERemoteCharacteristic* pChr = pSvc->getCharacteristic(targetCharUuid);
  if (!pChr) {
    bleClient->disconnect();
    st.bleConnected = false;
    return false;
  }

  bleWriteChar = pChr;
  if (pChr->canNotify()) {
    pChr->registerForNotify(jkNotifyCallback, true, false);
    BLERemoteDescriptor* pDesc = pChr->getDescriptor(BLEUUID((uint16_t)0x2902));
    if (pDesc) {
      uint8_t onVal[2] = {0x01, 0x00};
      pDesc->writeValue(onVal, 2, true);
    }
  }
  st.bleConnected = true;
  requestJKStatusBLE();
  return true;
}

void initBLE() {
  BLEDevice::init("ESP32_SolarBMS");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setBLEScanCallbacks(new JKScanCallbacks());
  pScan->setActiveScan(true);
  pScan->setInterval(100);
  pScan->setWindow(80);
}

void serviceBLE() {
  if (doBleConnect && hasFoundDevice) {
    doBleConnect = false;
    connectToJKDevice();
    return;
  }

  if (bleClient != nullptr && !bleClient->isConnected()) {
    st.bleConnected = false;
  }

  unsigned long now = millis();
  if (!st.bleConnected && (now - lastBleTry >= BLE_SCAN_RETRY_MS)) {
    lastBleTry = now;
    if (hasFoundDevice) {
      connectToJKDevice();
    } else {
      BLEDevice::getScan()->start(3, false);
    }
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

void applySenergySettings() {
  const uint16_t REG_CHG_MAX_W      = 0x0100;
  const uint16_t REG_DISCHG_MAX_W   = 0x0101;
  const uint16_t REG_CHG_VOLT_X10   = 0x0102;
  const uint16_t REG_DISCHG_CUT_X10 = 0x0103;
  const uint16_t REG_CHG_START_H    = 0x0104;
  const uint16_t REG_CHG_END_H      = 0x0105;
  const uint16_t REG_DIS_START_H    = 0x0106;
  const uint16_t REG_DIS_END_H      = 0x0107;
  const uint16_t REG_EXPORT_LIMIT_W = 0x0108;
  const uint16_t REG_DIS_WIN_PWR_W  = 0x0109;

  writeSingleReg(SENERGY_ID, REG_CHG_MAX_W,      (uint16_t)std::max(0, std::min(4000, st.invChargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_DISCHG_MAX_W,   (uint16_t)std::max(0, std::min(4000, st.invDischargeMaxW)));
  writeSingleReg(SENERGY_ID, REG_CHG_VOLT_X10,   (uint16_t)(std::max(20.0f, std::min(32.0f, st.invChargeVolt)) * 10.0f));
  writeSingleReg(SENERGY_ID, REG_DISCHG_CUT_X10, (uint16_t)(std::max(18.0f, std::min(28.0f, st.invDischargeCutV)) * 10.0f));
  writeSingleReg(SENERGY_ID, REG_CHG_START_H,    (uint16_t)std::max(0, std::min(23, st.chgStartHour)));
  writeSingleReg(SENERGY_ID, REG_CHG_END_H,      (uint16_t)std::max(0, std::min(23, st.chgEndHour)));
  writeSingleReg(SENERGY_ID, REG_DIS_START_H,    (uint16_t)std::max(0, std::min(23, st.disStartHour)));
  writeSingleReg(SENERGY_ID, REG_DIS_END_H,      (uint16_t)std::max(0, std::min(23, st.disEndHour)));
  writeSingleReg(SENERGY_ID, REG_EXPORT_LIMIT_W, (uint16_t)std::max(0, std::min(4000, st.gridExportLimitW)));
  writeSingleReg(SENERGY_ID, REG_DIS_WIN_PWR_W,  (uint16_t)std::max(0, std::min(4000, st.disWindowPowerW)));
}

void pollSenergy() {
  uint16_t r[12] = {0};
  if (!readRegs(SENERGY_ID, 0x0000, 10, r)) return;
  st.pvW         = (float)r[0];
  st.gridW       = (float)((int16_t)r[1]);
  st.loadW       = (float)r[2];
  st.backupLoadW = (float)r[3];
  st.batW        = (float)((int16_t)r[4]);
}

// ==========================================
// 7. ĐỌC DỰ PHÒNG UART JK-BMS & GỬI DÒNG
// ==========================================
void sendJKFrameWithCrc(uint8_t* frame, size_t lenWithoutCrc) {
  uint32_t sum = 0;
  for (size_t i = 0; i < lenWithoutCrc; i++) sum += frame[i];
  frame[lenWithoutCrc]     = (sum >> 8) & 0xFF;
  frame[lenWithoutCrc + 1] = sum & 0xFF;

  if (st.bleConnected && bleWriteChar) {
    writeBleBytes(bleWriteChar, frame, lenWithoutCrc + 2);
    return;
  }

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
  if (st.bleConnected) {
    requestJKStatusBLE();
    return;
  }

  uint8_t req[21] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
  };
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(req, sizeof(req));
  SerialBMS.flush();

  uint8_t buf[320];
  size_t len = 0;
  unsigned long t0 = millis();
  while (len < sizeof(buf) && (millis() - t0) < 350) {
    if (SerialBMS.available()) {
      buf[len++] = SerialBMS.read();
      t0 = millis();
    }
  }
  if (len >= 60 && buf[0] == 0x4E && buf[1] == 0x57) {
    parseJKPacket(buf, len);
  }
}

// ==========================================
// 8. ĐẨY & NHẬN LỆNH QUA BLYNK
// ==========================================
BLYNK_WRITE(V11) {
  st.gridExportLimitW = std::max(0, std::min(4000, param.asInt()));
  applySenergySettings();
}

BLYNK_WRITE(V12) {
  st.invChargeMaxW = std::max(0, std::min(4000, param.asInt()));
  applySenergySettings();
}

BLYNK_WRITE(V13) {
  st.invDischargeMaxW = std::max(0, std::min(4000, param.asInt()));
  applySenergySettings();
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
  st.disWindowPowerW = std::max(0, std::min(4000, param.asInt()));
  applySenergySettings();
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
    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect(5000);
  } else {
    st.staConnected = false;
  }
}

// ==========================================
// 10. WEB GIÁM SÁT, CÀI ĐẶT, ĐỔI WIFI & OTA
// ==========================================
String renderMainPage() {
  updateBatteryCapacityCalc();
  String cells = "";
  for (int i = 0; i < 8; i++) {
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";
  }
  String netInfo = st.staConnected
    ? ("Đã nối Wi-Fi: " + st.wifiSsid + " (IP: " + st.activeIp + ")")
    : ("Chưa nối Wi-Fi nhà — Đang phát Wi-Fi nội bộ: " + String(AP_SSID) + " (192.168.4.1)");
  String bleInfo = st.bleConnected
    ? ("BLE BMS: Đã kết nối (" + st.bleDeviceName + ")")
    : ("BLE BMS: Đang dò MAC " + String(TARGET_BMS_MAC) + " (hãy tắt app JK-BMS trên điện thoại)");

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
  h += "input{width:95px;padding:6px;border-radius:6px;border:1px solid #3b4d70;background:#0b1220;color:#fff}";
  h += "a.btn,button{display:block;text-align:center;text-decoration:none;padding:9px 12px;border-radius:8px;border:0;background:#0284c7;color:#fff;font-weight:600;width:100%;box-sizing:border-box;margin-top:8px}";
  h += "a.sec{background:#334155}</style></head><body>";
  h += "<h3>Senergy 4kW & JK-BMS 8S 280Ah</h3>";
  h += "<div class='box'><div class='lbl'>Trạng thái mạng & Bluetooth BMS</div><div>" + netInfo + "</div><div class='sub'>" + bleInfo + "</div>";
  h += "<a class='btn sec' href='/wifi'>Cài lại Wi-Fi nhà (khi đổi Wi-Fi)</a></div>";

  h += "<div class='g'>";
  h += "<div class='box'><div class='lbl'>PV / Hòa lưới</div><div class='big'>" + String(st.pvW, 0) + "W / " + String(st.gridW, 0) + "W</div></div>";
  h += "<div class='box'><div class='lbl'>Tải / Dự phòng</div><div class='big'>" + String(st.loadW, 0) + "W / " + String(st.backupLoadW, 0) + "W</div></div>";
  h += "<div class='box'><div class='lbl'>Pin (W / Áp / Dòng)</div><div class='big'>" + String(st.batW, 0) + "W (" + String(st.batV, 2) + "V, " + String(st.batA, 1) + "A)</div></div>";
  h += "<div class='box'><div class='lbl'>SOC / Lệch Cell</div><div class='big'>" + String(st.soc) + "% / " + String(st.cellDeltaMv, 0) + "mV</div></div>";
  h += "<div class='box'><div class='lbl'>Tổng dung lượng lưu trữ</div><div class='big'>" + String(st.totalCapWh / 1000.0f, 2) + " kWh</div><div class='sub'>" + String(st.totalCapWh, 0) + " Wh (" + String(st.batNominalAh, 0) + "Ah)</div></div>";
  h += "<div class='box'><div class='lbl'>Dung lượng còn lại</div><div class='big'>" + String(st.remainCapWh / 1000.0f, 2) + " kWh</div><div class='sub'>" + String(st.remainCapWh, 0) + " Wh (" + String(st.remainCapAh, 1) + "Ah)</div></div>";
  h += "</div>";

  h += "<div class='cells'>" + cells + "</div>";

  h += "<form class='box' action='/save' method='POST'><b>Cài đặt Inverter Senergy 4kW & JK-BMS</b>";
  h += "<div class='row'><span>CS sạc tối đa (W)</span><input type='number' name='chg_w' value='" + String(st.invChargeMaxW) + "'></div>";
  h += "<div class='row'><span>CS xả tối đa (W)</span><input type='number' name='dis_w' value='" + String(st.invDischargeMaxW) + "'></div>";
  h += "<div class='row'><span>Áp sạc (V)</span><input type='number' step='0.1' name='chg_v' value='" + String(st.invChargeVolt, 1) + "'></div>";
  h += "<div class='row'><span>Áp xả cắt (V)</span><input type='number' step='0.1' name='dis_v' value='" + String(st.invDischargeCutV, 1) + "'></div>";
  h += "<div class='row'><span>Khung giờ sạc (h - h)</span><div><input type='number' min='0' max='23' name='cs_h' value='" + String(st.chgStartHour) + "' style='width:45px'> <input type='number' min='0' max='23' name='ce_h' value='" + String(st.chgEndHour) + "' style='width:45px'></div></div>";
  h += "<div class='row'><span>Khung giờ xả (h - h)</span><div><input type='number' min='0' max='23' name='ds_h' value='" + String(st.disStartHour) + "' style='width:45px'> <input type='number' min='0' max='23' name='de_h' value='" + String(st.disEndHour) + "' style='width:45px'></div></div>";
  h += "<div class='row'><span>CS theo khung giờ xả (W)</span><input type='number' min='0' max='4000' name='dis_wp' value='" + String(st.disWindowPowerW) + "'></div>";
  h += "<div class='row'><span>CS đẩy lưới (W)</span><input type='number' name='exp_w' value='" + String(st.gridExportLimitW) + "'></div>";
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
    if (server.hasArg("chg_w"))  st.invChargeMaxW = server.arg("chg_w").toInt();
    if (server.hasArg("dis_w"))  st.invDischargeMaxW = server.arg("dis_w").toInt();
    if (server.hasArg("chg_v"))  st.invChargeVolt = server.arg("chg_v").toFloat();
    if (server.hasArg("dis_v"))  st.invDischargeCutV = server.arg("dis_v").toFloat();
    if (server.hasArg("cs_h"))   st.chgStartHour = server.arg("cs_h").toInt();
    if (server.hasArg("ce_h"))   st.chgEndHour = server.arg("ce_h").toInt();
    if (server.hasArg("ds_h"))   st.disStartHour = server.arg("ds_h").toInt();
    if (server.hasArg("de_h"))   st.disEndHour = server.arg("de_h").toInt();
    if (server.hasArg("dis_wp")) st.disWindowPowerW = server.arg("dis_wp").toInt();
    if (server.hasArg("exp_w"))  st.gridExportLimitW = server.arg("exp_w").toInt();
    if (server.hasArg("bms_ca")) st.bmsMaxChargeA = server.arg("bms_ca").toFloat();
    if (server.hasArg("bms_da")) st.bmsMaxDischargeA = server.arg("bms_da").toFloat();

    applySenergySettings();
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

  initWifiWithFallback();
  initBLE();
  setupWeb();
}

void loop() {
  server.handleClient();
  if (st.staConnected && WiFi.status() == WL_CONNECTED) {
    Blynk.run();
  }
  serviceBLE();

  unsigned long now = millis();
  if (now - lastPoll >= POLL_MS) {
    lastPoll = now;
    pollJKBMS();
    pollSenergy();
    st.staConnected = (WiFi.status() == WL_CONNECTED);
    st.activeIp = st.staConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  }
  if (now - lastBlynk >= BLYNK_MS) {
    lastBlynk = now;
    pushToBlynk();
  }
}
