#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include "driver/twai.h"
#include "esp_task_wdt.h"

// ===== 1. CAU HINH CHAN =====
#define CAN_TX 5         
#define CAN_RX 4         
#define LED_PIN 2        // Đèn xanh trên board ESP32
#define WDT_SEC 8

const char* AP_SSID = "JK-BMS";
const char* AP_PASS = "12345678";

WebServer server(80);
Preferences prefs;

// ===== 2. CAU HINH THONG SO (LƯU VÀO FLASH) =====
struct Config {
  float maxChg, maxDis, chgV, disV;
  float cvFull, cvZero, dvFull, dvZero;
  float tHot, tCut, tMinChg;
  float curInv, canOn;
} cfg;

void setDefaults() {
  cfg.maxChg = 50;   cfg.maxDis = 50;
  cfg.chgV = 28.4;   cfg.disV = 24.0;
  cfg.cvFull = 3.45; cfg.cvZero = 3.60;
  cfg.dvFull = 3.05; cfg.dvZero = 2.90;
  cfg.tHot = 45; cfg.tCut = 55; cfg.tMinChg = 2;
  cfg.curInv = 0; cfg.canOn = 1;
}

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void validateCfg() {
  cfg.maxChg = clampf(cfg.maxChg, 0, 300);
  cfg.maxDis = clampf(cfg.maxDis, 0, 300);
  cfg.chgV   = clampf(cfg.chgV, 20, 30);
  cfg.disV   = clampf(cfg.disV, 18, 28);
  cfg.cvFull = clampf(cfg.cvFull, 3.20, 3.65);
  cfg.cvZero = clampf(cfg.cvZero, cfg.cvFull, 3.65);
  cfg.dvZero = clampf(cfg.dvZero, 2.50, 3.20);
  cfg.dvFull = clampf(cfg.dvFull, cfg.dvZero, 3.30);
  cfg.tCut   = clampf(cfg.tCut, 30, 70);
  cfg.tHot   = clampf(cfg.tHot, 20, cfg.tCut);
  cfg.tMinChg = clampf(cfg.tMinChg, -10, 15);
  cfg.curInv = cfg.curInv > 0.5 ? 1 : 0;
  cfg.canOn  = cfg.canOn > 0.5 ? 1 : 0;
}

void loadCfg() {
  setDefaults();
  prefs.begin("bms", true);
  if (prefs.getBytesLength("cfg") == sizeof(cfg)) prefs.getBytes("cfg", &cfg, sizeof(cfg));
  prefs.end();
  validateCfg();
}

void saveCfg() {
  validateCfg();
  prefs.begin("bms", false);
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
  prefs.end();
}

// ===== 3. DU LIEU BMS & BLE =====
float cell[32]; int cellCount = 0;
float totalV = 0, currentA = 0, tMos = 0, t1 = 0, t2 = 0;
int soc = 0;
float chgLimit = 0, disLimit = 0;
unsigned long lastData = 0, lastScan = 0, lastCan = 0;
bool canFault = false;
bool canReady = false;
String bleStatus = "Dang tim BMS...";

static BLEUUID SVC((uint16_t)0xFFE0), CHR((uint16_t)0xFFE1);
BLEAdvertisedDevice* target = nullptr;
BLERemoteCharacteristic* chr = nullptr;
BLEClient* client = nullptr;
bool doConnect = false, bleOK = false;
uint8_t frame[400]; int fLen = 0;

int16_t  i16(int p){ return (int16_t)(frame[p] | (frame[p+1] << 8)); }
uint16_t u16(int p){ return frame[p] | (frame[p+1] << 8); }
int32_t  i32(int p){ return (int32_t)(frame[p] | (frame[p+1]<<8) | (frame[p+2]<<16) | ((uint32_t)frame[p+3]<<24)); }

void parseCellInfo() {
  int n = 0;
  float sumV = 0;
  for (int c = 0; c < 24; c++) {
    uint16_t mv = u16(6 + c * 2);
    if (mv > 0) { cell[n] = mv / 1000.0; sumV += cell[n]; n++; }
  }
  cellCount = n;
  
  totalV   = sumV;                  
  currentA = i32(158) / 1000.0;     
  t1       = i16(162) * 0.1;        
  t2       = i16(164) * 0.1;        
  tMos     = i16(144) * 0.1;        
  soc      = frame[173];            
  lastData = millis();
}

static void notifyCB(BLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
  if (len >= 4 && d[0]==0x55 && d[1]==0xAA && d[2]==0xEB && d[3]==0x90) fLen = 0;
  if (fLen + len > sizeof(frame)) { fLen = 0; return; }
  memcpy(frame + fLen, d, len); fLen += len;
  if (fLen >= 300) {
    uint8_t crc = 0; for (int i = 0; i < 299; i++) crc += frame[i];
    if (crc == frame[299] && frame[4] == 0x02) parseCellInfo();
    fLen = 0;
  }
}

void sendCmd(uint8_t cmd) {
  if (!chr) return;
  uint8_t f[20] = {0xAA,0x55,0x90,0xEB,cmd,0x00};
  uint8_t crc = 0; for (int i = 0; i < 19; i++) crc += f[i];
  f[19] = crc;
  chr->writeValue(f, 20, false);
}

class ScanCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice d) {
    String name = String(d.getName().c_str());
    if ((d.haveServiceUUID() && d.isAdvertisingService(SVC)) || name.startsWith("JK")) {
      BLEDevice::getScan()->stop();
      target = new BLEAdvertisedDevice(d);
      doConnect = true;
    }
  }
};

class ClientCB : public BLEClientCallbacks {
  void onConnect(BLEClient*) {}
  void onDisconnect(BLEClient*) { 
    bleOK = false; bleStatus = "Mat ket noi, dang tim lai..."; 
  }
};

bool connectBMS() {
  client = BLEDevice::createClient();
  client->setClientCallbacks(new ClientCB());
  
  if (!client->connect(target)) { delete client; client = nullptr; return false; }
  
  BLERemoteService* s = client->getService(SVC);
  if (!s) { client->disconnect(); delete client; client = nullptr; return false; }
  
  chr = s->getCharacteristic(CHR);
  if (!chr) { client->disconnect(); delete client; client = nullptr; return false; }
  
  chr->registerForNotify(notifyCB);
  delay(300); sendCmd(0x97); delay(300); sendCmd(0x96); 
  
  bleOK = true;
  bleStatus = "Da ket noi: " + String(target->getName().c_str());
  return true;
}

// ===== 4. TINH TOAN VA GUI 
