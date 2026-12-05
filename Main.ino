// ==========================================
// ESP32 BLE SERVICE & CHARACTERISTIC SCANNER
// ==========================================
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>

// Nếu biết tên hoặc địa chỉ MAC BLE của Senergy thì điền vào đây;
// để trống "" nếu muốn tự kết nối thiết bị đầu tiên có tên chứa "Senergy"/"BLE"/"Solar" hoặc thiết bị mạnh nhất.
static const char* TARGET_NAME_CONTAINS = "";
static const char* TARGET_MAC_ADDR      = "";

static const int SCAN_SECONDS = 6;

static BLEAdvertisedDevice* gTargetDevice = nullptr;
static bool gFoundTarget = false;

class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    String name = advertisedDevice.getName().c_str();
    String addr = advertisedDevice.getAddress().toString().c_str();
    int rssi = advertisedDevice.getRSSI();

    Serial.printf("[SCAN] MAC: %s | RSSI: %d dBm | Name: %s\n",
                  addr.c_str(), rssi, name.length() ? name.c_str() : "(none)");

    bool matchMac = (strlen(TARGET_MAC_ADDR) > 0) &&
                    addr.equalsIgnoreCase(String(TARGET_MAC_ADDR));

    String lowerName = name;
    lowerName.toLowerCase();
    String filterName = String(TARGET_NAME_CONTAINS);
    filterName.toLowerCase();
    bool matchName = (filterName.length() > 0) &&
                     (lowerName.indexOf(filterName) >= 0);

    if (matchMac || matchName) {
      if (gTargetDevice != nullptr) {
        delete gTargetDevice;
        gTargetDevice = nullptr;
      }
      gTargetDevice = new BLEAdvertisedDevice(advertisedDevice);
      gFoundTarget = true;
      BLEDevice::getScan()->stop();
    } else if (filterName.length() == 0 && strlen(TARGET_MAC_ADDR) == 0 && !gFoundTarget) {
      // Nếu không lọc tên/MAC, ưu tiên thiết bị có tên gợi ý biến tầng/BLE
      if (lowerName.indexOf("senergy") >= 0 ||
          lowerName.indexOf("solar") >= 0 ||
          lowerName.indexOf("inv") >= 0 ||
          lowerName.indexOf("ble") >= 0) {
        gTargetDevice = new BLEAdvertisedDevice(advertisedDevice);
        gFoundTarget = true;
        BLEDevice::getScan()->stop();
      }
    }
  }
};

void printCharacteristicProps(BLERemoteCharacteristic* chr) {
  Serial.print("      Props: [");
  bool first = true;
  auto addProp = [&](bool cond, const char* label) {
    if (!cond) return;
    if (!first) Serial.print(", ");
    Serial.print(label);
    first = false;
  };
  addProp(chr->canRead(), "READ");
  addProp(chr->canWrite(), "WRITE");
  addProp(chr->canWriteNoResponse(), "WRITE_NR");
  addProp(chr->canNotify(), "NOTIFY");
  addProp(chr->canIndicate(), "INDICATE");
  addProp(chr->canBroadcast(), "BROADCAST");
  Serial.println("]");
}

void dumpServicesAndChars(BLEClient* client) {
  std::map<std::string, BLERemoteService*>* services = client->getServices();
  if (services == nullptr || services->empty()) {
    Serial.println("[BLE] Khong tim thay Service nao.");
    return;
  }

  Serial.printf("[BLE] Tim thay %u Service:\n", (unsigned)services->size());
  int sIdx = 0;
  for (auto& sPair : *services) {
    sIdx++;
    BLERemoteService* pService = sPair.second;
    if (!pService) continue;

    Serial.printf("  #%d Service UUID: %s\n", sIdx, pService->getUUID().toString().c_str());

    std::map<std::string, BLERemoteCharacteristic*>* chars = pService->getCharacteristics();
    if (chars == nullptr || chars->empty()) {
      Serial.println("    (Khong co Characteristic)");
      continue;
    }

    int cIdx = 0;
    for (auto& cPair : *chars) {
      cIdx++;
      BLERemoteCharacteristic* pChr = cPair.second;
      if (!pChr) continue;

      Serial.printf("    - Char #%d UUID: %s (Handle: 0x%04X)\n",
                    cIdx,
                    pChr->getUUID().toString().c_str(),
                    pChr->getHandle());
      printCharacteristicProps(pChr);

      if (pChr->canRead()) {
        std::string val = pChr->readValue();
        Serial.printf("      Read (%u bytes): ", (unsigned)val.size());
        for (size_t i = 0; i < val.size(); i++) {
          Serial.printf("%02X ", (uint8_t)val[i]);
        }
        Serial.println();
      }
    }
  }
}

void runBleScanAndDump() {
  gFoundTarget = false;
  if (gTargetDevice != nullptr) {
    delete gTargetDevice;
    gTargetDevice = nullptr;
  }

  Serial.println("\n=== BAT DAU QUET BLE ===");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new ScanCallbacks(), false);
  pScan->setActiveScan(true);
  pScan->setInterval(1349);
  pScan->setWindow(449);
  pScan->start(SCAN_SECONDS, false);

  if (!gFoundTarget || gTargetDevice == nullptr) {
    Serial.println("[BLE] Chua tu chon duoc thiet bi dich. Hay xem danh sach [SCAN] o tren va dien TARGET_MAC_ADDR hoac TARGET_NAME_CONTAINS.");
    pScan->clearResults();
    return;
  }

  Serial.printf("[BLE] Dang ket noi toi %s (%s)...\n",
                gTargetDevice->getName().c_str(),
                gTargetDevice->getAddress().toString().c_str());

  BLEClient* pClient = BLEDevice::createClient();
  bool connected = pClient->connect(gTargetDevice);
  pScan->clearResults();

  if (!connected) {
    Serial.println("[BLE] Ket noi that bai (co the bien tang dang ket noi voi app khac hoac can ma/phien rieng).");
    delete pClient;
    return;
  }

  Serial.println("[BLE] Da ket noi thanh cong! Dang doc Service & Characteristic...");
  dumpServicesAndChars(pClient);

  pClient->disconnect();
  delete pClient;
  Serial.println("=== KET THUC QUET BLE ===\n");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Khoi tao ESP32 BLE Scanner...");
  BLEDevice::init("");
  runBleScanAndDump();
}

void loop() {
  static unsigned long lastRun = 0;
  if (millis() - lastRun >= 20000) {
    lastRun = millis();
    runBleScanAndDump();
  }
  delay(50);
}
