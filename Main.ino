// ============================================================================
// ESP32 BLE SCANNER CHO BIEN TAN (SENERGY BLE0414PH) - CORE 3.1.1
// ============================================================================
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>

static const char* TARGET_NAME_CONTAINS = "BLE0414PH";
static const char* TARGET_MAC_ADDR      = ""; // Vi du: "aa:bb:cc:dd:ee:ff" (de trong neu quet theo ten)
static const int   SCAN_SECONDS         = 6;
static const int   RESCAN_INTERVAL_MS   = 20000;

static BLEAdvertisedDevice* gTargetDevice = nullptr;
static bool gFoundTarget = false;

class InverterScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    String devName = String(advertisedDevice.getName().c_str());
    String devMac  = String(advertisedDevice.getAddress().toString().c_str());
    int rssi       = advertisedDevice.getRSSI();

    Serial.printf("[SCAN] MAC: %s | RSSI: %d dBm | Name: %s\n",
                  devMac.c_str(),
                  rssi,
                  devName.length() > 0 ? devName.c_str() : "(no name)");

    bool matchMac = (strlen(TARGET_MAC_ADDR) > 0) &&
                    devMac.equalsIgnoreCase(String(TARGET_MAC_ADDR));

    String lowerName   = devName;
    lowerName.toLowerCase();
    String lowerTarget = String(TARGET_NAME_CONTAINS);
    lowerTarget.toLowerCase();

    bool matchName = (lowerTarget.length() > 0) &&
                     (lowerName.indexOf(lowerTarget) >= 0);

    if (matchMac || matchName) {
      if (gTargetDevice != nullptr) {
        delete gTargetDevice;
        gTargetDevice = nullptr;
      }
      gTargetDevice = new BLEAdvertisedDevice(advertisedDevice);
      gFoundTarget  = true;
      BLEDevice::getScan()->stop();
    }
  }
};

static void printChrProps(BLERemoteCharacteristic* chr) {
  Serial.print("      Props: [");
  bool first = true;
  auto pushProp = [&](bool ok, const char* label) {
    if (!ok) return;
    if (!first) Serial.print(", ");
    Serial.print(label);
    first = false;
  };

  pushProp(chr->canRead(), "READ");
  pushProp(chr->canWrite(), "WRITE");
  pushProp(chr->canWriteNoResponse(), "WRITE_NR");
  pushProp(chr->canNotify(), "NOTIFY");
  pushProp(chr->canIndicate(), "INDICATE");
  pushProp(chr->canBroadcast(), "BROADCAST");
  Serial.println("]");
}

static void dumpInverterGatt(BLEClient* client) {
  std::map<std::string, BLERemoteService*>* services = client->getServices();
  if (services == nullptr || services->empty()) {
    Serial.println("[BLE] Khong tim thay Service nao.");
    return;
  }

  Serial.printf("[BLE] Tim thay %u Service:\n", (unsigned)services->size());
  int svcIndex = 0;

  for (auto& svcPair : *services) {
    svcIndex++;
    BLERemoteService* pSvc = svcPair.second;
    if (pSvc == nullptr) continue;

    Serial.printf("  #%d Service UUID: %s\n",
                  svcIndex,
                  pSvc->getUUID().toString().c_str());

    std::map<std::string, BLERemoteCharacteristic*>* chars = pSvc->getCharacteristics();
    if (chars == nullptr || chars->empty()) {
      Serial.println("    (Khong co Characteristic)");
      continue;
    }

    int chrIndex = 0;
    for (auto& chrPair : *chars) {
      chrIndex++;
      BLERemoteCharacteristic* pChr = chrPair.second;
      if (pChr == nullptr) continue;

      Serial.printf("    - Char #%d UUID: %s | Handle: 0x%04X\n",
                    chrIndex,
                    pChr->getUUID().toString().c_str(),
                    pChr->getHandle());
      printChrProps(pChr);

      if (pChr->canRead()) {
        String val = pChr->readValue();
        Serial.printf("      Read (%u bytes): ", (unsigned)val.length());
        for (size_t i = 0; i < val.length(); i++) {
          Serial.printf("%02X ", (uint8_t)val[i]);
        }
        Serial.println();
      }
    }
  }
}

static void scanAndDumpInverterBle() {
  gFoundTarget = false;
  if (gTargetDevice != nullptr) {
    delete gTargetDevice;
    gTargetDevice = nullptr;
  }

  Serial.println("\n================ QUET BLE BIEN TAN ================");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new InverterScanCallbacks(), false);
  pScan->setActiveScan(true);
  pScan->setInterval(1349);
  pScan->setWindow(449);
  pScan->start(SCAN_SECONDS, false);

  if (!gFoundTarget || gTargetDevice == nullptr) {
    Serial.println("[BLE] Chua thay thiet bi khop. Hay kiem tra lai ten/MAC hoac ngat ket noi app dien thoai.");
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
    Serial.println("[BLE] Ket noi BLE that bai.");
    delete pClient;
    return;
  }

  Serial.println("[BLE] Da ket noi! Dang liet ke Service & Characteristic...");
  dumpInverterGatt(pClient);

  pClient->disconnect();
  delete pClient;
  Serial.println("================ KET THUC QUET ================\n");
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("Khoi tao ESP32 BLE Scanner cho bien tan...");

  BLEDevice::init("");
  scanAndDumpInverterBle();
}

void loop() {
  static unsigned long lastScanMs = 0;
  if (millis() - lastScanMs >= RESCAN_INTERVAL_MS) {
    lastScanMs = millis();
    scanAndDumpInverterBle();
  }
  delay(50);
}
