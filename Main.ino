// ==========================================
// ESP32 WIFI + BLE SCANNER (CORE 3.x)
// ==========================================
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>

static const char* WIFI_SSID = "TUAN BIEN";
static const char* WIFI_PASS = "76767676";
static const char* AP_SSID   = "ESP32_SolarBMS";
static const char* AP_PASS   = "12345678";

static const char* TARGET_NAME_CONTAINS = "BLE0414PH";
static const int SCAN_SECONDS = 5;

WebServer server(80);
static String bleLogText = "Chua quet BLE.";
static String ipText = "";
static bool bleBusy = false;

static BLEAdvertisedDevice* gTargetDevice = nullptr;
static bool gFoundTarget = false;

static void appendBleLog(const String& line) {
  Serial.println(line);
  if (bleLogText.length() > 14000) {
    bleLogText = bleLogText.substring(bleLogText.length() - 9000);
  }
  bleLogText += line + "\n";
}

class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    String name = advertisedDevice.getName().c_str();
    String addr = advertisedDevice.getAddress().toString().c_str();
    int rssi = advertisedDevice.getRSSI();

    char buf[160];
    snprintf(buf, sizeof(buf), "[SCAN] %s | %s | %d dBm",
             addr.c_str(), name.length() ? name.c_str() : "(none)", rssi);
    appendBleLog(String(buf));

    String lowerName = name;
    lowerName.toLowerCase();
    String filterName = String(TARGET_NAME_CONTAINS);
    filterName.toLowerCase();

    if ((filterName.length() > 0 && lowerName.indexOf(filterName) >= 0) ||
        (filterName.length() == 0 && (lowerName.indexOf("ble") >= 0 ||
                                      lowerName.indexOf("senergy") >= 0 ||
                                      lowerName.indexOf("solar") >= 0))) {
      if (gTargetDevice != nullptr) {
        delete gTargetDevice;
        gTargetDevice = nullptr;
      }
      gTargetDevice = new BLEAdvertisedDevice(advertisedDevice);
      gFoundTarget = true;
      BLEDevice::getScan()->stop();
    }
  }
};

static String propsToString(BLERemoteCharacteristic* chr) {
  String p = "";
  auto add = [&](bool ok, const char* s) {
    if (!ok) return;
    if (p.length() > 0) p += ",";
    p += s;
  };
  add(chr->canRead(), "READ");
  add(chr->canWrite(), "WRITE");
  add(chr->canWriteNoResponse(), "WRITE_NR");
  add(chr->canNotify(), "NOTIFY");
  add(chr->canIndicate(), "INDICATE");
  return p;
}

static void dumpServicesAndChars(BLEClient* client) {
  std::map<std::string, BLERemoteService*>* services = client->getServices();
  if (services == nullptr || services->empty()) {
    appendBleLog("[BLE] Khong tim thay Service.");
    return;
  }

  appendBleLog("[BLE] Tim thay " + String((unsigned)services->size()) + " Service:");
  int sIdx = 0;
  for (auto& sPair : *services) {
    sIdx++;
    BLERemoteService* pService = sPair.second;
    if (!pService) continue;

    appendBleLog("  S#" + String(sIdx) + " " + String(pService->getUUID().toString().c_str()));

    std::map<std::string, BLERemoteCharacteristic*>* chars = pService->getCharacteristics();
    if (chars == nullptr || chars->empty()) continue;

    int cIdx = 0;
    for (auto& cPair : *chars) {
      cIdx++;
      BLERemoteCharacteristic* pChr = cPair.second;
      if (!pChr) continue;

      char hBuf[24];
      snprintf(hBuf, sizeof(hBuf), "0x%04X", pChr->getHandle());
      String line = "    C#" + String(cIdx) + " " + String(pChr->getUUID().toString().c_str()) +
                    " [" + propsToString(pChr) + "] (" + String(hBuf) + ")";

      if (pChr->canRead()) {
        String val = pChr->readValue();
        line += " -> " + String((unsigned)val.length()) + "B:";
        size_t showN = min((size_t)val.length(), (size_t)16);
        for (size_t i = 0; i < showN; i++) {
          char bHex[4];
          snprintf(bHex, sizeof(bHex), "%02X", (uint8_t)val[i]);
          line += bHex;
        }
      }
      appendBleLog(line);
    }
  }
}

static void runBleScanOnce() {
  if (bleBusy) return;
  bleBusy = true;
  bleLogText = "";
  gFoundTarget = false;
  if (gTargetDevice != nullptr) {
    delete gTargetDevice;
    gTargetDevice = nullptr;
  }

  appendBleLog("=== QUET BLE (" + String(TARGET_NAME_CONTAINS) + ") ===");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new ScanCallbacks(), false);
  pScan->setActiveScan(true);
  pScan->setInterval(1349);
  pScan->setWindow(449);
  pScan->start(SCAN_SECONDS, false);

  if (!gFoundTarget || gTargetDevice == nullptr) {
    appendBleLog("[BLE] Khong thay thiet bi khop.");
    pScan->clearResults();
    bleBusy = false;
    return;
  }

  appendBleLog("[BLE] Ket noi " + String(gTargetDevice->getAddress().toString().c_str()) + "...");
  BLEClient* pClient = BLEDevice::createClient();
  bool ok = pClient->connect(gTargetDevice);
  pScan->clearResults();

  if (!ok) {
    appendBleLog("[BLE] Ket noi that bai.");
    delete pClient;
    bleBusy = false;
    return;
  }

  dumpServicesAndChars(pClient);
  pClient->disconnect();
  delete pClient;
  appendBleLog("=== HOAN TAT ===");
  bleBusy = false;
}

static void handleRoot() {
  String html = "<!doctype html><html lang='vi'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>BLE Scan</title>";
  html += "<style>body{font-family:sans-serif;background:#070d1a;color:#f1f5f9;margin:0;padding:12px}.box{background:#0f192e;border:1px solid #24365c;border-radius:12px;padding:12px;margin-bottom:12px}button{padding:10px 14px;border:0;border-radius:8px;background:#0284c7;color:#fff;font-weight:700;width:100%;margin-top:8px;cursor:pointer}pre{white-space:pre-wrap;word-break:break-word;background:#070d1a;padding:10px;border-radius:8px;border:1px solid #1e293b;font-size:12px;max-height:420px;overflow:auto}</style></head><body>";
  html += "<div class='box'><b>ESP32 BLE SCANNER</b><div style='font-size:12px;color:#94a3b8;margin-top:4px'>IP: " + ipText + " | Target: " + String(TARGET_NAME_CONTAINS) + "</div>";
  html += "<form method='POST' action='/scan'><button type='submit'>Quet BLE0414PH ngay</button></form></div>";
  html += "<div class='box'><b>Ket qua Service & Characteristic</b><pre>" + bleLogText + "</pre></div>";
  html += "<form class='box' method='POST' action='/update' enctype='multipart/form-data'><b>Nap lai OTA (.bin)</b><input type='file' name='update' accept='.bin' required style='width:100%;margin-top:6px'><button type='submit'>Nap OTA</button></form>";
  html += "</body></html>";
  server.send(200, "text/html; charset=utf-8", html);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 12000) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    ipText = WiFi.localIP().toString() + " (AP: " + WiFi.softAPIP().toString() + ")";
  } else {
    ipText = "AP: " + WiFi.softAPIP().toString();
  }

  BLEDevice::init("");

  server.on("/", HTTP_GET, handleRoot);
  server.on("/scan", HTTP_POST, []() {
    runBleScanOnce();
    server.sendHeader("Location", "/");
    server.send(303);
  });
  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain; charset=utf-8", Update.hasError() ? "OTA Loi" : "OTA Thanh cong, dang khoi dong lai...");
    delay(1000);
    ESP.restart();
  }, []() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      Update.write(up.buf, up.currentSize);
    } else if (up.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });
  server.begin();

  runBleScanOnce();
}

void loop() {
  server.handleClient();
  delay(10);
}
