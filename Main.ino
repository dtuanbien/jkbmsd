// ==========================================
// ESP32 COMPACT WIFI + BLE SCANNER (<1.25MB)
// ==========================================
#include <WiFi.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>

static const char* WIFI_SSID = "TUAN BIEN";
static const char* WIFI_PASS = "76767676";
static const char* AP_SSID   = "ESP32_SolarBMS";
static const char* AP_PASS   = "12345678";
static const char* TARGET_NAME = "BLE0414PH";

static WiFiServer tcpServer(80);
static String bleOut = "Chua quet.";
static BLEAdvertisedDevice* gDev = nullptr;
static bool gFound = false;

static void logLine(const String& s) {
  Serial.println(s);
  if (bleOut.length() > 8000) bleOut = bleOut.substring(bleOut.length() - 5000);
  bleOut += s + "\n";
}

class ScanCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice d) override {
    String n = d.getName().c_str();
    String a = d.getAddress().toString().c_str();
    logLine(a + " | " + (n.length() ? n : "-") + " | " + String(d.getRSSI()) + "dBm");
    String ln = n; ln.toLowerCase();
    String lt = String(TARGET_NAME); lt.toLowerCase();
    if ((lt.length() && ln.indexOf(lt) >= 0) || (!lt.length() && (ln.indexOf("ble") >= 0 || ln.indexOf("senergy") >= 0))) {
      delete gDev;
      gDev = new BLEAdvertisedDevice(d);
      gFound = true;
      BLEDevice::getScan()->stop();
    }
  }
};

static String getProps(BLERemoteCharacteristic* c) {
  String p = "";
  if (c->canRead()) p += "R ";
  if (c->canWrite()) p += "W ";
  if (c->canWriteNoResponse()) p += "WNR ";
  if (c->canNotify()) p += "N ";
  if (c->canIndicate()) p += "I ";
  return p;
}

static void scanBleNow() {
  bleOut = "";
  gFound = false;
  delete gDev; gDev = nullptr;

  logLine("=== SCAN BLE ===");
  BLEScan* s = BLEDevice::getScan();
  s->setAdvertisedDeviceCallbacks(new ScanCB(), false);
  s->setActiveScan(true);
  s->start(5, false);

  if (!gFound || !gDev) {
    logLine("Khong thay thiet bi khop.");
    s->clearResults();
    return;
  }

  logLine("Ket noi " + String(gDev->getAddress().toString().c_str()));
  BLEClient* cl = BLEDevice::createClient();
  bool ok = cl->connect(gDev);
  s->clearResults();
  if (!ok) {
    logLine("Ket noi that bai.");
    delete cl;
    return;
  }

  auto* svcs = cl->getServices();
  if (svcs && !svcs->empty()) {
    for (auto& sp : *svcs) {
      auto* ps = sp.second;
      if (!ps) continue;
      logLine("SVC " + String(ps->getUUID().toString().c_str()));
      auto* chrs = ps->getCharacteristics();
      if (!chrs) continue;
      for (auto& cp : *chrs) {
        auto* pc = cp.second;
        if (!pc) continue;
        String line = "  CHR " + String(pc->getUUID().toString().c_str()) + " [" + getProps(pc) + "]";
        if (pc->canRead()) {
          String v = pc->readValue();
          line += " (" + String(v.length()) + "B):";
          for (size_t i = 0; i < min((size_t)v.length(), (size_t)12); i++) {
            char b[4]; snprintf(b, sizeof(b), "%02X", (uint8_t)v[i]); line += b;
          }
        }
        logLine(line);
      }
    }
  } else {
    logLine("Khong co Service.");
  }
  cl->disconnect();
  delete cl;
  logLine("=== XONG ===");
}

static void serveHttp() {
  WiFiClient client = tcpServer.available();
  if (!client) return;

  String req = "";
  unsigned long t0 = millis();
  while (client.connected() && millis() - t0 < 1000) {
    while (client.available()) {
      char c = client.read();
      req += c;
      if (req.endsWith("\r\n\r\n")) goto got_req;
    }
  }
got_req:
  bool doScan = req.startsWith("POST /scan");
  while (client.available()) client.read();

  if (doScan) {
    client.print("HTTP/1.1 303 See Other\r\nLocation: /\r\nConnection: close\r\n\r\n");
    client.stop();
    scanBleNow();
    return;
  }

  String ipStr = (WiFi.status() == WL_CONNECTED)
    ? (WiFi.localIP().toString() + " / AP " + WiFi.softAPIP().toString())
    : ("AP " + WiFi.softAPIP().toString());

  client.print("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n");
  client.print("<!doctype html><html><meta name='viewport' content='width=device-width,initial-scale=1'><body style='background:#070d1a;color:#f1f5f9;font-family:sans-serif;padding:12px'>");
  client.print("<h3>BLE0414PH Scanner</h3><div>IP: " + ipStr + "</div>");
  client.print("<form method='POST' action='/scan'><button style='padding:10px;width:100%;margin:10px 0;background:#0284c7;color:#fff;border:0;border-radius:8px;font-weight:700'>Quet BLE0414PH ngay</button></form>");
  client.print("<pre style='background:#0f192e;padding:10px;border-radius:8px;white-space:pre-wrap;font-size:12px'>" + bleOut + "</pre>");
  client.print("</body></html>");
  client.stop();
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(200);

  BLEDevice::init("");
  tcpServer.begin();
  scanBleNow();
}

void loop() {
  serveHttp();
  delay(5);
}
