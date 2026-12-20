#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <HardwareSerial.h>
#include <driver/twai.h>
#include <time.h>
#include <math.h>
#include <WiFiClientSecure.h>
#include <mbedtls/md5.h>

// Sua YOUR_PASS_TUAN_BIEN thanh mat khau that cua Wi-Fi TUAN BIEN
const char* DEFAULT_SSID = "TUAN BIEN";
const char* DEFAULT_PASS = "YOUR_PASS_TUAN_BIEN";
const char* DEFAULT_AP_SSID = "Senergy-4K-ESP32";
const char* DEFAULT_AP_PASS = "12345678";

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
  uint8_t grw_harv_en;
  int grw_exp_w;
  uint16_t ac_en_reg;
  uint16_t ac_cur_reg;
  String grw_user;
  String grw_pass;

} cfg;
int activeAcChgA = 0;
unsigned long lastGrwHarvMs = 0;
struct GrowattInvData {
  String alias;
  String sn;
  bool online;
  float pacW;
  float eTodayKwh;
  float eTotalKwh;
  float vpv1;
  float vpv2;
  float vac;
  float tempC;
};
GrowattInvData grwInv[2];
int grwInvCount = 0;
String grwCookie = "";
String grwPlantIds[4];
int grwPlantCount = 0;
bool grwCloudOk = false;
String grwCloudMsg = "Chua dang nhap";
unsigned long lastGrwCloudMs = 0;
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

uint32_t canTxCount = 0;
uint32_t canErrCount = 0;
bool canOk = false;

float kwhPv = 0.0f, kwhChg = 0.0f, kwhDis = 0.0f, kwhBuy = 0.0f, kwhSell = 0.0f, kwhLoad = 0.0f;
unsigned long lastEnergyMs = 0;
unsigned long lastEnergySaveMs = 0;
int lastDay = -1;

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
  cfg.dis1_en = 1; cfg.dis1_sh = 17; cfg.dis1_sm = 30; cfg.dis1_eh = 22; cfg.dis1_em = 0; cfg.dis1_w = 1500;
  cfg.dis2_en = 1; cfg.dis2_sh = 22; cfg.dis2_sm = 0;  cfg.dis2_eh = 6;  cfg.dis2_em = 0; cfg.dis2_w = 500;
  cfg.grw_harv_en = 0; cfg.grw_exp_w = 400; cfg.ac_en_reg = 0x3050; cfg.ac_cur_reg = 0x3051;
  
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
  cfg.grw_harv_en = prefs.getUChar("grw_en", 0);
  cfg.grw_exp_w   = prefs.getInt("grw_exp", 400);
  cfg.ac_en_reg   = prefs.getUShort("ac_en_r", 0x3050);
  cfg.ac_cur_reg  = prefs.getUShort("ac_cu_r", 0x3051);
  cfg.grw_user = prefs.getString("grw_usr", "");
  cfg.grw_pass = prefs.getString("grw_pwd", "");

  kwhPv = prefs.getFloat("k_pv", 0.0f);
  kwhChg = prefs.getFloat("k_chg", 0.0f);
  kwhDis = prefs.getFloat("k_dis", 0.0f);
  kwhBuy = prefs.getFloat("k_buy", 0.0f);
  kwhSell = prefs.getFloat("k_sell", 0.0f);
  kwhLoad = prefs.getFloat("k_load", 0.0f);
  lastDay = prefs.getInt("k_day", -1);
  prefs.end();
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
  prefs.putUChar("grw_en", cfg.grw_harv_en);
  prefs.putInt("grw_exp", cfg.grw_exp_w);
  prefs.putUShort("ac_en_r", cfg.ac_en_reg);
  prefs.putUShort("ac_cu_r", cfg.ac_cur_reg);
  prefs.putString("grw_usr", cfg.grw_user);
  prefs.putString("grw_pwd", cfg.grw_pass);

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
String md5Growatt(String str) {
  uint8_t hash[16];
  mbedtls_md5_context ctx;
  mbedtls_md5_init(&ctx);
  mbedtls_md5_starts(&ctx);
  mbedtls_md5_update(&ctx, (const unsigned char*)str.c_str(), str.length());
  mbedtls_md5_finish(&ctx, hash);
  mbedtls_md5_free(&ctx);
  String out = "";
  for (int i = 0; i < 16; i++) {
    if (hash[i] < 16) out += "0";
    out += String(hash[i], HEX);
  }
  for (int i = 0; i < out.length(); i += 2) {
    if (out[i] == '0') out.setCharAt(i, 'c');
  }

  return out;
}

float extractJsonNum(const String& src, const char* key, int fromPos = 0) {
  int k = src.indexOf(key, fromPos);
  if (k < 0) return 0.0f;
  int c = src.indexOf(':', k);
  if (c < 0) return 0.0f;
  int s = c + 1;
  while (s < (int)src.length() && (src[s] == ' ' || src[s] == '\"')) s++;
  return src.substring(s).toFloat();
}

String extractJsonStr(const String& src, const char* key, int fromPos = 0) {
  int k = src.indexOf(key, fromPos);
  if (k < 0) return "";
  int c = src.indexOf(':', k);
  if (c < 0) return "";
  int q1 = src.indexOf('\"', c + 1);
  if (q1 < 0) return "";
  int q2 = src.indexOf('\"', q1 + 1);
  if (q2 < 0) return "";
  return src.substring(q1 + 1, q2);
}

void fetchGrowattCloud() {
  if (WiFi.status() != WL_CONNECTED || cfg.grw_user.length() < 10) {
    grwCloudOk = false;
    grwCloudMsg = "Chua nhap API Token";
    return;
  }

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setTimeout(10000);

    if (grwPlantCount == 0) {
    if (http.begin(client, "https://" "openapi." "growatt.com" "/" "v1/plant/list?page=1&perpage=20")) {
      http.addHeader("token", cfg.grw_user);
      int code = http.GET();
      if (code == 200) {
        String body = http.getString();
              int pos = 0;
        while (grwPlantCount < 4) {
          int k = body.indexOf("\"plant_id\"", pos);
          if (k < 0) k = body.indexOf("\"id\"", pos);
          if (k < 0) break;
          long pid = (long)extractJsonNum(body, ":", k);
          if (pid > 1000) {
            bool exists = false;
            for (int x = 0; x < grwPlantCount; x++) if (grwPlantIds[x] == String(pid)) exists = true;
            if (!exists) grwPlantIds[grwPlantCount++] = String(pid);
          }
          pos = k + 6;
        }
        if (grwPlantCount == 0) grwCloudMsg = "Token sai hoac het han";
      } else {
        grwCloudMsg = "Loi Token HTTP: " + String(code);
      }
      http.end();
    }
  }
  if (grwPlantCount == 0) { grwCloudOk = false; return; }

  int foundIdx = 0;
  for (int p = 0; p < grwPlantCount && foundIdx < 2; p++) {
    if (http.begin(client, "https://" "openapi." "growatt.com" "/" "v1/device/list?plant_id=" + grwPlantIds[p] + "&page=1&perpage=20")) {
      http.addHeader("token", cfg.grw_user);
      if (http.GET() == 200) {
        String body = http.getString();
        int pos = 0;
        while (foundIdx < 2) {
          int snPos = body.indexOf("\"device_sn\"", pos);
          if (snPos < 0) snPos = body.indexOf("\"sn\"", pos);
          if (snPos < 0) break;
          int objStart = body.lastIndexOf('{', snPos);
          if (objStart < 0) objStart = snPos;
          int objEnd = body.indexOf('}', snPos);
          String objStr = (objEnd > objStart) ? body.substring(objStart, objEnd + 1) : body.substring(objStart);

          String sn = extractJsonStr(objStr, "\"device_sn\"");
          if (sn.length() == 0) sn = extractJsonStr(objStr, "\"sn\"");
          if (sn.length() > 0 && !sn.startsWith("Q")) {
            int st = (int)extractJsonNum(objStr, "\"status\"");
            grwInv[foundIdx].sn     = sn;
            grwInv[foundIdx].alias  = (foundIdx == 0) ? "doanngocbe 3kw" : "doanngocbe 5kw";
            grwInv[foundIdx].online = (st == 1);
            foundIdx++;
            break;
          }
          pos = snPos + 8;
        }
      }
      http.end();
    }
  }

    const char* paths[5] = {
    "v1/device/min/min_last_data?device_sn=",
    "v1/device/tlx/tlx_last_data?device_sn=",
    "v1/device/inverter/last_new_data?device_sn=",
    "v1/device/inverter/data?device_sn=",
    "v1/device/sph/sph_last_data?device_sn="
  };
  for (int i = 0; i < foundIdx; i++) {
    String dBody = "";
    for (int m = 0; m < 5; m++) {
      String url = "https://" "openapi." "growatt.com" "/" + String(paths[m]) + grwInv[i].sn;
      if (http.begin(client, url)) {
        http.addHeader("token", cfg.grw_user);
        if (http.GET() == 200) {
          String res = http.getString();
          if (res.indexOf("\"pac\"") >= 0) { dBody = res; http.end(); break; }
        }
        http.end();
      }
    }
    if (dBody.length() > 0) {
      grwInv[i].pacW = extractJsonNum(dBody, "\"pac\"");
      grwInv[i].vpv1 = extractJsonNum(dBody, "\"ppv\"");
      if (grwInv[i].vpv1 <= 0) grwInv[i].vpv1 = grwInv[i].pacW;

      float dKwh = extractJsonNum(dBody, "\"e_today\"");
      if (dKwh <= 0) dKwh = extractJsonNum(dBody, "\"eToday\"");
      if (dKwh <= 0) dKwh = extractJsonNum(dBody, "\"eacToday\"");
      if (dKwh <= 0) dKwh = extractJsonNum(dBody, "\"epvToday\"");
      if (dKwh <= 0) dKwh = extractJsonNum(dBody, "\"eday\"");
      if (dKwh <= 0) dKwh = extractJsonNum(dBody, "\"epv1Today\"");
      grwInv[i].eTodayKwh = dKwh;

      float tKwh = extractJsonNum(dBody, "\"e_total\"");
      if (tKwh <= 0) tKwh = extractJsonNum(dBody, "\"eTotal\"");
      if (tKwh <= 0) tKwh = extractJsonNum(dBody, "\"eacTotal\"");
      if (tKwh <= 0) tKwh = extractJsonNum(dBody, "\"epvTotal\"");
      grwInv[i].eTotalKwh = tKwh;
    }
  }

  if (foundIdx > 0) {
    grwInvCount = foundIdx;
    grwCloudOk = true;
    grwCloudMsg = "T:" + String(grwPlantCount) + " M:" + String(foundIdx);
  } else {
    grwCloudOk = false;
    grwCloudMsg = "Khong co thiet bi";
  }
}
 
void connectWiFiModes() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  delay(100);
  startSoftApIfConfigured();
  if (cfg.wifi_ssid.length() > 0) {
    WiFi.begin(cfg.wifi_ssid.c_str(), cfg.wifi_pass.c_str());
    unsigned long tStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - tStart < 12000) {
      delay(300);
    }
  }
  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  fetchWeatherTemp();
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
  if (getLocalTime(&ti)) {
    int nowM = ti.tm_hour * 60 + ti.tm_min;
    if (cfg.dis1_en && cfg.dis1_w > 0 && isInTimeWindow(nowM, cfg.dis1_sh * 60 + cfg.dis1_sm, cfg.dis1_eh * 60 + cfg.dis1_em)) {
      allowW = cfg.dis1_w;
    } else if (cfg.dis2_en && cfg.dis2_w > 0 && isInTimeWindow(nowM, cfg.dis2_sh * 60 + cfg.dis2_sm, cfg.dis2_eh * 60 + cfg.dis2_em)) {
      allowW = cfg.dis2_w;
    }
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

  if (len >= 134) {
    int32_t iMa = (int32_t)((uint32_t)f[118] | ((uint32_t)f[119] << 8) | ((uint32_t)f[120] << 16) | ((uint32_t)f[121] << 24));
    if (abs(iMa) < 300000) {
      batCurrent = sanitizeBmsCurrent(iMa / 1000.0f);
      bmsCurrentFromUart = true;
    }
    uint8_t socVal = f[129];
    if (socVal <= 100) {
      batSoc = (float)socVal;
    }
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
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    if (twai_start() == ESP_OK) {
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
  int targetW = (cleanSurplusW < cfg.grid_export_w) ? cleanSurplusW : cfg.grid_export_w;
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
void syncGrowattSurplusHarvest() {
  if (millis() - lastGrwHarvMs < 3500) return;
  lastGrwHarvMs = millis();

  float vRef = (bmsOk && batVoltage > 18.0f) ? batVoltage : 26.0f;
  int maxAcA = constrain((int)cfg.max_charge_a, 0, 30);

  if (cfg.grw_harv_en == 0 || (bmsOk && batSoc >= 96.0f) || invGridW > 10.0f) {
    if (activeAcChgA > 0) {
      activeAcChgA = 0;
      writeSingleRegister06(cfg.modbus_id, cfg.ac_cur_reg, 0);
      writeSingleRegister06(cfg.modbus_id, cfg.ac_en_reg, 0);
    }
    return;
  }

  float curExportW = -invGridW;
  int nextA = activeAcChgA;

  if (curExportW >= (cfg.grw_exp_w - 15)) {
    if (nextA < maxAcA) nextA += 1;
  } else if (curExportW < (cfg.grw_exp_w - 35)) {
    int dropA = max(1, (int)((cfg.grw_exp_w - curExportW) / vRef));
    nextA = max(0, nextA - dropA);
  }

  if (nextA != activeAcChgA) {
    if (activeAcChgA == 0 && nextA > 0) writeSingleRegister06(cfg.modbus_id, cfg.ac_en_reg, 1);
    activeAcChgA = nextA;
    writeSingleRegister06(cfg.modbus_id, cfg.ac_cur_reg, (uint16_t)(activeAcChgA * 10));
    if (activeAcChgA == 0) writeSingleRegister06(cfg.modbus_id, cfg.ac_en_reg, 0);
  }
}


void sendPylonCanFrames() {
  if (!canOk) return;

  float disLimitA = getActiveDischargeAmps(nullptr);
  float chgLimitA = (cfg.max_charge_a > 0.0f) ? cfg.max_charge_a : 0.0f;
  if (chgLimitA > 150.0f) chgLimitA = 150.0f;

  uint16_t chgV = (uint16_t)(28.4f * 10);
  uint16_t chgA = (uint16_t)(chgLimitA * 10);
  uint16_t disA = (uint16_t)(disLimitA * 10);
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

  // Bao so luong module (6 pack x 50Ah = 300Ah) va ma Pylontech
  twai_message_t msg359 = {};
  msg359.identifier = 0x359;
  msg359.data_length_code = 8;
  msg359.data[6] = 0x01;
  msg359.data[7] = 0x50;

  twai_message_t msg35C = {};
  msg35C.identifier = 0x35C;
  msg35C.data_length_code = 2;
  uint8_t flags35C = 0;
  if (chgLimitA > 0.05f && mosCharge) flags35C |= 0x80;
  if (disLimitA > 0.05f && mosDischarge) flags35C |= 0x40;
  msg35C.data[0] = flags35C;

  // Ten hang PYLON
  twai_message_t msg35E = {};
  msg35E.identifier = 0x35E;
  msg35E.data_length_code = 8;
  memcpy(msg35E.data, "PYLON   ", 8);

  // Phien ban Pylontech chuan
  twai_message_t msg35F = {};
  msg35F.identifier = 0x35F;
  msg35F.data_length_code = 8;
  msg35F.data[2] = 0x02;

  // Dung luong luu tru thuc te 280Ah qua khung 0x379
  uint16_t capAh = 280;
  twai_message_t msg379 = {};
  msg379.identifier = 0x379;
  msg379.data_length_code = 8;
  msg379.data[0] = capAh & 0xFF;
  msg379.data[1] = (capAh >> 8) & 0xFF;

  twai_message_t* list[8] = {&msg351, &msg355, &msg356, &msg359, &msg35C, &msg35E, &msg35F, &msg379};
  for (int i = 0; i < 8; i++) {
    if (twai_transmit(list[i], pdMS_TO_TICKS(10)) == ESP_OK) canTxCount++;
    else canErrCount++;
  }
}

String buildHtmlPage() {
  String h = "";
  h += "<!DOCTYPE html><html lang='vi'><head><meta charset='UTF-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>";
  h += "<title>Senergy 4k</title><style>";
  h += ":root{--bg:#0b111e;--card:#131c2e;--border:#1f2d47;--text:#eef3fb;--muted:#8a9bb8;--green:#10b981;--amber:#f59e0b;--blue:#38bdf8;--red:#f87171}";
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
  h += ".bat-val{font-size:38px;font-weight:800;margin-top:6px}";
  h += ".bat-lbl{font-size:13px;font-weight:700;color:var(--green);margin-top:3px;letter-spacing:0.5px}";
  h += ".badges{display:flex;flex-wrap:wrap;justify-content:center;gap:8px;margin-top:16px}";
  h += ".badge{background:#18243b;border:1px solid var(--border);padding:6px 13px;border-radius:999px;font-size:12px;font-weight:600}";
  h += ".grid2{display:grid;grid-template-columns:1fr 1fr;gap:12px}";
  h += ".grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}";
  h += ".grid4{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}";
  h += ".mini-title{font-size:13px;color:var(--muted);font-weight:600;margin-bottom:8px}";
  h += ".big-num{font-size:28px;font-weight:800}";
  h += ".unit{font-size:14px;font-weight:600;color:var(--muted)}";
  h += ".sub-txt{font-size:12px;color:var(--muted);margin-top:8px}";
  h += ".bars{display:flex;gap:5px;margin:12px 0 6px}";
  h += ".bar{height:12px;flex:1;border-radius:5px;background:#24324d}";
  h += ".bar.on{background:var(--green)}";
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
  h += "<div class='pv-lbl'>MẶT TRỜI (PV)</div>";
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
  h += "<div class='bat-val' id='batSoc'>--%</div>";
  h += "<div class='bat-lbl' id='batState'>PIN · CHỜ DỮ LIỆU BMS</div>";
  h += "<div class='badges'>";
  h += "<span class='badge' id='bRs485'>RS485 --</span>";
  h += "<span class='badge' id='bCan'>CAN 500K: --</span>";
  h += "<span class='badge' id='bBms'>BMS: --</span>";
  h += "<span class='badge' id='bBatTemp'>Pin: --C</span>";
  h += "<span class='badge' id='bDisCap'>Xa CAN: 100.0A</span>";
  h += "<span class='badge' id='bExport'>Hoa luoi PV: 0 W</span>";
  h += "</div></div>";

  h += "<div class='grid2'>";
  h += "<div class='card'><div class='mini-title'>Mặt trời hôm nay</div><div class='big-num'><span id='kwhPv'>0.0</span> <span class='unit'>kWh</span></div><div class='sub-txt'>Công suất: <b id='pvSub'>0 W</b></div></div>";
  h += "<div class='card'><div class='mini-title'>Pin (8S 280Ah)</div><div class='big-num' id='batWCard'>-- W</div><div class='bars' id='socBars'></div><div class='sub-txt' id='batSub'>Chưa nhận được JK-BMS</div></div>";
  h += "</div>";
  h += "<div class='card' id='sec-grw'>";
  h += "<div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:10px'><b>Hệ thống Growatt (ShinePhone)</b><span id='grwCloudSt' style='font-size:12px;color:var(--muted)'>Chờ dữ liệu</span></div>";
  h += "<div class='grid2'>";
  h += "<div class='stat-box'><div style='display:flex;justify-content:space-between;margin-bottom:4px'><span class='k' id='g1Name' style='color:#38bdf8;font-weight:700'>Growatt 1</span><span id='g1St' style='font-size:11px;color:var(--muted)'>--</span></div><div class='v' style='color:var(--amber)' id='g1Pac'>0 W</div><div class='sub-txt' style='margin-top:6px'>PV: <b id='g1Pv' style='color:#38bdf8'>0 W</b> · AC: <b id='g1Ac' style='color:var(--green)'>0 W</b><br>Hôm nay: <b id='g1Day' style='color:var(--text)'>0.0</b> kWh<br>Tổng: <b id='g1Tot'>0</b> kWh</div></div>";
  h += "<div class='stat-box'><div style='display:flex;justify-content:space-between;margin-bottom:4px'><span class='k' id='g2Name' style='color:#38bdf8;font-weight:700'>Growatt 2</span><span id='g2St' style='font-size:11px;color:var(--muted)'>--</span></div><div class='v' style='color:var(--amber)' id='g2Pac'>0 W</div><div class='sub-txt' style='margin-top:6px'>PV: <b id='g2Pv' style='color:#38bdf8'>0 W</b> · AC: <b id='g2Ac' style='color:var(--green)'>0 W</b><br>Hôm nay: <b id='g2Day' style='color:var(--text)'>0.0</b> kWh<br>Tổng: <b id='g2Tot'>0</b> kWh</div></div>";

  h += "</div></div>";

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
  h += "<div class='stat-box'><div class='k'>ƯỚC TÍNH TIẾT KIỆM (PV+BÁN)</div><div class='v' style='color:var(--green)' id='estSave'>0 đ</div></div>";
  h += "<div class='stat-box'><div class='k'>ƯỚC TÍNH MUA LƯỚI</div><div class='v' style='color:var(--amber)' id='estBuyCost'>0 đ</div></div>";
  h += "</div></div>";

  h += "<div class='card'><div style='display:flex;justify-content:space-between;margin-bottom:10px'><b>Chi tiết 8 Cell JK-BMS</b><span style='font-size:12px;color:var(--red)' id='bmsStatus'>MẤT UART</span></div><div class='grid4' id='cellsGrid'></div></div>";

  h += "<div class='card' id='sec-diag'><b style='display:block;margin-bottom:10px'>Chẩn đoán RS485, CAN (500kbps) &amp; Dò thanh ghi (0x1300)</b>";
  h += "<div class='diag-box' id='diagRs485'>RS485 (9600bps, ID=1, GPIO 26/27): --</div>";
  h += "<div class='diag-box diag-ok' id='diagCan'>CAN Pylon (500kbps): ĐANG PHÁT PYLON | Mã: OK (RUNNING) | TX:0 | ERR:0 | TEC:0 | REC:0</div>";
  h += "<div class='diag-box' id='diagRawTxRx'>Test khung TX/RX thô: --</div>";
  h += "<div class='diag-box' id='diagRaw'>Raw 0x1300 (R0..R15): --</div>";
  h += "<div class='diag-box' id='diagScan'>Kết quả dò thanh ghi: Chưa dò thanh ghi</div>";
  h += "<div class='diag-box' id='diagWrite'>Kết quả ghi: Chưa ghi thanh ghi</div>";
  h += "<div class='form-row'><div><label>Địa chỉ dò (Hex)</label><input id='inScanAddr' value='0x1300'></div><div><label>Số thanh ghi (8..64)</label><input id='inScanCnt' type='number' value='32'></div></div>";
  h += "<div class='form-row'><div><label>Thanh ghi PV (Hex)</label><input id='inPvReg' value='0x1300'></div><div><label>Hệ số PV</label><input id='inPvScaleDiag' type='text' value='0.1'></div></div>";
  h += "<div class='form-row'><div><label>Lệnh đọc PV</label><select id='inPvFunc'><option value='3'>0x03 - Holding</option><option value='4'>0x04 - Input</option></select></div><div><label>Trạng thái PV</label><input type='text' value='Chỉ đọc thanh ghi PV' readonly></div></div>";
  h += "<button class='btn sec' onclick='triggerScan()'>Dò dải thanh ghi</button>";
  h += "<div class='form-row' style='margin-top:12px'><div><label>Địa chỉ ghi (Hex)</label><input id='inWrAddr' value='0x2000'></div><div><label>Giá trị ghi (nhiều số cách dấu phẩy cho 0x10)</label><input id='inWrVal' value='0'></div></div>";
  h += "<div class='form-row'><div><label>Kiểu lệnh ghi</label><select id='inWrFunc'><option value='06'>0x06 - Ghi 1 thanh ghi</option><option value='10'>0x10 - Ghi nhiều thanh ghi</option></select></div><div><label>Modbus ID</label><input type='text' value='1' readonly></div></div>";
  h += "<button class='btn wrn' onclick='triggerWrite()'>Ghi thanh ghi Senergy</button></div>";

  h += "<div class='card' id='sec-cfg'><b style='display:block;margin-bottom:10px'>Thiết lập Wi-Fi &amp; Thông số</b>";
  h += "<div class='wifi-strip'><span>AP ESP32: <b id='curApName'>Senergy-4K-ESP32</b></span><span>AP IP: <b id='curApIp'>192.168.4.1</b></span></div>";
  h += "<div class='wifi-strip'><span>Wi-Fi nhà: <b id='curWifiName'>TUAN BIEN</b></span><span id='curWifiIp'>STA IP: --</span></div>";
  h += "<div class='form-row' style='display:none'><div><label>Tên Wi-Fi phát (AP SSID)</label><input id='apSsid' type='text' value='Senergy-4K-ESP32'></div><div><label>Mật khẩu phát (8+ ký tự)</label><input id='apPass' type='text' value='12345678'></div></div>";
  h += "<div class='form-row' style='display:none'><div><label>Wi-Fi nhà (STA SSID)</label><input id='wfSsid' type='text' value='TUAN BIEN'></div><div><label>Mật khẩu Wi-Fi nhà</label><input id='wfPass' type='text' value=''></div></div>";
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
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='100' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>100W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='200' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>200W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='300' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>300W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='400' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>400W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='expcb' value='500' onchange='onExpCb(this)' style='width:18px;height:18px;accent-color:#2563eb'><b style='font-size:12px;color:#eef3fb'>500W</b></label>";
  h += "</div></div>";
  h += "<div style='background:#0b1220;border:1px solid var(--border);border-radius:14px;padding:10px;margin-bottom:10px'>";
  h += "<div style='display:flex;justify-content:space-between;align-items:center;margin-bottom:8px'>";
  h += "<label style='display:flex;align-items:center;gap:8px;color:#fbbf24;font-weight:700;margin:0;cursor:pointer'><input id='grwHarvEn' type='checkbox' onchange='renderGrwUI()' style='width:18px;height:18px;accent-color:#f59e0b'>Hứng PV dư Growatt sạc AC</label>";
  h += "<span id='grwHarvBadge' style='font-size:12px;font-weight:700;color:#94a3b8'>Tắt</span></div>";
  h += "<input type='hidden' id='grwExpW' value='400'>";
  h += "<div style='display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:8px'>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='grwcb' value='300' onchange='onGrwCb(this)' style='width:18px;height:18px;accent-color:#f59e0b'><b style='font-size:12px;color:#eef3fb'>300W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='grwcb' value='400' onchange='onGrwCb(this)' style='width:18px;height:18px;accent-color:#f59e0b'><b style='font-size:12px;color:#eef3fb'>400W</b></label>";
  h += "<label style='display:flex;flex-direction:column;align-items:center;gap:4px;border:1.5px solid #1f2d47;border-radius:10px;padding:7px 2px;cursor:pointer;margin:0'><input type='checkbox' class='grwcb' value='500' onchange='onGrwCb(this)' style='width:18px;height:18px;accent-color:#f59e0b'><b style='font-size:12px;color:#eef3fb'>500W</b></label>";
  h += "</div>";
  h += "<div style='display:flex;justify-content:space-between;align-items:center;background:#131c2e;border:1px solid #1f2d47;border-radius:10px;padding:7px 10px;margin-bottom:8px;font-size:12px'><span style='color:var(--muted)'>Sạc AC đang hứng:</span><b id='grwAcLive' style='color:#34d399'>0 A (0 W)</b></div>";
  h += "<div class='form-row' style='margin-bottom:0'><div><label>Reg Bật Sạc AC</label><input id='inAcEnReg' value='0x3050'></div><div><label>Reg Dòng Sạc AC</label><input id='inAcCurReg' value='0x3051'></div></div></div>";
  h += "<div class='form-row'><div><label>Tài khoản ShinePhone</label><input id='grwUsr' type='text' placeholder='Tên đăng nhập'></div><div><label>Mật khẩu ShinePhone</label><input id='grwPwd' type='password' placeholder='Mật khẩu'></div></div>";

  h += "<button class='btn' onclick='saveSettings()'>Lưu &amp; Gửi xuống thiết bị</button></div>";

  h += "<div class='nav'><a href='#sec-overview'>Tổng quan</a><a href='#sec-stats'>Thống kê</a><a href='#sec-diag'>Thông tin</a><a href='#sec-cfg'>Thiết lập</a><a href='/update' class='ota-link'>OTA (.bin)</a></div>";

  h += "<script>";
  h += "var cfgLoaded=false;";
  h += "function normNum(v){return String(v||'').replace(',','.').trim();}";
  h += "function renderExpUI(){var cur=parseInt(document.getElementById('gridExpW').value)||0;var cs=document.querySelectorAll('.expcb');for(var i=0;i<cs.length;i++){var on=(parseInt(cs[i].value)===cur);cs[i].checked=on;cs[i].parentElement.style.borderColor=on?'#3b82f6':'#1f2d47';cs[i].parentElement.style.background=on?'rgba(37,99,235,0.22)':'transparent';}var b=document.getElementById('expBadgeTxt');b.innerText=cur>0?('Tối đa '+cur+' W'):'Tắt (0W)';b.style.color=cur>0?'#4ade80':'#94a3b8';}";
  h += "function onExpCb(el){document.getElementById('gridExpW').value=el.checked?el.value:0;renderExpUI();}";
  h += "function renderGrwUI(){var en=document.getElementById('grwHarvEn').checked;var cur=parseInt(document.getElementById('grwExpW').value)||400;var cs=document.querySelectorAll('.grwcb');for(var i=0;i<cs.length;i++){var on=(parseInt(cs[i].value)===cur);cs[i].checked=on;cs[i].parentElement.style.borderColor=(en&&on)?'#f59e0b':'#1f2d47';cs[i].parentElement.style.background=(en&&on)?'rgba(245,158,11,0.2)':'transparent';}var b=document.getElementById('grwHarvBadge');b.innerText=en?('Đẩy '+cur+'W'):'Tắt';b.style.color=en?'#fbbf24':'#94a3b8';}";
  h += "function onGrwCb(el){if(el.checked)document.getElementById('grwExpW').value=el.value;renderGrwUI();}";

  h += "function renderBars(soc,ok){var n=ok?Math.round(soc/10):0,s='';for(var i=0;i<10;i++)s+='<div class=\"bar'+(i<n?' on':'')+'\"></div>';document.getElementById('socBars').innerHTML=s;}";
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
  h += "function fetchData(){var x=new XMLHttpRequest();x.onreadystatechange=function(){if(x.readyState===4&&x.status===200){var d=JSON.parse(x.responseText);";
  h += "document.getElementById('clock').innerText=d.time;";
  h += "document.getElementById('weatherTemp').innerText=d.weatherOk?('Thời tiết: '+d.weatherTemp.toFixed(1)+'°C'):'Thời tiết: --°C';";
  h += "document.getElementById('ntpBadge').innerText='IP: '+d.wifiIp;";
  h += "document.getElementById('curApName').innerText=d.apSsid;";
  h += "document.getElementById('curApIp').innerText=d.apIp;";
  h += "document.getElementById('curWifiName').innerText=d.wifiSsid+' ('+d.wifiRssi+'dBm)';";
  h += "document.getElementById('curWifiIp').innerHTML='STA IP: <b>'+d.wifiIp+'</b>';";
  h += "document.getElementById('pvW').innerText=Math.round(d.pvW)+' W';";
  h += "document.getElementById('pvSub').innerText=Math.round(d.pvW)+' W';";
  h += "document.getElementById('gridW').innerText=(d.gridW<-5?'-':'')+Math.round(Math.abs(d.gridW))+' W';";
  h += "document.getElementById('gridLbl').innerText=d.gridW>5?'LƯỚI · MUA':(d.gridW<-5?'LƯỚI · ĐẨY LƯỚI':'LƯỚI · 0 W');";
  h += "document.getElementById('loadW').innerText=Math.round(d.loadW)+' W';";
  h += "if(d.bmsOk){";
  h += "document.getElementById('batSoc').innerText=Math.round(d.soc)+'%';";
  h += "var bw=(Math.abs(d.batA)<0.25)?0:Math.round(Math.abs(d.batW));document.getElementById('batWCard').innerText=bw+' W';";
  h += "if(d.batA<=-0.25){document.getElementById('batState').innerText='PIN · XẢ '+bw+' W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(2)+' V · '+Math.abs(d.batA).toFixed(2)+' A xa · '+d.batTemp.toFixed(1)+'°C';}";
  h += "else if(d.batA>=0.25){document.getElementById('batState').innerText='PIN · SẠC '+bw+' W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(2)+' V · '+d.batA.toFixed(2)+' A sac · '+d.batTemp.toFixed(1)+'°C';}";
  h += "else{document.getElementById('batState').innerText='PIN · CHỜ 0 W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(2)+' V · 0.00 A · '+d.batTemp.toFixed(1)+'°C';}";
  h += "}else{";
  h += "document.getElementById('batSoc').innerText='--%';";
  h += "document.getElementById('batWCard').innerText='-- W';";
  h += "document.getElementById('batState').innerText='PIN · MẤT KẾT NỐI JK-BMS';";
  h += "document.getElementById('batSub').innerText='Kiểm tra dây RX=16, TX=17 tới JK-BMS';";
  h += "}";
  h += "renderBars(d.soc,d.bmsOk);updateFlows(d);";
  h += "document.getElementById('bRs485').innerText=d.rs485Ok?'RS485 OK':'RS485 LỖI';";
  h += "document.getElementById('bCan').innerText=d.canOk?'CAN 500K: OK':'CAN LỖI';";
  h += "document.getElementById('bBms').innerText=d.bmsOk?'BMS: OK':'BMS: MẤT';";
  h += "document.getElementById('bBatTemp').innerText=d.bmsOk?('Pin: '+d.batTemp.toFixed(1)+'C'):'Pin: --C';";
  h += "document.getElementById('bDisCap').innerText='Xa CAN: '+d.effDisA.toFixed(1)+'A';";
  h += "document.getElementById('bExport').innerText='Hoa luoi PV: '+d.activeExportW+' W';";
  h += "document.getElementById('grwAcLive').innerText=d.cfg.acChgA+' A ('+d.cfg.acChgW+' W)';";
  h += "document.getElementById('curDisA').value=d.effDisA.toFixed(1)+' A ('+d.allowedW+'W)';";
  h += "document.getElementById('kwhPv').innerText=d.kwhPv.toFixed(1);";
  h += "document.getElementById('stPv').innerHTML=d.kwhPv.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stChg').innerHTML=d.kwhChg.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stDis').innerHTML=d.kwhDis.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stBuy').innerHTML=d.kwhBuy.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stSell').innerHTML=d.kwhSell.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "document.getElementById('stLoad').innerHTML=d.kwhLoad.toFixed(1)+' <span class=\"unit\">kWh</span>';";
  h += "var saveDong=Math.round((d.kwhPv+d.kwhSell)*2200);var buyDong=Math.round(d.kwhBuy*2200);";
  h += "document.getElementById('estSave').innerText=saveDong+' đ';";
  h += "document.getElementById('estBuyCost').innerText=buyDong+' đ';";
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
  h += "document.getElementById('grwCloudSt').innerText=d.grwMsg;document.getElementById('grwCloudSt').style.color=d.grwOk?'var(--green)':'var(--muted)';";
  h += "if(d.grwList&&d.grwList.length>0){var g1=d.grwList[0];document.getElementById('g1Name').innerText=g1.name;document.getElementById('g1St').innerText=g1.on?'ON':'OFF';document.getElementById('g1St').style.color=g1.on?'var(--green)':'var(--red)';document.getElementById('g1Pac').innerText=Math.round(g1.pac)+' W';document.getElementById('g1Pv').innerText=Math.round(g1.vpv1)+' W';document.getElementById('g1Ac').innerText=Math.round(g1.pac)+' W';document.getElementById('g1Day').innerText=g1.day.toFixed(1);document.getElementById('g1Tot').innerText=Math.round(g1.tot);}";
  h += "if(d.grwList&&d.grwList.length>1){var g2=d.grwList[1];document.getElementById('g2Name').innerText=g2.name;document.getElementById('g2St').innerText=g2.on?'ON':'OFF';document.getElementById('g2St').style.color=g2.on?'var(--green)':'var(--red)';document.getElementById('g2Pac').innerText=Math.round(g2.pac)+' W';document.getElementById('g2Pv').innerText=Math.round(g2.vpv1)+' W';document.getElementById('g2Ac').innerText=Math.round(g2.pac)+' W';document.getElementById('g2Day').innerText=g2.day.toFixed(1);document.getElementById('g2Tot').innerText=Math.round(g2.tot);}";
  h += "if(!cfgLoaded){document.getElementById('grwHarvEn').checked=(d.cfg.grwHarvEn==1);document.getElementById('grwExpW').value=d.cfg.grwExpW;document.getElementById('inAcEnReg').value=d.cfg.acEnRegHex;document.getElementById('inAcCurReg').value=d.cfg.acCurRegHex;renderGrwUI();}";
  h += "if(!cfgLoaded){document.getElementById('apSsid').value=d.cfg.apSsid;document.getElementById('apPass').value=d.cfg.apPass;document.getElementById('wfSsid').value=d.cfg.ssid;document.getElementById('wfPass').value=d.cfg.pass;document.getElementById('inPvReg').value=d.cfg.pvRegHex;document.getElementById('inPvScaleDiag').value=d.cfg.sPv;document.getElementById('inPvFunc').value=d.cfg.pvFunc;document.getElementById('gridExpW').value=d.cfg.gridExpW;document.getElementById('maxChg').value=d.cfg.maxChg;document.getElementById('d1En').checked=(d.cfg.d1En==1);document.getElementById('d1St').value=d.cfg.d1St;document.getElementById('d1Et').value=d.cfg.d1Et;document.getElementById('d1W').value=d.cfg.d1W;document.getElementById('d2En').checked=(d.cfg.d2En==1);document.getElementById('d2St').value=d.cfg.d2St;document.getElementById('d2Et').value=d.cfg.d2Et;document.getElementById('d2W').value=d.cfg.d2W;renderExpUI();cfgLoaded=true;}";
  h += "}};x.open('GET','/api/status',true);x.send();}";
  h += "function triggerScan(){var a=encodeURIComponent(document.getElementById('inScanAddr').value);var c=document.getElementById('inScanCnt').value;var x=new XMLHttpRequest();x.onload=function(){fetchData();};x.open('GET','/api/scan?addr='+a+'&cnt='+c,true);x.send();}";
  h += "function triggerWrite(){var a=encodeURIComponent(document.getElementById('inWrAddr').value);var v=encodeURIComponent(document.getElementById('inWrVal').value);var f=encodeURIComponent(document.getElementById('inWrFunc').value);var x=new XMLHttpRequest();x.onload=function(){fetchData();};x.open('GET','/api/write?addr='+a+'&val='+v+'&func='+f,true);x.send();}";
  h += "function saveSettings(){var pvRegVal=document.getElementById('inPvReg').value;var pvScDiag=normNum(document.getElementById('inPvScaleDiag').value);var pvFnVal=document.getElementById('inPvFunc').value;";
  h += "var u='/api/save?apSsid='+encodeURIComponent(document.getElementById('apSsid').value)+'&apPass='+encodeURIComponent(document.getElementById('apPass').value)+'&ssid='+encodeURIComponent(document.getElementById('wfSsid').value)+'&pass='+encodeURIComponent(document.getElementById('wfPass').value)+'&sPv='+encodeURIComponent(pvScDiag)+'&pvReg='+encodeURIComponent(pvRegVal)+'&pvFunc='+encodeURIComponent(pvFnVal)+'&gridExpW='+document.getElementById('gridExpW').value+'&maxChg='+encodeURIComponent(normNum(document.getElementById('maxChg').value))+'&d1En='+(document.getElementById('d1En').checked?1:0)+'&d1St='+encodeURIComponent(document.getElementById('d1St').value)+'&d1Et='+encodeURIComponent(document.getElementById('d1Et').value)+'&d1W='+document.getElementById('d1W').value+'&d2En='+(document.getElementById('d2En').checked?1:0)+'&d2St='+encodeURIComponent(document.getElementById('d2St').value)+'&d2Et='+encodeURIComponent(document.getElementById('d2Et').value)+'&d2W='+document.getElementById('d2W').value;";
  h += "u+='&grwHarvEn='+(document.getElementById('grwHarvEn').checked?1:0)+'&grwExpW='+document.getElementById('grwExpW').value+'&acEnReg='+encodeURIComponent(document.getElementById('inAcEnReg').value)+'&acCurReg='+encodeURIComponent(document.getElementById('inAcCurReg').value);";
  h += "u+='&grwUsr='+encodeURIComponent(document.getElementById('grwUsr').value)+'&grwPwd='+encodeURIComponent(document.getElementById('grwPwd').value);";
  h += "var x=new XMLHttpRequest();x.onload=function(){alert('Da luu!');cfgLoaded=false;fetchData();};x.open('GET',u,true);x.send();}";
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
  p += "x.onload=function(){";
  p += "if(x.status===200){bar.style.width='100%';st.color='#22c55e';st.innerText='Đang nạp: 100% · Đang khởi động lại...';setTimeout(function(){location.href='/';},4500);}";
  p += "else{btn.disabled=false;btn.style.opacity='1';st.style.color='#f87171';st.innerText='Lỗi nạp OTA ('+x.status+')';}";
  p += "};";
  p += "x.onerror=function(){btn.disabled=false;btn.style.opacity='1';st.style.color='#f87171';st.innerText='Mất kết nối khi đang nạp!';};";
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
  bool ntpOk = getLocalTime(&timeinfo, 5);
  if (ntpOk) {
    strftime(timeStr, sizeof(timeStr), "%H:%M:%S", &timeinfo);
  }

  float cleanA = bmsOk ? sanitizeBmsCurrent(batCurrent) : 0.0f;
  float batW = batVoltage * cleanA;
  int activeExportW = getPvGridExportWatts();
  int allowedW = 0;
  float effDisA = getActiveDischargeAmps(&allowedW);

  String safeSsid = cfg.wifi_ssid; safeSsid.replace("\"", "'");
  String safePass = cfg.wifi_pass; safePass.replace("\"", "'");
  String safeApSsid = cfg.ap_ssid; safeApSsid.replace("\"", "'");
  String safeApPass = cfg.ap_pass; safeApPass.replace("\"", "'");
  String safeRawTxRx = lastRawRxHex; safeRawTxRx.replace("\"", "'");

  String json = "{";
  json += "\"time\":\"" + String(timeStr) + "\",";
  json += "\"ntp\":" + String(ntpOk ? "true" : "false") + ",";
  json += "\"allowedW\":" + String(allowedW) + ",";
  json += "\"weatherOk\":" + String(weatherOk ? "true" : "false") + ",";
  json += "\"weatherTemp\":" + String(weatherOk ? weatherTempC : 0.0f, 1) + ",";
  json += "\"apSsid\":\"" + safeApSsid + "\",";
  json += "\"apIp\":\"" + WiFi.softAPIP().toString() + "\",";
  json += "\"wifiSsid\":\"" + safeSsid + "\",";
  json += "\"wifiIp\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"wifiRssi\":" + String(WiFi.RSSI()) + ",";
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
  json += "\"kwhPv\":" + String(kwhPv, 2) + ",";
  json += "\"kwhChg\":" + String(kwhChg, 2) + ",";
  json += "\"kwhDis\":" + String(kwhDis, 2) + ",";
  json += "\"kwhBuy\":" + String(kwhBuy, 2) + ",";
  json += "\"kwhSell\":" + String(kwhSell, 2) + ",";
  json += "\"kwhLoad\":" + String(kwhLoad, 2) + ",";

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
  json += ",\"grwHarvEn\":" + String(cfg.grw_harv_en) + ",\"grwExpW\":" + String(cfg.grw_exp_w);
  json += ",\"acEnRegHex\":\"0x" + String(cfg.ac_en_reg, HEX) + "\",\"acCurRegHex\":\"0x" + String(cfg.ac_cur_reg, HEX) + "\"";
  json += ",\"acChgA\":" + String(activeAcChgA) + ",\"acChgW\":" + String((int)round(activeAcChgA * ((bmsOk && batVoltage > 18.0f) ? batVoltage : 26.0f)));
  String safeGUsr = cfg.grw_user; safeGUsr.replace("\"", "'");
  String safeGPwd = cfg.grw_pass; safeGPwd.replace("\"", "'");
  json += ",\"grwUsr\":\"" + safeGUsr + "\",\"grwPwd\":\"" + safeGPwd + "\"";
  json += "},\"grwOk\":" + String(grwCloudOk ? "true" : "false") + ",\"grwMsg\":\"" + grwCloudMsg + "\",\"grwList\":[";
  for (int i = 0; i < grwInvCount; i++) {
    String safeAl = grwInv[i].alias; safeAl.replace("\"", "'");
    json += "{\"name\":\"" + safeAl + "\",\"on\":" + String(grwInv[i].online ? "true" : "false");
    json += ",\"pac\":" + String(grwInv[i].pacW, 1) + ",\"day\":" + String(grwInv[i].eTodayKwh, 1) + ",\"tot\":" + String(grwInv[i].eTotalKwh, 1);
    json += ",\"vpv1\":" + String(grwInv[i].vpv1, 1) + ",\"vpv2\":" + String(grwInv[i].vpv2, 1) + ",\"vac\":" + String(grwInv[i].vac, 1) + "}";
    if (i + 1 < grwInvCount) json += ",";
  }
  json += "]}";
  server.send(200, "application/json", json);
  return;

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
  if (server.hasArg("grwHarvEn")) cfg.grw_harv_en = server.arg("grwHarvEn").toInt();
  if (server.hasArg("grwExpW"))   cfg.grw_exp_w   = server.arg("grwExpW").toInt();
  if (server.hasArg("acEnReg"))   cfg.ac_en_reg   = (uint16_t)strtol(server.arg("acEnReg").c_str(), NULL, 0);
  if (server.hasArg("acCurReg"))  cfg.ac_cur_reg  = (uint16_t)strtol(server.arg("acCurReg").c_str(), NULL, 0);
  if (cfg.grw_harv_en == 0 && activeAcChgA > 0) {
    activeAcChgA = 0;
    writeSingleRegister06(cfg.modbus_id, cfg.ac_cur_reg, 0);
    writeSingleRegister06(cfg.modbus_id, cfg.ac_en_reg, 0);
  }
  if (server.hasArg("grwUsr") && server.arg("grwUsr") != cfg.grw_user) {
    cfg.grw_user = server.arg("grwUsr");
    grwCookie = ""; grwPlantCount = 0; lastGrwCloudMs = 0;
  }
  if (server.hasArg("grwPwd") && server.arg("grwPwd") != cfg.grw_pass) {
    cfg.grw_pass = server.arg("grwPwd");
    grwCookie = ""; grwPlantCount = 0; lastGrwCloudMs = 0;
  }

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
    connectWiFiModes();
  }
}

void setup() {
  Serial.begin(115200);
  loadConfig();

  SerialInv.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);
  SerialBMS.begin(115200, SERIAL_8N1, BMS_RX, BMS_TX);
  setupCan();

  connectWiFiModes();
  ArduinoOTA.setHostname("Senergy-4K-ESP32");
  ArduinoOTA.begin();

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
  }

  unsigned long now = millis();
  static unsigned long lastPoll = 0;
  if (!otaUploading && (now - lastPoll >= 1500)) {
    lastPoll = now;
    pollSenergy();
    syncSenergyExportRegister();
    syncGrowattSurplusHarvest();

    requestJkBms();
    sendPylonCanFrames();
  }

  if (!otaUploading && (now - lastWeatherMs >= 600000 || lastWeatherMs == 0)) {
    lastWeatherMs = now;
    fetchWeatherTemp();
  }
  if (!otaUploading && (now - lastGrwCloudMs >= 60000 || lastGrwCloudMs == 0)) {
    lastGrwCloudMs = now;
    fetchGrowattCloud();
  }

  if (!otaUploading && (now - lastEnergyMs >= 2000)) {
    float hours = (now - lastEnergyMs) / 3600000.0f;
    lastEnergyMs = now;

    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5)) {
      if (lastDay != -1 && lastDay != timeinfo.tm_mday) {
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
      static unsigned long lastEnergySaveMs = 0;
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
