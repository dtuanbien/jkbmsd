#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <HardwareSerial.h>
#include <driver/twai.h>
#include <time.h>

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

  uint8_t idx_grid;
  float scale_grid;
  uint8_t idx_load;
  float scale_load;
  uint8_t idx_pv;
  float scale_pv;

  int discharge_mode; // 0 = Theo bien tan (khong ep lich CAN), 1 = Theo lich (W)
  float max_charge_a;
  float max_discharge_a;
  int grid_export_w;
  int sch1_start;
  int sch1_end;
  int sch1_watts;
  int sch2_start;
  int sch2_end;
  int sch2_watts;
} cfg;

uint16_t rawRegs[64] = {0};
float invGridW = 0.0f;
float invLoadW = 0.0f;
float invPvW   = 0.0f;
float invTemp  = 0.0f;
uint32_t rs485TxCount = 0;
uint32_t rs485OkCount = 0;
bool rs485Ok = false;
String scanResultText = "Chua do";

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
int lastDay = -1;

float sanitizeBmsCurrent(float rawA) {
  // Loc nhieu nho duoi 0.80A khi pin ngat luu tru de tranh bao xa ao
  if (fabs(rawA) < 0.80f) return 0.0f;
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
  cfg.pv_reg_addr = 0x1300;
  cfg.idx_grid = 1;
  cfg.scale_grid = 0.1f;
  cfg.idx_load = 11;
  cfg.scale_load = 0.1f;
  cfg.idx_pv = 0;
  cfg.scale_pv = 0.1f;
  cfg.discharge_mode = 0;
  cfg.max_charge_a = 40.0f;
  cfg.max_discharge_a = 100.0f;
  cfg.grid_export_w = 0;
  cfg.sch1_start = 7;
  cfg.sch1_end = 16;
  cfg.sch1_watts = 0;
  cfg.sch2_start = 16;
  cfg.sch2_end = 7;
  cfg.sch2_watts = 1800;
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
  cfg.idx_grid = prefs.getUChar("i_grid", 1);
  cfg.scale_grid = prefs.getFloat("s_grid", 0.1f);
  cfg.idx_load = prefs.getUChar("i_load", 11);
  cfg.scale_load = prefs.getFloat("s_load", 0.1f);
  cfg.idx_pv = prefs.getUChar("i_pv", 0);
  cfg.scale_pv = prefs.getFloat("s_pv", 0.1f);
  cfg.discharge_mode = prefs.getInt("dis_mode", 0);
  cfg.max_charge_a = prefs.getFloat("chg_a", 40.0f);
  cfg.max_discharge_a = prefs.getFloat("dis_a", 100.0f);
  cfg.grid_export_w = prefs.getInt("g_exp_w", 0);
  cfg.sch1_start = prefs.getInt("s1_s", 7);
  cfg.sch1_end = prefs.getInt("s1_e", 16);
  cfg.sch1_watts = prefs.getInt("s1_w", 0);
  cfg.sch2_start = prefs.getInt("s2_s", 16);
  cfg.sch2_end = prefs.getInt("s2_e", 7);
  cfg.sch2_watts = prefs.getInt("s2_w", 1800);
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
  prefs.putUChar("i_grid", cfg.idx_grid);
  prefs.putFloat("s_grid", cfg.scale_grid);
  prefs.putUChar("i_load", cfg.idx_load);
  prefs.putFloat("s_load", cfg.scale_load);
  prefs.putUChar("i_pv", cfg.idx_pv);
  prefs.putFloat("s_pv", cfg.scale_pv);
  prefs.putInt("dis_mode", cfg.discharge_mode);
  prefs.putFloat("chg_a", cfg.max_charge_a);
  prefs.putFloat("dis_a", cfg.max_discharge_a);
  prefs.putInt("g_exp_w", cfg.grid_export_w);
  prefs.putInt("s1_s", cfg.sch1_start);
  prefs.putInt("s1_e", cfg.sch1_end);
  prefs.putInt("s1_w", cfg.sch1_watts);
  prefs.putInt("s2_s", cfg.sch2_start);
  prefs.putInt("s2_e", cfg.sch2_end);
  prefs.putInt("s2_w", cfg.sch2_watts);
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

bool hourInRange(int hour, int startH, int endH) {
  startH = ((startH % 24) + 24) % 24;
  endH = ((endH % 24) + 24) % 24;
  if (startH == endH) return true;
  if (startH < endH) return (hour >= startH && hour < endH);
  return (hour >= startH || hour < endH);
}

int getActiveDischargeScheduleWatts() {
  int w1 = (cfg.sch1_watts < 0) ? 0 : cfg.sch1_watts;
  int w2 = (cfg.sch2_watts < 0) ? 0 : cfg.sch2_watts;

  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) {
    return w1;
  }
  int h = timeinfo.tm_hour;
  if (hourInRange(h, cfg.sch1_start, cfg.sch1_end)) {
    return w1;
  }
  if (hourInRange(h, cfg.sch2_start, cfg.sch2_end)) {
    return w2;
  }
  return w1;
}

float getEffectiveDischargeAmps() {
  if (cfg.discharge_mode == 0) {
    float setA = (cfg.max_discharge_a > 0.0f) ? cfg.max_discharge_a : 100.0f;
    return (setA > 150.0f) ? 150.0f : setA;
  }
  int schedW = getActiveDischargeScheduleWatts();
  if (schedW <= 0) return 0.0f;
  float vRef = (bmsOk && batVoltage > 18.0f) ? batVoltage : 26.4f;
  float schedA = (float)schedW / vRef;
  return (schedA > 150.0f) ? 150.0f : schedA;
}

void pollSenergy() {
  uint16_t buf[16] = {0};
  if (readModbusRegisters(cfg.modbus_id, 0x03, 0x1300, 16, buf)) {
    for (int i = 0; i < 16; i++) rawRegs[i] = buf[i];
    int16_t sGrid = (int16_t)rawRegs[cfg.idx_grid < 16 ? cfg.idx_grid : 1];
    uint16_t uLoad = rawRegs[cfg.idx_load < 16 ? cfg.idx_load : 11];
    uint16_t uPv   = rawRegs[cfg.idx_pv < 16 ? cfg.idx_pv : 0];
    invGridW = sGrid * cfg.scale_grid;
    invLoadW = uLoad * cfg.scale_load;
    invPvW   = uPv * cfg.scale_pv;
  }
}

void runCustomScan() {
  uint8_t cnt = constrain(cfg.scan_count, 8, 64);
  uint16_t buf[64] = {0};
  if (readModbusRegisters(cfg.modbus_id, 0x03, cfg.scan_addr, cnt, buf)) {
    String out = "0x" + String(cfg.scan_addr, HEX) + "..+" + String(cnt) + ": ";
    int found = 0;
    for (uint8_t i = 0; i < cnt; i++) {
      if (buf[i] != 0) {
        out += "R" + String(i) + "(0x" + String(cfg.scan_addr + i, HEX) + ")=" + String(buf[i]) + " | ";
        found++;
      }
    }
    if (found == 0) out += "Toan bo bang 0";
    scanResultText = out;
  } else {
    scanResultText = "Loi khong phan hoi tu bien tan";
  }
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

int getPvGridExportWatts() {
  if (cfg.grid_export_w <= 0 || invPvW <= 1.0f) return 0;
  int pvAvailableW = (int)invPvW;
  return (pvAvailableW < cfg.grid_export_w) ? pvAvailableW : cfg.grid_export_w;
}

void sendPylonCanFrames() {
  if (!canOk) return;

  float effDisA = getEffectiveDischargeAmps();
  if (effDisA < 0.0f) effDisA = 0.0f;
  if (effDisA > 150.0f) effDisA = 150.0f;

  float chgLimitA = (cfg.max_charge_a > 0.0f) ? cfg.max_charge_a : 40.0f;
  if (chgLimitA > 150.0f) chgLimitA = 150.0f;

  uint16_t chgV = (uint16_t)(28.4f * 10);
  uint16_t chgA = (uint16_t)(chgLimitA * 10);
  uint16_t disA = (uint16_t)(effDisA * 10);
  uint16_t disV = (uint16_t)(23.2f * 10);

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
  twai_message_t msg355 = {};
  msg355.identifier = 0x355;
  msg355.data_length_code = 4;
  msg355.data[0] = socU & 0xFF; msg355.data[1] = (socU >> 8) & 0xFF;
  msg355.data[2] = 100;         msg355.data[3] = 0;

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
  msg359.data_length_code = 7;
  msg359.data[4] = 0x01;
  msg359.data[5] = 0x50;
  msg359.data[6] = 0x4E;

  twai_message_t msg35C = {};
  msg35C.identifier = 0x35C;
  msg35C.data_length_code = 2;
  uint8_t flags35C = 0;
  if (chgLimitA > 0.05f && mosCharge) flags35C |= 0x80;
  if (effDisA > 0.05f && mosDischarge) flags35C |= 0x40;
  msg35C.data[0] = flags35C;

  twai_message_t* list[5] = {&msg351, &msg355, &msg356, &msg359, &msg35C};
  for (int i = 0; i < 5; i++) {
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
  h += ".wifi-strip{display:flex;justify-content:space-between;align-items:center;gap:8px;background:#0f1726;border:1px solid var(--border);border-radius:12px;padding:9px 12px;margin-bottom:10px;font-size:12px;flex-wrap:wrap}";
  h += ".wifi-strip b{color:var(--blue)}";
  h += ".form-row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}";
  h += "label{display:block;font-size:12px;color:var(--muted);margin-bottom:4px}";
  h += "input,select{width:100%;background:#0b1220;border:1px solid var(--border);color:var(--text);padding:9px 10px;border-radius:10px;font-size:14px;font-weight:600}";
  h += ".btn{width:100%;background:var(--green);color:#04130d;border:none;padding:12px;border-radius:12px;font-size:14px;font-weight:800;margin-top:4px}";
  h += ".btn.sec{background:#1e293b;color:var(--text);border:1px solid var(--border)}";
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
  h += "<span class='badge' id='bSched'>Lich: Bien tan</span>";
  h += "<span class='badge' id='bExport'>Hoa luoi PV: 0 W</span>";
  h += "</div></div>";

  h += "<div class='grid2'>";
  h += "<div class='card'><div class='mini-title'>Mặt trời hôm nay</div><div class='big-num'><span id='kwhPv'>0.0</span> <span class='unit'>kWh</span></div><div class='sub-txt'>Công suất: <b id='pvSub'>0 W</b></div></div>";
  h += "<div class='card'><div class='mini-title'>Pin (8S 280Ah)</div><div class='big-num' id='batWCard'>-- W</div><div class='bars' id='socBars'></div><div class='sub-txt' id='batSub'>Chưa nhận được JK-BMS</div></div>";
  h += "</div>";

  h += "<div class='card' id='sec-stats'>";
  h += "<div style='display:flex;justify-content:space-between;margin-bottom:12px'><b>Năng lượng hôm nay</b><span style='font-size:12px;color:var(--muted)' id='deltaCell'>Lệch -- mV</span></div>";
  h += "<div class='grid3'>";
  h += "<div class='stat-box'><div class='k'>Mặt trời</div><div class='v' id='stPv'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Sạc pin</div><div class='v' id='stChg'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Xả pin</div><div class='v' id='stDis'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Mua lưới</div><div class='v' id='stBuy'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Bán lưới</div><div class='v' id='stSell'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "<div class='stat-box'><div class='k'>Tải dùng</div><div class='v' id='stLoad'>0.0 <span class='unit'>kWh</span></div></div>";
  h += "</div></div>";

  h += "<div class='card'><div style='display:flex;justify-content:space-between;margin-bottom:10px'><b>Chi tiết 8 Cell JK-BMS</b><span style='font-size:12px;color:var(--red)' id='bmsStatus'>MẤT UART</span></div><div class='grid4' id='cellsGrid'></div></div>";

  h += "<div class='card' id='sec-diag'><b style='display:block;margin-bottom:10px'>Chẩn đoán & Dò thanh ghi PV (0x1300)</b>";
  h += "<div class='diag-box' id='diagRs485'>RS485: --</div>";
  h += "<div class='diag-box' id='diagCan'>CAN Pylon: --</div>";
  h += "<div class='diag-box' id='diagBms'>BMS UART: --</div>";
  h += "<div class='diag-box' id='diagRaw'>Raw 0x1300: --</div>";
  h += "<div class='diag-box' id='diagScan'>Kết quả dò: --</div>";
  h += "<div class='form-row'><div><label>Địa chỉ dò (Hex)</label><input id='inScanAddr' value='0x1300'></div><div><label>Số thanh ghi (8..64)</label><input id='inScanCnt' type='number' value='32'></div></div>";
  h += "<div class='form-row'><div><label>Thanh ghi PV (Hex)</label><input id='inPvReg' value='0x1300'></div><div><label>Hệ số PV</label><input id='inPvScaleDiag' type='number' step='0.01' value='0.1'></div></div>";
  h += "<button class='btn sec' onclick='triggerScan()'>Dò dải thanh ghi</button></div>";

  h += "<div class='card' id='sec-cfg'><b style='display:block;margin-bottom:10px'>Thiết lập Wi-Fi, Chế độ xả & Lịch xả</b>";
  h += "<div class='wifi-strip'><span>AP ESP32: <b id='curApName'>Senergy-4K-ESP32</b></span><span>AP IP: <b id='curApIp'>192.168.4.1</b></span></div>";
  h += "<div class='wifi-strip'><span>Wi-Fi nhà: <b id='curWifiName'>TUAN BIEN</b></span><span id='curWifiIp'>IP: --</span></div>";
  h += "<div class='form-row'><div><label>Tên Wi-Fi phát (AP SSID)</label><input id='apSsid' type='text' value='Senergy-4K-ESP32'></div><div><label>Mật khẩu phát (8+ ký tự)</label><input id='apPass' type='text' value='12345678'></div></div>";
  h += "<div class='form-row'><div><label>Wi-Fi nhà (STA SSID)</label><input id='wfSsid' type='text' value='TUAN BIEN'></div><div><label>Mật khẩu Wi-Fi nhà</label><input id='wfPass' type='text' value=''></div></div>";
  h += "<div class='form-row'><div><label>Chỉ số Lưới</label><input id='iGrid' type='number' value='1'></div><div><label>Hệ số Lưới</label><input id='sGrid' type='number' step='0.01' value='0.1'></div></div>";
  h += "<div class='form-row'><div><label>Chỉ số Tải</label><input id='iLoad' type='number' value='11'></div><div><label>Hệ số Tải</label><input id='sLoad' type='number' step='0.01' value='0.1'></div></div>";
  h += "<div class='form-row'><div><label>Chỉ số PV</label><input id='iPv' type='number' value='0'></div><div><label>Hệ số PV</label><input id='sPv' type='number' step='0.01' value='0.1'></div></div>";
  h += "<div class='form-row'><div><label>Chế độ xả pin</label><select id='disMode'><option value='0'>0 - Theo biến tần (khuyên dùng)</option><option value='1'>1 - Theo lịch ESP32 (W)</option></select></div><div><label>Trần xả tối đa CAN (A)</label><input id='maxDis' type='number' step='0.5' value='100'></div></div>";
  h += "<div class='form-row'><div><label>Sạc lưu trữ tối đa (A)</label><input id='maxChg' type='number' value='40'></div><div><label>CS hòa lưới PV (0 = tắt)</label><input id='gridExpW' type='number' value='0'></div></div>";
  h += "<div class='form-row'><div><label>Lịch xả 1 (giờ đầu - cuối)</label><input id='s1Range' value='7-16'></div><div><label>Lịch xả 1 (W)</label><input id='s1W' type='number' value='0'></div></div>";
  h += "<div class='form-row'><div><label>Lịch xả 2 (giờ đầu - cuối)</label><input id='s2Range' value='16-7'></div><div><label>Lịch xả 2 (W)</label><input id='s2W' type='number' value='1800'></div></div>";
  h += "<div class='form-row'><div><label>Lịch đang bật (W)</label><input id='curSchW' type='text' value='Theo biến tần' readonly></div><div><label>Trần dòng xả CAN (A)</label><input id='curDisA' type='text' value='100.0 A' readonly></div></div>";
  h += "<button class='btn' onclick='saveSettings()'>Lưu & Gửi xuống thiết bị</button></div>";

  h += "<div class='nav'><a href='#sec-overview'>Tổng quan</a><a href='#sec-stats'>Thống kê</a><a href='#sec-cfg'>Thiết lập</a><a href='/update' class='ota-link'>OTA (.bin)</a></div>";

  h += "<script>";
  h += "var cfgLoaded=false;";
  h += "function renderBars(soc,ok){var n=ok?Math.round(soc/10):0,s='';for(var i=0;i<10;i++)s+='<div class=\"bar'+(i<n?' on':'')+'\"></div>';document.getElementById('socBars').innerHTML=s;}";
  h += "function updateFlows(d){";
  h += "var pvEl=document.getElementById('pathPvFlow');";
  h += "var gEl=document.getElementById('pathGridFlow');";
  h += "var bEl=document.getElementById('pathBatFlow');";
  h += "var lEl=document.getElementById('pathLoadFlow');";
  h += "pvEl.className.baseVal='flow-stream'+(d.pvW>5?' active':'');";
  h += "if(Math.abs(d.gridW)>5){gEl.className.baseVal='flow-stream active'+(d.gridW<-5?' rev':'');}else{gEl.className.baseVal='flow-stream';}";
  h += "if(d.bmsOk&&Math.abs(d.batA)>=0.80){bEl.className.baseVal='flow-stream active'+(d.batA<=-0.80?' rev':'');}else{bEl.className.baseVal='flow-stream';}";
  h += "lEl.className.baseVal='flow-stream'+(d.loadW>5?' active':'');";
  h += "}";
  h += "function fetchData(){var x=new XMLHttpRequest();x.onreadystatechange=function(){if(x.readyState===4&&x.status===200){var d=JSON.parse(x.responseText);";
  h += "document.getElementById('clock').innerText=d.time;";
  h += "document.getElementById('weatherTemp').innerText=d.weatherOk?('Thời tiết: '+d.weatherTemp.toFixed(1)+'°C'):'Thời tiết: --°C';";
  h += "document.getElementById('ntpBadge').innerText='IP: '+d.wifiIp;";
  h += "document.getElementById('curApName').innerText=d.apSsid;";
  h += "document.getElementById('curApIp').innerText=d.apIp;";
  h += "document.getElementById('curWifiName').innerText=d.wifiSsid+' ('+d.wifiRssi+'dBm)';";
  h += "document.getElementById('curWifiIp').innerText='IP: '+d.wifiIp;";
  h += "document.getElementById('pvW').innerText=Math.round(d.pvW)+' W';";
  h += "document.getElementById('pvSub').innerText=Math.round(d.pvW)+' W';";
  h += "document.getElementById('gridW').innerText=Math.round(Math.abs(d.gridW))+' W';";
  h += "document.getElementById('gridLbl').innerText=d.gridW>5?'LƯỚI · MUA':(d.gridW<-5?'LƯỚI · ĐẨY LƯỚI':'LƯỚI · 0 W');";
  h += "document.getElementById('loadW').innerText=Math.round(d.loadW)+' W';";
  h += "if(d.bmsOk){";
  h += "document.getElementById('batSoc').innerText=Math.round(d.soc)+'%';";
  h += "var bw=(Math.abs(d.batA)<0.80)?0:Math.round(Math.abs(d.batW));document.getElementById('batWCard').innerText=bw+' W';";
  h += "if(d.batA<=-0.80){document.getElementById('batState').innerText='PIN · XẢ '+bw+' W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(2)+' V · '+Math.abs(d.batA).toFixed(2)+' A xa · '+d.batTemp.toFixed(1)+'°C';}";
  h += "else if(d.batA>=0.80){document.getElementById('batState').innerText='PIN · SẠC '+bw+' W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(2)+' V · '+d.batA.toFixed(2)+' A sac · '+d.batTemp.toFixed(1)+'°C';}";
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
  h += "document.getElementById('bSched').innerText=(d.cfg.disMode===0)?('Lich: Bien tan ('+d.effDisA.toFixed(0)+'A)'):('Lich: '+d.activeSchW+'W ('+d.effDisA.toFixed(1)+'A)');";
  h += "document.getElementById('bExport').innerText='Hoa luoi PV: '+d.activeExportW+' W';";
  h += "document.getElementById('curSchW').value=(d.cfg.disMode===0)?'Theo biến tần':(d.activeSchW+' W');";
  h += "document.getElementById('curDisA').value=d.effDisA.toFixed(1)+' A';";
  h += "document.getElementById('kwhPv').innerText=d.kwhPv.toFixed(1);";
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
  h += "document.getElementById('diagRs485').innerText='RS485 (9600bps, ID='+d.mbId+', GPIO 26/27): Gui '+d.rsTx+' | OK '+d.rsOk;";
  h += "document.getElementById('diagCan').innerText='CAN Pylon (500kbps): TX '+d.canTx+' | ERR '+d.canErr+' | DisCap '+d.effDisA.toFixed(1)+'A';";
  h += "document.getElementById('diagBms').innerText='BMS UART (GPIO 16/17): Frame '+d.bmsFrames+' | TrangThai: '+(d.bmsOk?'That (UART)':'Mat ket noi');";
  h += "var rw=[];for(var j=0;j<d.raw.length;j++)rw.push('R'+j+'='+d.raw[j]);document.getElementById('diagRaw').innerText='Raw 0x1300: '+rw.join(' | ');";
  h += "document.getElementById('diagScan').innerText='Ket qua do: '+d.scanRes+' | PV Reg: '+d.cfg.pvRegHex+' (Idx '+d.cfg.iPv+')';";
  h += "if(!cfgLoaded){document.getElementById('apSsid').value=d.cfg.apSsid;document.getElementById('apPass').value=d.cfg.apPass;document.getElementById('wfSsid').value=d.cfg.ssid;document.getElementById('wfPass').value=d.cfg.pass;document.getElementById('iGrid').value=d.cfg.iGrid;document.getElementById('sGrid').value=d.cfg.sGrid;document.getElementById('iLoad').value=d.cfg.iLoad;document.getElementById('sLoad').value=d.cfg.sLoad;document.getElementById('iPv').value=d.cfg.iPv;document.getElementById('sPv').value=d.cfg.sPv;document.getElementById('inPvReg').value=d.cfg.pvRegHex;document.getElementById('inPvScaleDiag').value=d.cfg.sPv;document.getElementById('disMode').value=d.cfg.disMode;document.getElementById('gridExpW').value=d.cfg.gridExpW;document.getElementById('maxChg').value=d.cfg.maxChg;document.getElementById('maxDis').value=d.cfg.maxDis;document.getElementById('s1Range').value=d.cfg.s1s+'-'+d.cfg.s1e;document.getElementById('s1W').value=d.cfg.s1w;document.getElementById('s2Range').value=d.cfg.s2s+'-'+d.cfg.s2e;document.getElementById('s2W').value=d.cfg.s2w;cfgLoaded=true;}";
  h += "}};x.open('GET','/api/status',true);x.send();}";
  h += "function triggerScan(){var a=encodeURIComponent(document.getElementById('inScanAddr').value);var c=document.getElementById('inScanCnt').value;var x=new XMLHttpRequest();x.onload=function(){fetchData();};x.open('GET','/api/scan?addr='+a+'&cnt='+c,true);x.send();}";
  h += "function saveSettings(){var p1=document.getElementById('s1Range').value.split('-');var p2=document.getElementById('s2Range').value.split('-');var pvRegVal=document.getElementById('inPvReg').value;var pvScDiag=document.getElementById('inPvScaleDiag').value;if(pvScDiag)document.getElementById('sPv').value=pvScDiag;";
  h += "var u='/api/save?apSsid='+encodeURIComponent(document.getElementById('apSsid').value)+'&apPass='+encodeURIComponent(document.getElementById('apPass').value)+'&ssid='+encodeURIComponent(document.getElementById('wfSsid').value)+'&pass='+encodeURIComponent(document.getElementById('wfPass').value)+'&iGrid='+document.getElementById('iGrid').value+'&sGrid='+document.getElementById('sGrid').value+'&iLoad='+document.getElementById('iLoad').value+'&sLoad='+document.getElementById('sLoad').value+'&iPv='+document.getElementById('iPv').value+'&sPv='+document.getElementById('sPv').value+'&pvReg='+encodeURIComponent(pvRegVal)+'&disMode='+document.getElementById('disMode').value+'&gridExpW='+document.getElementById('gridExpW').value+'&maxChg='+document.getElementById('maxChg').value+'&maxDis='+document.getElementById('maxDis').value+'&s1s='+(p1[0]||7)+'&s1e='+(p1[1]||16)+'&s1w='+document.getElementById('s1W').value+'&s2s='+(p2[0]||16)+'&s2e='+(p2[1]||7)+'&s2w='+document.getElementById('s2W').value;";
  h += "var x=new XMLHttpRequest();x.onload=function(){alert('Da luu!');fetchData();};x.open('GET',u,true);x.send();}";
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
  p += ".prog{width:100%;background:#0b1220;border:1px solid #1f2d47;border-radius:999px;height:14px;margin-top:18px;overflow:hidden;display:none}";
  p += ".bar{height:100%;width:0%;background:#22c55e;border-radius:999px;transition:width 0.18s}";
  p += "#st{margin-top:12px;font-size:14px;font-weight:700;color:#fbbf24}";
  p += "a{display:inline-flex;align-items:center;gap:6px;margin-top:18px;color:#60a5fa;text-decoration:none;font-size:15px;font-weight:700}";
  p += "</style></head><body><div class='box'>";
  p += "<h2>Nạp Firmware OTA (.bin)</h2>";
  p += "<p>Chọn file <b>.bin</b> tải từ GitHub Actions rồi bấm Nạp lên ESP32. Không tắt nguồn khi đang nạp.</p>";
  p += "<div class='file-wrap'><input type='file' id='fwFile' accept='.bin'></div>";
  p += "<button class='btn' id='btnUpload' onclick='uploadFw()'>Nạp .bin lên ESP32</button>";
  p += "<div class='prog' id='progBox'><div class='bar' id='progBar'></div></div>";
  p += "<div id='st'></div>";
  p += "<a href='/'>&larr; Quay lại trang chính</a></div>";
  p += "<script>";
  p += "function uploadFw(){var f=document.getElementById('fwFile').files[0];if(!f){alert('Hãy chọn file .bin trước!');return;}";
  p += "var btn=document.getElementById('btnUpload');btn.disabled=true;btn.style.opacity='0.7';";
  p += "var fd=new FormData();fd.append('firmware',f,f.name);";
  p += "var x=new XMLHttpRequest();document.getElementById('progBox').style.display='block';";
  p += "document.getElementById('progBar').style.width='0%';";
  p += "document.getElementById('st').style.color='#fbbf24';";
  p += "document.getElementById('st').innerText='Đang nạp: 0%';";
  p += "x.upload.onprogress=function(e){if(e.lengthComputable){var pct=Math.round((e.loaded/e.total)*100);document.getElementById('progBar').style.width=pct+'%';document.getElementById('st').innerText='Đang nạp: '+pct+'%';}};";
  p += "x.onload=function(){if(x.status===200){document.getElementById('progBar').style.width='100%';document.getElementById('st').style.color='#22c55e';document.getElementById('st').innerText='Đang nạp: 100% · Đang khởi động lại...';setTimeout(function(){location.href='/';},4500);}else{btn.disabled=false;btn.style.opacity='1';document.getElementById('st').style.color='#f87171';document.getElementById('st').innerText='Lỗi nạp OTA ('+x.status+')';}};";
  p += "x.onerror=function(){btn.disabled=false;btn.style.opacity='1';document.getElementById('st').style.color='#f87171';document.getElementById('st').innerText='Mất kết nối khi đang nạp!';};";
  p += "x.open('POST','/update',true);x.send(fd);}";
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
  int activeSchW = getActiveDischargeScheduleWatts();
  float effDisA = getEffectiveDischargeAmps();

  String safeSsid = cfg.wifi_ssid; safeSsid.replace("\"", "'");
  String safePass = cfg.wifi_pass; safePass.replace("\"", "'");
  String safeApSsid = cfg.ap_ssid; safeApSsid.replace("\"", "'");
  String safeApPass = cfg.ap_pass; safeApPass.replace("\"", "'");

  String json = "{";
  json += "\"time\":\"" + String(timeStr) + "\",";
  json += "\"ntp\":" + String(ntpOk ? "true" : "false") + ",";
  json += "\"weatherOk\":" + String(weatherOk ? "true" : "false") + ",";
  json += "\"weatherTemp\":" + String(weatherOk ? weatherTempC : 0.0f, 1) + ",";
  json += "\"apSsid\":\"" + safeApSsid + "\",";
  json += "\"apIp\":\"" + WiFi.softAPIP().toString() + "\",";
  json += "\"wifiSsid\":\"" + safeSsid + "\",";
  json += "\"wifiIp\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"wifiRssi\":" + String(WiFi.RSSI()) + ",";
  json += "\"pvW\":" + String(invPvW, 1) + ",";
  json += "\"gridW\":" + String(invGridW, 1) + ",";
  json += "\"loadW\":" + String(invLoadW, 1) + ",";
  json += "\"soc\":" + String(batSoc, 1) + ",";
  json += "\"batV\":" + String(batVoltage, 2) + ",";
  json += "\"batA\":" + String(cleanA, 2) + ",";
  json += "\"batW\":" + String(batW, 1) + ",";
  json += "\"batTemp\":" + String(batTemp, 1) + ",";
  json += "\"invTemp\":" + String(invTemp, 1) + ",";
  json += "\"activeSchW\":" + String(activeSchW) + ",";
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

  String pvRegHex = "0x" + String(cfg.pv_reg_addr, HEX);
  json += "\"cfg\":{";
  json += "\"apSsid\":\"" + safeApSsid + "\",\"apPass\":\"" + safeApPass + "\",";
  json += "\"ssid\":\"" + safeSsid + "\",\"pass\":\"" + safePass + "\",";
  json += "\"pvRegHex\":\"" + pvRegHex + "\",";
  json += "\"iGrid\":" + String(cfg.idx_grid) + ",\"sGrid\":" + String(cfg.scale_grid, 3) + ",";
  json += "\"iLoad\":" + String(cfg.idx_load) + ",\"sLoad\":" + String(cfg.scale_load, 3) + ",";
  json += "\"iPv\":" + String(cfg.idx_pv) + ",\"sPv\":" + String(cfg.scale_pv, 3) + ",";
  json += "\"disMode\":" + String(cfg.discharge_mode) + ",";
  json += "\"gridExpW\":" + String(cfg.grid_export_w) + ",";
  json += "\"maxChg\":" + String(cfg.max_charge_a, 1) + ",\"maxDis\":" + String(cfg.max_discharge_a, 1) + ",";
  json += "\"s1s\":" + String(cfg.sch1_start) + ",\"s1e\":" + String(cfg.sch1_end) + ",\"s1w\":" + String(cfg.sch1_watts) + ",";
  json += "\"s2s\":" + String(cfg.sch2_start) + ",\"s2e\":" + String(cfg.sch2_end) + ",\"s2w\":" + String(cfg.sch2_watts);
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
  if (server.hasArg("iGrid")) cfg.idx_grid = server.arg("iGrid").toInt();
  if (server.hasArg("sGrid")) cfg.scale_grid = server.arg("sGrid").toFloat();
  if (server.hasArg("iLoad")) cfg.idx_load = server.arg("iLoad").toInt();
  if (server.hasArg("sLoad")) cfg.scale_load = server.arg("sLoad").toFloat();
  if (server.hasArg("iPv"))   cfg.idx_pv = server.arg("iPv").toInt();
  if (server.hasArg("sPv"))   cfg.scale_pv = server.arg("sPv").toFloat();
  if (server.hasArg("disMode")) {
    int dm = (int)server.arg("disMode").toInt();
    cfg.discharge_mode = (dm == 1) ? 1 : 0;
  }
  if (server.hasArg("gridExpW")) cfg.grid_export_w = (int)server.arg("gridExpW").toInt();
  if (server.hasArg("maxChg")) cfg.max_charge_a = server.arg("maxChg").toFloat();
  if (server.hasArg("maxDis")) {
    float da = server.arg("maxDis").toFloat();
    cfg.max_discharge_a = (da < 0.0f) ? 0.0f : da;
  }
  if (server.hasArg("s1s")) cfg.sch1_start = (int)server.arg("s1s").toInt();
  if (server.hasArg("s1e")) cfg.sch1_end = (int)server.arg("s1e").toInt();
  if (server.hasArg("s1w")) {
    int v1 = (int)server.arg("s1w").toInt();
    cfg.sch1_watts = (v1 < 0) ? 0 : v1;
  }
  if (server.hasArg("s2s")) cfg.sch2_start = (int)server.arg("s2s").toInt();
  if (server.hasArg("s2e")) cfg.sch2_end = (int)server.arg("s2e").toInt();
  if (server.hasArg("s2w")) {
    int v2 = (int)server.arg("s2w").toInt();
    cfg.sch2_watts = (v2 < 0) ? 0 : v2;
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
    requestJkBms();
    sendPylonCanFrames();
  }

  if (!otaUploading && (now - lastWeatherMs >= 600000 || lastWeatherMs == 0)) {
    lastWeatherMs = now;
    fetchWeatherTemp();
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

    if (invPvW > 0) kwhPv += (invPvW / 1000.0f) * hours;
    if (invLoadW > 0) kwhLoad += (invLoadW / 1000.0f) * hours;
    if (invGridW > 0) kwhBuy += (invGridW / 1000.0f) * hours;
    else if (invGridW < 0) kwhSell += (-invGridW / 1000.0f) * hours;

    if (bmsOk) {
      float cleanA = sanitizeBmsCurrent(batCurrent);
      float batW = batVoltage * cleanA;
      if (batW > 0) kwhChg += (batW / 1000.0f) * hours;
      else if (batW < 0) kwhDis += (-batW / 1000.0f) * hours;
    }
  }
}
