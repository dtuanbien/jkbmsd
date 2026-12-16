#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <HardwareSerial.h>
#include <driver/twai.h>
#include <time.h>

// ================= CẤU HÌNH MẶC ĐỊNH =================
const char* DEFAULT_SSID = "TUAN BIEN";
const char* DEFAULT_PASS = "76767676";
const char* AP_SSID      = "Senergy-4K-Setup";
const char* AP_PASS      = "12345678";

// RS485 Senergy 4K (RX=27, TX=26, 9600bps)
#define RS485_RX 27
#define RS485_TX 26
HardwareSerial SerialInv(1);

// JK-BMS UART (RX=16, TX=17, 115200bps)
#define BMS_RX 16
#define BMS_TX 17
HardwareSerial SerialBMS(2);

// CAN SN65HVD230 (TX=5, RX=4, 500kbps)
#define CAN_TX GPIO_NUM_5
#define CAN_RX GPIO_NUM_4

WebServer server(80);
Preferences prefs;

struct SystemConfig {
  String wifi_ssid;
  String wifi_pass;
  uint8_t modbus_id;
  uint16_t scan_addr;
  uint8_t scan_count;

  uint8_t idx_grid;
  float scale_grid;
  uint8_t idx_load;
  float scale_load;
  uint8_t idx_pv;
  float scale_pv;

  float max_charge_a;
  float max_discharge_a;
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
float invTemp  = 35.0f;
uint32_t rs485TxCount = 0;
uint32_t rs485OkCount = 0;
bool rs485Ok = false;
String scanResultText = "Chua do";

float cellV[8] = {3.329, 3.331, 3.328, 3.329, 3.322, 3.329, 3.329, 3.329};
float batVoltage = 26.6f;
float batCurrent = 0.0f;
float batSoc = 70.0f;
float batTemp = 32.0f;
bool mosCharge = true;
bool mosDischarge = true;
bool bmsOk = false;
unsigned long lastBmsMs = 0;

uint32_t canTxCount = 0;
uint32_t canErrCount = 0;
bool canReady = false;
bool canLinkOk = false;
String canStatusText = "Chua khoi tao";

float kwhPv = 0.0f, kwhChg = 0.0f, kwhDis = 0.0f, kwhBuy = 0.0f, kwhSell = 0.0f, kwhLoad = 0.0f;
unsigned long lastEnergyMs = 0;
int lastDay = -1;
bool apModeActive = false;

void initDefaultConfig() {
  cfg.wifi_ssid = DEFAULT_SSID;
  cfg.wifi_pass = DEFAULT_PASS;
  cfg.modbus_id = 1;
  cfg.scan_addr = 0x1300;
  cfg.scan_count = 32;
  cfg.idx_grid = 1;
  cfg.scale_grid = 0.1f;
  cfg.idx_load = 11;
  cfg.scale_load = 0.1f;
  cfg.idx_pv = 0;
  cfg.scale_pv = 0.1f;
  cfg.max_charge_a = 40.0f;
  cfg.max_discharge_a = 80.0f;
  cfg.sch1_start = 7;
  cfg.sch1_end = 16;
  cfg.sch1_watts = 5;
  cfg.sch2_start = 16;
  cfg.sch2_end = 7;
  cfg.sch2_watts = 1800;
}

void loadConfig() {
  initDefaultConfig();
  prefs.begin("senergy_cfg", true);
  cfg.wifi_ssid = prefs.getString("ssid", DEFAULT_SSID);
  cfg.wifi_pass = prefs.getString("pass", DEFAULT_PASS);
  cfg.modbus_id = prefs.getUChar("mb_id", 1);
  cfg.scan_addr = prefs.getUShort("sc_addr", 0x1300);
  cfg.scan_count = prefs.getUChar("sc_cnt", 32);
  cfg.idx_grid = prefs.getUChar("i_grid", 1);
  cfg.scale_grid = prefs.getFloat("s_grid", 0.1f);
  cfg.idx_load = prefs.getUChar("i_load", 11);
  cfg.scale_load = prefs.getFloat("s_load", 0.1f);
  cfg.idx_pv = prefs.getUChar("i_pv", 0);
  cfg.scale_pv = prefs.getFloat("s_pv", 0.1f);
  cfg.max_charge_a = prefs.getFloat("chg_a", 40.0f);
  cfg.max_discharge_a = prefs.getFloat("dis_a", 80.0f);
  cfg.sch1_start = prefs.getInt("s1_s", 7);
  cfg.sch1_end = prefs.getInt("s1_e", 16);
  cfg.sch1_watts = prefs.getInt("s1_w", 5);
  cfg.sch2_start = prefs.getInt("s2_s", 16);
  cfg.sch2_end = prefs.getInt("s2_e", 7);
  cfg.sch2_watts = prefs.getInt("s2_w", 1800);
  prefs.end();
}

void saveConfig() {
  prefs.begin("senergy_cfg", false);
  prefs.putString("ssid", cfg.wifi_ssid);
  prefs.putString("pass", cfg.wifi_pass);
  prefs.putUChar("mb_id", cfg.modbus_id);
  prefs.putUShort("sc_addr", cfg.scan_addr);
  prefs.putUChar("sc_cnt", cfg.scan_count);
  prefs.putUChar("i_grid", cfg.idx_grid);
  prefs.putFloat("s_grid", cfg.scale_grid);
  prefs.putUChar("i_load", cfg.idx_load);
  prefs.putFloat("s_load", cfg.scale_load);
  prefs.putUChar("i_pv", cfg.idx_pv);
  prefs.putFloat("s_pv", cfg.scale_pv);
  prefs.putFloat("chg_a", cfg.max_charge_a);
  prefs.putFloat("dis_a", cfg.max_discharge_a);
  prefs.putInt("s1_s", cfg.sch1_start);
  prefs.putInt("s1_e", cfg.sch1_end);
  prefs.putInt("s1_w", cfg.sch1_watts);
  prefs.putInt("s2_s", cfg.sch2_start);
  prefs.putInt("s2_e", cfg.sch2_end);
  prefs.putInt("s2_w", cfg.sch2_watts);
  prefs.end();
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
  while (SerialBMS.available()) SerialBMS.read();
  SerialBMS.write(cmd, sizeof(cmd));
}

void parseJkBms() {
  static uint8_t bmsBuf[320];
  static size_t idx = 0;

  while (SerialBMS.available()) {
    uint8_t b = SerialBMS.read();
    if (idx == 0 && b != 0x4E) continue;
    if (idx == 1 && b != 0x57) { idx = 0; continue; }
    bmsBuf[idx++] = b;

    if (idx >= 4) {
      uint16_t frameLen = ((uint16_t)bmsBuf[2] << 8) | bmsBuf[3];
      if (frameLen > 300) { idx = 0; continue; }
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
            batCurrent = isCharging ? amp : -amp;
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
        lastBmsMs = millis();
        idx = 0;
      }
    }
  }
  if (millis() - lastBmsMs > 5000) bmsOk = false;
}

void setupCan() {
  twai_stop();
  twai_driver_uninstall();

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NO_ACK);
  g_config.tx_queue_len = 16;
  g_config.rx_queue_len = 16;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err1 = twai_driver_install(&g_config, &t_config, &f_config);
  if (err1 != ESP_OK) {
    canReady = false;
    canLinkOk = false;
    canStatusText = "Loi cai driver CAN (" + String(err1) + ")";
    return;
  }

  esp_err_t err2 = twai_start();
  if (err2 != ESP_OK) {
    canReady = false;
    canLinkOk = false;
    canStatusText = "Loi khoi dong CAN (" + String(err2) + ")";
    return;
  }

  canReady = true;
  canStatusText = "CAN 500K san sang";
}

bool hourInRange(int hour, int startH, int endH) {
  if (startH == endH) return false;
  if (startH < endH) return (hour >= startH && hour < endH);
  return (hour >= startH || hour < endH);
}

int getActiveDischargeLimitWatts() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) return cfg.sch2_watts;
  int h = timeinfo.tm_hour;
  if (hourInRange(h, cfg.sch1_start, cfg.sch1_end)) return cfg.sch1_watts;
  if (hourInRange(h, cfg.sch2_start, cfg.sch2_end)) return cfg.sch2_watts;
  return cfg.sch2_watts;
}

void sendPylonCanFrames() {
  if (!canReady) return;

  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
    canLinkOk = false;
    canStatusText = "CAN Bus-Off -> Dang khoi phuc";
    return;
  }

  int limitW = getActiveDischargeLimitWatts();
  float schedMaxDisA = (batVoltage > 20.0f) ? (limitW / batVoltage) : cfg.max_discharge_a;
  float effDisA = min(cfg.max_discharge_a, schedMaxDisA);

  uint16_t chgV = (uint16_t)(28.4f * 10);
  uint16_t chgA = (uint16_t)(cfg.max_charge_a * 10);
  uint16_t disA = (uint16_t)(effDisA * 10);
  uint16_t disV = (uint16_t)(23.2f * 10);

  twai_message_t msg351 = {};
  msg351.identifier = 0x351;
  msg351.data_length_code = 8;
  msg351.data[0] = chgV & 0xFF; msg351.data[1] = (chgV >> 8) & 0xFF;
  msg351.data[2] = chgA & 0xFF; msg351.data[3] = (chgA >> 8) & 0xFF;
  msg351.data[4] = disA & 0xFF; msg351.data[5] = (disA >> 8) & 0xFF;
  msg351.data[6] = disV & 0xFF; msg351.data[7] = (disV >> 8) & 0xFF;

  uint16_t socU = (uint16_t)constrain((int)batSoc, 0, 100);
  twai_message_t msg355 = {};
  msg355.identifier = 0x355;
  msg355.data_length_code = 4;
  msg355.data[0] = socU & 0xFF; msg355.data[1] = (socU >> 8) & 0xFF;
  msg355.data[2] = 100;         msg355.data[3] = 0;

  uint16_t v100 = (uint16_t)(batVoltage * 100);
  int16_t  i10  = (int16_t)(batCurrent * 10);
  int16_t  t10  = (int16_t)(batTemp * 10);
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
  msg35C.data[0] = (mosCharge ? 0x80 : 0x00) | (mosDischarge ? 0x40 : 0x00);

  twai_message_t* list[5] = {&msg351, &msg355, &msg356, &msg359, &msg35C};
  int okBatch = 0;
  for (int i = 0; i < 5; i++) {
    if (twai_transmit(list[i], pdMS_TO_TICKS(15)) == ESP_OK) {
      canTxCount++;
      okBatch++;
    } else {
      canErrCount++;
    }
  }
  canLinkOk = (okBatch > 0);
  canStatusText = canLinkOk ? "CAN 500K: Dang phat" : "CAN loi gui (kiem tra CANH/CANL/120R)";
}

void setupWiFiSmart() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(cfg.wifi_ssid.c_str(), cfg.wifi_pass.c_str());

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(300);
  }

  if (WiFi.status() == WL_CONNECTED) {
    apModeActive = false;
  } else {
    // Dự phòng mở điểm phát Wi-Fi để vẫn vào web cấu hình được
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS);
    apModeActive = true;
  }
}

void sendHtmlPart1(WiFiClient& client) {
  client.print("<!DOCTYPE html><html lang='vi'><head><meta charset='UTF-8'>");
  client.print("<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>");
  client.print("<title>Senergy 4k</title><style>");
  client.print(":root{--bg:#0b111e;--card:#131c2e;--border:#1f2d47;--text:#eef3fb;--muted:#8a9bb8;--green:#10b981;--amber:#f59e0b;--blue:#38bdf8}");
  client.print("*{box-sizing:border-box;margin:0;padding:0;font-family:sans-serif}");
  client.print("body{background:var(--bg);color:var(--text);padding:12px 12px 76px;max-width:520px;margin:0 auto}");
  client.print(".topbar{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:12px}");
  client.print(".pill{background:#162238;border:1px solid var(--border);padding:7px 13px;border-radius:999px;font-size:13px;font-weight:700;display:flex;align-items:center;gap:6px}");
  client.print(".pill.brand{color:#38bdf8;border-color:#26466d;background:#15253d}");
  client.print(".dot{width:8px;height:8px;border-radius:50%;background:var(--green)}");
  client.print(".card{background:var(--card);border:1px solid var(--border);border-radius:20px;padding:16px;margin-bottom:12px}");
  client.print(".hero{text-align:center}.pv-val{font-size:36px;font-weight:800}.pv-lbl{color:var(--amber);font-size:13px;font-weight:700;margin-top:4px}");
  client.print(".mid-row{display:flex;align-items:center;justify-content:space-between;margin:6px 0}");
  client.print(".side-box{width:27%;text-align:center}.side-val{font-size:22px;font-weight:800}.side-lbl{font-size:12px;font-weight:700;margin-top:3px;color:var(--muted)}");
  client.print(".house-wrap{width:46%;display:flex;justify-content:center;align-items:center}.house-svg{width:100%;max-width:235px;height:auto}");
  client.print(".bat-val{font-size:34px;font-weight:800;margin-top:2px}.bat-lbl{font-size:13px;font-weight:700;color:var(--green);margin-top:2px}");
  client.print(".badges{display:flex;flex-wrap:wrap;justify-content:center;gap:8px;margin-top:14px}.badge{background:#18243b;border:1px solid var(--border);padding:5px 12px;border-radius:999px;font-size:12px;font-weight:600}");
  client.print(".grid2{display:grid;grid-template-columns:1fr 1fr;gap:10px}.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.grid4{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}");
  client.print(".mini-title{font-size:13px;color:var(--muted);font-weight:600;margin-bottom:6px}.big-num{font-size:26px;font-weight:800}.unit{font-size:14px;font-weight:600;color:var(--muted)}.sub-txt{font-size:12px;color:var(--muted);margin-top:6px}");
  client.print(".bars{display:flex;gap:4px;margin:10px 0 6px}.bar{height:12px;flex:1;border-radius:4px;background:#24324d}.bar.on{background:var(--green)}");
  client.print(".stat-box{background:#0f1726;border:1px solid var(--border);border-radius:14px;padding:10px}.stat-box .k{font-size:12px;color:var(--muted);margin-bottom:4px}.stat-box .v{font-size:18px;font-weight:800}");
  client.print(".cell-box{background:#0f1726;border:1px solid var(--border);border-radius:12px;padding:8px;text-align:center}.cell-box .cn{font-size:11px;color:var(--muted)}.cell-box .cv{font-size:14px;font-weight:700;color:var(--blue);margin-top:2px}");
  client.print(".diag-box{background:#0b1220;border:1px dashed #2a3c5e;border-radius:12px;padding:10px;font-family:monospace;font-size:12px;margin-bottom:8px;word-break:break-all}");
  client.print(".form-row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}label{display:block;font-size:12px;color:var(--muted);margin-bottom:4px}");
  client.print("input{width:100%;background:#0b1220;border:1px solid var(--border);color:var(--text);padding:9px 10px;border-radius:10px;font-size:14px;font-weight:600}");
  client.print(".btn{width:100%;background:var(--green);color:#04130d;border:none;padding:12px;border-radius:12px;font-size:14px;font-weight:800;margin-top:4px}.btn.sec{background:#1e293b;color:var(--text);border:1px solid var(--border)}");
  client.print(".nav{position:fixed;bottom:0;left:0;right:0;background:#0e1626;border-top:1px solid var(--border);display:flex;justify-content:space-around;padding:10px 0;max-width:520px;margin:0 auto}");
  client.print(".nav a{color:var(--muted);text-decoration:none;font-size:13px;font-weight:700}");
  client.print("</style></head><body>");
}

void sendHtmlPart2(WiFiClient& client) {
  client.print("<div class='topbar'><div class='pill brand'>Senergy 4k</div><div class='pill' id='wifiInfo'>IP: --</div><div class='pill'><span class='dot'></span><span id='clock'>--:--:--</span></div></div>");
  client.print("<div class='card hero' id='sec-overview'><div class='pv-val' id='pvW'>0 W</div><div class='pv-lbl'>MẶT TRỜI (PV)</div><div class='mid-row'>");
  client.print("<div class='side-box'><div class='side-val' id='gridW'>0 W</div><div class='side-lbl' id='gridLbl'>LƯỚI · 0 W</div></div>");
  client.print("<div class='house-wrap'><svg class='house-svg' viewBox='0 0 240 190' xmlns='http://www.w3.org/2000/svg'>");
  client.print("<polygon points='120,174 22,126 120,78 218,126' fill='#0e192d' stroke='#243a63' stroke-width='1.5'/>");
  client.print("<line x1='34' y1='118' x2='34' y2='34' stroke='#64748b' stroke-width='2.5'/><line x1='22' y1='46' x2='46' y2='46' stroke='#64748b' stroke-width='2'/><line x1='25' y1='58' x2='43' y2='58' stroke='#64748b' stroke-width='2'/><path d='M34,88 L88,114' stroke='#38bdf8' stroke-width='2' fill='none'/>");
  client.print("<polygon points='62,122 120,150 120,94 62,66' fill='#162642' stroke='#335082' stroke-width='1.5'/><polygon points='120,150 182,120 182,66 120,94' fill='#1b2f52' stroke='#3b5c94' stroke-width='1.5'/>");
  client.print("<polygon points='75,96 92,104 92,120 75,112' fill='#f59e0b' opacity='0.85'/><polygon points='148,104 166,95 166,112 148,121' fill='#f59e0b' opacity='0.85'/>");
  client.print("<polygon points='50,66 120,24 194,64 122,102' fill='#0f294a' stroke='#38bdf8' stroke-width='2'/><polygon points='64,63 120,30 180,62 122,94' fill='#1d4ed8' stroke='#7dd3fc' stroke-width='1.6'/>");
  client.print("<line x1='83' y1='52' x2='141' y2='83' stroke='#93c5fd' stroke-width='1.1'/><line x1='102' y1='41' x2='161' y2='72' stroke='#93c5fd' stroke-width='1.1'/><line x1='120' y1='30' x2='93' y2='78' stroke='#93c5fd' stroke-width='1.1'/><line x1='150' y1='46' x2='122' y2='94' stroke='#93c5fd' stroke-width='1.1'/>");
  client.print("<rect x='97' y='106' width='16' height='22' rx='3' fill='#10b981' stroke='#ecfdf5' stroke-width='1.2'/><path d='M120,76 L105,106' stroke='#f59e0b' stroke-width='2.2' fill='none'/>");
  client.print("<polygon points='166,136 196,121 196,92 166,107' fill='#0f2922' stroke='#10b981' stroke-width='1.8'/><polygon points='154,130 166,136 166,107 154,101' fill='#0b1f1a' stroke='#10b981' stroke-width='1.5'/><path d='M113,120 L154,122' stroke='#10b981' stroke-width='2.2' fill='none'/>");
  client.print("</svg></div><div class='side-box'><div class='side-val' id='loadW'>0 W</div><div class='side-lbl'>TẢI</div></div></div>");
  client.print("<div class='bat-val' id='batSoc'>70%</div><div class='bat-lbl' id='batState'>PIN · CHỜ 0 W</div><div class='badges'>");
  client.print("<span class='badge' id='bRs485'>RS485</span><span class='badge' id='bCan'>CAN 500K</span><span class='badge' id='bTemp'>Inv: 35.0C</span><span class='badge' id='bSched'>Xa lich</span></div></div>");
}

void sendHtmlPart3(WiFiClient& client) {
  client.print("<div class='grid2'><div class='card'><div class='mini-title'>Mặt trời hôm nay</div><div class='big-num'><span id='kwhPv'>0.0</span> <span class='unit'>kWh</span></div><div class='sub-txt'>Công suất: <b id='pvSub'>0 W</b></div></div>");
  client.print("<div class='card'><div class='mini-title'>Pin (8S 280Ah)</div><div class='big-num' id='batWCard'>0 W</div><div class='bars' id='socBars'></div><div class='sub-txt' id='batSub'>70% · 26.6 V · 0.0 A</div></div></div>");
  client.print("<div class='card' id='sec-stats'><div style='display:flex;justify-content:space-between;margin-bottom:10px'><b>Năng lượng hôm nay</b><span style='font-size:12px;color:var(--muted)' id='deltaCell'>Lệch 0 mV</span></div><div class='grid3'>");
  client.print("<div class='stat-box'><div class='k'>Mặt trời</div><div class='v' id='stPv'>0.0 <span class='unit'>kWh</span></div></div><div class='stat-box'><div class='k'>Sạc pin</div><div class='v' id='stChg'>0.0 <span class='unit'>kWh</span></div></div><div class='stat-box'><div class='k'>Xả pin</div><div class='v' id='stDis'>0.0 <span class='unit'>kWh</span></div></div>");
  client.print("<div class='stat-box'><div class='k'>Mua lưới</div><div class='v' id='stBuy'>0.0 <span class='unit'>kWh</span></div></div><div class='stat-box'><div class='k'>Bán lưới</div><div class='v' id='stSell'>0.0 <span class='unit'>kWh</span></div></div><div class='stat-box'><div class='k'>Tải dùng</div><div class='v' id='stLoad'>0.0 <span class='unit'>kWh</span></div></div></div></div>");
  client.print("<div class='card'><div style='display:flex;justify-content:space-between;margin-bottom:10px'><b>Chi tiết 8 Cell JK-BMS</b><span style='font-size:12px;color:var(--green)' id='bmsStatus'>UART</span></div><div class='grid4' id='cellsGrid'></div></div>");
  client.print("<div class='card' id='sec-diag'><b style='display:block;margin-bottom:10px'>Chẩn đoán & Dò thanh ghi PV (0x1300)</b>");
  client.print("<div class='diag-box' id='diagRs485'>RS485: --</div><div class='diag-box' id='diagCan'>CAN Pylon: --</div><div class='diag-box' id='diagRaw'>Raw 0x1300: --</div><div class='diag-box' id='diagScan'>Kết quả dò: --</div>");
  client.print("<div class='form-row'><div><label>Địa chỉ dò (Hex)</label><input id='inScanAddr' value='0x1300'></div><div><label>Số thanh ghi (8..64)</label><input id='inScanCnt' type='number' value='32'></div></div>");
  client.print("<button class='btn sec' onclick='triggerScan()'>Dò dải thanh ghi</button></div>");
}

void sendHtmlPart4(WiFiClient& client) {
  client.print("<div class='card' id='sec-cfg'><b style='display:block;margin-bottom:10px'>Thiết lập Wi-Fi, Thanh ghi & 2 Lịch xả</b>");
  client.print("<div class='form-row'><div><label>Tên Wi-Fi (SSID)</label><input id='wSsid' value=''></div><div><label>Mật khẩu Wi-Fi</label><input id='wPass' type='password' value=''></div></div>");
  client.print("<div class='form-row'><div><label>Chỉ số Lưới</label><input id='iGrid' type='number' value='1'></div><div><label>Hệ số Lưới</label><input id='sGrid' type='number' step='0.01' value='0.1'></div></div>");
  client.print("<div class='form-row'><div><label>Chỉ số Tải</label><input id='iLoad' type='number' value='11'></div><div><label>Hệ số Tải</label><input id='sLoad' type='number' step='0.01' value='0.1'></div></div>");
  client.print("<div class='form-row'><div><label>Chỉ số PV</label><input id='iPv' type='number' value='0'></div><div><label>Hệ số PV</label><input id='sPv' type='number' step='0.01' value='0.1'></div></div>");
  client.print("<div class='form-row'><div><label>Sạc tối đa (A)</label><input id='maxChg' type='number' value='40'></div><div><label>Xả tối đa (A)</label><input id='maxDis' type='number' value='80'></div></div>");
  client.print("<div class='form-row'><div><label>Lịch 1 (giờ đầu - cuối)</label><input id='s1Range' value='7-16'></div><div><label>Lịch 1 Xả (W)</label><input id='s1W' type='number' value='5'></div></div>");
  client.print("<div class='form-row'><div><label>Lịch 2 (giờ đầu - cuối)</label><input id='s2Range' value='16-7'></div><div><label>Lịch 2 Xả (W)</label><input id='s2W' type='number' value='1800'></div></div>");
  client.print("<button class='btn' onclick='saveSettings()'>Lưu & Gửi xuống thiết bị</button></div>");
  client.print("<div class='nav'><a href='#sec-overview'>Tổng quan</a><a href='#sec-stats'>Thống kê</a><a href='#sec-cfg'>Thiết lập</a></div>");
}

void sendHtmlScript(WiFiClient& client) {
  client.print("<script>var cfgLoaded=false;");
  client.print("function renderBars(soc){var n=Math.round(soc/10),s='';for(var i=0;i<10;i++)s+='<div class=\"bar'+(i<n?' on':'')+'\"></div>';document.getElementById('socBars').innerHTML=s;}");
  client.print("function fetchData(){var x=new XMLHttpRequest();x.onreadystatechange=function(){if(x.readyState===4&&x.status===200){var d=JSON.parse(x.responseText);");
  client.print("document.getElementById('clock').innerText=d.time;document.getElementById('wifiInfo').innerText='IP: '+d.ip;");
  client.print("document.getElementById('pvW').innerText=Math.round(d.pvW)+' W';document.getElementById('pvSub').innerText=Math.round(d.pvW)+' W';");
  client.print("document.getElementById('gridW').innerText=Math.round(Math.abs(d.gridW))+' W';document.getElementById('gridLbl').innerText=d.gridW>5?'LƯỚI · MUA':(d.gridW<-5?'LƯỚI · BÁN':'LƯỚI · 0 W');");
  client.print("document.getElementById('loadW').innerText=Math.round(d.loadW)+' W';document.getElementById('batSoc').innerText=Math.round(d.soc)+'%';");
  client.print("var bw=Math.round(Math.abs(d.batW));document.getElementById('batWCard').innerText=bw+' W';");
  client.print("if(d.batA<-0.2){document.getElementById('batState').innerText='PIN · XẢ '+bw+' W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(1)+' V · '+Math.abs(d.batA).toFixed(1)+' A xa';}");
  client.print("else if(d.batA>0.2){document.getElementById('batState').innerText='PIN · SẠC '+bw+' W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(1)+' V · '+d.batA.toFixed(1)+' A sac';}");
  client.print("else{document.getElementById('batState').innerText='PIN · CHỜ 0 W';document.getElementById('batSub').innerText=Math.round(d.soc)+'% · '+d.batV.toFixed(1)+' V · 0.0 A';}");
  client.print("renderBars(d.soc);");
  client.print("document.getElementById('bRs485').innerText=d.rs485Ok?'RS485 OK':'RS485 LOI';");
  client.print("document.getElementById('bCan').innerText=d.canLinkOk?'CAN 500K: OK':'CAN LOI';");
  client.print("document.getElementById('bTemp').innerText='Inv: '+d.invTemp.toFixed(1)+'C';");
  client.print("document.getElementById('bSched').innerText='Xa lich: '+(d.activeSchedW/1000).toFixed(2)+' kW';");
  client.print("document.getElementById('kwhPv').innerText=d.kwhPv.toFixed(1);");
  client.print("document.getElementById('stPv').innerHTML=d.kwhPv.toFixed(1)+' <span class=\"unit\">kWh</span>';document.getElementById('stChg').innerHTML=d.kwhChg.toFixed(1)+' <span class=\"unit\">kWh</span>';document.getElementById('stDis').innerHTML=d.kwhDis.toFixed(1)+' <span class=\"unit\">kWh</span>';");
  client.print("document.getElementById('stBuy').innerHTML=d.kwhBuy.toFixed(1)+' <span class=\"unit\">kWh</span>';document.getElementById('stSell').innerHTML=d.kwhSell.toFixed(1)+' <span class=\"unit\">kWh</span>';document.getElementById('stLoad').innerHTML=d.kwhLoad.toFixed(1)+' <span class=\"unit\">kWh</span>';");
  client.print("var ch='',mn=99,mx=0;for(var i=0;i<d.cells.length;i++){var v=d.cells[i];if(v<mn)mn=v;if(v>mx)mx=v;ch+='<div class=\"cell-box\"><div class=\"cn\">C'+(i+1)+'</div><div class=\"cv\">'+v.toFixed(3)+'V</div></div>';}");
  client.print("document.getElementById('cellsGrid').innerHTML=ch;document.getElementById('deltaCell').innerText='Lech '+Math.round((mx-mn)*1000)+' mV';document.getElementById('bmsStatus').innerText=d.bmsOk?'UART OK':'MAT UART';");
  client.print("document.getElementById('diagRs485').innerText='RS485 (9600, ID='+d.mbId+', GPIO 26/27): Gui '+d.rsTx+' | OK '+d.rsOk;");
  client.print("document.getElementById('diagCan').innerText=d.canMsg+' | TX:'+d.canTx+' ERR:'+d.canErr;");
  client.print("var rw=[];for(var j=0;j<d.raw.length;j++)rw.push('R'+j+'='+d.raw[j]);document.getElementById('diagRaw').innerText='Raw 0x1300: '+rw.join(' | ');");
  client.print("document.getElementById('diagScan').innerText='Ket qua do: '+d.scanRes;");
  client.print("if(!cfgLoaded){document.getElementById('wSsid').value=d.cfg.ssid;document.getElementById('iGrid').value=d.cfg.iGrid;document.getElementById('sGrid').value=d.cfg.sGrid;document.getElementById('iLoad').value=d.cfg.iLoad;document.getElementById('sLoad').value=d.cfg.sLoad;document.getElementById('iPv').value=d.cfg.iPv;document.getElementById('sPv').value=d.cfg.sPv;document.getElementById('maxChg').value=d.cfg.maxChg;document.getElementById('maxDis').value=d.cfg.maxDis;document.getElementById('s1Range').value=d.cfg.s1s+'-'+d.cfg.s1e;document.getElementById('s1W').value=d.cfg.s1w;document.getElementById('s2Range').value=d.cfg.s2s+'-'+d.cfg.s2e;document.getElementById('s2W').value=d.cfg.s2w;cfgLoaded=true;}");
  client.print("}};x.open('GET','/api/status',true);x.send();}");
  client.print("function triggerScan(){var a=encodeURIComponent(document.getElementById('inScanAddr').value);var c=document.getElementById('inScanCnt').value;var x=new XMLHttpRequest();x.onload=function(){fetchData();};x.open('GET','/api/scan?addr='+a+'&cnt='+c,true);x.send();}");
  client.print("function saveSettings(){var p1=document.getElementById('s1Range').value.split('-');var p2=document.getElementById('s2Range').value.split('-');var pw=document.getElementById('wPass').value;");
  client.print("var u='/api/save?ssid='+encodeURIComponent(document.getElementById('wSsid').value)+'&pass='+encodeURIComponent(pw)+'&iGrid='+document.getElementById('iGrid').value+'&sGrid='+document.getElementById('sGrid').value+'&iLoad='+document.getElementById('iLoad').value+'&sLoad='+document.getElementById('sLoad').value+'&iPv='+document.getElementById('iPv').value+'&sPv='+document.getElementById('sPv').value+'&maxChg='+document.getElementById('maxChg').value+'&maxDis='+document.getElementById('maxDis').value+'&s1s='+(p1[0]||7)+'&s1e='+(p1[1]||16)+'&s1w='+document.getElementById('s1W').value+'&s2s='+(p2[0]||16)+'&s2e='+(p2[1]||7)+'&s2w='+document.getElementById('s2W').value;");
  client.print("var x=new XMLHttpRequest();x.onload=function(){alert('Da luu!');fetchData();};x.open('GET',u,true);x.send();}");
  client.print("setInterval(fetchData,2000);fetchData();</script></body></html>");
}

void handleRoot() {
  WiFiClient client = server.client();
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Connection: close");
  client.println();
  sendHtmlPart1(client);
  sendHtmlPart2(client);
  sendHtmlPart3(client);
  sendHtmlPart4(client);
  sendHtmlScript(client);
}

void handleStatus() {
  struct tm timeinfo;
  char timeStr[16] = "--:--:--";
  bool ntpOk = getLocalTime(&timeinfo, 5);
  if (ntpOk) strftime(timeStr, sizeof(timeStr), "%H:%M:%S", &timeinfo);

  float batW = batVoltage * batCurrent;
  int activeW = getActiveDischargeLimitWatts();
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();

  String safeCanMsg = canStatusText;
  safeCanMsg.replace("\"", "'");
  String safeScan = scanResultText;
  safeScan.replace("\"", "'");
  String safeSsid = cfg.wifi_ssid;
  safeSsid.replace("\"", "");

  String json = "{";
  json += "\"time\":\"" + String(timeStr) + "\",";
  json += "\"ip\":\"" + ipStr + "\",";
  json += "\"pvW\":" + String(invPvW, 1) + ",";
  json += "\"gridW\":" + String(invGridW, 1) + ",";
  json += "\"loadW\":" + String(invLoadW, 1) + ",";
  json += "\"soc\":" + String(batSoc, 1) + ",";
  json += "\"batV\":" + String(batVoltage, 2) + ",";
  json += "\"batA\":" + String(batCurrent, 2) + ",";
  json += "\"batW\":" + String(batW, 1) + ",";
  json += "\"invTemp\":" + String(invTemp, 1) + ",";
  json += "\"activeSchedW\":" + String(activeW) + ",";
  json += "\"rs485Ok\":" + String(rs485Ok ? "true" : "false") + ",";
  json += "\"canLinkOk\":" + String(canLinkOk ? "true" : "false") + ",";
  json += "\"canMsg\":\"" + safeCanMsg + "\",";
  json += "\"bmsOk\":" + String(bmsOk ? "true" : "false") + ",";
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

  json += "\"scanRes\":\"" + safeScan + "\",";

  json += "\"cfg\":{";
  json += "\"ssid\":\"" + safeSsid + "\",";
  json += "\"iGrid\":" + String(cfg.idx_grid) + ",\"sGrid\":" + String(cfg.scale_grid, 3) + ",";
  json += "\"iLoad\":" + String(cfg.idx_load) + ",\"sLoad\":" + String(cfg.scale_load, 3) + ",";
  json += "\"iPv\":" + String(cfg.idx_pv) + ",\"sPv\":" + String(cfg.scale_pv, 3) + ",";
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
  if (server.hasArg("ssid") && server.arg("ssid").length() > 0) {
    if (server.arg("ssid") != cfg.wifi_ssid) wifiChanged = true;
    cfg.wifi_ssid = server.arg("ssid");
  }
  if (server.hasArg("pass") && server.arg("pass").length() > 0) {
    if (server.arg("pass") != cfg.wifi_pass) wifiChanged = true;
    cfg.wifi_pass = server.arg("pass");
  }
  if (server.hasArg("iGrid")) cfg.idx_grid = server.arg("iGrid").toInt();
  if (server.hasArg("sGrid")) cfg.scale_grid = server.arg("sGrid").toFloat();
  if (server.hasArg("iLoad")) cfg.idx_load = server.arg("iLoad").toInt();
  if (server.hasArg("sLoad")) cfg.scale_load = server.arg("sLoad").toFloat();
  if (server.hasArg("iPv"))   cfg.idx_pv = server.arg("iPv").toInt();
  if (server.hasArg("sPv"))   cfg.scale_pv = server.arg("sPv").toFloat();
  if (server.hasArg("maxChg")) cfg.max_charge_a = server.arg("maxChg").toFloat();
  if (server.hasArg("maxDis")) cfg.max_discharge_a = server.arg("maxDis").toFloat();
  if (server.hasArg("s1s")) cfg.sch1_start = server.arg("s1s").toInt();
  if (server.hasArg("s1e")) cfg.sch1_end = server.arg("s1e").toInt();
  if (server.hasArg("s1w")) cfg.sch1_watts = server.arg("s1w").toInt();
  if (server.hasArg("s2s")) cfg.sch2_start = server.arg("s2s").toInt();
  if (server.hasArg("s2e")) cfg.sch2_end = server.arg("s2e").toInt();
  if (server.hasArg("s2w")) cfg.sch2_watts = server.arg("s2w").toInt();

  saveConfig();
  server.send(200, "text/plain", "SAVED");

  if (wifiChanged) {
    delay(300);
    setupWiFiSmart();
  }
}

void setup() {
  Serial.begin(115200);
  loadConfig();

  SerialInv.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);
  SerialBMS.begin(115200, SERIAL_8N1, BMS_RX, BMS_TX);
  setupCan();
  setupWiFiSmart();

  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  ArduinoOTA.setHostname("Senergy-4K-ESP32");
  ArduinoOTA.begin();

  server.on("/", handleRoot);
  server.on("/api/status", handleStatus);
  server.on("/api/scan", handleScan);
  server.on("/api/save", handleSave);
  server.begin();

  lastEnergyMs = millis();
}

void loop() {
  server.handleClient();
  ArduinoOTA.handle();
  parseJkBms();

  unsigned long now = millis();
  static unsigned long lastPoll = 0;
  if (now - lastPoll >= 1500) {
    lastPoll = now;
    pollSenergy();
    requestJkBms();
    sendPylonCanFrames();
  }

  static unsigned long lastWifiCheck = 0;
  if (now - lastWifiCheck >= 15000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.reconnect();
    }
  }

  if (now - lastEnergyMs >= 2000) {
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

    float batW = batVoltage * batCurrent;
    if (batW > 0) kwhChg += (batW / 1000.0f) * hours;
    else if (batW < 0) kwhDis += (-batW / 1000.0f) * hours;
  }
}
