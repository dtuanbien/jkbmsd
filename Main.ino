#include <cmath>
#include <WebServer.h>

WebServer server(80);

static inline int minI(int a, int b) { return (a < b) ? a : b; }
static inline int maxI(int a, int b) { return (a > b) ? a : b; }
static inline int clampI(int v, int lo, int hi) { return maxI(lo, minI(hi, v)); }

static inline float minF(float a, float b) { return (a < b) ? a : b; }
static inline float maxF(float a, float b) { return (a > b) ? a : b; }
static inline float clampF(float v, float lo, float hi) { return maxF(lo, minF(hi, v)); }

void sendMainPageStream() {
  updateBatteryCapacityCalc();
  int activeDisW = getActiveDischargePowerW();

  struct tm ti;
  char clockBuf[16] = "--:--:--";
  if (getLocalTime(&ti, 10)) {
    snprintf(clockBuf, sizeof(clockBuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  }

  char probeHex[8];
  snprintf(probeHex, sizeof(probeHex), "0x%04X", st.probeRegBase);

  String cells = "";
  for (int i = 0; i < 8; i++) {
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";
  }

  String rawList = "";
  for (int i = 0; i < 16; i++) {
    rawList += "R" + String(i) + "=" + String(st.raw1300[i]);
    if (i < 15) rawList += " | ";
  }

  String rs485Line = "RS485 (" + String(st.activeRs485Baud) + "bps, ID=" + String(st.activeRs485Id) +
    ", GPIO 26/27): " + st.rs485Diag +
    " | Gửi: " + String(st.rs485TxCount) + " | OK: " + String(st.rs485OkCount);

  String canBadgeTxt = "CAN Pylon (" + String(CAN_BAUD_KBPS) + "kbps): " + st.canStateLabel +
    " | Mã: " + st.canLastErr +
    " | TX:" + String(st.canTxCount) + " | ERR:" + String(st.canErrCount) +
    " | TEC:" + String(st.canTxErrCnt) + " | REC:" + String(st.canRxErrCnt);

  String netInfo = st.staConnected
    ? ("Wi-Fi: " + st.wifiSsid + " (" + st.activeIp + ")")
    : ("AP dự phòng: " + String(AP_SSID) + " (192.168.4.1)");
  String bmsInfo = st.bmsConnected
    ? ("JK-BMS UART: MOS Sạc " + String(st.bmsMosChgOn ? "BẬT" : "TẮT") + " | Xả " + String(st.bmsMosDisOn ? "BẬT" : "TẮT"))
    : "JK-BMS UART: Chờ dữ liệu (GPIO 16/17)";

  String pvTopTxt = (st.pvW >= 1000.0f)
    ? (String(st.pvW / 1000.0f, 2) + " kW")
    : (String(st.pvW, 0) + " W");

  String gridLabel = (st.gridW < -5.0f) ? "LƯỚI · BÁN" : ((st.gridW > 5.0f) ? "LƯỚI · MUA" : "LƯỚI · 0W");
  String gridValTxt = String(std::fabs(st.gridW), 0) + " W";
  String loadValTxt = String(st.loadW, 0) + " W";

  String batStateShort = (st.batA > 0.1f)
    ? ("PIN · SẠC " + String(std::fabs(st.batW) / 1000.0f, 2) + " kW")
    : ((st.batA < -0.1f) ? ("PIN · XẢ " + String(std::fabs(st.batW) / 1000.0f, 2) + " kW") : "PIN · ĐỨNG YÊN");

  String batStatePill = (st.batA > 0.1f)
    ? ("Đang sạc +" + String(st.batA, 2) + "A")
    : ((st.batA < -0.1f) ? ("Đang xả " + String(st.batA, 2) + "A") : "Đứng yên 0.00A");

  int litBars = clampI((st.soc + 9) / 10, 0, 10);
  String batBars = "";
  for (int b = 0; b < 10; b++) {
    batBars += "<span class='bseg" + String(b < litBars ? " on" : "") + "'></span>";
  }

  float estSavedVnd = maxF(0.0f, (st.pvKwhToday + st.gridSellKwhToday) * st.kwhPriceVnd);
  float estGridVnd  = maxF(0.0f, st.gridBuyKwhToday * st.kwhPriceVnd);

  int pvFlow   = (st.pvW > 15.0f) ? 1 : 0;
  int gridFlow = (st.gridW < -15.0f) ? -1 : ((st.gridW > 15.0f) ? 1 : 0);
  int loadFlow = (st.loadW > 15.0f) ? 1 : 0;
  int batFlow  = (st.batA > 0.15f) ? 1 : ((st.batA < -0.15f) ? -1 : 0);

  String html;
  html.reserve(16500);

  html += "<!doctype html><html lang='vi'><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Senergy 4kW 3D & JK-BMS</title>";
  html += "<style>";
  html += "*{box-sizing:border-box}body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:#070c17;color:#f1f5f9;margin:0;padding:12px 12px 72px 12px;max-width:680px;margin-inline:auto}";
  html += ".top{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px;flex-wrap:wrap}";
  html += ".top-btns{display:flex;gap:8px;align-items:center}";
  html += ".ac-btn{padding:8px 12px;border-radius:10px;border:0;font-weight:700;font-size:12px;color:#fff;cursor:pointer;background:" + String(st.acChargeEnabled ? "#16a34a" : "#2563eb") + "}";
  html += ".inv-btn{padding:8px 11px;border-radius:10px;border:1px solid #33486e;font-weight:700;font-size:12px;color:#e2e8f0;background:#111c33;cursor:pointer}";
  html += ".clk{background:#111c33;border:1px solid #24365c;padding:6px 10px;border-radius:10px;font-size:12px;font-weight:700;color:#cbd5e1}";
  html += ".hero3d{position:relative;background:radial-gradient(circle at 50% 42%,#15284c 0%,#0b1426 62%,#070c17 100%);border:1px solid #1e3154;border-radius:18px;padding:10px 8px 14px 8px;margin-bottom:12px;overflow:hidden}";
  html += ".hz-top{text-align:center;margin-bottom:2px}";
  html += ".hz-num{font-size:28px;font-weight:900;letter-spacing:-0.5px;color:#fff;line-height:1.1}";
  html += ".hz-lbl{font-size:11px;font-weight:800;letter-spacing:1.2px;color:#fbbf24;margin-top:2px}";
  html += ".hero-mid{display:grid;grid-template-columns:84px 1fr 84px;align-items:center;gap:4px;margin-top:2px}";
  html += ".side-stat{text-align:center;z-index:2}";
  html += ".side-num{font-size:20px;font-weight:900;color:#fff;line-height:1.1}";
  html += ".side-sub{font-size:10px;font-weight:800;letter-spacing:.7px;color:#94a3b8;margin-top:3px}";
  html += ".iso-svg{width:100%;height:auto;display:block;filter:drop-shadow(0 12px 18px rgba(0,0,0,.45))}";
  html += ".bat-bot{text-align:center;margin-top:2px}";
  html += ".bat-pct{font-size:28px;font-weight:900;color:#fff;line-height:1.1}";
  html += ".bat-sub{font-size:11px;font-weight:800;letter-spacing:1px;color:#4ade80;margin-top:2px}";
  html += ".mini-tags{display:flex;justify-content:center;gap:6px;flex-wrap:wrap;margin-top:8px}";
  html += ".mtag{font-size:11px;font-weight:700;padding:3px 9px;border-radius:999px;background:#0d1b30;border:1px solid #23385e;color:#cbd5e1}";
  html += ".two-col{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}";
  html += ".card2{background:#111827;border:1px solid #222f47;border-radius:16px;padding:13px}";
  html += ".c2-head{font-size:13px;font-weight:700;color:#e2e8f0;display:flex;align-items:center;gap:6px}";
  html += ".dot-y{width:8px;height:8px;border-radius:50%;background:#f59e0b;display:inline-block}";
  html += ".dot-g{width:8px;height:8px;border-radius:50%;background:#22c55e;display:inline-block}";
  html += ".c2-big{font-size:28px;font-weight:900;color:#fff;margin:8px 0 6px 0;line-height:1.1}";
  html += ".c2-big small{font-size:13px;font-weight:600;color:#94a3b8}";
  html += ".bseg-row{display:grid;grid-template-columns:repeat(10,1fr);gap:3px;margin:10px 0 8px 0}";
  html += ".bseg{height:12px;border-radius:3px;background:#1e293b}";
  html += ".bseg.on{background:#10b981;box-shadow:0 0 6px rgba(16,185,129,.45)}";
  html += ".c2-foot{font-size:12px;font-weight:700;color:#cbd5e1}";
  html += ".en-panel{background:#111827;border:1px solid #222f47;border-radius:16px;padding:13px;margin-bottom:12px}";
  html += ".en-top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}";
  html += ".en-badge{background:#064e3b;color:#34d399;font-size:11px;font-weight:800;padding:4px 9px;border-radius:8px;margin-top:4px;display:inline-block}";
  html += ".en-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}";
  html += ".en-tile{background:#0b1220;border:1px solid #1e293b;border-radius:12px;padding:10px 8px}";
  html += ".en-t-lbl{font-size:11px;color:#94a3b8;font-weight:600}";
  html += ".en-t-val{font-size:19px;font-weight:900;color:#fff;margin-top:4px}";
  html += ".en-t-val small{font-size:11px;font-weight:600;color:#94a3b8}";
  html += ".money-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}";
  html += ".m-item{background:#0b1220;border:1px solid #1e293b;border-radius:11px;padding:8px;text-align:center}";
  html += ".m-item span{display:block;font-size:10px;color:#94a3b8;text-transform:uppercase}.m-item b{display:block;font-size:14px;margin-top:2px}";
  html += ".bms-card{background:#111827;border:1px solid #222f47;border-radius:16px;padding:13px;margin-bottom:12px}";
  html += ".cells{display:grid;grid-template-columns:repeat(4,1fr);gap:7px;margin-top:10px}";
  html += ".c{background:#0b1220;border:1px solid #1e293b;border-radius:10px;padding:7px 4px;text-align:center;font-size:11px;color:#cbd5e1}";
  html += ".c b{display:block;color:#38bdf8;font-size:14px;margin-top:2px}";
  html += ".box{background:#111827;border:1px solid #222f47;border-radius:14px;padding:12px;margin-bottom:12px}";
  html += ".lbl{font-size:13px;color:#94a3b8;font-weight:600}.sub{font-size:12px;color:#cbd5e1;margin-top:5px}";
  html += ".diag-box{background:#081426;border:1px solid #0284c7;border-radius:10px;padding:8px 10px;margin:7px 0;font-size:12px;color:#7dd3fc;font-weight:700;line-height:1.35}";
  html += ".can-pill{background:#081f18;border:1px solid #16a34a;border-radius:10px;padding:8px 10px;margin:7px 0;font-size:12px;color:#86efac;font-weight:700;line-height:1.35}";
  html += ".raw-box{background:#0b1220;border:1px dashed #33486e;border-radius:10px;padding:8px 10px;margin-top:7px;font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:11px;color:#cbd5e1;line-height:1.45;word-break:break-word}";
  html += ".row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;gap:8px;font-size:13px}";
  html += ".sec-title{display:block;color:#38bdf8;margin:11px 0 5px 0;font-weight:700;font-size:13px}";
  html += "input[type='number'],input[type='text']{width:104px;padding:6px 8px;border-radius:7px;border:1px solid #3b4d70;background:#0b1220;color:#fff;text-align:right}";
  html += "input[type='text']{text-align:left}input[type='checkbox']{width:18px;height:18px}";
  html += "a.btn,button.act{display:block;text-align:center;text-decoration:none;padding:10px 12px;border-radius:9px;border:0;background:#0284c7;color:#fff;font-weight:700;width:100%;margin-top:9px;cursor:pointer}";
  html += "a.sec{background:#334155}";
  html += ".bnav{position:fixed;left:0;right:0;bottom:0;background:#0c1322;border-top:1px solid #1e293b;display:grid;grid-template-columns:repeat(3,1fr);padding:7px 6px;z-index:20}";
  html += ".bnav a{text-align:center;text-decoration:none;color:#94a3b8;font-size:11px;font-weight:700}";
  html += ".bnav a.actv{color:#38bdf8}";
  html += "</style></head><body>";

  html += "<div class='top'><div class='top-btns'>"
          "<form method='POST' action='/toggle-ac' style='margin:0'><button class='ac-btn' type='submit'>" +
          String(st.acChargeEnabled ? "⚡ Đang Bật Sạc AC" : "⚡ Bật Sạc AC") + "</button></form>"
          "<form method='POST' action='/toggle-inv' style='margin:0'><button class='inv-btn' type='submit'>" +
          String(st.invertBatSign ? "↕ Đảo dòng: BẬT" : "↕ Đảo dòng: TẮT") + "</button></form>"
          "</div><div class='clk'>● " + String(clockBuf) + "</div></div>";

  html += "<div id='sec-3d' class='hero3d'>"
          "<div class='hz-top'><div class='hz-num'>" + pvTopTxt + "</div><div class='hz-lbl'>MẶT TRỜI</div></div>"
          "<div class='hero-mid'>"
          "<div class='side-stat'><div class='side-num'>" + gridValTxt + "</div><div class='side-sub'>" + gridLabel + "</div></div>";

  html += "<svg class='iso-svg' viewBox='0 0 360 225' xmlns='http://www.w3.org/2000/svg'>"
          "<defs>"
          "<linearGradient id='roofG' x1='0' y1='0' x2='1' y2='1'>"
          "<stop offset='0%' stop-color='#27467a'/><stop offset='100%' stop-color='#142547'/></linearGradient>"
          "<linearGradient id='wallL' x1='0' y1='0' x2='0' y2='1'>"
          "<stop offset='0%' stop-color='#253554'/><stop offset='100%' stop-color='#152036'/></linearGradient>"
          "<linearGradient id='wallR' x1='0' y1='0' x2='0' y2='1'>"
          "<stop offset='0%' stop-color='#1b2740'/><stop offset='100%' stop-color='#0f1729'/></linearGradient>"
          "<linearGradient id='panelG' x1='0' y1='0' x2='1' y2='1'>"
          "<stop offset='0%' stop-color='#2563eb'/><stop offset='100%' stop-color='#0ea5e9'/></linearGradient>"
          "</defs>"
          "<polygon points='180,52 332,126 180,200 28,126' fill='#0c182e' stroke='#264575' stroke-width='1.3'/>"
          "<line x1='104' y1='89' x2='256' y2='163' stroke='#1b3257' stroke-width='0.9'/>"
          "<line x1='256' y1='89' x2='104' y2='163' stroke='#1b3257' stroke-width='0.9'/>"
          "<line x1='142' y1='70' x2='294' y2='144' stroke='#1b3257' stroke-width='0.8'/>"
          "<line x1='66' y1='107' x2='218' y2='181' stroke='#1b3257' stroke-width='0.8'/>"
          "<line x1='54' y1='42' x2='54' y2='124' stroke='#94a3b8' stroke-width='3' stroke-linecap='round'/>"
          "<line x1='40' y1='56' x2='68' y2='56' stroke='#cbd5e1' stroke-width='2.4'/>"
          "<line x1='44' y1='70' x2='64' y2='70' stroke='#cbd5e1' stroke-width='2'/>"
          "<circle cx='54' cy='125' r='4' fill='#38bdf8'/>"
          "<polygon points='108,104 166,74 166,132 108,158' fill='url(#wallL)' stroke='#37517d' stroke-width='1'/>"
          "<polygon points='166,74 236,108 236,162 166,132' fill='url(#wallR)' stroke='#2d4369' stroke-width='1'/>"
          "<polygon points='96,102 166,46 184,56 114,112' fill='url(#roofG)' stroke='#60a5fa' stroke-width='1.1'/>"
          "<polygon points='166,46 248,96 236,108 166,74' fill='#1e335c' stroke='#3b82f6' stroke-width='1'/>"
          "<polygon points='122,120 142,110 142,126 122,136' fill='#0d172a' stroke='#475569' stroke-width='0.9'/>"
          "<polygon points='194,118 214,127 214,143 194,134' fill='#0d172a' stroke='#475569' stroke-width='0.9'/>"
          "<polygon points='112,96 164,56 176,63 124,103' fill='url(#panelG)' stroke='#93c5fd' stroke-width='1'/>"
          "<line x1='129' y1='83' x2='141' y2='90' stroke='#bfdbfe' stroke-width='0.8'/>"
          "<line x1='146' y1='70' x2='158' y2='77' stroke='#bfdbfe' stroke-width='0.8'/>"
          "<line x1='120' y1='88' x2='168' y2='59' stroke='#bfdbfe' stroke-width='0.7'/>"
          "<rect x='152' y='105' width='24' height='22' rx='4' fill='#0f172a' stroke='#22c55e' stroke-width='1.6'/>"
          "<circle cx='164' cy='116' r='4' fill='#4ade80'/>"
          "<polygon points='242,122 284,102 284,154 242,174' fill='#16243d' stroke='#22c55e' stroke-width='1.3'/>"
          "<polygon points='284,102 304,112 304,162 284,154' fill='#0e182b' stroke='#16a34a' stroke-width='1.2'/>"
          "<rect x='250' y='114' width='24' height='7' rx='2' fill='#070d1a' stroke='#34d399' stroke-width='0.9'/>"
          "<rect x='253' y='116' width='18' height='3' fill='#4ade80'/>"
          "<circle cx='294' cy='136' r='3.5' fill='#38bdf8'/>"
          "<path id='pPv' d='M 148,78 L 164,92 L 164,105' fill='none' stroke='#f59e0b' stroke-width='2.2' stroke-dasharray='4 4'/>"
          "<path id='pGrid' d='M 54,125 L 106,150 L 152,124' fill='none' stroke='#38bdf8' stroke-width='2.2' stroke-dasharray='4 4'/>"
          "<path id='pBat' d='M 176,124 L 222,146 L 242,138' fill='none' stroke='#22c55e' stroke-width='2.4' stroke-dasharray='4 4'/>"
          "<path id='pLoad' d='M 214,134 L 288,168' fill='none' stroke='#fb923c' stroke-width='2' stroke-dasharray='4 4'/>"
          "<circle r='3.6' fill='#fbbf24' opacity='" + String(pvFlow ? "1" : "0.15") + "'><animateMotion dur='1.6s' repeatCount='indefinite' keyPoints='" + String(pvFlow ? "0;1" : "0;0") + "' keyTimes='0;1'><mpath href='#pPv'/></animateMotion></circle>"
          "<circle r='3.6' fill='#38bdf8' opacity='" + String(gridFlow != 0 ? "1" : "0.15") + "'><animateMotion dur='1.8s' repeatCount='indefinite' keyPoints='" + String(gridFlow < 0 ? "1;0" : "0;1") + "' keyTimes='0;1'><mpath href='#pGrid'/></animateMotion></circle>"
          "<circle r='3.8' fill='#4ade80' opacity='" + String(batFlow != 0 ? "1" : "0.15") + "'><animateMotion dur='1.7s' repeatCount='indefinite' keyPoints='" + String(batFlow < 0 ? "1;0" : "0;1") + "' keyTimes='0;1'><mpath href='#pBat'/></animateMotion></circle>"
          "<circle r='3.4' fill='#fb923c' opacity='" + String(loadFlow ? "1" : "0.15") + "'><animateMotion dur='1.5s' repeatCount='indefinite' keyPoints='" + String(loadFlow ? "0;1" : "0;0") + "' keyTimes='0;1'><mpath href='#pLoad'/></animateMotion></circle>"
          "</svg>";

  html += "<div class='side-stat'><div class='side-num'>" + loadValTxt + "</div><div class='side-sub'>TẢI</div></div>"
          "</div>"
          "<div class='bat-bot'><div class='bat-pct'>" + String(st.soc) + "%</div><div class='bat-sub'>" + batStateShort + "</div></div>"
          "<div class='mini-tags'>"
          "<span class='mtag'>" + String(st.rs485Connected ? "RS485 OK" : "RS485 CHỜ") + "</span>"
          "<span class='mtag'>CAN " + String(CAN_BAUD_KBPS) + "K: " + String(st.canTxOk ? "OK" : "ERR") + "</span>"
          "<span class='mtag'>Inv: " + String(st.invTempC, 1) + "°C</span>"
          "<span class='mtag'>Xả lịch: " + String(activeDisW) + "W</span>"
          "</div></div>";

  html += "<div id='sec-stat' class='two-col'>"
          "<div class='card2'><div class='c2-head'><span class='dot-y'></span>Mặt trời hôm nay</div>"
          "<div class='c2-big'>" + String(st.pvKwhToday, 1) + " <small>kWh</small></div>"
          "<svg viewBox='0 0 140 36' style='width:100%;height:36px;display:block;margin:8px 0'>"
          "<polyline fill='none' stroke='#f59e0b' stroke-width='2.2' points='2,32 28,28 54,22 78,15 102,18 122,7 138,14'/>"
          "</svg>"
          "<div class='c2-foot'>Công suất: " + String(st.pvW, 0) + " W</div></div>"

          "<div class='card2'><div class='c2-head'><span class='dot-g'></span>Pin (8S 280Ah)</div>"
          "<div class='c2-big'>" + String(st.soc) + "<small>%</small></div>"
          "<div class='bseg-row'>" + batBars + "</div>"
          "<div class='c2-foot'>" + String(st.batV, 1) + " V · " + String(std::fabs(st.batA), 1) + " A " +
          String(st.batA > 0.1f ? "sạc" : (st.batA < -0.1f ? "xả" : "chờ")) + "</div></div></div>";

  html += "<div class='en-panel'><div class='en-top'><div>"
          "<div style='font-size:18px;font-weight:800;color:#fff'>Năng lượng hôm nay</div>"
          "<div class='en-badge'>" + String(st.remainCapWh / 1000.0f, 1) + " kWh còn · " + String(st.packTempC, 1) + "°C</div>"
          "</div><div style='text-align:right;font-size:12px;color:#94a3b8'><b>" + batStatePill + "</b><br>Lệch " + String(st.cellDeltaMv, 0) + " mV</div></div>"
          "<div class='en-grid'>"
          "<div class='en-tile'><div class='en-t-lbl'>☀ Mặt trời</div><div class='en-t-val'>" + String(st.pvKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>🔋 Sạc pin</div><div class='en-t-val'>" + String(st.batChgKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>🔋 Xả pin</div><div class='en-t-val'>" + String(st.batDisKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>⬇ Mua lưới</div><div class='en-t-val'>" + String(st.gridBuyKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>⬆ Bán lưới</div><div class='en-t-val'>" + String(st.gridSellKwhToday, 1) + " <small>kWh</small></div></div>"
          "<div class='en-tile'><div class='en-t-lbl'>🏠 Tải dùng</div><div class='en-t-val'>" + String(st.loadKwhToday, 1) + " <small>kWh</small></div></div>"
          "</div>"
          "<div class='money-grid'>"
          "<div class='m-item'><span>Ước tính tiết kiệm (PV+Bán)</span><b style='color:#4ade80'>" + String(estSavedVnd, 0) + " đ</b></div>"
          "<div class='m-item'><span>Ước tính mua lưới</span><b style='color:#f87171'>" + String(estGridVnd, 0) + " đ</b></div>"
          "</div></div>";

  html += "<div id='sec-info' class='bms-card'><div style='display:flex;justify-content:space-between;align-items:center'>"
          "<b>Chi tiết 8 Cell JK-BMS</b><span class='lbl'>" + String(st.bmsConnected ? "UART OK" : "Chờ UART") + "</span></div>"
          "<div class='cells'>" + cells + "</div></div>";

  html += "<div class='box'><div class='lbl'>Chẩn đoán RS485, CAN (" + String(CAN_BAUD_KBPS) + "kbps) & Thanh ghi (" + String(probeHex) + ")</div>"
          "<div class='diag-box'>" + rs485Line + "</div>"
          "<div class='can-pill'>" + canBadgeTxt + "</div>"
          "<div class='raw-box'><b>Raw " + String(probeHex) + " (R0..R15):</b><br>" + rawList + "</div>"
          "<div class='sub' style='margin-top:7px'>" + bmsInfo + "</div>"
          "<div class='sub'>" + netInfo + "</div>"
          "<a class='btn sec' href='/wifi'>Cài lại Wi-Fi nhà (khi đổi Wi-Fi)</a></div>";

  html += "<form class='box' action='/save' method='POST'><b>Thiết lập Sạc Senergy 4kW & 2 lịch xả</b>"
          "<div class='sub'>Công suất xả đang áp dụng theo giờ: <b>" + String(activeDisW) + " W</b></div>"
          "<span class='sec-title'>Áp sạc, Ah sạc & CS sạc hòa lưới</span>"
          "<div class='row'><span>Áp sạc (24.0 - 30.0 V)</span><input type='number' min='24.0' max='30.0' step='0.1' name='chg_v' value='" + String(st.chargeVoltV, 1) + "'></div>"
          "<div class='row'><span>Ah sạc (10 - 100 Ah)</span><input type='number' min='10' max='100' step='1' name='chg_ah' value='" + String(st.chargeAh) + "'></div>"
          "<div class='row'><span>CS sạc hòa lưới (0 - 4000 W)</span><input type='number' min='0' max='4000' step='50' name='grid_chg_w' value='" + String(st.gridChargeMaxW) + "'></div>";

  html += "<span class='sec-title'>Lịch xả 1 (Chế độ Xả)</span>"
          "<div class='row'><span>Bật lịch xả 1</span><input type='checkbox' name='d1_en' value='1' " + String(st.dis1Enabled ? "checked" : "") + "></div>"
          "<div class='row'><span>Giờ xả 1 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d1_s' value='" + String(st.dis1StartHour) + "' style='width:54px'> <input type='number' min='0' max='23' name='d1_e' value='" + String(st.dis1EndHour) + "' style='width:54px'></div></div>"
          "<div class='row'><span>Công suất xả 1 (W)</span><input type='number' min='0' max='4000' name='d1_w' value='" + String(st.dis1PowerW) + "'></div>";

  html += "<span class='sec-title'>Lịch xả 2 (Chế độ Xả)</span>"
          "<div class='row'><span>Bật lịch xả 2</span><input type='checkbox' name='d2_en' value='1' " + String(st.dis2Enabled ? "checked" : "") + "></div>"
          "<div class='row'><span>Giờ xả 2 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d2_s' value='" + String(st.dis2StartHour) + "' style='width:54px'> <input type='number' min='0' max='23' name='d2_e' value='" + String(st.dis2EndHour) + "' style='width:54px'></div></div>"
          "<div class='row'><span>Công suất xả 2 (W)</span><input type='number' min='0' max='4000' name='d2_w' value='" + String(st.dis2PowerW) + "'></div>";

  html += "<span class='sec-title'>Ngưỡng, giới hạn, đơn giá & Dò thanh ghi RS485</span>"
          "<div class='row'><span>Đơn giá điện (đ/kWh)</span><input type='number' min='500' max='10000' step='50' name='kwh_vnd' value='" + String(st.kwhPriceVnd, 0) + "'></div>"
          "<div class='row'><span>Vùng thanh ghi dò (Hex)</span><input type='text' name='probe_reg' value='" + String(probeHex) + "'></div>"
          "<div class='row'><span>CS đẩy lưới (W)</span><input type='number' min='0' max='4000' name='exp_w' value='" + String(st.gridExportLimitW) + "'></div>"
          "<div class='row'><span>CS xả tối đa (W)</span><input type='number' min='0' max='4000' name='dis_max_w' value='" + String(st.invDischargeMaxW) + "'></div>"
          "<div class='row'><span>Điện áp dừng xả (V)</span><input type='number' step='0.1' name='dis_cut_v' value='" + String(st.invDischargeCutV, 1) + "'></div>"
          "<div class='row'><span>Dòng sạc BMS (A)</span><input type='number' step='1' name='bms_ca' value='" + String(st.bmsMaxChargeA, 0) + "'></div>"
          "<div class='row'><span>Dòng xả BMS (A)</span><input type='number' step='1' name='bms_da' value='" + String(st.bmsMaxDischargeA, 0) + "'></div>"
          "<div class='row'><span>Đảo chiều dòng sạc/xả</span><input type='checkbox' name='inv_sign' value='1' " + String(st.invertBatSign ? "checked" : "") + "></div>"
          "<button class='act' type='submit'>Lưu & Gửi xuống thiết bị</button></form>";

  html += "<form class='box' method='POST' action='/update' enctype='multipart/form-data'><b>Cập nhật OTA (.bin) qua trình duyệt</b>"
          "<input type='file' name='update' accept='.bin' required style='width:100%;margin-top:6px'>"
          "<button class='act' type='submit'>Nạp OTA</button></form>"
          "<nav class='bnav'><a class='actv' href='#sec-3d'>🏠 Tổng quan</a><a href='#sec-stat'>📊 Thống kê</a><a href='#sec-info'>ℹ Thông tin</a></nav>"
          "<script>window.__otaPaused=false;(function(){var f=document.querySelector(\"form[action='/update']\");if(f){var inp=f.querySelector(\"input[type='file']\");if(inp)inp.addEventListener('change',function(){window.__otaPaused=true;});f.addEventListener('submit',function(){window.__otaPaused=true;});}})();setInterval(function(){if(window.__otaPaused)return;if(document.activeElement&&['INPUT','SELECT','TEXTAREA'].includes(document.activeElement.tagName))return;fetch('/',{cache:'no-store'}).then(function(r){return r.text();}).then(function(t){if(window.__otaPaused)return;var d=new DOMParser().parseFromString(t,'text/html');['.hero3d','.two-col','.en-panel','.bms-card'].forEach(function(s){var a=document.querySelector(s);var b=d.querySelector(s);if(a&&b)a.innerHTML=b.innerHTML;});var x1=document.querySelectorAll('.box')[0];var x2=d.querySelectorAll('.box')[0];if(x1&&x2)x1.innerHTML=x2.innerHTML;}).catch(function(){});},3000);</script>"
          "</body></html>";

  server.send(200, "text/html; charset=utf-8", html);
}
