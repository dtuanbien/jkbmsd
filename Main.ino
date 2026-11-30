void sendMainPageStream() {
  updateBatteryCapacityCalc();
  int activeDisW = getActiveDischargePowerW();

  struct tm ti;
  char clockBuf[16] = "--:--:--";
  if (getLocalTime(&ti, 10)) {
    snprintf(clockBuf, sizeof(clockBuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  }

  String cells = "";
  for (int i = 0; i < 8; i++) {
    cells += "<div class='c'>C" + String(i + 1) + "<b>" + String(st.cellV[i], 3) + "V</b></div>";
  }

  String centerBadgeTxt = st.rs485Connected
    ? "RS485 ONLINE"
    : (st.canTxOk ? ("CAN " + String(CAN_BAUD_KBPS) + "K") : "CAN LỖI");
  String centerBadgeBg = st.rs485Connected
    ? "#16a34a"
    : (st.canTxOk ? "#0284c7" : "#dc2626");

  String netInfo = st.staConnected
    ? ("Wi-Fi: " + st.wifiSsid + " (" + st.activeIp + ")")
    : ("AP dự phòng: " + String(AP_SSID) + " (192.168.4.1)");
  String bmsInfo = st.bmsConnected
    ? ("JK-BMS UART: MOS Sạc " + String(st.bmsMosChgOn ? "BẬT" : "TẮT") + " | Xả " + String(st.bmsMosDisOn ? "BẬT" : "TẮT"))
    : "JK-BMS UART: Chờ dữ liệu (GPIO 16/17)";
  String canInfo = "CAN Pylon (" + String(CAN_BAUD_KBPS) + "kbps): " + st.canStateLabel +
    " | Mã lỗi: " + st.canLastErr +
    " | TX:" + String(st.canTxCount) + " | ERR:" + String(st.canErrCount) +
    " | TEC:" + String(st.canTxErrCnt) + " | REC:" + String(st.canRxErrCnt);
  String rs485Info = st.rs485Connected
    ? ("RS485: Kết nối (OK:" + String(st.rs485OkCount) + ") | " + st.rs485Diag)
    : ("RS485: Đang rút / Chờ phản hồi (" + st.rs485Diag + ")");

  String batStateTxt = (st.batA > 0.1f)
    ? ("Đang sạc +" + String(st.batA, 2) + "A")
    : ((st.batA < -0.1f) ? ("Đang xả " + String(st.batA, 2) + "A") : "Đứng yên 0.00A");

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");

  server.sendContent(F(
    "<!doctype html><html lang='vi'><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Senergy 4kW & JK-BMS</title>"
    "<style>*{box-sizing:border-box}body{font-family:sans-serif;background:#070d1a;color:#f1f5f9;margin:0;padding:12px}"
    ".top{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:12px}"
  ));

  server.sendContent(
    ".ac-btn{padding:9px 14px;border-radius:10px;border:0;font-weight:700;font-size:13px;color:#fff;cursor:pointer;background:" +
    String(st.acChargeEnabled ? "#16a34a" : "#2563eb") + "}"
    ".clk{background:#111c33;border:1px solid #24365c;padding:7px 11px;border-radius:10px;font-size:12px;font-weight:700;color:#cbd5e1}"
    ".dash{display:grid;grid-template-columns:1fr 1.15fr 1fr;gap:8px;margin-bottom:10px}"
    ".col{display:flex;flex-direction:column;gap:8px}"
    ".mcard{background:#0f192e;border:1.5px solid #24365c;border-radius:12px;padding:9px;text-align:center}"
  );

  server.sendContent(
    ".r-red{border-color:#ef4444}.r-grn{border-color:#22c55e}.r-amb{border-color:#f59e0b}.r-blu{border-color:#3b82f6}"
    ".v-lg{font-size:16px;font-weight:800;line-height:1.2}.v-md{font-size:13px;font-weight:700;color:#e2e8f0;margin-top:2px}"
    ".v-sm{font-size:10px;color:#94a3b8;margin-top:2px;text-transform:uppercase;letter-spacing:.3px}"
    ".inv-box{background:#0f192e;border:1.5px solid #22c55e;border-radius:14px;padding:12px 8px;text-align:center;height:100%;display:flex;flex-direction:column;justify-content:center;align-items:center}"
    ".inv-badge{background:" + centerBadgeBg +
    ";color:#fff;font-size:11px;font-weight:800;padding:4px 10px;border-radius:999px;margin:6px 0}"
  );

  server.sendContent(F(
    ".bat-panel{background:#0f192e;border:1.5px solid #22c55e;border-radius:14px;padding:12px;margin-bottom:10px}"
    ".bat-top{display:grid;grid-template-columns:1fr 1fr;gap:10px}"
    ".b-cyan{color:#38bdf8;font-size:18px;font-weight:800}.b-grn{color:#4ade80;font-size:18px;font-weight:800}.b-amb{color:#fbbf24;font-size:15px;font-weight:700}"
    ".bms-card{background:#0f192e;border:1px solid #24365c;border-radius:14px;padding:12px;margin-bottom:10px}"
    ".bms-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}"
    ".ring-wrap{display:flex;justify-content:center;margin:6px 0}"
  ));

  server.sendContent(F(
    ".ring{width:96px;height:96px;border-radius:50%;display:flex;flex-direction:column;align-items:center;justify-content:center;background:#070d1a;position:relative}"
    ".ring-inner{width:76px;height:76px;border-radius:50%;background:#0f192e;display:flex;flex-direction:column;align-items:center;justify-content:center}"
    ".pill{display:inline-block;background:#064e3b;color:#6ee7b7;font-size:11px;font-weight:700;padding:3px 10px;border-radius:999px;margin-top:4px}"
    ".cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}"
    ".c{background:#070d1a;border:1px solid #1e2d4a;border-radius:8px;padding:6px;text-align:center;font-size:11px}"
    ".c b{display:block;color:#38bdf8;font-size:13px;margin-top:2px}"
  ));

  server.sendContent(F(
    ".box{background:#0f192e;border:1px solid #24365c;border-radius:12px;padding:11px;margin-bottom:10px}"
    ".lbl{font-size:12px;color:#94a3b8}.sub{font-size:12px;color:#cbd5e1;margin-top:3px}"
    ".can-box{background:#081426;border:1px solid #0284c7;border-radius:10px;padding:8px 10px;margin:6px 0;font-size:12px;color:#7dd3fc;font-weight:700}"
    ".row{display:flex;justify-content:space-between;align-items:center;margin:7px 0;gap:8px}"
    ".sec-title{display:block;color:#38bdf8;margin:10px 0 4px 0;font-weight:700}"
    "input[type='number']{width:96px;padding:6px;border-radius:6px;border:1px solid #3b4d70;background:#070d1a;color:#fff}"
    "input[type='range']{flex:1;accent-color:#38bdf8}"
    "input[type='checkbox']{width:18px;height:18px}"
    "a.btn,button.act{display:block;text-align:center;text-decoration:none;padding:9px 12px;border-radius:8px;border:0;background:#0284c7;color:#fff;font-weight:700;width:100%;margin-top:8px;cursor:pointer}"
    "a.sec{background:#334155}</style></head><body>"
  ));

  server.sendContent(
    "<div class='top'>"
    "<form method='POST' action='/toggle-ac' style='margin:0'><button class='ac-btn' type='submit'>" +
    String(st.acChargeEnabled ? "⚡ Đang Bật Sạc AC" : "⚡ Bật Sạc AC") + "</button></form>"
    "<div class='clk'>● " + String(clockBuf) + "</div></div>"
  );

  server.sendContent(
    "<div class='dash'><div class='col'>"
    "<div class='mcard r-red'><div class='v-lg'>" + String(st.gridV, 0) + " V</div><div class='v-sm'>Điện áp lưới</div></div>"
    "<div class='mcard r-red'><div class='v-md'>" + String(st.gridW, 0) + " W</div><div class='v-sm'>" + String(st.gridA, 1) + " A</div></div>"
    "<div class='mcard r-red'><div class='v-md'>" + String(st.gridHz, 2) + " Hz</div><div class='v-sm'>Tần số lưới</div></div>"
    "<div class='mcard r-red'><div class='v-md'>" + String(st.gridBuyKwhToday, 2) + " kWh</div><div class='v-sm'>Mua lưới hôm nay</div></div>"
    "</div>"
  );

  server.sendContent(
    "<div class='col'>"
    "<div class='mcard r-grn'><div class='v-lg'>" + String(st.pvW, 0) + " W</div><div class='v-sm'>Công suất PV</div></div>"
    "<div class='inv-box'><div class='v-sm' style='color:#4ade80;font-weight:800'>SENERGY 4KW</div><div class='inv-badge'>" +
    centerBadgeTxt + "</div><div class='v-md'>" + String(st.invTempC, 1) + " °C</div></div>"
    "<div class='mcard r-grn'><div class='v-lg'>" + String(st.batW, 0) + " W</div><div class='v-sm'>Công suất pin</div></div>"
    "</div>"
  );

  server.sendContent(
    "<div class='col'>"
    "<div class='mcard r-blu'><div class='v-sm'>Công suất UPS</div><div class='v-lg'>" + String(st.backupLoadW, 0) + " W</div></div>"
    "<div class='mcard r-amb'><div class='v-lg'>" + String(st.loadW, 0) + " W</div><div class='v-sm'>Công suất sử dụng</div><div class='v-md'>" + String(st.loadA, 1) + " A</div></div>"
    "<div class='mcard r-amb'><div class='v-lg'>" + String(st.loadKwhToday, 2) + " kWh</div><div class='v-sm'>Tiêu thụ hôm nay</div></div>"
    "</div></div>"
  );

  server.sendContent(
    "<div class='bat-panel'><div class='bat-top'>"
    "<div><div class='b-cyan'>" + String(st.batV, 2) + " V</div><div class='v-sm'>Điện áp</div>"
    "<div class='b-grn' style='margin-top:6px'>" + String(st.batA, 2) + " A</div><div class='v-sm'>Dòng điện (" + batStateTxt + ")</div>"
    "<div class='sub' style='margin-top:8px'><b>" + String(st.totalCapWh / 1000.0f, 1) + " kWh · " + String(st.batNominalAh, 0) + " Ah</b><div class='v-sm'>Tổng dung lượng</div></div></div>"
    "<div><div class='b-grn'>" + String(st.soc) + " %</div><div class='v-sm'>Dung lượng</div>"
    "<div class='b-amb' style='margin-top:6px'>" + String(st.packTempC, 1) + " °C</div><div class='v-sm'>Nhiệt độ</div>"
    "<div class='sub' style='margin-top:8px'><b>" + String(st.remainCapWh / 1000.0f, 1) + " kWh · " + String(st.remainCapAh, 0) + " Ah</b><div class='v-sm'>Còn lại / Dự kiến</div></div></div>"
    "</div></div>"
  );

  int socDeg = clampI(st.soc, 0, 100) * 360 / 100;
  server.sendContent(
    "<div class='bms-card'><div class='bms-head'><b>BMS PIN LƯU TRỮ (8S 280Ah)</b><span class='lbl'>" +
    String(st.bmsConnected ? "1 khối" : "Chờ UART") + "</span></div>"
    "<div class='lbl' style='text-align:center'>JK-BMS</div>"
    "<div class='ring-wrap'><div class='ring' style='background:conic-gradient(#22c55e " + String(socDeg) +
    "deg,#1e293b 0deg)'><div class='ring-inner'><b style='font-size:17px'>" + String(st.soc) + "%</b><span class='v-sm'>SOC</span></div></div></div>"
    "<div style='text-align:center'><span class='pill'>" + batStateTxt + "</span><div class='sub'>Lệch cell " +
    String(st.cellDeltaMv, 0) + " mV | Ngưỡng cắt sạc: " + String(st.bmsPackOvpV, 2) + "V</div></div>"
    "<div class='cells'>" + cells + "</div></div>"
  );

  server.sendContent(
    "<div class='box'><div class='lbl'>Trạng thái CAN, RS485, BMS & Mạng</div>"
    "<div class='can-box'>" + canInfo + "</div>"
    "<div class='sub'>" + rs485Info + "</div>"
    "<div class='sub'>" + bmsInfo + "</div>"
    "<div class='sub'>" + netInfo + "</div>"
    "<a class='btn sec' href='/wifi'>Cài lại Wi-Fi nhà (khi đổi Wi-Fi)</a></div>"
  );

  server.sendContent(
    "<form class='box' action='/save' method='POST'><b>Thiết lập Sạc Senergy 4kW & 2 lịch xả</b>"
    "<div class='sub'>Công suất xả đang áp dụng theo giờ: <b>" + String(activeDisW) + " W</b></div>"
    "<span class='sec-title'>Chỉnh Áp sạc, Ah sạc & CS sạc hòa lưới</span>"
    "<div class='row'><span>Áp sạc (V)</span><b id='chgV_txt'>" + String(st.chargeVoltV, 1) + " V</b></div>"
    "<div class='row'><input id='chgV_rng' type='range' min='24.0' max='30.0' step='0.1' name='chg_v' value='" +
    String(st.chargeVoltV, 1) + "' oninput='document.getElementById(\"chgV_txt\").innerText=parseFloat(this.value).toFixed(1)+\" V\"'></div>"
  );

  server.sendContent(
    "<div class='row'><span>Ah sạc (10 - 100 Ah)</span><b id='chgAh_txt'>" + String(st.chargeAh) + " Ah</b></div>"
    "<div class='row'><input id='chgAh_rng' type='range' min='10' max='100' step='1' name='chg_ah' value='" +
    String(st.chargeAh) + "' oninput='document.getElementById(\"chgAh_txt\").innerText=this.value+\" Ah\"'></div>"
    "<div class='row'><span>CS sạc hòa lưới (0 - 4000W)</span><b id='gridChgW_txt'>" + String(st.gridChargeMaxW) + " W</b></div>"
    "<div class='row'><input id='gridChgW_rng' type='range' min='0' max='4000' step='50' name='grid_chg_w' value='" +
    String(st.gridChargeMaxW) + "' oninput='document.getElementById(\"gridChgW_txt\").innerText=this.value+\" W\"'></div>"
  );

  server.sendContent(
    "<span class='sec-title'>Lịch xả 1 (Chế độ Xả)</span>"
    "<div class='row'><span>Bật lịch xả 1</span><input type='checkbox' name='d1_en' value='1' " +
    String(st.dis1Enabled ? "checked" : "") + "></div>"
    "<div class='row'><span>Giờ xả 1 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d1_s' value='" +
    String(st.dis1StartHour) + "' style='width:52px'> <input type='number' min='0' max='23' name='d1_e' value='" +
    String(st.dis1EndHour) + "' style='width:52px'></div></div>"
    "<div class='row'><span>Công suất xả 1 (W)</span><input type='number' min='0' max='4000' name='d1_w' value='" +
    String(st.dis1PowerW) + "'></div>"
  );

  server.sendContent(
    "<span class='sec-title'>Lịch xả 2 (Chế độ Xả)</span>"
    "<div class='row'><span>Bật lịch xả 2</span><input type='checkbox' name='d2_en' value='1' " +
    String(st.dis2Enabled ? "checked" : "") + "></div>"
    "<div class='row'><span>Giờ xả 2 (từ - đến h)</span><div><input type='number' min='0' max='23' name='d2_s' value='" +
    String(st.dis2StartHour) + "' style='width:52px'> <input type='number' min='0' max='23' name='d2_e' value='" +
    String(st.dis2EndHour) + "' style='width:52px'></div></div>"
    "<div class='row'><span>Công suất xả 2 (W)</span><input type='number' min='0' max='4000' name='d2_w' value='" +
    String(st.dis2PowerW) + "'></div>"
  );

  server.sendContent(
    "<span class='sec-title'>Ngưỡng & giới hạn chung</span>"
    "<div class='row'><span>CS đẩy lưới (W)</span><input type='number' min='0' max='4000' name='exp_w' value='" +
    String(st.gridExportLimitW) + "'></div>"
    "<div class='row'><span>CS xả tối đa (W)</span><input type='number' min='0' max='4000' name='dis_max_w' value='" +
    String(st.invDischargeMaxW) + "'></div>"
    "<div class='row'><span>Điện áp dừng xả (V)</span><input type='number' step='0.1' name='dis_cut_v' value='" +
    String(st.invDischargeCutV, 1) + "'></div>"
    "<div class='row'><span>Dòng sạc BMS (A)</span><input type='number' step='1' name='bms_ca' value='" +
    String(st.bmsMaxChargeA, 0) + "'></div>"
    "<div class='row'><span>Dòng xả BMS (A)</span><input type='number' step='1' name='bms_da' value='" +
    String(st.bmsMaxDischargeA, 0) + "'></div>"
    "<div class='row'><span>Đảo chiều dòng sạc/xả</span><input type='checkbox' name='inv_sign' value='1' " +
    String(st.invertBatSign ? "checked" : "") + "></div>"
    "<button class='act' type='submit'>Lưu & Gửi xuống thiết bị</button></form>"
  );

  server.sendContent(F(
    "<form class='box' method='POST' action='/update' enctype='multipart/form-data'><b>Cập nhật OTA (.bin) qua trình duyệt</b>"
    "<input type='file' name='update' accept='.bin' required style='width:100%;margin-top:6px'>"
    "<button class='act' type='submit'>Nạp OTA</button></form>"
    "<script>setInterval(function(){if(document.activeElement&&['INPUT','SELECT','TEXTAREA'].includes(document.activeElement.tagName))return;fetch('/').then(function(r){return r.text();}).then(function(t){var d=new DOMParser().parseFromString(t,'text/html');var cur=document.querySelector('.dash');var nxt=d.querySelector('.dash');if(cur&&nxt)cur.innerHTML=nxt.innerHTML;var b1=document.querySelector('.bat-panel');var b2=d.querySelector('.bat-panel');if(b1&&b2)b1.innerHTML=b2.innerHTML;var m1=document.querySelector('.bms-card');var m2=d.querySelector('.bms-card');if(m1&&m2)m1.innerHTML=m2.innerHTML;var box1=document.querySelectorAll('.box')[0];var box2=d.querySelectorAll('.box')[0];if(box1&&box2)box1.innerHTML=box2.innerHTML;}).catch(function(){});},6000);</script>"
    "</body></html>"
  ));

  server.sendContent("");
}
