// ==========================================
// 6. MODBUS RTU CHO SENERGY 4KW (BẮT MỌI MỨC MẠCH & RX)
// ==========================================
uint16_t modbusCRC(const uint8_t* p, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

String formatHexShort(const uint8_t* p, size_t len, size_t maxShow = 48) {
  String s = "";
  size_t n = (len < maxShow) ? len : maxShow;
  for (size_t i = 0; i < n; i++) {
    char hb[4];
    snprintf(hb, sizeof(hb), "%02X", p[i]);
    s += hb;
    if (i + 1 < n) s += " ";
  }
  if (len > maxShow) s += " ...";
  return s;
}

void initRs485Uart(uint32_t baud) {
  st.activeRs485Baud = baud;
  Serial485.end();
  pinMode(RS485_RX_PIN, INPUT);
  pinMode(RS485_TX_PIN, OUTPUT);
  delay(10);
  Serial485.setRxBufferSize(512);
  Serial485.begin(baud, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  while (Serial485.available()) Serial485.read();
}

void setRs485Baud(uint32_t baud) {
  if (st.activeRs485Baud == baud) return;
  initRs485Uart(baud);
}

void sendRawProbeFrame() {
  initRs485Uart(RS485_BAUD);
  int p0 = digitalRead(RS485_RX_PIN);

  uint8_t frame[8] = {0x01, 0x04, 0x13, 0x00, 0x00, 0x02, 0x75, 0x4F};
  Serial485.write(frame, 8);
  Serial485.flush();

  uint8_t resp[128];
  size_t idx = 0;
  int lowCount = 0;
  int highCount = 0;
  unsigned long t0 = millis();
  while (idx < sizeof(resp) && (millis() - t0) < 400) {
    int lv = digitalRead(RS485_RX_PIN);
    if (lv == 0) lowCount++; else highCount++;
    while (Serial485.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial485.read();
      t0 = millis();
    }
    yield();
  }

  int p1 = digitalRead(RS485_RX_PIN);
  st.lastRxBytes = (int)idx;

  if (idx == 0) {
    st.rawProbeHex = String(RS485_BAUD) + "bps TX:[01 04 13 00 00 02 75 4F] -> RX: 0B | G27:" +
                     String(p0) + "->" + String(p1) + " (L:" + String(lowCount) + "/H:" + String(highCount) + ")";
  } else {
    st.rawProbeHex = "RX(" + String(idx) + "B @ " + String(RS485_BAUD) + "bps): [" +
                     formatHexShort(resp, idx, 48) + "]";
  }
}

bool readRegsOnceFc(uint8_t id, uint8_t fc, uint16_t reg, uint16_t count, uint16_t* out) {
  for (int retry = 0; retry < 2; retry++) {
    while (Serial485.available()) Serial485.read();
    st.rs485TxCount++;

    uint8_t frame[8] = {
      id, fc,
      (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
      (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
      0, 0
    };
    uint16_t crc = modbusCRC(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = crc >> 8;

    Serial485.write(frame, 8);
    Serial485.flush();

    size_t need = 5 + count * 2;
    if (need > 160) need = 160;
    uint8_t resp[160];
    size_t idx = 0;
    unsigned long t0 = millis();
    while (idx < sizeof(resp) && (millis() - t0) < 400) {
      while (Serial485.available() && idx < sizeof(resp)) {
        resp[idx++] = (uint8_t)Serial485.read();
        t0 = millis();
      }
      if (idx >= need && (millis() - t0) >= 12) break;
      yield();
    }

    st.lastRxBytes = (int)idx;
    if (idx == 0) {
      if (retry == 0) {
        delay(15);
        continue;
      }
      return false;
    }

    st.rawProbeHex = "RX(" + String(idx) + "B @ " + String(st.activeRs485Baud) + "bps): [" +
                     formatHexShort(resp, idx, 48) + "]";

#if RS485_LOOPBACK_TEST
    st.rs485Diag = "LOOPBACK RX(" + String(idx) + "B): [" + formatHexShort(resp, idx, 24) + "]";
    return false;
#endif

    size_t startOff = 0;
    for (size_t off = 0; off < 6 && (off + 5) <= idx; off++) {
      if (resp[off] == id && (resp[off + 1] == fc || resp[off + 1] == (fc | 0x80))) {
        startOff = off;
        break;
      }
    }
    const uint8_t* p = resp + startOff;
    size_t pLen = idx - startOff;

    if (pLen >= 5 && p[0] >= 1 && p[0] <= 247 && (p[1] & 0x80) != 0 && p[2] <= 0x10) {
      uint16_t exCrc = ((uint16_t)p[4] << 8) | p[3];
      bool crcOk = (modbusCRC(p, 3) == exCrc);
      st.rs485Diag = "EX ID:" + String(p[0]) + " FC:0x" + String(p[1], HEX) +
                     " Err:" + String(p[2]) + (crcOk ? "" : " (CRC?)") +
                     " [" + formatHexShort(p, pLen) + "]";
      return false;
    }

    if (pLen < need) {
      st.rs485Diag = "Khung ngắn (" + String(pLen) + "/" + String(need) + "B) ID:" + String(id) +
                     " FC:" + String(fc) + " [" + formatHexShort(p, pLen) + "]";
      if (retry == 0) {
        delay(15);
        continue;
      }
      return false;
    }

    if (p[0] != id || p[1] != fc) {
      st.rs485Diag = "Lệch header ID:" + String(p[0]) + " FC:" + String(p[1]) +
                     " [" + formatHexShort(p, pLen) + "]";
      return false;
    }

    uint16_t rCrc = ((uint16_t)p[need - 1] << 8) | p[need - 2];
    if (modbusCRC(p, need - 2) != rCrc) {
      st.rs485Diag = "Sai CRC (ID:" + String(id) + " FC:" + String(fc) + " B:" + String(pLen) +
                     ") [" + formatHexShort(p, pLen) + "]";
      if (retry == 0) {
        delay(15);
        continue;
      }
      return false;
    }

    for (uint16_t i = 0; i < count; i++) {
      out[i] = ((uint16_t)p[3 + i * 2] << 8) | p[4 + i * 2];
    }
    return true;
  }
  return false;
}

bool readRegsOnce(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  if (readRegsOnceFc(id, st.activeRs485Fc, reg, count, out)) return true;
  uint8_t altFc = (st.activeRs485Fc == 0x04) ? 0x03 : 0x04;
  if (readRegsOnceFc(id, altFc, reg, count, out)) {
    st.activeRs485Fc = altFc;
    return true;
  }
  return false;
}

bool readRegs(uint8_t id, uint16_t reg, uint16_t count, uint16_t* out) {
  return readRegsOnce(id, reg, count, out);
}

void scanRegisterRange(uint16_t startReg, int totalRegs) {
  sendRawProbeFrame();
  totalRegs = clampI(totalRegs, 8, 64);
  const int chunk = 4;
  uint16_t buf[4] = {0};
  String hits = "";
  int hitCount = 0;

  for (int offset = 0; offset < totalRegs; offset += chunk) {
    server.handleClient();
    int n = minI(chunk, totalRegs - offset);
    uint16_t addr = (uint16_t)(startReg + offset);
    if (readRegsOnce(st.activeRs485Id, addr, (uint16_t)n, buf)) {
      for (int i = 0; i < n; i++) {
        uint16_t v = buf[i];
        if (v != 0 && v != 0xFFFF) {
          char item[36];
          snprintf(item, sizeof(item), "0x%04X=%u(%d)", (uint16_t)(addr + i), v, (int16_t)v);
          if (hitCount > 0) hits += " | ";
          hits += item;
          hitCount++;
          if (hitCount >= 24) break;
        }
      }
    }
    if (hitCount >= 24) break;
  }

  char hdr[32];
  snprintf(hdr, sizeof(hdr), "0x%04X..+%d: ", startReg, totalRegs);
  st.scanHits = (hitCount > 0) ? (String(hdr) + hits) : (String(hdr) + "Không có thanh ghi khác 0/FFFF");
}

bool stepScanSenergyRs485(uint16_t* out) {
  const uint8_t  ids[]   = {1, 2, 3, 4, 247};
  const uint16_t bases[] = {0x1300, 0x1000, 0x0100, 0x0000, 0x0200, 0x3000, 0x3100, 0x4000};
  const int nId   = 5;
  const int nBase = 8;
  const int totalCombos = nId * nBase;

  setRs485Baud(RS485_BAUD);
  for (int attempt = 0; attempt < 3; attempt++) {
    server.handleClient();
    int idx = rs485ScanStep % totalCombos;
    rs485ScanStep = (rs485ScanStep + 1) % totalCombos;

    uint8_t  id   = ids[idx / nBase];
    uint16_t base = bases[idx % nBase];

    uint16_t part[6] = {0};
    if (readRegsOnceFc(id, 0x04, base, 6, part)) {
      st.activeRs485Fc   = 0x04;
      st.activeRs485Id   = id;
      st.activeRs485Base = base;
      memcpy(out, part, sizeof(part));
      return true;
    }
    if (readRegsOnceFc(id, 0x03, base, 6, part)) {
      st.activeRs485Fc   = 0x03;
      st.activeRs485Id   = id;
      st.activeRs485Base = base;
      memcpy(out, part, sizeof(part));
      return true;
    }
  }
  return false;
}

bool writeSingleReg(uint8_t id, uint16_t reg, uint16_t val) {
  uint8_t targetId = (st.rs485Connected) ? st.activeRs485Id : id;
  for (int attempt = 0; attempt < 2; attempt++) {
    while (Serial485.available()) Serial485.read();
    uint8_t frame[8] = {
      targetId, 0x06,
      (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
      (uint8_t)(val >> 8), (uint8_t)(val & 0xFF),
      0, 0
    };
    uint16_t crc = modbusCRC(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = crc >> 8;

    Serial485.write(frame, 8);
    Serial485.flush();

    uint8_t resp[8];
    size_t idx = 0;
    unsigned long t0 = millis();
    while (idx < 8 && (millis() - t0) < 140) {
      if (Serial485.available()) resp[idx++] = Serial485.read();
    }
    if (idx == 8 && resp[0] == targetId && resp[1] == 0x06) {
      uint16_t rCrc = ((uint16_t)resp[7] << 8) | resp[6];
      if (modbusCRC(resp, 6) == rCrc) return true;
    }
    delay(10);
  }
  return false;
}
