#include <Arduino.h>

// Tách riêng node ESP32 #1: chỉ lo RS485 đọc biến tần Senergy 4kW
static const int SENERGY_TX_PIN = 26;
static const int SENERGY_RX_PIN = 27;
static const uint32_t SENERGY_BAUD = 9600;
static const uint8_t INVERTER_SLAVE_ID = 0x01;

// Chỉ đọc 1 chuỗi PV: ưu tiên 0x100A, dự phòng 0x1004
static const uint16_t PV_REG_PRIMARY = 0x100A;
static const uint16_t PV_REG_FALLBACK = 0x1004;

HardwareSerial SenergySerial(1);

uint16_t calcModbusCRC16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void pollSenergyRegister(uint8_t funcCode, uint16_t regAddr, uint16_t regCount) {
  uint8_t req[8];
  req[0] = INVERTER_SLAVE_ID;
  req[1] = funcCode;
  req[2] = (regAddr >> 8) & 0xFF;
  req[3] = regAddr & 0xFF;
  req[4] = (regCount >> 8) & 0xFF;
  req[5] = regCount & 0xFF;

  uint16_t crc = calcModbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = (crc >> 8) & 0xFF;

  // Xóa byte rác còn tồn trong buffer trước khi gửi
  while (SenergySerial.available() > 0) {
    SenergySerial.read();
  }

  Serial.printf("\n[ESP32 #1 TX] ID=%u Func=0x%02X Reg=0x%04X Count=%u | HEX: ",
                INVERTER_SLAVE_ID, funcCode, regAddr, regCount);
  for (int i = 0; i < 8; i++) {
    Serial.printf("%02X ", req[i]);
  }
  Serial.println();

  SenergySerial.write(req, 8);
  SenergySerial.flush();

  uint32_t tStart = millis();
  uint8_t resp[128];
  size_t respLen = 0;
  uint32_t lowSamples = 0;
  uint32_t highSamples = 0;

  while (millis() - tStart < 800) {
    if (digitalRead(SENERGY_RX_PIN) == HIGH) {
      highSamples++;
    } else {
      lowSamples++;
    }

    while (SenergySerial.available() > 0 && respLen < sizeof(resp)) {
      resp[respLen++] = (uint8_t)SenergySerial.read();
    }
    delay(1);
  }

  Serial.printf("[ESP32 #1 RX=%d] L=%lu / H=%lu | Bytes=%u",
                SENERGY_RX_PIN, (unsigned long)lowSamples, (unsigned long)highSamples,
                (unsigned int)respLen);

  if (respLen > 0) {
    Serial.print(" | HEX: ");
    for (size_t i = 0; i < respLen; i++) {
      Serial.printf("%02X ", resp[i]);
    }
    if (respLen >= 7 && resp[1] == funcCode && resp[2] >= 4) {
      uint16_t val0 = ((uint16_t)resp[3] << 8) | resp[4];
      uint16_t val1 = ((uint16_t)resp[5] << 8) | resp[6];
      Serial.printf(" | Word0=%u (0x%04X), Word1=%u (0x%04X)", val0, val0, val1, val1);
    }
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(SENERGY_RX_PIN, INPUT_PULLUP);
  int pullupIdle = digitalRead(SENERGY_RX_PIN);

  SenergySerial.begin(SENERGY_BAUD, SERIAL_8N1, SENERGY_RX_PIN, SENERGY_TX_PIN);
  pinMode(SENERGY_RX_PIN, INPUT_PULLUP);

  Serial.println("=== NODE ESP32 #1: SENERGY 4KW RS485 ONLY (9600 8N1) ===");
  Serial.printf("TX=%d, RX=%d | Muc RX sau INPUT_PULLUP: %d\n",
                SENERGY_TX_PIN, SENERGY_RX_PIN, pullupIdle);
}

void loop() {
  static uint8_t phase = 0;

  if (phase == 0) {
    pollSenergyRegister(0x04, PV_REG_PRIMARY, 2);
  } else if (phase == 1) {
    pollSenergyRegister(0x04, PV_REG_FALLBACK, 2);
  } else {
    pollSenergyRegister(0x03, PV_REG_PRIMARY, 2);
  }

  phase = (phase + 1) % 3;
  delay(2500);
}
