// ============================================================================
// ESP32 CAN SNIFFER (TWAI LISTEN-ONLY) - CORE 3.1.1
// ============================================================================
#include <Arduino.h>
#include "driver/twai.h"

#define CAN_TX_PIN GPIO_NUM_25
#define CAN_RX_PIN GPIO_NUM_33

static const twai_timing_config_t TIMINGS[] = {
  TWAI_TIMING_CONFIG_500KBITS(),
  TWAI_TIMING_CONFIG_250KBITS()
};
static const char* TIMING_NAMES[] = {
  "500 kbps",
  "250 kbps"
};
static const size_t NUM_TIMINGS = sizeof(TIMINGS) / sizeof(TIMINGS[0]);

static size_t gTimingIdx = 0;
static unsigned long gLastSwitchMs = 0;
static uint32_t gFrameCount = 0;

static bool startCanSniffer(size_t idx) {
  twai_stop();
  twai_driver_uninstall();

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
  g_config.rx_queue_len = 64;

  twai_timing_config_t t_config = TIMINGS[idx];
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.printf("[CAN] Loi cai driver TWAI (%s)\n", TIMING_NAMES[idx]);
    return false;
  }
  if (twai_start() != ESP_OK) {
    Serial.printf("[CAN] Loi khoi dong TWAI (%s)\n", TIMING_NAMES[idx]);
    return false;
  }

  gFrameCount = 0;
  gLastSwitchMs = millis();
  Serial.printf("\n[CAN] Dang nghe o toc do %s (RX=%d, TX=%d)...\n",
                TIMING_NAMES[idx], (int)CAN_RX_PIN, (int)CAN_TX_PIN);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("Khoi tao ESP32 CAN Sniffer (Listen-Only)...");
  startCanSniffer(gTimingIdx);
}

void loop() {
  twai_message_t msg;
  esp_err_t res = twai_receive(&msg, pdMS_TO_TICKS(100));
  if (res == ESP_OK) {
    gFrameCount++;
    gLastSwitchMs = millis(); // Giu nguyen toc do neu dang co frame hop le

    Serial.printf("[#%lu] ID: 0x%03X (%s%s) DLC:%d | Data:",
                  (unsigned long)gFrameCount,
                  (unsigned int)msg.identifier,
                  msg.extd ? "EXT" : "STD",
                  msg.rtr ? " RTR" : "",
                  msg.data_length_code);

    for (int i = 0; i < msg.data_length_code && i < 8; i++) {
      Serial.printf(" %02X", msg.data[i]);
    }
    Serial.println();
  }

  // Neu sau 8 giay khong co frame nao o toc do hien tai thi chuyen sang toc do ke tiep
  if (gFrameCount == 0 && (millis() - gLastSwitchMs >= 8000)) {
    gTimingIdx = (gTimingIdx + 1) % NUM_TIMINGS;
    startCanSniffer(gTimingIdx);
  }
}
