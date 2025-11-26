#include <WiFi.h>
#include <esp_now.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// ===== Slave MAC =====
uint8_t SLAVE_MAC[] = {0x24, 0xDC, 0xC3, 0x95, 0x20, 0x3C};

// ===== Telemetry struct =====
typedef struct {
  uint32_t timestamp_us;
  float pwmDuty[4];
  float pwmFreq[4];
} __attribute__((packed)) TelemetryPacket;

TelemetryPacket txPacket;
esp_timer_handle_t telemetryTimer;

// ===== Globals =====
volatile int   globalfreq = 20;
volatile float phi_1 = 0.3, phi_2 = 0.7;
volatile float dr_1  = 0.5, dr_2  = 0.6;

// ===== Send callback (IDF 5.5) =====
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) {
    const uint8_t *mac = tx_info->des_addr;   // <-- field renamed in IDF 5.5
    Serial.printf("ESP-NOW send failed to %02X:%02X:%02X:%02X:%02X:%02X\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  }
}

// ===== 1 kHz telemetry ISR =====
void IRAM_ATTR sendTelemetryISR(void *arg) {
  txPacket.timestamp_us = esp_timer_get_time();
  for (int i = 0; i < 4; i++) {
    txPacket.pwmFreq[i] = globalfreq + (float)random(-2, 3);
    txPacket.pwmDuty[i] = 0.4 + 0.1 * (float)random(-2, 3);
  }
  esp_now_send(SLAVE_MAC, (uint8_t *)&txPacket, sizeof(txPacket));
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("Firebeetle-Master");
  Serial.println("MASTER booting…");

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    ESP.restart();
  }

  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, SLAVE_MAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK)
    Serial.println("Failed to add peer!");

  const esp_timer_create_args_t timer_args = {
      .callback = &sendTelemetryISR,
      .arg = nullptr,
      .dispatch_method = ESP_TIMER_TASK,
      .name = "telemetry_timer"};
  esp_timer_create(&timer_args, &telemetryTimer);
  esp_timer_start_periodic(telemetryTimer, 1000); // 1 kHz

  randomSeed(esp_timer_get_time());
}

void loop() {
  if (SerialBT.available()) {
    int cmd = SerialBT.read();
    if (cmd == 11) globalfreq += 2;
    else if (cmd == 12) globalfreq -= 2;
    else if (cmd == 13) phi_1 += 0.02;
    else if (cmd == 14) phi_1 -= 0.02;
    else if (cmd == 15) phi_2 += 0.02;
    else if (cmd == 16) phi_2 -= 0.02;
    else if (cmd == 17) dr_1 += 0.02;
    else if (cmd == 18) dr_1 -= 0.02;
    else if (cmd == 19) dr_2 += 0.02;
    else if (cmd == 20) dr_2 -= 0.02;

    SerialBT.printf("CMD=%d | FREQ=%d | phi1=%.2f | phi2=%.2f | dr1=%.2f | dr2=%.2f\n",
                    cmd, globalfreq, phi_1, phi_2, dr_1, dr_2);
  }

  delay(3); // mimic blocking
}
