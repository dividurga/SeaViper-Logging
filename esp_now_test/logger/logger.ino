#include <WiFi.h>
#include <esp_now.h>

typedef struct {
  uint32_t timestamp_us;
  float pwmDuty[4];
  float pwmFreq[4];
} __attribute__((packed)) TelemetryPacket;

TelemetryPacket rxPacket;

// Updated callback signature
void onDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  memcpy(&rxPacket, incomingData, sizeof(rxPacket));
  char macStr[18];
  snprintf(macStr, sizeof(macStr),
           "%02X:%02X:%02X:%02X:%02X:%02X",
           info->src_addr[0], info->src_addr[1], info->src_addr[2],
           info->src_addr[3], info->src_addr[4], info->src_addr[5]);

  Serial.printf("[%s] t=%lu µs | duty=[%.2f %.2f %.2f %.2f] | freq=[%.1f %.1f %.1f %.1f]\n",
                macStr,
                (unsigned long)rxPacket.timestamp_us,
                rxPacket.pwmDuty[0], rxPacket.pwmDuty[1], rxPacket.pwmDuty[2], rxPacket.pwmDuty[3],
                rxPacket.pwmFreq[0], rxPacket.pwmFreq[1], rxPacket.pwmFreq[2], rxPacket.pwmFreq[3]);
}

void setup() {
  Serial.begin(115200);
  Serial.println("SLAVE booting…");

  WiFi.mode(WIFI_STA);
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    ESP.restart();
  }

  // Register callback (new signature)
  esp_now_register_recv_cb(onDataRecv);
}

void loop() {
  delay(100);
}
