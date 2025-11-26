#include <WiFi.h>
#include <esp_now.h>

#define SYNC_DURATION_MS  5000   // Sync phase (5 s)
#define DATA_INTERVAL_US  1000   // 1 kHz send interval

// === CHANGE THIS to your SLAVE's MAC ===
uint8_t SLAVE_MAC[] = {0x24, 0xDC, 0xC3, 0x95, 0x20, 0x3C};

typedef struct {
  uint8_t  type;          // 0 = SYNC, 1 = DATA
  uint32_t seq;
  uint64_t t_master_us;
  float    value;
} __attribute__((packed)) TxPacket;

TxPacket tx;

esp_timer_handle_t dataTimer;
volatile bool sendFlag = false;  // flag set by ISR

uint32_t seq = 0;
uint32_t start_ms = 0;
bool dataPhase = false;

// --- ISR: only sets flag, never sends inside ISR ---
void IRAM_ATTR onTick(void* arg) {
  sendFlag = true;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("MASTER starting…");

  // === ESP-NOW setup ===
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    while (true) delay(1000);
  }

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, SLAVE_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  // === Timer setup (1 kHz) ===
  const esp_timer_create_args_t timerArgs = {
    .callback = &onTick,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "dataTick"
  };
  esp_timer_create(&timerArgs, &dataTimer);

  start_ms = millis();
}

void loop() {
  uint32_t now_ms = millis();

  // ---------- 1. SYNC PHASE ----------
  if (!dataPhase && now_ms - start_ms < SYNC_DURATION_MS) {
    tx.type = 0;
    tx.seq = seq++;
    tx.t_master_us = esp_timer_get_time();
    tx.value = 0.0f;
    esp_now_send(SLAVE_MAC, (uint8_t*)&tx, sizeof(tx));
    delay(20);  // ~50 Hz SYNC rate
    return;
  }

  // ---------- 2. START DATA PHASE ----------
  if (!dataPhase && now_ms - start_ms >= SYNC_DURATION_MS) {
    dataPhase = true;
    esp_timer_start_periodic(dataTimer, DATA_INTERVAL_US);  // fire every 1 ms
    Serial.println("SYNC done → sending 1 kHz data (flag-controlled)");
    return;
  }

  // ---------- 3. DATA SEND HANDLER ----------
  if (dataPhase && sendFlag) {
    sendFlag = false;  // clear flag

    tx.type = 1;
    tx.seq = seq++;
    tx.t_master_us = esp_timer_get_time();
    tx.value = 0.5f + 0.5f * sinf(0.0001f * tx.t_master_us);
    esp_now_send(SLAVE_MAC, (uint8_t*)&tx, sizeof(tx));
    Serial.println(tx.t_master_us);
    
  }

  // Small delay keeps loop stable
  delayMicroseconds(100);
}
