#include <WiFi.h>
#include <esp_now.h>

#define SYNC_HISTORY 20
#define ADC_PIN 34

typedef struct {
  uint8_t type;          // 0=SYNC, 1=DATA
  uint32_t seq;
  uint64_t t_master_us;
  float value;
} __attribute__((packed)) RxPacket;

bool haveZero = false, syncDone = false;
uint64_t t0_master = 0, t0_local = 0;
uint8_t syncCount = 0;
uint64_t syncMaster[SYNC_HISTORY], syncLocal[SYNC_HISTORY];
double a_drift = 1.0, b_offset = 0.0;

esp_timer_handle_t adcTimer;

// --- 1 kHz ADC sampling using shared clock ---
void IRAM_ATTR adcISR(void *arg) {
  if (!syncDone) return;
  uint64_t t_local = esp_timer_get_time();
  double t_global = (t_local - b_offset) / a_drift;
  Serial.printf("[ADC] t_global=%.0f µs  val(sim)=%.3f\n",
                t_global, 0.5 + 0.5 * sin(0.0001 * t_local));
}

// --- receive callback ---
void onDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
  if (len != sizeof(RxPacket)) return;
  RxPacket pkt;
  memcpy(&pkt, data, len);
  uint64_t t_local = esp_timer_get_time();

  if (pkt.type == 0) {
    // ---- SYNC ----
    if (!haveZero) {
      t0_master = pkt.t_master_us;
      t0_local = t_local;
      haveZero = true;
    }
    if (syncCount < SYNC_HISTORY) {
      syncMaster[syncCount] = pkt.t_master_us - t0_master;
      syncLocal [syncCount] = t_local        - t0_local;
      syncCount++;
    } else {
      // linear fit: t_local ≈ a*t_master + b
      double sumx=0,sumy=0,sumxx=0,sumxy=0;
      for (int i=0;i<SYNC_HISTORY;i++){
        double x=syncMaster[i], y=syncLocal[i];
        sumx+=x; sumy+=y; sumxx+=x*x; sumxy+=x*y;
      }
      double n=SYNC_HISTORY;
      a_drift  = (n*sumxy - sumx*sumy)/(n*sumxx - sumx*sumx);
      b_offset = (sumy - a_drift*sumx)/n;
      syncDone = true; syncCount = 0;
      Serial.printf("[SYNC DONE] a=%.9f  b=%.0f µs\n", a_drift, b_offset);

      // start ADC timer after sync
      const esp_timer_create_args_t adcArgs = {
        .callback = &adcISR,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "adcTimer"
      };
      esp_timer_create(&adcArgs, &adcTimer);
      esp_timer_start_periodic(adcTimer, 1000);
      Serial.println("[ADC] 1 kHz sampling started");
    }
    return;
  }

  if (!syncDone) return;

  double t_global = (t_local - b_offset) / a_drift;
  Serial.printf("[DATA] seq=%lu  t_global=%.0f µs  val=%.3f\n",
                (unsigned long)pkt.seq, t_global, pkt.value);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("SLAVE starting…");

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    while (true) delay(1000);
  }

  esp_now_register_recv_cb(onDataRecv);
  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);

  Serial.println("Waiting for SYNC packets…");
}

void loop() {
  delay(100);
}
