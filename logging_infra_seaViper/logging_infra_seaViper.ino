#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <SPI.h>
#include <SD.h>

// ================== USER CONFIG ==================
#define SD_CS_PIN   5        // <-- change if your SD CS is different
#define SDA_PIN     21       // default ESP32 SDA
#define SCL_PIN     22       // default ESP32 SCL
// =================================================

// ---------------- ADS122C04 ----------------------
#define ADS122C04_ADDR 0x40  // A0=A1=GND
#define REG0 0x00
#define REG1 0x01
#define REG2 0x02
#define REG3 0x03
// Commands
#define CMD_RESET   0x06
#define CMD_START   0x08
#define CMD_RDATA   0x10

// ADC setup: AIN0-AIN1, GAIN=4, PGA enabled, Internal Ref ON
// Data rate: DR=101 -> 600 SPS (0xA0), continuous mode
static const float Vref_V = 2.048f;
static const int   PGA_GAIN = 4;

// -------------- ESP-NOW PACKET -------------------
typedef struct {
  uint32_t timestamp_us;  // sender's esp_timer_get_time()
  uint16_t actuator_id;   // which actuator (param)
  uint16_t pwm_freq;      // current PWM freq (Hz)
} __attribute__((packed)) TelemetryPacket;

// Latest telemetry (updated in recv callback)
volatile TelemetryPacket g_lastPkt = {0, 0, 0};
// Track when we received it locally (for staleness check)
volatile uint32_t g_lastPkt_local_us = 0;

// -------------- LOG RECORD & BUFFER --------------
typedef struct {
  uint32_t log_time_us;     // our (logger) microsecond time at sample
  int32_t  adc_raw;         // 24-bit sign-extended raw
  float    adc_mV;          // computed millivolts
  uint32_t pwm_time_us;     // sender's timestamp from last ESP-NOW packet
  uint16_t actuator_id;
  uint16_t pwm_freq;
} LogRow;

#define LOG_BUF_CAP 512      // batch to SD for speed
LogRow g_logBuf[LOG_BUF_CAP];
volatile size_t g_logCount = 0;

// SD
File g_logFile;
uint32_t g_lastFlush_ms = 0;

// -------------- 500 Hz TIMER ---------------------
esp_timer_handle_t g_sampleTimer;
volatile bool g_sampleDue = false;   // set in ISR, serviced in loop()

void IRAM_ATTR sampleTimerISR(void* arg) {
  g_sampleDue = true;
}

// ---------------- I2C/ADS HELPERS ----------------
static inline void ads_writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x40 | ((reg & 0x03) << 2)); // WREG: 0100 rrxx
  Wire.write(value);
  Wire.endTransmission();
}

static inline uint8_t ads_readRegister(uint8_t reg) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x20 | ((reg & 0x03) << 2)); // RREG: 0010 rrxx
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

static inline int32_t ads_readDataRaw() {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RDATA);
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, (uint8_t)3);
  if (Wire.available() < 3) return 0;

  int32_t v = ((int32_t)Wire.read() << 16) |
              ((int32_t)Wire.read() << 8)  |
               (int32_t)Wire.read();

  // sign-extend 24-bit
  if (v & 0x800000) v |= 0xFF000000;
  return v;
}

static inline float raw_to_mV(int32_t raw) {
  // raw ∈ [-8388608, +8388607]
  float volts = ( (float)raw / 8388607.0f ) * (Vref_V / (float)PGA_GAIN);
  return volts * 1000.0f;
}

// ----------------- ESP-NOW RX --------------------
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
  if (len < (int)sizeof(TelemetryPacket)) return;

  TelemetryPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));

  // store latest atomically (interrupt context already)
  g_lastPkt = pkt;
  g_lastPkt_local_us = (uint32_t)esp_timer_get_time();
}

// ----------------- SD HELPERS --------------------
bool sd_init_open() {
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("[SD] init failed");
    return false;
  }
  // Create a new file with a simple rolling index
  String fname = "/log.csv";
  int idx = 0;
  while (SD.exists(fname)) {
    fname = "/log" + String(++idx) + ".csv";
    if (idx > 99) break;
  }
  g_logFile = SD.open(fname, FILE_WRITE);
  if (!g_logFile) {
    Serial.println("[SD] open failed");
    return false;
  }

  // CSV header
  g_logFile.println("log_time_us,adc_raw,adc_mV,pwm_time_us,actuator_id,pwm_freq");
  g_logFile.flush();
  Serial.print("[SD] logging to "); Serial.println(fname);
  g_lastFlush_ms = millis();
  return true;
}

void sd_flush_if_needed(bool force=false) {
  if (force || (g_logCount >= LOG_BUF_CAP) || (millis() - g_lastFlush_ms >= 1000)) {
    // write current batch
    for (size_t i = 0; i < g_logCount; ++i) {
      const LogRow& r = g_logBuf[i];
      g_logFile.print(r.log_time_us); g_logFile.print(',');
      g_logFile.print(r.adc_raw);     g_logFile.print(',');
      g_logFile.print(r.adc_mV, 4);   g_logFile.print(',');
      g_logFile.print(r.pwm_time_us); g_logFile.print(',');
      g_logFile.print(r.actuator_id); g_logFile.print(',');
      g_logFile.println(r.pwm_freq);
    }
    g_logFile.flush();
    g_logCount = 0;
    g_lastFlush_ms = millis();
  }
}

// ==================== SETUP ======================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nLogger start");

  // --- I2C / ADS122C04 ---
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(50);

  // Reset ADC
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RESET);
  Wire.endTransmission();
  delay(50);

  // CONFIG:
  // REG0: MUX AIN0-AIN1 (0000), PGA=4 (010), PGA enabled (bypass=0) => 0b0001 0001 = 0x11
  ads_writeRegister(REG0, 0x11);

  // REG1: DR=101 (600 SPS), continuous (MODE=0), rest 0 => 0b1010 1000 = 0xA8
  ads_writeRegister(REG1, 0xA8);

  // REG2: internal 2.048V reference ON => 0b0010 0000 = 0x20
  ads_writeRegister(REG2, 0x00);

  // REG3: defaults (no IDAC routing) => 0x00
  ads_writeRegister(REG3, 0x00);

  // Start continuous conversions
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_START);
  Wire.endTransmission();

  Serial.println("[ADC] ADS122C04 configured (AIN0-1, G=4, DR=600SPS)");

  // --- SD ---
  if (!sd_init_open()) {
    Serial.println("[FATAL] SD not available");
    // continue anyway to test ESP-NOW + ADC without logging
  }

  // --- ESP-NOW RX ---
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP-NOW] init failed");
  } else {
    Serial.println("[ESP-NOW] init ok");
    esp_now_register_recv_cb(onEspNowRecv);
  }

  // --- 500 Hz sample timer (2 ms) ---
  const esp_timer_create_args_t targs = {
    .callback = &sampleTimerISR,
    .arg = nullptr,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "sample500Hz"
  };
  esp_timer_create(&targs, &g_sampleTimer);
  esp_timer_start_periodic(g_sampleTimer, 2000); // 2000 us => 500 Hz
  Serial.println("[Timer] 500 Hz sampling started");
}

// ===================== LOOP ======================
void loop() {
  // Service a pending 2ms sample tick (do work outside ISR)
  if (g_sampleDue) {
    g_sampleDue = false;

    // Take local time first (master clock for rows)
    uint32_t t_us = (uint32_t)esp_timer_get_time();

    // Read latest ADC data (returns most recent conversion sample)
    int32_t raw = ads_readDataRaw();
    float   mV  = raw_to_mV(raw);

    // Snapshot latest PWM telemetry
    TelemetryPacket pkt;
    pkt.timestamp_us = g_lastPkt.timestamp_us;
    pkt.actuator_id  = g_lastPkt.actuator_id;
    pkt.pwm_freq     = g_lastPkt.pwm_freq;

    // Append to ring buffer
    if (g_logCount < LOG_BUF_CAP) {
      LogRow& r = g_logBuf[g_logCount++];
      r.log_time_us = t_us;
      r.adc_raw     = raw;
      r.adc_mV      = mV;
      r.pwm_time_us = pkt.timestamp_us;  // PWM = master time line
      r.actuator_id = pkt.actuator_id;
      r.pwm_freq    = pkt.pwm_freq;
    }

    // Periodic/batched flush
    sd_flush_if_needed(false);
  }

  // (Optional) other tasks here...

  // Safety: small yield
  delay(0);
}

// ==================== CLEANUP (optional) ====================
void endLogging() {
  sd_flush_if_needed(true);
  if (g_logFile) g_logFile.close();
}
