#include <Wire.h>

#define ADS122C04_ADDR 0x40  // A0, A1 tied to GND

// Registers
#define REG0 0x00
#define REG1 0x01
#define REG2 0x02
#define REG3 0x03

// Commands
#define CMD_RESET 0x06
#define CMD_START 0x08
#define CMD_RDATA 0x10

// ESP32 onboard ADC
#define ESP_ADC_PIN 36  // ADC1_CH0 (VP)

// ---------- I2C helpers ----------
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x40 | ((reg & 0x03) << 2));  // write-register command
  Wire.write(value);
  Wire.endTransmission();
}

long readADS122C04() {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RDATA);
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, 3);
  if (Wire.available() < 3) return 0;

  long v = ((long)Wire.read() << 16) |
           ((long)Wire.read() << 8) |
           (long)Wire.read();
  if (v & 0x800000) v |= 0xFF000000;  // sign-extend 24→32
  return v;
}

// ---------- Setup ----------
void setup() {
  Serial.begin(921600);   // high baud rate to avoid blocking
  Wire.begin();
  Wire.setClock(400000);  // 400 kHz I²C
  delay(50);

  // Reset
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RESET);
  Wire.endTransmission();
  delay(5);

  // Configure: internal ref, continuous, 1000 SPS (REG1=0xC8)
  // Start with channel 1 (AIN0–AIN1)
  writeRegister(REG0, 0x0e);  // AIN0–AIN1, gain=128, PGA off
  writeRegister(REG1, 0xC8);  // 1000 SPS, continuous mode
  writeRegister(REG2, 0x10);  // internal 2.048 V ref
  writeRegister(REG3, 0x00);

  // Start conversions
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_START);
  Wire.endTransmission();

  analogReadResolution(12);
  pinMode(ESP_ADC_PIN, INPUT);

  Serial.println("micros,ads_ch1,ads_ch2,esp_adc");
}

// ---------- Main Loop ----------
void loop() {
  static unsigned long lastSample = 0;
  unsigned long now = micros();
  if (now - lastSample >= 1000) {  // ~1 kHz
    lastSample = now;

    // -------- Channel 1 : AIN0–AIN1 --------
    writeRegister(REG0, 0x0E);   // MUX = 0000 (AIN0–AIN1)
    Wire.beginTransmission(ADS122C04_ADDR);
    Wire.write(CMD_START);
    Wire.endTransmission();
    delayMicroseconds(400);      // wait one conversion period
    long ch1 = readADS122C04();

    // -------- Channel 2 : AIN2–AIN3 --------
    writeRegister(REG0, 0x6E);   // MUX = 0110 111 0 (AIN2–AIN3)
    Wire.beginTransmission(ADS122C04_ADDR);
    Wire.write(CMD_START);
    Wire.endTransmission();
    delayMicroseconds(400);
    long ch2 = readADS122C04();

    // -------- ESP32 ADC --------
    int esp_adc_raw = analogRead(ESP_ADC_PIN);

    // -------- Output --------
    Serial.print(now);
    Serial.print(",");
    Serial.print(ch1);
    Serial.print(",");
    Serial.print(ch2);
    Serial.print(",");
    Serial.println(esp_adc_raw);
  }
}
