#include <Wire.h>

#define ADS122C04_ADDR 0x40  // base I2C address (A0, A1 wired low)

// Registers
#define REG0 0x00
#define REG1 0x01
#define REG2 0x02
#define REG3 0x03

// Commands
#define CMD_RESET   0x06
#define CMD_START   0x08
#define CMD_RDATA   0x10

// ESP32 onboard ADC pin
#define ESP_ADC_PIN 36 
#define ESP_ADC_PIN_GND 35 
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x40 | ((reg & 0x03) << 2));  // write-register command: 0100 rrxx
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x20 | ((reg & 0x03) << 2));  // read-register command: 0010 rrxx
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, 1);
  return Wire.available() ? Wire.read() : 0;
}

long readADS122C04() {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RDATA);  // request data
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, 3);
  if (Wire.available() < 3) return 0;

  long value = ((long)Wire.read() << 16) |
               ((long)Wire.read() << 8)  |
               (long)Wire.read();

  // Sign-extend 24-bit to 32-bit
  if (value & 0x800000) value |= 0xFF000000;
  return value;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();  // SDA, SCL default for ESP32
  delay(100);

  // Reset ADS122C04
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RESET);
  Wire.endTransmission();
  delay(50);

  // Configure ADS122C04 registers
  writeRegister(REG0, 0x0E);  // AIN0-AIN1, PGA=128, enable PGA
  writeRegister(REG1, 0xC8);  // 1100 1000, 1000 sps = C8
  writeRegister(REG2, 0x00);  // internal reference
  writeRegister(REG3, 0x00);  // default

  // Start conversions
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_START);
  Wire.endTransmission();

  // Configure ESP32 ADC pin
  analogReadResolution(12);  // 0–4095
  pinMode(ESP_ADC_PIN, INPUT);

  Serial.println("ADS122C04 + ESP32 ADC logging started.");
  Serial.println("micros,ADS122C04_raw,ESP32_ADC");
}

void loop() {
  static unsigned long lastRead = 0;
  if (micros() - lastRead >= 1000) {  // ~1 kHz logging
    lastRead = micros();

    long ads_raw = readADS122C04();
    int esp_adc_raw = analogRead(ESP_ADC_PIN);
    esp_adc_raw = esp_adc_raw - analogRead(ESP_ADC_PIN_GND);

    Serial.print(lastRead);
    Serial.print(",");
    Serial.print(ads_raw);
    Serial.print(",");
    Serial.println(esp_adc_raw);
  }
}
