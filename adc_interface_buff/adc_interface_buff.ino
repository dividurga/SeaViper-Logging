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

// Sampling settings
#define SAMPLE_RATE_HZ 1000
#define BUFFER_SIZE 1000   // 1 second of samples at 1 kHz

// Data buffers
unsigned long timeBuffer[BUFFER_SIZE];
long dataBuffer[BUFFER_SIZE];
unsigned int bufferIndex = 0;

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x40 | ((reg & 0x03) << 2));
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(0x20 | ((reg & 0x03) << 2));
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, 1);
  return Wire.available() ? Wire.read() : 0;
}

long readDataRaw() {
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RDATA);
  Wire.endTransmission(false);
  Wire.requestFrom(ADS122C04_ADDR, 3);
  if (Wire.available() < 3) return 0;

  long value = ((long)Wire.read() << 16) |
               ((long)Wire.read() << 8)  |
               (long)Wire.read();

  if (value & 0x800000) value |= 0xFF000000;  // sign-extend
  return value;
}

void setup() {
  Serial.begin(230400);
  Wire.begin();
  delay(100);

  // Reset and configure
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RESET);
  Wire.endTransmission();
  delay(50);

  writeRegister(REG0, 0x0E); // AIN0-AIN1, PGA=128
  writeRegister(REG1, 0xA8); // 600 SPS (adjust if needed)
  writeRegister(REG2, 0x00);
  writeRegister(REG3, 0x00);

  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_START);
  Wire.endTransmission();

  Serial.println("ADS122C04 initialized. Sampling at 1 kHz...");
}

void loop() {
  static unsigned long lastSampleMicros = 0;
  unsigned long now = micros();

  // Run at 1 kHz
  if (now - lastSampleMicros >= 1000) {
    lastSampleMicros += 1000;  // maintain precise interval
    long raw = readDataRaw();

    // Store timestamp and sample
    timeBuffer[bufferIndex] = now;
    dataBuffer[bufferIndex] = raw;
    bufferIndex++;

    if (bufferIndex >= BUFFER_SIZE) {
      // Dump buffer to Serial once per second
      for (int i = 0; i < BUFFER_SIZE; i++) {
        Serial.print(timeBuffer[i]);
        Serial.print(",");
        Serial.println(dataBuffer[i]);
      }
      Serial.println("--- END OF 1s BUFFER ---");
      bufferIndex = 0;
    }
  }
}
