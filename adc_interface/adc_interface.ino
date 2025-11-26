#include <Wire.h>

#define ADS122C04_ADDR 0x40  // base I2C address (as A0, A1 are wired low)

#define REG0 0x00
#define REG1 0x01
#define REG2 0x02
#define REG3 0x03

// Commands
#define CMD_RESET   0x06
#define CMD_START   0x08
#define CMD_RDATA   0x10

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

long readDataRaw() {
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

  // Reset device
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_RESET);
  Wire.endTransmission();
  delay(50);

  // Configure registers
  writeRegister(REG0, 0x0e);  // AIN0-AIN1, PGA=128, enable PGA, 00001110 = 0x0e
  // change this for a different sapling freq
  //writeRegister(REG1, 0xC8);  // 1100 1000 trying highest 1000ksps for now, cts
  writeRegister(REG1, 0xA8); //1010 1000 600 sps, cts
  writeRegister(REG2, 0x00);  // internal ref on
  writeRegister(REG3, 0x00);  // default

  // Start conversions
  Wire.beginTransmission(ADS122C04_ADDR);
  Wire.write(CMD_START);
  Wire.endTransmission();

  Serial.println("ADS122C04 initialized. Reading...");
}

void loop() {
  static unsigned long lastRead = 0;
  if (micros() - lastRead >= 1000) {  
    lastRead = micros();

    long raw = readDataRaw();
    Serial.print(micros());
    Serial.print(",");
    Serial.println(raw);
  
  }
}
