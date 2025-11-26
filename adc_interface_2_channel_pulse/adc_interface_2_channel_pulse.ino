#include <Wire.h>

#define ADS122C04_ADDR 0x40

// Registers
#define REG0 0x00
#define REG1 0x01
#define REG2 0x02
#define REG3 0x03

// Commands
#define CMD_RESET   0x06
#define CMD_START   0x08
#define CMD_RDATA   0x10

// ESP32 ADC pins
#define ESP_ADC_PIN 36
#define ESP_ADC_PIN_GND 35

// ------------------------------
// Shared helpers (but bus passed in)
// ------------------------------
void writeRegister(TwoWire &bus, uint8_t reg, uint8_t value) {
  bus.beginTransmission(ADS122C04_ADDR);
  bus.write(0x40 | ((reg & 0x03) << 2));
  bus.write(value);
  bus.endTransmission();
}

long readADS122C04(TwoWire &bus) {
  bus.beginTransmission(ADS122C04_ADDR);
  bus.write(CMD_RDATA);
  bus.endTransmission(false);

  bus.requestFrom(ADS122C04_ADDR, 3);
  if (bus.available() < 3) return 0;

  long value = ((long)bus.read() << 16) |
               ((long)bus.read() << 8)  |
               (long)bus.read();

  if (value & 0x800000) value |= 0xFF000000;
  return value;
}

void configADC(TwoWire &bus) {
  // Reset
  bus.beginTransmission(ADS122C04_ADDR);
  bus.write(CMD_RESET);
  bus.endTransmission();
  delay(50);

  writeRegister(bus, REG0, 0x0E);
  writeRegister(bus, REG1, 0xC8);
  writeRegister(bus, REG2, 0x00);
  writeRegister(bus, REG3, 0x00);

  bus.beginTransmission(ADS122C04_ADDR);
  bus.write(CMD_START);
  bus.endTransmission();
}

// ------------------------------
// Setup
// ------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  
  int SDA1 = 23;   
  int SCL1 = 19;   

  // First ADC on default I2C bus
  Wire.begin();  
  configADC(Wire);

  // Second ADC on Wire1
  Wire1.begin(SDA1, SCL1, 400000);  
  configADC(Wire1);

  analogReadResolution(12);
  pinMode(ESP_ADC_PIN, INPUT);

  Serial.println("micros,ADS1_raw,ADS2_raw,ESP32_ADC");
}

// ------------------------------
// Loop
// ------------------------------
void loop() {
  static unsigned long last = 0;
  unsigned long now = micros();

  if (now - last >= 1000) {  // ~1 kHz
    last = now;

    long ads1 = readADS122C04(Wire);
    long ads2 = readADS122C04(Wire1);

    int esp_adc_raw = analogRead(ESP_ADC_PIN) - analogRead(ESP_ADC_PIN_GND);

    Serial.print(now);
    Serial.print(",");
    Serial.print(ads1);
    Serial.print(",");
    Serial.print(ads2);
    Serial.print(",");
    Serial.println(esp_adc_raw);
  }
}
