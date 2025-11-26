#include <Wire.h>
// void setup() {
//   Serial.begin(115200);
//   delay(200);
//   const int SDA_PIN = 21;   // <--- change to your actual pins
//   const int SCL_PIN = 22;   // <--- change to your actual pins
//   Wire.begin();
//   Wire.setClock(100000);
//   pinMode(SDA_PIN, INPUT_PULLUP);
//   pinMode(SCL_PIN, INPUT_PULLUP);

//   Serial.println("I2C scan...");
//   for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
//     Wire.beginTransmission(addr);
//     uint8_t err = Wire.endTransmission();
//     if (err == 0) Serial.printf("Device at 0x%02X\n", addr);
//   }

//   // Report idle line levels (helps detect stuck bus)
//   Serial.printf("SDA level: %d  SCL level: %d\n",
//                 digitalRead(SDA_PIN), digitalRead(SCL_PIN));
// }
#include <Wire.h>

// const int SDA_PIN = 21;  // adjust to your board
// const int SCL_PIN = 22;

// void setup() {
//   Serial.begin(115200);
//   delay(500);
//   Serial.println("Starting I2C wave test...");

//   // Initialize I2C on your chosen pins
//   Wire.begin(SDA_PIN, SCL_PIN);
//   Wire.setClock(100000);  // 100 kHz standard mode

//   // Make one dummy transmission (should produce visible toggles)
//   Wire.beginTransmission(0x50);  // any 7-bit address
//   Wire.write(0x00);              // arbitrary byte
//   Wire.endTransmission();

//   Serial.println("Dummy I2C transmission sent.");
// }

// void loop() {
//   // Keep sending to generate a repeating burst of SCL/SDA toggles
//   Wire.beginTransmission(0x50);
//   Wire.write(0xAA);
//   Wire.endTransmission();
//   delay(100);
// }

// #include <Wire.h>

// const int SDA_PIN = 21;  // <-- use your working pins
// const int SCL_PIN = 22;

// uint8_t try_addr(uint8_t addr) {
//   Wire.beginTransmission(addr);
//   return Wire.endTransmission(); // 0 = ACK
// }

// void setup() {
//   Serial.begin(115200);
//   delay(200);
//   Wire.begin(SDA_PIN, SCL_PIN);
//   Wire.setClock(100000);

//   for (uint8_t a = 0x40; a <= 0x43; ++a) {
//     uint8_t e = try_addr(a);
//     Serial.printf("Probe 0x%02X -> %s\n", a, e==0?"ACK":"NACK");
//   }
// }
// void loop(){}

#include <Wire.h>

const int SDA_PIN = 21;      // <-- use your working pair
const int SCL_PIN = 22;
uint8_t ADR = 0x40;          // try 0x40..0x43 if needed

// ADS122C04 commands
#define CMD_RESET 0x06
#define CMD_START 0x08
#define CMD_RDATA 0x10

// Registers
#define REG0 0x00
#define REG1 0x01
#define REG2 0x02
#define REG3 0x03

// ---- Adjust these to your config ----
const float VREF = 2.04800f;   // 3.3 if using AVDD as ref; 2.048 if using internal
const int   GAIN = 1;        // set to your actual PGA gain (1,2,4,8,16,32,64,128)
// -------------------------------------

// Helpers
void sendCmd(uint8_t cmd) {
  Wire.beginTransmission(ADR);
  Wire.write(cmd);
  Wire.endTransmission();
}

uint8_t readReg(uint8_t reg) {
  uint8_t cmd = 0x20 | ((reg & 0x03) << 2);  // RREG 0010 rrxx
  Wire.beginTransmission(ADR);
  Wire.write(cmd);
  Wire.endTransmission(false);
  Wire.requestFrom(ADR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void writeReg(uint8_t reg, uint8_t val) {
  uint8_t cmd = 0x40 | ((reg & 0x03) << 2);  // WREG 0100 rrxx
  Wire.beginTransmission(ADR);
  Wire.write(cmd);
  Wire.write(val);
  Wire.endTransmission();
}

bool readData(int32_t &code) {
  Wire.beginTransmission(ADR);
  Wire.write(CMD_RDATA);
  Wire.endTransmission(false);
  Wire.requestFrom(ADR, (uint8_t)3);
  if (Wire.available() != 3) return false;

  uint32_t b0 = Wire.read();
  uint32_t b1 = Wire.read();
  uint32_t b2 = Wire.read();

  uint32_t u24 = (b0 << 16) | (b1 << 8) | b2;
  if (u24 & 0x800000) u24 |= 0xFF000000;     // sign-extend
  code = (int32_t)u24;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  // If you didn’t fix ADR yet, auto-pick the first ACKing address
  for (uint8_t a=0x40; a<=0x43; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission()==0) { ADR=a; break; }
  }
  Serial.printf("Using I2C addr 0x%02X\n", ADR);

  // Hard reset via command
  sendCmd(CMD_RESET);
  delay(5);

  // Optional: set mux to AIN0-AIN1, keep defaults otherwise.
  // Example: REG0 = 0x00 -> MUX=0000 (AIN0-1), PGA bypass=1? (depends on datasheet rev)
  // If you already have a working REG0 value, use that instead.
  // writeReg(REG0, 0x09); // your earlier example (AIN0-1, PGA enabled, gain=4)
  // delay(1);

  // First readback to confirm comms
  for (uint8_t r=0; r<4; ++r) {
    uint8_t v = readReg(r);
    Serial.printf("REG%d = 0x%02X\n", r, v);
  }
}

void loop() {
  // Single conversion: START then read result
  sendCmd(CMD_START);
  // Wait long enough for your data rate. Start with 5–10 ms; tune later.
  delay(10);

  int32_t code;
  if (readData(code)) {
    // Full-scale is ±(VREF/GAIN); ADC code range is ±(2^23 - 1)
    float volts = ( (float)code / 8388608.0f ) * (VREF / GAIN);
    Serial.printf("CODE=%ld  V=%.6f\n", (long)code, volts);
  } else {
    Serial.println("RDATA failed");
  }

  delay(100);
}

