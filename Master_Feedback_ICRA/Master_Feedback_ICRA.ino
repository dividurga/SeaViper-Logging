#include "BluetoothSerial.h"

BluetoothSerial SerialBT;
const char* slaveName = "ESP32-Slave";  // robot's BT name

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32-Master", /*isMaster=*/true);

  while (!SerialBT.connect(slaveName)) {
    delay(300);
  }
  Serial.println("BT connected to ESP32-Slave");
}

void loop() {
  // PC (USB) -> Robot (BT)
  while (Serial.available()) {
    uint8_t b = Serial.read();
    SerialBT.write(b);
  }

  // Robot (BT) -> PC (USB)
  while (SerialBT.available()) {
    uint8_t b = SerialBT.read();
    Serial.write(b);
  }
}
