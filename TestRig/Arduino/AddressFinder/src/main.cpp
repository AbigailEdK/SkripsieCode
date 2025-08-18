#include <Arduino.h>
#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 20

void setup() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.begin(115200);
  delay(1000);   // give serial time to initialize
  while(!Serial);
  Serial.println("I2C Scanner starting...");
}

void loop() {
  byte error, address;
  int nDevices = 0;

  for(address = 1; address < 127; address++ ) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("I2C device found at 0x");
      Serial.println(address, HEX);
      nDevices++;
    }
  }
  if(nDevices == 0) Serial.println("No I2C devices found");
  delay(5000);
}