#include <Wire.h>

#define SDA_PIN 7
#define SCL_PIN 6

void setup() {
  Wire.begin(SDA_PIN, SCL_PIN); //Start I2C using chosen pins
  Wire.begin(SDA_PIN, SCL_PIN); //Start I2C using chosen pins
  Serial.begin(115200); //Open serial monitor
  while(!Serial); //Wait for serial
  Serial.println("I2C Scanner starting...");
}

void loop() {
  byte error, address;
  int nDevices = 0;

  for(address = 1; address < 127; address++ ) { //Loop through all addresses
    Wire.beginTransmission(address);            //Sends START condition
    error = Wire.endTransmission();             //Tries to complete transmission
    if (error == 0) {                           //Device is present (device ACKs)
      Serial.print("I2C device found at 0x");
      Serial.println(address, HEX);
      nDevices++;
    }
  }
  if(nDevices == 0) Serial.println("No I2C devices found");
  delay(5000);
}
