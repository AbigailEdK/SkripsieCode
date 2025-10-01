#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"

void setup() {
  Serial.begin(115200);
  Serial.println("Starting BLE Server on ESP32-S3...");
  BluetoothSerialStart();

  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(50); // give sensor time to wake up
  Serial.println("I2C initialised.");

  // IMUStart(LSM_ADR); // Initialise sensor 1
  // Serial.println("IMU set up.");

  selectMuxChannel(2);
  delay(100); 
  AHRSStart();
  
  startScreen();
}

void loop() {
  if (Serial.available() > 0) { // Check to see if instructions were sent
    CommandChecker();
  }

  if (deviceConnected) {
    // FUNCTIONS TO CALL
    selectMuxChannel(2);
    delay(100); 
    AHRSPoll(AHRS_ADR);
    } else {
      Serial.println("Advertising...");
      delay(100);

  }
}
