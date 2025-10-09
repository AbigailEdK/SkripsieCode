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
  delay(10); // give sensor time to wake up
  Serial.println("I2C initialised.");

  MadgwickInit(100);

  // IMUStart(LSM_ADR); // Initialise sensor 1
  // Serial.println("IMU set up.");

  // Select sensor to poll
  // selectMuxChannel(F5);
  // delay(100); 
  // // AHRSStart();
  // IMUStart(LSM_ADR);
  
  startScreen();
}

void loop() {
  if (deviceConnected) {
    // FUNCTIONS TO CALL
    // selectMuxChannel(F5);
    // delay(100); 
    // // AHRSPoll(AHRS_ADR);
    // transmitData(LSM_ADR);
    
    if (commandReady) {
        CommandChecker(receivedCommand); // handle command
        commandReady = false;            // reset flag
    }

    if (Serial.available() > 0) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        CommandChecker(cmd);
    }

    if (CALIB1 || CALIB2 || pollSens) {
      MUXreadSensors();
    }

    } else {
      Serial.println("Advertising...");
      delay(1000);

  }
}
