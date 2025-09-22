#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"

void setup() {
  BTSerial.println("Booting device. Please remain still, with palm on flat surface.");
  delay(5000); // delay for 5 seconds

  BTSerial.begin("ESP32_S3");  // Bluetooth device setup

  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(50); // give mux time to wake up
  BTSerial.println("I2C initialised.");

  // Cycle through mux channels and start up all sensors
  muxStartup();
  BTSerial.println("All sensors initialised and calibrated.");
  
  startScreen();
}

void loop() {
  if (Serial.available() > 0) { // Check to see if instructions were sent
    CommandChecker();
  }

  if (Output) { // If data is allowed to be output to terminal
    // if (pollSens) { // Continuously poll sensors (use without interrupts); set with POLL command
    //   // pollSensor(LSM_ADR);
    //   transmitData(LSM_ADR);
    //   // delay(1000);
    // }

    // Go through every mux channel and transmit IMU and AHRS data serially
    MUXreadSensors();
  }
}
