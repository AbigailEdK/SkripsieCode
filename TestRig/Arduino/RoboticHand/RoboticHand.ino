#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"

void setup() {
  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(50); // give sensor time to wake up
  Serial.println("I2C initialised.");

  IMUStart(LSM_ADR); // Initialise sensor 1
  Serial.println("IMU set up.");
  
  startScreen();
}

void loop() {
  if (Serial.available() > 0) { // Check to see if instructions were sent
    CommandChecker();
  }

  if (Output) { // If data is allowed to be output to terminal
    if (pollSens) { // Continuously poll sensors (use without interrupts); set with POLL command
      Serial.println(" Sensor 1: ");
      pollSensor(LSM_ADR);
      delay(1000);
    }
  }
}
