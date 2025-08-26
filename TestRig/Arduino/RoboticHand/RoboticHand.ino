#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"

void setup() {
  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  Serial.println("I2C initialised.");
  
  IMUStart(LSM_ADR, INT1_PIN); // Initialise sensor
  Serial.println("IMU set up.");
  
  attachInterrupt(digitalPinToInterrupt(INT1_PIN), int1_ISR, RISING);
  delay(50);
  Serial.println("ISR attached.");

  startScreen();
}

void loop() {
  if (Serial.available() > 0) { // Check to see if instructions were sent
    CommandChecker();
  }

  if (Output){ // If data is allowed to be output to terminal
    
    if (pollSens){ // Continuosly poll sensor (use without interrupts); set with POLL command
      pollSensor(LSM_ADR);
      delay(1000);
    }

    if (DRDY_int1){ // Get data from sensor 1
      IMUOutRead(LSM_ADR, imuData);
      DRDY_int1 = false; // Reset flag
    }
  }
}
