#include "Includes.h"
#include "BluetoothSerial.h"

void IRAM_ATTR int1_ISR(){ DRDY_int1 = true; }
void IRAM_ATTR int2_ISR(){ DRDY_int2 = true; }
void IRAM_ATTR int3_ISR(){ DRDY_int3 = true; }
void IRAM_ATTR int4_ISR(){ DRDY_int4 = true; }
void IRAM_ATTR int5_ISR(){ DRDY_int5 = true; }

BluetoothSerial BTSerial;  // single global definition


void setup() {
  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(50); // give sensor time to wake up
  Serial.println("I2C initialised.");
  
  IMUStart(LSM_ADR, INT1_PIN); // Initialise sensor
  delay(50); // give sensor time to wake up
  Serial.println("IMU set up.");
  
  // attachInterrupt(digitalPinToInterrupt(INT1_PIN), int1_ISR, RISING);
  // delay(50); // give sensor time to wake up
  // Serial.println("ISR attached.");

  startScreen();
}

void loop() { 
  // Check to see if instructions were sent
  if (Serial.available() > 0) {
    CommandChecker();
  }

  // If data is allowed to be output to terminal
  if (Output){
    IMUTransmit(LSM_ADR);
  }
}

