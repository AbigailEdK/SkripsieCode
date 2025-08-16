#include <Wire.h>
#include "SparkFunLSM6DS3.h"

#define INT1_PIN 2   // adjust to your actual INT1 GPIO

LSM6DS3 myIMU(I2C_MODE, 0x6B);

volatile bool imuInterrupt = false;

void IRAM_ATTR imuISR() {
  imuInterrupt = true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Initializing LSM6DS3...");
  if (myIMU.begin() != 0) {
    Serial.println("Failed to initialize LSM6DS3. Check wiring!");
    while (1);
  }
  Serial.println("LSM6DS3 initialized.");

  // CTRL1_XL (10h): ODR = 104 Hz, 2g full-scale
myIMU.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, 0x40);

// CTRL2_G (11h): ODR = 104 Hz, 245 dps
myIMU.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, 0x40);

// CTRL3_C (12h): IF_INC=1 (auto increment), BDU=1
myIMU.writeRegister(LSM6DS3_ACC_GYRO_CTRL3_C, 0x44);

// INT1_CTRL (0Dh): Accel DRDY on INT1
myIMU.writeRegister(LSM6DS3_ACC_GYRO_INT1_CTRL, 0x01);

  pinMode(INT1_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT1_PIN), imuISR, HIGH);

  Serial.println("Interrupt armed. Waiting for IMU data...");
}

void loop() {
  if (imuInterrupt) {
    imuInterrupt = false;

    // Read accel data
    float ax = myIMU.readFloatAccelX();
    float ay = myIMU.readFloatAccelY();
    float az = myIMU.readFloatAccelZ();

    Serial.print("Accel: ");
    Serial.print(ax, 3);
    Serial.print(", ");
    Serial.print(ay, 3);
    Serial.print(", ");
    Serial.println(az, 3);
  }
}
