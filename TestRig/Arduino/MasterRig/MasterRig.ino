#include "Includes.h"

void setup() {
  I2C_init(I2C_SDA, I2C_SCL);
  AccelStart(LSM6DS3_1);
  GyroStart(LSM6DS3_1);
}

void loop() {
  SensorRead(LSM6DS3_1);
}
