#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"

// VARIABLES -------------------------------------------
float imuData[6];  
float scale_XL = 0.000244f;
float scale_G  = 0.035f;

// FUNCTIONS -------------------------------------------
// Transmission to IMU
void IMUTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms){
  Wire.beginTransmission(sensor_addr);
  Wire.write(register_addr);      
  Wire.write(message);      
  Wire.endTransmission();
  delay(wait_ms);
}

// Wake accelerometer from sleep
void IMUAccelStart(uint8_t sensor_addr){
  IMUTransmit(sensor_addr, CTRL1_XL, 0x7C); // 883 Hz, 8g
  IMUTransmit(sensor_addr, CTRL8_XL, 0x09); // Enable LPF
  // IMUTransmit(sensor_addr, CTRL9_XL, 0x38); // Enable measurements of accelerometer
}

// Wake gyroscope from sleep
void IMUGyroStart(uint8_t sensor_addr){
  IMUTransmit(sensor_addr, CTRL2_G, 0x78); // 833 Hz, 1000 dps
  IMUTransmit(sensor_addr, CTRL4_C, 0x02); // Enable LPF1
  IMUTransmit(sensor_addr, CTRL6_C, 0x15); // FTYPE = 01. 195 Hz cutoff
  IMUTransmit(sensor_addr, CTRL7_G, 0x00); // Normal, no HPF
}

// Initialise interrupts on sensor
void InterruptStart(uint8_t sensor_addr, uint8_t int_pin){
  IMUTransmit(sensor_addr, INT1_CTRL, 0x03); // Enable Data Ready for both accel and gyro
  // IMUTransmit(sensor_addr, 0x0B, 0x01);            // DRDY pulsed mode
  pinMode(int_pin, INPUT); // Set interrupt pin for sensor
  Serial.print("INT_PIN state: ");
  Serial.println(digitalRead(int_pin));
}

void IMUMasterConfig(uint8_t sensor_addr){
  IMUTransmit(sensor_addr, MASTER_CONFIG, 0x80); // Enable master DRDY on Int1
}

void IMUControlStart(uint8_t sensor_addr){
  IMUTransmit(sensor_addr, CTRL3_C, 0x44);  // BDU, interrupt pads active high, push/pull mode, increment addr
  // IMUTransmit(sensor_addr, CTRL6_C, 0x10);  // Normal power mode
  // IMUTransmit(sensor_addr, CTRL10_C, 0x38); // Enable measurements and significant motion detection
}

// Start up accel, gyro, and interrupts, and configure IMU
void IMUStart(uint8_t sensor_addr, uint8_t int_pin){
  IMUAccelStart(sensor_addr);
  IMUGyroStart(sensor_addr);
  IMUMasterConfig(sensor_addr);
  IMUControlStart(sensor_addr);
  InterruptStart(sensor_addr, int_pin);
  delay(50);
}

// Print to serial the data from sensor 1
void checkF1() {
  float imuData[6];  // local array for accel + gyro values
  IMUOutRead(LSM_ADR, imuData);

  Serial.print("Accel X: "); Serial.print(imuData[0]);
  Serial.print(" Y: "); Serial.print(imuData[1]);
  Serial.print(" Z: "); Serial.println(imuData[2]);

  Serial.print("Gyro X: "); Serial.print(imuData[3]);
  Serial.print(" Y: "); Serial.print(imuData[4]);
  Serial.print(" Z: "); Serial.println(imuData[5]);
}

void IMUOutRead(uint8_t sensor_addr, float data[6]) {
  uint8_t raw[12];

  // Start burst read from OUTX_L_XL (first accel register)
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_XL);
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)12);

  for (int i = 0; i < 12; i++) {
    raw[i] = Wire.read();
  }

  // Combine accel
  int16_t ax = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t ay = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t az = (int16_t)(raw[5] << 8 | raw[4]);

  // Combine gyro
  int16_t gx = (int16_t)(raw[7] << 8 | raw[6]);
  int16_t gy = (int16_t)(raw[9] << 8 | raw[8]);
  int16_t gz = (int16_t)(raw[11] << 8 | raw[10]);

  // Apply scaling
  data[0] = ax * scale_XL;
  data[1] = ay * scale_XL;
  data[2] = az * scale_XL;
  data[3] = gx * scale_G;
  data[4] = gy * scale_G;
  data[5] = gz * scale_G;
}

void pollSensor(uint8_t sensor_addr) {
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  uint8_t raw[12];

  // Burst read accel + gyro in one go
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_XL);  // start at accel X low
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)12);

  for (int i = 0; i < 12; i++) {
    raw[i] = Wire.read();
  }

  // Combine accel
  int16_t ax_raw = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t ay_raw = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t az_raw = (int16_t)(raw[5] << 8 | raw[4]);

  // Combine gyro
  int16_t gx_raw = (int16_t)(raw[7] << 8 | raw[6]);
  int16_t gy_raw = (int16_t)(raw[9] << 8 | raw[8]);
  int16_t gz_raw = (int16_t)(raw[11] << 8 | raw[10]);

  // Apply scaling 
  float ax = ax_raw * scale_XL;  
  float ay = ay_raw * scale_XL;
  float az = az_raw * scale_XL;

  float gx = gx_raw * scale_G;     
  float gy = gy_raw * scale_G;
  float gz = gz_raw * scale_G;

  // Print results
  Serial.print("Accel X: "); Serial.print(ax);
  Serial.print(" Y: "); Serial.print(ay);
  Serial.print(" Z: "); Serial.println(az);

  Serial.print("Gyro  X: "); Serial.print(gx);
  Serial.print(" Y: "); Serial.print(gy);
  Serial.print(" Z: "); Serial.println(gz);

  delay(50);
}





































