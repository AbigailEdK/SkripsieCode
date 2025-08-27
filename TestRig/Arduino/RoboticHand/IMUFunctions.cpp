#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"

// VARIABLES -------------------------------------------
float imuData[6];  
float scale_XL = 0.000244f;
float scale_G  = 0.035f;

// FUNCTIONS -------------------------------------------
// Transmission to IMU
void IMUTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms) {
  Wire.beginTransmission(sensor_addr);
  Wire.write(register_addr);
  Wire.write(message);
  Wire.endTransmission();
  delay(wait_ms);
}

// Wake accelerometer from sleep
void IMUAccelStart(uint8_t sensor_addr) {
  IMUTransmit(sensor_addr, CTRL1_XL, 0x7C); // 883 Hz, 8g, 400 Hz filter
  IMUTransmit(sensor_addr, CTRL8_XL, 0x00); // LPF settings
  IMUTransmit(sensor_addr, CTRL9_XL, 0x38); // Axis enables; magnetometer correction

  delay(100);
}

// Wake gyroscope from sleep
void IMUGyroStart(uint8_t sensor_addr) {
  IMUTransmit(sensor_addr, CTRL2_G, 0x78); // 833 Hz, 1000 dps
  IMUTransmit(sensor_addr, CTRL7_G, 0x00); // High performance mode, no HPF
  IMUTransmit(sensor_addr, CTRL10_C, 0x3C); // Axis enables, accel filter enable

  delay(100);
}

void IMUMasterConfig(uint8_t sensor_addr) {
  IMUTransmit(sensor_addr, MASTER_CONFIG, 0x00); // Data ready on int 1

  delay(100);
}

void IMUControlStart(uint8_t sensor_addr) {
  IMUTransmit(sensor_addr, CTRL3_C, 0x64); // Output data updates after read, incr register addr
  IMUTransmit(sensor_addr, CTRL4_C, 0x08); // Mask DRDY on wake up
  IMUTransmit(sensor_addr, CTRL5_C, 0x00); // Set rounding for gyro & accel
  IMUTransmit(sensor_addr, CTRL6_C, 0x00); // Gyro triggers, high performance for Accel

  delay(100);
}

// Start up accel, gyro, interrupts, and configure IMU
void IMUStart(uint8_t sensor_addr) {
  IMUAccelStart(sensor_addr);      // Initialize accelerometer
  IMUGyroStart(sensor_addr);       // Initialize gyroscope
  IMUMasterConfig(sensor_addr);    // Configure master settings
  IMUControlStart(sensor_addr);    // General IMU control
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
  Serial.print(" Z: "); Serial.print(az);

  Serial.print(" - Gyro  X: "); Serial.print(gx);
  Serial.print(" Y: "); Serial.print(gy);
  Serial.print(" Z: "); Serial.println(gz);

  delay(50);
}
