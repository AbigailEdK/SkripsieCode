#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"


// VARIABLES -------------------------------------------
float ahrsData[9];  
float scale_ACCEL = 0.000244f;
float scale_GYRO  = 0.035f;

float accelBiasX = 0;
float accelBiasY = 0;
float accelBiasZ = 0;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

float magBiasX = 0;
float magBiasY = 0;
float magBiasZ = 0;

// FUNCTIONS -------------------------------------------
void AHRSAccelStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x20); // Select bank 2
  SensorTransmit(sensor_addr, ACCEL_CONFIG, 0x04); // +-8g
  delay(50);
}


void AHRSGyroStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x20); // Select bank 2
  SensorTransmit(sensor_addr, GYRO_CONFIG_1, 0x04); // +- 1000dps
  delay(50);
}

void AHRSMagStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, CNTL3, 0x01); // Reset magnetometer
  delay(50);
  SensorTransmit(sensor_addr, CNTL2, 0x08); // Set measurement mode to 100 Hz
  delay(50);
}

void AHRSControlStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x00); // Select bank 0
  SensorTransmit(sensor_addr, PWR_MGMT_1, 0x80); // Reset device registers
  // SensorTransmit(sensor_addr, PWR_MGMT_1, 0x89); // Reset device registers
  delay(100);
  SensorTransmit(sensor_addr, PWR_MGMT_1, 0x01); // Clock auto select
  // SensorTransmit(sensor_addr, USER_CTRL, 0x8C); // Enable DMP, reset SRAM.
  SensorTransmit(sensor_addr, USER_CTRL, 0x00); // Enable DMP, reset SRAM.
  SensorTransmit(sensor_addr, PWR_MGMT_2, 0x00); // Enable all axes
  SensorTransmit(sensor_addr, INT_PIN_CFG, 0xFA); // Enable bypass mode
  SensorTransmit(sensor_addr, INT_ENABLE_1, 0x01); // Enable data ready interrupts
  SensorTransmit(sensor_addr, FIFO_EN_2, 0x00); // Disable FIFO writes
  delay(50);
}

void AHRScalibrateGyro(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms){
  int32_t sumX = 0, sumY = 0, sumZ = 0;

  for(uint16_t i = 0; i < samples; i++){
    // Read raw gyro registers
    uint8_t xh = SensorReceive(sensor_addr, GYRO_XOUT_H);
    uint8_t xl = SensorReceive(sensor_addr, GYRO_XOUT_L);
    uint8_t yh = SensorReceive(sensor_addr, GYRO_YOUT_H);
    uint8_t yl = SensorReceive(sensor_addr, GYRO_YOUT_L);
    uint8_t zh = SensorReceive(sensor_addr, GYRO_ZOUT_H);
    uint8_t zl = SensorReceive(sensor_addr, GYRO_ZOUT_L);

    int16_t gx = (int16_t)((xh << 8) | xl);
    int16_t gy = (int16_t)((yh << 8) | yl);
    int16_t gz = (int16_t)((zh << 8) | zl);

    sumX += gx;
    sumY += gy;
    sumZ += gz;

    delay(delay_ms);
  }

  // Compute average bias
  gyroBiasX = (float)sumX / samples;
  gyroBiasY = (float)sumY / samples;
  gyroBiasZ = (float)sumZ / samples;
}

void AHRScalibrateAccel(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms){
  int32_t sumX = 0, sumY = 0, sumZ = 0;

  for(uint16_t i = 0; i < samples; i++){
    uint8_t xh = SensorReceive(sensor_addr, ACCEL_XOUT_H);
    uint8_t xl = SensorReceive(sensor_addr, ACCEL_XOUT_L);
    uint8_t yh = SensorReceive(sensor_addr, ACCEL_YOUT_H);
    uint8_t yl = SensorReceive(sensor_addr, ACCEL_YOUT_L);
    uint8_t zh = SensorReceive(sensor_addr, ACCEL_ZOUT_H);
    uint8_t zl = SensorReceive(sensor_addr, ACCEL_ZOUT_L);

    int16_t ax = (int16_t)((xh << 8) | xl);
    int16_t ay = (int16_t)((yh << 8) | yl);
    int16_t az = (int16_t)((zh << 8) | zl);

    sumX += ax;
    sumY += ay;
    sumZ += az;

    delay(delay_ms);
  }

  // Compute average bias
  float avgX = (float)sumX / samples;
  float avgY = (float)sumY / samples;
  float avgZ = (float)sumZ / samples;

  accelBiasX = avgX * scale_ACCEL;       // in g
  accelBiasY = avgY * scale_ACCEL;       // in g
  accelBiasZ = avgZ * scale_ACCEL - 1.0; // in g (remove 1g for Z)

}


void AHRScalibrateMag(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms){
  int32_t sumX = 0, sumY = 0, sumZ = 0;

  for(uint16_t i = 0; i < samples; i++){
    uint8_t xl = SensorReceive(sensor_addr, HXL);
    uint8_t xh = SensorReceive(sensor_addr, HXH);
    uint8_t yl = SensorReceive(sensor_addr, HYL);
    uint8_t yh = SensorReceive(sensor_addr, HYH);
    uint8_t zl = SensorReceive(sensor_addr, HZL);
    uint8_t zh = SensorReceive(sensor_addr, HZH);

    int16_t mx = (int16_t)((xh << 8) | xl);
    int16_t my = (int16_t)((yh << 8) | yl);
    int16_t mz = (int16_t)((zh << 8) | zl);

    sumX += mx;
    sumY += my;
    sumZ += mz;

    delay(delay_ms);
  }

  // Compute average bias
  accelBiasX = (float)sumX / samples;
  accelBiasY = (float)sumY / samples;
  accelBiasZ = (float)sumZ / samples;
}


void AHRSStart(){
  AHRSControlStart(AHRS_ADR);
  Serial.println("Check 1");
  AHRSAccelStart(AHRS_ADR);
  Serial.println("Check 2");
  AHRSGyroStart(AHRS_ADR);
  Serial.println("Check 3");
  // AHRSMagStart(MAG_ADR);
  // Serial.print("Check 4");
  Serial.println("AHRS initialised.");

  AHRScalibrateAccel(AHRS_ADR);
  Serial.println("Accelerometer initialised.");
  AHRScalibrateGyro(AHRS_ADR);
  Serial.println("Gyroscope initialised.");
  // AHRScalibrateMag(MAG_ADR);
  Serial.println("AHRS fully calibrated.");
}

void AHRSPoll(uint8_t sensor_addr) {
  // digitalWrite(LED_PIN, !digitalRead(LED_PIN));  // toggle LED

  uint8_t raw[18]; // 6 bytes accel + 6 bytes gyro
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x00); // Select bank 0

  // ----- Read accel + gyro in one burst -----
  Wire.beginTransmission(sensor_addr);
  Wire.write(ACCEL_XOUT_H);  // start at accel X high
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)12);

  for (int i = 0; i < 12; i++) raw[i] = Wire.read();

  int16_t ax_raw = (int16_t)(raw[0] << 8 | raw[1]);
  int16_t ay_raw = (int16_t)(raw[2] << 8 | raw[3]);
  int16_t az_raw = (int16_t)(raw[4] << 8 | raw[5]);

  int16_t gx_raw = (int16_t)(raw[6] << 8 | raw[7]);
  int16_t gy_raw = (int16_t)(raw[8] << 8 | raw[9]);
  int16_t gz_raw = (int16_t)(raw[10] << 8 | raw[11]);

  float ax = ax_raw * scale_ACCEL - accelBiasX;
  float ay = ay_raw * scale_ACCEL - accelBiasY;
  float az = az_raw * scale_ACCEL - accelBiasZ;

  float gx = gx_raw * scale_GYRO - gyroBiasX;
  float gy = gy_raw * scale_GYRO - gyroBiasY;
  float gz = gz_raw * scale_GYRO - gyroBiasZ;

  // // ----- Read magnetometer in one burst -----
  // Wire.beginTransmission(MAG_ADR);
  // Wire.write(HXL);  // start at HXL
  // Wire.endTransmission(false);
  // Wire.requestFrom(MAG_ADR, (uint8_t)6);

  // uint8_t mag_raw[6];
  // for (int i = 0; i < 6; i++) mag_raw[i] = Wire.read();

  // int16_t mx_raw = (int16_t)(mag_raw[1] << 8 | mag_raw[0]);
  // int16_t my_raw = (int16_t)(mag_raw[3] << 8 | mag_raw[2]);
  // int16_t mz_raw = (int16_t)(mag_raw[5] << 8 | mag_raw[4]);

  // float mx = mx_raw - magBiasX;
  // float my = my_raw - magBiasY;
  // float mz = mz_raw - magBiasZ;

  float mx = 0;
  float my = 0;
  float mz = 0;

  // ----- Print / transmit CSV -----
  Serial.print(ax); Serial.print(",");
  Serial.print(ay); Serial.print(",");
  Serial.print(az); Serial.print(",");
  Serial.print(gx); Serial.print(",");
  Serial.print(gy); Serial.print(",");
  Serial.print(gz); Serial.print(",");
  Serial.print(mx); Serial.print(",");
  Serial.print(my); Serial.print(",");
  Serial.println(mz);

  // // ----- BLUETOOTH -----
  // Format as CSV string
  char msg[64];
  snprintf(msg, sizeof(msg), "%f,%f,%f,%f,%f,%f", ax, ay, az, gx, gy, gz);

  // Send via BLE notification
  pCharacteristic->setValue(msg);
  pCharacteristic->notify();

  delay(50);

}


