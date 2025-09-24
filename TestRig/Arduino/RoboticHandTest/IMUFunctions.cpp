#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "BluetoothSerial.h"

// VARIABLES -------------------------------------------
float imuData[6];  
float scale_XL = 0.000244f;
float scale_G  = 0.035f;

float accelBiasX = 0;
float accelBiasY = 0;
float accelBiasZ = 0;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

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
  IMUTransmit(sensor_addr, CTRL8_XL, 0x01); // LPF settings
  IMUTransmit(sensor_addr, CTRL9_XL, 0x38); // Axis enables; magnetometer correction

  delay(100);
}

void IMUcalibrateAccel(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms) {
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    uint8_t raw[6];

    Serial.println("Calibrating accelerometer, keep sensor stationary...");

    for (uint16_t i = 0; i < samples; i++) {
        // Read accel
        Wire.beginTransmission(sensor_addr);
        Wire.write(OUTX_L_XL);
        Wire.endTransmission(false);
        Wire.requestFrom(sensor_addr, (uint8_t)6);

        for (int j = 0; j < 6; j++) raw[j] = Wire.read();

        int16_t ax = (int16_t)(raw[1] << 8 | raw[0]);
        int16_t ay = (int16_t)(raw[3] << 8 | raw[2]);
        int16_t az = (int16_t)(raw[5] << 8 | raw[4]);

        sumX += ax;
        sumY += ay;
        sumZ += az;

        delay(delay_ms);
    }

    // Compute average in g
    accelBiasX = (float)sumX / samples * scale_XL;
    accelBiasY = (float)sumY / samples * scale_XL;
    accelBiasZ = (float)sumZ / samples * scale_XL - 1.0f;  // subtract 1g for gravity

    Serial.print("Accel bias X: "); Serial.println(accelBiasX);
    Serial.print("Accel bias Y: "); Serial.println(accelBiasY);
    Serial.print("Accel bias Z: "); Serial.println(accelBiasZ);
}

// Wake gyroscope from sleep
void IMUGyroStart(uint8_t sensor_addr) {
  IMUTransmit(sensor_addr, CTRL2_G, 0x78); // 833 Hz, 1000 dps
  IMUTransmit(sensor_addr, CTRL7_G, 0x00); // High performance mode, no HPF
  IMUTransmit(sensor_addr, CTRL10_C, 0x3C); // Axis enables, accel filter enable

  delay(100);
}

void IMUcalibrateGyro(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms) {
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    uint8_t raw[6];

    Serial.println("Calibrating gyroscope, keep sensor stationary...");

    for (uint16_t i = 0; i < samples; i++) {
        // Read gyro
        Wire.beginTransmission(sensor_addr);
        Wire.write(OUTX_L_G);
        Wire.endTransmission(false);
        Wire.requestFrom(sensor_addr, (uint8_t)6);

        for (int j = 0; j < 6; j++) raw[j] = Wire.read();

        int16_t gx = (int16_t)(raw[1] << 8 | raw[0]);
        int16_t gy = (int16_t)(raw[3] << 8 | raw[2]);
        int16_t gz = (int16_t)(raw[5] << 8 | raw[4]);

        sumX += gx;
        sumY += gy;
        sumZ += gz;

        delay(delay_ms);
    }

    gyroBiasX = (float)sumX / samples * scale_G;
    gyroBiasY = (float)sumY / samples * scale_G;
    gyroBiasZ = (float)sumZ / samples * scale_G;

    Serial.print("Gyro bias X: "); Serial.println(gyroBiasX);
    Serial.print("Gyro bias Y: "); Serial.println(gyroBiasY);
    Serial.print("Gyro bias Z: "); Serial.println(gyroBiasZ);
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

  IMUcalibrateAccel(sensor_addr);
  IMUcalibrateGyro(sensor_addr);
}

void pollSensor(uint8_t sensor_addr) {
  // digitalWrite(LED_PIN, !digitalRead(LED_PIN));

  uint8_t raw[6];

  // ----- Read accelerometer -----
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_XL);  // start at accel X low
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)6);

  for (int i = 0; i < 6; i++) raw[i] = Wire.read();
  int16_t ax_raw = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t ay_raw = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t az_raw = (int16_t)(raw[5] << 8 | raw[4]);

  float ax = ax_raw * scale_XL - accelBiasX;  
  float ay = ay_raw * scale_XL - accelBiasY;
  float az = az_raw * scale_XL - accelBiasZ;

  // ----- Read gyroscope -----
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_G);  // start at gyro X low
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)6);

  for (int i = 0; i < 6; i++) raw[i] = Wire.read();
  int16_t gx_raw = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t gy_raw = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t gz_raw = (int16_t)(raw[5] << 8 | raw[4]);

  float gx = gx_raw * scale_G - gyroBiasX;
  float gy = gy_raw * scale_G - gyroBiasY;
  float gz = gz_raw * scale_G - gyroBiasZ;

  // ----- Print results -----
  Serial.print("Accel X: "); Serial.print(ax);
  Serial.print(" Y: "); Serial.print(ay);
  Serial.print(" Z: "); Serial.print(az);

  Serial.print(" - Gyro  X: "); Serial.print(gx);
  Serial.print(" Y: "); Serial.print(gy);
  Serial.print(" Z: "); Serial.println(gz);

  delay(50);
}

void transmitData(uint8_t sensor_addr) {
    uint8_t raw[6];

    // ----- Read accelerometer -----
    Wire.beginTransmission(sensor_addr);
    Wire.write(OUTX_L_XL);  // start at accel X low
    Wire.endTransmission(false);
    Wire.requestFrom(sensor_addr, (uint8_t)6);

    for (int i = 0; i < 6; i++) raw[i] = Wire.read();
    int16_t ax_raw = (int16_t)(raw[1] << 8 | raw[0]);
    int16_t ay_raw = (int16_t)(raw[3] << 8 | raw[2]);
    int16_t az_raw = (int16_t)(raw[5] << 8 | raw[4]);

    float ax = ax_raw * scale_XL - accelBiasX;  
    float ay = ay_raw * scale_XL - accelBiasY;
    float az = az_raw * scale_XL - accelBiasZ;

    // ----- Read gyroscope -----
    Wire.beginTransmission(sensor_addr);
    Wire.write(OUTX_L_G);  // start at gyro X low
    Wire.endTransmission(false);
    Wire.requestFrom(sensor_addr, (uint8_t)6);

    for (int i = 0; i < 6; i++) raw[i] = Wire.read();
    int16_t gx_raw = (int16_t)(raw[1] << 8 | raw[0]);
    int16_t gy_raw = (int16_t)(raw[3] << 8 | raw[2]);
    int16_t gz_raw = (int16_t)(raw[5] << 8 | raw[4]);

    float gx = gx_raw * scale_G - gyroBiasX;
    float gy = gy_raw * scale_G - gyroBiasY;
    float gz = gz_raw * scale_G - gyroBiasZ;

    // ----- Send CSV data over Serial (Python-friendly) -----
    Serial.print(ax); Serial.print(",");
    Serial.print(ay); Serial.print(",");
    Serial.print(az); Serial.print(",");
    Serial.print(gx); Serial.print(",");
    Serial.print(gy); Serial.print(",");
    Serial.println(gz);  // newline signals end of row
    
    // ----- BLUETOOTH -----
    // Format as CSV string
    char msg[64];
    snprintf(msg, sizeof(msg), "%f,%f,%f,%f,%f,%f", ax, ay, az, gx, gy, gz);

    // Send via BLE notification
    pCharacteristic->setValue(msg);
    pCharacteristic->notify();

    delay(50);
}

