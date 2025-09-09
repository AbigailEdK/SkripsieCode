#include "Header.h"
#include "PinDefinitions.h"
#include "IMUAddresses.h"
#include "MuxAddresses.h"
#include "AHRSAddresses.h"

// VARIABLES -------------------------------------------
float imuData[6];  
float scale_XL = 0.000244f;
float scale_G  = 0.035f;

float XLBiasX = 0;
float XLBiasY = 0;
float XLBiasZ = 0;

float GBiasX = 0;
float GBiasY = 0;
float GBiasZ = 0;

// FUNCTIONS -------------------------------------------

// Wake accelerometer from sleep
void IMUAccelStart(uint8_t sensor_addr) {
  SensorTransmit(sensor_addr, CTRL1_XL, 0x7C); // 883 Hz, 8g, 400 Hz filter
  SensorTransmit(sensor_addr, CTRL8_XL, 0x01); // LPF settings
  SensorTransmit(sensor_addr, CTRL9_XL, 0x38); // Axis enables; magnetometer correction

  delay(100);
}

void IMUcalibrateAccel(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms) {
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    uint8_t raw[6];

    BTSerial.println("Calibrating accelerometer, keep sensor stationary...");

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
    XLBiasX = (float)sumX / samples * scale_XL;
    XLBiasY = (float)sumY / samples * scale_XL;
    XLBiasZ = (float)sumZ / samples * scale_XL - 1.0f;  // subtract 1g for gravity

    BTSerial.print("Accel bias X: "); BTSerial.println(XLBiasX);
    BTSerial.print("Accel bias Y: "); BTSerial.println(XLBiasY);
    BTSerial.print("Accel bias Z: "); BTSerial.println(XLBiasZ);
}

// Wake gyroscope from sleep
void IMUGyroStart(uint8_t sensor_addr) {
  SensorTransmit(sensor_addr, CTRL2_G, 0x78); // 833 Hz, 1000 dps
  SensorTransmit(sensor_addr, CTRL7_G, 0x00); // High performance mode, no HPF
  SensorTransmit(sensor_addr, CTRL10_C, 0x3C); // Axis enables, accel filter enable

  delay(100);
}

void IMUcalibrateGyro(uint8_t sensor_addr, uint16_t samples, uint16_t delay_ms) {
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    uint8_t raw[6];

    BTSerial.println("Calibrating gyroscope, keep sensor stationary...");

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

    GBiasX = (float)sumX / samples * scale_G;
    GBiasY = (float)sumY / samples * scale_G;
    GBiasZ = (float)sumZ / samples * scale_G;

    BTSerial.print("Gyro bias X: "); BTSerial.println(GBiasX);
    BTSerial.print("Gyro bias Y: "); BTSerial.println(GBiasY);
    BTSerial.print("Gyro bias Z: "); BTSerial.println(GBiasZ);
}

void IMUMasterConfig(uint8_t sensor_addr) {
  SensorTransmit(sensor_addr, MASTER_CONFIG, 0x00); // Data ready on int 1

  delay(100);
}

void IMUControlStart(uint8_t sensor_addr) {
  SensorTransmit(sensor_addr, CTRL3_C, 0x64); // Output data updates after read, incr register addr
  SensorTransmit(sensor_addr, CTRL4_C, 0x08); // Mask DRDY on wake up
  SensorTransmit(sensor_addr, CTRL5_C, 0x00); // Set rounding for gyro & accel
  SensorTransmit(sensor_addr, CTRL6_C, 0x00); // Gyro triggers, high performance for Accel

  delay(100);
}

// Start up accel, gyro, interrupts, and configure IMU
void IMUStart(uint8_t sensor_addr) {
  IMUAccelStart(sensor_addr);      // Initialize accelerometer
  IMUGyroStart(sensor_addr);       // Initialize gyroscope
  IMUMasterConfig(sensor_addr);    // Configure master settings
  IMUControlStart(sensor_addr);    // General IMU control
  BTSerial.println("IMU initialised.");

  IMUcalibrateAccel(sensor_addr);
  IMUcalibrateGyro(sensor_addr);
  BTSerial.println("IMU calibrated.");
}

// Output IMU values to terminal
void IMUPoll(uint8_t sensor_addr) {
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

  float ax = ax_raw * scale_XL - XLBiasX;  
  float ay = ay_raw * scale_XL - XLBiasY;
  float az = az_raw * scale_XL - XLBiasZ;

  // ----- Read gyroscope -----
  Wire.beginTransmission(sensor_addr);
  Wire.write(OUTX_L_G);  // start at gyro X low
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)6);

  for (int i = 0; i < 6; i++) raw[i] = Wire.read();
  int16_t gx_raw = (int16_t)(raw[1] << 8 | raw[0]);
  int16_t gy_raw = (int16_t)(raw[3] << 8 | raw[2]);
  int16_t gz_raw = (int16_t)(raw[5] << 8 | raw[4]);

  float gx = gx_raw * scale_G - GBiasX;
  float gy = gy_raw * scale_G - GBiasY;
  float gz = gz_raw * scale_G - GBiasZ;

  // ----- Print results -----
  BTSerial.print("Accel X: "); BTSerial.print(ax);
  BTSerial.print(" Y: "); BTSerial.print(ay);
  BTSerial.print(" Z: "); BTSerial.print(az);

  BTSerial.print(" - Gyro  X: "); BTSerial.print(gx);
  BTSerial.print(" Y: "); BTSerial.print(gy);
  BTSerial.print(" Z: "); BTSerial.println(gz);

  delay(50);
}


// Transmit IMU values in CSV format
void IMUTransmit(uint8_t sensor_addr) {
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

    float ax = ax_raw * scale_XL - XLBiasX;  
    float ay = ay_raw * scale_XL - XLBiasY;
    float az = az_raw * scale_XL - XLBiasZ;

    // ----- Read gyroscope -----
    Wire.beginTransmission(sensor_addr);
    Wire.write(OUTX_L_G);  // start at gyro X low
    Wire.endTransmission(false);
    Wire.requestFrom(sensor_addr, (uint8_t)6);

    for (int i = 0; i < 6; i++) raw[i] = Wire.read();
    int16_t gx_raw = (int16_t)(raw[1] << 8 | raw[0]);
    int16_t gy_raw = (int16_t)(raw[3] << 8 | raw[2]);
    int16_t gz_raw = (int16_t)(raw[5] << 8 | raw[4]);

    float gx = gx_raw * scale_G - GBiasX;
    float gy = gy_raw * scale_G - GBiasY;
    float gz = gz_raw * scale_G - GBiasZ;

    // ----- Send CSV data over Serial (Python-friendly) -----
    BTSerial.print(ax); BTSerial.print(",");
    BTSerial.print(ay); BTSerial.print(",");
    BTSerial.print(az); BTSerial.print(",");
    BTSerial.print(gx); BTSerial.print(",");
    BTSerial.print(gy); BTSerial.print(",");
    BTSerial.println(gz);  // newline signals end of row

    delay(50);
}

