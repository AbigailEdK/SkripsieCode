#include <Wire.h>
#include "SparkFunLSM6DS3.h"

#define LSM6DS3_ADDR 0x6A
#define START_BYTE   0xAA
#define INT1_PIN     4  // ESP32-S3 pin connected to LSM6DS3 INT1

LSM6DS3 myIMU(I2C_MODE, LSM6DS3_ADDR);
volatile bool dataReadyFlag = false;

// ISR for INT1 pin
void IRAM_ATTR imuDataReadyISR() {
  dataReadyFlag = true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9); // SDA=8, SCL=9

  if (myIMU.begin() != 0) {
    Serial.println("ERROR: LSM6DS3 not found!");
    while (1);
  }

  // Enable accelerometer
  myIMU.settings.accelEnabled = 1;
  myIMU.settings.accelSampleRate = 104; // Hz
  myIMU.settings.gyroEnabled = 1;
  myIMU.settings.gyroSampleRate = 104; // Hz

  // Configure INT1 to trigger on accelerometer data ready
  myIMU.writeRegister(0x0D, 0x01); // DRDY_PULSE_CFG_G: enable data-ready pulses
  myIMU.writeRegister(0x0E, 0x01); // INT1_CTRL: accelerometer DRDY on INT1

  // Set INT1 pin as input and attach interrupt
  pinMode(INT1_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT1_PIN), imuDataReadyISR, RISING);
}

void loop() {
  if (dataReadyFlag) {
    dataReadyFlag = false;

    // Read raw accelerometer and gyroscope data
    int16_t ax = (int16_t)(myIMU.readRawAccelX());
    int16_t ay = (int16_t)(myIMU.readRawAccelY());
    int16_t az = (int16_t)(myIMU.readRawAccelZ());

    int16_t gx = (int16_t)(myIMU.readRawGyroX());
    int16_t gy = (int16_t)(myIMU.readRawGyroY());
    int16_t gz = (int16_t)(myIMU.readRawGyroZ());

    // Send binary packet over UART
    Serial.write(START_BYTE);
    sendInt16(ax);
    sendInt16(ay);
    sendInt16(az);
    sendInt16(gx);
    sendInt16(gy);
    sendInt16(gz);
  }
}

void sendInt16(int16_t value) {
  Serial.write((uint8_t)(value & 0xFF));
  Serial.write((uint8_t)((value >> 8) & 0xFF));
}
