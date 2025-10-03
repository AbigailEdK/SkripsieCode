#include <Wire.h>
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define MUX_ADDR 0x70
#define I2C_SDA 7
#define I2C_SCL 6  

// ADDRESSES -------------------------------------------
#define AHRS_ADR 0x68
#define MAG_ADR 0x0C

// CONTROL REGISTERS -----------------------------------
#define USER_CTRL 0x03
#define PWR_MGMT_1 0x06
#define PWR_MGMT_2 0x07
#define INT_PIN_CFG 0x0F
#define INT_ENABLE_1 0x11
#define INT_STATUS_1 0x1A
#define FIFO_EN_2 0x67
#define DATA_RDY_STATUS 0x74
#define REG_BANK_SEL 0x7F

// ACCELEROMETER REGISTERS -----------------------------
// CONTROL
#define ACCEL_CONFIG 0x14
#define ACCEL_CONFIG_2 0x15

// DATA
#define ACCEL_XOUT_H 0x2D
#define ACCEL_XOUT_L 0x2E
#define ACCEL_YOUT_H 0x2F
#define ACCEL_YOUT_L 0x30
#define ACCEL_ZOUT_H 0x31
#define ACCEL_ZOUT_L 0x32

// GYROSCOPE REGISTERS ---------------------------------
// CONTROL
#define GYRO_CONFIG_1 0x01
#define GYRO_CONFIG_2 0x02

// DATA
#define GYRO_XOUT_H 0x33
#define GYRO_XOUT_L 0x34
#define GYRO_YOUT_H 0x35
#define GYRO_YOUT_L 0x36
#define GYRO_ZOUT_H 0x37
#define GYRO_ZOUT_L 0x38

// MAGNETOMETER REGISTERS ------------------------------
// CONTROL
#define ST1 0x10
#define CNTL2 0x31
#define CNTL3 0x32

// DATA
#define HXL 0x11
#define HXH 0x12
#define HYL 0x13
#define HYH 0x14
#define HZL 0x15
#define HZH 0x16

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

float dataBuffer[9];

void AHRSAccelStart(uint8_t sensor_addr);
void AHRSGyroStart(uint8_t sensor_addr);
void AHRSMagStart(uint8_t sensor_addr);
void AHRSControlStart(uint8_t sensor_addr);
void AHRScalibrateGyro(uint8_t sensor_addr, uint16_t samples = 100, uint16_t delay_ms = 2);
void AHRScalibrateAccel(uint8_t sensor_addr, uint16_t samples = 100, uint16_t delay_ms = 2);
void AHRScalibrateMag(uint8_t sensor_addr, uint16_t samples = 100, uint16_t delay_ms = 2);
void AHRSStart();
void AHRSPoll(uint8_t sensor_addr);
void AHRSTransmit(uint8_t sensor_addr);
void selectMuxChannel(uint8_t channel);
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock);
void SensorTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms = 2);
uint8_t SensorReceive(uint8_t sensor_addr, uint8_t reg_addr);
int16_t read16(uint8_t sensor_addr, uint8_t reg);


// FUNCTIONS -------------------------------------------
void AHRSAccelStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x20); // Select bank 2
  SensorTransmit(sensor_addr, ACCEL_CONFIG, 0x04); // +-8g
  delay(10);
}

void SensorTransmit(uint8_t sensor_addr, uint8_t register_addr, uint8_t message, uint16_t wait_ms) {
  Wire.beginTransmission(sensor_addr);
  Wire.write(register_addr);
  Wire.write(message);
  Wire.endTransmission();
  delay(wait_ms);
}

uint8_t SensorReceive(uint8_t sensor_addr, uint8_t reg_addr) {
  Wire.beginTransmission(sensor_addr);   // Start communication
  Wire.write(reg_addr);                  // Tell sensor which register we want
  Wire.endTransmission(false);           // Send, but keep connection for read
  
  Wire.requestFrom((int)sensor_addr, 1); // Ask for 1 byte back
  if (Wire.available()) {
    return Wire.read();                  // Return received byte
  } else {
    return 0; // Return 0 if nothing received (error case)
  }
}

// Read sensor data from registers (single I2C bus version)
int16_t read16(uint8_t sensor_addr, uint8_t reg){
  Wire.beginTransmission(sensor_addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)2);
  
  if (Wire.available() < 2) return 0; // safety check

  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

// Initialise I2C protocol
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock){
  Serial.begin(115200);
  Wire.begin(I2C_data, I2C_clock);
  Wire.setClock(100000);  
  delay(50);
}


void AHRSGyroStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x20); // Select bank 2
  SensorTransmit(sensor_addr, GYRO_CONFIG_1, 0x04); // +- 1000dps
  delay(10);
}

void AHRSMagStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, CNTL3, 0x01); // Reset magnetometer
  delay(10);
  SensorTransmit(sensor_addr, CNTL2, 0x08); // Set measurement mode to 100 Hz
  delay(10);
}

void AHRSControlStart(uint8_t sensor_addr){
  SensorTransmit(sensor_addr, REG_BANK_SEL, 0x00); // Select bank 0
  SensorTransmit(sensor_addr, PWR_MGMT_1, 0x80); // Reset device registers, wake from sleep
  delay(10);
  SensorTransmit(sensor_addr, PWR_MGMT_1, 0x01); // Clock auto select
  SensorTransmit(sensor_addr, USER_CTRL, 0x04); // Disable DMP, disable I2C master, reset SRAM.
  SensorTransmit(sensor_addr, PWR_MGMT_2, 0x00); // Enable all axes
  SensorTransmit(sensor_addr, INT_PIN_CFG, 0x02); // Enable bypass mode
  SensorTransmit(sensor_addr, INT_ENABLE_1, 0x01); // Enable data ready interrupts
  SensorTransmit(sensor_addr, FIFO_EN_2, 0x00); // Disable FIFO writes
  delay(10);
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
  magBiasX = (float)sumX / samples;
  magBiasY = (float)sumY / samples;
  magBiasZ = (float)sumZ / samples;

  Serial.print("Mag biases: "); 
  Serial.print(magBiasX); Serial.print(",");
  Serial.print(magBiasY); Serial.print(",");
  Serial.println(magBiasZ); 

}


void AHRSStart(){
  AHRSControlStart(AHRS_ADR);
  AHRSAccelStart(AHRS_ADR);
  AHRSGyroStart(AHRS_ADR);
  AHRSMagStart(MAG_ADR);

  AHRScalibrateAccel(AHRS_ADR);
  AHRScalibrateGyro(AHRS_ADR);
  AHRScalibrateMag(MAG_ADR);
  Serial.println("Palm sensor initialised and calibrated.");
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

  dataBuffer[0] = ax_raw * scale_ACCEL - accelBiasX;
  dataBuffer[1] = ay_raw * scale_ACCEL - accelBiasY;
  dataBuffer[2] = az_raw * scale_ACCEL - accelBiasZ;

  dataBuffer[3] = gx_raw * scale_GYRO - gyroBiasX;
  dataBuffer[4] = gy_raw * scale_GYRO - gyroBiasY;
  dataBuffer[5] = gz_raw * scale_GYRO - gyroBiasZ;

  // ----- Read magnetometer in one burst -----
  Wire.beginTransmission(MAG_ADR);
  Wire.write(HXL);  // start at HXL
  Wire.endTransmission(false);
  Wire.requestFrom(MAG_ADR, (uint8_t)6);

  uint8_t mag_raw[6];
  for (int i = 0; i < 6; i++) mag_raw[i] = Wire.read();

  int16_t mx_raw = (int16_t)(mag_raw[1] << 8 | mag_raw[0]);
  int16_t my_raw = (int16_t)(mag_raw[3] << 8 | mag_raw[2]);
  int16_t mz_raw = (int16_t)(mag_raw[5] << 8 | mag_raw[4]);

  float mx_uT = (mx_raw - magBiasX) * 0.15f;
  float my_uT = (my_raw - magBiasY) * 0.15f;
  float mz_uT = (mz_raw - magBiasZ) * 0.15f;

  Serial.print("Raw mag: "); 
  Serial.print(mx_raw); Serial.print(",");
  Serial.print(my_raw); Serial.print(",");
  Serial.println(mz_raw); 

  dataBuffer[6] = mx_uT;
  dataBuffer[7] = my_uT;
  dataBuffer[8] = mz_uT;

  // dataBuffer[6] = 0;
  // dataBuffer[7] = 0;
  // dataBuffer[8] = 0;

  // ----- Print / transmit CSV -----
  Serial.print(" P: ");
  Serial.print(dataBuffer[0]); Serial.print(",");
  Serial.print(dataBuffer[1]); Serial.print(",");
  Serial.print(dataBuffer[2]); Serial.print(",");
  Serial.print(dataBuffer[3]); Serial.print(",");
  Serial.print(dataBuffer[4]); Serial.print(",");
  Serial.print(dataBuffer[5]); Serial.print(",");
  Serial.print(dataBuffer[6]); Serial.print(",");
  Serial.print(dataBuffer[7]); Serial.print(",");
  Serial.println(dataBuffer[8]);

  // // ----- BLUETOOTH -----
  // Format as CSV string
  
  delay(5);

}

void selectMuxChannel(uint8_t channel) {
  if(channel > 7) return; // Only 0-7 are valid
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);
  uint8_t error = Wire.endTransmission();
  delay(2); // small delay to let mux settle

  // Serial.print("Mux channel "); Serial.print(channel); Serial.print(": ");
}

void setup() {
  Serial.begin(115200);
  // Serial.println("Starting BLE Server on ESP32-S3...");
  // BluetoothSerialStart();

  I2C_init(I2C_SDA, I2C_SCL); // Initialise I2C protocol
  delay(10); // give sensor time to wake up
  Serial.println("I2C initialised.");

  selectMuxChannel(2); // Select mux channel to communicate with
  AHRSStart();
}

void loop() {
  if (magDataReady()) {
    int16_t mx, my, mz;
    readMag(mx, my, mz);

    Serial.print("Mag X: "); Serial.print(mx);
    Serial.print(" Y: "); Serial.print(my);
    Serial.print(" Z: "); Serial.println(mz);
  }
  delay(100); // read 10 Hz

}
