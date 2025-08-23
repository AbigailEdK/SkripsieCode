#include "Includes.h"

// Wake accelerometer from sleep
void AccelStart(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL1_XL);      
  Wire.write(0x40);      // 416 Hz, 2g
  Wire.endTransmission();
  delay(5)

  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL9_XL);      
  Wire.write(0x38);      // Enable measurements of accelerometer
  Wire.endTransmission();
}

// Wake gyroscope from sleep
void GyroStart(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL2_G);      
  Wire.write(0x40);      // 416 Hz, 245 dps
  Wire.endTransmission();
  delay(5)

  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL7_G);      
  Wire.write(0x80);      // 416 Hz, 245 dps
  Wire.endTransmission();
}

// Initialise interrupts on sensor
void InterruptStart(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(INT1_CTRL);      
  Wire.write(0x43);      // Enable significant motion, enable Data Ready
  Wire.endTransmission();
}

void MasterConfig(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(MASTER_CONFIG);      
  Wire.write(0x80);      // Enable master DRDY on Int1
  Wire.endTransmission();
}

void ControlStart(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL3_C);      
  Wire.write(0x44);      // BDU, interrupt pads active high, push/pull mode, increment addr
  Wire.endTransmission();
  delay(5)

  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL6_C);      
  Wire.write(0x10);      // Normal power mode
  Wire.endTransmission();
  delay(5)

  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL10_C);      
  Wire.write(0x38);      // Enable measurements and significant motion detection
  Wire.endTransmission();
}

// Start up accel, gyro, and interrupts, and configure IMU
void IMUStart(uint8_t sensor_addr){
  AccelStart(LSM_ADR);
  GyroStart(LSM_ADR);
  MasterConfig(LSM_ADR);
  InterruptStart(LSM_ADR);
  ControlStart(LSM_ADR);
}

// Read sensor data from registers
int16_t read16(uint8_t sensor_addr, uint8_t reg){
  Wire.beginTransmission(sensor_addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)2);
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

// Initialise I2C protocol
void I2C_init(uint8_t I2C_data, uint8_t I2C_clock){
  Serial.begin(115200);
  Wire.begin(I2C_data, I2C_clock);
  Wire.setClock(100000);  
}

// Sensor initialiser through mux
void muxStartup(){
  for (uint8_t ch = 0, ch < 7, ch++){
    selectMuxChannel(ch); // Select mux channel to communicate with
    delay(10);            // Delay for switching to happen 
    SensorStart(LSM_ADR); // Start up sensor
  }
}

// Read and serial print sensor data
float* SensorRead(uint8_t sensor_addr){
  static float data[6];

  // float ax = read16(sensor_addr, OUTX_L_XL) * 0.000061;
  // float ay = read16(sensor_addr, OUTX_L_XL + 2) * 0.000061;
  // float az = read16(sensor_addr, OUTX_L_XL + 4) * 0.000061;

  data[0] = read16(sensor_addr, OUTX_L_XL) * 0.000061;      // ax
  data[1] = read16(sensor_addr, OUTX_L_XL + 2) * 0.000061;  // ay
  data[2] = read16(sensor_addr, OUTX_L_XL + 4) * 0.000061;  // az

  data[3] = read16(sensor_addr, OUTX_L_G) * 0.000061;       // gx
  data[4] = read16(sensor_addr, OUTX_L_G + 2) * 0.000061;   // gy
  data[5] = read16(sensor_addr, OUTX_L_G + 4) * 0.000061;   // gz

  Serial.print("Accel X: "); Serial.print(data[0]);
  Serial.print(" Y: "); Serial.print(data[1]);
  Serial.print(" Z: "); Serial.println(data[2]);
  
  Serial.print("Gyro X: "); Serial.print(data[3]);
  Serial.print(" Y: "); Serial.print(data[4]);
  Serial.print(" Z: "); Serial.println(data[5]);

  return data;
}

// Select a channel on the mux (0–7)
void selectMuxChannel(uint8_t channel) {
  if (channel > 7) return;

  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);  // each bit corresponds to a channel
  Wire.endTransmission();
}

// Sensor finder through mux 
void muxSearcher(){
  for (uint8_t ch = 0, ch < 7, ch++){
    selectMuxChannel(ch); // Select mux channel to communicate with
    delay(10);            // Delay for switching to happen 

    Wire.beginTransmission(LSM_ADR) // Talk to 0x6B
    Wire.write(WHO_AM_I);           // Point to this register in device
    Wire.endTransmission(false);    // End transmission, but do not release bus
    Wire.requestFrom(LSM_ADR, 1);   // Request 1 byte of data from IMU

    if (Wire.available()) {         // If data received, display it
      uint8_t whoami = Wire.read();
      Serial.print("Channel "); Serial.print(ch);
      Serial.print(" WHO_AM_I: 0x"); Serial.println(whoami, HEX);
    } 
  }
}

