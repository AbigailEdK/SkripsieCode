#include "Includes.h"

void AccelStart(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL1_XL);      
  Wire.write(0x60);      // 416 Hz, 2g
  Wire.endTransmission();
}

void GyroStart(uint8_t sensor_addr){
  Wire.beginTransmission(sensor_addr);
  Wire.write(CTRL2_G);      
  Wire.write(0x60);      // 416 Hz, 245 dps
  Wire.endTransmission();
}

int16_t read16(uint8_t sensor_addr, uint8_t reg){
  Wire.beginTransmission(sensor_addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(sensor_addr, (uint8_t)2);
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

void I2C_init(uint8_t I2C_SDA, uint8_t I2C_SCL){
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);  
}

void SensorRead(uint8_t sensor_addr){
  float ax = read16(sensor_addr, OUTX_L_XL) * 0.000061;
  float ay = read16(sensor_addr, OUTX_L_XL + 2) * 0.000061;
  float az = read16(sensor_addr, OUTX_L_XL + 4) * 0.000061;

  float gx = read16(sensor_addr, OUTX_L_G) * 0.000061;
  float gy = read16(sensor_addr, OUTX_L_G + 2) * 0.000061;
  float gz = read16(sensor_addr, OUTX_L_G + 4) * 0.000061;

  Serial.print("Accel X: "); Serial.print(ax);
  Serial.print(" Y: "); Serial.print(ay);
  Serial.print(" Z: "); Serial.println(az);
  
  Serial.print("Gyro X: "); Serial.print(gx);
  Serial.print(" Y: "); Serial.print(gy);
  Serial.print(" Z: "); Serial.println(gz);
}