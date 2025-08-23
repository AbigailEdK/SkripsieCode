#include <Wire.h>

#define I2C_SDA 8
#define I2C_SCL 9
#define LSM6DS3_ADDR 0x6A
#define LED_PIN 13

#define OUTX_L_XL 0x28
#define OUTX_L_G 0x22

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  // Initialize accelerometer
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(0x10);      // CTRL1_XL
  Wire.write(0x60);      // 416 Hz, 2g
  Wire.endTransmission();

  // Test communication
  Wire.beginTransmission(LSM6DS3_ADDR);
  if (Wire.endTransmission() == 0) {
    Serial.println("LSM6DS3 detected at 0x6B!");
  } else {
    Serial.println("LSM6DS3 NOT detected!");
  }
}

int16_t read16(uint8_t reg) {
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(LSM6DS3_ADDR, (uint8_t)2);
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return (int16_t)(h << 8 | l);
}

void loop() {
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));

  float ax = read16(OUTX_L_XL) * 0.000061;
  float ay = read16(OUTX_L_XL + 2) * 0.000061;
  float az = read16(OUTX_L_XL + 4) * 0.000061;

  float gx = read16(OUTX_L_G) * 0.000061;
  float gy = read16(OUTX_L_G + 2) * 0.000061;
  float gz = read16(OUTX_L_G + 4) * 0.000061;

  Serial.print("Accel X: "); Serial.print(ax);
  Serial.print(" Y: "); Serial.print(ay);
  Serial.print(" Z: "); Serial.println(az);
  
  Serial.print("Gyro X: "); Serial.print(gx);
  Serial.print(" Y: "); Serial.print(gy);
  Serial.print(" Z: "); Serial.println(gz);

  delay(2000);
}
